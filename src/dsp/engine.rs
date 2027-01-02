//! The DSP worker: one thread turns raw IQ into spectrum rows, waterfall rows,
//! per-channel diagnostics and 48 kHz demodulated audio for multiple channels
//! tuned anywhere inside the visible band.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, mpsc};
use std::time::{Duration, Instant};

use num_complex::Complex32;
use parking_lot::{Mutex, RwLock};
use rustfft::FftPlanner;
use rustfft::num_complex::Complex;

use super::filters::{
    AmDemod, AudioAgc, Biquad, ComplexDecimator, CubicResampler, Deemphasis, FmDemod, Nco,
    SsbDemod, SsbSide, choose_decimation, design_lowpass, stage_factors,
};
use super::{ChannelMetrics, SnrHistory, SpectrumSnapshot, WaterfallStore, store_f32};
use crate::audio::{
    AUDIO_RATE, AudioHistory, HifiAudioChunk, HifiAudioQueue, MonitorBus, StereoHistory,
};
use crate::avsync::ProgramTimeline;
use crate::mpx::StereoMpxDecoder;
use crate::monitor_mixer::{MonitorFeed, ScheduledDvbAudio};
use crate::radio::RadioStatus;
use crate::radio::DropTracker;
use crate::radio::ring::read_iq_complex;
use crate::rds::{RdsData, RdsStreamDecoder};

/// One independently demodulated channel inside the SDR's visible bandwidth.
#[derive(Clone, Debug, PartialEq)]
pub struct ChannelConfig {
    /// Stable identifier; packets and audio are tagged with it.
    pub id: u32,
    /// Optional user-visible channel label.
    pub label: String,
    /// VFO offset from the hardware centre frequency, in Hz.
    pub offset_hz: f64,
    /// Demodulated channel bandwidth (filter width), in Hz.
    pub bandwidth_hz: f64,
    /// Post-demodulation audio low-pass, in Hz.
    pub audio_filter_hz: f64,
    pub deemphasis: bool,
    /// De-emphasis time constant in microseconds (300 for narrowband FM,
    /// 50/75 for broadcast WFM).
    pub deemphasis_us: f64,
    /// Amplitude demodulation (envelope detector) instead of FM.  Needed for
    /// ACARS, which is AM-MSK; every other mode uses the FM discriminator.
    pub am: bool,
    /// SSB/DSB product detector sideband; `None` means use the FM or AM
    /// detector selected by `am`.
    pub ssb: Option<SsbSide>,
    /// Only monitor audible when this channel is above the squelch.
    pub monitor_squelch: bool,
    pub squelch_db: f32,
    /// Per-channel monitor level (0..~1.5) in the mixed sound-card output.
    pub monitor_volume: f32,
    /// Analogue voice channel: squelch on total in-channel signal-to-noise
    /// rather than the peak-bin SNR used for packet tones.
    pub analog: bool,
    /// Apply the feed-forward audio AGC to AM/SSB/DSB analogue voice.
    pub audio_agc: bool,
    /// Audio AGC target peak envelope (linear, 0.05..0.6).
    pub agc_target: f32,
    /// Wideband FM broadcast channel: also decode RDS/RBDS from the composite
    /// discriminator output before the audio low-pass removes it.
    pub wfm: bool,
    /// Deliver raw complex baseband IQ to the decoder instead of audio (used
    /// by ADS-B and other IQ-level modes).
    pub iq: bool,
    /// WFM only: force mono output even when a stereo pilot is locked.
    pub force_mono: bool,
    pub enabled: bool,
}

impl Default for ChannelConfig {
    fn default() -> Self {
        Self {
            id: 1,
            label: String::new(),
            offset_hz: 0.0,
            bandwidth_hz: 12_500.0,
            audio_filter_hz: 4_500.0,
            deemphasis: false,
            deemphasis_us: 300.0,
            am: false,
            ssb: None,
            monitor_squelch: true,
            squelch_db: 15.0,
            monitor_volume: 1.0,
            analog: false,
            audio_agc: true,
            agc_target: 0.2,
            wfm: false,
            iq: false,
            force_mono: false,
            enabled: true,
        }
    }
}

/// Parameters that can change while the stream runs.
#[derive(Clone, Debug)]
pub struct DspConfig {
    pub fft_size: usize,
    pub rows_per_second: f32,
    pub channels: Vec<ChannelConfig>,
    /// Audio output level (0..1) applied by the sound-card callback.
    pub volume: f32,
    /// UI-requested hardware centre frequency, used together with each
    /// channel's offset to track the channel's absolute tuning frequency.
    pub center_hz: f64,
    /// EMA weight of the newest FFT frame for the smoothed scope trace
    /// (0..1): lower is smoother/slower, higher is faster/noisier.
    pub spectrum_smoothing: f32,
}

impl Default for DspConfig {
    fn default() -> Self {
        Self {
            fft_size: 4096,
            rows_per_second: 35.0,
            channels: vec![ChannelConfig::default()],
            volume: 0.6,
            center_hz: 0.0,
            spectrum_smoothing: 0.30,
        }
    }
}

impl DspConfig {
    pub fn channel(&self, id: u32) -> Option<&ChannelConfig> {
        self.channels.iter().find(|c| c.id == id)
    }

    pub fn channel_mut(&mut self, id: u32) -> Option<&mut ChannelConfig> {
        self.channels.iter_mut().find(|c| c.id == id)
    }
}

/// Per-channel endpoints owned by the UI but fed by the DSP thread.
#[derive(Clone)]
pub struct ChannelSinks {
    pub id: u32,
    pub metrics: Arc<ChannelMetrics>,
    pub audio_tx: mpsc::SyncSender<AudioBlock>,
    /// Complex-baseband blocks for IQ-level decoders (ADS-B); `None` for
    /// normal audio channels.
    pub iq_tx: Option<mpsc::SyncSender<IqBlock>>,
    pub history: Arc<Mutex<AudioHistory>>,
    /// Stereo L/R history for WFM channel recording; `None` for mono modes.
    pub stereo_history: Option<Arc<Mutex<StereoHistory>>>,
    pub snr_history: Arc<Mutex<SnrHistory>>,
    /// Identity of the sink's sample timeline.  The DSP runtime resets its
    /// sample clock when a channel is recreated with a new history ring, and
    /// keeps it continuous when a decoder rebuild reuses the same ring.
    pub generation: u64,
}

/// Allocate a fresh channel timeline generation.
pub fn next_channel_generation() -> u64 {
    static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
    NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

pub struct DspSinks {
    pub spectrum: Arc<Mutex<SpectrumSnapshot>>,
    pub waterfall: Arc<Mutex<WaterfallStore>>,
    pub channels: Arc<Mutex<Vec<ChannelSinks>>>,
    /// Current monitor bus; the audio-device picker swaps it at runtime.
    pub monitor: Arc<RwLock<Arc<MonitorBus>>>,
    pub monitor_enabled: Arc<AtomicBool>,
    /// Temporarily suppress live monitoring while a packet burst is replayed.
    pub monitor_paused: Arc<AtomicBool>,
    /// Bit mask of the channels feeding the sound card; several decoders can
    /// be listened to at once and are mixed in the engine.
    pub monitor_mask: Arc<AtomicU64>,
    /// Synthesized digital-voice PCM (8 kHz mono) waiting to be mixed into
    /// the monitor output.
    pub voice_audio: Arc<Mutex<VecDeque<f32>>>,
    /// Decoder-produced 48 kHz stereo audio (DAB/DAB+), tagged with channel id.
    pub hifi_audio: Option<HifiAudioQueue>,
    /// Central mixer feed for this radio.  When `None` (unit tests/simple
    /// pipelines) the engine mixes and writes directly to `monitor`.
    pub mixer_feed: Option<Arc<MonitorFeed>>,
    /// When false, skip spectrum/waterfall FFT work for a radio whose view
    /// is not currently displayed.  Decoding and monitoring continue.
    pub display_active: Option<Arc<AtomicBool>>,
    /// Raw IQ recorder, when armed.
    pub recorder: Arc<Mutex<crate::radio::RecorderControl>>,
}

#[derive(Clone)]
pub struct AudioBlock {
    pub channel_id: u32,
    pub start_sample: u64,
    pub samples: Vec<f32>,
    /// Hardware centre frequency while this audio was captured.
    pub center_hz: f64,
    /// VFO offset from the centre frequency.
    pub offset_hz: f64,
}

#[derive(Clone)]
pub struct IqBlock {
    pub channel_id: u32,
    /// Running sample count at the channel's baseband rate.
    pub start_sample: u64,
    /// Actual baseband sample rate (the channel's intermediate rate).
    pub sample_rate: f64,
    pub samples: Vec<(f32, f32)>,
    pub center_hz: f64,
    pub offset_hz: f64,
}

pub struct DspHandle {
    pub spectrum: Arc<Mutex<SpectrumSnapshot>>,
    pub waterfall: Arc<Mutex<WaterfallStore>>,
    config: Arc<RwLock<DspConfig>>,
    stop: Arc<AtomicBool>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl DspHandle {
    pub fn config(&self) -> DspConfig {
        self.config.read().clone()
    }

    pub fn set_config(&self, config: DspConfig) {
        *self.config.write() = config;
    }

    pub fn update(&self, f: impl FnOnce(&mut DspConfig)) {
        f(&mut self.config.write());
    }

    pub fn stop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

impl Drop for DspHandle {
    fn drop(&mut self) {
        self.stop();
    }
}

pub fn spawn(
    mut consumer: rtrb::Consumer<i16>,
    radio: Arc<RadioStatus>,
    sinks: DspSinks,
    config: DspConfig,
) -> DspHandle {
    let config = Arc::new(RwLock::new(config));
    let stop = Arc::new(AtomicBool::new(false));
    let thread_config = config.clone();
    let thread_stop = stop.clone();
    let spectrum = sinks.spectrum.clone();
    let waterfall = sinks.waterfall.clone();
    let thread_spectrum = spectrum.clone();
    let thread_waterfall = waterfall.clone();
    let drop_tracker = radio.drop_tracker.clone();

    let join = std::thread::Builder::new()
        .name("dsp".into())
        .spawn(move || {
            let mut engine = Engine::new(thread_config, thread_waterfall);
            let mut iq = Vec::with_capacity(262_144);
            let mut idle = 0u32;
            let mut consumed_pairs = 0u64;
            while !thread_stop.load(Ordering::Relaxed) {
                let rate = radio.rate().max(1.0);
                apply_drops_up_to(&mut engine, consumed_pairs, &drop_tracker);
                let pairs = read_iq_complex(&mut consumer, &mut iq, 131_072);
                if pairs == 0 {
                    idle += 1;
                    if idle > 200 {
                        std::thread::sleep(Duration::from_millis(2));
                        idle = 0;
                    } else {
                        std::hint::spin_loop();
                    }
                    continue;
                }
                idle = 0;
                sinks.recorder.lock().write(&iq);
                let block_start = consumed_pairs;
                consumed_pairs += pairs as u64;
                process_iq_block(
                    &mut engine,
                    &iq,
                    block_start,
                    &drop_tracker,
                    rate,
                    radio.center(),
                    &sinks,
                    &thread_spectrum,
                );
            }
            // Drain IQ still buffered in the ring so a fast stop (or a slow
            // CPU where the DSP fell behind file playback) does not truncate
            // the tail of the audio/decoder stream.
            loop {
                let rate = radio.rate().max(1.0);
                apply_drops_up_to(&mut engine, consumed_pairs, &drop_tracker);
                let pairs = read_iq_complex(&mut consumer, &mut iq, 131_072);
                if pairs == 0 {
                    break;
                }
                sinks.recorder.lock().write(&iq);
                let block_start = consumed_pairs;
                consumed_pairs += pairs as u64;
                process_iq_block(
                    &mut engine,
                    &iq,
                    block_start,
                    &drop_tracker,
                    rate,
                    radio.center(),
                    &sinks,
                    &thread_spectrum,
                );
            }
            engine.flush(&sinks);
        })
        .expect("spawn DSP thread");

    DspHandle {
        spectrum,
        waterfall,
        config,
        stop,
        thread: Some(join),
    }
}

/// Insert every recorded drop whose position the consumer has reached as a
/// gap before the next block.
fn apply_drops_up_to(engine: &mut Engine, pos: u64, tracker: &DropTracker) {
    while let Some((mark, pairs)) = tracker.peek() {
        if mark <= pos {
            tracker.pop();
            engine.apply_drop(pairs);
        } else {
            break;
        }
    }
}

/// Process one freshly read IQ block, splitting it at any recorded drop
/// positions so each discontinuity lands at the exact sample where the ring
/// overflowed (not at the start of the buffered pre-drop block).
#[allow(clippy::too_many_arguments)]
fn process_iq_block(
    engine: &mut Engine,
    iq: &[Complex32],
    block_start: u64,
    tracker: &DropTracker,
    rate: f64,
    center_hz: f64,
    sinks: &DspSinks,
    spectrum: &Arc<Mutex<SpectrumSnapshot>>,
) {
    if iq.is_empty() {
        return;
    }
    let block_end = block_start + iq.len() as u64;
    apply_drops_up_to(engine, block_start, tracker);
    let mut offset = 0usize;
    loop {
        let Some((mark, first_pairs)) = tracker.peek() else {
            break;
        };
        if mark >= block_end {
            break;
        }
        // Marks at or before `block_start` were consumed above.
        let split = (mark.saturating_sub(block_start)) as usize;
        if split > offset {
            engine.process(&iq[offset..split], rate, center_hz, sinks, spectrum);
            offset = split;
        }
        tracker.pop();
        let mut total = first_pairs;
        while let Some((next_mark, next_pairs)) = tracker.peek() {
            if next_mark == mark {
                tracker.pop();
                total = total.saturating_add(next_pairs);
            } else {
                break;
            }
        }
        engine.apply_drop(total);
    }
    if offset < iq.len() {
        engine.process(&iq[offset..], rate, center_hz, sinks, spectrum);
    }
}

/// Send one complete AudioBlock and advance its channel timeline and SNR history.
fn emit_audio_block(
    rt: &mut ChannelRuntime,
    sink: &ChannelSinks,
    block: Vec<f32>,
    center_hz: f64,
    offset_hz: f64,
) {
    if block.is_empty() {
        return;
    }
    let start_sample = rt.audio_written;
    rt.audio_written += block.len() as u64;
    sink.snr_history
        .lock()
        .push_metrics(rt.audio_written, rt.ema.snr, rt.ema.in_channel_snr);
    // Blocking send back-pressures the DSP thread instead of silently
    // dropping audio blocks and creating timeline gaps for streaming decoders.
    let _ = sink.audio_tx.send(AudioBlock {
        channel_id: sink.id,
        start_sample,
        samples: block,
        center_hz,
        offset_hz,
    });
}

struct Engine {
    config: Arc<RwLock<DspConfig>>,
    waterfall: Arc<Mutex<WaterfallStore>>,
    fft: Option<SpectrumAnalyzer>,
    fft_rate: f64,
    fft_size: usize,
    hann: Vec<f32>,
    pending: Vec<Complex32>,
    runtimes: Vec<ChannelRuntime>,
    shared: Option<SharedFrontEnd>,
    shared_key: Option<SharedPlan>,
    last_center_hz: f64,
    /// Latest spectrum frame's display-ordered linear bin powers (same
    /// normalized scale as the trace) and geometry, used for local noise-floor
    /// estimates around each channel.
    spectrum_power: Vec<f32>,
    noise_scratch: Vec<f32>,
    /// Incremented whenever the spectrum snapshot is updated; keys the
    /// per-channel display-noise cache so it is recomputed once per row
    /// instead of once per DSP block.
    spectrum_generation: u64,
    local_noise_cache: Vec<(u32, u64, Option<f32>)>,
    spectrum_center_hz: f64,
    spectrum_rate: f64,
    /// Last `SpectrumSnapshot::peak_reset` value observed by the engine.
    peak_reset_seen: u64,
    /// Per-block stereo mix of every monitored channel, pushed to the sound
    /// card once after all channels have been processed.
    monitor_mix_left: Vec<f32>,
    monitor_mix_right: Vec<f32>,
    /// 8 kHz vocoder output to the 48 kHz monitor rate.
    voice_resampler: CubicResampler,
    /// Per-block monitor selection and mix gain, set by `process`.
    monitor_mask: u64,
    monitor_scale: f32,
    /// Current limiter gain for the monitor mix (1.0 = no reduction).
    limiter_gain: f32,
    /// Decoded DVB audio waiting for its scheduled monitor-bus frame.
    dvb_pending: VecDeque<PendingDvbAudio>,
    /// Keep pushing silence/timeline blocks while a monitored DVB audio
    /// stream is active but momentarily between chunks.
    dvb_active_until: Option<Instant>,
    /// Cumulative hardware dropped-sample counter last observed from
    /// [`RadioStatus`], and the dropped IQ pairs not yet applied to channel
    /// timelines.
    #[cfg_attr(not(test), allow(dead_code))]
    dropped_observed: u64,
    pending_drop_pairs: u64,
    /// Fractional audio-frame remainder from dropped chunks smaller than
    /// one 48 kHz sample, carried into the next drop so repeated tiny losses
    /// accumulate instead of rounding away.
    drop_audio_remainder: f64,
}

/// One decoded DVB audio chunk being placed on the monitor output timeline.
struct PendingDvbAudio {
    channel_id: u32,
    timeline: Arc<ProgramTimeline>,
    timeline_generation: u64,
    /// Raw 33-bit content PTS at the first input sample of the chunk.
    orig_pts: Option<u64>,
    samples: Vec<f32>,
    in_frames: usize,
    out_frames: usize,
    prepared: bool,
    offset_frames: usize,
}

impl PendingDvbAudio {
    fn new(
        channel_id: u32,
        timeline: Arc<ProgramTimeline>,
        timeline_generation: u64,
        pts: Option<u64>,
        samples: Vec<f32>,
    ) -> Self {
        let in_frames = samples.len() / 2;
        Self {
            channel_id,
            timeline,
            timeline_generation,
            orig_pts: pts,
            samples,
            in_frames,
            out_frames: in_frames,
            prepared: false,
            offset_frames: 0,
        }
    }

    fn total_frames(&self) -> usize {
        self.samples.len() / 2
    }

    fn remaining_frames(&self) -> usize {
        self.total_frames().saturating_sub(self.offset_frames)
    }

    fn pts_at_offset(&self, out_offset: usize) -> u64 {
        let orig = self.orig_pts.unwrap_or(0);
        let out_frames = self.out_frames.max(1) as i128;
        let ticks = ((out_offset as i128 * self.in_frames as i128 * 15) / (out_frames * 8)) as i64;
        orig.wrapping_add(ticks as u64) & ((1u64 << 33) - 1)
    }

    fn current_pts(&self) -> Option<u64> {
        self.orig_pts.map(|_| self.pts_at_offset(self.offset_frames))
    }

    fn prepare(&mut self, timeline: &ProgramTimeline) {
        if self.prepared {
            return;
        }
        self.prepared = true;
        let out_frames = timeline.audio_resample_frames(self.in_frames);
        if out_frames != self.in_frames && out_frames > 0 {
            self.samples =
                crate::avsync::resample_stereo_linear(&self.samples, self.in_frames, out_frames);
            self.out_frames = out_frames;
        } else {
            self.out_frames = self.in_frames;
        }
    }

    fn sample_slice(&self, skip: usize, frames: usize) -> &[f32] {
        let start = (self.offset_frames + skip) * 2;
        &self.samples[start..start + frames * 2]
    }

    /// Advance past `frames` samples (trimmed and/or placed).
    fn consume(&mut self, frames: usize) {
        self.offset_frames += frames;
    }
}

struct ChannelRuntime {
    id: u32,
    plan: ChannelPlan,
    key: ChannelKey,
    /// Generation of the sink/history this runtime's `audio_written` clock is
    /// indexed against.  A fresh sink generation (e.g. removing and re-adding
    /// a channel without the DSP thread observing the gap) resets the clock
    /// so the sample timeline stays aligned with its ring buffer.
    timeline: u64,
    audio_acc: Vec<f32>,
    audio_scratch: Vec<f32>,
    audio_written: u64,
    iq_written: u64,
    /// Fractional IQ-sample remainder from dropped chunks smaller than one
    /// channel baseband sample.
    drop_iq_remainder: f64,
    monitor_hold: Option<Instant>,
    monitor_gain: f32,
    ema: MetricsEma,
    last_metrics_at: Option<Instant>,
    last_rds: Option<Instant>,
    stereo_locked: bool,
}

impl Engine {
    fn new(config: Arc<RwLock<DspConfig>>, waterfall: Arc<Mutex<WaterfallStore>>) -> Self {
        Self {
            config,
            waterfall,
            fft: None,
            fft_rate: 0.0,
            fft_size: 0,
            hann: Vec::new(),
            pending: Vec::new(),
            runtimes: Vec::new(),
            shared: None,
            shared_key: None,
            last_center_hz: 0.0,
            spectrum_power: Vec::new(),
            noise_scratch: Vec::new(),
            spectrum_generation: 0,
            local_noise_cache: Vec::new(),
            spectrum_center_hz: 0.0,
            spectrum_rate: 0.0,
            peak_reset_seen: 0,
            monitor_mix_left: Vec::with_capacity(8_192),
            monitor_mix_right: Vec::with_capacity(8_192),
            voice_resampler: CubicResampler::new(8_000.0, AUDIO_RATE),
            monitor_mask: 0,
            monitor_scale: 1.0,
            limiter_gain: 1.0,
            dvb_pending: VecDeque::new(),
            dvb_active_until: None,
            dropped_observed: 0,
            pending_drop_pairs: 0,
            drop_audio_remainder: 0.0,
        }
    }

    /// Record the radio's cumulative dropped-sample count.  Drops are lost
    /// IQ chunks; the sample timeline must still advance by their duration so
    /// absolute audio timestamps stay aligned with wall-clock slots (FT8 and
    /// other UTC-scheduled decoders).  A counter reset from the UI restarts
    /// the baseline without discarding already-applied gaps.
    #[cfg_attr(not(test), allow(dead_code))]
    pub(crate) fn sync_dropped(&mut self, total_dropped_pairs: u64) {
        if total_dropped_pairs >= self.dropped_observed {
            self.apply_drop(total_dropped_pairs - self.dropped_observed);
        }
        self.dropped_observed = total_dropped_pairs;
    }

    /// Queue a lost-IQ gap of `pairs` hardware samples to be inserted before
    /// the next block processed.
    pub(crate) fn apply_drop(&mut self, pairs: u64) {
        if pairs > 0 {
            self.pending_drop_pairs = self.pending_drop_pairs.saturating_add(pairs);
        }
    }

    fn process(
        &mut self,
        iq: &[Complex32],
        rate: f64,
        center_hz: f64,
        sinks: &DspSinks,
        spectrum: &Arc<Mutex<SpectrumSnapshot>>,
    ) {
        let cfg = self.config.read().clone();
        self.last_center_hz = center_hz;
        let pending_drop_pairs = std::mem::take(&mut self.pending_drop_pairs);
        let drop_gap_samples = if pending_drop_pairs > 0 && rate > 0.0 {
            let exact =
                pending_drop_pairs as f64 * AUDIO_RATE / rate + self.drop_audio_remainder;
            let rounded = exact.round().max(0.0);
            self.drop_audio_remainder = exact - rounded;
            rounded as u64
        } else {
            0
        };

        // ---- spectrum + waterfall -------------------------------------
        let display_active = sinks
            .display_active
            .as_ref()
            .is_none_or(|flag| flag.load(Ordering::Relaxed));
        if display_active {
        if self.fft_size != cfg.fft_size || (self.fft_rate - rate).abs() > 1.0 {
            self.fft_size = cfg.fft_size.clamp(256, 65536).next_power_of_two();
            self.fft_rate = rate;
            self.fft = Some(SpectrumAnalyzer::new(self.fft_size));
            self.hann = hann_window(self.fft_size);
            self.pending.clear();
        }
        let hop = ((rate / cfg.rows_per_second.max(1.0) as f64) as usize)
            .max(self.fft_size / 4)
            .max(1);
        self.pending.extend_from_slice(iq);
        if self.pending.len() >= hop.max(self.fft_size) {
            let start = self.pending.len().saturating_sub(self.fft_size);
            let window = &self.pending[start..];
            let fft_start = Instant::now();
            let frame = self.fft.as_mut().expect("spectrum analyser").analyse(
                window,
                &self.hann,
                rate,
                cfg.spectrum_smoothing,
            );
            let levels = frame.smoothed_db;
            let raw_levels = frame.raw_db;
            self.spectrum_power = self
                .fft
                .as_ref()
                .map(|analyzer| analyzer.last_linear.clone())
                .unwrap_or_default();
            self.spectrum_generation = self.spectrum_generation.wrapping_add(1);
            self.spectrum_center_hz = center_hz;
            self.spectrum_rate = rate;
            let fft_us = fft_start.elapsed().as_secs_f64() * 1e6;
            {
                let mut snap = spectrum.lock();
                let geometry_changed = snap.fft_size != self.fft_size
                    || snap.bins_db.len() != levels.len()
                    || (snap.center_hz - center_hz).abs() > 1.0
                    || (snap.sample_rate - rate).abs() > 1.0;
                if geometry_changed
                    || snap.peak_reset != self.peak_reset_seen
                    || snap.peak_bins_db.len() != levels.len()
                {
                    snap.peak_bins_db.clear();
                    snap.peak_bins_db.resize(levels.len(), -160.0);
                    self.peak_reset_seen = snap.peak_reset;
                }
                accumulate_peak_bins(&mut snap.peak_bins_db, &raw_levels);
                snap.generation = snap.generation.wrapping_add(1);
                snap.bins_db = levels;
                snap.fft_size = self.fft_size;
                snap.center_hz = center_hz;
                snap.sample_rate = rate;
                snap.fft_us = fft_us;
            }
            let width = {
                let mut store = self.waterfall.lock();
                // Keep one column per FFT bin so the zoomed waterfall can be
                // resampled at the same resolution as the spectrum trace.
                // Waterfall rows use raw (unsmoothed) bins so brief spikes and
                // narrow traces are not attenuated by the trace smoothing.
                store.set_width(raw_levels.len().max(1));
                store.width
            };
            let row = waterfall_row(&raw_levels, width);
            self.waterfall.lock().push_row(row);
            self.pending.clear();
        }

        } else {
            self.pending.clear();
        }

        // ---- channels ---------------------------------------------------
        // When several channels share a narrow part of a wideband capture,
        // decimate the whole band once (halfband cascade) and channelize from
        // the lower rate.  This removes most of the duplicated full-rate FIR
        // work at 5-10 MS/s.
        let plan = SharedPlan::for_channels(rate, &cfg.channels);
        if self.shared_key != plan {
            self.shared = plan.map(|p| SharedFrontEnd::new(rate, p));
            self.shared_key = plan;
        }
        let mut shared = self.shared.take();
        let (channel_iq, channel_rate) = match shared.as_mut() {
            Some(front) => {
                let out_rate = front.output_rate;
                (front.process(iq), out_rate)
            }
            None => (iq, rate),
        };
        let channel_sinks = sinks.channels.lock().clone();
        let monitor_mask = sinks.monitor_mask.load(Ordering::Relaxed);
        let monitored = cfg
            .channels
            .iter()
            .filter(|c| c.enabled && monitor_mask & (1u64 << c.id) != 0)
            .count()
            .max(1) as f32;
        self.monitor_mask = monitor_mask;
        self.monitor_scale = 1.0 / monitored;
        self.monitor_mix_left.clear();
        self.monitor_mix_right.clear();
        for sink in &channel_sinks {
            let Some(channel) = cfg.channels.iter().find(|c| c.id == sink.id && c.enabled) else {
                continue;
            };
            self.process_channel(
                channel_iq,
                channel_rate,
                rate,
                cfg.center_hz,
                channel,
                sink,
                sinks,
                cfg.rows_per_second,
                cfg.spectrum_smoothing,
                drop_gap_samples,
                pending_drop_pairs,
            );
        }
        // Decoder-produced 48 kHz stereo audio from IQ decoder threads joins
        // the monitor mix.  DAB/DAB+ chunks have no video timeline and keep
        // the FIFO concatenation path; DVB-T chunks carry PES PTS and their
        // programme timeline and are placed on absolute monitor-bus frames
        // below, after the base mix is built.
        let monitor_enabled = sinks.monitor_enabled.load(Ordering::Relaxed)
            && !sinks.monitor_paused.load(Ordering::Relaxed);
        if let Some(queue) = &sinks.hifi_audio {
            let chunks: Vec<HifiAudioChunk> = {
                let mut q = queue.lock();
                q.drain(..).collect()
            };
            // Several decoder pushes can accumulate in the queue when the
            // decode thread was briefly busy.  Their PCM is sequential in
            // time, so concatenate untimed chunks from the same channel
            // instead of overlaying them at sample 0 (which used to drop
            // audio and corrupt the already-queued stretch after a stall).
            let mut combined: Vec<(u32, Vec<f32>)> = Vec::with_capacity(chunks.len());
            let mut arrival_sampled = false;
            for chunk in chunks {
                let channel_id = chunk.channel_id;
                if channel_id == 0 || channel_id >= 64 {
                    continue;
                }
                if monitor_mask & (1u64 << channel_id) == 0 {
                    continue;
                }
                if let (Some(timeline), Some(pts)) = (chunk.timeline, chunk.pts) {
                    // DVB audio is scheduled on the timeline even while the
                    // monitor is muted/paused (mixed at zero gain), keeping
                    // the audio clock and video sync live across unmute.
                    if !arrival_sampled {
                        arrival_sampled = true;
                        let written = sinks.monitor.read().written_frames();
                        timeline.note_audio_arrival(pts, written, Instant::now());
                    }
                    if let Some(feed) = &sinks.mixer_feed {
                        let volume = cfg
                            .channels
                            .iter()
                            .find(|c| c.id == channel_id && c.enabled)
                            .map(|c| c.monitor_volume.clamp(0.0, 2.0))
                            .unwrap_or(1.0);
                        feed.schedule_dvb(ScheduledDvbAudio {
                            channel_id,
                            timeline,
                            timeline_generation: chunk.timeline_generation,
                            pts: Some(pts),
                            samples: chunk.samples,
                            gain: volume * self.monitor_scale,
                        });
                        continue;
                    }
                    self.dvb_pending.push_back(PendingDvbAudio::new(
                        channel_id,
                        timeline,
                        chunk.timeline_generation,
                        Some(pts),
                        chunk.samples,
                    ));
                    self.dvb_active_until = Some(Instant::now() + Duration::from_millis(1_500));
                    continue;
                }
                if !monitor_enabled || chunk.samples.is_empty() {
                    continue;
                }
                if let Some((_, existing)) = combined
                    .iter_mut()
                    .find(|(id, _)| *id == channel_id)
                {
                    existing.extend_from_slice(&chunk.samples);
                } else {
                    combined.push((channel_id, chunk.samples));
                }
            }
            for (channel_id, samples) in combined {
                let volume = cfg
                    .channels
                    .iter()
                    .find(|c| c.id == channel_id && c.enabled)
                    .map(|c| c.monitor_volume.clamp(0.0, 2.0))
                    .unwrap_or(1.0);
                let frames = samples.len() / 2;
                if frames == 0 {
                    continue;
                }
                if self.monitor_mix_left.len() < frames {
                    self.monitor_mix_left.resize(frames, 0.0);
                    self.monitor_mix_right.resize(frames, 0.0);
                }
                let gain = self.monitor_scale * volume;
                for i in 0..frames {
                    self.monitor_mix_left[i] += samples[2 * i] * gain;
                    self.monitor_mix_right[i] += samples[2 * i + 1] * gain;
                }
            }
        }
        // Digital voice decoded by the UI thread joins the same mix, so an
        // analog channel and one or more DV channels can be heard together.
        let mut voice = sinks.voice_audio.lock();
        if !voice.is_empty() {
            let input: Vec<f32> = voice.drain(..).collect();
            drop(voice);
            let mut resampled = Vec::with_capacity(input.len() * 6);
            self.voice_resampler.process(&input, &mut resampled);
            if self.monitor_mix_left.len() < resampled.len() {
                self.monitor_mix_left.resize(resampled.len(), 0.0);
                self.monitor_mix_right.resize(resampled.len(), 0.0);
            }
            for (index, &sample) in resampled.iter().enumerate() {
                self.monitor_mix_left[index] += sample;
                self.monitor_mix_right[index] += sample;
            }
        }
        if let Some(feed) = sinks.mixer_feed.clone() {
            // Feed path: the central mixer owns the monitor bus and schedules
            // DVB PTS-tagged audio on the final output timeline.  This engine
            // only submits its per-radio analog/voice/untimed-hifi mix.
            if !self.monitor_mix_left.is_empty() {
                limit_stereo_mix(
                    &mut self.monitor_mix_left,
                    &mut self.monitor_mix_right,
                    &mut self.limiter_gain,
                );
                feed.push_stereo(&self.monitor_mix_left, &self.monitor_mix_right);
            }
        } else {
            // ---- DVB-T PTS-scheduled audio placement ---------------------------
            let now = Instant::now();
            let mask = sinks.monitor_mask.load(Ordering::Relaxed);
            let channel_monitored = |id: u32| id != 0 && id < 64 && mask & (1u64 << id) != 0;
            self.dvb_pending.retain(|p| {
                p.timeline.is_audio_expected()
                    && p.timeline.generation() == p.timeline_generation
                    && channel_monitored(p.channel_id)
            });
            if self.dvb_pending.is_empty() && self.dvb_active_until.is_some_and(|t| now >= t) {
                self.dvb_active_until = None;
            }
            let dvb_active = self.dvb_active_until.is_some_and(|t| now < t)
                || !self.dvb_pending.is_empty();
            let mut placements: Vec<(Arc<ProgramTimeline>, u64, u64, u64, u64, u64)> = Vec::new();
            let mut local_ends: Vec<(Arc<ProgramTimeline>, i64, u64)> = Vec::new();
            let mut block_start = 0u64;
            let mut will_push = !self.monitor_mix_left.is_empty();
            if dvb_active {
                let expected =
                    ((iq.len() as f64) * AUDIO_RATE / rate.max(1.0)).round() as usize;
                let bus = sinks.monitor.read().clone();
                let free = bus.free();
                // With an analog/base mix present its length already tracks the
                // real-time block; otherwise push a capture-sized heartbeat block
                // so the timeline keeps advancing through silence between chunks.
                // Never ask for more than the ring can take: at low IQ rates a
                // single DSP block can exceed the ring capacity, and waiting for
                // that much free space would deadlock the frame clock.
                let target_len = if self.monitor_mix_left.is_empty() {
                    expected.max(1).min(free.max(1))
                } else {
                    self.monitor_mix_left.len()
                };
                if target_len <= free {
                    if self.monitor_mix_left.len() < target_len {
                        self.monitor_mix_left.resize(target_len, 0.0);
                        self.monitor_mix_right.resize(target_len, 0.0);
                    }
                    block_start = bus.written_frames();
                    let block_start_i = block_start as i64;
                    let block_end = block_start_i + target_len as i64;
                    while let Some(mut front) = self.dvb_pending.pop_front() {
                        let Some(pts) = front.current_pts() else {
                            continue;
                        };
                        if front.remaining_frames() == 0 {
                            continue;
                        }
                        let timeline = front.timeline.clone();
                        let base_end = timeline.audio_last_end_frame().map(|e| e as i64);
                        let local = local_ends
                            .iter()
                            .find(|(t, _, _)| Arc::ptr_eq(t, &timeline))
                            .cloned();
                        let last_end = match (base_end, local.as_ref().map(|(_, f, _)| *f)) {
                            (Some(a), Some(b)) => Some(a.max(b)),
                            (Some(a), None) => Some(a),
                            (None, Some(b)) => Some(b),
                            (None, None) => None,
                        };
                        let mut target = timeline.audio_target_frame(pts, block_start, now);
                        if let Some((_, end_frame, end_pts)) = local
                            && let Some(after) =
                                timeline.audio_target_after_cursor(pts, end_frame, end_pts)
                        {
                            target = after;
                        }
                        if target >= block_end {
                            self.dvb_pending.push_front(front);
                            break;
                        }
                        front.prepare(&timeline);
                        let remaining = front.remaining_frames();
                        if remaining == 0 {
                            continue;
                        }
                        // Trim a predicted overlap from this chunk head before
                        // mixing (avoids double-adding samples already in the
                        // block) and smoothly bridge the resulting step.
                        let mut overlap_skip = 0usize;
                        if let Some(end) = last_end {
                            if target < end {
                                let overlap = (end - target) as usize;
                                if overlap >= remaining {
                                    continue;
                                }
                                overlap_skip = overlap;
                                target = end;
                            } else if target > end && target - end <= 2 {
                                target = end;
                            }
                        }
                        if target >= block_end {
                            self.dvb_pending.push_front(front);
                            break;
                        }
                        let (late_skip, offset, start_frame) = if target < block_start_i {
                            let late = (block_start_i - target) as usize;
                            if overlap_skip + late >= remaining {
                                continue;
                            }
                            (late, 0usize, block_start)
                        } else {
                            (0usize, (target - block_start_i) as usize, target as u64)
                        };
                        let skip = overlap_skip + late_skip;
                        let take = (remaining - skip).min(target_len - offset);
                        if take == 0 {
                            self.dvb_pending.push_front(front);
                            break;
                        }
                        let gain = cfg
                            .channels
                            .iter()
                            .find(|c| c.id == front.channel_id && c.enabled)
                            .map(|c| c.monitor_volume.clamp(0.0, 2.0))
                            .unwrap_or(1.0)
                            * self.monitor_scale
                            * if monitor_enabled { 1.0 } else { 0.0 };
                        let place_start_offset = front.offset_frames + skip;
                        let start_pts_raw = front.pts_at_offset(place_start_offset);
                        let end_pts_raw = front.pts_at_offset(place_start_offset + take);
                        {
                            let slice = front.sample_slice(skip, take);
                            let prev = if skip > 0 {
                                timeline.last_audio_sample()
                            } else {
                                None
                            };
                            let fade = take.min(64);
                            let (delta_l, delta_r) = prev
                                .map(|(l, r)| (l - slice[0], r - slice[1]))
                                .unwrap_or((0.0, 0.0));
                            for i in 0..take {
                                let mut sl = slice[2 * i];
                                let mut sr = slice[2 * i + 1];
                                if i < fade && prev.is_some() {
                                    let w = 1.0 - i as f32 / fade.max(1) as f32;
                                    sl += delta_l * w;
                                    sr += delta_r * w;
                                }
                                self.monitor_mix_left[offset + i] += sl * gain;
                                self.monitor_mix_right[offset + i] += sr * gain;
                            }
                            let last = (take - 1) * 2;
                            timeline.note_last_audio_sample(slice[last], slice[last + 1]);
                        }
                        front.consume(skip + take);
                        let placed_end = start_frame as i64 + take as i64;
                        if let Some(entry) = local_ends
                            .iter_mut()
                            .find(|(t, _, _)| Arc::ptr_eq(t, &timeline))
                        {
                            entry.1 = entry.1.max(placed_end);
                            entry.2 = end_pts_raw;
                        } else {
                            local_ends.push((timeline.clone(), placed_end, end_pts_raw));
                        }
                        placements.push((
                            timeline,
                            start_frame,
                            start_pts_raw,
                            end_pts_raw,
                            skip as u64,
                            take as u64,
                        ));
                        if front.remaining_frames() > 0 {
                            self.dvb_pending.push_front(front);
                            break;
                        }
                    }
                    will_push = true;
                }
            }
            if will_push && !self.monitor_mix_left.is_empty() {
                // Summing several channels (and synthesized DV speech) can exceed
                // full scale; limit the block before the sound card sees it.
                limit_stereo_mix(
                    &mut self.monitor_mix_left,
                    &mut self.monitor_mix_right,
                    &mut self.limiter_gain,
                );
                let bus = sinks.monitor.read().clone();
                let written = bus.push_stereo(&self.monitor_mix_left, &self.monitor_mix_right);
                if !placements.is_empty() && written > 0 {
                    let committed_end = block_start.saturating_add(written as u64);
                    let recorded_at = Instant::now();
                    for (timeline, start_frame, start_pts, end_pts, skip, placed) in placements {
                        if start_frame >= committed_end {
                            continue;
                        }
                        let usable = (committed_end - start_frame).min(placed);
                        if usable > 0 {
                            let end_usable = if usable == placed {
                                end_pts
                            } else {
                                let total =
                                    (end_pts.wrapping_sub(start_pts)) & ((1u64 << 33) - 1);
                                let part =
                                    ((total as u128 * usable as u128) / placed as u128) as u64;
                                start_pts.wrapping_add(part) & ((1u64 << 33) - 1)
                            };
                            timeline.record_audio_span(
                                start_frame,
                                start_pts,
                                end_usable,
                                skip,
                                usable,
                                recorded_at,
                            );
                        }
                    }
                }
            }
        }
        self.shared = shared;
        // Drop runtimes whose channel was removed or disabled.
        self.runtimes.retain(|rt| {
            channel_sinks.iter().any(|s| s.id == rt.id)
                && cfg.channels.iter().any(|c| c.id == rt.id && c.enabled)
        });
    }

    /// Mean noise power per display FFT bin (dB, same normalized scale as
    /// the spectrum trace) from a window around `abs_hz`, excluding the
    /// channel's own occupied band.  Uses the lower half of the local bins
    /// (corrected for the exponential distribution of white-noise FFT power)
    /// so stations occupying less than half the window do not bias the
    /// estimate; a wideband WFM signal filling the whole channel therefore
    /// no longer sets its own "noise floor".
    fn local_noise_per_display_bin(&mut self, abs_hz: f64, bw_hz: f64) -> Option<f32> {
        let n = self.spectrum_power.len();
        if n < 32 || self.spectrum_rate <= 0.0 {
            return None;
        }
        let bin_hz = self.spectrum_rate / n as f64;
        let low = self.spectrum_center_hz - self.spectrum_rate / 2.0;
        let half_window = (bw_hz * 4.0).max(400_000.0);
        let exclude = (bw_hz * 0.75).max(bin_hz * 2.0);
        // Restrict scanning to the bins that can fall inside the window;
        // per-bin distance checks below keep the exact selection semantics.
        let idx_lo = (((abs_hz - half_window - low) / bin_hz - 0.5)
            .floor()
            .max(0.0) as usize)
            .min(n);
        let idx_hi = (((abs_hz + half_window - low) / bin_hz - 0.5).ceil() + 1.0)
            .clamp(0.0, n as f64) as usize;
        let mut vals = std::mem::take(&mut self.noise_scratch);
        vals.clear();
        vals.reserve(idx_hi.saturating_sub(idx_lo));
        for (i, &power) in self.spectrum_power[idx_lo..idx_hi].iter().enumerate() {
            if !power.is_finite() || power <= 0.0 {
                continue;
            }
            let freq = low + ((idx_lo + i) as f64 + 0.5) * bin_hz;
            let distance = (freq - abs_hz).abs();
            if distance >= exclude && distance <= half_window {
                vals.push(power);
            }
        }
        if vals.len() < 16 {
            self.noise_scratch = vals;
            return None;
        }
        // Only the median and the lower half are needed; a selection pass is
        // O(n) versus a full sort on every channel block.
        let count = vals.len();
        let median = {
            let (_, nth, _) = vals.select_nth_unstable_by(count / 2, f32::total_cmp);
            *nth
        };
        let signal_fraction = (vals.iter().filter(|&&v| v > median * 8.0).count() as f64
            / count as f64)
            .clamp(0.0, 0.49);
        let noise_fraction = 1.0 - signal_fraction;
        let t = (0.5 / noise_fraction).clamp(1e-6, 0.999_999);
        let log_tail = (1.0 - t).ln();
        let factor = (1.0 - (1.0 - t) * (1.0 - log_tail)) / t;
        let lower = &vals[..count / 2];
        let lower_mean = lower.iter().map(|&v| v as f64).sum::<f64>() / lower.len() as f64;
        let noise = (lower_mean / factor.max(1e-6)).max(1e-20);
        self.noise_scratch = vals;
        Some((10.0 * noise.log10()) as f32)
    }

    fn cached_local_noise(&mut self, id: u32, abs_hz: f64, bw_hz: f64) -> Option<f32> {
        let generation = self.spectrum_generation;
        if let Some((_, g, value)) = self.local_noise_cache.iter().find(|(cid, _, _)| *cid == id) {
            if *g == generation {
                return *value;
            }
        }
        let value = self.local_noise_per_display_bin(abs_hz, bw_hz);
        if let Some(entry) = self
            .local_noise_cache
            .iter_mut()
            .find(|(cid, _, _)| *cid == id)
        {
            entry.1 = generation;
            entry.2 = value;
        } else {
            if self.local_noise_cache.len() >= 64 {
                self.local_noise_cache.clear();
            }
            self.local_noise_cache.push((id, generation, value));
        }
        value
    }

    #[allow(clippy::too_many_arguments)]
    fn process_channel(
        &mut self,
        iq: &[Complex32],
        rate: f64,
        hardware_rate: f64,
        center_hz: f64,
        channel: &ChannelConfig,
        sink: &ChannelSinks,
        sinks: &DspSinks,
        rows_per_second: f32,
        spectrum_smoothing: f32,
        drop_gap_samples: u64,
        dropped_iq_pairs: u64,
    ) {
        let monitor_mask = self.monitor_mask;
        let monitor_scale = self.monitor_scale;
        let key = ChannelKey {
            rate,
            offset: channel.offset_hz,
            center: center_hz,
            bw: channel.bandwidth_hz,
            audio_filter: channel.audio_filter_hz,
            deemphasis: channel.deemphasis,
            deemphasis_us: channel.deemphasis_us.to_bits(),
            am: channel.am,
            ssb: channel.ssb,
            wfm: channel.wfm,
            iq: channel.iq,
            force_mono: channel.force_mono,
            analog: channel.analog,
        };
        let position = self.runtimes.iter().position(|r| r.id == sink.id);
        let index = match position {
            Some(i) => i,
            None => {
                self.runtimes.push(ChannelRuntime {
                    id: sink.id,
                    plan: ChannelPlan::new(rate, channel),
                    key,
                    timeline: sink.generation,
                    audio_acc: Vec::with_capacity(8_192),
                    audio_scratch: Vec::with_capacity(8_192),
                    audio_written: 0,
                    iq_written: 0,
                    drop_iq_remainder: 0.0,
                    monitor_hold: None,
                    monitor_gain: 0.0,
                    ema: MetricsEma::default(),
                    last_metrics_at: None,
                    last_rds: None,
                    stereo_locked: false,
                });
                self.runtimes.len() - 1
            }
        };
        let new_sink = self.runtimes[index].timeline != sink.generation;
        if new_sink {
            // The sink belongs to a fresh channel/history: restart the sample
            // timeline from zero and drop filters/state carried over from the
            // previous sink that happened to use the same channel id.
            let rt = &mut self.runtimes[index];
            rt.timeline = sink.generation;
            rt.plan = ChannelPlan::new(rate, channel);
            rt.key = key;
            rt.audio_acc.clear();
            rt.audio_written = 0;
            rt.iq_written = 0;
            rt.drop_iq_remainder = 0.0;
            rt.monitor_hold = None;
            rt.monitor_gain = 0.0;
            rt.ema = MetricsEma::default();
            rt.last_metrics_at = None;
            rt.last_rds = None;
            rt.stereo_locked = false;
            *sink.metrics.rds.lock() = None;
            store_f32(&sink.metrics.stereo_pilot, 0.0);
            sink.metrics.stereo_locked.store(false, Ordering::Relaxed);
        } else if self.runtimes[index].key != key {
            let old = self.runtimes[index].key;
            if force_mono_only_change(old, key) {
                // Only the mono/stereo choice changed: update the decoder in
                // place instead of rebuilding and clearing RDS/stereo state.
                self.runtimes[index].plan.set_force_mono(key.force_mono);
                self.runtimes[index].key = key;
            } else if same_absolute_tuning(old, key) {
                // The hardware centre moved while VFOs were locked (e.g. a
                // spectrum drag): the channel's absolute frequency did not
                // change, so steer the NCO and keep filters/RDS/stereo state.
                self.runtimes[index]
                    .plan
                    .set_offset(channel.offset_hz, rate);
                self.runtimes[index].key = key;
            } else {
                self.runtimes[index].plan = ChannelPlan::new(rate, channel);
                self.runtimes[index].key = key;
                // Keep any partially accumulated audio block: it was already
                // pushed into the history ring, and dropping it would shift
                // every later decoder timestamp relative to the ring.  Only
                // an IQ/mode change resets the IQ stream clock.
                self.runtimes[index].iq_written = 0;
                self.runtimes[index].drop_iq_remainder = 0.0;
                *sink.metrics.rds.lock() = None;
                store_f32(&sink.metrics.stereo_pilot, 0.0);
                self.runtimes[index].last_rds = None;
                self.runtimes[index].stereo_locked = false;
                sink.metrics.stereo_locked.store(false, Ordering::Relaxed);
            }
        }
        let watched = monitor_mask & (1u64 << sink.id) != 0;
        let local_display_noise =
            self.cached_local_noise(sink.id, center_hz + channel.offset_hz, channel.bandwidth_hz);
        let display_bin_hz = if self.spectrum_rate > 0.0 && !self.spectrum_power.is_empty() {
            self.spectrum_rate / self.spectrum_power.len() as f64
        } else {
            0.0
        };
        let rt = &mut self.runtimes[index];
        if drop_gap_samples > 0 || (channel.iq && dropped_iq_pairs > 0 && hardware_rate > 0.0) {
            if drop_gap_samples > 0 {
                // Flush the partial block before the discontinuity so the gap
                // lands between whole AudioBlocks, then advance the timeline
                // and the replay history by the lost duration.
                if !rt.audio_acc.is_empty() {
                    let block = std::mem::take(&mut rt.audio_acc);
                    emit_audio_block(rt, sink, block, self.last_center_hz, channel.offset_hz);
                }
                rt.audio_written = rt.audio_written.saturating_add(drop_gap_samples);
                sink.history.lock().skip(drop_gap_samples);
            }
            if channel.iq && dropped_iq_pairs > 0 && hardware_rate > 0.0 {
                // Drops are counted at the hardware rate; the channel's IQ
                // stream runs at its (possibly decimated) intermediate rate.
                // Carry fractional remainders so repeated small drops add up.
                let exact = dropped_iq_pairs as f64 * rt.plan.intermediate_rate / hardware_rate
                    + rt.drop_iq_remainder;
                let gap_iq = exact.round().max(0.0);
                rt.drop_iq_remainder = exact - gap_iq;
                rt.iq_written = rt.iq_written.saturating_add(gap_iq as u64);
            }
        }
        let channel_bin_hz = rt.plan.bin_hz();
        let noise_baseline = local_display_noise
            .map(|db| db + 10.0 * (channel_bin_hz / display_bin_hz.max(1e-9)).log10() as f32);
        rt.plan.set_noise_baseline(noise_baseline);
        rt.plan.set_zoom_options(rows_per_second, spectrum_smoothing);
        // Reuse the per-channel demodulated-audio buffer instead of
        // allocating a fresh growing Vec on every DSP block.
        let mut audio = std::mem::take(&mut rt.audio_scratch);
        audio.clear();
        let mut iq_out = Vec::new();
        rt.plan.process(iq, channel, &mut audio, &mut iq_out);
        if let Some((bins, sample_rate, generation)) = rt.plan.take_zoom() {
            *sink.metrics.zoom.lock() = Some(super::ZoomSpectrum {
                bins_db: bins,
                sample_rate,
                center_hz: center_hz + channel.offset_hz,
                generation,
            });
        }
        if channel.iq
            && let Some(tx) = &sink.iq_tx
            && !iq_out.is_empty()
        {
            let start_sample = rt.iq_written;
            rt.iq_written += iq_out.len() as u64;
            // Block rather than dropping: IQ decoders reset state on a
            // discontinuity, so a silently dropped block creates a gap.
            let _ = tx.send(IqBlock {
                channel_id: sink.id,
                start_sample,
                sample_rate: rt.plan.intermediate_rate,
                samples: iq_out,
                center_hz,
                offset_hz: channel.offset_hz,
            });
        }

        if let Some(stats) = rt.plan.take_stats() {
            let noise_display_db = if display_bin_hz > 0.0 {
                stats.noise_per_bin_db + 10.0 * (display_bin_hz / channel_bin_hz).log10() as f32
            } else {
                stats.noise_per_bin_db
            };
            let in_channel_snr = stats.channel_power_db - stats.noise_total_db;
            let now = Instant::now();
            let dt = rt
                .last_metrics_at
                .map(|at| now.duration_since(at).as_secs_f32())
                .unwrap_or(0.0);
            rt.last_metrics_at = Some(now);
            rt.ema.push(
                dt,
                stats.snr_db,
                stats.offset_hz,
                noise_display_db,
                stats.deviation_hz,
                stats.channel_power_db,
                in_channel_snr,
            );
            let metrics = &sink.metrics;
            store_f32(&metrics.snr_db, rt.ema.snr);
            store_f32(&metrics.noise_floor_db, rt.ema.noise);
            store_f32(&metrics.peak_offset_hz, rt.ema.offset);
            store_f32(&metrics.peak_deviation, rt.ema.deviation);
            store_f32(&metrics.channel_power_db, rt.ema.channel_power);
            store_f32(&metrics.in_channel_snr_db, rt.ema.in_channel_snr);
            metrics
                .intermediate_rate
                .store(rt.plan.intermediate_rate as u32, Ordering::Relaxed);
            metrics
                .audio_rate
                .store(AUDIO_RATE as u32, Ordering::Relaxed);
            // IQ decoders report events on the 48 kHz stream timeline; record
            // channel SNR there too so their packets get the same SNR
            // fallback as audio-demodulated modes.
            if channel.iq && rt.plan.intermediate_rate > 0.0 {
                let sample = (rt.iq_written as f64 / rt.plan.intermediate_rate
                    * AUDIO_RATE as f64) as u64;
                sink.snr_history
                    .lock()
                    .push_metrics(sample, rt.ema.snr, rt.ema.in_channel_snr);
            }
        }
        if let Some(rds) = rt.plan.take_rds() {
            *sink.metrics.rds.lock() = Some(rds);
            rt.last_rds = Some(Instant::now());
        } else if channel.wfm
            && rt
                .last_rds
                .is_some_and(|at| at.elapsed() >= Duration::from_secs(10))
        {
            // Drop stale RDS text after ten seconds without a decoded group,
            // and reset the decoder so a new station does not inherit old PS/RT
            // fragments.
            rt.plan.reset_rds();
            *sink.metrics.rds.lock() = None;
            rt.last_rds = None;
        }
        let stereo = rt.plan.take_stereo();
        if let Some(ratio) = rt.plan.take_pilot_ratio() {
            store_f32(&sink.metrics.stereo_pilot, ratio);
            // Small hysteresis band avoids the stereo indicator flickering
            // when the pilot level sits near the detection threshold.
            if ratio > 0.003 {
                rt.stereo_locked = true;
            } else if ratio < 0.0015 {
                rt.stereo_locked = false;
            }
            sink.metrics
                .stereo_locked
                .store(rt.stereo_locked, Ordering::Relaxed);
        }
        if let (Some(history), Some((left, right))) = (&sink.stereo_history, &stereo) {
            history.lock().push_stereo(left, right);
        }
        if audio.is_empty() {
            if let Some((left, right)) = stereo {
                rt.plan.recycle_stereo(left, right);
            }
            rt.audio_scratch = audio;
            return;
        }

        // Packet tones show up as narrow spectral peaks, but FM voice spreads
        // its power across the channel.  A voice squelch therefore compares the
        // total in-channel power against the out-of-band noise floor.
        let squelch_level = if channel.analog {
            rt.ema.in_channel_snr
        } else {
            rt.ema.snr
        };

        let rms = rms_db(&audio);
        store_f32(&sink.metrics.audio_rms_db, rms);
        sink.metrics
            .processed_samples
            .fetch_add(audio.len() as u64, Ordering::Relaxed);
        sink.history.lock().push(&audio);

        let now = Instant::now();
        let hold_active = rt.monitor_hold.is_some_and(|until| now < until);
        // Hysteresis: a gate that is already open stays open until the metric
        // drops 1.5 dB below the threshold.  Slow analog voice fades otherwise
        // chatter on and off as the speech envelope passes the threshold.
        let squelch_threshold = if hold_active {
            channel.squelch_db - MONITOR_SQUELCH_HYSTERESIS_DB
        } else {
            channel.squelch_db
        };
        let above_squelch = squelch_level >= squelch_threshold;
        if channel.monitor_squelch && above_squelch && !hold_active {
            sink.metrics.bursts.fetch_add(1, Ordering::Relaxed);
        }
        if watched {
            if channel.monitor_squelch && above_squelch {
                let hold_ms = if channel.analog {
                    ANALOG_MONITOR_HOLD_MS
                } else {
                    MONITOR_HOLD_MS
                };
                rt.monitor_hold = Some(now + Duration::from_millis(hold_ms));
            }
            let open = !channel.monitor_squelch
                || rt.monitor_hold.is_some_and(|until| Instant::now() < until);
            let enabled = sinks.monitor_enabled.load(Ordering::Relaxed)
                && !sinks.monitor_paused.load(Ordering::Relaxed);
            let target = if enabled && open { 1.0 } else { 0.0 };
            if enabled || rt.monitor_gain > 0.0 {
                // Every monitored channel is summed into the same stereo
                // block, so the sound card hears them together rather than one
                // after another.  WFM supplies true L/R; other modes feed the
                // same sample to both sides.
                if self.monitor_mix_left.len() < audio.len() {
                    self.monitor_mix_left.resize(audio.len(), 0.0);
                    self.monitor_mix_right.resize(audio.len(), 0.0);
                }
                for index in 0..audio.len() {
                    rt.monitor_gain += (target - rt.monitor_gain) * 0.001;
                    let gain =
                        rt.monitor_gain * monitor_scale * channel.monitor_volume.clamp(0.0, 2.0);
                    let (left, right) = match &stereo {
                        Some((l, r)) if index < l.len() && index < r.len() => (l[index], r[index]),
                        _ => (audio[index], audio[index]),
                    };
                    self.monitor_mix_left[index] += left * gain;
                    self.monitor_mix_right[index] += right * gain;
                }
            } else {
                rt.monitor_gain = 0.0;
            }
        } else {
            // A muted channel starts from silence when re-enabled.
            rt.monitor_gain = 0.0;
        }
        if let Some((left, right)) = stereo {
            rt.plan.recycle_stereo(left, right);
        }

        rt.audio_acc.extend_from_slice(&audio);
        rt.audio_scratch = audio;
        while rt.audio_acc.len() >= AUDIO_BLOCK {
            let block: Vec<f32> = rt.audio_acc.drain(..AUDIO_BLOCK).collect();
            emit_audio_block(rt, sink, block, self.last_center_hz, channel.offset_hz);
        }
    }

    fn flush(&mut self, sinks: &DspSinks) {
        let channel_sinks = sinks.channels.lock().clone();
        let cfg = self.config.read().clone();
        for rt in &mut self.runtimes {
            let Some(sink) = channel_sinks.iter().find(|s| s.id == rt.id) else {
                continue;
            };
            if let Some(rds) = rt.plan.flush_rds() {
                *sink.metrics.rds.lock() = Some(rds);
            }
            if rt.audio_acc.is_empty() {
                continue;
            }
            let block = std::mem::take(&mut rt.audio_acc);
            let start_sample = rt.audio_written;
            rt.audio_written += block.len() as u64;
            sink.snr_history.lock().push_metrics(
                rt.audio_written,
                rt.ema.snr,
                rt.ema.in_channel_snr,
            );
            let offset = cfg.channel(rt.id).map(|c| c.offset_hz).unwrap_or(0.0);
            let _ = sink.audio_tx.send(AudioBlock {
                channel_id: rt.id,
                start_sample,
                samples: block,
                center_hz: self.last_center_hz,
                offset_hz: offset,
            });
        }
    }
}

#[derive(Clone, Copy, PartialEq)]
struct ChannelKey {
    rate: f64,
    offset: f64,
    center: f64,
    bw: f64,
    audio_filter: f64,
    deemphasis: bool,
    deemphasis_us: u64,
    am: bool,
    ssb: Option<SsbSide>,
    wfm: bool,
    iq: bool,
    force_mono: bool,
    analog: bool,
}

/// True when only the force-mono switch differs and the absolute tuning and
/// other demodulation settings are otherwise unchanged.
fn force_mono_only_change(old: ChannelKey, new: ChannelKey) -> bool {
    old.force_mono != new.force_mono
        && same_absolute_tuning(
            old,
            ChannelKey {
                force_mono: old.force_mono,
                ..new
            },
        )
}

/// True when two channel configurations point at the same absolute RF
/// frequency with the same demodulation settings, even if the centre/offset
/// split changed (hardware pan with locked VFOs).
fn same_absolute_tuning(old: ChannelKey, new: ChannelKey) -> bool {
    old.rate == new.rate
        && old.bw == new.bw
        && old.audio_filter == new.audio_filter
        && old.deemphasis == new.deemphasis
        && old.deemphasis_us == new.deemphasis_us
        && old.am == new.am
        && old.ssb == new.ssb
        && old.wfm == new.wfm
        && old.iq == new.iq
        && old.force_mono == new.force_mono
        && old.analog == new.analog
        && ((old.center + old.offset) - (new.center + new.offset)).abs() < 0.5
}

const AUDIO_BLOCK: usize = 4_800; // 100 ms at 48 kHz

/// The discriminator normalises full sampled bandwidth to ±1, so a 75 kHz
/// broadcast deviation at a ~0.5–1 MS/s intermediate rate is only ~0.15–0.3.
/// Bring WFM monitor audio up to a normal listening level.
const WFM_MONITOR_GAIN: f32 = 4.0;

/// Smoothed in-channel SNR (dB) above which the analogue-voice AGC opens and
/// below which it releases (hysteresis).  Raw per-block SNR estimates jitter
/// by several dB on noise alone, so the gate uses an audio-timeline EMA; a
/// weak-but-readable SSB signal can average only a few dB above the noise.
const ANALOG_AGC_GATE_DB: f32 = 2.0;
const ANALOG_AGC_RELEASE_DB: f32 = 0.5;
const ANALOG_AGC_SNR_TAU_S: f32 = 0.5;
/// Hold the analog audio AGC gain for 800 ms of audio, measured in audio
/// samples rather than wall-clock time so file/headless playback behaves
/// identically to live reception.
const ANALOG_AGC_HOLD_SAMPLES: usize = 38_400;
/// Monitor squelch hysteresis and hangover: once open, keep passing audio
/// until the metric falls this far below the threshold, and hold for this
/// long after the last crossing so speech pauses do not chop the monitor.
const MONITOR_SQUELCH_HYSTERESIS_DB: f32 = 1.5;
const MONITOR_HOLD_MS: u64 = 550;
const ANALOG_MONITOR_HOLD_MS: u64 = 1_500;

/// Median prefilter followed by a time-based exponential moving average.
/// The median rejects single-frame spikes (bursts, modulation peaks), while
/// the time-constant EMA gives a steady readout that does not depend on the
/// IQ block rate.
struct Smoother {
    window: [f32; 5],
    window_size: usize,
    next: usize,
    len: usize,
    value: f32,
    primed: bool,
}

impl Smoother {
    fn new(window_size: usize) -> Self {
        Self {
            window: [0.0; 5],
            window_size: window_size.clamp(1, 5),
            next: 0,
            len: 0,
            value: 0.0,
            primed: false,
        }
    }

    fn push(&mut self, sample: f32, dt: f32, tau: f32) -> f32 {
        if !sample.is_finite() {
            return self.value;
        }
        self.window[self.next] = sample;
        self.next = (self.next + 1) % self.window_size;
        if self.len < self.window_size {
            self.len += 1;
        }
        let mut sorted = self.window;
        sorted[..self.len].sort_by(|a, b| a.total_cmp(b));
        let median = if self.len.is_multiple_of(2) {
            0.5 * (sorted[self.len / 2 - 1] + sorted[self.len / 2])
        } else {
            sorted[self.len / 2]
        };
        if !self.primed {
            self.value = median;
            self.primed = true;
        } else {
            let alpha = 1.0 - (-(dt.max(0.0) / tau.max(1e-3)).min(20.0)).exp();
            self.value += alpha * (median - self.value);
        }
        self.value
    }
}

/// Time constants (seconds) for the smoothed channel metrics.
const SNR_SMOOTHING_TAU: f32 = 0.45;
const NOISE_SMOOTHING_TAU: f32 = 0.8;
const DEVIATION_SMOOTHING_TAU: f32 = 0.4;
const OFFSET_SMOOTHING_TAU: f32 = 0.25;
const POWER_SMOOTHING_TAU: f32 = 0.4;
const IN_CHANNEL_SNR_SMOOTHING_TAU: f32 = 0.5;

struct MetricsEma {
    snr: f32,
    offset: f32,
    noise: f32,
    deviation: f32,
    channel_power: f32,
    in_channel_snr: f32,
    snr_filter: Smoother,
    offset_filter: Smoother,
    noise_filter: Smoother,
    deviation_filter: Smoother,
    channel_power_filter: Smoother,
    in_channel_snr_filter: Smoother,
}

impl Default for MetricsEma {
    fn default() -> Self {
        Self {
            snr: 0.0,
            offset: 0.0,
            noise: -120.0,
            deviation: 0.0,
            channel_power: -120.0,
            in_channel_snr: 0.0,
            snr_filter: Smoother::new(5),
            offset_filter: Smoother::new(1),
            noise_filter: Smoother::new(5),
            deviation_filter: Smoother::new(3),
            channel_power_filter: Smoother::new(3),
            in_channel_snr_filter: Smoother::new(5),
        }
    }
}

impl MetricsEma {
    #[allow(clippy::too_many_arguments)]
    fn push(
        &mut self,
        dt: f32,
        snr: f32,
        offset: f32,
        noise: f32,
        deviation: f32,
        channel_power: f32,
        in_channel_snr: f32,
    ) {
        self.snr = self.snr_filter.push(snr, dt, SNR_SMOOTHING_TAU);
        self.offset = self.offset_filter.push(offset, dt, OFFSET_SMOOTHING_TAU);
        self.noise = self.noise_filter.push(noise, dt, NOISE_SMOOTHING_TAU);
        self.deviation = self
            .deviation_filter
            .push(deviation, dt, DEVIATION_SMOOTHING_TAU);
        self.channel_power = self
            .channel_power_filter
            .push(channel_power, dt, POWER_SMOOTHING_TAU);
        self.in_channel_snr =
            self.in_channel_snr_filter
                .push(in_channel_snr, dt, IN_CHANNEL_SNR_SMOOTHING_TAU);
    }
}

/// One FFT frame: smoothed trace bins and raw instantaneous bins.
struct SpectrumFrame {
    smoothed_db: Vec<f32>,
    raw_db: Vec<f32>,
}

struct SpectrumAnalyzer {
    fft: Arc<dyn rustfft::Fft<f32>>,
    size: usize,
    scratch: Vec<Complex<f32>>,
    power: Vec<f32>,
    /// Smoothed linear power per display bin (averaged in the power domain so
    /// noise does not read ~2.5 dB low from averaging dB values).
    average: Vec<f32>,
    /// Latest frame's display-ordered linear powers, before smoothing.
    last_linear: Vec<f32>,
    primed: bool,
}

impl SpectrumAnalyzer {
    fn new(size: usize) -> Self {
        let mut planner = FftPlanner::<f32>::new();
        let fft = planner.plan_fft_forward(size);
        Self {
            fft,
            size,
            scratch: vec![Complex::new(0.0, 0.0); size],
            power: vec![0.0; size],
            average: Vec::new(),
            last_linear: Vec::new(),
            primed: false,
        }
    }

    /// Returns FFT-shifted raw and smoothed dBFS bins for the current frame.
    fn analyse(
        &mut self,
        iq: &[Complex32],
        window: &[f32],
        _rate: f64,
        smoothing: f32,
    ) -> SpectrumFrame {
        let n = self.size.min(iq.len());
        for i in 0..n {
            self.scratch[i] = Complex::new(iq[i].re * window[i], iq[i].im * window[i]);
        }
        for v in &mut self.scratch[n..] {
            *v = Complex::new(0.0, 0.0);
        }
        self.fft.process(&mut self.scratch);
        let cg: f32 = window.iter().sum::<f32>() / n as f32;
        // Complex baseband: a full-scale complex tone (|z| = 1) has power 1,
        // so scale by 1/(N·cg), not the real-signal one-sided factor 2.
        let scale = 1.0 / (n as f32 * cg.max(1e-6));
        for i in 0..n {
            let p = self.scratch[i].norm_sqr() * scale * scale;
            self.power[i] = p;
        }
        if self.average.len() != n {
            self.average.clear();
            self.average.resize(n, 0.0);
            self.last_linear.resize(n, 0.0);
            self.primed = false;
        }
        let mut smoothed_db = Vec::with_capacity(n);
        let mut raw_db = Vec::with_capacity(n);
        let half = n / 2;
        let alpha = smoothing.clamp(0.01, 1.0);
        for i in 0..n {
            let src = (i + half) % n;
            let p = self.power[src];
            self.last_linear[i] = p;
            let raw = (10.0 * p.max(1e-20).log10()).clamp(-160.0, 20.0);
            raw_db.push(raw);
            if self.primed {
                self.average[i] += alpha * (p - self.average[i]);
            } else {
                self.average[i] = p;
            }
            let db = 10.0 * (self.average[i].max(1e-20)).log10();
            smoothed_db.push(db.clamp(-160.0, 20.0));
        }
        self.primed = true;
        SpectrumFrame {
            smoothed_db,
            raw_db,
        }
    }
}

fn hann_window(n: usize) -> Vec<f32> {
    (0..n)
        .map(|i| {
            let x = std::f32::consts::PI * 2.0 * i as f32 / (n.max(2) - 1) as f32;
            0.5 - 0.5 * x.cos()
        })
        .collect()
}

#[inline]
fn signed_bin(k: usize, n: usize) -> isize {
    if k <= n / 2 {
        k as isize
    } else {
        k as isize - n as isize
    }
}

fn accumulate_peak_bins(peaks: &mut [f32], raw: &[f32]) {
    for (peak, &db) in peaks.iter_mut().zip(raw) {
        if db > *peak {
            *peak = db;
        }
    }
}

fn waterfall_row(levels: &[f32], width: usize) -> Vec<u8> {
    let width = width.max(1);
    let mut row = Vec::with_capacity(width);
    if levels.len() >= width {
        let group = levels.len() / width;
        for i in 0..width {
            let start = i * group;
            let end = ((i + 1) * group).min(levels.len());
            let peak = levels[start..end]
                .iter()
                .copied()
                .fold(f32::NEG_INFINITY, f32::max);
            row.push(db_to_byte(peak));
        }
    } else {
        for &v in levels {
            row.push(db_to_byte(v));
        }
        while row.len() < width {
            row.push(0);
        }
    }
    row
}

pub fn db_to_byte(db: f32) -> u8 {
    let norm = (db - super::WATERFALL_FLOOR_DB) / -super::WATERFALL_FLOOR_DB;
    (norm.clamp(0.0, 1.0) * 255.0) as u8
}

fn rms_db(samples: &[f32]) -> f32 {
    if samples.is_empty() {
        return -160.0;
    }
    let mean = samples.iter().map(|s| s * s).sum::<f32>() / samples.len() as f32;
    10.0 * mean.max(1e-20).log10()
}

/// Offline channel demodulation, used by tests, file playback and benchmarks.
/// Returns 48 kHz discriminator audio for the first configured channel.
pub fn demodulate(iq: &[Complex32], sample_rate: f64, cfg: &DspConfig) -> Vec<f32> {
    demodulate_channels(iq, sample_rate, cfg)
        .into_iter()
        .next()
        .map(|(_, audio)| audio)
        .unwrap_or_default()
}

/// Offline multi-channel demodulation, used by tests and benchmarks.
pub fn demodulate_channels(
    iq: &[Complex32],
    sample_rate: f64,
    cfg: &DspConfig,
) -> Vec<(u32, Vec<f32>)> {
    let plan = SharedPlan::for_channels(sample_rate, &cfg.channels);
    let mut front = plan.map(|p| SharedFrontEnd::new(sample_rate, p));
    let (channel_iq, channel_rate) = match front.as_mut() {
        Some(front) => {
            let out_rate = front.output_rate;
            (front.process(iq), out_rate)
        }
        None => (iq, sample_rate),
    };
    cfg.channels
        .iter()
        .map(|channel| {
            let mut plan = ChannelPlan::new(channel_rate, channel);
            let mut out = Vec::new();
            let mut audio = Vec::new();
            for chunk in channel_iq.chunks(65_536) {
                plan.process(chunk, channel, &mut audio, &mut Vec::new());
                out.extend_from_slice(&audio);
            }
            (channel.id, out)
        })
        .collect()
}

/// A wideband decimation plan shared by all channels.
#[derive(Clone, Copy, PartialEq)]
struct SharedPlan {
    factors: [usize; 8],
    count: usize,
    output_rate: f64,
    pass_hz: f64,
}

impl SharedPlan {
    fn for_channels(rate: f64, channels: &[ChannelConfig]) -> Option<Self> {
        if channels.len() < 2 || rate < 1_000_000.0 {
            return None;
        }
        let max_abs = channels
            .iter()
            .filter(|c| c.enabled)
            .map(|c| c.offset_hz.abs() + c.bandwidth_hz / 2.0)
            .fold(0.0f64, f64::max)
            + 5_000.0;
        if max_abs <= 0.0 {
            return None;
        }
        // Need output Nyquist comfortably above the furthest channel.
        let max_decim = (rate / (2.2 * max_abs)).floor().max(1.0) as usize;
        let mut decim = 1usize;
        while decim * 2 <= max_decim {
            decim *= 2;
        }
        // Only worth the wideband filter when it removes most of the
        // full-rate work; otherwise per-channel decimation is cheaper.
        if decim < 8 {
            return None;
        }
        let output_rate = rate / decim as f64;
        if output_rate / 2.0 < max_abs * 1.05 {
            return None;
        }
        let mut factors = [2usize; 8];
        let mut count = 0;
        let mut d = decim;
        while d > 1 && count < factors.len() {
            factors[count] = 2;
            count += 1;
            d /= 2;
        }
        if d > 1 {
            return None;
        }
        Some(Self {
            factors,
            count,
            output_rate,
            pass_hz: max_abs * 1.05,
        })
    }
}

struct SharedFrontEnd {
    stages: Vec<ComplexDecimator>,
    output_rate: f64,
    buf_a: Vec<Complex32>,
    buf_b: Vec<Complex32>,
}

impl SharedFrontEnd {
    fn new(rate: f64, plan: SharedPlan) -> Self {
        let mut stages = Vec::with_capacity(plan.count);
        let mut stage_rate = rate;
        for i in 0..plan.count {
            let factor = plan.factors[i];
            stages.push(ComplexDecimator::design(stage_rate, factor, plan.pass_hz));
            stage_rate /= factor as f64;
        }
        Self {
            stages,
            output_rate: plan.output_rate,
            buf_a: Vec::new(),
            buf_b: Vec::new(),
        }
    }

    fn process(&mut self, iq: &[Complex32]) -> &[Complex32] {
        let mut cur = std::mem::take(&mut self.buf_a);
        let mut next = std::mem::take(&mut self.buf_b);
        cur.clear();
        cur.extend_from_slice(iq);
        for stage in &mut self.stages {
            next.clear();
            stage.process(&cur, &mut next);
            std::mem::swap(&mut cur, &mut next);
        }
        self.buf_b = next;
        self.buf_a = cur;
        &self.buf_a
    }
}

/// Per-process-call estimator output for one channel.
#[derive(Clone, Copy, Default)]
struct ChannelStats {
    snr_db: f32,
    offset_hz: f32,
    /// Mean noise power per channel FFT bin (normalized scale, dB).
    noise_per_bin_db: f32,
    /// True total noise power inside the channel bandwidth (dBFS).
    noise_total_db: f32,
    deviation_hz: f32,
    /// True total channel power (dBFS).
    channel_power_db: f32,
}

/// High-resolution FFT over a single channel's decimated baseband.  Produces
/// rows at the same `rows_per_second` cadence as the main waterfall so the
/// live-diagnostics RF scope and envelope waterfall have real resolution
/// across the channel filter rather than a handful of wideband FFT bins.
const ZOOM_FFT_SIZE: usize = 4096;

struct ZoomAnalyzer {
    fft: Arc<dyn rustfft::Fft<f32>>,
    window: Vec<f32>,
    samples: Vec<Complex32>,
    hop: usize,
    since_row: usize,
    smoothing: f32,
    average: Vec<f32>,
    primed: bool,
    scratch: Vec<Complex<f32>>,
    power: Vec<f32>,
    pending: Option<Vec<f32>>,
    rate: f64,
}

impl ZoomAnalyzer {
    fn new(rate: f64) -> Self {
        let n = ZOOM_FFT_SIZE;
        let fft = FftPlanner::<f32>::new().plan_fft_forward(n);
        let window = hann_window(n);
        Self {
            fft,
            window,
            samples: Vec::with_capacity(n),
            hop: 1,
            since_row: 0,
            smoothing: 0.5,
            average: vec![0.0; n],
            primed: false,
            scratch: vec![Complex::new(0.0, 0.0); n],
            power: vec![0.0; n],
            pending: None,
            rate,
        }
    }

    fn configure(&mut self, rate: f64, rows_per_second: f32, smoothing: f32) {
        if (self.rate - rate).abs() > 1e-6 {
            self.rate = rate;
            self.samples.clear();
            self.since_row = 0;
            self.primed = false;
        }
        self.hop = ((rate / rows_per_second.max(1.0) as f64).ceil() as usize).max(1);
        self.smoothing = smoothing.clamp(0.01, 1.0);
    }

    fn feed(&mut self, iq: &[Complex32]) {
        if iq.is_empty() {
            return;
        }
        let n = ZOOM_FFT_SIZE;
        if iq.len() >= n {
            self.samples.clear();
            self.samples
                .extend_from_slice(&iq[iq.len() - n..]);
        } else {
            self.samples.extend_from_slice(iq);
            if self.samples.len() > n {
                let drop_n = self.samples.len() - n;
                self.samples.drain(0..drop_n);
            }
        }
        self.since_row = self.since_row.saturating_add(iq.len());
        if self.since_row >= self.hop && self.samples.len() == n {
            self.since_row -= self.hop;
            self.compute();
        }
    }

    fn compute(&mut self) {
        let n = ZOOM_FFT_SIZE;
        for i in 0..n {
            self.scratch[i] = Complex::new(
                self.samples[i].re * self.window[i],
                self.samples[i].im * self.window[i],
            );
        }
        self.fft.process(&mut self.scratch);
        let cg: f32 = self.window.iter().sum::<f32>() / n as f32;
        let scale = 1.0 / (n as f32 * cg.max(1e-6));
        let half = n / 2;
        let alpha = self.smoothing;
        let mut bins = Vec::with_capacity(n);
        for i in 0..n {
            let src = (i + half) % n;
            let p = self.scratch[src].norm_sqr() * scale * scale;
            self.power[i] = p;
            if self.primed {
                self.average[i] += alpha * (p - self.average[i]);
            } else {
                self.average[i] = p;
            }
            let db = 10.0 * (self.average[i].max(1e-20)).log10();
            bins.push(db.clamp(-160.0, 20.0));
        }
        self.primed = true;
        self.pending = Some(bins);
    }

    fn take(&mut self) -> Option<Vec<f32>> {
        self.pending.take()
    }
}

/// The tuned channel: NCO, multistage decimation, FM discriminator, audio
/// filtering and resampling to 48 kHz.
struct ChannelPlan {
    stages: Vec<ComplexDecimator>,
    /// Final channel-selectivity filter at the intermediate rate.  The
    /// decimation stages only anti-alias at their own output Nyquist, which
    /// is several times the channel width; without this filter adjacent
    /// channels are barely attenuated (the -6 dB point ended up near 1.3x
    /// the configured bandwidth).
    channel_filter: Option<ComplexDecimator>,
    intermediate_rate: f64,
    zoom: ZoomAnalyzer,
    zoom_generation: u64,
    nco: Nco,
    fm: FmDemod,
    am: AmDemod,
    ssb: Option<SsbDemod>,
    agc: Option<AudioAgc>,
    signal_level_db: f32,
    /// Smoothed in-channel SNR driving the AGC carrier gate (audio timeline).
    agc_snr: f32,
    agc_gate: bool,
    agc_hold: usize,
    filter1: Biquad,
    filter2: Biquad,
    deemphasis: Option<Deemphasis>,
    resampler: CubicResampler,
    mixed: Vec<Complex32>,
    stage_a: Vec<Complex32>,
    raw: Vec<f32>,
    filtered: Vec<f32>,
    snr_buf: Vec<Complex32>,
    /// Reusable 512-sample estimator block (avoids a Vec allocation per FFT).
    snr_block: Vec<Complex32>,
    /// Samples consumed per SNR estimate.  512 for ordinary channels; much
    /// larger for wideband IQ channels so the 512-point FFT runs at ~50 Hz
    /// instead of ~20 kHz at 10 MS/s.
    snr_chunk: usize,
    snr_fft: Arc<dyn rustfft::Fft<f32>>,
    snr_scratch: Vec<Complex<f32>>,
    snr_window: Vec<f32>,
    stats: Option<ChannelStats>,
    acc_snr: f64,
    acc_noise_per_bin: f64,
    acc_noise_power: f64,
    acc_channel_power: f64,
    acc_offset: f32,
    acc_blocks: u32,
    /// External mean noise power per channel FFT bin (dB, normalized scale),
    /// from the wideband spectrum around the channel. None falls back to the
    /// in-band median estimator (used by unit tests and before the first
    /// spectrum frame).
    noise_baseline_db: Option<f32>,
    /// Normalized FFT bin power divided by true power for white noise (6.0
    /// for the Hann window with the 2/(N·cg) scaling used above).
    bin_power_scale: f64,
    peak_raw: f32,
    rds: Option<WfmRds>,
    rds_pending: Option<RdsData>,
    stereo: Option<WfmStereo>,
    stereo_pending: Option<(Vec<f32>, Vec<f32>)>,
    stereo_spare: Option<(Vec<f32>, Vec<f32>)>,
    pilot_ratio_pending: Option<f32>,
}

/// Stereo MPX side-chain for a WFM channel: decode the discriminator
/// composite to L/R at the intermediate rate and resample to monitor audio.
struct WfmStereo {
    decoder: StereoMpxDecoder,
    left_lp: [Biquad; 2],
    right_lp: [Biquad; 2],
    left_resampler: CubicResampler,
    right_resampler: CubicResampler,
    raw_left: Vec<f32>,
    raw_right: Vec<f32>,
    left_filtered: Vec<f32>,
    right_filtered: Vec<f32>,
    left_deemphasis: Option<Deemphasis>,
    right_deemphasis: Option<Deemphasis>,
}

impl WfmStereo {
    fn new(rate: f64, deemphasis_us: Option<f64>, audio_filter_hz: f64, force_mono: bool) -> Self {
        let cutoff = audio_filter_hz.clamp(1_000.0, 20_000.0).min(rate * 0.45);
        let mk_lp = || {
            [
                Biquad::lowpass(rate, cutoff, 0.707),
                Biquad::lowpass(rate, cutoff, 0.707),
            ]
        };
        let mut decoder = StereoMpxDecoder::new(rate);
        decoder.set_force_mono(force_mono);
        Self {
            decoder,
            left_lp: mk_lp(),
            right_lp: mk_lp(),
            left_resampler: CubicResampler::new(rate, AUDIO_RATE),
            right_resampler: CubicResampler::new(rate, AUDIO_RATE),
            raw_left: Vec::new(),
            raw_right: Vec::new(),
            left_filtered: Vec::new(),
            right_filtered: Vec::new(),
            left_deemphasis: deemphasis_us
                .map(|us| Deemphasis::new(us.max(0.0) * 1e-6, AUDIO_RATE)),
            right_deemphasis: deemphasis_us
                .map(|us| Deemphasis::new(us.max(0.0) * 1e-6, AUDIO_RATE)),
        }
    }

    fn process(&mut self, mpx: &[f32], left: &mut Vec<f32>, right: &mut Vec<f32>) {
        self.raw_left.clear();
        self.raw_right.clear();
        self.decoder
            .process(mpx, &mut self.raw_left, &mut self.raw_right);
        self.left_filtered.clear();
        self.right_filtered.clear();
        self.left_filtered.reserve(self.raw_left.len());
        self.right_filtered.reserve(self.raw_right.len());
        for &s in &self.raw_left {
            let y = self.left_lp[0].process(s);
            self.left_filtered.push(self.left_lp[1].process(y));
        }
        for &s in &self.raw_right {
            let y = self.right_lp[0].process(s);
            self.right_filtered.push(self.right_lp[1].process(y));
        }
        self.left_resampler.process(&self.left_filtered, left);
        self.right_resampler.process(&self.right_filtered, right);
        if let (Some(ld), Some(rd)) = (
            self.left_deemphasis.as_mut(),
            self.right_deemphasis.as_mut(),
        ) {
            for sample in left.iter_mut() {
                *sample = ld.process(*sample);
            }
            for sample in right.iter_mut() {
                *sample = rd.process(*sample);
            }
        }
        for sample in left.iter_mut().chain(right.iter_mut()) {
            *sample *= WFM_MONITOR_GAIN;
        }
    }
}

/// RDS side-chain for a WFM channel: low-pass and resample the composite FM
/// discriminator output to 192 kHz, then decode sliding chunks.
struct WfmRds {
    lp1: Biquad,
    lp2: Biquad,
    resampler: CubicResampler,
    filtered: Vec<f32>,
    resampled: Vec<f32>,
    stream: RdsStreamDecoder,
}

/// Design the final channel low-pass filter at the intermediate rate.
/// `pass_hz` is the nominal channel passband edge; stopband starts 35%
/// higher so adjacent channels are rejected before demodulation.
fn channel_selectivity_filter(rate: f64, pass_hz: f64) -> Option<ComplexDecimator> {
    if rate <= 0.0 || pass_hz <= 0.0 {
        return None;
    }
    let stop = (pass_hz * 1.35).min(rate * 0.48);
    if stop <= pass_hz * 1.05 {
        return None;
    }
    let transition = stop - pass_hz;
    let taps = ((5.5 * rate / transition).ceil() as usize).clamp(16, 512) | 1;
    let cutoff = (pass_hz + stop) * 0.5;
    Some(ComplexDecimator::new(design_lowpass(rate, cutoff, taps), 1))
}

impl ChannelPlan {
    fn set_offset(&mut self, offset_hz: f64, rate: f64) {
        self.nco.set_offset(offset_hz, rate);
    }

    fn set_force_mono(&mut self, force: bool) {
        if let Some(stereo) = self.stereo.as_mut() {
            stereo.decoder.set_force_mono(force);
        }
    }

    /// Noise floor in dB per FFT bin at the intermediate rate.
    fn bin_hz(&self) -> f64 {
        self.intermediate_rate / 512.0
    }

    fn set_noise_baseline(&mut self, db: Option<f32>) {
        self.noise_baseline_db = db;
    }

    fn set_zoom_options(&mut self, rows_per_second: f32, smoothing: f32) {
        self.zoom
            .configure(self.intermediate_rate, rows_per_second, smoothing);
    }

    /// Take a freshly computed zoomed baseband spectrum row, if any.
    fn take_zoom(&mut self) -> Option<(Vec<f32>, f64, u64)> {
        let bins = self.zoom.take()?;
        self.zoom_generation = self.zoom_generation.wrapping_add(1);
        Some((bins, self.intermediate_rate, self.zoom_generation))
    }

    fn new(rate: f64, channel: &ChannelConfig) -> Self {
        let target = if channel.iq {
            channel.bandwidth_hz.max(250_000.0)
        } else {
            (channel.bandwidth_hz * 4.0).max(60_000.0)
        };
        let decim = choose_decimation(rate, target);
        let factors = stage_factors(decim);
        let mut stages = Vec::new();
        let mut stage_rate = rate;
        // SSB/DSB signals sit on one side of (or both sides of) the VFO
        // carrier, so the channel passband spans ±bandwidth rather than
        // ±bandwidth/2 like a symmetric FM/AM channel.
        let pass = if channel.ssb.is_some() {
            channel.bandwidth_hz * 1.15
        } else {
            channel.bandwidth_hz / 2.0 * 1.15
        };
        for f in factors {
            // With decim == 1 the stage is not anti-aliasing anything: it
            // degenerates to a long full-rate channel filter.  For wideband
            // IQ modes (DVB-T/T2 8 MHz, DAB, ADS-B) that meant a ~111-tap
            // complex FIR convolved at every input sample (over 1 G MAC/s at
            // 10 MS/s).  The IQ decoders resample/filter their own occupied
            // band, so skip this stage entirely.
            if !(channel.iq && f == 1) {
                stages.push(ComplexDecimator::design(stage_rate, f, pass));
            }
            stage_rate /= f as f64;
        }
        let intermediate_rate = rate / decim as f64;
        let snr_chunk = if channel.iq && intermediate_rate > 200_000.0 {
            ((intermediate_rate / 50.0) as usize).max(512)
        } else {
            512
        };
        let channel_filter = if channel.iq {
            None
        } else {
            channel_selectivity_filter(intermediate_rate, pass)
        };
        let rds =
            (channel.wfm && !channel.am && channel.ssb.is_none() && intermediate_rate >= 120_000.0)
                .then(|| {
                    const RDS_RATE: f64 = 192_000.0;
                    let rds_cutoff = 60_000.0f64.min(intermediate_rate * 0.45);
                    WfmRds {
                        lp1: Biquad::lowpass(intermediate_rate, rds_cutoff, 0.707),
                        lp2: Biquad::lowpass(intermediate_rate, rds_cutoff, 0.707),
                        resampler: CubicResampler::new(intermediate_rate, RDS_RATE),
                        filtered: Vec::new(),
                        resampled: Vec::new(),
                        stream: RdsStreamDecoder::new(RDS_RATE),
                    }
                });
        let stereo =
            (channel.wfm && !channel.am && channel.ssb.is_none() && intermediate_rate >= 120_000.0)
                .then(|| {
                    WfmStereo::new(
                        intermediate_rate,
                        channel.deemphasis.then_some(channel.deemphasis_us),
                        channel.audio_filter_hz,
                        channel.force_mono,
                    )
                });
        let mut planner = FftPlanner::<f32>::new();
        let snr_fft = planner.plan_fft_forward(512);
        let snr_window = hann_window(512);
        let cg = snr_window.iter().sum::<f32>() / 512.0;
        let sum_w2 = snr_window
            .iter()
            .map(|w| (*w as f64) * (*w as f64))
            .sum::<f64>();
        // Normalized FFT bin power divided by true power for white noise.
        // With the complex full-scale scale 1/(N·cg) this is the Hann
        // equivalent-noise-bandwidth factor (1.5), not 6.
        let bin_power_scale = sum_w2 / (512.0 * (cg as f64) * (cg as f64));
        Self {
            stages,
            channel_filter,
            intermediate_rate,
            zoom: ZoomAnalyzer::new(intermediate_rate),
            zoom_generation: 0,
            nco: Nco::new(channel.offset_hz, rate),
            fm: FmDemod::new(intermediate_rate),
            am: AmDemod::new(intermediate_rate),
            ssb: channel
                .ssb
                .map(|side| SsbDemod::new(side, intermediate_rate)),
            agc: (channel.analog && (channel.am || channel.ssb.is_some()))
                .then(|| AudioAgc::new(AUDIO_RATE)),
            signal_level_db: f32::NEG_INFINITY,
            agc_snr: f32::NEG_INFINITY,
            agc_gate: false,
            agc_hold: 0,
            filter1: Biquad::lowpass(intermediate_rate, channel.audio_filter_hz, 0.707),
            filter2: Biquad::lowpass(intermediate_rate, channel.audio_filter_hz, 0.707),
            deemphasis: channel
                .deemphasis
                .then(|| Deemphasis::new(channel.deemphasis_us.max(0.0) * 1e-6, intermediate_rate)),
            resampler: CubicResampler::new(intermediate_rate, AUDIO_RATE),
            mixed: Vec::new(),
            stage_a: Vec::new(),
            raw: Vec::new(),
            filtered: Vec::new(),
            snr_buf: Vec::with_capacity(snr_chunk.max(512)),
            snr_block: Vec::with_capacity(512),
            snr_chunk,
            snr_fft,
            snr_scratch: vec![Complex::new(0.0, 0.0); 512],
            snr_window,
            stats: None,
            acc_snr: 0.0,
            acc_noise_per_bin: 0.0,
            acc_noise_power: 0.0,
            acc_channel_power: 0.0,
            acc_offset: 0.0,
            acc_blocks: 0,
            noise_baseline_db: None,
            bin_power_scale,
            peak_raw: 0.0,
            rds,
            rds_pending: None,
            stereo,
            stereo_pending: None,
            stereo_spare: None,
            pilot_ratio_pending: None,
        }
    }

    fn process(
        &mut self,
        iq: &[Complex32],
        channel: &ChannelConfig,
        audio_out: &mut Vec<f32>,
        iq_out: &mut Vec<(f32, f32)>,
    ) {
        // Wideband IQ channels centred on the VFO with no decimation stages
        // need neither mixing nor an intermediate Complex buffer; publish
        // the IQ directly (this is the DVB-T/T2 and other IQ-decoder path).
        if channel.iq && self.stages.is_empty() && self.channel_filter.is_none() {
            iq_out.clear();
            iq_out.reserve(iq.len());
            let copy_pairs = |src: &[Complex32], dst: &mut Vec<(f32, f32)>| {
                dst.clear();
                dst.reserve(src.len());
                let dp = dst.as_mut_ptr();
                // SAFETY: `src.len()` pairs were reserved and every slot is
                // written before set_len.
                unsafe {
                    for (i, z) in src.iter().enumerate() {
                        dp.add(i).write((z.re, z.im));
                    }
                    dst.set_len(src.len());
                }
            };
            if channel.offset_hz == 0.0 {
                copy_pairs(iq, iq_out);
                self.feed_snr(iq, channel);
                self.zoom.feed(iq);
            } else {
                self.nco.mix_slice(iq, &mut self.mixed);
                let mixed = std::mem::take(&mut self.mixed);
                copy_pairs(&mixed, iq_out);
                self.feed_snr(&mixed, channel);
                self.zoom.feed(&mixed);
                self.mixed = mixed;
            }
            self.finalize_stats();
            return;
        }
        // Mix the VFO to baseband.  Reuse two buffers across all stages so
        // the hot path never allocates.
        self.nco.mix_slice(iq, &mut self.mixed);
        let mut cur = std::mem::take(&mut self.mixed);
        let mut next = std::mem::take(&mut self.stage_a);
        for stage in &mut self.stages {
            next.clear();
            stage.process(&cur, &mut next);
            std::mem::swap(&mut cur, &mut next);
        }
        // High-resolution zoom spectrum from the pre-selectivity channel
        // baseband so the RF scope shows the actual signal across the filter
        // envelope without the channel filter's roll-off colouring it.
        self.zoom.feed(&cur);
        if let Some(filter) = self.channel_filter.as_mut() {
            next.clear();
            filter.process(&cur, &mut next);
            std::mem::swap(&mut cur, &mut next);
        }
        let decimated = &cur;

        if channel.iq {
            iq_out.clear();
            iq_out.reserve(decimated.len());
            for z in decimated.iter() {
                iq_out.push((z.re, z.im));
            }
            self.feed_snr(decimated, channel);
            self.finalize_stats();
            self.stage_a = cur;
            self.mixed = next;
            return;
        }

        self.raw.clear();
        if let Some(ssb) = self.ssb.as_mut() {
            ssb.process(decimated, &mut self.raw);
        } else if channel.am {
            self.am.process(decimated, &mut self.raw);
        } else {
            self.fm.process(decimated, &mut self.raw);
        }
        if let Some(stereo) = self.stereo.as_mut() {
            // Detect a silent input block from the decimated IQ itself:
            // FmDemod preserves timing even through zero samples, so output
            // length can no longer signal silence.  Only WFM stereo needs
            // this scan; other modes skip iterating the decimated block.
            let active_samples = decimated.iter().filter(|z| z.norm_sqr() > 1e-12).count();
            let mostly_silent = decimated.is_empty() || active_samples * 2 < decimated.len();
            let (mut left, mut right) = self
                .stereo_pending
                .take()
                .or_else(|| self.stereo_spare.take())
                .unwrap_or_default();
            left.clear();
            right.clear();
            if mostly_silent {
                // A silent block must release the pilot lock rather than
                // holding the last state indefinitely.
                stereo.decoder.reset_pilot();
                self.pilot_ratio_pending = Some(0.0);
            } else {
                stereo.process(&self.raw, &mut left, &mut right);
                self.pilot_ratio_pending = Some(stereo.decoder.pilot_ratio());
            }
            self.stereo_pending = Some((left, right));
        }
        if let Some(rds) = self.rds.as_mut() {
            rds.filtered.clear();
            rds.filtered.reserve(self.raw.len());
            for &s in &self.raw {
                let y = rds.lp1.process(s);
                rds.filtered.push(rds.lp2.process(y));
            }
            rds.resampled.clear();
            rds.resampler.process(&rds.filtered, &mut rds.resampled);
            let _ = rds.stream.push(&rds.resampled);
            if let Some(data) = rds.stream.take_update() {
                self.rds_pending = Some(data);
            }
        }
        let mut peak = 0.0f32;
        self.filtered.clear();
        self.filtered.reserve(self.raw.len());
        for &s in &self.raw {
            peak = peak.max(s.abs());
            let mut y = self.filter1.process(s);
            y = self.filter2.process(y);
            if let Some(d) = self.deemphasis.as_mut() {
                y = d.process(y);
            }
            if channel.wfm {
                y *= WFM_MONITOR_GAIN;
            }
            self.filtered.push(y);
        }
        self.peak_raw = self.peak_raw.max(peak);
        audio_out.clear();
        self.resampler.process(&self.filtered, audio_out);
        if self.agc.is_some() {
            // Amplitude-demodulated voice is normalised only while a carrier
            // is present.  Raw per-block SNR estimates scatter by several dB
            // on noise alone, so smooth them on the audio timeline and apply
            // hysteresis before opening the gate; otherwise a weak SSB/AM
            // signal or even noise spikes toggle the AGC and its gain jumps
            // between boosted and unity.  The hold bridges speech pauses and
            // SSB syllable gaps.
            let audio_s = audio_out.len() as f32 / AUDIO_RATE as f32;
            if audio_s > 0.0 && self.signal_level_db.is_finite() {
                if self.agc_snr.is_finite() {
                    let alpha = 1.0 - (-(audio_s / ANALOG_AGC_SNR_TAU_S)).exp();
                    self.agc_snr += alpha * (self.signal_level_db - self.agc_snr);
                } else {
                    self.agc_snr = self.signal_level_db;
                }
                if self.agc_snr > ANALOG_AGC_GATE_DB {
                    self.agc_gate = true;
                } else if self.agc_snr < ANALOG_AGC_RELEASE_DB {
                    self.agc_gate = false;
                }
            }
            // Only refresh the hold while the carrier is actually above the
            // release floor: the smoothed gate alone would keep extending the
            // hold while it slowly decays after the signal stops.
            if self.agc_gate && self.signal_level_db > ANALOG_AGC_RELEASE_DB {
                self.agc_hold = ANALOG_AGC_HOLD_SAMPLES;
            }
            let signal = channel.audio_agc && self.agc_hold > 0;
            self.agc_hold = self.agc_hold.saturating_sub(audio_out.len());
            if let Some(agc) = self.agc.as_mut() {
                agc.set_target_peak(channel.agc_target.clamp(0.05, 0.6));
                agc.process(audio_out, signal);
            }
        }

        self.feed_snr(decimated, channel);
        self.finalize_stats();
        self.stage_a = cur;
        self.mixed = next;
    }

    /// Collapse all estimator blocks completed during this process call into
    /// one stats update.  Peak deviation must cover the whole call: resetting
    /// it per 512-sample block left only the last (usually zero-peak) block in
    /// `stats`, which made the deviation readout spike and decay to zero.
    fn finalize_stats(&mut self) {
        if self.acc_blocks == 0 {
            return;
        }
        let blocks = self.acc_blocks as f64;
        let snr = (self.acc_snr / blocks) as f32;
        let noise_per_bin = (self.acc_noise_per_bin / blocks).max(1e-20);
        let noise_per_bin_db = (10.0 * noise_per_bin.log10()) as f32;
        let noise_total_db = (10.0 * (self.acc_noise_power / blocks).max(1e-20).log10()) as f32;
        let channel_power = 10.0 * (self.acc_channel_power / blocks).max(1e-20).log10() as f32;
        let deviation = self.peak_raw * self.intermediate_rate as f32 / 2.0;
        self.signal_level_db = channel_power - noise_total_db;
        self.stats = Some(ChannelStats {
            snr_db: snr,
            offset_hz: self.acc_offset,
            noise_per_bin_db,
            noise_total_db,
            deviation_hz: deviation,
            channel_power_db: channel_power,
        });
        self.acc_blocks = 0;
        self.acc_snr = 0.0;
        self.acc_noise_per_bin = 0.0;
        self.acc_noise_power = 0.0;
        self.acc_channel_power = 0.0;
        self.peak_raw = 0.0;
    }

    /// Queue decimated samples for SNR estimation.  Runs one 512-point FFT
    /// per `snr_chunk` samples using a reusable block buffer (no per-block
    /// allocation).  For wideband IQ channels `snr_chunk` is sized for ~50
    /// updates per second instead of one every 512 samples.
    fn feed_snr(&mut self, decimated: &[Complex32], channel: &ChannelConfig) {
        self.snr_buf.extend_from_slice(decimated);
        let chunk = self.snr_chunk.max(512);
        while self.snr_buf.len() >= chunk {
            self.snr_block.clear();
            self.snr_block.extend_from_slice(&self.snr_buf[..512]);
            self.snr_buf.drain(..chunk);
            let block = std::mem::take(&mut self.snr_block);
            self.estimate(&block, channel);
            self.snr_block = block;
        }
    }

    fn estimate(&mut self, iq: &[Complex32], channel: &ChannelConfig) {
        const N: usize = 512;
        for (i, &sample) in iq.iter().take(N).enumerate() {
            self.snr_scratch[i] = Complex::new(
                sample.re * self.snr_window[i],
                sample.im * self.snr_window[i],
            );
        }
        self.snr_fft.process(&mut self.snr_scratch);
        let cg = self.snr_window.iter().sum::<f32>() / N as f32;
        let scale = 1.0 / (N as f32 * cg.max(1e-6));
        let scale2 = scale * scale;
        let mut powers = [0.0f32; N];
        for (power, spectrum_bin) in powers.iter_mut().zip(&self.snr_scratch) {
            *power = spectrum_bin.norm_sqr() * scale2;
        }
        let bin_hz = self.intermediate_rate / N as f64;
        let half_bins = (channel.bandwidth_hz / 2.0 / bin_hz).clamp(4.0, 255.0) as usize;
        // SSB channels occupy one side of the VFO carrier: USB audio lies in
        // the positive baseband bins up to `bandwidth_hz`, LSB in the negative
        // bins, and DSB spans both.  Using the symmetric ±bandwidth/2 window
        // here previously discarded the upper half of a 3 kHz USB signal.
        let side_bins = (channel.bandwidth_hz / bin_hz).clamp(4.0, 255.0) as usize;
        let in_band_bin = |signed: isize| -> bool {
            match channel.ssb {
                Some(SsbSide::Usb) => signed > 0 && signed as usize <= side_bins,
                Some(SsbSide::Lsb) => signed < 0 && (-signed) as usize <= side_bins,
                Some(SsbSide::Dsb) => {
                    let mag = signed.unsigned_abs();
                    mag >= 1 && mag <= side_bins
                }
                None => {
                    let mag = signed.unsigned_abs();
                    // An analogue AM carrier sits at the channel VFO (DC).
                    // Include the near-DC bins so signal-level metrics and
                    // the voice AGC carrier gate follow the carrier rather
                    // than only the modulation sidebands.
                    let low = if channel.am && channel.analog { 0 } else { 3 };
                    mag >= low && mag <= half_bins
                }
            }
        };

        // Estimate the noise floor from the *in-band* spectrum, using the
        // median bin power.  The channel decimator has already filtered the
        // signal, so bins outside the passband sit in the filter stopband;
        // using them under-estimated noise and inflated SNR on noise alone.
        // The median is robust to a narrowband carrier occupying a few bins.
        let mut in_band = [0.0f32; N];
        let mut in_band_count = 0usize;
        let mut in_band_power = 0.0f64;
        for (k, &power) in powers.iter().enumerate() {
            let signed = signed_bin(k, N);
            if in_band_bin(signed) {
                in_band[in_band_count] = power;
                in_band_count += 1;
                in_band_power += power as f64;
            }
        }
        let mut fallback_noise_per_bin = 1e-20f64;
        if in_band_count > 0 {
            in_band[..in_band_count].sort_by(|a, b| a.total_cmp(b));
            let median = if in_band_count.is_multiple_of(2) {
                (in_band[in_band_count / 2 - 1] + in_band[in_band_count / 2]) as f64 * 0.5
            } else {
                in_band[in_band_count / 2] as f64
            };
            // For white Gaussian noise each FFT bin power is exponentially
            // distributed: median = ln(2) * mean.
            fallback_noise_per_bin = (median / std::f64::consts::LN_2).max(1e-20);
        }
        // Wideband channels whose passband fills most of the sampled band
        // (DVB-T/T2 8 MHz at 10 MS/s, DAB at 2.4 MS/s) cannot use the in-band
        // median as a noise estimate: a flat OFDM spectrum has almost the same
        // median as mean, so SNR collapsed to ~0 dB.  When guard bands exist
        // inside Nyquist, take the noise floor from those out-of-band bins.
        let mut guard_noise_per_bin: Option<f64> = None;
        if channel.bandwidth_hz >= self.intermediate_rate * 0.65 {
            let mut guard = [0.0f32; N];
            let mut guard_count = 0usize;
            for (k, &power) in powers.iter().enumerate() {
                let mag = signed_bin(k, N).unsigned_abs();
                if mag > half_bins && mag <= N / 2 {
                    guard[guard_count] = power;
                    guard_count += 1;
                }
            }
            if guard_count >= 8 {
                guard[..guard_count].sort_by(|a, b| a.total_cmp(b));
                let median = if guard_count.is_multiple_of(2) {
                    (guard[guard_count / 2 - 1] + guard[guard_count / 2]) as f64 * 0.5
                } else {
                    guard[guard_count / 2] as f64
                };
                guard_noise_per_bin = Some((median / std::f64::consts::LN_2).max(1e-20));
            }
        }
        // Prefer the local wideband noise floor: when a wideband signal (e.g.
        // WFM broadcast) fills most of the channel, the in-band median is the
        // signal's own spectrum rather than noise.
        let noise_per_bin = match self.noise_baseline_db {
            Some(db) => 10.0f64.powf(db as f64 / 10.0).max(1e-20),
            None => guard_noise_per_bin.unwrap_or(fallback_noise_per_bin),
        };

        let mut peak_power = 0.0f32;
        let mut peak_signed = 0isize;
        for (k, &power) in powers.iter().enumerate() {
            let signed = signed_bin(k, N);
            if in_band_bin(signed) && power > peak_power {
                peak_power = power;
                peak_signed = signed;
            }
        }
        // The peak is the maximum of K noise-like bins, which by itself reads
        // several dB high even on pure noise.  Correct for that selection bias
        // (expected maximum of K exponential samples is H_K times the mean).
        let k = in_band_count.max(1) as f64;
        let harmonic = k.ln() + std::f64::consts::EULER_GAMMA + 0.5 / k;
        let snr =
            10.0 * ((peak_power as f64 / (noise_per_bin * harmonic).max(1e-20)).max(1e-9)).log10();
        let offset = peak_signed as f32 * bin_hz as f32;
        let bins_in_band = in_band_count as f64;
        // In-band power from the same bins, not total decimated power: the
        // channel decimator's transition skirt passes noise well outside the
        // nominal channel bandwidth, which would otherwise make the squelch
        // gate open on noise alone.
        let block_power = (in_band_power / self.bin_power_scale).max(1e-20);
        self.acc_snr += snr;
        self.acc_noise_per_bin += noise_per_bin;
        self.acc_noise_power += noise_per_bin / self.bin_power_scale * bins_in_band;
        self.acc_channel_power += block_power;
        self.acc_offset = offset;
        self.acc_blocks += 1;
    }

    fn take_stats(&mut self) -> Option<ChannelStats> {
        self.stats.take()
    }

    fn take_rds(&mut self) -> Option<RdsData> {
        self.rds_pending.take()
    }

    fn reset_rds(&mut self) {
        self.rds_pending = None;
        if let Some(rds) = self.rds.as_mut() {
            rds.filtered.clear();
            rds.resampled.clear();
            rds.stream.reset();
        }
    }

    fn flush_rds(&mut self) -> Option<RdsData> {
        if let Some(rds) = self.rds.as_mut() {
            let groups = rds.stream.flush();
            if !groups.is_empty() {
                self.rds_pending = Some(rds.stream.data());
            }
        }
        self.rds_pending.take()
    }

    fn take_stereo(&mut self) -> Option<(Vec<f32>, Vec<f32>)> {
        self.stereo_pending.take()
    }

    fn recycle_stereo(&mut self, left: Vec<f32>, right: Vec<f32>) {
        self.stereo_spare = Some((left, right));
    }

    fn take_pilot_ratio(&mut self) -> Option<f32> {
        self.pilot_ratio_pending.take()
    }
}

/// Stereo variant of [`limit_mix`]: one shared gain keeps the L/R balance
/// intact while preventing either channel from clipping.
fn limit_stereo_mix(left: &mut [f32], right: &mut [f32], gain: &mut f32) {
    let peak = left
        .iter()
        .chain(right.iter())
        .fold(0.0f32, |peak, sample| peak.max(sample.abs()));
    if peak > 0.9 {
        *gain = (*gain).min(0.9 / peak);
    } else {
        *gain = (*gain * 1.02 + 0.001).min(1.0);
    }
    if *gain < 1.0 {
        for sample in left.iter_mut().chain(right.iter_mut()) {
            *sample *= *gain;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zoom_analyzer_resolves_narrow_channel_tone() {
        use std::f32::consts::TAU;
        let rate = 50_000.0f64;
        let mut zoom = ZoomAnalyzer::new(rate);
        zoom.configure(rate, 35.0, 1.0);
        let tone_hz = 5_000.0f64;
        let input: Vec<Complex32> = (0..ZOOM_FFT_SIZE)
            .map(|n| {
                let phase = TAU * tone_hz as f32 * n as f32 / rate as f32;
                Complex32::new(0.5 * phase.cos(), 0.5 * phase.sin())
            })
            .collect();
        zoom.feed(&input);
        let bins = zoom.take().expect("zoom row");
        assert_eq!(bins.len(), ZOOM_FFT_SIZE);
        let (peak_i, peak_db) = bins
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1))
            .map(|(i, &db)| (i, db))
            .unwrap();
        let expected = ZOOM_FFT_SIZE / 2 + (tone_hz / rate * ZOOM_FFT_SIZE as f64).round() as usize;
        assert!(
            peak_i.abs_diff(expected) <= 1,
            "peak bin {peak_i} expected {expected}"
        );
        assert!(
            (peak_db - (-6.0)).abs() < 2.0,
            "tone level {peak_db:.1} dBFS"
        );
        // Far-away bins are far below the tone (Hann sidelobes included).
        let far = bins[(expected + 400).min(ZOOM_FFT_SIZE - 1)];
        assert!(far < peak_db - 40.0, "far bin {far:.1} dB");
    }

    #[test]
    fn stereo_monitor_limiter_prevents_clipping_and_preserves_balance() {
        let mut gain = 1.0;
        let mut left = [2.0f32, -1.8, 0.5];
        let mut right = [-1.0f32, 0.2, 0.3];
        limit_stereo_mix(&mut left, &mut right, &mut gain);
        assert!(gain < 0.5, "gain {gain}");
        assert!(
            left.iter()
                .chain(&right)
                .all(|sample| sample.abs() <= 0.9 + 1e-6)
        );
        assert!(
            (left[0] / right[0] + 2.0).abs() < 1e-5,
            "L/R balance changed"
        );

        // Enormous sums are brought under full scale too.
        let mut gain = 1.0;
        let mut left = [50.0f32; 4];
        let mut right = [-25.0f32; 4];
        limit_stereo_mix(&mut left, &mut right, &mut gain);
        assert!(gain > 0.0);
        assert!(
            left.iter()
                .chain(&right)
                .all(|sample| sample.abs() <= 0.9 + 1e-3)
        );

        // Quiet blocks recover slowly towards unity, never past it.
        for _ in 0..2_000 {
            let mut left = [0.05f32];
            let mut right = [0.05f32];
            limit_stereo_mix(&mut left, &mut right, &mut gain);
        }
        assert!(gain > 0.99 && gain <= 1.0, "gain {gain}");
    }

    #[test]
    fn stereo_monitor_limiter_leaves_normal_levels_alone() {
        let mut gain = 1.0;
        let mut left = [0.4f32, -0.5, 0.2];
        let mut right = [0.1f32, -0.2, 0.3];
        limit_stereo_mix(&mut left, &mut right, &mut gain);
        assert_eq!(gain, 1.0);
        assert_eq!(left, [0.4, -0.5, 0.2]);
        assert_eq!(right, [0.1, -0.2, 0.3]);
    }

    fn fm_signal(
        rate: f64,
        deviation_hz: f64,
        mod_hz: f64,
        n: usize,
        amplitude: f32,
    ) -> Vec<Complex32> {
        let mut phase = 0.0f64;
        (0..n)
            .map(|i| {
                let modulator = (2.0 * std::f64::consts::PI * mod_hz * i as f64 / rate).sin();
                phase += 2.0 * std::f64::consts::PI * deviation_hz * modulator / rate;
                Complex32::new(
                    amplitude * phase.cos() as f32,
                    amplitude * phase.sin() as f32,
                )
            })
            .collect()
    }

    fn noise(n: usize, amplitude: f32) -> Vec<Complex32> {
        let mut state = 0x1234_5678u32;
        let mut next = || {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            (state as f32 / u32::MAX as f32 - 0.5) * amplitude
        };
        (0..n).map(|_| Complex32::new(next(), next())).collect()
    }

    #[test]
    fn spectrum_uses_full_scale_complex_dbfs() {
        let n = 1024usize;
        let rate = 48_000.0;
        let mut analyzer = SpectrumAnalyzer::new(n);
        let window = hann_window(n);
        let iq: Vec<Complex32> = (0..n)
            .map(|i| {
                let phase = 2.0 * std::f32::consts::PI * 3_000.0 * i as f32 / rate as f32;
                Complex32::new(phase.cos(), phase.sin())
            })
            .collect();
        let frame = analyzer.analyse(&iq, &window, rate, 1.0);
        let peak = frame
            .smoothed_db
            .iter()
            .copied()
            .fold(f32::NEG_INFINITY, f32::max);
        assert!(
            peak.abs() < 0.5,
            "full-scale complex tone should read ~0 dBFS, got {peak:.2}"
        );
        let channel = ChannelConfig::default();
        let plan = ChannelPlan::new(rate, &channel);
        assert!(
            (plan.bin_power_scale - 1.5).abs() < 0.01,
            "Hann noise power scale {}",
            plan.bin_power_scale
        );
    }

    #[test]
    fn spectrum_analyzer_separates_raw_and_smoothed_bins() {
        let n = 1024usize;
        let rate = 48_000.0;
        let mut analyzer = SpectrumAnalyzer::new(n);
        let window = hann_window(n);
        let tone: Vec<Complex32> = (0..n)
            .map(|i| {
                let phase = 2.0 * std::f32::consts::PI * 3_000.0 * i as f32 / rate as f32;
                Complex32::new(phase.cos(), phase.sin())
            })
            .collect();
        let first = analyzer.analyse(&tone, &window, rate, 0.30);
        let peak_bin = first
            .raw_db
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1))
            .map(|(i, _)| i)
            .unwrap();
        assert!(first.raw_db[peak_bin] > -1.0, "tone missing from raw frame");
        assert!(first.smoothed_db[peak_bin] > -1.0);
        // A silent frame must drop the raw bin immediately while the 0.30 EMA
        // trace still remembers the previous frame's power.
        let silent = vec![Complex32::new(0.0, 0.0); n];
        let second = analyzer.analyse(&silent, &window, rate, 0.30);
        assert!(second.raw_db[peak_bin] < -100.0);
        assert!(
            second.smoothed_db[peak_bin] > -10.0,
            "smoothed {}",
            second.smoothed_db[peak_bin]
        );
        let mut peaks = vec![-160.0f32; n];
        accumulate_peak_bins(&mut peaks, &first.raw_db);
        accumulate_peak_bins(&mut peaks, &second.raw_db);
        assert!(peaks[peak_bin] > -1.0, "peak hold lost transient tone");
    }

    /// A 4 MS/s WFM channel with realistic noise must report ~75-100 kHz
    /// deviation from the first stats update onward: the filter warm-up and
    /// amplitude fades must not inject ±400 kHz phase spikes.
    #[test]
    fn wfm_deviation_has_no_startup_or_fade_spikes() {
        let rate = 4_000_000.0;
        let channel = ChannelConfig {
            offset_hz: 0.0,
            bandwidth_hz: 200_000.0,
            audio_filter_hz: 15_000.0,
            analog: true,
            wfm: true,
            ..ChannelConfig::default()
        };
        let mut plan = ChannelPlan::new(rate, &channel);
        let mut data = fm_signal(rate, 75_000.0, 1_000.0, 1_000_000, 0.5);
        let n = noise(1_000_000, 0.2);
        for (a, b) in data.iter_mut().zip(n) {
            *a += b;
        }
        let mut audio = Vec::new();
        let mut devs = Vec::new();
        for chunk in data.chunks(65_536) {
            plan.process(chunk, &channel, &mut audio, &mut Vec::new());
            if let Some(stats) = plan.take_stats() {
                devs.push(stats.deviation_hz);
            }
        }
        assert!(devs.len() > 5);
        for (index, dev) in devs.iter().enumerate() {
            assert!(
                *dev > 50_000.0 && *dev < 130_000.0,
                "unexpected deviation {dev:.0} Hz at update {index}"
            );
        }
    }

    /// Peak deviation must cover every 512-sample estimator block in a
    /// process call, not just the last block (which saw `peak_raw` already
    /// reset to zero).
    #[test]
    fn deviation_keeps_peak_across_multiple_estimator_blocks() {
        let rate = 240_000.0;
        let channel = ChannelConfig {
            offset_hz: 0.0,
            bandwidth_hz: 12_500.0,
            audio_filter_hz: 4_500.0,
            ..ChannelConfig::default()
        };
        let mut plan = ChannelPlan::new(rate, &channel);
        // 120k input at 240k/s decimates to 30k samples: ~58 estimator blocks
        // inside one process() call.
        let data = fm_signal(rate, 2_500.0, 1_000.0, 120_000, 0.5);
        let mut audio = Vec::new();
        // Let the decimation filter fill before measuring (its startup
        // transient has near-zero amplitude and arbitrary phase).
        plan.process(&data[..4_096], &channel, &mut audio, &mut Vec::new());
        let _ = plan.take_stats();
        plan.process(&data[4_096..], &channel, &mut audio, &mut Vec::new());
        let stats = plan.take_stats().expect("stats");
        assert!(
            (stats.deviation_hz - 2_500.0).abs() < 500.0,
            "expected ~2500 Hz peak deviation, got {:.0} Hz",
            stats.deviation_hz
        );
    }

    #[test]
    fn smoother_rejects_single_spike_and_respects_time_constant() {
        let mut s = Smoother::new(5);
        for _ in 0..5 {
            s.push(10.0, 0.02, 0.5);
        }
        assert!((s.value - 10.0).abs() < 1e-6);
        // A single outlier is rejected by the median prefilter.
        s.push(1_000.0, 0.02, 0.5);
        assert!((s.value - 10.0).abs() < 1e-6);
        // A sustained step moves smoothly: one 50 ms update with tau 0.5 s
        // changes by 1 - exp(-0.1) ≈ 9.5% of the step.
        let mut e = Smoother::new(1);
        e.push(0.0, 0.05, 0.5);
        let value = e.push(10.0, 0.05, 0.5);
        let expected = 10.0 * (1.0 - (-0.05f32 / 0.5).exp());
        assert!(
            (value - expected).abs() < 1e-4,
            "value {value}, expected {expected}"
        );
        // Longer dt covers more of the step; non-finite samples are ignored.
        let mut e = Smoother::new(1);
        e.push(0.0, 0.05, 0.5);
        let fast = e.push(10.0, 0.5, 0.5);
        assert!(fast > 5.0);
        assert!((e.push(f32::NAN, 0.05, 0.5) - fast).abs() < 1e-6);
    }

    /// Noise-only in-channel SNR must read ~0 dB with the true power scale,
    /// and an external wideband noise baseline must override the in-band
    /// median estimate.
    #[test]
    fn wideband_ofdm_snr_uses_guard_band_noise_floor() {
        // 8 MHz channel in a 10 MS/s-equivalent (0.8 ratio) sampled band: the
        // in-band spectrum is flat like noise, so the estimator must take its
        // noise floor from the guard bins above the passband instead of
        // reporting ~0 dB.
        let rate = 1_000_000.0f64;
        let channel = ChannelConfig {
            id: 1,
            offset_hz: 0.0,
            bandwidth_hz: 800_000.0,
            iq: true,
            monitor_squelch: false,
            ..ChannelConfig::default()
        };
        let n = 200_000usize;
        // 16 tones spread inside +/-300 kHz: total signal power ~6.4e-3.
        let tones = 16usize;
        let amp = 0.02f64;
        let mut steps = Vec::with_capacity(tones);
        let mut rot: Vec<(f64, f64)> = Vec::with_capacity(tones);
        for t in 0..tones {
            let f = -280_000.0 + 560_000.0 * t as f64 / (tones - 1) as f64;
            let w = std::f64::consts::TAU * f / rate;
            steps.push((w.cos(), w.sin()));
            rot.push((1.0, 0.0));
        }
        let mut state = 0x1234_5678u32;
        let mut next = || {
            state = state.wrapping_mul(1664525).wrapping_add(1013904223);
            (state >> 8) as f32 / (1u32 << 24) as f32 - 0.5
        };
        let mut iq = Vec::with_capacity(n);
        let noise = 0.002f64;
        for _ in 0..n {
            let mut re = 0.0;
            let mut im = 0.0;
            for t in 0..tones {
                let (c, s) = rot[t];
                re += c * amp;
                im += s * amp;
                let (cd, sd) = steps[t];
                rot[t] = (c * cd - s * sd, s * cd + c * sd);
            }
            iq.push(Complex32::new(
                (re + next() as f64 * 2.0 * noise) as f32,
                (im + next() as f64 * 2.0 * noise) as f32,
            ));
        }
        let mut plan = ChannelPlan::new(rate, &channel);
        let mut audio = Vec::new();
        let mut iq_out = Vec::new();
        for chunk in iq.chunks(50_000) {
            plan.process(chunk, &channel, &mut audio, &mut iq_out);
        }
        let stats = plan.take_stats().expect("stats");
        let in_channel = stats.channel_power_db - stats.noise_total_db;
        assert!(
            in_channel > 20.0 && in_channel < 45.0,
            "expected ~30 dB wideband SNR, got {in_channel:.1} dB (peak-bin {:.1} dB)",
            stats.snr_db
        );
    }

    #[test]
    fn noise_baseline_override_and_in_channel_snr_scale() {
        let rate = 240_000.0;
        let channel = ChannelConfig {
            offset_hz: 0.0,
            bandwidth_hz: 12_500.0,
            audio_filter_hz: 4_500.0,
            ..ChannelConfig::default()
        };
        let data = noise(240_000, 0.5);
        let mut plan = ChannelPlan::new(rate, &channel);
        let mut audio = Vec::new();
        let mut sum = 0.0f64;
        let mut count = 0usize;
        for chunk in data.chunks(8_192) {
            plan.process(chunk, &channel, &mut audio, &mut Vec::new());
            if let Some(stats) = plan.take_stats() {
                sum += (stats.channel_power_db - stats.noise_total_db) as f64;
                count += 1;
            }
        }
        assert!(count > 5, "expected stats, got {count}");
        let mean = sum / count as f64;
        assert!(
            mean.abs() < 1.5,
            "noise-only in-channel SNR should be near 0 dB, got {mean:.2}"
        );

        let mut plan = ChannelPlan::new(rate, &channel);
        plan.set_noise_baseline(Some(-10.0));
        plan.process(&data, &channel, &mut audio, &mut Vec::new());
        let stats = plan.take_stats().expect("stats");
        assert!(
            (stats.noise_per_bin_db + 10.0).abs() < 0.01,
            "baseline override ignored: {}",
            stats.noise_per_bin_db
        );
    }

    /// Local wideband noise estimation must recover the noise floor even when
    /// stations occupy part of the surrounding spectrum.
    #[test]
    fn local_wideband_noise_floor_ignores_stations() {
        let config = Arc::new(RwLock::new(DspConfig::default()));
        let waterfall = Arc::new(Mutex::new(WaterfallStore::new(2048, 512)));
        let mut engine = Engine::new(config, waterfall);
        let n = 4096usize;
        let noise = 1e-5f32;
        let mut state = 0x9E37_79B9u32;
        let mut next = || {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            (state as f64 / u32::MAX as f64).clamp(1e-6, 1.0 - 1e-6)
        };
        engine.spectrum_power = (0..n)
            .map(|i| {
                // Exponential-distributed samples so the lower-half correction
                // is exercised, with stations occupying a quarter of the bins.
                let exp = -(1.0 - next()).ln() as f32;
                let station = if i % 4 == 0 { 1_000.0 } else { 1.0 };
                noise * exp * station
            })
            .collect();
        engine.spectrum_center_hz = 100_000_000.0;
        engine.spectrum_rate = 4_000_000.0;
        let db = engine
            .local_noise_per_display_bin(100_000_000.0, 200_000.0)
            .expect("local noise");
        let expected = 10.0 * noise.log10();
        assert!(
            (db - expected).abs() < 0.6,
            "local noise {db:.2} dB, expected {expected:.2} dB"
        );
    }

    /// Peak-bin SNR must read near 0 dB on white noise alone: the estimator
    /// corrects for the maximum-of-K-bin selection bias and estimates noise
    /// inside the filtered passband rather than in the decimator stopband.
    #[test]
    fn noise_only_snr_is_near_zero_db() {
        let rate = 240_000.0;
        let channel = ChannelConfig {
            offset_hz: 0.0,
            bandwidth_hz: 12_500.0,
            audio_filter_hz: 4_500.0,
            ..ChannelConfig::default()
        };
        let mut plan = ChannelPlan::new(rate, &channel);
        let data = noise(240_000, 0.5);
        let mut audio = Vec::new();
        let mut sum = 0.0f64;
        let mut count = 0usize;
        for chunk in data.chunks(4_096) {
            plan.process(chunk, &channel, &mut audio, &mut Vec::new());
            if let Some(stats) = plan.take_stats() {
                sum += stats.snr_db as f64;
                count += 1;
            }
        }
        assert!(count > 20, "expected plenty of SNR estimates, got {count}");
        let mean = sum / count as f64;
        assert!(
            mean.abs() < 1.0,
            "noise-only SNR should be near 0 dB, got {mean:.2} dB"
        );
    }

    /// USB measures the selected upper sideband only: a positive-frequency
    /// tone must raise in-channel and peak SNR, while an equal negative-side
    /// tone must not be counted as in-band signal.
    #[test]
    fn ssb_usb_snr_measures_upper_sideband() {
        let rate = 240_000.0;
        let channel = ChannelConfig {
            offset_hz: 0.0,
            bandwidth_hz: 3_000.0,
            audio_filter_hz: 3_000.0,
            ssb: Some(SsbSide::Usb),
            ..ChannelConfig::default()
        };
        let measure = |tone_hz: f64| -> (f64, f64) {
            let n = 48_000usize;
            let mut data = noise(n, 0.2);
            if tone_hz != 0.0 {
                for (i, z) in data.iter_mut().enumerate() {
                    let ph = 2.0 * std::f64::consts::PI * tone_hz * i as f64 / rate;
                    z.re += 0.1 * ph.cos() as f32;
                    z.im += 0.1 * ph.sin() as f32;
                }
            }
            let mut plan = ChannelPlan::new(rate, &channel);
            let mut audio = Vec::new();
            let mut in_ch = 0.0f64;
            let mut peak = 0.0f64;
            let mut count = 0usize;
            for (bi, chunk) in data.chunks(4_096).enumerate() {
                plan.process(chunk, &channel, &mut audio, &mut Vec::new());
                if let Some(stats) = plan.take_stats()
                    && bi >= 3
                {
                    in_ch += (stats.channel_power_db - stats.noise_total_db) as f64;
                    peak += stats.snr_db as f64;
                    count += 1;
                }
            }
            assert!(count > 3, "not enough stats");
            (in_ch / count as f64, peak / count as f64)
        };
        let (noise_in, _) = measure(0.0);
        let (usb_in, usb_peak) = measure(2_500.0);
        let (lsb_in, lsb_peak) = measure(-2_500.0);
        assert!(
            noise_in.abs() < 1.0,
            "USB noise-only in-channel SNR {noise_in:.2} dB"
        );
        assert!(
            usb_in > 12.0,
            "positive 2.5 kHz tone should raise USB in-channel SNR: {usb_in:.2} dB"
        );
        assert!(
            lsb_in < 2.0,
            "negative-side tone must not count as USB in-band signal: {lsb_in:.2} dB"
        );
        assert!(
            usb_peak > lsb_peak + 10.0,
            "USB peak-bin SNR should select positive sideband: +2.5k {usb_peak:.1} vs -2.5k {lsb_peak:.1}"
        );
    }

    /// Peak-bin SNR must track carrier-to-noise power linearly (a 6 dB noise
    /// reduction raises it by 6 dB), and a steady tone must beat the noise
    /// floor by the expected order of magnitude.  This pins the estimator's
    /// dB scale against a synthetic signal rather than only the noise null.
    #[test]
    fn tone_peak_snr_tracks_carrier_to_noise_ratio() {
        let rate = 240_000.0;
        let channel = ChannelConfig {
            offset_hz: 0.0,
            bandwidth_hz: 12_500.0,
            audio_filter_hz: 4_500.0,
            ..ChannelConfig::default()
        };
        let tone = 0.5f32;
        let measure = |noise_amp: f32| -> f64 {
            let n = 240_000;
            let mut data = noise(n, noise_amp);
            for (i, z) in data.iter_mut().enumerate() {
                let phase = 2.0 * std::f64::consts::PI * 3_000.0 * i as f64 / rate;
                z.re += tone * phase.cos() as f32;
                z.im += tone * phase.sin() as f32;
            }
            let mut plan = ChannelPlan::new(rate, &channel);
            let mut audio = Vec::new();
            let mut sum = 0.0f64;
            let mut count = 0usize;
            for (i, chunk) in data.chunks(4_096).enumerate() {
                plan.process(chunk, &channel, &mut audio, &mut Vec::new());
                if let Some(stats) = plan.take_stats()
                    && i >= 5
                {
                    sum += stats.snr_db as f64;
                    count += 1;
                }
            }
            assert!(count > 20, "expected plenty of estimates, got {count}");
            sum / count as f64
        };
        let strong = measure(0.10);
        let weak = measure(0.20);
        let expected = 20.0 * (0.20f64 / 0.10).log10();
        assert!(
            (strong - weak - expected).abs() < 1.0,
            "doubling noise should drop SNR by {expected:.1} dB: strong {strong:.1}, weak {weak:.1}"
        );
        // The median in-band noise bin plus peak-selection correction means
        // a strong tone should still read well above the noise null.
        assert!(strong > 20.0, "strong tone SNR only {strong:.1} dB");
    }

    fn am_tone(carrier: f32, rate: f64, n: usize) -> Vec<Complex32> {
        (0..n)
            .map(|i| {
                let m = 0.6 * (2.0 * std::f64::consts::PI * 1_000.0 * i as f64 / rate).sin();
                Complex32::new((carrier as f64 * (1.0 + m)) as f32, 0.0)
            })
            .collect()
    }

    fn am_voice_config() -> DspConfig {
        DspConfig {
            channels: vec![ChannelConfig {
                id: 1,
                offset_hz: 0.0,
                bandwidth_hz: 12_500.0,
                audio_filter_hz: 4_000.0,
                am: true,
                analog: true,
                ..ChannelConfig::default()
            }],
            ..DspConfig::default()
        }
    }

    fn tail_rms(audio: &[f32]) -> f32 {
        let seg = &audio[audio.len() / 2..];
        (seg.iter().map(|v| v * v).sum::<f32>() / seg.len() as f32).sqrt()
    }

    /// Weak-but-clean AM carriers used to arrive far quieter than FM because
    /// the envelope detector output scales with RF amplitude.  The audio AGC
    /// must lift a weak carrier to the same listening level as a strong one.
    #[test]
    fn am_voice_agc_levels_weak_and_strong_carriers() {
        let rate = 240_000.0;
        let n = 240_000;
        let cfg = am_voice_config();
        let weak = demodulate(&am_tone(0.01, rate, n), rate, &cfg);
        let strong = demodulate(&am_tone(1.0, rate, n), rate, &cfg);
        let weak_rms = tail_rms(&weak);
        let strong_rms = tail_rms(&strong);
        assert!(
            weak_rms > 0.08,
            "weak AM carrier is still quiet: RMS {weak_rms:.4}"
        );
        assert!(
            (weak_rms - strong_rms).abs() < 0.05,
            "AM AGC did not level weak {weak_rms:.3} vs strong {strong_rms:.3}"
        );
        // Skip the envelope detector's start-up transient (the first block is
        // also before the carrier gate has seen a noise estimate).
        let start = weak.len() / 4;
        assert!(
            weak[start..]
                .iter()
                .chain(&strong[start..])
                .all(|v| v.abs() <= 0.9 + 1e-3),
            "AM AGC output exceeded the peak guard"
        );
    }

    /// The AGC release hold must advance with audio samples rather than
    /// wall-clock time: file/headless playback processes faster than real
    /// time and still needs the hold to expire after 800 ms of audio.
    #[test]
    fn am_voice_agc_hold_follows_audio_time() {
        let rate = 240_000.0;
        let channel = ChannelConfig {
            id: 1,
            offset_hz: 0.0,
            bandwidth_hz: 12_500.0,
            audio_filter_hz: 4_000.0,
            am: true,
            analog: true,
            ..ChannelConfig::default()
        };
        let mut plan = ChannelPlan::new(rate, &channel);
        let mut audio = Vec::new();
        let block = 24_000usize; // 100 ms at 240 kHz -> ~100 ms of 48 kHz audio
        let tone = am_tone(0.01, rate, block * 8);
        for chunk in tone.chunks(block) {
            plan.process(chunk, &channel, &mut audio, &mut Vec::new());
        }
        let live_gain = plan.agc.as_ref().expect("AM AGC").gain();
        assert!(
            live_gain > 2.0,
            "AGC did not lift weak carrier: {live_gain}"
        );
        let zeros = vec![Complex32::new(0.0, 0.0); block];
        // Ten 100 ms silent blocks = 1 s of audio, processed in well under
        // 800 ms of wall-clock time.
        for _ in 0..10 {
            plan.process(&zeros, &channel, &mut audio, &mut Vec::new());
        }
        let released = plan.agc.as_ref().expect("AM AGC").gain();
        assert!(
            (released - 1.0).abs() < 0.3,
            "AGC hold did not expire on audio time: {released:.2} (from {live_gain:.2})"
        );
    }

    /// The AM carrier is still present while modulation pauses, so the voice
    /// AGC gate must not close during silent gaps and reset the gain.
    #[test]
    fn am_agc_gate_holds_through_modulation_pauses() {
        let rate = 240_000.0;
        let n = (rate * 1.8) as usize;
        let iq: Vec<Complex32> = (0..n)
            .map(|i| {
                let t = i as f64 / rate;
                let gate = if t < 0.5 { 1.0 } else { 0.0 };
                let m = 0.6 * gate * (2.0 * std::f64::consts::PI * 1_000.0 * t).sin();
                Complex32::new((0.01 * (1.0 + m)) as f32, 0.0)
            })
            .collect();
        let channel = ChannelConfig {
            id: 1,
            offset_hz: 0.0,
            bandwidth_hz: 12_500.0,
            audio_filter_hz: 4_000.0,
            am: true,
            analog: true,
            ..ChannelConfig::default()
        };
        let mut plan = ChannelPlan::new(rate, &channel);
        let mut audio = Vec::new();
        let mut gain_during_pause = 0.0f32;
        for (index, chunk) in iq.chunks(24_000).enumerate() {
            plan.process(chunk, &channel, &mut audio, &mut Vec::new());
            if index >= 14 {
                gain_during_pause = plan.agc.as_ref().expect("AM AGC").gain();
            }
        }
        assert!(
            gain_during_pause > 2.0,
            "AM AGC closed during a carrier-only pause: gain {gain_during_pause:.2}"
        );
    }

    #[test]
    fn audio_agc_can_be_disabled_per_channel() {
        let rate = 240_000.0;
        let n = 240_000;
        let channel = ChannelConfig {
            id: 1,
            offset_hz: 0.0,
            bandwidth_hz: 12_500.0,
            audio_filter_hz: 4_000.0,
            am: true,
            analog: true,
            audio_agc: false,
            ..ChannelConfig::default()
        };
        let plan = ChannelPlan::new(rate, &channel);
        let _ = plan;
        let cfg = DspConfig {
            channels: vec![channel],
            ..DspConfig::default()
        };
        let audio = demodulate(&am_tone(0.01, rate, n), rate, &cfg);
        assert!(
            tail_rms(&audio) < 0.03,
            "disabled AM AGC still boosted the audio: {:.3}",
            tail_rms(&audio)
        );
    }

    /// The carrier gate must keep noise-only audio at its natural low level
    /// instead of pumping the noise floor up to the speech target.
    #[test]
    fn am_voice_agc_does_not_boost_noise_without_carrier() {
        let rate = 240_000.0;
        let n = 240_000;
        let audio = demodulate(&noise(n, 0.05), rate, &am_voice_config());
        let rms = tail_rms(&audio);
        assert!(rms < 0.03, "noise-only AM audio was boosted: RMS {rms:.4}");
    }

    fn usb_voice_config() -> ChannelConfig {
        ChannelConfig {
            id: 1,
            offset_hz: 0.0,
            bandwidth_hz: 3_000.0,
            audio_filter_hz: 3_000.0,
            ssb: Some(crate::dsp::filters::SsbSide::Usb),
            analog: true,
            monitor_squelch: true,
            squelch_db: 3.0,
            ..ChannelConfig::default()
        }
    }

    /// Weak SSB tone in the upper sideband plus noise, amplitude-modulated in
    /// speech-like bursts.  The VFO sits on the suppressed carrier, so the USB
    /// signal is the analytic one-sided tone at +1 kHz.
    fn weak_usb_speech(rate: f64, n: usize, tone_amp: f32, noise_amp: f32) -> Vec<Complex32> {
        let mut state = 0x9e37_79b9u32;
        let mut next = || {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            (state as f32 / u32::MAX as f32 - 0.5) * noise_amp
        };
        (0..n)
            .map(|i| {
                let t = i as f64 / rate;
                let envelope = if (t % 1.0) < 0.6 { 1.0 } else { 0.25 };
                let w = 2.0 * std::f64::consts::PI * 1_000.0 * t;
                Complex32::new(
                    tone_amp * envelope * w.cos() as f32 + next(),
                    tone_amp * envelope * w.sin() as f32 + next(),
                )
            })
            .collect()
    }

    /// Raw per-block in-channel SNR scatters by several dB on noise alone.
    /// With the old raw 4 dB gate, noise spikes tripped the AGC for 800 ms and
    /// boosted the noise floor tens of dB before cutting abruptly.
    #[test]
    fn analog_agc_gate_does_not_open_on_noise_alone() {
        let rate = 240_000.0;
        let channel = usb_voice_config();
        let block = 2_048usize;
        let n = (rate * 4.0) as usize;
        let mut plan = ChannelPlan::new(rate, &channel);
        let mut audio = Vec::new();
        let mut iq_out = Vec::new();
        let mut max_gain = 0.0f32;
        for chunk in noise(n, 0.05).chunks(block) {
            plan.process(chunk, &channel, &mut audio, &mut iq_out);
            let gain = plan.agc.as_ref().expect("USB AGC").gain();
            max_gain = max_gain.max(gain);
        }
        assert!(
            max_gain < 2.0,
            "AGC opened on noise alone: peak gain {max_gain:.2}"
        );
    }

    /// A weak-but-readable USB voice (a few dB in-channel SNR) must hold a
    /// steady AGC gain through speech bursts and syllable-rate modulation.
    #[test]
    fn weak_usb_voice_holds_steady_agc_gain() {
        let rate = 240_000.0;
        let channel = usb_voice_config();
        let block = 2_048usize;
        let n = (rate * 4.0) as usize;
        let signal = weak_usb_speech(rate, n, 0.004, 0.05);
        let mut plan = ChannelPlan::new(rate, &channel);
        let mut audio = Vec::new();
        let mut iq_out = Vec::new();
        let mut gains = Vec::new();
        for (i, chunk) in signal.chunks(block).enumerate() {
            plan.process(chunk, &channel, &mut audio, &mut iq_out);
            if i > 250 {
                gains.push(plan.agc.as_ref().expect("USB AGC").gain());
            }
        }
        let min_gain = gains.iter().copied().fold(f32::INFINITY, f32::min);
        let max_gain = gains.iter().copied().fold(0.0f32, f32::max);
        assert!(
            min_gain > 4.0,
            "weak USB AGC collapsed to unity: min gain {min_gain:.2}"
        );
        assert!(
            max_gain / min_gain < 2.0,
            "weak USB AGC gain jumped: {min_gain:.2}..{max_gain:.2}"
        );
    }

    /// The NFM squelch metric is in-channel power minus out-of-band noise: it
    /// must open on a voice-like FM carrier and stay shut on noise alone.
    #[test]
    fn voice_squelch_separates_carrier_from_noise() {
        let rate = 240_000.0;
        let channel = ChannelConfig {
            offset_hz: 0.0,
            bandwidth_hz: 12_500.0,
            audio_filter_hz: 3_000.0,
            deemphasis: true,
            analog: true,
            ..ChannelConfig::default()
        };
        let n = 120_000;
        let mut plan = ChannelPlan::new(rate, &channel);
        let mut audio = Vec::new();
        plan.process(
            &fm_signal(rate, 2_500.0, 1_000.0, n, 0.5),
            &channel,
            &mut audio,
            &mut Vec::new(),
        );
        let stats = plan.take_stats().expect("stats");
        let voice = stats.channel_power_db - stats.noise_total_db;

        let mut plan = ChannelPlan::new(rate, &channel);
        let mut audio = Vec::new();
        plan.process(&noise(n, 0.5), &channel, &mut audio, &mut Vec::new());
        let stats = plan.take_stats().expect("stats");
        let silent = stats.channel_power_db - stats.noise_total_db;

        assert!(
            voice > silent + 10.0,
            "voice squelch metric {voice:.1} dB vs noise {silent:.1} dB"
        );
        assert!(
            voice > channel.squelch_db,
            "voice squelch would not open: {voice:.1} dB < {} dB",
            channel.squelch_db
        );
    }

    #[test]
    fn wfm_channel_plan_decodes_live_rds_metadata() {
        use crate::rds::{OFFSET_A, OFFSET_B, OFFSET_C, OFFSET_D, RdsGroup, encode_block};
        use num_complex::Complex32;

        const RATE: f64 = 1_000_000.0;
        let group = RdsGroup {
            pi: 0xC586,
            block_b: (0 << 12) | (1 << 10) | (10 << 5) | 0x10,
            block_c: (100 << 8) | 101,
            block_d: (u16::from(b'T') << 8) | u16::from(b'E'),
        };
        let blocks = [
            encode_block(group.pi, OFFSET_A),
            encode_block(group.block_b, OFFSET_B),
            encode_block(group.block_c, OFFSET_C),
            encode_block(group.block_d, OFFSET_D),
        ];
        let mut data_bits = vec![1, 0, 1, 1, 0, 1, 0, 0, 1, 0, 1, 1, 0, 0, 1, 0];
        for word in blocks {
            for bit in (0..26).rev() {
                data_bits.push(((word >> bit) & 1) as u8);
            }
        }
        let mut prev = 0u8;
        let mut chips = Vec::new();
        for bit in data_bits {
            prev ^= bit;
            if prev == 1 {
                chips.extend_from_slice(&[1.0f32, -1.0]);
            } else {
                chips.extend_from_slice(&[-1.0f32, 1.0]);
            }
        }
        let n = (RATE * 0.35) as usize;
        let mut iq = Vec::with_capacity(n);
        let mut phase = 0.0f64;
        for i in 0..n {
            let t = i as f64 / RATE;
            let l = 0.30 * (std::f64::consts::TAU * 1_000.0 * t).sin();
            let r = 0.20 * (std::f64::consts::TAU * 400.0 * t + 0.3).sin();
            let pilot = 0.10 * (2.0 * std::f64::consts::PI * 19_000.0 * t).cos();
            let sub = (std::f64::consts::TAU * 38_000.0 * t).cos();
            let chip = ((t - 0.02).max(0.0) * 2_375.0) as usize;
            let chip_value = chips.get(chip).copied().unwrap_or(0.0);
            let rds = 0.12 * chip_value as f64 * (2.0 * std::f64::consts::PI * 57_000.0 * t).cos();
            let mpx = 0.8 * ((l + r) + (l - r) * sub) + pilot + rds;
            phase += 2.0 * std::f64::consts::PI * 75_000.0 * mpx / RATE;
            iq.push(Complex32::new(phase.cos() as f32, phase.sin() as f32));
        }
        let channel = ChannelConfig {
            id: 1,
            offset_hz: 0.0,
            bandwidth_hz: 200_000.0,
            audio_filter_hz: 15_000.0,
            analog: true,
            wfm: true,
            ..ChannelConfig::default()
        };
        let mut plan = ChannelPlan::new(RATE, &channel);
        let mut audio = Vec::new();
        let mut rds = None;
        let mut left_all = Vec::new();
        let mut right_all = Vec::new();
        let mut pilot_ratio = 0.0f32;
        for chunk in iq.chunks(16_384) {
            plan.process(chunk, &channel, &mut audio, &mut Vec::new());
            if let Some(update) = plan.take_rds() {
                rds = Some(update);
            }
            if let Some((left, right)) = plan.take_stereo() {
                left_all.extend(left);
                right_all.extend(right);
            }
            if let Some(ratio) = plan.take_pilot_ratio() {
                pilot_ratio = ratio;
            }
        }
        assert!(pilot_ratio > 0.002, "pilot ratio {pilot_ratio}");
        let data = rds.expect("RDS metadata produced by the WFM channel plan");
        assert_eq!(data.pi, Some(0xC586));
        assert_eq!(data.pty, Some(10));
        assert_eq!(data.ps, "TE");
        assert_eq!(data.af, vec![975, 976]);
        assert!(data.ta);

        let tone = |samples: &[f32], freq: f64| -> f64 {
            let (mut s, mut c) = (0.0, 0.0);
            for (i, &x) in samples.iter().enumerate() {
                let w = 2.0 * std::f64::consts::PI * freq * i as f64 / AUDIO_RATE;
                s += x as f64 * w.sin();
                c += x as f64 * w.cos();
            }
            2.0 * (s * s + c * c).sqrt() / samples.len() as f64
        };
        let skip = left_all.len() / 3;
        let l_1k = tone(&left_all[skip..], 1_000.0);
        let l_400 = tone(&left_all[skip..], 400.0);
        let r_1k = tone(&right_all[skip..], 1_000.0);
        let r_400 = tone(&right_all[skip..], 400.0);
        assert!(l_1k > 0.005, "left 1 kHz too weak: {l_1k:.4}");
        assert!(r_400 > 0.003, "right 400 Hz too weak: {r_400:.4}");
        assert!(
            l_400 < l_1k * 0.35,
            "left leaks right: {l_400:.4} vs {l_1k:.4}"
        );
        assert!(
            r_1k < r_400 * 0.35,
            "right leaks left: {r_1k:.4} vs {r_400:.4}"
        );
    }

    #[test]
    fn wfm_channel_plan_decodes_ptyn_and_slow_labelling() {
        use crate::rds::{OFFSET_A, OFFSET_B, OFFSET_C, OFFSET_D, RdsGroup, encode_block};
        use num_complex::Complex32;

        const RATE: f64 = 1_000_000.0;
        let pi = 0xC586;
        let mut groups = Vec::new();
        // Group 0A: PS "TEST FM " across four segments, TA set.
        let ps = b"TEST FM ";
        for segment in 0..4usize {
            groups.push(RdsGroup {
                pi,
                block_b: (0 << 12) | (10 << 5) | 0x10 | segment as u16,
                block_c: (100 << 8) | 101,
                block_d: (u16::from(ps[segment * 2]) << 8) | u16::from(ps[segment * 2 + 1]),
            });
        }
        // Group 10A: PTYN "Pop Hits".
        let ptyn = [b"Pop ", b"Hits"];
        for (segment, text) in ptyn.iter().enumerate() {
            groups.push(RdsGroup {
                pi,
                block_b: (10 << 12) | (10 << 5) | (1 << 4) | segment as u16,
                block_c: (u16::from(text[0]) << 8) | u16::from(text[1]),
                block_d: (u16::from(text[2]) << 8) | u16::from(text[3]),
            });
        }
        // Group 1A slow labelling: language English (variant 3) and ECC E1.
        groups.push(RdsGroup {
            pi,
            block_b: (1 << 12) | (10 << 5),
            block_c: (3 << 12) | 9,
            block_d: 0,
        });
        groups.push(RdsGroup {
            pi,
            block_b: (1 << 12) | (10 << 5),
            block_c: 0x00E1,
            block_d: 0,
        });
        let mut data_bits = vec![1, 0, 1, 1, 0, 1, 0, 0, 1, 0, 1, 1, 0, 0, 1, 0];
        for group in groups {
            let blocks = [
                encode_block(group.pi, OFFSET_A),
                encode_block(group.block_b, OFFSET_B),
                encode_block(group.block_c, OFFSET_C),
                encode_block(group.block_d, OFFSET_D),
            ];
            for word in blocks {
                for bit in (0..26).rev() {
                    data_bits.push(((word >> bit) & 1) as u8);
                }
            }
        }
        let mut prev = 0u8;
        let mut chips = Vec::new();
        for bit in data_bits {
            prev ^= bit;
            if prev == 1 {
                chips.extend_from_slice(&[1.0f32, -1.0]);
            } else {
                chips.extend_from_slice(&[-1.0f32, 1.0]);
            }
        }
        let n = (RATE * 0.78) as usize;
        let mut iq = Vec::with_capacity(n);
        let mut phase = 0.0f64;
        for i in 0..n {
            let t = i as f64 / RATE;
            let pilot = 0.10 * (2.0 * std::f64::consts::PI * 19_000.0 * t).cos();
            let chip = ((t - 0.02).max(0.0) * 2_375.0) as usize;
            let chip_value = chips.get(chip).copied().unwrap_or(0.0);
            let rds = 0.12 * chip_value as f64 * (2.0 * std::f64::consts::PI * 57_000.0 * t).cos();
            let audio = 0.3 * (std::f64::consts::TAU * 1_000.0 * t).sin();
            let mpx = audio + pilot + rds;
            phase += 2.0 * std::f64::consts::PI * 75_000.0 * mpx / RATE;
            iq.push(Complex32::new(phase.cos() as f32, phase.sin() as f32));
        }
        let channel = ChannelConfig {
            id: 1,
            offset_hz: 0.0,
            bandwidth_hz: 200_000.0,
            audio_filter_hz: 15_000.0,
            analog: true,
            wfm: true,
            ..ChannelConfig::default()
        };
        let mut plan = ChannelPlan::new(RATE, &channel);
        let mut audio = Vec::new();
        let mut rds = None;
        for chunk in iq.chunks(16_384) {
            plan.process(chunk, &channel, &mut audio, &mut Vec::new());
            if let Some(update) = plan.take_rds() {
                rds = Some(update);
            }
            let _ = plan.take_stereo();
        }
        let data = rds.expect("RDS metadata from WFM channel plan");
        assert_eq!(data.pi, Some(pi));
        assert_eq!(data.ps, "TEST FM");
        assert!(data.ta);
        assert_eq!(data.ptyn, "Pop Hits");
        assert_eq!(data.language, Some(9));
        assert_eq!(data.ecc, Some(0xE1));
        assert_eq!(data.country(), Some("United Kingdom"));
        assert!(data.summary().contains("PTYN \"Pop Hits\""));
        assert!(data.summary().contains("Country United Kingdom"));
    }

    #[test]
    fn wfm_engine_feeds_stereo_monitor_and_history() {
        use crate::audio::{AudioHistory, MonitorBus, StereoHistory};
        use crate::rds::{OFFSET_A, OFFSET_B, OFFSET_C, OFFSET_D, RdsGroup, encode_block};
        use num_complex::Complex32;

        const RATE: f64 = 1_000_000.0;
        let group = RdsGroup {
            pi: 0xC586,
            block_b: (0 << 12) | (1 << 10) | (10 << 5) | 0x10,
            block_c: (100 << 8) | 101,
            block_d: (u16::from(b'T') << 8) | u16::from(b'E'),
        };
        let mut data_bits = vec![1, 0, 1, 1, 0, 1, 0, 0, 1, 0, 1, 1, 0, 0, 1, 0];
        for (data, offset) in [
            (group.pi, OFFSET_A),
            (group.block_b, OFFSET_B),
            (group.block_c, OFFSET_C),
            (group.block_d, OFFSET_D),
        ] {
            let word = encode_block(data, offset);
            for bit in (0..26).rev() {
                data_bits.push(((word >> bit) & 1) as u8);
            }
        }
        let mut prev = 0u8;
        let mut chips = Vec::new();
        for bit in data_bits {
            prev ^= bit;
            if prev == 1 {
                chips.extend_from_slice(&[1.0f32, -1.0]);
            } else {
                chips.extend_from_slice(&[-1.0f32, 1.0]);
            }
        }
        let n = 150_000usize;
        let mut iq = Vec::with_capacity(n);
        let mut phase = 0.0f64;
        for i in 0..n {
            let t = i as f64 / RATE;
            let l = 0.30 * (std::f64::consts::TAU * 1_000.0 * t).sin();
            let r = 0.20 * (std::f64::consts::TAU * 400.0 * t + 0.3).sin();
            let pilot = 0.10 * (std::f64::consts::TAU * 19_000.0 * t).cos();
            let sub = (std::f64::consts::TAU * 38_000.0 * t).cos();
            let chip = ((t - 0.02).max(0.0) * 2_375.0) as usize;
            let chip_value = chips.get(chip).copied().unwrap_or(0.0);
            let rds = 0.12 * chip_value as f64 * (std::f64::consts::TAU * 57_000.0 * t).cos();
            let mpx = 0.8 * ((l + r) + (l - r) * sub) + pilot + rds;
            phase += std::f64::consts::TAU * 75_000.0 * mpx / RATE;
            iq.push(Complex32::new(phase.cos() as f32, phase.sin() as f32));
        }
        let config = Arc::new(RwLock::new(DspConfig {
            channels: vec![ChannelConfig {
                id: 1,
                bandwidth_hz: 200_000.0,
                audio_filter_hz: 15_000.0,
                analog: true,
                wfm: true,
                monitor_squelch: false,
                ..ChannelConfig::default()
            }],
            ..DspConfig::default()
        }));
        let waterfall = Arc::new(Mutex::new(WaterfallStore::new(2048, 512)));
        let mut engine = Engine::new(config.clone(), waterfall.clone());
        let (monitor, mut consumer) = MonitorBus::new(96_000);
        let monitor = Arc::new(RwLock::new(monitor));
        let metrics = Arc::new(ChannelMetrics::default());
        let history = Arc::new(Mutex::new(AudioHistory::new(10.0, AUDIO_RATE)));
        let stereo_history = Arc::new(Mutex::new(StereoHistory::new(10.0, AUDIO_RATE)));
        let snr_history = Arc::new(Mutex::new(SnrHistory::new(1_800)));
        let (audio_tx, _audio_rx) = mpsc::sync_channel(8);
        let channels = Arc::new(Mutex::new(vec![ChannelSinks {
            id: 1,
            metrics: metrics.clone(),
            audio_tx,
            iq_tx: None,
            history: history.clone(),
            stereo_history: Some(stereo_history.clone()),
            snr_history,
            generation: 1,
        }]));
        let spectrum = Arc::new(Mutex::new(SpectrumSnapshot::default()));
        let sinks = DspSinks {
            spectrum: spectrum.clone(),
            waterfall: waterfall.clone(),
            channels,
            monitor,
            monitor_enabled: Arc::new(AtomicBool::new(true)),
            monitor_paused: Arc::new(AtomicBool::new(false)),
            monitor_mask: Arc::new(AtomicU64::new(1u64 << 1)),
            voice_audio: Arc::new(Mutex::new(VecDeque::new())),
            hifi_audio: None,
            mixer_feed: None,
            display_active: None,
            recorder: Arc::new(Mutex::new(crate::radio::RecorderControl::default())),
        };
        engine.process(&iq, RATE, 1_000_000.0, &sinks, &spectrum);
        // The short capture is shorter than one full RDS window; flushing at
        // end of stream must recover the group from the partial window.
        engine.flush(&sinks);

        assert!(history.lock().written() > 0);
        assert!(stereo_history.lock().written_frames() > 0);
        assert!(
            metrics.stereo_locked.load(Ordering::Relaxed),
            "pilot lock not set: ratio {}",
            crate::dsp::load_f32(&metrics.stereo_pilot)
        );
        let rds = metrics.rds.lock().clone().expect("live RDS metadata");
        assert_eq!(rds.pi, Some(0xC586));
        assert_eq!(rds.pty, Some(10));
        assert_eq!(rds.ps, "TE");
        let mut stereo_out = Vec::new();
        if let Ok(chunk) = consumer.read_chunk(4_096) {
            let (a, b) = chunk.as_slices();
            stereo_out.extend_from_slice(a);
            stereo_out.extend_from_slice(b);
        }
        assert!(!stereo_out.is_empty(), "no stereo monitor audio produced");
        let left: Vec<f32> = stereo_out.iter().step_by(2).copied().collect();
        let right: Vec<f32> = stereo_out.iter().skip(1).step_by(2).copied().collect();
        assert!(
            left.iter().zip(&right).any(|(l, r)| (l - r).abs() > 1e-4),
            "monitor channels were identical (mono duplicated)"
        );

        // A silent IQ block must release the stereo-pilot lock.
        let zeros = vec![Complex32::new(0.0, 0.0); 16_384];
        engine.process(&zeros, RATE, 1_000_000.0, &sinks, &spectrum);
        assert!(
            !metrics.stereo_locked.load(Ordering::Relaxed),
            "pilot lock stayed set through silence"
        );

        // Panning the hardware centre with a locked VFO changes the
        // centre/offset split but not the absolute frequency: RDS state must
        // survive instead of being cleared by a channel-plan rebuild.
        {
            let mut cfg = config.write();
            cfg.center_hz = 10_000.0;
            cfg.channels[0].offset_hz = -10_000.0;
        }
        engine.process(&zeros, RATE, 1_000_000.0, &sinks, &spectrum);
        let after_pan = metrics
            .rds
            .lock()
            .clone()
            .expect("RDS metadata cleared by centre pan");
        assert_eq!(after_pan.pi, Some(0xC586));
        // A real VFO retune (absolute frequency changes) must still reset.
        {
            let mut cfg = config.write();
            cfg.channels[0].offset_hz = 0.0;
        }
        engine.process(&zeros, RATE, 1_000_000.0, &sinks, &spectrum);
        assert!(
            metrics.rds.lock().is_none(),
            "RDS metadata survived an actual retune"
        );
    }

    #[test]
    fn same_absolute_tuning_preserves_state_across_centre_pan() {
        let base = ChannelKey {
            rate: 1_000_000.0,
            offset: 100_000.0,
            center: 145_000_000.0,
            bw: 12_500.0,
            audio_filter: 4_500.0,
            deemphasis: false,
            deemphasis_us: 300_000_000.0f64.to_bits(),
            am: false,
            ssb: None,
            wfm: false,
            iq: false,
            force_mono: false,
            analog: false,
        };
        let panned = ChannelKey {
            offset: 50_000.0,
            center: 145_050_000.0,
            ..base
        };
        assert!(same_absolute_tuning(base, panned));
        let retuned = ChannelKey {
            offset: 120_000.0,
            ..base
        };
        assert!(!same_absolute_tuning(base, retuned));
        let changed_bw = ChannelKey {
            offset: 50_000.0,
            center: 145_050_000.0,
            bw: 25_000.0,
            ..base
        };
        assert!(!same_absolute_tuning(base, changed_bw));
        let forced = ChannelKey {
            offset: 100_000.0,
            center: 145_000_000.0,
            force_mono: true,
            ..base
        };
        assert!(!same_absolute_tuning(base, forced));
        assert!(force_mono_only_change(base, forced));
        assert!(!force_mono_only_change(base, panned));
        let forced_retuned = ChannelKey {
            force_mono: true,
            ..retuned
        };
        assert!(!force_mono_only_change(base, forced_retuned));
    }

    #[test]
    fn iq_channel_delivers_baseband_samples() {
        let channel = ChannelConfig {
            id: 1,
            iq: true,
            bandwidth_hz: 2_400_000.0,
            ..ChannelConfig::default()
        };
        let rate = 4_000_000.0;
        let mut plan = ChannelPlan::new(rate, &channel);
        assert!(plan.intermediate_rate >= 2_000_000.0);
        let iq: Vec<Complex32> = (0..4096)
            .map(|i| {
                let phase = 2.0f32 * std::f32::consts::PI * 100_000.0 * i as f32 / rate as f32;
                Complex32::new(phase.cos(), phase.sin())
            })
            .collect();
        let mut audio = Vec::new();
        let mut iq_out = Vec::new();
        plan.process(&iq, &channel, &mut audio, &mut iq_out);
        assert!(!iq_out.is_empty(), "IQ output should be populated");
        assert!(audio.is_empty(), "IQ channels skip audio demodulation");
    }

    #[test]
    fn channel_filter_rejects_adjacent_channel() {
        let rate = 62_500.0;
        let rms = |freq: f64| -> f32 {
            let mut filter = channel_selectivity_filter(rate, 7_187.5).expect("filter");
            let n = 8_192usize;
            let iq: Vec<Complex32> = (0..n)
                .map(|i| {
                    let phase = 2.0 * std::f64::consts::PI * freq * i as f64 / rate;
                    Complex32::new(phase.cos() as f32, phase.sin() as f32)
                })
                .collect();
            let mut out = Vec::new();
            filter.process(&iq, &mut out);
            let tail = &out[n / 2..];
            (tail.iter().map(|z| z.norm_sqr()).sum::<f32>() / tail.len() as f32).sqrt()
        };
        let pass = rms(1_000.0);
        let adjacent = rms(12_500.0);
        let attenuation_db = 20.0 * (pass / adjacent.max(1e-12)).log10();
        assert!(
            attenuation_db > 25.0,
            "adjacent 12.5 kHz channel only attenuated {attenuation_db:.1} dB"
        );
    }
    #[test]
    fn dvb_audio_is_placed_at_pts_mapped_ring_frame() {
        use crate::audio::{HifiAudioQueue, MonitorBus};
        use crate::avsync::{AUDIO_LEAD_FRAMES, ProgramTimeline};
        use num_complex::Complex32;

        let config = Arc::new(RwLock::new(DspConfig::default()));
        let waterfall = Arc::new(Mutex::new(WaterfallStore::new(2048, 512)));
        let mut engine = Engine::new(config.clone(), waterfall.clone());
        let (monitor, mut consumer) = MonitorBus::new(96_000);
        let monitor = Arc::new(RwLock::new(monitor));
        let spectrum = Arc::new(Mutex::new(SpectrumSnapshot::default()));
        let hifi: HifiAudioQueue = Arc::new(Mutex::new(VecDeque::new()));
        let sinks = DspSinks {
            spectrum: spectrum.clone(),
            waterfall,
            channels: Arc::new(Mutex::new(Vec::new())),
            monitor,
            monitor_enabled: Arc::new(AtomicBool::new(true)),
            monitor_paused: Arc::new(AtomicBool::new(false)),
            monitor_mask: Arc::new(AtomicU64::new(1u64 << 1)),
            voice_audio: Arc::new(Mutex::new(VecDeque::new())),
            hifi_audio: Some(hifi.clone()),
            mixer_feed: None,
            display_active: None,
            recorder: Arc::new(Mutex::new(crate::radio::RecorderControl::default())),
        };
        let timeline = ProgramTimeline::new(7, None);
        timeline.set_audio_expected(true);
        let chunk_frames = 1_024usize;
        hifi.lock().push_back(HifiAudioChunk {
            channel_id: 1,
            pts: Some(90_000),
            timeline: Some(timeline.clone()),
            timeline_generation: timeline.generation(),
            samples: vec![0.5; chunk_frames * 2],
        });
        // At 48 kHz input rate, a 4_096-sample IQ block is 4_096 monitor
        // frames; six calls reach the 24_000-frame (0.5 s) audio lead.
        let iq = vec![Complex32::new(0.0, 0.0); 4_096];
        for _ in 0..8 {
            engine.process(&iq, 48_000.0, 0.0, &sinks, &spectrum);
        }
        let stats = timeline.stats();
        assert!(stats.audio_chunks_placed >= 1);
        assert_eq!(stats.audio_frames_placed, chunk_frames as u64);
        let mut out = Vec::new();
        let slots = consumer.slots();
        if let Ok(c) = consumer.read_chunk(slots) {
            let (a, b) = c.as_slices();
            out.extend_from_slice(a);
            out.extend_from_slice(b);
            c.commit_all();
        }
        let lead = AUDIO_LEAD_FRAMES as usize;
        assert!(out.len() >= (lead + chunk_frames) * 2, "captured {} samples", out.len());
        // Before the PTS-mapped frame the monitor is silent; the chunk's
        // stereo samples start exactly at the anchored lead frame.
        assert!(out[..lead * 2].iter().all(|&v| v == 0.0));
        assert!(out[lead * 2..(lead + chunk_frames) * 2]
            .iter()
            .all(|&v| (v - 0.5).abs() < 1e-6));
    }

    #[test]
    fn dvb_audio_timeline_runs_silently_while_monitor_muted() {
        use crate::audio::{HifiAudioQueue, MonitorBus};
        use crate::avsync::ProgramTimeline;
        use num_complex::Complex32;

        let config = Arc::new(RwLock::new(DspConfig::default()));
        let waterfall = Arc::new(Mutex::new(WaterfallStore::new(2048, 512)));
        let mut engine = Engine::new(config.clone(), waterfall.clone());
        let (monitor, mut consumer) = MonitorBus::new(96_000);
        let monitor = Arc::new(RwLock::new(monitor));
        let spectrum = Arc::new(Mutex::new(SpectrumSnapshot::default()));
        let hifi: HifiAudioQueue = Arc::new(Mutex::new(VecDeque::new()));
        let sinks = DspSinks {
            spectrum: spectrum.clone(),
            waterfall,
            channels: Arc::new(Mutex::new(Vec::new())),
            monitor,
            monitor_enabled: Arc::new(AtomicBool::new(false)),
            monitor_paused: Arc::new(AtomicBool::new(false)),
            monitor_mask: Arc::new(AtomicU64::new(1u64 << 1)),
            voice_audio: Arc::new(Mutex::new(VecDeque::new())),
            hifi_audio: Some(hifi.clone()),
            mixer_feed: None,
            display_active: None,
            recorder: Arc::new(Mutex::new(crate::radio::RecorderControl::default())),
        };
        let timeline = ProgramTimeline::new(7, None);
        timeline.set_audio_expected(true);
        hifi.lock().push_back(HifiAudioChunk {
            channel_id: 1,
            pts: Some(90_000),
            timeline: Some(timeline.clone()),
            timeline_generation: timeline.generation(),
            samples: vec![0.5; 2_048],
        });
        let iq = vec![Complex32::new(0.0, 0.0); 4_096];
        for _ in 0..8 {
            engine.process(&iq, 48_000.0, 0.0, &sinks, &spectrum);
        }
        // The audio timeline advanced and recorded the chunk, but the muted
        // monitor output stayed silent (timeline remains live for unmute).
        assert_eq!(timeline.stats().audio_frames_placed, 1_024);
        let slots = consumer.slots();
        assert!(slots > 0);
        let mut out = Vec::new();
        if let Ok(c) = consumer.read_chunk(slots) {
            let (a, b) = c.as_slices();
            out.extend_from_slice(a);
            out.extend_from_slice(b);
            c.commit_all();
        }
        assert!(out.iter().all(|&v| v == 0.0), "muted monitor emitted audio");
    }

    #[test]
    fn hifi_audio_is_mixed_only_for_monitored_channel() {
        use crate::audio::{HifiAudioQueue, MonitorBus};
        use num_complex::Complex32;

        let config = Arc::new(RwLock::new(DspConfig::default()));
        let waterfall = Arc::new(Mutex::new(WaterfallStore::new(2048, 512)));
        let mut engine = Engine::new(config.clone(), waterfall.clone());
        let (monitor, mut consumer) = MonitorBus::new(1024);
        let monitor = Arc::new(RwLock::new(monitor));
        let spectrum = Arc::new(Mutex::new(SpectrumSnapshot::default()));
        let hifi: HifiAudioQueue = Arc::new(Mutex::new(VecDeque::new()));
        let sinks = DspSinks {
            spectrum: spectrum.clone(),
            waterfall,
            channels: Arc::new(Mutex::new(Vec::new())),
            monitor,
            monitor_enabled: Arc::new(AtomicBool::new(true)),
            monitor_paused: Arc::new(AtomicBool::new(false)),
            monitor_mask: Arc::new(AtomicU64::new(1u64 << 1)),
            voice_audio: Arc::new(Mutex::new(VecDeque::new())),
            hifi_audio: Some(hifi.clone()),
            mixer_feed: None,
            display_active: None,
            recorder: Arc::new(Mutex::new(crate::radio::RecorderControl::default())),
        };
        let iq = vec![Complex32::new(0.0, 0.0); 64];
        hifi.lock().push_back(HifiAudioChunk {
            channel_id: 1,
            pts: None,
            timeline: None,
            timeline_generation: 0,
            samples: vec![0.25, -0.25, 0.5, -0.5],
        });
        engine.process(&iq, 2_048_000.0, 211_648_000.0, &sinks, &spectrum);
        let mut out = Vec::new();
        if let Ok(chunk) = consumer.read_chunk(4) {
            let (a, b) = chunk.as_slices();
            out.extend_from_slice(a);
            out.extend_from_slice(b);
            chunk.commit_all();
        }
        assert_eq!(out.len(), 4, "expected one stereo monitor block");
        assert!((out[0] - 0.25).abs() < 1e-3 && (out[1] + 0.25).abs() < 1e-3);
        assert!((out[2] - 0.5).abs() < 1e-3 && (out[3] + 0.5).abs() < 1e-3);

        // Multiple queued chunks from the same programme are sequential in
        // time and must concatenate, not overlay at sample zero.
        hifi.lock().push_back(HifiAudioChunk {
            channel_id: 1,
            pts: None,
            timeline: None,
            timeline_generation: 0,
            samples: vec![0.1, -0.1],
        });
        hifi.lock().push_back(HifiAudioChunk {
            channel_id: 1,
            pts: None,
            timeline: None,
            timeline_generation: 0,
            samples: vec![0.2, -0.2, 0.3, -0.3],
        });
        engine.process(&iq, 2_048_000.0, 211_648_000.0, &sinks, &spectrum);
        let mut seq = Vec::new();
        if let Ok(chunk) = consumer.read_chunk(6) {
            let (a, b) = chunk.as_slices();
            seq.extend_from_slice(a);
            seq.extend_from_slice(b);
            chunk.commit_all();
        }
        let expect = [0.1f32, -0.1, 0.2, -0.2, 0.3, -0.3];
        assert_eq!(seq.len(), 6);
        for (got, want) in seq.iter().zip(expect) {
            assert!((got - want).abs() < 1e-3, "got {got}, want {want}");
        }

        // A muted channel's audio is discarded, not queued for later.
        sinks.monitor_mask.store(0, Ordering::Relaxed);
        hifi.lock().push_back(HifiAudioChunk {
            channel_id: 1,
            pts: None,
            timeline: None,
            timeline_generation: 0,
            samples: vec![0.25, 0.25],
        });
        engine.process(&iq, 2_048_000.0, 211_648_000.0, &sinks, &spectrum);
        assert!(hifi.lock().is_empty());
        let mut more = Vec::new();
        if let Ok(chunk) = consumer.read_chunk(4) {
            let (a, b) = chunk.as_slices();
            more.extend_from_slice(a);
            more.extend_from_slice(b);
            chunk.commit_all();
        }
        assert!(
            more.is_empty(),
            "muted hifi audio must not reach the monitor"
        );
    }

    #[test]
    fn channel_timeline_survives_plan_and_sink_rebuilds() {
        const RATE: f64 = 256_000.0;
        let channel = ChannelConfig {
            id: 1,
            offset_hz: 0.0,
            bandwidth_hz: 12_500.0,
            audio_filter_hz: 4_500.0,
            monitor_squelch: false,
            ..Default::default()
        };
        let config = Arc::new(RwLock::new(DspConfig {
            channels: vec![channel],
            ..DspConfig::default()
        }));
        let waterfall = Arc::new(Mutex::new(WaterfallStore::new(2048, 512)));
        let mut engine = Engine::new(config.clone(), waterfall.clone());
        let spectrum = Arc::new(Mutex::new(SpectrumSnapshot::default()));
        let (monitor, _monitor_consumer) = MonitorBus::new(96_000);
        let monitor = Arc::new(RwLock::new(monitor));

        let history_a = Arc::new(Mutex::new(AudioHistory::new(60.0, AUDIO_RATE)));
        let (tx_a, rx_a) = mpsc::sync_channel(128);
        let sink_a = ChannelSinks {
            id: 1,
            metrics: Arc::new(ChannelMetrics::default()),
            audio_tx: tx_a,
            iq_tx: None,
            history: history_a.clone(),
            stereo_history: None,
            snr_history: Arc::new(Mutex::new(SnrHistory::new(1_800))),
            generation: 1,
        };
        let channels = Arc::new(Mutex::new(vec![sink_a]));
        let sinks = DspSinks {
            spectrum: spectrum.clone(),
            waterfall: waterfall.clone(),
            channels: channels.clone(),
            monitor,
            monitor_enabled: Arc::new(AtomicBool::new(false)),
            monitor_paused: Arc::new(AtomicBool::new(false)),
            monitor_mask: Arc::new(AtomicU64::new(0)),
            voice_audio: Arc::new(Mutex::new(VecDeque::new())),
            hifi_audio: None,
            mixer_feed: None,
            display_active: None,
            recorder: Arc::new(Mutex::new(crate::radio::RecorderControl::default())),
        };

        let tone: Vec<Complex32> = (0..(RATE * 0.6) as usize)
            .map(|i| {
                let ph = std::f64::consts::TAU * 1_000.0 * i as f64 / RATE;
                Complex32::new(ph.cos() as f32, ph.sin() as f32)
            })
            .collect();
        let mut blocks = Vec::new();
        for chunk in tone.chunks(8_192) {
            engine.process(chunk, RATE, 100_000_000.0, &sinks, &spectrum);
            while let Ok(block) = rx_a.try_recv() {
                blocks.push(block);
            }
        }
        assert!(blocks.len() >= 4, "expected audio blocks, got {}", blocks.len());
        let mut expected_start = 0u64;
        for block in &blocks {
            assert_eq!(block.start_sample, expected_start);
            expected_start += block.samples.len() as u64;
        }
        let mut before_change = expected_start;

        // Changing a ChannelKey field rebuilds the channel plan but must not
        // discard the partially accumulated audio block, or every later
        // decoder timestamp would lag the history ring.
        config.write().channels[0].audio_filter_hz = 4_000.0;
        let more: Vec<Complex32> = (0..(RATE * 0.4) as usize)
            .map(|i| {
                let ph = std::f64::consts::TAU * 1_000.0 * i as f64 / RATE;
                Complex32::new(ph.cos() as f32, ph.sin() as f32)
            })
            .collect();
        for chunk in more.chunks(8_192) {
            engine.process(chunk, RATE, 100_000_000.0, &sinks, &spectrum);
            while let Ok(block) = rx_a.try_recv() {
                assert_eq!(block.start_sample, before_change);
                before_change += block.samples.len() as u64;
            }
        }
        assert!(before_change > expected_start);
        let written_a = history_a.lock().written();
        assert_eq!(
            written_a,
            before_change + engine.runtimes[0].audio_acc.len() as u64,
            "history ring and decoder timeline must stay in step"
        );

        // A fresh sink generation (remove + re-add without the DSP thread
        // seeing the gap) starts a new zero-based timeline on both sides.
        let history_b = Arc::new(Mutex::new(AudioHistory::new(60.0, AUDIO_RATE)));
        let (tx_b, rx_b) = mpsc::sync_channel(128);
        *channels.lock() = vec![ChannelSinks {
            id: 1,
            metrics: Arc::new(ChannelMetrics::default()),
            audio_tx: tx_b,
            iq_tx: None,
            history: history_b.clone(),
            stereo_history: None,
            snr_history: Arc::new(Mutex::new(SnrHistory::new(1_800))),
            generation: 2,
        }];
        let mut relaid = 0u64;
        let mut got_b = false;
        for chunk in more.chunks(8_192) {
            engine.process(chunk, RATE, 100_000_000.0, &sinks, &spectrum);
            while let Ok(block) = rx_b.try_recv() {
                got_b = true;
                assert_eq!(block.start_sample, relaid);
                relaid += block.samples.len() as u64;
            }
        }
        assert!(got_b, "new sink should receive audio");
        assert_eq!(engine.runtimes[0].timeline, 2);
        assert_eq!(
            history_b.lock().written(),
            relaid + engine.runtimes[0].audio_acc.len() as u64
        );
    }

    #[test]
    fn dropped_iq_samples_advance_audio_timeline_without_losing_alignment() {
        const RATE: f64 = 256_000.0;
        let channel = ChannelConfig {
            id: 1,
            offset_hz: 0.0,
            bandwidth_hz: 12_500.0,
            audio_filter_hz: 4_500.0,
            monitor_squelch: false,
            ..Default::default()
        };
        let config = Arc::new(RwLock::new(DspConfig {
            channels: vec![channel],
            ..DspConfig::default()
        }));
        let waterfall = Arc::new(Mutex::new(WaterfallStore::new(2048, 512)));
        let mut engine = Engine::new(config, waterfall.clone());
        let spectrum = Arc::new(Mutex::new(SpectrumSnapshot::default()));
        let (monitor, _consumer) = MonitorBus::new(96_000);
        let monitor = Arc::new(RwLock::new(monitor));
        let history = Arc::new(Mutex::new(AudioHistory::new(60.0, AUDIO_RATE)));
        let (tx, rx) = mpsc::sync_channel(256);
        let channels = Arc::new(Mutex::new(vec![ChannelSinks {
            id: 1,
            metrics: Arc::new(ChannelMetrics::default()),
            audio_tx: tx,
            iq_tx: None,
            history: history.clone(),
            stereo_history: None,
            snr_history: Arc::new(Mutex::new(SnrHistory::new(1_800))),
            generation: 1,
        }]));
        let sinks = DspSinks {
            spectrum: spectrum.clone(),
            waterfall,
            channels,
            monitor,
            monitor_enabled: Arc::new(AtomicBool::new(false)),
            monitor_paused: Arc::new(AtomicBool::new(false)),
            monitor_mask: Arc::new(AtomicU64::new(0)),
            voice_audio: Arc::new(Mutex::new(VecDeque::new())),
            hifi_audio: None,
            mixer_feed: None,
            display_active: None,
            recorder: Arc::new(Mutex::new(crate::radio::RecorderControl::default())),
        };
        let tone = |seconds: f64, base: usize| -> Vec<Complex32> {
            (0..(RATE * seconds) as usize)
                .map(|i| {
                    let ph = std::f64::consts::TAU * 1_000.0 * (base + i) as f64 / RATE;
                    Complex32::new(ph.cos() as f32, ph.sin() as f32)
                })
                .collect()
        };
        let mut blocks = Vec::new();
        for chunk in tone(0.4, 0).chunks(8_192) {
            engine.process(chunk, RATE, 100_000_000.0, &sinks, &spectrum);
            while let Ok(block) = rx.try_recv() {
                blocks.push(block);
            }
        }
        let before = blocks
            .last()
            .map_or(0, |b| b.start_sample + b.samples.len() as u64);
        assert!(before > 0);
        // One second (RATE pairs) of IQ was dropped by the hardware ring.
        engine.sync_dropped(RATE as u64);
        for chunk in tone(0.4, 0).chunks(8_192) {
            engine.process(chunk, RATE, 100_000_000.0, &sinks, &spectrum);
            while let Ok(block) = rx.try_recv() {
                blocks.push(block);
            }
        }
        let gap = AUDIO_RATE as u64;
        let mut saw_gap = false;
        let mut prev_end = blocks[0].start_sample;
        for block in &blocks {
            if block.start_sample != prev_end {
                assert_eq!(
                    block.start_sample,
                    prev_end + gap,
                    "dropped samples must advance the timeline by their duration"
                );
                saw_gap = true;
            }
            prev_end = block.start_sample + block.samples.len() as u64;
        }
        assert!(saw_gap, "expected an audio timeline gap after dropped IQ");
        assert_eq!(
            history.lock().written(),
            prev_end + engine.runtimes[0].audio_acc.len() as u64,
            "replay history must use the same gapped timeline"
        );
    }

    #[test]
    fn recorded_drop_splits_block_at_the_real_discontinuity() {
        const RATE: f64 = 256_000.0;
        let channel = ChannelConfig {
            id: 1,
            offset_hz: 0.0,
            bandwidth_hz: 12_500.0,
            audio_filter_hz: 4_500.0,
            monitor_squelch: false,
            ..Default::default()
        };
        let config = Arc::new(RwLock::new(DspConfig {
            channels: vec![channel],
            ..DspConfig::default()
        }));
        let waterfall = Arc::new(Mutex::new(WaterfallStore::new(2048, 512)));
        let mut engine = Engine::new(config, waterfall.clone());
        let spectrum = Arc::new(Mutex::new(SpectrumSnapshot::default()));
        let (monitor, _consumer) = MonitorBus::new(96_000);
        let monitor = Arc::new(RwLock::new(monitor));
        let history = Arc::new(Mutex::new(AudioHistory::new(60.0, AUDIO_RATE)));
        let (tx, rx) = mpsc::sync_channel(1024);
        let channels = Arc::new(Mutex::new(vec![ChannelSinks {
            id: 1,
            metrics: Arc::new(ChannelMetrics::default()),
            audio_tx: tx,
            iq_tx: None,
            history: history.clone(),
            stereo_history: None,
            snr_history: Arc::new(Mutex::new(SnrHistory::new(1_800))),
            generation: 1,
        }]));
        let sinks = DspSinks {
            spectrum: spectrum.clone(),
            waterfall,
            channels,
            monitor,
            monitor_enabled: Arc::new(AtomicBool::new(false)),
            monitor_paused: Arc::new(AtomicBool::new(false)),
            monitor_mask: Arc::new(AtomicU64::new(0)),
            voice_audio: Arc::new(Mutex::new(VecDeque::new())),
            hifi_audio: None,
            mixer_feed: None,
            display_active: None,
            recorder: Arc::new(Mutex::new(crate::radio::RecorderControl::default())),
        };
        let tone = |seconds: f64, base: usize| -> Vec<Complex32> {
            (0..(RATE * seconds) as usize)
                .map(|i| {
                    let ph = std::f64::consts::TAU * 1_000.0 * (base + i) as f64 / RATE;
                    Complex32::new(ph.cos() as f32, ph.sin() as f32)
                })
                .collect()
        };
        let pre = tone(0.2, 0);
        let post = tone(0.2, pre.len());
        let pre_pairs = pre.len() as u64;
        let mut combined = pre;
        combined.extend(post);
        let tracker = DropTracker::new();
        let dropped_pairs = (RATE * 0.1) as u64;
        tracker.record(pre_pairs, dropped_pairs);
        process_iq_block(
            &mut engine,
            &combined,
            0,
            &tracker,
            RATE,
            100_000_000.0,
            &sinks,
            &spectrum,
        );
        let mut blocks = Vec::new();
        while let Ok(block) = rx.try_recv() {
            blocks.push(block);
        }
        assert!(blocks.len() >= 2, "expected blocks before and after the gap");
        let expected_gap = AUDIO_RATE as u64 / 10; // 0.1 s at 48 kHz
        let expected_pre = (pre_pairs as f64 * AUDIO_RATE / RATE).round() as u64;
        let mut prev_end = 0u64;
        let mut gap_found = None;
        for block in &blocks {
            if let Some(gap) = block.start_sample.checked_sub(prev_end)
                && gap > 0
            {
                assert_eq!(gap, expected_gap, "gap size matches dropped duration");
                gap_found = Some(prev_end);
            }
            prev_end = block.start_sample + block.samples.len() as u64;
        }
        let gap_at = gap_found.expect("expected a timeline gap");
        let delta = gap_at.abs_diff(expected_pre);
        assert!(
            delta <= 500,
            "gap landed at {gap_at}, expected near pre-drop audio length {expected_pre}"
        );
    }

    #[test]
    fn repeated_tiny_drops_accumulate_audio_gap() {
        const RATE: f64 = 10_000_000.0;
        let channel = ChannelConfig {
            id: 1,
            offset_hz: 0.0,
            bandwidth_hz: 12_500.0,
            audio_filter_hz: 4_500.0,
            monitor_squelch: false,
            ..Default::default()
        };
        let config = Arc::new(RwLock::new(DspConfig {
            channels: vec![channel],
            ..DspConfig::default()
        }));
        let waterfall = Arc::new(Mutex::new(WaterfallStore::new(2048, 512)));
        let mut engine = Engine::new(config, waterfall.clone());
        let spectrum = Arc::new(Mutex::new(SpectrumSnapshot::default()));
        let (monitor, _consumer) = MonitorBus::new(96_000);
        let monitor = Arc::new(RwLock::new(monitor));
        let history = Arc::new(Mutex::new(AudioHistory::new(60.0, AUDIO_RATE)));
        let (tx, rx) = mpsc::sync_channel(4096);
        let channels = Arc::new(Mutex::new(vec![ChannelSinks {
            id: 1,
            metrics: Arc::new(ChannelMetrics::default()),
            audio_tx: tx,
            iq_tx: None,
            history: history.clone(),
            stereo_history: None,
            snr_history: Arc::new(Mutex::new(SnrHistory::new(1_800))),
            generation: 1,
        }]));
        let sinks = DspSinks {
            spectrum: spectrum.clone(),
            waterfall,
            channels,
            monitor,
            monitor_enabled: Arc::new(AtomicBool::new(false)),
            monitor_paused: Arc::new(AtomicBool::new(false)),
            monitor_mask: Arc::new(AtomicU64::new(0)),
            voice_audio: Arc::new(Mutex::new(VecDeque::new())),
            hifi_audio: None,
            mixer_feed: None,
            display_active: None,
            recorder: Arc::new(Mutex::new(crate::radio::RecorderControl::default())),
        };
        let chunk: Vec<Complex32> = (0..1024)
            .map(|i| {
                let ph = std::f64::consts::TAU * 1_000.0 * i as f64 / RATE;
                Complex32::new(ph.cos() as f32, ph.sin() as f32)
            })
            .collect();
        // 50 hardware pairs per drop at 10 MS/s is 0.24 audio frames at
        // 48 kHz: below half a sample, so naive rounding discards every drop.
        // 500 drops must accumulate to 120 audio frames.
        for _ in 0..500 {
            engine.apply_drop(50);
            engine.process(&chunk, RATE, 100_000_000.0, &sinks, &spectrum);
        }
        let mut blocks = Vec::new();
        while let Ok(block) = rx.try_recv() {
            blocks.push(block);
        }
        let mut gap_total = 0u64;
        let mut prev_end = 0u64;
        for block in &blocks {
            if let Some(gap) = block.start_sample.checked_sub(prev_end) {
                gap_total += gap;
            }
            prev_end = block.start_sample + block.samples.len() as u64;
        }
        let expected_gap = (500.0 * 50.0 * AUDIO_RATE / RATE).round() as u64;
        assert_eq!(expected_gap, 120);
        let delta = gap_total.abs_diff(expected_gap);
        assert!(
            delta <= 1,
            "tiny drops accumulated to {gap_total} audio frames, expected {expected_gap}"
        );
        assert_eq!(
            history.lock().written(),
            engine.runtimes[0].audio_written + engine.runtimes[0].audio_acc.len() as u64,
            "history timeline matches the accumulated gaps"
        );
    }
}
