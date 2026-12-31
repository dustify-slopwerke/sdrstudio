//! Demodulated-audio routing: sound-card monitor, per-packet playback and a
//! history ring so any decoded burst can be replayed or saved.

use std::collections::VecDeque;
use std::fs::File;
use std::io::BufWriter;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::time::Instant;

use anyhow::{Context, Result, anyhow};
use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use parking_lot::{Mutex, RwLock};

use crate::avsync::ProgramTimeline;
use crate::dsp::filters::CubicResampler;

pub const AUDIO_RATE: f64 = 48_000.0;

/// One chunk of decoder-produced 48 kHz stereo audio (interleaved L/R) tied
/// to the channel that decoded it (used by DAB/DAB+ and DVB-T audio).
///
/// DVB-T chunks carry the stream PTS of their first presented sample and the
/// programme timeline that schedules them on the monitor output; DAB chunks
/// leave both unset and keep the legacy FIFO monitor path.
#[derive(Clone)]
pub struct HifiAudioChunk {
    pub channel_id: u32,
    pub pts: Option<u64>,
    pub timeline: Option<Arc<ProgramTimeline>>,
    /// Timeline generation when the chunk was emitted; stale chunks are
    /// discarded if the programme timeline was reset in transit.
    pub timeline_generation: u64,
    pub samples: Vec<f32>,
}

pub type HifiAudioQueue = Arc<Mutex<VecDeque<HifiAudioChunk>>>;

/// Absolute-position accounting for the monitor output ring.
///
/// The DSP/mix thread advances `written_frames` as it commits mixed audio;
/// the sound-card callback advances `consumed_frames` as it reads input
/// frames and records the ring frame currently audible (from the device
/// playback timestamp) as an anchor that can be extrapolated between
/// callbacks.  DVB-T audio placement and the shared presentation clock use
/// these counters instead of modelled wall timestamps.
pub struct MonitorStats {
    origin: Instant,
    written_frames: AtomicU64,
    consumed_frames: AtomicU64,
    audible_frame: AtomicU64,
    audible_ns: AtomicU64,
    has_audible: AtomicBool,
    /// Wall instant at which `consumed_frames` last increased (for starved /
    /// muted sink detection by the presentation clock).
    last_progress_ns: AtomicU64,
}

impl MonitorStats {
    fn new() -> Arc<Self> {
        Arc::new(Self {
            origin: Instant::now(),
            written_frames: AtomicU64::new(0),
            consumed_frames: AtomicU64::new(0),
            audible_frame: AtomicU64::new(0),
            audible_ns: AtomicU64::new(0),
            has_audible: AtomicBool::new(false),
            last_progress_ns: AtomicU64::new(0),
        })
    }

    fn now_ns(&self, now: Instant) -> u64 {
        now.saturating_duration_since(self.origin)
            .as_nanos()
            .min(u64::MAX as u128) as u64
    }

    pub fn written_frames(&self) -> u64 {
        self.written_frames.load(Ordering::Acquire)
    }

    pub fn consumed_frames(&self) -> u64 {
        self.consumed_frames.load(Ordering::Acquire)
    }

    fn add_written(&self, frames: usize) {
        if frames > 0 {
            self.written_frames
                .fetch_add(frames as u64, Ordering::AcqRel);
        }
    }

    /// Record the number of 48 kHz input frames consumed from the ring by an
    /// output callback and the absolute ring frame that is audible as the
    /// callback runs.
    fn record_callback(&self, consumed: usize, discarded: usize, audible_frame: u64, now: Instant) {
        let total = consumed + discarded;
        if total > 0 {
            self.consumed_frames
                .fetch_add(total as u64, Ordering::AcqRel);
        }
        if consumed > 0 || discarded > 0 {
            self.last_progress_ns.store(self.now_ns(now), Ordering::Release);
        }
        self.audible_frame.store(audible_frame, Ordering::Release);
        self.audible_ns.store(self.now_ns(now), Ordering::Release);
        self.has_audible.store(true, Ordering::Release);
    }

    /// Ring frame that should be audible at `now`, extrapolated at 48 kHz
    /// from the last output callback anchor.  Never runs ahead of frames the
    /// consumer has actually taken from the ring (an empty ring means the
    /// sound card is playing silence and the bus frame clock is stalled).
    pub fn audible_frame_at(&self, now: Instant) -> Option<u64> {
        if !self.has_audible.load(Ordering::Acquire) {
            return None;
        }
        let anchor_frame = self.audible_frame.load(Ordering::Acquire);
        let anchor_ns = self.audible_ns.load(Ordering::Acquire);
        let now_ns = self.now_ns(now);
        let delta_ns = now_ns.saturating_sub(anchor_ns) as i128;
        let advance = (delta_ns * AUDIO_RATE as i128 / 1_000_000_000) as i64;
        let consumed = self.consumed_frames.load(Ordering::Acquire) as i64;
        Some((anchor_frame as i64 + advance).clamp(0, consumed.max(0)) as u64)
    }

    /// Wall time of the last callback that actually consumed audio frames.
    pub fn last_progress_at(&self) -> Option<Instant> {
        let ns = self.last_progress_ns.load(Ordering::Acquire);
        if ns == 0 {
            None
        } else {
            Some(self.origin + std::time::Duration::from_nanos(ns))
        }
    }

    #[cfg(test)]
    pub(crate) fn test_record_callback(
        &self,
        consumed: usize,
        discarded: usize,
        audible_frame: u64,
        now: Instant,
    ) {
        self.record_callback(consumed, discarded, audible_frame, now);
    }
}

/// Current monitor output bus handle shared by the DVB-T presentation clock
/// and the application.  Replaced atomically when the user switches audio
/// output device; a detached clock means the timeline runs free from wall
/// time (used in tests and when no output device is open).
#[derive(Default)]
pub struct MonitorClock {
    bus: RwLock<Option<Arc<MonitorBus>>>,
}

impl MonitorClock {
    pub fn new() -> Arc<Self> {
        Arc::new(Self::default())
    }

    pub fn attach(&self, bus: Arc<MonitorBus>) {
        *self.bus.write() = Some(bus);
    }

    pub fn detach(&self) {
        *self.bus.write() = None;
    }

    fn stats(&self) -> Option<Arc<MonitorStats>> {
        self.bus.read().as_ref().map(|bus| bus.stats())
    }

    pub fn audible_frame_at(&self, now: Instant) -> Option<u64> {
        self.stats()?.audible_frame_at(now)
    }

    pub fn last_progress_at(&self) -> Option<Instant> {
        self.stats()?.last_progress_at()
    }
}

/// Bounded audio bus feeding the sound card.  The DSP thread and the UI
/// playback queue share the producer behind a short-lived mutex; the cpal
/// callback owns the consumer.
pub struct MonitorBus {
    producer: Mutex<rtrb::Producer<f32>>,
    stats: Arc<MonitorStats>,
}

impl MonitorBus {
    /// `capacity_frames` is the number of stereo frames retained in the ring.
    pub fn new(capacity_frames: usize) -> (Arc<Self>, rtrb::Consumer<f32>) {
        let (producer, consumer) = rtrb::RingBuffer::new(capacity_frames.max(1) * 2);
        (
            Arc::new(Self {
                producer: Mutex::new(producer),
                stats: MonitorStats::new(),
            }),
            consumer,
        )
    }

    pub fn stats(&self) -> Arc<MonitorStats> {
        self.stats.clone()
    }

    /// Absolute frame index of the next sample committed to the ring.  Each
    /// committed stereo frame advances this by one, so ring positions are a
    /// continuous timeline across partial writes and wraps.
    pub fn written_frames(&self) -> u64 {
        self.stats.written_frames()
    }

    /// Push mono samples to both stereo channels.  Returns the number of
    /// stereo frames actually committed (bounded by free ring space).
    pub fn push(&self, samples: &[f32]) -> usize {
        if samples.is_empty() {
            return 0;
        }
        let mut p = self.producer.lock();
        let free = (p.slots() / 2).min(samples.len());
        if free == 0 {
            return 0;
        }
        let Ok(mut chunk) = p.write_chunk_uninit(free * 2) else {
            return 0;
        };
        let (a, b) = chunk.as_mut_slices();
        for (index, slot) in a.iter_mut().chain(b.iter_mut()).enumerate() {
            slot.write(samples[index / 2]);
        }
        unsafe { chunk.commit_all() };
        drop(p);
        self.stats.add_written(free);
        free
    }

    /// Push separate left and right samples (equal lengths; extra samples in
    /// the longer slice are ignored).  Returns the number of stereo frames
    /// actually committed.
    pub fn push_stereo(&self, left: &[f32], right: &[f32]) -> usize {
        let n = left.len().min(right.len());
        if n == 0 {
            return 0;
        }
        let mut p = self.producer.lock();
        // Partial write: if the sound card has not drained the ring yet, keep
        // as much as fits rather than discarding the whole block and leaving
        // an audible gap.
        let n = n.min(p.slots() / 2);
        if n == 0 {
            return 0;
        }
        let Ok(mut chunk) = p.write_chunk_uninit(n * 2) else {
            return 0;
        };
        let (a, b) = chunk.as_mut_slices();
        for (index, slot) in a.iter_mut().chain(b.iter_mut()).enumerate() {
            let i = index / 2;
            slot.write(if index.is_multiple_of(2) {
                left[i]
            } else {
                right[i]
            });
        }
        unsafe { chunk.commit_all() };
        drop(p);
        self.stats.add_written(n);
        n
    }

    pub fn free(&self) -> usize {
        self.producer.lock().slots() / 2
    }
}

/// Ring history of demodulated audio, addressed by absolute sample index.
pub struct AudioHistory {
    rate: f64,
    data: Vec<f32>,
    write_pos: usize,
    written: u64,
}

impl AudioHistory {
    pub fn new(seconds: f64, rate: f64) -> Self {
        Self {
            rate,
            data: vec![0.0; (seconds * rate) as usize],
            write_pos: 0,
            written: 0,
        }
    }

    pub fn push(&mut self, samples: &[f32]) {
        if self.data.is_empty() {
            return;
        }
        for &s in samples {
            self.data[self.write_pos] = s;
            self.write_pos += 1;
            if self.write_pos == self.data.len() {
                self.write_pos = 0;
            }
            self.written += 1;
        }
    }

    pub fn written(&self) -> u64 {
        self.written
    }

    /// Advance the absolute timeline over a discontinuity (dropped hardware
    /// samples), filling the ring with silence so replay indexing stays in
    /// step with the DSP channel timeline.
    pub fn skip(&mut self, samples: u64) {
        if samples == 0 || self.data.is_empty() {
            return;
        }
        let capacity = self.data.len() as u64;
        if samples >= capacity {
            self.data.fill(0.0);
            self.written = self.written.saturating_add(samples);
            self.write_pos = (self.written % capacity) as usize;
            return;
        }
        for _ in 0..samples {
            self.data[self.write_pos] = 0.0;
            self.write_pos += 1;
            if self.write_pos == self.data.len() {
                self.write_pos = 0;
            }
        }
        self.written = self.written.saturating_add(samples);
    }

    pub fn retained_s(&self) -> f64 {
        self.data.len() as f64 / self.rate
    }

    pub fn oldest(&self) -> u64 {
        self.written.saturating_sub(self.data.len() as u64)
    }

    /// Whether the whole sample range is still retained.
    pub fn contains(&self, start: u64, len: u64) -> bool {
        start >= self.oldest() && start.saturating_add(len) <= self.written
    }

    pub fn rate(&self) -> f64 {
        self.rate
    }

    /// Copy `[start, start+len)` from history, clamping to what is available.
    pub fn slice(&self, start: u64, len: usize) -> Vec<f32> {
        let oldest = self.written.saturating_sub(self.data.len() as u64);
        let start = start.max(oldest);
        let end = (start + len as u64).min(self.written);
        if end <= start {
            return Vec::new();
        }
        let mut out = Vec::with_capacity((end - start) as usize);
        for abs in start..end {
            let idx = (abs % self.data.len() as u64) as usize;
            out.push(self.data[idx]);
        }
        out
    }

    /// Audio for a decoded event, padded by `pad_s` on each side.
    pub fn around(&self, center: u64, duration_s: f64, pad_s: f64) -> Vec<f32> {
        let pad = (pad_s * self.rate) as u64;
        let len = (duration_s * self.rate).max(1.0) as usize;
        self.slice(center.saturating_sub(pad), len + (pad as usize) * 2)
    }
}

/// Ring history of stereo demodulated audio, addressed by absolute frame
/// index.  Used by WFM channels for stereo channel recording; it retains a
/// shorter span than the mono packet-replay history.
pub struct StereoHistory {
    rate: f64,
    frames: usize,
    data: Vec<f32>, // interleaved L/R
    write_frame: usize,
    written: u64,
}

impl StereoHistory {
    pub fn new(seconds: f64, rate: f64) -> Self {
        let frames = (seconds * rate) as usize;
        Self {
            rate,
            frames,
            data: vec![0.0; frames * 2],
            write_frame: 0,
            written: 0,
        }
    }

    pub fn push_stereo(&mut self, left: &[f32], right: &[f32]) {
        if self.frames == 0 {
            return;
        }
        let n = left.len().min(right.len());
        for i in 0..n {
            let pos = self.write_frame * 2;
            self.data[pos] = left[i];
            self.data[pos + 1] = right[i];
            self.write_frame += 1;
            if self.write_frame == self.frames {
                self.write_frame = 0;
            }
            self.written += 1;
        }
    }

    pub fn written_frames(&self) -> u64 {
        self.written
    }

    pub fn oldest_frames(&self) -> u64 {
        self.written.saturating_sub(self.frames as u64)
    }

    pub fn retained_s(&self) -> f64 {
        self.frames as f64 / self.rate
    }

    /// Copy `[start, start+len)` interleaved stereo frames, clamped.
    pub fn slice_interleaved(&self, start: u64, len_frames: usize) -> Vec<f32> {
        let oldest = self.oldest_frames();
        let start = start.max(oldest);
        let end = (start + len_frames as u64).min(self.written);
        if end <= start || self.frames == 0 {
            return Vec::new();
        }
        let mut out = Vec::with_capacity(((end - start) * 2) as usize);
        for abs in start..end {
            let idx = ((abs % self.frames as u64) as usize) * 2;
            out.push(self.data[idx]);
            out.push(self.data[idx + 1]);
        }
        out
    }
}

/// Packet-burst playback owned by the UI and drained by the audio callback.
/// Replacing the contents stops any burst already in progress.
pub struct PlaybackState {
    /// Mono samples or interleaved stereo depending on `channels`.
    pub samples: Vec<f32>,
    /// Playback position in frames.
    pub pos: usize,
    pub channels: u16,
    pub active: bool,
}

pub fn playback_state() -> Arc<Mutex<PlaybackState>> {
    Arc::new(Mutex::new(PlaybackState {
        samples: Vec::new(),
        pos: 0,
        channels: 1,
        active: false,
    }))
}

/// Streaming recorder for the sound-card output (what the operator hears:
/// monitored channel audio, packet replays and all).  The writer is created
/// at the device's rate/channel count so the WAV plays back at the right
/// pitch.
/// Load a WAV file as mono 48 kHz float samples for playback by the monitor
/// mix.  Supports 16-bit PCM and 32-bit float; multi-channel files are mixed
/// down and other sample rates are resampled with the same cubic resampler
/// used by the live audio path.
pub fn load_wav_mono_48k(path: &Path) -> Result<Vec<f32>, String> {
    let (samples, channels) = load_wav_48k(path)?;
    if channels == 2 {
        Ok(samples
            .as_chunks::<2>()
            .0
            .iter()
            .map(|frame| 0.5 * (frame[0] + frame[1]))
            .collect())
    } else {
        Ok(samples)
    }
}

/// Load a WAV file for monitor playback.  Mono files return `(mono, 1)`;
/// stereo files return interleaved L/R at 48 kHz with channel count 2.
/// Files with more than two channels are mixed down to mono.
pub fn load_wav_48k(path: &Path) -> Result<(Vec<f32>, u16), String> {
    let mut reader = hound::WavReader::open(path)
        .map_err(|error| format!("cannot open WAV {}: {error}", path.display()))?;
    let spec = reader.spec();
    if spec.channels == 0 || spec.sample_rate == 0 {
        return Err("WAV has no channels or sample rate".into());
    }
    let samples: Vec<f32> = match (spec.sample_format, spec.bits_per_sample) {
        (hound::SampleFormat::Float, 32) => reader
            .samples::<f32>()
            .collect::<Result<Vec<_>, _>>()
            .map_err(|error| format!("cannot read WAV samples: {error}"))?,
        (hound::SampleFormat::Int, 16) => reader
            .samples::<i16>()
            .collect::<Result<Vec<_>, _>>()
            .map_err(|error| format!("cannot read WAV samples: {error}"))?
            .into_iter()
            .map(|sample| sample as f32 / 32768.0)
            .collect(),
        _ => {
            return Err(format!(
                "unsupported WAV format: {} bit {:?}",
                spec.bits_per_sample, spec.sample_format
            ));
        }
    };
    let src_channels = spec.channels as usize;
    let (data, channels): (Vec<f32>, u16) = match src_channels {
        1 => (samples, 1),
        2 => (samples, 2),
        n => (
            samples
                .chunks_exact(n)
                .map(|frame| frame.iter().copied().sum::<f32>() / n as f32)
                .collect(),
            1,
        ),
    };
    if spec.sample_rate == AUDIO_RATE as u32 {
        return Ok((data, channels));
    }
    let input_rate = spec.sample_rate as f64;
    if channels == 1 {
        let mut resampler = CubicResampler::new(input_rate, AUDIO_RATE);
        let mut out = Vec::new();
        resampler.process(&data, &mut out);
        Ok((out, 1))
    } else {
        let left: Vec<f32> = data.iter().step_by(2).copied().collect();
        let right: Vec<f32> = data.iter().skip(1).step_by(2).copied().collect();
        let mut lr = CubicResampler::new(input_rate, AUDIO_RATE);
        let mut rr = CubicResampler::new(input_rate, AUDIO_RATE);
        let (mut l_out, mut r_out) = (Vec::new(), Vec::new());
        lr.process(&left, &mut l_out);
        rr.process(&right, &mut r_out);
        let frames = l_out.len().min(r_out.len());
        let mut out = Vec::with_capacity(frames * 2);
        for i in 0..frames {
            out.push(l_out[i]);
            out.push(r_out[i]);
        }
        Ok((out, 2))
    }
}
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct WavFileInfo {
    pub path: PathBuf,
    pub name: String,
    pub bytes: u64,
}

/// Newest `.wav` files in `dir`, at most `limit`, newest first.
pub fn recent_wav_files(dir: &Path, limit: usize) -> Vec<WavFileInfo> {
    let Ok(entries) = std::fs::read_dir(dir) else {
        return Vec::new();
    };
    let mut files: Vec<(std::time::SystemTime, WavFileInfo)> = entries
        .filter_map(|entry| entry.ok())
        .map(|entry| entry.path())
        .filter(|path| path.extension().is_some_and(|ext| ext == "wav"))
        .filter_map(|path| {
            let metadata = std::fs::metadata(&path).ok()?;
            let modified = metadata.modified().ok()?;
            let name = path.file_name()?.to_string_lossy().into_owned();
            let bytes = metadata.len();
            Some((modified, WavFileInfo { path, name, bytes }))
        })
        .collect();
    files.sort_by(|a, b| b.0.cmp(&a.0).then_with(|| b.1.name.cmp(&a.1.name)));
    files
        .into_iter()
        .take(limit)
        .map(|(_, info)| info)
        .collect()
}

/// A free path in `dir` for `stem.extension`, adding `-2`, `-3`, ... if it
/// already exists so rapid restarts cannot overwrite an earlier recording.
pub fn unique_file_path(dir: &Path, stem: &str, extension: &str) -> PathBuf {
    let mut candidate = dir.join(format!("{stem}.{extension}"));
    let mut counter = 2usize;
    while candidate.exists() {
        candidate = dir.join(format!("{stem}-{counter}.{extension}"));
        counter += 1;
    }
    candidate
}

#[derive(Default)]
pub struct AudioRecording {
    sample_rate: u32,
    channels: u16,
    writer: Option<hound::WavWriter<BufWriter<File>>>,
    path: Option<PathBuf>,
    frames: u64,
    error: Option<String>,
}

impl AudioRecording {
    fn set_device(&mut self, sample_rate: u32, channels: u16) {
        self.sample_rate = sample_rate.max(1);
        self.channels = channels.max(1);
    }

    /// Start a recording in `dir`; returns the WAV path.
    pub fn start(&mut self, dir: &Path) -> Result<PathBuf, String> {
        self.stop();
        std::fs::create_dir_all(dir).map_err(|error| format!("audio recording: {error}"))?;
        let stem = format!("audio-{}", chrono::Local::now().format("%Y%m%dT%H%M%S%.3f"));
        let path = unique_file_path(dir, &stem, "wav");
        let spec = hound::WavSpec {
            channels: self.channels,
            sample_rate: self.sample_rate,
            bits_per_sample: 16,
            sample_format: hound::SampleFormat::Int,
        };
        let writer = hound::WavWriter::create(&path, spec)
            .map_err(|error| format!("audio recording: {error}"))?;
        self.writer = Some(writer);
        self.path = Some(path.clone());
        self.frames = 0;
        self.error = None;
        Ok(path)
    }

    /// Append one callback's interleaved output samples.
    pub fn write(&mut self, data: &[f32]) {
        let Some(writer) = self.writer.as_mut() else {
            return;
        };
        for &sample in data {
            let value = (sample.clamp(-1.0, 1.0) * 32767.0) as i16;
            if let Err(error) = writer.write_sample(value) {
                self.error = Some(format!("audio recording: {error}"));
                self.writer = None;
                return;
            }
        }
        self.frames += (data.len() / usize::from(self.channels.max(1))) as u64;
    }

    /// Finish the WAV (header sizes are written on finalise).
    pub fn stop(&mut self) {
        if let Some(writer) = self.writer.take() {
            let _ = writer.finalize();
        }
    }

    pub fn is_recording(&self) -> bool {
        self.writer.is_some()
    }

    /// (path, frames, seconds, latest error) for the status line.
    pub fn status(&self) -> Option<(&Path, u64, f64, Option<&str>)> {
        let path = self.path.as_deref()?;
        let seconds = self.frames as f64 / f64::from(self.sample_rate.max(1));
        Some((path, self.frames, seconds, self.error.as_deref()))
    }

    pub fn take_error(&mut self) -> Option<String> {
        self.error.take()
    }
}

/// Per-channel demodulated audio recording (48 kHz 16-bit WAV; mono except
/// WFM, which records stereo).
#[derive(Default)]
pub struct ChannelRecording {
    writer: Option<hound::WavWriter<BufWriter<File>>>,
    path: Option<PathBuf>,
    frames: u64,
    channels: u16,
    error: Option<String>,
}

impl ChannelRecording {
    pub fn start(&mut self, dir: &Path, channel_id: u32) -> Result<PathBuf, String> {
        self.start_with_channels(dir, channel_id, 1)
    }

    /// Start a stereo 48 kHz 16-bit WAV for a WFM channel.
    pub fn start_stereo(&mut self, dir: &Path, channel_id: u32) -> Result<PathBuf, String> {
        self.start_with_channels(dir, channel_id, 2)
    }

    fn start_with_channels(
        &mut self,
        dir: &Path,
        channel_id: u32,
        channels: u16,
    ) -> Result<PathBuf, String> {
        self.stop();
        std::fs::create_dir_all(dir).map_err(|error| format!("channel recording: {error}"))?;
        let stem = format!(
            "channel-CH{}-{}",
            channel_id,
            chrono::Local::now().format("%Y%m%dT%H%M%S%.3f")
        );
        let path = unique_file_path(dir, &stem, "wav");
        self.channels = channels.max(1);
        let spec = hound::WavSpec {
            channels: self.channels,
            sample_rate: AUDIO_RATE as u32,
            bits_per_sample: 16,
            sample_format: hound::SampleFormat::Int,
        };
        let writer = hound::WavWriter::create(&path, spec)
            .map_err(|error| format!("channel recording: {error}"))?;
        self.writer = Some(writer);
        self.path = Some(path.clone());
        self.frames = 0;
        self.error = None;
        Ok(path)
    }

    pub fn channels(&self) -> u16 {
        self.channels.max(1)
    }

    /// Append mono demodulated audio samples.  For a stereo recorder the
    /// mono samples are duplicated into both channels.
    pub fn write(&mut self, samples: &[f32]) {
        if self.channels() == 2 {
            let interleaved: Vec<f32> = samples
                .iter()
                .flat_map(|&sample| [sample, sample])
                .collect();
            self.write_interleaved(&interleaved);
        } else {
            self.write_interleaved(samples);
        }
    }

    /// Append interleaved samples for the configured channel count.
    pub fn write_interleaved(&mut self, samples: &[f32]) {
        let Some(writer) = self.writer.as_mut() else {
            return;
        };
        for &sample in samples {
            let value = (sample.clamp(-1.0, 1.0) * 32767.0) as i16;
            if let Err(error) = writer.write_sample(value) {
                self.error = Some(format!("channel recording: {error}"));
                self.writer = None;
                return;
            }
        }
        self.frames += (samples.len() / usize::from(self.channels.max(1))) as u64;
    }

    pub fn stop(&mut self) {
        if let Some(writer) = self.writer.take() {
            let _ = writer.finalize();
        }
    }

    pub fn is_recording(&self) -> bool {
        self.writer.is_some()
    }

    pub fn status(&self) -> Option<(&Path, u64, f64, Option<&str>)> {
        let path = self.path.as_deref()?;
        let seconds = self.frames as f64 / AUDIO_RATE;
        Some((path, self.frames, seconds, self.error.as_deref()))
    }
}

pub struct AudioOutput {
    _stream: cpal::Stream,
    pub device_name: String,
    pub sample_rate: u32,
}

/// Names of the sound-card output devices, sorted and de-duplicated.
pub fn output_devices() -> Vec<String> {
    let host = cpal::default_host();
    let mut names: Vec<String> = host
        .output_devices()
        .map(|devices| {
            devices
                .filter_map(|device| device.description().ok().map(|d| d.to_string()))
                .collect()
        })
        .unwrap_or_default();
    names.sort();
    names.dedup();
    names
}

impl AudioOutput {
    pub fn open(
        consumer: rtrb::Consumer<f32>,
        stats: Arc<MonitorStats>,
        volume: Arc<AtomicU32>,
        playback: Arc<Mutex<PlaybackState>>,
        recording: Arc<Mutex<AudioRecording>>,
    ) -> Result<Self> {
        Self::open_named(consumer, stats, volume, playback, recording, None)
    }

    /// Open a named output device (`None` or an empty name uses the system
    /// default).  A name that no longer exists is an error so the caller can
    /// fall back explicitly rather than silently routing to another device.
    pub fn open_named(
        consumer: rtrb::Consumer<f32>,
        stats: Arc<MonitorStats>,
        volume: Arc<AtomicU32>,
        playback: Arc<Mutex<PlaybackState>>,
        recording: Arc<Mutex<AudioRecording>>,
        requested: Option<&str>,
    ) -> Result<Self> {
        let host = cpal::default_host();
        let requested = requested.filter(|name| !name.is_empty());
        let device = match requested {
            Some(name) => host
                .output_devices()
                .map_err(|error| anyhow!("listing output devices: {error}"))?
                .find(|device| {
                    device
                        .description()
                        .map(|description| description.to_string())
                        .is_ok_and(|found| found == name)
                })
                .ok_or_else(|| anyhow!("output device \"{name}\" not found"))?,
            None => host
                .default_output_device()
                .ok_or_else(|| anyhow!("no audio output device"))?,
        };
        let name = device
            .description()
            .map(|d| d.to_string())
            .unwrap_or_else(|_| "default output".into());
        let supported = device
            .default_output_config()
            .context("querying default output config")?;
        let sample_format = supported.sample_format();
        let default_config: cpal::StreamConfig = supported.config();
        let channels = default_config.channels as usize;
        let device_rate = default_config.sample_rate as f64;
        let resampler = if (device_rate - AUDIO_RATE).abs() > 1.0 {
            Some(StereoResampler {
                left: CubicResampler::new(AUDIO_RATE, device_rate),
                right: CubicResampler::new(AUDIO_RATE, device_rate),
            })
        } else {
            None
        };
        if sample_format != cpal::SampleFormat::F32 {
            return Err(anyhow!(
                "unsupported audio sample format {sample_format:?}; need f32"
            ));
        }
        let state = Arc::new(Mutex::new(OutputCallbackState {
            consumer,
            resampler,
            scratch: OutputScratch::default(),
            was_playing: false,
        }));
        recording
            .lock()
            .set_device(device_rate as u32, channels as u16);
        let recording_for_stream = recording.clone();
        let volume_for_stream = volume.clone();
        let playback_for_stream = playback.clone();
        let stats_for_stream = stats.clone();

        let make_stream = |config: cpal::StreamConfig,
                           state: Arc<Mutex<OutputCallbackState>>|
         -> Result<cpal::Stream, cpal::Error> {
            let volume = volume_for_stream.clone();
            let playback = playback_for_stream.clone();
            let recording = recording_for_stream.clone();
            let stats = stats_for_stream.clone();
            let channels = config.channels as usize;
            device.build_output_stream(
                config,
                move |data: &mut [f32], info: &cpal::OutputCallbackInfo| {
                    let now = Instant::now();
                    let consumed_before = stats.consumed_frames();
                    let mut consumed = 0usize;
                    let mut discarded = 0usize;
                    if let Some(mut guard) = state.try_lock() {
                        let OutputCallbackState {
                            consumer,
                            resampler,
                            scratch,
                            was_playing,
                        } = &mut *guard;
                        let counts = fill_output(
                            data,
                            channels,
                            consumer,
                            resampler,
                            scratch,
                            &volume,
                            &playback,
                            was_playing,
                        );
                        consumed = counts.consumed;
                        discarded = counts.discarded;
                    } else {
                        data.fill(0.0);
                    }
                    // The first input frame consumed by this callback is
                    // output starting at the device's reported playback
                    // instant.  Map that to the ring frame audible right now.
                    let timestamp = info.timestamp();
                    let lead = timestamp
                        .playback
                        .checked_duration_since(timestamp.callback)
                        .unwrap_or_default();
                    let lead_frames = (lead.as_secs_f64() * AUDIO_RATE).round() as u64;
                    let audible = consumed_before.saturating_sub(lead_frames);
                    stats.record_callback(consumed, discarded, audible, now);
                    if let Some(mut recording) = recording.try_lock() {
                        recording.write(data);
                    }
                },
                |err| eprintln!("audio output error: {err}"),
                None,
            )
        };
        // Ask for a short period so filter/audio changes are heard promptly.
        // Some backends reject fixed periods; fall back to their default.
        let mut config = default_config.clone();
        config.buffer_size =
            cpal::BufferSize::Fixed(preferred_buffer_size(supported.buffer_size().clone()));
        let stream = match make_stream(config, state.clone()) {
            Ok(stream) => stream,
            Err(_) => make_stream(default_config, state)?,
        };
        stream.play()?;
        Ok(Self {
            _stream: stream,
            device_name: name,
            sample_rate: device_rate as u32,
        })
    }
}

struct OutputCallbackState {
    consumer: rtrb::Consumer<f32>,
    resampler: Option<StereoResampler>,
    scratch: OutputScratch,
    was_playing: bool,
}

/// Target output period in frames.  Small enough for responsive control
/// changes (~20 ms at 48 kHz) without stressing the audio callback.
const TARGET_PERIOD_FRAMES: u32 = 1024;

fn preferred_buffer_size(supported: cpal::SupportedBufferSize) -> u32 {
    match supported {
        cpal::SupportedBufferSize::Range { min, max } => {
            TARGET_PERIOD_FRAMES.clamp(min.max(1), max.max(min.max(1)))
        }
        cpal::SupportedBufferSize::Unknown => TARGET_PERIOD_FRAMES,
    }
}

struct StereoResampler {
    left: CubicResampler,
    right: CubicResampler,
}

#[derive(Default)]
struct OutputScratch {
    /// Interleaved stereo output frames for the current callback.
    pending: Vec<f32>,
    /// Interleaved stereo input read from the monitor ring.
    input: Vec<f32>,
    left: Vec<f32>,
    right: Vec<f32>,
    left_out: Vec<f32>,
    right_out: Vec<f32>,
    /// Resampler output produced ahead of the callback period and carried to
    /// the next callback (interleaved stereo; `resampled_pos` is the next
    /// unread sample).  Keeping the excess keeps the input/output frame
    /// accounting exact when the device rate differs from 48 kHz.
    resampled: Vec<f32>,
    resampled_pos: usize,
}

/// Input frames taken from the monitor ring by one output callback.
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
struct FillCounts {
    /// Input frames whose samples were written to the output buffer.
    consumed: usize,
    /// Live frames discarded because a packet-burst playback just finished.
    discarded: usize,
}

#[allow(clippy::too_many_arguments)]
fn fill_output(
    data: &mut [f32],
    channels: usize,
    consumer: &mut rtrb::Consumer<f32>,
    resampler: &mut Option<StereoResampler>,
    scratch: &mut OutputScratch,
    volume: &AtomicU32,
    playback: &Arc<Mutex<PlaybackState>>,
    was_playing: &mut bool,
) -> FillCounts {
    let gain = f32::from_bits(volume.load(Ordering::Relaxed));
    let channels = channels.max(1);
    let frames = data.len() / channels;
    scratch.pending.clear();
    scratch.pending.resize(frames * 2, 0.0);
    let mut counts = FillCounts::default();

    // A packet burst takes priority over live audio.  The UI replaces the
    // whole buffer on each Play, so two clicks never queue two copies.
    let mut playing = false;
    match playback.try_lock() {
        Some(mut pb) if pb.active => {
            *was_playing = true;
            let source_channels = usize::from(pb.channels.max(1));
            let total_frames = pb.samples.len() / source_channels;
            let remaining = total_frames.saturating_sub(pb.pos);
            let n = frames.min(remaining);
            let fade = (AUDIO_RATE as usize / 200).max(1); // 5 ms
            for i in 0..n {
                let frame = pb.pos + i;
                let mut fade_gain = 1.0f32;
                if frame < fade {
                    fade_gain = frame as f32 / fade as f32;
                }
                if remaining - i <= fade {
                    fade_gain *= (remaining - i) as f32 / fade as f32;
                }
                let (left, right) = if source_channels >= 2 {
                    (
                        pb.samples[frame * source_channels],
                        pb.samples[frame * source_channels + 1],
                    )
                } else {
                    let s = pb.samples[frame];
                    (s, s)
                };
                scratch.pending[2 * i] = left * fade_gain * gain;
                scratch.pending[2 * i + 1] = right * fade_gain * gain;
            }
            pb.pos += n;
            if pb.pos >= total_frames {
                pb.active = false;
            }
            playing = true;
        }
        Some(_) if *was_playing => {
            // Discard live audio that accumulated while the burst played so
            // it cannot reappear as a delayed echo.
            let slots = consumer.slots();
            if slots > 0
                && let Ok(chunk) = consumer.read_chunk(slots)
            {
                counts.discarded = slots / 2;
                chunk.commit_all();
            }
            *was_playing = false;
        }
        Some(_) => {}
        None => {
            // UI is replacing the buffer; stay silent for this callback.
        }
    }
    if !playing {
        if let Some(r) = resampler.as_mut() {
            let ratio = r.left.input_rate() / r.left.output_rate();
            let mut out_frames = 0usize;
            loop {
                // Use output already produced ahead of this callback first.
                let avail_out = (scratch.resampled.len() - scratch.resampled_pos) / 2;
                if avail_out > 0 {
                    let take = avail_out.min(frames - out_frames);
                    for i in 0..take {
                        let src = scratch.resampled_pos + 2 * i;
                        let dst = 2 * (out_frames + i);
                        scratch.pending[dst] = scratch.resampled[src];
                        scratch.pending[dst + 1] = scratch.resampled[src + 1];
                    }
                    out_frames += take;
                    scratch.resampled_pos += take * 2;
                    if scratch.resampled_pos >= scratch.resampled.len() {
                        scratch.resampled.clear();
                        scratch.resampled_pos = 0;
                    }
                }
                if out_frames >= frames {
                    break;
                }
                let remaining_out = frames - out_frames;
                let need_frames = ((remaining_out as f64 * ratio).ceil() as usize + 8).max(8);
                let avail = consumer.slots().min(need_frames * 2);
                if avail == 0 {
                    break;
                }
                scratch.input.clear();
                if let Ok(chunk) = consumer.read_chunk(avail) {
                    let (a, b) = chunk.as_slices();
                    scratch.input.extend_from_slice(a);
                    scratch.input.extend_from_slice(b);
                    chunk.commit_all();
                }
                let input_frames = scratch.input.len() / 2;
                if input_frames == 0 {
                    break;
                }
                counts.consumed += input_frames;
                scratch.left.clear();
                scratch.right.clear();
                scratch.left.reserve(input_frames);
                scratch.right.reserve(input_frames);
                for i in 0..input_frames {
                    scratch.left.push(scratch.input[2 * i]);
                    scratch.right.push(scratch.input[2 * i + 1]);
                }
                scratch.left_out.clear();
                scratch.right_out.clear();
                r.left.process(&scratch.left, &mut scratch.left_out);
                r.right.process(&scratch.right, &mut scratch.right_out);
                let produced =
                    scratch.left_out.len().min(scratch.right_out.len());
                for i in 0..produced {
                    scratch.resampled.push(scratch.left_out[i]);
                    scratch.resampled.push(scratch.right_out[i]);
                }
            }
        } else {
            let want = frames * 2;
            if let Ok(chunk) = consumer.read_chunk(want) {
                let (a, b) = chunk.as_slices();
                let mut i = 0usize;
                for &s in a.iter().chain(b.iter()) {
                    if i < want {
                        scratch.pending[i] = s;
                        i += 1;
                    }
                }
                counts.consumed = i / 2;
                chunk.commit_all();
            }
        }
    }
    for (frame, out) in data.chunks_mut(channels).enumerate() {
        let l = scratch.pending[2 * frame] * gain;
        let r = scratch.pending[2 * frame + 1] * gain;
        if channels == 1 {
            out[0] = 0.5 * (l + r);
        } else {
            out[0] = l;
            out[1] = r;
            for value in out.iter_mut().skip(2) {
                *value = 0.0;
            }
        }
    }
    counts
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn preferred_buffer_size_stays_in_supported_range() {
        assert_eq!(
            preferred_buffer_size(cpal::SupportedBufferSize::Unknown),
            TARGET_PERIOD_FRAMES
        );
        assert_eq!(
            preferred_buffer_size(cpal::SupportedBufferSize::Range { min: 64, max: 4096 }),
            TARGET_PERIOD_FRAMES
        );
        assert_eq!(
            preferred_buffer_size(cpal::SupportedBufferSize::Range {
                min: 2048,
                max: 8192
            }),
            2048
        );
        assert_eq!(
            preferred_buffer_size(cpal::SupportedBufferSize::Range { min: 64, max: 512 }),
            512
        );
    }

    #[test]
    fn packet_playback_replaces_previous_burst_and_fades() {
        let (producer, mut consumer) = rtrb::RingBuffer::new(4096);
        drop(producer);
        let playback = playback_state();
        {
            let mut state = playback.lock();
            state.samples = vec![1.0; 480];
            state.pos = 0;
            state.active = true;
        }
        let volume = AtomicU32::new(1.0f32.to_bits());
        let mut scratch = OutputScratch::default();
        let mut was_playing = false;
        let mut data = vec![0.0f32; 200];
        fill_output(
            &mut data,
            1,
            &mut consumer,
            &mut None,
            &mut scratch,
            &volume,
            &playback,
            &mut was_playing,
        );
        assert!(data[0].abs() < 0.01, "fade-in missing: {}", data[0]);
        assert!(data[100] > 0.2, "burst missing: {}", data[100]);
        assert!(playback.lock().active, "burst should not be complete yet");

        // A second Play must replace the remaining burst, not append to it.
        {
            let mut state = playback.lock();
            state.samples = vec![0.5; 480];
            state.pos = 0;
            state.active = true;
        }
        let mut data2 = vec![0.0f32; 480];
        fill_output(
            &mut data2,
            1,
            &mut consumer,
            &mut None,
            &mut scratch,
            &volume,
            &playback,
            &mut was_playing,
        );
        assert!(
            data2[240] > 0.45 && data2[240] < 0.55,
            "wrong burst: {}",
            data2[240]
        );
        assert!(!playback.lock().active);
    }

    #[test]
    fn monitor_bus_partial_write_keeps_audio_flowing_when_ring_is_small() {
        let (bus, mut consumer) = MonitorBus::new(2);
        bus.push_stereo(&[0.1, 0.2, 0.3, 0.4], &[-0.1, -0.2, -0.3, -0.4]);
        assert_eq!(bus.free(), 0);
        let mut out = vec![0.0f32; 4];
        if let Ok(chunk) = consumer.read_chunk(4) {
            let (a, b) = chunk.as_slices();
            out.clear();
            out.extend_from_slice(a);
            out.extend_from_slice(b);
            chunk.commit_all();
        }
        assert_eq!(out, vec![0.1, -0.1, 0.2, -0.2]);
    }

    #[test]
    fn monitor_bus_carries_stereo_and_downmixes_to_mono() {
        let (bus, mut consumer) = MonitorBus::new(64);
        bus.push_stereo(&[0.1, 0.3], &[-0.1, -0.3]);
        let volume = AtomicU32::new(1.0f32.to_bits());
        let playback = playback_state();
        let mut scratch = OutputScratch::default();
        let mut was_playing = false;
        let mut stereo = vec![0.0f32; 4]; // 2 frames, 2 channels
        fill_output(
            &mut stereo,
            2,
            &mut consumer,
            &mut None,
            &mut scratch,
            &volume,
            &playback,
            &mut was_playing,
        );
        assert_eq!(stereo, vec![0.1, -0.1, 0.3, -0.3]);

        let (bus, mut consumer) = MonitorBus::new(64);
        bus.push(&[0.4, 0.2]);
        let mut mono = vec![0.0f32; 2];
        fill_output(
            &mut mono,
            1,
            &mut consumer,
            &mut None,
            &mut scratch,
            &volume,
            &playback,
            &mut was_playing,
        );
        assert_eq!(mono, vec![0.4, 0.2]);

        let (bus, mut consumer) = MonitorBus::new(64);
        bus.push(&[0.4, 0.2]);
        let mut duplicated = vec![0.0f32; 4];
        fill_output(
            &mut duplicated,
            2,
            &mut consumer,
            &mut None,
            &mut scratch,
            &volume,
            &playback,
            &mut was_playing,
        );
        assert_eq!(duplicated, vec![0.4, 0.4, 0.2, 0.2]);
    }

    #[test]
    fn stereo_wav_playback_preserves_left_and_right() {
        let (producer, mut consumer) = rtrb::RingBuffer::new(4096);
        drop(producer);
        let playback = playback_state();
        {
            let mut state = playback.lock();
            state.samples = vec![0.5, -0.25, 0.25, -0.5];
            state.channels = 2;
            state.pos = 0;
            state.active = true;
        }
        let volume = AtomicU32::new(1.0f32.to_bits());
        let mut scratch = OutputScratch::default();
        let mut was_playing = false;
        let mut data = vec![0.0f32; 4]; // 2 stereo frames
        fill_output(
            &mut data,
            2,
            &mut consumer,
            &mut None,
            &mut scratch,
            &volume,
            &playback,
            &mut was_playing,
        );
        let fade = (AUDIO_RATE as usize / 200).max(1) as f32;
        // Two frames total: frame 0 starts at full fade-in attenuation (0);
        // frame 1 is faded by both the fade-in and final-frame fade-out.
        assert!(data[0].abs() < 1e-6);
        let gain = (1.0 / fade) * (1.0 / fade);
        assert!((data[2] - 0.25 * gain).abs() < 1e-6);
        assert!((data[3] + 0.5 * gain).abs() < 1e-6);
    }

    #[test]
    fn stereo_monitor_resamples_channels_independently() {
        let (bus, mut consumer) = MonitorBus::new(4_096);
        let n = 480usize;
        let left = vec![0.5f32; n];
        let right = vec![-0.25f32; n];
        bus.push_stereo(&left, &right);
        let mut resampler = Some(StereoResampler {
            left: CubicResampler::new(AUDIO_RATE, 96_000.0),
            right: CubicResampler::new(AUDIO_RATE, 96_000.0),
        });
        let volume = AtomicU32::new(1.0f32.to_bits());
        let playback = playback_state();
        let mut scratch = OutputScratch::default();
        let mut was_playing = false;
        let mut data = vec![0.0f32; 800]; // 400 frames at 96 kHz stereo
        fill_output(
            &mut data,
            2,
            &mut consumer,
            &mut resampler,
            &mut scratch,
            &volume,
            &playback,
            &mut was_playing,
        );
        let frame = 300;
        assert!(
            (data[2 * frame] - 0.5).abs() < 0.01,
            "L {}",
            data[2 * frame]
        );
        assert!(
            (data[2 * frame + 1] + 0.25).abs() < 0.01,
            "R {}",
            data[2 * frame + 1]
        );
    }
}

#[cfg(test)]
mod recording_tests {
    use super::*;

    fn temp_dir(name: &str) -> PathBuf {
        let dir =
            std::env::temp_dir().join(format!("sdrstudio-audio-rec-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        dir
    }

    #[test]
    fn audio_recording_writes_a_playable_wav() {
        let dir = temp_dir("wav");
        let mut recording = AudioRecording::default();
        recording.set_device(48_000, 2);
        let path = recording.start(&dir).expect("start");
        assert!(recording.is_recording());
        recording.write(&[0.5, -0.5, 0.0, 1.0]);
        recording.stop();
        assert!(!recording.is_recording());

        let reader = hound::WavReader::open(&path).expect("open wav");
        let spec = reader.spec();
        assert_eq!(spec.channels, 2);
        assert_eq!(spec.sample_rate, 48_000);
        assert_eq!(spec.bits_per_sample, 16);
        assert_eq!(reader.len(), 4);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn audio_recording_reports_progress_and_stops() {
        let dir = temp_dir("status");
        let mut recording = AudioRecording::default();
        recording.set_device(8_000, 1);
        let path = recording.start(&dir).expect("start");
        recording.write(&[0.0; 400]);
        let (status_path, frames, seconds, error) = recording.status().expect("status");
        assert_eq!(status_path, path.as_path());
        assert_eq!(frames, 400);
        assert!((seconds - 0.05).abs() < 1e-9);
        assert!(error.is_none());
        recording.stop();
        let _ = std::fs::remove_dir_all(&dir);
    }
    #[test]
    fn stereo_history_wraps_and_clamps() {
        let mut h = StereoHistory::new(0.01, 1000.0); // 10 frames
        for i in 0..15u32 {
            h.push_stereo(&[i as f32], &[-(i as f32)]);
        }
        assert_eq!(h.written_frames(), 15);
        assert_eq!(h.oldest_frames(), 5);
        let all = h.slice_interleaved(0, 100);
        assert_eq!(all.len(), 20);
        assert_eq!(all[0], 5.0);
        assert_eq!(all[1], -5.0);
        assert_eq!(all[18], 14.0);
        assert_eq!(all[19], -14.0);
        assert!(h.slice_interleaved(14, 1).len() == 2);
    }

    #[test]
    fn mono_write_to_stereo_recorder_duplicates_channels() {
        let dir = temp_dir("channel-stereo-mono-write");
        let mut recording = ChannelRecording::default();
        let path = recording.start_stereo(&dir, 4).expect("start stereo");
        recording.write(&[0.5, -0.25]);
        recording.stop();
        let mut reader = hound::WavReader::open(&path).expect("open wav");
        assert_eq!(reader.spec().channels, 2);
        assert_eq!(reader.len(), 4);
        let samples: Vec<i16> = reader.samples::<i16>().map(|s| s.unwrap()).collect();
        assert_eq!(samples[0], samples[1]);
        assert_eq!(samples[2], samples[3]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn channel_recording_writes_a_stereo_wav() {
        let dir = temp_dir("channel-stereo");
        let mut recording = ChannelRecording::default();
        let path = recording.start_stereo(&dir, 3).expect("start stereo");
        assert_eq!(recording.channels(), 2);
        recording.write_interleaved(&[0.5, -0.5, 0.25, -0.25]);
        recording.stop();
        let mut reader = hound::WavReader::open(&path).expect("open wav");
        let spec = reader.spec();
        assert_eq!(spec.channels, 2);
        assert_eq!(spec.sample_rate, 48_000);
        assert_eq!(reader.len(), 4);
        let samples: Vec<i16> = reader.samples::<i16>().map(|s| s.unwrap()).collect();
        assert!((samples[0] as f32 / 32767.0 - 0.5).abs() < 1e-3);
        assert!((samples[1] as f32 / 32767.0 + 0.5).abs() < 1e-3);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn channel_recording_writes_a_mono_wav() {
        let dir = temp_dir("channel-wav");
        let mut recording = ChannelRecording::default();
        let path = recording.start(&dir, 3).expect("start");
        assert!(recording.is_recording());
        recording.write(&[0.25, -0.25, 0.5]);
        let (status_path, frames, seconds, error) = recording.status().expect("status");
        assert_eq!(status_path, path.as_path());
        assert_eq!(frames, 3);
        assert!((seconds - 3.0 / 48_000.0).abs() < 1e-9);
        assert!(error.is_none());
        recording.stop();
        assert!(!recording.is_recording());

        let reader = hound::WavReader::open(&path).expect("open wav");
        let spec = reader.spec();
        assert_eq!(spec.channels, 1);
        assert_eq!(spec.sample_rate, 48_000);
        assert_eq!(spec.bits_per_sample, 16);
        assert_eq!(reader.len(), 3);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn unique_file_path_avoids_overwriting() {
        let dir = temp_dir("unique");
        std::fs::create_dir_all(&dir).expect("mkdir");
        let first = unique_file_path(&dir, "clip", "wav");
        assert_eq!(first, dir.join("clip.wav"));
        std::fs::write(&first, b"x").expect("write");
        let second = unique_file_path(&dir, "clip", "wav");
        assert_eq!(second, dir.join("clip-2.wav"));
        std::fs::write(&second, b"x").expect("write");
        assert_eq!(
            unique_file_path(&dir, "clip", "wav"),
            dir.join("clip-3.wav")
        );
        let _ = std::fs::remove_dir_all(&dir);
    }
}

#[cfg(test)]
mod wav_playback_tests {
    use super::*;

    fn temp_dir(name: &str) -> PathBuf {
        let dir =
            std::env::temp_dir().join(format!("sdrstudio-wav-play-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp dir");
        dir
    }

    #[test]
    fn loads_and_resamples_wav_to_mono_48k() {
        let dir = temp_dir("load");
        let path = dir.join("tone.wav");
        let spec = hound::WavSpec {
            channels: 1,
            sample_rate: 24_000,
            bits_per_sample: 16,
            sample_format: hound::SampleFormat::Int,
        };
        let mut writer = hound::WavWriter::create(&path, spec).expect("create wav");
        for _ in 0..2400 {
            writer.write_sample(16_384i16).expect("write");
        }
        writer.finalize().expect("finalize");
        let samples = load_wav_mono_48k(&path).expect("load");
        assert!(
            (samples.len() as isize - 4800).abs() < 60,
            "unexpected resampled length {}",
            samples.len()
        );
        assert!(samples[samples.len() / 2] > 0.45);

        // Stereo 48 kHz is mixed down and keeps its rate.
        let stereo = dir.join("stereo.wav");
        let spec = hound::WavSpec {
            channels: 2,
            sample_rate: 48_000,
            bits_per_sample: 16,
            sample_format: hound::SampleFormat::Int,
        };
        let mut writer = hound::WavWriter::create(&stereo, spec).expect("create wav");
        for _ in 0..10 {
            writer.write_sample(16_384i16).expect("write L");
            writer.write_sample(-16_384i16).expect("write R");
        }
        writer.finalize().expect("finalize");
        let samples = load_wav_mono_48k(&stereo).expect("load stereo");
        assert_eq!(samples.len(), 10);
        assert!(samples.iter().all(|sample| sample.abs() < 0.001));
        let (interleaved, channels) = load_wav_48k(&stereo).expect("load stereo direct");
        assert_eq!(channels, 2);
        assert_eq!(interleaved.len(), 20);
        assert!((interleaved[0] - 0.5).abs() < 0.01);
        assert!((interleaved[1] + 0.5).abs() < 0.01);

        // Stereo 24 kHz resamples both channels independently.
        let stereo24 = dir.join("stereo24.wav");
        let spec = hound::WavSpec {
            channels: 2,
            sample_rate: 24_000,
            bits_per_sample: 16,
            sample_format: hound::SampleFormat::Int,
        };
        let mut writer = hound::WavWriter::create(&stereo24, spec).expect("create stereo24");
        for i in 0..2_400 {
            let l = if i < 1_200 { 16_384i16 } else { -16_384i16 };
            writer.write_sample(l).expect("L");
            writer.write_sample(8_192i16).expect("R");
        }
        writer.finalize().expect("finalize");
        let (resampled, channels) = load_wav_48k(&stereo24).expect("load stereo24");
        assert_eq!(channels, 2);
        assert!(
            (resampled.len() as isize - 9_600).abs() < 80,
            "{}",
            resampled.len()
        );
        let right: Vec<f32> = resampled.iter().skip(1).step_by(2).copied().collect();
        let mid = right.len() / 2;
        assert!(right[mid] > 0.2, "right channel {}", right[mid]);
        let left: Vec<f32> = resampled.iter().step_by(2).copied().collect();
        assert_ne!(left[0], left[left.len() - 1]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn recent_wav_files_lists_newest_and_skips_other_types() {
        let dir = temp_dir("list");
        std::fs::write(dir.join("a.wav"), [0u8; 10]).expect("write a");
        std::thread::sleep(std::time::Duration::from_millis(20));
        std::fs::write(dir.join("b.wav"), [0u8; 20]).expect("write b");
        std::fs::write(dir.join("c.iq"), [0u8; 30]).expect("write iq");
        std::fs::write(dir.join("note.txt"), [0u8; 40]).expect("write txt");
        let list = recent_wav_files(&dir, 10);
        let names: Vec<&str> = list.iter().map(|info| info.name.as_str()).collect();
        assert_eq!(names, vec!["b.wav", "a.wav"]);
        assert_eq!(list[0].bytes, 20);
        assert_eq!(recent_wav_files(&dir, 1).len(), 1);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn monitor_stats_track_written_consumed_and_audible_frames() {
        let (bus, _consumer) = MonitorBus::new(8_192);
        let stats = bus.stats();
        assert_eq!(bus.written_frames(), 0);
        assert_eq!(bus.push_stereo(&[0.1; 4_800], &[-0.1; 4_800]), 4_800);
        assert_eq!(bus.written_frames(), 4_800);
        let t0 = Instant::now();
        // 4_800 frames consumed; the first output frame of this callback
        // plays 20 ms later (960 frames), so ring frame 3_840 is audible now.
        stats.test_record_callback(4_800, 0, 3_840, t0);
        assert_eq!(stats.consumed_frames(), 4_800);
        assert_eq!(stats.audible_frame_at(t0), Some(3_840));
        // 10 ms later the anchor extrapolates at 48 kHz.
        let later = stats
            .audible_frame_at(t0 + std::time::Duration::from_millis(10))
            .unwrap();
        assert!((later as i64 - 4_320).abs() <= 1, "later={later}");
        // Never extrapolates beyond frames actually consumed.
        assert_eq!(
            stats.audible_frame_at(t0 + std::time::Duration::from_secs(1)),
            Some(4_800)
        );
    }

    #[test]
    fn resampler_carries_excess_output_between_callbacks() {
        let (bus, mut consumer) = MonitorBus::new(4_096);
        let frames_in = 480usize; // 10 ms at 48 kHz
        bus.push_stereo(&vec![0.5f32; frames_in], &vec![-0.25f32; frames_in]);
        let mut resampler = Some(StereoResampler {
            left: CubicResampler::new(AUDIO_RATE, 96_000.0),
            right: CubicResampler::new(AUDIO_RATE, 96_000.0),
        });
        let volume = AtomicU32::new(1.0f32.to_bits());
        let playback = playback_state();
        let mut scratch = OutputScratch::default();
        let mut was_playing = false;
        let mut consumed = 0usize;
        let mut nonzero = 0usize;
        // Three 400-frame callbacks at 96 kHz (1_200 output frames total)
        // must consume exactly 480 input frames and not discard resampled
        // output between callback boundaries.
        for _ in 0..3 {
            let mut data = vec![0.0f32; 800];
            let counts = fill_output(
                &mut data,
                2,
                &mut consumer,
                &mut resampler,
                &mut scratch,
                &volume,
                &playback,
                &mut was_playing,
            );
            consumed += counts.consumed;
            nonzero += data.chunks_exact(2).filter(|f| f[0] != 0.0).count();
        }
        assert_eq!(consumed, frames_in, "input frame accounting");
        // 4 input frames prime the cubic history; the rest must all reach
        // the output (the old code read +8 input frames per callback and
        // silently dropped the excess resampled output).
        assert!(
            nonzero >= 2 * (frames_in - 4),
            "expected ~952 resampled frames, got {nonzero}"
        );
    }

    #[test]
    fn history_skip_keeps_absolute_replay_indices_aligned() {
        let mut history = AudioHistory::new(1.0, 10.0); // 10-sample ring
        history.push(&[1.0, 2.0, 3.0, 4.0, 5.0]);
        history.skip(5); // simulated dropped-audio gap
        history.push(&[6.0, 7.0]);
        assert_eq!(history.written(), 12);
        let tail = history.slice(5, 5);
        assert_eq!(tail[..5], [0.0, 0.0, 0.0, 0.0, 0.0]);
        assert_eq!(history.slice(10, 2), [6.0, 7.0]);
        // A skip larger than the ring resets it but keeps timestamps.
        history.skip(100);
        assert_eq!(history.written(), 112);
        assert!(
            !history.contains(10, 2),
            "old audio aged out by the large skip"
        );
        assert_eq!(history.slice(102, 10), [0.0; 10]);
        history.push(&[8.0]);
        assert_eq!(history.slice(112, 1), [8.0]);
    }
}
