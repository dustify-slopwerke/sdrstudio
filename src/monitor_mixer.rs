//! Central 48 kHz monitor mixer for one or more radios.
//!
//! Each radio's DSP engine renders its own monitored-channel mix (including
//! per-channel volume and normalisation) and pushes stereo blocks into a
//! [`MonitorFeed`].  The mixer thread aligns all feeds, tracks clock drift
//! with per-feed cubic resampling, schedules DVB-T/DVB-T2 PTS-tagged audio
//! against the final [`MonitorBus`] frame timeline, and is the sole writer to
//! the sound-card bus.  This avoids two engines concatenating blocks on the
//! shared FIFO ring, and keeps DVB A/V sync anchored to the actual output
//! frame clock.
//!
//! The mix is for simultaneous listening, not sample-accurate synchronisation
//! between independent SDR clocks.

use std::collections::VecDeque;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use parking_lot::{Mutex, RwLock};

use crate::audio::{AUDIO_RATE, MonitorBus};
use crate::avsync::ProgramTimeline;
use crate::dsp::filters::CubicResampler;

/// Maximum queued stereo frames per radio feed (~1 s at 48 kHz).  Excess is
/// dropped oldest-first so a stalled mixer can never stall a DSP thread.
const FEED_MAX_FRAMES: usize = 48_000;
/// Target fill level for adaptive drift correction (~100 ms).
const TARGET_FEED_FRAMES: f64 = 4_800.0;
/// Mixer block size (10 ms at 48 kHz).
const MIX_BLOCK_FRAMES: usize = 480;
/// Initial output lead so the sound-card callback does not underrun right
/// after audio resumes.
const PREBUFFER_FRAMES: u64 = 2_400;
/// After this much silence, re-anchor the output pacing clock instead of
/// bursting catch-up blocks.
const IDLE_RESET: Duration = Duration::from_millis(250);
/// Keep advancing the DVB timeline through short gaps between chunks.
const DVB_ACTIVE_HOLD: Duration = Duration::from_millis(1_500);

/// PTS-tagged decoder audio handed from a radio engine to the mixer.
pub struct ScheduledDvbAudio {
    pub channel_id: u32,
    pub timeline: Arc<ProgramTimeline>,
    pub timeline_generation: u64,
    pub pts: Option<u64>,
    pub samples: Vec<f32>,
    /// Channel volume times the radio's monitor normalisation scale.
    pub gain: f32,
}

struct PendingDvb {
    channel_id: u32,
    timeline: Arc<ProgramTimeline>,
    timeline_generation: u64,
    pts: Option<u64>,
    pts_rem: u64,
    samples: Vec<f32>,
    offset_frames: usize,
    gain: f32,
}

impl PendingDvb {
    fn from_chunk(chunk: ScheduledDvbAudio) -> Self {
        Self {
            channel_id: chunk.channel_id,
            timeline: chunk.timeline,
            timeline_generation: chunk.timeline_generation,
            pts: chunk.pts,
            pts_rem: 0,
            samples: chunk.samples,
            offset_frames: 0,
            gain: chunk.gain,
        }
    }

    fn total_frames(&self) -> usize {
        self.samples.len() / 2
    }

    fn remaining_frames(&self) -> usize {
        self.total_frames().saturating_sub(self.offset_frames)
    }

    fn sample_slice(&self, skip: usize, frames: usize) -> &[f32] {
        let start = (self.offset_frames + skip) * 2;
        &self.samples[start..start + frames * 2]
    }

    fn consume(&mut self, frames: usize) {
        if frames == 0 {
            return;
        }
        self.offset_frames += frames;
        if let Some(pts) = self.pts {
            let num = frames as u64 * 15 + self.pts_rem;
            self.pts = Some(pts.wrapping_add(num / 8) & ((1u64 << 33) - 1));
            self.pts_rem = num % 8;
        }
    }
}

#[derive(Default)]
struct FeedQueue {
    samples: VecDeque<f32>,
    dropped: u64,
}

struct FeedInner {
    queue: Mutex<FeedQueue>,
    closed: AtomicBool,
}

struct MixerShared {
    feeds: Mutex<Vec<Arc<FeedInner>>>,
    dvb_in: Mutex<VecDeque<ScheduledDvbAudio>>,
    monitor_mask: Arc<AtomicU64>,
    monitor_enabled: Arc<AtomicBool>,
    monitor_paused: Arc<AtomicBool>,
}

/// Producer handle owned by one radio's DSP engine.
pub struct MonitorFeed {
    inner: Arc<FeedInner>,
    shared: Arc<MixerShared>,
}

impl MonitorFeed {
    /// Append one block of stereo frames.  Never blocks the DSP thread;
    /// overflowing feeds drop their oldest queued audio and count it.
    pub fn push_stereo(&self, left: &[f32], right: &[f32]) {
        let n = left.len().min(right.len());
        if n == 0 {
            return;
        }
        let mut q = self.inner.queue.lock();
        q.samples.reserve(n * 2);
        for i in 0..n {
            q.samples.push_back(left[i]);
            q.samples.push_back(right[i]);
        }
        let max_samples = FEED_MAX_FRAMES * 2;
        if q.samples.len() > max_samples {
            let excess = (q.samples.len() - max_samples) & !1;
            if excess > 0 {
                q.samples.drain(..excess);
                q.dropped += (excess / 2) as u64;
            }
        }
    }

    /// Queue PTS-tagged audio for placement on the output bus timeline.
    pub fn schedule_dvb(&self, chunk: ScheduledDvbAudio) {
        self.shared.dvb_in.lock().push_back(chunk);
    }

    /// Stereo frames dropped because the feed queue overflowed.
    pub fn dropped_frames(&self) -> u64 {
        self.inner.queue.lock().dropped
    }
}

impl Drop for MonitorFeed {
    fn drop(&mut self) {
        self.inner.closed.store(true, Ordering::Release);
    }
}

struct FeedMix {
    inner: Arc<FeedInner>,
    left: CubicResampler,
    right: CubicResampler,
    out_left: VecDeque<f32>,
    out_right: VecDeque<f32>,
    fill_ema: f64,
    gain: f32,
}

impl FeedMix {
    fn new(inner: Arc<FeedInner>) -> Self {
        Self {
            inner,
            left: CubicResampler::new(AUDIO_RATE, AUDIO_RATE),
            right: CubicResampler::new(AUDIO_RATE, AUDIO_RATE),
            out_left: VecDeque::new(),
            out_right: VecDeque::new(),
            fill_ema: TARGET_FEED_FRAMES,
            gain: 0.0,
        }
    }

    /// Render `frames` stereo frames into the mix, returning true when this
    /// feed contributed audio during the block.
    fn render(&mut self, frames: usize, mix_l: &mut [f32], mix_r: &mut [f32]) -> bool {
        let mut had_input = false;
        while self.out_left.len() < frames {
            let mut chunk_l: Vec<f32> = Vec::new();
            let mut chunk_r: Vec<f32> = Vec::new();
            let available = {
                let mut q = self.inner.queue.lock();
                let available = q.samples.len() / 2;
                if available > 0 {
                    let take = available.min(2_048);
                    chunk_l.reserve(take);
                    chunk_r.reserve(take);
                    for _ in 0..take {
                        if let Some(l) = q.samples.pop_front() {
                            chunk_l.push(l);
                        }
                        if let Some(r) = q.samples.pop_front() {
                            chunk_r.push(r);
                        }
                    }
                    self.fill_ema += (available as f64 - self.fill_ema) * 0.0005;
                }
                available
            };
            if available == 0 {
                break;
            }
            had_input = true;
            // Slightly stretch/compress each feed so its clock tracks the
            // sound-card clock; the smoothed fill rejects burst jitter.
            let ratio = (self.fill_ema / TARGET_FEED_FRAMES).clamp(0.997, 1.003);
            self.left.set_step(ratio);
            self.right.set_step(ratio);
            let mut ol = Vec::with_capacity(chunk_l.len() + 4);
            let mut or = Vec::with_capacity(chunk_r.len() + 4);
            self.left.process(&chunk_l, &mut ol);
            self.right.process(&chunk_r, &mut or);
            let n = ol.len().min(or.len());
            self.out_left.extend(ol.into_iter().take(n));
            self.out_right.extend(or.into_iter().take(n));
        }
        let closed = self.inner.closed.load(Ordering::Acquire);
        let g0 = self.gain;
        let step = frames as f32 / 240.0;
        if closed {
            self.gain = (self.gain - step).max(0.0);
        } else if had_input || !self.out_left.is_empty() {
            self.gain = (self.gain + step).min(1.0);
        }
        let g1 = self.gain;
        let mut emitted = had_input || !self.out_left.is_empty();
        for i in 0..frames {
            let g = g0 + (g1 - g0) * (i as f32 / frames.max(1) as f32);
            let l = self.out_left.pop_front().unwrap_or(0.0);
            let r = self.out_right.pop_front().unwrap_or(0.0);
            mix_l[i] += l * g;
            mix_r[i] += r * g;
        }
        if closed && self.finished() {
            self.gain = 0.0;
            emitted = false;
        }
        emitted
    }

    fn finished(&self) -> bool {
        self.inner.closed.load(Ordering::Acquire)
            && self.out_left.is_empty()
            && self.inner.queue.lock().samples.is_empty()
    }
}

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

struct MixerCore {
    shared: Arc<MixerShared>,
    feeds: Vec<FeedMix>,
    dvb_pending: VecDeque<PendingDvb>,
    dvb_active_until: Option<Instant>,
    limiter_gain: f32,
}

impl MixerCore {
    fn new(shared: Arc<MixerShared>) -> Self {
        Self {
            shared,
            feeds: Vec::new(),
            dvb_pending: VecDeque::new(),
            dvb_active_until: None,
            limiter_gain: 1.0,
        }
    }

    fn sync_feeds(&mut self) {
        let registered = self.shared.feeds.lock().clone();
        for inner in registered {
            if !self
                .feeds
                .iter()
                .any(|f| Arc::ptr_eq(&f.inner, &inner))
            {
                self.feeds.push(FeedMix::new(inner));
            }
        }
    }

    /// Produce one output block if there is audio or scheduled DVB audio to
    /// emit.  Returns false when the mixer is idle.
    fn pump(&mut self, bus: &Arc<MonitorBus>, now: Instant, frames: usize) -> bool {
        self.sync_feeds();
        {
            let chunks: Vec<ScheduledDvbAudio> = {
                let mut incoming = self.shared.dvb_in.lock();
                incoming.drain(..).collect()
            };
            for chunk in chunks {
                self.dvb_pending.push_back(PendingDvb::from_chunk(chunk));
                self.dvb_active_until = Some(now + DVB_ACTIVE_HOLD);
            }
        }
        let mask = self.shared.monitor_mask.load(Ordering::Relaxed);
        let channel_monitored =
            |id: u32| id != 0 && id < 64 && mask & (1u64 << id) != 0;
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
        let feed_has_audio = self.feeds.iter().any(|f| {
            let q = f.inner.queue.lock();
            !q.samples.is_empty() || !f.out_left.is_empty() || !f.inner.closed.load(Ordering::Acquire)
        });
        if !dvb_active && !feed_has_audio {
            self.feeds.retain(|f| !f.finished());
            return false;
        }
        if bus.free() < frames {
            return false;
        }
        let mut mix_l = vec![0.0f32; frames];
        let mut mix_r = vec![0.0f32; frames];
        let mut any_audio = false;
        for feed in self.feeds.iter_mut() {
            if feed.render(frames, &mut mix_l, &mut mix_r) {
                any_audio = true;
            }
        }
        if !any_audio && !dvb_active {
            self.feeds.retain(|f| !f.finished());
            return false;
        }
        let monitor_enabled = self.shared.monitor_enabled.load(Ordering::Relaxed)
            && !self.shared.monitor_paused.load(Ordering::Relaxed);
        let block_start = bus.written_frames();
        let block_start_i = block_start as i64;
        let block_end = block_start_i + frames as i64;
        let mut placements: Vec<(Arc<ProgramTimeline>, u64, u64, u64, u64)> = Vec::new();
        let mut local_ends: Vec<(Arc<ProgramTimeline>, i64)> = Vec::new();
        while let Some(mut front) = self.dvb_pending.pop_front() {
            let Some(pts) = front.pts else {
                continue;
            };
            let remaining = front.remaining_frames();
            if remaining == 0 {
                continue;
            }
            let timeline = front.timeline.clone();
            let base_end = timeline.audio_last_end_frame().map(|e| e as i64);
            let local_end = local_ends
                .iter()
                .find(|(t, _)| Arc::ptr_eq(t, &timeline))
                .map(|(_, e)| *e);
            let last_end = match (base_end, local_end) {
                (Some(a), Some(b)) => Some(a.max(b)),
                (Some(a), None) => Some(a),
                (None, Some(b)) => Some(b),
                (None, None) => None,
            };
            let mut target = timeline.audio_target_frame(pts, block_start, now);
            // Trim any predicted overlap from this chunk's head before
            // mixing so it is not added twice to audio already in the
            // buffer.
            let mut overlap_skip = 0usize;
            if let Some(end) = last_end
                && target < end
            {
                let overlap = (end - target) as usize;
                if overlap >= remaining {
                    continue;
                }
                overlap_skip = overlap;
                target = end;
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
            let take = (remaining - skip).min(frames - offset);
            if take == 0 {
                self.dvb_pending.push_front(front);
                break;
            }
            let gain = front.gain * if monitor_enabled { 1.0 } else { 0.0 };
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
                    mix_l[offset + i] += sl * gain;
                    mix_r[offset + i] += sr * gain;
                }
                let last = (take - 1) * 2;
                timeline.note_last_audio_sample(slice[last], slice[last + 1]);
            }
            front.consume(skip + take);
            let placed_end = start_frame as i64 + take as i64;
            if let Some(entry) = local_ends
                .iter_mut()
                .find(|(t, _)| Arc::ptr_eq(t, &timeline))
            {
                entry.1 = entry.1.max(placed_end);
            } else {
                local_ends.push((timeline.clone(), placed_end));
            }
            placements.push((timeline, start_frame, pts, skip as u64, take as u64));
            if front.remaining_frames() > 0 {
                self.dvb_pending.push_front(front);
                break;
            }
        }
        limit_stereo_mix(&mut mix_l, &mut mix_r, &mut self.limiter_gain);
        let written = bus.push_stereo(&mix_l, &mix_r);
        if written > 0 {
            let committed_end = block_start.saturating_add(written as u64);
            let recorded_at = Instant::now();
            for (timeline, start_frame, raw_pts, skip, placed) in placements {
                if start_frame >= committed_end {
                    continue;
                }
                let usable = (committed_end - start_frame).min(placed);
                if usable > 0 {
                    timeline.record_audio(start_frame, raw_pts, skip, usable, recorded_at);
                }
            }
        }
        self.feeds.retain(|f| !f.finished());
        true
    }
}

/// Owns the mixer thread and the shared feed/DVB state.
pub struct MonitorMixer {
    shared: Arc<MixerShared>,
    stop: Arc<AtomicBool>,
    thread: Mutex<Option<JoinHandle<()>>>,
}

impl MonitorMixer {
    pub fn new(
        monitor: Arc<RwLock<Arc<MonitorBus>>>,
        monitor_enabled: Arc<AtomicBool>,
        monitor_paused: Arc<AtomicBool>,
        monitor_mask: Arc<AtomicU64>,
    ) -> Arc<Self> {
        let shared = Arc::new(MixerShared {
            feeds: Mutex::new(Vec::new()),
            dvb_in: Mutex::new(VecDeque::new()),
            monitor_mask,
            monitor_enabled,
            monitor_paused,
        });
        let stop = Arc::new(AtomicBool::new(false));
        let thread_shared = shared.clone();
        let thread_stop = stop.clone();
        let join = std::thread::Builder::new()
            .name("monitor-mixer".into())
            .spawn(move || mixer_loop(thread_shared, monitor, thread_stop))
            .ok();
        Arc::new(Self {
            shared,
            stop,
            thread: Mutex::new(join),
        })
    }

    /// Create a feed for one radio; the mixer starts consuming it as soon as
    /// the engine pushes blocks.
    pub fn register_feed(&self) -> Arc<MonitorFeed> {
        let inner = Arc::new(FeedInner {
            queue: Mutex::new(FeedQueue::default()),
            closed: AtomicBool::new(false),
        });
        self.shared.feeds.lock().push(inner.clone());
        Arc::new(MonitorFeed {
            inner,
            shared: self.shared.clone(),
        })
    }

    pub fn stop(&self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(join) = self.thread.lock().take() {
            let _ = join.join();
        }
    }
}

impl Drop for MonitorMixer {
    fn drop(&mut self) {
        self.stop();
    }
}

fn mixer_loop(
    shared: Arc<MixerShared>,
    monitor: Arc<RwLock<Arc<MonitorBus>>>,
    stop: Arc<AtomicBool>,
) {
    let mut core = MixerCore::new(shared);
    let mut epoch = Instant::now();
    let mut emitted = 0u64;
    let mut last_push = Instant::now();
    while !stop.load(Ordering::Relaxed) {
        let now = Instant::now();
        if emitted > 0 && now.saturating_duration_since(last_push) > IDLE_RESET {
            epoch = now;
            emitted = 0;
        } else if emitted == 0 && now.saturating_duration_since(last_push) > IDLE_RESET {
            // Track a fresh epoch while idle so resuming does not burst a
            // huge catch-up backlog.
            epoch = now;
        }
        let bus = monitor.read().clone();
        let due = (now.saturating_duration_since(epoch).as_secs_f64() * AUDIO_RATE) as u64
            + PREBUFFER_FRAMES;
        let mut pushed = false;
        let mut budget = 8usize;
        while budget > 0 && emitted + MIX_BLOCK_FRAMES as u64 <= due {
            if bus.free() < MIX_BLOCK_FRAMES {
                break;
            }
            let pump_now = Instant::now();
            if !core.pump(&bus, pump_now, MIX_BLOCK_FRAMES) {
                break;
            }
            emitted += MIX_BLOCK_FRAMES as u64;
            last_push = Instant::now();
            pushed = true;
            budget -= 1;
        }
        if !pushed {
            std::thread::sleep(Duration::from_millis(2));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::audio::MonitorClock;
    use std::sync::atomic::AtomicBool;

    fn test_shared(mask: u64, enabled: bool) -> Arc<MixerShared> {
        Arc::new(MixerShared {
            feeds: Mutex::new(Vec::new()),
            dvb_in: Mutex::new(VecDeque::new()),
            monitor_mask: Arc::new(AtomicU64::new(mask)),
            monitor_enabled: Arc::new(AtomicBool::new(enabled)),
            monitor_paused: Arc::new(AtomicBool::new(false)),
        })
    }

    fn test_feed(shared: &Arc<MixerShared>) -> Arc<MonitorFeed> {
        let inner = Arc::new(FeedInner {
            queue: Mutex::new(FeedQueue::default()),
            closed: AtomicBool::new(false),
        });
        shared.feeds.lock().push(inner.clone());
        Arc::new(MonitorFeed {
            inner,
            shared: shared.clone(),
        })
    }

    #[test]
    fn two_feeds_sum_into_one_bus_block() {
        let shared = test_shared(0, true);
        let feed_a = test_feed(&shared);
        let feed_b = test_feed(&shared);
        let (bus, mut consumer) = MonitorBus::new(16_384);
        let mut core = MixerCore::new(shared.clone());
        // Let MixerCore pick up the registered feeds.
        core.sync_feeds();
        feed_a.push_stereo(&vec![0.25f32; 2_400], &vec![-0.25f32; 2_400]);
        feed_b.push_stereo(&vec![0.10f32; 2_400], &vec![0.20f32; 2_400]);
        // Render enough blocks to get past the feed fade-in.
        let mut left_sum = 0.0f32;
        let mut right_sum = 0.0f32;
        for _ in 0..4 {
            assert!(core.pump(&bus, Instant::now(), 480));
        }
        // The bus has 4 blocks of 480 frames (2 blocks from each feed were
        // devoted to ramp-in; check the steady portion exists and is a sum,
        // not a concatenation: the average of both channels matches the sum
        // of both feeds during fade-in).
        let frames = bus.written_frames() as usize;
        let mut got = vec![0.0f32; frames * 2];
        for slot in &mut got {
            *slot = consumer.pop().expect("bus frame");
        }
        for f in 0..frames {
            left_sum += got[2 * f];
            right_sum += got[2 * f + 1];
        }
        assert!(
            left_sum > 0.0 && (left_sum / frames as f32) > 0.05,
            "left={left_sum}"
        );
        assert!(
            right_sum < 0.0 && (right_sum / frames as f32) < -0.01,
            "right={right_sum}"
        );
        // Steady-state block: both feeds summed sample-by-sample (not
        // concatenated): left 0.25+0.10, right -0.25+0.20.
        let base = 3 * 480;
        for f in 40..440 {
            let idx = base + f;
            assert!(
                (got[2 * idx] - 0.35).abs() < 1e-3,
                "left frame {f}: {}",
                got[2 * idx]
            );
            assert!(
                (got[2 * idx + 1] + 0.05).abs() < 1e-3,
                "right frame {f}: {}",
                got[2 * idx + 1]
            );
        }
    }

    #[test]
    fn feed_overflow_drops_oldest_frames_and_counts() {
        let shared = test_shared(0, true);
        let feed = test_feed(&shared);
        let n = FEED_MAX_FRAMES + 100;
        let left: Vec<f32> = (0..n).map(|i| i as f32).collect();
        let right = left.clone();
        feed.push_stereo(&left, &right);
        assert_eq!(feed.dropped_frames(), 100);
        let (queue_len, first) = {
            let q = feed.inner.queue.lock();
            (q.samples.len() / 2, q.samples.front().copied())
        };
        assert_eq!(queue_len, FEED_MAX_FRAMES);
        assert_eq!(first, Some(100.0), "oldest frames dropped first");
    }

    #[test]
    fn dvb_chunk_is_placed_on_bus_timeline_and_recorded() {
        let shared = test_shared(1u64 << 1, true);
        let (bus, mut consumer) = MonitorBus::new(96_000);
        let clock = MonitorClock::new();
        clock.attach(bus.clone());
        let timeline = ProgramTimeline::new(7, Some(clock));
        timeline.set_audio_expected(true);
        let generation = timeline.generation();
        let frames = 4_800usize;
        let samples: Vec<f32> = vec![0.5f32; frames * 2];
        shared.dvb_in.lock().push_back(ScheduledDvbAudio {
            channel_id: 1,
            timeline: timeline.clone(),
            timeline_generation: generation,
            pts: Some(90_000),
            samples,
            gain: 1.0,
        });
        let mut core = MixerCore::new(shared.clone());
        let lead = crate::avsync::AUDIO_LEAD_FRAMES as usize;
        let target_end = lead + frames;
        let mut emitted = 0usize;
        while emitted < target_end + 480 {
            if bus.free() < 480 {
                break;
            }
            assert!(core.pump(&bus, Instant::now(), 480));
            emitted += 480;
            assert!(
                emitted <= target_end + 480 * 2,
                "DVB chunk was never placed (emitted {emitted})"
            );
        }
        let stats = timeline.stats();
        assert_eq!(stats.audio_frames_placed, frames as u64);
        assert_eq!(stats.audio_reanchors, 1);
        // Check the placed audio appears at the anchored bus frame.
        let total = bus.written_frames() as usize;
        for f in 0..total {
            let l = consumer.pop().expect("bus frame");
            let _r = consumer.pop();
            if (lead + 100..lead + frames - 100).contains(&f) {
                assert!((l - 0.5).abs() < 1e-4, "frame {f} sample {l}");
            }
        }
    }

    #[test]
    fn overlapping_dvb_chunk_is_trimmed_without_double_mix_or_click() {
        let shared = test_shared(1u64 << 1, true);
        let (bus, mut consumer) = MonitorBus::new(96_000);
        let clock = MonitorClock::new();
        clock.attach(bus.clone());
        let timeline = ProgramTimeline::new(9, Some(clock));
        timeline.set_audio_expected(true);
        let generation = timeline.generation();
        shared.dvb_in.lock().push_back(ScheduledDvbAudio {
            channel_id: 1,
            timeline: timeline.clone(),
            timeline_generation: generation,
            pts: Some(90_000),
            samples: vec![0.2f32; 960 * 2],
            gain: 1.0,
        });
        // Starts 1 frame before the first chunk ends (960 frames = 1800 ticks).
        shared.dvb_in.lock().push_back(ScheduledDvbAudio {
            channel_id: 1,
            timeline: timeline.clone(),
            timeline_generation: generation,
            pts: Some(90_000 + 1_799),
            samples: vec![0.4f32; 480 * 2],
            gain: 1.0,
        });
        let mut core = MixerCore::new(shared.clone());
        let lead = crate::avsync::AUDIO_LEAD_FRAMES as usize;
        let end_target = lead + 1_440 + 480;
        let mut emitted = 0usize;
        while emitted < end_target {
            assert!(core.pump(&bus, Instant::now(), 480));
            emitted += 480;
        }
        let stats = timeline.stats();
        assert_eq!(stats.audio_frames_trimmed, 1, "one overlapping frame trimmed");
        assert_eq!(stats.audio_frames_placed, 960 + 479);
        assert!(stats.audio_chunks_placed >= 2);
        let total = bus.written_frames() as usize;
        let mut left = Vec::with_capacity(total);
        for _ in 0..total {
            left.push(consumer.pop().unwrap());
            let _ = consumer.pop();
        }
        // Overlap frame must not be summed (0.2 + 0.4 = 0.6).
        for v in &left[lead..] {
            assert!(*v <= 0.45, "double-mixed overlap sample {v}");
        }
        // Junction starts at the previous sample value and ramps smoothly to
        // the new chunk's level instead of stepping abruptly.
        let junction = lead + 960;
        assert!((left[junction] - 0.2).abs() < 1e-4);
        assert!(left[junction + 32] > left[junction] + 0.05);
        assert!((left[junction + 100] - 0.4).abs() < 1e-3);
    }

    #[test]
    fn feed_drift_tracking_keeps_queue_bounded() {
        let shared = test_shared(0, true);
        let feed = test_feed(&shared);
        let mut core = MixerCore::new(shared.clone());
        core.sync_feeds();
        let (bus, _consumer) = MonitorBus::new(960_000);
        // Source runs slightly fast (+500 ppm): 480.24 input frames per
        // 480-frame output block.
        let mut pending = 0.0f64;
        for block in 0..2_000 {
            pending += 480.0 * 1.0005;
            let n = pending as usize;
            pending -= n as f64;
            feed.push_stereo(&vec![0.1f32; n], &vec![0.1f32; n]);
            assert!(core.pump(&bus, Instant::now(), 480));
            if block > 200 {
                let queued = feed.inner.queue.lock().samples.len() / 2;
                assert!(
                    queued < (TARGET_FEED_FRAMES as usize) * 2,
                    "queue grew unbounded at block {block}: {queued}"
                );
            }
        }
        assert_eq!(feed.dropped_frames(), 0, "drift must be absorbed by resampling");
    }
}
