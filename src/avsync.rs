//! Shared programme presentation timeline for DVB-T / DVB-T2 audio and video.
//!
//! Audio and video PES packets of one programme carry PTS values on the same
//! 90 kHz clock.  Video is therefore scheduled against the audio actually
//! reaching the sound card instead of against an independent wall-clock
//! estimate derived from PCR/decode times.  The monitor output ring is
//! addressed in absolute frames ([`crate::audio::MonitorStats`]); decoded
//! audio chunks are placed at the ring frame their PTS maps to, and video
//! frames are presented when the audible frame position reaches their PTS.
//!
//! 90 kHz ticks and 48 kHz samples relate exactly: 15 ticks per 8 samples.
//! All mapping uses integer arithmetic on unrolled PTS values (the transport
//! stream carries a 33-bit counter that wraps every ~26.5 hours).

use std::collections::VecDeque;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant};

use parking_lot::Mutex;

use crate::audio::{AUDIO_RATE, MonitorClock};

/// Process-wide monotonic timeline generation counter.  Recreated timelines
/// must never reuse a numeric generation of a still-queued frame from a
/// previous timeline instance.
static NEXT_TIMELINE_GENERATION: AtomicU64 = AtomicU64::new(1);

fn next_timeline_generation() -> u64 {
    NEXT_TIMELINE_GENERATION.fetch_add(1, Ordering::Relaxed).max(1)
}

/// Playout buffer lead for audio placed on the monitor ring (0.5 s at 48 kHz).
/// Large enough to absorb decoder/FEC stalls and DSP batching jitter.
pub const AUDIO_LEAD_FRAMES: u64 = 24_000;
/// If a chunk maps further ahead than this, re-anchor the programme timeline
/// at the live edge rather than stretching the buffer indefinitely.  The
/// headroom above the 0.5 s target absorbs the burst-phase offset captured
/// in the lead baseline (up to one T2 frame) plus the 100 ms drift deadband.
pub const MAX_AUDIO_LEAD_FRAMES: i64 = AUDIO_LEAD_FRAMES as i64 + 24_000; // 1.0 s
/// A chunk mapped further behind than this re-anchors instead of being
/// trimmed; smaller lateness is trimmed so audio catches up to live edge.
const MAX_AUDIO_LATE_FRAMES: i64 = 2 * 48_000;
/// PTS jump considered a timeline discontinuity (matching the previous PCR
/// tolerances: backwards > 0.5 s, forwards > 5 s).
pub const PTS_BACKWARD_TOLERANCE: i64 = 45_000;
pub const PTS_FORWARD_SLACK: i64 = 450_000;
/// Display lead: a frame is selected slightly before its PTS so it is on
/// screen at the target picture time (half a 60 Hz refresh at 90 kHz ticks).
pub const DISPLAY_LEAD_TICKS: i64 = 720;
/// Extra delay before a free-running (video-only / unselected) programme
/// starts presenting, absorbing JIT decode gaps.
const VIDEO_START_DELAY: Duration = Duration::from_millis(120);
/// How long a programme expected to receive audio waits for its first chunk
/// before falling back to a free-running PTS clock.
const AUDIO_WAIT_TIMEOUT: Duration = Duration::from_millis(600);
/// Keep at most this many recent audio segments (30-60 s of typical chunks).
const MAX_SEGMENTS: usize = 512;

const PTS_MASK: u64 = (1u64 << 33) - 1;
const PTS_WRAP: i64 = 1i64 << 33;
const PTS_HALF: i64 = 1i64 << 32;

/// One placed audio chunk mapped onto absolute monitor-bus frames.
#[derive(Clone, Copy, Debug)]
pub struct AudioSegment {
    pub start_frame: u64,
    pub frames: u64,
    pub start_pts: i64,
    /// Content PTS (unrolled) just past the last audio sample in the segment.
    pub end_pts: i64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TimelineStats {
    pub audio_chunks_placed: u64,
    pub audio_frames_placed: u64,
    pub audio_frames_trimmed: u64,
    pub audio_reanchors: u64,
    pub resets: u64,
    /// Latest audio lead error relative to the target lead (frames at 48 kHz).
    pub lead_frames: i64,
    /// Current clock-drift correction in ppm applied to the PTS->frame map.
    pub rate_ppm: i32,
}

struct TimelineState {
    generation: u64,
    /// Audio chunks in increasing monitor-bus frame order.
    segments: VecDeque<AudioSegment>,
    /// Last raw PTS seen and its unrolled 90 kHz value.
    pts_ref: Option<(u64, i64)>,
    /// Anchor of the first chunk waiting to be placed (pts, target frame),
    /// persisted while its lead is being filled so repeated scheduling calls
    /// do not move the target.
    pending_anchor: Option<(i64, i64)>,
    /// Content PTS (unrolled) at the end of the last placed audio segment.
    last_end_pts: Option<i64>,
    /// Lead error measured right after the current anchor, used as the
    /// controller zero so burst-phase/anchor offsets are not mistaken for
    /// clock drift and ramped into a permanent rate trim.
    lead_baseline: Option<f64>,
    /// Fractional output frames carried across chunks by drift resampling.
    resample_frac: f64,
    /// Free-running wall anchor: PTS value at the given instant.  Used when
    /// the programme is not the live audio source (video-only tiles, muted
    /// monitor) and updated whenever the audio clock is sampled so a later
    /// fallback continues smoothly.
    free_anchor: Option<(Instant, i64)>,
    /// Whether this programme is the selected audio programme (its video
    /// should wait briefly for the audio clock instead of free-running).
    audio_expected: bool,
    /// First video frame arrival while waiting for audio.
    video_wait_since: Option<Instant>,
    /// Slow clock-drift correction for the PTS -> monitor-bus frame map
    /// (1.0 = nominal 15/8 ticks per sample).  Adjusted in ppm steps when
    /// the measured playout lead drifts away from AUDIO_LEAD_FRAMES; small
    /// overlap/silence slips at chunk boundaries absorb the difference so
    /// lead stays bounded without periodic whole-buffer jumps.
    rate_scale: f64,
    last_scale_update: Option<Instant>,
    /// Smoothed lead error (frames) used by the clock-drift tracker.
    lead_avg_frames: f64,
    /// Last source PCM sample placed for this programme, used to smooth a
    /// tiny amplitude step when clock-drift correction trims chunk heads.
    last_audio: Option<(f32, f32)>,
    stats: TimelineStats,
}

/// Presentation timeline for one programme of a multiplex.
pub struct ProgramTimeline {
    program: u16,
    clock: Option<Arc<MonitorClock>>,
    state: Mutex<TimelineState>,
}

impl ProgramTimeline {
    pub fn new(program: u16, clock: Option<Arc<MonitorClock>>) -> Arc<Self> {
        Arc::new(Self {
            program,
            clock,
            state: Mutex::new(TimelineState {
                generation: next_timeline_generation(),
                segments: VecDeque::new(),
                pts_ref: None,
                pending_anchor: None,
                last_end_pts: None,
                lead_baseline: None,
                resample_frac: 0.0,
                free_anchor: None,
                audio_expected: false,
                video_wait_since: None,
                rate_scale: 1.0,
                last_scale_update: None,
                lead_avg_frames: 0.0,
                last_audio: None,
                stats: TimelineStats::default(),
            }),
        })
    }

    pub fn program(&self) -> u16 {
        self.program
    }

    pub fn generation(&self) -> u64 {
        self.state.lock().generation
    }

    /// Clear all audio/video mapping (tune, programme change, discontinuity).
    /// `audio_expected` marks the programme the user selected for audio.
    pub fn reset(&self, audio_expected: bool) {
        let mut st = self.state.lock();
        st.generation = next_timeline_generation();
        st.segments.clear();
        st.pts_ref = None;
        st.pending_anchor = None;
        st.last_end_pts = None;
        st.lead_baseline = None;
        st.resample_frac = 0.0;
        st.free_anchor = None;
        st.audio_expected = audio_expected;
        st.video_wait_since = None;
        st.rate_scale = 1.0;
        st.last_scale_update = None;
        st.lead_avg_frames = 0.0;
        st.last_audio = None;
        st.stats.rate_ppm = 0;
        st.stats.resets += 1;
    }

    pub fn set_audio_expected(&self, expected: bool) {
        let mut st = self.state.lock();
        st.audio_expected = expected;
        if expected {
            st.video_wait_since = None;
        }
    }

    pub fn is_audio_expected(&self) -> bool {
        self.state.lock().audio_expected
    }

    /// Monitor-bus frame at which the most recently recorded audio segment
    /// ends, when any audio has been placed.
    pub fn audio_last_end_frame(&self) -> Option<u64> {
        self.state
            .lock()
            .segments
            .back()
            .map(|seg| seg.start_frame.saturating_add(seg.frames))
    }

    /// Last source PCM sample of audio placed on this timeline.  Placement
    /// uses it to bridge a trimmed chunk head without an audible click.
    pub fn last_audio_sample(&self) -> Option<(f32, f32)> {
        self.state.lock().last_audio
    }

    pub fn note_last_audio_sample(&self, left: f32, right: f32) {
        self.state.lock().last_audio = Some((left, right));
    }

    pub fn stats(&self) -> TimelineStats {
        self.state.lock().stats
    }

    /// Unroll a raw 33-bit PTS against the timeline reference.
    fn unroll_locked(st: &mut TimelineState, raw: u64) -> i64 {
        let raw = raw & PTS_MASK;
        match st.pts_ref {
            None => {
                let value = raw as i64;
                st.pts_ref = Some((raw, value));
                value
            }
            Some((reference_raw, reference_value)) => {
                let mut delta = raw as i64 - reference_raw as i64;
                if delta > PTS_HALF {
                    delta -= PTS_WRAP;
                } else if delta < -PTS_HALF {
                    delta += PTS_WRAP;
                }
                let value = reference_value + delta;
                st.pts_ref = Some((raw, value));
                value
            }
        }
    }

    /// Unrolled content PTS and bus frame at the end of the placed audio.
    /// Before the first segment is committed, the pending anchor is the
    /// reference for the chunk that will be placed there.
    fn audio_reference_locked(st: &TimelineState) -> Option<(i64, i64)> {
        if let Some(last) = st.segments.back() {
            let end_frame = last.start_frame as i64 + last.frames as i64;
            let end_pts = st
                .last_end_pts
                .unwrap_or(last.start_pts + frames_to_ticks(last.frames));
            return Some((end_pts, end_frame));
        }
        st.pending_anchor
    }

    /// Map a PTS value to the absolute monitor-bus frame where its first
    /// sample should be placed.  Anchors to `written + AUDIO_LEAD_FRAMES` on
    /// the first chunk after reset and after a discontinuity; afterwards the
    /// chunk continues directly after the last placed segment when the PTS
    /// is contiguous, or is placed relative to that cursor when the stream
    /// really skipped ahead/back.
    pub fn audio_target_frame(&self, raw_pts: u64, written: u64, _now: Instant) -> i64 {
        let mut st = self.state.lock();
        let pts = Self::unroll_locked(&mut st, raw_pts);
        let written_i = written as i64;
        let scale = st.rate_scale;
        let frames_for = |delta_ticks: i64| -> i64 {
            ((delta_ticks as f64) * (8.0 / 15.0) * scale).floor() as i64
        };
        /// PTS differences smaller than this (~0.18 ms) are treated as
        /// contiguous so resampling's sub-frame rounding never opens a tiny
        /// silence gap between chunks.
        const CONTIGUOUS_TICKS: i64 = 16;
        let mut reanchor = false;
        let mut target = written_i + AUDIO_LEAD_FRAMES as i64;
        if let Some((ref_pts, ref_frame)) = Self::audio_reference_locked(&st) {
            let delta = pts - ref_pts;
            if delta < -PTS_BACKWARD_TOLERANCE || delta > PTS_FORWARD_SLACK {
                reanchor = true;
            } else {
                target = if (0..=CONTIGUOUS_TICKS).contains(&delta) {
                    ref_frame
                } else {
                    ref_frame + frames_for(delta)
                };
                if target > written_i + MAX_AUDIO_LEAD_FRAMES
                    || target < written_i - MAX_AUDIO_LATE_FRAMES
                {
                    reanchor = true;
                }
            }
        } else {
            reanchor = true;
        }
        if reanchor {
            st.segments.clear();
            st.pending_anchor = None;
            st.last_end_pts = None;
            st.free_anchor = None;
            st.video_wait_since = None;
            // A discontinuity (dropped samples, decode stall, stream reset)
            // invalidates the drift estimate: without clearing it a transient
            // lead error pins rate_scale at its slew bound and takes minutes
            // of deadband crossing to unwind, producing repeated reanchors.
            st.rate_scale = 1.0;
            st.last_scale_update = None;
            st.lead_avg_frames = 0.0;
            st.lead_baseline = None;
            st.resample_frac = 0.0;
            st.last_audio = None;
            st.stats.rate_ppm = 0;
            st.stats.audio_reanchors += 1;
            target = written_i + AUDIO_LEAD_FRAMES as i64;
            st.pending_anchor = Some((pts, target));
            st.stats.lead_frames = 0;
        }
        target
    }

    /// Output frames a chunk of `in_frames` decoded samples should occupy
    /// under the current clock-drift trim.  Fractional frames are carried
    /// across chunks so the long-term ratio matches `rate_scale` exactly;
    /// the mixer resamples the chunk to this length, keeping placement
    /// continuous instead of opening or overlapping per-chunk seams.
    pub fn audio_resample_frames(&self, in_frames: usize) -> usize {
        if in_frames == 0 {
            return 0;
        }
        let mut st = self.state.lock();
        let scale = st.rate_scale;
        if (scale - 1.0).abs() < 1e-9 {
            st.resample_frac = 0.0;
            return in_frames;
        }
        let total = st.resample_frac + in_frames as f64 * (scale - 1.0);
        let extra = total.floor();
        st.resample_frac = total - extra;
        let out = in_frames as i64 + extra as i64;
        out.clamp(1, in_frames as i64 + 2048) as usize
    }

    /// Map `raw_pts` relative to a cursor (content PTS and bus frame at the
    /// end of audio already placed in the current mixing block).  Returns
    /// `None` when the PTS jump is a discontinuity, so callers fall back to
    /// the timeline's own re-anchor path.
    pub fn audio_target_after_cursor(
        &self,
        raw_pts: u64,
        cursor_frame: i64,
        cursor_pts_raw: u64,
    ) -> Option<i64> {
        let mut st = self.state.lock();
        let cursor_pts = Self::unroll_locked(&mut st, cursor_pts_raw);
        let pts = Self::unroll_locked(&mut st, raw_pts);
        let delta = pts - cursor_pts;
        if !(-PTS_BACKWARD_TOLERANCE..=PTS_FORWARD_SLACK).contains(&delta) {
            return None;
        }
        const CONTIGUOUS_TICKS: i64 = 16;
        let frames_for = |delta_ticks: i64| -> i64 {
            ((delta_ticks as f64) * (8.0 / 15.0) * st.rate_scale).floor() as i64
        };
        Some(if (0..=CONTIGUOUS_TICKS).contains(&delta) {
            cursor_frame
        } else {
            cursor_frame + frames_for(delta)
        })
    }

    /// Feed the clock-drift tracker with a newly arrived audio chunk and the
    /// absolute monitor-bus frame written when it was enqueued.  Called once
    /// per decode burst so repeated scheduling polls and burst lookahead do
    /// not masquerade as drift.  The first measurement after an anchor
    /// captures the burst-phase offset as a baseline; only changes in lead
    /// relative to that baseline drive the slow rate trim.
    pub fn note_audio_arrival(&self, raw_pts: u64, written: u64, now: Instant) {
        let mut st = self.state.lock();
        let pts = Self::unroll_locked(&mut st, raw_pts);
        let Some((base_pts, base_frame)) = Self::audio_reference_locked(&st) else {
            return;
        };
        let scale = st.rate_scale;
        let predicted = base_frame
            + ((pts - base_pts) as f64 * (8.0 / 15.0) * scale).floor() as i64;
        let error = predicted - (written as i64 + AUDIO_LEAD_FRAMES as i64);
        st.stats.lead_frames = error;
        let baseline = match st.lead_baseline {
            Some(value) => value,
            None => {
                // First measurement after the anchor establishes the
                // burst-phase offset between the anchor chunk and the
                // decode-batch arrival pattern.  Ignore it instead of
                // treating it as a permanent lead deficit.
                st.lead_baseline = Some(error as f64);
                st.lead_avg_frames = 0.0;
                error as f64
            }
        };
        let relative = error as f64 - baseline;
        // Exponentially smoothed lead; bursts from T2 FEC frames add
        // short-lived lookahead which averages out.
        st.lead_avg_frames += (relative - st.lead_avg_frames) * 0.08;
        let last_update = *st.last_scale_update.get_or_insert(now);
        let dt = now.saturating_duration_since(last_update).as_secs_f64();
        if dt >= 0.5 {
            st.last_scale_update = Some(now);
            const DEADBAND_FRAMES: f64 = 4_800.0; // 100 ms
            let step = 0.000_004 * dt.min(2.0); // 4 ppm per second
            if st.lead_avg_frames > DEADBAND_FRAMES {
                st.rate_scale = (st.rate_scale - step).max(0.9985);
            } else if st.lead_avg_frames < -DEADBAND_FRAMES {
                st.rate_scale = (st.rate_scale + step).min(1.0015);
            }
            st.stats.rate_ppm = ((st.rate_scale - 1.0) * 1_000_000.0).round() as i32;
        }
    }

    /// Record a chunk that was actually mixed into the monitor output.
    /// `skip_frames` leading frames were trimmed as overdue; `placed_frames`
    /// samples now start at absolute bus frame `start_frame`.  PTS advances
    /// here use the nominal 15/8 ticks per frame (no drift trim).
    pub fn record_audio(
        &self,
        start_frame: u64,
        raw_pts: u64,
        skip_frames: u64,
        placed_frames: u64,
        now: Instant,
    ) {
        if placed_frames == 0 {
            return;
        }
        let total = skip_frames + placed_frames;
        let start_pts = advance_pts_raw(raw_pts, skip_frames);
        let end_pts = advance_pts_raw(raw_pts, total);
        self.record_audio_span(
            start_frame,
            start_pts,
            end_pts,
            skip_frames,
            placed_frames,
            now,
        );
    }

    /// Record a placed audio slice with exact content PTS at its start and
    /// end.  This variant is used after drift resampling, where the output
    /// frame count no longer equals the content frame count.
    pub fn record_audio_span(
        &self,
        start_frame: u64,
        start_pts_raw: u64,
        end_pts_raw: u64,
        skip_frames: u64,
        placed_frames: u64,
        now: Instant,
    ) {
        if placed_frames == 0 {
            return;
        }
        let mut st = self.state.lock();
        let mut start_pts = Self::unroll_locked(&mut st, start_pts_raw);
        let mut end_pts = Self::unroll_locked(&mut st, end_pts_raw);
        if end_pts < start_pts {
            // Guard against a malformed slice ordering; keep the span forward.
            end_pts = start_pts;
        }
        let mut start_frame = start_frame;
        let mut frames = placed_frames;
        // Chunks are normally placed in order; if an overlapping/out-of-order
        // chunk arrives, trim its overlapped head so segment lookups stay
        // unambiguous.
        if let Some(last) = st.segments.back().copied() {
            let last_end = last.start_frame.saturating_add(last.frames);
            if start_frame < last_end {
                let overlap = last_end - start_frame;
                if overlap >= frames {
                    st.stats.audio_frames_trimmed += frames;
                    return;
                }
                st.stats.audio_frames_trimmed += overlap;
                let span = (end_pts - start_pts).max(0) as f64;
                let keep = (frames - overlap) as f64 / frames as f64;
                start_pts = end_pts - (span * keep).round() as i64;
                start_frame = last_end;
                frames -= overlap;
            }
        }
        st.pending_anchor = None;
        st.last_end_pts = Some(end_pts);
        st.segments.push_back(AudioSegment {
            start_frame,
            frames,
            start_pts,
            end_pts,
        });
        st.stats.audio_chunks_placed += 1;
        st.stats.audio_frames_placed += frames;
        st.stats.audio_frames_trimmed += skip_frames;
        st.free_anchor = Some((now, start_pts));
        while st.segments.len() > MAX_SEGMENTS {
            st.segments.pop_front();
        }
    }

    fn pts_at_frame_locked(st: &TimelineState, frame: i64) -> Option<i64> {
        if st.segments.is_empty() {
            return None;
        }
        // Find the last segment whose start is at or before `frame`.
        let mut chosen: Option<&AudioSegment> = None;
        for seg in &st.segments {
            if seg.start_frame as i64 <= frame {
                chosen = Some(seg);
            } else {
                break;
            }
        }
        let seg = chosen.unwrap_or(&st.segments[0]);
        let offset = frame - seg.start_frame as i64;
        if seg.frames > 0 && seg.end_pts >= seg.start_pts {
            let span = (seg.end_pts - seg.start_pts) as i128;
            let delta = (offset as i128 * span) / seg.frames as i128;
            Some(seg.start_pts + delta as i64)
        } else {
            Some(seg.start_pts + ((offset as i128 * 15) / 8) as i64)
        }
    }

    /// Current presentation-time PTS (unrolled) for the programme.
    ///
    /// `audio_live` is true when this programme is the one whose audio is
    /// being routed to the monitor output.  In that case the audible ring
    /// frame from the sound-card callback is mapped back to PTS; otherwise
    /// the timeline free-runs at 1x from the last known PTS.
    pub fn now_pts(&self, now: Instant, audio_live: bool) -> Option<i64> {
        let mut st = self.state.lock();
        let mut pts = None;
        if audio_live
            && !st.segments.is_empty()
            && let Some(clock) = &self.clock
            && clock
                .last_progress_at()
                .is_some_and(|at| now.saturating_duration_since(at) <= Duration::from_millis(250))
            && let Some(audible) = clock.audible_frame_at(now)
            && let Some(mapped) = Self::pts_at_frame_locked(&st, audible as i64)
        {
            pts = Some(mapped);
        }
        let pts = match pts {
            Some(pts) => pts,
            None => {
                let (anchor_at, anchor_pts) = st.free_anchor?;
                let delta_ns = if now >= anchor_at {
                    now.saturating_duration_since(anchor_at).as_nanos() as i128
                } else {
                    -(anchor_at.saturating_duration_since(now).as_nanos() as i128)
                };
                anchor_pts + (delta_ns * 90_000 / 1_000_000_000) as i64
            }
        };
        st.free_anchor = Some((now, pts));
        Some(pts)
    }

    /// Convert a video frame's raw PTS to its unrolled value and make sure a
    /// free-running anchor exists when the programme is not waiting on audio.
    pub fn video_pts(&self, raw_pts: u64, now: Instant) -> (u64, i64) {
        let mut st = self.state.lock();
        let pts = Self::unroll_locked(&mut st, raw_pts);
        if st.segments.is_empty() {
            let wait_since = *st.video_wait_since.get_or_insert(now);
            let expired = !st.audio_expected
                || now.saturating_duration_since(wait_since) >= AUDIO_WAIT_TIMEOUT;
            if expired && st.free_anchor.is_none() {
                st.free_anchor = Some((now + VIDEO_START_DELAY, pts));
            }
        }
        (st.generation, pts)
    }

    /// Unroll a video PTS for the current generation without anchoring.
    pub fn unroll_video_pts(&self, raw_pts: u64, now: Instant) -> (u64, i64) {
        self.video_pts(raw_pts, now)
    }

    /// Force a free-running anchor to `pts` at `now + delay`, e.g. for tests
    /// or streams with no audio.
    pub fn anchor_free_run(&self, pts: i64, now: Instant) {
        let mut st = self.state.lock();
        if st.free_anchor.is_none() {
            st.free_anchor = Some((now + VIDEO_START_DELAY, pts));
        }
    }

}

/// Linearly resample an interleaved stereo chunk from `in_frames` to
/// `out_frames`.  Endpoints map to endpoints so the last input sample and the
/// first sample of the next contiguous chunk keep their original adjacency,
/// which keeps chunk-boundary waveform continuity during clock-drift trim.
pub fn resample_stereo_linear(input: &[f32], in_frames: usize, out_frames: usize) -> Vec<f32> {
    if out_frames == 0 || in_frames == 0 {
        return Vec::new();
    }
    if out_frames == in_frames {
        return input[..in_frames * 2].to_vec();
    }
    let mut out = Vec::with_capacity(out_frames * 2);
    if in_frames == 1 || out_frames == 1 {
        let last = in_frames - 1;
        for j in 0..out_frames {
            let i = if out_frames == 1 { 0 } else { (j * last) / (out_frames - 1) };
            out.push(input[i * 2]);
            out.push(input[i * 2 + 1]);
        }
        return out;
    }
    let step = (in_frames - 1) as f64 / (out_frames - 1) as f64;
    for j in 0..out_frames {
        let pos = j as f64 * step;
        let i0 = pos.floor() as usize;
        let i0 = i0.min(in_frames - 1);
        let i1 = (i0 + 1).min(in_frames - 1);
        let frac = (pos - i0 as f64) as f32;
        let l = input[i0 * 2] + (input[i1 * 2] - input[i0 * 2]) * frac;
        let r = input[i0 * 2 + 1] + (input[i1 * 2 + 1] - input[i0 * 2 + 1]) * frac;
        out.push(l);
        out.push(r);
    }
    out
}

/// Convert a frame count at 48 kHz to 90 kHz ticks (rounded toward zero;
/// exact for multiples of 8 frames, sub-tick error otherwise).
pub fn frames_to_ticks(frames: u64) -> i64 {
    ((frames as i128 * 15) / 8) as i64
}

/// Advance a raw 33-bit PTS by `frames` 48 kHz samples.
pub fn advance_pts_raw(raw_pts: u64, frames: u64) -> u64 {
    let ticks = frames_to_ticks(frames) as u64;
    raw_pts.wrapping_add(ticks) & PTS_MASK
}

/// Seconds represented by `ticks` at 90 kHz.
pub fn ticks_to_secs(ticks: i64) -> f64 {
    ticks as f64 / 90_000.0
}

/// Frames (48 kHz) represented by `ticks` at 90 kHz.
pub fn ticks_to_frames(ticks: i64) -> f64 {
    ticks as f64 * AUDIO_RATE / 90_000.0
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::audio::{MonitorBus, MonitorClock};

    fn attach_clock() -> (Arc<MonitorClock>, Arc<MonitorBus>, Arc<crate::audio::MonitorStats>) {
        let (bus, _consumer) = MonitorBus::new(96_000);
        let stats = bus.stats();
        let clock = MonitorClock::new();
        clock.attach(bus.clone());
        (clock, bus, stats)
    }

    #[test]
    fn pts_unrolls_across_33_bit_wrap() {
        let tl = ProgramTimeline::new(1, None);
        let near_end = PTS_MASK - 10_000;
        let frame = tl.audio_target_frame(near_end, 1000, Instant::now());
        assert_eq!(frame, 1000 + AUDIO_LEAD_FRAMES as i64);
        // Same timeline continued 20_000 ticks later, across the wrap.
        let after_wrap = 10_000u64;
        let frame2 = tl.audio_target_frame(after_wrap, 1000, Instant::now());
        let expected = frame
            + ((20_000i128 * 8) / 15) as i64;
        assert!(
            (frame2 - expected).abs() <= 1,
            "frame2={frame2} expected={expected}"
        );
    }

    #[test]
    fn audio_target_anchors_with_lead_and_maps_rate() {
        let tl = ProgramTimeline::new(1, None);
        let start = tl.audio_target_frame(90_000, 5_000, Instant::now());
        assert_eq!(start, 5_000 + AUDIO_LEAD_FRAMES as i64);
        // 48 kHz samples = 1.875 ticks each: 8_000 frames = 15_000 ticks.
        let later = tl.audio_target_frame(90_000 + 15_000, 5_000, Instant::now());
        let expected = start + 8_000;
        assert!((later - expected).abs() <= 1, "later={later} expected={expected}");
    }

    #[test]
    fn reanchor_resets_drift_pll_state() {
        let tl = ProgramTimeline::new(1, None);
        let t0 = Instant::now();
        tl.audio_target_frame(90_000, 10_000, t0);
        {
            let mut st = tl.state.lock();
            st.rate_scale = 0.9985;
            st.lead_avg_frames = 25_000.0;
            st.stats.rate_ppm = -1_500;
            st.last_scale_update = Some(t0);
        }
        // A >5 s forward PTS jump reanchors at the live edge.
        let before = tl.stats().audio_reanchors;
        let target = tl.audio_target_frame(90_000 + 90_000 * 10, 30_000, t0);
        assert_eq!(target, 30_000 + AUDIO_LEAD_FRAMES as i64);
        let stats = tl.stats();
        assert_eq!(stats.audio_reanchors, before + 1);
        assert_eq!(stats.rate_ppm, 0, "drift trim reset on reanchor");
        let st = tl.state.lock();
        assert_eq!(st.rate_scale, 1.0);
        assert_eq!(st.lead_avg_frames, 0.0);
        assert!(st.last_scale_update.is_none());
    }

    #[test]
    fn discontinuity_reanchors_at_live_edge() {
        let tl = ProgramTimeline::new(1, None);
        let start = tl.audio_target_frame(90_000, 10_000, Instant::now());
        assert_eq!(start, 10_000 + AUDIO_LEAD_FRAMES as i64);
        // Backward jump > 0.5 s: re-anchor to written + lead.
        let back = tl.audio_target_frame(90_000 - 90_000, 20_000, Instant::now());
        assert_eq!(back, 20_000 + AUDIO_LEAD_FRAMES as i64);
        // Forward jump > 5 s: re-anchor too.
        let fwd = tl.audio_target_frame(90_000 + 90_000 * 10, 30_000, Instant::now());
        assert_eq!(fwd, 30_000 + AUDIO_LEAD_FRAMES as i64);
    }

    #[test]
    fn audio_clock_maps_audible_frame_to_pts() {
        let (clock, _bus, stats) = attach_clock();
        let tl = ProgramTimeline::new(1, Some(clock));
        let t0 = Instant::now();
        // Place a 0.5 s segment starting at frame 24_000 with PTS 90_000.
        tl.record_audio(24_000, 90_000, 0, 24_000, t0);
        // The callback reports frame 24_000 audible at t0.
        stats.test_record_callback(24_000, 0, 24_000, t0);
        let pts = tl.now_pts(t0, true).expect("mapped pts");
        assert!((pts - 90_000).abs() <= 1, "pts={pts}");
        // Half a second later (24_000 frames later) audible reaches 48_000:
        // PTS advances by 45_000 ticks / 0.5 s.
        let later = t0 + Duration::from_millis(500);
        stats.test_record_callback(24_000, 0, 48_000, later);
        let pts2 = tl.now_pts(later, true).expect("mapped pts");
        let expected = 90_000 + 45_000;
        assert!((pts2 - expected).abs() <= 2, "pts2={pts2} expected={expected}");
    }

    #[test]
    fn free_run_used_when_audio_not_live() {
        let (clock, _bus, stats) = attach_clock();
        let tl = ProgramTimeline::new(1, Some(clock));
        let t0 = Instant::now();
        tl.record_audio(24_000, 180_000, 0, 8_000, t0);
        stats.test_record_callback(24_000, 0, 24_000, t0);
        let mapped = tl.now_pts(t0, true).unwrap();
        assert!((mapped - 180_000).abs() <= 1);
        // Muted: audio_live=false free-runs at 1x from the last mapped PTS.
        let t1 = t0 + Duration::from_millis(100);
        let free = tl.now_pts(t1, false).unwrap();
        let expected = mapped + 9_000;
        assert!((free - expected).abs() <= 2, "free={free} expected={expected}");
    }

    #[test]
    fn video_free_run_anchor_after_timeout() {
        let tl = ProgramTimeline::new(2, None);
        let t0 = Instant::now();
        tl.set_audio_expected(true);
        let (generation, pts) = tl.video_pts(90_000, t0);
        assert_eq!(generation, tl.generation());
        assert!(generation >= 1);
        assert_eq!(pts, 90_000);
        // Before the audio wait timeout there is no clock yet.
        assert!(tl.now_pts(t0 + Duration::from_millis(100), false).is_none());
        // After the timeout the video frame anchors a free-running clock.
        let t1 = t0 + Duration::from_millis(700);
        tl.video_pts(90_000 + 45_000, t1);
        let now = tl.now_pts(t1 + VIDEO_START_DELAY, false).expect("anchored");
        assert!((now - 135_000).abs() <= 5, "now={now}");
    }

    #[test]
    fn drift_tracker_nudges_rate_when_lead_leaves_deadband() {
        let tl = ProgramTimeline::new(1, None);
        let t0 = Instant::now();
        tl.record_audio(24_000, 90_000, 0, 1_024, t0);
        // Establish the baseline lead at the target (0.5 s ahead): content
        // PTS +15000 ticks maps to frame 32_000 and the bus is at 8_000.
        tl.note_audio_arrival(90_000 + 15_000, 8_000, t0);
        // Now the same content arrives with the bus only at 3_000: lead error
        // +5_000 frames (~104 ms) relative to the baseline, outside the 100 ms
        // band.  Repeated arrival samples build the smoothed error; time must
        // pass before the rate trim is allowed to move.
        let mut now = t0;
        for _ in 0..10 {
            tl.note_audio_arrival(90_000 + 15_000, 3_000, now);
            now += Duration::from_millis(100);
        }
        let before = tl.stats();
        assert!(before.lead_frames > 4_800, "lead={}", before.lead_frames);
        assert_eq!(before.rate_ppm, 0, "smoothed error still inside the band");
        // Enough sustained samples bring the smoothed error outside the
        // 100 ms deadband; then the trim starts moving.
        for _ in 0..60 {
            tl.note_audio_arrival(90_000 + 15_000, 3_000, now);
            now += Duration::from_millis(100);
        }
        let after = tl.stats();
        assert!(after.rate_ppm < 0, "rate_ppm={}", after.rate_ppm);
        // Small errors inside the deadband leave the trim unchanged.
        let ppm = after.rate_ppm;
        let mut now2 = now + Duration::from_secs(2);
        for _ in 0..40 {
            tl.note_audio_arrival(90_000 + 15_000, 32_000 - 24_000 - 500, now2);
            now2 += Duration::from_millis(100);
        }
        assert_eq!(tl.stats().rate_ppm, ppm);
    }

    #[test]
    fn drift_correction_accumulates_against_first_anchor() {
        let tl = ProgramTimeline::new(1, None);
        let t0 = Instant::now();
        tl.record_audio(24_000, 90_000, 0, 1_024, t0);
        // Simulate content arriving slightly faster than the sound card
        // consumes: the bus advances 48_000 frames/s while content PTS
        // advances 48_009 frames/s (+187.5 ppm).  The tracker must trim the
        // mapping rate and keep the lead bounded.
        let mut now = t0;
        let mut written = 0i64;
        let mut target = 0i64;
        for step in 1..=900i64 {
            now += Duration::from_secs(1);
            written += 48_000;
            let pts = 90_000 + (90_000 + 16) * step; // +178 ppm content rate
            let pts_raw = pts as u64;
            target = tl.audio_target_frame(pts_raw, written as u64, now);
            tl.record_audio(target.max(0) as u64, pts_raw, 0, 1_024, now);
            tl.note_audio_arrival(pts_raw, written as u64, now);
        }
        let stats = tl.stats();
        assert!(stats.rate_ppm < 0, "rate_ppm={}", stats.rate_ppm);
        assert!(stats.rate_ppm >= -1_500);
        let lead = target - (written + AUDIO_LEAD_FRAMES as i64);
        assert!(
            lead.abs() < 20_000,
            "lead {lead} should stay bounded near the 0.5 s target"
        );
    }

    #[test]
    fn record_audio_handles_partial_overlap() {
        let tl = ProgramTimeline::new(1, None);
        let t0 = Instant::now();
        tl.record_audio(1_000, 0, 0, 1_000, t0);
        // A second chunk overlapping the last 100 frames is trimmed.
        tl.record_audio(1_900, 1_000 * 15 / 8, 0, 500, t0);
        let stats = tl.stats();
        assert_eq!(stats.audio_frames_placed, 1_400);
        assert_eq!(stats.audio_frames_trimmed, 100);
    }

    #[test]
    fn burst_phase_bias_does_not_ramp_clock_trim() {
        let tl = ProgramTimeline::new(1, None);
        let t0 = Instant::now();
        tl.record_audio(24_000, 90_000, 0, 1_024, t0);
        // The first arrival measurement after the anchor carries a constant
        // burst-phase offset (-8000 frames ~= -167 ms), as with a T2 decoder
        // emitting a frame's worth of audio in one batch.  It must become
        // the baseline, not a sustained lead error that ramps the trim.
        let pts = 90_000u64 + 1_920 + 1_920;
        let predicted = 25_024 + 1_024;
        let written_bias = (predicted - 24_000 + 8_000) as u64;
        let mut now = t0;
        for _ in 0..400 {
            now += Duration::from_secs(1);
            tl.note_audio_arrival(pts, written_bias, now);
        }
        assert_eq!(tl.stats().rate_ppm, 0, "constant phase bias must not trim");
        // A real change in lead relative to that baseline still drives the
        // controller (content now arriving 6000 frames later than baseline).
        for _ in 0..80 {
            now += Duration::from_secs(1);
            tl.note_audio_arrival(pts, written_bias + 6_000, now);
        }
        assert!(tl.stats().rate_ppm > 0, "rate_ppm={}", tl.stats().rate_ppm);
    }

    #[test]
    fn drift_trim_resamples_chunks_and_keeps_placement_contiguous() {
        let tl = ProgramTimeline::new(1, None);
        let t0 = Instant::now();
        // Anchor one 1024-frame chunk at frame 24_000, PTS 90_000.
        tl.record_audio(24_000, 90_000, 0, 1_024, t0);
        {
            let mut st = tl.state.lock();
            st.rate_scale = 1.0005; // +500 ppm stretch
        }
        let mut pts = 90_000u64 + 1_920;
        let mut expected_out = 0u64;
        let mut end_frame = 25_024i64;
        for chunk in 0..200u64 {
            let out = tl.audio_resample_frames(1_024);
            assert!(out == 1_024 || out == 1_025, "out={out}");
            expected_out += out as u64;
            let written = (end_frame - 24_000).max(0) as u64;
            let target = tl.audio_target_frame(pts, written, t0);
            assert_eq!(target, end_frame, "chunk {chunk} must stay contiguous");
            let end_pts = pts + 1_920;
            tl.record_audio_span(target as u64, pts, end_pts, 0, out as u64, t0);
            end_frame += out as i64;
            pts = end_pts;
        }
        let expected = (200.0_f64 * 1_024.0 * 1.0005).floor() as u64;
        assert!(
            expected_out.abs_diff(expected) <= 1,
            "out={expected_out} expected={expected}"
        );
        let stats = tl.stats();
        assert_eq!(stats.audio_frames_trimmed, 0);
        assert_eq!(stats.audio_reanchors, 0);
    }

    #[test]
    fn linear_resampler_keeps_endpoint_samples() {
        let input: Vec<f32> = (0..1_024)
            .flat_map(|i| {
                let s = (i as f32 * 0.05).sin();
                [s, -s]
            })
            .collect();
        for out in [1_023usize, 1_024, 1_025] {
            let res = resample_stereo_linear(&input, 1_024, out);
            assert_eq!(res.len(), out * 2);
            assert!((res[0] - input[0]).abs() < 1e-6);
            assert!((res[1] - input[1]).abs() < 1e-6);
            assert!((res[(out - 1) * 2] - input[(1_024 - 1) * 2]).abs() < 1e-6);
            assert!((res[(out - 1) * 2 + 1] - input[(1_024 - 1) * 2 + 1]).abs() < 1e-6);
        }
    }

    #[test]
    fn video_stays_locked_to_audio_across_decode_stall() {
        use crate::audio::MonitorBus;
        use crate::multiscreen::TileFrame;

        let (bus, _consumer) = MonitorBus::new(8_192);
        let stats = bus.stats();
        let clock = MonitorClock::new();
        clock.attach(bus.clone());
        let tl = ProgramTimeline::new(1, Some(clock));
        tl.set_audio_expected(true);

        let t0 = Instant::now();
        let base_pts = 90_000u64;
        let chunk_ticks = 1_800i64; // 960 samples at 48 kHz
        let video_frame_ticks = 3_600i64; // 25 fps
        let frame = TileFrame::new();
        let generation = tl.generation();
        let push_video = |n: i64, now: Instant| {
            let raw = base_pts + n as u64 * video_frame_ticks as u64;
            let (timeline_generation, pts) = tl.video_pts(raw, now);
            assert_eq!(timeline_generation, generation);
            frame.push_frame(timeline_generation, Some(pts), vec![n as u8; 4], 1, 1);
        };
        // Decode runs about 0.4 s ahead of presentation and the frame queue
        // holds at most 64 frames (as in the real worker).
        for n in 0..20 {
            push_video(n, t0);
        }
        let mut next_video = 20i64;

        let mut now = t0;
        let mut consumed = 0u64;
        let mut written = 0u64;
        let mut last_texture = 0u64;
        let mut displayed = 0usize;
        let mut worst_residual = 0i64;
        let step = Duration::from_millis(20);
        for step_index in 0..600i64 {
            now += step;
            while next_video < 300 && next_video * 2 <= step_index + 20 {
                push_video(next_video, now);
                next_video += 1;
            }
            consumed += 960;
            written += 960; // DSP heartbeat blocks at real-time rate
            stats.test_record_callback(960, 0, consumed, now);
            // Drop 300 ms of decoded audio mid-run (FEC/decode stall) while
            // the timeline keeps pushing silence.
            if !(200..215).contains(&step_index) {
                let raw = base_pts + (step_index as u64) * chunk_ticks as u64;
                let target = tl.audio_target_frame(raw, written - 960, now);
                assert!(target >= 0);
                // Chunks are placed at their PTS-mapped absolute frame; the
                // first one anchors 0.5 s ahead.
                tl.record_audio(target as u64, raw, 0, 960, now);
            }
            let now_pts = tl.now_pts(now, true).expect("audio clock live");
            if frame.present_due(generation, Some(now_pts), DISPLAY_LEAD_TICKS)
                && let Some((_rgba, _, _, texture)) = frame.take_if_newer(last_texture)
            {
                last_texture = texture;
                displayed += 1;
                let shown = frame.slot.lock().pts.expect("video pts");
                let residual = shown - now_pts - DISPLAY_LEAD_TICKS;
                // A displayed frame is the newest due one: at most the display
                // lead early, at most one 40 ms video frame late.
                assert!(
                    residual <= 0 && residual >= -video_frame_ticks - 2,
                    "step {step_index}: residual {residual} ticks (shown {shown}, audio {now_pts})"
                );
                worst_residual = worst_residual.max(residual.abs());
            }
        }
        assert!(displayed > 210, "displayed only {displayed} frames");
        assert!(
            worst_residual <= video_frame_ticks + 2,
            "worst residual {worst_residual}"
        );
    }
}
