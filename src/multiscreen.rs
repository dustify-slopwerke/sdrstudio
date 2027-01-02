//! DVB-T multiplex shared state, audio service selection and video workers.
//!
//! The DVB-T decode thread publishes the programme list and TS packets into a
//! [`DvbTHub`] owned by the channel.  The separate multiscreen egui viewport
//! reads tile state and frames from the same hub; video decoding workers are
//! only spawned while the multiscreen window is visible.

use std::collections::{BTreeMap, HashMap, VecDeque};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicI64, AtomicU16, AtomicU32, AtomicU64, Ordering};
use std::sync::mpsc::{SyncSender, TrySendError, sync_channel};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use parking_lot::Mutex;
use wavecore::dvbt::TpsInfo;
use wavecore::dvbt2::DvbT2Info;
use wavecore::ts::{PesExtractor, ServiceInfo, StreamKind, packet_pid};

use crate::audio::MonitorClock;
use crate::avsync::ProgramTimeline;
use crate::video::{self, VideoCodec, VideoDecoder};

/// Maximum queued decoded frames per programme before dropping oldest.
const MAX_QUEUED_FRAMES: usize = 64;
/// Bounded transport-packet queue per video programme (~1-2 s of packets).
/// If a programme's decoder falls behind, the sender marks it for a live
/// resync instead of letting an unbounded queue accumulate latency/memory
/// while starving the rest of the application.
const VIDEO_TS_QUEUE_PACKETS: usize = 8192;

/// How long a programme (and the selected audio service) is retained when a
/// reacquiring decoder publishes a partial or empty PSI snapshot.  Parsing a
/// PAT/PMT cycle after reacquire takes a fraction of a second; without this
/// grace period the selected programme was cleared permanently and audio
/// never resumed until the radio was restarted.
const PROGRAM_MISSING_GRACE: Duration = Duration::from_secs(3);
const SELECTION_MISSING_GRACE: Duration = Duration::from_secs(3);

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ProgramVideo {
    pub pid: u16,
    pub stream_type: u8,
    pub codec: Option<VideoCodec>,
}

impl ProgramVideo {
    pub fn codec_label(&self) -> &'static str {
        match self.codec {
            Some(VideoCodec::H264) => "H.264",
            Some(VideoCodec::Mpeg2) => "MPEG-2",
            None => match self.stream_type {
                0x24 => "HEVC",
                0x10 => "MPEG-4",
                _ => "video",
            },
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ProgramAudio {
    pub pid: u16,
    pub stream_type: u8,
    pub language: Option<String>,
}

impl ProgramAudio {
    pub fn codec_label(&self) -> &'static str {
        match self.stream_type {
            0x03 | 0x04 => "MP2",
            0x0F => "AAC",
            0x11 => "AAC-LATM",
            0x81 | 0x87 => "AC-3",
            _ => "audio",
        }
    }

    pub fn supported(&self) -> bool {
        matches!(self.stream_type, 0x03 | 0x04 | 0x0F | 0x11)
    }
}

/// One programme in the tuned multiplex, classified for multiscreen display.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DvbTProgram {
    pub program_number: u16,
    pub name: String,
    pub provider: String,
    /// PCR PID from the PMT (diagnostics only; A/V sync uses PES PTS).
    pub pcr_pid: Option<u16>,
    pub video: Option<ProgramVideo>,
    pub audio: Option<ProgramAudio>,
    /// Currently airing EIT programme name, when EIT data is available.
    pub now_playing: Option<String>,
}

impl DvbTProgram {
    pub fn title(&self) -> String {
        if self.name.is_empty() {
            format!("Programme {}", self.program_number)
        } else {
            self.name.clone()
        }
    }

    /// Currently airing programme name (trimmed, empty treated as absent).
    pub fn current_program(&self) -> Option<&str> {
        self.now_playing.as_deref().filter(|name| !name.is_empty())
    }

    /// Channel name followed by the current EIT programme, when known.
    pub fn title_with_program(&self) -> String {
        match self.current_program() {
            Some(program) => format!("{} · {}", self.title(), program),
            None => self.title(),
        }
    }

    pub fn is_video(&self) -> bool {
        self.video.is_some()
    }

    pub fn has_audio(&self) -> bool {
        self.audio.is_some()
    }

    pub fn playable(&self) -> bool {
        self.audio.is_some()
    }
}

fn classify_video(stream_type: u8) -> Option<VideoCodec> {
    match stream_type {
        0x01 | 0x02 => Some(VideoCodec::Mpeg2),
        0x1B | 0xD1 => Some(VideoCodec::H264),
        _ => None,
    }
}

/// Convert wavecore PSI service entries into ordered multiscreen programmes:
/// TV services first (programme number order), then audio-only radio cards.
/// Data-only services are omitted.
pub fn programs_from_services(services: &[ServiceInfo]) -> Vec<DvbTProgram> {
    let mut out: Vec<DvbTProgram> = Vec::new();
    for svc in services {
        let video = svc
            .streams
            .iter()
            .find(|s| s.kind == StreamKind::Video)
            .map(|s| ProgramVideo {
                pid: s.pid,
                stream_type: s.stream_type,
                codec: classify_video(s.stream_type),
            });
        let audio = svc
            .streams
            .iter()
            .find(|s| s.kind == StreamKind::Audio)
            .map(|s| ProgramAudio {
                pid: s.pid,
                stream_type: s.stream_type,
                language: s.language.clone(),
            });
        if video.is_none() && audio.is_none() {
            continue;
        }
        out.push(DvbTProgram {
            program_number: svc.program_number,
            name: svc.name.clone().unwrap_or_default(),
            provider: svc.provider.clone().unwrap_or_default(),
            pcr_pid: svc.pcr_pid,
            video,
            audio,
            now_playing: None,
        });
    }
    out.sort_by(|a, b| {
        b.is_video()
            .cmp(&a.is_video())
            .then_with(|| a.program_number.cmp(&b.program_number))
    });
    out
}

/// Copy currently-airing EIT programme names onto the programme list.
/// Returns true when any visible label changed.
fn apply_epg(programs: &mut [DvbTProgram], epg: &BTreeMap<u16, String>) -> bool {
    let mut changed = false;
    for program in programs.iter_mut() {
        let next = epg
            .get(&program.program_number)
            .filter(|name| !name.is_empty())
            .cloned();
        if program.now_playing != next {
            program.now_playing = next;
            changed = true;
        }
    }
    changed
}

/// Latest presented video frame for one programme.
#[derive(Default)]
pub struct FrameSlot {
    pub rgba: Vec<u8>,
    pub width: u32,
    pub height: u32,
    /// Incremented for every frame presented on the tile.
    pub generation: u64,
    /// Number of frames presented since the worker started.
    pub frames: u64,
    /// Unrolled 90 kHz PTS of the presented frame, when known.
    pub pts: Option<i64>,
    /// Programme timeline generation the frame belongs to.
    pub timeline_generation: u64,
}

struct QueuedFrame {
    timeline_generation: u64,
    pts: Option<i64>,
    rgba: Vec<u8>,
    width: u32,
    height: u32,
}

#[derive(Default)]
struct FrameQueue {
    pending: VecDeque<QueuedFrame>,
}

/// PTS-ordered decoded frames plus the latest presented frame for one tile.
/// Video workers decode ahead and enqueue frames; the UI selects the frame
/// that is due against the programme's shared presentation clock at paint
/// time, so decode/FEC/UI scheduling jitter never shifts A/V sync.
pub struct TileFrame {
    pub slot: Mutex<FrameSlot>,
    queue: Mutex<FrameQueue>,
    target_w: AtomicU32,
    target_h: AtomicU32,
}

impl TileFrame {
    pub(crate) fn new() -> Self {
        TileFrame {
            slot: Mutex::new(FrameSlot::default()),
            queue: Mutex::new(FrameQueue::default()),
            target_w: AtomicU32::new(0),
            target_h: AtomicU32::new(0),
        }
    }

    /// Requested output pixel size for this tile (zero = native).
    pub fn set_target(&self, width: u32, height: u32) {
        self.target_w.store(width, Ordering::Relaxed);
        self.target_h.store(height, Ordering::Relaxed);
    }

    pub fn target(&self) -> (u32, u32) {
        (
            self.target_w.load(Ordering::Relaxed),
            self.target_h.load(Ordering::Relaxed),
        )
    }

    /// Take the latest RGBA frame out of the slot if its generation differs
    /// from `last`.  Moving the buffer avoids an 8 MB clone per 1080p frame
    /// on the UI thread; the worker installs a fresh buffer next frame.
    pub fn take_if_newer(&self, last: u64) -> Option<(Vec<u8>, u32, u32, u64)> {
        let mut s = self.slot.lock();
        if s.generation <= last || s.width == 0 || s.height == 0 || s.rgba.is_empty() {
            return None;
        }
        let rgba = std::mem::take(&mut s.rgba);
        Some((rgba, s.width, s.height, s.generation))
    }

    /// Enqueue a decoded frame.  `pts` is the unrolled presentation time in
    /// 90 kHz ticks (the worker anchors the timeline when no audio clock is
    /// available); `None` means present as soon as possible.
    pub fn push_frame(
        &self,
        timeline_generation: u64,
        pts: Option<i64>,
        rgba: Vec<u8>,
        width: u32,
        height: u32,
    ) {
        if width == 0 || height == 0 || rgba.is_empty() {
            return;
        }
        let mut q = self.queue.lock();
        q.pending.push_back(QueuedFrame {
            timeline_generation,
            pts,
            rgba,
            width,
            height,
        });
        while q.pending.len() > MAX_QUEUED_FRAMES {
            q.pending.pop_front();
        }
    }

    /// Drop frames that have not been presented yet (decoder resync).
    pub fn clear_pending(&self) {
        self.queue.lock().pending.clear();
    }

    /// Present the newest queued frame whose PTS is due at `now_pts + lead`.
    /// Frames from an older timeline generation are discarded.  Returns true
    /// when the slot was updated with a new frame.
    pub fn present_due(
        &self,
        timeline_generation: u64,
        now_pts: Option<i64>,
        lead_ticks: i64,
    ) -> bool {
        let target = now_pts.map(|p| p.saturating_add(lead_ticks));
        let mut latest: Option<QueuedFrame> = None;
        {
            let mut q = self.queue.lock();
            q.pending
                .retain(|f| f.timeline_generation == timeline_generation);
            while let Some(front) = q.pending.front() {
                let due = match front.pts {
                    None => true,
                    Some(pts) => target.is_some_and(|t| pts <= t),
                };
                if due {
                    latest = q.pending.pop_front();
                } else {
                    break;
                }
            }
        }
        let Some(frame) = latest else {
            return false;
        };
        let mut s = self.slot.lock();
        s.rgba = frame.rgba;
        s.width = frame.width;
        s.height = frame.height;
        s.pts = frame.pts;
        s.timeline_generation = frame.timeline_generation;
        s.generation = s.generation.wrapping_add(1).max(1);
        s.frames += 1;
        true
    }
}

struct VideoWorker {
    program: u16,
    pid: u16,
    codec: VideoCodec,
    tx: SyncSender<[u8; 188]>,
    resync: Arc<AtomicBool>,
    stop: Arc<AtomicBool>,
    join: Option<JoinHandle<()>>,
}

impl VideoWorker {
    fn spawn(
        program: u16,
        pid: u16,
        codec: VideoCodec,
        frame: Arc<TileFrame>,
        timeline: Arc<ProgramTimeline>,
    ) -> Option<Self> {
        if !video::available() {
            return None;
        }
        // Validate that the decoder can be created before spawning.
        let _ = VideoDecoder::new(codec)?;
        // Bounded: under heavy CPU load video is best-effort and may skip to
        // the live edge, but must never starve audio/DSP/UI or accumulate an
        // unbounded backlog.
        let (tx, rx) = sync_channel::<[u8; 188]>(VIDEO_TS_QUEUE_PACKETS);
        let resync = Arc::new(AtomicBool::new(false));
        let resync_thread = resync.clone();
        let stop = Arc::new(AtomicBool::new(false));
        let stop_thread = stop.clone();
        let frame_thread = frame.clone();
        let join = std::thread::Builder::new()
            .name(format!("dvbt-video-{program}"))
            .spawn(move || {
                // Video is best-effort: yield to the DSP, decoder, audio and
                // UI threads so a software decode burst cannot starve them.
                #[cfg(target_os = "linux")]
                unsafe {
                    libc::setpriority(libc::PRIO_PROCESS, 0, 12);
                }
                let mut decoder = match VideoDecoder::new(codec) {
                    Some(d) => d,
                    None => return,
                };
                let mut extractor = PesExtractor::new();
                let mut last_pes_pts: Option<u64> = None;
                let mut last_target = (0u32, 0u32);
                loop {
                    if stop_thread.load(Ordering::Relaxed) {
                        break;
                    }
                    if resync_thread.swap(false, Ordering::AcqRel) {
                        // Fallen behind the live stream: discard queued
                        // transport packets, flush the decoder and resume at
                        // the next PES boundary.  Reset in place rather than
                        // rebuilding libavcodec state: under sustained load a
                        // fresh decoder delayed reaching the next IDR often
                        // refilled the queue and resynced again.
                        for _ in 0..=VIDEO_TS_QUEUE_PACKETS.saturating_mul(2) {
                            if rx.try_recv().is_err() {
                                break;
                            }
                        }
                        frame_thread.clear_pending();
                        extractor = PesExtractor::new();
                        decoder.reset();
                        last_pes_pts = None;
                        last_target = (0, 0);
                    }
                    let target = frame_thread.target();
                    if target != last_target {
                        decoder.set_target(target.0, target.1);
                        last_target = target;
                    }
                    match rx.recv_timeout(Duration::from_millis(80)) {
                        Ok(pkt) => {
                            let (es, pts) = extractor.push(&pkt);
                            if let Some(p) = pts {
                                last_pes_pts = Some(p);
                            }
                            if es.is_empty() {
                                continue;
                            }
                            if decoder.feed(es, pts.or(last_pes_pts)) {
                                let now = Instant::now();
                                loop {
                                    let Some(frame) = decoder.pop_frame() else {
                                        break;
                                    };
                                    let raw_pts = frame.pts.or(last_pes_pts);
                                    let (timeline_generation, pts) = match raw_pts {
                                        Some(raw) => {
                                            let (generation, pts) =
                                                timeline.video_pts(raw, now);
                                            (generation, Some(pts))
                                        }
                                        None => (timeline.generation(), None),
                                    };
                                    frame_thread.push_frame(
                                        timeline_generation,
                                        pts,
                                        frame.rgba,
                                        frame.width,
                                        frame.height,
                                    );
                                }
                            }
                        }
                        Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {}
                        Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => break,
                    }
                }
            })
            .ok()?;
        Some(VideoWorker {
            program,
            pid,
            codec,
            tx,
            resync,
            stop,
            join: Some(join),
        })
    }

    fn stop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        // Dropping the sender unblocks recv_timeout with Disconnected.
        let (dummy_tx, _) = sync_channel(1);
        let tx = std::mem::replace(&mut self.tx, dummy_tx);
        drop(tx);
        if let Some(join) = self.join.take() {
            let _ = join.join();
        }
    }
}

impl Drop for VideoWorker {
    fn drop(&mut self) {
        self.stop();
    }
}

/// Scatter/MER snapshot shared by the live diagnostics panel.
#[derive(Clone, Debug, Default)]
pub struct ConstellationDiag {
    pub label: String,
    /// PAM levels per axis for grid reference points; 0 = DQPSK ring.
    pub levels: u32,
    pub mer_db: f32,
    pub points: Vec<(f32, f32)>,
}

#[derive(Clone, Debug, Default)]
pub struct DvbTStatus {
    pub locked: bool,
    pub tps: Option<TpsInfo>,
    pub t2: Option<DvbT2Info>,
    pub services: usize,
    pub error: Option<String>,
    /// Residual carrier frequency offset in Hz (positive = signal above the
    /// tuned centre), when locked and measured by the decoder.
    pub cfo_hz: Option<f64>,
    pub constellation: Option<ConstellationDiag>,
    pub stats: Vec<(String, String)>,
}

struct VideoRoutes {
    active: bool,
    workers: HashMap<u16, VideoWorker>,
    routes: HashMap<u16, Vec<(SyncSender<[u8; 188]>, Arc<AtomicBool>)>>,
}

/// Per-channel DVB-T UI/audio/video hub shared by the decode thread, main UI
/// and the multiscreen viewport.
pub struct DvbTHub {
    pub channel_id: u32,
    pub monitor_mask: Arc<AtomicU64>,
    monitor_enabled: Mutex<Option<Arc<AtomicBool>>>,
    monitor_paused: Mutex<Option<Arc<AtomicBool>>>,
    selected_program: AtomicU16,
    programs: Mutex<Vec<DvbTProgram>>,
    /// When a previously published programme disappeared from the PSI
    /// snapshots (kept for [`PROGRAM_MISSING_GRACE`] across reacquires).
    missing_since: Mutex<HashMap<u16, Instant>>,
    /// When the selected programme disappeared from the published list.
    selection_missing_since: Mutex<Option<Instant>>,
    /// Currently airing EIT programme name per programme number.
    epg: Mutex<BTreeMap<u16, String>>,
    frames: Mutex<BTreeMap<u16, Arc<TileFrame>>>,
    video: Mutex<VideoRoutes>,
    /// Programme whose video is visible (u32::MAX = all tiles), used to keep
    /// hidden decoders idle when a tile is maximised.
    video_focus: AtomicU32,
    status: Mutex<DvbTStatus>,
    dropped_video_packets: AtomicU64,
    /// Sound-card playback clock shared by all programme timelines.
    monitor_clock: Arc<MonitorClock>,
    /// Per-programme PTS <-> monitor-bus-frame timelines.
    timelines: Mutex<HashMap<u16, Arc<ProgramTimeline>>>,
    /// Latest measured residual between the displayed video frame PTS and
    /// the audible audio PTS (after subtracting the display lead), in ms.
    video_offset_ms: AtomicI64,
}

impl DvbTHub {
    pub fn new(channel_id: u32, monitor_mask: Arc<AtomicU64>) -> Arc<Self> {
        Self::new_with_clock(channel_id, monitor_mask, MonitorClock::new())
    }

    /// Create a hub whose programme timelines follow the application's
    /// sound-card playback clock.
    pub fn new_with_clock(
        channel_id: u32,
        monitor_mask: Arc<AtomicU64>,
        monitor_clock: Arc<MonitorClock>,
    ) -> Arc<Self> {
        Arc::new(DvbTHub {
            channel_id,
            monitor_mask,
            monitor_enabled: Mutex::new(None),
            monitor_paused: Mutex::new(None),
            selected_program: AtomicU16::new(0),
            programs: Mutex::new(Vec::new()),
            missing_since: Mutex::new(HashMap::new()),
            selection_missing_since: Mutex::new(None),
            epg: Mutex::new(BTreeMap::new()),
            frames: Mutex::new(BTreeMap::new()),
            video: Mutex::new(VideoRoutes {
                active: false,
                workers: HashMap::new(),
                routes: HashMap::new(),
            }),
            video_focus: AtomicU32::new(u32::MAX),
            status: Mutex::new(DvbTStatus::default()),
            dropped_video_packets: AtomicU64::new(0),
            monitor_clock,
            timelines: Mutex::new(HashMap::new()),
            video_offset_ms: AtomicI64::new(i64::MIN),
        })
    }

    /// Record the latest video presentation residual (90 kHz ticks) measured
    /// when a tile frame was presented: `displayed_pts - audio_pts - lead`.
    pub fn set_video_offset_ticks(&self, residual_ticks: i64) {
        self.video_offset_ms.store(
            (residual_ticks as f64 * 1000.0 / 90_000.0).round() as i64,
            Ordering::Relaxed,
        );
    }

    /// Latest video presentation residual in milliseconds, when measured.
    pub fn video_offset_ms(&self) -> Option<i64> {
        let value = self.video_offset_ms.load(Ordering::Relaxed);
        (value != i64::MIN).then_some(value)
    }

    /// Statistics of an existing programme timeline (does not create one).
    pub fn timeline_stats(&self, program: u16) -> Option<crate::avsync::TimelineStats> {
        self.timelines.lock().get(&program).map(|t| t.stats())
    }

    /// Shared presentation timeline for one programme (created on demand).
    /// The timeline of the currently selected programme is armed for audio
    /// scheduling as soon as it is created, so audio resumes after a stream
    /// reset without waiting for the multiscreen viewport to repaint.
    pub fn timeline_for(&self, program: u16) -> Arc<ProgramTimeline> {
        let mut timelines = self.timelines.lock();
        let selected = self.selected_program.load(Ordering::Relaxed);
        timelines
            .entry(program)
            .or_insert_with(|| {
                let timeline =
                    ProgramTimeline::new(program, Some(self.monitor_clock.clone()));
                if program != 0 && program == selected {
                    timeline.set_audio_expected(true);
                }
                timeline
            })
            .clone()
    }

    /// Latest classified programme list.
    pub fn programs(&self) -> Vec<DvbTProgram> {
        self.programs.lock().clone()
    }

    /// Publish a fresh PSI service snapshot from the decoder.  Returns true
    /// when the visible programme list changed.
    pub fn update_services(&self, services: &[ServiceInfo]) -> bool {
        let now = Instant::now();
        let fresh_programs = {
            let mut programs = programs_from_services(services);
            let epg = self.epg.lock();
            apply_epg(&mut programs, &epg);
            programs
        };
        let selected = self.selected_program.load(Ordering::Relaxed);
        let selected_in_fresh = selected == 0
            || fresh_programs
                .iter()
                .any(|p| p.program_number == selected);
        // A decoder that just reacquired (or a transient PSI gap) publishes a
        // partial or empty snapshot before its PAT/PMT parser has seen every
        // programme.  Retain known entries for a short grace period so tiles,
        // video workers and the selected audio programme survive the
        // transient instead of being torn down and lost until a restart.
        let new_programs = {
            let current = self.programs.lock().clone();
            let fresh_numbers: std::collections::HashSet<u16> =
                fresh_programs.iter().map(|p| p.program_number).collect();
            let mut merged = fresh_programs;
            let present: std::collections::HashSet<u16> =
                merged.iter().map(|p| p.program_number).collect();
            {
                let mut missing = self.missing_since.lock();
                missing.retain(|p, _| !fresh_numbers.contains(p));
                for old in &current {
                    if present.contains(&old.program_number) {
                        continue;
                    }
                    let since = missing.entry(old.program_number).or_insert(now);
                    if now.saturating_duration_since(*since) < PROGRAM_MISSING_GRACE {
                        merged.push(old.clone());
                    }
                }
                merged.sort_by_key(|p| (!p.is_video(), p.program_number));
                let numbers: std::collections::HashSet<u16> =
                    merged.iter().map(|p| p.program_number).collect();
                missing.retain(|p, _| numbers.contains(p));
            }
            merged
        };
        if selected != 0 {
            if selected_in_fresh {
                *self.selection_missing_since.lock() = None;
            } else {
                let mut since = self.selection_missing_since.lock();
                let start = *since.get_or_insert(now);
                if now.saturating_duration_since(start) >= SELECTION_MISSING_GRACE {
                    *since = None;
                    self.selected_program.store(0, Ordering::Relaxed);
                    if let Some(old) = self.timelines.lock().get(&selected) {
                        old.set_audio_expected(false);
                    }
                }
            }
        } else {
            *self.selection_missing_since.lock() = None;
        }
        let changed = {
            let mut programs = self.programs.lock();
            if *programs == new_programs {
                false
            } else {
                *programs = new_programs;
                true
            }
        };
        if changed {
            let desired: BTreeMap<u16, (u16, Option<VideoCodec>)> = self
                .programs
                .lock()
                .iter()
                .map(|p| {
                    (
                        p.program_number,
                        p.video
                            .as_ref()
                            .map(|v| (v.pid, v.codec))
                            .unwrap_or((0, None)),
                    )
                })
                .collect();
            {
                let mut frames = self.frames.lock();
                frames.retain(|p, _| desired.contains_key(p));
                for p in desired.keys() {
                    frames
                        .entry(*p)
                        .or_insert_with(|| Arc::new(TileFrame::new()));
                }
            }
            self.timelines
                .lock()
                .retain(|p, _| desired.contains_key(p));
            self.sync_video_workers();
        }
        changed
    }

    /// Publish the current EIT programme names per programme number.
    /// Returns true when a displayed programme label changed.
    pub fn update_epg(&self, epg: &BTreeMap<u16, String>) -> bool {
        {
            let mut stored = self.epg.lock();
            if *stored == *epg {
                return false;
            }
            *stored = epg.clone();
        }
        let epg = self.epg.lock().clone();
        let mut programs = self.programs.lock();
        apply_epg(&mut programs, &epg)
    }

    /// Clear programmes/status (retune or stream restart).
    pub fn reset_stream(&self) {
        self.programs.lock().clear();
        self.missing_since.lock().clear();
        *self.selection_missing_since.lock() = None;
        self.epg.lock().clear();
        self.frames.lock().clear();
        let stop_workers = {
            let mut v = self.video.lock();
            let workers: Vec<VideoWorker> = v.workers.drain().map(|(_, w)| w).collect();
            v.routes.clear();
            drop(v);
            workers
        };
        for w in stop_workers {
            drop(w);
        }
        *self.status.lock() = DvbTStatus::default();
        self.video_offset_ms.store(i64::MIN, Ordering::Relaxed);
        {
            let mut timelines = self.timelines.lock();
            for (_, timeline) in timelines.drain() {
                timeline.reset(false);
            }
        }
        // Keep the selected programme across a transient stream reset so
        // audio resumes when the same multiplex is reacquired; update_services
        // clears it if the new multiplex does not contain that programme.
    }

    #[cfg(test)]
    fn age_missing_for_test(&self) {
        let grace = PROGRAM_MISSING_GRACE.max(SELECTION_MISSING_GRACE);
        let past = Instant::now()
            .checked_sub(grace + Duration::from_millis(10))
            .unwrap_or_else(Instant::now);
        for since in self.missing_since.lock().values_mut() {
            *since = past;
        }
        let mut selection = self.selection_missing_since.lock();
        if let Some(since) = selection.as_mut() {
            *since = past;
        }
    }

    /// Update lock status for the main UI panel.
    pub fn set_status(
        &self,
        locked: bool,
        tps: Option<TpsInfo>,
        t2: Option<DvbT2Info>,
        services: usize,
        error: Option<String>,
    ) {
        let mut s = self.status.lock();
        s.locked = locked;
        s.tps = tps;
        s.t2 = t2;
        s.services = services;
        s.error = error;
    }

    /// Publish the decoder's residual carrier offset for calibration UI.
    pub fn set_cfo_hz(&self, cfo_hz: Option<f64>) {
        self.status.lock().cfo_hz = cfo_hz;
    }

    pub fn set_diagnostics(
        &self,
        constellation: Option<ConstellationDiag>,
        stats: Vec<(String, String)>,
    ) {
        let mut s = self.status.lock();
        s.constellation = constellation;
        s.stats = stats;
    }

    pub fn status(&self) -> DvbTStatus {
        self.status.lock().clone()
    }

    /// Whether the application is currently routing this channel's decoder
    /// audio to the monitor output (channel selected and not muted).
    pub fn monitoring(&self) -> bool {
        if self.channel_id == 0 || self.channel_id >= 64 {
            return false;
        }
        if self.monitor_mask.load(Ordering::Relaxed) & (1u64 << self.channel_id) == 0 {
            return false;
        }
        let enabled = self
            .monitor_enabled
            .lock()
            .as_ref()
            .is_none_or(|enabled| enabled.load(Ordering::Relaxed));
        let paused = self
            .monitor_paused
            .lock()
            .as_ref()
            .is_some_and(|paused| paused.load(Ordering::Relaxed));
        enabled && !paused
    }

    /// Share the application's monitor master switch so selecting a tile
    /// turns audio monitoring on if it was muted.
    pub fn set_monitor_enabled_handle(&self, enabled: Arc<AtomicBool>) {
        *self.monitor_enabled.lock() = Some(enabled);
    }

    /// Share the global monitor pause switch with the hub so audio is not
    /// scheduled (and the timeline free-runs) while monitoring is paused.
    pub fn set_monitor_paused_handle(&self, paused: Arc<AtomicBool>) {
        *self.monitor_paused.lock() = Some(paused);
    }

    /// Selected audio programme (0 = none/muted).
    pub fn selected_program(&self) -> u16 {
        self.selected_program.load(Ordering::Relaxed)
    }

    /// True while `program` is the selected audio programme and its channel
    /// is routed to the monitor bus.  Unlike [`Self::monitoring`] this stays
    /// true while the monitor master switch or pause is off: the programme
    /// timeline keeps running silently so unmuting does not disturb A/V sync.
    pub fn audio_timeline_live(&self, program: u16) -> bool {
        if program == 0 || self.selected_program.load(Ordering::Relaxed) != program {
            return false;
        }
        if self.channel_id == 0 || self.channel_id >= 64 {
            return false;
        }
        self.monitor_mask.load(Ordering::Relaxed) & (1u64 << self.channel_id) != 0
    }

    /// Select the programme whose audio should play.  Enables the channel's
    /// monitor bit so clicking a tile is immediately audible.  A new
    /// selection starts a fresh audio-anchored timeline; the previous
    /// programme's timeline switches to free-run.
    pub fn select_program(&self, program: u16) {
        let previous = self.selected_program.swap(program, Ordering::Relaxed);
        if program != 0 && self.channel_id < 64 {
            self.monitor_mask
                .fetch_or(1u64 << self.channel_id, Ordering::Relaxed);
            if let Some(enabled) = self.monitor_enabled.lock().as_ref() {
                enabled.store(true, Ordering::Relaxed);
            }
        }
        if previous != program {
            if previous != 0 {
                if let Some(old) = self.timelines.lock().get(&previous) {
                    old.set_audio_expected(false);
                }
            }
            if program != 0 {
                self.timeline_for(program).reset(true);
            }
        } else if program != 0 {
            // Selecting the already-selected programme again must re-arm a
            // timeline whose audio schedule was lost across a reset.
            let timeline = self.timeline_for(program);
            if !timeline.is_audio_expected() {
                timeline.reset(true);
            }
        }
    }

    /// Turn video workers on/off (multiscreen window visibility).
    pub fn set_video_active(&self, active: bool) {
        let workers: Vec<VideoWorker> = {
            let mut v = self.video.lock();
            if v.active == active {
                return;
            }
            v.active = active;
            if active {
                Vec::new()
            } else {
                v.routes.clear();
                v.workers.drain().map(|(_, w)| w).collect()
            }
        };
        if !active {
            // Join outside the hub lock; workers exit within their poll wait.
            for w in workers {
                drop(w);
            }
            self.frames.lock().clear();
            return;
        }
        self.sync_video_workers();
        let programs = self.programs.lock().clone();
        let mut frames = self.frames.lock();
        for p in programs {
            frames
                .entry(p.program_number)
                .or_insert_with(|| Arc::new(TileFrame::new()));
        }
    }

    /// Restrict video decoding to one visible programme (`None` = all grid
    /// tiles).  Other workers drain and reset so hidden programmes consume
    /// no CPU while a tile is maximised.
    pub fn set_video_focus(&self, program: Option<u16>) {
        let focus = program.map(u32::from).unwrap_or(u32::MAX);
        if self.video_focus.swap(focus, Ordering::Relaxed) == focus {
            return;
        }
        let mut v = self.video.lock();
        if v.active {
            Self::rebuild_routes(&mut v, focus);
        }
    }

    fn rebuild_routes(v: &mut VideoRoutes, focus: u32) {
        v.routes.clear();
        for worker in v.workers.values() {
            if focus == u32::MAX || focus == u32::from(worker.program) {
                v.routes
                    .entry(worker.pid)
                    .or_default()
                    .push((worker.tx.clone(), worker.resync.clone()));
            } else {
                worker.resync.store(true, Ordering::Relaxed);
            }
        }
    }

    pub fn video_active(&self) -> bool {
        self.video.lock().active
    }

    pub fn frame_for(&self, program: u16) -> Option<Arc<TileFrame>> {
        self.frames.lock().get(&program).cloned()
    }

    pub fn dropped_video_packets(&self) -> u64 {
        self.dropped_video_packets.load(Ordering::Relaxed)
    }

    fn sync_video_workers(&self) {
        if !self.video.lock().active {
            return;
        }
        let desired: BTreeMap<u16, (u16, Option<VideoCodec>)> = self
            .programs
            .lock()
            .iter()
            .filter_map(|p| {
                p.video
                    .as_ref()
                    .map(|v| (p.program_number, (v.pid, v.codec)))
            })
            .collect();
        // Spawn/stop without holding the programs lock.
        let mut v = self.video.lock();
        // Stop workers whose programme disappeared or changed PID/codec.
        let to_stop: Vec<u16> = v
            .workers
            .iter()
            .filter(|(prog, w)| {
                desired
                    .get(prog)
                    .map(|(pid, codec)| {
                        *codec != Some(w.codec) || *pid != w.pid || codec.is_none()
                    })
                    .unwrap_or(true)
            })
            .map(|(prog, _)| *prog)
            .collect();
        for prog in to_stop {
            if let Some(mut w) = v.workers.remove(&prog) {
                w.stop();
            }
        }
        // Add missing workers.
        for (prog, (pid, codec)) in &desired {
            let Some(codec) = codec else { continue };
            if *pid == 0 || v.workers.contains_key(prog) {
                continue;
            }
            let frame = self
                .frames
                .lock()
                .get(prog)
                .cloned()
                .unwrap_or_else(|| Arc::new(TileFrame::new()));
            let timeline = self.timeline_for(*prog);
            if let Some(worker) =
                VideoWorker::spawn(*prog, *pid, *codec, frame, timeline)
            {
                v.workers.insert(*prog, worker);
            }
        }
        // Rebuild PID routes from all live workers (existing workers keep
        // their senders across programme-list updates).
        let focus = self.video_focus.load(Ordering::Relaxed);
        Self::rebuild_routes(&mut v, focus);
    }

    /// Route transport packets to the video workers of their PIDs.
    pub fn forward_packets(&self, packets: &[[u8; 188]]) {
        if packets.is_empty() {
            return;
        }
        let v = self.video.lock();
        if !v.active || v.routes.is_empty() {
            return;
        }
        for pkt in packets {
            let pid = packet_pid(pkt);
            if let Some(txs) = v.routes.get(&pid) {
                for (tx, resync) in txs {
                    match tx.try_send(*pkt) {
                        Ok(()) => {}
                        Err(TrySendError::Full(_)) => {
                            resync.store(true, Ordering::Relaxed);
                            self.dropped_video_packets.fetch_add(1, Ordering::Relaxed);
                        }
                        Err(TrySendError::Disconnected(_)) => {
                            self.dropped_video_packets.fetch_add(1, Ordering::Relaxed);
                        }
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use wavecore::ts::StreamInfo;

    fn svc(program: u16, name: &str, streams: Vec<StreamInfo>) -> ServiceInfo {
        ServiceInfo {
            program_number: program,
            pmt_pid: 0x100 + program,
            pcr_pid: None,
            streams,
            name: Some(name.to_owned()),
            provider: Some("Test".to_owned()),
        }
    }

    #[test]
    fn hub_timelines_are_per_programme_and_reset_on_selection() {
        let hub = DvbTHub::new(1, Arc::new(AtomicU64::new(0)));
        let first = hub.timeline_for(20);
        assert!(Arc::ptr_eq(&first, &hub.timeline_for(20)));
        assert!(!Arc::ptr_eq(&first, &hub.timeline_for(30)));
        let before = first.generation();
        hub.select_program(20);
        assert!(first.generation() > before, "selection starts a fresh timeline");
        let selected_gen = first.generation();
        // Selecting the same programme again is a no-op.
        hub.select_program(20);
        assert_eq!(first.generation(), selected_gen);
        // Switching selection starts the new programme's timeline and moves
        // the old one to free-run without resetting it.
        hub.select_program(30);
        assert_eq!(first.generation(), selected_gen);
        assert!(hub.timeline_for(30).generation() > 1);
    }

    #[test]
    fn audio_timeline_stays_live_while_monitor_muted() {
        let mask = Arc::new(AtomicU64::new(0));
        let enabled = Arc::new(AtomicBool::new(false));
        let hub = DvbTHub::new(3, mask.clone());
        hub.set_monitor_enabled_handle(enabled.clone());
        hub.select_program(20);
        enabled.store(false, Ordering::Relaxed);
        assert!(!hub.monitoring(), "master monitor switch is off");
        assert!(
            hub.audio_timeline_live(20),
            "selected programme keeps its silent timeline"
        );
        assert!(!hub.audio_timeline_live(21));
        enabled.store(true, Ordering::Relaxed);
        assert!(hub.monitoring());
        assert!(hub.audio_timeline_live(20));
        // Deselecting clears the timeline live flag.
        hub.select_program(0);
        assert!(!hub.audio_timeline_live(20));
    }

    #[test]
    fn tile_frame_presents_frames_in_pts_order_with_lead() {
        let frame = TileFrame::new();
        frame.push_frame(1, Some(1_000), vec![1, 1, 1, 1], 1, 1);
        frame.push_frame(1, Some(2_000), vec![2, 2, 2, 2], 1, 1);
        frame.push_frame(1, Some(3_000), vec![3, 3, 3, 3], 1, 1);
        // Not due yet without a clock.
        assert!(!frame.present_due(1, None, 100));
        assert!(!frame.present_due(1, Some(500), 100), "target 600 < 1000");
        assert!(frame.present_due(1, Some(950), 100), "target 1050 >= 1000");
        let (rgba, _, _, generation) = frame.take_if_newer(0).expect("first frame");
        assert_eq!(rgba, vec![1, 1, 1, 1]);
        assert_eq!(frame.slot.lock().pts, Some(1_000));
        assert_eq!(generation, 1);
        // Jumping ahead presents only the newest due frame.
        assert!(frame.present_due(1, Some(2_900), 100), "target 3000");
        let (rgba, _, _, generation) = frame.take_if_newer(generation).expect("latest frame");
        assert_eq!(rgba, vec![3, 3, 3, 3]);
        assert_eq!(generation, 2);
        assert_eq!(frame.slot.lock().pts, Some(3_000));
        // Nothing due at the same instant.
        assert!(!frame.present_due(1, Some(2_900), 100));
    }

    #[test]
    fn tile_frame_discards_stale_timeline_generation() {
        let frame = TileFrame::new();
        frame.push_frame(1, Some(1_000), vec![1; 4], 1, 1);
        frame.push_frame(2, Some(2_000), vec![2; 4], 1, 1);
        // Timeline reset to generation 2: the old frame is discarded and the
        // new generation's frame presents when due.
        assert!(!frame.present_due(2, Some(500), 0));
        assert!(frame.present_due(2, Some(2_000), 0));
        let (rgba, _, _, _) = frame.take_if_newer(0).expect("generation 2 frame");
        assert_eq!(rgba, vec![2; 4]);
        // A newer timeline generation discards older queued frames; a frame
        // without PTS presents as soon as its generation is current.
        frame.push_frame(3, None, vec![3; 4], 1, 1);
        assert!(frame.present_due(3, None, 0));
    }

    #[test]
    fn programs_classify_and_order_video_before_radio() {
        let services = vec![
            svc(
                30,
                "Radio One",
                vec![StreamInfo {
                    pid: 0x300,
                    stream_type: 0x04,
                    kind: StreamKind::Audio,
                    language: Some("eng".to_owned()),
                }],
            ),
            svc(
                40,
                "Data only",
                vec![StreamInfo {
                    pid: 0x400,
                    stream_type: 0x06,
                    kind: StreamKind::Data,
                    language: None,
                }],
            ),
            svc(
                20,
                "TV H264",
                vec![
                    StreamInfo {
                        pid: 0x201,
                        stream_type: 0x1B,
                        kind: StreamKind::Video,
                        language: None,
                    },
                    StreamInfo {
                        pid: 0x202,
                        stream_type: 0x0F,
                        kind: StreamKind::Audio,
                        language: Some("eng".to_owned()),
                    },
                ],
            ),
            svc(
                10,
                "TV MPEG2",
                vec![StreamInfo {
                    pid: 0x101,
                    stream_type: 0x02,
                    kind: StreamKind::Video,
                    language: None,
                }],
            ),
        ];
        let programs = programs_from_services(&services);
        assert_eq!(programs.len(), 3);
        assert_eq!(programs[0].program_number, 10);
        assert_eq!(
            programs[0].video.as_ref().unwrap().codec,
            Some(VideoCodec::Mpeg2)
        );
        assert_eq!(programs[1].program_number, 20);
        assert_eq!(
            programs[1].video.as_ref().unwrap().codec,
            Some(VideoCodec::H264)
        );
        assert_eq!(programs[1].audio.as_ref().unwrap().codec_label(), "AAC");
        assert!(programs[1].audio.as_ref().unwrap().supported());
        assert_eq!(programs[2].program_number, 30);
        assert!(programs[2].video.is_none());
        assert_eq!(programs[2].audio.as_ref().unwrap().codec_label(), "MP2");
        assert!(programs[2].audio.as_ref().unwrap().supported());
    }

    #[test]
    fn selecting_a_programme_enables_channel_monitor_and_master_switch() {
        let mask = Arc::new(AtomicU64::new(0));
        let enabled = Arc::new(AtomicBool::new(false));
        let hub = DvbTHub::new(3, mask.clone());
        hub.set_monitor_enabled_handle(enabled.clone());
        hub.select_program(32841);
        assert_eq!(hub.selected_program(), 32841);
        assert_eq!(mask.load(Ordering::Relaxed), 1 << 3);
        assert!(enabled.load(Ordering::Relaxed));
        // Selecting "none" (0) must not clear an already-enabled monitor.
        hub.select_program(0);
        assert_eq!(hub.selected_program(), 0);
    }

    #[test]
    fn epg_labels_update_and_clear_with_stream() {
        let hub = DvbTHub::new(1, Arc::new(AtomicU64::new(0)));
        let services = vec![
            svc(
                20,
                "TV H264",
                vec![StreamInfo {
                    pid: 0x201,
                    stream_type: 0x1B,
                    kind: StreamKind::Video,
                    language: None,
                }],
            ),
            svc(
                10,
                "TV MPEG2",
                vec![StreamInfo {
                    pid: 0x101,
                    stream_type: 0x02,
                    kind: StreamKind::Video,
                    language: None,
                }],
            ),
        ];
        assert!(hub.update_services(&services));
        let progs = hub.programs();
        assert!(progs.iter().all(|p| p.now_playing.is_none()));
        assert_eq!(progs[0].title_with_program(), "TV MPEG2");

        let mut epg = BTreeMap::new();
        epg.insert(10, "Morning News".to_owned());
        assert!(hub.update_epg(&epg));
        assert!(!hub.update_epg(&epg), "unchanged EPG is a no-op");
        let progs = hub.programs();
        assert_eq!(progs[0].current_program(), Some("Morning News"));
        assert_eq!(progs[0].title_with_program(), "TV MPEG2 · Morning News");
        assert!(progs[1].now_playing.is_none());

        // A service-list refresh keeps the latest EPG labels, and a newly
        // discovered service picks up its stored EPG label immediately.
        epg.insert(20, "Cartoons".to_owned());
        assert!(hub.update_epg(&epg));
        let mut services3 = services.clone();
        services3.push(svc(
            30,
            "Radio One",
            vec![StreamInfo {
                pid: 0x301,
                stream_type: 0x04,
                kind: StreamKind::Audio,
                language: Some("eng".to_owned()),
            }],
        ));
        assert!(hub.update_services(&services3));
        epg.insert(30, "Jazz Hour".to_owned());
        assert!(hub.update_epg(&epg));
        let progs = hub.programs();
        assert_eq!(progs[0].current_program(), Some("Morning News"));
        assert_eq!(progs[1].current_program(), Some("Cartoons"));
        assert_eq!(progs[2].current_program(), Some("Jazz Hour"));

        hub.reset_stream();
        assert!(hub.programs().is_empty());
        assert!(hub.update_services(&services));
        let progs = hub.programs();
        assert!(progs.iter().all(|p| p.now_playing.is_none()));
    }

    #[test]
    fn tile_frame_take_moves_frame_once_and_tracks_target() {
        let frame = TileFrame::new();
        {
            let mut slot = frame.slot.lock();
            slot.rgba = vec![1, 2, 3, 4];
            slot.width = 1;
            slot.height = 1;
            slot.generation = 3;
        }
        let (rgba, w, h, gen_no) = frame.take_if_newer(0).expect("first take");
        assert_eq!(rgba, vec![1, 2, 3, 4]);
        assert_eq!((w, h, gen_no), (1, 1, 3));
        assert!(frame.take_if_newer(0).is_none(), "buffer was moved out");
        frame.set_target(320, 180);
        assert_eq!(frame.target(), (320, 180));
    }

    #[test]
    fn video_codec_classification_covers_supported_types() {
        assert_eq!(classify_video(0x02), Some(VideoCodec::Mpeg2));
        assert_eq!(classify_video(0x1B), Some(VideoCodec::H264));
        assert_eq!(classify_video(0x24), None);
        assert_eq!(classify_video(0x10), None);
    }

    fn tv_service(program: u16) -> ServiceInfo {
        svc(
            program,
            "TV",
            vec![
                StreamInfo {
                    pid: 0x100 + program,
                    stream_type: 0x1B,
                    kind: StreamKind::Video,
                    language: None,
                },
                StreamInfo {
                    pid: 0x200 + program,
                    stream_type: 0x0F,
                    kind: StreamKind::Audio,
                    language: Some("eng".to_owned()),
                },
            ],
        )
    }

    #[test]
    fn reacquire_partial_snapshot_keeps_selection_and_audio_expected() {
        let hub = DvbTHub::new(1, Arc::new(AtomicU64::new(0)));
        assert!(hub.update_services(&[tv_service(20), tv_service(30)]));
        hub.select_program(20);
        let timeline = hub.timeline_for(20);
        assert!(timeline.is_audio_expected());

        // Decoder reset (dropped IQ / stream resync): hub state wiped but the
        // selection and its armed timeline recover once PSI returns.
        hub.reset_stream();
        assert_eq!(hub.selected_program(), 20);
        assert!(hub.timeline_for(20).is_audio_expected());

        // The first PMT parsed after reacquire belongs to another programme,
        // producing a partial non-empty list.  That must not clear the
        // selection or disarm its audio timeline.
        assert!(hub.update_services(&[tv_service(30)]));
        assert_eq!(hub.selected_program(), 20);
        assert!(hub.timeline_for(20).is_audio_expected());
        // Once the selected programme's PMT is parsed again it reappears and
        // the selection is still active.
        assert!(hub.update_services(&[tv_service(20), tv_service(30)]));
        assert_eq!(hub.selected_program(), 20);
        assert!(hub.programs().iter().any(|p| p.program_number == 20));
        assert!(hub.timeline_for(20).is_audio_expected());
    }

    #[test]
    fn reacquire_without_reset_survives_empty_and_partial_snapshots() {
        let hub = DvbTHub::new(1, Arc::new(AtomicU64::new(0)));
        assert!(hub.update_services(&[tv_service(20), tv_service(30)]));
        hub.select_program(20);
        let timeline = hub.timeline_for(20);
        let generation = timeline.generation();

        // wavecore reacquire clears its TS parser without resetting the hub.
        assert!(!hub.update_services(&[]));
        assert_eq!(hub.selected_program(), 20);
        assert!(timeline.is_audio_expected());
        assert_eq!(hub.programs().len(), 2);
        assert!(!hub.update_services(&[tv_service(30)]));
        assert_eq!(hub.selected_program(), 20);
        assert_eq!(timeline.generation(), generation);
        assert!(timeline.is_audio_expected());
    }

    #[test]
    fn selecting_same_programme_rearms_cleared_timeline() {
        let hub = DvbTHub::new(1, Arc::new(AtomicU64::new(0)));
        hub.select_program(20);
        let timeline = hub.timeline_for(20);
        timeline.set_audio_expected(false);
        hub.select_program(20);
        assert!(timeline.is_audio_expected());
    }

    #[test]
    fn programme_and_selection_expire_after_grace() {
        let hub = DvbTHub::new(1, Arc::new(AtomicU64::new(0)));
        assert!(hub.update_services(&[tv_service(20), tv_service(30)]));
        hub.select_program(20);
        // First missing snapshot starts the grace timers.
        assert!(!hub.update_services(&[tv_service(30)]));
        assert_eq!(hub.selected_program(), 20);
        hub.age_missing_for_test();
        assert!(hub.update_services(&[tv_service(30)]));
        assert_eq!(hub.selected_program(), 0);
        assert!(
            !hub.programs().iter().any(|p| p.program_number == 20),
            "programme removed once the grace period expires"
        );
        assert!(!hub.timeline_for(20).is_audio_expected());
    }
}
