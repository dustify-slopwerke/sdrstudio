//! SDR backends and the radio control thread.
//!
//! The UI never calls a vendor API directly.  A [`RadioSession`] owns a worker
//! thread, a lock-free IQ ring and a command channel; tuning and gain changes
//! are applied without restarting the stream where the hardware allows it.

pub mod autogain;
pub mod hackrf;
pub mod playback;
pub mod recorder;
pub mod ring;
pub mod rtlsdr;
pub mod sdrplay;

use std::collections::{HashSet, VecDeque};
use std::sync::{Arc, OnceLock};
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use anyhow::{Result, bail};
use parking_lot::Mutex;

pub use recorder::RecorderControl;
pub use ring::IqRing;
pub use sdrplay::{Bandwidth, SdrplayConfig, SdrplayReceiver, StreamSink};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BackendKind {
    Sdrplay,
    RtlSdr,
    HackRf,
    /// Samples replayed from an IQ file by [`playback`].
    File,
}

impl BackendKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::Sdrplay => "SDRplay",
            Self::RtlSdr => "RTL-SDR",
            Self::HackRf => "HackRF",
            Self::File => "IQ file",
        }
    }
}

#[derive(Clone, Debug)]
pub struct DeviceDescriptor {
    pub backend: BackendKind,
    pub index: usize,
    pub name: String,
    pub serial: String,
    /// SDRplay tuner selection (RSPduo exposes two tuners under one serial).
    pub tuner: u8,
    /// Highest valid SDRplay LNA state (0 for other backends).
    pub max_lna_state: u8,
}

impl DeviceDescriptor {
    /// Stable identity key used to prevent two radios opening the same
    /// hardware.  File playback sessions are exempt (repeated files allowed).
    /// Prefers serial (+ tuner), falling back to model/index only when the
    /// backend reports no serial.
    pub fn hardware_key(&self) -> Option<DeviceKey> {
        if self.backend == BackendKind::File {
            return None;
        }
        let serial = self.serial.trim();
        let id = if !serial.is_empty() {
            if self.backend == BackendKind::Sdrplay {
                format!("{serial}:tuner{}", self.tuner)
            } else {
                serial.to_owned()
            }
        } else if self.backend == BackendKind::Sdrplay {
            format!("{}:tuner{}", self.name, self.tuner)
        } else {
            format!("{}#{}", self.name, self.index)
        };
        Some(DeviceKey {
            backend: self.backend,
            id,
        })
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct DeviceKey {
    pub backend: BackendKind,
    pub id: String,
}

/// Gain and hardware options for every backend.
#[derive(Clone, Debug)]
pub struct RadioConfig {
    pub sample_rate: f64,
    pub center_hz: f64,
    pub ppm: f64,
    // SDRplay
    pub lna_state: u8,
    pub if_gr_db: i32,
    /// Automatically lower SDRplay gain on overload and recover when clear.
    pub auto_gain: bool,
    pub decimation: u8,
    // RTL-SDR
    pub rtl_gain_db: f64,
    pub rtl_agc: bool,
    // HackRF
    pub hackrf_lna_db: u32,
    pub hackrf_vga_db: u32,
    pub hackrf_amp: bool,
    // Shared
    pub bias_t: bool,
    pub rf_notch: bool,
    pub dab_notch: bool,
    pub agc: bool,
}

impl Default for RadioConfig {
    fn default() -> Self {
        Self {
            sample_rate: 2_048_000.0,
            center_hz: 144_800_000.0,
            ppm: 0.0,
            lna_state: 4,
            if_gr_db: 40,
            auto_gain: false,
            decimation: 1,
            rtl_gain_db: 30.0,
            rtl_agc: false,
            hackrf_lna_db: 24,
            hackrf_vga_db: 30,
            hackrf_amp: false,
            bias_t: false,
            rf_notch: false,
            dab_notch: false,
            agc: false,
        }
    }
}

impl RadioConfig {
    pub fn sdrplay(&self) -> SdrplayConfig {
        SdrplayConfig {
            sample_rate: self.sample_rate,
            center_hz: self.center_hz,
            lna_state: self.lna_state,
            if_gr_db: self.if_gr_db,
            ppm: self.ppm,
            bias_t: self.bias_t,
            rf_notch: self.rf_notch,
            dab_notch: self.dab_notch,
            agc: self.agc,
            bandwidth: Bandwidth::for_rate(self.sample_rate),
            decimation: self.decimation,
        }
    }
}

#[derive(Clone, Debug)]
pub enum RadioCommand {
    SetCenter(f64),
    SetGain(RadioConfig),
    SetPpm(f64),
    SetSampleRate(f64),
    SetBiasT(bool),
    SetRfNotch(bool),
    SetDabNotch(bool),
    SetAgc(bool),
    Stop,
}

/// Ordered discontinuity markers for chunks dropped because the IQ ring was
/// full.  `mark` is the cumulative count of accepted pairs before the gap and
/// `pairs` is the lost duration at the hardware rate.  The DSP thread uses
/// the mark to insert the gap at the exact point in the stream where samples
/// were lost instead of at the start of the buffered pre-drop block.
#[derive(Debug, Default)]
pub struct DropTracker {
    events: Mutex<VecDeque<(u64, u64)>>,
}

impl DropTracker {
    pub fn new() -> Arc<Self> {
        Arc::new(Self::default())
    }

    pub fn record(&self, mark: u64, pairs: u64) {
        if pairs > 0 {
            self.events.lock().push_back((mark, pairs));
        }
    }

    pub fn peek(&self) -> Option<(u64, u64)> {
        self.events.lock().front().copied()
    }

    pub fn pop(&self) -> Option<(u64, u64)> {
        self.events.lock().pop_front()
    }

    pub fn clear(&self) {
        self.events.lock().clear();
    }
}

/// Live counters shared by the radio thread, DSP thread and UI.
pub struct RadioStatus {
    pub center_hz: AtomicU64,
    pub sample_rate: AtomicU64,
    pub samples: AtomicU64,
    pub dropped: AtomicU64,
    /// Exact stream positions of dropped IQ chunks (see [`DropTracker`]).
    pub drop_tracker: Arc<DropTracker>,
    pub overflows: AtomicU32,
    /// Set by the UI when the user clears the overload counter; the next
    /// status sync clears the backend's cumulative count as well.
    reset_overruns_pending: AtomicBool,
    /// Same acknowledgement for the dropped-sample counter.
    reset_dropped_pending: AtomicBool,
    /// True while the SDR reports an uncorrected overload.
    pub overload_active: AtomicBool,
    /// Hardware-reported gain in dB (f32 bits); NaN until the first report.
    pub gain_db: AtomicU32,
    pub streaming: AtomicBool,
    /// Set when a file playback reaches the end of its recording.
    pub finished: AtomicBool,
    /// UTC Unix time (f64 bits) of IQ sample 0 when replaying a recording
    /// with a `started_utc` sidecar; NaN for live radio.
    started_unix: AtomicU64,
    pub device_removed: AtomicBool,
    pub error: Mutex<Option<String>>,
    pub backend: Mutex<Option<String>>,
}

impl RadioStatus {
    fn new() -> Self {
        Self::with_tracker(DropTracker::new())
    }

    fn with_tracker(drop_tracker: Arc<DropTracker>) -> Self {
        Self {
            center_hz: AtomicU64::new(0),
            sample_rate: AtomicU64::new(0),
            samples: AtomicU64::new(0),
            dropped: AtomicU64::new(0),
            drop_tracker,
            overflows: AtomicU32::new(0),
            reset_overruns_pending: AtomicBool::new(false),
            reset_dropped_pending: AtomicBool::new(false),
            overload_active: AtomicBool::new(false),
            gain_db: AtomicU32::new(f32::NAN.to_bits()),
            streaming: AtomicBool::new(false),
            finished: AtomicBool::new(false),
            started_unix: AtomicU64::new(f64::NAN.to_bits()),
            device_removed: AtomicBool::new(false),
            error: Mutex::new(None),
            backend: Mutex::new(None),
        }
    }

    pub fn center(&self) -> f64 {
        f64::from_bits(self.center_hz.load(Ordering::Relaxed))
    }

    pub fn rate(&self) -> f64 {
        f64::from_bits(self.sample_rate.load(Ordering::Relaxed))
    }

    /// UTC Unix time of sample 0 for file playback, when known.
    pub fn started_unix(&self) -> Option<f64> {
        let v = f64::from_bits(self.started_unix.load(Ordering::Relaxed));
        v.is_finite().then_some(v)
    }

    pub fn set_started_unix(&self, unix: Option<f64>) {
        self.started_unix.store(
            unix.filter(|v| v.is_finite()).unwrap_or(f64::NAN).to_bits(),
            Ordering::Relaxed,
        );
    }

    pub fn dropped_samples(&self) -> u64 {
        self.dropped.load(Ordering::Relaxed)
    }

    /// Clear the cumulative dropped-sample count.  As with the overload
    /// counter, the backend's sink counter is zeroed on the radio thread's
    /// next status sync so old drops do not reappear; later drops count from
    /// zero again.
    pub fn reset_dropped(&self) {
        self.dropped.store(0, Ordering::Relaxed);
        self.reset_dropped_pending.store(true, Ordering::Release);
    }

    pub fn overrun_count(&self) -> u32 {
        self.overflows.load(Ordering::Relaxed)
    }

    /// Clear the cumulative overload count.  The backend's own counter is
    /// cleared on the radio thread's next status sync, so past events do not
    /// reappear; later overloads count up from zero again.
    pub fn reset_overruns(&self) {
        self.overflows.store(0, Ordering::Relaxed);
        self.reset_overruns_pending.store(true, Ordering::Release);
    }

    pub fn overload_active(&self) -> bool {
        self.overload_active.load(Ordering::Relaxed)
    }

    /// Gain the backend last reported applying, in dB.
    pub fn gain_db(&self) -> Option<f32> {
        let gain = f32::from_bits(self.gain_db.load(Ordering::Relaxed));
        gain.is_finite().then_some(gain)
    }

    pub fn set_error(&self, message: impl Into<String>) {
        *self.error.lock() = Some(message.into());
        self.streaming.store(false, Ordering::Relaxed);
    }

    pub fn take_error(&self) -> Option<String> {
        self.error.lock().take()
    }
}

/// Push a block of interleaved `i16` samples into the sink's ring.
/// Copy callback counters into the UI-visible status.
pub fn sync_sink_status(status: &RadioStatus, sink: &StreamSink) {
    status
        .samples
        .store(sink.samples.load(Ordering::Relaxed), Ordering::Relaxed);
    if status.reset_dropped_pending.swap(false, Ordering::AcqRel) {
        sink.dropped.store(0, Ordering::Relaxed);
    }
    status
        .dropped
        .store(sink.dropped.load(Ordering::Relaxed), Ordering::Relaxed);
    if status.reset_overruns_pending.swap(false, Ordering::AcqRel) {
        sink.overflows.store(0, Ordering::Relaxed);
    }
    status
        .overflows
        .store(sink.overflows.load(Ordering::Relaxed), Ordering::Relaxed);
    status.overload_active.store(
        sink.overload_active.load(Ordering::Relaxed),
        Ordering::Relaxed,
    );
    status
        .gain_db
        .store(sink.gain_db.load(Ordering::Relaxed), Ordering::Relaxed);
}

pub fn push_sink(sink: &StreamSink, samples: &[i16]) {
    let pairs = (samples.len() / 2) as u64;
    let record_drop = || {
        sink.dropped.fetch_add(pairs, Ordering::Relaxed);
        sink.drop_tracker
            .record(sink.accepted_pairs.load(Ordering::Relaxed), pairs);
    };
    let Some(producer) = sink.producer.get() else {
        record_drop();
        return;
    };
    let mut p = producer.lock();
    let Ok(mut chunk) = p.write_chunk_uninit(samples.len()) else {
        record_drop();
        return;
    };
    let (a, b) = chunk.as_mut_slices();
    for (slot, &value) in a.iter_mut().zip(samples.iter()) {
        slot.write(value);
    }
    for (slot, &value) in b.iter_mut().zip(samples[a.len()..].iter()) {
        slot.write(value);
    }
    unsafe { chunk.commit_all() };
    sink.accepted_pairs.fetch_add(pairs, Ordering::Relaxed);
}

/// A running radio: IQ consumer plus controls for the owning thread.
pub struct RadioSession {
    pub descriptor: DeviceDescriptor,
    pub status: Arc<RadioStatus>,
    pub consumer: rtrb::Consumer<i16>,
    pub commands: Sender<RadioCommand>,
    pub sample_rate: f64,
    join: Option<JoinHandle<()>>,
    _lease: DeviceLease,
}

impl RadioSession {
    pub fn send(&self, command: RadioCommand) {
        let _ = self.commands.send(command);
    }

    /// Hand the IQ consumer to the DSP thread.  A stub consumer is left behind
    /// so the session can still be dropped normally.
    pub fn take_consumer(&mut self) -> rtrb::Consumer<i16> {
        let (producer, stub) = rtrb::RingBuffer::new(1);
        drop(producer);
        std::mem::replace(&mut self.consumer, stub)
    }

    /// Stop the stream and wait for the worker to release the hardware.
    pub fn stop(&mut self) {
        let _ = self.commands.send(RadioCommand::Stop);
        if let Some(join) = self.join.take() {
            let _ = join.join();
        }
    }
}

impl Drop for RadioSession {
    fn drop(&mut self) {
        self.stop();
    }
}

/// Enumerate every supported device.  SDRplay failures (missing library or
/// service) are reported softly so the UI can offer the other backends.
pub fn enumerate_devices() -> (Vec<DeviceDescriptor>, Vec<String>) {
    let mut devices = Vec::new();
    let mut notes = Vec::new();

    match sdrplay::SdrplayApi::open() {
        Ok(api) => {
            for info in api.devices() {
                if !info.available {
                    continue;
                }
                devices.push(DeviceDescriptor {
                    backend: BackendKind::Sdrplay,
                    index: info.index,
                    name: format!("{} ({})", info.model, info.serial),
                    serial: info.serial,
                    tuner: info.tuner.max(0) as u8,
                    max_lna_state: sdrplay::max_lna_state_for_hw(info.hw_ver),
                });
            }
        }
        Err(e) => notes.push(format!("SDRplay: {e}")),
    }

    match rtlsdr::enumerate() {
        Ok(found) => {
            devices.extend(
                found
                    .into_iter()
                    .map(|(index, name, serial)| DeviceDescriptor {
                        backend: BackendKind::RtlSdr,
                        index,
                        name,
                        serial,
                        tuner: 0,
                        max_lna_state: 0,
                    }),
            )
        }
        Err(e) => notes.push(format!("RTL-SDR: {e}")),
    }

    match hackrf::enumerate() {
        Ok(found) => {
            devices.extend(
                found
                    .into_iter()
                    .map(|(index, name, serial)| DeviceDescriptor {
                        backend: BackendKind::HackRf,
                        index,
                        name,
                        serial,
                        tuner: 0,
                        max_lna_state: 0,
                    }),
            )
        }
        Err(e) => notes.push(format!("HackRF: {e}")),
    }

    (devices, notes)
}

static DEVICE_LEASES: OnceLock<Mutex<HashSet<DeviceKey>>> = OnceLock::new();

fn device_leases() -> &'static Mutex<HashSet<DeviceKey>> {
    DEVICE_LEASES.get_or_init(|| Mutex::new(HashSet::new()))
}

/// Exclusive ownership of a hardware device while a radio session is alive.
/// Dropping the lease (session stop/drop) releases the device.
pub struct DeviceLease {
    key: Option<DeviceKey>,
}

impl DeviceLease {
    fn none() -> Self {
        Self { key: None }
    }
}

impl Drop for DeviceLease {
    fn drop(&mut self) {
        if let Some(key) = self.key.take() {
            device_leases().lock().remove(&key);
        }
    }
}

/// Acquire exclusive use of a hardware device, or fail if another radio
/// already holds it.
pub fn acquire_device(descriptor: &DeviceDescriptor) -> Result<DeviceLease> {
    let Some(key) = descriptor.hardware_key() else {
        return Ok(DeviceLease::none());
    };
    let mut leases = device_leases().lock();
    if !leases.insert(key.clone()) {
        bail!(
            "{} is already in use by another radio",
            descriptor.name
        );
    }
    Ok(DeviceLease { key: Some(key) })
}

/// Whether a hardware device is currently leased by a running radio.
pub fn device_in_use(descriptor: &DeviceDescriptor) -> bool {
    descriptor
        .hardware_key()
        .is_some_and(|key| device_leases().lock().contains(&key))
}

/// Resolve a device to its current backend index by stable identity (serial),
/// falling back to the stored index when the device reports no serial or is
/// no longer found.
fn resolve_device_index(descriptor: &DeviceDescriptor) -> usize {
    let serial = descriptor.serial.trim();
    if serial.is_empty() {
        return descriptor.index;
    }
    match descriptor.backend {
        BackendKind::RtlSdr => {
            if let Ok(found) = rtlsdr::enumerate()
                && let Some((index, _, _)) = found
                    .into_iter()
                    .find(|(_, _, dev_serial)| dev_serial.trim() == serial)
            {
                return index;
            }
        }
        BackendKind::HackRf => {
            if let Ok(found) = hackrf::enumerate()
                && let Some((index, _, _)) = found
                    .into_iter()
                    .find(|(_, _, dev_serial)| dev_serial.trim() == serial)
            {
                return index;
            }
        }
        BackendKind::Sdrplay => {
            if let Ok(api) = sdrplay::SdrplayApi::open()
                && let Some(info) = api
                    .devices()
                    .into_iter()
                    .find(|info| info.serial == serial && info.tuner.max(0) as u8 == descriptor.tuner)
            {
                return info.index;
            }
        }
        BackendKind::File => {}
    }
    descriptor.index
}

/// Start streaming from a device.  The returned ring consumer belongs to the
/// DSP thread and the command sender to the UI.
pub fn start(descriptor: &DeviceDescriptor, config: &RadioConfig) -> Result<RadioSession> {
    let lease = acquire_device(descriptor)?;
    let ring = IqRing::for_rate(config.sample_rate);
    let sink = StreamSink::new();
    let _ = sink.producer.set(Mutex::new(ring.producer));
    let status = Arc::new(RadioStatus::with_tracker(sink.drop_tracker.clone()));
    status
        .center_hz
        .store(config.center_hz.to_bits(), Ordering::Relaxed);
    status
        .sample_rate
        .store(config.sample_rate.to_bits(), Ordering::Relaxed);
    *status.backend.lock() = Some(descriptor.name.clone());

    let (cmd_tx, cmd_rx) = channel();
    let worker_status = status.clone();
    let sink_for_thread = sink.clone();
    let mut descriptor_owned = descriptor.clone();
    descriptor_owned.index = resolve_device_index(descriptor);
    let config_owned = config.clone();

    let join = std::thread::Builder::new()
        .name("sdr-radio".into())
        .spawn(move || {
            let result = match descriptor_owned.backend {
                BackendKind::Sdrplay => run_sdrplay(
                    &descriptor_owned,
                    &config_owned,
                    sink_for_thread,
                    worker_status.clone(),
                    cmd_rx,
                ),
                BackendKind::RtlSdr => rtlsdr::run(
                    descriptor_owned.index,
                    &config_owned,
                    sink_for_thread,
                    worker_status.clone(),
                    cmd_rx,
                ),
                BackendKind::HackRf => hackrf::run(
                    descriptor_owned.index,
                    &config_owned,
                    sink_for_thread,
                    worker_status.clone(),
                    cmd_rx,
                ),
                BackendKind::File => Err(anyhow::anyhow!(
                    "IQ file playback uses radio::playback::start()"
                )),
            };
            worker_status.streaming.store(false, Ordering::Relaxed);
            if let Err(e) = result {
                worker_status.set_error(format!("{e:#}"));
            }
        })
        .map_err(|e| anyhow::anyhow!("failed to spawn radio thread: {e}"))?;

    Ok(RadioSession {
        descriptor: descriptor.clone(),
        status,
        consumer: ring.consumer,
        commands: cmd_tx,
        sample_rate: config.sample_rate,
        join: Some(join),
        _lease: lease,
    })
}

/// Minimum spacing between SDRplay retune updates.  A spectrum drag queues a
/// retune on every UI frame; the API service answers each `Update`
/// synchronously and can return `ServiceNotResponding` when hammered, which
/// also leaves the service needing a restart.  Retunes are coalesced to the
/// newest frequency and paced to this interval instead.
const SDRPLAY_UPDATE_MIN_INTERVAL: Duration = Duration::from_millis(100);
/// Delay before retrying a retune that still failed after the API-level
/// retries.
const SDRPLAY_CENTER_RETRY_DELAY: Duration = Duration::from_millis(250);
/// Give up after this many paced retune failures in a row.
const SDRPLAY_CENTER_MAX_FAILURES: u32 = 10;

/// Wraps the pending SDRplay retune so a drag coalesces to one frequency per
/// pacing interval and transient failures back off instead of spamming the
/// API service.
struct RetunePacer {
    min_interval: Duration,
    retry_delay: Duration,
    pending: Option<f64>,
    next_at: Instant,
    failures: u32,
}

impl RetunePacer {
    fn new(min_interval: Duration, retry_delay: Duration, now: Instant) -> Self {
        Self {
            min_interval,
            retry_delay,
            pending: None,
            next_at: now,
            failures: 0,
        }
    }

    fn request(&mut self, hz: f64) {
        self.pending = Some(hz);
    }

    /// How long the worker may block waiting for commands before the next
    /// scheduled retune or gain/ppm/bias/AGC hardware update is due.
    fn wait_timeout_any(&self, now: Instant, idle: Duration, other_pending: bool) -> Duration {
        if self.pending.is_some() || other_pending {
            self.next_at.saturating_duration_since(now)
        } else {
            idle
        }
    }

    /// Delay the next hardware update by one pacing interval.
    fn defer(&mut self, now: Instant) {
        self.next_at = now + self.min_interval;
    }

    /// The frequency to apply now, if one is pending and the pacing interval
    /// has elapsed.
    fn due(&self, now: Instant) -> Option<f64> {
        match self.pending {
            Some(hz) if now >= self.next_at => Some(hz),
            _ => None,
        }
    }

    fn applied(&mut self, now: Instant) {
        self.pending = None;
        self.failures = 0;
        self.next_at = now + self.min_interval;
    }

    /// Record a failed retune; returns true once the failure limit is hit.
    fn failed(&mut self, now: Instant, max_failures: u32) -> bool {
        self.failures += 1;
        self.next_at = now + self.retry_delay;
        self.failures >= max_failures
    }
}

/// Coalesced non-retune hardware updates.  Sliders send a command on every
/// UI frame while dragged; keeping only the newest value and applying it on
/// the shared pacing schedule stops them flooding the SDRplay API too.
#[derive(Default)]
struct PendingHardware {
    gain: Option<RadioConfig>,
    ppm: Option<f64>,
    bias_t: Option<bool>,
    rf_notch: Option<bool>,
    dab_notch: Option<bool>,
    agc: Option<bool>,
}

impl PendingHardware {
    fn any(&self) -> bool {
        self.gain.is_some()
            || self.ppm.is_some()
            || self.bias_t.is_some()
            || self.rf_notch.is_some()
            || self.dab_notch.is_some()
            || self.agc.is_some()
    }

    /// Apply at most one pending update; returns true when something was
    /// applied.
    fn apply(&mut self, receiver: &mut SdrplayReceiver, status: &RadioStatus) -> Result<bool> {
        if let Some(cfg) = self.gain.take() {
            receiver.set_gain(cfg.lna_state, cfg.if_gr_db)?;
            status
                .sample_rate
                .store(cfg.sample_rate.to_bits(), Ordering::Relaxed);
            return Ok(true);
        }
        if let Some(ppm) = self.ppm.take() {
            receiver.set_ppm(ppm)?;
            return Ok(true);
        }
        if let Some(on) = self.bias_t.take() {
            receiver.set_bias_t(on)?;
            return Ok(true);
        }
        if let Some(on) = self.rf_notch.take() {
            receiver.set_rf_notch(on)?;
            return Ok(true);
        }
        if let Some(on) = self.dab_notch.take() {
            receiver.set_dab_notch(on)?;
            return Ok(true);
        }
        if let Some(on) = self.agc.take() {
            receiver.set_agc(on)?;
            return Ok(true);
        }
        Ok(false)
    }
}

enum SdrplayCommandOutcome {
    Continue,
    Stop,
}

fn apply_sdrplay_command(
    pacer: &mut RetunePacer,
    pending: &mut PendingHardware,
    command: RadioCommand,
) -> Result<SdrplayCommandOutcome> {
    match command {
        RadioCommand::Stop => Ok(SdrplayCommandOutcome::Stop),
        // Hardware updates are coalesced and paced by the caller.
        RadioCommand::SetCenter(hz) => {
            pacer.request(hz);
            Ok(SdrplayCommandOutcome::Continue)
        }
        RadioCommand::SetGain(cfg) => {
            pending.gain = Some(cfg);
            Ok(SdrplayCommandOutcome::Continue)
        }
        RadioCommand::SetPpm(ppm) => {
            pending.ppm = Some(ppm);
            Ok(SdrplayCommandOutcome::Continue)
        }
        RadioCommand::SetBiasT(on) => {
            pending.bias_t = Some(on);
            Ok(SdrplayCommandOutcome::Continue)
        }
        RadioCommand::SetRfNotch(on) => {
            pending.rf_notch = Some(on);
            Ok(SdrplayCommandOutcome::Continue)
        }
        RadioCommand::SetDabNotch(on) => {
            pending.dab_notch = Some(on);
            Ok(SdrplayCommandOutcome::Continue)
        }
        RadioCommand::SetAgc(on) => {
            pending.agc = Some(on);
            Ok(SdrplayCommandOutcome::Continue)
        }
        RadioCommand::SetSampleRate(rate) => {
            bail!("restart required for sample rate {rate}")
        }
    }
}

fn run_sdrplay(
    descriptor: &DeviceDescriptor,
    config: &RadioConfig,
    sink: Arc<StreamSink>,
    status: Arc<RadioStatus>,
    rx: Receiver<RadioCommand>,
) -> Result<()> {
    let mut api = sdrplay::SdrplayApi::open()?;
    let mut receiver = api.select(descriptor.index)?;
    receiver.start(&config.sdrplay(), sink.clone())?;
    status.streaming.store(true, Ordering::Relaxed);

    let mut pacer = RetunePacer::new(
        SDRPLAY_UPDATE_MIN_INTERVAL,
        SDRPLAY_CENTER_RETRY_DELAY,
        Instant::now(),
    );
    let mut pending = PendingHardware::default();

    'worker: loop {
        let wait = pacer.wait_timeout_any(Instant::now(), Duration::from_millis(50), pending.any());
        let mut stop = false;
        match rx.recv_timeout(wait) {
            Ok(RadioCommand::Stop) | Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => {
                stop = true
            }
            Ok(command) => match apply_sdrplay_command(&mut pacer, &mut pending, command) {
                Ok(SdrplayCommandOutcome::Stop) => stop = true,
                Ok(SdrplayCommandOutcome::Continue) => {}
                Err(e) => {
                    status.set_error(format!("{e:#}"));
                    stop = true;
                }
            },
            Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {}
        }
        // Drain queued commands without blocking, keeping only the newest
        // centre frequency so a drag never queues up stale retunes.
        while !stop {
            match rx.try_recv() {
                Ok(command) => match apply_sdrplay_command(&mut pacer, &mut pending, command) {
                    Ok(SdrplayCommandOutcome::Stop) => stop = true,
                    Ok(SdrplayCommandOutcome::Continue) => {}
                    Err(e) => {
                        status.set_error(format!("{e:#}"));
                        stop = true;
                    }
                },
                Err(std::sync::mpsc::TryRecvError::Empty) => break,
                Err(std::sync::mpsc::TryRecvError::Disconnected) => stop = true,
            }
        }
        if stop {
            break 'worker;
        }

        // Acknowledge overload notifications on this thread so all Update
        // calls are serialised.
        let acks = sink.overload_ack_pending.swap(0, Ordering::AcqRel);
        if acks > 0 {
            let ack_tuner = sink.overload_ack_tuner.load(Ordering::Relaxed);
            if ack_tuner > 0 {
                for _ in 0..acks {
                    let _ = receiver.ack_overload(ack_tuner);
                }
            }
        }

        let now = Instant::now();
        if let Some(hz) = pacer.due(now) {
            match receiver.set_center_hz(hz) {
                Ok(()) => {
                    status.center_hz.store(hz.to_bits(), Ordering::Relaxed);
                    pacer.applied(Instant::now());
                }
                Err(e) => {
                    if pacer.failed(Instant::now(), SDRPLAY_CENTER_MAX_FAILURES) {
                        status.set_error(format!("{e:#}"));
                        break 'worker;
                    }
                }
            }
        } else if now >= pacer.next_at && pending.any() {
            match pending.apply(&mut receiver, &status) {
                Ok(applied) => {
                    if applied {
                        pacer.defer(Instant::now());
                    }
                }
                Err(e) => {
                    status.set_error(format!("{e:#}"));
                    break 'worker;
                }
            }
        }

        sync_sink_status(&status, &sink);
        if sink.device_removed.load(Ordering::Relaxed) {
            status.device_removed.store(true, Ordering::Relaxed);
            break;
        }
    }

    status.streaming.store(false, Ordering::Relaxed);
    receiver.stop();
    Ok(())
}

/// Sample rates commonly supported by all backends.
pub const COMMON_RATES: &[f64] = &[
    1_024_000.0,
    1_536_000.0,
    2_000_000.0,
    2_048_000.0,
    2_400_000.0,
    3_200_000.0,
    4_000_000.0,
    4_096_000.0,
    5_000_000.0,
    6_000_000.0,
    8_000_000.0,
    10_000_000.0,
];

pub fn closest_common_rate(rate: f64) -> f64 {
    COMMON_RATES
        .iter()
        .copied()
        .min_by(|a, b| (a - rate).abs().total_cmp(&(b - rate).abs()))
        .unwrap_or(2_048_000.0)
}

pub fn check_rate(backend: BackendKind, rate: f64) -> Result<()> {
    if !(rate.is_finite() && rate > 0.0) {
        bail!("invalid sample rate");
    }
    match backend {
        BackendKind::RtlSdr if rate > 3_200_000.0 => {
            bail!("RTL-SDR maximum sample rate is 3.2 MS/s")
        }
        BackendKind::HackRf if !(2_000_000.0..=20_000_000.0).contains(&rate) => {
            bail!("HackRF sample rate must be between 2 and 20 MS/s")
        }
        BackendKind::Sdrplay if !SAMPLE_RATES_SDRPLAY.iter().any(|&r| (r - rate).abs() < 1.0) => {
            bail!("SDRplay supports 2, 2.048, 4, 4.096, 5–10 MS/s")
        }
        _ => Ok(()),
    }
}

pub const SAMPLE_RATES_SDRPLAY: &[f64] = sdrplay::SAMPLE_RATES;

#[cfg(test)]
mod device_lease_tests {
    use super::*;

    fn hw(backend: BackendKind, serial: &str, tuner: u8, index: usize) -> DeviceDescriptor {
        DeviceDescriptor {
            backend,
            index,
            name: format!("Test device {serial}"),
            serial: serial.to_owned(),
            tuner,
            max_lna_state: 0,
        }
    }

    #[test]
    fn lease_rejects_duplicate_hardware_and_releases_on_drop() {
        let first = hw(BackendKind::RtlSdr, "LEASE-A-1", 0, 0);
        let same_later = hw(BackendKind::RtlSdr, "LEASE-A-1", 0, 3);
        let other = hw(BackendKind::RtlSdr, "LEASE-A-2", 0, 1);
        let lease = acquire_device(&first).expect("first lease");
        assert!(device_in_use(&first));
        assert!(device_in_use(&same_later));
        assert!(acquire_device(&same_later).is_err());
        let lease2 = acquire_device(&other).expect("distinct device allowed");
        assert!(device_in_use(&other));
        drop(lease);
        assert!(!device_in_use(&first));
        let lease3 = acquire_device(&same_later).expect("released device re-acquirable");
        drop(lease2);
        drop(lease3);
    }

    #[test]
    fn sdrplay_tuners_are_distinct_but_same_serial_blocks() {
        let tuner_a = hw(BackendKind::Sdrplay, "RSPDUO-1", 0, 0);
        let tuner_b = hw(BackendKind::Sdrplay, "RSPDUO-1", 1, 1);
        let other_copy = hw(BackendKind::Sdrplay, "RSPDUO-1", 0, 5);
        let a = acquire_device(&tuner_a).expect("tuner A");
        let b = acquire_device(&tuner_b).expect("tuner B distinct");
        assert!(acquire_device(&other_copy).is_err());
        drop(a);
        drop(b);
    }

    #[test]
    fn file_playback_is_exempt_from_leases() {
        let file_a = hw(BackendKind::File, "/tmp/rec.iq", 0, 0);
        let file_b = hw(BackendKind::File, "/tmp/rec.iq", 0, 0);
        assert!(file_a.hardware_key().is_none());
        let a = acquire_device(&file_a).expect("file lease");
        let b = acquire_device(&file_b).expect("same file allowed twice");
        assert!(!device_in_use(&file_a));
        drop(a);
        drop(b);
    }
}

#[cfg(test)]
mod drop_tracker_tests {
    use super::*;

    #[test]
    fn ring_overflow_records_gap_after_already_buffered_samples() {
        let (producer, mut consumer) = rtrb::RingBuffer::<i16>::new(8);
        let sink = StreamSink::new();
        sink.producer.set(Mutex::new(producer)).ok();
        // Fill the 4-pair ring.
        push_sink(&sink, &[1, 2, 3, 4, 5, 6, 7, 8]);
        assert_eq!(sink.accepted_pairs.load(Ordering::Relaxed), 4);
        assert!(sink.drop_tracker.peek().is_none());

        // Overflow: the next chunk is dropped at stream position 4.
        push_sink(&sink, &[9, 10, 11, 12]);
        assert_eq!(sink.dropped.load(Ordering::Relaxed), 2);
        assert_eq!(sink.drop_tracker.peek(), Some((4, 2)));
        assert_eq!(sink.accepted_pairs.load(Ordering::Relaxed), 4);

        // Consume the buffered pre-drop samples; the marker stays at the
        // boundary before the next accepted samples.
        for expected in 1..=8 {
            assert_eq!(consumer.pop(), Ok(expected));
        }
        assert_eq!(sink.drop_tracker.peek(), Some((4, 2)));

        // Samples accepted after the drop continue from accepted position 4.
        push_sink(&sink, &[13, 14]);
        assert_eq!(sink.accepted_pairs.load(Ordering::Relaxed), 5);
        assert_eq!(consumer.pop(), Ok(13));
        assert_eq!(consumer.pop(), Ok(14));
        assert_eq!(sink.drop_tracker.pop(), Some((4, 2)));

        // A later overflow records its own position after the gap.
        push_sink(&sink, &[15, 16, 17, 18, 19, 20, 21, 22]);
        push_sink(&sink, &[23, 24, 25, 26]);
        assert_eq!(sink.drop_tracker.pop(), Some((9, 2)));
    }
}

#[cfg(test)]
mod overload_reset_tests {
    use super::*;

    #[test]
    fn reset_clears_the_cumulative_count_and_future_events_count_again() {
        let status = RadioStatus::new();
        let sink = StreamSink::new();
        sink.overflows.store(3, Ordering::Relaxed);
        sync_sink_status(&status, &sink);
        assert_eq!(status.overrun_count(), 3);

        status.reset_overruns();
        assert_eq!(status.overrun_count(), 0, "UI clears immediately");
        sync_sink_status(&status, &sink);
        assert_eq!(sink.overflows.load(Ordering::Relaxed), 0);
        assert_eq!(status.overrun_count(), 0);

        sink.overflows.fetch_add(1, Ordering::Relaxed);
        sync_sink_status(&status, &sink);
        assert_eq!(status.overrun_count(), 1, "new events count from zero");
    }

    #[test]
    fn reset_clears_dropped_samples_and_future_drops_count_again() {
        let status = RadioStatus::new();
        let sink = StreamSink::new();
        sink.dropped.store(500, Ordering::Relaxed);
        sync_sink_status(&status, &sink);
        assert_eq!(status.dropped_samples(), 500);

        status.reset_dropped();
        assert_eq!(status.dropped_samples(), 0, "UI clears immediately");
        sync_sink_status(&status, &sink);
        assert_eq!(sink.dropped.load(Ordering::Relaxed), 0);
        assert_eq!(status.dropped_samples(), 0);

        sink.dropped.fetch_add(7, Ordering::Relaxed);
        sync_sink_status(&status, &sink);
        assert_eq!(status.dropped_samples(), 7, "new drops count from zero");
    }
}

#[cfg(test)]
mod retune_pacer_tests {
    use super::*;

    #[test]
    fn drag_requests_coalesce_and_are_paced() {
        let t0 = Instant::now();
        let mut pacer =
            RetunePacer::new(Duration::from_millis(100), Duration::from_millis(250), t0);
        // A burst of drag updates before the interval elapses: only the
        // newest frequency is kept and nothing applies until 100 ms.
        pacer.request(145_000_000.0);
        pacer.request(145_010_000.0);
        pacer.request(145_020_000.0);
        assert_eq!(pacer.due(t0), Some(145_020_000.0));
        pacer.applied(t0);
        assert_eq!(pacer.due(t0), None);

        // More drag updates during the pacing interval do not apply early.
        pacer.request(145_030_000.0);
        pacer.request(145_040_000.0);
        assert_eq!(pacer.due(t0 + Duration::from_millis(50)), None);
        assert_eq!(
            pacer.wait_timeout_any(
                t0 + Duration::from_millis(50),
                Duration::from_millis(50),
                false
            ),
            Duration::from_millis(50)
        );
        assert_eq!(
            pacer.due(t0 + Duration::from_millis(100)),
            Some(145_040_000.0)
        );
        // Applied centre is cleared so the worker idles normally afterwards.
        pacer.applied(t0 + Duration::from_millis(100));
        assert_eq!(pacer.due(t0 + Duration::from_secs(1)), None);
        assert_eq!(
            pacer.wait_timeout_any(
                t0 + Duration::from_secs(1),
                Duration::from_millis(50),
                false
            ),
            Duration::from_millis(50)
        );
    }

    #[test]
    fn hardware_updates_coalesce_and_share_the_pacing_deadline() {
        let t0 = Instant::now();
        let mut pacer =
            RetunePacer::new(Duration::from_millis(100), Duration::from_millis(250), t0);
        let mut pending = PendingHardware::default();
        let mut first = RadioConfig::default();
        first.if_gr_db = 30;
        let mut second = RadioConfig::default();
        second.if_gr_db = 45;
        apply_sdrplay_command(&mut pacer, &mut pending, RadioCommand::SetGain(first))
            .expect("queue gain");
        apply_sdrplay_command(&mut pacer, &mut pending, RadioCommand::SetGain(second))
            .expect("queue gain");
        assert_eq!(
            pending.gain.as_ref().map(|cfg| cfg.if_gr_db),
            Some(45),
            "newest gain wins"
        );
        assert!(pending.any());
        // After a previous update at t0 the pacing deadline is t0 + 100 ms;
        // a pending hardware update wakes at that deadline rather than idling
        // for 50 ms.
        pacer.defer(t0);
        assert_eq!(
            pacer.wait_timeout_any(t0, Duration::from_millis(50), pending.any()),
            Duration::from_millis(100)
        );
        // Deferring after an applied update pushes the deadline forward.
        pacer.defer(t0 + Duration::from_millis(100));
        assert_eq!(
            pacer.wait_timeout_any(
                t0 + Duration::from_millis(100),
                Duration::from_millis(50),
                true
            ),
            Duration::from_millis(100)
        );
    }

    #[test]
    fn failed_retune_retries_after_backoff_then_gives_up() {
        let t0 = Instant::now();
        let mut pacer =
            RetunePacer::new(Duration::from_millis(100), Duration::from_millis(250), t0);
        pacer.request(145_800_000.0);
        pacer.applied(t0);
        pacer.request(145_810_000.0);
        let t1 = t0 + Duration::from_millis(100);
        assert_eq!(pacer.due(t1), Some(145_810_000.0));

        // A failure keeps the pending frequency and delays the next try.
        assert!(!pacer.failed(t1, 2));
        assert_eq!(pacer.due(t1 + Duration::from_millis(100)), None);
        assert_eq!(
            pacer.due(t1 + Duration::from_millis(250)),
            Some(145_810_000.0)
        );
        // The next failure hits the limit.
        assert!(pacer.failed(t1 + Duration::from_millis(250), 2));
        // A success clears the failure counter and the pending request.
        pacer.applied(t1 + Duration::from_millis(300));
        pacer.request(145_820_000.0);
        assert_eq!(
            pacer.due(t1 + Duration::from_millis(400)),
            Some(145_820_000.0)
        );
    }

    #[test]
    fn sdrplay_config_forwards_hardware_switches() {
        let cfg = RadioConfig {
            bias_t: true,
            rf_notch: true,
            dab_notch: true,
            agc: true,
            ..RadioConfig::default()
        };
        let sp = cfg.sdrplay();
        assert!(sp.bias_t && sp.rf_notch && sp.dab_notch && sp.agc);
        let defaults = RadioConfig::default().sdrplay();
        assert!(!defaults.bias_t && !defaults.rf_notch && !defaults.dab_notch && !defaults.agc);
    }
}
