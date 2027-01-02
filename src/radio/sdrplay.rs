//! Direct bindings to the SDRplay API 3.x (`libsdrplay_api`).
//!
//! The library is loaded at runtime so the application still starts on a
//! machine without the SDRplay service installed.  All structures are
//! `repr(C)` and mirror the 3.15 headers; the test at the bottom pins their
//! sizes and offsets so a header change cannot silently corrupt memory.

use std::ffi::{CStr, c_char, c_void};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, AtomicU64, Ordering};

use anyhow::{Context, Result, anyhow, bail};
use libloading::Library;
use parking_lot::Mutex;
use std::sync::OnceLock;

pub const MAX_DEVICES: usize = 16;

// ---------------------------------------------------------------------------
// C API types
// ---------------------------------------------------------------------------

const SDRPLAY_RSP1_ID: u8 = 1;
const SDRPLAY_RSP2_ID: u8 = 2;
const SDRPLAY_RSPDUO_ID: u8 = 3;
const SDRPLAY_RSPDX_ID: u8 = 4;
const SDRPLAY_RSP1B_ID: u8 = 6;
const SDRPLAY_RSPDX_R2_ID: u8 = 7;
const SDRPLAY_RSP1A_ID: u8 = 255;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct DeviceT {
    pub ser_no: [c_char; 64],
    pub hw_ver: u8,
    pub tuner: i32,
    pub rsp_duo_mode: i32,
    pub valid: u8,
    pub rsp_duo_sample_freq: f64,
    pub dev: *mut c_void,
}

#[repr(C)]
struct FsFreqT {
    fs_hz: f64,
    sync_update: u8,
    re_cal: u8,
}

#[repr(C)]
struct SyncUpdateT {
    sample_num: u32,
    period: u32,
}

#[repr(C)]
struct ResetFlagsT {
    reset_gain_update: u8,
    reset_rf_update: u8,
    reset_fs_update: u8,
}

#[repr(C)]
struct Rsp1aParamsT {
    rf_notch_enable: u8,
    rf_dab_notch_enable: u8,
}

#[repr(C)]
struct Rsp2ParamsT {
    ext_ref_output_en: u8,
}

#[repr(C)]
struct RspDuoParamsT {
    ext_ref_output_en: i32,
}

#[repr(C)]
struct RspDxParamsT {
    hdr_enable: u8,
    bias_t_enable: u8,
    antenna_sel: i32,
    rf_notch_enable: u8,
    rf_dab_notch_enable: u8,
}

#[repr(C)]
struct DevParamsT {
    ppm: f64,
    fs_freq: FsFreqT,
    sync_update: SyncUpdateT,
    reset_flags: ResetFlagsT,
    mode: i32,
    samples_per_pkt: u32,
    rsp1a_params: Rsp1aParamsT,
    rsp2_params: Rsp2ParamsT,
    rsp_duo_params: RspDuoParamsT,
    rsp_dx_params: RspDxParamsT,
}

#[repr(C)]
struct GainValuesT {
    curr: f32,
    max: f32,
    min: f32,
}

#[repr(C)]
struct GainT {
    gr_db: i32,
    lna_state: u8,
    sync_update: u8,
    min_gr: i32,
    gain_vals: GainValuesT,
}

#[repr(C)]
struct RfFreqT {
    rf_hz: f64,
    sync_update: u8,
}

#[repr(C)]
struct DcOffsetTunerT {
    dc_cal: u8,
    speed_up: u8,
    track_time: i32,
    refresh_rate_time: i32,
}

#[repr(C)]
struct TunerParamsT {
    bw_type: i32,
    if_type: i32,
    lo_mode: i32,
    gain: GainT,
    rf_freq: RfFreqT,
    dc_offset_tuner: DcOffsetTunerT,
}

#[repr(C)]
struct DcOffsetT {
    dc_enable: u8,
    iq_enable: u8,
}

#[repr(C)]
struct DecimationT {
    enable: u8,
    decimation_factor: u8,
    wide_band_signal: u8,
}

#[repr(C)]
struct AgcT {
    enable: i32,
    set_point_dbfs: i32,
    attack_ms: u16,
    decay_ms: u16,
    decay_delay_ms: u16,
    decay_threshold_db: u16,
    sync_update: i32,
}

#[repr(C)]
struct ControlParamsT {
    dc_offset: DcOffsetT,
    decimation: DecimationT,
    agc: AgcT,
    adsb_mode: i32,
}

#[repr(C)]
struct Rsp1aTunerParamsT {
    bias_t_enable: u8,
}

#[repr(C)]
struct Rsp2TunerParamsT {
    bias_t_enable: u8,
    am_port_sel: i32,
    antenna_sel: i32,
    rf_notch_enable: u8,
}

#[repr(C)]
struct RspDuoResetSlaveFlagsT {
    reset_gain_update: u8,
    reset_rf_update: u8,
}

#[repr(C)]
struct RspDuoTunerParamsT {
    bias_t_enable: u8,
    tuner1_am_port_sel: i32,
    tuner1_am_notch_enable: u8,
    rf_notch_enable: u8,
    rf_dab_notch_enable: u8,
    reset_slave_flags: RspDuoResetSlaveFlagsT,
}

#[repr(C)]
struct RspDxTunerParamsT {
    hdr_bw: i32,
}

#[repr(C)]
struct RxChannelParamsT {
    tuner_params: TunerParamsT,
    ctrl_params: ControlParamsT,
    rsp1a_tuner_params: Rsp1aTunerParamsT,
    rsp2_tuner_params: Rsp2TunerParamsT,
    rsp_duo_tuner_params: RspDuoTunerParamsT,
    rsp_dx_tuner_params: RspDxTunerParamsT,
}

#[repr(C)]
struct DeviceParamsT {
    dev_params: *mut DevParamsT,
    rx_channel_a: *mut RxChannelParamsT,
    rx_channel_b: *mut RxChannelParamsT,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct StreamCbParamsT {
    pub first_sample_num: u32,
    pub gr_changed: i32,
    pub rf_changed: i32,
    pub fs_changed: i32,
    pub num_samples: u32,
}

#[repr(C)]
pub struct ErrorInfoT {
    pub file: [c_char; 256],
    pub function: [c_char; 256],
    pub line: i32,
    pub message: [c_char; 1024],
}

#[repr(C)]
pub union EventParamsT {
    gain: GainCbParamT,
    power_overload: PowerOverloadCbParamT,
    rsp_duo_mode: RspDuoModeCbParamT,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct GainCbParamT {
    gr_db: u32,
    lna_gr_db: u32,
    curr_gain: f64,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct PowerOverloadCbParamT {
    power_overload_change_type: i32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct RspDuoModeCbParamT {
    mode_change_type: i32,
}

pub type StreamCallbackT = unsafe extern "C" fn(
    xi: *mut i16,
    xq: *mut i16,
    params: *mut StreamCbParamsT,
    num_samples: u32,
    reset: u32,
    cb_context: *mut c_void,
);
pub type EventCallbackT = unsafe extern "C" fn(
    event_id: i32,
    tuner: i32,
    params: *mut EventParamsT,
    cb_context: *mut c_void,
);

#[repr(C)]
struct CallbackFnsT {
    stream_a: Option<StreamCallbackT>,
    stream_b: Option<StreamCallbackT>,
    event: Option<EventCallbackT>,
}

// ---------------------------------------------------------------------------
// Function table
// ---------------------------------------------------------------------------

type OpenFn = unsafe extern "C" fn() -> i32;
type CloseFn = unsafe extern "C" fn() -> i32;
type ApiVersionFn = unsafe extern "C" fn(*mut f32) -> i32;
type GetDevicesFn = unsafe extern "C" fn(*mut DeviceT, *mut u32, u32) -> i32;
type SelectDeviceFn = unsafe extern "C" fn(*mut DeviceT) -> i32;
type ReleaseDeviceFn = unsafe extern "C" fn(*mut DeviceT) -> i32;
type GetErrorStringFn = unsafe extern "C" fn(i32) -> *const c_char;
type GetDeviceParamsFn = unsafe extern "C" fn(*mut c_void, *mut *mut DeviceParamsT) -> i32;
type InitFn = unsafe extern "C" fn(*mut c_void, *mut CallbackFnsT, *mut c_void) -> i32;
type UninitFn = unsafe extern "C" fn(*mut c_void) -> i32;
type UpdateFn = unsafe extern "C" fn(*mut c_void, i32, i32, i32) -> i32;
type DisableHeartbeatFn = unsafe extern "C" fn() -> i32;

struct ApiFns {
    open: OpenFn,
    close: CloseFn,
    api_version: ApiVersionFn,
    get_devices: GetDevicesFn,
    select_device: SelectDeviceFn,
    release_device: ReleaseDeviceFn,
    get_error_string: GetErrorStringFn,
    get_device_params: GetDeviceParamsFn,
    init: InitFn,
    uninit: UninitFn,
    update: UpdateFn,
    disable_heartbeat: Option<DisableHeartbeatFn>,
    _lib: Library,
}

// The function pointers are immutable and thread-safe; the Library handle is
// only used to keep the code mapped.
unsafe impl Send for ApiFns {}
unsafe impl Sync for ApiFns {}

impl ApiFns {
    fn load() -> Result<Self> {
        let mut last_err = None;
        for name in ["libsdrplay_api.so.3", "libsdrplay_api.so", "sdrplay_api.dll"] {
            // SAFETY: loading a system library; symbols are checked below.
            match unsafe { Library::new(name) } {
                Ok(lib) => return unsafe { Self::from_library(lib) },
                Err(e) => last_err = Some(anyhow!("{name}: {e}")),
            }
        }
        Err(last_err.unwrap()).context(
            "SDRplay API library not found; install the SDRplay API and start sdrplay_apiService",
        )
    }

    unsafe fn from_library(lib: Library) -> Result<Self> {
        unsafe fn sym<T: Copy>(lib: &Library, name: &str) -> Result<T> {
            let s = unsafe { lib.get::<T>(name.as_bytes()) }
                .map_err(|e| anyhow!("missing symbol {name}: {e}"))?;
            Ok(*s)
        }
        let fns = Self {
            open: unsafe { sym(&lib, "sdrplay_api_Open")? },
            close: unsafe { sym(&lib, "sdrplay_api_Close")? },
            api_version: unsafe { sym(&lib, "sdrplay_api_ApiVersion")? },
            get_devices: unsafe { sym(&lib, "sdrplay_api_GetDevices")? },
            select_device: unsafe { sym(&lib, "sdrplay_api_SelectDevice")? },
            release_device: unsafe { sym(&lib, "sdrplay_api_ReleaseDevice")? },
            get_error_string: unsafe { sym(&lib, "sdrplay_api_GetErrorString")? },
            get_device_params: unsafe { sym(&lib, "sdrplay_api_GetDeviceParams")? },
            init: unsafe { sym(&lib, "sdrplay_api_Init")? },
            uninit: unsafe { sym(&lib, "sdrplay_api_Uninit")? },
            update: unsafe { sym(&lib, "sdrplay_api_Update")? },
            disable_heartbeat: unsafe {
                lib.get::<DisableHeartbeatFn>(b"sdrplay_api_DisableHeartbeat")
            }
            .ok()
            .map(|s| *s),
            _lib: lib,
        };
        Ok(fns)
    }

    fn error(&self, code: i32) -> String {
        unsafe {
            let p = (self.get_error_string)(code);
            if p.is_null() {
                format!("error {code}")
            } else {
                CStr::from_ptr(p).to_string_lossy().into_owned()
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Public wrapper
// ---------------------------------------------------------------------------

#[derive(Clone, Debug)]
pub struct DeviceInfo {
    pub index: usize,
    pub serial: String,
    pub hw_ver: u8,
    pub model: &'static str,
    pub tuner: i32,
    pub available: bool,
}

/// Serialises vendor API calls across concurrently running SDRplay radios.
/// Callbacks only touch atomics/queues and never take this lock, so it is
/// safe to hold across `Init`/`Update`/`Uninit`.
static API_CALL_LOCK: Mutex<()> = Mutex::new(());

struct SharedApi {
    fns: Arc<ApiFns>,
    devices: Vec<DeviceT>,
    leases: usize,
}

// SAFETY: access to the raw device descriptors is serialised by shared_api()
// and vendor calls by API_CALL_LOCK; selected device handles stay with their
// owning radio thread.
unsafe impl Send for SharedApi {}

static SHARED_API: OnceLock<Mutex<Option<SharedApi>>> = OnceLock::new();

fn shared_api() -> &'static Mutex<Option<SharedApi>> {
    SHARED_API.get_or_init(|| Mutex::new(None))
}

/// Keeps the process-wide SDRplay API open while any handle or receiver is
/// alive; the API is closed when the last lease drops.
struct ApiLease {
    fns: Arc<ApiFns>,
}

impl Drop for ApiLease {
    fn drop(&mut self) {
        let mut guard = shared_api().lock();
        if let Some(shared) = guard.as_mut() {
            shared.leases = shared.leases.saturating_sub(1);
            if shared.leases == 0 {
                let _call = API_CALL_LOCK.lock();
                unsafe {
                    let _ = (self.fns.close)();
                }
                *guard = None;
            }
        }
    }
}

fn model_name(hw_ver: u8) -> &'static str {
    match hw_ver {
        SDRPLAY_RSP1_ID => "RSP1",
        SDRPLAY_RSP2_ID => "RSP2",
        SDRPLAY_RSPDUO_ID => "RSPduo",
        SDRPLAY_RSPDX_ID => "RSPdx",
        SDRPLAY_RSP1A_ID => "RSP1A",
        SDRPLAY_RSP1B_ID => "RSP1B",
        SDRPLAY_RSPDX_R2_ID => "RSPdx R2",
        _ => "RSP",
    }
}

pub struct SdrplayApi {
    fns: Arc<ApiFns>,
    devices: Vec<DeviceT>,
    lease: Arc<ApiLease>,
}

impl SdrplayApi {
    /// Load the API once per process and enumerate attached devices.  Each
    /// caller holds a reference-counted lease; the API stays open while any
    /// radio is running.
    pub fn open() -> Result<Self> {
        let mut guard = shared_api().lock();
        if guard.is_none() {
            let fns = Arc::new(ApiFns::load()?);
            let devices = {
                let _call = API_CALL_LOCK.lock();
                unsafe {
                    let rc = (fns.open)();
                    if rc != 0 {
                        bail!(
                            "{}",
                            sdrplay_error_message("sdrplay_api_Open", &fns.error(rc), rc)
                        );
                    }
                    let mut version = 0.0f32;
                    let _ = (fns.api_version)(&mut version);
                    let mut devices = vec![
                        DeviceT {
                            ser_no: [0; 64],
                            hw_ver: 0,
                            tuner: 0,
                            rsp_duo_mode: 0,
                            valid: 0,
                            rsp_duo_sample_freq: 0.0,
                            dev: std::ptr::null_mut(),
                        };
                        MAX_DEVICES
                    ];
                    let mut count = 0u32;
                    let rc =
                        (fns.get_devices)(devices.as_mut_ptr(), &mut count, MAX_DEVICES as u32);
                    if rc != 0 {
                        let _ = (fns.close)();
                        bail!(
                            "{}",
                            sdrplay_error_message("sdrplay_api_GetDevices", &fns.error(rc), rc)
                        );
                    }
                    devices.truncate((count as usize).min(MAX_DEVICES));
                    devices
                }
            };
            *guard = Some(SharedApi {
                fns,
                devices,
                leases: 0,
            });
        }
        let shared = guard.as_mut().expect("shared SDRplay API");
        shared.leases += 1;
        let fns = shared.fns.clone();
        let devices = shared.devices.clone();
        let lease = Arc::new(ApiLease { fns: fns.clone() });
        Ok(Self {
            fns,
            devices,
            lease,
        })
    }

    pub fn devices(&self) -> Vec<DeviceInfo> {
        self.devices
            .iter()
            .enumerate()
            .map(|(i, d)| DeviceInfo {
                index: i,
                serial: unsafe { CStr::from_ptr(d.ser_no.as_ptr()) }
                    .to_string_lossy()
                    .trim()
                    .to_string(),
                hw_ver: d.hw_ver,
                model: model_name(d.hw_ver),
                tuner: d.tuner,
                available: d.valid != 0,
            })
            .collect()
    }

    /// Select one device and take ownership of it.  Dropping the returned
    /// receiver releases the device; the shared API closes after the last
    /// handle/receiver drops.
    pub fn select(&mut self, index: usize) -> Result<SdrplayReceiver> {
        let dev = self
            .devices
            .get_mut(index)
            .ok_or_else(|| anyhow!("device index {index} out of range"))?;
        {
            let _call = API_CALL_LOCK.lock();
            unsafe {
                if let Some(f) = self.fns.disable_heartbeat {
                    // Must be called before SelectDevice; useful under debuggers.
                    let _ = f();
                }
                let rc = (self.fns.select_device)(dev);
                if rc != 0 {
                    bail!(
                        "{}",
                        sdrplay_error_message("sdrplay_api_SelectDevice", &self.fns.error(rc), rc)
                    );
                }
            }
        }
        Ok(SdrplayReceiver {
            fns: self.fns.clone(),
            lease: self.lease.clone(),
            device: *dev,
            streaming: false,
            ctx_addr: None,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bandwidth {
    Bw200 = 200,
    Bw300 = 300,
    Bw600 = 600,
    Bw1536 = 1536,
    Bw5000 = 5000,
    Bw6000 = 6000,
    Bw7000 = 7000,
    Bw8000 = 8000,
}

impl Bandwidth {
    /// Best analogue bandwidth for a requested sample rate.
    pub fn for_rate(rate: f64) -> Self {
        if rate <= 0.25e6 {
            Self::Bw200
        } else if rate <= 0.4e6 {
            Self::Bw300
        } else if rate <= 0.8e6 {
            Self::Bw600
        } else if rate <= 2.1e6 {
            Self::Bw1536
        } else if rate <= 5.5e6 {
            Self::Bw5000
        } else if rate <= 6.5e6 {
            Self::Bw6000
        } else if rate <= 7.5e6 {
            Self::Bw7000
        } else {
            Self::Bw8000
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct SdrplayConfig {
    pub sample_rate: f64,
    pub center_hz: f64,
    /// LNA state, 0 = maximum gain.
    pub lna_state: u8,
    /// IF gain reduction in dB (20..59 normal, 0..59 extended).
    pub if_gr_db: i32,
    pub ppm: f64,
    pub bias_t: bool,
    pub rf_notch: bool,
    pub dab_notch: bool,
    pub agc: bool,
    pub bandwidth: Bandwidth,
    /// SDRplay hardware decimation factor (1, 2, 4, 8, 16, 32).
    pub decimation: u8,
}

impl Default for SdrplayConfig {
    fn default() -> Self {
        Self {
            sample_rate: 2_048_000.0,
            center_hz: 144_390_000.0,
            lna_state: 4,
            if_gr_db: 40,
            ppm: 0.0,
            bias_t: false,
            rf_notch: false,
            dab_notch: false,
            agc: false,
            bandwidth: Bandwidth::Bw1536,
            decimation: 1,
        }
    }
}

/// Callback context shared with the SDRplay worker thread.  Only plain atomics
/// and a mutex-protected ring producer are touched from the callback.
pub struct StreamSink {
    pub producer: OnceLock<Mutex<rtrb::Producer<i16>>>,
    pub rate: AtomicU32,
    pub samples: AtomicU64,
    pub dropped: AtomicU64,
    /// Cumulative IQ pairs successfully committed to the ring, in stream
    /// order.  Drop markers are recorded against this position.
    pub accepted_pairs: AtomicU64,
    /// Ordered dropped-chunk positions for the DSP thread.
    pub drop_tracker: Arc<super::DropTracker>,
    pub overflows: AtomicU32,
    /// True while the tuner reports an uncorrected power overload.
    pub overload_active: AtomicBool,
    /// Hardware-reported current gain in dB, as f32 bits (NaN until known).
    pub gain_db: AtomicU32,
    pub gain_change: AtomicU64,
    pub device_removed: AtomicBool,
    pub reset: AtomicBool,
    /// Tuner id of a pending PowerOverload notification that must be
    /// acknowledged with `Update_Ctrl_OverloadMsgAck`; 0 means none.  The
    /// event callback only queues the ack so every `sdrplay_api_Update` call
    /// happens on the radio worker thread.
    pub(crate) overload_ack_tuner: AtomicI32,
    pub(crate) overload_ack_pending: AtomicU32,
    stream_active: AtomicBool,
}

impl StreamSink {
    pub fn new() -> Arc<Self> {
        Arc::new(Self {
            producer: OnceLock::new(),
            rate: AtomicU32::new(0),
            samples: AtomicU64::new(0),
            dropped: AtomicU64::new(0),
            accepted_pairs: AtomicU64::new(0),
            drop_tracker: super::DropTracker::new(),
            overflows: AtomicU32::new(0),
            overload_active: AtomicBool::new(false),
            gain_db: AtomicU32::new(f32::NAN.to_bits()),
            gain_change: AtomicU64::new(0),
            device_removed: AtomicBool::new(false),
            reset: AtomicBool::new(false),
            overload_ack_tuner: AtomicI32::new(0),
            overload_ack_pending: AtomicU32::new(0),
            stream_active: AtomicBool::new(false),
        })
    }
}

unsafe extern "C" fn stream_callback(
    xi: *mut i16,
    xq: *mut i16,
    _params: *mut StreamCbParamsT,
    num_samples: u32,
    reset: u32,
    ctx: *mut c_void,
) {
    if ctx.is_null() || xi.is_null() || xq.is_null() || num_samples == 0 {
        return;
    }
    let sink = unsafe { &*(ctx as *const StreamSink) };
    if reset != 0 {
        sink.reset.store(true, Ordering::Relaxed);
    }
    let n = num_samples as usize;
    let xi = unsafe { std::slice::from_raw_parts(xi, n) };
    let xq = unsafe { std::slice::from_raw_parts(xq, n) };
    sink.samples.fetch_add(n as u64, Ordering::Relaxed);
    let Some(producer) = sink.producer.get() else {
        return;
    };
    let mut p = producer.lock();
    let Ok(mut chunk) = p.write_chunk_uninit(n * 2) else {
        sink.dropped.fetch_add(n as u64, Ordering::Relaxed);
        sink.drop_tracker
            .record(sink.accepted_pairs.load(Ordering::Relaxed), n as u64);
        return;
    };
    let (a, b) = chunk.as_mut_slices();
    let dst_i = unsafe { std::slice::from_raw_parts_mut(a.as_mut_ptr() as *mut i16, a.len()) };
    let dst_q = unsafe { std::slice::from_raw_parts_mut(b.as_mut_ptr() as *mut i16, b.len()) };
    // Slices are contiguous views of the ring; fill them in order.
    let mut index = 0usize;
    for slot in dst_i.iter_mut().chain(dst_q.iter_mut()) {
        let pair = index / 2;
        *slot = if index % 2 == 0 { xi[pair] } else { xq[pair] };
        index += 1;
    }
    unsafe { chunk.commit_all() };
    sink.accepted_pairs.fetch_add(n as u64, Ordering::Relaxed);
}

unsafe extern "C" fn event_callback(
    event_id: i32,
    tuner: i32,
    params: *mut EventParamsT,
    ctx: *mut c_void,
) {
    if ctx.is_null() {
        return;
    }
    let sink = unsafe { &*(ctx as *const StreamSink) };
    match event_id {
        0 => {
            // GainChange: record what the hardware actually applied.
            if !params.is_null() {
                let gain = unsafe { (*params).gain.curr_gain };
                sink.gain_db
                    .store((gain as f32).to_bits(), Ordering::Relaxed);
            }
            sink.gain_change.fetch_add(1, Ordering::Relaxed);
        }
        1 => {
            // PowerOverloadChange: 0 = detected, 1 = corrected.
            if !params.is_null() {
                let ev = unsafe { (*params).power_overload.power_overload_change_type };
                if ev == 0 {
                    sink.overflows.fetch_add(1, Ordering::Relaxed);
                    sink.overload_active.store(true, Ordering::Relaxed);
                } else {
                    sink.overload_active.store(false, Ordering::Relaxed);
                }
            }
            // The API requires every overload message (detected *and*
            // corrected) to be acknowledged via Update_Ctrl_OverloadMsgAck.
            // Without the ack the API keeps reporting overload and the
            // active flag never clears.  Only queue it here: calling Update
            // from the event callback concurrently with retunes on the radio
            // worker can overrun the API service (ServiceNotResponding).
            // Skip during shutdown: the API can send Corrected while Uninit
            // is running and rejects updates.
            if sink.stream_active.load(Ordering::Acquire) && tuner > 0 {
                sink.overload_ack_tuner.store(tuner, Ordering::Relaxed);
                sink.overload_ack_pending.fetch_add(1, Ordering::Release);
            }
        }
        2 | 4 => {
            // DeviceRemoved / DeviceFailure
            sink.device_removed.store(true, Ordering::Relaxed);
        }
        _ => {}
    }
}

pub struct SdrplayReceiver {
    fns: Arc<ApiFns>,
    lease: Arc<ApiLease>,
    device: DeviceT,
    streaming: bool,
    /// Raw `Arc<StreamSink>` handed to the callback context.
    ctx_addr: Option<usize>,
}

/// Highest LNA state index accepted by this hardware model.
pub fn max_lna_state_for_hw(hw_ver: u8) -> u8 {
    match hw_ver {
        SDRPLAY_RSP1_ID | SDRPLAY_RSP1A_ID | SDRPLAY_RSP1B_ID => 9,
        SDRPLAY_RSP2_ID => 8,
        SDRPLAY_RSPDUO_ID => 9,
        SDRPLAY_RSPDX_ID | SDRPLAY_RSPDX_R2_ID => 27,
        _ => 9,
    }
}

impl SdrplayReceiver {
    pub fn model(&self) -> &'static str {
        model_name(self.device.hw_ver)
    }

    pub fn serial(&self) -> String {
        unsafe { CStr::from_ptr(self.device.ser_no.as_ptr()) }
            .to_string_lossy()
            .trim()
            .to_string()
    }

    pub fn hw_ver(&self) -> u8 {
        self.device.hw_ver
    }

    /// Maximum LNA state for this hardware.
    pub fn max_lna_state(&self) -> u8 {
        max_lna_state_for_hw(self.device.hw_ver)
    }

    /// Configure the device and start streaming into `sink`.
    pub fn start(&mut self, cfg: &SdrplayConfig, sink: Arc<StreamSink>) -> Result<()> {
        if self.streaming {
            bail!("receiver already streaming");
        }
        let _call = API_CALL_LOCK.lock();
        unsafe {
            let mut params: *mut DeviceParamsT = std::ptr::null_mut();
            let rc = (self.fns.get_device_params)(self.device.dev, &mut params);
            if rc != 0 {
                bail!("sdrplay_api_GetDeviceParams failed: {}", self.fns.error(rc));
            }
            if params.is_null()
                || (*params).dev_params.is_null()
                || (*params).rx_channel_a.is_null()
            {
                bail!("SDRplay returned null device parameters");
            }
            let dev = &mut *(*params).dev_params;
            let rx = &mut *(*params).rx_channel_a;
            dev.ppm = cfg.ppm;
            dev.fs_freq.fs_hz = cfg.sample_rate;
            dev.fs_freq.sync_update = 0;
            dev.fs_freq.re_cal = 0;
            dev.mode = 0; // ISOCH
            rx.tuner_params.rf_freq.rf_hz = cfg.center_hz;
            rx.tuner_params.rf_freq.sync_update = 0;
            rx.tuner_params.bw_type = cfg.bandwidth as i32;
            rx.tuner_params.if_type = 0; // zero IF
            rx.tuner_params.lo_mode = 1; // auto
            rx.tuner_params.gain.gr_db = cfg.if_gr_db;
            rx.tuner_params.gain.lna_state = cfg.lna_state;
            rx.tuner_params.gain.min_gr = 20; // normal minimum
            rx.tuner_params.gain.sync_update = 0;
            rx.tuner_params.dc_offset_tuner.dc_cal = 3;
            rx.tuner_params.dc_offset_tuner.speed_up = 0;
            rx.tuner_params.dc_offset_tuner.track_time = 1;
            rx.tuner_params.dc_offset_tuner.refresh_rate_time = 2048;
            rx.ctrl_params.dc_offset.dc_enable = 1;
            rx.ctrl_params.dc_offset.iq_enable = 1;
            rx.ctrl_params.decimation.enable = u8::from(cfg.decimation > 1);
            rx.ctrl_params.decimation.decimation_factor = cfg.decimation.max(1);
            rx.ctrl_params.decimation.wide_band_signal = 0;
            rx.ctrl_params.agc.enable = if cfg.agc { 2 } else { 0 };
            rx.ctrl_params.agc.set_point_dbfs = -60;
            rx.ctrl_params.agc.sync_update = 0;
            rx.ctrl_params.adsb_mode = 0;
            rx.rsp1a_tuner_params.bias_t_enable = u8::from(cfg.bias_t);
            rx.rsp2_tuner_params.bias_t_enable = u8::from(cfg.bias_t);
            rx.rsp_duo_tuner_params.bias_t_enable = u8::from(cfg.bias_t);
            dev.rsp_dx_params.bias_t_enable = u8::from(cfg.bias_t);
            // RSP1B exposes the RSP1A notch controls.
            dev.rsp1a_params.rf_notch_enable = u8::from(cfg.rf_notch);
            dev.rsp1a_params.rf_dab_notch_enable = u8::from(cfg.dab_notch);
            rx.rsp2_tuner_params.rf_notch_enable = u8::from(cfg.rf_notch);
            rx.rsp_duo_tuner_params.rf_notch_enable = u8::from(cfg.rf_notch);
            rx.rsp_duo_tuner_params.rf_dab_notch_enable = u8::from(cfg.dab_notch);
            dev.rsp_dx_params.rf_notch_enable = u8::from(cfg.rf_notch);
            dev.rsp_dx_params.rf_dab_notch_enable = u8::from(cfg.dab_notch);

            let mut cbs = CallbackFnsT {
                stream_a: Some(stream_callback),
                stream_b: None,
                event: Some(event_callback),
            };
            sink.stream_active.store(true, Ordering::Release);
            let ctx = Arc::into_raw(sink.clone()) as *mut c_void;
            let rc = (self.fns.init)(self.device.dev, &mut cbs, ctx);
            if rc != 0 {
                sink.stream_active.store(false, Ordering::Release);
                drop(Arc::from_raw(ctx as *const StreamSink));
                bail!(
                    "{}",
                    sdrplay_error_message("sdrplay_api_Init", &self.fns.error(rc), rc)
                );
            }
            // The callback context holds one reference for the lifetime of the
            // stream; reclaim it in `stop` once callbacks have quiesced.
            self.ctx_addr = Some(ctx as usize);
            self.streaming = true;
            Ok(())
        }
    }

    /// Update tuning without restarting the stream.
    pub fn set_center_hz(&mut self, hz: f64) -> Result<()> {
        self.with_params(|dev, rx| {
            rx.tuner_params.rf_freq.rf_hz = hz;
            // Use the asynchronous update path once initialised.
            let _ = dev;
        })?;
        if self.streaming {
            self.update(1, 0x0002_0000, 0)?; // Tuner_A, Tuner_Frf
        }
        Ok(())
    }

    /// Acknowledge a queued PowerOverload notification.  Called from the
    /// radio worker thread so Update calls never overlap.
    pub fn ack_overload(&mut self, tuner: i32) -> Result<()> {
        if self.streaming {
            self.update(tuner, 0x0400_0000, 0)?; // Ctrl_OverloadMsgAck
        }
        Ok(())
    }

    pub fn set_rf_notch(&mut self, on: bool) -> Result<()> {
        let hw = self.device.hw_ver;
        self.with_params(|dev, rx| match hw {
            SDRPLAY_RSP1_ID | SDRPLAY_RSP1A_ID | SDRPLAY_RSP1B_ID => {
                dev.rsp1a_params.rf_notch_enable = u8::from(on);
            }
            SDRPLAY_RSP2_ID => rx.rsp2_tuner_params.rf_notch_enable = u8::from(on),
            SDRPLAY_RSPDUO_ID => rx.rsp_duo_tuner_params.rf_notch_enable = u8::from(on),
            SDRPLAY_RSPDX_ID | SDRPLAY_RSPDX_R2_ID => {
                dev.rsp_dx_params.rf_notch_enable = u8::from(on);
            }
            _ => dev.rsp1a_params.rf_notch_enable = u8::from(on),
        })?;
        if self.streaming {
            match hw {
                SDRPLAY_RSP1_ID | SDRPLAY_RSP1A_ID | SDRPLAY_RSP1B_ID => {
                    self.update(1, 0x0000_0020, 0)?; // Rsp1a_RfNotchControl
                }
                SDRPLAY_RSP2_ID => self.update(1, 0x0000_0400, 0)?, // Rsp2_RfNotchControl
                SDRPLAY_RSPDUO_ID => self.update(1, 0x4000_0000, 0)?, // RspDuo_RfNotchControl
                SDRPLAY_RSPDX_ID | SDRPLAY_RSPDX_R2_ID => {
                    self.update(1, 0, 0x0000_0008)?; // RspDx_RfNotchControl (ext1)
                }
                _ => {}
            }
        }
        Ok(())
    }

    pub fn set_dab_notch(&mut self, on: bool) -> Result<()> {
        let hw = self.device.hw_ver;
        self.with_params(|dev, rx| match hw {
            SDRPLAY_RSP1_ID | SDRPLAY_RSP1A_ID | SDRPLAY_RSP1B_ID => {
                dev.rsp1a_params.rf_dab_notch_enable = u8::from(on);
            }
            SDRPLAY_RSPDUO_ID => {
                rx.rsp_duo_tuner_params.rf_dab_notch_enable = u8::from(on);
            }
            SDRPLAY_RSPDX_ID | SDRPLAY_RSPDX_R2_ID => {
                dev.rsp_dx_params.rf_dab_notch_enable = u8::from(on);
            }
            _ => {}
        })?;
        if self.streaming {
            match hw {
                SDRPLAY_RSP1_ID | SDRPLAY_RSP1A_ID | SDRPLAY_RSP1B_ID => {
                    self.update(1, 0x0000_0040, 0)?; // Rsp1a_RfDabNotchControl
                }
                SDRPLAY_RSPDUO_ID => self.update(1, 0x8000_0000u32 as i32, 0)?, // RspDuo_RfDabNotchControl
                SDRPLAY_RSPDX_ID | SDRPLAY_RSPDX_R2_ID => {
                    self.update(1, 0, 0x0000_0010)?; // RspDx_RfDabNotchControl (ext1)
                }
                _ => {}
            }
        }
        Ok(())
    }

    pub fn set_gain(&mut self, lna_state: u8, if_gr_db: i32) -> Result<()> {
        self.with_params(|_dev, rx| {
            rx.tuner_params.gain.lna_state = lna_state;
            rx.tuner_params.gain.gr_db = if_gr_db;
        })?;
        if self.streaming {
            self.update(1, 0x0000_8000, 0)?; // Tuner_Gr
        }
        Ok(())
    }

    pub fn set_ppm(&mut self, ppm: f64) -> Result<()> {
        self.with_params(|dev, _rx| {
            dev.ppm = ppm;
        })?;
        if self.streaming {
            self.update(1, 0x0000_0002, 0)?; // Dev_Ppm (master only)
        }
        Ok(())
    }

    pub fn set_bias_t(&mut self, on: bool) -> Result<()> {
        let hw = self.device.hw_ver;
        self.with_params(|dev, rx| {
            rx.rsp1a_tuner_params.bias_t_enable = u8::from(on);
            rx.rsp2_tuner_params.bias_t_enable = u8::from(on);
            rx.rsp_duo_tuner_params.bias_t_enable = u8::from(on);
            dev.rsp_dx_params.bias_t_enable = u8::from(on);
        })?;
        if self.streaming {
            let reason = match hw {
                SDRPLAY_RSP1_ID | SDRPLAY_RSP1A_ID | SDRPLAY_RSP1B_ID => 0x0000_0010,
                SDRPLAY_RSP2_ID => 0x0000_0080,
                SDRPLAY_RSPDUO_ID => 0x0800_0000,
                SDRPLAY_RSPDX_ID | SDRPLAY_RSPDX_R2_ID => 0x0000_0002, // extension 1
                _ => 0x0000_0010,
            };
            if matches!(hw, SDRPLAY_RSPDX_ID | SDRPLAY_RSPDX_R2_ID) {
                self.update(1, 0, reason)?;
            } else {
                self.update(1, reason, 0)?;
            }
        }
        Ok(())
    }

    pub fn set_agc(&mut self, agc: bool) -> Result<()> {
        self.with_params(|_dev, rx| rx.ctrl_params.agc.enable = if agc { 2 } else { 0 })?;
        if self.streaming {
            self.update(1, 0x0100_0000, 0)?; // Ctrl_Agc
        }
        Ok(())
    }

    fn with_params(
        &mut self,
        f: impl FnOnce(&mut DevParamsT, &mut RxChannelParamsT),
    ) -> Result<()> {
        let _call = API_CALL_LOCK.lock();
        unsafe {
            let mut params: *mut DeviceParamsT = std::ptr::null_mut();
            let rc = (self.fns.get_device_params)(self.device.dev, &mut params);
            if rc != 0 || params.is_null() {
                bail!("sdrplay_api_GetDeviceParams failed: {}", self.fns.error(rc));
            }
            if (*params).dev_params.is_null() || (*params).rx_channel_a.is_null() {
                bail!("SDRplay returned null device parameters");
            }
            let dev = &mut *(*params).dev_params;
            let rx = &mut *(*params).rx_channel_a;
            f(dev, rx);
        }
        Ok(())
    }

    fn update(&mut self, tuner: i32, reason: i32, reason_ext1: i32) -> Result<()> {
        // `ServiceNotResponding` (14) is usually a transient hiccup in the
        // API service, not a dead device.  Retrying with backoff lets it
        // recover instead of tearing down the stream (and leaving the
        // service stuck until it is restarted).
        const SERVICE_NOT_RESPONDING: i32 = 14;
        const RETRY_DELAYS_MS: [u64; 3] = [50, 100, 200];
        let mut attempt = 0;
        loop {
            let rc = {
                let _call = API_CALL_LOCK.lock();
                unsafe { (self.fns.update)(self.device.dev, tuner, reason, reason_ext1) }
            };
            if rc == 0 {
                return Ok(());
            }
            if rc == SERVICE_NOT_RESPONDING && attempt < RETRY_DELAYS_MS.len() {
                std::thread::sleep(std::time::Duration::from_millis(RETRY_DELAYS_MS[attempt]));
                attempt += 1;
                continue;
            }
            bail!(
                "{}",
                sdrplay_error_message("sdrplay_api_Update", &self.fns.error(rc), rc)
            );
        }
    }

    pub fn stop(&mut self) {
        if self.streaming {
            if let Some(addr) = self.ctx_addr {
                // Stop acknowledging overload messages before Uninit, which
                // may emit a final Corrected event while shutting down.
                // SAFETY: `addr` is the live `Arc<StreamSink>` from `start`.
                unsafe {
                    (*(addr as *const StreamSink))
                        .stream_active
                        .store(false, Ordering::Release);
                }
            }
            {
                let _call = API_CALL_LOCK.lock();
                unsafe {
                    let _ = (self.fns.uninit)(self.device.dev);
                }
            }
            self.streaming = false;
            if let Some(addr) = self.ctx_addr.take() {
                // SAFETY: `Uninit` has returned, so the API no longer calls
                // back, and this is the pointer created by `Arc::into_raw` in
                // `start`.  Reclaiming it drops the callback's strong ref.
                drop(unsafe { Arc::from_raw(addr as *const StreamSink) });
            }
        }
    }
}

impl Drop for SdrplayReceiver {
    fn drop(&mut self) {
        self.stop();
        {
            let _call = API_CALL_LOCK.lock();
            unsafe {
                let _ = (self.fns.release_device)(&mut self.device);
            }
        }
        // The lease field drops after this body, closing the shared API if
        // this was its last user.
        let _ = &self.lease;
    }
}

/// Format a failed SDRplay API call, adding an actionable hint when the API
/// service is unresponsive (`ServiceNotResponding`, code 14) or when opening
/// the API fails (usually the service is not running).
fn sdrplay_error_message(operation: &str, api_error: &str, rc: i32) -> String {
    let mut message = format!("{operation} failed: {api_error}");
    if rc == 14 {
        message.push_str(
            " (SDRplay service not responding; run `sudo systemctl restart sdrplay` if it persists)",
        );
    } else if operation == "sdrplay_api_Open" {
        message.push_str(
            " (check that the SDRplay API service is running: `systemctl status sdrplay`)",
        );
    }
    message
}

/// Hardware sample-rate choices offered by the SDRplay API.
pub const SAMPLE_RATES: &[f64] = &[
    2_000_000.0,
    2_048_000.0,
    4_000_000.0,
    4_096_000.0,
    5_000_000.0,
    6_000_000.0,
    7_000_000.0,
    8_000_000.0,
    9_000_000.0,
    10_000_000.0,
];

#[cfg(test)]
mod tests {
    use super::*;
    use std::mem::{align_of, offset_of, size_of};

    #[test]
    fn struct_layouts_match_the_c_header() {
        assert_eq!(size_of::<DeviceT>(), 96);
        assert_eq!(offset_of!(DeviceT, ser_no), 0);
        assert_eq!(offset_of!(DeviceT, hw_ver), 64);
        assert_eq!(offset_of!(DeviceT, tuner), 68);
        assert_eq!(offset_of!(DeviceT, rsp_duo_mode), 72);
        assert_eq!(offset_of!(DeviceT, valid), 76);
        assert_eq!(offset_of!(DeviceT, rsp_duo_sample_freq), 80);
        assert_eq!(offset_of!(DeviceT, dev), 88);

        assert_eq!(size_of::<DevParamsT>(), 64);
        assert_eq!(offset_of!(DevParamsT, ppm), 0);
        assert_eq!(offset_of!(DevParamsT, fs_freq), 8);
        assert_eq!(offset_of!(DevParamsT, sync_update), 24);
        assert_eq!(offset_of!(DevParamsT, reset_flags), 32);
        assert_eq!(offset_of!(DevParamsT, mode), 36);
        assert_eq!(offset_of!(DevParamsT, samples_per_pkt), 40);
        assert_eq!(offset_of!(DevParamsT, rsp1a_params), 44);
        assert_eq!(offset_of!(DevParamsT, rsp2_params), 46);
        assert_eq!(offset_of!(DevParamsT, rsp_duo_params), 48);
        assert_eq!(offset_of!(DevParamsT, rsp_dx_params), 52);

        assert_eq!(size_of::<RxChannelParamsT>(), 144);
        assert_eq!(offset_of!(RxChannelParamsT, tuner_params), 0);
        assert_eq!(offset_of!(RxChannelParamsT, ctrl_params), 72);
        assert_eq!(offset_of!(RxChannelParamsT, rsp1a_tuner_params), 104);
        assert_eq!(offset_of!(RxChannelParamsT, rsp2_tuner_params), 108);
        assert_eq!(offset_of!(RxChannelParamsT, rsp_duo_tuner_params), 124);
        assert_eq!(offset_of!(RxChannelParamsT, rsp_dx_tuner_params), 140);

        assert_eq!(size_of::<TunerParamsT>(), 72);
        assert_eq!(offset_of!(TunerParamsT, gain), 12);
        assert_eq!(offset_of!(TunerParamsT, rf_freq), 40);
        assert_eq!(offset_of!(TunerParamsT, dc_offset_tuner), 56);
        assert_eq!(size_of::<GainT>(), 24);
        assert_eq!(offset_of!(GainT, gr_db), 0);
        assert_eq!(offset_of!(GainT, lna_state), 4);
        assert_eq!(offset_of!(GainT, min_gr), 8);
        assert_eq!(offset_of!(GainT, gain_vals), 12);
        assert_eq!(size_of::<ControlParamsT>(), 32);
        assert_eq!(offset_of!(ControlParamsT, agc), 8);
        assert_eq!(offset_of!(ControlParamsT, adsb_mode), 28);
        assert_eq!(size_of::<AgcT>(), 20);
        assert_eq!(size_of::<Rsp2TunerParamsT>(), 16);
        assert_eq!(size_of::<RspDuoTunerParamsT>(), 16);
        assert_eq!(size_of::<RspDxParamsT>(), 12);
        assert_eq!(size_of::<DeviceParamsT>(), 24);
        assert_eq!(size_of::<StreamCbParamsT>(), 20);
        assert_eq!(size_of::<CallbackFnsT>(), 24);
        assert_eq!(align_of::<DeviceT>(), 8);
    }

    #[test]
    fn service_not_responding_error_includes_restart_hint() {
        let message =
            sdrplay_error_message("sdrplay_api_Update", "sdrplay_api_ServiceNotResponding", 14);
        assert!(message.contains("sdrplay_api_Update failed: sdrplay_api_ServiceNotResponding"));
        assert!(message.contains("systemctl restart sdrplay"));
        let other = sdrplay_error_message("sdrplay_api_Update", "sdrplay_api_Fail", 1);
        assert_eq!(other, "sdrplay_api_Update failed: sdrplay_api_Fail");
        let open = sdrplay_error_message("sdrplay_api_Open", "sdrplay_api_Fail", 1);
        assert!(open.contains("systemctl status sdrplay"));
    }
}
