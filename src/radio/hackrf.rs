//! HackRF backend (libhackrf) loaded at runtime.

use std::ffi::{CStr, c_void};
use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::sync::mpsc::Receiver;
use std::time::Duration;

use anyhow::{Result, anyhow, bail};
use libloading::Library;

use super::{RadioCommand, RadioConfig, RadioStatus, StreamSink, push_sink};

#[repr(C)]
struct HackrfDeviceList {
    serial_numbers: *mut *mut i8,
    usb_board_ids: *mut i32,
    usb_device_index: *mut i32,
    devicecount: i32,
    usb_devices: *mut *mut c_void,
    usb_devicecount: i32,
}

#[repr(C)]
struct HackrfTransfer {
    device: *mut c_void,
    buffer: *mut u8,
    buffer_length: i32,
    valid_length: i32,
    rx_ctx: *mut c_void,
    tx_ctx: *mut c_void,
}

type RxCallback = unsafe extern "C" fn(*mut HackrfTransfer) -> i32;

struct HackrfApi {
    init: unsafe extern "C" fn() -> i32,
    exit: unsafe extern "C" fn() -> i32,
    device_list: unsafe extern "C" fn() -> *mut HackrfDeviceList,
    device_list_free: unsafe extern "C" fn(*mut HackrfDeviceList),
    device_list_open: unsafe extern "C" fn(*mut HackrfDeviceList, usize) -> *mut c_void,
    close: unsafe extern "C" fn(*mut c_void) -> i32,
    set_sample_rate: unsafe extern "C" fn(*mut c_void, f64) -> i32,
    set_freq: unsafe extern "C" fn(*mut c_void, u64) -> i32,
    set_amp_enable: unsafe extern "C" fn(*mut c_void, u8) -> i32,
    set_lna_gain: unsafe extern "C" fn(*mut c_void, u32) -> i32,
    set_vga_gain: unsafe extern "C" fn(*mut c_void, u32) -> i32,
    start_rx: unsafe extern "C" fn(*mut c_void, RxCallback, *mut c_void) -> i32,
    stop_rx: unsafe extern "C" fn(*mut c_void) -> i32,
    set_antenna_enable: Option<unsafe extern "C" fn(*mut c_void, u8) -> i32>,
    _lib: Library,
}

unsafe impl Send for HackrfApi {}
unsafe impl Sync for HackrfApi {}

impl HackrfApi {
    fn load() -> Result<Self> {
        let lib = unsafe { Library::new("libhackrf.so.0") }
            .or_else(|_| unsafe { Library::new("libhackrf.so") })
            .or_else(|_| unsafe { Library::new("libhackrf.dll") })
            .map_err(|e| anyhow!("libhackrf not found: {e}"))?;
        unsafe fn sym<T: Copy>(lib: &Library, name: &str) -> Result<T> {
            let s = unsafe { lib.get::<T>(name.as_bytes()) }
                .map_err(|e| anyhow!("missing symbol {name}: {e}"))?;
            Ok(*s)
        }
        Ok(Self {
            init: unsafe { sym(&lib, "hackrf_init")? },
            exit: unsafe { sym(&lib, "hackrf_exit")? },
            device_list: unsafe { sym(&lib, "hackrf_device_list")? },
            device_list_free: unsafe { sym(&lib, "hackrf_device_list_free")? },
            device_list_open: unsafe { sym(&lib, "hackrf_device_list_open")? },
            close: unsafe { sym(&lib, "hackrf_close")? },
            set_sample_rate: unsafe { sym(&lib, "hackrf_set_sample_rate")? },
            set_freq: unsafe { sym(&lib, "hackrf_set_freq")? },
            set_amp_enable: unsafe { sym(&lib, "hackrf_set_amp_enable")? },
            set_lna_gain: unsafe { sym(&lib, "hackrf_set_lna_gain")? },
            set_vga_gain: unsafe { sym(&lib, "hackrf_set_vga_gain")? },
            start_rx: unsafe { sym(&lib, "hackrf_start_rx")? },
            stop_rx: unsafe { sym(&lib, "hackrf_stop_rx")? },
            set_antenna_enable: unsafe {
                lib.get::<unsafe extern "C" fn(*mut c_void, u8) -> i32>(
                    b"hackrf_set_antenna_enable",
                )
            }
            .ok()
            .map(|s| *s),
            _lib: lib,
        })
    }
}

pub fn enumerate() -> Result<Vec<(usize, String, String)>> {
    let api = HackrfApi::load()?;
    if unsafe { (api.init)() } != 0 {
        bail!("hackrf_init failed");
    }
    let mut out = Vec::new();
    let list = unsafe { (api.device_list)() };
    if !list.is_null() {
        let count = unsafe { (*list).devicecount.max(0) as usize };
        for i in 0..count {
            let serial = unsafe {
                let p = *(*list).serial_numbers.add(i);
                if p.is_null() {
                    String::new()
                } else {
                    CStr::from_ptr(p).to_string_lossy().into_owned()
                }
            };
            let name = if serial.is_empty() {
                format!("HackRF One #{i}")
            } else {
                format!("HackRF One ({serial})")
            };
            out.push((i, name, serial));
        }
        unsafe { (api.device_list_free)(list) };
    }
    unsafe {
        let _ = (api.exit)();
    }
    Ok(out)
}

unsafe extern "C" fn rx_callback(transfer: *mut HackrfTransfer) -> i32 {
    if transfer.is_null() {
        return 0;
    }
    let t = unsafe { &*(transfer) };
    if t.rx_ctx.is_null() || t.buffer.is_null() {
        return 0;
    }
    let sink = unsafe { &*(t.rx_ctx as *const StreamSink) };
    let len = t.valid_length.max(0) as usize;
    let bytes = unsafe { std::slice::from_raw_parts(t.buffer, len) };
    sink.samples.fetch_add((len / 2) as u64, Ordering::Relaxed);
    let mut scratch = Vec::with_capacity(len);
    scratch.extend(bytes.iter().map(|&b| ((b as i8 as i16) << 8) as i16));
    push_sink(sink, &scratch);
    0
}

pub fn run(
    index: usize,
    config: &RadioConfig,
    sink: Arc<StreamSink>,
    status: Arc<RadioStatus>,
    rx: Receiver<RadioCommand>,
) -> Result<()> {
    let api = HackrfApi::load()?;
    if unsafe { (api.init)() } != 0 {
        bail!("hackrf_init failed");
    }
    let list = unsafe { (api.device_list)() };
    if list.is_null() {
        unsafe {
            let _ = (api.exit)();
        }
        bail!("hackrf_device_list failed");
    }
    let dev = unsafe { (api.device_list_open)(list, index) };
    unsafe { (api.device_list_free)(list) };
    if dev.is_null() {
        unsafe {
            let _ = (api.exit)();
        }
        bail!("failed to open HackRF #{index}");
    }

    let cleanup = |dev: *mut c_void, api: &HackrfApi| unsafe {
        let _ = (api.close)(dev);
        let _ = (api.exit)();
    };

    unsafe {
        let rc = (api.set_sample_rate)(dev, config.sample_rate);
        if rc != 0 {
            cleanup(dev, &api);
            bail!("hackrf_set_sample_rate failed: {rc}");
        }
        let _ = (api.set_freq)(dev, config.center_hz.round() as u64);
        let _ = (api.set_amp_enable)(dev, u8::from(config.hackrf_amp));
        let _ = (api.set_lna_gain)(dev, config.hackrf_lna_db.min(40));
        let _ = (api.set_vga_gain)(dev, config.hackrf_vga_db.min(62));
        if config.bias_t {
            if let Some(f) = api.set_antenna_enable {
                let _ = f(dev, 1);
            }
        }
    }
    status
        .sample_rate
        .store(config.sample_rate.to_bits(), Ordering::Relaxed);

    let ctx = Arc::into_raw(sink.clone()) as *mut c_void;
    let rc = unsafe { (api.start_rx)(dev, rx_callback, ctx) };
    if rc != 0 {
        drop(unsafe { Arc::from_raw(ctx as *const StreamSink) });
        cleanup(dev, &api);
        bail!("hackrf_start_rx failed: {rc}");
    }
    status.streaming.store(true, Ordering::Relaxed);

    loop {
        match rx.recv_timeout(Duration::from_millis(50)) {
            Ok(RadioCommand::Stop) | Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => break,
            Ok(command) => {
                let result = match command {
                    RadioCommand::SetCenter(hz) => {
                        let rc = unsafe { (api.set_freq)(dev, hz.round() as u64) };
                        if rc == 0 {
                            status.center_hz.store(hz.to_bits(), Ordering::Relaxed);
                            Ok(())
                        } else {
                            Err(anyhow!("hackrf_set_freq failed: {rc}"))
                        }
                    }
                    RadioCommand::SetGain(cfg) => {
                        unsafe {
                            let _ = (api.set_amp_enable)(dev, u8::from(cfg.hackrf_amp));
                            let _ = (api.set_lna_gain)(dev, cfg.hackrf_lna_db.min(40));
                            let _ = (api.set_vga_gain)(dev, cfg.hackrf_vga_db.min(62));
                        }
                        Ok(())
                    }
                    RadioCommand::SetPpm(_) => Err(anyhow!("HackRF has no PPM control")),
                    RadioCommand::SetBiasT(on) => {
                        if let Some(f) = api.set_antenna_enable {
                            unsafe {
                                let _ = f(dev, u8::from(on));
                            }
                        }
                        Ok(())
                    }
                    RadioCommand::SetRfNotch(_) => Ok(()),
                    RadioCommand::SetDabNotch(_) => Ok(()),
                    RadioCommand::SetAgc(_) => Ok(()),
                    RadioCommand::SetSampleRate(_) => {
                        Err(anyhow!("restart required for sample rate"))
                    }
                    RadioCommand::Stop => break,
                };
                if let Err(e) = result {
                    status.set_error(format!("{e:#}"));
                    break;
                }
            }
            Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {
                super::sync_sink_status(&status, &sink);
            }
        }
    }

    status.streaming.store(false, Ordering::Relaxed);
    unsafe {
        let _ = (api.stop_rx)(dev);
    }
    // hackrf_stop_rx is synchronous; callbacks have drained.
    drop(unsafe { Arc::from_raw(ctx as *const StreamSink) });
    cleanup(dev, &api);
    Ok(())
}
