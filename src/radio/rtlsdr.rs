//! RTL-SDR backend (librtlsdr) loaded at runtime.

use std::ffi::{CStr, c_char, c_void};
use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::sync::mpsc::Receiver;
use std::time::Duration;

use anyhow::{Result, anyhow, bail};
use libloading::Library;

use super::{RadioCommand, RadioConfig, RadioStatus, StreamSink, push_sink};

type ReadAsyncCb = unsafe extern "C" fn(buf: *mut u8, len: u32, ctx: *mut c_void);

struct RtlApi {
    get_device_count: unsafe extern "C" fn() -> u32,
    get_device_name: unsafe extern "C" fn(u32) -> *const c_char,
    get_device_usb_strings: unsafe extern "C" fn(u32, *mut c_char, *mut c_char, *mut c_char) -> i32,
    open: unsafe extern "C" fn(*mut *mut c_void, u32) -> i32,
    close: unsafe extern "C" fn(*mut c_void) -> i32,
    set_sample_rate: unsafe extern "C" fn(*mut c_void, u32) -> i32,
    get_sample_rate: unsafe extern "C" fn(*mut c_void) -> u32,
    set_center_freq: unsafe extern "C" fn(*mut c_void, u32) -> i32,
    set_freq_correction: unsafe extern "C" fn(*mut c_void, i32) -> i32,
    set_tuner_gain_mode: unsafe extern "C" fn(*mut c_void, i32) -> i32,
    set_tuner_gain: unsafe extern "C" fn(*mut c_void, i32) -> i32,
    get_tuner_gains: unsafe extern "C" fn(*mut c_void, *mut i32) -> i32,
    reset_buffer: unsafe extern "C" fn(*mut c_void) -> i32,
    read_async: unsafe extern "C" fn(*mut c_void, ReadAsyncCb, *mut c_void, u32, u32) -> i32,
    cancel_async: unsafe extern "C" fn(*mut c_void) -> i32,
    set_bias_tee: Option<unsafe extern "C" fn(*mut c_void, i32) -> i32>,
    _lib: Library,
}

unsafe impl Send for RtlApi {}
unsafe impl Sync for RtlApi {}

impl RtlApi {
    fn load() -> Result<Self> {
        let lib = unsafe { Library::new("librtlsdr.so.0") }
            .or_else(|_| unsafe { Library::new("librtlsdr.so") })
            .or_else(|_| unsafe { Library::new("librtlsdr.dll") })
            .map_err(|e| anyhow!("librtlsdr not found: {e}"))?;
        unsafe fn sym<T: Copy>(lib: &Library, name: &str) -> Result<T> {
            let s = unsafe { lib.get::<T>(name.as_bytes()) }
                .map_err(|e| anyhow!("missing symbol {name}: {e}"))?;
            Ok(*s)
        }
        Ok(Self {
            get_device_count: unsafe { sym(&lib, "rtlsdr_get_device_count")? },
            get_device_name: unsafe { sym(&lib, "rtlsdr_get_device_name")? },
            get_device_usb_strings: unsafe { sym(&lib, "rtlsdr_get_device_usb_strings")? },
            open: unsafe { sym(&lib, "rtlsdr_open")? },
            close: unsafe { sym(&lib, "rtlsdr_close")? },
            set_sample_rate: unsafe { sym(&lib, "rtlsdr_set_sample_rate")? },
            get_sample_rate: unsafe { sym(&lib, "rtlsdr_get_sample_rate")? },
            set_center_freq: unsafe { sym(&lib, "rtlsdr_set_center_freq")? },
            set_freq_correction: unsafe { sym(&lib, "rtlsdr_set_freq_correction")? },
            set_tuner_gain_mode: unsafe { sym(&lib, "rtlsdr_set_tuner_gain_mode")? },
            set_tuner_gain: unsafe { sym(&lib, "rtlsdr_set_tuner_gain")? },
            get_tuner_gains: unsafe { sym(&lib, "rtlsdr_get_tuner_gains")? },
            reset_buffer: unsafe { sym(&lib, "rtlsdr_reset_buffer")? },
            read_async: unsafe { sym(&lib, "rtlsdr_read_async")? },
            cancel_async: unsafe { sym(&lib, "rtlsdr_cancel_async")? },
            set_bias_tee: unsafe {
                lib.get::<unsafe extern "C" fn(*mut c_void, i32) -> i32>(b"rtlsdr_set_bias_tee")
            }
            .ok()
            .map(|s| *s),
            _lib: lib,
        })
    }
}

pub fn enumerate() -> Result<Vec<(usize, String, String)>> {
    let api = RtlApi::load()?;
    let count = unsafe { (api.get_device_count)() };
    let mut out = Vec::new();
    for i in 0..count {
        let name = unsafe {
            let p = (api.get_device_name)(i);
            if p.is_null() {
                format!("RTL-SDR #{i}")
            } else {
                CStr::from_ptr(p).to_string_lossy().into_owned()
            }
        };
        let mut serial = [0 as c_char; 256];
        let serial_text = unsafe {
            let rc = (api.get_device_usb_strings)(
                i,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                serial.as_mut_ptr(),
            );
            if rc == 0 {
                CStr::from_ptr(serial.as_ptr())
                    .to_string_lossy()
                    .into_owned()
            } else {
                String::new()
            }
        };
        out.push((i as usize, name, serial_text));
    }
    Ok(out)
}

unsafe extern "C" fn read_callback(buf: *mut u8, len: u32, ctx: *mut c_void) {
    if ctx.is_null() || buf.is_null() || len == 0 {
        return;
    }
    let sink = unsafe { &*(ctx as *const StreamSink) };
    let bytes = unsafe { std::slice::from_raw_parts(buf, len as usize) };
    sink.samples.fetch_add((len / 2) as u64, Ordering::Relaxed);
    // Unsigned 8-bit IQ, midpoint 127.5.  Expand to i16 so every backend
    // shares the same ring format.
    let mut scratch = Vec::with_capacity(bytes.len());
    scratch.extend(bytes.iter().map(|&b| ((b as i32 - 128) << 8) as i16));
    push_sink(sink, &scratch);
}

pub fn run(
    index: usize,
    config: &RadioConfig,
    sink: Arc<StreamSink>,
    status: Arc<RadioStatus>,
    rx: Receiver<RadioCommand>,
) -> Result<()> {
    let api = Arc::new(RtlApi::load()?);
    let mut dev: *mut c_void = std::ptr::null_mut();
    let rc = unsafe { (api.open)(&mut dev, index as u32) };
    if rc != 0 || dev.is_null() {
        bail!("rtlsdr_open({index}) failed: {rc}");
    }
    // From here on every exit path must cancel, join and close.
    let rate = config.sample_rate.round() as u32;
    unsafe {
        let _ = (api.set_sample_rate)(dev, rate);
        let _ = (api.set_center_freq)(dev, config.center_hz.round() as u32);
        let _ = (api.set_freq_correction)(dev, config.ppm.round() as i32);
    }
    apply_gain(&api, dev, config);
    if config.bias_t {
        if let Some(f) = api.set_bias_tee {
            unsafe {
                let _ = f(dev, 1);
            }
        }
    }
    let actual_rate = unsafe { (api.get_sample_rate)(dev) } as f64;
    status
        .sample_rate
        .store(actual_rate.to_bits(), Ordering::Relaxed);
    unsafe {
        let _ = (api.reset_buffer)(dev);
    }

    let ctx = Arc::into_raw(sink.clone()) as *mut c_void;
    let dev_addr = dev as usize;
    let ctx_addr = ctx as usize;
    let api_for_thread = api.clone();
    let reader = std::thread::Builder::new()
        .name("rtlsdr-reader".into())
        .spawn(move || {
            let dev = dev_addr as *mut c_void;
            let ctx = ctx_addr as *mut c_void;
            unsafe {
                let _ = (api_for_thread.read_async)(dev, read_callback, ctx, 0, 0);
            }
        })?;
    status.streaming.store(true, Ordering::Relaxed);

    loop {
        match rx.recv_timeout(Duration::from_millis(50)) {
            Ok(RadioCommand::Stop) | Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => break,
            Ok(command) => {
                let result = match command {
                    RadioCommand::SetCenter(hz) => {
                        let rc = unsafe { (api.set_center_freq)(dev, hz.round() as u32) };
                        if rc == 0 {
                            status.center_hz.store(hz.to_bits(), Ordering::Relaxed);
                            Ok(())
                        } else {
                            Err(anyhow!("rtlsdr_set_center_freq failed: {rc}"))
                        }
                    }
                    RadioCommand::SetGain(cfg) => {
                        apply_gain(&api, dev, &cfg);
                        Ok(())
                    }
                    RadioCommand::SetPpm(ppm) => {
                        let rc = unsafe { (api.set_freq_correction)(dev, ppm.round() as i32) };
                        if rc >= 0 {
                            Ok(())
                        } else {
                            Err(anyhow!("rtlsdr_set_freq_correction failed: {rc}"))
                        }
                    }
                    RadioCommand::SetBiasT(on) => {
                        if let Some(f) = api.set_bias_tee {
                            unsafe {
                                let _ = f(dev, i32::from(on));
                            }
                        }
                        Ok(())
                    }
                    RadioCommand::SetRfNotch(_) => Ok(()),
                    RadioCommand::SetDabNotch(_) => Ok(()),
                    RadioCommand::SetAgc(on) => {
                        let rc = unsafe { (api.set_tuner_gain_mode)(dev, i32::from(!on)) };
                        if rc == 0 {
                            Ok(())
                        } else {
                            Err(anyhow!("gain mode failed: {rc}"))
                        }
                    }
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
        let _ = (api.cancel_async)(dev);
    }
    let _ = reader.join();
    // SAFETY: the reader has joined, so no callback can still use the pointer.
    drop(unsafe { Arc::from_raw(ctx as *const StreamSink) });
    unsafe {
        let _ = (api.close)(dev);
    }
    Ok(())
}

fn apply_gain(api: &RtlApi, dev: *mut c_void, config: &RadioConfig) {
    if config.rtl_agc {
        unsafe {
            let _ = (api.set_tuner_gain_mode)(dev, 0);
        }
        return;
    }
    unsafe {
        let _ = (api.set_tuner_gain_mode)(dev, 1);
        let count = (api.get_tuner_gains)(dev, std::ptr::null_mut());
        if count > 0 {
            let mut gains = vec![0i32; count as usize];
            let n = (api.get_tuner_gains)(dev, gains.as_mut_ptr());
            if n > 0 {
                let want = (config.rtl_gain_db * 10.0).round() as i32;
                let best = gains
                    .iter()
                    .copied()
                    .min_by_key(|g| (g - want).abs())
                    .unwrap_or(want);
                let _ = (api.set_tuner_gain)(dev, best);
            }
        }
    }
}
