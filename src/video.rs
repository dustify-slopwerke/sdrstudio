//! Live video decoding for DVB-T programme tiles.
//!
//! A small C shim (video_shim.c) bridges libavcodec's parser/decoder and
//! libswscale; it is compiled by build.rs when the system ffmpeg libraries are
//! available.  Each [`VideoDecoder`] consumes one programme's Annex-B
//! elementary stream (H.264 or MPEG-2) and yields decoded RGBA frames in
//! presentation order with their 90 kHz PTS so the worker can pace them
//! against a steady playout clock.

use std::ffi::c_void;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VideoCodec {
    H264,
    Mpeg2,
}

impl VideoCodec {
    fn kind(self) -> i32 {
        match self {
            VideoCodec::H264 => 1,
            VideoCodec::Mpeg2 => 2,
        }
    }
}

/// One decoded RGBA frame.
pub struct DecodedFrame {
    pub rgba: Vec<u8>,
    pub width: u32,
    pub height: u32,
    /// Presentation timestamp in 90 kHz units, when known.
    pub pts: Option<u64>,
}

#[cfg(has_ffmpeg)]
mod imp {
    use super::*;
    const NO_PTS: i64 = i64::MIN; // AV_NOPTS_VALUE

    unsafe extern "C" {
        fn video_decoder_new(kind: i32) -> *mut c_void;
        fn video_decoder_free(dec: *mut c_void);
        fn video_decoder_set_target(dec: *mut c_void, w: i32, h: i32);
        fn video_decoder_feed(dec: *mut c_void, data: *const u8, len: i32, pts: i64) -> i32;
        fn video_decoder_pop(
            dec: *mut c_void,
            rgba: *mut *const u8,
            w: *mut i32,
            h: *mut i32,
            pts: *mut i64,
        ) -> i32;
        fn video_decoder_pop_done(dec: *mut c_void);
        fn video_decoder_reset(dec: *mut c_void);
    }

    pub struct Backend {
        ptr: *mut c_void,
    }

    impl Backend {
        pub fn new(codec: VideoCodec) -> Option<Self> {
            let ptr = unsafe { video_decoder_new(codec.kind()) };
            if ptr.is_null() {
                None
            } else {
                Some(Backend { ptr })
            }
        }

        pub fn set_target(&mut self, width: u32, height: u32) {
            unsafe {
                video_decoder_set_target(self.ptr, width as i32, height as i32);
            }
        }

        pub fn feed(&mut self, data: &[u8], pts: Option<u64>) -> bool {
            if data.is_empty() {
                return false;
            }
            let len = data.len().min(i32::MAX as usize) as i32;
            let pts = pts.map(|p| p as i64).unwrap_or(NO_PTS);
            let got = unsafe { video_decoder_feed(self.ptr, data.as_ptr(), len, pts) };
            got > 0
        }

        pub fn reset(&mut self) {
            unsafe { video_decoder_reset(self.ptr) };
        }

        pub fn pop(&mut self) -> Option<DecodedFrame> {
            let mut ptr: *const u8 = std::ptr::null();
            let mut w = 0i32;
            let mut h = 0i32;
            let mut pts = NO_PTS;
            let has = unsafe { video_decoder_pop(self.ptr, &mut ptr, &mut w, &mut h, &mut pts) };
            if has == 0 || ptr.is_null() || w <= 0 || h <= 0 {
                return None;
            }
            let n = w as usize * h as usize * 4;
            let src = unsafe { std::slice::from_raw_parts(ptr, n) };
            let rgba = src.to_vec();
            unsafe { video_decoder_pop_done(self.ptr) };
            Some(DecodedFrame {
                rgba,
                width: w as u32,
                height: h as u32,
                pts: (pts != NO_PTS).then_some(pts as u64),
            })
        }
    }

    impl Drop for Backend {
        fn drop(&mut self) {
            unsafe { video_decoder_free(self.ptr) };
        }
    }

    pub const AVAILABLE: bool = true;
}

#[cfg(not(has_ffmpeg))]
mod imp {
    use super::*;
    pub struct Backend;
    impl Backend {
        pub fn new(_codec: VideoCodec) -> Option<Self> {
            None
        }
        pub fn set_target(&mut self, _width: u32, _height: u32) {}
        pub fn reset(&mut self) {}
        pub fn feed(&mut self, _data: &[u8], _pts: Option<u64>) -> bool {
            false
        }
        pub fn pop(&mut self) -> Option<DecodedFrame> {
            None
        }
    }
    pub const AVAILABLE: bool = false;
}

/// True when in-process video decoding (libavcodec/swscale) is compiled in.
pub fn available() -> bool {
    imp::AVAILABLE
}

/// One programme's elementary-stream video decoder.
pub struct VideoDecoder {
    backend: imp::Backend,
}

// Each decoder is owned and driven by one worker thread.
unsafe impl Send for VideoDecoder {}

impl VideoDecoder {
    pub fn new(codec: VideoCodec) -> Option<Self> {
        Some(VideoDecoder {
            backend: imp::Backend::new(codec)?,
        })
    }

    /// Request the output frame size (pixels).  The shim downscales smaller
    /// than the decoded size; zero disables scaling.
    pub fn set_target(&mut self, width: u32, height: u32) {
        self.backend.set_target(width, height);
    }

    /// Feed Annex-B elementary stream bytes with the PES PTS in 90 kHz units.
    /// Returns true when at least one frame is ready to pop.
    pub fn feed(&mut self, data: &[u8], pts: Option<u64>) -> bool {
        self.backend.feed(data, pts)
    }

    /// Pop the next decoded frame in presentation order.
    pub fn pop_frame(&mut self) -> Option<DecodedFrame> {
        self.backend.pop()
    }

    /// Flush codec/parser/filter state and discarding pending output frames
    /// for a live resync without reallocating the decoder.
    pub fn reset(&mut self) {
        self.backend.reset();
    }
}
