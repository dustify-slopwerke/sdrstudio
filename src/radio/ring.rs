//! Lock-free interleaved IQ ring shared between an SDR callback and DSP.

use rtrb::{Consumer, RingBuffer};

/// Minimum capacity in `i16` values (interleaved I/Q).  At 2.048 MS/s this is
/// about 0.5 s of buffering.  Higher sample rates (10 MS/s wideband DVB-T/T2)
/// use [`IqRing::for_rate`] to keep the same time cushion.
pub const DEFAULT_CAPACITY: usize = 2 * 1024 * 1024;

pub struct IqRing {
    pub producer: rtrb::Producer<i16>,
    pub consumer: Consumer<i16>,
}

impl IqRing {
    pub fn new(capacity: usize) -> Self {
        let (producer, consumer) = RingBuffer::new(capacity);
        Self { producer, consumer }
    }

    pub fn default_sized() -> Self {
        Self::new(DEFAULT_CAPACITY)
    }

    /// Ring sized for roughly 0.5 s of IQ at `rate_hz`.  At 10 MS/s this is
    /// 10 M i16 values (~20 MB): enough to absorb decoder/UI scheduling
    /// hiccups so the SDR callback does not drop samples during a DVB-T2
    /// frame burst.
    pub fn for_rate(rate_hz: f64) -> Self {
        let want = (rate_hz.max(1.0) * 0.5 * 2.0).ceil() as usize;
        Self::new(want.max(DEFAULT_CAPACITY).next_multiple_of(2))
    }
}

/// Drain up to `max_pairs` complex samples into `out`.
pub fn read_iq(consumer: &mut Consumer<i16>, out: &mut Vec<(f32, f32)>, max_pairs: usize) -> usize {
    // `read_chunk` wants exactly that many slots; take what is available so a
    // short tail (a file replay ending mid-chunk) is not left unread.
    let want = max_pairs.saturating_mul(2).min(consumer.slots()) & !1;
    if want == 0 {
        return 0;
    }
    let Ok(chunk) = consumer.read_chunk(want) else {
        return 0;
    };
    let (a, b) = chunk.as_slices();
    out.clear();
    out.reserve(a.len() / 2 + b.len() / 2 + 1);
    let mut iter = a.iter().chain(b.iter());
    while let (Some(&i), Some(&q)) = (iter.next(), iter.next()) {
        out.push((i as f32, q as f32));
    }
    let pairs = (a.len() + b.len()) / 2;
    chunk.commit_all();
    pairs
}

/// Drain up to `max_pairs` complex samples, scaling i16 to ±1.0 float.
pub fn read_iq_complex(
    consumer: &mut Consumer<i16>,
    out: &mut Vec<num_complex::Complex32>,
    max_pairs: usize,
) -> usize {
    let want = max_pairs.saturating_mul(2).min(consumer.slots()) & !1;
    if want == 0 {
        return 0;
    }
    let Ok(chunk) = consumer.read_chunk(want) else {
        return 0;
    };
    let (a, b) = chunk.as_slices();
    let pairs = (a.len() + b.len()) / 2;
    out.clear();
    out.reserve(pairs);
    if a.len() % 2 == 0 && b.len() % 2 == 0 {
        unsafe {
            let dst = out.as_mut_ptr() as *mut f32;
            #[cfg(target_arch = "x86_64")]
            let avx2 = std::arch::is_x86_feature_detected!("avx2");
            #[cfg(not(target_arch = "x86_64"))]
            let avx2 = false;
            if avx2 {
                #[cfg(target_arch = "x86_64")]
                {
                    convert_i16_avx2(a, dst);
                    convert_i16_avx2(b, dst.add(a.len()));
                }
            } else {
                convert_i16_scalar(a, dst);
                convert_i16_scalar(b, dst.add(a.len()));
            }
            out.set_len(pairs);
        }
    } else {
        // An odd slice split means a complex pair straddles the two slices.
        let scale = 1.0 / 32768.0;
        let mut iter = a.iter().chain(b.iter());
        while let (Some(&i), Some(&q)) = (iter.next(), iter.next()) {
            out.push(num_complex::Complex32::new(
                i as f32 * scale,
                q as f32 * scale,
            ));
        }
    }
    chunk.commit_all();
    pairs
}

#[inline]
unsafe fn convert_i16_scalar(src: &[i16], dst: *mut f32) {
    let scale = 1.0 / 32768.0;
    unsafe {
        for (i, &v) in src.iter().enumerate() {
            *dst.add(i) = v as f32 * scale;
        }
    }
}

#[cfg(target_arch = "x86_64")]
#[target_feature(enable = "avx2")]
unsafe fn convert_i16_avx2(src: &[i16], dst: *mut f32) {
    use std::arch::x86_64::*;
    let scale = _mm256_set1_ps(1.0 / 32768.0);
    let n = src.len();
    let sp = src.as_ptr();
    let mut i = 0usize;
    unsafe {
        while i + 8 <= n {
            let v = _mm_loadu_si128(sp.add(i) as *const __m128i);
            let w = _mm256_cvtepi16_epi32(v);
            let f = _mm256_mul_ps(_mm256_cvtepi32_ps(w), scale);
            _mm256_storeu_ps(dst.add(i), f);
            i += 8;
        }
        while i < n {
            *dst.add(i) = *sp.add(i) as f32 * (1.0 / 32768.0);
            i += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn read_iq_complex_scales_pairs_across_wraps() {
        let (mut producer, mut consumer) = RingBuffer::<i16>::new(16);
        let mut out = Vec::new();
        // Fill more than one ring capacity so the read chunk wraps/splits.
        let mut written = 0usize;
        let mut expected = Vec::new();
        for cycle in 0..3 {
            for i in 0..16i16 {
                let v = (cycle * 16 + i as i32 - 24) as i16 * 100;
                producer.push(v).expect("ring push");
                expected.push(v as f32 / 32768.0);
            }
            written += 16;
            if written >= 16 {
                let n = read_iq_complex(&mut consumer, &mut out, 8);
                assert_eq!(n, 8);
                for (k, z) in out.iter().enumerate() {
                    let i = (written - 16) + k * 2;
                    assert!((z.re - expected[i]).abs() < 1e-6, "cycle {cycle} re {k}");
                    assert!(
                        (z.im - expected[i + 1]).abs() < 1e-6,
                        "cycle {cycle} im {k}"
                    );
                }
            }
        }
    }
}
