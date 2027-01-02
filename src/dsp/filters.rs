//! Streaming DSP building blocks: FIR design, decimation, resampling, NCO,
//! biquads and an FM discriminator.  Everything is allocation-free once
//! constructed so the DSP thread can run without touching the allocator.

use num_complex::Complex32;

/// Windowed-sinc low-pass.  `cutoff_hz` is the -6 dB point.
pub fn design_lowpass(fs: f64, cutoff_hz: f64, taps: usize) -> Vec<f32> {
    let taps = taps.max(3) | 1;
    let fc = (cutoff_hz / fs).clamp(0.001, 0.49);
    let m = (taps - 1) as f64;
    let mut h = Vec::with_capacity(taps);
    let mut sum = 0.0f64;
    for n in 0..taps {
        let x = n as f64 - m / 2.0;
        let sinc = if x.abs() < 1e-12 {
            2.0 * fc
        } else {
            (2.0 * std::f64::consts::PI * fc * x).sin() / (std::f64::consts::PI * x)
        };
        // Blackman window: deeper stopband than Hamming at the cost of a
        // slightly wider transition.
        let w = 0.42 - 0.5 * (2.0 * std::f64::consts::PI * n as f64 / m).cos()
            + 0.08 * (4.0 * std::f64::consts::PI * n as f64 / m).cos();
        let v = sinc * w;
        h.push(v as f32);
        sum += v;
    }
    if sum.abs() > 1e-12 {
        let inv = (1.0 / sum) as f32;
        for v in &mut h {
            *v *= inv;
        }
    }
    h
}

/// Decompose a decimation factor into stages no larger than eight, keeping
/// the filter lengths sane.  Composite factors are preferred by the caller.
pub fn stage_factors(mut d: usize) -> Vec<usize> {
    // Larger first factors amortise the per-stage history/phase overhead; a
    // single wide decimation stage measured faster than an all-halfband
    // cascade on a 10 MS/s stream.
    let mut stages = Vec::new();
    for factor in [8usize, 7, 6, 5, 4, 3, 2] {
        while d % factor == 0 && d > 1 {
            stages.push(factor);
            d /= factor;
        }
    }
    if d > 1 {
        stages.push(d);
    }
    if stages.is_empty() {
        stages.push(1);
    }
    stages
}

/// Choose a decimation factor that lands near `target_rate` and factors
/// cleanly into small stages.
pub fn choose_decimation(input_rate: f64, target_rate: f64) -> usize {
    let max_d = (input_rate / target_rate).floor().max(1.0) as usize;
    let mut best = 1usize;
    let mut best_err = f64::INFINITY;
    for d in 1..=max_d {
        let factors = stage_factors(d);
        let worst = factors.iter().copied().max().unwrap_or(1);
        if worst > 8 {
            continue;
        }
        let rate = input_rate / d as f64;
        let err = (rate - target_rate).abs() / target_rate;
        // Prefer a rate at or above target so the audio resampler only has to
        // decimate; the small penalty avoids undersampling.
        let penalty = if rate < target_rate { 0.5 } else { 0.0 };
        let score = err + penalty;
        if score < best_err {
            best_err = score;
            best = d;
        }
    }
    best
}

/// Complex FIR decimator.  Real taps applied to I and Q independently.
pub struct ComplexDecimator {
    /// FIR coefficients in chronological order (oldest sample first).
    coef: Vec<f32>,
    /// Same coefficients duplicated per complex lane for AVX2: [c0,c0,c1,c1,...].
    coef_dup: Vec<f32>,
    /// Circular history duplicated at [0..n] and [n..2n] so the latest `n`
    /// samples are always a contiguous slice.
    history: Vec<Complex32>,
    /// Next ring-buffer write slot in `0..n`.
    pos: usize,
    avx2: bool,
    decim: usize,
    /// Decimation phase carried across `process` calls (must be independent of
    /// `pos`, which advances by the full input length).
    phase: usize,
}

impl ComplexDecimator {
    pub fn new(taps: Vec<f32>, decim: usize) -> Self {
        let n = taps.len();
        // Chronological order: newest sample multiplies taps[0].
        let coef: Vec<f32> = taps.iter().rev().copied().collect();
        let mut coef_dup = Vec::with_capacity(n * 2);
        for &c in &coef {
            coef_dup.push(c);
            coef_dup.push(c);
        }
        #[cfg(target_arch = "x86_64")]
        let avx2 = n >= 8
            && std::arch::is_x86_feature_detected!("avx2")
            && std::arch::is_x86_feature_detected!("fma");
        #[cfg(not(target_arch = "x86_64"))]
        let avx2 = false;
        Self {
            coef,
            coef_dup,
            history: vec![Complex32::new(0.0, 0.0); n * 2],
            pos: 0,
            avx2,
            decim: decim.max(1),
            phase: 0,
        }
    }

    /// Design a stage that decimates `input_rate` by `decim`, passing
    /// `pass_hz` and rejecting at the stage output Nyquist.
    pub fn design(input_rate: f64, decim: usize, pass_hz: f64) -> Self {
        let out_rate = input_rate / decim.max(1) as f64;
        let pass = pass_hz.min(out_rate * 0.45);
        let stop = out_rate * 0.5;
        let transition = (stop - pass).max(out_rate * 0.02);
        // Blackman needs ~5.5/transition-normalised taps for 60 dB.
        let taps_f = 5.5 * input_rate / transition;
        let taps = (taps_f.ceil() as usize).clamp(16, 512) | 1;
        Self::new(design_lowpass(input_rate, (pass + stop) * 0.5, taps), decim)
    }

    pub fn process(&mut self, input: &[Complex32], out: &mut Vec<Complex32>) {
        if self.decim == 1 {
            out.reserve(input.len());
            for &x in input {
                self.push(x);
                out.push(self.convolve());
            }
            return;
        }
        out.reserve(input.len() / self.decim + 1);
        for &x in input {
            self.push(x);
            if self.phase == 0 {
                out.push(self.convolve());
            }
            self.phase += 1;
            if self.phase >= self.decim {
                self.phase = 0;
            }
        }
    }

    #[inline]
    fn push(&mut self, x: Complex32) {
        let n = self.coef.len();
        if n == 0 {
            return;
        }
        let p = self.pos;
        self.history[p] = x;
        self.history[p + n] = x;
        self.pos = if p + 1 == n { 0 } else { p + 1 };
    }

    #[inline]
    fn convolve(&self) -> Complex32 {
        if self.avx2 {
            #[cfg(target_arch = "x86_64")]
            {
                return unsafe { self.convolve_avx2() };
            }
        }
        self.convolve_scalar()
    }

    #[inline]
    fn convolve_scalar(&self) -> Complex32 {
        let n = self.coef.len();
        let mut re = 0.0f32;
        let mut im = 0.0f32;
        let hs = &self.history[self.pos..self.pos + n];
        for k in 0..n {
            let c = self.coef[k];
            re += hs[k].re * c;
            im += hs[k].im * c;
        }
        Complex32::new(re, im)
    }

    #[cfg(target_arch = "x86_64")]
    #[target_feature(enable = "avx2,fma")]
    unsafe fn convolve_avx2(&self) -> Complex32 {
        use std::arch::x86_64::*;
        let n = self.coef.len();
        let hp = self.history.as_ptr() as *const f32;
        let cp = self.coef_dup.as_ptr();
        let mut acc0 = _mm256_setzero_ps();
        let mut acc1 = _mm256_setzero_ps();
        let mut k = 0usize;
        unsafe {
            while k + 8 <= n {
                let h0 = _mm256_loadu_ps(hp.add((self.pos + k) * 2));
                let c0 = _mm256_loadu_ps(cp.add(k * 2));
                let h1 = _mm256_loadu_ps(hp.add((self.pos + k + 4) * 2));
                let c1 = _mm256_loadu_ps(cp.add((k + 4) * 2));
                acc0 = _mm256_fmadd_ps(h0, c0, acc0);
                acc1 = _mm256_fmadd_ps(h1, c1, acc1);
                k += 8;
            }
            let acc = _mm256_add_ps(acc0, acc1);
            let lo = _mm256_castps256_ps128(acc);
            let hi = _mm256_extractf128_ps(acc, 1);
            // s = [re_even_lanes, im_even_lanes, re_odd_lanes, im_odd_lanes]
            let s = _mm_add_ps(lo, hi);
            let sum = _mm_add_ps(s, _mm_shuffle_ps(s, s, 0x4E));
            let mut re = _mm_cvtss_f32(sum);
            let mut im = _mm_cvtss_f32(_mm_shuffle_ps(sum, sum, 1));
            let hs = &self.history[self.pos..self.pos + n];
            for j in k..n {
                let c = self.coef[j];
                re += hs[j].re * c;
                im += hs[j].im * c;
            }
            Complex32::new(re, im)
        }
    }
}

/// Number of taps needed for a decimation stage.
pub fn stage_taps(input_rate: f64, decim: usize, pass_hz: f64) -> usize {
    let out_rate = input_rate / decim.max(1) as f64;
    let pass = pass_hz.min(out_rate * 0.45);
    let stop = out_rate * 0.5;
    let transition = (stop - pass).max(out_rate * 0.02);
    (5.5 * input_rate / transition).ceil() as usize
}

/// Streaming cubic-interpolation resampler.  Adequate for narrowband audio
/// and much cheaper than a polyphase bank.
pub struct CubicResampler {
    input_rate: f64,
    output_rate: f64,
    step: f64,
    phase: f64,
    history: [f32; 4],
    /// Next ring write slot; chronological history starts at `head`.
    head: usize,
    primed: usize,
}

impl CubicResampler {
    pub fn new(input_rate: f64, output_rate: f64) -> Self {
        Self {
            input_rate,
            output_rate,
            step: input_rate / output_rate,
            phase: 0.0,
            history: [0.0; 4],
            head: 0,
            primed: 0,
        }
    }

    pub fn process(&mut self, input: &[f32], out: &mut Vec<f32>) {
        for &x in input {
            self.history[self.head] = x;
            self.head = (self.head + 1) & 3;
            self.primed = (self.primed + 1).min(4);
            if self.primed < 4 {
                continue;
            }
            while self.phase < 1.0 {
                let t = self.phase as f32;
                let h = self.head;
                let p0 = self.history[h];
                let p1 = self.history[(h + 1) & 3];
                let p2 = self.history[(h + 2) & 3];
                let p3 = self.history[(h + 3) & 3];
                // Catmull-Rom.
                let a = -0.5 * p0 + 1.5 * p1 - 1.5 * p2 + 0.5 * p3;
                let b = p0 - 2.5 * p1 + 2.0 * p2 - 0.5 * p3;
                let c = -0.5 * p0 + 0.5 * p2;
                out.push(((a * t + b) * t + c) * t + p1);
                self.phase += self.step;
            }
            // One input sample has been consumed.  When downsampling
            // (step > 1) phase may still be >= 1 here; that is the normal
            // state meaning "no output on this input sample" and the next
            // call subtracts again.  Reducing it modulo 1 here would emit an
            // extra sample at every process() boundary, slightly stretching
            // the stream (and breaking bit-timed modes such as ACARS).
            self.phase -= 1.0;
        }
    }

    pub fn output_rate(&self) -> f64 {
        self.output_rate
    }

    /// Adjust the input-samples-per-output-sample step for adaptive clock
    /// drift correction without resetting filter state.
    pub fn set_step(&mut self, step: f64) {
        self.step = step.clamp(0.5, 2.0);
    }

    pub fn input_rate(&self) -> f64 {
        self.input_rate
    }
}

/// Numerically controlled complex oscillator with a stable incremental
/// rotation and periodic renormalisation.
pub struct Nco {
    step: Complex32,
    current: Complex32,
    count: u32,
}

impl Nco {
    pub fn new(offset_hz: f64, sample_rate: f64) -> Self {
        let w = -2.0 * std::f64::consts::PI * offset_hz / sample_rate;
        let step = Complex32::new(w.cos() as f32, w.sin() as f32);
        Self {
            step,
            current: Complex32::new(1.0, 0.0),
            count: 0,
        }
    }

    pub fn set_offset(&mut self, offset_hz: f64, sample_rate: f64) {
        let w = -2.0 * std::f64::consts::PI * offset_hz / sample_rate;
        self.step = Complex32::new(w.cos() as f32, w.sin() as f32);
    }

    #[inline]
    pub fn mix(&mut self, x: Complex32) -> Complex32 {
        let y = x * self.current;
        self.current *= self.step;
        self.count += 1;
        if self.count >= 4096 {
            self.count = 0;
            let n = self.current.norm();
            if n > 1e-12 {
                self.current /= n;
            }
        }
        y
    }

    /// Mix a whole block, writing directly into `out`.  The phasor state and
    /// 4096-sample renormalisation are identical to repeated `mix` calls, but
    /// the count check is hoisted out of the inner sample loop.
    pub fn mix_slice(&mut self, input: &[Complex32], out: &mut Vec<Complex32>) {
        let n = input.len();
        out.clear();
        out.reserve(n);
        let dst = out.as_mut_ptr();
        let mut current = self.current;
        let step = self.step;
        let mut count = self.count;
        let mut i = 0usize;
        while i < n {
            let take = ((4096 - count) as usize).min(n - i);
            for k in 0..take {
                let x = input[i + k];
                // SAFETY: `n` slots were reserved and every slot is written.
                unsafe { dst.add(i + k).write(x * current) };
                current *= step;
            }
            i += take;
            count += take as u32;
            if count >= 4096 {
                count = 0;
                let norm = current.norm();
                if norm > 1e-12 {
                    current /= norm;
                }
            }
        }
        // SAFETY: every slot up to `n` was written above.
        unsafe { out.set_len(n) };
        self.current = current;
        self.count = count;
    }
}

/// One-pole DC blocker / high-pass.
pub struct DcBlocker {
    coefficient: f32,
    last_in: f32,
    last_out: f32,
}

impl DcBlocker {
    pub fn new(cutoff_hz: f64, sample_rate: f64) -> Self {
        let rc = 1.0 / (2.0 * std::f64::consts::PI * cutoff_hz.max(0.01));
        let dt = 1.0 / sample_rate;
        let coefficient = (rc / (rc + dt)) as f32;
        Self {
            coefficient,
            last_in: 0.0,
            last_out: 0.0,
        }
    }

    #[inline]
    pub fn process(&mut self, x: f32) -> f32 {
        let y = x - self.last_in + self.coefficient * self.last_out;
        self.last_in = x;
        self.last_out = y;
        y
    }
}

/// Direct-form-I biquad (low-pass / high-pass / de-emphasis shelf).
#[derive(Clone, Copy)]
pub struct Biquad {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    x1: f32,
    x2: f32,
    y1: f32,
    y2: f32,
}

impl Biquad {
    pub fn lowpass(fs: f64, cutoff_hz: f64, q: f64) -> Self {
        let w0 = 2.0 * std::f64::consts::PI * cutoff_hz / fs;
        let alpha = w0.sin() / (2.0 * q);
        let cos = w0.cos();
        let a0 = 1.0 + alpha;
        Self {
            b0: ((1.0 - cos) / 2.0 / a0) as f32,
            b1: ((1.0 - cos) / a0) as f32,
            b2: ((1.0 - cos) / 2.0 / a0) as f32,
            a1: (-2.0 * cos / a0) as f32,
            a2: ((1.0 - alpha) / a0) as f32,
            x1: 0.0,
            x2: 0.0,
            y1: 0.0,
            y2: 0.0,
        }
    }

    pub fn highpass(fs: f64, cutoff_hz: f64, q: f64) -> Self {
        let w0 = 2.0 * std::f64::consts::PI * cutoff_hz / fs;
        let alpha = w0.sin() / (2.0 * q);
        let cos = w0.cos();
        let a0 = 1.0 + alpha;
        Self {
            b0: ((1.0 + cos) / 2.0 / a0) as f32,
            b1: (-(1.0 + cos) / a0) as f32,
            b2: ((1.0 + cos) / 2.0 / a0) as f32,
            a1: (-2.0 * cos / a0) as f32,
            a2: ((1.0 - alpha) / a0) as f32,
            x1: 0.0,
            x2: 0.0,
            y1: 0.0,
            y2: 0.0,
        }
    }

    #[inline]
    pub fn process(&mut self, x: f32) -> f32 {
        let y = self.b0 * x + self.b1 * self.x1 + self.b2 * self.x2
            - self.a1 * self.y1
            - self.a2 * self.y2;
        self.x2 = self.x1;
        self.x1 = x;
        self.y2 = self.y1;
        self.y1 = y;
        y
    }

    pub fn reset(&mut self) {
        self.x1 = 0.0;
        self.x2 = 0.0;
        self.y1 = 0.0;
        self.y2 = 0.0;
    }
}

/// Inline `atan2(y, x)` with ~1e-5 rad accuracy (degree-9 minimax polynomial
/// on the folded octant).  The FM discriminator runs this per sample; avoiding
/// the libm call is a significant saving and 1e-5 rad is far below the audio
/// noise floor.
#[inline]
fn fast_atan2(y: f32, x: f32) -> f32 {
    let ax = x.abs();
    let ay = y.abs();
    let (mn, mx) = if ax < ay { (ax, ay) } else { (ay, ax) };
    let r = if mx > 0.0 {
        let z = mn / mx;
        let s = z * z;
        let p = 0.999_866_0
            + s * (-0.330_299_5 + s * (0.180_141_0 + s * (-0.085_133_0 + s * 0.020_835_1)));
        z * p
    } else {
        0.0
    };
    let mut a = if ay > ax {
        std::f32::consts::FRAC_PI_2 - r
    } else {
        r
    };
    if x < 0.0 {
        a = std::f32::consts::PI - a;
    }
    if y < 0.0 { -a } else { a }
}

/// Quadrature FM discriminator with DC blocking.
pub struct FmDemod {
    last: Complex32,
    last_norm: f32,
    last_norm_sq: f32,
    dc: DcBlocker,
    gain: f32,
    /// Smoothed input magnitude; used to gate near-zero (faded) samples that
    /// would otherwise inject a random ±π phase spike.
    envelope: f32,
    last_sample: f32,
    /// Samples skipped after construction while the upstream channel filter
    /// fills from zero history.
    warmup: u32,
}

const FM_WARMUP_SAMPLES: u32 = 64;

impl FmDemod {
    pub fn new(sample_rate: f64) -> Self {
        Self {
            last: Complex32::new(0.0, 0.0),
            last_norm: 0.0,
            last_norm_sq: 0.0,
            dc: DcBlocker::new(8.0, sample_rate),
            gain: 1.0,
            envelope: 0.0,
            last_sample: 0.0,
            warmup: FM_WARMUP_SAMPLES,
        }
    }

    /// Raw discriminator output; amplitude is normalised so ±1 corresponds to
    /// ±π radians per sample (i.e. the full sampled bandwidth).
    pub fn process(&mut self, iq: &[Complex32], out: &mut Vec<f32>) {
        out.reserve(iq.len());
        let dst = out.as_mut_ptr();
        let mut out_len = 0usize;
        for &z in iq {
            let z_sq = z.norm_sqr();
            let mag = z_sq.sqrt();
            if self.warmup > 0 {
                self.warmup -= 1;
                let alpha = if mag > self.envelope { 0.1 } else { 0.01 };
                self.envelope += alpha * (mag - self.envelope);
                self.last = z;
                self.last_norm = mag;
                self.last_norm_sq = z_sq;
                // Emit a placeholder so the output timeline matches the
                // input sample-for-sample during filter warm-up.
                unsafe { dst.add(out_len).write(0.0) };
                out_len += 1;
                continue;
            }
            // Fast attack, slow decay: a fade is detected quickly while the
            // reference level does not collapse during it.
            let alpha = if mag > self.envelope { 0.05 } else { 0.001 };
            self.envelope += alpha * (mag - self.envelope);
            let gate = self.envelope * 0.15;
            let last_mag = self.last_norm;
            let last_sq = self.last_norm_sq;
            if z_sq > 0.0 && last_sq > 0.0 && mag >= gate && last_mag >= gate {
                let product = z * self.last.conj();
                let angle = fast_atan2(product.im, product.re);
                let sample = angle * (1.0 / std::f32::consts::PI);
                let y = self.dc.process(sample) * self.gain;
                self.last_sample = y;
                unsafe { dst.add(out_len).write(y) };
                out_len += 1;
            } else if z_sq == 0.0 {
                // A perfectly silent sample must still advance the audio
                // timeline; emit zero (through the DC blocker so any held
                // value decays smoothly) instead of shortening the stream.
                let y = self.dc.process(0.0) * self.gain;
                self.last_sample = y;
                unsafe { dst.add(out_len).write(y) };
                out_len += 1;
            } else {
                // Hold through an amplitude null (or the first sample after
                // silence) instead of emitting a random phase spike.
                unsafe { dst.add(out_len).write(self.last_sample) };
                out_len += 1;
            }
            self.last = z;
            self.last_norm = mag;
            self.last_norm_sq = z_sq;
        }
        // SAFETY: one output was written per input sample.
        unsafe { out.set_len(out_len) };
    }

    pub fn reset(&mut self) {
        self.last = Complex32::new(0.0, 0.0);
        self.last_norm = 0.0;
        self.last_norm_sq = 0.0;
        self.dc = DcBlocker::new(8.0, 48_000.0);
        self.envelope = 0.0;
        self.last_sample = 0.0;
        self.warmup = FM_WARMUP_SAMPLES;
    }
}

/// Amplitude (envelope) detector for AM modes such as ACARS.  The carrier
/// baseline is removed so the existing audio low-pass, de-emphasis and
/// resampling chain applies unchanged; the decoder's slicer is amplitude
/// agnostic.
pub struct AmDemod {
    dc: DcBlocker,
    gain: f32,
}

impl AmDemod {
    pub fn new(sample_rate: f64) -> Self {
        Self {
            dc: DcBlocker::new(20.0, sample_rate),
            gain: 1.0,
        }
    }

    pub fn process(&mut self, iq: &[Complex32], out: &mut Vec<f32>) {
        out.reserve(iq.len());
        let dst = out.as_mut_ptr();
        for (i, &z) in iq.iter().enumerate() {
            // SAFETY: one output was reserved per input sample.
            unsafe { dst.add(i).write(self.dc.process(z.norm()) * self.gain) };
        }
        // SAFETY: every slot up to `iq.len()` was written above.
        unsafe { out.set_len(iq.len()) };
    }
}

/// Feed-forward audio AGC for amplitude-demodulated analogue voice (AM, SSB,
/// DSB).  Unlike the FM discriminator, whose output depends on phase/frequency
/// deviation and is independent of received level, the envelope and product
/// detectors scale with the RF amplitude: a clean but weak carrier can be
/// almost inaudible even at full volume.  This normalises the post-filter
/// audio's peak envelope towards a fixed listening level.
///
/// The caller passes whether a carrier is present (`signal`).  While it is,
/// the gain adapts with a fast attack and slow release; when it disappears the
/// gain fades back to unity so background noise is not pumped up.  A peak
/// guard prevents a gain released during silence from overshooting on the
/// first loud sample.
pub struct AudioAgc {
    target_peak: f32,
    peak_limit: f32,
    /// Smoothed peak envelope of the input.
    envelope: f32,
    /// Currently applied gain.
    gain: f32,
    env_attack: f32,
    env_release: f32,
    gain_attack: f32,
    gain_release: f32,
    bypass_coeff: f32,
    min_gain: f32,
    max_gain: f32,
}

impl AudioAgc {
    pub fn new(sample_rate: f64) -> Self {
        let sr = sample_rate.max(1.0) as f32;
        let coeff = |tau_s: f32| (-1.0 / (tau_s * sr)).exp();
        Self {
            target_peak: 0.2,
            peak_limit: 0.9,
            envelope: 0.0,
            gain: 1.0,
            env_attack: coeff(0.005),
            env_release: coeff(0.600),
            gain_attack: coeff(0.005),
            gain_release: coeff(0.350),
            // Fade rather than cut when the carrier gate closes; the short
            // exponential ramps the gain to unity without a click once the
            // hold expires.
            bypass_coeff: coeff(0.012),
            min_gain: 0.05,
            max_gain: 2_000.0,
        }
    }

    pub fn target_peak(&self) -> f32 {
        self.target_peak
    }

    pub fn set_target_peak(&mut self, target: f32) {
        self.target_peak = target.clamp(0.02, 0.8);
    }

    pub fn gain(&self) -> f32 {
        self.gain
    }

    pub fn process(&mut self, samples: &mut [f32], signal: bool) {
        if !signal {
            // No carrier: let the gain fall smoothly back to unity so the
            // noise floor keeps its natural level.
            for sample in samples.iter_mut() {
                self.gain = self.bypass_coeff * self.gain + (1.0 - self.bypass_coeff);
                *sample *= self.gain;
            }
            self.envelope = 0.0;
            return;
        }
        for sample in samples.iter_mut() {
            let x = *sample;
            let magnitude = x.abs();
            let coeff = if magnitude > self.envelope {
                self.env_attack
            } else {
                self.env_release
            };
            self.envelope = coeff * self.envelope + (1.0 - coeff) * magnitude;
            let desired = if self.envelope > 1e-6 {
                (self.target_peak / self.envelope).clamp(self.min_gain, self.max_gain)
            } else {
                self.gain
            };
            let gain_coeff = if desired < self.gain {
                self.gain_attack
            } else {
                self.gain_release
            };
            self.gain = gain_coeff * self.gain + (1.0 - gain_coeff) * desired;
            let peak_gain = if magnitude > 1e-9 {
                self.peak_limit / magnitude
            } else {
                f32::INFINITY
            };
            *sample = x * self.gain.min(peak_gain);
        }
    }
}

/// Sideband selection for the SSB/DSB product detector.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SsbSide {
    /// Upper sideband: keep baseband frequencies above the carrier.
    Usb,
    /// Lower sideband: keep baseband frequencies below the carrier.
    Lsb,
    /// Double sideband: recover the in-phase modulation, removing carrier DC.
    Dsb,
}

/// Product detector for USB/LSB/DSB from the channel's complex baseband.
///
/// For a complex baseband x = I + jQ, the upper sideband is recovered as
/// `(I - H{Q}) / 2` and the lower sideband as `(I + H{Q}) / 2`, where H is a
/// windowed Hilbert transformer (the classic phasing method).  The opposite
/// sideband cancels, and I is delayed to match the Hilbert filter's group
/// delay.  DSB simply uses I with a DC blocker to remove any residual carrier.
pub struct SsbDemod {
    side: SsbSide,
    /// Reversed Hilbert taps for contiguous oldest-to-newest history.
    coef: Vec<f32>,
    hist: Vec<f32>,
    i_delay: Vec<f32>,
    i_pos: usize,
    dc: DcBlocker,
    gain: f32,
    avx2: bool,
}

impl SsbDemod {
    pub fn new(side: SsbSide, sample_rate: f64) -> Self {
        const TAPS: usize = 129;
        let n = TAPS | 1;
        let half = (n - 1) / 2;
        let m = (n - 1) as f64;
        let mut taps = vec![0.0f32; n];
        for (j, tap) in taps.iter_mut().enumerate() {
            let k = j as i64 - half as i64;
            if k == 0 || k % 2 == 0 {
                continue;
            }
            // Hamming window over the full length.
            let w = 0.54 - 0.46 * (2.0 * std::f64::consts::PI * j as f64 / m).cos();
            *tap = (2.0 / (std::f64::consts::PI * k as f64) * w) as f32;
        }
        let mut coef = vec![0.0f32; n];
        for (k, slot) in coef.iter_mut().enumerate() {
            *slot = taps[n - 1 - k];
        }
        #[cfg(target_arch = "x86_64")]
        let avx2 = std::arch::is_x86_feature_detected!("avx2")
            && std::arch::is_x86_feature_detected!("fma");
        #[cfg(not(target_arch = "x86_64"))]
        let avx2 = false;
        Self {
            side,
            coef,
            hist: vec![0.0; n - 1],
            i_delay: vec![0.0; half + 1],
            i_pos: 0,
            dc: DcBlocker::new(20.0, sample_rate),
            gain: 2.0,
            avx2,
        }
    }

    #[inline]
    fn delay_i(&mut self, x: f32) -> f32 {
        let out = self.i_delay[self.i_pos];
        self.i_delay[self.i_pos] = x;
        self.i_pos += 1;
        if self.i_pos == self.i_delay.len() {
            self.i_pos = 0;
        }
        out
    }

    pub fn process(&mut self, iq: &[Complex32], out: &mut Vec<f32>) {
        out.reserve(iq.len());
        let dst = out.as_mut_ptr();
        let n = self.coef.len();
        let keep = n - 1;
        let base = self.hist.len();
        self.hist.reserve(iq.len());
        for z in iq {
            self.hist.push(z.im);
        }
        let side = self.side;
        let gain = self.gain;
        let avx2 = self.avx2;
        for (i, &z) in iq.iter().enumerate() {
            let end = base + i + 1;
            let start = end - n;
            let hq = if avx2 {
                #[cfg(target_arch = "x86_64")]
                {
                    unsafe { ssb_dot_avx2(&self.hist[start..end], &self.coef) }
                }
                #[cfg(not(target_arch = "x86_64"))]
                {
                    ssb_dot_scalar(&self.hist[start..end], &self.coef)
                }
            } else {
                ssb_dot_scalar(&self.hist[start..end], &self.coef)
            };
            let y = match side {
                SsbSide::Dsb => z.re * gain,
                SsbSide::Usb | SsbSide::Lsb => {
                    let iv = self.delay_i(z.re);
                    let mixed = if side == SsbSide::Usb {
                        iv - hq
                    } else {
                        iv + hq
                    };
                    mixed * (0.5 * gain)
                }
            };
            // SAFETY: one output was reserved per input sample.
            unsafe { dst.add(i).write(self.dc.process(y)) };
        }
        // SAFETY: every slot up to `iq.len()` was written above.
        unsafe { out.set_len(iq.len()) };
        // Keep only the overlap needed by the next block.
        let drain = self.hist.len().saturating_sub(keep);
        if drain > 0 {
            self.hist.drain(..drain);
        }
    }
}

#[inline]
fn ssb_dot_scalar(hist: &[f32], coef: &[f32]) -> f32 {
    let mut acc = 0.0f32;
    for (&h, &c) in hist.iter().zip(coef) {
        acc += h * c;
    }
    acc
}

#[cfg(target_arch = "x86_64")]
#[target_feature(enable = "avx2,fma")]
unsafe fn ssb_dot_avx2(hist: &[f32], coef: &[f32]) -> f32 {
    use std::arch::x86_64::*;
    let n = hist.len();
    let hp = hist.as_ptr();
    let cp = coef.as_ptr();
    let mut a0 = _mm256_setzero_ps();
    let mut a1 = _mm256_setzero_ps();
    let mut i = 0usize;
    unsafe {
        while i + 16 <= n {
            let h0 = _mm256_loadu_ps(hp.add(i));
            let c0 = _mm256_loadu_ps(cp.add(i));
            let h1 = _mm256_loadu_ps(hp.add(i + 8));
            let c1 = _mm256_loadu_ps(cp.add(i + 8));
            a0 = _mm256_fmadd_ps(h0, c0, a0);
            a1 = _mm256_fmadd_ps(h1, c1, a1);
            i += 16;
        }
        while i + 8 <= n {
            let h0 = _mm256_loadu_ps(hp.add(i));
            let c0 = _mm256_loadu_ps(cp.add(i));
            a0 = _mm256_fmadd_ps(h0, c0, a0);
            i += 8;
        }
        let acc = _mm256_add_ps(a0, a1);
        let lo = _mm256_castps256_ps128(acc);
        let hi = _mm256_extractf128_ps(acc, 1);
        let s = _mm_add_ps(lo, hi);
        let s = _mm_add_ps(s, _mm_movehl_ps(s, s));
        let mut v = [0f32; 2];
        _mm_storel_epi64(v.as_mut_ptr() as *mut __m128i, _mm_castps_si128(s));
        let mut sum = v[0] + v[1];
        while i < n {
            sum += *hp.add(i) * *cp.add(i);
            i += 1;
        }
        sum
    }
}

/// Simple de-emphasis filter, 300 µs by default (flat audio is preferable for
/// data, so the decoder path can bypass this).
pub struct Deemphasis {
    alpha: f32,
    state: f32,
}

impl Deemphasis {
    pub fn new(tau_s: f64, sample_rate: f64) -> Self {
        let alpha = (1.0 / (tau_s * sample_rate + 1.0)) as f32;
        Self { alpha, state: 0.0 }
    }

    #[inline]
    pub fn process(&mut self, x: f32) -> f32 {
        self.state += self.alpha * (x - self.state);
        self.state
    }
}

/// Least-squares frequency estimate from a complex tone, used for the tuning
/// error readout.  Returns cycles per sample.
pub fn tone_frequency(iq: &[Complex32]) -> f32 {
    let mut acc = Complex32::new(0.0, 0.0);
    for w in iq.windows(2) {
        acc += w[1] * w[0].conj();
    }
    acc.arg() / (2.0 * std::f32::consts::PI)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cubic_resampler_is_chunk_invariant() {
        // 62.5 kHz channel audio downsampled to 48 kHz: step > 1, so phase
        // can legitimately exceed 1 between input samples.  Feeding the
        // same input in small chunks must produce exactly the one-shot
        // output (no extra samples at chunk boundaries).
        let input: Vec<f32> = (0..20_000)
            .map(|i| {
                (2.0 * std::f32::consts::PI * 1_200.0 * i as f32 / 62_500.0).sin()
                    + 0.5 * (2.0 * std::f32::consts::PI * 2_400.0 * i as f32 / 62_500.0).cos()
            })
            .collect();
        let mut whole = Vec::new();
        CubicResampler::new(62_500.0, 48_000.0).process(&input, &mut whole);
        let expected = (input.len() as f64 * 48_000.0 / 62_500.0).round() as usize;
        assert!(
            whole.len().abs_diff(expected) <= 2,
            "one-shot length {} vs expected {expected}",
            whole.len()
        );
        let mut chunks = Vec::new();
        let mut resampler = CubicResampler::new(62_500.0, 48_000.0);
        for chunk in input.chunks(317) {
            resampler.process(chunk, &mut chunks);
        }
        assert_eq!(chunks.len(), whole.len());
        for (i, (a, b)) in chunks.iter().zip(&whole).enumerate() {
            assert!((a - b).abs() < 1e-6, "sample {i}: {a} vs {b}");
        }
    }

    #[test]
    fn lowpass_has_unity_dc_gain() {
        let h = design_lowpass(48_000.0, 4_000.0, 101);
        let sum: f32 = h.iter().sum();
        assert!((sum - 1.0).abs() < 1e-4, "sum {sum}");
    }

    #[test]
    fn decimator_passes_a_low_tone() {
        let fs = 256_000.0;
        let decim = 4;
        let mut d = ComplexDecimator::design(fs, decim, 6_000.0);
        let mut input = Vec::new();
        let mut out = Vec::new();
        let mut nco = Nco::new(1_500.0, fs);
        for n in 0..4096 {
            let phase = 2.0 * std::f32::consts::PI * 1_500.0 * n as f32 / fs as f32;
            input.push(nco.mix(Complex32::new(phase.cos(), phase.sin())));
        }
        d.process(&input, &mut out);
        let tail = &out[out.len() / 2..];
        let power: f32 = tail.iter().map(|z| z.norm_sqr()).sum::<f32>() / tail.len() as f32;
        assert!(power > 0.1, "power {power}");
    }

    #[test]
    fn decimator_chunked_matches_single_call() {
        // Chunk boundaries must not disturb the ring buffer or decimation
        // phase; the radio delivers IQ in arbitrary block sizes.
        let fs = 256_000.0;
        let decim = 5;
        let input: Vec<Complex32> = (0..4096)
            .map(|n| {
                let phase = 2.0 * std::f32::consts::PI * 1_500.0 * n as f32 / fs as f32;
                Complex32::new(phase.cos(), phase.sin())
            })
            .collect();
        let mut whole = Vec::new();
        ComplexDecimator::design(fs, decim, 6_000.0).process(&input, &mut whole);
        let mut chunked = Vec::new();
        let mut d = ComplexDecimator::design(fs, decim, 6_000.0);
        for chunk in input.chunks(37) {
            d.process(chunk, &mut chunked);
        }
        assert_eq!(whole.len(), chunked.len());
        for (index, (a, b)) in whole.iter().zip(&chunked).enumerate() {
            let diff = (*a - *b).norm();
            assert!(diff < 1e-4, "chunk boundary mismatch at {index}: {diff}");
        }
    }

    #[test]
    fn resampler_produces_expected_rate() {
        let mut r = CubicResampler::new(51_200.0, 48_000.0);
        let input: Vec<f32> = (0..51_200).map(|n| (n as f32 * 0.01).sin()).collect();
        let mut out = Vec::new();
        r.process(&input, &mut out);
        assert!((out.len() as i64 - 48_000).abs() < 100, "len {}", out.len());
    }

    #[test]
    fn decimation_choice_lands_near_target() {
        assert_eq!(choose_decimation(2_048_000.0, 50_000.0), 40);
        assert_eq!(choose_decimation(2_400_000.0, 50_000.0), 48);
        assert_eq!(choose_decimation(10_000_000.0, 50_000.0), 200);
    }

    fn tone_power(samples: &[f32], fs: f64, hz: f64) -> f32 {
        let w = 2.0 * std::f64::consts::PI * hz / fs;
        let (mut re, mut im) = (0.0f64, 0.0f64);
        for (n, &s) in samples.iter().enumerate() {
            let p = w * n as f64;
            re += s as f64 * p.cos();
            im += s as f64 * p.sin();
        }
        ((re * re + im * im) / samples.len().max(1) as f64) as f32
    }

    #[test]
    fn ssb_demod_rejects_opposite_sideband() {
        let fs = 64_000.0;
        let n = 32_768;
        // Desired tone at +1 kHz (USB), interferer at -1.2 kHz (LSB).
        let mut iq = Vec::with_capacity(n);
        for i in 0..n {
            let t = i as f64 / fs;
            let p = 2.0 * std::f64::consts::PI * 1_000.0 * t;
            let q = 2.0 * std::f64::consts::PI * -1_200.0 * t;
            iq.push(Complex32::new(
                (p.cos() + q.cos()) as f32,
                (p.sin() + q.sin()) as f32,
            ));
        }
        let mut usb = SsbDemod::new(SsbSide::Usb, fs);
        let mut out = Vec::new();
        usb.process(&iq, &mut out);
        let tail = &out[4096..];
        let tone = tone_power(tail, fs, 1_000.0);
        let image = tone_power(tail, fs, 1_200.0);
        assert!(tone > 0.1, "desired tone {tone}");
        assert!(image < tone * 0.01, "opposite sideband {image} vs {tone}");

        let mut lsb = SsbDemod::new(SsbSide::Lsb, fs);
        let mut out = Vec::new();
        lsb.process(&iq, &mut out);
        let tail = &out[4096..];
        let tone = tone_power(tail, fs, 1_200.0);
        let image = tone_power(tail, fs, 1_000.0);
        assert!(tone > 0.1, "desired tone {tone}");
        assert!(image < tone * 0.01, "opposite sideband {image} vs {tone}");
    }

    #[test]
    fn dsb_demod_recovers_modulation() {
        let fs = 64_000.0;
        let n = 16_384;
        let mut iq = Vec::with_capacity(n);
        for i in 0..n {
            let t = i as f64 / fs;
            // Double-sideband suppressed-carrier: real cosine plus a DC offset
            // standing in for residual carrier leak.
            let s = 0.2 + 0.8 * (2.0 * std::f64::consts::PI * 700.0 * t).cos();
            iq.push(Complex32::new(s as f32, 0.0));
        }
        let mut dsb = SsbDemod::new(SsbSide::Dsb, fs);
        let mut out = Vec::new();
        dsb.process(&iq, &mut out);
        let tail = &out[4096..];
        let tone = tone_power(tail, fs, 700.0);
        let dc = tail.iter().sum::<f32>() / tail.len() as f32;
        assert!(tone > 0.1, "tone {tone}");
        assert!(dc.abs() < 0.02, "residual DC {dc}");
    }

    #[test]
    fn audio_agc_lifts_weak_signal_to_target_and_releases_without_carrier() {
        let fs = 48_000.0;
        let mut agc = AudioAgc::new(fs);
        let target_peak = agc.target_peak();
        let tone = |amp: f32, n: usize| -> Vec<f32> {
            (0..n)
                .map(|i| amp * (2.0 * std::f32::consts::PI * 1_000.0 * i as f32 / fs as f32).sin())
                .collect()
        };
        let rms = |samples: &[f32]| -> f32 {
            let seg = &samples[samples.len() / 2..];
            (seg.iter().map(|v| v * v).sum::<f32>() / seg.len() as f32).sqrt()
        };

        let mut weak = tone(0.0014, 48_000);
        agc.process(&mut weak, true);
        let weak_rms = rms(&weak);
        // A sine normalised to the peak target has RMS target/√2.
        let expected_rms = target_peak / std::f32::consts::SQRT_2;
        assert!(
            (weak_rms - expected_rms).abs() < 0.03,
            "weak tone RMS {weak_rms:.3} vs expected {expected_rms:.3}"
        );
        assert!(
            agc.gain() > 20.0,
            "gain did not lift weak signal: {}",
            agc.gain()
        );

        let mut strong_agc = AudioAgc::new(fs);
        let mut strong = tone(0.8, 48_000);
        strong_agc.process(&mut strong, true);
        let strong_rms = rms(&strong);
        assert!(
            (strong_rms - expected_rms).abs() < 0.03,
            "strong tone RMS {strong_rms:.3} vs expected {expected_rms:.3}"
        );
        assert!(
            (weak_rms - strong_rms).abs() < 0.03,
            "AGC did not level weak {weak_rms:.3} vs strong {strong_rms:.3}"
        );
        assert!(
            strong.iter().all(|v| v.abs() <= 0.9 + 1e-3),
            "AGC output clipped"
        );

        // Once the carrier drops the gain returns to unity, so quiet noise
        // is not amplified to the speech target.
        let mut quiet = tone(0.0005, 48_000);
        agc.process(&mut quiet, false);
        let quiet_rms = rms(&quiet);
        assert!(
            quiet_rms < 0.001,
            "noise was boosted without a carrier: RMS {quiet_rms:.4}"
        );
        assert!(
            (agc.gain() - 1.0).abs() < 0.05,
            "gain did not return to unity: {}",
            agc.gain()
        );
    }

    #[test]
    fn fm_demod_recovers_tone() {
        let fs = 64_000.0;
        let mut demod = FmDemod::new(fs);
        let deviation = 3_000.0;
        let mut iq = Vec::new();
        let mut phase = 0.0f64;
        for n in 0..6400 {
            phase += 2.0 * std::f64::consts::PI * deviation / fs
                * (2.0 * std::f64::consts::PI * 1_200.0 * n as f64 / fs).sin();
            iq.push(Complex32::new(phase.cos() as f32, phase.sin() as f32));
        }
        let mut out = Vec::new();
        demod.process(&iq, &mut out);
        let peak = out.iter().copied().fold(0.0f32, |a, b| a.max(b.abs()));
        assert!(peak > 0.05, "peak {peak}");
    }

    #[test]
    fn fm_demod_preserves_sample_timeline_through_zero_blocks() {
        let fs = 48_000.0;
        let mut demod = FmDemod::new(fs);
        // Warm-up followed by alternating tone, exact zeros and tone again.
        let mut iq = Vec::new();
        let mut phase = 0.0f64;
        for n in 0..(fs as usize) {
            phase += 2.0 * std::f64::consts::PI * 1_000.0 / fs
                * (2.0 * std::f64::consts::PI * 500.0 * n as f64 / fs).sin();
            if (2_000..6_000).contains(&n) {
                iq.push(Complex32::new(0.0, 0.0));
            } else {
                iq.push(Complex32::new(phase.cos() as f32, phase.sin() as f32));
            }
        }
        let mut out = Vec::new();
        demod.process(&iq, &mut out);
        assert_eq!(out.len(), iq.len(), "output must match input length");
        assert!(
            out[2_000..6_000].iter().all(|v| v.abs() < 1e-3),
            "silent input must produce silence, not a shortened stream"
        );
        assert!(
            out[6_500..].iter().any(|v| v.abs() > 0.01),
            "decoder must resume after a silent gap"
        );
    }

    #[test]
    fn nco_mix_slice_matches_per_sample_mix_across_renormalisation() {
        let input: Vec<Complex32> = (0..10_000)
            .map(|i| {
                let a = i as f32 * 0.013;
                Complex32::new(a.sin(), (a * 0.7).cos())
            })
            .collect();
        let mut single = Nco::new(12_345.6, 48_000.0);
        let mut expected = Vec::new();
        for &z in &input {
            expected.push(single.mix(z));
        }
        let mut block = Nco::new(12_345.6, 48_000.0);
        let mut got = Vec::new();
        block.mix_slice(&input[..3_000], &mut got);
        let mut second = Vec::new();
        block.mix_slice(&input[3_000..7_000], &mut second);
        let mut third = Vec::new();
        block.mix_slice(&input[7_000..], &mut third);
        got.extend_from_slice(&second);
        got.extend_from_slice(&third);
        assert_eq!(got.len(), expected.len());
        for (i, (a, b)) in got.iter().zip(&expected).enumerate() {
            assert_eq!(a.re.to_bits(), b.re.to_bits(), "sample {i} re");
            assert_eq!(a.im.to_bits(), b.im.to_bits(), "sample {i} im");
        }
    }

    #[test]
    fn fast_atan2_matches_libm_accuracy() {
        for i in 0..720 {
            let a = (i as f32 - 360.0) * std::f32::consts::PI / 360.0;
            let (y, x) = (a.sin(), a.cos());
            let got = fast_atan2(y, x);
            let want = y.atan2(x);
            let mut diff = (got - want).abs();
            if diff > std::f32::consts::PI {
                diff = (diff - 2.0 * std::f32::consts::PI).abs();
            }
            assert!(
                diff < 5e-5,
                "angle {a}: got {got}, want {want}, diff {diff}"
            );
        }
    }
}
