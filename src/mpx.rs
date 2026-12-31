//! FM broadcast stereo multiplex (MPX) decoding.
//!
//! A wideband FM broadcast demodulator produces the composite MPX waveform:
//! mono `L+R` in 0-15 kHz, a 19 kHz pilot tone, the `L-R` difference as
//! double-sideband suppressed-carrier modulation of the phase-locked 38 kHz
//! subcarrier, and (above 57 kHz) RDS.  This module recovers stereo audio from
//! that composite stream.  The pilot is down-converted to DC with a complex
//! mixer so the narrow low-pass used to isolate it contributes no phase shift
//! at 19 kHz; the 38 kHz reference is then synthesised from the tracked pilot
//! phase, preserving the L/R polarity and separation.

use crate::dsp::filters::Biquad;

const PILOT_HZ: f64 = 19_000.0;
const SUB_HZ: f64 = 38_000.0;
const AUDIO_CUTOFF_HZ: f64 = 15_000.0;
const PILOT_TRACK_CUTOFF_HZ: f64 = 300.0;
/// Pilot-to-input power ratio above which a pilot is considered locked.
pub const PILOT_RATIO_LOCK_THRESHOLD: f32 = 0.002;

/// Recovered stereo audio.
pub struct StereoAudio {
    pub left: Vec<f32>,
    pub right: Vec<f32>,
    /// Mean squared magnitude of the down-converted pilot phasor.  Zero when
    /// no pilot is present (mono broadcast).
    pub pilot_strength: f32,
    /// Pilot power divided by total input power.
    pub pilot_ratio: f32,
}

impl StereoAudio {
    pub fn pilot_ratio(&self) -> f32 {
        self.pilot_ratio
    }
}

/// Streaming stereo MPX decoder.  Maintains filter and oscillator state
/// across calls so it can be fed channel blocks continuously.
pub struct StereoMpxDecoder {
    base_lp: [Biquad; 2],
    diff_lp: [Biquad; 2],
    pilot_i_lp: [Biquad; 2],
    pilot_q_lp: [Biquad; 2],
    mix_re: f32,
    mix_im: f32,
    mix_step_re: f32,
    mix_step_im: f32,
    sub_re: f32,
    sub_im: f32,
    sub_step_re: f32,
    sub_step_im: f32,
    pilot_power: f64,
    input_power: f64,
    power_alpha: f64,
    pilot_samples: u64,
    /// Hysteresis-filtered stereo decision based on smoothed pilot ratio.
    stereo_locked: bool,
    /// Force mono output even when a stereo pilot is locked.
    force_mono: bool,
}

impl StereoMpxDecoder {
    pub fn new(sample_rate: f64) -> Self {
        let mk_lp = |cutoff: f64| {
            [
                Biquad::lowpass(sample_rate, cutoff, std::f64::consts::FRAC_1_SQRT_2),
                Biquad::lowpass(sample_rate, cutoff, std::f64::consts::FRAC_1_SQRT_2),
            ]
        };
        let w_pilot = 2.0 * std::f64::consts::PI * PILOT_HZ / sample_rate;
        let w_sub = 2.0 * std::f64::consts::PI * SUB_HZ / sample_rate;
        Self {
            base_lp: mk_lp(AUDIO_CUTOFF_HZ),
            diff_lp: mk_lp(AUDIO_CUTOFF_HZ),
            pilot_i_lp: mk_lp(PILOT_TRACK_CUTOFF_HZ),
            pilot_q_lp: mk_lp(PILOT_TRACK_CUTOFF_HZ),
            mix_re: 1.0,
            mix_im: 0.0,
            // e^{-j w_pilot n}
            mix_step_re: w_pilot.cos() as f32,
            mix_step_im: -w_pilot.sin() as f32,
            sub_re: 1.0,
            sub_im: 0.0,
            // e^{j w_sub n}
            sub_step_re: w_sub.cos() as f32,
            sub_step_im: w_sub.sin() as f32,
            pilot_power: 0.0,
            input_power: 0.0,
            // ~100 ms power averaging so stereo/pilot indicators follow
            // tuning and signal changes rather than averaging forever.
            power_alpha: 1.0 - (-1.0 / (sample_rate.max(1.0) * 0.1)).exp(),
            pilot_samples: 0,
            stereo_locked: false,
            force_mono: false,
        }
    }

    /// Clear pilot power averaging (e.g. after a silent block) so the next
    /// signal starts from a clean stereo/mono decision.
    pub fn reset_pilot(&mut self) {
        self.pilot_power = 0.0;
        self.input_power = 0.0;
        self.pilot_samples = 0;
        self.stereo_locked = false;
    }

    /// Whether the smoothed pilot ratio currently selects stereo output.
    pub fn stereo_locked(&self) -> bool {
        self.stereo_locked
    }

    /// Force mono output regardless of pilot lock.
    pub fn set_force_mono(&mut self, force: bool) {
        self.force_mono = force;
    }

    pub fn pilot_strength(&self) -> f32 {
        if self.pilot_samples == 0 {
            0.0
        } else {
            self.pilot_power as f32
        }
    }

    /// Pilot-to-total input power ratio.  Independent of receiver gain, so it
    /// can distinguish a stereo broadcast from a mono/no-pilot signal.
    pub fn pilot_ratio(&self) -> f32 {
        if self.pilot_samples == 0 || self.input_power <= 1.0e-10 {
            return 0.0;
        }
        (self.pilot_power / self.input_power) as f32
    }

    /// Decode one block of composite MPX samples, appending stereo audio.
    pub fn process(&mut self, mpx: &[f32], left: &mut Vec<f32>, right: &mut Vec<f32>) {
        left.reserve(mpx.len());
        right.reserve(mpx.len());
        let lp = left.as_mut_ptr();
        let rp = right.as_mut_ptr();
        let mut out_len = 0usize;
        for &x in mpx {
            self.input_power += self.power_alpha * (x as f64 * x as f64 - self.input_power);
            // Down-convert the pilot to baseband.
            let pi = x * self.mix_re;
            let pq = x * self.mix_im;
            let (nr, ni) = (
                self.mix_re * self.mix_step_re - self.mix_im * self.mix_step_im,
                self.mix_re * self.mix_step_im + self.mix_im * self.mix_step_re,
            );
            self.mix_re = nr;
            self.mix_im = ni;
            let pi = self.pilot_i_lp[0].process(pi);
            let zi = self.pilot_i_lp[1].process(pi);
            let pq = self.pilot_q_lp[0].process(pq);
            let zq = self.pilot_q_lp[1].process(pq);
            let mag2 = zi * zi + zq * zq;
            self.pilot_power += self.power_alpha * (mag2 as f64 - self.pilot_power);
            self.pilot_samples += 1;
            // Pilot lock hysteresis only needs a coarse update rate; avoid a
            // f64 division on every MPX sample.
            if self.pilot_samples & 31 == 1 {
                let ratio = self.pilot_ratio();
                if self.stereo_locked {
                    if ratio < PILOT_RATIO_LOCK_THRESHOLD * 0.5 {
                        self.stereo_locked = false;
                    }
                } else if ratio > PILOT_RATIO_LOCK_THRESHOLD {
                    self.stereo_locked = true;
                }
            }

            // Double the pilot phase without an atan2: unit(z)^2 = e^{j2phi}.
            // Gate on pilot level so an unmodulated/mono carrier does not
            // amplify noise into a random 38 kHz reference.
            let has_pilot = mag2 > 1.0e-6;
            let reference = if has_pilot {
                let inv = 1.0 / mag2.sqrt();
                let ur = zi * inv;
                let ui = zq * inv;
                let c2 = ur * ur - ui * ui;
                let s2 = 2.0 * ur * ui;
                self.sub_re * c2 - self.sub_im * s2
            } else {
                0.0
            };
            let (sr, si) = (
                self.sub_re * self.sub_step_re - self.sub_im * self.sub_step_im,
                self.sub_re * self.sub_step_im + self.sub_im * self.sub_step_re,
            );
            self.sub_re = sr;
            self.sub_im = si;

            let base = self.base_lp[0].process(x);
            let base = self.base_lp[1].process(base);
            let diff = self.diff_lp[0].process(x * reference);
            let diff = self.diff_lp[1].process(diff);
            if self.stereo_locked && has_pilot && !self.force_mono {
                // SAFETY: `left`/`right` were reserved for every input sample
                // and each loop iteration writes one slot before set_len.
                unsafe {
                    lp.add(out_len).write(0.5 * base + diff);
                    rp.add(out_len).write(0.5 * base - diff);
                }
            } else {
                // No usable 19 kHz pilot: mono (L+R) broadcast.  Send it at
                // full level to both channels rather than attenuating it by
                // the stereo matrix's 1/2 factor.  Gating on the smoothed
                // pilot ratio with hysteresis avoids decoding noise into the
                // difference channel on weak or mono signals.
                unsafe {
                    lp.add(out_len).write(base);
                    rp.add(out_len).write(base);
                }
            }
            out_len += 1;
        }
        // SAFETY: one value per input sample was written to both outputs.
        unsafe {
            left.set_len(out_len);
            right.set_len(out_len);
        }
    }
}

/// One-shot stereo decode of a composite MPX buffer.
pub fn decode_stereo_mpx(mpx: &[f32], sample_rate: f64) -> StereoAudio {
    let mut decoder = StereoMpxDecoder::new(sample_rate);
    let mut left = Vec::with_capacity(mpx.len());
    let mut right = Vec::with_capacity(mpx.len());
    decoder.process(mpx, &mut left, &mut right);
    StereoAudio {
        left,
        right,
        pilot_strength: decoder.pilot_strength(),
        pilot_ratio: decoder.pilot_ratio(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone_amplitude(samples: &[f32], freq: f64, rate: f64) -> f64 {
        let (mut s, mut c) = (0.0f64, 0.0f64);
        for (i, &x) in samples.iter().enumerate() {
            let w = 2.0 * std::f64::consts::PI * freq * i as f64 / rate;
            s += x as f64 * w.sin();
            c += x as f64 * w.cos();
        }
        2.0 * (s * s + c * c).sqrt() / samples.len() as f64
    }

    #[test]
    fn stereo_mpx_separates_left_and_right_tones() {
        const RATE: f64 = 192_000.0;
        let n = 96_000;
        let pilot_phase = 0.2f64;
        let mut mpx = Vec::with_capacity(n);
        for i in 0..n {
            let t = i as f64 / RATE;
            let l = 0.30 * (2.0 * std::f64::consts::PI * 1_000.0 * t).sin();
            let r = 0.20 * (2.0 * std::f64::consts::PI * 400.0 * t + 0.3).sin();
            let pilot = 0.10 * (2.0 * std::f64::consts::PI * 19_000.0 * t + pilot_phase).cos();
            let sub = (2.0 * std::f64::consts::PI * 38_000.0 * t + 2.0 * pilot_phase).cos();
            mpx.push((0.8 * ((l + r) + (l - r) * sub) + pilot) as f32);
        }
        let out = decode_stereo_mpx(&mpx, RATE);
        assert!(out.pilot_strength > 1e-4, "pilot {}", out.pilot_strength);
        assert!(out.pilot_ratio() > 0.002, "ratio {}", out.pilot_ratio());
        // Skip filter/pilot start-up.  Correlation is phase-independent, so
        // the narrow filter group delay does not affect these magnitudes.
        let skip = 24_000;
        let left = &out.left[skip..];
        let right = &out.right[skip..];
        let l_1k = tone_amplitude(left, 1_000.0, RATE);
        let l_400 = tone_amplitude(left, 400.0, RATE);
        let r_1k = tone_amplitude(right, 1_000.0, RATE);
        let r_400 = tone_amplitude(right, 400.0, RATE);
        assert!(l_1k > 0.15, "left 1 kHz too weak: {l_1k:.3}");
        assert!(r_400 > 0.10, "right 400 Hz too weak: {r_400:.3}");
        assert!(
            l_400 < l_1k * 0.1,
            "left channel leaks right tone: {l_400:.3} vs {l_1k:.3}"
        );
        assert!(
            r_1k < r_400 * 0.1,
            "right channel leaks left tone: {r_1k:.3} vs {r_400:.3}"
        );
    }

    #[test]
    fn missing_pilot_falls_back_to_mono() {
        const RATE: f64 = 192_000.0;
        let n = 48_000;
        let mut mpx = Vec::with_capacity(n);
        for i in 0..n {
            let t = i as f64 / RATE;
            mpx.push((0.4 * (2.0 * std::f64::consts::PI * 700.0 * t).sin()) as f32);
        }
        let out = decode_stereo_mpx(&mpx, RATE);
        assert!(
            out.pilot_strength < 1e-5,
            "unexpected pilot {}",
            out.pilot_strength
        );
        assert!(
            out.pilot_ratio() < 1e-4,
            "unexpected ratio {}",
            out.pilot_ratio()
        );
        let skip = 8_000;
        assert_eq!(out.left[skip..].len(), out.right[skip..].len());
        for (l, r) in out.left[skip..].iter().zip(&out.right[skip..]) {
            assert!((l - r).abs() < 1e-4, "mono fallback mismatch {l} vs {r}");
        }
        let amp = tone_amplitude(&out.left[skip..], 700.0, RATE);
        assert!(amp > 0.15, "mono fallback tone too weak: {amp:.3}");
    }

    #[test]
    fn reset_pilot_clears_stereo_lock_metrics() {
        const RATE: f64 = 192_000.0;
        let mut decoder = StereoMpxDecoder::new(RATE);
        let pilot = 0.1f32;
        let mut left = Vec::new();
        let mut right = Vec::new();
        let samples: Vec<f32> = (0..48_000)
            .map(|i| {
                let w = 2.0 * std::f32::consts::PI * 19_000.0 * i as f32 / RATE as f32;
                pilot * w.cos() + 0.2f32 * (i as f32 / RATE as f32 * 100.0).sin()
            })
            .collect();
        decoder.process(&samples, &mut left, &mut right);
        assert!(decoder.pilot_ratio() > PILOT_RATIO_LOCK_THRESHOLD);
        decoder.reset_pilot();
        assert_eq!(decoder.pilot_strength(), 0.0);
        assert_eq!(decoder.pilot_ratio(), 0.0);
    }

    #[test]
    fn weak_pilot_stays_mono_until_ratio_locks() {
        const RATE: f64 = 192_000.0;
        let n = 96_000;
        let mut mpx = Vec::with_capacity(n);
        for i in 0..n {
            let t = i as f64 / RATE;
            let audio = 0.4 * (2.0 * std::f64::consts::PI * 700.0 * t).sin();
            // Very weak 19 kHz component (~0.0003 of input power): below the
            // pilot lock threshold, so output must stay mono.
            let weak_pilot = 0.01 * (2.0 * std::f64::consts::PI * 19_000.0 * t + 0.4).cos();
            mpx.push((audio + weak_pilot) as f32);
        }
        let out = decode_stereo_mpx(&mpx, RATE);
        assert!(out.pilot_ratio() < PILOT_RATIO_LOCK_THRESHOLD);
        let skip = 24_000;
        for (l, r) in out.left[skip..].iter().zip(&out.right[skip..]) {
            assert!(
                (l - r).abs() < 1e-4,
                "weak pilot produced stereo {l} vs {r}"
            );
        }
    }

    #[test]
    fn force_mono_outputs_identical_channels_with_strong_pilot() {
        const RATE: f64 = 192_000.0;
        let n = 24_000;
        let mut mpx = Vec::with_capacity(n);
        for i in 0..n {
            let t = i as f64 / RATE;
            let l = 0.3 * (std::f64::consts::TAU * 1_000.0 * t).sin();
            let r = 0.2 * (std::f64::consts::TAU * 400.0 * t).sin();
            let pilot = 0.1 * (std::f64::consts::TAU * 19_000.0 * t).cos();
            let sub = (std::f64::consts::TAU * 38_000.0 * t).cos();
            mpx.push((0.8 * ((l + r) + (l - r) * sub) + pilot) as f32);
        }
        let mut decoder = StereoMpxDecoder::new(RATE);
        decoder.set_force_mono(true);
        let mut left = Vec::new();
        let mut right = Vec::new();
        decoder.process(&mpx, &mut left, &mut right);
        let skip = 12_000;
        for (l, r) in left[skip..].iter().zip(&right[skip..]) {
            assert!((l - r).abs() < 1e-6, "forced mono mismatch {l} vs {r}");
        }
    }
}
