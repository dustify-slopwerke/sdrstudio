//! End-to-end wideband FM broadcast decoder for a single channel: channel
//! selection/decimation, FM discriminator, stereo MPX decoding to 48 kHz
//! left/right audio, and RDS/RBDS group decoding from the same composite MPX.
//!
//! The DSP chain here mirrors the per-channel plan in `dsp::engine` but keeps
//! the wider composite signal (up to the RDS subcarrier) intact until the
//! stereo and RDS stages have consumed it.  It is also used for offline IQ
//! decodes (e.g. tests/headless validation); the live GUI path performs the
//! same stages inside `dsp::engine` with monitor and recording routing.

use num_complex::Complex32;

use crate::audio::AUDIO_RATE;
use crate::dsp::filters::{
    Biquad, ComplexDecimator, CubicResampler, Deemphasis, FmDemod, Nco, choose_decimation,
    stage_factors,
};
use crate::mpx::{PILOT_RATIO_LOCK_THRESHOLD, StereoMpxDecoder};
use crate::rds::{RdsData, RdsDecoder, RdsGroup, decode_rds_mpx_tagged};

/// Wideband FM broadcast channel width in Hz.
pub const WFM_BANDWIDTH_HZ: f64 = 200_000.0;
/// Intermediate rate used for the composite MPX after channel decimation.
const MPX_RATE_TARGET_HZ: f64 = 400_000.0;
/// RDS and stereo need at least this much bandwidth; below it the 19 kHz
/// pilot cannot be represented.
const MIN_MPX_RATE_HZ: f64 = 120_000.0;

/// Optional WFM audio processing.
#[derive(Clone, Copy, Debug)]
pub struct WfmOptions {
    /// FM de-emphasis time constant in microseconds (50 µs in Europe/UK,
    /// 75 µs in North America).  Zero disables de-emphasis (flat audio).
    pub deemphasis_us: f64,
    /// Post-stereo audio low-pass cutoff in Hz.
    pub audio_filter_hz: f64,
    /// Ignore the stereo pilot and output mono.
    pub force_mono: bool,
}

impl Default for WfmOptions {
    fn default() -> Self {
        Self {
            deemphasis_us: 50.0,
            audio_filter_hz: 15_000.0,
            force_mono: false,
        }
    }
}

/// Result of decoding one WFM broadcast channel from IQ.
pub struct WfmBroadcast {
    /// Mono-compatible stereo outputs at 48 kHz.
    pub left: Vec<f32>,
    pub right: Vec<f32>,
    pub sample_rate: f64,
    pub rds: RdsData,
    pub groups: Vec<RdsGroup>,
    pub pilot_strength: f32,
    pub pilot_ratio: f32,
    pub pilot_locked: bool,
}

/// Channel-select, FM-demodulate and decode stereo audio plus RDS from IQ.
///
/// `offset_hz` is the channel frequency relative to the IQ centre.
pub fn decode_wfm_iq(iq: &[Complex32], sample_rate: f64, offset_hz: f64) -> Option<WfmBroadcast> {
    decode_wfm_iq_with_options(iq, sample_rate, offset_hz, WfmOptions::default())
}

/// As [`decode_wfm_iq`], with explicit WFM audio options.
pub fn decode_wfm_iq_with_options(
    iq: &[Complex32],
    sample_rate: f64,
    offset_hz: f64,
    options: WfmOptions,
) -> Option<WfmBroadcast> {
    if iq.is_empty() || sample_rate < MIN_MPX_RATE_HZ * 2.0 {
        return None;
    }
    let target = if sample_rate > MPX_RATE_TARGET_HZ {
        MPX_RATE_TARGET_HZ
    } else {
        MPX_RATE_TARGET_HZ.min(sample_rate)
    };
    let decim = choose_decimation(sample_rate, target);
    let factors = stage_factors(decim);
    let mut stages = Vec::new();
    let mut stage_rate = sample_rate;
    let pass = WFM_BANDWIDTH_HZ / 2.0 * 1.15;
    for factor in factors {
        stages.push(ComplexDecimator::design(stage_rate, factor, pass));
        stage_rate /= factor as f64;
    }
    let mpx_rate = sample_rate / decim as f64;
    if mpx_rate < MIN_MPX_RATE_HZ {
        return None;
    }

    let mut nco = Nco::new(offset_hz, sample_rate);
    let mut mixed = Vec::with_capacity(iq.len());
    nco.mix_slice(iq, &mut mixed);
    let mut current = mixed;
    let mut next = Vec::new();
    for stage in &mut stages {
        next.clear();
        stage.process(&current, &mut next);
        std::mem::swap(&mut current, &mut next);
    }

    let mut fm = FmDemod::new(mpx_rate);
    let mut mpx = Vec::with_capacity(current.len());
    fm.process(&current, &mut mpx);

    // Stereo path: decode the composite to L/R at the MPX rate, anti-alias
    // and resample to the monitor audio rate.
    let mut stereo = StereoMpxDecoder::new(mpx_rate);
    stereo.set_force_mono(options.force_mono);
    let mut left = Vec::with_capacity(mpx.len());
    let mut right = Vec::with_capacity(mpx.len());
    stereo.process(&mpx, &mut left, &mut right);
    let pilot_strength = stereo.pilot_strength();
    let pilot_ratio = stereo.pilot_ratio();
    let mut left = resample_stereo(left, mpx_rate, options.audio_filter_hz);
    let mut right = resample_stereo(right, mpx_rate, options.audio_filter_hz);
    for sample in left.iter_mut().chain(right.iter_mut()) {
        *sample *= WFM_AUDIO_GAIN;
    }
    if options.deemphasis_us > 0.0 {
        let tau_s = options.deemphasis_us * 1.0e-6;
        apply_deemphasis(&mut left, tau_s);
        apply_deemphasis(&mut right, tau_s);
    }

    // RDS path: groups from the same composite MPX buffer.
    let tagged = decode_rds_mpx_tagged(&mpx, mpx_rate);
    let mut rds = RdsDecoder::new();
    for &(group, corrected) in &tagged {
        rds.push_group(group);
        if corrected {
            rds.note_corrected_group();
        }
    }
    let groups = tagged.into_iter().map(|(group, _)| group).collect();
    Some(WfmBroadcast {
        left,
        right,
        sample_rate: AUDIO_RATE,
        rds: rds.snapshot(),
        groups,
        pilot_strength,
        pilot_ratio,
        pilot_locked: pilot_ratio > PILOT_RATIO_LOCK_THRESHOLD,
    })
}

/// Scale the discriminator output so a nominal broadcast deviation lands at
/// a comfortable monitor level.  FmDemod normalises full bandwidth to ±1, so
/// 75 kHz deviation at a ~500 kHz intermediate rate is only ~0.15.
const WFM_AUDIO_GAIN: f32 = 4.0;

fn apply_deemphasis(samples: &mut [f32], tau_s: f64) {
    let mut filter = Deemphasis::new(tau_s, AUDIO_RATE);
    for sample in samples {
        *sample = filter.process(*sample);
    }
}

fn resample_stereo(mut samples: Vec<f32>, input_rate: f64, audio_filter_hz: f64) -> Vec<f32> {
    if (input_rate - AUDIO_RATE).abs() < 1.0 {
        return samples;
    }
    let cutoff = audio_filter_hz
        .clamp(1_000.0, 20_000.0)
        .min(input_rate * 0.45);
    let mut lp1 = Biquad::lowpass(input_rate, cutoff, std::f64::consts::FRAC_1_SQRT_2);
    let mut lp2 = Biquad::lowpass(input_rate, cutoff, std::f64::consts::FRAC_1_SQRT_2);
    for sample in &mut samples {
        *sample = lp2.process(lp1.process(*sample));
    }
    let mut resampler = CubicResampler::new(input_rate, AUDIO_RATE);
    let mut out = Vec::with_capacity((samples.len() as f64 * AUDIO_RATE / input_rate) as usize + 4);
    resampler.process(&samples, &mut out);
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rds::{OFFSET_A, OFFSET_B, OFFSET_C, OFFSET_D, encode_block};

    fn group_bits(group: RdsGroup) -> Vec<u8> {
        let blocks = [
            encode_block(group.pi, OFFSET_A),
            encode_block(group.block_b, OFFSET_B),
            encode_block(group.block_c, OFFSET_C),
            encode_block(group.block_d, OFFSET_D),
        ];
        let mut bits = Vec::with_capacity(104);
        for word in blocks {
            for bit in (0..26).rev() {
                bits.push(((word >> bit) & 1) as u8);
            }
        }
        bits
    }

    #[test]
    fn wfm_iq_decodes_stereo_audio_and_rds() {
        const RATE: f64 = 1_000_000.0;
        const PILOT_PHASE: f64 = 0.25;
        let groups = [
            RdsGroup {
                pi: 0xC586,
                block_b: (0 << 12) | (1 << 10) | (10 << 5) | 0x10,
                block_c: (100 << 8) | 101,
                block_d: (u16::from(b'T') << 8) | u16::from(b'E'),
            },
            RdsGroup {
                pi: 0xC586,
                block_b: (2 << 12) | (10 << 5),
                block_c: (u16::from(b'H') << 8) | u16::from(b'e'),
                block_d: (u16::from(b'l') << 8) | u16::from(b'l'),
            },
        ];
        let mut data_bits = vec![1, 0, 1, 1, 0, 1, 0, 0, 1, 0, 1, 1, 0, 0, 1, 0];
        for group in groups {
            data_bits.extend(group_bits(group));
        }
        let mut encoded_prev = 0u8;
        let mut chips = Vec::new();
        for bit in data_bits {
            encoded_prev ^= bit;
            if encoded_prev == 1 {
                chips.extend_from_slice(&[1.0f32, -1.0]);
            } else {
                chips.extend_from_slice(&[-1.0f32, 1.0]);
            }
        }
        let duration = 0.32f64;
        let n = (RATE * duration) as usize;
        let mut iq = Vec::with_capacity(n);
        let mut phase = 0.0f64;
        let chip_offset = 0.03f64;
        for i in 0..n {
            let t = i as f64 / RATE;
            let l = 0.30 * (std::f64::consts::TAU * 1_000.0 * t).sin();
            let r = 0.20 * (std::f64::consts::TAU * 400.0 * t + 0.3).sin();
            let pilot = 0.10 * (std::f64::consts::TAU * 19_000.0 * t + PILOT_PHASE).cos();
            let sub = (std::f64::consts::TAU * 38_000.0 * t + 2.0 * PILOT_PHASE).cos();
            let chip = ((t - chip_offset).max(0.0) * 2_375.0) as usize;
            let rds_chip = chips.get(chip).copied().unwrap_or(0.0);
            let rds = 0.12
                * rds_chip as f64
                * (std::f64::consts::TAU * 57_000.0 * t + 3.0 * PILOT_PHASE).cos();
            let mpx = 0.8 * ((l + r) + (l - r) * sub) + pilot + rds;
            phase += std::f64::consts::TAU * 75_000.0 * mpx / RATE;
            iq.push(Complex32::new(phase.cos() as f32, phase.sin() as f32));
        }
        let out = decode_wfm_iq(&iq, RATE, 0.0).expect("WFM decode");
        assert!(out.pilot_strength > 1e-4, "pilot {}", out.pilot_strength);
        assert!(out.pilot_locked, "pilot ratio {}", out.pilot_ratio);
        let skip = out.left.len() / 3;
        let l = &out.left[skip..];
        let r = &out.right[skip..];
        let tone = |samples: &[f32], freq: f64| -> f64 {
            let (mut s, mut c) = (0.0, 0.0);
            for (i, &x) in samples.iter().enumerate() {
                let w = 2.0 * std::f64::consts::PI * freq * i as f64 / AUDIO_RATE;
                s += x as f64 * w.sin();
                c += x as f64 * w.cos();
            }
            2.0 * (s * s + c * c).sqrt() / samples.len() as f64
        };
        let l_1k = tone(l, 1_000.0);
        let l_400 = tone(l, 400.0);
        let r_400 = tone(r, 400.0);
        let r_1k = tone(r, 1_000.0);
        assert!(l_1k > 0.015, "left tone too weak: {l_1k:.4}");
        assert!(r_400 > 0.01, "right tone too weak: {r_400:.4}");
        assert!(
            l_400 < l_1k * 0.35,
            "left leaks right: {l_400:.4} vs {l_1k:.4}"
        );
        assert!(
            r_1k < r_400 * 0.35,
            "right leaks left: {r_1k:.4} vs {r_400:.4}"
        );
        assert!(
            out.groups.contains(&groups[0]),
            "missing group 0: {:?}",
            out.groups
        );
        assert_eq!(out.rds.pi, Some(0xC586));
        assert_eq!(out.rds.pty, Some(10));
        assert!(out.rds.ps.contains("TE"), "PS {:?}", out.rds.ps);
        assert!(out.rds.rt.contains("Hell"), "RT {:?}", out.rds.rt);

        // The same signal shifted off-centre must decode through the NCO path.
        const OFFSET_HZ: f64 = 120_000.0;
        let shifted: Vec<Complex32> = iq
            .iter()
            .enumerate()
            .map(|(i, z)| {
                let w = std::f64::consts::TAU * OFFSET_HZ * i as f64 / RATE;
                z * Complex32::new(w.cos() as f32, w.sin() as f32)
            })
            .collect();
        let off = decode_wfm_iq(&shifted, RATE, OFFSET_HZ).expect("off-centre WFM decode");
        assert!(
            off.groups.contains(&groups[0]),
            "off-centre groups {:?}",
            off.groups
        );
        assert_eq!(off.rds.pi, Some(0xC586));
    }

    #[test]
    fn deemphasis_matches_single_pole_response() {
        let freq = 4_000.0;
        let tau = 75.0e-6;
        let mut samples: Vec<f32> = (0..48_000)
            .map(|i| (std::f64::consts::TAU * freq * i as f64 / AUDIO_RATE).sin() as f32)
            .collect();
        apply_deemphasis(&mut samples, tau);
        let skip = 8_000;
        let seg = &samples[skip..];
        let (mut s, mut c) = (0.0f64, 0.0f64);
        for (i, &x) in seg.iter().enumerate() {
            let w = std::f64::consts::TAU * freq * i as f64 / AUDIO_RATE;
            s += x as f64 * w.sin();
            c += x as f64 * w.cos();
        }
        let measured = 2.0 * (s * s + c * c).sqrt() / seg.len() as f64;
        // Exact response of the one-pole digital de-emphasis filter.
        let alpha = 1.0 / (tau * AUDIO_RATE + 1.0);
        let w = std::f64::consts::TAU * freq / AUDIO_RATE;
        let expected = alpha / (1.0 + (1.0 - alpha).powi(2) - 2.0 * (1.0 - alpha) * w.cos()).sqrt();
        assert!(
            (measured - expected).abs() < 0.01,
            "de-emphasis amplitude {measured:.3}, expected {expected:.3}"
        );
    }

    #[test]
    fn wfm_options_force_mono_silences_stereo_difference() {
        const RATE: f64 = 1_000_000.0;
        let n = (RATE * 0.3) as usize;
        let mut iq = Vec::with_capacity(n);
        let mut phase = 0.0f64;
        for i in 0..n {
            let t = i as f64 / RATE;
            let l = 0.30 * (std::f64::consts::TAU * 1_000.0 * t).sin();
            let r = 0.20 * (std::f64::consts::TAU * 400.0 * t + 0.3).sin();
            let pilot = 0.10 * (std::f64::consts::PI * 2.0 * 19_000.0 * t).cos();
            let sub = (std::f64::consts::TAU * 38_000.0 * t).cos();
            let mpx = 0.8 * ((l + r) + (l - r) * sub) + pilot;
            phase += std::f64::consts::TAU * 75_000.0 * mpx / RATE;
            iq.push(Complex32::new(phase.cos() as f32, phase.sin() as f32));
        }
        let options = WfmOptions {
            force_mono: true,
            ..WfmOptions::default()
        };
        let out = decode_wfm_iq_with_options(&iq, RATE, 0.0, options).expect("WFM decode");
        let skip = out.left.len() / 2;
        for (l, r) in out.left[skip..].iter().zip(&out.right[skip..]) {
            assert!(
                (l - r).abs() < 1e-5,
                "force_mono produced stereo: {l} vs {r}"
            );
        }
    }
}
