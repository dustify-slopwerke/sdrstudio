//! End-to-end DSP chain: synthetic FM IQ carrying an AX.25/APRS frame must
//! demodulate to 48 kHz audio and decode back to the original payload.
//!
//! This exercises the NCO, multistage decimator, FM discriminator, audio
//! filter, resampler and the wavecore live decoder without any hardware.

use num_complex::Complex32;
use sdrstudio::dsp::engine::{ChannelConfig, DspConfig, demodulate};
use wavecore::afsk::modulate_afsk;
use wavecore::ax25::{Ax25Frame, build_ui_frame, with_fcs};
use wavecore::live::LiveDecoder;

const FS: f64 = 2_048_000.0;

fn encode_hdlc(frame_with_fcs: &[u8]) -> Vec<bool> {
    let mut bits = Vec::new();
    for i in 0..8 {
        bits.push((0x7Eu8 >> i) & 1 != 0);
    }
    let mut ones = 0;
    for &byte in frame_with_fcs {
        for i in 0..8 {
            let b = (byte >> i) & 1 != 0;
            bits.push(b);
            if b {
                ones += 1;
                if ones == 5 {
                    bits.push(false);
                    ones = 0;
                }
            } else {
                ones = 0;
            }
        }
    }
    for i in 0..8 {
        bits.push((0x7Eu8 >> i) & 1 != 0);
    }
    bits
}

/// Add idle flags and FM-modulate the AFSK audio into complex baseband IQ.
fn frame_to_iq(info: &[u8]) -> Vec<Complex32> {
    let frame = build_ui_frame(("N0CALL", 9), ("APRS", 0), &[], info);
    let with_fcs = with_fcs(&frame);
    let bits = encode_hdlc(&with_fcs);
    let audio = modulate_afsk(&bits, FS, 1200.0, 1200.0, 2200.0, 0.7, 0.0);
    let lead = (FS * 0.25) as usize;
    let tail = (FS * 0.25) as usize;
    let deviation = 3_000.0;
    let mut out = Vec::with_capacity(audio.len() + lead + tail);
    let mut phase = 0.0f64;
    for _ in 0..lead {
        out.push(Complex32::new(phase.cos() as f32, phase.sin() as f32));
    }
    for &s in &audio {
        phase += std::f64::consts::TAU * deviation * s as f64 / FS;
        if phase > std::f64::consts::TAU {
            phase -= std::f64::consts::TAU;
        }
        out.push(Complex32::new(phase.cos() as f32, phase.sin() as f32));
    }
    for _ in 0..tail {
        out.push(Complex32::new(phase.cos() as f32, phase.sin() as f32));
    }
    out
}

#[test]
fn synthetic_aprs_frame_survives_the_full_chain() {
    let info = b"!4903.50N/07201.75W-Test station";
    let iq = frame_to_iq(info);
    let cfg = DspConfig::default();
    let audio = demodulate(&iq, FS, &cfg);
    assert!(!audio.is_empty());
    let rms = (audio.iter().map(|s| s * s).sum::<f32>() / audio.len() as f32).sqrt();
    assert!(rms > 0.01, "demodulated audio is silent (rms {rms})");

    let mut decoder = LiveDecoder::new(48_000.0, 0, false);
    let mut frames = Vec::new();
    for chunk in audio.chunks(4_800) {
        frames.extend(decoder.process(chunk));
    }
    frames.extend(decoder.flush());
    assert!(!frames.is_empty(), "no AX.25 frames decoded");
    let matched = frames.iter().any(|f| f.ax25.info == info);
    assert!(
        matched,
        "decoded {} frames but none matched; payloads: {:?}",
        frames.len(),
        frames
            .iter()
            .map(|f| String::from_utf8_lossy(&f.ax25.info).into_owned())
            .collect::<Vec<_>>()
    );
    let frame = frames.first().unwrap();
    let ax: Ax25Frame = frame.ax25.clone();
    assert_eq!(ax.src.call, "N0CALL");
    assert_eq!(ax.src.ssid, 9);
    assert_eq!(ax.dest.call, "APRS");
}

#[test]
fn off_frequency_channel_is_selected_by_the_vfo() {
    let info = b">beacon test";
    let base = frame_to_iq(info);
    // Shift the signal +40 kHz by multiplying with an NCO.
    let offset = 40_000.0;
    let iq: Vec<Complex32> = base
        .iter()
        .enumerate()
        .map(|(n, z)| {
            let w = std::f64::consts::TAU * offset * n as f64 / FS;
            z * Complex32::new(w.cos() as f32, w.sin() as f32)
        })
        .collect();
    // Channel 40 kHz above centre.
    let cfg = DspConfig {
        channels: vec![ChannelConfig {
            offset_hz: offset,
            ..ChannelConfig::default()
        }],
        ..DspConfig::default()
    };
    let audio = demodulate(&iq, FS, &cfg);
    let mut decoder = LiveDecoder::new(48_000.0, 0, false);
    let mut frames = Vec::new();
    for chunk in audio.chunks(4_800) {
        frames.extend(decoder.process(chunk));
    }
    frames.extend(decoder.flush());
    assert!(
        frames.iter().any(|f| f.ax25.info == info),
        "VFO offset did not recover the frame"
    );
}

#[test]
fn decoder_reports_channel_metrics_for_a_clean_signal() {
    let iq = frame_to_iq(b"!4903.50N/07201.75W-Test");
    let cfg = DspConfig::default();
    let audio = demodulate(&iq, FS, &cfg);
    // The discriminator should show roughly the 3 kHz AFSK deviation.
    let peak = audio.iter().fold(0.0f32, |a, b| a.max(b.abs()));
    // ±1 maps to ±pi rad/sample at the intermediate rate.
    assert!(peak > 0.05, "peak deviation {peak}");
}

#[test]
fn am_voice_channel_recovers_audio_tone() {
    const RATE: f64 = 240_000.0;
    let n = 240_000usize;
    let tone_hz = 1_000.0;
    let iq: Vec<Complex32> = (0..n)
        .map(|i| {
            let m = 0.6 * (std::f64::consts::TAU * tone_hz * i as f64 / RATE).sin();
            Complex32::new((1.0 + m) as f32, 0.0)
        })
        .collect();
    let cfg = DspConfig {
        channels: vec![ChannelConfig {
            id: 1,
            offset_hz: 0.0,
            bandwidth_hz: 12_500.0,
            audio_filter_hz: 4_000.0,
            am: true,
            analog: true,
            ..ChannelConfig::default()
        }],
        ..DspConfig::default()
    };
    let audio = demodulate(&iq, RATE, &cfg);
    assert!(audio.len() > 40_000, "short audio {}", audio.len());
    // Skip the DC-blocker/filter start-up transient.
    let start = audio.len() / 3;
    let seg = &audio[start..start + 4_800];
    let (mut s, mut c) = (0.0f64, 0.0f64);
    for (i, &sample) in seg.iter().enumerate() {
        let w = std::f64::consts::TAU * tone_hz * i as f64 / 48_000.0;
        s += sample as f64 * w.sin();
        c += sample as f64 * w.cos();
    }
    let amp = 2.0 * (s * s + c * c).sqrt() / seg.len() as f64;
    assert!(amp > 0.1, "AM audio tone amplitude too low: {amp:.3}");
    let rms = (seg.iter().map(|v| v * v).sum::<f32>() / seg.len() as f32).sqrt();
    assert!(rms > 0.05, "AM audio RMS too low: {rms:.3}");
}

#[test]
fn wfm_channel_recovers_broadcast_audio_tone() {
    const RATE: f64 = 1_000_000.0;
    let n = 500_000usize;
    let tone_hz = 1_000.0;
    let deviation = 75_000.0;
    let mut phase = 0.0f64;
    let mut iq = Vec::with_capacity(n);
    for i in 0..n {
        let modulator = (std::f64::consts::TAU * tone_hz * i as f64 / RATE).sin();
        phase += std::f64::consts::TAU * deviation * modulator / RATE;
        iq.push(Complex32::new(phase.cos() as f32, phase.sin() as f32));
    }
    let cfg = DspConfig {
        channels: vec![ChannelConfig {
            id: 1,
            offset_hz: 0.0,
            bandwidth_hz: 200_000.0,
            audio_filter_hz: 15_000.0,
            analog: true,
            ..ChannelConfig::default()
        }],
        ..DspConfig::default()
    };
    let audio = demodulate(&iq, RATE, &cfg);
    assert!(audio.len() > 20_000, "short audio {}", audio.len());
    let start = audio.len() / 3;
    let seg = &audio[start..start + 4_800];
    let (mut s, mut c) = (0.0f64, 0.0f64);
    for (i, &sample) in seg.iter().enumerate() {
        let w = std::f64::consts::TAU * tone_hz * i as f64 / 48_000.0;
        s += sample as f64 * w.sin();
        c += sample as f64 * w.cos();
    }
    let amp = 2.0 * (s * s + c * c).sqrt() / seg.len() as f64;
    assert!(amp > 0.04, "WFM audio tone amplitude too low: {amp:.3}");
}
