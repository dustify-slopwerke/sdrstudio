//! Two independently tuned channels must recover two different APRS frames
//! from a single wideband IQ stream.

use num_complex::Complex32;
use sdrstudio::dsp::engine::{ChannelConfig, DspConfig, demodulate_channels};
use wavecore::afsk::modulate_afsk;
use wavecore::ax25::{build_ui_frame, with_fcs};
use wavecore::live::LiveDecoder;

const FS: f64 = 2_048_000.0;

fn encode(frame: &[u8]) -> Vec<bool> {
    let mut bits = Vec::new();
    for i in 0..8 {
        bits.push((0x7Eu8 >> i) & 1 != 0);
    }
    let mut ones = 0;
    for &b in frame {
        for i in 0..8 {
            let bit = (b >> i) & 1 != 0;
            bits.push(bit);
            if bit {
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

fn signal(info: &[u8], offset_hz: f64) -> Vec<Complex32> {
    let frame = with_fcs(&build_ui_frame(("N0CALL", 9), ("APRS", 0), &[], info));
    let audio = modulate_afsk(&encode(&frame), FS, 1200.0, 1200.0, 2200.0, 0.7, 0.0);
    let lead = (FS * 0.4) as usize;
    let mut out = Vec::with_capacity(audio.len() + lead * 2);
    let mut phase = 0.0f64;
    let shift = |n: usize| {
        let w = std::f64::consts::TAU * offset_hz * n as f64 / FS;
        Complex32::new(w.cos() as f32, w.sin() as f32)
    };
    for n in 0..lead {
        out.push(Complex32::new(phase.cos() as f32, phase.sin() as f32) * shift(n));
    }
    for (i, s) in audio.iter().enumerate() {
        phase += std::f64::consts::TAU * 3000.0 * *s as f64 / FS;
        out.push(Complex32::new(phase.cos() as f32, phase.sin() as f32) * shift(lead + i));
    }
    for n in 0..lead {
        out.push(
            Complex32::new(phase.cos() as f32, phase.sin() as f32) * shift(lead + audio.len() + n),
        );
    }
    out
}

#[test]
fn two_channels_decode_two_payloads() {
    let a = b"!4903.50N/07201.75W-CHANNEL ONE";
    let b = b">CHANNEL TWO status";
    let sa = signal(a, 0.0);
    let sb = signal(b, 120_000.0);
    let iq: Vec<Complex32> = sa
        .iter()
        .zip(sb.iter())
        .map(|(x, y)| (*x + *y) * 0.6)
        .collect();
    let cfg = DspConfig {
        channels: vec![
            ChannelConfig {
                id: 1,
                offset_hz: 0.0,
                ..ChannelConfig::default()
            },
            ChannelConfig {
                id: 2,
                offset_hz: 120_000.0,
                ..ChannelConfig::default()
            },
        ],
        ..DspConfig::default()
    };
    let audio = demodulate_channels(&iq, FS, &cfg);
    assert_eq!(audio.len(), 2);
    let mut decoded = Vec::new();
    for (id, samples) in &audio {
        let mut decoder = LiveDecoder::new(48_000.0, 0, false);
        let mut frames = Vec::new();
        for chunk in samples.chunks(4_800) {
            frames.extend(decoder.process(chunk));
        }
        frames.extend(decoder.flush());
        let payloads: Vec<Vec<u8>> = frames.into_iter().map(|f| f.ax25.info).collect();
        decoded.push((*id, payloads));
    }
    assert!(
        decoded[0].1.iter().any(|p| p.as_slice() == a),
        "CH1 payloads: {:?}",
        decoded[0]
            .1
            .iter()
            .map(|p| String::from_utf8_lossy(p))
            .collect::<Vec<_>>()
    );
    assert!(
        decoded[1].1.iter().any(|p| p.as_slice() == b),
        "CH2 payloads: {:?}",
        decoded[1]
            .1
            .iter()
            .map(|p| String::from_utf8_lossy(p))
            .collect::<Vec<_>>()
    );
}
