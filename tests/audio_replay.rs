//! The UI's "Hear burst" path: decoded frame times must map onto the audio
//! history ring, including after wrap-around, and the burst must be audible.

use num_complex::Complex32;
use sdrstudio::aprs::parse_ax25;
use sdrstudio::audio::{AUDIO_RATE, AudioHistory};
use sdrstudio::dsp::engine::{DspConfig, demodulate};
use wavecore::afsk::modulate_afsk;
use wavecore::ax25::{build_ui_frame, with_fcs};
use wavecore::live::LiveDecoder;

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

#[test]
fn history_wraps_and_clamps() {
    let mut h = AudioHistory::new(0.01, 1000.0); // 10 samples
    for i in 0..25 {
        h.push(&[i as f32]);
    }
    assert_eq!(h.written(), 25);
    let all = h.slice(0, 100);
    assert_eq!(all.len(), 10);
    assert_eq!(all, (15..25).map(|v| v as f32).collect::<Vec<_>>());
    let late = h.slice(23, 5);
    assert_eq!(late, vec![23.0, 24.0]);
}

#[test]
fn decoded_burst_maps_to_history_audio() {
    const FS: f64 = 2_048_000.0;
    let info = b"!4903.50N/07201.75W-Test replay";
    let frame = with_fcs(&build_ui_frame(("N0CALL", 9), ("APRS", 0), &[], info));
    let bits = encode(&frame);
    let afsk = modulate_afsk(&bits, FS, 1200.0, 1200.0, 2200.0, 0.7, 0.0);
    let lead = (FS * 0.3) as usize;
    let mut iq = Vec::new();
    let mut phase = 0.0f64;
    for _ in 0..lead {
        iq.push(Complex32::new(phase.cos() as f32, phase.sin() as f32));
    }
    for &s in &afsk {
        phase += std::f64::consts::TAU * 3000.0 * s as f64 / FS;
        iq.push(Complex32::new(phase.cos() as f32, phase.sin() as f32));
    }
    for _ in 0..lead {
        iq.push(Complex32::new(phase.cos() as f32, phase.sin() as f32));
    }
    let audio = demodulate(&iq, FS, &DspConfig::default());

    // Feed the same audio through the history and decoder, as the app does.
    let mut history = AudioHistory::new(60.0, AUDIO_RATE);
    history.push(&audio);
    let mut decoder = LiveDecoder::new(AUDIO_RATE, 0, false);
    let mut frames = Vec::new();
    for block in audio.chunks(4_800) {
        frames.extend(decoder.process(block));
    }
    frames.extend(decoder.flush());
    let frame = frames.first().expect("frame decodes");
    let start = (frame.time_s * AUDIO_RATE) as u64;
    let slice = history.around(start, 0.5, 0.1);
    let rms = (slice.iter().map(|s| s * s).sum::<f32>() / slice.len() as f32).sqrt();
    assert!(rms > 0.02, "replay slice is silent (rms {rms})");
    let packet = parse_ax25(&frame.ax25);
    let pos = packet.position.expect("APRS position");
    assert!((pos.lat - 49.0583).abs() < 0.001);
    assert!((pos.lon + 72.0292).abs() < 0.001);
}
