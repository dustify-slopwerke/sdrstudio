//! Synthetic DSP benchmark: demodulate N channels from 10 MS/s IQ.
use num_complex::Complex32;
use sdrstudio::dsp::engine::{ChannelConfig, DspConfig, demodulate_channels};
use std::time::Instant;

fn main() {
    let rate = 10_000_000.0;
    let seconds = 2.0;
    let n = (rate * seconds) as usize;
    let mut state = 0x1234_5678u32;
    let mut iq = Vec::with_capacity(n);
    for _ in 0..n {
        state = state.wrapping_mul(1664525).wrapping_add(1013904223);
        let i = (state >> 8) as f32 / (1 << 24) as f32 - 0.5;
        state = state.wrapping_mul(1664525).wrapping_add(1013904223);
        let q = (state >> 8) as f32 / (1 << 24) as f32 - 0.5;
        iq.push(Complex32::new(i * 0.01, q * 0.01));
    }
    for channels in [1usize, 2] {
        let mut list = Vec::new();
        for c in 0..channels {
            let offset = if c == 0 { 0.0 } else { 150_000.0 };
            list.push(ChannelConfig {
                id: (c + 1) as u32,
                offset_hz: offset,
                ..ChannelConfig::default()
            });
        }
        let cfg = DspConfig {
            channels: list,
            ..DspConfig::default()
        };
        let start = Instant::now();
        let audio = demodulate_channels(&iq, rate, &cfg);
        let elapsed = start.elapsed().as_secs_f64();
        println!(
            "{channels} channel(s): {elapsed:.3} s for {seconds}s IQ ({:.1}x realtime), audio {} samples",
            seconds / elapsed,
            audio.iter().map(|a| a.1.len()).sum::<usize>()
        );
    }
}
