//! Port of a synthetic JS8 slot through the real decode thread: the emitted
//! packet must carry typed reception metadata with the slot-start UTC time
//! (not the decode-completion time) for PSK Reporter.

use std::sync::atomic::AtomicU64;
use std::sync::{Arc, mpsc};
use std::time::Duration;

use sdrstudio::decode::{DecodeConfig, DecodeMode, spawn};
use sdrstudio::dsp::SnrHistory;
use sdrstudio::dsp::engine::AudioBlock;

#[test]
fn js8_packet_carries_spot_with_slot_start_unix() {
    let anchor = 1_700_000_010.0f64; // divisible by the 15 s JS8 slot
    let tones = wavecore::js8::encode_js8_tones("K1ABC-W9XYZ+", 0).expect("encode JS8");
    let fs = 48_000.0f64;
    let mut audio = vec![0.0f32; (15.0 * fs) as usize];
    let start = (0.5 * fs) as usize;
    let sps = (0.16 * fs).round() as usize;
    let mut phase = 0.0f64;
    for (k, &tone) in tones.iter().enumerate() {
        let freq = 1500.0 + tone as f64 * 6.25;
        let step = 2.0 * std::f64::consts::PI * freq / fs;
        for i in 0..sps {
            phase += step;
            let idx = start + k * sps + i;
            if idx < audio.len() {
                audio[idx] = (phase.sin() * 0.4) as f32;
            }
        }
    }

    let (audio_tx, audio_rx) = mpsc::channel();
    let (event_tx, event_rx) = mpsc::channel();
    let snr = Arc::new(parking_lot::Mutex::new(SnrHistory::new(64)));
    let mut handle = spawn(
        audio_rx,
        event_tx,
        DecodeConfig {
            mode: DecodeMode::Js8,
            ..Default::default()
        },
        snr,
        3,
        Arc::new(AtomicU64::new(1)),
        Arc::new(AtomicU64::new(anchor.to_bits())),
        None,
    );
    for (index, chunk) in audio.chunks(4_800).enumerate() {
        audio_tx
            .send(AudioBlock {
                channel_id: 3,
                start_sample: (index * 4_800) as u64,
                samples: chunk.to_vec(),
                center_hz: 14_074_000.0,
                offset_hz: 0.0,
            })
            .expect("audio queue");
    }
    let deadline = std::time::Instant::now() + Duration::from_secs(15);
    let packet = loop {
        let remaining = deadline.saturating_duration_since(std::time::Instant::now());
        let packet = event_rx
            .recv_timeout(remaining)
            .expect("decoded JS8 packet");
        if packet.spot.is_some() {
            break packet;
        }
    };
    handle.stop();
    assert_eq!(packet.mode, DecodeMode::Js8);
    assert_eq!(packet.channel_id, 3);
    assert_eq!(packet.frequency_hz(), 14_074_000.0);
    let spot = packet.spot.as_ref().expect("spot metadata");
    assert_eq!(spot.mode, "JS8");
    assert!(!spot.callsign.is_empty());
    assert_eq!(spot.transmission_unix, anchor);
    assert!(spot.audio_freq_hz > 0.0);
}
