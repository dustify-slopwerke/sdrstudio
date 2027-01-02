//! Simultaneous multi-radio receive: two independent file-backed radios run
//! their own IQ ring, DSP thread and decoder concurrently, each tagging its
//! packets with the owning radio/channel source snapshot.

use std::io::Write;
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::sync_channel;
use std::time::{Duration, Instant};

use num_complex::Complex32;
use parking_lot::{Mutex, RwLock};
use sdrstudio::audio::MonitorBus;
use sdrstudio::decode::{
    DecodeConfig, DecodeEvent, DecodeMode, DecodeSourceBase, EventSink,
};
use sdrstudio::dsp::engine::{ChannelConfig, ChannelSinks, DspConfig, DspSinks};
use sdrstudio::dsp::{self, ChannelMetrics, SnrHistory, SpectrumSnapshot, WaterfallStore};
use sdrstudio::monitor_mixer::MonitorMixer;
use sdrstudio::radio::playback::{self, PlaybackOptions};
use sdrstudio::radio::RadioConfig;
use wavecore::afsk::modulate_afsk;
use wavecore::ax25::{build_ui_frame, with_fcs};

const FS: f64 = 480_000.0;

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

fn frame_to_iq(info: &[u8]) -> Vec<Complex32> {
    let frame = build_ui_frame(("N0CALL", 9), ("APRS", 0), &[], info);
    let bits = encode_hdlc(&with_fcs(&frame));
    let audio = modulate_afsk(&bits, FS, 1200.0, 1200.0, 2200.0, 0.7, 0.0);
    let lead = (FS * 0.25) as usize;
    let tail = (FS * 0.25) as usize;
    let deviation = 3_000.0;
    let mut out = Vec::with_capacity(audio.len() + lead + tail);
    let mut phase = 0.0f64;
    for _ in 0..lead {
        out.push(Complex32::new(phase.cos() as f32, phase.sin() as f32));
    }
    for &sample in &audio {
        phase += std::f64::consts::TAU * deviation * sample as f64 / FS;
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

fn write_recording(iq: &[Complex32], tag: &str, center_hz: f64) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "sdrstudio-multi-radio-{tag}-{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("temp dir");
    let path = dir.join("capture.iq");
    let mut file = std::fs::File::create(&path).expect("create iq");
    for sample in iq {
        let i = (sample.re * 32767.0).round().clamp(-32768.0, 32767.0) as i16;
        let q = (sample.im * 32767.0).round().clamp(-32768.0, 32767.0) as i16;
        file.write_all(&i.to_le_bytes()).expect("write");
        file.write_all(&q.to_le_bytes()).expect("write");
    }
    let sidecar = path.with_extension("json");
    std::fs::write(
        &sidecar,
        format!(
            "{{\"format\":\"sdrstudio-iq\",\"sample_format\":\"i16le\",\
             \"sample_rate_hz\":{FS},\"center_frequency_hz\":{center_hz}}}"
        ),
    )
    .expect("sidecar");
    path
}

#[test]
fn two_file_radios_decode_concurrently_with_source_tags() {
    let payload_a = b"!4903.50N/07201.75W-RADIO ONE";
    let payload_b = b">RADIO TWO status";
    let path_a = write_recording(&frame_to_iq(payload_a), "a", 144_800_000.0);
    let path_b = write_recording(&frame_to_iq(payload_b), "b", 433_920_000.0);

    let (monitor_bus, bus_consumer) = MonitorBus::new(96_000);
    let monitor_bus = Arc::new(RwLock::new(monitor_bus));
    let mixer = MonitorMixer::new(
        monitor_bus.clone(),
        Arc::new(AtomicBool::new(false)),
        Arc::new(AtomicBool::new(false)),
        Arc::new(AtomicU64::new(0)),
    );
    let (events_tx, events_rx) = std::sync::mpsc::channel::<DecodeEvent>();

    // Two independent radio pipelines writing to one mixer and event stream.
    let mut radios = Vec::new();
    for (path, radio_id, label, bit, uid) in [
        (&path_a, 1u32, "RSP-A", 1u32, 101u64),
        (&path_b, 2u32, "RTL-B", 2u32, 102u64),
    ] {
        let mut session = playback::start(
            path,
            &RadioConfig::default(),
            PlaybackOptions { realtime: false },
        )
        .expect("start playback");
        let consumer = session.take_consumer();
        let center = session.status.center();
        let spectrum = Arc::new(Mutex::new(SpectrumSnapshot::default()));
        let waterfall = Arc::new(Mutex::new(WaterfallStore::new(1024, 512)));
        let (audio_tx, audio_rx) = sync_channel(32);
        let history = Arc::new(Mutex::new(sdrstudio::audio::AudioHistory::new(
            60.0,
            sdrstudio::audio::AUDIO_RATE,
        )));
        let snr_history = Arc::new(Mutex::new(SnrHistory::new(1_800)));
        let channel_sinks = Arc::new(Mutex::new(vec![ChannelSinks {
            id: bit,
            metrics: Arc::new(ChannelMetrics::default()),
            audio_tx,
            iq_tx: None,
            history,
            stereo_history: None,
            snr_history: snr_history.clone(),
            generation: dsp::engine::next_channel_generation(),
        }]));
        let config = DspConfig {
            channels: vec![ChannelConfig {
                id: bit,
                offset_hz: 0.0,
                bandwidth_hz: 12_500.0,
                audio_filter_hz: 4_500.0,
                monitor_squelch: false,
                ..ChannelConfig::default()
            }],
            center_hz: center,
            ..DspConfig::default()
        };
        let sinks = DspSinks {
            spectrum,
            waterfall,
            channels: channel_sinks,
            monitor: monitor_bus.clone(),
            monitor_enabled: Arc::new(AtomicBool::new(false)),
            monitor_paused: Arc::new(AtomicBool::new(false)),
            monitor_mask: Arc::new(AtomicU64::new(0)),
            voice_audio: Arc::new(Mutex::new(Default::default())),
            hifi_audio: None,
            mixer_feed: Some(mixer.register_feed()),
            display_active: None,
            recorder: Arc::new(Mutex::new(sdrstudio::radio::RecorderControl::default())),
        };
        let dsp_handle = dsp::spawn(consumer, session.status.clone(), sinks, config);
        let sink = EventSink::Tagged {
            tx: events_tx.clone(),
            base: DecodeSourceBase {
                radio_id,
                radio_label: label.to_owned(),
                channel_uid: uid,
                playback: true,
            },
        };
        let decoder = sdrstudio::decode::spawn(
            audio_rx,
            sink,
            DecodeConfig {
                mode: DecodeMode::Ax25_1200,
                aplus: true,
                ..DecodeConfig::default()
            },
            snr_history,
            bit,
            Arc::new(AtomicU64::new(1)),
            Arc::new(AtomicU64::new(f64::NAN.to_bits())),
            None,
        );
        radios.push((session, dsp_handle, decoder));
    }

    let mut decoded_a = false;
    let mut decoded_b = false;
    let deadline = Instant::now() + Duration::from_secs(15);
    while Instant::now() < deadline && !(decoded_a && decoded_b) {
        match events_rx.recv_timeout(Duration::from_millis(50)) {
            Ok(event) => {
                let source = event.source.expect("tagged source snapshot");
                assert!(source.playback, "file playback radios are tagged playback");
                assert!(
                    (source.center_hz - event.packet.center_hz).abs() < 1e-6,
                    "source snapshot carries captured centre"
                );
                match source.radio_id {
                    1 => {
                        assert_eq!(source.radio_label, "RSP-A");
                        assert_eq!(source.channel_uid, 101);
                        assert_eq!(source.channel_bit, 1);
                        assert!(
                            event.packet.payload.contains("RADIO ONE"),
                            "payload: {}",
                            event.packet.payload
                        );
                        decoded_a = true;
                    }
                    2 => {
                        assert_eq!(source.radio_label, "RTL-B");
                        assert_eq!(source.channel_uid, 102);
                        assert_eq!(source.channel_bit, 2);
                        assert!(
                            event.packet.payload.contains("RADIO TWO"),
                            "payload: {}",
                            event.packet.payload
                        );
                        decoded_b = true;
                    }
                    other => panic!("unexpected radio id {other}"),
                }
            }
            Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {}
            Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => break,
        }
    }
    assert!(decoded_a, "radio A payload decoded");
    assert!(decoded_b, "radio B payload decoded");

    // Stopping one radio does not disturb the other's pipeline ownership.
    let (mut session_a, mut dsp_a, mut decoder_a) = radios.remove(0);
    session_a.stop();
    dsp_a.stop();
    decoder_a.stop();
    let (session_b, dsp_b, decoder_b) = &radios[0];
    assert!(
        session_b.status.streaming.load(Ordering::Relaxed)
            || session_b.status.finished.load(Ordering::Relaxed),
        "radio B session remains intact"
    );
    let _ = (dsp_b, decoder_b);
    drop(bus_consumer);
    drop(mixer);
}
