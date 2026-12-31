//! End-to-end IQ file playback: a synthetic FM-IQ recording carrying an
//! AX.25/APRS frame is written to disk, replayed through the radio session's
//! ring, demodulated by the real DSP chain and decoded back to the payload.

use std::io::Write;
use std::path::PathBuf;
use std::time::{Duration, Instant};

use num_complex::Complex32;
use sdrstudio::dsp::engine::{DspConfig, demodulate};
use sdrstudio::radio::playback::{self, PlaybackOptions};
use sdrstudio::radio::{RadioConfig, ring::read_iq_complex};
use wavecore::afsk::modulate_afsk;
use wavecore::ax25::{build_ui_frame, with_fcs};
use wavecore::live::LiveDecoder;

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

fn write_recording(iq: &[Complex32], tag: &str) -> (PathBuf, PathBuf) {
    let dir = std::env::temp_dir().join(format!(
        "sdrstudio-playback-e2e-{tag}-{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("temp dir");
    let path = dir.join("aprs.iq");
    let mut file = std::fs::File::create(&path).expect("create iq");
    for sample in iq {
        let i = (sample.re * 32767.0).round().clamp(-32768.0, 32767.0) as i16;
        let q = (sample.im * 32767.0).round().clamp(-32768.0, 32767.0) as i16;
        file.write_all(&i.to_le_bytes()).expect("write");
        file.write_all(&q.to_le_bytes()).expect("write");
    }
    let sidecar = dir.join("aprs.json");
    std::fs::write(
        &sidecar,
        format!(
            "{{\"format\":\"sdrstudio-iq\",\"sample_format\":\"i16le\",\
             \"sample_rate_hz\":{FS},\"center_frequency_hz\":144800000.0}}"
        ),
    )
    .expect("sidecar");
    (dir, path)
}

#[test]
fn recorded_iq_replays_through_the_decoder() {
    let info = b"!4903.50N/07201.75W-Playback test";
    let source = frame_to_iq(info);
    let (dir, path) = write_recording(&source, "decoder");

    let mut session = playback::start(
        &path,
        &RadioConfig::default(),
        PlaybackOptions { realtime: false },
    )
    .expect("start playback");
    assert_eq!(session.sample_rate, FS);
    let mut consumer = session.take_consumer();

    // Read while the worker pushes; the ring is smaller than this recording.
    let mut iq = Vec::with_capacity(source.len());
    let mut chunk = Vec::new();
    let deadline = Instant::now() + Duration::from_secs(10);
    loop {
        let got = read_iq_complex(&mut consumer, &mut chunk, 65_536);
        iq.extend_from_slice(&chunk[..got]);
        let pushed = session
            .status
            .samples
            .load(std::sync::atomic::Ordering::Relaxed);
        if iq.len() >= source.len() && got == 0 {
            break;
        }
        if iq.len() >= source.len() && pushed >= source.len() as u64 {
            break;
        }
        if Instant::now() >= deadline {
            panic!(
                "playback stalled at {} of {} samples (pushed {}, streaming {}, error {:?})",
                iq.len(),
                source.len(),
                pushed,
                session
                    .status
                    .streaming
                    .load(std::sync::atomic::Ordering::Relaxed),
                session.status.take_error(),
            );
        }
        if got == 0 {
            std::thread::sleep(Duration::from_millis(2));
        }
    }
    session.stop();
    assert!(
        iq.len() >= source.len(),
        "read {} of {} samples",
        iq.len(),
        source.len()
    );

    let audio = demodulate(&iq[..source.len()], FS, &DspConfig::default());
    let rms = (audio.iter().map(|s| s * s).sum::<f32>() / audio.len().max(1) as f32).sqrt();
    assert!(rms > 0.01, "demodulated audio is silent (rms {rms})");

    let mut decoder = LiveDecoder::new(48_000.0, 0, false);
    let mut frames = Vec::new();
    for block in audio.chunks(4_800) {
        frames.extend(decoder.process(block));
    }
    frames.extend(decoder.flush());
    assert!(
        frames.iter().any(|frame| frame.ax25.info == info),
        "playback did not decode the frame; got {:?}",
        frames
            .iter()
            .map(|frame| String::from_utf8_lossy(&frame.ax25.info).into_owned())
            .collect::<Vec<_>>()
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn rsp_probe_replays_a_recording_headlessly() {
    let info = b"!4903.50N/07201.75W-Headless playback";
    let source = frame_to_iq(info);
    let (dir, path) = write_recording(&source, "headless");
    let output = std::process::Command::new(env!("CARGO_BIN_EXE_rsp-probe"))
        .args(["--play", path.to_str().expect("path"), "--seconds", "10"])
        .output()
        .expect("run rsp-probe");
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(output.status.success(), "rsp-probe failed: {stderr}");
    assert!(
        stdout.contains("Headless playback"),
        "no packet decoded from the recording:\n{stdout}\n{stderr}"
    );
    let json_output = std::process::Command::new(env!("CARGO_BIN_EXE_rsp-probe"))
        .args([
            "--play",
            path.to_str().expect("path"),
            "--seconds",
            "10",
            "--json",
        ])
        .output()
        .expect("run rsp-probe --json");
    assert!(json_output.status.success());
    let json_stdout = String::from_utf8_lossy(&json_output.stdout);
    let mut saw_packet = false;
    let mut saw_done = false;
    for line in json_stdout.lines() {
        let value: serde_json::Value =
            serde_json::from_str(line).unwrap_or_else(|e| panic!("non-JSON line {line:?}: {e}"));
        if value["summary"]
            .as_str()
            .is_some_and(|summary| summary.contains("Headless playback"))
        {
            saw_packet = true;
            assert_eq!(value["source"], "N0CALL-9");
            assert_eq!(value["aprs"]["kind"], "Position");
        }
        if value["done"] == true {
            saw_done = true;
            assert!(value["packets"].as_u64().unwrap() >= 1);
        }
    }
    assert!(saw_packet, "no packet JSON in:\n{json_stdout}");
    assert!(saw_done, "no done JSON in:\n{json_stdout}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn rsp_probe_decodes_wfm_stereo_and_rds_from_recording() {
    use sdrstudio::rds::{OFFSET_A, OFFSET_B, OFFSET_C, OFFSET_D, RdsGroup, encode_block};

    const RATE: f64 = 480_000.0;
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
        for (data, offset) in [
            (group.pi, OFFSET_A),
            (group.block_b, OFFSET_B),
            (group.block_c, OFFSET_C),
            (group.block_d, OFFSET_D),
        ] {
            let word = encode_block(data, offset);
            for bit in (0..26).rev() {
                data_bits.push(((word >> bit) & 1) as u8);
            }
        }
    }
    let mut prev = 0u8;
    let mut chips = Vec::new();
    for bit in data_bits {
        prev ^= bit;
        if prev == 1 {
            chips.extend_from_slice(&[1.0f32, -1.0]);
        } else {
            chips.extend_from_slice(&[-1.0f32, 1.0]);
        }
    }
    const OFFSET_HZ: f64 = 90_000.0;
    let n = (RATE * 0.32) as usize;
    let mut iq = Vec::with_capacity(n);
    let mut phase = 0.0f64;
    for i in 0..n {
        let t = i as f64 / RATE;
        let l = 0.30 * (std::f64::consts::TAU * 1_000.0 * t).sin();
        let r = 0.20 * (std::f64::consts::TAU * 400.0 * t + 0.3).sin();
        let pilot = 0.10 * (std::f64::consts::TAU * 19_000.0 * t).cos();
        let sub = (std::f64::consts::TAU * 38_000.0 * t).cos();
        let chip = ((t - 0.03).max(0.0) * 2_375.0) as usize;
        let chip_value = chips.get(chip).copied().unwrap_or(0.0);
        let rds = 0.12 * chip_value as f64 * (std::f64::consts::TAU * 57_000.0 * t).cos();
        let mpx = 0.8 * ((l + r) + (l - r) * sub) + pilot + rds;
        phase += std::f64::consts::TAU * 75_000.0 * mpx / RATE;
        let center = std::f64::consts::TAU * OFFSET_HZ * t;
        let shifted = Complex32::new(phase.cos() as f32, phase.sin() as f32)
            * Complex32::new(center.cos() as f32, center.sin() as f32);
        iq.push(shifted);
    }
    let (dir, path) = write_recording(&iq, "wfm-headless");
    let wav_path = dir.join("wfm.wav");
    let output = std::process::Command::new(env!("CARGO_BIN_EXE_rsp-probe"))
        .args([
            "--play",
            path.to_str().expect("path"),
            "--seconds",
            "10",
            "--mode",
            "wfm",
            "--offset-hz",
            "90000",
            "--json",
            "--wav",
            wav_path.to_str().expect("wav path"),
        ])
        .output()
        .expect("run rsp-probe wfm");
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(output.status.success(), "rsp-probe failed: {stderr}");
    assert!(
        stdout.contains("\"rds_final\"") && stdout.contains("C586"),
        "no RDS metadata in output:\n{stdout}\n{stderr}"
    );
    assert!(stdout.contains("\"ps\":\"TE\""), "PS missing:\n{stdout}");
    assert!(
        stdout.contains("\"summary\""),
        "RDS summary missing:\n{stdout}"
    );
    assert!(
        stdout.contains("\"force_mono\":false"),
        "force_mono status missing:\n{stdout}"
    );
    assert!(
        stdout.contains("\"stereo_locked\":")
            && stdout.contains("\"rds_groups\":")
            && stdout.contains("\"rds_corrected_groups\":"),
        "final WFM status fields missing:\n{stdout}"
    );
    assert!(
        stdout.contains("\"mode\":\"WFM broadcast (stereo/RDS)\""),
        "WFM mode missing:\n{stdout}"
    );
    let mut reader = hound::WavReader::open(&wav_path).expect("open wfm wav");
    assert_eq!(reader.spec().channels, 2);
    let samples: Vec<i16> = reader.samples::<i16>().map(|s| s.unwrap()).collect();
    let skip = 4_800usize; // skip resampler/pilot startup (0.1 s)
    let frames = 9_600usize;
    let tone_amp = |channel: usize, freq: f64| -> f64 {
        let (mut s, mut c) = (0.0f64, 0.0f64);
        for i in 0..frames {
            let idx = (skip + i) * 2 + channel;
            let x = samples[idx] as f64 / 32768.0;
            let w = std::f64::consts::TAU * freq * i as f64 / 48_000.0;
            s += x * w.sin();
            c += x * w.cos();
        }
        2.0 * (s * s + c * c).sqrt() / frames as f64
    };
    let l_1k = tone_amp(0, 1_000.0);
    let l_400 = tone_amp(0, 400.0);
    let r_1k = tone_amp(1, 1_000.0);
    let r_400 = tone_amp(1, 400.0);
    assert!(l_1k > 0.01, "left 1 kHz missing: {l_1k:.4}");
    assert!(r_400 > 0.006, "right 400 Hz missing: {r_400:.4}");
    assert!(l_400 < l_1k * 0.4, "left leaks right: {l_400:.4}/{l_1k:.4}");
    assert!(r_1k < r_400 * 0.4, "right leaks left: {r_1k:.4}/{r_400:.4}");

    // --force-mono must write identical L/R channels despite the pilot.
    let mono_wav = dir.join("wfm-mono.wav");
    let output = std::process::Command::new(env!("CARGO_BIN_EXE_rsp-probe"))
        .args([
            "--play",
            path.to_str().expect("path"),
            "--seconds",
            "10",
            "--mode",
            "wfm",
            "--offset-hz",
            "90000",
            "--force-mono",
            "--json",
            "--wav",
            mono_wav.to_str().expect("mono wav path"),
        ])
        .output()
        .expect("run rsp-probe wfm mono");
    assert!(
        output.status.success(),
        "rsp-probe --force-mono failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    assert!(
        String::from_utf8_lossy(&output.stdout).contains("\"force_mono\":true"),
        "force_mono JSON flag missing"
    );
    let mut reader = hound::WavReader::open(&mono_wav).expect("open mono wav");
    assert_eq!(reader.spec().channels, 2);
    let mono: Vec<i16> = reader.samples::<i16>().map(|s| s.unwrap()).collect();
    let max_diff = mono
        .chunks_exact(2)
        .map(|pair| (pair[0] as i32 - pair[1] as i32).abs())
        .max()
        .unwrap_or(0);
    assert!(max_diff <= 1, "force-mono channels differ by {max_diff}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[cfg(unix)]
#[test]
fn rsp_probe_stops_cleanly_on_sigterm() {
    let iq = vec![Complex32::new(0.0, 0.0); (FS * 2.0) as usize];
    let (dir, path) = write_recording(&iq, "sigterm");
    let child = std::process::Command::new(env!("CARGO_BIN_EXE_rsp-probe"))
        .args([
            "--play",
            path.to_str().expect("path"),
            "--mode",
            "wfm",
            "--json",
        ])
        .stdout(std::process::Stdio::piped())
        .stderr(std::process::Stdio::piped())
        .spawn()
        .expect("spawn rsp-probe");
    std::thread::sleep(Duration::from_millis(150));
    unsafe {
        libc::kill(child.id() as libc::pid_t, libc::SIGTERM);
    }
    let started = Instant::now();
    let output = child.wait_with_output().expect("wait rsp-probe");
    assert!(
        output.status.success(),
        "rsp-probe did not exit cleanly on SIGTERM: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    assert!(
        started.elapsed() < Duration::from_secs(2),
        "rsp-probe ignored SIGTERM for {:?}",
        started.elapsed()
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains("\"done\":true"),
        "missing done JSON after SIGTERM:\n{stdout}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn rsp_probe_renders_am_voice_audio_to_mono_wav() {
    const RATE: f64 = 480_000.0;
    let n = (RATE * 0.25) as usize;
    let iq: Vec<Complex32> = (0..n)
        .map(|i| {
            let t = i as f64 / RATE;
            let envelope = 1.0 + 0.6 * (std::f64::consts::TAU * 1_000.0 * t).sin();
            Complex32::new(envelope as f32, 0.0)
        })
        .collect();
    let (dir, path) = write_recording(&iq, "am-headless");
    let wav_path = dir.join("am.wav");
    let output = std::process::Command::new(env!("CARGO_BIN_EXE_rsp-probe"))
        .args([
            "--play",
            path.to_str().expect("path"),
            "--seconds",
            "10",
            "--mode",
            "AM",
            "--json",
            "--wav",
            wav_path.to_str().expect("wav path"),
        ])
        .output()
        .expect("run rsp-probe am");
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(output.status.success(), "rsp-probe failed: {stderr}");
    assert!(
        stdout.contains("\"done\":true"),
        "missing done JSON:\n{stdout}"
    );
    assert!(
        stdout.contains("\"mode\":\"AM voice\"") && stdout.contains("\"am_detector\":true"),
        "AM mode/detector missing:\n{stdout}"
    );
    let mut reader = hound::WavReader::open(&wav_path).expect("open am wav");
    assert_eq!(reader.spec().channels, 1);
    assert!(
        reader.len() > 4_000,
        "AM WAV was too short: {}",
        reader.len()
    );
    let peak = reader
        .samples::<i16>()
        .map(|s| s.expect("sample").unsigned_abs())
        .max()
        .unwrap_or(0);
    assert!(peak > 1_000, "AM WAV is silent (peak {peak})");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn rsp_probe_rejects_unknown_mode_before_opening_hardware() {
    let output = std::process::Command::new(env!("CARGO_BIN_EXE_rsp-probe"))
        .args(["--mode", "bogus", "--seconds", "1"])
        .output()
        .expect("run rsp-probe");
    assert!(!output.status.success());
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(stderr.contains("unknown --mode"), "{stderr}");
}

#[test]
fn rsp_probe_renders_nfm_voice_audio_to_mono_wav() {
    const RATE: f64 = 480_000.0;
    let n = (RATE * 0.25) as usize;
    let mut phase = 0.0f64;
    let iq: Vec<Complex32> = (0..n)
        .map(|i| {
            let t = i as f64 / RATE;
            let mod_tone = (std::f64::consts::TAU * 1_000.0 * t).sin();
            phase += std::f64::consts::TAU * 3_000.0 * mod_tone / RATE;
            Complex32::new(phase.cos() as f32, phase.sin() as f32)
        })
        .collect();
    let (dir, path) = write_recording(&iq, "nfm-headless");
    let wav_path = dir.join("nfm.wav");
    let output = std::process::Command::new(env!("CARGO_BIN_EXE_rsp-probe"))
        .args([
            "--play",
            path.to_str().expect("path"),
            "--seconds",
            "10",
            "--mode",
            "NFM",
            "--json",
            "--wav",
            wav_path.to_str().expect("wav path"),
        ])
        .output()
        .expect("run rsp-probe nfm");
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(output.status.success(), "rsp-probe failed: {stderr}");
    assert!(
        stdout.contains("\"mode\":\"NFM voice\"") && stdout.contains("\"am_detector\":false"),
        "NFM mode missing:\n{stdout}"
    );
    let mut reader = hound::WavReader::open(&wav_path).expect("open nfm wav");
    assert_eq!(reader.spec().channels, 1);
    let peak = reader
        .samples::<i16>()
        .map(|s| s.expect("sample").unsigned_abs())
        .max()
        .unwrap_or(0);
    assert!(peak > 500, "NFM WAV is silent (peak {peak})");
    let _ = std::fs::remove_dir_all(&dir);
}
