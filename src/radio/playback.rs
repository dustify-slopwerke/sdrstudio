//! IQ file playback.
//!
//! A recording made by [`crate::radio::recorder`] (or a raw IQ file with a
//! sidecar) is pushed into the same IQ ring the hardware backends feed, so
//! the DSP, decoders and UI need no special case.  Playback is paced at the
//! file's sample rate unless `realtime` is cleared (used by tests).
//!
//! Supported sample formats: interleaved little-endian `i16` (our recorder),
//! unsigned 8-bit centred at 127.5 (dsd-neo's fixtures) and little-endian
//! `f32`.  The sidecar is the JSON written beside the data file; without one,
//! the current radio settings and `i16le` are assumed.

use std::fs::File;
use std::io::{BufReader, Read};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::sync::mpsc::channel;
use std::time::{Duration, Instant};

use super::{
    BackendKind, DeviceDescriptor, IqRing, RadioCommand, RadioConfig, RadioSession, RadioStatus,
};
use anyhow::{Context, Result, bail};

/// How the samples are stored.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SampleFormat {
    I16Le,
    Cu8,
    F32Le,
}

impl SampleFormat {
    fn parse(value: &str) -> Option<Self> {
        match value.to_ascii_lowercase().as_str() {
            "i16le" | "s16le" | "i16" | "s16" => Some(Self::I16Le),
            "cu8" | "u8" | "cu8-iq" => Some(Self::Cu8),
            "f32le" | "f32" => Some(Self::F32Le),
            _ => None,
        }
    }

    /// Bytes per complex sample.
    fn bytes_per_pair(self) -> usize {
        match self {
            Self::I16Le => 4,
            Self::Cu8 => 2,
            Self::F32Le => 8,
        }
    }
}

/// What a playback file and its sidecar say.
#[derive(Clone, Debug)]
pub struct PlaybackInfo {
    pub path: PathBuf,
    pub sidecar: Option<PathBuf>,
    pub format: SampleFormat,
    pub sample_rate_hz: f64,
    pub center_frequency_hz: f64,
    /// UTC Unix time of the recording's first sample from `started_utc`.
    pub started_unix: Option<f64>,
    /// Size of the data file in complex samples.
    pub pairs: u64,
}

/// Playback pacing options.
#[derive(Clone, Copy, Debug)]
pub struct PlaybackOptions {
    /// Push at the file's own rate.  Clear to run as fast as the DSP drains.
    pub realtime: bool,
}

impl Default for PlaybackOptions {
    fn default() -> Self {
        Self { realtime: true }
    }
}

fn sidecar_path(path: &Path) -> PathBuf {
    let mut sidecar = path.to_path_buf();
    sidecar.set_extension("json");
    sidecar
}

/// Read the file's sidecar (if any) and size.
pub fn inspect(path: &Path, defaults: &RadioConfig) -> Result<PlaybackInfo> {
    let metadata =
        std::fs::metadata(path).with_context(|| format!("opening IQ file {}", path.display()))?;
    if !metadata.is_file() {
        bail!("{} is not a file", path.display());
    }
    let sidecar = sidecar_path(path);
    let mut format = SampleFormat::I16Le;
    let mut sample_rate_hz = defaults.sample_rate;
    let mut center_frequency_hz = defaults.center_hz;
    let mut started_unix = None;
    let mut has_sidecar = false;
    if sidecar.is_file() {
        has_sidecar = true;
        let text = std::fs::read_to_string(&sidecar)
            .with_context(|| format!("reading {}", sidecar.display()))?;
        let value: serde_json::Value = serde_json::from_str(&text)
            .with_context(|| format!("parsing {}", sidecar.display()))?;
        if let Some(name) = value.get("sample_format").and_then(|v| v.as_str())
            && let Some(parsed) = SampleFormat::parse(name)
        {
            format = parsed;
        }
        if let Some(rate) = value.get("sample_rate_hz").and_then(|v| v.as_f64())
            && rate > 0.0
        {
            sample_rate_hz = rate;
        }
        if let Some(center) = value.get("center_frequency_hz").and_then(|v| v.as_f64()) {
            center_frequency_hz = center;
        }
        if let Some(stamp) = value.get("started_utc").and_then(|v| v.as_str()) {
            started_unix = parse_started_utc(stamp);
        }
    }
    let pairs = metadata.len() / format.bytes_per_pair() as u64;
    Ok(PlaybackInfo {
        path: path.to_path_buf(),
        sidecar: has_sidecar.then_some(sidecar),
        format,
        sample_rate_hz,
        center_frequency_hz,
        started_unix,
        pairs,
    })
}

/// Parse the recorder's compact ISO-8601 `started_utc` stamp, e.g.
/// `20261225T101657.729Z`.
fn parse_started_utc(value: &str) -> Option<f64> {
    let text = value.trim();
    if let Ok(dt) = chrono::NaiveDateTime::parse_from_str(text, "%Y%m%dT%H%M%S%.fZ") {
        let utc = dt.and_utc();
        return Some(utc.timestamp() as f64 + utc.timestamp_subsec_micros() as f64 / 1e6);
    }
    if let Ok(dt) = chrono::DateTime::parse_from_rfc3339(text) {
        return Some(dt.timestamp() as f64 + dt.timestamp_subsec_micros() as f64 / 1e6);
    }
    None
}

/// Start feeding `path` into a new radio session.
pub fn start(path: &Path, config: &RadioConfig, options: PlaybackOptions) -> Result<RadioSession> {
    let info = inspect(path, config)?;
    let ring = IqRing::for_rate(info.sample_rate_hz);
    let status = Arc::new(RadioStatus::new());
    status
        .center_hz
        .store(info.center_frequency_hz.to_bits(), Ordering::Relaxed);
    status
        .sample_rate
        .store(info.sample_rate_hz.to_bits(), Ordering::Relaxed);
    status.set_started_unix(info.started_unix);
    let name = format!(
        "IQ file {}",
        info.path
            .file_name()
            .map(|name| name.to_string_lossy().into_owned())
            .unwrap_or_default()
    );
    *status.backend.lock() = Some(name.clone());
    let descriptor = DeviceDescriptor {
        backend: BackendKind::File,
        index: 0,
        name,
        serial: info.path.display().to_string(),
        tuner: 0,
        max_lna_state: 0,
    };
    let lease = super::acquire_device(&descriptor)?;

    let (cmd_tx, cmd_rx) = channel();
    let worker_status = status.clone();
    let mut producer = ring.producer;
    let worker_info = info.clone();
    let join = std::thread::Builder::new()
        .name("iq-playback".into())
        .spawn(move || {
            worker_status.streaming.store(true, Ordering::Relaxed);
            let result = run(
                &worker_info,
                &mut producer,
                &worker_status,
                &cmd_rx,
                options,
            );
            worker_status.streaming.store(false, Ordering::Relaxed);
            match result {
                Ok(true) => {
                    worker_status.finished.store(true, Ordering::Relaxed);
                }
                Ok(false) => {}
                Err(error) => worker_status.set_error(format!("IQ playback: {error:#}")),
            }
        })
        .map_err(|error| anyhow::anyhow!("failed to spawn IQ playback thread: {error}"))?;

    Ok(RadioSession {
        descriptor,
        status,
        consumer: ring.consumer,
        commands: cmd_tx,
        sample_rate: info.sample_rate_hz,
        join: Some(join),
        _lease: lease,
    })
}

fn run(
    info: &PlaybackInfo,
    producer: &mut rtrb::Producer<i16>,
    status: &RadioStatus,
    commands: &std::sync::mpsc::Receiver<RadioCommand>,
    options: PlaybackOptions,
) -> Result<bool> {
    let file =
        File::open(&info.path).with_context(|| format!("opening {}", info.path.display()))?;
    let mut reader = BufReader::with_capacity(1 << 18, file);
    let chunk_bytes = 1 << 17;
    let mut raw = vec![0u8; chunk_bytes];
    let mut samples: Vec<i16> = Vec::with_capacity(chunk_bytes / 2);
    let started = Instant::now();
    let mut pushed: u64 = 0;
    // Feed realtime playback in ~20 ms slices instead of whole file-read
    // chunks: a 48 kHz read chunk is ~0.68 s, which made the DSP/UI/decoder
    // update only about once a second while the scope and live decoder need
    // a steady stream of smaller blocks.
    let pace_pairs = ((info.sample_rate_hz * 0.020).round() as usize).max(1);
    let slice_i16 = (pace_pairs * 2).max(2);

    loop {
        while let Ok(command) = commands.try_recv() {
            if matches!(command, RadioCommand::Stop) {
                return Ok(false);
            }
        }
        let read = match reader.read(&mut raw) {
            Ok(0) => break,
            Ok(n) => n,
            Err(error) => return Err(error).context("reading IQ file"),
        };
        samples.clear();
        decode_samples(info.format, &raw[..read], &mut samples);
        let mut offset = 0;
        while offset < samples.len() {
            while let Ok(command) = commands.try_recv() {
                if matches!(command, RadioCommand::Stop) {
                    return Ok(false);
                }
            }
            let remaining = samples.len() - offset;
            let take = remaining.min(slice_i16);
            let Ok(mut chunk) = producer.write_chunk(take) else {
                std::thread::sleep(Duration::from_millis(1));
                continue;
            };
            let (first, second) = chunk.as_mut_slices();
            first.copy_from_slice(&samples[offset..offset + first.len()]);
            let second_at = offset + first.len();
            second.copy_from_slice(&samples[second_at..second_at + second.len()]);
            chunk.commit_all();
            offset += take;
            pushed += (take / 2) as u64;
            status.samples.store(pushed, Ordering::Relaxed);

            if options.realtime && info.sample_rate_hz > 0.0 {
                // Pace against wall time for the whole pushed sample count.
                // Sleep in short slices so Stop stays responsive while
                // still waiting until the chunk's real-time deadline (a
                // chunk can be much longer than 50 ms).
                let target = Duration::from_secs_f64(pushed as f64 / info.sample_rate_hz);
                loop {
                    let elapsed = started.elapsed();
                    if elapsed >= target {
                        break;
                    }
                    while let Ok(command) = commands.try_recv() {
                        if matches!(command, RadioCommand::Stop) {
                            return Ok(false);
                        }
                    }
                    let wait = (target - elapsed).min(Duration::from_millis(10));
                    std::thread::sleep(wait);
                }
            }
        }
        if commands
            .try_recv()
            .is_ok_and(|c| matches!(c, RadioCommand::Stop))
        {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Convert one block of raw file bytes to interleaved i16 samples.
fn decode_samples(format: SampleFormat, raw: &[u8], out: &mut Vec<i16>) {
    match format {
        SampleFormat::I16Le => {
            let (pairs, _) = raw.as_chunks::<2>();
            out.extend(pairs.iter().map(|pair| i16::from_le_bytes(*pair)));
        }
        SampleFormat::Cu8 => {
            out.extend(raw.iter().map(|&value| {
                ((f32::from(value) - 127.5) * 256.0)
                    .round()
                    .clamp(-32768.0, 32767.0) as i16
            }));
        }
        SampleFormat::F32Le => {
            let (values, _) = raw.as_chunks::<4>();
            out.extend(values.iter().map(|bytes| {
                let value = f32::from_le_bytes(*bytes);
                (value * 32768.0).round().clamp(-32768.0, 32767.0) as i16
            }));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;

    fn temp_dir(name: &str) -> PathBuf {
        let dir =
            std::env::temp_dir().join(format!("sdrstudio-playback-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("temp dir");
        dir
    }

    fn write_iq(dir: &Path, name: &str, samples: &[i16], rate: f64, center: f64) -> PathBuf {
        let path = dir.join(name);
        let mut file = File::create(&path).expect("data");
        for value in samples {
            file.write_all(&value.to_le_bytes()).expect("write");
        }
        let sidecar = sidecar_path(&path);
        std::fs::write(
            &sidecar,
            format!(
                "{{\"sample_format\":\"i16le\",\"sample_rate_hz\":{rate},\"center_frequency_hz\":{center}}}"
            ),
        )
        .expect("sidecar");
        path
    }

    #[test]
    fn sidecar_supplies_format_rate_and_center() {
        let dir = temp_dir("sidecar");
        let path = write_iq(&dir, "test.iq", &[1, 2, 3, 4], 1_024_000.0, 145_800_000.0);
        let info = inspect(&path, &RadioConfig::default()).expect("inspect");
        assert_eq!(info.format, SampleFormat::I16Le);
        assert_eq!(info.sample_rate_hz, 1_024_000.0);
        assert_eq!(info.center_frequency_hz, 145_800_000.0);
        assert_eq!(info.pairs, 2);
        assert!(info.sidecar.is_some());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn sidecar_started_utc_anchors_playback_timeline() {
        let dir = temp_dir("started-utc");
        let path = dir.join("timed.iq");
        std::fs::write(&path, [0u8; 16]).expect("write iq");
        std::fs::write(
            sidecar_path(&path),
            "{\"sample_format\":\"i16le\",\"sample_rate_hz\":4000000.0,\"center_frequency_hz\":145000000.0,\"started_utc\":\"20261225T101657.729Z\"}",
        )
        .expect("sidecar");
        let info = inspect(&path, &RadioConfig::default()).expect("inspect");
        let expected = parse_started_utc("20261225T101657.729Z").expect("parse stamp");
        let got = info.started_unix.expect("started_unix present");
        assert!((got - expected).abs() < 1e-6, "got {got}, want {expected}");
        let mut session = start(
            &path,
            &RadioConfig::default(),
            PlaybackOptions { realtime: false },
        )
        .expect("start playback");
        let anchored = session.status.started_unix().expect("status anchor");
        assert!((anchored - expected).abs() < 1e-6);
        session.stop();
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn missing_sidecar_uses_defaults_and_accepts_cu8() {
        let dir = temp_dir("defaults");
        let path = dir.join("raw.iq");
        std::fs::write(&path, [0u8, 255, 128, 127]).expect("write");
        let defaults = RadioConfig {
            sample_rate: 48_000.0,
            center_hz: 144_800_000.0,
            ..RadioConfig::default()
        };
        let info = inspect(&path, &defaults).expect("inspect");
        assert_eq!(info.format, SampleFormat::I16Le);
        assert_eq!(info.sample_rate_hz, 48_000.0);
        assert!(info.sidecar.is_none());

        let mut cu8 = Vec::new();
        decode_samples(SampleFormat::Cu8, &[0, 255, 128, 127], &mut cu8);
        assert_eq!(cu8, vec![-32640, 32640, 128, -128]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn realtime_playback_paces_chunks_longer_than_50ms() {
        let dir = temp_dir("realtime-pacing");
        // 0.25 s at 48 kHz: one read/write chunk is longer than 50 ms, which
        // the old 50 ms sleep cap played ~5x too fast.
        let pairs = 12_000usize;
        let samples = vec![0i16; pairs * 2];
        let path = write_iq(&dir, "pace.iq", &samples, 48_000.0, 14_230_000.0);
        let started = Instant::now();
        let mut session = start(
            &path,
            &RadioConfig::default(),
            PlaybackOptions { realtime: true },
        )
        .expect("start playback");
        let deadline = Instant::now() + Duration::from_secs(3);
        while !session.status.finished.load(Ordering::Relaxed) {
            assert!(Instant::now() < deadline, "playback did not finish");
            std::thread::sleep(Duration::from_millis(5));
        }
        let elapsed = started.elapsed();
        session.stop();
        assert!(
            elapsed >= Duration::from_millis(200),
            "realtime playback finished too fast: {elapsed:?}"
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn playback_pushes_the_file_samples() {
        let dir = temp_dir("samples");
        let expected: Vec<i16> = (0..64).map(|i| (i as i16) * 300 - 9_000).collect();
        let path = write_iq(&dir, "feed.iq", &expected, 1_920_000.0, 144_800_000.0);
        let mut session = start(
            &path,
            &RadioConfig::default(),
            PlaybackOptions { realtime: false },
        )
        .expect("start playback");
        let mut consumer = session.take_consumer();
        let deadline = Instant::now() + Duration::from_secs(5);
        while session.status.samples.load(Ordering::Relaxed) < expected.len() as u64 / 2 {
            assert!(Instant::now() < deadline, "playback timed out");
            std::thread::sleep(Duration::from_millis(2));
        }
        session.stop();
        let mut got = Vec::new();
        while got.len() < expected.len() {
            let Ok(chunk) = consumer.read_chunk(1) else {
                break;
            };
            let value = *chunk.as_slices().0.first().expect("sample");
            chunk.commit_all();
            got.push(value);
        }
        assert_eq!(got, expected);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
