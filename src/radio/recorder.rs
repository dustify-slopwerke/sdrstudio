//! Raw IQ recording.
//!
//! The DSP thread already reads the hardware IQ ring; while a recording is
//! armed it also writes those samples to a raw little-endian interleaved
//! 16-bit file, next to a small JSON sidecar carrying the sample rate and
//! centre frequency.  The format matches what the SDR tools and our own
//! `rsp-probe`/offline tests expect, so a capture can be replayed without
//! any vendor API.

use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};

use num_complex::Complex32;
use serde::Serialize;

/// Sample format written by [`IqRecorder`].
pub const SAMPLE_FORMAT: &str = "i16le";

#[derive(Serialize)]
struct Sidecar<'a> {
    format: &'a str,
    sample_format: &'a str,
    iq_order: &'a str,
    data_file: String,
    sample_rate_hz: f64,
    center_frequency_hz: f64,
    started_utc: String,
}

/// An open IQ recording.
pub struct IqRecorder {
    writer: BufWriter<File>,
    /// Raw sample file.
    pub path: PathBuf,
    /// JSON metadata written alongside it.
    pub sidecar: PathBuf,
    /// Complex samples written so far.
    pub samples: u64,
    error: Option<String>,
}

impl IqRecorder {
    /// Create a recording in `dir`, returning it after the sidecar is written.
    pub fn create(dir: &Path, sample_rate: f64, center_hz: f64) -> std::io::Result<Self> {
        std::fs::create_dir_all(dir)?;
        let stamp = chrono::Utc::now().format("%Y%m%dT%H%M%S%.3fZ").to_string();
        let mut path = dir.join(format!("iq-{stamp}.iq"));
        let mut suffix = 2u32;
        while path.exists() || path.with_extension("json").exists() {
            path = dir.join(format!("iq-{stamp}-{suffix}.iq"));
            suffix += 1;
        }
        let sidecar = path.with_extension("json");
        let writer = BufWriter::new(File::create(&path)?);
        let metadata = Sidecar {
            format: "sdrstudio-iq",
            sample_format: SAMPLE_FORMAT,
            iq_order: "IQ",
            data_file: path
                .file_name()
                .map(|name| name.to_string_lossy().into_owned())
                .unwrap_or_default(),
            sample_rate_hz: sample_rate,
            center_frequency_hz: center_hz,
            started_utc: stamp,
        };
        let json = serde_json::to_vec_pretty(&metadata)?;
        let tmp = sidecar.with_extension("json.tmp");
        std::fs::write(&tmp, &json)?;
        std::fs::rename(&tmp, &sidecar)?;
        Ok(Self {
            writer,
            path,
            sidecar,
            samples: 0,
            error: None,
        })
    }

    /// Append one block of complex IQ (values in ±1).
    pub fn write(&mut self, iq: &[Complex32]) {
        let mut bytes = Vec::with_capacity(iq.len() * 4);
        for sample in iq {
            let i = (sample.re * 32768.0).round().clamp(-32768.0, 32767.0) as i16;
            let q = (sample.im * 32768.0).round().clamp(-32768.0, 32767.0) as i16;
            bytes.extend_from_slice(&i.to_le_bytes());
            bytes.extend_from_slice(&q.to_le_bytes());
        }
        if let Err(e) = self.writer.write_all(&bytes) {
            self.error = Some(format!("IQ recording: {e}"));
            return;
        }
        self.samples += iq.len() as u64;
    }

    /// Bytes written to the data file.
    pub fn bytes(&self) -> u64 {
        self.samples * 4
    }

    /// Flush and close the data file.
    pub fn finish(&mut self) {
        let _ = self.writer.flush();
    }
}

impl Drop for IqRecorder {
    fn drop(&mut self) {
        self.finish();
    }
}

/// Recording state shared between the UI and the DSP thread.
#[derive(Default)]
pub struct RecorderControl {
    recorder: Option<IqRecorder>,
    error: Option<String>,
}

impl RecorderControl {
    /// Arm a recording; `dir` is created if needed.
    pub fn start(
        &mut self,
        dir: &Path,
        sample_rate: f64,
        center_hz: f64,
    ) -> Result<PathBuf, String> {
        self.stop();
        match IqRecorder::create(dir, sample_rate, center_hz) {
            Ok(recorder) => {
                let path = recorder.path.clone();
                self.error = None;
                self.recorder = Some(recorder);
                Ok(path)
            }
            Err(e) => {
                self.error = Some(format!("IQ recording: {e}"));
                Err(self.error.clone().unwrap_or_default())
            }
        }
    }

    /// Stop and finalise the current recording.
    pub fn stop(&mut self) {
        if let Some(mut recorder) = self.recorder.take() {
            if let Some(error) = recorder.error.take() {
                self.error = Some(error);
            }
            recorder.finish();
        }
    }

    pub fn is_recording(&self) -> bool {
        self.recorder.is_some()
    }

    /// (file, samples written, latest error) for the status line.
    pub fn status(&self) -> Option<(&Path, u64, Option<&str>)> {
        self.recorder.as_ref().map(|recorder| {
            (
                recorder.path.as_path(),
                recorder.samples,
                self.error.as_deref(),
            )
        })
    }

    pub fn error(&self) -> Option<&str> {
        self.error.as_deref()
    }

    /// Append a block if a recording is armed.  Any write error is surfaced
    /// through `status()`/`take_error()` immediately instead of waiting for
    /// `stop()`.
    pub fn write(&mut self, iq: &[Complex32]) {
        if let Some(recorder) = self.recorder.as_mut() {
            recorder.write(iq);
            if let Some(error) = recorder.error.take() {
                self.error = Some(error);
            }
        }
    }

    pub fn take_error(&mut self) -> Option<String> {
        self.error.take()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn temp_dir(name: &str) -> PathBuf {
        let dir =
            std::env::temp_dir().join(format!("sdrstudio-recorder-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        dir
    }

    #[test]
    fn writes_interleaved_samples_and_metadata() {
        let dir = temp_dir("samples");
        let mut recorder =
            IqRecorder::create(&dir, 2_048_000.0, 145_800_000.0).expect("create recorder");
        recorder.write(&[
            Complex32::new(0.5, -0.5),
            Complex32::new(-0.25, 0.25),
            Complex32::new(1.5, -2.0),
        ]);
        recorder.finish();
        assert_eq!(recorder.bytes(), 12);
        let data = std::fs::read(&recorder.path).expect("read iq");
        let (pairs, _) = data.as_chunks::<2>();
        let values: Vec<i16> = pairs.iter().map(|pair| i16::from_le_bytes(*pair)).collect();
        assert_eq!(values, vec![16384, -16384, -8192, 8192, 32767, -32768]);

        let sidecar: serde_json::Value =
            serde_json::from_slice(&std::fs::read(&recorder.sidecar).expect("sidecar"))
                .expect("json");
        assert_eq!(sidecar["format"], "sdrstudio-iq");
        assert_eq!(sidecar["sample_format"], SAMPLE_FORMAT);
        assert_eq!(sidecar["sample_rate_hz"], 2_048_000.0);
        assert_eq!(sidecar["center_frequency_hz"], 145_800_000.0);
        assert_eq!(
            sidecar["data_file"],
            recorder
                .path
                .file_name()
                .unwrap()
                .to_string_lossy()
                .as_ref()
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn control_starts_and_stops() {
        let dir = temp_dir("control");
        let mut control = RecorderControl::default();
        assert!(!control.is_recording());
        let path = control
            .start(&dir, 1_000_000.0, 144_800_000.0)
            .expect("start");
        assert!(control.is_recording());
        control.write(&[Complex32::new(0.0, 1.0)]);
        let (status_path, samples, error) = control.status().expect("status");
        assert_eq!(status_path, path);
        assert_eq!(samples, 1);
        assert!(error.is_none());
        control.stop();
        assert!(!control.is_recording());
        assert!(path.exists());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn consecutive_recordings_get_distinct_files() {
        let dir = temp_dir("distinct");
        let first = IqRecorder::create(&dir, 2_048_000.0, 145_800_000.0).expect("first recorder");
        let second = IqRecorder::create(&dir, 2_048_000.0, 145_800_000.0).expect("second recorder");
        assert_ne!(first.path, second.path);
        assert_ne!(first.sidecar, second.sidecar);
        assert!(first.path.exists() && first.sidecar.exists());
        assert!(second.path.exists() && second.sidecar.exists());
        assert!(!first.sidecar.with_extension("json.tmp").exists());
        let sidecar = std::fs::read_to_string(&first.sidecar).expect("sidecar");
        let parsed: serde_json::Value = serde_json::from_str(&sidecar).expect("json");
        assert_eq!(parsed["sample_format"], "i16le");
        drop(first);
        drop(second);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
