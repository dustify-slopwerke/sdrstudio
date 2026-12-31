//! DSP pipeline: spectrum/waterfall analysis, channel extraction, FM
//! demodulation and audio delivery to the decoder and sound card.

pub mod engine;
pub mod filters;

pub use engine::{DspConfig, DspHandle, DspSinks, spawn};

use std::collections::VecDeque;

/// A spectrum snapshot, already FFT-shifted so bin 0 is the lowest frequency.
#[derive(Clone)]
pub struct SpectrumSnapshot {
    pub bins_db: Vec<f32>,
    pub fft_size: usize,
    pub center_hz: f64,
    pub sample_rate: f64,
    pub generation: u64,
    /// Time spent in the FFT for this row, microseconds.
    pub fft_us: f64,
}

impl Default for SpectrumSnapshot {
    fn default() -> Self {
        Self {
            bins_db: vec![-120.0; 1024],
            fft_size: 1024,
            center_hz: 0.0,
            sample_rate: 2_048_000.0,
            generation: 0,
            fft_us: 0.0,
        }
    }
}

impl SpectrumSnapshot {
    pub fn bin_hz(&self) -> f64 {
        self.sample_rate / self.fft_size as f64
    }

    pub fn freq_at(&self, index: usize) -> f64 {
        self.center_hz - self.sample_rate / 2.0 + (index as f64 + 0.5) * self.bin_hz()
    }

    /// Nearest bin to an absolute frequency.
    pub fn index_of(&self, hz: f64) -> f32 {
        ((hz - (self.center_hz - self.sample_rate / 2.0)) / self.bin_hz()) as f32
    }

    /// Find the next reasonably strong carrier after `from_hz` in the given
    /// direction (positive = higher frequency, negative = lower).  Power is
    /// averaged over `window_hz` (roughly the channel bandwidth) so a station
    /// shows up as one plateau rather than individual FFT bins, and a local
    /// maximum must exceed the band median by `min_above_floor_db`.
    pub fn next_carrier(
        &self,
        from_hz: f64,
        direction: f64,
        window_hz: f64,
        min_above_floor_db: f32,
    ) -> Option<f64> {
        let n = self.bins_db.len();
        if n < 8 || self.sample_rate <= 0.0 {
            return None;
        }
        let bin_hz = self.bin_hz();
        let half = ((window_hz / bin_hz) * 0.5).round().max(1.0) as usize;
        if half * 2 >= n {
            return None;
        }
        let mut power = Vec::with_capacity(n + 1);
        power.push(0.0f64);
        for &db in &self.bins_db {
            power.push(power[power.len() - 1] + 10.0f64.powf(db as f64 / 10.0));
        }
        let mut score = vec![f32::NEG_INFINITY; n];
        for (i, value) in score.iter_mut().enumerate() {
            let lo = i.saturating_sub(half);
            let hi = (i + half + 1).min(n);
            let mean = (power[hi] - power[lo]) / (hi - lo) as f64;
            *value = (10.0 * mean.max(1e-30).log10()) as f32;
        }
        let mut sorted: Vec<f32> = score[half..n - half].to_vec();
        sorted.sort_by(|a, b| a.total_cmp(b));
        let median = sorted[sorted.len() / 2];
        let threshold = median + min_above_floor_db;
        let step = (((window_hz * 0.75) / bin_hz) as isize).max(1);
        let current = self.index_of(from_hz).round() as isize;
        let sign = if direction >= 0.0 { 1 } else { -1 };
        let mut index = current + sign * step;
        while index > half as isize && (index as usize) + half < n {
            let i = index as usize;
            if score[i] >= threshold && score[i] > score[i - 1] && score[i] >= score[i + 1] {
                return Some(self.freq_at(i));
            }
            index += sign;
        }
        None
    }

    /// Peak level and frequency inside a window.
    pub fn peak_in(&self, low_hz: f64, high_hz: f64) -> Option<(f64, f32)> {
        let lo = self.index_of(low_hz).floor().max(0.0) as usize;
        let hi = self
            .index_of(high_hz)
            .ceil()
            .min(self.bins_db.len() as f32 - 1.0) as usize;
        if lo > hi || lo >= self.bins_db.len() {
            return None;
        }
        let mut best = (lo, f32::NEG_INFINITY);
        for (i, &v) in self.bins_db[lo..=hi].iter().enumerate() {
            if v > best.1 {
                best = (lo + i, v);
            }
        }
        Some((self.freq_at(best.0), best.1))
    }
}

/// Fixed-width waterfall history.  Rows store dB normalised to 0..255 over
/// `WATERFALL_FLOOR_DB..=0`.
pub const WATERFALL_FLOOR_DB: f32 = -120.0;

pub struct WaterfallStore {
    pub width: usize,
    pub rows: VecDeque<Vec<u8>>,
    pub capacity: usize,
    pub generation: u64,
    pub dropped: u64,
}

impl WaterfallStore {
    pub fn new(width: usize, capacity: usize) -> Self {
        Self {
            width,
            rows: VecDeque::with_capacity(capacity),
            capacity,
            generation: 0,
            dropped: 0,
        }
    }

    pub fn set_width(&mut self, width: usize) {
        if width != self.width && width > 0 {
            self.width = width;
            self.rows.clear();
            self.generation += 1;
        }
    }

    pub fn push_row(&mut self, row: Vec<u8>) {
        if self.rows.len() == self.capacity {
            self.rows.pop_front();
            self.dropped += 1;
        }
        self.rows.push_back(row);
        self.generation = self.generation.wrapping_add(1);
    }

    pub fn clear(&mut self) {
        self.rows.clear();
        self.generation = self.generation.wrapping_add(1);
    }

    pub fn len(&self) -> usize {
        self.rows.len()
    }
}

/// Short history of per-channel peak-bin SNR keyed by absolute audio sample.
/// The decoder looks up the peak SNR across a decoded burst so each packet
/// carries the signal quality at the time it was actually heard; the
/// diagnostics SIGNAL HISTORY sparkline reads the same peak-bin series, while
/// the primary spectrum/channel readouts show in-channel SNR.
pub struct SnrHistory {
    /// `(audio sample, peak-bin SNR, in-channel SNR)`.
    entries: VecDeque<(u64, f32, f32)>,
    capacity: usize,
}

impl SnrHistory {
    pub fn new(capacity: usize) -> Self {
        Self {
            entries: VecDeque::with_capacity(capacity),
            capacity: capacity.max(16),
        }
    }

    /// Record a sample using the same value for peak-bin and in-channel SNR.
    pub fn push(&mut self, sample: u64, snr_db: f32) {
        self.push_metrics(sample, snr_db, snr_db);
    }

    /// Record the channel's peak-bin SNR and in-channel SNR together.
    pub fn push_metrics(&mut self, sample: u64, peak_snr_db: f32, in_channel_snr_db: f32) {
        if self.entries.back().is_some_and(|&(s, _, _)| sample <= s) {
            return;
        }
        self.entries
            .push_back((sample, peak_snr_db, in_channel_snr_db));
        while self.entries.len() > self.capacity {
            self.entries.pop_front();
        }
    }

    fn peak_by(&self, start: u64, end: u64, pick: impl Fn(&(u64, f32, f32)) -> f32) -> Option<f32> {
        let guard = 4_800; // 100 ms
        let lo = start.saturating_sub(guard);
        let hi = end.saturating_add(guard);
        let mut best: Option<f32> = None;
        for entry in self.entries.iter().rev() {
            if entry.0 < lo {
                break;
            }
            if entry.0 <= hi {
                let value = pick(entry);
                if best.is_none_or(|b| value > b) {
                    best = Some(value);
                }
            }
        }
        best
    }

    /// Highest peak-bin SNR within `[start, end]`, allowing a small guard
    /// band either side because the estimate is updated every few
    /// milliseconds.
    pub fn peak(&self, start: u64, end: u64) -> Option<f32> {
        self.peak_by(start, end, |entry| entry.1)
    }

    /// Highest in-channel SNR within `[start, end]` (same guard band).  Used
    /// for wideband analog pictures such as SSTV, where the in-channel
    /// figure matches the primary live metric and the noise bandwidth.
    pub fn peak_in_channel(&self, start: u64, end: u64) -> Option<f32> {
        self.peak_by(start, end, |entry| entry.2)
    }

    pub fn latest(&self) -> Option<f32> {
        self.entries.back().map(|&(_, snr, _)| snr)
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Peak-bin SNR samples in chronological order (oldest first).
    pub fn values(&self) -> impl Iterator<Item = f32> + '_ {
        self.entries.iter().map(|&(_, snr, _)| snr)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn snr_history_values_are_chronological_and_bounded() {
        let mut history = SnrHistory::new(16);
        assert!(history.is_empty());
        history.push(10, 5.0);
        history.push(20, 7.5);
        history.push(20, 99.0); // non-increasing sample is ignored
        history.push(30, 12.0);
        assert_eq!(history.len(), 3);
        assert_eq!(history.values().collect::<Vec<_>>(), vec![5.0, 7.5, 12.0]);
        assert_eq!(history.latest(), Some(12.0));
        assert_eq!(history.peak(20, 30), Some(12.0));
        history.push_metrics(100_000, 15.0, 6.0);
        history.push_metrics(200_000, 9.0, 8.5);
        assert_eq!(history.peak(95_000, 140_000), Some(15.0));
        assert_eq!(history.peak_in_channel(95_000, 140_000), Some(6.0));
        assert_eq!(history.peak_in_channel(150_000, 205_000), Some(8.5));
        let mut history = SnrHistory::new(16);
        for i in 0..40 {
            history.push(100 + i * 10, i as f32);
        }
        assert_eq!(history.len(), 16);
        let values: Vec<f32> = history.values().collect();
        assert_eq!(values.first(), Some(&24.0));
        assert_eq!(values.last(), Some(&39.0));
    }

    fn synthetic_spectrum_with_stations(stations: &[(f64, f32)]) -> SpectrumSnapshot {
        let n = 1024usize;
        let rate = 2_000_000.0f64;
        let center = 100_000_000.0f64;
        let bin_hz = rate / n as f64;
        let low = center - rate / 2.0;
        let mut bins_db = Vec::with_capacity(n);
        for i in 0..n {
            let f = low + (i as f64 + 0.5) * bin_hz;
            let mut db = -110.0f32;
            for &(station_hz, peak_db) in stations {
                let d = (f - station_hz).abs();
                if d < 120_000.0 {
                    // Triangular hump, flat-ish across a broadcast channel.
                    let shape = 1.0 - (d / 120_000.0) as f32;
                    db = db.max(-110.0 + peak_db * shape);
                }
            }
            bins_db.push(db);
        }
        SpectrumSnapshot {
            bins_db,
            fft_size: n,
            center_hz: center,
            sample_rate: rate,
            generation: 1,
            fft_us: 0.0,
        }
    }

    #[test]
    fn next_carrier_finds_next_and_previous_stations() {
        let snapshot =
            synthetic_spectrum_with_stations(&[(99_200_000.0, 30.0), (100_500_000.0, 30.0)]);
        let up = snapshot
            .next_carrier(100_000_000.0, 1.0, 200_000.0, 6.0)
            .expect("station above");
        assert!((up - 100_500_000.0).abs() < 40_000.0, "up {up}");
        let down = snapshot
            .next_carrier(100_000_000.0, -1.0, 200_000.0, 6.0)
            .expect("station below");
        assert!((down - 99_200_000.0).abs() < 40_000.0, "down {down}");
        // Nothing further up in the band.
        assert!(
            snapshot
                .next_carrier(100_600_000.0, 1.0, 200_000.0, 6.0)
                .is_none()
        );
        // A noise-only band has no carrier above the threshold.
        let quiet = synthetic_spectrum_with_stations(&[]);
        assert!(
            quiet
                .next_carrier(100_000_000.0, 1.0, 200_000.0, 6.0)
                .is_none()
        );
    }
}

/// High-resolution spectrum of one channel's baseband (decimated at its
/// intermediate rate), covering its filter envelope for live RF diagnostics.
#[derive(Clone)]
pub struct ZoomSpectrum {
    /// FFT-shifted dB bins, lowest frequency first, centred on `center_hz`.
    pub bins_db: Vec<f32>,
    pub sample_rate: f64,
    pub center_hz: f64,
    pub generation: u64,
}

/// Per-channel diagnostics written by the DSP thread and read by the UI.
#[derive(Default)]
pub struct ChannelMetrics {
    pub audio_rms_db: std::sync::atomic::AtomicU32,
    pub channel_power_db: std::sync::atomic::AtomicU32,
    pub noise_floor_db: std::sync::atomic::AtomicU32,
    /// Total in-channel power above the true in-band noise power (dB).
    pub in_channel_snr_db: std::sync::atomic::AtomicU32,
    pub snr_db: std::sync::atomic::AtomicU32,
    pub peak_offset_hz: std::sync::atomic::AtomicU32,
    pub intermediate_rate: std::sync::atomic::AtomicU32,
    pub audio_rate: std::sync::atomic::AtomicU32,
    pub peak_deviation: std::sync::atomic::AtomicU32,
    pub processed_samples: std::sync::atomic::AtomicU64,
    /// Squelch openings: energy bursts seen on the channel, decoded or not.
    pub bursts: std::sync::atomic::AtomicU64,
    /// Latest decoded RDS/RBDS metadata for a WFM broadcast channel.
    pub rds: parking_lot::Mutex<Option<crate::rds::RdsData>>,
    /// Pilot-to-input power ratio for a WFM stereo signal (0 = no pilot).
    pub stereo_pilot: std::sync::atomic::AtomicU32,
    /// Hysteresis-filtered stereo-pilot lock state.
    pub stereo_locked: std::sync::atomic::AtomicBool,
    /// High-resolution zoomed spectrum around this channel's VFO.
    pub zoom: parking_lot::Mutex<Option<ZoomSpectrum>>,
}

pub fn store_f32(atom: &std::sync::atomic::AtomicU32, value: f32) {
    atom.store(value.to_bits(), std::sync::atomic::Ordering::Relaxed);
}

pub fn load_f32(atom: &std::sync::atomic::AtomicU32) -> f32 {
    f32::from_bits(atom.load(std::sync::atomic::Ordering::Relaxed))
}
