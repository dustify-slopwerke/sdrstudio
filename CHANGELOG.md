# Changelog

All notable changes are recorded here. Versioning and release steps are in
[`RELEASING.md`](RELEASING.md).

## [Unreleased]

## [0.3.0] - 2027-01-02

### Added
- Simultaneous multi-SDR receive: background radios keep their session,
  DSP pipeline, decoders, recorder and mixer feed running while the
  active-radio dropdown selects which radio is displayed and tuned;
  globally unique channel bits/uids, per-radio persistence with migration,
  source-tagged packets and a headless two-radio test.
- Device identity leases keyed by backend + serial and serial-based device
  resolution, plus a shared process-wide SDRplay API runtime.
- DVB fullscreen view (double-click or Fullscreen/Window button, `F` to
  toggle, `Esc` to leave; per-tile hover button and auto-hiding overlay).
- Broadcast-reference ppm calibration in Settings: averages the locked
  active channel's residual CFO (DVB-T, DVB-T2 or DAB) for 60 s, shows
  live progress/preview and applies the ppm correction to SDRplay/RTL
  radios (cancels on channel/mode/frequency change).
- DVB-T2 residual CFO (`CFO` in DVB modem diagnostics) alongside DVB-T/DAB.

### Changed
- Central monitor mixer (`MonitorMixer`) aligns all radio feeds with cubic
  drift correction and owns the output bus, scheduling DVB PTS-tagged
  audio on the final timeline; 64-bit monitor mask raises the decoder limit
  to 63 and hidden background radios skip spectrum/waterfall work.
- DVB-T/T2 diagnostics are mode-aware: Live diagnostics, system diagnostics
  and exported reports show applicable RF/modulator/A/V stats instead of
  analog-only audio/peak fields and packet counters; TPS/T2 modulation
  labels are human-readable; IQ decoders report a true per-block mean
  decode time.
- DVB constellation widget height follows available panel width
  (180-460 px) instead of a fixed 140 px.
- Uses wavecore `v0.1.4` (exact git tag pin).

### Fixed
- DVB-T2 audio crackling: the lead controller no longer mistakes the
  burst-phase offset for clock drift and ramps a permanent rate trim;
  contiguous cursor placement and seamless per-chunk resampling eliminate
  per-chunk silence gaps and trimmed heads.
- DVB-T long-run degradation: retain selected programme/timeline across
  reacquire, insert dropped-IQ gaps at the exact stream position with
  fractional remainders, reset drift-PLL on reanchor with monotonic
  timeline generations, and flush video decoders in place with bounded
  PTS accounting.
- DVB-T2 FEC robustness under host load via wavecore `v0.1.4` (adaptive
  frame budget, CFO tracking, RS health reacquire).
- Replaced an unsupported bullet glyph in the radio dropdown label.

## [0.2.0] - 2027-01-02

### Added
- Spectrum FFT sizes 32768 and 65536 bins (in addition to 1024–16384).
- Incremental viewport-resolution waterfall row cache for wide FFT sizes.

### Changed
- Uses wavecore `v0.1.3` (exact git tag pin).

### Fixed
- Scope, peak-hold and waterfall rendering now use peak-preserving
  bin-to-column aggregation instead of sampling one FFT bin per pixel/texel;
  narrow carriers/spurs are no longer silently dropped at high FFT sizes.
- Waterfall rows and peak hold now use raw FFT frames rather than the
  smoothed scope EMA; peak hold is accumulated in the DSP thread so UI frame
  drops cannot skip peaks.
- Clarified spectrum smoothing direction in the tooltip.
- Decoded packets are now labelled with the tuning active when their audio
  was received, rather than the tuning of the block that completed decoding;
  retuning during an FT8/FT4/WSPR (or other buffered) slot no longer
  re-labels the decode with the new frequency.

## [0.1.2] - 2026-12-31

### Added
- Linux x86_64 AppImage packaging (`packaging/` assets and build script),
  AppImage GitHub Actions workflow with Xvfb smoke test, artifact upload and
  tagged-release attachment.
- Experimental Windows x86_64 build support and CI artifact: CFG-gated Unix
  signal handlers, `APPDATA`/`LOCALAPPDATA` config/cache fallback, Windows
  DLL names for optional SDR backends, and release GUI subsystem handling.
- Tag-triggered release automation with versioned asset filenames and SHA-256
  checksums, plus this changelog and versioning policy.
- Pointer-anchored README overview, screenshot, feature reference and
  attribution/licence cleanup.

### Changed
- Uses wavecore `v0.1.2` (exact git tag pin).
- Windows artifacts are named
  `sdrstudio-<version>-x86_64-windows.zip`; AppImage artifacts are
  `sdrstudio-<version>-x86_64.AppImage`.

## [0.1.0] - 2026-12-31

### Added
- Initial public snapshot: digital-first SDR receiver with spectrum/waterfall,
  multi-channel APRS/AX.25, pagers/ACARS/DV, DAB/DVB-T/T2, ISM, weak-signal
  modes, SSTV, recording/playback, diagnostics and exports.
