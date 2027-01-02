# Changelog

All notable changes are recorded here. Versioning and release steps are in
[`RELEASING.md`](RELEASING.md).

## [Unreleased]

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
