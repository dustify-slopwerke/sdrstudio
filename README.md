# SDR Studio

![CI](https://github.com/dustify-slopwerke/sdrstudio/actions/workflows/ci.yml/badge.svg)
![AppImage](https://github.com/dustify-slopwerke/sdrstudio/actions/workflows/appimage.yml/badge.svg)

SDR Studio is a digital-first SDR receiver for Linux, built on the
[`wavecore`](https://github.com/dustify-slopwerke/wavecore) softmodem library.
SDR++ is the UX reference point; the difference in priority is that the
spectrum and waterfall are there to **find** signals, while the packet feed,
decoded fields, per-burst diagnostics and replayable audio are the product.

![SDR Studio screenshot](docs/screenshot.png)

*SDR Studio receiving FT8: live spectrum and waterfall, multi-channel VFOs,
decoded feed, audio/diagnostic panes and map.*

## Features at a glance

- **Spectrum, waterfall and tuning** — drag pan, pointer-centred scroll zoom,
  passband move/resize (edge drag), waterfall envelope overlay, selectable
  colour maps, peak hold, Seek and SCAN; VFO locks, channel markers and a
  compact Presets menu with persisted view span/offset.
- **Multi-channel, multi-protocol reception** — up to 31 simultaneous channel
  decoders, each with its own VFO, filter, audio chain, squelch, SNR and
  history. Built-in decoders cover APRS/AX.25 (1200/9600 baud), NFM/AM voice,
  WFM stereo + RDS, POCSAG/FLEX/ACARS, DMR/P25/NXDN/D-STAR/Fusion/M17/dPMR,
  DAB/DAB+ audio, DVB-T/DVB-T2 (programme list, EPG now-playing, audio and a
  multiscreen H.264/MPEG-2 video window), 433 MHz ISM and 864/870–876 MHz
  devices, AIS, ADS-B, DSC, ERMES, MPT1327, MDC-1200, VOR/ILS/marker beacons,
  time signals, weak-signal modes (FT8/FT4/FT2/JS8/WSPR/Q65/FST4/JT/etc.),
  HF text modes, FreeDV, TETRA, SSTV and more.
- **Feed, map and analysis** — packet feed with UTC timestamps, per-burst SNR,
  confidence/repair flags, filters and protocol-native details; Sessions,
  Messages, NET/ROM, WX and TLM tabs; APRS/DV map with tracks, objects,
  Maidenhead grids and optional OpenStreetMap tiles; station/object GNSS
  positions; CSV/JSON/GPX exports.
- **Audio and recording** — multi-channel monitor mix (analog and synthesized
  digital voice), monitor-volume balancing, per-channel WFM stereo recordings,
  monitored-audio recording, DV-voice WAVs, raw IQ recording/playback, WAV
  playback, scheduled recordings/IQ playback, burst audio replay/save and
  SSTV live picture/diagnostics alongside the completed image.
- **Diagnostics and integrations** — Packet / Packet diag / Live diag views
  with waveform, eye, spectrum, spectrogram, constellation and SNR/RF charts;
  DVB/DAB modem/FEC/CFO/MER diagnostics; KISS monitor server; optional APRS-IS
  upload/message gating and PSK Reporter upload; spectrum/waterfall PNG
  snapshots and saved diagnostics reports.
- **Workflow polish** — searchable decoder tree and filter query language,
  presets, persistent window/panel/feed/track state, clipboard and context
  menus, keyboard shortcuts, and a scrollable in-app Help.

For the exhaustive feature list, controls, decoder options and export formats
see [`docs/FEATURES.md`](docs/FEATURES.md).

## Hardware

| Backend | Status | Notes |
|---|---|---|
| SDRplay RSP1B (API 3.15) | **Verified on hardware** | Direct `libsdrplay_api` bindings; no SoapySDR required |
| RTL-SDR (librtlsdr) | Implemented, untested on hardware | 8-bit IQ expanded to the common 16-bit ring |
| HackRF One (libhackrf) | Implemented, untested on hardware | 2–20 MS/s, LNA/VGA/amp controls |

The SDRplay API service (`sdrplay_apiService`) must be running. Backends are
loaded at runtime, so the app still starts if one is missing and other devices
remain selectable.

## Linux AppImage

Tagged releases publish a self-contained x86_64 AppImage
(`sdrstudio-<version>-x86_64.AppImage`) built by the AppImage workflow; manual
runs also upload it as a workflow artifact. On a normal desktop:

```sh
chmod +x sdrstudio-*.AppImage
./sdrstudio-*.AppImage
# On systems without FUSE:
./sdrstudio-*.AppImage --appimage-extract-and-run
```

The bundle includes the GUI binary, desktop entry, icon, licences/notices,
and the FFmpeg libraries needed for DVB video tiles. It expects host ALSA,
GL/Vulkan and Wayland/X11 desktop libraries, and does not bundle the optional
SDRplay API/RTL-SDR/HackRF libraries or speech/audio codec libraries. See
[`packaging/README.md`](packaging/README.md) for local builds, tool checksums
and licensing details.

## Releases

Tagged releases (`vX.Y.Z`) publish the GitHub source archives,
`sdrstudio-<version>-x86_64.AppImage` with a matching `.sha256` checksum, and
`sdrstudio-<version>-x86_64-windows.zip` with a matching `.sha256` checksum.
See [`RELEASING.md`](RELEASING.md) for the versioning policy and release
checklist, and [`CHANGELOG.md`](CHANGELOG.md) for release history.

## Requirements and build

- Linux with ALSA (`pkg-config` + ALSA headers) and a Wayland or X11 desktop
  with wgpu-compatible graphics.
- Windows x86_64 builds are available as CI artifacts and release assets
  (`sdrstudio-<version>-x86_64-windows.zip`; experimental, compiled but not
  hardware-tested): the GUI and headless tools build for the MSVC target using
  CPAL/WASAPI audio. DVB video tiles are disabled unless FFmpeg development
  libraries are discoverable via `pkg-config`; SDRplay API, RTL-SDR and HackRF
  DLLs and codec libraries remain optional host installs. Config/data fall
  back to `%APPDATA%`/`%LOCALAPPDATA%`.
- Rust with edition 2024 support (Rust 1.85 or newer; tested on current
  stable).
- Debian/Ubuntu build packages:
  `sudo apt install build-essential pkg-config libasound2-dev`.
  For live DVB video decoding, also install the FFmpeg development libraries:
  `sudo apt install libavcodec-dev libavutil-dev libswscale-dev libavfilter-dev`.
  Without them the app builds with video tiles disabled (DVB transport/audio
  still work).
- Optional radio backends are loaded at runtime, never required to build:
  SDRplay API 3.x (install SDRplay's service/API separately under its licence),
  `librtlsdr`, and `libhackrf`.
- Optional codec runtime libraries (not bundled): `libmpg123`/`libfdk-aac` for
  DAB/DVB audio and `mbelib`/`libcodec2` for digital-voice speech synthesis.
- The `wavecore` dependency is fetched from
  `https://github.com/dustify-slopwerke/wavecore`; an internet connection is needed for
  the first build. For local development against a sibling checkout, use a
  Cargo patch (see `CONTRIBUTING.md`).

```sh
cargo build --release
cargo test --release
./target/release/sdrstudio
```

Headless receiver and bench tool:

```sh
# Print live APRS packets and channel metrics without the GUI
./target/release/rsp-probe --freq 144800000 --seconds 30
./target/release/rsp-probe --play recording.iq       # headless IQ replay

# Save the demodulated audio for analysis
./target/release/rsp-probe --freq 144800000 --seconds 30 --wav aprs.wav

# Headless WFM broadcast decode: RDS in JSON status, stereo WAV output
./target/release/rsp-probe --play fm.iq --mode wfm --json --wav fm.wav
```

`rsp-probe --mode` accepts any decoder-tree mode alias (for example `aprs`, `ax25`, `9600`, `nfm`, `am`, `wfm`, `pocsag`, `flex`, `acars`, `dv`, `sstv`, `dab`, `dvbt`, `ism`); `--play` runs to the end of the recording unless `--seconds` is set;
`--offset-hz` selects an off-centre channel, `--force-mono` forces mono WFM, `--deemphasis-us` overrides
de-emphasis (0 disables), and `--wav` writes a 2-channel WAV for WFM and mono
otherwise.

Startup overrides, useful for scripted monitoring or A/B comparisons:

```sh
# Two decoders: APRS at 144.800 and packet at 144.950, centre 144.875 MHz
SDRSTUDIO_CENTER_HZ=144875000 \
SDRSTUDIO_CHANNELS="-75000:12500:aprs;75000:12500:ax25" \
./target/release/sdrstudio
```

`SDRSTUDIO_CHANNELS` is a semicolon-separated list of
`offset[:bandwidth[:mode[:label]]]` entries in Hz, relative to the hardware centre (the optional label names the channel).
Mode is `aprs`, `ax25` (1200 packet), `9600` (G3RUH), `nfm` (narrowband
analog voice), `am`/`amvoice`/`airband` (AM voice), `wfm`/`widefm`/`broadcast`
(WFM stereo + RDS), `pocsag`/`pager`, `flex`, `acars`, or `dv` (all digital
voice modes). Analog modes get their natural channel width when bandwidth is
blank (`200 kHz` for WFM, `12.5 kHz` for FM/AM voice). The left decoder panel
(`+ Decoder`) is the normal way to add decoders at runtime; right-clicking the
spectrum adds one at that frequency. Analog channels log no packets: with
`AUDIO ON` selected they open the squelch on signal and play the demodulated
audio through the sound card; WFM also decodes stereo MPX and displays RDS
metadata in the decoder panel. WFM monitor squelch defaults off (wideband FM
fills the channel, so the narrowband power-minus-noise squelch metric does not
apply); enable it in the decoder panel's CHANNEL DSP section only if you want the 15 dB gate. CHANNEL DSP
also shows a **Monitor gate** readout (`off`, `open` or `closed`) with the
current dB metric so it is clear when a monitor squelch is muting audio.

## Architecture

```text
radio backend ──► lock-free IQ ring ──► DSP thread
  (SDRplay/RTL/HackRF)                    │
                       ┌──────────────────┼──────────────────────┐
                       ▼                  ▼                      ▼
                 spectrum/waterfall   channel NCO/decim/LPF   per-channel metrics
                 (FFT, ~35 rows/s)    + FM/AM/SSB demod        (SNR, noise, deviation)
                                          │
                    ┌─────────────────────┼─────────────────────┐
                    ▼                     ▼                     ▼
              LiveDecoder         BatchEngine (pagers,    IQ engines (DAB, DVB,
              (AX.25/APRS,        ACARS, DV, SSTV, …)     ISM, ADS-B, VDL2, …)
              analog modes)             │                     │
                    └─────────────────────┴─────────┬───────────┘
                                                    ▼
                                      ProtocolRecord / feed / exports / UI
                                      MonitorBus + PlaybackState -> cpal
```

- `src/radio/`: SDRplay/RTL-SDR/HackRF bindings, device enumeration, radio
  worker, lock-free IQ ring, IQ file playback pacing and raw-IQ recording.
- `src/dsp/`: NCO, multistage FIR decimation, final channel-selection filter,
  FM/AM/SSB demodulators, audio AGC, rational resampling, FFT/waterfall,
  per-channel runtimes, SNR/noise/deviation estimation.
- `src/decode.rs`: per-channel `LiveDecoder`, batch/window engine and
  protocol-native engines (pagers, ACARS, DV, SSTV, DAB, DVB-T/T2, ISM,
  ADS-B, VDL2, …), CRC repair, APRS parsing and packet records.
- `src/aprs.rs`: re-exports `wavecore::aprs`, the shared APRS 1.0.1 info-field parser.
- `src/mpx.rs`: FM stereo multiplex decoder (19 kHz pilot lock, 38 kHz regeneration, mono fallback, pilot-ratio detection).
- `src/rds.rs`: RDS/RBDS decoder (26-bit BCH/offset blocks with single-bit error correction, 57 kHz phase-agnostic demodulation, PS/RT/AF Method A & B (same-programme and regional variants), 15B fast switching/PTY/RT+/eRT/Long PS/EON/clock/slow-labelling, streaming and offline entry points).
- `src/wfm.rs`: offline WFM IQ decode (channel decimation, FM discriminator, stereo de-emphasis, RDS); the live GUI path uses the same stages inside `dsp::engine`.
- `src/multiscreen.rs`, `src/avsync.rs`, `src/video.rs`: DVB programme
  classification, FFmpeg-backed H.264/MPEG-2 workers, PTS-driven audio/video
  playout timing and multiscreen state.
- `src/audio.rs`: sound-card output, monitor bus, playback state and
  per-channel history.
- `src/ui/`: egui/eframe interface, spectrum/waterfall, map, decoder tree,
  feed filter, multiscreen viewport, clipboard/context-menu widgets, theme.

The DSP and radio never touch the UI thread. The UI reads atomically published
spectrum rows, channel metrics and a packet channel; it never blocks the
receiver.

## Performance

On the development machine:

- 2.048 MS/s, one APRS decoder: radio + DSP + decoder ≈ **8% of one core**,
  no dropped samples.
- 10 MS/s, two clustered decoders (144.800 APRS + 144.950 AX.25 with A+):
  the whole app is ≈ **37% of one core** at 4K, including UI rendering.
  The synthetic DSP benchmark demodulates 10 MS/s at ~6× realtime for two
  clustered channels (shared front-end) and ~6.5× for one.
- Decimators are allocation-free in the steady state and the IQ path uses a
  lock-free ring.

## Tests

```sh
cargo test --release
```

Coverage includes:

- SDRplay C struct layout pinned against the installed 3.15 header.
- Offline end-to-end FM IQ → DSP → AX.25 → APRS position.
- VFO offset selection and two-channel simultaneous decoding.
- Audio history wrap-around and burst replay mapping.
- Real off-air Mic-E regression (`MB7UKR`, 144.800 MHz).
- 13 APRS parser integration tests.
- Raw AX.25 link classification (I/S/U, N(S)/N(R), PID) and fixed-column hex
  dumping.
- Playback replacement/fade behaviour and two-channel shared-front-end DSP.
- Per-protocol decoder options mapping and their persisted-channel round trip.
- IQ recorder file/sidecar contents and start/stop; IQ playback from disk;
  `rsp-probe --play` headless.
- AX.25 session grouping, and batch-packet session persistence (including
  backward-compatible parsing of older session files).
- WFM end-to-end stereo audio, force-mono and live RDS group decoding
  (PS/RT/RT+/PTYN/DI/ECC/language/PIN/AF Method A/B/EON/ODA/Long PS/eRT),
  single-bit block error correction and RDS status log persistence/filtering.
- Spectrum peak hold/smoothing and PNG rendering; RDS log/JSON/CSV exports.
  Run `cargo test --release`. The network-tile test is ignored by default;
  the off-air DV fixture test runs when a sibling wavecore checkout has
  downloaded fixtures in `../wavecore/target/offair` (see wavecore's
  `scripts/offair_check.py`).

## Known limitations / next

- Per-channel protocol options are exposed in the left decoder panel: POCSAG
  timing phases and bit rates, FLEX include-invalid, the digital-voice mode
  set (DMR, P25 Phase 1, P25 Phase 2, NXDN, D-STAR, Fusion, M17, dPMR), the
  SSTV mode/auto-calibration/slant/offset controls, a P25 Phase 2 scrambler
  seed (`WACN:SYSID:NAC`), and the batch window/hop length (long 512-baud
  pages can be given a wider window).  P25 Phase 2 seed recovery,
  MAC/vendor messages, talker aliases, GPS and voice extraction are handled
  by wavecore; a supplied or recovered seed descrambles the windows.
- The Sessions tab is receive-only: it groups and displays connected-mode
  traffic, but there is no transmit or BBS client yet.
- Remaining consistency follow-ups: shared multimode scheduler/ACARS hold
  inside SDR Studio, per-family protocol option validation, remaining UI
  unit formatting and single-registry decoder metadata generation. Newer
  modes still benefit from more real off-air captures when available.
- Window position restoration uses the Wayland client request, which some
  compositors ignore; KWin normally remembers the last monitor itself. Sizes,
  maximise state, pane widths and decoders restore reliably.
- Transmit is not implemented, including through the KISS monitor server
  (it broadcasts decoded AX.25 frames only). Recordings (IQ, monitored audio,
  per-channel audio, DV voice) can be started manually or by the daily
  recording schedule (multiple start times, each optionally using `HH:MM=MIN`
  for its own duration, optionally replaying an IQ file at each start).
- SIGTERM/SIGINT are treated as a graceful close (stream stopped, config and
  session saved). If the process is killed with SIGKILL, the SDRplay API
  service may need `systemctl restart sdrplay` before the RSP can be opened
  again.

## License and attribution

SDR Studio is free software licensed under the **GNU General Public License,
version 3 or later** (`GPL-3.0-or-later`); see [`LICENSE`](LICENSE).
`wavecore` is fetched as a dependency and is distributed under the same
project licence with LGPL-2.1-or-later Codec 2/FreeDV modules; see its
`THIRD_PARTY_NOTICES.md`. Third-party libraries, optional runtime components
(FFmpeg, SDRplay API, librtlsdr/libhackrf, codecs) and OpenStreetMap tile
attribution are listed in [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md).
Keep those notices and licence texts when redistributing modified sources.

## Legal and regulatory notice

SDR Studio is receive-only and does not transmit. Reception and decoding of
radio signals, codec libraries and trunked-radio protocols may be subject to
local regulations, patents or other rights in some jurisdictions; this
project grants no patent rights and provides no legal advice. Optional codec
libraries are not bundled; review their licences and patent terms before use.
Encrypted traffic is not decrypted by these decoders. This software is
provided **as is**, without warranty; see the licence for details.
