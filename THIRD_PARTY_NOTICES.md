# Third-party notices and attributions

SDR Studio is distributed under the **GNU General Public License, version 3
or later** (`GPL-3.0-or-later`); see [`LICENSE`](LICENSE). It depends on the
[`wavecore`](https://github.com/dustify-slopwerke/wavecore) library, which is also
GPL-3.0-or-later with some compatible LGPL-2.1-or-later Codec 2/FreeDV
modules; wavecore's own `THIRD_PARTY_NOTICES.md` lists decoder ports and
upstream references and applies to the linked library as well.

SDR Studio is provided **without warranty**; see the licence for details.

## Optional native/runtime components (not bundled)

- **FFmpeg** (`libavcodec`, `libavutil`, `libswscale`, optionally
  `libavfilter`): used by `src/video_shim.c` for DVB H.264/MPEG-2 video decode
  and scaling. FFmpeg is licensed under LGPL-2.1-or-later or GPL-2.0-or-later
  depending on how it was built; install the matching system packages under
  their terms. Its libraries are linked at build time when the development
  packages are present and video support is optional.
- **SDRplay API 3.x** (`libsdrplay_api`): proprietary SDRplay API loaded at
  runtime by `src/radio/sdrplay.rs`; SDRplay's service, SDK and licence terms
  apply. No SDRplay library or header is distributed here. Install the API
  separately from SDRplay.
- **RTL-SDR** (`librtlsdr`) and **HackRF** (`libhackrf`): optional runtime
  libraries loaded via `libloading`; install them separately under their
  upstream licences (GPL-2.0-or-later). Not bundled.
- **Optional audio codecs**: `libmpg123` (LGPL-2.1-or-later) and
  `libfdk-aac` (Fraunhofer FDK AAC licence; not GPL-compatible and may carry
  patent terms) for DAB/DVB audio; `libcodec2` (LGPL-2.1-or-later) and
  `mbelib` (ISC-style permission with a patent warning) for M17 and other DV
  speech synthesis. All are loaded at runtime, not distributed with SDR
  Studio. Review their licences/patent terms before using them.

## External services and data

- **OpenStreetMap**: optional map tiles are fetched from
  `tile.openstreetmap.org` and are © OpenStreetMap contributors, available
  under the Open Database License (ODbL); the UI displays attribution. Tile
  requests are limited to visible tiles and cached locally; users must comply
  with the OpenStreetMap tile usage policy. Tiles are not redistributed with
  this application.
- **APRS-IS** and **PSK Reporter**: optional network upload/receive features
  connect to those third-party services; their operational policies and data
  terms apply. SDR Studio is not affiliated with or endorsed by them.

## Rust crates

Direct Rust dependencies (`eframe`/`egui`, `cpal`, `clap`, `chrono`, `hound`,
`png`, `ureq`, `rustfft`, `rtrb`, `serde`/`serde_json`, `toml`,
`parking_lot`, `num-complex`, `anyhow`, `libc`, `libloading`, and their
transitive dependencies pinned in `Cargo.lock`) remain under their respective
upstream licences. Run `cargo metadata --format-version 1` or a licence
scanner such as `cargo-deny` to review the exact dependency licence set for a
distribution.

## Attribution summary for decoder/reference work

Most protocol decoders live in `wavecore`, including ports and references to
Dire Wolf, fldigi, Codec 2/FreeDV, WSJT-X/wsprd/JS8Call, OP25, dsd-neo,
MMDVM, SDRTrunk, tvheadend, acarsdec, rtl_433, aptdec and dump1090. Full
per-file attributions, licence names and upstream links are in
<https://github.com/dustify-slopwerke/wavecore/blob/main/THIRD_PARTY_NOTICES.md>.
Keep that file and the applicable licence texts when redistributing SDR
Studio or its binaries.

## Legal and regulatory notice

SDR Studio is receive-only and does not transmit. Radio reception, codec
libraries and trunked-radio protocols may be subject to local regulations,
patents or other rights in some jurisdictions; this project grants no patent
rights and provides no legal advice. Encrypted traffic is not decrypted by
these decoders. This software is provided **as is**, without warranty.
