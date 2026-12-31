# Contributing

Bug reports, screenshots, decoder/UX improvements and focused pull requests
are welcome.

## Development setup

```sh
sudo apt install build-essential pkg-config libasound2-dev \
  libavcodec-dev libavutil-dev libswscale-dev libavfilter-dev
cargo build --release
cargo test --release
```

SDR Studio depends on [`wavecore`](https://github.com/dustify-slopwerke/wavecore) via a
pinned git dependency. For local development against a sibling
`../wavecore` checkout, add a Cargo patch override in your local Cargo
configuration (do not commit it), or pin/update the dependency when testing a
new wavecore revision.

Optional runtime pieces (not needed to build): SDRplay API 3.x, `librtlsdr`,
`libhackrf`, `libmpg123`, `libfdk-aac`, `libcodec2`, `mbelib`; see
`THIRD_PARTY_NOTICES.md`.

## Before sending a change

- Run `cargo test --release` and keep it green. The network tile-fetch test is
  ignored by default.
- Keep DSP/UI invariants in mind: update `tests/` or module tests for decoder,
  export, persistence and playback changes.
- Do not commit personal recordings, `config.toml`, `session.json`, device
  serial numbers or local paths; use placeholders in docs/examples.
- New third-party code/tables must be licence-compatible with
  GPL-3.0-or-later and documented in `THIRD_PARTY_NOTICES.md` or an SPDX header.
- By contributing, you agree your changes are licensed under
  GPL-3.0-or-later.

## Reporting issues

Include the version/commit, Linux/desktop/graphics environment, radio backend,
steps to reproduce, expected vs actual output and relevant logs. Redact
callsigns, locations, IP addresses and recordings you do not wish to share.
