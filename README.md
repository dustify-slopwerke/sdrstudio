# SDR Studio

![CI](https://github.com/dustify-slopwerke/sdrstudio/actions/workflows/ci.yml/badge.svg)

A digital-first SDR receiver for Linux, built on the
[`wavecore`](https://github.com/dustify-slopwerke/wavecore) softmodem library. SDR++ is
the UX reference point; the difference is priority: the spectrum and waterfall
are there to *find* signals, while the packet feed, decoded fields, per-burst
diagnostics and replayable audio are the product.

The primary protocol is **APRS** (AX.25 UI frames, Bell 202 AFSK, 1200 baud).
The same decoder recovers any AX.25 traffic, including the 1200-baud packet
activity around 144.950 MHz, and a 9600-baud G3RUH mode is available for 9600
packet networks. The same decoder fleet also runs pager, aviation and digital
voice decoders from `wavecore`: **POCSAG**, **FLEX**, **ACARS**, and the
4800-symbol/s digital voice modes (DMR, P25 Phase 1/2, NXDN, D-STAR, System
Fusion, M17 and dPMR), which are auto-detected by their sync words.
Additional wavecore decoders cover AIS, ADS-B, marine DSC, ERMES, MPT1327,
MDC-1200, DAB Mode I (FIC metadata plus DAB MP2 / DAB+ HE-AAC audio on the
monitor mix, with a searchable picker of discovered services in the decoder
panel), DVB-T television multiplexes (TPS lock, PAT/PMT/SDT programme list,
service audio and a separate multiscreen window showing every programme's
decoded H.264/MPEG-2 video), DVB-T2 television multiplexes (P1/L1 lock,
PLP list, PAT/PMT/SDT programme list, MP2/AAC-LATM audio and the same
multiscreen H.264/MPEG-2 video window, with EIT present/following TV-guide
labels), ISM sensors (433 MHz weather
stations, TPMS and energy monitors, channelised OOK weather/rain sensors and
unrecognised OOK burst reporting with carrier frequency, plus 864 MHz 50 kbit/s beacons and
870–876 MHz Silver Spring Networks mesh frames), TETRA downlink, analog
VOR/ILS/marker beacons, time
signals (DCF77, WWVB, WWV/WWVH, MSF, JJY, BPC), HF text/image modes and the
FreeDV 1600/700C/700D coherent voice modems.  Analog **NFM voice**, **AM voice**
(airband/broadcast envelope detector) and **WFM broadcast** modes are also
available; WFM decodes stereo MPX audio and
RDS/RBDS metadata (PI, PTY, PTYN, PS, RadioText in the EBU Latin character set, RadioText+ content tags with now-playing artist/title in the status bar, RDS2 Enhanced RadioText in UTF-8/UCS-2 with eRT+ tags, Long PS, EON other-network info (PS/AF/PTY/TA/linkage/PIN/broadcaster data), slow-labelling language/ECC/PIN/country/TMC-id/EWS, named ODA applications, AF, TP/TA/MS and DI flags, clock/date).

## Hardware

| Backend | Status | Notes |
|---|---|---|
| SDRplay RSP1B (API 3.15) | **Verified on hardware** | Direct `libsdrplay_api` bindings; no SoapySDR required |
| RTL-SDR (librtlsdr) | Implemented, untested on hardware | 8-bit IQ expanded to the common 16-bit ring |
| HackRF One (libhackrf) | Implemented, untested on hardware | 2–20 MS/s, LNA/VGA/amp controls |

The SDRplay API service (`sdrplay_apiService`) must be running. Backends are
loaded at runtime, so the app still starts if one is missing and other devices
remain selectable.

## What it does

- Live spectrum and waterfall with direct manipulation (FFT size 1024–16384,
  spectrum smoothing, peak hold and waterfall rows/s are adjustable live in
  Settings and persisted):
  - click to move the active VFO,
  - click another channel's passband to select that decoder,
  - drag inside a channel's passband to move that channel's VFO, or drag its
    edge (`↔` cursor) to resize the passband around the fixed channel
    frequency,
  - hovering or dragging a passband also overlays its envelope (edges and
    centre line) on the waterfall to help align the signal and tuning,
  - drag elsewhere to pan the hardware centre,
  - double-click to recentre,
  - scroll to zoom around the pointer frequency without retuning the radio
    (the view pans within the captured band; the toolbar `Fit` button resets
    the span and recentres),
  - bandwidth presets follow the active decoder mode (6.25–50 kHz narrowband, 100–400 kHz for WFM broadcast),
  - **Seek ‹/›** in the toolbar jumps the active VFO to the next strong carrier
    above or below (power averaged over the channel bandwidth); with no
    decoders configured it recentres the hardware instead.  **SCAN** repeats
    seek every 3 s (Settings → Spectrum has a persisted **SCAN dwell**
    slider), wrapping to the low edge when none is found or stopping on
    manual tuning.
- **Multiple simultaneous decoders** anywhere inside the visible bandwidth.
  Each channel has its own VFO, filter width, audio chain, squelch, packet
  stream, audio history and SNR. Up to 31 channels (bounded by the 32-bit
  monitor mask). Clustered channels share a wideband halfband front-end, which
  roughly halves the DSP cost at 5–10 MS/s.
- VFOs are absolute-frequency locks while **lock VFOs** is checked: moving
  the hardware centre (drag, centre field) re-derives every channel offset so
  VFOs do not move, and a centre or sample-rate change that would push one
  outside the sampled band is refused with an explanation. Uncheck it to let
  the band (and its VFOs) shift with the centre for large retunes. VFOs can
  sit near the band edges (2% margin), and the last decoder can be removed;
  use `+ Decoder` to add one. The VFO field and ±1 kHz buttons give exact
  channel tuning, and channel markers are click-selectable at any zoom.
- **Presets**: the toolbar **Presets: <name>** button shows the last selected
  preset (or `Presets` when none is selected) and opens a compact menu to
  switch presets, use quick band tuning, or manage them without leaving the
  toolbar. Save the current centre frequency, sample rate and decoder fleet
  under a name (for example one per band or band section), create a new one
  with **New**, rename or delete, or switch with `Ctrl+1…9` (the alphabetical position in the preset menu). Each preset remembers which decoders were audible.
  Presets persist in the app config; applying one retunes the hardware and
  swaps the decoders in place while the SDR keeps streaming. Only a preset
  with a different sample rate restarts the stream.
- **DVB-T / DVB-T2 multiscreen**: with the **DVB-T** or **DVB-T2** decoder
  selected on a wideband
  IQ channel (10 MS/s, centred on the multiplex), the decoder locks the
  OFDM signal (DVB-T 8K/2K or DVB-T2 T2-base SISO), recovers the transport
  stream and programme list, and decodes the selected programme's
  MP2/ADTS-AAC/AAC-LATM audio into the monitor mix. **Open
  Multiscreen** launches a separate native, resizable and maximisable window
  that lays all programmes out in an adaptive 16:9 grid (centred partial rows,
  TV first then radio cards). Clicking a tile selects that programme's audio
  and turns monitoring on; the hover expand button or a double-click opens the
  channel full-window, and **Grid** or Escape returns to the grid. The
  window's position, size, maximised state and selected tile persist across
  runs, and video decoding only runs while the window is visible (H.264 and
  MPEG-2 via system FFmpeg/libswscale). Audio and video PES share a
  PTS-driven playout timeline anchored on the monitor sound-card clock, so
  audio/video stay aligned through jitter and recordings. DVB EIT/TDT/TOT
  tables in the multiplex supply the current programme name: programme rows
  show `id  kind  channel · programme`, multiscreen tiles show
  `channel · programme`, and the single-channel full-window bar shows
  `channel · programme number · programme`. See
  [DVB_EPG.md](DVB_EPG.md) for EPG details and limitations.
- **SSTV slow-scan television**: the shared wavecore SSTV decoder runs
  live on a channel with mode override, automatic passband calibration,
  slant correction and manual offset persisted per channel. Live diag shows
  the picture building row by row with VIS/leader/line timing/quality
  diagnostics; Packet and Packet diag keep the completed picture and
  diagnostics. A trailing 45.45-baud FSK callsign ID is paired with the
  completed picture in one feed event (standalone IDs still report), and
  finished pictures auto-save to `exports/` (partial pictures get a
  `-partial` suffix).
- **FMT frequency calibration**: the **Frequency calibration (FMT)** decoder
  runs on USB product-detector audio and measures the precise frequency,
  offset and ppm error of a steady tone near 1000 Hz each averaging window;
  expected tone and window are adjustable in the decoder panel and persisted
  per channel.
- **Multiple monitored channels**: the `AUD` button in the decoder panel adds
  or removes that decoder from the sound-card mix, so several analog and
  digital-voice channels can be heard at once. The engine sums them with
  automatic per-channel gain and headroom, and each channel has a **Monitor
  volume** slider in the decoder panel for balancing levels; DV speech from the
  mbelib/codec2 decoder is resampled into the same mix. A block limiter
  (instant attack, ~1 s release) keeps the summed output below full scale. The audible-channel
  selection is persisted, so the mix survives restarts and stream changes
  (removed channels drop out automatically). A **HEARD** row in the
  left decoder panel names the call, talkgroup or unit last decoded on each
  monitored decoder (callsigns for D-STAR/Fusion/M17, TG/SRC for trunked
  modes), fading after six seconds.
- Third-party APRS packets render their inner fields recursively in the detail
  pane, and feed search includes inner third-party source/summary/payload.
- APRS parsing: uncompressed and compressed positions, Mic-E, weather,
  messages/bulletins, objects, items, status, telemetry, timestamps,
  third-party packets, NMEA, PHG/DAO and digipeater paths.
- **Conventional AX.25 packet networks** alongside APRS: I/S/U frame types,
  N(S)/N(R), poll/final, control and PID decoding (NET/ROM, IPv4, ARP, …),
  printable payload or hex preview. The feed **show** filter is a searchable decoder
  tree grouped by category; it lists only modes received in the current feed
  and can select an entire top-level group or one specific mode.
  A **Sessions** tab groups connected-mode frames by station pair, tracks the
  link state from SABM/UA/DM/DISC, counts I-frames/bytes and shows a
  clickable transcript (Copy, CSV or JSON), **All CSV** saves one row per
  session pair; UI/APRS frames stay in the packet feed. The tracker keeps at
  most 256 station pairs (least recently active dropped) and has a **Clear**
  button for the grouped sessions. A **NET/ROM**
  tab collects NODES broadcasts (PID 0xCF): each heard node's mnemonic,
  broadcasting station, broadcast count and advertised neighbour routes with
  quality, updateable/clearable in place, with multi-term filtering and
  filtered CSV export (one row per route).
  A **WX** tab collects APRS weather stations: latest temperature, wind
  direction/speed/gust, humidity, pressure, rain, luminosity and snow,
  per-station reading history with delta/trend markers between the last two
  reports, miniature temperature/pressure sparklines, filtering,
  click-to-select packet and double-click-to-tune, and filtered CSV export of
  every stored weather reading.
  A **TLM** tab does the same for APRS telemetry: latest sequence number,
  analog channel values, digital bits and comment, per-station history with
  per-channel deltas between the last two reports and mini channel
  sparklines, filter, click/select, double-click-tune, and filtered CSV
  export with dynamic channel columns.
  AX.25 packet channels run the full A+ detector bank by default for weak
  signals.
- **Analog voice and broadcast channels**: narrowband FM voice, AM voice
  (airband/broadcast envelope detection, monitor-only) and wideband FM
  broadcast (live stereo MPX and RDS/RBDS are decoded from the composite
  discriminator output, with stereo L/R routed to the monitor when the output
  device supports it, with configurable de-emphasis, defaulting to 50 µs).
  AM/SSB/DSB analog voice passes through a carrier-gated audio AGC that lifts
  weak-but-clean carriers to a normal listening level without pumping up the
  noise floor when no carrier is present.  The carrier gate smooths in-channel
  SNR on the audio timeline with hysteresis, so weak SSB voice does not toggle
  between boosted and unity gain; SSB/AM channels default to a 2 dB monitor
  squelch with 1.5 dB hysteresis and a 1.5 s analog hangover.
  Per-channel audio recording for WFM is stereo WAV (and recorded WAVs play
  back in stereo). WFM channel labels show the received RDS station name when no explicit label is set, and the window title shows the active frequency and RDS status.  The decoder panel and status bar show stereo-pilot state
  and RDS PI, PTY/PTYN name, PS, RadioText (with RadioText+ item/artist/title tags), TP/TA/MS flags, clickable alternative and EON other-network
  frequencies, UTC/local clock/date, validated and single-bit-corrected RDS
  group counts, Copy RDS / Copy RDS JSON / Save RDS JSON actions, and an RDS status log of stable changes (persisted to `~/.config/sdrstudio/rds-log.json`, a filter box using the shared query syntax, click an entry to retune, Copy log (JSON) / Copy CSV / Save log to `exports/rds-log-<UTC>.json` / Save CSV (all respecting the active filter), or Clear).
- **Pager, ACARS and digital voice channels** alongside AX.25: POCSAG
  (512/1200/2400 baud), FLEX (1600/3200, 2- and 4-level), ACARS (2400 baud
  AM-MSK, with an AM envelope detector on that channel) and DMR / P25 Phase 1
  / P25 Phase 2 / NXDN / D-STAR / Fusion / M17 / dPMR. Batch protocols decode
  in 4-second windows
  with 50% overlap, so a burst crossing a window edge is still decoded whole,
  and duplicate reports from overlapping windows are suppressed. The feed
  **show** filter uses the same grouped decoder tree over received modes (whole
  category or individual mode), so modes such as FT8 and WSPR group under
  Weak Signal rather than Digital Voice. The detail pane renders
  protocol-native fields (capcodes, page text, aircraft/flight IDs,
  talkgroups, colour codes, slots, NAC/RAN/DG-ID, frequencies).
  A decoded digital-voice grant that carries a traffic-channel frequency
  (P25 IDEN-resolved grants, DMR Tier III) offers a **Tune to …** button in
  the detail pane: inside the visible band it moves the active VFO, outside
  it recentres the receiver on the grant. The **FOLLOW** pill in the top bar
  does the same automatically for every grant (with a 750 ms debounce and a
  12.5 kHz dead band so repeated bursts do not retune). Digital-voice bursts repeat every
  20–30 ms, so the feed collapses
  same-category frames to about one row per second; a new talker, talkgroup,
  slot or grant is still reported immediately.
- **KISS monitor server**: Settings → KISS MONITOR SERVER optionally
  listens on a configurable TCP port (default 8001) and broadcasts every
  decoded AX.25 frame as a KISS `CMD_DATA` frame on port 0 to connected
  clients, so external APRS/packet programs can attach as monitor-only
  clients. Settings has a **Localhost only (127.0.0.1)** option (default
  on; uncheck to listen on all interfaces), shows the bound address, live
  client count and frames actually delivered to clients; the toggle, port
  and bind choice persist, and client transmit is ignored (receive-only).
  The status bar shows the listening port and client count.
- **APRS-IS client**: Settings → APRS-IS UPLOAD optionally runs an APRS-IS
  connection using `wavecore::aprs_is`. Server, callsign, passcode (with
  **Compute passcode**), filter and duplicate window are persisted; the
  toggle starts/stops the background client. Decoded APRS frames are
  uploaded as TNC2 lines (frames sourced from the login callsign are skipped
  and duplicates heard through different digipeaters are suppressed for the
  configured window), while server lines matching the filter are parsed and
  added to the feed as APRS-IS packets on a synthetic `APRS-IS` channel
  (station list/map update from them, and they are not re-uploaded or sent to
  KISS clients).  Duplicate bodies heard on RF and then via APRS-IS (or
  repeated within 60 s) are ingested once.  The feed channel filter offers `APRS-IS` alongside RF
  channels.  The status line shows connection state, server login response,
  uploaded / duplicate / dropped counters and incoming received / queued /
  overflow counts.  The status bar shows an `APRS-IS · N↑ M↓`
  (uploads and received server lines; connected, amber when the server login response is unverified),
  `APRS-IS connecting` or `APRS-IS offline`, with server/login/counter and
  last connection error hover details.
- **PSK Reporter (optional)**: Settings → PSK REPORTER uploads decoded
  weak-signal reception spots (WSPR, FT8, FT4, FST4, FST4W, Q65, JT9, JS8)
  to PSK Reporter over UDP using `wavecore::pskreporter`. The feature is off
  by default; receiver callsign, Maidenhead locator (blank derives from the
  Home QTH), antenna text, server/port, test-listener choice and enable state
  are persisted. Each datagram carries the receiver record and sender records
  with callsign, locator, RF frequency (channel VFO + audio offset), mode,
  per-message SNR and slot-start UTC. The background sender follows the
  service limits: a constant UDP source port and stream ID, descriptors in
  the first three datagrams and hourly, one datagram per five minutes unless
  full (with randomized jitter so slot-boundary decodes do not align sends to
  the clock), per-callsign suppression for five minutes and unchanged
  callsign/mode/band suppression for an hour, and MTU-safe record chunks.
  Only live RF decodes are reported; IQ/audio playback, restored session
  packets and APRS-IS traffic are excluded. A test-listener checkbox switches
  the endpoint to `report.pskreporter.info:14739` for inspection with
  `psk-analysis.pl`; Settings shows sent/pending/duplicate/dropped/failed
  counters and the next-send countdown, and Diagnostics includes the reporter
  state.
- **Spectrum and waterfall snapshots**: Diagnostics → SPECTRUM SNAPSHOT →
  **Save spectrum PNG** writes the current spectrum view (dB grid, trace,
  channel markers and bandwidth bars, 960×420 RGB) to
  `exports/spectrum-<UTC>.png`; **Save waterfall PNG** writes the current
  waterfall history (newest row at top, active colormap and noise-floor
  scaling) to `exports/waterfall-<UTC>.png`.  Both use pure rendering
  helpers with PNG tests.
- **Sound-card output picker**: Settings → Audio output lists every cpal
  output device (plus "System default"), persists the choice, and switches
  live without restarting the SDR or the decoders. A saved device that has
  disappeared falls back to the system default with a message.
- **Monitored-audio recording**: `Record monitored audio` in the settings
  panel writes the sound-card output (live monitored channel audio and
  packet replays) to a WAV in `~/.config/sdrstudio/recordings`.
- **Recorded WAV playback**: Settings → AUDIO PLAYBACK lists the eight newest
  WAV files in the recordings directory with sizes and Play buttons. 16-bit
  PCM and 32-bit float WAVs are mixed to mono, resampled to 48 kHz with the
  live cubic resampler, and played through the monitor output (live audio is
  muted until playback ends or Stop is pressed; empty/unsupported files
  report an error).
- **DV voice recording**: `Record DV voice` synthesizes live DMR/dPMR/NXDN/
  Fusion/P25/D-STAR/M17 voice frames through the library's mbelib/libcodec2
  bridge (an error is shown if the codec library is absent). Each decoder
  gets its own 8 kHz WAV (`voice-CH<id>-<UTC>.wav`) in
  `~/.config/sdrstudio/recordings`, so simultaneous talkgroups stay separate.
- **Raw IQ recording** from the DSP tap (`Record raw IQ` in the settings
  panel, or `rsp-probe --record-dir DIR`): interleaved little-endian 16-bit
  samples with a JSON sidecar carrying the sample rate and centre frequency.
- **IQ file playback**: the settings panel replays a recording through the
  full DSP/decoder chain (`Play IQ file`, or `Latest recording`); the file's
  sidecar supplies rate and centre frequency. Raw i16, cu8 (dsd-neo
  fixtures) and f32 files are accepted, with the current radio settings
  used when no sidecar exists. Playback is paced at the file's rate. The
  same replay runs headless: `rsp-probe --play FILE` prints packets and
  exits at the end of the recording; `rsp-probe --json` emits packet, status
  and done JSON Lines for automation.
- **CSV/JSON export**: the feed's `CSV` button writes the currently shown
  packets (protocol filter and search text applied) to
  `~/.config/sdrstudio/exports/feed-<UTC>.csv`, quoting free-text fields so
  payloads and summaries survive a spreadsheet import. The `JSON` button
  writes the same selection as a pretty-printed JSON array with common feed
  fields, raw hex, structured APRS data (position/symbol/weather/telemetry/
  message/object/status), and decoded DV frame metadata.
- Feed timestamps include UTC date/time in exports and the viewer; the
  frequency column uses a fixed four-decimal MHz format (with
  station-specific frequencies when known), columns auto-size, and the top-bar
  memory readout uses MB/GB. AM channels expose de-emphasis and carrier-gated
  AGC controls. FT8/FT4/WSPR resolve callsign hashes learned from decoded
  messages and report per-message SNR aligned with WSJT-X estimators; the
  zoomed waterfall resamples full-resolution FFT rows and live diagnostics
  draw a dashed centre line for centre-tuned modes.
- Per-channel activity counters (bursts seen vs packets decoded) so weak
  traffic that is not yet readable is still visible in diagnostics.
- Packet feed with time, source, path, destination, type, summary, per-burst
  SNR and confidence/repair flags. Every packet is colour-striped by decoder;
  the full decoded **SUMMARY** is repeated at the top of the detail pane so
  long summaries are not truncated by the table column.
  **Pause feed** freezes the table at the current newest packet while
  decoding, station tracking, sessions and KISS output continue; the count
  shows how many new packets arrived while paused and resume reports them,
  returning to the newest packet when follow-newest is enabled (separate
  from the waterfall freeze setting).
- Detail pane: decoded APRS fields, link/path, raw payload, hex dump,
  Copy source / path / monitor line / raw hex / structured JSON / APRS
  summary buttons,
  hypothesis branch, burst SNR, confidence, repair count.
- **Hear the data**: replay the captured audio for any packet still inside the
  3-minute history, or save it as a WAV. Playback is isolated from live audio,
  fades in/out, and a second click replaces the burst instead of stacking it.
- APRS map with drag-to-pan, pointer-centred scroll zoom, double-click/Fit to
  return to auto-fit, station tracks, home QTH and distance/bearing; station
  marker tooltips include the latest packet SNR. Live
  APRS objects and items with positions are plotted too (distinct colour,
  comment/source label), update in place as new reports arrive, disappear on
  a kill packet, honor the station filter, and can be clicked to select
  their latest packet. The Stations tab also lists live objects below the
  station list (click to select, double-click to tune, distance/bearing when
  home is set) and a DV GNSS POSITIONS section (source · mode, distance,
  coordinates, grid on hover, click to select), and station GPX export includes positioned objects as
  waypoints. Moving objects retain a 64-point track that is drawn on the map
  and exported as GPX tracks; DV GNSS positions and their tracks are exported
  as GPX waypoints/tracks too. Digital-voice GNSS fixes (D-STAR slow-data NMEA,
  M17 META, etc., from `metadata.latitude/longitude`) are plotted as tracked
  map markers keyed by source callsign, selectable on click and matched by
  the station filter (call/mode/grid/coordinates). Positions show a Maidenhead grid in hover
  text (stations and objects) and the APRS detail pane, and grid/coordinate
  terms work in station/object filters. The map bar has persisted **Labels** and
  **Tracks** toggles
  (labels off still shows the selected marker's label and hover tooltips),
  plus **Center selected** to pan/zoom to the selected packet's station or
  object, a **Home** button to center on the home QTH, the home Maidenhead
  grid locator (e.g. `IO91wm`), and −/+ zoom buttons.
- Diagnostics: the right-hand detail pane has three tabs: **Packet** (decoded
  fields for the selected packet), **Packet diag** (the selected packet's
  reception metadata plus its retained burst waveform, eye diagram, spectrum,
  spectrogram and constellation; it never falls back to live channel data),
  and **Live diag** (live receiver metrics, SNR history, audio
  waveform/eye/spectrum/spectrogram and RF spectrum for the active channel;
  works with no packet selected, e.g. WFM or DVB-T). DVB-T/T2 live diag adds
  equalised constellation/MER scatter plus modem counters (CFO, timing shift,
  RS/FEC, frame/decode errors, P1/IDs); DAB live diag adds DQPSK
  constellation/MER, coherence, CFO, FIB CRC totals and ensemble/service
  state. WSPR Type-3 hashed callsigns resolve from callsigns learned in
  Type-1/2 decodes (persisted in `~/.config/sdrstudio/wspr-hashes.txt`).
  FFT time, decoder timing, sample drops, ADC overloads, noise
  floor, peak deviation, frequency error, per-channel SNR and burst counts,
  an active-channel SNR history sparkline (latest/min/max and samples), plus
  a traffic summary (feed total, repaired count, protocol mix with
  counts/shares, and top stations by packet count).
  The tuner gain reported by the hardware is shown next to the rate, and the
  overload indicator only reads ADC OVERLOAD while the condition is active;
  a cumulative count is labelled as past events. Top bar shows app CPU share
  and resident memory. The primary SNR readout (channel chip, spectrum
  meters strip and diagnostics) is conventional in-channel SNR: true in-band
  power above true in-band noise (`channel_power_db − noise_total_db`), so an
  idle channel reads near 0 dB; it also drives the analog voice squelch and
  AM/SSB AGC gate. Peak-bin SNR (peak bin power above the in-band noise floor,
  corrected for FFT peak-selection bias) is shown alongside as "peak-bin" in
  the diagnostics, and is the metric used for per-packet burst SNR (packet
  detail, station sorting/rows, exports and the diagnostics SIGNAL HISTORY
  sparkline); the correction lowers it by roughly 7 dB at the default channel
  FFT sizes. **Copy diagnostics** puts a text report of hardware,
  gain config, channels, decoder stats, RDS and feed counts on the clipboard;
  **Save diagnostics** writes it to `exports/diagnostics-<UTC>.txt` for bug
  reports; the report also includes the app version, audio output device,
  KISS monitor and APRS-IS status.
- **SDRplay gain controls** (top toolbar, right of the sample-rate dropdown):
  **Auto gain**, **LNA**, **IF** and **Hardware AGC**. Auto gain walks gain
  toward maximum sensitivity (low IFGR/LNA state) and reacts to tuner overload
  events by adding IF gain reduction (6 dB steps, then LNA state). After a
  quiet period it recovers slowly to a remembered safe ceiling which relaxes
  over time; the hardware AGC is disabled while it is active. The toggle
  persists with the gain settings. Auto gain uses the overload event
  counter/edge rather than a latched active flag, and its learned ceiling is
  reset only after tuning settles, so dragging across a broad range cannot
  ratchet the gain to minimum.
- **Filter query syntax** (feed, stations, messages, sessions, objects, WX
  and TLM views): whitespace-separated terms are ANDed, double quotes keep
  spaces in a phrase (`"hello world"`), and a leading `-` excludes matches
  (`m0abc -pocsag`). Feed search also matches channel number (`ch2`),
  channel label, frequency in MHz (`144.8000`), DV metadata, and
  `encrypted`/`emergency` tags; station filters also match weather text.
- **In-app Help** is scrollable and documents spectrum/packet controls,
  filter syntax, left tabs, recording/playback, presets/monitoring,
  multi-protocol channels and the KISS monitor server.
- **Clipboard and context menus**: copy buttons and Ctrl+C/X/V exchange
  text with other applications; right-click text fields show Cut / Copy /
  Paste / Select all, and selecting label text offers a Copy menu and
  publishes the selection to PRIMARY for middle-click paste.
- UI state is remembered: window size, maximise state, pane widths, tuning,
  gain, home coordinates, decoders (frequency, mode, filter, A+/repair) and the
  active channel. The packet feed, station list, map tracks and selected
  packet are also restored from the previous session; batch-protocol packets
  (pagers, ACARS, digital voice) keep their feed fields too, with a
  “restored” detail pane. Per-burst audio is not retained across sessions.
  Everything autosaves every 20 s and on a clean exit.
- **Optional OpenStreetMap tiles**: the map's *Map tiles* checkbox fetches only
  the visible z/x/y tiles in a background thread, caches them in
  `~/.cache/sdrstudio/tiles`, draws them under a dark overlay, and shows the
  required © OpenStreetMap attribution. Off by default; the Mercator grid and
  station plots work identically without network access. The map's pan/zoom
  position is persisted across restarts, and the panel shows tile cache
  status with a **Clear cache** button.
- The map draws the selected packet's path through any digipeaters whose own
  positions are known, numbered in path order.

- **Settings and channel controls**: the Settings window scrolls and uses
  two columns on wide viewports. The left panel is split vertically: the top
  decoder panel has a decoder dropdown, a searchable collapsible MODE/+ Decoder
  category tree with concise leaf names, plus the selected decoder's CHANNEL DSP
  controls (optional channel label, channel bandwidth 5–50 kHz, de-emphasis,
  audio filter, monitor squelch threshold and monitor volume), mode-specific
  options, live info and RDS metadata; the bottom half keeps the Stations,
  Sessions, Messages, WX, TLM, NET/ROM, Map and Debug tabs. Channels are numbered densely CH1..CHn as decoders are added or
  removed.
- **Per-channel audio recording**: record the demodulated audio of one or
  all channels as 48 kHz WAVs (stereo for WFM, mono otherwise); per-row
  Stop/Stop all, recording list, and a status-bar REC indicator cover all
  active recorders. Monitor-mix recording follows the output device's
  channel count, and WAV playback preserves mono/stereo.
- **Recording schedule** (per-entry durations, timed IQ playback):
  Settings → RECORDING SCHEDULE accepts `HH:MM` or `HH:MM=MIN` entries
  (comma/space/semicolon-separated; `=MIN` overrides the default duration up
  to 1440 minutes) and starts selected recordings (raw IQ, monitored audio,
  per-channel audio, DV voice) and/or **Play IQ file** (replaying the path in
  the IQ PLAYBACK box) at one or more local times per day for a chosen
  duration, shows a live countdown, and stops recordings/playback when it
  expires. A start time that falls inside an active window is skipped
  rather than restarting recordings. The schedule and the IQ PLAYBACK path
  are persisted, and an active timer can be cancelled without editing it. The status bar shows the
  armed times (`SCHED …`) or the active countdown, with sources/duration on
  hover.
- **Feed and exports**: per-channel feed filtering, clear-feed, station
  filter/sort (recent/nearest/callsign/packets/strongest SNR; filter also applied to the
  map; station/object filters also match the Maidenhead grid locator,
  coordinates, `chN` channel number and frequency in MHz; station rows show
  the latest packet SNR and CSV/JSON exports include it), station
  CSV/GPX/JSON export (CSV includes a `grid` column and appends filtered
  objects and latest telemetry, with a `kind` column and `dv_position` rows
  for DV GNSS fixes; JSON carries position/grid, distance/bearing, weather,
  telemetry and tracks, plus `dv_position` entries), station
  hover includes the last-heard time, channel/frequency, Maidenhead grid,
  weather and latest telemetry, APRS
  Messages tab with filter, persisted **to me only**, **threads** and
  **hide ACKs** checkboxes (hide ACKs drops ACK/REJ replies from rows and
  exports while keeping delivery annotations; threads group by conversation
  peer using My callsign,
  bulletins together, otherwise unordered station pairs, ordered by newest
  activity) and CSV/JSON export
  including computed delivery state (an optional **My callsign** in
  Settings highlights messages addressed to you with ★ and a count; original
  messages are annotated `[ACKED]`/`[REJ]` when a matching ACK/REJ is heard;
  CSV gains a `delivery` column and JSON entries gain `delivery`),
  NET/ROM filter and CSV/JSON export (JSON lists nodes with route arrays),
  weather and telemetry tabs with filters and CSV/JSON exports (JSON groups
  all readings per station), session transcript CSV/JSON export (JSON includes
  session state/counters and structured frame objects), session transcript
  CSV export; UI filters persist across restarts. Talker aliases (P25 APX/Harris) appear
  in the HEARD strip, feed/detail panes and feed search.

## Requirements and build

- Linux with ALSA (`pkg-config` + ALSA headers) and a Wayland or X11 desktop
  with wgpu-compatible graphics.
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
  the off-air DV fixture test runs when wavecore's `target/offair` WAVs are
  present (see wavecore's `scripts/offair_check.py`).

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
