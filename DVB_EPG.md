# DVB EPG (EIT/TDT/TOT) implementation notes

SDR Studio derives the "now playing" TV-guide label from the broadcast
transport stream itself; no external guide service is required. EIT (Event
Information Table) and TDT/TOT (Time and Date / Time Offset tables) ride in
the same MPEG-TS that the DVB-T/T2 receivers already recover.

## Tables used (ETSI EN 300 468)

| Table | PID | Purpose | Handling |
|---|---|---|---|
| EIT present/following actual TS | `0x12` | `table_id 0x4E`: current and next event per service | primary "now playing" source |
| EIT schedule actual TS | `0x12` | `table_id 0x50..0x5F`: short schedule per service | name/description fill and time fallback |
| EIT present/following/schedule other TS | `0x12` | `0x4F`, `0x60..0x6F` | ignored (other multiplexes) |
| TDT | `0x14` | `table_id 0x70`: 40-bit MJD + BCD UTC now | stream clock |
| TOT | `0x14` | `table_id 0x73`: UTC now + local offset descriptor | stream clock (CRC checked) |

Each EIT section carries a `service_id` and events with `event_id`,
UTC start (MJD + BCD hh/mm/ss), BCD duration, 3-bit `running_status`
(4 = running), `free_CA_mode` and descriptors:

- `short_event_descriptor` `0x4D`: language, event name and short text —
  supplies the programme label.
- `extended_event_descriptor` `0x4E`: longer description, parsed into
  `EpgEvent::description` for future detail views.

Times are UTC, so comparison against the stream's TDT/TOT clock is
timezone-independent and recorded-IQ replay labels the programme that was
airborne when the recording was made.

## Implementation map

- `wavecore/src/ts.rs`: `SectionAssembler` extracts every section in a TS
  packet; `TsParser` parses EIT on PID `0x12` and TDT/TOT on PID `0x14`,
  storing `EpgEvent` values and exposing `events()`, `current_event()`,
  `current_programs()`, `now_unix()` and `tot_unix()`. SDT parsing accepts
  only SDT-actual (`table_id 0x42`) so services from other multiplexes do
  not leak into the programme list.
- `wavecore/src/dvbt.rs`, `wavecore/src/dvbt2.rs`: `epg_events()`,
  `current_programs()`, `epg_now()` on both receivers; `dvbt`/`dvbt2` CLIs
  print the current programme beside each service.
- `sdrstudio/src/decode.rs`, `sdrstudio/src/multiscreen.rs`: DVB engines
  publish the current-programme map into `DvbTHub`; `DvbTProgram` carries
  `now_playing`.
- `sdrstudio/src/ui/app.rs`, `sdrstudio/src/ui/multiscreen.rs`: programme
  rows show the current programme after the channel name; multiscreen tiles
  show `channel · programme`; the single-channel full-window view shows
  `channel name · programme number · programme name`.

## Behaviour and limitations

- **No extra tuning or network:** EIT/TOT are small PSI streams already in
  the multiplex, shared by DVB-T and DVB-T2; no API key or network access.
- **Broadcaster-dependent coverage:** UK Freeview multiplexes carry
  present/following EIT for every service; some local/community or data
  services omit descriptors or send only schedule tables. Services without
  EIT keep the plain channel-name label.
- **Latency and depth:** present/following repeats every few seconds; the
  implementation prefers the `running_status = 4` event and falls back to
  schedule entries by start/duration. Stored schedule depth in test captures
  was roughly one day, not a seven-day guide. A grid UI would need to cache
  events over time; the parser already retains every collected `EpgEvent`
  (service, event id, UTC start/end, running status, name, description).
- **DVB-T/T2 only:** DVB-C/S receivers are not implemented. EIT-other
  (`0x4F`, `0x60..0x6F`) is deliberately ignored.
- **Not yet surfaced:** content descriptors (`0x54`, genre/age rating) are
  present in the stream but not shown in the UI.

## Reference capture evidence

A 562 MHz local-TV multiplex capture (20.4 s, ~122k TS packets, decoded with
wavecore's DVB-T receiver; the local capture file is not distributed with
the repository) contained:

- 3,517 packets on PID `0x12`: 322 EIT present/following (`0x4E`) and
  98 + 88 schedule sections (`0x50`, `0x51`) for 16 services.
- 41 packets on PID `0x14` carrying TDT (`0x70`) and TOT (`0x73`).
- Present events for all 16 services with real programme names; the parser
  handled multi-section PID packets, pointer fields, sections split across
  packets, duplicate present/schedule entries for the same event and
  schedule sections whose `running_status` was 0 (present/following status
  wins).
