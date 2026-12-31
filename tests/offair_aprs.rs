//! Regression tests built from a real off-air APRS reception on 144.800 MHz
//! (MB7UKR, Norfolk).  Keeps the Mic-E path honest against field data.

use sdrstudio::aprs::{AprsKind, parse_ax25};
use wavecore::ax25::{Ax25Frame, build_ui_frame};

#[test]
fn off_air_mic_e_packet_decodes_position_and_path() {
    let info = b"'vA$l #/]Covering the Norfolk-Suffolk border       =";
    let raw = build_ui_frame(
        ("MB7UKR", 0),
        ("FCCWR8", 0),
        &[("MB7UJD", 0, true), ("WIDE3", 0, true)],
        info,
    );
    let frame = Ax25Frame::parse(&raw).expect("frame parses");
    let packet = parse_ax25(&frame);
    assert_eq!(packet.kind, AprsKind::MicE, "summary: {}", packet.summary);
    let pos = packet.position.as_ref().expect("Mic-E position");
    assert!((pos.lat - 52.4547).abs() < 0.001, "lat {}", pos.lat);
    assert!((pos.lon - 0.6180).abs() < 0.001, "lon {}", pos.lon);
    assert!(pos.mice);
    assert_eq!(packet.dest, "FCCWR8");
    assert_eq!(packet.path.len(), 2);
    assert!(packet.path[0].used);
    assert!(packet.summary.contains("MB7UKR"));
}
