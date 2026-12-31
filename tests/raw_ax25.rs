use sdrstudio::aprs::parse_ax25;
use wavecore::ax25::{Ax25Frame, FrameKind, build_frame};

#[test]
fn inspect_non_aprs_frames() {
    let i_frame = build_frame(
        ("GB7NWL", 1),
        ("M0ABC", 7),
        &[("MB7UJD", 0, true)],
        &[0x00],
        Some(0xCF),
        b"\xff\x01Hello from the BBS\r",
        true,
    );
    let frame = Ax25Frame::parse(&i_frame).expect("I frame parses");
    assert_eq!(frame.kind(), FrameKind::Information);
    let aprs = parse_ax25(&frame);
    eprintln!(
        "I-frame kind={:?} summary={:?} error={:?}",
        aprs.kind, aprs.summary, aprs.error
    );

    let ui_raw = build_frame(
        ("GB7NWL", 1),
        ("M0ABC", 7),
        &[],
        &[0x03],
        Some(0xF0),
        b"Welcome to GB7NWL\r",
        false,
    );
    let frame = Ax25Frame::parse(&ui_raw).expect("UI frame parses");
    let aprs = parse_ax25(&frame);
    eprintln!(
        "raw UI kind={:?} summary={:?} error={:?}",
        aprs.kind, aprs.summary, aprs.error
    );

    let s_frame = build_frame(("GB7NWL", 1), ("M0ABC", 7), &[], &[0x41], None, b"", true);
    let frame = Ax25Frame::parse(&s_frame).expect("S frame parses");
    let aprs = parse_ax25(&frame);
    eprintln!(
        "S-frame kind={:?} summary={:?} error={:?}",
        aprs.kind, aprs.summary, aprs.error
    );
}

#[test]
fn raw_payload_helpers() {
    assert_eq!(sdrstudio::decode::pid_label(Some(0xCF)), "NET/ROM");
    assert_eq!(sdrstudio::decode::pid_label(Some(0xCC)), "IPv4");
    assert!(sdrstudio::decode::printable_payload(b"Hello BBS\r").contains("Hello BBS"));
    assert_eq!(
        sdrstudio::decode::printable_payload(&[0x00, 0x01, 0x02, 0xFF]),
        "00 01 02 FF"
    );
}

#[test]
fn hex_dump_columns_are_aligned_for_short_rows() {
    for len in 1..=40usize {
        let bytes: Vec<u8> = (0..len).map(|i| i as u8).collect();
        let text = sdrstudio::decode::hex_dump(&bytes);
        for line in text.lines() {
            assert_eq!(
                line.len(),
                4 + 2 + 16 * 3 + 1 + 2 + 16 + 1,
                "len {len}: {line:?}"
            );
            assert_eq!(&line[55..57], " |", "len {len}: {line:?}");
        }
    }
}
