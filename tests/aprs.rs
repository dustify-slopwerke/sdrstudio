//! Integration tests for the APRS 1.0.1 information-field parser.

use sdrstudio::aprs::{AprsKind, AprsPacket, Position, TimestampKind, parse_ax25};
use wavecore::ax25::{Ax25Frame, build_ui_frame};

fn parse_with(
    src: (&str, u8),
    dest: (&str, u8),
    digis: &[(&str, u8, bool)],
    info: &[u8],
) -> AprsPacket {
    let raw = build_ui_frame(src, dest, digis, info);
    let frame = Ax25Frame::parse(&raw).expect("constructed frame must parse");
    parse_ax25(&frame)
}

fn parse_info(info: &[u8]) -> AprsPacket {
    parse_with(("N0CALL", 9), ("APRS", 0), &[], info)
}

fn position(packet: &AprsPacket) -> &Position {
    packet
        .position
        .as_ref()
        .unwrap_or_else(|| panic!("expected a position, got {:?}", packet))
}

fn approx(actual: f64, expected: f64, epsilon: f64) {
    assert!(
        (actual - expected).abs() <= epsilon,
        "expected {expected} +/- {epsilon}, got {actual}"
    );
}

#[test]
fn uncompressed_position_with_extensions() {
    let packet = parse_with(
        ("N0CALL", 9),
        ("APRS", 0),
        &[("WIDE1", 1, true), ("WIDE2", 2, false)],
        b"!4903.50N/07201.75W>088/036/A=001234PHG7220Test",
    );

    assert_eq!(packet.kind, AprsKind::Position);
    assert_eq!(packet.source, "N0CALL-9");
    assert_eq!(packet.dest, "APRS");
    assert_eq!(packet.path.len(), 2);
    assert_eq!(packet.path[0].call, "WIDE1-1");
    assert!(packet.path[0].used);
    assert_eq!(packet.path[1].call, "WIDE2-2");
    assert!(!packet.path[1].used);

    let pos = position(&packet);
    approx(pos.lat, 49.058_333, 0.000_01);
    approx(pos.lon, -72.029_167, 0.000_01);
    assert_eq!(pos.ambiguity, 0);
    assert_eq!(pos.symbol_table, '/');
    assert_eq!(pos.symbol_code, '>');
    assert!(!pos.compressed);
    assert!(!pos.mice);
    assert!((pos.course_deg.unwrap() - 88.0).abs() < 0.01);
    assert!((pos.speed_kt.unwrap() - 36.0).abs() < 0.01);
    assert_eq!(pos.altitude_ft, Some(1234));

    let phg = pos.phg.as_ref().expect("PHG data should be decoded");
    assert_eq!(phg.power_w, 49);
    assert_eq!(phg.height_ft, 40);
    assert!((phg.gain_db - 2.0).abs() < 0.01);
    assert_eq!(phg.directivity_deg, None);

    assert_eq!(pos.comment.as_deref(), Some("Test"));
    assert_eq!(packet.comment.as_deref(), Some("Test"));
    assert!(packet.summary.contains("N0CALL-9"));
    assert!(packet.summary.contains("alt 1234 ft"));
    assert_eq!(packet.error, None);
}

#[test]
fn ambiguous_and_hemisphere_coordinates() {
    // Two ambiguous digits in each coordinate: 49 03.xx'N and 72 01.xx'W.
    let packet = parse_info(b"!4903.  N/07201.  W>ambiguous");
    assert_eq!(packet.kind, AprsKind::Position);
    let pos = position(&packet);
    approx(pos.lat, 49.05, 0.000_01);
    approx(pos.lon, -72.016_667, 0.000_01);
    assert_eq!(pos.ambiguity, 2);
    assert_eq!(packet.comment.as_deref(), Some("ambiguous"));

    // Southern and eastern hemispheres, fully unambiguous.
    let packet = parse_info(b"!3350.00S/15112.00E>hemispheres");
    let pos = position(&packet);
    approx(pos.lat, -33.833_333, 0.000_01);
    approx(pos.lon, 151.2, 0.000_01);
    assert_eq!(pos.ambiguity, 0);
}

#[test]
fn timestamped_positions_all_formats() {
    // Day/Hour/Minute zulu.
    let packet = parse_info(b"@092345z4903.50N/07201.75W>dhm");
    assert_eq!(packet.kind, AprsKind::PositionTimestamped);
    let ts = packet.timestamp.as_ref().expect("timestamp");
    assert_eq!(ts.kind, TimestampKind::Dhm);
    assert_eq!(ts.text, "092345z");
    approx(position(&packet).lat, 49.058_333, 0.000_01);

    // Hour/Minute/Second.
    let packet = parse_info(b"@234517h4903.50N/07201.75W>hms");
    assert_eq!(packet.kind, AprsKind::PositionTimestamped);
    let ts = packet.timestamp.as_ref().expect("timestamp");
    assert_eq!(ts.kind, TimestampKind::Hms);
    assert_eq!(ts.text, "234517h");

    // Month/Day/Hour/Minute (the 8-byte form used by positionless weather).
    let packet = parse_info(b"@100923454903.50N/07201.75W>mdhm");
    assert_eq!(packet.kind, AprsKind::PositionTimestamped);
    let ts = packet.timestamp.as_ref().expect("timestamp");
    assert_eq!(ts.kind, TimestampKind::Mdhm);
    assert_eq!(ts.text, "10092345");
    approx(position(&packet).lon, -72.029_167, 0.000_01);
}

#[test]
fn compressed_position_base91() {
    // The 13-byte block from the APRS protocol specification encodes
    // 49 deg 30.00' N, 72 deg 45.00' W.
    let packet = parse_info(b"=/5L!!<*e7>7P[");
    assert_eq!(packet.kind, AprsKind::Position);

    let pos = position(&packet);
    assert!(pos.compressed);
    assert!(!pos.mice);
    approx(pos.lat, 49.5, 0.01);
    approx(pos.lon, -72.75, 0.01);
    assert_eq!(pos.symbol_table, '/');
    assert_eq!(pos.symbol_code, '>');
    assert!((pos.course_deg.unwrap() - 88.0).abs() < 0.01);
    assert!(pos.speed_kt.unwrap() > 30.0);
    assert!(packet.summary.contains("N0CALL-9"));
}

#[test]
fn positionless_weather_fields() {
    let packet = parse_info(b"_220/004g005t077r000p000P000h50b09900");
    assert_eq!(packet.kind, AprsKind::Weather);

    let w = packet.weather.as_ref().expect("weather");
    assert_eq!(w.wind_dir_deg, Some(220));
    assert!((w.wind_speed_mph.unwrap() - 4.0).abs() < 0.01);
    assert!((w.wind_gust_mph.unwrap() - 5.0).abs() < 0.01);
    assert!((w.temperature_f.unwrap() - 77.0).abs() < 0.01);
    assert!((w.rain_1h_in.unwrap() - 0.0).abs() < 0.001);
    assert!((w.rain_24h_in.unwrap() - 0.0).abs() < 0.001);
    assert!((w.rain_midnight_in.unwrap() - 0.0).abs() < 0.001);
    assert!((w.humidity_pct.unwrap() - 50.0).abs() < 0.01);
    assert!((w.pressure_hpa.unwrap() - 990.0).abs() < 0.01);
    assert!(packet.summary.contains("N0CALL-9"));
    assert!(packet.summary.contains("temp 77 F"));

    // MDHM timestamp plus the cDDDsSSS wind form.
    let packet = parse_info(b"_10090556c220s004g005t077r000p000P000h50b09900");
    assert_eq!(packet.kind, AprsKind::Weather);
    let ts = packet.timestamp.as_ref().expect("MDHM timestamp");
    assert_eq!(ts.kind, TimestampKind::Mdhm);
    assert_eq!(ts.text, "10090556");
    let w = packet.weather.as_ref().expect("weather");
    assert_eq!(w.wind_dir_deg, Some(220));
    assert!((w.wind_speed_mph.unwrap() - 4.0).abs() < 0.01);
}

#[test]
fn message_with_id_ack_and_bulletin() {
    let packet = parse_info(b":N0CALL-9 :Hello there{42");
    assert_eq!(packet.kind, AprsKind::Message);
    let msg = packet.message.as_ref().expect("message");
    assert_eq!(msg.addressee, "N0CALL-9");
    assert_eq!(msg.text, "Hello there");
    assert_eq!(msg.msg_id.as_deref(), Some("42"));
    assert_eq!(msg.ack, None);
    assert!(!msg.bulletin);
    assert!(packet.summary.contains("message to N0CALL-9"));

    let packet = parse_info(b":N0CALL-9 :ack42");
    let msg = packet.message.as_ref().expect("message");
    assert_eq!(msg.ack.as_deref(), Some("42"));
    assert_eq!(msg.addressee, "N0CALL-9");

    let packet = parse_info(b":BLN1     :Test bulletin");
    let msg = packet.message.as_ref().expect("message");
    assert!(msg.bulletin);
    assert_eq!(msg.addressee, "BLN1");
    assert_eq!(msg.text, "Test bulletin");
    assert_eq!(packet.kind, AprsKind::Message);
    assert!(packet.summary.contains("bulletin"));
}

#[test]
fn object_and_item_reports() {
    let packet = parse_info(b";TEST OBJ *092345z4903.50N/07201.75W>Test object");
    assert_eq!(packet.kind, AprsKind::Object);
    let object = packet.object.as_ref().expect("object");
    assert_eq!(object.name, "TEST OBJ");
    assert!(object.live);
    let pos = object.position.as_ref().expect("object position");
    approx(pos.lat, 49.058_333, 0.000_01);
    approx(pos.lon, -72.029_167, 0.000_01);
    assert_eq!(object.symbol.as_ref().unwrap().code, '>');
    assert_eq!(object.comment.as_deref(), Some("Test object"));
    assert_eq!(packet.timestamp.as_ref().unwrap().kind, TimestampKind::Dhm);
    assert!(packet.summary.contains("object TEST OBJ"));

    let packet = parse_info(b")TEST ITEM!4903.50N/07201.75W>Test item");
    assert_eq!(packet.kind, AprsKind::Item);
    let item = packet.object.as_ref().expect("item");
    assert_eq!(item.name, "TEST ITEM");
    assert!(item.live);
    let pos = item.position.as_ref().expect("item position");
    approx(pos.lat, 49.058_333, 0.000_01);
    assert_eq!(item.comment.as_deref(), Some("Test item"));
    assert!(packet.summary.contains("item TEST ITEM"));
}

#[test]
fn status_report() {
    let packet = parse_info(b">Net tonight at 8pm");
    assert_eq!(packet.kind, AprsKind::Status);
    assert_eq!(packet.status.as_deref(), Some("Net tonight at 8pm"));
    assert!(packet.summary.contains("N0CALL-9"));
    assert!(packet.summary.contains("Net tonight"));
}

#[test]
fn telemetry() {
    let packet = parse_info(b"T#005,199,000,255,073,123,01101001");
    assert_eq!(packet.kind, AprsKind::Telemetry);
    let t = packet.telemetry.as_ref().expect("telemetry");
    assert_eq!(t.seq, Some(5));
    assert_eq!(t.values, vec![199.0, 0.0, 255.0, 73.0, 123.0]);
    assert_eq!(t.bits.as_deref(), Some("01101001"));
    assert_eq!(t.comment, None);
    assert!(packet.summary.contains("telemetry"));
    assert!(packet.summary.contains("seq 5"));

    let packet = parse_info(b"T#006,199,000,255,073,123,01101001Hello");
    let t = packet.telemetry.as_ref().expect("telemetry");
    assert_eq!(t.seq, Some(6));
    assert_eq!(t.bits.as_deref(), Some("01101001"));
    assert_eq!(t.comment.as_deref(), Some("Hello"));
}

#[test]
fn third_party_recursion() {
    let packet = parse_info(b"}N0CALL-9>APRS,WIDE1-1*:!4903.50N/07201.75W>Inner");
    assert_eq!(packet.kind, AprsKind::ThirdParty);
    assert_eq!(packet.source, "N0CALL-9");

    let inner = packet.third_party.as_ref().expect("inner packet");
    assert_eq!(inner.kind, AprsKind::Position);
    assert_eq!(inner.source, "N0CALL-9");
    assert_eq!(inner.dest, "APRS");
    assert_eq!(inner.path.len(), 1);
    assert_eq!(inner.path[0].call, "WIDE1-1");
    assert!(inner.path[0].used);
    approx(inner.position.as_ref().unwrap().lat, 49.058_333, 0.000_01);
    assert_eq!(
        inner.comment.as_deref(),
        Some("Inner"),
        "comment should be decoded inside the third-party payload"
    );
    assert!(packet.summary.contains("third-party"));
}

#[test]
fn mic_e_destination_encoding() {
    // A standard MIC-E example: N 42 30.07', W 71 07.58', 12 knots,
    // course 276, truck symbol.
    let packet = parse_with(
        ("N1ZZN", 9),
        ("T2SP0W", 0),
        &[],
        b"`c_Vm6hk/`\"49}Jeff Mobile_%",
    );
    assert_eq!(packet.kind, AprsKind::MicE);
    assert_eq!(packet.source, "N1ZZN-9");

    let pos = position(&packet);
    assert!(pos.mice);
    assert!(!pos.compressed);
    approx(pos.lat, 42.501_167, 0.000_1);
    approx(pos.lon, -71.126_333, 0.000_1);
    assert!((pos.speed_kt.unwrap() - 12.0).abs() < 0.01);
    assert!((pos.course_deg.unwrap() - 276.0).abs() < 0.01);
    assert_eq!(pos.symbol_table, '/');
    assert_eq!(pos.symbol_code, 'k');
    assert_eq!(packet.symbol.as_ref().unwrap().description, "truck");
    assert!(pos.comment.as_deref().unwrap_or("").contains("Jeff Mobile"));
}

#[test]
fn raw_nmea_gps_position() {
    let packet =
        parse_info(b"$GPRMC,063909,A,3349.4302,N,11700.3721,W,43.022,89.3,291099,13.6,E*52");
    assert_eq!(packet.kind, AprsKind::Raw);
    assert_eq!(packet.error, None);
    let pos = position(&packet);
    approx(pos.lat, 33.823_837, 0.000_01);
    approx(pos.lon, -117.006_202, 0.000_01);
    assert!((pos.speed_kt.unwrap() - 43.022).abs() < 0.01);
    assert!((pos.course_deg.unwrap() - 89.3).abs() < 0.01);
    assert!(packet.summary.contains("N0CALL-9"));
}

#[test]
fn truncated_and_malformed_input_never_panics() {
    let valid = b"!4903.50N/07201.75W>Test";
    for len in 0..=valid.len() {
        let packet = parse_info(&valid[..len]);
        assert!(
            !packet.summary.is_empty() && packet.summary.contains("N0CALL-9"),
            "summary must be populated for truncated length {len}"
        );
    }

    let malformed: &[&[u8]] = &[
        b"",
        b"`",
        b"'",
        b"`abc",
        b":",
        b":short",
        b";",
        b")",
        b")!",
        b"T#",
        b"T#abc",
        b"T#005,1,2",
        b"}",
        b"}NOCOLON",
        b"}A>B",
        b"_",
        b"__",
        b"!",
        b"!4903.",
        b"=0000",
        b"@",
        b"@12345",
        b"$GPGGA",
        b"$GPRMC,",
        b"#",
        b"*",
        b"{",
        b"?",
        b">",
        &[0xff, 0x00, 0x41],
    ];
    for info in malformed {
        let packet = parse_info(info);
        assert!(
            !packet.summary.is_empty() && packet.summary.contains("N0CALL-9"),
            "summary must be populated for {info:?}"
        );
    }
}
