//! Grouped taxonomy for the decoder/mode picker.
//!
//! [`DecodeMode::label`] stays the canonical, self-contained name used in
//! logs, packet fields and config UI.  The picker renders a tree instead, so
//! leaves only need the part that distinguishes them from their siblings:
//! "Olivia MFSK > 4/125" rather than twenty rows repeating "Olivia MFSK".
//! Every mode in [`DecodeMode::all`] must appear exactly once here; the tests
//! at the bottom enforce coverage and unique sibling names.

use crate::decode::DecodeMode;

pub struct DecoderGroup {
    pub name: &'static str,
    pub sections: &'static [DecoderSection],
}

pub struct DecoderSection {
    /// Empty for leaves that sit directly under the group (no subheading).
    pub name: &'static str,
    pub leaves: &'static [DecoderLeaf],
}

pub struct DecoderLeaf {
    pub mode: DecodeMode,
    /// Concise label, read in the context of its group/section.
    pub label: &'static str,
}

const fn leaf(mode: DecodeMode, label: &'static str) -> DecoderLeaf {
    DecoderLeaf { mode, label }
}

const fn section(name: &'static str, leaves: &'static [DecoderLeaf]) -> DecoderSection {
    DecoderSection { name, leaves }
}

const fn group(name: &'static str, sections: &'static [DecoderSection]) -> DecoderGroup {
    DecoderGroup { name, sections }
}

/// User-facing tree order: common / broad categories first, then more
/// specialised families.  Search ignores order.
pub static DECODER_TREE: &[DecoderGroup] = &[
    group(
        "Analog & Broadcast",
        &[
            section(
                "Voice",
                &[
                    leaf(DecodeMode::Nfm, "NFM voice"),
                    leaf(DecodeMode::Am, "AM voice"),
                    leaf(DecodeMode::Usb, "USB"),
                    leaf(DecodeMode::Lsb, "LSB"),
                    leaf(DecodeMode::Dsb, "DSB"),
                ],
            ),
            section("Broadcast", &[leaf(DecodeMode::Wfm, "WFM stereo / RDS")]),
        ],
    ),
    group(
        "Packet & APRS",
        &[section(
            "",
            &[
                leaf(DecodeMode::Aprs1200, "APRS 1200 AFSK"),
                leaf(DecodeMode::Ax25_1200, "AX.25 1200 AFSK"),
                leaf(DecodeMode::Packet9600, "AX.25 9600 G3RUH"),
                leaf(DecodeMode::Ax25_300, "AX.25 300 AFSK (HF)"),
                leaf(DecodeMode::Pactor, "PACTOR-1 monitor (FSK)"),
            ],
        )],
    ),
    group(
        "Digital Voice",
        &[
            section(
                "",
                &[leaf(
                    DecodeMode::DigitalVoice,
                    "Auto (DMR/P25/NXDN/D-STAR/Fusion/M17)",
                )],
            ),
            section(
                "FreeDV",
                &[
                    leaf(DecodeMode::FreeDv, "1600"),
                    leaf(DecodeMode::FreeDv700C, "700C"),
                    leaf(DecodeMode::FreeDv700D, "700D"),
                ],
            ),
        ],
    ),
    group(
        "Weak Signal",
        &[
            section(
                "FT / FST / Q65",
                &[
                    leaf(DecodeMode::Ft8, "FT8 (15 s)"),
                    leaf(DecodeMode::Ft4, "FT4 (7.5 s)"),
                    leaf(DecodeMode::Ft2, "FT2 (3 s)"),
                    leaf(DecodeMode::Fst4, "FST4-15"),
                    leaf(DecodeMode::Fst4w, "FST4W-120"),
                    leaf(DecodeMode::Q65, "Q65-15A"),
                ],
            ),
            section(
                "WSPR / JS8",
                &[
                    leaf(DecodeMode::Wspr, "WSPR (2 min)"),
                    leaf(DecodeMode::Wspr15, "WSPR-15 (15 min)"),
                    leaf(DecodeMode::Js8, "JS8Call (15 s)"),
                ],
            ),
            section(
                "JT",
                &[
                    leaf(DecodeMode::Jt9, "JT9 (60 s)"),
                    leaf(DecodeMode::Jt65, "JT65"),
                    leaf(DecodeMode::Jt65B, "JT65B"),
                    leaf(DecodeMode::Jt65C, "JT65C"),
                    leaf(DecodeMode::Jt4, "JT4A"),
                    leaf(DecodeMode::Jt4B, "JT4B"),
                    leaf(DecodeMode::Jt4C, "JT4C"),
                    leaf(DecodeMode::Jt4D, "JT4D"),
                    leaf(DecodeMode::Jt4E, "JT4E"),
                ],
            ),
            section(
                "Meteor scatter",
                &[
                    leaf(DecodeMode::Msk144, "MSK144"),
                    leaf(DecodeMode::Fsk441, "FSK441"),
                ],
            ),
        ],
    ),
    group(
        "CW, RTTY & ASCII",
        &[
            section(
                "CW / Morse",
                &[
                    leaf(DecodeMode::Cw, "CW (Morse)"),
                    leaf(DecodeMode::Qrss, "QRSS3 (0.4 WPM)"),
                    leaf(DecodeMode::Qrss10, "QRSS10 (0.12 WPM)"),
                ],
            ),
            section(
                "RTTY",
                &[
                    leaf(DecodeMode::Rtty, "45.45 baud (ITA2)"),
                    leaf(DecodeMode::Rtty50, "50 baud"),
                    leaf(DecodeMode::Rtty75, "75 baud"),
                    leaf(DecodeMode::Rtty100, "100 baud"),
                ],
            ),
            section(
                "ASCII",
                &[
                    leaf(DecodeMode::Ascii, "110 baud"),
                    leaf(DecodeMode::Ascii300, "300 baud"),
                ],
            ),
        ],
    ),
    group(
        "PSK & OFDM",
        &[
            section(
                "BPSK",
                &[
                    leaf(DecodeMode::Psk31, "31"),
                    leaf(DecodeMode::Psk63, "63"),
                    leaf(DecodeMode::Psk125, "125"),
                    leaf(DecodeMode::Psk250, "250"),
                    leaf(DecodeMode::Psk500, "500"),
                    leaf(DecodeMode::Psk1000, "1000"),
                ],
            ),
            section(
                "BPSK + FEC",
                &[
                    leaf(DecodeMode::Psk63F, "63F (K=7)"),
                    leaf(DecodeMode::Psk125R, "125R"),
                    leaf(DecodeMode::Psk250R, "250R"),
                    leaf(DecodeMode::Psk500R, "500R"),
                    leaf(DecodeMode::Psk1000R, "1000R"),
                ],
            ),
            section(
                "QPSK (FEC)",
                &[
                    leaf(DecodeMode::Qpsk31, "31"),
                    leaf(DecodeMode::Qpsk63, "63"),
                    leaf(DecodeMode::Qpsk125, "125"),
                    leaf(DecodeMode::Qpsk250, "250"),
                    leaf(DecodeMode::Qpsk500, "500"),
                    leaf(DecodeMode::Qpsk1000, "1000"),
                ],
            ),
            section(
                "8PSK",
                &[
                    leaf(DecodeMode::Psk8_125, "125"),
                    leaf(DecodeMode::Psk8_250, "250"),
                    leaf(DecodeMode::Psk8_500, "500"),
                    leaf(DecodeMode::Psk8_1000, "1000"),
                ],
            ),
            section(
                "8PSK + FEC",
                &[
                    leaf(DecodeMode::Psk8_125F, "125F"),
                    leaf(DecodeMode::Psk8_125FL, "125FL (K=13)"),
                    leaf(DecodeMode::Psk8_250F, "250F"),
                    leaf(DecodeMode::Psk8_250FL, "250FL (K=13)"),
                    leaf(DecodeMode::Psk8_500F, "500F"),
                    leaf(DecodeMode::Psk8_1000F, "1000F"),
                    leaf(DecodeMode::Psk8_1200F, "1200F"),
                ],
            ),
            section(
                "Multi-carrier PSK",
                &[
                    leaf(DecodeMode::Psk2x250R, "2x250R"),
                    leaf(DecodeMode::Psk2x500, "2x500"),
                    leaf(DecodeMode::Psk2x500R, "2x500R"),
                    leaf(DecodeMode::Psk2x800, "2x800"),
                    leaf(DecodeMode::Psk2x800R, "2x800R"),
                    leaf(DecodeMode::Psk2x1000, "2x1000"),
                    leaf(DecodeMode::Psk2x1000R, "2x1000R"),
                    leaf(DecodeMode::Psk3x250R, "3x250R"),
                    leaf(DecodeMode::Psk3x500R, "3x500R"),
                    leaf(DecodeMode::Psk4x63R, "4x63R"),
                    leaf(DecodeMode::Psk4x125R, "4x125R"),
                    leaf(DecodeMode::Psk4x500, "4x500"),
                    leaf(DecodeMode::Psk4x500R, "4x500R"),
                    leaf(DecodeMode::Psk5x63R, "5x63R"),
                    leaf(DecodeMode::Psk5x125R, "5x125R"),
                    leaf(DecodeMode::Psk5x250R, "5x250R"),
                    leaf(DecodeMode::Psk6x250, "6x250"),
                    leaf(DecodeMode::Psk6x250R, "6x250R"),
                    leaf(DecodeMode::Psk7x250R, "7x250R"),
                    leaf(DecodeMode::Psk10x63R, "10x63R"),
                    leaf(DecodeMode::Psk10x125R, "10x125R"),
                    leaf(DecodeMode::Psk12x125, "12x125"),
                    leaf(DecodeMode::Psk12x125R, "12x125R"),
                    leaf(DecodeMode::Psk16x125R, "16x125R"),
                    leaf(DecodeMode::Psk20x63R, "20x63R"),
                    leaf(DecodeMode::Psk32x63R, "32x63R"),
                ],
            ),
            section(
                "OFDM",
                &[
                    leaf(DecodeMode::Ofdm500F, "500F (4x xPSK, K=15)"),
                    leaf(DecodeMode::Ofdm750F, "750F (3x 8PSK, K=13)"),
                    leaf(DecodeMode::Ofdm2000, "2000 (4x 8PSK)"),
                    leaf(DecodeMode::Ofdm2000F, "2000F (8x 8PSK, K=11)"),
                    leaf(DecodeMode::Ofdm3500, "3500 (7x 8PSK)"),
                ],
            ),
        ],
    ),
    group(
        "MFSK & Keyboard Chat",
        &[
            section(
                "Olivia MFSK",
                &[
                    leaf(DecodeMode::Olivia4_125, "4/125"),
                    leaf(DecodeMode::Olivia4_250, "4/250"),
                    leaf(DecodeMode::Olivia4_500, "4/500"),
                    leaf(DecodeMode::Olivia4_1000, "4/1000"),
                    leaf(DecodeMode::Olivia4_2000, "4/2000"),
                    leaf(DecodeMode::Olivia8_125, "8/125"),
                    leaf(DecodeMode::Olivia8_250, "8/250"),
                    leaf(DecodeMode::Olivia8_500, "8/500"),
                    leaf(DecodeMode::Olivia8_1000, "8/1000"),
                    leaf(DecodeMode::Olivia8_2000, "8/2000"),
                    leaf(DecodeMode::Olivia, "16/500 (default)"),
                    leaf(DecodeMode::Olivia16_500, "16/500 (explicit)"),
                    leaf(DecodeMode::Olivia16_1000, "16/1000"),
                    leaf(DecodeMode::Olivia16_2000, "16/2000"),
                    leaf(DecodeMode::Olivia32_500, "32/500"),
                    leaf(DecodeMode::Olivia32_1000, "32/1000"),
                    leaf(DecodeMode::Olivia32_2000, "32/2000"),
                    leaf(DecodeMode::Olivia64_500, "64/500"),
                    leaf(DecodeMode::Olivia64_1000, "64/1000"),
                    leaf(DecodeMode::Olivia64_2000, "64/2000"),
                ],
            ),
            section(
                "Contestia",
                &[
                    leaf(DecodeMode::Contestia4_125, "4/125"),
                    leaf(DecodeMode::Contestia4_250, "4/250"),
                    leaf(DecodeMode::Contestia4_500, "4/500"),
                    leaf(DecodeMode::Contestia4_1000, "4/1000"),
                    leaf(DecodeMode::Contestia4_2000, "4/2000"),
                    leaf(DecodeMode::Contestia8_125, "8/125"),
                    leaf(DecodeMode::Contestia8_250, "8/250"),
                    leaf(DecodeMode::Contestia8_500, "8/500"),
                    leaf(DecodeMode::Contestia8_1000, "8/1000"),
                    leaf(DecodeMode::Contestia8_2000, "8/2000"),
                    leaf(DecodeMode::Contestia16_250, "16/250"),
                    leaf(DecodeMode::Contestia, "16/500 (default)"),
                    leaf(DecodeMode::Contestia16_500, "16/500 (explicit)"),
                    leaf(DecodeMode::Contestia16_1000, "16/1000"),
                    leaf(DecodeMode::Contestia16_2000, "16/2000"),
                    leaf(DecodeMode::Contestia32_500, "32/500"),
                    leaf(DecodeMode::Contestia32_1000, "32/1000"),
                    leaf(DecodeMode::Contestia32_2000, "32/2000"),
                    leaf(DecodeMode::Contestia64_500, "64/500"),
                    leaf(DecodeMode::Contestia64_1000, "64/1000"),
                    leaf(DecodeMode::Contestia64_2000, "64/2000"),
                ],
            ),
            section(
                "MFSK",
                &[
                    leaf(DecodeMode::Mfsk4, "4"),
                    leaf(DecodeMode::Mfsk8, "8"),
                    leaf(DecodeMode::Mfsk11, "11"),
                    leaf(DecodeMode::Mfsk16, "16"),
                    leaf(DecodeMode::Mfsk22, "22"),
                    leaf(DecodeMode::Mfsk31, "31"),
                    leaf(DecodeMode::Mfsk32, "32"),
                    leaf(DecodeMode::Mfsk64, "64"),
                    leaf(DecodeMode::Mfsk64L, "64L"),
                    leaf(DecodeMode::Mfsk128, "128"),
                    leaf(DecodeMode::Mfsk128L, "128L"),
                ],
            ),
            section(
                "THOR",
                &[
                    leaf(DecodeMode::Thor4, "4"),
                    leaf(DecodeMode::Thor5, "5"),
                    leaf(DecodeMode::Thor8, "8"),
                    leaf(DecodeMode::Thor11, "11"),
                    leaf(DecodeMode::Thor16, "16"),
                    leaf(DecodeMode::Thor22, "22"),
                    leaf(DecodeMode::ThorMicro, "Micro"),
                    leaf(DecodeMode::Thor25x4, "25x4"),
                    leaf(DecodeMode::Thor50x1, "50x1"),
                    leaf(DecodeMode::Thor50x2, "50x2"),
                    leaf(DecodeMode::Thor100, "100"),
                ],
            ),
            section(
                "DominoEX",
                &[
                    leaf(DecodeMode::Dominoex4, "4"),
                    leaf(DecodeMode::Dominoex5, "5"),
                    leaf(DecodeMode::Dominoex8, "8"),
                    leaf(DecodeMode::Dominoex11, "11"),
                    leaf(DecodeMode::Dominoex16, "16"),
                    leaf(DecodeMode::Dominoex22, "22"),
                    leaf(DecodeMode::Dominoex44, "44"),
                    leaf(DecodeMode::Dominoex88, "88"),
                    leaf(DecodeMode::DominoexMicro, "Micro"),
                ],
            ),
            section(
                "FSQ / IFKP",
                &[
                    leaf(DecodeMode::Fsq1_5, "FSQ-1.5"),
                    leaf(DecodeMode::Fsq2, "FSQ-2"),
                    leaf(DecodeMode::Fsq3, "FSQ-3"),
                    leaf(DecodeMode::Fsq4_5, "FSQ-4.5"),
                    leaf(DecodeMode::Fsq6, "FSQ-6"),
                    leaf(DecodeMode::Ifkp, "IFKP"),
                ],
            ),
            section(
                "MT63",
                &[
                    leaf(DecodeMode::Mt63_500, "500"),
                    leaf(DecodeMode::Mt63, "1000"),
                    leaf(DecodeMode::Mt63_2000, "2000"),
                    leaf(DecodeMode::Mt63_500L, "500L"),
                    leaf(DecodeMode::Mt63_1000L, "1000L"),
                    leaf(DecodeMode::Mt63_2000L, "2000L"),
                ],
            ),
            section(
                "Throb",
                &[
                    leaf(DecodeMode::Throb1, "1 baud"),
                    leaf(DecodeMode::Throb2, "2 baud"),
                    leaf(DecodeMode::Throb4, "4 baud"),
                    leaf(DecodeMode::ThrobX1, "X1 baud"),
                    leaf(DecodeMode::ThrobX2, "X2 baud"),
                    leaf(DecodeMode::ThrobX4, "X4 baud"),
                ],
            ),
            section(
                "Hellschreiber",
                &[
                    leaf(DecodeMode::Hell, "Feld-Hell"),
                    leaf(DecodeMode::HellSlow, "Slow Hell"),
                    leaf(DecodeMode::HellX5, "Feld-Hell X5"),
                    leaf(DecodeMode::HellX9, "Feld-Hell X9"),
                    leaf(DecodeMode::Fskh245, "FSK-Hell 245"),
                    leaf(DecodeMode::Fskh105, "FSK-Hell 105"),
                    leaf(DecodeMode::Hell80, "HELL80"),
                ],
            ),
        ],
    ),
    group(
        "Paging",
        &[section(
            "",
            &[
                leaf(DecodeMode::Pocsag, "POCSAG (512 / 1200 / 2400)"),
                leaf(DecodeMode::Flex, "FLEX (1600 / 3200)"),
                leaf(DecodeMode::Ermes, "ERMES (6250 bit/s)"),
            ],
        )],
    ),
    group(
        "Aviation & Marine",
        &[
            section(
                "Aviation",
                &[
                    leaf(DecodeMode::Acars, "ACARS (AM-MSK)"),
                    leaf(DecodeMode::Adsb, "ADS-B (1090 MHz)"),
                    leaf(DecodeMode::Vdl2, "VDL2 (136 MHz)"),
                ],
            ),
            section(
                "Marine",
                &[
                    leaf(DecodeMode::Ais, "AIS"),
                    leaf(DecodeMode::Dsc, "DSC (channel 70)"),
                    leaf(DecodeMode::Navtex, "NAVTEX"),
                    leaf(DecodeMode::SitorB, "SITOR-B / AMTOR-B"),
                    leaf(DecodeMode::AmtorArq, "AMTOR / SITOR-A (ARQ)"),
                ],
            ),
        ],
    ),
    group(
        "Sensors & Remote",
        &[section(
            "ISM sensors (433 / 864 / 868 / 870 MHz)",
            &[leaf(DecodeMode::Ism, "Weather / TPMS / energy / 50k / Silver Spring mesh")],
        )],
    ),
    group(
        "Weather & Imaging",
        &[
            section("Satellite", &[leaf(DecodeMode::Apt, "NOAA APT")]),
            section(
                "Weather fax",
                &[
                    leaf(DecodeMode::WeFax, "120 LPM (IOC576)"),
                    leaf(DecodeMode::WeFax288, "IOC288 60 LPM"),
                    leaf(DecodeMode::WeFaxDwd, "DWD 850 Hz"),
                    leaf(DecodeMode::WeFax288_120, "IOC288 120 LPM"),
                    leaf(DecodeMode::WeFax576_60, "IOC576 60 LPM"),
                    leaf(DecodeMode::WeFax90, "IOC576 90 LPM"),
                    leaf(DecodeMode::WeFax240, "IOC576 240 LPM"),
                ],
            ),
            section("Alerts", &[leaf(DecodeMode::Same, "SAME weather alert")]),
            section("Images", &[leaf(DecodeMode::Sstv, "SSTV")]),
        ],
    ),
    group(
        "Digital Broadcast & Data",
        &[section(
            "",
            &[
                leaf(DecodeMode::Dab, "DAB Mode I (ensemble/FIC)"),
                leaf(DecodeMode::Dvbt, "DVB-T (multiplex / multiscreen)"),
                leaf(DecodeMode::Dvbt2, "DVB-T2 (multiplex / multiscreen)"),
                leaf(DecodeMode::Tetra, "TETRA downlink (BSCH/SCH)"),
                leaf(DecodeMode::Lora, "LoRa CSS (125 kHz)"),
            ],
        )],
    ),
    group(
        "Time & Navigation",
        &[
            section(
                "Time signals",
                &[
                    leaf(DecodeMode::Dcf77, "DCF77 (77.5 kHz AM)"),
                    leaf(DecodeMode::Wwvb, "WWVB (60 kHz AM)"),
                    leaf(DecodeMode::Wwv, "WWV / WWVH (HF AM)"),
                    leaf(DecodeMode::Msf, "MSF (60 kHz OOK)"),
                    leaf(DecodeMode::Jjy, "JJY (40 / 60 kHz AM)"),
                    leaf(DecodeMode::Bpc, "BPC (68.5 kHz AM)"),
                ],
            ),
            section(
                "Navigation",
                &[
                    leaf(DecodeMode::Vor, "VOR (analog)"),
                    leaf(DecodeMode::IlsLoc, "ILS localizer"),
                    leaf(DecodeMode::IlsGs, "ILS glide slope"),
                    leaf(DecodeMode::Marker, "ILS marker beacon"),
                ],
            ),
        ],
    ),
    group(
        "Signalling & Utilities",
        &[
            section(
                "Radio signalling",
                &[
                    leaf(DecodeMode::Mpt1327, "MPT1327 trunked control"),
                    leaf(DecodeMode::Mdc1200, "MDC-1200"),
                    leaf(
                        DecodeMode::Signalling,
                        "In-band (DTMF / CTCSS / SELCALL / DCS)",
                    ),
                ],
            ),
            section(
                "Tools",
                &[leaf(DecodeMode::Fmt, "Frequency calibration (FMT)")],
            ),
        ],
    ),
];

/// Where a mode sits in [`DECODER_TREE`].
#[derive(Clone, Copy)]
pub struct Location {
    pub group: usize,
    pub section: usize,
    pub group_name: &'static str,
    pub section_name: &'static str,
    pub label: &'static str,
}

/// Find a mode's tree location and concise leaf label.
pub fn locate(mode: DecodeMode) -> Option<Location> {
    for (group_index, group) in DECODER_TREE.iter().enumerate() {
        for (section_index, section) in group.sections.iter().enumerate() {
            for leaf in section.leaves {
                if leaf.mode == mode {
                    return Some(Location {
                        group: group_index,
                        section: section_index,
                        group_name: group.name,
                        section_name: section.name,
                        label: leaf.label,
                    });
                }
            }
        }
    }
    None
}

/// Hierarchical path for tooltips: `PSK & OFDM › BPSK › 31`.
pub fn breadcrumb(mode: DecodeMode) -> String {
    match locate(mode) {
        Some(location) if location.section_name.is_empty() => {
            format!("{} › {}", location.group_name, location.label)
        }
        Some(location) => format!(
            "{} › {} › {}",
            location.group_name, location.section_name, location.label
        ),
        None => mode.label().to_string(),
    }
}

/// Extra terms searchable beyond the canonical/leaf labels (common synonyms,
/// standards covered by a combined decoder).
pub fn aliases(mode: DecodeMode) -> &'static str {
    match mode {
        DecodeMode::DigitalVoice => {
            "dmr p25 p25p2 phase2 nxdn d-star dstar fusion c4fm ysf m17 dpmr"
        }
        DecodeMode::Dab => "digital audio broadcasting",
        DecodeMode::Dvbt => "digital video broadcasting terrestrial television freeview mpegts",
        DecodeMode::Dvbt2 => {
            "digital video broadcasting second generation terrestrial television freeview hd mpegts hevc"
        }
        DecodeMode::Tetra => "trunked radio",
        DecodeMode::Wfm => "stereo rds",
        DecodeMode::Apt => "weather satellite",
        DecodeMode::WeFax
        | DecodeMode::WeFax288
        | DecodeMode::WeFaxDwd
        | DecodeMode::WeFax288_120
        | DecodeMode::WeFax576_60
        | DecodeMode::WeFax90
        | DecodeMode::WeFax240 => "radiofax weather fax",
        DecodeMode::Adsb => "mode s",
        DecodeMode::Ism => {
            "rtl_433 weather station tpms tyre pressure currentcost fine offset lacrosse nexus bresser 433.92"
        }
        DecodeMode::Ais => "transponder",
        DecodeMode::Signalling => "dtmf ctcss selcall dcs",
        _ => "",
    }
}

pub(crate) fn normalize(text: &str) -> String {
    text.chars()
        .filter(|c| c.is_ascii_alphanumeric())
        .map(|c| c.to_ascii_lowercase())
        .collect()
}

/// Search predicate for the picker: every whitespace-separated token must
/// appear in a label, short label, alias, or group/section name.  Punctuation
/// is ignored, so `ax.25 1200`, `ax25 1200` and `olivia 4/125` all match.
pub fn matches(mode: DecodeMode, query: &str) -> bool {
    if query.trim().is_empty() {
        return true;
    }
    let mut fields = vec![
        normalize(mode.label()),
        normalize(mode.short_label()),
        normalize(aliases(mode)),
    ];
    if let Some(location) = locate(mode) {
        fields.push(normalize(location.group_name));
        fields.push(normalize(location.section_name));
        fields.push(normalize(location.label));
    }
    query
        .split_whitespace()
        .map(normalize)
        .all(|token| !token.is_empty() && fields.iter().any(|field| field.contains(&token)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeSet;

    fn all_leaves() -> Vec<&'static DecoderLeaf> {
        DECODER_TREE
            .iter()
            .flat_map(|group| group.sections.iter())
            .flat_map(|section| section.leaves.iter())
            .collect()
    }

    #[test]
    fn tree_covers_every_mode_exactly_once() {
        let leaves = all_leaves();
        let mut seen = Vec::new();
        for leaf in &leaves {
            assert!(
                !seen.contains(&leaf.mode),
                "mode appears more than once: {:?}",
                leaf.mode
            );
            seen.push(leaf.mode);
        }
        for mode in DecodeMode::all() {
            assert!(
                seen.contains(&mode),
                "mode missing from decoder tree: {:?} ({})",
                mode,
                mode.label()
            );
        }
        assert_eq!(seen.len(), DecodeMode::all().len());
    }

    #[test]
    fn sibling_labels_are_unique_and_not_empty() {
        for group in DECODER_TREE {
            assert!(!group.name.is_empty());
            assert!(!group.sections.is_empty(), "{} has no sections", group.name);
            for section in group.sections {
                assert!(
                    !section.leaves.is_empty(),
                    "{} has empty section",
                    group.name
                );
                let mut labels = BTreeSet::new();
                for leaf in section.leaves {
                    assert!(!leaf.label.is_empty());
                    assert!(
                        labels.insert(leaf.label),
                        "duplicate label {:?} in {} / {}",
                        leaf.label,
                        group.name,
                        section.name
                    );
                    assert!(
                        !leaf.label.contains("  "),
                        "double space in {:?}",
                        leaf.label
                    );
                }
            }
        }
    }

    #[test]
    fn breadcrumb_includes_group_and_section() {
        assert_eq!(breadcrumb(DecodeMode::Psk31), "PSK & OFDM › BPSK › 31");
        assert_eq!(
            breadcrumb(DecodeMode::Olivia4_125),
            "MFSK & Keyboard Chat › Olivia MFSK › 4/125"
        );
        assert_eq!(
            breadcrumb(DecodeMode::Aprs1200),
            "Packet & APRS › APRS 1200 AFSK"
        );
    }

    #[test]
    fn search_matches_group_names_and_aliases() {
        assert!(matches(DecodeMode::Olivia4_125, "olivia"));
        assert!(matches(DecodeMode::Olivia4_125, "olivia 4/125"));
        assert!(matches(DecodeMode::Contestia64_2000, "contestia 64"));
        assert!(matches(DecodeMode::DigitalVoice, "dmr"));
        assert!(matches(DecodeMode::DigitalVoice, "m17"));
        assert!(matches(DecodeMode::WeFax288_120, "weather fax"));
        assert!(matches(DecodeMode::Wfm, "rds"));
        assert!(!matches(DecodeMode::Pocsag, "olivia"));
    }
}
