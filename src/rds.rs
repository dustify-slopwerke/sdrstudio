//! RDS/RBDS baseband group decoding.
//!
//! The FM broadcast RDS subcarrier (57 kHz) carries 1187.5 bit/s differentially
//! encoded, bi-phase data.  This module covers everything above the symbol
//! slicer: 26-bit block framing with the RDS (26,16) BCH check words and
//! offset words A/B/C/C'/D, group parsing, and stateful Programme Service
//! (PS), RadioText (RT), programme type/flags and alternative-frequency (AF)
//! assembly.  The MPX/57 kHz demodulator that produces the 1187.5 bit/s stream
//! is a separate stage.

use std::collections::{BTreeMap, VecDeque};

use crate::dsp::filters::Biquad;

pub const OFFSET_A: u16 = 0x0FC;
pub const OFFSET_B: u16 = 0x198;
pub const OFFSET_C: u16 = 0x168;
pub const OFFSET_CP: u16 = 0x350;
pub const OFFSET_D: u16 = 0x1B4;

/// Generator polynomial x^10 + x^8 + x^7 + x^5 + x^4 + x^3 + 1.
const POLY: u32 = 0x5B9;

/// Remainder of a 26-bit block (MSB first) divided by the RDS polynomial.
fn block_syndrome(word: u32) -> u16 {
    let mut reg = word & 0x03FF_FFFF;
    for bit in (10..26).rev() {
        if (reg >> bit) & 1 != 0 {
            reg ^= POLY << (bit - 10);
        }
    }
    (reg & 0x3FF) as u16
}

/// Ten-bit check word for 16 data bits with the given offset word.
pub fn encode_block(data: u16, offset: u16) -> u32 {
    let shifted = (data as u32) << 10;
    let syndrome = block_syndrome(shifted);
    let check = (syndrome ^ offset) & 0x3FF;
    shifted | check as u32
}

/// Syndrome contribution of a single flipped bit at each of the 26 block bit
/// positions (LSB = 0).  The (26,16) code has distinct syndromes for every
/// single-bit error, so one bad bit can be corrected deterministically.
const SINGLE_BIT_SYNDROMES: [u16; 26] = [
    1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 441, 882, 861, 771, 959, 711, 55, 110, 220, 440, 880,
    857, 779, 943, 743, 119,
];

/// Return `word` if its syndrome matches `offset`, else try to correct one
/// flipped bit so that it does.
fn correct_block(word: u32, offset: u16) -> Option<u32> {
    let syndrome = block_syndrome(word);
    if syndrome == offset {
        return Some(word);
    }
    let residual = syndrome ^ offset;
    let position = SINGLE_BIT_SYNDROMES
        .iter()
        .position(|&value| value == residual)?;
    let fixed = word ^ (1 << position);
    (block_syndrome(fixed) == offset).then_some(fixed)
}

/// One validated 104-bit RDS group (four blocks stripped of check words).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RdsGroup {
    /// Block A: programme identification code.
    pub pi: u16,
    /// Block B raw 16 bits (group type, version, TP, PTY and group payload).
    pub block_b: u16,
    /// Block C raw 16 bits.
    pub block_c: u16,
    /// Block D raw 16 bits.
    pub block_d: u16,
}

impl RdsGroup {
    pub fn group_type(&self) -> u8 {
        (self.block_b >> 12) as u8
    }

    pub fn version_b(&self) -> bool {
        self.block_b & 0x0800 != 0
    }

    pub fn tp(&self) -> bool {
        self.block_b & 0x0400 != 0
    }

    pub fn pty(&self) -> u8 {
        ((self.block_b >> 5) & 0x1F) as u8
    }

    pub fn payload_bits(&self) -> u8 {
        (self.block_b & 0x1F) as u8
    }
}

/// Find and validate one group in a stream of decoded data bits, MSB first.
fn take_group(bits: &[u8]) -> Option<([u16; 4], bool)> {
    if bits.len() < 104 {
        return None;
    }
    let mut words = [0u32; 4];
    let mut corrected = 0usize;
    for block in 0..4 {
        let mut word = 0u32;
        for &bit in &bits[block * 26..(block + 1) * 26] {
            word = (word << 1) | u32::from(bit & 1);
        }
        // Block 2 (index 2) carries C in version A and C' in version B.
        let offsets: &[u16] = match block {
            0 => &[OFFSET_A],
            1 => &[OFFSET_B],
            2 => &[OFFSET_C, OFFSET_CP],
            3 => &[OFFSET_D],
            _ => return None,
        };
        let syndrome = block_syndrome(word);
        let mut chosen = None;
        for &offset in offsets {
            if syndrome == offset {
                chosen = Some(word);
                break;
            }
        }
        if chosen.is_none() {
            for &offset in offsets {
                if let Some(fixed) = correct_block(word, offset)
                    && fixed != word
                {
                    chosen = Some(fixed);
                    corrected += 1;
                    break;
                }
            }
        }
        let fixed = chosen?;
        // Only tolerate a single corrected block per group; this keeps
        // false locks from random bit errors extremely unlikely.
        if corrected > 1 {
            return None;
        }
        words[block] = fixed;
    }
    let version_b = ((words[1] >> 10) as u16) & 0x0800 != 0;
    let c_syn = block_syndrome(words[2]);
    if (version_b && c_syn != OFFSET_CP) || (!version_b && c_syn != OFFSET_C) {
        return None;
    }
    let data = [
        ((words[0] >> 10) & 0xFFFF) as u16,
        ((words[1] >> 10) & 0xFFFF) as u16,
        ((words[2] >> 10) & 0xFFFF) as u16,
        ((words[3] >> 10) & 0xFFFF) as u16,
    ];
    Some((data, corrected > 0))
}

/// Pull complete validated groups out of a decoded 1187.5 bit/s data stream.
#[derive(Default)]
pub struct RdsBitStream {
    pending: VecDeque<u8>,
}

impl RdsBitStream {
    pub fn push_bits(&mut self, bits: &[u8]) -> Vec<RdsGroup> {
        self.push_bits_tagged(bits)
            .into_iter()
            .map(|(group, _)| group)
            .collect()
    }

    /// Like `push_bits`, but tags each group with whether a single-bit block
    /// error was corrected to validate it.
    pub fn push_bits_tagged(&mut self, bits: &[u8]) -> Vec<(RdsGroup, bool)> {
        self.pending.extend(bits.iter().map(|&b| b & 1));
        let mut out = Vec::new();
        while self.pending.len() >= 104 {
            let slice: [u8; 104] = std::array::from_fn(|i| self.pending[i]);
            if let Some((data, corrected)) = take_group(&slice) {
                for _ in 0..104 {
                    self.pending.pop_front();
                }
                out.push((
                    RdsGroup {
                        pi: data[0],
                        block_b: data[1],
                        block_c: data[2],
                        block_d: data[3],
                    },
                    corrected,
                ));
            } else {
                self.pending.pop_front();
            }
        }
        out
    }

    pub fn pending_bits(&self) -> usize {
        self.pending.len()
    }
}

/// Decode a complete bit buffer into valid groups (scanning for block sync).
pub fn decode_groups(bits: &[u8]) -> Vec<RdsGroup> {
    let mut stream = RdsBitStream::default();
    stream.push_bits(bits)
}

/// Clock time and date carried by group 4A.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RdsClock {
    pub mjd: u32,
    pub year: i32,
    pub month: u8,
    pub day: u8,
    pub hour: u8,
    pub minute: u8,
    /// Local time offset from UTC in half-hours (signed).
    pub lto_half_hours: i8,
}

impl RdsClock {
    fn from_mjd(mjd: u32, hour: u8, minute: u8, lto_half_hours: i8) -> Self {
        let (year, month, day) = civil_from_mjd(mjd);
        Self {
            mjd,
            year,
            month,
            day,
            hour,
            minute,
            lto_half_hours,
        }
    }

    /// Local date/time after applying the broadcast local time offset, or
    /// `None` if the decoded fields are not a valid calendar time.
    pub fn local_date_time(&self) -> Option<(i32, u8, u8, u8, u8)> {
        use chrono::{Datelike, Timelike};
        let date =
            chrono::NaiveDate::from_ymd_opt(self.year, u32::from(self.month), u32::from(self.day))?;
        let base = date.and_hms_opt(u32::from(self.hour), u32::from(self.minute), 0)?;
        let local = base + chrono::Duration::minutes(i64::from(self.lto_half_hours) * 30);
        Some((
            local.year(),
            local.month() as u8,
            local.day() as u8,
            local.hour() as u8,
            local.minute() as u8,
        ))
    }
}

/// Convert a Modified Julian Day to a Gregorian calendar date.
fn civil_from_mjd(mjd: u32) -> (i32, u8, u8) {
    // MJD 40587 is 1970-01-01.
    let z = mjd as i64 - 40_587 + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1_460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = (y + i64::from(m <= 2)) as i32;
    (year, m as u8, d as u8)
}

/// Decode one RDS character byte using the EBU Latin character set
/// (EN 50067:1998 Annex E / IEC 62106 G0 table).  RDS text is not UTF-8 or
/// Latin-1: bytes 0x24, 0x5E, 0x60, 0x7E and the whole 0x80-0xFF range have
/// their own mappings (currency sign, accents, Cyrillic/Greek symbols,
/// arrows, etc.).  Control bytes 0x00-0x1F mostly map to spaces; 0x0A/0x0D
/// stay line breaks and 0x1F is soft hyphen.
pub fn rds_char(byte: u8) -> &'static str {
    const TABLE: [&str; 256] = [
        // 0x00 - 0x1F
        " ", " ", " ", " ", " ", " ", " ", " ", " ", " ", "\n", " ", " ", "\r", " ", " ", " ", " ",
        " ", " ", " ", " ", " ", " ", " ", " ", " ", " ", " ", " ", " ", "\u{00AD}",
        // 0x20 - 0x2F
        " ", "!", "\"", "#", "¤", "%", "&", "'", "(", ")", "*", "+", ",", "-", ".", "/",
        // 0x30 - 0x3F
        "0", "1", "2", "3", "4", "5", "6", "7", "8", "9", ":", ";", "<", "=", ">", "?",
        // 0x40 - 0x4F
        "@", "A", "B", "C", "D", "E", "F", "G", "H", "I", "J", "K", "L", "M", "N", "O",
        // 0x50 - 0x5F
        "P", "Q", "R", "S", "T", "U", "V", "W", "X", "Y", "Z", "[", "\\", "]", "―", "_",
        // 0x60 - 0x6F
        "‖", "a", "b", "c", "d", "e", "f", "g", "h", "i", "j", "k", "l", "m", "n", "o",
        // 0x70 - 0x7F
        "p", "q", "r", "s", "t", "u", "v", "w", "x", "y", "z", "{", "|", "}", "¯", " ",
        // 0x80 - 0x8F
        "á", "à", "é", "è", "í", "ì", "ó", "ò", "ú", "ù", "Ñ", "Ç", "Ş", "β", "¡", "Ĳ",
        // 0x90 - 0x9F
        "â", "ä", "ê", "ë", "î", "ï", "ô", "ö", "û", "ü", "ñ", "ç", "ş", "ǧ", "ı", "ĳ",
        // 0xA0 - 0xAF
        "ª", "α", "©", "‰", "Ǧ", "ě", "ň", "ő", "π", "€", "£", "$", "←", "↑", "→", "↓",
        // 0xB0 - 0xBF
        "º", "¹", "²", "³", "±", "İ", "ń", "ű", "µ", "¿", "÷", "°", "¼", "½", "¾", "§",
        // 0xC0 - 0xCF
        "Á", "À", "É", "È", "Í", "Ì", "Ó", "Ò", "Ú", "Ù", "Ř", "Č", "Š", "Ž", "Ð", "Ŀ",
        // 0xD0 - 0xDF
        "Â", "Ä", "Ê", "Ë", "Î", "Ï", "Ô", "Ö", "Û", "Ü", "ř", "č", "š", "ž", "đ", "ŀ",
        // 0xE0 - 0xEF
        "Ã", "Å", "Æ", "Œ", "ŷ", "Ý", "Õ", "Ø", "Þ", "Ŋ", "Ŕ", "Ć", "Ś", "Ź", "Ŧ", "ð",
        // 0xF0 - 0xFF
        "ã", "å", "æ", "œ", "ŵ", "ý", "õ", "ø", "þ", "ŋ", "ŕ", "ć", "ś", "ź", "ŧ", " ",
    ];
    TABLE[usize::from(byte)]
}

/// Decode an RDS text field until NUL or CR, mapping bytes through the EBU
/// character set.  Unseen trailing bytes are NUL and stop the string.
fn decode_rds_text(bytes: &[u8], stop_at_cr: bool) -> String {
    let mut out = String::new();
    for &byte in bytes {
        if byte == 0 || (stop_at_cr && byte == b'\r') {
            break;
        }
        out.push_str(rds_char(byte));
    }
    out.trim_end().to_owned()
}

/// One content-type tag from RadioText+ (RT+, RDS Forum R06/040_1).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RdsRtPlusTag {
    /// 6-bit RT+ content type code (0 means unused).
    pub content_type: u8,
    /// Character offset into the RadioText string.
    pub start: u8,
    /// Length in characters.
    pub length: u8,
    /// Decoded substring of the current RadioText.
    pub text: String,
}

/// Another network reported by Enhanced Other Networks (EON, group 14).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RdsOtherNetwork {
    pub pi: u16,
    pub tp: bool,
    pub ta: bool,
    pub pty: Option<u8>,
    pub ps: String,
    pub af: Vec<u16>,
    pub af_regional: Vec<u16>,
    /// Linkage set number (EON variant 12) when linkage is present.
    pub linkage: Option<u16>,
    /// Programme Item Number of the other network (variant 14).
    pub pin: Option<u16>,
    /// Broadcaster data (variant 15).
    pub broadcaster_data: Option<u16>,
}

/// Human-readable names for the four RDS Decoder Identification flags.
pub fn di_flags(di: u8) -> Vec<&'static str> {
    const NAMES: [&str; 4] = ["dynamic PTY", "compressed", "artificial head", "stereo"];
    NAMES
        .iter()
        .enumerate()
        .filter(|&(bit, _)| di & (1 << bit) != 0)
        .map(|(_, &name)| name)
        .collect()
}

/// RDS country code table (EN 50067 Annex D / RDS Forum D.2): the top nibble
/// of PI selects an entry in the ECC-identified row.
pub fn country_code(pi: u16, ecc: u8) -> Option<&'static str> {
    const RDS_COUNTRY_CODES: [(u8, [&str; 15]); 20] = [
        (
            0xA0,
            [
                "us", "us", "us", "us", "us", "us", "us", "us", "us", "us", "us", "--", "us", "us",
                "--",
            ],
        ),
        (
            0xA1,
            [
                "--", "--", "--", "--", "--", "--", "--", "--", "--", "--", "ca", "ca", "ca", "ca",
                "gl",
            ],
        ),
        (
            0xA2,
            [
                "ai", "ag", "ec", "fk", "bb", "bz", "ky", "cr", "cu", "ar", "br", "bm", "an", "gp",
                "bs",
            ],
        ),
        (
            0xA3,
            [
                "bo", "co", "jm", "mq", "gf", "py", "ni", "--", "pa", "dm", "do", "cl", "gd", "tc",
                "gy",
            ],
        ),
        (
            0xA4,
            [
                "gt", "hn", "aw", "--", "ms", "tt", "pe", "sr", "uy", "kn", "lc", "sv", "ht", "ve",
                "--",
            ],
        ),
        (
            0xA5,
            [
                "--", "--", "--", "--", "--", "--", "--", "--", "--", "--", "mx", "vc", "mx", "mx",
                "mx",
            ],
        ),
        (
            0xA6,
            [
                "--", "--", "--", "--", "--", "--", "--", "--", "--", "--", "--", "--", "--", "--",
                "pm",
            ],
        ),
        (
            0xD0,
            [
                "cm", "cf", "dj", "mg", "ml", "ao", "gq", "ga", "gn", "za", "bf", "cg", "tg", "bj",
                "mw",
            ],
        ),
        (
            0xD1,
            [
                "na", "lr", "gh", "mr", "st", "cv", "sn", "gm", "bi", "--", "bw", "km", "tz", "et",
                "bg",
            ],
        ),
        (
            0xD2,
            [
                "sl", "zw", "mz", "ug", "sz", "ke", "so", "ne", "td", "gw", "zr", "ci", "tz", "zm",
                "--",
            ],
        ),
        (
            0xD3,
            [
                "--", "--", "eh", "--", "rw", "ls", "--", "sc", "--", "mu", "--", "sd", "--", "--",
                "--",
            ],
        ),
        (
            0xE0,
            [
                "de", "dz", "ad", "il", "it", "be", "ru", "ps", "al", "at", "hu", "mt", "de", "--",
                "eg",
            ],
        ),
        (
            0xE1,
            [
                "gr", "cy", "sm", "ch", "jo", "fi", "lu", "bg", "dk", "gi", "iq", "gb", "ly", "ro",
                "fr",
            ],
        ),
        (
            0xE2,
            [
                "ma", "cz", "pl", "va", "sk", "sy", "tn", "--", "li", "is", "mc", "lt", "rs", "es",
                "no",
            ],
        ),
        (
            0xE3,
            [
                "me", "ie", "tr", "mk", "--", "--", "--", "nl", "lv", "lb", "az", "hr", "kz", "se",
                "by",
            ],
        ),
        (
            0xE4,
            [
                "md", "ee", "kg", "--", "--", "ua", "ks", "pt", "si", "am", "--", "ge", "--", "--",
                "ba",
            ],
        ),
        (
            0xF0,
            [
                "au", "au", "au", "au", "au", "au", "au", "au", "sa", "af", "mm", "cn", "kp", "bh",
                "my",
            ],
        ),
        (
            0xF1,
            [
                "ki", "bt", "bd", "pk", "fj", "om", "nr", "ir", "nz", "sb", "bn", "lk", "tw", "kr",
                "hk",
            ],
        ),
        (
            0xF2,
            [
                "kw", "qa", "kh", "ws", "in", "mo", "vn", "ph", "jp", "sg", "mv", "id", "ae", "np",
                "vu",
            ],
        ),
        (
            0xF3,
            [
                "la", "th", "to", "--", "--", "--", "--", "--", "pg", "--", "ye", "--", "--", "fm",
                "mn",
            ],
        ),
    ];
    let cc = usize::from((pi >> 12) as u8);
    if cc == 0 {
        return None;
    }
    let (_, codes) = RDS_COUNTRY_CODES.iter().find(|(code, _)| *code == ecc)?;
    let code = codes.get(cc - 1).copied()?;
    (code != "--").then_some(code)
}

/// Full country name for an RDS PI code once its Extended Country Code has
/// been received (group 1A slow labelling variant 0).
pub fn country_name(pi: u16, ecc: u8) -> Option<&'static str> {
    const COUNTRY_NAMES: [(&str, &str); 204] = [
        ("ad", "Andorra"),
        ("ae", "United Arab Emirates"),
        ("af", "Afghanistan"),
        ("ag", "Antigua & Barbuda"),
        ("ai", "Anguilla"),
        ("al", "Albania"),
        ("am", "Armenia"),
        ("an", "Netherlands Antilles"),
        ("ao", "Angola"),
        ("ar", "Argentina"),
        ("at", "Austria"),
        ("au", "Australia"),
        ("aw", "Aruba"),
        ("az", "Azerbaijan"),
        ("ba", "Bosnia & Herzegovina"),
        ("bb", "Barbados"),
        ("bd", "Bangladesh"),
        ("be", "Belgium"),
        ("bf", "Burkina Faso"),
        ("bg", "Bulgaria"),
        ("bh", "Bahrain"),
        ("bi", "Burundi"),
        ("bj", "Benin"),
        ("bm", "Bermuda"),
        ("bn", "Brunei"),
        ("bo", "Bolivia"),
        ("br", "Brazil"),
        ("bs", "Bahamas"),
        ("bt", "Bhutan"),
        ("bw", "Botswana"),
        ("by", "Belarus"),
        ("bz", "Belize"),
        ("ca", "Canada"),
        ("cf", "Central African Rep."),
        ("cg", "Congo (Rep.)"),
        ("ch", "Switzerland"),
        ("ci", "Côte d’Ivoire"),
        ("cl", "Chile"),
        ("cm", "Cameroon"),
        ("cn", "China"),
        ("co", "Colombia"),
        ("cr", "Costa Rica"),
        ("cu", "Cuba"),
        ("cv", "Cape Verde"),
        ("cy", "Cyprus"),
        ("cz", "Czech Republic"),
        ("de", "Germany"),
        ("dj", "Djibouti"),
        ("dk", "Denmark"),
        ("dm", "Dominica"),
        ("do", "Dominican Republic"),
        ("dz", "Algeria"),
        ("ec", "Ecuador"),
        ("ee", "Estonia"),
        ("eg", "Egypt"),
        ("eh", "Western Sahara"),
        ("es", "Spain"),
        ("et", "Ethiopia"),
        ("fi", "Finland"),
        ("fj", "Fiji"),
        ("fk", "Falkland Islands"),
        ("fm", "Micronesia"),
        ("fr", "France"),
        ("ga", "Gabon"),
        ("gb", "United Kingdom"),
        ("gd", "Grenada"),
        ("ge", "Georgia"),
        ("gf", "French Guiana"),
        ("gh", "Ghana"),
        ("gi", "Gibraltar"),
        ("gl", "Greenland"),
        ("gm", "Gambia"),
        ("gn", "Guinea"),
        ("gp", "Guadeloupe"),
        ("gq", "Equatorial Guinea"),
        ("gr", "Greece"),
        ("gt", "Guatemala"),
        ("gw", "Guinea-Bissau"),
        ("gy", "Guyana"),
        ("hk", "Hong Kong"),
        ("hn", "Honduras"),
        ("hr", "Croatia"),
        ("ht", "Haiti"),
        ("hu", "Hungary"),
        ("id", "Indonesia"),
        ("ie", "Ireland"),
        ("il", "Israel"),
        ("in", "India"),
        ("iq", "Iraq"),
        ("ir", "Iran"),
        ("is", "Iceland"),
        ("it", "Italy"),
        ("jm", "Jamaica"),
        ("jo", "Jordan"),
        ("jp", "Japan"),
        ("ke", "Kenya"),
        ("kg", "Kyrgyzstan"),
        ("kh", "Cambodia"),
        ("ki", "Kiribati"),
        ("km", "Comoros"),
        ("kn", "St Kitts & Nevis"),
        ("kp", "Korea (North)"),
        ("kr", "Korea (South)"),
        ("ks", "Kosovo"),
        ("kw", "Kuwait"),
        ("ky", "Cayman Islands"),
        ("kz", "Kazakhstan"),
        ("la", "Laos"),
        ("lb", "Lebanon"),
        ("lc", "St Lucia"),
        ("li", "Liechtenstein"),
        ("lk", "Sri Lanka"),
        ("lr", "Liberia"),
        ("ls", "Lesotho"),
        ("lt", "Lithuania"),
        ("lu", "Luxembourg"),
        ("lv", "Latvia"),
        ("ly", "Libya"),
        ("ma", "Morocco"),
        ("mc", "Monaco"),
        ("md", "Moldova"),
        ("me", "Montenegro"),
        ("mg", "Madagascar"),
        ("mk", "North Macedonia"),
        ("ml", "Mali"),
        ("mm", "Myanmar (Burma)"),
        ("mn", "Mongolia"),
        ("mo", "Macau"),
        ("mq", "Martinique"),
        ("mr", "Mauritania"),
        ("ms", "Montserrat"),
        ("mt", "Malta"),
        ("mu", "Mauritius"),
        ("mv", "Maldives"),
        ("mw", "Malawi"),
        ("mx", "Mexico"),
        ("my", "Malaysia"),
        ("mz", "Mozambique"),
        ("na", "Namibia"),
        ("ne", "Niger"),
        ("ni", "Nicaragua"),
        ("nl", "Netherlands"),
        ("no", "Norway"),
        ("np", "Nepal"),
        ("nr", "Nauru"),
        ("nz", "New Zealand"),
        ("om", "Oman"),
        ("pa", "Panama"),
        ("pe", "Peru"),
        ("pg", "Papua New Guinea"),
        ("ph", "Philippines"),
        ("pk", "Pakistan"),
        ("pl", "Poland"),
        ("pm", "St Pierre & Miquelon"),
        ("ps", "Palestine"),
        ("pt", "Portugal"),
        ("py", "Paraguay"),
        ("qa", "Qatar"),
        ("ro", "Romania"),
        ("rs", "Serbia"),
        ("ru", "Russia"),
        ("rw", "Rwanda"),
        ("sa", "Saudi Arabia"),
        ("sb", "Solomon Islands"),
        ("sc", "Seychelles"),
        ("sd", "Sudan"),
        ("se", "Sweden"),
        ("sg", "Singapore"),
        ("si", "Slovenia"),
        ("sk", "Slovakia"),
        ("sl", "Sierra Leone"),
        ("sm", "San Marino"),
        ("sn", "Senegal"),
        ("so", "Somalia"),
        ("sr", "Suriname"),
        ("st", "Sao Tome & Principe"),
        ("sv", "El Salvador"),
        ("sy", "Syria"),
        ("sz", "Eswatini (Swaziland)"),
        ("tc", "Turks & Caicos Is"),
        ("td", "Chad"),
        ("tg", "Togo"),
        ("th", "Thailand"),
        ("tn", "Tunisia"),
        ("to", "Tonga"),
        ("tr", "Turkey"),
        ("tt", "Trinidad & Tobago"),
        ("tw", "Taiwan"),
        ("tz", "Tanzania"),
        ("ua", "Ukraine"),
        ("ug", "Uganda"),
        ("us", "United States"),
        ("uy", "Uruguay"),
        ("va", "Vatican City"),
        ("vc", "St Vincent"),
        ("ve", "Venezuela"),
        ("vn", "Vietnam"),
        ("vu", "Vanuatu"),
        ("ws", "Samoa (western)"),
        ("ye", "Yemen"),
        ("za", "South Africa"),
        ("zm", "Zambia"),
        ("zr", "DR Congo"),
        ("zw", "Zimbabwe"),
    ];
    let code = country_code(pi, ecc)?;
    COUNTRY_NAMES
        .iter()
        .find(|(iso, _)| *iso == code)
        .map(|(_, name)| *name)
}

/// Human-readable Open Data Application name for an AID announced by
/// group 3A (RDS Forum R13/041_2 and later; unknown AIDs return "Unknown ODA").
pub fn oda_app_name(aid: u16) -> &'static str {
    const NAMES: [(u16, &str); 137] = [
        (0x0000, "None"),
        (0x0093, "Cross referencing DAB within RDS"),
        (0x0BCB, "Leisure & Practical Info for Drivers"),
        (0x0C24, "ELECTRABEL-DSM 7"),
        (0x0CC1, "Wireless Playground broadcast control signal"),
        (0x0D45, "RDS-TMC: ALERT-C / EN ISO 14819-1"),
        (0x0D8B, "ELECTRABEL-DSM 18"),
        (0x0E2C, "ELECTRABEL-DSM 3"),
        (0x0E31, "ELECTRABEL-DSM 13"),
        (0x0F87, "ELECTRABEL-DSM 2"),
        (0x125F, "I-FM-RDS for fixed and mobile devices"),
        (0x1BDA, "ELECTRABEL-DSM 1"),
        (0x1C5E, "ELECTRABEL-DSM 20"),
        (0x1C68, "ITIS In-vehicle data base"),
        (0x1CB1, "ELECTRABEL-DSM 10"),
        (0x1D47, "ELECTRABEL-DSM 4"),
        (0x1DC2, "CITIBUS 4"),
        (0x1DC5, "Encrypted TTI using ALERT-Plus"),
        (0x1E8F, "ELECTRABEL-DSM 17"),
        (0x4400, "RDS-Light"),
        (0x4AA1, "RASANT"),
        (0x4AB7, "ELECTRABEL-DSM 9"),
        (0x4BA2, "ELECTRABEL-DSM 5"),
        (0x4BD7, "RadioText+ (RT+)"),
        (0x4BD8, "RadioText Plus / RT+ for eRT"),
        (0x4C59, "CITIBUS 2"),
        (0x4D87, "Radio Commerce System (RCS)"),
        (0x4D95, "ELECTRABEL-DSM 16"),
        (0x4D9A, "ELECTRABEL-DSM 11"),
        (0x50DD, "To warn people in case of disasters or emergency"),
        (0x5757, "Personal weather station"),
        (0x6363, "Hybradio RDS-Net(for testing use, only)"),
        (0x6365, "RDS2 – 9 bit AF lists ODA"),
        (0x6552, "Enhanced RadioText (eRT)"),
        (0x6A7A, "Warning receiver"),
        (0x7373, "Enhanced early warning system"),
        (0xA112, "NL _ Alert system"),
        (0xA911, "Data FM Selective Multipoint Messaging"),
        (0xABCF, "RF Power Monitoring"),
        (0xC350, "NRSC Song Title and Artist"),
        (0xC3A1, "Personal Radio Service"),
        (0xC3B0, "iTunes Tagging"),
        (0xC3C3, "NAVTEQ Traffic Plus"),
        (0xC4D4, "eEAS"),
        (0xC549, "Smart Grid Broadcast Channel"),
        (0xC563, "ID Logic"),
        (0xC6A7, "Veil Enabled Interactive Device"),
        (0xC737, "Utility Message Channel (UMC)"),
        (0xCB73, "CITIBUS 1"),
        (0xCB97, "ELECTRABEL-DSM 14"),
        (0xCC21, "CITIBUS 3"),
        (0xCD46, "RDS-TMC: ALERT-C"),
        (0xCD47, "RDS-TMC: ALERT-C"),
        (0xCD9E, "ELECTRABEL-DSM 8"),
        (0xCE6B, "Encrypted TTI using ALERT-Plus"),
        (0xE123, "APS Gateway"),
        (0xE1C1, "Action code"),
        (0xE319, "ELECTRABEL-DSM 12"),
        (0xE411, "Beacon downlink"),
        (0xE440, "ELECTRABEL-DSM 15"),
        (0xE4A6, "ELECTRABEL-DSM 19"),
        (0xE5D7, "ELECTRABEL-DSM 6"),
        (0xE911, "EAS open protocol"),
        (0xFF7F, "RFT: Station logo"),
        (0xFF80, "RFT+ (work title)"),
        (0x99A5, "KBW"),
        (0x9992, "KOY"),
        (0x9978, "WHO"),
        (0x99A6, "KCY"),
        (0x9993, "KPQ"),
        (0x999C, "WHP"),
        (0x9990, "KDB"),
        (0x9964, "KQV"),
        (0x999D, "WIL"),
        (0x99A7, "KDF"),
        (0x9994, "KSD"),
        (0x997A, "WIP"),
        (0x9950, "KEX"),
        (0x9965, "KSL"),
        (0x99B3, "WIS"),
        (0x9951, "KFH"),
        (0x9966, "KUJ"),
        (0x997B, "WJR"),
        (0x9952, "KFI"),
        (0x9995, "KUT"),
        (0x99B4, "WJW"),
        (0x9953, "KGA"),
        (0x9967, "KVI"),
        (0x99B5, "WJZ"),
        (0x9991, "KGB"),
        (0x9968, "KWG"),
        (0x997C, "WKY"),
        (0x9954, "KGO"),
        (0x9996, "KXL"),
        (0x997D, "WLS"),
        (0x9955, "KGU"),
        (0x9997, "KXO"),
        (0x997E, "WLW"),
        (0x9956, "KGW"),
        (0x996B, "KYW"),
        (0x999E, "WMC"),
        (0x9957, "KGY"),
        (0x9999, "WBT"),
        (0x999F, "WMT"),
        (0x99AA, "KHQ"),
        (0x996D, "WBZ"),
        (0x9981, "WOC"),
        (0x9958, "KID"),
        (0x996E, "WDZ"),
        (0x99A0, "WOI"),
        (0x9959, "KIT"),
        (0x996F, "WEW"),
        (0x9983, "WOL"),
        (0x995A, "KJR"),
        (0x999A, "WGH"),
        (0x9984, "WOR"),
        (0x995B, "KLO"),
        (0x9971, "WGL"),
        (0x99A1, "WOW"),
        (0x995C, "KLZ"),
        (0x9972, "WGN"),
        (0x99B9, "WRC"),
        (0x995D, "KMA"),
        (0x9973, "WGR"),
        (0x99A2, "WRR"),
        (0x995E, "KMJ"),
        (0x999B, "WGY"),
        (0x99A3, "WSB"),
        (0x995F, "KNX"),
        (0x9975, "WHA"),
        (0x99A4, "WSM"),
        (0x9960, "KOA"),
        (0x9976, "WHB"),
        (0x9988, "WWJ"),
        (0x99AB, "KOB"),
        (0x9977, "WHK"),
        (0x9989, "WWL"),
    ];
    NAMES
        .iter()
        .find(|(id, _)| *id == aid)
        .map(|(_, name)| *name)
        .unwrap_or("Unknown ODA")
}

/// Human-readable RDS programme language name (128-entry language table).
pub fn language_name(code: u8) -> &'static str {
    const NAMES: [&str; 128] = [
        "Unknown",
        "Albanian",
        "Breton",
        "Catalan",
        "Croatian",
        "Welsh",
        "Czech",
        "Danish",
        "German",
        "English",
        "Spanish",
        "Esperanto",
        "Estonian",
        "Basque",
        "Faroese",
        "French",
        "Frisian",
        "Irish",
        "Gaelic",
        "Galician",
        "Icelandic",
        "Italian",
        "Lappish",
        "Latin",
        "Latvian",
        "Luxembourgian",
        "Lithuanian",
        "Hungarian",
        "Maltese",
        "Dutch",
        "Norwegian",
        "Occitan",
        "Polish",
        "Portuguese",
        "Romanian",
        "Romansh",
        "Serbian",
        "Slovak",
        "Slovene",
        "Finnish",
        "Swedish",
        "Turkish",
        "Flemish",
        "Walloon",
        "",
        "",
        "",
        "",
        "",
        "",
        "",
        "",
        "",
        "",
        "",
        "",
        "",
        "",
        "",
        "",
        "",
        "",
        "",
        "",
        "Background",
        "",
        "",
        "",
        "",
        "Zulu",
        "Vietnamese",
        "Uzbek",
        "Urdu",
        "Ukrainian",
        "Thai",
        "Telugu",
        "Tatar",
        "Tamil",
        "Tadzhik",
        "Swahili",
        "SrananTongo",
        "Somali",
        "Sinhalese",
        "Shona",
        "Serbo-Croat",
        "Ruthenian",
        "Russian",
        "Quechua",
        "Pushtu",
        "Punjabi",
        "Persian",
        "Papamiento",
        "Oriya",
        "Nepali",
        "Ndebele",
        "Marathi",
        "Moldovian",
        "Malaysian",
        "Malagasay",
        "Macedonian",
        "Laotian",
        "Korean",
        "Khmer",
        "Kazakh",
        "Kannada",
        "Japanese",
        "Indonesian",
        "Hindi",
        "Hebrew",
        "Hausa",
        "Gurani",
        "Gujurati",
        "Greek",
        "Georgian",
        "Fulani",
        "Dari",
        "Churash",
        "Chinese",
        "Burmese",
        "Bulgarian",
        "Bengali",
        "Belorussian",
        "Bambora",
        "Azerbaijan",
        "Assamese",
        "Armenian",
        "Arabic",
        "Amharic",
    ];
    match NAMES.get(usize::from(code)) {
        Some(&name) if !name.is_empty() => name,
        _ => "Unknown",
    }
}

/// Decode a Programme Item Number into (day of month, hour, minute).
pub fn pin_parts(pin: u16) -> Option<(u8, u8, u8)> {
    let day = ((pin >> 11) & 0x1F) as u8;
    let hour = ((pin >> 6) & 0x1F) as u8;
    let minute = (pin & 0x3F) as u8;
    (day >= 1 && hour <= 24 && minute <= 59).then_some((day, hour, minute))
}

impl RdsRtPlusTag {
    pub fn content_name(&self) -> &'static str {
        rt_plus_name(self.content_type)
    }
}

/// Human-readable RT+ content type name.
pub fn rt_plus_name(content_type: u8) -> &'static str {
    const NAMES: [&str; 64] = [
        "dummy_class",
        "item.title",
        "item.album",
        "item.tracknumber",
        "item.artist",
        "item.composition",
        "item.movement",
        "item.conductor",
        "item.composer",
        "item.band",
        "item.comment",
        "item.genre",
        "info.news",
        "info.news.local",
        "info.stockmarket",
        "info.sport",
        "info.lottery",
        "info.horoscope",
        "info.daily_diversion",
        "info.health",
        "info.event",
        "info.scene",
        "info.cinema",
        "info.tv",
        "info.date_time",
        "info.weather",
        "info.traffic",
        "info.alarm",
        "info.advertisement",
        "info.url",
        "info.other",
        "stationname.short",
        "stationname.long",
        "programme.now",
        "programme.next",
        "programme.part",
        "programme.host",
        "programme.editorial_staff",
        "programme.frequency",
        "programme.homepage",
        "programme.subchannel",
        "phone.hotline",
        "phone.studio",
        "phone.other",
        "sms.studio",
        "sms.other",
        "email.hotline",
        "email.studio",
        "email.other",
        "mms.other",
        "chat",
        "chat.centre",
        "vote.question",
        "vote.centre",
        "unknown",
        "unknown",
        "unknown",
        "unknown",
        "unknown",
        "place",
        "appointment",
        "identifier",
        "purchase",
        "get_data",
    ];
    NAMES
        .get(usize::from(content_type))
        .copied()
        .unwrap_or("unknown")
}

/// Decode the Enhanced RadioText buffer.  The buffer is NUL-initialised and
/// terminated by NUL or CR; UTF-8 is lossily decoded, UCS-2 is read as
/// big-endian code units.
fn decode_ert(bytes: &[u8], utf8: bool) -> String {
    if utf8 {
        let end = bytes
            .iter()
            .position(|&b| b == 0 || b == b'\r')
            .unwrap_or(bytes.len());
        String::from_utf8_lossy(&bytes[..end]).trim_end().to_owned()
    } else {
        let mut out = String::new();
        for pair in bytes.chunks_exact(2) {
            let unit = u16::from_be_bytes([pair[0], pair[1]]);
            if unit == 0 || unit == 0x000D {
                break;
            }
            out.push(char::from_u32(u32::from(unit)).unwrap_or('\u{FFFD}'));
        }
        out.trim_end().to_owned()
    }
}

/// Current assembled RDS metadata.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RdsData {
    pub pi: Option<u16>,
    pub pty: Option<u8>,
    /// Validated RDS groups received for the current PI since the last
    /// station change (useful as a quick reception-quality indicator).
    pub groups: u64,
    /// Groups that needed a single-bit block error correction to validate.
    pub corrected_groups: u64,
    pub tp: bool,
    pub ta: bool,
    pub ms: bool,
    pub ps: String,
    /// Decoder Identification bits from group 0: bit 0 dynamic PTY, bit 1
    /// compressed, bit 2 artificial head, bit 3 stereo.
    pub di: u8,
    /// Extended Country Code from group 1A slow labelling variant 0.
    pub ecc: Option<u8>,
    /// Programme language code from group 1A slow labelling variant 3.
    pub language: Option<u8>,
    /// Programme Item Number from group 1A/1B (day/hour/minute reference).
    pub pin: Option<u16>,
    /// Traffic Message Channel id (slow labelling variant 1).
    pub tmc_id: Option<u16>,
    /// Broadcaster bits (slow labelling variant 6).
    pub slc_broadcaster_bits: Option<u16>,
    /// Emergency Warning System code (slow labelling variant 7).
    pub ews: Option<u16>,
    /// Programme Type Name from group 10A (empty if not transmitted).
    pub ptyn: String,
    pub rt: String,
    /// Enhanced RadioText (RDS2 ODA 0x6552), UTF-8 or UCS-2 decoded.
    pub ert: String,
    /// RDS2 Long PS name from group 15A (UTF-8, up to 32 bytes).
    pub long_ps: String,
    pub af: Vec<u16>,
    /// Method B regional-variant alternative frequencies.
    pub af_regional: Vec<u16>,
    pub clock: Option<RdsClock>,
    /// RadioText+ content tags (empty when the station carries no RT+ ODA).
    pub rt_plus: Vec<RdsRtPlusTag>,
    /// RadioText+ tags for the RDS2 Enhanced RadioText (ODA 0x4BD8).
    pub ert_plus: Vec<RdsRtPlusTag>,
    /// Other networks advertised via Enhanced Other Networks (group 14).
    pub other_networks: Vec<RdsOtherNetwork>,
    /// Open Data Application ids announced by group 3A.
    pub oda_apps: Vec<u16>,
}

impl RdsData {
    /// Country resolved from PI and the extended country code (if received).
    pub fn country(&self) -> Option<&'static str> {
        match (self.pi, self.ecc) {
            (Some(pi), Some(ecc)) => country_name(pi, ecc),
            _ => None,
        }
    }

    /// One-line human-readable summary for copying/logging.
    pub fn summary(&self) -> String {
        let mut parts = Vec::new();
        if let Some(pi) = self.pi {
            parts.push(format!("PI {pi:04X}"));
        }
        if let Some(pty) = self.pty {
            parts.push(format!("PTY {pty} ({})", pty_name(pty)));
        }
        if !self.ps.is_empty() {
            parts.push(format!("PS \"{}\"", self.ps));
        }
        if !self.ptyn.is_empty() {
            parts.push(format!("PTYN \"{}\"", self.ptyn));
        }
        if !self.rt.is_empty() {
            parts.push(format!("RT \"{}\"", self.rt));
        }
        if !self.ert.is_empty() {
            parts.push(format!("eRT \"{}\"", self.ert));
        }
        if !self.long_ps.is_empty() {
            parts.push(format!("Long PS \"{}\"", self.long_ps));
        }
        for tag in &self.rt_plus {
            parts.push(format!("RT+ {} \"{}\"", tag.content_name(), tag.text));
        }
        for tag in &self.ert_plus {
            parts.push(format!("eRT+ {} \"{}\"", tag.content_name(), tag.text));
        }
        let mut flags = Vec::new();
        if self.tp {
            flags.push("TP");
        }
        if self.ta {
            flags.push("TA");
        }
        if self.ms {
            flags.push("MS");
        }
        if !flags.is_empty() {
            parts.push(flags.join("/"));
        }
        let di = di_flags(self.di);
        if !di.is_empty() {
            parts.push(format!("DI {}", di.join("/")));
        }
        if let Some(ecc) = self.ecc {
            parts.push(format!("ECC {ecc:02X}"));
        }
        if let Some(country) = self.country() {
            parts.push(format!("Country {country}"));
        }
        if let Some(language) = self.language {
            parts.push(format!("Language {}", language_name(language)));
        }
        if let Some(pin) = self.pin
            && let Some((day, hour, minute)) = pin_parts(pin)
        {
            parts.push(format!("PIN day {day} {hour:02}:{minute:02}"));
        }
        if let Some(tmc_id) = self.tmc_id {
            parts.push(format!("TMC ID {tmc_id}"));
        }
        if let Some(bits) = self.slc_broadcaster_bits {
            parts.push(format!("SLC broadcaster 0x{bits:03X}"));
        }
        if let Some(ews) = self.ews {
            parts.push(format!("EWS 0x{ews:03X}"));
        }
        if !self.af.is_empty() {
            let af: Vec<String> = self
                .af
                .iter()
                .map(|&tenths| format!("{:.1}", tenths as f64 / 10.0))
                .collect();
            parts.push(format!("AF {}", af.join(",")));
        }
        if !self.af_regional.is_empty() {
            let af: Vec<String> = self
                .af_regional
                .iter()
                .map(|&tenths| format!("{:.1}", tenths as f64 / 10.0))
                .collect();
            parts.push(format!("AF regional {}", af.join(",")));
        }
        if let Some(clock) = self.clock {
            parts.push(format!(
                "UTC {:04}-{:02}-{:02} {:02}:{:02} (LTO {:+.1} h)",
                clock.year,
                clock.month,
                clock.day,
                clock.hour,
                clock.minute,
                clock.lto_half_hours as f64 / 2.0
            ));
            if let Some((year, month, day, hour, minute)) = clock.local_date_time() {
                parts.push(format!(
                    "Local {year:04}-{month:02}-{day:02} {hour:02}:{minute:02}"
                ));
            }
        }
        for net in &self.other_networks {
            let mut fields = Vec::new();
            if net.tp {
                fields.push("TP".to_string());
            }
            if net.ta {
                fields.push("TA".to_string());
            }
            if let Some(pty) = net.pty {
                fields.push(format!("PTY {pty} ({})", pty_name(pty)));
            }
            if !net.ps.is_empty() {
                fields.push(format!("\"{}\"", net.ps));
            }
            if !net.af.is_empty() {
                let af: Vec<String> = net
                    .af
                    .iter()
                    .map(|&tenths| format!("{:.1}", tenths as f64 / 10.0))
                    .collect();
                fields.push(format!("AF {}", af.join(",")));
            }
            if !net.af_regional.is_empty() {
                let af: Vec<String> = net
                    .af_regional
                    .iter()
                    .map(|&tenths| format!("{:.1}", tenths as f64 / 10.0))
                    .collect();
                fields.push(format!("AF regional {}", af.join(",")));
            }
            if let Some(linkage) = net.linkage {
                fields.push(format!("linkage {linkage}"));
            }
            if let Some(pin) = net.pin
                && let Some((day, hour, minute)) = pin_parts(pin)
            {
                fields.push(format!("PIN day {day} {hour:02}:{minute:02}"));
            }
            if let Some(data) = net.broadcaster_data {
                fields.push(format!("BD {data:04X}"));
            }
            parts.push(format!("EON {:04X} {}", net.pi, fields.join(" ")));
        }
        for &aid in &self.oda_apps {
            parts.push(format!("ODA {aid:04X} ({})", oda_app_name(aid)));
        }
        parts.join(" | ")
    }

    /// Structured snapshot used by the GUI's Copy JSON action and
    /// `rsp-probe`'s `--json` output.
    pub fn to_json(&self) -> serde_json::Value {
        let tags_json = |tags: &[RdsRtPlusTag]| -> Vec<serde_json::Value> {
            tags.iter()
                .map(|tag| {
                    serde_json::json!({
                        "content_type": tag.content_type,
                        "name": tag.content_name(),
                        "start": tag.start,
                        "length": tag.length,
                        "text": tag.text,
                    })
                })
                .collect()
        };
        serde_json::json!({
            "summary": self.summary(),
            "pi": self.pi.map(|pi| format!("{pi:04X}")),
            "pty": self.pty,
            "groups": self.groups,
            "corrected_groups": self.corrected_groups,
            "pty_name": self.pty.map(pty_name),
            "ps": self.ps,
            "long_ps": self.long_ps,
            "ptyn": self.ptyn,
            "rt": self.rt,
            "ert": self.ert,
            "rt_plus": tags_json(&self.rt_plus),
            "ert_plus": tags_json(&self.ert_plus),
            "tp": self.tp,
            "ta": self.ta,
            "ms": self.ms,
            "di": self.di,
            "di_flags": di_flags(self.di),
            "ecc": self.ecc,
            "country": self.country(),
            "language": self.language,
            "language_name": self.language.map(language_name),
            "pin": self.pin,
            "tmc_id": self.tmc_id,
            "slc_broadcaster_bits": self.slc_broadcaster_bits,
            "ews": self.ews,
            "af_mhz": self.af.iter().map(|&tenths| tenths as f64 / 10.0).collect::<Vec<_>>(),
            "af_regional_mhz": self.af_regional.iter().map(|&tenths| tenths as f64 / 10.0).collect::<Vec<_>>(),
            "clock": self.clock.map(|clock| format!(
                "{:04}-{:02}-{:02} {:02}:{:02}",
                clock.year, clock.month, clock.day, clock.hour, clock.minute
            )),
            "clock_local": self.clock.and_then(|clock| clock.local_date_time()).map(
                |(year, month, day, hour, minute)| format!(
                    "{year:04}-{month:02}-{day:02} {hour:02}:{minute:02}"
                )
            ),
            "oda_apps": self.oda_apps.iter().map(|&aid| serde_json::json!({
                "aid": format!("{aid:04X}"),
                "name": oda_app_name(aid),
            })).collect::<Vec<_>>(),
            "other_networks": self.other_networks.iter().map(|net| serde_json::json!({
                "pi": format!("{:04X}", net.pi),
                "tp": net.tp,
                "ta": net.ta,
                "pty": net.pty,
                "pty_name": net.pty.map(pty_name),
                "ps": net.ps,
                "af_mhz": net.af.iter().map(|&tenths| tenths as f64 / 10.0).collect::<Vec<_>>(),
                "af_regional_mhz": net.af_regional.iter().map(|&tenths| tenths as f64 / 10.0).collect::<Vec<_>>(),
                "linkage": net.linkage,
                "pin": net.pin,
                "broadcaster_data": net.broadcaster_data,
            })).collect::<Vec<_>>(),
        })
    }
}

/// Alternative-frequency list decoder (EN 50067 3.2.1.6).
///
/// A list starts with a count code 225-249 (count = code - 224), followed by
/// FM codes 1-204 (87.6-107.9 MHz); code 250 marks an LF/MF frequency code
/// (1-135) in the next slot.  205 and 224 are fillers.  If a list arrives
/// without a count header (some synthetic/simple streams) valid FM codes are
/// still accepted leniently.  Completed odd-length Method B lists are pairs
/// anchored on the tuned frequency; regional variants are still included as
/// alternative frequencies.
#[derive(Clone, Debug, Default)]
struct AltFreqList {
    expected: usize,
    received: usize,
    lf_mf_follows: bool,
    raw: Vec<u8>,
}

impl AltFreqList {
    fn clear(&mut self) {
        self.expected = 0;
        self.received = 0;
        self.lf_mf_follows = false;
        self.raw.clear();
    }

    fn insert(&mut self, code: u8, af: &mut Vec<u16>, af_regional: &mut Vec<u16>) {
        if self.lf_mf_follows {
            self.lf_mf_follows = false;
            if (1..=135).contains(&code) {
                if self.expected > 0 {
                    if self.received < self.expected {
                        self.raw.push(0); // LF/MF placeholder; not an FM AF
                        self.received += 1;
                    } else {
                        self.clear();
                    }
                }
                self.maybe_complete(af, af_regional);
            } else {
                self.clear();
            }
            return;
        }
        match code {
            250 => self.lf_mf_follows = true,
            205 | 224 => {}
            225..=249 => {
                self.expected = usize::from(code - 224);
                self.received = 0;
                self.raw.clear();
            }
            1..=204 => {
                if self.expected > 0 {
                    if self.received < self.expected {
                        self.raw.push(code);
                        self.received += 1;
                    } else {
                        self.clear();
                    }
                    self.maybe_complete(af, af_regional);
                } else {
                    // Lenient path for streams without a count header.
                    let tenths = 875 + u16::from(code);
                    if !af.contains(&tenths) {
                        af.push(tenths);
                    }
                }
            }
            _ => self.clear(),
        }
    }

    fn maybe_complete(&mut self, af: &mut Vec<u16>, af_regional: &mut Vec<u16>) {
        if self.expected == 0 || self.received < self.expected {
            return;
        }
        let raw = std::mem::take(&mut self.raw);
        let expected = self.expected;
        self.clear();
        if raw.is_empty() {
            return;
        }
        let is_method_b = expected % 2 == 1 && raw.len() >= 3 && {
            let tuned = raw[0];
            raw[1..]
                .chunks_exact(2)
                .all(|pair| pair[0] == tuned || pair[1] == tuned)
                && raw[1..].len() % 2 == 0
        };
        let mut resolved = Vec::new();
        let mut regional = Vec::new();
        if is_method_b {
            let tuned = raw[0];
            for pair in raw[1..].chunks_exact(2) {
                let (first, second) = (pair[0], pair[1]);
                let non_tuned = if first == tuned { second } else { first };
                if non_tuned != 0 {
                    let tenths = 875 + u16::from(non_tuned);
                    let target = if first < second {
                        &mut resolved
                    } else {
                        &mut regional
                    };
                    if !target.contains(&tenths) {
                        target.push(tenths);
                    }
                }
            }
        } else {
            for code in raw {
                if code != 0 {
                    let tenths = 875 + u16::from(code);
                    if !resolved.contains(&tenths) {
                        resolved.push(tenths);
                    }
                }
            }
        }
        if !resolved.is_empty() || !regional.is_empty() {
            *af = resolved;
            *af_regional = regional;
        }
    }
}

/// Feed both AF bytes of a group 0A block C/block C pair into a list.
fn feed_af_pair(
    list: &mut AltFreqList,
    af: &mut Vec<u16>,
    af_regional: &mut Vec<u16>,
    block_c: u16,
) {
    list.insert((block_c >> 8) as u8, af, af_regional);
    list.insert((block_c & 0xFF) as u8, af, af_regional);
}

#[derive(Clone, Debug, Default)]
struct EonStation {
    tp: bool,
    ta: bool,
    pty: Option<u8>,
    ps: [u8; 8],
    ps_seen: u8,
    af: Vec<u16>,
    af_regional: Vec<u16>,
    af_list: AltFreqList,
    linkage: Option<u16>,
    pin: Option<u16>,
    broadcaster_data: Option<u16>,
}

/// Stateful PS/RT/AF reassembler fed from validated groups.
pub struct RdsDecoder {
    pi: Option<u16>,
    pty: Option<u8>,
    groups: u64,
    corrected_groups: u64,
    tp: bool,
    ta: bool,
    ms: bool,
    ps: [u8; 8],
    ps_seen: u8,
    rt: [u8; 64],
    rt_seen: u64,
    rt_ab: bool,
    af: Vec<u16>,
    af_regional: Vec<u16>,
    af_list: AltFreqList,
    clock: Option<RdsClock>,
    /// ODA application id per 5-bit group type code announced by group 3A.
    oda_app_for_group: [u16; 32],
    oda_apps: Vec<u16>,
    rt_plus_toggle: Option<bool>,
    rt_plus_running: bool,
    rt_plus_tags: Vec<RdsRtPlusTag>,
    ert_plus_toggle: Option<bool>,
    ert_plus_running: bool,
    ert_plus_tags: Vec<RdsRtPlusTag>,
    ptyn: [u8; 8],
    ptyn_seen: u8,
    ptyn_ab: bool,
    di: u8,
    ecc: Option<u8>,
    language: Option<u8>,
    pin: Option<u16>,
    tmc_id: Option<u16>,
    slc_broadcaster_bits: Option<u16>,
    ews: Option<u16>,
    ert: [u8; 128],
    ert_utf8: bool,
    long_ps: [u8; 32],
    eon: BTreeMap<u16, EonStation>,
}

impl Default for RdsDecoder {
    fn default() -> Self {
        Self {
            pi: None,
            pty: None,
            groups: 0,
            corrected_groups: 0,
            tp: false,
            ta: false,
            ms: false,
            ps: [0; 8],
            ps_seen: 0,
            rt: [0; 64],
            rt_seen: 0,
            rt_ab: false,
            af: Vec::new(),
            af_regional: Vec::new(),
            af_list: AltFreqList::default(),
            clock: None,
            oda_app_for_group: [0; 32],
            oda_apps: Vec::new(),
            rt_plus_toggle: None,
            rt_plus_running: false,
            rt_plus_tags: Vec::new(),
            ert_plus_toggle: None,
            ert_plus_running: false,
            ert_plus_tags: Vec::new(),
            ptyn: [0; 8],
            ptyn_seen: 0,
            ptyn_ab: false,
            di: 0,
            ecc: None,
            language: None,
            pin: None,
            tmc_id: None,
            slc_broadcaster_bits: None,
            ews: None,
            ert: [0; 128],
            ert_utf8: false,
            long_ps: [0; 32],
            eon: BTreeMap::new(),
        }
    }
}

impl RdsDecoder {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn push_group(&mut self, group: RdsGroup) {
        if self.pi.is_some_and(|previous| previous != group.pi) {
            // Programme Identification changed: this is a different station
            // on the same frequency, so discard its predecessor's text/AF/clock.
            self.ps = [0; 8];
            self.ps_seen = 0;
            self.rt = [0; 64];
            self.rt_seen = 0;
            self.rt_ab = false;
            self.af.clear();
            self.af_regional.clear();
            self.af_list.clear();
            self.clock = None;
            self.oda_app_for_group = [0; 32];
            self.oda_apps.clear();
            self.rt_plus_toggle = None;
            self.rt_plus_running = false;
            self.rt_plus_tags.clear();
            self.ert_plus_toggle = None;
            self.ert_plus_running = false;
            self.ert_plus_tags.clear();
            self.ptyn = [0; 8];
            self.ptyn_seen = 0;
            self.ptyn_ab = false;
            self.di = 0;
            self.ecc = None;
            self.language = None;
            self.pin = None;
            self.tmc_id = None;
            self.slc_broadcaster_bits = None;
            self.ews = None;
            self.ta = false;
            self.ms = false;
            self.ert = [0; 128];
            self.ert_utf8 = false;
            self.long_ps = [0; 32];
            self.eon.clear();
            self.groups = 0;
            self.corrected_groups = 0;
        }
        self.groups += 1;
        self.pi = Some(group.pi);
        self.pty = Some(group.pty());
        self.tp = group.tp();
        let group_type = group.group_type();
        let version_b = group.version_b();
        let low = group.payload_bits();
        match group_type {
            0 => {
                self.ta = low & 0x10 != 0;
                self.ms = low & 0x08 != 0;
                let segment = (low & 0x03) as usize;
                // One DI flag per group; the segment address selects which
                // of the four decoder-identification bits is being sent.
                let is_di = low & 0x04 != 0;
                if is_di {
                    self.di |= 1 << segment;
                } else {
                    self.di &= !(1 << segment);
                }
                let chars = [(group.block_d >> 8) as u8, (group.block_d & 0xFF) as u8];
                for (i, ch) in chars.into_iter().enumerate() {
                    self.ps[segment * 2 + i] = ch;
                }
                self.ps_seen |= 1 << segment;
                if !version_b {
                    self.add_af_pair(group.block_c);
                }
            }
            2 => {
                let ab = low & 0x10 != 0;
                if ab != self.rt_ab {
                    self.rt_ab = ab;
                    self.rt_seen = 0;
                    // Keep the current RadioText in place and overwrite only
                    // the characters as new segments arrive.  Stations that
                    // scroll or refresh RadioText toggle the A/B flag for
                    // each updated string; clearing the buffer here made the
                    // display blank and refill segment by segment (glitchy
                    // scrolling).  A CR/NUL terminator in the new text trims
                    // any remaining old tail via decode_rds_text().
                }
                let segment = (low & 0x0F) as usize;
                if version_b {
                    let ch = [(group.block_d >> 8) as u8, (group.block_d & 0xFF) as u8];
                    let base = segment * 2;
                    if base + 2 <= self.rt.len() {
                        self.rt[base..base + 2].copy_from_slice(&ch);
                        self.rt_seen |= 1u64 << (base / 2);
                    }
                } else {
                    let ch = [
                        (group.block_c >> 8) as u8,
                        (group.block_c & 0xFF) as u8,
                        (group.block_d >> 8) as u8,
                        (group.block_d & 0xFF) as u8,
                    ];
                    let base = segment * 4;
                    if base + 4 <= self.rt.len() {
                        self.rt[base..base + 4].copy_from_slice(&ch);
                        self.rt_seen |= 1u64 << segment;
                    }
                }
            }
            1 => {
                // Block D is the Programme Item Number; 1A block C carries
                // the slow labelling variant (0 = ECC, 3 = language code).
                let raw_pin = group.block_d;
                self.pin = (raw_pin != 0 && pin_parts(raw_pin).is_some()).then_some(raw_pin);
                if !version_b {
                    match (group.block_c >> 12) & 0x07 {
                        0 => {
                            let ecc = (group.block_c & 0xFF) as u8;
                            if ecc != 0 {
                                self.ecc = Some(ecc);
                            }
                        }
                        1 => {
                            let id = group.block_c & 0x0FFF;
                            if id != 0 {
                                self.tmc_id = Some(id);
                            }
                        }
                        3 => self.language = Some((group.block_c & 0xFF) as u8),
                        6 => self.slc_broadcaster_bits = Some(group.block_c & 0x07FF),
                        7 => self.ews = Some(group.block_c & 0x0FFF),
                        _ => {}
                    }
                }
            }
            3 if !version_b => {
                // Open Data Application announcement: block B's low 5 bits
                // name the group type code that carries the ODA, block D is
                // the 16-bit application id (e.g. 0x4BD7 = RT+, 0x6552 = eRT).
                let code = usize::from(low & 0x1F);
                let previous = self.oda_app_for_group[code];
                self.oda_app_for_group[code] = group.block_d;
                if previous != 0
                    && previous != group.block_d
                    && !self.oda_app_for_group.contains(&previous)
                {
                    self.oda_apps.retain(|&aid| aid != previous);
                }
                if group.block_d != 0 && !self.oda_apps.contains(&group.block_d) {
                    self.oda_apps.push(group.block_d);
                }
                if group.block_d == 0x6552 {
                    // eRT message bit 0 selects UTF-8 (1) or UCS-2 (0).
                    self.ert_utf8 = group.block_c & 0x01 != 0;
                    self.ert = [0; 128];
                }
            }
            4 if !version_b => {
                // Block B bits 1..0 carry MJD[16:15]; block C bits 15..1
                // carry MJD[14:0] and bit 0 carries hour bit 4.  Block D
                // bits 15..12 carry hour bits 3..0, bits 11..6 minutes,
                // and bits 4..0 the signed half-hour local time offset.
                let mjd = (u32::from(low & 0x03) << 15) | u32::from(group.block_c >> 1);
                let hour = ((group.block_c & 0x01) << 4) | (group.block_d >> 12);
                let minute = (group.block_d >> 6) & 0x3F;
                let raw_lto = (group.block_d & 0x1F) as i8;
                let lto = if raw_lto >= 16 { raw_lto - 32 } else { raw_lto };
                if hour < 24 && minute < 60 {
                    self.clock = Some(RdsClock::from_mjd(mjd, hour as u8, minute as u8, lto));
                }
            }
            10 if !version_b => {
                // Programme Type Name: 2 segments of 4 characters, with an
                // A/B flag in block B bit 4 that clears the old name.
                let ab = low & 0x10 != 0;
                if ab != self.ptyn_ab {
                    self.ptyn = [0; 8];
                    self.ptyn_seen = 0;
                    self.ptyn_ab = ab;
                }
                let segment = usize::from(low & 0x01);
                let chars = [
                    (group.block_c >> 8) as u8,
                    (group.block_c & 0xFF) as u8,
                    (group.block_d >> 8) as u8,
                    (group.block_d & 0xFF) as u8,
                ];
                let base = segment * 4;
                if base + 4 <= self.ptyn.len() {
                    self.ptyn[base..base + 4].copy_from_slice(&chars);
                    self.ptyn_seen |= 1 << segment;
                }
            }
            15 if version_b => {
                // Fast basic tuning/switching information: block B repeats
                // the group-0 TA/MS/DI flags and segment address.
                let segment = usize::from(low & 0x03);
                self.ta = low & 0x10 != 0;
                self.ms = low & 0x08 != 0;
                if low & 0x04 != 0 {
                    self.di |= 1 << segment;
                } else {
                    self.di &= !(1 << segment);
                }
            }
            15 if !version_b && self.oda_app_for_group[15usize << 1] == 0 => {
                // RDS2 Long PS: 8 segments of 4 UTF-8 bytes in blocks C/D,
                // addressed by block B bits 2..0.
                let segment = usize::from(group.payload_bits() & 0x07);
                let chars = [
                    (group.block_c >> 8) as u8,
                    (group.block_c & 0xFF) as u8,
                    (group.block_d >> 8) as u8,
                    (group.block_d & 0xFF) as u8,
                ];
                let base = segment * 4;
                if base + 4 <= self.long_ps.len() {
                    self.long_ps[base..base + 4].copy_from_slice(&chars);
                }
            }
            14 => self.handle_eon(group, version_b),
            4 => {}
            _ => {}
        }
        let group_code = (usize::from(group_type) << 1) | usize::from(version_b);
        if group_type != 3 {
            match self.oda_app_for_group.get(group_code).copied() {
                Some(0x4BD7) => self.parse_rt_plus(group),
                Some(0x4BD8) => self.parse_ert_plus(group),
                Some(0x6552) => self.parse_enhanced_rt(group),
                _ => {}
            }
        }
    }

    /// Enhanced RadioText (RDS2, ODA 0x6552): up to 128 bytes in 4-byte
    /// segments addressed by block B bits 4..0, using UTF-8 or UCS-2.
    fn parse_enhanced_rt(&mut self, group: RdsGroup) {
        let position = usize::from(group.payload_bits()) * 4;
        let bytes = [
            (group.block_c >> 8) as u8,
            (group.block_c & 0xFF) as u8,
            (group.block_d >> 8) as u8,
            (group.block_d & 0xFF) as u8,
        ];
        if position + 4 <= self.ert.len() {
            self.ert[position..position + 4].copy_from_slice(&bytes);
        }
    }

    /// Enhanced Other Networks (group 14A/14B): block D is the other
    /// network's PI, block B bit 4 is its TP flag and variants 0-3, 4 and 13
    /// carry its PS name, AF list, and PTY/TA.
    fn handle_eon(&mut self, group: RdsGroup, version_b: bool) {
        let on_pi = group.block_d;
        if on_pi == 0 {
            return;
        }
        let tp_on = group.block_b & 0x10 != 0;
        let entry = self.eon.entry(on_pi).or_default();
        entry.tp = tp_on;
        if version_b {
            entry.ta = group.block_b & 0x08 != 0;
            return;
        }
        match group.payload_bits() & 0x0F {
            0..=3 => {
                let segment = usize::from(group.payload_bits() & 0x03);
                let chars = [(group.block_c >> 8) as u8, (group.block_c & 0xFF) as u8];
                let base = segment * 2;
                if base + 2 <= entry.ps.len() {
                    entry.ps[base..base + 2].copy_from_slice(&chars);
                    entry.ps_seen |= 1 << segment;
                }
            }
            4 => feed_af_pair(
                &mut entry.af_list,
                &mut entry.af,
                &mut entry.af_regional,
                group.block_c,
            ),
            5..=9 => {
                // Mapped AF for the other network: low byte is an FM AF code.
                let code = (group.block_c & 0xFF) as u8;
                if (1..=204).contains(&code) {
                    let tenths = 875 + u16::from(code);
                    if !entry.af.contains(&tenths) {
                        entry.af.push(tenths);
                    }
                }
            }
            12 => {
                let has_linkage = group.block_c & 0x8000 != 0;
                let lsn = group.block_c & 0x0FFF;
                entry.linkage = (has_linkage && lsn != 0).then_some(lsn);
            }
            13 => {
                entry.pty = Some(((group.block_c >> 11) & 0x1F) as u8);
                entry.ta = group.block_c & 0x01 != 0;
            }
            14 => {
                entry.pin = (group.block_c != 0 && pin_parts(group.block_c).is_some())
                    .then_some(group.block_c);
            }
            15 => entry.broadcaster_data = Some(group.block_c),
            _ => {}
        }
    }

    /// RadioText+ group (normally group 11A once announced by 3A with ODA
    /// application id 0x4BD7).  Block B carries item toggle/running flags and
    /// the top 3 bits of tag 1's content type; the remaining tag bitfields
    /// are packed across blocks B/C/D.
    fn parse_rt_plus(&mut self, group: RdsGroup) {
        let toggle = group.block_b & 0x10 != 0;
        let running = group.block_b & 0x08 != 0;
        if let Some(previous) = self.rt_plus_toggle
            && (previous != toggle || self.rt_plus_running != running)
        {
            // A new item is being announced; its RadioText is rebuilt from
            // fresh type 2 groups.
            self.rt = [0; 64];
            self.rt_seen = 0;
            self.rt_plus_tags.clear();
        }
        // The first RT+ group adopts the current flags without discarding
        // RadioText that may already have been assembled.
        self.rt_plus_toggle = Some(toggle);
        self.rt_plus_running = running;
        let ct0 = (((group.block_b & 0x07) << 3) | ((group.block_c >> 13) & 0x07)) as u8;
        let start0 = ((group.block_c >> 7) & 0x3F) as u8;
        let len0 = ((group.block_c >> 1) & 0x3F) as u8 + 1;
        let ct1 = (((group.block_c & 0x01) << 5) | ((group.block_d >> 11) & 0x1F)) as u8;
        let start1 = ((group.block_d >> 5) & 0x3F) as u8;
        let len1 = ((group.block_d & 0x1F) as u8) + 1;
        self.rt_plus_tags.clear();
        for (content_type, start, length) in [(ct0, start0, len0), (ct1, start1, len1)] {
            if content_type == 0 {
                continue;
            }
            let text = self.rt_text_range(start, length);
            if !text.is_empty() {
                self.rt_plus_tags.push(RdsRtPlusTag {
                    content_type,
                    start,
                    length,
                    text,
                });
            }
        }
    }

    /// RadioText+ for Enhanced RadioText (ODA 0x4BD8): same tag bit layout
    /// as RT+, but offsets index the decoded eRT string.  Item toggle/running
    /// changes announce a new item and clear the previous eRT text/tags.
    fn parse_ert_plus(&mut self, group: RdsGroup) {
        let toggle = group.block_b & 0x10 != 0;
        let running = group.block_b & 0x08 != 0;
        if let Some(previous) = self.ert_plus_toggle
            && (previous != toggle || self.ert_plus_running != running)
        {
            self.ert = [0; 128];
            self.ert_plus_tags.clear();
        }
        self.ert_plus_toggle = Some(toggle);
        self.ert_plus_running = running;
        let ct0 = (((group.block_b & 0x07) << 3) | ((group.block_c >> 13) & 0x07)) as u8;
        let start0 = ((group.block_c >> 7) & 0x3F) as u8;
        let len0 = ((group.block_c >> 1) & 0x3F) as u8 + 1;
        let ct1 = (((group.block_c & 0x01) << 5) | ((group.block_d >> 11) & 0x1F)) as u8;
        let start1 = ((group.block_d >> 5) & 0x3F) as u8;
        let len1 = ((group.block_d & 0x1F) as u8) + 1;
        let full = decode_ert(&self.ert, self.ert_utf8);
        let mut tags = Vec::new();
        for (content_type, start, length) in [(ct0, start0, len0), (ct1, start1, len1)] {
            if content_type == 0 {
                continue;
            }
            let text: String = full
                .chars()
                .skip(usize::from(start))
                .take(usize::from(length))
                .collect::<String>()
                .trim_end()
                .to_owned();
            if !text.is_empty() {
                tags.push(RdsRtPlusTag {
                    content_type,
                    start,
                    length,
                    text,
                });
            }
        }
        self.ert_plus_tags = tags;
    }

    /// Decode `length` characters of the current RadioText starting at
    /// character offset `start`, using the EBU character set.
    fn rt_text_range(&self, start: u8, length: u8) -> String {
        let start = usize::from(start).min(self.rt.len());
        let end = (start + usize::from(length)).min(self.rt.len());
        decode_rds_text(&self.rt[start..end], true)
    }

    fn add_af_pair(&mut self, block_c: u16) {
        feed_af_pair(
            &mut self.af_list,
            &mut self.af,
            &mut self.af_regional,
            block_c,
        );
    }

    /// Record that the last accepted group needed a single-bit correction.
    pub fn note_corrected_group(&mut self) {
        self.corrected_groups += 1;
    }

    pub fn snapshot(&self) -> RdsData {
        let mut ps = String::new();
        for &byte in &self.ps {
            if byte != 0 {
                ps.push_str(rds_char(byte));
            }
        }
        let ps = ps.trim_end().to_owned();
        let rt = decode_rds_text(&self.rt, true);
        let ert = decode_ert(&self.ert, self.ert_utf8);
        let long_ps_end = self
            .long_ps
            .iter()
            .position(|&b| b == 0 || b == b'\r')
            .unwrap_or(self.long_ps.len());
        let long_ps = String::from_utf8_lossy(&self.long_ps[..long_ps_end])
            .trim_end()
            .to_owned();
        let mut ptyn = String::new();
        for &byte in &self.ptyn {
            if byte != 0 {
                ptyn.push_str(rds_char(byte));
            }
        }
        let ptyn = ptyn.trim_end().to_owned();
        RdsData {
            pi: self.pi,
            pty: self.pty,
            groups: self.groups,
            corrected_groups: self.corrected_groups,
            tp: self.tp,
            ta: self.ta,
            ms: self.ms,
            ps,
            di: self.di,
            ecc: self.ecc,
            language: self.language,
            pin: self.pin,
            tmc_id: self.tmc_id,
            slc_broadcaster_bits: self.slc_broadcaster_bits,
            ews: self.ews,
            ptyn,
            rt,
            ert,
            long_ps,
            af: self.af.clone(),
            af_regional: self.af_regional.clone(),
            clock: self.clock,
            rt_plus: self.rt_plus_tags.clone(),
            ert_plus: self.ert_plus_tags.clone(),
            oda_apps: self.oda_apps.clone(),
            other_networks: self
                .eon
                .iter()
                .map(|(&pi, net)| {
                    let mut ps = String::new();
                    for &byte in &net.ps {
                        if byte != 0 {
                            ps.push_str(rds_char(byte));
                        }
                    }
                    RdsOtherNetwork {
                        pi,
                        tp: net.tp,
                        ta: net.ta,
                        pty: net.pty,
                        ps: ps.trim_end().to_owned(),
                        af: net.af.clone(),
                        af_regional: net.af_regional.clone(),
                        linkage: net.linkage,
                        pin: net.pin,
                        broadcaster_data: net.broadcaster_data,
                    }
                })
                .collect(),
        }
    }
}

/// Human-readable RDS programme type (PTY) name.
pub fn pty_name(pty: u8) -> &'static str {
    const NAMES: [&str; 32] = [
        "None",
        "News",
        "Current affairs",
        "Information",
        "Sport",
        "Education",
        "Drama",
        "Culture",
        "Science",
        "Varied",
        "Pop music",
        "Rock music",
        "Easy listening",
        "Light classical",
        "Serious classical",
        "Other music",
        "Weather",
        "Finance",
        "Children's programmes",
        "Social affairs",
        "Religion",
        "Phone-in",
        "Travel",
        "Leisure",
        "Jazz music",
        "Country music",
        "National music",
        "Oldies music",
        "Folk music",
        "Documentary",
        "Alarm test",
        "Alarm",
    ];
    NAMES.get(pty as usize).copied().unwrap_or("Unknown")
}

/// Decode RDS groups from a composite FM broadcast MPX stream.
///
/// The 19 kHz pilot phase is tracked and tripled to regenerate the coherent
/// 57 kHz subcarrier, the subcarrier is mixed to baseband and filtered to the
/// RDS bandwidth, then a timing-phase search recovers the 1187.5 bit/s
/// biphase stream and differential decoding.  Several timing phases and
/// differential conventions are tried because the group check words provide
/// an unambiguous lock test; only phases that produce valid blocks survive.
pub fn decode_rds_mpx(mpx: &[f32], sample_rate: f64) -> Vec<RdsGroup> {
    decode_rds_mpx_tagged(mpx, sample_rate)
        .into_iter()
        .map(|(group, _)| group)
        .collect()
}

/// Decode groups with a per-group flag indicating a single-bit correction was
/// needed (used for RDS reception quality statistics).
pub(crate) fn decode_rds_mpx_tagged(mpx: &[f32], sample_rate: f64) -> Vec<(RdsGroup, bool)> {
    if mpx.is_empty() || sample_rate < 80_000.0 {
        return Vec::new();
    }
    // Pass 1: lock to the 19 kHz pilot and down-convert the 57 kHz RDS
    // subcarrier to baseband.
    let mut pilot_i = [
        Biquad::lowpass(sample_rate, 300.0, std::f64::consts::FRAC_1_SQRT_2),
        Biquad::lowpass(sample_rate, 300.0, std::f64::consts::FRAC_1_SQRT_2),
    ];
    let mut pilot_q = [
        Biquad::lowpass(sample_rate, 300.0, std::f64::consts::FRAC_1_SQRT_2),
        Biquad::lowpass(sample_rate, 300.0, std::f64::consts::FRAC_1_SQRT_2),
    ];
    let mut rds_i = [
        Biquad::lowpass(sample_rate, 2_400.0, std::f64::consts::FRAC_1_SQRT_2),
        Biquad::lowpass(sample_rate, 2_400.0, std::f64::consts::FRAC_1_SQRT_2),
    ];
    let mut rds_q = [
        Biquad::lowpass(sample_rate, 2_400.0, std::f64::consts::FRAC_1_SQRT_2),
        Biquad::lowpass(sample_rate, 2_400.0, std::f64::consts::FRAC_1_SQRT_2),
    ];
    let w_pilot = 2.0 * std::f64::consts::PI * 19_000.0 / sample_rate;
    let mut mix_re = 1.0f32;
    let mut mix_im = 0.0f32;
    let mix_step_re = w_pilot.cos() as f32;
    let mix_step_im = -w_pilot.sin() as f32;
    let w_sub = 2.0 * std::f64::consts::PI * 57_000.0 / sample_rate;
    let mut sub_re = 1.0f32;
    let mut sub_im = 0.0f32;
    let sub_step_re = w_sub.cos() as f32;
    let sub_step_im = w_sub.sin() as f32;
    let mut base_i = Vec::with_capacity(mpx.len());
    let mut base_q = Vec::with_capacity(mpx.len());
    for &x in mpx {
        let pi = x * mix_re;
        let pq = x * mix_im;
        let (nr, ni) = (
            mix_re * mix_step_re - mix_im * mix_step_im,
            mix_re * mix_step_im + mix_im * mix_step_re,
        );
        mix_re = nr;
        mix_im = ni;
        let pi = pilot_i[0].process(pi);
        let zi = pilot_i[1].process(pi);
        let pq = pilot_q[0].process(pq);
        let zq = pilot_q[1].process(pq);
        let mag2 = zi * zi + zq * zq;
        let (ref_re, ref_im) = if mag2 > 1.0e-6 {
            let inv = 1.0 / mag2.sqrt();
            let c = zi * inv;
            let s = zq * inv;
            // Cube the unit pilot phasor to get e^{j 3 phi}, then rotate it
            // by the nominal 57 kHz oscillator.
            let c3 = c * c * c - 3.0 * c * s * s;
            let s3 = 3.0 * c * c * s - s * s * s;
            (sub_re * c3 - sub_im * s3, sub_re * s3 + sub_im * c3)
        } else {
            (0.0, 0.0)
        };
        let (sr, si) = (
            sub_re * sub_step_re - sub_im * sub_step_im,
            sub_re * sub_step_im + sub_im * sub_step_re,
        );
        sub_re = sr;
        sub_im = si;
        // Complex down-conversion: the RDS subcarrier may sit at any fixed
        // phase relative to the pilot's third harmonic.  Keep I/Q and recover
        // the signal axis below instead of assuming zero phase.
        let mixed_i = x * ref_re;
        let mixed_q = -x * ref_im;
        let mixed_i = rds_i[0].process(mixed_i);
        let mixed_q = rds_q[0].process(mixed_q);
        base_i.push(rds_i[1].process(mixed_i));
        base_q.push(rds_q[1].process(mixed_q));
    }
    // BPSK/biphase energy lies on one axis in the I/Q plane.  Find the
    // principal axis of the baseband covariance and rotate onto it.
    let skip = ((sample_rate * 0.02) as usize).min(base_i.len() / 4);
    let (mut sii, mut sqq, mut siq) = (0.0f64, 0.0f64, 0.0f64);
    for i in skip..base_i.len() {
        let (r, q) = (base_i[i] as f64, base_q[i] as f64);
        sii += r * r;
        sqq += q * q;
        siq += r * q;
    }
    let theta = 0.5 * (2.0 * siq).atan2(sii - sqq);
    let (sin_t, cos_t) = theta.sin_cos();
    let baseband: Vec<f32> = (0..base_i.len())
        .map(|i| (base_i[i] as f64 * cos_t + base_q[i] as f64 * sin_t) as f32)
        .collect();

    // Pass 2: try timing phases across one bit period and both differential
    // decoding conventions.  The CRC/offset check makes false locks negligible.
    let bit_samples = sample_rate / 1_187.5;
    let chip_samples = bit_samples / 2.0;
    let mut out: Vec<(RdsGroup, bool)> = Vec::new();
    let phases = 32usize;
    // Reuse the per-phase scratch buffers instead of allocating four decoded
    // bit vectors for each of the 32 timing phases on every window.
    let mut raw: Vec<u8> = Vec::new();
    let mut xor_bits: Vec<u8> = Vec::new();
    let mut pair_bits: Vec<u8> = Vec::new();
    let mut decoded: Vec<u8> = Vec::new();
    for phase in 0..phases {
        let offset = phase as f64 / phases as f64 * bit_samples;
        let chips = (((baseband.len() as f64 - offset).max(0.0)) / chip_samples) as usize;
        if chips < 220 {
            continue;
        }
        raw.clear();
        raw.reserve(chips / 2);
        let mut n = 0usize;
        while 2 * n + 1 < chips {
            let idx = (offset + (2 * n) as f64 * chip_samples + chip_samples * 0.5) as usize;
            if idx >= baseband.len() {
                break;
            }
            raw.push(u8::from(baseband[idx] >= 0.0));
            n += 1;
        }
        if raw.len() < 104 {
            continue;
        }
        // Variant 1/2: inverse of accumulator differential encoding, with
        // either polarity; variant 3/4: inverse of pair-XOR encoding.
        xor_bits.clear();
        pair_bits.clear();
        xor_bits.reserve(raw.len());
        pair_bits.reserve(raw.len());
        let mut acc = 0u8;
        for (i, &bit) in raw.iter().enumerate() {
            let prev = if i == 0 { 0 } else { raw[i - 1] };
            xor_bits.push(bit ^ prev);
            acc ^= bit;
            pair_bits.push(acc);
        }
        for variant in 0..4usize {
            let (src, flip) = match variant {
                0 => (&xor_bits, 0u8),
                1 => (&xor_bits, 1u8),
                2 => (&pair_bits, 0u8),
                _ => (&pair_bits, 1u8),
            };
            decoded.clear();
            decoded.extend(src.iter().map(|&b| b ^ flip));
            let mut stream = RdsBitStream::default();
            for (group, corrected) in stream.push_bits_tagged(&decoded) {
                if let Some(existing) = out.iter_mut().find(|(old, _)| *old == group) {
                    existing.1 |= corrected;
                } else {
                    out.push((group, corrected));
                }
            }
        }
    }
    out
}

/// Sliding-window streaming RDS decoder for live composite MPX.
///
/// `decode_rds_mpx` needs a bounded block for its timing-phase search; this
/// wrapper keeps overlapping windows so groups crossing a block boundary are
/// still found, and accumulates the validated groups into an `RdsData`
/// snapshot.  Feed it composite MPX at `sample_rate` (at least 80 kHz).
pub struct RdsStreamDecoder {
    sample_rate: f64,
    window_samples: usize,
    hop_samples: usize,
    buf: Vec<f32>,
    decoder: RdsDecoder,
    pending: Option<RdsData>,
    window_index: u64,
    recent_groups: VecDeque<(u64, RdsGroup)>,
}

impl RdsStreamDecoder {
    pub fn new(sample_rate: f64) -> Self {
        let window_samples = (sample_rate * 0.25).max(8_000.0) as usize;
        Self {
            sample_rate,
            window_samples,
            hop_samples: (window_samples / 2).max(1),
            buf: Vec::with_capacity(window_samples * 2),
            decoder: RdsDecoder::new(),
            pending: None,
            window_index: 0,
            recent_groups: VecDeque::new(),
        }
    }

    /// Feed composite MPX samples; returns newly validated groups (if any).
    pub fn push(&mut self, mpx: &[f32]) -> Vec<RdsGroup> {
        self.buf.extend_from_slice(mpx);
        let mut out = Vec::new();
        while self.buf.len() >= self.window_samples {
            self.consume_window(self.window_samples, &mut out);
            let hop = self.hop_samples.min(self.buf.len());
            self.buf.drain(..hop);
        }
        out
    }

    /// Decode the remaining partial window at end of stream (e.g. when an IQ
    /// playback reaches EOF).  Returns any newly validated groups.
    pub fn flush(&mut self) -> Vec<RdsGroup> {
        let mut out = Vec::new();
        if !self.buf.is_empty() {
            let len = self.buf.len();
            self.consume_window(len, &mut out);
            self.buf.clear();
        }
        out
    }

    fn consume_window(&mut self, len: usize, out: &mut Vec<RdsGroup>) {
        let window = self.window_index;
        self.window_index += 1;
        let groups = decode_rds_mpx_tagged(&self.buf[..len], self.sample_rate);
        let mut changed = false;
        for &(group, corrected) in &groups {
            let duplicate = self
                .recent_groups
                .iter()
                .any(|(seen, old)| *old == group && window.saturating_sub(*seen) <= 1);
            self.decoder.push_group(group);
            if !duplicate {
                if corrected {
                    self.decoder.note_corrected_group();
                }
                self.recent_groups.push_back((window, group));
                while self.recent_groups.len() > 64 {
                    self.recent_groups.pop_front();
                }
                if !out.contains(&group) {
                    out.push(group);
                }
                changed = true;
            }
        }
        if changed {
            self.pending = Some(self.decoder.snapshot());
        }
    }

    /// Take the latest metadata update, if a window produced new groups.
    pub fn take_update(&mut self) -> Option<RdsData> {
        self.pending.take()
    }

    /// Drop all accumulated metadata and buffered audio (e.g. after a signal
    /// loss timeout or station change on the same frequency).
    pub fn reset(&mut self) {
        self.buf.clear();
        self.decoder = RdsDecoder::new();
        self.pending = None;
        self.window_index = 0;
        self.recent_groups.clear();
    }

    pub fn data(&self) -> RdsData {
        self.decoder.snapshot()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn group_bits(group: RdsGroup) -> Vec<u8> {
        let version_b = group.version_b();
        let blocks = [
            encode_block(group.pi, OFFSET_A),
            encode_block(group.block_b, OFFSET_B),
            encode_block(group.block_c, if version_b { OFFSET_CP } else { OFFSET_C }),
            encode_block(group.block_d, OFFSET_D),
        ];
        let mut bits = Vec::with_capacity(104);
        for word in blocks {
            for bit in (0..26).rev() {
                bits.push(((word >> bit) & 1) as u8);
            }
        }
        bits
    }

    #[test]
    fn block_coding_and_offset_roundtrip() {
        let data = 0xA1B2u16;
        let word = encode_block(data, OFFSET_B);
        assert_eq!(block_syndrome(word), OFFSET_B);
        assert_eq!(correct_block(word, OFFSET_B), Some(word));
        assert_eq!(correct_block(word, OFFSET_A), None);
        for offset in [OFFSET_A, OFFSET_C, OFFSET_CP, OFFSET_D] {
            let word = encode_block(0x1234, offset);
            assert_eq!(block_syndrome(word), offset);
        }
        // A single bit error is corrected back to the original codeword, and
        // every bit position has a distinct syndrome.
        let broken = word ^ (1 << 17);
        assert_eq!(correct_block(broken, OFFSET_B), Some(word));
        let mut seen = std::collections::HashSet::new();
        for p in 0..26 {
            let broken = word ^ (1 << p);
            let fixed = correct_block(broken, OFFSET_B).expect("single-bit correction");
            assert_eq!(fixed, word, "bit {p}");
            seen.insert(block_syndrome(broken) ^ OFFSET_B);
        }
        assert_eq!(seen.len(), 26);
    }

    #[test]
    fn single_bit_error_in_one_block_is_corrected_but_two_are_rejected() {
        let group = RdsGroup {
            pi: 0xC586,
            block_b: (2 << 12) | (10 << 5) | 1,
            block_c: (u16::from(b'H') << 8) | u16::from(b'i'),
            block_d: (u16::from(b'!') << 8) | u16::from(b' '),
        };
        let bits = group_bits(group);
        for block in 0..4usize {
            let mut corrupted = bits.clone();
            let index = block * 26 + 7;
            corrupted[index] ^= 1;
            assert_eq!(
                decode_groups(&corrupted),
                vec![group],
                "corrupted block {block}"
            );
            let mut stream = RdsBitStream::default();
            assert_eq!(
                stream.push_bits_tagged(&corrupted),
                vec![(group, true)],
                "corrected flag for block {block}"
            );
        }
        let mut clean = RdsBitStream::default();
        assert_eq!(clean.push_bits_tagged(&bits), vec![(group, false)]);
        let mut two_blocks = bits.clone();
        two_blocks[3] ^= 1;
        two_blocks[26 + 9] ^= 1;
        assert!(decode_groups(&two_blocks).is_empty());
    }

    #[test]
    fn bit_stream_finds_groups_after_leading_junk() {
        let group = RdsGroup {
            pi: 0x1234,
            block_b: (0 << 12) | (0 << 11) | (1 << 10) | (5 << 5) | 0x04,
            block_c: 0xE0,
            block_d: 0x4142,
        };
        let mut bits = vec![1, 0, 1, 1, 0, 0, 1, 0, 1];
        bits.extend(group_bits(group));
        let groups = decode_groups(&bits);
        assert_eq!(groups, vec![group]);
        assert_eq!(groups[0].tp(), true);
        assert_eq!(groups[0].pty(), 5);
    }

    #[test]
    fn assembles_ps_rt_and_af() {
        let mut decoder = RdsDecoder::new();
        let pi = 0x2F31;
        // PS: "TEST FM " in four type 0A segments.
        let text = b"TEST FM ";
        for segment in 0..4usize {
            let block_d = (u16::from(text[segment * 2]) << 8) | u16::from(text[segment * 2 + 1]);
            let block_b = (0 << 12) | (1 << 10) | (10 << 5) | 0x10 | segment as u16;
            if segment == 3 {
                // AF pair: 100 = 97.5 MHz, 101 = 97.6 MHz.
                decoder.push_group(RdsGroup {
                    pi,
                    block_b,
                    block_c: (100 << 8) | 101,
                    block_d,
                });
            } else {
                decoder.push_group(RdsGroup {
                    pi,
                    block_b,
                    block_c: 0,
                    block_d,
                });
            }
        }
        // RT: "Hello RDS!" in four type 2A segments (4 chars each).
        let mut rt = [0u8; 16];
        rt[..10].copy_from_slice(b"Hello RDS!");
        for segment in 0..4usize {
            let block_c = (u16::from(rt[segment * 4]) << 8) | u16::from(rt[segment * 4 + 1]);
            let block_d = (u16::from(rt[segment * 4 + 2]) << 8) | u16::from(rt[segment * 4 + 3]);
            decoder.push_group(RdsGroup {
                pi,
                block_b: (2 << 12) | (10 << 5) | segment as u16,
                block_c,
                block_d,
            });
        }
        let data = decoder.snapshot();
        assert_eq!(data.pi, Some(pi));
        assert_eq!(data.pty, Some(10));
        assert_eq!(data.ps, "TEST FM");
        assert_eq!(data.rt, "Hello RDS!");
        assert!(data.ta);
        assert_eq!(data.af, vec![975, 976]);
    }

    #[test]
    fn snapshot_counts_validated_groups_and_resets_on_pi_change() {
        let mut decoder = RdsDecoder::new();
        let group = RdsGroup {
            pi: 0x1234,
            block_b: (0 << 12) | (10 << 5) | 0x04,
            block_c: 0xE201,
            block_d: u16::from_be_bytes(*b"AB"),
        };
        decoder.push_group(group);
        decoder.push_group(group);
        decoder.note_corrected_group();
        let data = decoder.snapshot();
        assert_eq!(data.groups, 2);
        assert_eq!(data.corrected_groups, 1);
        assert_eq!(data.to_json()["groups"], 2);
        assert_eq!(data.to_json()["corrected_groups"], 1);
        assert_eq!(data.ps, "AB");
        // A PI change starts a fresh station snapshot and group count.
        decoder.push_group(RdsGroup {
            pi: 0x5678,
            ..group
        });
        let data = decoder.snapshot();
        assert_eq!(data.pi, Some(0x5678));
        assert_eq!(data.groups, 1);
        assert_eq!(data.corrected_groups, 0);
    }

    #[test]
    fn clock_time_group_decodes_utc_and_date() {
        // 2000-01-01 12:34 UTC, LTO +1 hour (+2 half-hours).
        let mjd = 51_544u32;
        let hour = 12u16;
        let minute = 34u16;
        let lto = 2u16;
        let block_b = (4 << 12) | (10 << 5) | ((mjd >> 15) & 0x3) as u16;
        let block_c = ((mjd & 0x7FFF) << 1) as u16 | ((hour >> 4) & 1);
        let block_d = ((hour & 0xF) << 12) | (minute << 6) | lto;
        let mut decoder = RdsDecoder::new();
        decoder.push_group(RdsGroup {
            pi: 0xC586,
            block_b,
            block_c,
            block_d,
        });
        let clock = decoder.snapshot().clock.expect("clock time");
        assert_eq!(clock.mjd, mjd);
        assert_eq!((clock.year, clock.month, clock.day), (2000, 1, 1));
        assert_eq!((clock.hour, clock.minute), (12, 34));
        assert_eq!(clock.lto_half_hours, 2);
        assert_eq!(clock.local_date_time(), Some((2000, 1, 1, 13, 34)));

        // Local offset can roll into the next calendar day.
        let rollover = RdsClock::from_mjd(51_544, 23, 30, 2);
        assert_eq!(rollover.local_date_time(), Some((2000, 1, 2, 0, 30)));

        // Negative offsets are stored as a signed half-hour count.
        let block_d = ((hour & 0xF) << 12) | (minute << 6) | 0x1E; // -2
        decoder.push_group(RdsGroup {
            pi: 0xC586,
            block_b,
            block_c,
            block_d,
        });
        assert_eq!(decoder.snapshot().clock.expect("clock").lto_half_hours, -2);
    }

    #[test]
    fn radiotext_ab_toggle_overwrites_received_characters_in_place() {
        let mut decoder = RdsDecoder::new();
        let pi = 0x2F31;
        let push_rt = |decoder: &mut RdsDecoder, ab: bool, seg: u16, chars: [u8; 4]| {
            decoder.push_group(RdsGroup {
                pi,
                block_b: (2 << 12) | (10 << 5) | (u16::from(ab) << 4) | seg,
                block_c: (u16::from(chars[0]) << 8) | u16::from(chars[1]),
                block_d: (u16::from(chars[2]) << 8) | u16::from(chars[3]),
            });
        };
        let mut first = [0u8; 64];
        first[..10].copy_from_slice(b"Hello RDS!");
        for seg in 0..16u16 {
            let b = seg as usize * 4;
            push_rt(&mut decoder, false, seg, first[b..b + 4].try_into().unwrap());
        }
        assert_eq!(decoder.snapshot().rt, "Hello RDS!");

        // A scrolling/updating station flips the A/B flag and starts sending
        // the next string.  The old text stays visible; only received
        // characters are overwritten.
        push_rt(&mut decoder, true, 0, *b"ABCD");
        assert_eq!(decoder.snapshot().rt, "ABCDo RDS!");
        push_rt(&mut decoder, true, 1, *b"EFGH");
        assert_eq!(decoder.snapshot().rt, "ABCDEFGHS!");

        // A CR terminator in the new text trims the remaining old tail.
        push_rt(&mut decoder, false, 0, *b"Hi!\r");
        assert_eq!(decoder.snapshot().rt, "Hi!");
    }

    #[test]
    fn version_b_group_uses_pi_in_block_c_and_two_chars() {
        // Type 2B: text flag + segment 0, two chars in block D, PI repeat in C.
        let group = RdsGroup {
            pi: 0x4321,
            block_b: (2 << 12) | (1 << 11) | (4 << 5),
            block_c: 0x4321,
            block_d: (u16::from(b'H') << 8) | u16::from(b'i'),
        };
        let bits = group_bits(group);
        let groups = decode_groups(&bits);
        assert_eq!(groups, vec![group]);
        let mut decoder = RdsDecoder::new();
        decoder.push_group(groups[0]);
        let data = decoder.snapshot();
        assert_eq!(data.pi, Some(0x4321));
        assert_eq!(data.rt, "Hi");
    }

    #[test]
    fn mpx_subcarrier_demod_recovers_groups() {
        const RATE: f64 = 192_000.0;
        let pilot_phase = 0.35f64;
        let groups = [
            RdsGroup {
                pi: 0xC586,
                block_b: (0 << 12) | (1 << 10) | (10 << 5) | 0x10,
                block_c: (100 << 8) | 101,
                block_d: (u16::from(b'T') << 8) | u16::from(b'E'),
            },
            RdsGroup {
                pi: 0xC586,
                block_b: (2 << 12) | (8 << 5) | 0,
                block_c: (u16::from(b'H') << 8) | u16::from(b'e'),
                block_d: (u16::from(b'l') << 8) | u16::from(b'l'),
            },
        ];
        let mut data_bits = vec![1, 0, 1, 1, 0, 1, 0, 0, 1, 0, 1, 1, 0, 0, 1, 0];
        for group in groups {
            data_bits.extend(group_bits(group));
        }
        // Accumulator differential encoding, then biphase chips.
        let mut encoded_prev = 0u8;
        let mut chips = Vec::new();
        for bit in data_bits {
            encoded_prev ^= bit;
            if encoded_prev == 1 {
                chips.extend_from_slice(&[1.0f32, -1.0]);
            } else {
                chips.extend_from_slice(&[-1.0f32, 1.0]);
            }
        }
        let duration_s = 0.30;
        let n = (RATE * duration_s) as usize;
        let mut mpx = Vec::with_capacity(n);
        for i in 0..n {
            let t = i as f64 / RATE;
            let chip = ((t * 2_375.0) as usize)
                .checked_sub(8)
                .and_then(|idx| chips.get(idx).copied())
                .unwrap_or(0.0);
            let pilot = 0.10 * (2.0 * std::f64::consts::PI * 19_000.0 * t + pilot_phase).cos();
            let sub = 0.12
                * chip as f64
                * (std::f64::consts::TAU * 57_000.0 * t
                    + 3.0 * pilot_phase
                    + std::f64::consts::FRAC_PI_2)
                    .cos();
            // A mono/stereo audio tone represents the rest of the MPX.
            let audio = 0.15 * (2.0 * std::f64::consts::PI * 700.0 * t).sin();
            mpx.push((pilot + sub + audio) as f32);
        }
        let decoded = decode_rds_mpx(&mpx, RATE);
        for group in groups {
            assert!(
                decoded.contains(&group),
                "missing group {group:?}; decoded {decoded:?}"
            );
        }
    }

    #[test]
    fn streaming_mpx_decoder_accumulates_metadata() {
        const RATE: f64 = 192_000.0;
        let pilot_phase = 0.1f64;
        let groups = [
            RdsGroup {
                pi: 0x1234,
                block_b: (0 << 12) | (1 << 10) | (10 << 5) | 0x10,
                block_c: (100 << 8) | 101,
                block_d: (u16::from(b'T') << 8) | u16::from(b'E'),
            },
            RdsGroup {
                pi: 0x1234,
                block_b: (2 << 12) | (10 << 5),
                block_c: (u16::from(b'H') << 8) | u16::from(b'i'),
                block_d: (u16::from(b'!') << 8) | u16::from(b' '),
            },
        ];
        let mut bits = vec![1, 0, 1, 1, 0, 1, 0, 0, 1, 0, 1, 1, 0, 0, 1, 0];
        for group in groups {
            bits.extend(group_bits(group));
        }
        let mut prev = 0u8;
        let mut chips = Vec::new();
        for bit in bits {
            prev ^= bit;
            if prev == 1 {
                chips.extend_from_slice(&[1.0f32, -1.0]);
            } else {
                chips.extend_from_slice(&[-1.0f32, 1.0]);
            }
        }
        let n = (RATE * 0.30) as usize;
        let mut mpx = Vec::with_capacity(n);
        for i in 0..n {
            let t = i as f64 / RATE;
            let chip = ((t * 2_375.0) as usize)
                .checked_sub(8)
                .and_then(|idx| chips.get(idx).copied())
                .unwrap_or(0.0);
            let pilot = 0.10 * (2.0 * std::f64::consts::PI * 19_000.0 * t + pilot_phase).cos();
            let sub = 0.12
                * chip as f64
                * (2.0 * std::f64::consts::PI * 57_000.0 * t + 3.0 * pilot_phase).cos();
            mpx.push((pilot + sub) as f32);
        }
        let mut stream = RdsStreamDecoder::new(RATE);
        let mut groups_out = Vec::new();
        for chunk in mpx.chunks(2_400) {
            groups_out.extend(stream.push(chunk));
            let _ = stream.take_update();
        }
        assert!(groups_out.contains(&groups[0]), "groups {groups_out:?}");
        assert_eq!(
            groups_out.iter().filter(|g| **g == groups[0]).count(),
            1,
            "overlapping windows repeated a group: {groups_out:?}"
        );
        let data = stream.data();
        assert_eq!(data.pi, Some(0x1234));
        assert_eq!(data.pty, Some(10));
        assert_eq!(data.ps, "TE");
        assert_eq!(data.rt, "Hi!");
        stream.reset();
        assert_eq!(stream.data().pi, None);
        assert!(stream.data().ps.is_empty());
    }

    #[test]
    fn ebu_charset_decodes_ps_and_rt() {
        // Non-ASCII bytes that would be mojibake under UTF-8 or Latin-1:
        // 0x82 = é, 0xA9 = €, 0x80 = á, 0xD7 = Ö, 0x5E = ―, 0x24 = ¤, 0xC2 = É.
        assert_eq!(rds_char(0x24), "¤");
        assert_eq!(rds_char(0x5E), "―");
        assert_eq!(rds_char(0x60), "‖");
        assert_eq!(rds_char(0x7E), "¯");
        assert_eq!(rds_char(0x80), "á");
        assert_eq!(rds_char(0x82), "é");
        assert_eq!(rds_char(0xA9), "€");
        assert_eq!(rds_char(0xC2), "É");
        assert_eq!(rds_char(0xD7), "Ö");
        assert_eq!(rds_char(0xFF), " ");

        let mut decoder = RdsDecoder::new();
        let pi = 0x2345;
        // PS: "Café FM " across four type 0A segments.
        let ps = [b'C', b'a', b'f', 0x82, b' ', b'F', b'M', b' '];
        for segment in 0..4usize {
            decoder.push_group(RdsGroup {
                pi,
                block_b: (0 << 12) | (10 << 5) | segment as u16,
                block_c: 0,
                block_d: (u16::from(ps[segment * 2]) << 8) | u16::from(ps[segment * 2 + 1]),
            });
        }
        // RT: "Price 5€" in one type 2A segment, padded with NULs.
        let rt = [b'P', b'r', b'i', b'c', b'e', b' ', b'5', 0xA9];
        let mut rt_fields = [0u8; 16];
        rt_fields[..rt.len()].copy_from_slice(&rt);
        for segment in 0..4usize {
            let block_c =
                (u16::from(rt_fields[segment * 4]) << 8) | u16::from(rt_fields[segment * 4 + 1]);
            let block_d = (u16::from(rt_fields[segment * 4 + 2]) << 8)
                | u16::from(rt_fields[segment * 4 + 3]);
            decoder.push_group(RdsGroup {
                pi,
                block_b: (2 << 12) | (10 << 5) | segment as u16,
                block_c,
                block_d,
            });
        }
        let data = decoder.snapshot();
        assert_eq!(data.ps, "Café FM");
        assert_eq!(data.rt, "Price 5€");
    }

    #[test]
    fn rt_plus_oda_tags_extract_artist_and_title() {
        assert_eq!(rt_plus_name(1), "item.title");
        assert_eq!(rt_plus_name(4), "item.artist");
        assert_eq!(rt_plus_name(64), "unknown");

        let mut decoder = RdsDecoder::new();
        let pi = 0x5A1B;

        // 3A announces RT+ (0x4BD7) on group 11A (type code (11 << 1) = 22).
        decoder.push_group(RdsGroup {
            pi,
            block_b: (3 << 12) | (10 << 5) | 22,
            block_c: 0x0180,
            block_d: 0x4BD7,
        });

        let rt = b"Acme Band - Song One";
        let mut rt_fields = [0u8; 64];
        rt_fields[..rt.len()].copy_from_slice(rt);
        for segment in 0..16usize {
            let block_c =
                (u16::from(rt_fields[segment * 4]) << 8) | u16::from(rt_fields[segment * 4 + 1]);
            let block_d = (u16::from(rt_fields[segment * 4 + 2]) << 8)
                | u16::from(rt_fields[segment * 4 + 3]);
            decoder.push_group(RdsGroup {
                pi,
                block_b: (2 << 12) | (10 << 5) | segment as u16,
                block_c,
                block_d,
            });
        }

        // Tag 1: item.artist (4), start 0, length 9 ("Acme Band").
        // Tag 2: item.title (1), start 12, length 8 ("Song One").
        let make_rt_plus = |toggle: bool, running: bool| -> RdsGroup {
            let (ct0, start0, len0) = (4u8, 0u8, 9u8);
            let (ct1, start1, len1) = (1u8, 12u8, 8u8);
            let block_b = (11 << 12)
                | (10 << 5)
                | (u16::from(toggle) << 4)
                | (u16::from(running) << 3)
                | u16::from((ct0 >> 3) & 0x07);
            let block_c = (u16::from(ct0 & 0x07) << 13)
                | (u16::from(start0 & 0x3F) << 7)
                | (u16::from(len0 - 1) << 1)
                | u16::from((ct1 >> 5) & 0x01);
            let block_d = (u16::from(ct1 & 0x1F) << 11)
                | (u16::from(start1 & 0x3F) << 5)
                | u16::from(len1 - 1);
            RdsGroup {
                pi,
                block_b,
                block_c,
                block_d,
            }
        };
        decoder.push_group(make_rt_plus(true, true));
        let data = decoder.snapshot();
        assert_eq!(data.rt, "Acme Band - Song One");
        assert_eq!(data.rt_plus.len(), 2);
        assert_eq!(data.rt_plus[0].content_name(), "item.artist");
        assert_eq!(data.rt_plus[0].text, "Acme Band");
        assert_eq!(data.rt_plus[1].content_name(), "item.title");
        assert_eq!(data.rt_plus[1].text, "Song One");
        let summary = data.summary();
        assert!(summary.contains("RT+ item.artist \"Acme Band\""));
        assert!(summary.contains("RT+ item.title \"Song One\""));

        // Toggling the RT+ item marks new text: old RT and tags are dropped.
        decoder.push_group(make_rt_plus(false, true));
        let data = decoder.snapshot();
        assert!(data.rt.is_empty());
        assert!(data.rt_plus.is_empty());
    }

    #[test]
    fn ptyn_group_assembles_name_and_resets_on_ab_change() {
        let mut decoder = RdsDecoder::new();
        let pi = 0x3344;
        let push_segment = |decoder: &mut RdsDecoder, ab: bool, segment: u16, text: [u8; 4]| {
            decoder.push_group(RdsGroup {
                pi,
                block_b: (10 << 12) | (10 << 5) | (u16::from(ab) << 4) | segment,
                block_c: (u16::from(text[0]) << 8) | u16::from(text[1]),
                block_d: (u16::from(text[2]) << 8) | u16::from(text[3]),
            });
        };
        push_segment(&mut decoder, true, 0, *b"Pop ");
        assert_eq!(decoder.snapshot().ptyn, "Pop");
        push_segment(&mut decoder, true, 1, *b"Hits");
        assert_eq!(decoder.snapshot().ptyn, "Pop Hits");

        // A/B flag flips: the old name must not leak into the new one.
        push_segment(&mut decoder, false, 0, *b"News");
        assert_eq!(decoder.snapshot().ptyn, "News");
        push_segment(&mut decoder, false, 1, *b"Talk");
        assert_eq!(decoder.snapshot().ptyn, "NewsTalk");
    }

    #[test]
    fn group0_decodes_decoder_identification_flags() {
        assert_eq!(di_flags(0), Vec::<&str>::new());
        assert_eq!(di_flags(0b0101), vec!["dynamic PTY", "artificial head"]);

        let mut decoder = RdsDecoder::new();
        let pi = 0x7A2B;
        // Each group 0 segment reports one DI bit; segment address is in
        // block B bits 1..0 and the flag itself is bit 2.
        let push = |decoder: &mut RdsDecoder, segment: u16, di: bool| {
            decoder.push_group(RdsGroup {
                pi,
                block_b: (0 << 12) | (10 << 5) | (u16::from(di) << 2) | segment,
                block_c: 0,
                block_d: (u16::from(b'P') << 8) | u16::from(b'S'),
            });
        };
        push(&mut decoder, 3, true); // stereo
        push(&mut decoder, 0, true); // dynamic PTY
        assert_eq!(decoder.snapshot().di, 0b1001);
        // Re-sending a segment with the flag clear clears that bit.
        push(&mut decoder, 3, false);
        assert_eq!(decoder.snapshot().di, 0b0001);
        // A new PI resets the flags.
        decoder.push_group(RdsGroup {
            pi: 0x1111,
            block_b: (0 << 12),
            block_c: 0,
            block_d: 0,
        });
        assert_eq!(decoder.snapshot().di, 0);
    }

    #[test]
    fn enhanced_radiotext_decodes_utf8_and_ucs2() {
        let pi = 0x4C21;
        // UTF-8 eRT on ODA group 11A (code 22), announced by 3A.
        let mut decoder = RdsDecoder::new();
        decoder.push_group(RdsGroup {
            pi,
            block_b: (3 << 12) | (10 << 5) | 22,
            block_c: 0x0001, // bit 0 = UTF-8
            block_d: 0x6552,
        });
        let text = "Café 🎵".as_bytes();
        let mut buf = [0u8; 128];
        buf[..text.len()].copy_from_slice(text);
        for segment in 0..((text.len() + 3) / 4) {
            let base = segment * 4;
            decoder.push_group(RdsGroup {
                pi,
                block_b: (11 << 12) | (10 << 5) | segment as u16,
                block_c: (u16::from(buf[base]) << 8) | u16::from(buf[base + 1]),
                block_d: (u16::from(buf[base + 2]) << 8) | u16::from(buf[base + 3]),
            });
        }
        let data = decoder.snapshot();
        assert_eq!(data.ert, "Café 🎵");
        assert!(data.summary().contains("eRT \"Café 🎵\""));

        // UCS-2 big-endian eRT (message bit 0 = 0).
        let mut decoder = RdsDecoder::new();
        decoder.push_group(RdsGroup {
            pi,
            block_b: (3 << 12) | (10 << 5) | 22,
            block_c: 0x0000,
            block_d: 0x6552,
        });
        let units = [0x0048u16, 0x0069, 0x00E9]; // "Hié"
        let mut buf = [0u8; 128];
        for (i, unit) in units.iter().enumerate() {
            let bytes = unit.to_be_bytes();
            buf[i * 2..i * 2 + 2].copy_from_slice(&bytes);
        }
        for segment in 0..2usize {
            let base = segment * 4;
            decoder.push_group(RdsGroup {
                pi,
                block_b: (11 << 12) | (10 << 5) | segment as u16,
                block_c: (u16::from(buf[base]) << 8) | u16::from(buf[base + 1]),
                block_d: (u16::from(buf[base + 2]) << 8) | u16::from(buf[base + 3]),
            });
        }
        assert_eq!(decoder.snapshot().ert, "Hié");
    }

    #[test]
    fn eon_group_tracks_other_network_ps_af_pty_ta() {
        let mut decoder = RdsDecoder::new();
        let pi = 0x1000;
        let on_pi = 0x2000;
        // 14A: TP(ON)=true, variant 0..3 carry PS(ON) "BBC R1  ".
        let ps = *b"BBC R1  ";
        for variant in 0..4u16 {
            let block_c = (u16::from(ps[variant as usize * 2]) << 8)
                | u16::from(ps[variant as usize * 2 + 1]);
            decoder.push_group(RdsGroup {
                pi,
                block_b: (14 << 12) | (10 << 5) | (1 << 4) | variant,
                block_c,
                block_d: on_pi,
            });
        }
        // Variant 4: AF pair 100/101 -> 97.5 / 97.6 MHz.
        decoder.push_group(RdsGroup {
            pi,
            block_b: (14 << 12) | (10 << 5) | (1 << 4) | 4,
            block_c: (100 << 8) | 101,
            block_d: on_pi,
        });
        // Variant 13: PTY(ON)=10, TA(ON)=true.
        decoder.push_group(RdsGroup {
            pi,
            block_b: (14 << 12) | (10 << 5) | (1 << 4) | 13,
            block_c: (10 << 11) | 1,
            block_d: on_pi,
        });
        let data = decoder.snapshot();
        assert_eq!(data.other_networks.len(), 1);
        let net = &data.other_networks[0];
        assert_eq!(net.pi, on_pi);
        assert!(net.tp);
        assert!(net.ta);
        assert_eq!(net.pty, Some(10));
        assert_eq!(net.ps, "BBC R1");
        assert_eq!(net.af, vec![975, 976]);
        let summary = data.summary();
        assert!(summary.contains("EON 2000 TP TA PTY 10 (Pop music) \"BBC R1\" AF 97.5,97.6"));

        // Variant 5 mapped AF (low byte 105 -> 98.0 MHz).
        decoder.push_group(RdsGroup {
            pi,
            block_b: (14 << 12) | (10 << 5) | (1 << 4) | 5,
            block_c: (120 << 8) | 105,
            block_d: on_pi,
        });
        let mapped = decoder.snapshot();
        assert_eq!(mapped.other_networks[0].af, vec![975, 976, 980]);
        // Variants 12 (linkage set 0x123), 14 (PIN) and 15 (broadcaster data).
        decoder.push_group(RdsGroup {
            pi,
            block_b: (14 << 12) | (10 << 5) | (1 << 4) | 12,
            block_c: 0x8000 | 0x123,
            block_d: on_pi,
        });
        decoder.push_group(RdsGroup {
            pi,
            block_b: (14 << 12) | (10 << 5) | (1 << 4) | 14,
            block_c: (15 << 11) | (12 << 6) | 34,
            block_d: on_pi,
        });
        decoder.push_group(RdsGroup {
            pi,
            block_b: (14 << 12) | (10 << 5) | (1 << 4) | 15,
            block_c: 0xABCD,
            block_d: on_pi,
        });
        let data = decoder.snapshot();
        let net = &data.other_networks[0];
        assert_eq!(net.linkage, Some(0x123));
        assert_eq!(net.pin, Some((15 << 11) | (12 << 6) | 34));
        assert_eq!(net.broadcaster_data, Some(0xABCD));
        let summary = data.summary();
        assert!(summary.contains("linkage 291"));
        assert!(summary.contains("BD ABCD"));

        // 14B: TA(ON) in block B bit 3.
        decoder.push_group(RdsGroup {
            pi,
            block_b: (14 << 12) | (1 << 11) | (10 << 5) | (1 << 4),
            block_c: 0,
            block_d: on_pi,
        });
        assert!(!decoder.snapshot().other_networks[0].ta);
    }

    #[test]
    fn long_ps_group_assembles_utf8_name() {
        let mut decoder = RdsDecoder::new();
        let pi = 0x60AB;
        let text = "Radio Café — Best Music".as_bytes();
        let mut buf = [0u8; 32];
        buf[..text.len()].copy_from_slice(text);
        for segment in 0..((text.len() + 3) / 4) {
            let base = segment * 4;
            decoder.push_group(RdsGroup {
                pi,
                block_b: (15 << 12) | (10 << 5) | segment as u16,
                block_c: (u16::from(buf[base]) << 8) | u16::from(buf[base + 1]),
                block_d: (u16::from(buf[base + 2]) << 8) | u16::from(buf[base + 3]),
            });
        }
        let data = decoder.snapshot();
        assert_eq!(data.long_ps, "Radio Café — Best Music");
        assert!(
            data.summary()
                .contains("Long PS \"Radio Café — Best Music\"")
        );

        // If 15A is reassigned as an ODA group, it must not be parsed as
        // Long PS.
        let mut decoder = RdsDecoder::new();
        decoder.push_group(RdsGroup {
            pi,
            block_b: (3 << 12) | (10 << 5) | (15 << 1),
            block_c: 0,
            block_d: 0x4BD7,
        });
        decoder.push_group(RdsGroup {
            pi,
            block_b: (15 << 12) | (10 << 5),
            block_c: (u16::from(b'X') << 8) | u16::from(b'Y'),
            block_d: (u16::from(b'Z') << 8) | u16::from(b'W'),
        });
        assert!(decoder.snapshot().long_ps.is_empty());
    }

    #[test]
    fn ert_plus_tags_slice_enhanced_radiotext() {
        let pi = 0x4C22;
        let mut decoder = RdsDecoder::new();
        // 3A announces eRT (0x6552) on 11A and eRT+ (0x4BD8) on 11B
        // (group type codes 22 and 23).
        decoder.push_group(RdsGroup {
            pi,
            block_b: (3 << 12) | (10 << 5) | 22,
            block_c: 0x0001, // UTF-8
            block_d: 0x6552,
        });
        decoder.push_group(RdsGroup {
            pi,
            block_b: (3 << 12) | (10 << 5) | 23,
            block_c: 0x0180,
            block_d: 0x4BD8,
        });
        let text = "Artist - Title".as_bytes();
        let mut buf = [0u8; 128];
        buf[..text.len()].copy_from_slice(text);
        for segment in 0..((text.len() + 3) / 4) {
            let base = segment * 4;
            decoder.push_group(RdsGroup {
                pi,
                block_b: (11 << 12) | (10 << 5) | segment as u16,
                block_c: (u16::from(buf[base]) << 8) | u16::from(buf[base + 1]),
                block_d: (u16::from(buf[base + 2]) << 8) | u16::from(buf[base + 3]),
            });
        }
        let make_ert_plus = |toggle: bool, running: bool| -> RdsGroup {
            let (ct0, start0, len0) = (4u8, 0u8, 6u8); // item.artist
            let (ct1, start1, len1) = (1u8, 9u8, 5u8); // item.title
            let block_b = (11 << 12)
                | (1 << 11)
                | (10 << 5)
                | (u16::from(toggle) << 4)
                | (u16::from(running) << 3)
                | u16::from((ct0 >> 3) & 0x07);
            let block_c = (u16::from(ct0 & 0x07) << 13)
                | (u16::from(start0 & 0x3F) << 7)
                | (u16::from(len0 - 1) << 1)
                | u16::from((ct1 >> 5) & 0x01);
            let block_d = (u16::from(ct1 & 0x1F) << 11)
                | (u16::from(start1 & 0x3F) << 5)
                | u16::from(len1 - 1);
            RdsGroup {
                pi,
                block_b,
                block_c,
                block_d,
            }
        };
        decoder.push_group(make_ert_plus(true, true));
        let data = decoder.snapshot();
        assert_eq!(data.ert, "Artist - Title");
        assert_eq!(data.ert_plus.len(), 2);
        assert_eq!(data.ert_plus[0].content_name(), "item.artist");
        assert_eq!(data.ert_plus[0].text, "Artist");
        assert_eq!(data.ert_plus[1].content_name(), "item.title");
        assert_eq!(data.ert_plus[1].text, "Title");
        assert!(data.summary().contains("eRT+ item.artist \"Artist\""));

        // Toggle change clears eRT and its tags.
        decoder.push_group(make_ert_plus(false, true));
        let data = decoder.snapshot();
        assert!(data.ert.is_empty());
        assert!(data.ert_plus.is_empty());
    }

    #[test]
    fn group1a_decodes_language_ecc_and_pin() {
        assert_eq!(language_name(9), "English");
        assert_eq!(language_name(127), "Amharic");
        assert_eq!(language_name(200), "Unknown");
        assert_eq!(pin_parts((15 << 11) | (12 << 6) | 34), Some((15, 12, 34)));
        assert_eq!(pin_parts((0 << 11) | (12 << 6) | 34), None);

        let mut decoder = RdsDecoder::new();
        let pi = 0xC586;
        let pin = (15u16 << 11) | (12u16 << 6) | 34;
        // 1A slow labelling variant 3: language English, plus PIN.
        decoder.push_group(RdsGroup {
            pi,
            block_b: (1 << 12) | (10 << 5),
            block_c: (3 << 12) | 9,
            block_d: pin,
        });
        // Variant 0: ECC 0xE1.
        decoder.push_group(RdsGroup {
            pi,
            block_b: (1 << 12) | (10 << 5),
            block_c: 0x00E1,
            block_d: pin,
        });
        // Variants 1 (TMC id), 6 (broadcaster bits), 7 (EWS).
        for (variant, value) in [(1u16, 0x123u16), (6, 0x2A5), (7, 0x321)] {
            decoder.push_group(RdsGroup {
                pi,
                block_b: (1 << 12) | (10 << 5),
                block_c: (variant << 12) | value,
                block_d: pin,
            });
        }
        let data = decoder.snapshot();
        assert_eq!(data.language, Some(9));
        assert_eq!(data.ecc, Some(0xE1));
        assert_eq!(data.pin, Some(pin));
        let summary = data.summary();
        assert!(summary.contains("Language English"));
        assert!(summary.contains("ECC E1"));
        assert!(summary.contains("PIN day 15 12:34"));
        assert!(summary.contains("TMC ID 291"));
        assert!(summary.contains("SLC broadcaster 0x2A5"));
        assert!(summary.contains("EWS 0x321"));
        assert_eq!(data.tmc_id, Some(0x123));
        assert_eq!(data.slc_broadcaster_bits, Some(0x2A5));
        assert_eq!(data.ews, Some(0x321));
        assert!(summary.contains("Language English"));
        assert_eq!(country_code(pi, 0xE1), Some("gb"));
        assert_eq!(country_name(pi, 0xE1), Some("United Kingdom"));
        assert!(summary.contains("Country United Kingdom"));
        assert_eq!(country_name(pi, 0x00), None);
        assert_eq!(country_name(0x0586, 0xE1), None);

        // A new PI clears station-specific slow labelling data.
        decoder.push_group(RdsGroup {
            pi: 0x1111,
            block_b: (1 << 12),
            block_c: 0,
            block_d: 0,
        });
        let data = decoder.snapshot();
        assert_eq!(data.ecc, None);
        assert_eq!(data.language, None);
        assert_eq!(data.pin, None);
        assert_eq!(data.tmc_id, None);
        assert_eq!(data.slc_broadcaster_bits, None);
        assert_eq!(data.ews, None);
    }

    #[test]
    fn rds_data_json_contains_structured_fields() {
        let mut data = RdsData {
            pi: Some(0xC586),
            pty: Some(10),
            ps: "RDS FM".into(),
            long_ps: "Radio Long".into(),
            ptyn: "Rock".into(),
            rt: "Now playing".into(),
            ert: "Enhanced 🎵".into(),
            di: 0b0101,
            ecc: Some(0xE1),
            language: Some(9),
            tmc_id: Some(7),
            slc_broadcaster_bits: Some(0x12),
            ews: Some(0x34),
            af: vec![975, 976],
            af_regional: vec![985],
            ..RdsData::default()
        };
        data.rt_plus.push(RdsRtPlusTag {
            content_type: 4,
            start: 0,
            length: 6,
            text: "Artist".into(),
        });
        data.oda_apps.push(0x4BD7);
        data.other_networks.push(RdsOtherNetwork {
            pi: 0x2000,
            tp: true,
            ta: false,
            pty: Some(10),
            ps: "BBC R1".into(),
            af: vec![975],
            af_regional: Vec::new(),
            linkage: Some(0x123),
            pin: Some((15 << 11) | (12 << 6) | 34),
            broadcaster_data: Some(0xABCD),
        });
        data.clock = Some(RdsClock {
            mjd: 51_544,
            year: 2000,
            month: 1,
            day: 1,
            hour: 12,
            minute: 34,
            lto_half_hours: 2,
        });
        let json = data.to_json();
        assert_eq!(json["pi"], "C586");
        assert_eq!(json["pty"], 10);
        assert_eq!(json["pty_name"], "Pop music");
        assert_eq!(json["ps"], "RDS FM");
        assert_eq!(json["long_ps"], "Radio Long");
        assert_eq!(json["ptyn"], "Rock");
        assert_eq!(json["ert"], "Enhanced 🎵");
        assert_eq!(json["tmc_id"], 7);
        assert_eq!(json["slc_broadcaster_bits"], 18);
        assert_eq!(json["ews"], 52);
        assert_eq!(json["rt_plus"][0]["name"], "item.artist");
        assert_eq!(json["rt_plus"][0]["text"], "Artist");
        assert_eq!(json["di"], 5);
        assert_eq!(json["di_flags"][0], "dynamic PTY");
        assert_eq!(json["language_name"], "English");
        assert_eq!(json["country"], "United Kingdom");
        assert_eq!(json["af_mhz"][0], 97.5);
        assert_eq!(json["af_regional_mhz"][0], 98.5);
        assert_eq!(json["clock"], "2000-01-01 12:34");
        assert_eq!(json["clock_local"], "2000-01-01 13:34");
        assert_eq!(json["oda_apps"][0]["aid"], "4BD7");
        assert_eq!(json["oda_apps"][0]["name"], "RadioText+ (RT+)");
        assert_eq!(json["other_networks"][0]["pi"], "2000");
        assert_eq!(json["other_networks"][0]["ps"], "BBC R1");
        assert_eq!(json["other_networks"][0]["linkage"], 0x123);
        assert_eq!(json["other_networks"][0]["broadcaster_data"], 0xABCD);
        assert!(json["summary"].as_str().unwrap().contains("PI C586"));
    }

    #[test]
    fn af_list_decodes_method_a_count_and_method_b_pairs() {
        let mut list = AltFreqList::default();
        let mut af = Vec::new();
        let mut regional = Vec::new();
        // Method A: count 3 (code 227), then 100, 101, 102.
        feed_af_pair(&mut list, &mut af, &mut regional, (227 << 8) | 100);
        assert!(af.is_empty());
        feed_af_pair(&mut list, &mut af, &mut regional, (101 << 8) | 102);
        assert_eq!(af, vec![975, 976, 977]);
        assert!(regional.is_empty());

        // Method B: 5 raw entries: tuned 100, pair (100, 105) same programme,
        // pair (110, 100) regional variant.
        let mut list = AltFreqList::default();
        let mut af = Vec::new();
        let mut regional = Vec::new();
        feed_af_pair(&mut list, &mut af, &mut regional, (229 << 8) | 100);
        feed_af_pair(&mut list, &mut af, &mut regional, (100 << 8) | 105);
        assert!(af.is_empty());
        feed_af_pair(&mut list, &mut af, &mut regional, (110 << 8) | 100);
        assert_eq!(af, vec![980]);
        assert_eq!(regional, vec![985]);

        // LF/MF code after 250 is consumed without becoming an FM frequency;
        // the list still completes on its count.
        let mut list = AltFreqList::default();
        let mut af = Vec::new();
        let mut regional = Vec::new();
        feed_af_pair(&mut list, &mut af, &mut regional, (226 << 8) | 250);
        assert!(af.is_empty());
        feed_af_pair(&mut list, &mut af, &mut regional, (10 << 8) | 101);
        assert_eq!(af, vec![976]);
    }

    #[test]
    fn oda_announcements_are_listed_and_reset_on_pi_change() {
        assert_eq!(oda_app_name(0x4BD7), "RadioText+ (RT+)");
        assert_eq!(oda_app_name(0x6552), "Enhanced RadioText (eRT)");
        assert_eq!(oda_app_name(0xFFFF), "Unknown ODA");
        let pi = 0x4865;
        let mut decoder = RdsDecoder::new();
        for (group_code, aid) in [(22u16, 0x4BD7u16), (24, 0x6552), (22, 0x4BD7)] {
            decoder.push_group(RdsGroup {
                pi,
                block_b: (3 << 12) | (10 << 5) | group_code,
                block_c: 0,
                block_d: aid,
            });
        }
        let data = decoder.snapshot();
        assert_eq!(data.oda_apps, vec![0x4BD7, 0x6552]);
        assert!(data.summary().contains("ODA 4BD7 (RadioText+ (RT+))"));
        // Reassigning the same ODA group to a different AID drops the old one.
        decoder.push_group(RdsGroup {
            pi,
            block_b: (3 << 12) | (10 << 5) | 22,
            block_c: 0,
            block_d: 0x6552,
        });
        assert_eq!(decoder.snapshot().oda_apps, vec![0x6552]);
        decoder.push_group(RdsGroup {
            pi: 0x1111,
            block_b: (3 << 12),
            block_c: 0,
            block_d: 0,
        });
        assert!(decoder.snapshot().oda_apps.is_empty());
    }

    #[test]
    fn group15b_fast_switching_updates_ta_ms_di() {
        let mut decoder = RdsDecoder::new();
        // Real-world 15B vector: block B/D 0xF928 (PTY 9, MS set, TA clear,
        // DI bit clear, segment 0).
        let group = RdsGroup {
            pi: 0x7827,
            block_b: 0xF928,
            block_c: 0x7827,
            block_d: 0xF928,
        };
        decoder.push_group(group);
        let data = decoder.snapshot();
        assert_eq!(data.pi, Some(0x7827));
        assert_eq!(data.pty, Some(9));
        assert!(data.ms);
        assert!(!data.ta);
        assert_eq!(data.di, 0);

        // A 15B group with TA and DI/segment 2 set.
        decoder.push_group(RdsGroup {
            pi: 0x7827,
            block_b: (15 << 12) | (1 << 11) | (10 << 5) | 0x10 | 0x04 | 0x02,
            block_c: 0x7827,
            block_d: 0,
        });
        let data = decoder.snapshot();
        assert!(data.ta);
        assert_eq!(data.di, 1 << 2);
    }

    #[test]
    fn single_bit_correction_handles_version_b_c_prime_block() {
        let group = RdsGroup {
            pi: 0x4321,
            block_b: (2 << 12) | (1 << 11) | (10 << 5) | 0x03,
            block_c: 0x4321,
            block_d: (u16::from(b'H') << 8) | u16::from(b'i'),
        };
        let bits = group_bits(group);
        // Corrupt one bit in the C' block (third block) and in block D.
        for block in [2usize, 3usize] {
            let mut corrupted = bits.clone();
            corrupted[block * 26 + 5] ^= 1;
            assert_eq!(
                decode_groups(&corrupted),
                vec![group],
                "version B corrupted block {block}"
            );
        }
    }

    #[test]
    fn pty_names_cover_the_standard_table() {
        assert_eq!(pty_name(0), "None");
        assert_eq!(pty_name(10), "Pop music");
        assert_eq!(pty_name(29), "Documentary");
        assert_eq!(pty_name(31), "Alarm");
        assert_eq!(pty_name(99), "Unknown");
    }

    #[test]
    fn rds_data_summary_formats_metadata() {
        let mut data = RdsData {
            pi: Some(0xC586),
            pty: Some(10),
            groups: 0,
            corrected_groups: 0,
            tp: true,
            ta: true,
            ms: false,
            ps: "RDS FM".into(),
            di: 0b0101,
            ecc: Some(0xE1),
            language: Some(9),
            pin: Some((15 << 11) | (12 << 6) | 34),
            tmc_id: Some(0x123),
            slc_broadcaster_bits: Some(0x2A5),
            ews: Some(0x321),
            ptyn: "Rock".into(),
            rt: "Now playing".into(),
            ert: "Now playing 🎵".into(),
            long_ps: "Radio Café".into(),
            af: vec![975, 976],
            af_regional: vec![985],
            clock: Some(RdsClock {
                mjd: 51_544,
                year: 2000,
                month: 1,
                day: 1,
                hour: 12,
                minute: 34,
                lto_half_hours: 2,
            }),
            rt_plus: Vec::new(),
            ert_plus: Vec::new(),
            other_networks: Vec::new(),
            oda_apps: Vec::new(),
        };
        let summary = data.summary();
        assert!(summary.contains("PI C586"));
        assert!(summary.contains("PTY 10 (Pop music)"));
        assert!(summary.contains("PS \"RDS FM\""));
        assert!(summary.contains("PTYN \"Rock\""));
        assert!(summary.contains("RT \"Now playing\""));
        assert!(summary.contains("eRT \"Now playing 🎵\""));
        assert!(summary.contains("Long PS \"Radio Café\""));
        assert!(summary.contains("TP/TA"));
        assert!(summary.contains("DI dynamic PTY/artificial head"));
        assert!(summary.contains("ECC E1"));
        assert!(summary.contains("Language English"));
        assert!(summary.contains("PIN day 15 12:34"));
        assert!(summary.contains("AF 97.5,97.6"));
        assert!(summary.contains("AF regional 98.5"));
        assert!(summary.contains("2000-01-01 12:34"));
        assert!(summary.contains("LTO +1.0 h"));
        assert!(summary.contains("Local 2000-01-01 13:34"));
        data.pi = None;
        assert!(!data.summary().contains("PI "));
    }

    #[test]
    fn bit_stream_assembles_groups_from_single_bit_pushes() {
        let group = RdsGroup {
            pi: 0x1234,
            block_b: (2 << 12) | (10 << 5) | 3,
            block_c: (u16::from(b'H') << 8) | u16::from(b'i'),
            block_d: (u16::from(b'!') << 8) | u16::from(b' '),
        };
        let bits = group_bits(group);
        let mut stream = RdsBitStream::default();
        let mut got = Vec::new();
        for (i, bit) in bits.iter().enumerate() {
            let out = stream.push_bits(&[*bit]);
            if i + 1 < bits.len() {
                assert!(out.is_empty(), "group completed early at bit {}", i + 1);
            } else {
                got = out;
            }
        }
        assert_eq!(got, vec![group]);
        assert_eq!(stream.pending_bits(), 0);
    }

    #[test]
    fn changing_pi_resets_previous_station_text() {
        let mut decoder = RdsDecoder::new();
        let group = |pi: u16, block_d: u16| RdsGroup {
            pi,
            block_b: (0 << 12) | (10 << 5) | 0x10,
            block_c: (100 << 8) | 101,
            block_d,
        };
        decoder.push_group(group(0x1111, (u16::from(b'A') << 8) | u16::from(b'B')));
        decoder.push_group(RdsGroup {
            pi: 0x1111,
            block_b: (2 << 12) | (10 << 5),
            block_c: (u16::from(b'H') << 8) | u16::from(b'i'),
            block_d: 0,
        });
        let before = decoder.snapshot();
        assert_eq!(before.pi, Some(0x1111));
        assert_eq!(before.ps, "AB");
        assert_eq!(before.rt, "Hi");
        assert_eq!(before.af, vec![975, 976]);

        // New PI: old text, AF and clock must not leak into station B.
        decoder.push_group(RdsGroup {
            pi: 0x2222,
            block_b: (0 << 12) | (10 << 5) | 0x10,
            block_c: 0,
            block_d: (u16::from(b'C') << 8) | u16::from(b'D'),
        });
        let after = decoder.snapshot();
        assert_eq!(after.pi, Some(0x2222));
        assert_eq!(after.ps, "CD");
        assert_eq!(after.rt, "");
        assert!(after.af.is_empty());
    }

    #[test]
    fn pi_change_clears_extended_metadata() {
        let mut decoder = RdsDecoder::new();
        let pi = 0x5001;
        // PTYN (10A), Long PS (15A), EON (14A), DI/TA/MS (0A).
        decoder.push_group(RdsGroup {
            pi,
            block_b: (10 << 12) | (10 << 5) | (1 << 4),
            block_c: (u16::from(b'R') << 8) | u16::from(b'o'),
            block_d: (u16::from(b'c') << 8) | u16::from(b'k'),
        });
        decoder.push_group(RdsGroup {
            pi,
            block_b: (15 << 12) | (10 << 5),
            block_c: (u16::from(b'L') << 8) | u16::from(b'o'),
            block_d: (u16::from(b'n') << 8) | u16::from(b'g'),
        });
        decoder.push_group(RdsGroup {
            pi,
            block_b: (14 << 12) | (10 << 5) | (1 << 4),
            block_c: (u16::from(b'O') << 8) | u16::from(b'N'),
            block_d: 0x6001,
        });
        decoder.push_group(RdsGroup {
            pi,
            block_b: (0 << 12) | (10 << 5) | 0x1C,
            block_c: 0,
            block_d: (u16::from(b'P') << 8) | u16::from(b'S'),
        });
        let before = decoder.snapshot();
        assert_eq!(before.ptyn, "Rock");
        assert_eq!(before.long_ps, "Long");
        assert_eq!(before.other_networks.len(), 1);
        assert!(before.ta && before.ms);
        assert_eq!(before.di, 1);

        // New PI: every extended metadata field must start clean.
        decoder.push_group(RdsGroup {
            pi: 0x5002,
            block_b: 0,
            block_c: 0,
            block_d: 0,
        });
        let after = decoder.snapshot();
        assert!(after.ptyn.is_empty());
        assert!(after.long_ps.is_empty());
        assert!(after.other_networks.is_empty());
        assert!(after.oda_apps.is_empty());
        assert!(!after.ta && !after.ms);
        assert_eq!(after.di, 0);
        assert_eq!(after.ecc, None);
        assert_eq!(after.pin, None);
        assert_eq!(after.ert, "");
    }

    #[test]
    fn streaming_decoder_flushes_short_tail_window() {
        const RATE: f64 = 192_000.0;
        let group = RdsGroup {
            pi: 0x1234,
            block_b: (0 << 12) | (1 << 10) | (10 << 5) | 0x10,
            block_c: (100 << 8) | 101,
            block_d: (u16::from(b'T') << 8) | u16::from(b'E'),
        };
        let mut bits = vec![1, 0, 1, 1, 0, 1, 0, 0, 1, 0, 1, 1, 0, 0, 1, 0];
        bits.extend(group_bits(group));
        let mut prev = 0u8;
        let mut chips = Vec::new();
        for bit in bits {
            prev ^= bit;
            if prev == 1 {
                chips.extend_from_slice(&[1.0f32, -1.0]);
            } else {
                chips.extend_from_slice(&[-1.0f32, 1.0]);
            }
        }
        let n = (RATE * 0.16) as usize;
        let mut mpx = Vec::with_capacity(n);
        for i in 0..n {
            let t = i as f64 / RATE;
            let pilot = 0.10 * (std::f64::consts::TAU * 19_000.0 * t).cos();
            let chip = (t * 2_375.0) as usize;
            let value = chips.get(chip).copied().unwrap_or(0.0);
            let rds = 0.12 * value as f64 * (std::f64::consts::TAU * 57_000.0 * t).cos();
            mpx.push((pilot + rds) as f32);
        }
        let mut stream = RdsStreamDecoder::new(RATE);
        assert!(stream.push(&mpx).is_empty(), "window 0.25s > input 0.16s");
        let flushed = stream.flush();
        assert!(flushed.contains(&group), "flush missed group: {flushed:?}");
        assert_eq!(stream.data().pi, Some(0x1234));
        assert_eq!(stream.data().ps, "TE");
        assert!(stream.flush().is_empty());
    }
}
