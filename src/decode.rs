//! Per-channel decoder: feeds demodulated audio to wavecore's streaming AX.25
//! receiver, or to its block decoders (POCSAG, FLEX, ACARS, digital voice)
//! through the windowed [`BatchEngine`], and turns each result into a record
//! for the packet feed.

use std::collections::VecDeque;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, Sender};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use crate::multiscreen::{ConstellationDiag, DvbTHub};
use parking_lot::{Mutex, RwLock};
use wavecore::acars::{self, AcarsConfig, AcarsMessage};
use wavecore::adsb::{self, AdsbMessage, AdsbState};
use wavecore::ais::{self, AisConfig, AisMessage};
use wavecore::apt::{AptConfig, AptDecoder, AptImage};
use wavecore::ax25::{Ax25Frame, FrameKind};
use wavecore::bpc::{BpcDecoder, BpcTime};
use wavecore::cw::{CwConfig, CwDecoder};
use wavecore::dab::{DabAudioCodec, DabDecoder, DabDiagnostics, DabFrame};
use wavecore::dcf77::{Dcf77Decoder, Dcf77Time};
use wavecore::dominoex::{DominoexConfig, DominoexDecoder, DominoexVariant};
use wavecore::dsc::{self, DscMessage};
use wavecore::dvbt::DvbTDecoder;
use wavecore::dvbt2::DvbT2Decoder;
use wavecore::fmt::{FmtConfig, FmtDecoder, FmtMeasurement};
use wavecore::fsq::{FsqConfig, FsqDecoder, FsqImage, FsqVariant};
use wavecore::fst4::{self, Fst4Config, Fst4Message, Fst4Mode, Fst4Period};
use wavecore::ft2::{self, Ft2Config, Ft2Message};
use wavecore::ft8::{self, Ft8Message};
use wavecore::hell::{HellConfig, HellDecoder, HellImage};
use wavecore::ifkp::{IfkpConfig, IfkpDecoder, IfkpImage, IfkpMessage};
use wavecore::ism::{self, IsmConfig, IsmMessage};
use wavecore::jjy::{JjyDecoder, JjyTime};
use wavecore::js8::{self, Js8Message};
use wavecore::jt4::{self, Jt4Config, Jt4Message};
use wavecore::jt9::{self, Jt9Config, Jt9Message};
use wavecore::jt65::{self, Jt65Config, Jt65Message, Jt65Submode};
use wavecore::lora::{self, LoraConfig, LoraFrame};
use wavecore::mdc1200::{self, Mdc1200Message};
use wavecore::mfsk16::{Mfsk16Config, Mfsk16Decoder, MfskVariant};
use wavecore::mpt1327::{self, Mpt1327Message};
use wavecore::msf::{MsfDecoder, MsfTime};
use wavecore::msk144::{self, Msk40Message, Msk144Message};
use wavecore::mt63::{self, Mt63Bandwidth, Mt63Config};
use wavecore::navtex::{NavtexConfig, NavtexDecoder, NavtexMessage};
use wavecore::olivia::{self, OliviaConfig};
use wavecore::psk31::{MultiPskDecoder, Psk31Config, Psk31Decoder};
use wavecore::q65::{self, Q65Config, Q65Message, Q65Period, Q65Submode};
use wavecore::rtty::{RttyConfig, RttyDecoder};
use wavecore::signalling::{SignallingConfig, SignallingDecoder, SignallingEvent, SignallingKind};
use wavecore::sitor::{AmtorArqDecoder, AmtorArqEvent, SitorBDecoder, SitorText};
use wavecore::thor16::{Thor16Config, Thor16Decoder, ThorVariant};
use wavecore::throb::{self, ThrobConfig, ThrobMode};
use wavecore::vdl2::{self, Vdl2Frame};
use wavecore::wefax::{WeFaxConfig, WeFaxDecoder, WeFaxImage};
use wavecore::wspr::{self, WsprSpot};
use wavecore::wspr15::{self, Wspr15Config};
use wavecore::wwv::{WwvDecoder, WwvTime};
use wavecore::wwvb::{WwvbDecoder, WwvbTime};

/// Shared live DAB/DAB+ diagnostics cell written by the IQ decode thread.
pub type DabStatus = Arc<parking_lot::Mutex<DabDiagnostics>>;

/// Shared live SSTV decoding state (partial picture, progress, diagnostics)
/// written by the decode thread and read by the SDR Studio UI.
pub type SstvLive = Arc<Mutex<SstvLiveState>>;

#[derive(Clone, Debug, Default)]
pub struct SstvLiveState {
    /// Bumped whenever anything below changes, so the UI can cache textures.
    pub generation: u64,
    pub stage: SstvStage,
    pub progress: Option<SstvProgress>,
    /// Picture built so far while `stage == Image`.
    pub partial: Option<SstvImage>,
    pub diagnostics: SstvDiagnostics,
    /// Most recent FSK callsign ID heard on this channel.
    pub callsign: Option<String>,
    /// Most recent AVT digital header heard on this channel.
    pub avt: Option<wavecore::avt::AvtHeader>,
    /// Most recently completed picture (kept visible while idle).
    pub last_complete: Option<SstvImage>,
}
use wavecore::avt::AvtHeaderDecoder;
use wavecore::dv::{self, DvConfig, DvFrame, DvState};
use wavecore::ermes::{self, ErmesConfig, ErmesMessage};
use wavecore::flex::{self, FlexConfig, FlexMessage, FlexPageKind, FlexState};
use wavecore::freedv::{FreeDv700cDecoder, FreeDv1600Decoder};
use wavecore::freedv700d::FreeDv700dDemod;
use wavecore::fsk441::{Fsk441Config, Fsk441Decoder, Fsk441Message};
use wavecore::ils::{IlsDecoder, IlsKind, IlsReading};
use wavecore::live::{LiveDecoder, LiveFrame};
use wavecore::marker::{MarkerDecoder, MarkerReading};
use wavecore::nav_ident::{NavIdent, NavIdentDecoder};
use wavecore::pactor::{PactorDecoder, PactorEventKind, PactorSession};
use wavecore::pocsag::{self, PocsagBaud, PocsagConfig, PocsagMessage};
use wavecore::same::{self, SameMessage};
use wavecore::sstv::{
    SstvDecoder, SstvDiagnostics, SstvImage, SstvOptions, SstvProgress, SstvStage,
};
use wavecore::sstv_fskid::{SstvFskId, SstvFskIdDecoder};
use wavecore::tetra::{TetraDecoder, TetraSync};
use wavecore::vor::{VorDecoder, VorReading};

use crate::aprs::{AprsPacket, parse_ax25};
use crate::audio::{AUDIO_RATE, HifiAudioChunk};
use crate::dsp::engine::{AudioBlock, IqBlock};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DecodeMode {
    /// Bell 202 AFSK, 1200 baud, the APRS standard.
    Aprs1200,
    /// Bell 202 AFSK used for conventional AX.25 packet networks.
    Ax25_1200,
    /// 9600 baud G3RUH baseband (for 9600 packet networks).
    Packet9600,
    /// AX.25 300-baud AFSK HF packet (1600/1800 Hz tones, 200 Hz shift).
    Ax25_300,
    /// Narrowband FM analogue voice: demodulate for monitoring and run the
    /// in-band signalling detectors (DTMF/CTCSS/SELCALL/DCS), which emit
    /// signalling records.
    Nfm,
    /// AM analogue voice (airband and broadcast): demodulate with the envelope
    /// detector and monitor only; frames are never decoded or logged.
    Am,
    /// Wideband FM broadcast analogue audio (mono only for now): demodulate
    /// with a 200 kHz channel and monitor only.
    Wfm,
    /// Upper-sideband anologue voice (product detector at the VFO carrier).
    Usb,
    /// Lower-sideband analogue voice (product detector at the VFO carrier).
    Lsb,
    /// Double-sideband analogue voice/data (in-phase product detector).
    Dsb,
    /// POCSAG paging (512/1200/2400 baud FSK).
    Pocsag,
    /// FLEX paging (1600/3200 baud, 2- and 4-level FSK).
    Flex,
    /// ERMES paging (6250 bit/s 4-level FSK, 3125 symbols/s).
    Ermes,
    /// ACARS aviation messaging (2400 baud AM-MSK).
    Acars,
    /// NOAA Weather Radio / EAS SAME alert headers (520.83 baud FSK).
    Same,
    /// AIS marine transponder messages (9600 baud GMSK, HDLC).
    Ais,
    /// VHF DSC (channel 70) selective-calling messages (1200 baud FSK).
    Dsc,
    /// MPT1327 trunked-radio control channel (1200 baud FFSK codewords).
    Mpt1327,
    /// Motorola MDC-1200 unit-ID / status signalling on analog FM.
    Mdc1200,
    /// CW / Morse decoded from an SSB product detector into text lines.
    Cw,
    /// QRSS3 slow CW (3 s dot, 0.4 WPM) for weak-signal LF/HF beacons.
    Qrss,
    /// QRSS10 slow CW (10 s dot, 0.12 WPM).
    Qrss10,
    /// RTTY (ITA2, 45.45 baud) decoded from an SSB product detector.
    Rtty,
    /// RTTY 50 baud (ITA2).
    Rtty50,
    /// RTTY 75 baud (ITA2).
    Rtty75,
    /// RTTY 100 baud (ITA2).
    Rtty100,
    /// 7-bit ASCII asynchronous FSK (110 baud, 2 stop bits).
    Ascii,
    /// 7-bit ASCII asynchronous FSK at 300 baud (2 stop bits).
    Ascii300,
    /// PSK31 (BPSK, 31.25 baud, Varicode) decoded from an SSB product detector.
    Psk31,
    /// PSK63 (BPSK, 62.5 baud, Varicode).
    Psk63,
    /// PSK63F (BPSK63 + K=7 rate-1/2 FEC + MFSK Varicode).
    Psk63F,
    /// PSK125R (BPSK125 + K=7 rate-1/2 FEC + 2x2x40 interleaver).
    Psk125R,
    /// PSK250R (BPSK250 + FEC + 2x2x80 interleaver).
    Psk250R,
    /// PSK500R (BPSK500 + FEC + 2x2x160 interleaver).
    Psk500R,
    /// PSK1000R (BPSK1000 + FEC + 2x2x160 interleaver).
    Psk1000R,
    /// 4X-PSK63R (4 carriers, 62.5 baud/carrier + FEC).
    Psk4x63R,
    /// 5X-PSK63R (5 carriers, 62.5 baud/carrier + FEC).
    Psk5x63R,
    /// 10X-PSK63R (10 carriers, 62.5 baud/carrier + FEC).
    Psk10x63R,
    /// 4X-PSK125R (4 carriers, 125 baud/carrier + FEC).
    Psk4x125R,
    /// 5X-PSK125R (5 carriers, 125 baud/carrier + FEC).
    Psk5x125R,
    /// 10X-PSK125R (10 carriers, 125 baud/carrier + FEC).
    Psk10x125R,
    /// 2X-PSK250R (2 carriers, 250 baud/carrier + FEC).
    Psk2x250R,
    /// 3X-PSK250R (3 carriers, 250 baud/carrier + FEC).
    Psk3x250R,
    /// 5X-PSK250R (5 carriers, 250 baud/carrier + FEC).
    Psk5x250R,
    /// 2X-PSK500R (2 carriers, 500 baud/carrier + FEC).
    Psk2x500R,
    /// 3X-PSK500R (3 carriers, 500 baud/carrier + FEC).
    Psk3x500R,
    /// 2X-PSK800R (2 carriers, 800 baud/carrier + FEC).
    Psk2x800R,
    /// 20X-PSK63R (20 carriers, 62.5 baud/carrier + FEC).
    Psk20x63R,
    /// 12X-PSK125R (12 carriers, 125 baud/carrier + FEC).
    Psk12x125R,
    /// 2X-PSK1000R (2 carriers, 1000 baud/carrier + FEC).
    Psk2x1000R,
    /// 32X-PSK63R (32 carriers, 62.5 baud/carrier + FEC).
    Psk32x63R,
    /// 16X-PSK125R (16 carriers, 125 baud/carrier + FEC).
    Psk16x125R,
    /// 7X-PSK250R (7 carriers, 250 baud/carrier + FEC).
    Psk7x250R,
    /// 4X-PSK500R (4 carriers, 500 baud/carrier + FEC).
    Psk4x500R,
    /// 12X-PSK125 (12 carriers, 125 baud/carrier, no FEC, PSK31 Varicode).
    Psk12x125,
    /// 4X-PSK500 (4 carriers, 500 baud/carrier, no FEC, PSK31 Varicode).
    Psk4x500,
    /// 2X-PSK1000 (2 carriers, 1000 baud/carrier, no FEC, PSK31 Varicode).
    Psk2x1000,
    /// 6X-PSK250 (6 carriers, 250 baud/carrier, no FEC, PSK31 Varicode).
    Psk6x250,
    /// 6X-PSK250R (6 carriers, 250 baud/carrier + FEC).
    Psk6x250R,
    /// 2X-PSK500 (2 carriers, 500 baud/carrier, no FEC, PSK31 Varicode).
    Psk2x500,
    /// 2X-PSK800 (2 carriers, 800 baud/carrier, no FEC, PSK31 Varicode).
    Psk2x800,
    /// OFDM2000 (4 carriers x 250 baud 8PSK, no FEC, 3000 bit/s).
    Ofdm2000,
    /// OFDM3500 (7 carriers x 250 baud 8PSK, no FEC, 5250 bit/s).
    Ofdm3500,
    /// OFDM500F (4 carriers x 62.5 baud xPSK, K=15 FEC, 250 bit/s).
    Ofdm500F,
    /// OFDM750F (3 carriers x 125 baud 8PSK, K=13 FEC, 562 bit/s).
    Ofdm750F,
    /// OFDM2000F (8 carriers x 125 baud 8PSK, punctured K=11 FEC).
    Ofdm2000F,
    /// 8PSK125 (differential 8PSK, no FEC, MFSK Varicode).
    Psk8_125,
    /// 8PSK250.
    Psk8_250,
    /// 8PSK500.
    Psk8_500,
    /// 8PSK1000.
    Psk8_1000,
    /// 8PSK125F (K=16 rate-1/2 FEC, 2x2x384 interleaver).
    Psk8_125F,
    /// 8PSK125FL (K=13 rate-1/2 FEC, 2x2x384 interleaver, long-traceback).
    Psk8_125FL,
    /// 8PSK250F (K=16 rate-1/2 FEC, 2x2x512 interleaver).
    Psk8_250F,
    /// 8PSK250FL (K=13 rate-1/2 FEC, 2x2x512 interleaver).
    Psk8_250FL,
    /// 8PSK500F (punctured K=13 FEC, 2x2x640 interleaver).
    Psk8_500F,
    /// 8PSK1000F (punctured K=7 FEC, 2x2x512 interleaver).
    Psk8_1000F,
    /// 8PSK1200F (punctured K=7 FEC, 16 kHz / 13 symbols).
    Psk8_1200F,
    /// PSK125 (BPSK, 125 baud, Varicode).
    Psk125,
    /// QPSK31 (31.25 baud with rate-1/2 convolutional FEC).
    Qpsk31,
    /// QPSK63 (62.5 baud with rate-1/2 convolutional FEC).
    Qpsk63,
    /// QPSK125 (125 baud with rate-1/2 convolutional FEC).
    Qpsk125,
    /// PSK250 (250 baud BPSK Varicode).
    Psk250,
    /// PSK500 (500 baud BPSK Varicode).
    Psk500,
    /// PSK1000 (1000 baud BPSK Varicode).
    Psk1000,
    /// QPSK250 (250 baud QPSK with rate-1/2 convolutional FEC).
    Qpsk250,
    /// QPSK500 (500 baud QPSK with rate-1/2 convolutional FEC).
    Qpsk500,
    /// QPSK1000 (1000 baud QPSK with rate-1/2 convolutional FEC).
    Qpsk1000,
    /// FT8 (15 s slots, 8-FSK, Costas sync, LDPC/CRC-14).
    Ft8,
    /// FT4 (7.5 s slots, 4-FSK, 4 Costas blocks, LDPC/CRC-14).
    Ft4,
    /// FT2 (3 s slots, 2-GFSK 75 baud, 144 symbols, LDPC(128,90)/CRC-13).
    Ft2,
    /// FST4-15 (15 s slots, 4-FSK 16.67 baud, LDPC(240,101)/CRC-24).
    Fst4,
    /// FST4W-120 (120 s slots, 50-bit WSPR-style beacons, LDPC(240,74)/CRC-24).
    Fst4w,
    /// Q65-15A (15 s slots, 65-tone MFSK, q-ary RA code over GF(64)).
    Q65,
    /// WSPR (120 s even-UTC-minute slots, 4-FSK, K=32 convolutional Fano FEC).
    Wspr,
    /// WSPR-15 (15-minute slots, 8x slower symbol rate).
    Wspr15,
    /// JT9 (60 s UTC-minute slots, 9-FSK, 1.736 baud, K=32 convolutional FEC).
    Jt9,
    /// JT65 (60 s UTC-minute slots, 65-tone FSK, RS(63,12) FEC).
    Jt65,
    /// JT65B (65-tone, 2x tone spacing, 2048-sample symbols).
    Jt65B,
    /// JT65C (65-tone, 4x tone spacing, 1024-sample symbols).
    Jt65C,
    /// JT4A (60 s UTC-minute slots, 4-FSK, K=32 convolutional FEC).
    Jt4,
    /// JT4B (2x tone spacing).
    Jt4B,
    /// JT4C (4x tone spacing).
    Jt4C,
    /// JT4D (9x tone spacing).
    Jt4D,
    /// JT4E (18x tone spacing).
    Jt4E,
    /// JS8Call (15 s UTC slots, 8-FSK, LDPC(174,87), CRC-12).
    Js8,
    /// MSK144 meteor-scatter pings (2000 baud CPFSK, LDPC(128,90), 13-bit CRC).
    Msk144,
    /// FSQ (33-tone incremental FSK chat mode, 1.5 baud).
    Fsq1_5,
    /// FSQ 2 baud.
    Fsq2,
    /// FSQ 3 baud (default).
    Fsq3,
    /// FSQ 4.5 baud.
    Fsq4_5,
    /// FSQ 6 baud.
    Fsq6,
    /// IFKP (Incremental Frequency Keying Plus, 33-tone 386 Hz).
    Ifkp,
    /// Frequency-calibration tone analyzer (FMT/WWV style 1000 Hz monitor).
    Fmt,
    /// Olivia MFSK (16/500 default, Walsh-Hadamard FEC, 64-symbol blocks).
    Olivia,
    /// Contestia MFSK (Olivia-compatible 32-symbol blocks, 6-bit alphabet).
    Contestia,
    /// Olivia 8 tones / 250 Hz bandwidth.
    Olivia8_250,
    /// Olivia 16 tones / 1000 Hz bandwidth.
    Olivia16_1000,
    /// Olivia 32 tones / 1000 Hz bandwidth.
    Olivia32_1000,
    /// Contestia 8 tones / 250 Hz bandwidth.
    Contestia8_250,
    /// Contestia 32 tones / 1000 Hz bandwidth.
    Contestia32_1000,
    Olivia8_500,
    Olivia32_500,
    Olivia64_500,
    Olivia64_1000,
    Olivia64_2000,
    Contestia8_500,
    Contestia32_500,
    Contestia64_500,
    Contestia64_1000,
    /// Contestia MFSK (64/2000) (64 tones, 2000 Hz bandwidth).
    Contestia64_2000,
    /// Olivia MFSK (4/125) (4 tones, 125 Hz bandwidth).
    Olivia4_125,
    /// Olivia MFSK (4/250) (4 tones, 250 Hz bandwidth).
    Olivia4_250,
    /// Olivia MFSK (4/500) (4 tones, 500 Hz bandwidth).
    Olivia4_500,
    /// Olivia MFSK (4/1000) (4 tones, 1000 Hz bandwidth).
    Olivia4_1000,
    /// Olivia MFSK (4/2000) (4 tones, 2000 Hz bandwidth).
    Olivia4_2000,
    /// Olivia MFSK (8/125) (8 tones, 125 Hz bandwidth).
    Olivia8_125,
    /// Olivia MFSK (8/1000) (8 tones, 1000 Hz bandwidth).
    Olivia8_1000,
    /// Olivia MFSK (8/2000) (8 tones, 2000 Hz bandwidth).
    Olivia8_2000,
    /// Olivia MFSK (16/500) (16 tones, 500 Hz bandwidth).
    Olivia16_500,
    /// Olivia MFSK (16/2000) (16 tones, 2000 Hz bandwidth).
    Olivia16_2000,
    /// Olivia MFSK (32/2000) (32 tones, 2000 Hz bandwidth).
    Olivia32_2000,
    /// Contestia MFSK (4/125) (4 tones, 125 Hz bandwidth).
    Contestia4_125,
    /// Contestia MFSK (4/250) (4 tones, 250 Hz bandwidth).
    Contestia4_250,
    /// Contestia MFSK (4/500) (4 tones, 500 Hz bandwidth).
    Contestia4_500,
    /// Contestia MFSK (4/1000) (4 tones, 1000 Hz bandwidth).
    Contestia4_1000,
    /// Contestia MFSK (4/2000) (4 tones, 2000 Hz bandwidth).
    Contestia4_2000,
    /// Contestia MFSK (8/125) (8 tones, 125 Hz bandwidth).
    Contestia8_125,
    /// Contestia MFSK (8/1000) (8 tones, 1000 Hz bandwidth).
    Contestia8_1000,
    /// Contestia MFSK (8/2000) (8 tones, 2000 Hz bandwidth).
    Contestia8_2000,
    /// Contestia MFSK (16/250) (16 tones, 250 Hz bandwidth).
    Contestia16_250,
    /// Contestia MFSK (16/500) (16 tones, 500 Hz bandwidth).
    Contestia16_500,
    /// Contestia MFSK (16/1000) (16 tones, 1000 Hz bandwidth).
    Contestia16_1000,
    /// Contestia MFSK (16/2000) (16 tones, 2000 Hz bandwidth).
    Contestia16_2000,
    /// Contestia MFSK (32/2000) (32 tones, 2000 Hz bandwidth).
    Contestia32_2000,
    /// MT63-1000 (64-carrier differential BPSK, short interleave).
    Mt63,
    /// MT63-500 (short interleave).
    Mt63_500,
    /// MT63-2000 (short interleave).
    Mt63_2000,
    /// MT63-500 with 64-symbol long interleave.
    Mt63_500L,
    /// MT63-1000 with 64-symbol long interleave.
    Mt63_1000L,
    /// MT63-2000 with 64-symbol long interleave.
    Mt63_2000L,
    /// Throb 1 baud two-tone keyboard mode.
    Throb1,
    /// Throb 2 baud two-tone keyboard mode.
    Throb2,
    /// Throb 4 baud two-tone keyboard mode.
    Throb4,
    /// ThrobX 1 baud two-tone keyboard mode.
    ThrobX1,
    /// ThrobX 2 baud two-tone keyboard mode.
    ThrobX2,
    /// ThrobX 4 baud two-tone keyboard mode.
    ThrobX4,
    /// MFSK4 (32 tones, 3.906 baud).
    Mfsk4,
    /// MFSK8 (32 tones, 7.8125 baud).
    Mfsk8,
    /// MFSK11 (16 tones, 10.77 baud, 11.025 kHz internal rate).
    Mfsk11,
    /// MFSK16 (16 tones, 15.625 baud, K=7 convolutional FEC, varicode).
    Mfsk16,
    /// MFSK22 (16 tones, 21.53 baud, 11.025 kHz internal rate).
    Mfsk22,
    /// MFSK31 (8 tones, 31.25 baud).
    Mfsk31,
    /// MFSK32 (16 tones, 31.25 baud).
    Mfsk32,
    /// MFSK64 (16 tones, 62.5 baud).
    Mfsk64,
    /// MFSK64L (16 tones, 62.5 baud, depth-400 long interleave).
    Mfsk64L,
    /// MFSK128 (16 tones, 125 baud, depth-20 interleaver).
    Mfsk128,
    /// MFSK128L (16 tones, 125 baud, depth-800 long interleave).
    Mfsk128L,
    /// THOR16 (18-tone incremental FSK, 15.625 baud, K=7 FEC).
    Thor16,
    /// THOR5 (18-tone IFK, 5.38 baud, 11.025 kHz internal rate).
    Thor5,
    /// THOR8 (18-tone incremental FSK, 7.8125 baud).
    Thor8,
    /// THOR4 (18-tone incremental FSK, 3.90625 baud).
    Thor4,
    /// THOR11 (18-tone IFK, 10.77 baud, 11.025 kHz internal rate).
    Thor11,
    /// THOR22 (18-tone IFK, 21.53 baud, 11.025 kHz internal rate).
    Thor22,
    /// THOR Micro (18-tone IFK, 2 baud, depth-4 interleave).
    ThorMicro,
    /// THOR25x4 (18-tone IFK, 25 baud, K=15 FEC, depth-50 interleave).
    Thor25x4,
    /// THOR50x1 (18-tone IFK, 50 baud, K=15 FEC, depth-50 interleave).
    Thor50x1,
    /// THOR50x2 (18-tone IFK, 50 baud, K=15 FEC, depth-50 interleave).
    Thor50x2,
    /// THOR100 (18-tone IFK, 100 baud, K=15 FEC, depth-50 interleave).
    Thor100,
    /// DominoEX16 (18-tone incremental FSK, 15.625 baud, varicode, no FEC).
    Dominoex16,
    /// DominoEX5 (18-tone IFK, 5.38 baud, 11.025 kHz internal rate).
    Dominoex5,
    /// DominoEX8 (18-tone incremental FSK, 7.8125 baud).
    Dominoex8,
    /// DominoEX4 (18-tone IFK, 3.906 baud).
    Dominoex4,
    /// DominoEX11 (18-tone IFK, 10.77 baud, 11.025 kHz internal rate).
    Dominoex11,
    /// DominoEX22 (18-tone IFK, 21.53 baud, 11.025 kHz).
    Dominoex22,
    /// DominoEX44 (18-tone IFK, 43.07 baud, 11.025 kHz).
    Dominoex44,
    /// DominoEX88 (18-tone IFK, 86.13 baud, 11.025 kHz).
    Dominoex88,
    /// DominoEX Micro (18-tone IFK, 2 baud, long symbols).
    DominoexMicro,
    /// ADS-B / Mode S extended squitter (1090 MHz, IQ-level PPM).
    Adsb,
    /// Feld-Hell / Hellschreiber raster image mode.
    Hell,
    /// Slow Hell (2.1875 columns/s).
    HellSlow,
    /// Feld-Hell X5 (5x column rate).
    HellX5,
    /// Feld-Hell X9 (9x column rate).
    HellX9,
    /// FSK-Hell 245 (FM keyed, 122.5 Hz bandwidth, 17.5 columns/s).
    Fskh245,
    /// FSK-Hell 105 (FM keyed, 55 Hz bandwidth, 17.5 columns/s).
    Fskh105,
    /// HELL80 (FM keyed, 300 Hz bandwidth, 35 columns/s).
    Hell80,
    /// NOAA APT satellite image mode (137 MHz FM, 2400 Hz subcarrier).
    Apt,
    /// HF weather facsimile (WEFAX / radiofax, 120 LPM, 1500/2300 Hz FM).
    WeFax,
    /// HF weather facsimile IOC 288 (60 LPM, 904 pixels/line).
    WeFax288,
    /// HF weather fax, DWD 850 Hz shift (120 LPM IOC576).
    WeFaxDwd,
    /// HF weather fax IOC288 at 120 LPM (904 px/line).
    WeFax288_120,
    /// HF weather fax IOC576 at 60 LPM (1809 px/line).
    WeFax576_60,
    /// HF weather fax IOC576 at 90 LPM (1809 px/line).
    WeFax90,
    /// HF weather fax IOC576 at 240 LPM (1809 px/line).
    WeFax240,
    /// VDL Mode 2 aviation data link (136 MHz, D8PSK, AVLC/ACARS).
    Vdl2,
    /// SSTV slow-scan television images (VIS header + mode line timings).
    Sstv,
    /// NAVTEX / SITOR-B marine text broadcasts (100 baud CCIR 476 FEC).
    Navtex,
    /// SITOR-B / AMTOR-B FEC free-text (100 baud 170 Hz FSK, CCIR 476).
    SitorB,
    /// AMTOR / SITOR-A ARQ passive monitor (100 baud CCIR 476, 450 ms cycles).
    AmtorArq,
    /// Standalone in-band signalling decoder (DTMF, CTCSS, SELCALL, DCS).
    Signalling,
    /// DCF77 77.5 kHz AM time-signal decoder (IQ envelope).
    Dcf77,
    /// WWVB 60 kHz AM time-signal decoder (IQ envelope).
    Wwvb,
    Wwv,
    /// MSF 60 kHz OOK time-signal decoder (IQ envelope).
    Msf,
    /// JJY 40/60 kHz AM time-signal decoder (IQ envelope).
    Jjy,
    /// BPC 68.5 kHz AM time-signal decoder (IQ envelope).
    Bpc,
    /// LoRa CSS (chirp spread spectrum) packet decoder (IQ, explicit header).
    Lora,
    /// DAB Mode I ensemble/FIC decoder (2.048 MS/s complex baseband).
    Dab,
    /// DVB-T 8 MHz multiplex decoder (MPEG-TS, multiscreen programs/audio).
    Dvbt,
    /// DVB-T2 8 MHz multiplex decoder (MPEG-TS, multiscreen programs/audio).
    Dvbt2,
    /// TETRA downlink synchronization burst / BSCH decoder (25 kHz IQ).
    Tetra,
    /// VOR analogue navigation radial decoder (25 kHz IQ).
    Vor,
    /// ILS localizer analogue deviation decoder (25 kHz IQ).
    IlsLoc,
    /// ILS glide-slope analogue deviation decoder (25 kHz IQ).
    IlsGs,
    /// ILS marker-beacon (75 MHz) analogue tone decoder (25 kHz IQ).
    Marker,
    /// FreeDV 1600 (FDMDV 16-carrier DQPSK + Codec 2 1300 + Golay/varicode).
    FreeDv,
    FreeDv700C,
    FreeDv700D,
    /// FSK441 meteor-scatter 4-tone CPFSK text mode.
    Fsk441,
    /// PACTOR-1 FSK monitor (connect/control/data packets).
    Pactor,
    /// 433 MHz ISM-band sensors (weather stations, TPMS, energy monitors).
    /// Decoded from a 250 kHz complex-baseband channel; OOK is recovered from
    /// the envelope and FSK from the instantaneous frequency.
    Ism,
    /// Digital voice and data: DMR, P25 Phase 1, NXDN, D-STAR, Fusion, M17.
    /// All six share a 4800-symbol/s physical layer and are distinguished by
    /// their sync words, so one channel decodes whichever is on frequency.
    DigitalVoice,
}

impl DecodeMode {
    /// Every mode in menu order.
    pub fn all() -> [Self; 241] {
        [
            Self::Aprs1200,
            Self::Ax25_1200,
            Self::Packet9600,
            Self::Ax25_300,
            Self::Nfm,
            Self::Am,
            Self::Usb,
            Self::Lsb,
            Self::Dsb,
            Self::Wfm,
            Self::Pocsag,
            Self::Flex,
            Self::Ermes,
            Self::Acars,
            Self::Same,
            Self::Ais,
            Self::Dsc,
            Self::Mpt1327,
            Self::Mdc1200,
            Self::Cw,
            Self::Qrss,
            Self::Qrss10,
            Self::Rtty,
            Self::Rtty50,
            Self::Rtty75,
            Self::Rtty100,
            Self::Ascii,
            Self::Ascii300,
            Self::Psk31,
            Self::Psk63,
            Self::Psk63F,
            Self::Psk125R,
            Self::Psk250R,
            Self::Psk500R,
            Self::Psk1000R,
            Self::Psk4x63R,
            Self::Psk5x63R,
            Self::Psk10x63R,
            Self::Psk4x125R,
            Self::Psk5x125R,
            Self::Psk10x125R,
            Self::Psk2x250R,
            Self::Psk3x250R,
            Self::Psk5x250R,
            Self::Psk2x500R,
            Self::Psk3x500R,
            Self::Psk2x800R,
            Self::Psk20x63R,
            Self::Psk12x125R,
            Self::Psk2x1000R,
            Self::Psk32x63R,
            Self::Psk16x125R,
            Self::Psk7x250R,
            Self::Psk4x500R,
            Self::Psk12x125,
            Self::Psk4x500,
            Self::Psk2x1000,
            Self::Psk6x250,
            Self::Psk6x250R,
            Self::Psk2x500,
            Self::Psk2x800,
            Self::Ofdm2000,
            Self::Ofdm3500,
            Self::Ofdm500F,
            Self::Ofdm750F,
            Self::Ofdm2000F,
            Self::Psk8_125,
            Self::Psk8_250,
            Self::Psk8_500,
            Self::Psk8_1000,
            Self::Psk8_125F,
            Self::Psk8_125FL,
            Self::Psk8_250F,
            Self::Psk8_250FL,
            Self::Psk8_500F,
            Self::Psk8_1000F,
            Self::Psk8_1200F,
            Self::Psk125,
            Self::Qpsk31,
            Self::Qpsk63,
            Self::Qpsk125,
            Self::Psk250,
            Self::Psk500,
            Self::Psk1000,
            Self::Qpsk250,
            Self::Qpsk500,
            Self::Qpsk1000,
            Self::Ft8,
            Self::Ft4,
            Self::Ft2,
            Self::Fst4,
            Self::Fst4w,
            Self::Q65,
            Self::Wspr,
            Self::Wspr15,
            Self::Jt9,
            Self::Jt65,
            Self::Jt65B,
            Self::Jt65C,
            Self::Jt4,
            Self::Jt4B,
            Self::Jt4C,
            Self::Jt4D,
            Self::Jt4E,
            Self::Js8,
            Self::Msk144,
            Self::Fsq1_5,
            Self::Fsq2,
            Self::Fsq3,
            Self::Fsq4_5,
            Self::Fsq6,
            Self::Ifkp,
            Self::Fmt,
            Self::Olivia,
            Self::Contestia,
            Self::Olivia8_250,
            Self::Olivia16_1000,
            Self::Olivia32_1000,
            Self::Contestia8_250,
            Self::Contestia32_1000,
            Self::Olivia8_500,
            Self::Olivia32_500,
            Self::Olivia64_500,
            Self::Olivia64_1000,
            Self::Olivia64_2000,
            Self::Contestia8_500,
            Self::Contestia32_500,
            Self::Contestia64_500,
            Self::Contestia64_1000,
            Self::Contestia64_2000,
            Self::Olivia4_125,
            Self::Olivia4_250,
            Self::Olivia4_500,
            Self::Olivia4_1000,
            Self::Olivia4_2000,
            Self::Olivia8_125,
            Self::Olivia8_1000,
            Self::Olivia8_2000,
            Self::Olivia16_500,
            Self::Olivia16_2000,
            Self::Olivia32_2000,
            Self::Contestia4_125,
            Self::Contestia4_250,
            Self::Contestia4_500,
            Self::Contestia4_1000,
            Self::Contestia4_2000,
            Self::Contestia8_125,
            Self::Contestia8_1000,
            Self::Contestia8_2000,
            Self::Contestia16_250,
            Self::Contestia16_500,
            Self::Contestia16_1000,
            Self::Contestia16_2000,
            Self::Contestia32_2000,
            Self::Mt63,
            Self::Mt63_500,
            Self::Mt63_2000,
            Self::Mt63_500L,
            Self::Mt63_1000L,
            Self::Mt63_2000L,
            Self::Throb1,
            Self::Throb2,
            Self::Throb4,
            Self::ThrobX1,
            Self::ThrobX2,
            Self::ThrobX4,
            Self::Mfsk4,
            Self::Mfsk8,
            Self::Mfsk11,
            Self::Mfsk16,
            Self::Mfsk22,
            Self::Mfsk31,
            Self::Mfsk32,
            Self::Mfsk64,
            Self::Mfsk64L,
            Self::Mfsk128,
            Self::Mfsk128L,
            Self::Thor16,
            Self::Thor5,
            Self::Thor8,
            Self::Thor4,
            Self::Thor11,
            Self::Thor22,
            Self::ThorMicro,
            Self::Thor25x4,
            Self::Thor50x1,
            Self::Thor50x2,
            Self::Thor100,
            Self::Dominoex16,
            Self::Dominoex5,
            Self::Dominoex8,
            Self::Dominoex4,
            Self::Dominoex11,
            Self::Dominoex22,
            Self::Dominoex44,
            Self::Dominoex88,
            Self::DominoexMicro,
            Self::Adsb,
            Self::Hell,
            Self::HellSlow,
            Self::HellX5,
            Self::HellX9,
            Self::Fskh245,
            Self::Fskh105,
            Self::Hell80,
            Self::Apt,
            Self::WeFax,
            Self::WeFax288,
            Self::WeFaxDwd,
            Self::WeFax288_120,
            Self::WeFax576_60,
            Self::WeFax90,
            Self::WeFax240,
            Self::Vdl2,
            Self::Sstv,
            Self::Navtex,
            Self::SitorB,
            Self::AmtorArq,
            Self::Signalling,
            Self::Dcf77,
            Self::Wwvb,
            Self::Wwv,
            Self::Msf,
            Self::Jjy,
            Self::Bpc,
            Self::Lora,
            Self::Dab,
            Self::Dvbt,
            Self::Dvbt2,
            Self::Tetra,
            Self::Vor,
            Self::IlsLoc,
            Self::IlsGs,
            Self::Marker,
            Self::FreeDv,
            Self::FreeDv700C,
            Self::FreeDv700D,
            Self::Fsk441,
            Self::Pactor,
            Self::Ism,
            Self::DigitalVoice,
        ]
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Aprs1200 => "APRS 1200 AFSK",
            Self::Ax25_1200 => "AX.25 1200 AFSK",
            Self::Packet9600 => "AX.25 9600 G3RUH",
            Self::Ax25_300 => "AX.25 300 AFSK (HF)",
            Self::Nfm => "NFM voice",
            Self::Am => "AM voice",
            Self::Usb => "USB (upper sideband)",
            Self::Lsb => "LSB (lower sideband)",
            Self::Dsb => "DSB (double sideband)",
            Self::Wfm => "WFM broadcast (stereo/RDS)",
            Self::Pocsag => "POCSAG pager",
            Self::Flex => "FLEX pager",
            Self::Ermes => "ERMES pager (6250 bit/s 4-FSK)",
            Self::Acars => "ACARS (AM-MSK)",
            Self::Same => "SAME weather alert",
            Self::Ais => "AIS (marine)",
            Self::Dsc => "DSC (marine ch 70)",
            Self::Mpt1327 => "MPT1327 trunked control",
            Self::Mdc1200 => "MDC-1200 signalling",
            Self::Cw => "CW (Morse)",
            Self::Qrss => "QRSS3 slow CW (0.4 WPM)",
            Self::Qrss10 => "QRSS10 slow CW (0.12 WPM)",
            Self::Rtty => "RTTY (ITA2)",
            Self::Rtty50 => "RTTY 50 baud",
            Self::Rtty75 => "RTTY 75 baud",
            Self::Rtty100 => "RTTY 100 baud",
            Self::Ascii => "ASCII 7-bit (110 baud)",
            Self::Ascii300 => "ASCII 7-bit (300 baud)",
            Self::Psk31 => "PSK31 (BPSK)",
            Self::Psk63 => "PSK63 (BPSK)",
            Self::Psk63F => "PSK63F (BPSK + FEC)",
            Self::Psk125R => "PSK125R (BPSK + FEC)",
            Self::Psk250R => "PSK250R (BPSK + FEC)",
            Self::Psk500R => "PSK500R (BPSK + FEC)",
            Self::Psk1000R => "PSK1000R (BPSK + FEC)",
            Self::Psk4x63R => "4X-PSK63R",
            Self::Psk5x63R => "5X-PSK63R",
            Self::Psk10x63R => "10X-PSK63R",
            Self::Psk4x125R => "4X-PSK125R",
            Self::Psk5x125R => "5X-PSK125R",
            Self::Psk10x125R => "10X-PSK125R",
            Self::Psk2x250R => "2X-PSK250R",
            Self::Psk3x250R => "3X-PSK250R",
            Self::Psk5x250R => "5X-PSK250R",
            Self::Psk2x500R => "2X-PSK500R",
            Self::Psk3x500R => "3X-PSK500R",
            Self::Psk2x800R => "2X-PSK800R",
            Self::Psk6x250 => "6X-PSK250 (1500 bit/s)",
            Self::Psk6x250R => "6X-PSK250R (1500 bit/s FEC)",
            Self::Psk20x63R => "20X-PSK63R (20 carriers + FEC)",
            Self::Psk12x125R => "12X-PSK125R (12 carriers + FEC)",
            Self::Psk2x1000R => "2X-PSK1000R (2 carriers + FEC)",
            Self::Psk32x63R => "32X-PSK63R (32 carriers + FEC)",
            Self::Psk16x125R => "16X-PSK125R (16 carriers + FEC)",
            Self::Psk7x250R => "7X-PSK250R (7 carriers + FEC)",
            Self::Psk4x500R => "4X-PSK500R (4 carriers + FEC)",
            Self::Psk12x125 => "12X-PSK125 (12 carriers, 1500 bit/s)",
            Self::Psk4x500 => "4X-PSK500 (4 carriers, 2000 bit/s)",
            Self::Psk2x1000 => "2X-PSK1000 (2 carriers, 2000 bit/s)",
            Self::Psk2x500 => "2X-PSK500 (1000 bit/s)",
            Self::Psk2x800 => "2X-PSK800 (1600 bit/s)",
            Self::Ofdm2000 => "OFDM2000 (4x 8PSK, 3000 bit/s)",
            Self::Ofdm3500 => "OFDM3500 (7x 8PSK, 5250 bit/s)",
            Self::Ofdm500F => "OFDM500F (4x xPSK, K=15 FEC)",
            Self::Ofdm750F => "OFDM750F (3x 8PSK, K=13 FEC)",
            Self::Ofdm2000F => "OFDM2000F (8x 8PSK, punctured K=11 FEC)",
            Self::Psk8_125 => "8PSK125 (375 bit/s)",
            Self::Psk8_250 => "8PSK250 (750 bit/s)",
            Self::Psk8_500 => "8PSK500 (1500 bit/s)",
            Self::Psk8_1000 => "8PSK1000 (3000 bit/s)",
            Self::Psk8_125F => "8PSK125F (250 bit/s FEC)",
            Self::Psk8_125FL => "8PSK125FL (250 bit/s K=13 FEC)",
            Self::Psk8_250F => "8PSK250F (500 bit/s FEC)",
            Self::Psk8_250FL => "8PSK250FL (500 bit/s K=13 FEC)",
            Self::Psk8_500F => "8PSK500F (1000 bit/s FEC)",
            Self::Psk8_1000F => "8PSK1000F (2000 bit/s FEC)",
            Self::Psk8_1200F => "8PSK1200F (2400 bit/s FEC)",
            Self::Psk125 => "PSK125 (BPSK)",
            Self::Qpsk31 => "QPSK31 (FEC)",
            Self::Qpsk63 => "QPSK63 (FEC)",
            Self::Qpsk125 => "QPSK125 (FEC)",
            Self::Psk250 => "PSK250 (BPSK)",
            Self::Psk500 => "PSK500 (BPSK)",
            Self::Psk1000 => "PSK1000 (BPSK)",
            Self::Qpsk250 => "QPSK250 (FEC)",
            Self::Qpsk500 => "QPSK500 (FEC)",
            Self::Qpsk1000 => "QPSK1000 (FEC)",
            Self::Ft8 => "FT8 (15 s slots)",
            Self::Ft4 => "FT4 (7.5 s slots)",
            Self::Ft2 => "FT2 (3 s slots)",
            Self::Fst4 => "FST4-15 (15 s slots)",
            Self::Fst4w => "FST4W-120 (120 s slots)",
            Self::Q65 => "Q65-15A (15 s slots)",
            Self::Wspr => "WSPR (2 min slots)",
            Self::Wspr15 => "WSPR-15 (15 min slots)",
            Self::Jt9 => "JT9 (60 s slots)",
            Self::Jt65 => "JT65 (60 s slots)",
            Self::Jt65B => "JT65B (60 s slots)",
            Self::Jt65C => "JT65C (60 s slots)",
            Self::Jt4 => "JT4A (60 s slots)",
            Self::Jt4B => "JT4B (60 s slots)",
            Self::Jt4C => "JT4C (60 s slots)",
            Self::Jt4D => "JT4D (60 s slots)",
            Self::Jt4E => "JT4E (60 s slots)",
            Self::Js8 => "JS8Call (15 s slots)",
            Self::Msk144 => "MSK144 (meteor scatter)",
            Self::Fsq1_5 => "FSQ-1.5",
            Self::Fsq2 => "FSQ-2",
            Self::Fsq3 => "FSQ-3",
            Self::Fsq4_5 => "FSQ-4.5",
            Self::Fsq6 => "FSQ-6",
            Self::Ifkp => "IFKP (Incremental FSK Plus)",
            Self::Fmt => "FMT frequency calibration",
            Self::Olivia => "Olivia MFSK (16/500)",
            Self::Contestia => "Contestia MFSK (16/500)",
            Self::Olivia8_250 => "Olivia MFSK (8/250)",
            Self::Olivia16_1000 => "Olivia MFSK (16/1000)",
            Self::Olivia32_1000 => "Olivia MFSK (32/1000)",
            Self::Contestia8_250 => "Contestia MFSK (8/250)",
            Self::Contestia32_1000 => "Contestia MFSK (32/1000)",
            Self::Olivia8_500 => "Olivia MFSK (8/500)",
            Self::Olivia32_500 => "Olivia MFSK (32/500)",
            Self::Olivia64_500 => "Olivia MFSK (64/500)",
            Self::Olivia64_1000 => "Olivia MFSK (64/1000)",
            Self::Olivia64_2000 => "Olivia MFSK (64/2000)",
            Self::Contestia8_500 => "Contestia MFSK (8/500)",
            Self::Contestia32_500 => "Contestia MFSK (32/500)",
            Self::Contestia64_500 => "Contestia MFSK (64/500)",
            Self::Contestia64_1000 => "Contestia MFSK (64/1000)",
            Self::Contestia64_2000 => "Contestia MFSK (64/2000)",
            Self::Olivia4_125 => "Olivia MFSK (4/125)",
            Self::Olivia4_250 => "Olivia MFSK (4/250)",
            Self::Olivia4_500 => "Olivia MFSK (4/500)",
            Self::Olivia4_1000 => "Olivia MFSK (4/1000)",
            Self::Olivia4_2000 => "Olivia MFSK (4/2000)",
            Self::Olivia8_125 => "Olivia MFSK (8/125)",
            Self::Olivia8_1000 => "Olivia MFSK (8/1000)",
            Self::Olivia8_2000 => "Olivia MFSK (8/2000)",
            Self::Olivia16_500 => "Olivia MFSK (16/500)",
            Self::Olivia16_2000 => "Olivia MFSK (16/2000)",
            Self::Olivia32_2000 => "Olivia MFSK (32/2000)",
            Self::Contestia4_125 => "Contestia MFSK (4/125)",
            Self::Contestia4_250 => "Contestia MFSK (4/250)",
            Self::Contestia4_500 => "Contestia MFSK (4/500)",
            Self::Contestia4_1000 => "Contestia MFSK (4/1000)",
            Self::Contestia4_2000 => "Contestia MFSK (4/2000)",
            Self::Contestia8_125 => "Contestia MFSK (8/125)",
            Self::Contestia8_1000 => "Contestia MFSK (8/1000)",
            Self::Contestia8_2000 => "Contestia MFSK (8/2000)",
            Self::Contestia16_250 => "Contestia MFSK (16/250)",
            Self::Contestia16_500 => "Contestia MFSK (16/500)",
            Self::Contestia16_1000 => "Contestia MFSK (16/1000)",
            Self::Contestia16_2000 => "Contestia MFSK (16/2000)",
            Self::Contestia32_2000 => "Contestia MFSK (32/2000)",
            Self::Mt63 => "MT63-1000",
            Self::Mt63_500 => "MT63-500",
            Self::Mt63_2000 => "MT63-2000",
            Self::Mt63_500L => "MT63-500L",
            Self::Mt63_1000L => "MT63-1000L",
            Self::Mt63_2000L => "MT63-2000L",
            Self::Throb1 => "Throb 1 baud",
            Self::Throb2 => "Throb 2 baud",
            Self::Throb4 => "Throb 4 baud",
            Self::ThrobX1 => "ThrobX 1 baud",
            Self::ThrobX2 => "ThrobX 2 baud",
            Self::ThrobX4 => "ThrobX 4 baud",
            Self::Mfsk4 => "MFSK4 (32-tone)",
            Self::Mfsk8 => "MFSK8 (32-tone)",
            Self::Mfsk11 => "MFSK11 (16-tone)",
            Self::Mfsk16 => "MFSK16 (16-tone)",
            Self::Mfsk22 => "MFSK22 (16-tone)",
            Self::Mfsk31 => "MFSK31 (8-tone)",
            Self::Mfsk32 => "MFSK32 (16-tone)",
            Self::Mfsk64 => "MFSK64 (16-tone)",
            Self::Mfsk64L => "MFSK64L (long interleave)",
            Self::Mfsk128 => "MFSK128 (16-tone)",
            Self::Mfsk128L => "MFSK128L (long interleave)",
            Self::Thor16 => "THOR16 (18-tone IFK)",
            Self::Thor5 => "THOR5 (18-tone IFK)",
            Self::Thor8 => "THOR8 (18-tone IFK)",
            Self::Thor4 => "THOR4 (18-tone IFK)",
            Self::Thor11 => "THOR11 (18-tone IFK)",
            Self::Thor22 => "THOR22 (18-tone IFK)",
            Self::ThorMicro => "THOR Micro (18-tone IFK)",
            Self::Thor25x4 => "THOR25x4 (18-tone IFK)",
            Self::Thor50x1 => "THOR50x1 (18-tone IFK)",
            Self::Thor50x2 => "THOR50x2 (18-tone IFK)",
            Self::Thor100 => "THOR100 (18-tone IFK)",
            Self::Dominoex16 => "DominoEX16 (18-tone IFK)",
            Self::Dominoex5 => "DominoEX5 (18-tone IFK)",
            Self::Dominoex8 => "DominoEX8 (18-tone IFK)",
            Self::Dominoex4 => "DominoEX4 (18-tone IFK)",
            Self::Dominoex11 => "DominoEX11 (18-tone IFK)",
            Self::Dominoex22 => "DominoEX22 (18-tone IFK)",
            Self::Dominoex44 => "DominoEX44 (18-tone IFK)",
            Self::Dominoex88 => "DominoEX88 (18-tone IFK)",
            Self::DominoexMicro => "DominoEX Micro (18-tone IFK)",
            Self::Adsb => "ADS-B (1090 MHz)",
            Self::Hell => "Hellschreiber (Feld-Hell)",
            Self::HellSlow => "Hellschreiber (Slow Hell)",
            Self::HellX5 => "Hellschreiber (Feld-Hell X5)",
            Self::HellX9 => "Hellschreiber (Feld-Hell X9)",
            Self::Fskh245 => "Hellschreiber (FSK-Hell 245)",
            Self::Fskh105 => "Hellschreiber (FSK-Hell 105)",
            Self::Hell80 => "Hellschreiber (HELL80)",
            Self::Apt => "NOAA APT satellite",
            Self::WeFax => "HF weather fax (WEFAX)",
            Self::WeFax288 => "HF weather fax (WEFAX IOC288)",
            Self::WeFaxDwd => "HF weather fax (WEFAX DWD 850 Hz)",
            Self::WeFax288_120 => "HF weather fax (WEFAX IOC288 120 LPM)",
            Self::WeFax576_60 => "HF weather fax (WEFAX IOC576 60 LPM)",
            Self::WeFax90 => "HF weather fax (WEFAX IOC576 90 LPM)",
            Self::WeFax240 => "HF weather fax (WEFAX IOC576 240 LPM)",
            Self::Vdl2 => "VDL2 (136 MHz)",
            Self::Sstv => "SSTV image",
            Self::Navtex => "NAVTEX (marine text)",
            Self::SitorB => "SITOR-B / AMTOR-B (FEC text)",
            Self::AmtorArq => "AMTOR / SITOR-A ARQ (monitor)",
            Self::Signalling => "In-band signalling (DTMF/CTCSS/SELCALL/DCS)",
            Self::Dcf77 => "DCF77 time signal (77.5 kHz AM)",
            Self::Wwvb => "WWVB time signal (60 kHz AM)",
            Self::Wwv => "WWV/WWVH time signal (HF AM)",
            Self::Msf => "MSF time signal (60 kHz OOK)",
            Self::Jjy => "JJY time signal (40/60 kHz AM)",
            Self::Bpc => "BPC time signal (68.5 kHz AM)",
            Self::Lora => "LoRa CSS (125 kHz)",
            Self::Dab => "DAB Mode I (ensemble/FIC)",
            Self::Dvbt => "DVB-T (8 MHz multiplex / multiscreen)",
            Self::Dvbt2 => "DVB-T2 (8 MHz multiplex / multiscreen)",
            Self::Tetra => "TETRA downlink bursts (BSCH/SCH)",
            Self::Vor => "VOR navigation (analog)",
            Self::IlsLoc => "ILS localizer (analog)",
            Self::IlsGs => "ILS glide slope (analog)",
            Self::Marker => "ILS marker beacon (analog)",
            Self::FreeDv => "FreeDV 1600 (FDMDV)",
            Self::FreeDv700C => "FreeDV 700C (COHPSK)",
            Self::FreeDv700D => "FreeDV 700D (OFDM+LDPC)",
            Self::Fsk441 => "FSK441 meteor scatter",
            Self::Pactor => "PACTOR-1 monitor (FSK)",
            Self::Ism => "ISM sensors (433/864/868/870 FSK + Silver Spring mesh)",
            Self::DigitalVoice => "Digital voice (auto)",
        }
    }

    /// Compact label for tight UI spots such as spectrum channel markers.
    pub fn short_label(self) -> &'static str {
        match self {
            Self::Aprs1200 => "APRS",
            Self::Ax25_1200 => "AX25",
            Self::Packet9600 => "9600",
            Self::Ax25_300 => "300",
            Self::Nfm => "NFM",
            Self::Am => "AM",
            Self::Usb => "USB",
            Self::Lsb => "LSB",
            Self::Dsb => "DSB",
            Self::Wfm => "WFM",
            Self::Pocsag => "POCSAG",
            Self::Flex => "FLEX",
            Self::Ermes => "ERMES",
            Self::Acars => "ACARS",
            Self::Same => "SAME",
            Self::Ais => "AIS",
            Self::Dsc => "DSC",
            Self::Mpt1327 => "MPT",
            Self::Mdc1200 => "MDC",
            Self::Cw => "CW",
            Self::Qrss => "QRSS3",
            Self::Qrss10 => "QRSS10",
            Self::Rtty => "RTTY",
            Self::Rtty50 => "RTTY50",
            Self::Rtty75 => "RTTY75",
            Self::Rtty100 => "RTTY100",
            Self::Ascii => "ASCII",
            Self::Ascii300 => "ASCII300",
            Self::Psk31 => "PSK31",
            Self::Psk63 => "PSK63",
            Self::Psk63F => "PSK63F",
            Self::Psk125R => "PSK125R",
            Self::Psk250R => "PSK250R",
            Self::Psk500R => "PSK500R",
            Self::Psk1000R => "PSK1000R",
            Self::Psk4x63R => "4XPSK63R",
            Self::Psk5x63R => "5XPSK63R",
            Self::Psk10x63R => "10XPSK63R",
            Self::Psk4x125R => "4XPSK125R",
            Self::Psk5x125R => "5XPSK125R",
            Self::Psk10x125R => "10XPSK125R",
            Self::Psk2x250R => "2XPSK250R",
            Self::Psk3x250R => "3XPSK250R",
            Self::Psk5x250R => "5XPSK250R",
            Self::Psk2x500R => "2XPSK500R",
            Self::Psk3x500R => "3XPSK500R",
            Self::Psk2x800R => "2XPSK800R",
            Self::Psk20x63R => "20XPSK63R",
            Self::Psk12x125R => "12XPSK125R",
            Self::Psk2x1000R => "2XPSK1000R",
            Self::Psk32x63R => "32XPSK63R",
            Self::Psk16x125R => "16XPSK125R",
            Self::Psk7x250R => "7XPSK250R",
            Self::Psk4x500R => "4XPSK500R",
            Self::Psk12x125 => "12XPSK125",
            Self::Psk4x500 => "4XPSK500",
            Self::Psk2x1000 => "2XPSK1000",
            Self::Psk6x250 => "6XPSK250",
            Self::Psk6x250R => "6XPSK250R",
            Self::Psk2x500 => "2XPSK500",
            Self::Psk2x800 => "2XPSK800",
            Self::Ofdm2000 => "OFDM2000",
            Self::Ofdm3500 => "OFDM3500",
            Self::Ofdm500F => "OFDM500F",
            Self::Ofdm750F => "OFDM750F",
            Self::Ofdm2000F => "OFDM2000F",
            Self::Psk8_125 => "8PSK125",
            Self::Psk8_250 => "8PSK250",
            Self::Psk8_500 => "8PSK500",
            Self::Psk8_1000 => "8PSK1000",
            Self::Psk8_125F => "8PSK125F",
            Self::Psk8_125FL => "8PSK125FL",
            Self::Psk8_250F => "8PSK250F",
            Self::Psk8_250FL => "8PSK250FL",
            Self::Psk8_500F => "8PSK500F",
            Self::Psk8_1000F => "8PSK1000F",
            Self::Psk8_1200F => "8PSK1200F",
            Self::Psk125 => "PSK125",
            Self::Qpsk31 => "QPSK31",
            Self::Qpsk63 => "QPSK63",
            Self::Qpsk125 => "QPSK125",
            Self::Psk250 => "PSK250",
            Self::Psk500 => "PSK500",
            Self::Psk1000 => "PSK1000",
            Self::Qpsk250 => "QPSK250",
            Self::Qpsk500 => "QPSK500",
            Self::Qpsk1000 => "QPSK1000",
            Self::Ft8 => "FT8",
            Self::Ft4 => "FT4",
            Self::Ft2 => "FT2",
            Self::Fst4 => "FST4",
            Self::Fst4w => "FST4W",
            Self::Q65 => "Q65",
            Self::Wspr => "WSPR",
            Self::Wspr15 => "WSPR15",
            Self::Jt9 => "JT9",
            Self::Jt65 => "JT65",
            Self::Jt65B => "JT65B",
            Self::Jt65C => "JT65C",
            Self::Jt4 => "JT4A",
            Self::Jt4B => "JT4B",
            Self::Jt4C => "JT4C",
            Self::Jt4D => "JT4D",
            Self::Jt4E => "JT4E",
            Self::Js8 => "JS8",
            Self::Msk144 => "MSK144",
            Self::Fsq1_5 => "FSQ1.5",
            Self::Fsq2 => "FSQ2",
            Self::Fsq3 => "FSQ3",
            Self::Fsq4_5 => "FSQ4.5",
            Self::Fsq6 => "FSQ6",
            Self::Ifkp => "IFKP",
            Self::Fmt => "FMT",
            Self::Olivia => "OLIVIA",
            Self::Contestia => "CONTESTIA",
            Self::Olivia8_250 => "OLIVIA8/250",
            Self::Olivia16_1000 => "OLIVIA16/1000",
            Self::Olivia32_1000 => "OLIVIA32/1000",
            Self::Contestia8_250 => "CONTESTIA8/250",
            Self::Contestia32_1000 => "CONTESTIA32/1000",
            Self::Olivia8_500 => "OLIVIA8/500",
            Self::Olivia32_500 => "OLIVIA32/500",
            Self::Olivia64_500 => "OLIVIA64/500",
            Self::Olivia64_1000 => "OLIVIA64/1000",
            Self::Olivia64_2000 => "OLIVIA64/2000",
            Self::Contestia8_500 => "CONTESTIA8/500",
            Self::Contestia32_500 => "CONTESTIA32/500",
            Self::Contestia64_500 => "CONTESTIA64/500",
            Self::Contestia64_1000 => "CONTESTIA64/1000",
            Self::Contestia64_2000 => "CONTESTIA64/2000",
            Self::Olivia4_125 => "OLIVIA4/125",
            Self::Olivia4_250 => "OLIVIA4/250",
            Self::Olivia4_500 => "OLIVIA4/500",
            Self::Olivia4_1000 => "OLIVIA4/1000",
            Self::Olivia4_2000 => "OLIVIA4/2000",
            Self::Olivia8_125 => "OLIVIA8/125",
            Self::Olivia8_1000 => "OLIVIA8/1000",
            Self::Olivia8_2000 => "OLIVIA8/2000",
            Self::Olivia16_500 => "OLIVIA16/500",
            Self::Olivia16_2000 => "OLIVIA16/2000",
            Self::Olivia32_2000 => "OLIVIA32/2000",
            Self::Contestia4_125 => "CONTESTIA4/125",
            Self::Contestia4_250 => "CONTESTIA4/250",
            Self::Contestia4_500 => "CONTESTIA4/500",
            Self::Contestia4_1000 => "CONTESTIA4/1000",
            Self::Contestia4_2000 => "CONTESTIA4/2000",
            Self::Contestia8_125 => "CONTESTIA8/125",
            Self::Contestia8_1000 => "CONTESTIA8/1000",
            Self::Contestia8_2000 => "CONTESTIA8/2000",
            Self::Contestia16_250 => "CONTESTIA16/250",
            Self::Contestia16_500 => "CONTESTIA16/500",
            Self::Contestia16_1000 => "CONTESTIA16/1000",
            Self::Contestia16_2000 => "CONTESTIA16/2000",
            Self::Contestia32_2000 => "CONTESTIA32/2000",
            Self::Mt63 => "MT63",
            Self::Mt63_500 => "MT63-500",
            Self::Mt63_2000 => "MT63-2000",
            Self::Mt63_500L => "MT63-500L",
            Self::Mt63_1000L => "MT63-1000L",
            Self::Mt63_2000L => "MT63-2000L",
            Self::Throb1 => "THROB1",
            Self::Throb2 => "THROB2",
            Self::Throb4 => "THROB4",
            Self::ThrobX1 => "THROBX1",
            Self::ThrobX2 => "THROBX2",
            Self::ThrobX4 => "THROBX4",
            Self::Mfsk4 => "MFSK4",
            Self::Mfsk8 => "MFSK8",
            Self::Mfsk11 => "MFSK11",
            Self::Mfsk16 => "MFSK16",
            Self::Mfsk22 => "MFSK22",
            Self::Mfsk31 => "MFSK31",
            Self::Mfsk32 => "MFSK32",
            Self::Mfsk64 => "MFSK64",
            Self::Mfsk64L => "MFSK64L",
            Self::Mfsk128 => "MFSK128",
            Self::Mfsk128L => "MFSK128L",
            Self::Thor16 => "THOR16",
            Self::Thor5 => "THOR5",
            Self::Thor8 => "THOR8",
            Self::Thor4 => "THOR4",
            Self::Thor11 => "THOR11",
            Self::Thor22 => "THOR22",
            Self::ThorMicro => "THORMICRO",
            Self::Thor25x4 => "THOR25x4",
            Self::Thor50x1 => "THOR50x1",
            Self::Thor50x2 => "THOR50x2",
            Self::Thor100 => "THOR100",
            Self::Dominoex16 => "DOMINOEX16",
            Self::Dominoex5 => "DOMINOEX5",
            Self::Dominoex8 => "DOMINOEX8",
            Self::Dominoex4 => "DOMINOEX4",
            Self::Dominoex11 => "DOMINOEX11",
            Self::Dominoex22 => "DOMINOEX22",
            Self::Dominoex44 => "DOMINOEX44",
            Self::Dominoex88 => "DOMINOEX88",
            Self::DominoexMicro => "DOMINOMICRO",
            Self::Adsb => "ADS-B",
            Self::Hell => "HELL",
            Self::HellSlow => "HELLSLOW",
            Self::HellX5 => "HELLX5",
            Self::HellX9 => "HELLX9",
            Self::Fskh245 => "FSKH245",
            Self::Fskh105 => "FSKH105",
            Self::Hell80 => "HELL80",
            Self::Apt => "APT",
            Self::WeFax => "WEFAX",
            Self::WeFax288 => "WEFAX288",
            Self::WeFaxDwd => "WEFAX-DWD",
            Self::WeFax288_120 => "WEFAX288/120",
            Self::WeFax576_60 => "WEFAX576/60",
            Self::WeFax90 => "WEFAX90",
            Self::WeFax240 => "WEFAX240",
            Self::Vdl2 => "VDL2",
            Self::Sstv => "SSTV",
            Self::Navtex => "NAVTEX",
            Self::SitorB => "SITOR-B",
            Self::AmtorArq => "AMTOR-ARQ",
            Self::Signalling => "SIG",
            Self::Dcf77 => "DCF77",
            Self::Wwvb => "WWVB",
            Self::Wwv => "WWV",
            Self::Msf => "MSF",
            Self::Jjy => "JJY",
            Self::Bpc => "BPC",
            Self::Lora => "LORA",
            Self::Dab => "DAB",
            Self::Dvbt => "DVBT",
            Self::Dvbt2 => "DVBT2",
            Self::Tetra => "TETRA",
            Self::Vor => "VOR",
            Self::IlsLoc => "ILS-LOC",
            Self::IlsGs => "ILS-GS",
            Self::Marker => "MARKER",
            Self::FreeDv => "FREEDV",
            Self::FreeDv700C => "FD700C",
            Self::FreeDv700D => "FD700D",
            Self::Fsk441 => "FSK441",
            Self::Pactor => "PACTOR",
            Self::Ism => "ISM",
            Self::DigitalVoice => "DV",
        }
    }

    /// IQ-level modes use the raw complex baseband decoder path.
    pub fn uses_iq(self) -> bool {
        matches!(
            self,
            Self::Adsb
                | Self::Vdl2
                | Self::Dcf77
                | Self::Wwvb
                | Self::Wwv
                | Self::Msf
                | Self::Jjy
                | Self::Bpc
                | Self::Lora
                | Self::Dab
                | Self::Dvbt
                | Self::Dvbt2
                | Self::Tetra
                | Self::Vor
                | Self::IlsLoc
                | Self::IlsGs
                | Self::Marker
                | Self::Ism
        )
    }

    /// Analogue modes produce monitor audio but no decoded packets.
    pub fn is_analog(self) -> bool {
        matches!(
            self,
            Self::Nfm | Self::Am | Self::Usb | Self::Lsb | Self::Dsb | Self::Wfm
        )
    }

    /// Product-detector sideband for USB/LSB/DSB modes.
    pub fn ssb_side(self) -> Option<crate::dsp::filters::SsbSide> {
        use crate::dsp::filters::SsbSide;
        match self {
            Self::Usb
            | Self::Ax25_300
            | Self::Cw
            | Self::Qrss
            | Self::Qrss10
            | Self::Rtty
            | Self::Rtty50
            | Self::Rtty75
            | Self::Rtty100
            | Self::Ascii
            | Self::Ascii300
            | Self::Psk31
            | Self::Psk63
            | Self::Psk63F
            | Self::Psk125R
            | Self::Psk250R
            | Self::Psk500R
            | Self::Psk1000R
            | Self::Psk4x63R
            | Self::Psk5x63R
            | Self::Psk10x63R
            | Self::Psk4x125R
            | Self::Psk5x125R
            | Self::Psk10x125R
            | Self::Psk2x250R
            | Self::Psk3x250R
            | Self::Psk5x250R
            | Self::Psk2x500R
            | Self::Psk3x500R
            | Self::Psk2x800R
            | Self::Psk6x250
            | Self::Psk6x250R
            | Self::Psk20x63R
            | Self::Psk12x125R
            | Self::Psk2x1000R
            | Self::Psk32x63R
            | Self::Psk16x125R
            | Self::Psk7x250R
            | Self::Psk4x500R
            | Self::Psk12x125
            | Self::Psk4x500
            | Self::Psk2x1000
            | Self::Psk2x500
            | Self::Psk2x800
            | Self::Ofdm2000
            | Self::Ofdm3500
            | Self::Ofdm500F
            | Self::Ofdm750F
            | Self::Ofdm2000F
            | Self::Psk8_125
            | Self::Psk8_250
            | Self::Psk8_500
            | Self::Psk8_1000
            | Self::Psk8_125F
            | Self::Psk8_125FL
            | Self::Psk8_250F
            | Self::Psk8_250FL
            | Self::Psk8_500F
            | Self::Psk8_1000F
            | Self::Psk8_1200F
            | Self::Psk125
            | Self::Qpsk31
            | Self::Qpsk63
            | Self::Qpsk125
            | Self::Psk250
            | Self::Psk500
            | Self::Psk1000
            | Self::Qpsk250
            | Self::Qpsk500
            | Self::Qpsk1000
            | Self::Ft8
            | Self::Ft4
            | Self::Ft2
            | Self::Fst4
            | Self::Fst4w
            | Self::Q65
            | Self::Wspr
            | Self::Wspr15
            | Self::Jt9
            | Self::Jt65
            | Self::Jt65B
            | Self::Jt65C
            | Self::Jt4
            | Self::Jt4B
            | Self::Jt4C
            | Self::Jt4D
            | Self::Jt4E
            | Self::Js8
            | Self::Msk144
            | Self::Fsq1_5
            | Self::Fsq2
            | Self::Fsq3
            | Self::Fsq4_5
            | Self::Fsq6
            | Self::Ifkp
            | Self::Olivia
            | Self::Contestia
            | Self::Olivia8_250
            | Self::Olivia16_1000
            | Self::Olivia32_1000
            | Self::Contestia8_250
            | Self::Contestia32_1000
            | Self::Olivia8_500
            | Self::Olivia32_500
            | Self::Olivia64_500
            | Self::Olivia64_1000
            | Self::Olivia64_2000
            | Self::Contestia8_500
            | Self::Contestia32_500
            | Self::Contestia64_500
            | Self::Contestia64_1000
            | Self::Contestia64_2000
            | Self::Olivia4_125
            | Self::Olivia4_250
            | Self::Olivia4_500
            | Self::Olivia4_1000
            | Self::Olivia4_2000
            | Self::Olivia8_125
            | Self::Olivia8_1000
            | Self::Olivia8_2000
            | Self::Olivia16_500
            | Self::Olivia16_2000
            | Self::Olivia32_2000
            | Self::Contestia4_125
            | Self::Contestia4_250
            | Self::Contestia4_500
            | Self::Contestia4_1000
            | Self::Contestia4_2000
            | Self::Contestia8_125
            | Self::Contestia8_1000
            | Self::Contestia8_2000
            | Self::Contestia16_250
            | Self::Contestia16_500
            | Self::Contestia16_1000
            | Self::Contestia16_2000
            | Self::Contestia32_2000
            | Self::Mt63
            | Self::Mt63_500
            | Self::Mt63_2000
            | Self::Mt63_500L
            | Self::Mt63_1000L
            | Self::Mt63_2000L
            | Self::Throb1
            | Self::Throb2
            | Self::Throb4
            | Self::ThrobX1
            | Self::ThrobX2
            | Self::ThrobX4
            | Self::Mfsk4
            | Self::Mfsk8
            | Self::Mfsk11
            | Self::Mfsk16
            | Self::Mfsk22
            | Self::Mfsk31
            | Self::Mfsk32
            | Self::Mfsk64
            | Self::Mfsk64L
            | Self::Mfsk128
            | Self::Mfsk128L
            | Self::Thor16
            | Self::Thor5
            | Self::Thor8
            | Self::Thor4
            | Self::Thor11
            | Self::Thor22
            | Self::ThorMicro
            | Self::Thor25x4
            | Self::Thor50x1
            | Self::Thor50x2
            | Self::Thor100
            | Self::Dominoex16
            | Self::Dominoex5
            | Self::Dominoex8
            | Self::Dominoex4
            | Self::Dominoex11
            | Self::Dominoex22
            | Self::Dominoex44
            | Self::Dominoex88
            | Self::DominoexMicro
            | Self::WeFax
            | Self::WeFax288
            | Self::WeFaxDwd
            | Self::WeFax288_120
            | Self::WeFax576_60
            | Self::WeFax90
            | Self::WeFax240
            | Self::Hell
            | Self::HellSlow
            | Self::HellX5
            | Self::HellX9
            | Self::Fskh245
            | Self::Fskh105
            | Self::Hell80
            | Self::Sstv
            | Self::Navtex
            | Self::SitorB
            | Self::AmtorArq
            | Self::Fmt => Some(SsbSide::Usb),
            Self::FreeDv | Self::FreeDv700C | Self::FreeDv700D | Self::Fsk441 | Self::Pactor => {
                Some(SsbSide::Usb)
            }
            Self::Lsb => Some(SsbSide::Lsb),
            Self::Dsb => Some(SsbSide::Dsb),
            _ => None,
        }
    }

    /// Default channel width for an analogue audio mode.  Packet modes keep
    /// whatever bandwidth the caller configured.
    pub fn analog_bandwidth_hz(self) -> Option<f64> {
        match self {
            Self::Nfm | Self::Am => Some(12_500.0),
            Self::Usb | Self::Lsb | Self::Dsb => Some(3_000.0),
            Self::Same => Some(12_500.0),
            Self::Ais => Some(25_000.0),
            Self::Dsc | Self::Mpt1327 | Self::Mdc1200 => Some(12_500.0),
            Self::Pocsag | Self::Flex | Self::Ermes | Self::Acars | Self::DigitalVoice
            | Self::Signalling => Some(12_500.0),
            Self::Navtex | Self::SitorB | Self::AmtorArq => Some(2_500.0),
            Self::Fmt => Some(1_500.0),
            Self::Cw | Self::Qrss | Self::Qrss10 => Some(1_000.0),
            Self::Rtty
            | Self::Rtty50
            | Self::Rtty75
            | Self::Rtty100
            | Self::Ascii
            | Self::Ascii300 => Some(3_000.0),
            Self::Psk31
            | Self::Psk63
            | Self::Psk63F
            | Self::Psk125
            | Self::Qpsk31
            | Self::Qpsk63
            | Self::Qpsk125 => Some(2_500.0),
            Self::Ax25_300 => Some(3_000.0),
            Self::Psk250 | Self::Qpsk250 | Self::Psk250R => Some(3_000.0),
            Self::Psk500 | Self::Qpsk500 | Self::Psk500R => Some(4_000.0),
            Self::Psk1000 | Self::Qpsk1000 | Self::Psk1000R => Some(5_000.0),
            Self::Psk125R => Some(2_500.0),
            Self::Psk4x63R
            | Self::Psk5x63R
            | Self::Psk10x63R
            | Self::Psk4x125R
            | Self::Psk5x125R
            | Self::Psk10x125R => Some(2_500.0),
            Self::Psk2x250R | Self::Psk3x250R | Self::Psk5x250R => Some(3_000.0),
            Self::Psk2x500R | Self::Psk3x500R | Self::Psk2x800R => Some(4_000.0),
            Self::Psk6x250 | Self::Psk6x250R => Some(3_000.0),
            Self::Psk2x500 | Self::Psk2x800 => Some(4_000.0),
            Self::Psk20x63R | Self::Psk12x125R => Some(2_500.0),
            Self::Psk32x63R | Self::Psk16x125R | Self::Psk7x250R | Self::Psk4x500R => Some(4_000.0),
            Self::Psk12x125 => Some(2_500.0),
            Self::Psk4x500 => Some(4_000.0),
            Self::Psk2x1000R | Self::Psk2x1000 => Some(5_000.0),
            Self::Ofdm2000 => Some(5_000.0),
            Self::Ofdm3500 => Some(7_000.0),
            Self::Ofdm500F => Some(2_500.0),
            Self::Ofdm750F => Some(3_000.0),
            Self::Ofdm2000F => Some(5_000.0),
            Self::Psk8_125 | Self::Psk8_125F | Self::Psk8_125FL => Some(2_500.0),
            Self::Psk8_250 | Self::Psk8_250F | Self::Psk8_250FL => Some(3_000.0),
            Self::Psk8_500 | Self::Psk8_500F => Some(4_000.0),
            Self::Psk8_1000 => Some(5_000.0),
            Self::Psk8_1000F | Self::Psk8_1200F => Some(5_000.0),
            Self::Ft8
            | Self::Ft4
            | Self::Ft2
            | Self::Fst4
            | Self::Fst4w
            | Self::Q65
            | Self::Wspr
            | Self::Wspr15
            | Self::Jt9
            | Self::Jt65
            | Self::Jt65B
            | Self::Jt65C
            | Self::Jt4
            | Self::Jt4B
            | Self::Jt4C
            | Self::Jt4D
            | Self::Jt4E
            | Self::Js8
            | Self::Msk144
            | Self::Fsq1_5
            | Self::Fsq2
            | Self::Fsq3
            | Self::Fsq4_5
            | Self::Fsq6
            | Self::Ifkp
            | Self::Olivia
            | Self::Contestia
            | Self::Olivia8_250
            | Self::Olivia16_1000
            | Self::Olivia32_1000
            | Self::Contestia8_250
            | Self::Contestia32_1000
            | Self::Olivia8_500
            | Self::Olivia32_500
            | Self::Olivia64_500
            | Self::Olivia64_1000
            | Self::Olivia64_2000
            | Self::Contestia8_500
            | Self::Contestia32_500
            | Self::Contestia64_500
            | Self::Contestia64_1000
            | Self::Contestia64_2000
            | Self::Olivia4_125
            | Self::Olivia4_250
            | Self::Olivia4_500
            | Self::Olivia4_1000
            | Self::Olivia4_2000
            | Self::Olivia8_125
            | Self::Olivia8_1000
            | Self::Olivia8_2000
            | Self::Olivia16_500
            | Self::Olivia16_2000
            | Self::Olivia32_2000
            | Self::Contestia4_125
            | Self::Contestia4_250
            | Self::Contestia4_500
            | Self::Contestia4_1000
            | Self::Contestia4_2000
            | Self::Contestia8_125
            | Self::Contestia8_1000
            | Self::Contestia8_2000
            | Self::Contestia16_250
            | Self::Contestia16_500
            | Self::Contestia16_1000
            | Self::Contestia16_2000
            | Self::Contestia32_2000
            | Self::Mt63
            | Self::Mt63_500
            | Self::Mt63_2000
            | Self::Mt63_500L
            | Self::Mt63_1000L
            | Self::Mt63_2000L
            | Self::Throb1
            | Self::Throb2
            | Self::Throb4
            | Self::ThrobX1
            | Self::ThrobX2
            | Self::ThrobX4
            | Self::Mfsk4
            | Self::Mfsk8
            | Self::Mfsk11
            | Self::Mfsk16
            | Self::Mfsk22
            | Self::Mfsk31
            | Self::Mfsk32
            | Self::Mfsk64
            | Self::Mfsk64L
            | Self::Mfsk128
            | Self::Mfsk128L
            | Self::Thor16
            | Self::Thor5
            | Self::Thor8
            | Self::Thor4
            | Self::Thor11
            | Self::Thor22
            | Self::ThorMicro
            | Self::Thor25x4
            | Self::Thor50x1
            | Self::Thor50x2
            | Self::Thor100
            | Self::Dominoex16
            | Self::Dominoex5
            | Self::Dominoex8
            | Self::Dominoex4
            | Self::Dominoex11
            | Self::Dominoex22
            | Self::Dominoex44
            | Self::Dominoex88
            | Self::DominoexMicro
            | Self::WeFax
            | Self::WeFax288
            | Self::WeFaxDwd
            | Self::WeFax288_120
            | Self::WeFax576_60
            | Self::WeFax90
            | Self::WeFax240 => Some(3_000.0),
            Self::Adsb => Some(2_400_000.0),
            Self::Lora => Some(250_000.0),
            Self::Ism => Some(250_000.0),
            Self::Dab => Some(2_048_000.0),
            Self::Dvbt | Self::Dvbt2 => Some(8_000_000.0),
            Self::Tetra => Some(25_000.0),
            Self::Vor => Some(25_000.0),
            Self::IlsLoc | Self::IlsGs | Self::Marker => Some(25_000.0),
            Self::FreeDv | Self::FreeDv700C | Self::FreeDv700D | Self::Fsk441 | Self::Pactor => {
                Some(3_000.0)
            }
            Self::Hell
            | Self::HellSlow
            | Self::HellX5
            | Self::HellX9
            | Self::Fskh245
            | Self::Fskh105
            | Self::Hell80 => Some(3_000.0),
            Self::Apt
            | Self::Vdl2
            | Self::Dcf77
            | Self::Wwvb
            | Self::Wwv
            | Self::Msf
            | Self::Jjy
            | Self::Bpc => Some(25_000.0),
            Self::Sstv => Some(3_000.0),
            Self::Wfm => Some(200_000.0),
            _ => None,
        }
    }

    /// Modes served by wavecore's block (window) decoders rather than the
    /// streaming AX.25 receiver.
    pub fn is_batch(self) -> bool {
        matches!(
            self,
            Self::Pocsag
                | Self::Flex
                | Self::Ermes
                | Self::Acars
                | Self::Same
                | Self::Ais
                | Self::Dsc
                | Self::Mpt1327
                | Self::Mdc1200
                | Self::DigitalVoice
        )
    }

    /// Streaming narrowband text decoders (CW, RTTY) whose output is text
    /// lines rather than AX.25 frames or windowed batch packets.
    pub fn is_text_modem(self) -> bool {
        matches!(
            self,
            Self::Cw
                | Self::Qrss
                | Self::Qrss10
                | Self::Rtty
                | Self::Rtty50
                | Self::Rtty75
                | Self::Rtty100
                | Self::Ascii
                | Self::Ascii300
                | Self::Psk31
                | Self::Psk63
                | Self::Psk63F
                | Self::Psk125R
                | Self::Psk250R
                | Self::Psk500R
                | Self::Psk1000R
                | Self::Psk4x63R
                | Self::Psk5x63R
                | Self::Psk10x63R
                | Self::Psk4x125R
                | Self::Psk5x125R
                | Self::Psk10x125R
                | Self::Psk2x250R
                | Self::Psk3x250R
                | Self::Psk5x250R
                | Self::Psk2x500R
                | Self::Psk3x500R
                | Self::Psk2x800R
                | Self::Psk6x250
                | Self::Psk6x250R
                | Self::Psk20x63R
                | Self::Psk12x125R
                | Self::Psk2x1000R
                | Self::Psk32x63R
                | Self::Psk16x125R
                | Self::Psk7x250R
                | Self::Psk4x500R
                | Self::Psk12x125
                | Self::Psk4x500
                | Self::Psk2x1000
                | Self::Psk2x500
                | Self::Psk2x800
                | Self::Ofdm2000
                | Self::Ofdm3500
                | Self::Ofdm500F
                | Self::Ofdm750F
                | Self::Ofdm2000F
                | Self::Psk8_125
                | Self::Psk8_250
                | Self::Psk8_500
                | Self::Psk8_1000
                | Self::Psk8_125F
                | Self::Psk8_125FL
                | Self::Psk8_250F
                | Self::Psk8_250FL
                | Self::Psk8_500F
                | Self::Psk8_1000F
                | Self::Psk8_1200F
                | Self::Psk125
                | Self::Qpsk31
                | Self::Qpsk63
                | Self::Qpsk125
                | Self::Psk250
                | Self::Psk500
                | Self::Psk1000
                | Self::Qpsk250
                | Self::Qpsk500
                | Self::Qpsk1000
                | Self::Mfsk4
                | Self::Mfsk8
                | Self::Mfsk11
                | Self::Mfsk16
                | Self::Mfsk22
                | Self::Mfsk31
                | Self::Mfsk32
                | Self::Mfsk64
                | Self::Mfsk64L
                | Self::Mfsk128
                | Self::Mfsk128L
                | Self::Thor16
                | Self::Thor5
                | Self::Thor8
                | Self::Thor4
                | Self::Thor11
                | Self::Thor22
                | Self::ThorMicro
                | Self::Thor25x4
                | Self::Thor50x1
                | Self::Thor50x2
                | Self::Thor100
                | Self::Dominoex16
                | Self::Dominoex5
                | Self::Dominoex8
                | Self::Dominoex4
                | Self::Dominoex11
                | Self::Dominoex22
                | Self::Dominoex44
                | Self::Dominoex88
                | Self::DominoexMicro
                | Self::Fsq1_5
                | Self::Fsq2
                | Self::Fsq3
                | Self::Fsq4_5
                | Self::Fsq6
                | Self::Navtex
                | Self::SitorB
                | Self::AmtorArq
                | Self::Signalling
                | Self::Ifkp
                | Self::Fmt
                | Self::FreeDv
                | Self::FreeDv700C
                | Self::FreeDv700D
                | Self::Fsk441
                | Self::Pactor
        )
    }

    /// Canonical config/session key for this mode.
    pub fn key(self) -> &'static str {
    match self {
            DecodeMode::Aprs1200 => "aprs",
            DecodeMode::Ax25_1200 => "ax25",
            DecodeMode::Packet9600 => "9600",
            DecodeMode::Ax25_300 => "300",
            DecodeMode::Nfm => "nfm",
            DecodeMode::Am => "am",
            DecodeMode::Usb => "usb",
            DecodeMode::Lsb => "lsb",
            DecodeMode::Dsb => "dsb",
            DecodeMode::Wfm => "wfm",
            DecodeMode::Pocsag => "pocsag",
            DecodeMode::Flex => "flex",
            DecodeMode::Ermes => "ermes",
            DecodeMode::Acars => "acars",
            DecodeMode::Same => "same",
            DecodeMode::Ais => "ais",
            DecodeMode::Dsc => "dsc",
            DecodeMode::Mpt1327 => "mpt1327",
            DecodeMode::Mdc1200 => "mdc1200",
            DecodeMode::Cw => "cw",
            DecodeMode::Qrss => "qrss",
            DecodeMode::Qrss10 => "qrss10",
            DecodeMode::Rtty => "rtty",
            DecodeMode::Rtty50 => "rtty50",
            DecodeMode::Rtty75 => "rtty75",
            DecodeMode::Rtty100 => "rtty100",
            DecodeMode::Ascii => "ascii",
            DecodeMode::Ascii300 => "ascii300",
            DecodeMode::Psk31 => "psk31",
            DecodeMode::Psk63 => "psk63",
            DecodeMode::Psk63F => "psk63f",
            DecodeMode::Psk125R => "psk125r",
            DecodeMode::Psk250R => "psk250r",
            DecodeMode::Psk500R => "psk500r",
            DecodeMode::Psk1000R => "psk1000r",
            DecodeMode::Psk4x63R => "4xpsk63r",
            DecodeMode::Psk5x63R => "5xpsk63r",
            DecodeMode::Psk10x63R => "10xpsk63r",
            DecodeMode::Psk4x125R => "4xpsk125r",
            DecodeMode::Psk5x125R => "5xpsk125r",
            DecodeMode::Psk10x125R => "10xpsk125r",
            DecodeMode::Psk2x250R => "2xpsk250r",
            DecodeMode::Psk3x250R => "3xpsk250r",
            DecodeMode::Psk5x250R => "5xpsk250r",
            DecodeMode::Psk2x500R => "2xpsk500r",
            DecodeMode::Psk3x500R => "3xpsk500r",
            DecodeMode::Psk2x800R => "2xpsk800r",
            DecodeMode::Psk6x250 => "6xpsk250",
            DecodeMode::Psk6x250R => "6xpsk250r",
            DecodeMode::Psk20x63R => "20xpsk63r",
            DecodeMode::Psk32x63R => "32xpsk63r",
            DecodeMode::Psk16x125R => "16xpsk125r",
            DecodeMode::Psk7x250R => "7xpsk250r",
            DecodeMode::Psk4x500R => "4xpsk500r",
            DecodeMode::Psk12x125R => "12xpsk125r",
            DecodeMode::Psk12x125 => "12xpsk125",
            DecodeMode::Psk4x500 => "4xpsk500",
            DecodeMode::Psk2x1000 => "2xpsk1000",
            DecodeMode::Psk2x1000R => "2xpsk1000r",
            DecodeMode::Psk2x500 => "2xpsk500",
            DecodeMode::Psk2x800 => "2xpsk800",
            DecodeMode::Ofdm2000 => "ofdm2000",
            DecodeMode::Ofdm3500 => "ofdm3500",
            DecodeMode::Ofdm500F => "ofdm500f",
            DecodeMode::Ofdm750F => "ofdm750f",
            DecodeMode::Ofdm2000F => "ofdm2000f",

            DecodeMode::Psk8_125 => "8psk125",
            DecodeMode::Psk8_250 => "8psk250",
            DecodeMode::Psk8_500 => "8psk500",
            DecodeMode::Psk8_1000 => "8psk1000",
            DecodeMode::Psk8_125F => "8psk125f",
            DecodeMode::Psk8_125FL => "8psk125fl",
            DecodeMode::Psk8_250F => "8psk250f",
            DecodeMode::Psk8_250FL => "8psk250fl",
            DecodeMode::Psk8_500F => "8psk500f",
            DecodeMode::Psk8_1000F => "8psk1000f",
            DecodeMode::Psk8_1200F => "8psk1200f",
            DecodeMode::Psk125 => "psk125",
            DecodeMode::Qpsk31 => "qpsk31",
            DecodeMode::Qpsk63 => "qpsk63",
            DecodeMode::Qpsk125 => "qpsk125",
            DecodeMode::Psk250 => "psk250",
            DecodeMode::Psk500 => "psk500",
            DecodeMode::Psk1000 => "psk1000",
            DecodeMode::Qpsk250 => "qpsk250",
            DecodeMode::Qpsk500 => "qpsk500",
            DecodeMode::Qpsk1000 => "qpsk1000",
            DecodeMode::Ft8 => "ft8",
            DecodeMode::Ft4 => "ft4",
            DecodeMode::Ft2 => "ft2",
            DecodeMode::Fst4 => "fst4",
            DecodeMode::Q65 => "q65",
            DecodeMode::Fst4w => "fst4w",
            DecodeMode::Wspr => "wspr",
            DecodeMode::Wspr15 => "wspr15",
            DecodeMode::Jt9 => "jt9",
            DecodeMode::Jt65 => "jt65",
            DecodeMode::Jt65B => "jt65b",
            DecodeMode::Jt65C => "jt65c",
            DecodeMode::Jt4 => "jt4",
            DecodeMode::Jt4B => "jt4b",
            DecodeMode::Jt4C => "jt4c",
            DecodeMode::Jt4D => "jt4d",
            DecodeMode::Jt4E => "jt4e",
            DecodeMode::Js8 => "js8",
            DecodeMode::Msk144 => "msk144",
            DecodeMode::Fsq1_5 => "fsq1.5",
            DecodeMode::Fsq2 => "fsq2",
            DecodeMode::Fsq3 => "fsq3",
            DecodeMode::Fsq4_5 => "fsq4.5",
            DecodeMode::Fsq6 => "fsq6",
            DecodeMode::Ifkp => "ifkp",
            DecodeMode::Fmt => "fmt",
            DecodeMode::Olivia => "olivia",
            DecodeMode::Contestia => "contestia",
            DecodeMode::Olivia8_250 => "olivia8/250",
            DecodeMode::Olivia16_1000 => "olivia16/1000",
            DecodeMode::Olivia32_1000 => "olivia32/1000",
            DecodeMode::Contestia8_250 => "contestia8/250",
            DecodeMode::Contestia32_1000 => "contestia32/1000",
            DecodeMode::Olivia8_500 => "olivia8/500",
            DecodeMode::Olivia32_500 => "olivia32/500",
            DecodeMode::Olivia64_500 => "olivia64/500",
            DecodeMode::Olivia64_1000 => "olivia64/1000",
            DecodeMode::Olivia64_2000 => "olivia64/2000",
            DecodeMode::Contestia8_500 => "contestia8/500",
            DecodeMode::Contestia32_500 => "contestia32/500",
            DecodeMode::Contestia64_500 => "contestia64/500",
            DecodeMode::Contestia64_1000 => "contestia64/1000",
            DecodeMode::Contestia64_2000 => "contestia64/2000",
            DecodeMode::Olivia4_125 => "olivia4/125",
            DecodeMode::Olivia4_250 => "olivia4/250",
            DecodeMode::Olivia4_500 => "olivia4/500",
            DecodeMode::Olivia4_1000 => "olivia4/1000",
            DecodeMode::Olivia4_2000 => "olivia4/2000",
            DecodeMode::Olivia8_125 => "olivia8/125",
            DecodeMode::Olivia8_1000 => "olivia8/1000",
            DecodeMode::Olivia8_2000 => "olivia8/2000",
            DecodeMode::Olivia16_500 => "olivia16/500",
            DecodeMode::Olivia16_2000 => "olivia16/2000",
            DecodeMode::Olivia32_2000 => "olivia32/2000",
            DecodeMode::Contestia4_125 => "contestia4/125",
            DecodeMode::Contestia4_250 => "contestia4/250",
            DecodeMode::Contestia4_500 => "contestia4/500",
            DecodeMode::Contestia4_1000 => "contestia4/1000",
            DecodeMode::Contestia4_2000 => "contestia4/2000",
            DecodeMode::Contestia8_125 => "contestia8/125",
            DecodeMode::Contestia8_1000 => "contestia8/1000",
            DecodeMode::Contestia8_2000 => "contestia8/2000",
            DecodeMode::Contestia16_250 => "contestia16/250",
            DecodeMode::Contestia16_500 => "contestia16/500",
            DecodeMode::Contestia16_1000 => "contestia16/1000",
            DecodeMode::Contestia16_2000 => "contestia16/2000",
            DecodeMode::Contestia32_2000 => "contestia32/2000",
            DecodeMode::Mt63 => "mt63",
            DecodeMode::Mt63_500 => "mt63-500",
            DecodeMode::Mt63_2000 => "mt63-2000",
            DecodeMode::Mt63_500L => "mt63-500l",
            DecodeMode::Mt63_1000L => "mt63-1000l",
            DecodeMode::Mt63_2000L => "mt63-2000l",
            DecodeMode::Throb1 => "throb1",
            DecodeMode::Throb2 => "throb2",
            DecodeMode::Throb4 => "throb4",
            DecodeMode::ThrobX1 => "throbx1",
            DecodeMode::ThrobX2 => "throbx2",
            DecodeMode::ThrobX4 => "throbx4",
            DecodeMode::Mfsk4 => "mfsk4",
            DecodeMode::Mfsk8 => "mfsk8",
            DecodeMode::Mfsk11 => "mfsk11",
            DecodeMode::Mfsk16 => "mfsk16",
            DecodeMode::Mfsk22 => "mfsk22",
            DecodeMode::Mfsk31 => "mfsk31",
            DecodeMode::Mfsk32 => "mfsk32",
            DecodeMode::Mfsk64 => "mfsk64",
            DecodeMode::Mfsk64L => "mfsk64l",
            DecodeMode::Mfsk128 => "mfsk128",
            DecodeMode::Mfsk128L => "mfsk128l",
            DecodeMode::Thor16 => "thor16",
            DecodeMode::Thor5 => "thor5",
            DecodeMode::Thor8 => "thor8",
            DecodeMode::Thor4 => "thor4",
            DecodeMode::Thor11 => "thor11",
            DecodeMode::Thor22 => "thor22",
            DecodeMode::ThorMicro => "thormicro",
            DecodeMode::Thor25x4 => "thor25x4",
            DecodeMode::Thor50x1 => "thor50x1",
            DecodeMode::Thor50x2 => "thor50x2",
            DecodeMode::Thor100 => "thor100",
            DecodeMode::Dominoex16 => "dominoex16",
            DecodeMode::Dominoex5 => "dominoex5",
            DecodeMode::Dominoex8 => "dominoex8",
            DecodeMode::Dominoex4 => "dominoex4",
            DecodeMode::Dominoex11 => "dominoex11",
            DecodeMode::Dominoex22 => "dominoex22",
            DecodeMode::Dominoex44 => "dominoex44",
            DecodeMode::Dominoex88 => "dominoex88",
            DecodeMode::DominoexMicro => "dominoexmicro",
            DecodeMode::Adsb => "adsb",
            DecodeMode::Vdl2 => "vdl2",
            DecodeMode::Hell => "hell",
            DecodeMode::HellSlow => "hellslow",
            DecodeMode::HellX5 => "hellx5",
            DecodeMode::HellX9 => "hellx9",
            DecodeMode::Fskh245 => "fskh245",
            DecodeMode::Fskh105 => "fskh105",
            DecodeMode::Hell80 => "hell80",
            DecodeMode::Apt => "apt",
            DecodeMode::WeFax => "wefax",
            DecodeMode::WeFax288 => "wefax288",
            DecodeMode::WeFaxDwd => "wefaxdwd",
            DecodeMode::WeFax288_120 => "wefax288/120",
            DecodeMode::WeFax576_60 => "wefax576/60",
            DecodeMode::WeFax90 => "wefax90",
            DecodeMode::WeFax240 => "wefax240",
            DecodeMode::Sstv => "sstv",
            DecodeMode::Navtex => "navtex",
            DecodeMode::SitorB => "sitorb",
            DecodeMode::AmtorArq => "amtorarq",
            DecodeMode::Signalling => "signalling",
            DecodeMode::Dcf77 => "dcf77",
            DecodeMode::Wwvb => "wwvb",
            DecodeMode::Wwv => "wwv",
            DecodeMode::Msf => "msf",
            DecodeMode::Jjy => "jjy",
            DecodeMode::Bpc => "bpc",
            DecodeMode::Lora => "lora",
            DecodeMode::Dab => "dab",
            DecodeMode::Dvbt => "dvbt",
            DecodeMode::Dvbt2 => "dvbt2",
            DecodeMode::Ism => "ism",
            DecodeMode::Tetra => "tetra",
            DecodeMode::Vor => "vor",
            DecodeMode::IlsLoc => "ilsloc",
            DecodeMode::IlsGs => "ilsgs",
            DecodeMode::Marker => "marker",
            DecodeMode::FreeDv => "freedv",
            DecodeMode::FreeDv700C => "freedv700c",
            DecodeMode::FreeDv700D => "freedv700d",
            DecodeMode::Pactor => "pactor",
            DecodeMode::Fsk441 => "fsk441",
            DecodeMode::DigitalVoice => "dv",
        }
    }

    /// Parse a canonical key or alias into a mode.
    pub fn from_key(value: &str) -> Option<Self> {
        Some(match value.trim().to_ascii_lowercase().as_str() {
            "aprs" | "aprs1200" => DecodeMode::Aprs1200,
            "ax25" | "packet" | "ax25-1200" => DecodeMode::Ax25_1200,
            "9600" | "g3ruh" => DecodeMode::Packet9600,
            "300" | "hf300" | "ax25-300" => DecodeMode::Ax25_300,
            "nfm" | "fm" | "voice" => DecodeMode::Nfm,
            "am" | "amvoice" | "airband" => DecodeMode::Am,
            "usb" | "ssb" | "upper" => DecodeMode::Usb,
            "lsb" | "lower" => DecodeMode::Lsb,
            "dsb" => DecodeMode::Dsb,
            "wfm" | "widefm" | "broadcast" => DecodeMode::Wfm,
            "pocsag" | "pager" => DecodeMode::Pocsag,
            "flex" => DecodeMode::Flex,
            "ermes" => DecodeMode::Ermes,
            "acars" => DecodeMode::Acars,
            "same" | "eas" => DecodeMode::Same,
            "ais" => DecodeMode::Ais,
            "dsc" => DecodeMode::Dsc,
            "mpt1327" | "mpt" => DecodeMode::Mpt1327,
            "mdc1200" | "mdc" => DecodeMode::Mdc1200,
            "cw" | "morse" => DecodeMode::Cw,
            "qrss" | "qrss3" => DecodeMode::Qrss,
            "qrss10" => DecodeMode::Qrss10,
            "rtty" | "baudot" => DecodeMode::Rtty,
            "rtty50" => DecodeMode::Rtty50,
            "rtty75" => DecodeMode::Rtty75,
            "rtty100" => DecodeMode::Rtty100,
            "ascii" | "ascii110" | "ascii-110" => DecodeMode::Ascii,
            "ascii300" | "ascii-300" => DecodeMode::Ascii300,
            "psk31" | "psk" => DecodeMode::Psk31,
            "psk63" => DecodeMode::Psk63,
            "psk63f" | "psk63-f" | "psk63fec" => DecodeMode::Psk63F,
            "psk125r" => DecodeMode::Psk125R,
            "psk250r" => DecodeMode::Psk250R,
            "psk500r" => DecodeMode::Psk500R,
            "psk1000r" => DecodeMode::Psk1000R,
            "4xpsk63r" => DecodeMode::Psk4x63R,
            "5xpsk63r" => DecodeMode::Psk5x63R,
            "10xpsk63r" => DecodeMode::Psk10x63R,
            "4xpsk125r" => DecodeMode::Psk4x125R,
            "5xpsk125r" => DecodeMode::Psk5x125R,
            "10xpsk125r" => DecodeMode::Psk10x125R,
            "2xpsk250r" => DecodeMode::Psk2x250R,
            "3xpsk250r" => DecodeMode::Psk3x250R,
            "5xpsk250r" => DecodeMode::Psk5x250R,
            "2xpsk500r" => DecodeMode::Psk2x500R,
            "3xpsk500r" => DecodeMode::Psk3x500R,
            "2xpsk800r" => DecodeMode::Psk2x800R,
            "6xpsk250" => DecodeMode::Psk6x250,
            "6xpsk250r" => DecodeMode::Psk6x250R,
            "20xpsk63r" => DecodeMode::Psk20x63R,
            "32xpsk63r" => DecodeMode::Psk32x63R,
            "16xpsk125r" => DecodeMode::Psk16x125R,
            "7xpsk250r" => DecodeMode::Psk7x250R,
            "4xpsk500r" => DecodeMode::Psk4x500R,
            "12xpsk125r" => DecodeMode::Psk12x125R,
            "12xpsk125" => DecodeMode::Psk12x125,
            "4xpsk500" => DecodeMode::Psk4x500,
            "2xpsk1000" => DecodeMode::Psk2x1000,
            "2xpsk1000r" => DecodeMode::Psk2x1000R,
            "2xpsk500" => DecodeMode::Psk2x500,
            "2xpsk800" => DecodeMode::Psk2x800,
            "ofdm2000" => DecodeMode::Ofdm2000,
            "ofdm3500" => DecodeMode::Ofdm3500,
            "ofdm500f" => DecodeMode::Ofdm500F,
            "ofdm750f" => DecodeMode::Ofdm750F,
            "ofdm2000f" => DecodeMode::Ofdm2000F,

            "8psk125" | "psk8-125" => DecodeMode::Psk8_125,
            "8psk250" | "psk8-250" => DecodeMode::Psk8_250,
            "8psk500" | "psk8-500" => DecodeMode::Psk8_500,
            "8psk1000" | "psk8-1000" => DecodeMode::Psk8_1000,
            "8psk125f" | "psk8-125f" => DecodeMode::Psk8_125F,
            "8psk125fl" | "psk8-125fl" => DecodeMode::Psk8_125FL,
            "8psk250f" | "psk8-250f" => DecodeMode::Psk8_250F,
            "8psk250fl" | "psk8-250fl" => DecodeMode::Psk8_250FL,
            "8psk500f" | "psk8-500f" => DecodeMode::Psk8_500F,
            "8psk1000f" | "psk8-1000f" => DecodeMode::Psk8_1000F,
            "8psk1200f" | "psk8-1200f" => DecodeMode::Psk8_1200F,
            "psk125" => DecodeMode::Psk125,
            "qpsk31" | "qpsk" => DecodeMode::Qpsk31,
            "qpsk63" => DecodeMode::Qpsk63,
            "qpsk125" => DecodeMode::Qpsk125,
            "psk250" => DecodeMode::Psk250,
            "psk500" => DecodeMode::Psk500,
            "psk1000" => DecodeMode::Psk1000,
            "qpsk250" => DecodeMode::Qpsk250,
            "qpsk500" => DecodeMode::Qpsk500,
            "qpsk1000" => DecodeMode::Qpsk1000,
            "ft8" => DecodeMode::Ft8,
            "ft4" => DecodeMode::Ft4,
            "ft2" => DecodeMode::Ft2,
            "fst4" | "fst4-15" => DecodeMode::Fst4,
            "q65" | "q65-15a" => DecodeMode::Q65,
            "fst4w" | "fst4w-120" => DecodeMode::Fst4w,
            "wspr" => DecodeMode::Wspr,
            "wspr15" | "wspr-15" => DecodeMode::Wspr15,
            "jt9" => DecodeMode::Jt9,
            "jt65" | "jt65a" => DecodeMode::Jt65,
            "jt65b" => DecodeMode::Jt65B,
            "jt65c" => DecodeMode::Jt65C,
            "jt4" | "jt4a" => DecodeMode::Jt4,
            "jt4b" => DecodeMode::Jt4B,
            "jt4c" => DecodeMode::Jt4C,
            "jt4d" => DecodeMode::Jt4D,
            "jt4e" => DecodeMode::Jt4E,
            "js8" | "js8call" => DecodeMode::Js8,
            "msk144" | "msk" => DecodeMode::Msk144,
            "fsq" | "fsq3" => DecodeMode::Fsq3,
            "fsq1.5" | "fsq1_5" => DecodeMode::Fsq1_5,
            "fsq2" => DecodeMode::Fsq2,
            "fsq4.5" | "fsq4_5" => DecodeMode::Fsq4_5,
            "fsq6" => DecodeMode::Fsq6,
            "ifkp" | "ifkp1" | "ifkp-1" => DecodeMode::Ifkp,
            "fmt" | "freqcal" | "freq-cal" => DecodeMode::Fmt,
            "olivia" => DecodeMode::Olivia,
            "contestia" => DecodeMode::Contestia,
            "olivia8/250" | "olivia8_250" => DecodeMode::Olivia8_250,
            "olivia16/1000" | "olivia16_1000" => DecodeMode::Olivia16_1000,
            "olivia32/1000" | "olivia32_1000" => DecodeMode::Olivia32_1000,
            "contestia8/250" | "contestia8_250" => DecodeMode::Contestia8_250,
            "contestia32/1000" | "contestia32_1000" => DecodeMode::Contestia32_1000,
            "olivia8/500" | "olivia8_500" => DecodeMode::Olivia8_500,
            "olivia32/500" | "olivia32_500" => DecodeMode::Olivia32_500,
            "olivia64/500" | "olivia64_500" => DecodeMode::Olivia64_500,
            "olivia64/1000" | "olivia64_1000" => DecodeMode::Olivia64_1000,
            "olivia64/2000" | "olivia64_2000" => DecodeMode::Olivia64_2000,
            "contestia8/500" | "contestia8_500" => DecodeMode::Contestia8_500,
            "contestia32/500" | "contestia32_500" => DecodeMode::Contestia32_500,
            "contestia64/500" | "contestia64_500" => DecodeMode::Contestia64_500,
            "contestia64/1000" | "contestia64_1000" => DecodeMode::Contestia64_1000,
            "contestia64/2000" | "contestia64_2000" => DecodeMode::Contestia64_2000,
            "olivia4/125" | "olivia4_125" => DecodeMode::Olivia4_125,
            "olivia4/250" | "olivia4_250" => DecodeMode::Olivia4_250,
            "olivia4/500" | "olivia4_500" => DecodeMode::Olivia4_500,
            "olivia4/1000" | "olivia4_1000" => DecodeMode::Olivia4_1000,
            "olivia4/2000" | "olivia4_2000" => DecodeMode::Olivia4_2000,
            "olivia8/125" | "olivia8_125" => DecodeMode::Olivia8_125,
            "olivia8/1000" | "olivia8_1000" => DecodeMode::Olivia8_1000,
            "olivia8/2000" | "olivia8_2000" => DecodeMode::Olivia8_2000,
            "olivia16/500" | "olivia16_500" => DecodeMode::Olivia16_500,
            "olivia16/2000" | "olivia16_2000" => DecodeMode::Olivia16_2000,
            "olivia32/2000" | "olivia32_2000" => DecodeMode::Olivia32_2000,
            "contestia4/125" | "contestia4_125" => DecodeMode::Contestia4_125,
            "contestia4/250" | "contestia4_250" => DecodeMode::Contestia4_250,
            "contestia4/500" | "contestia4_500" => DecodeMode::Contestia4_500,
            "contestia4/1000" | "contestia4_1000" => DecodeMode::Contestia4_1000,
            "contestia4/2000" | "contestia4_2000" => DecodeMode::Contestia4_2000,
            "contestia8/125" | "contestia8_125" => DecodeMode::Contestia8_125,
            "contestia8/1000" | "contestia8_1000" => DecodeMode::Contestia8_1000,
            "contestia8/2000" | "contestia8_2000" => DecodeMode::Contestia8_2000,
            "contestia16/250" | "contestia16_250" => DecodeMode::Contestia16_250,
            "contestia16/500" | "contestia16_500" => DecodeMode::Contestia16_500,
            "contestia16/1000" | "contestia16_1000" => DecodeMode::Contestia16_1000,
            "contestia16/2000" | "contestia16_2000" => DecodeMode::Contestia16_2000,
            "contestia32/2000" | "contestia32_2000" => DecodeMode::Contestia32_2000,
            "mt63" | "mt63-1000" | "mt63-1000s" => DecodeMode::Mt63,
            "mt63-500" | "mt63-500s" => DecodeMode::Mt63_500,
            "mt63-2000" | "mt63-2000s" => DecodeMode::Mt63_2000,
            "mt63-500l" => DecodeMode::Mt63_500L,
            "mt63-1000l" => DecodeMode::Mt63_1000L,
            "mt63-2000l" => DecodeMode::Mt63_2000L,
            "throb1" | "throb-1" => DecodeMode::Throb1,
            "throb2" | "throb-2" => DecodeMode::Throb2,
            "throb4" | "throb-4" => DecodeMode::Throb4,
            "throbx1" | "throbx-1" => DecodeMode::ThrobX1,
            "throbx2" | "throbx-2" => DecodeMode::ThrobX2,
            "throbx4" | "throbx-4" => DecodeMode::ThrobX4,
            "mfsk4" => DecodeMode::Mfsk4,
            "mfsk8" => DecodeMode::Mfsk8,
            "mfsk11" => DecodeMode::Mfsk11,
            "mfsk16" | "mfsk" => DecodeMode::Mfsk16,
            "mfsk22" => DecodeMode::Mfsk22,
            "mfsk31" => DecodeMode::Mfsk31,
            "mfsk32" => DecodeMode::Mfsk32,
            "mfsk64" => DecodeMode::Mfsk64,
            "mfsk64l" => DecodeMode::Mfsk64L,
            "mfsk128" => DecodeMode::Mfsk128,
            "mfsk128l" => DecodeMode::Mfsk128L,
            "thor16" | "thor" => DecodeMode::Thor16,
            "thor5" => DecodeMode::Thor5,
            "thor8" => DecodeMode::Thor8,
            "thor4" => DecodeMode::Thor4,
            "thor11" => DecodeMode::Thor11,
            "thor22" => DecodeMode::Thor22,
            "thormicro" | "thorm" => DecodeMode::ThorMicro,
            "thor25x4" | "thor25" => DecodeMode::Thor25x4,
            "thor50x1" => DecodeMode::Thor50x1,
            "thor50x2" => DecodeMode::Thor50x2,
            "thor100" => DecodeMode::Thor100,
            "dominoex16" | "dominoex" => DecodeMode::Dominoex16,
            "dominoex5" => DecodeMode::Dominoex5,
            "dominoex8" => DecodeMode::Dominoex8,
            "dominoex4" => DecodeMode::Dominoex4,
            "dominoex11" => DecodeMode::Dominoex11,
            "dominoex22" => DecodeMode::Dominoex22,
            "dominoex44" => DecodeMode::Dominoex44,
            "dominoex88" => DecodeMode::Dominoex88,
            "dominoexmicro" | "dominmicro" => DecodeMode::DominoexMicro,
            "adsb" | "ads-b" | "mode-s" => DecodeMode::Adsb,
            "vdl2" | "vdl" => DecodeMode::Vdl2,
            "hell" | "feldhell" | "hellschreiber" => DecodeMode::Hell,
            "hellslow" | "slowhell" | "slow-hell" => DecodeMode::HellSlow,
            "hellx5" | "x5" | "feldhellx5" => DecodeMode::HellX5,
            "hellx9" | "x9" | "feldhellx9" => DecodeMode::HellX9,
            "fskh245" | "fskhell245" | "fsk-hell-245" => DecodeMode::Fskh245,
            "fskh105" | "fskhell105" | "fsk-hell-105" => DecodeMode::Fskh105,
            "hell80" | "hell-80" => DecodeMode::Hell80,
            "apt" | "noaa" => DecodeMode::Apt,
            "wefax" | "fax" | "radiofax" => DecodeMode::WeFax,
            "wefax288" | "fax288" | "wefax-288" => DecodeMode::WeFax288,
            "wefaxdwd" | "wefax-dwd" | "dwd" => DecodeMode::WeFaxDwd,
            "wefax288/120" | "wefax288_120" | "wefax-288-120" => DecodeMode::WeFax288_120,
            "wefax576/60" | "wefax576_60" | "wefax-576-60" => DecodeMode::WeFax576_60,
            "wefax90" | "wefax-90" | "fax90" => DecodeMode::WeFax90,
            "wefax240" | "wefax-240" | "fax240" => DecodeMode::WeFax240,
            "sstv" => DecodeMode::Sstv,
            "navtex" => DecodeMode::Navtex,
            "sitorb" | "sitor-b" | "amtor-b" | "amtor" => DecodeMode::SitorB,
            "amtorarq" | "amtor-arq" | "sitora" | "sitor-a" => DecodeMode::AmtorArq,
            "signalling" | "signaling" | "dtmf" | "sig" => DecodeMode::Signalling,
            "dcf77" | "dcf" | "time" => DecodeMode::Dcf77,
            "wwvb" | "wwvb-iq" => DecodeMode::Wwvb,
            "wwv" | "wwv-iq" | "wwvh" => DecodeMode::Wwv,
            "msf" | "msf-iq" => DecodeMode::Msf,
            "jjy" | "jjy-iq" => DecodeMode::Jjy,
            "bpc" | "bpc-iq" => DecodeMode::Bpc,
            "lora" | "lora-css" | "css" => DecodeMode::Lora,
            "dab" | "dab-mode-i" | "dab-mode1" => DecodeMode::Dab,
            "dvbt" | "dvb-t" | "dvb" | "dvb-t-multiscreen" => DecodeMode::Dvbt,
            "dvbt2" | "dvb-t2" | "dvb-t2-multiscreen" => DecodeMode::Dvbt2,
            "ism" | "ism433" | "ism864" | "ism868" | "433" | "864" | "868" | "sensors" | "weather"
            | "tpms" => DecodeMode::Ism,
            "tetra" | "tetra-sb" | "tetra-bsch" => DecodeMode::Tetra,
            "vor" | "vor-nav" | "nav" => DecodeMode::Vor,
            "ils" | "ils-loc" | "ilsloc" | "localizer" => DecodeMode::IlsLoc,
            "ils-gs" | "ilsgs" | "glideslope" | "glide-slope" => DecodeMode::IlsGs,
            "marker" | "marker-beacon" | "mb" => DecodeMode::Marker,
            "freedv" | "freedv1600" | "freedv-1600" | "fdmdv" => DecodeMode::FreeDv,
            "freedv700c" | "freedv-700c" | "freedv700" | "cohpsk" => DecodeMode::FreeDv700C,
            "freedv700d" | "freedv-700d" | "freedv700-d" | "freedv-ofdm" => DecodeMode::FreeDv700D,
            "pactor" | "pactor1" | "pactor-1" => DecodeMode::Pactor,
            "fsk441" | "fsk-441" | "meteor" => DecodeMode::Fsk441,
            "digital" | "dv" | "dmr" | "p25" | "nxdn" | "dstar" | "fusion" | "m17" => DecodeMode::DigitalVoice,
            _ => return None,
        })
    }

    /// ACARS is amplitude modulated, so the channel needs an AM detector
    /// instead of the FM discriminator used by every other mode.
    pub fn uses_am(self) -> bool {
        matches!(self, Self::Acars | Self::Am)
    }

    pub fn baud(self) -> f64 {
        match self {
            Self::Aprs1200 | Self::Ax25_1200 => 1200.0,
            Self::Packet9600 => 9600.0,
            Self::Ax25_300 => 300.0,
            Self::Pocsag => 1200.0,
            Self::Flex => 1600.0,
            Self::Ermes => 6250.0,
            Self::Acars => 2400.0,
            Self::DigitalVoice => 4800.0,
            Self::FreeDv => 1600.0,
            Self::FreeDv700C => 700.0,
            Self::FreeDv700D => 700.0,
            Self::Fsk441 => 441.0,
            Self::Pactor => 200.0,
            Self::Psk63F => 62.5,
            Self::Psk125R => 125.0,
            Self::Psk250R => 250.0,
            Self::Psk500R => 500.0,
            Self::Psk1000R => 1000.0,
            Self::Psk4x63R => 62.5,
            Self::Psk5x63R => 62.5,
            Self::Psk10x63R => 62.5,
            Self::Psk4x125R => 125.0,
            Self::Psk5x125R => 125.0,
            Self::Psk10x125R => 125.0,
            Self::Psk2x250R => 250.0,
            Self::Psk3x250R => 250.0,
            Self::Psk5x250R => 250.0,
            Self::Psk2x500R => 500.0,
            Self::Psk3x500R => 500.0,
            Self::Psk2x800R => 800.0,
            Self::Psk6x250 | Self::Psk6x250R => 250.0,
            Self::Psk2x500 => 500.0,
            Self::Psk2x800 => 800.0,
            Self::Psk20x63R | Self::Psk32x63R => 62.5,
            Self::Psk16x125R => 125.0,
            Self::Psk7x250R => 250.0,
            Self::Psk4x500R => 500.0,
            Self::Psk12x125R => 125.0,
            Self::Psk2x1000R | Self::Psk2x1000 => 1000.0,
            Self::Psk12x125 => 125.0,
            Self::Psk4x500 => 500.0,
            Self::Ofdm2000 | Self::Ofdm3500 => 250.0,
            Self::Ofdm500F => 62.5,
            Self::Ofdm750F | Self::Ofdm2000F => 125.0,
            Self::Psk8_125 => 125.0,
            Self::Psk8_250 => 250.0,
            Self::Psk8_500 => 500.0,
            Self::Psk8_1000 => 1000.0,
            Self::Psk8_125F | Self::Psk8_125FL => 125.0,
            Self::Psk8_250F | Self::Psk8_250FL => 250.0,
            Self::Psk8_500F => 500.0,
            Self::Psk8_1000F => 1000.0,
            Self::Psk8_1200F => 16_000.0 / 13.0,
            // Not meaningful for analogue voice; no packet length is derived.
            Self::Nfm
            | Self::Am
            | Self::Wfm
            | Self::Usb
            | Self::Lsb
            | Self::Dsb
            | Self::Same
            | Self::Ais
            | Self::Dsc
            | Self::Mpt1327
            | Self::Mdc1200
            | Self::Cw
            | Self::Qrss
            | Self::Qrss10
            | Self::Rtty
            | Self::Rtty50
            | Self::Rtty75
            | Self::Rtty100
            | Self::Ascii
            | Self::Ascii300
            | Self::Psk31
            | Self::Psk63
            | Self::Psk125
            | Self::Qpsk31
            | Self::Qpsk63
            | Self::Qpsk125
            | Self::Psk250
            | Self::Psk500
            | Self::Psk1000
            | Self::Qpsk250
            | Self::Qpsk500
            | Self::Qpsk1000
            | Self::Ft8
            | Self::Ft4
            | Self::Ft2
            | Self::Fst4
            | Self::Fst4w
            | Self::Q65
            | Self::Wspr
            | Self::Wspr15
            | Self::Jt9
            | Self::Jt65
            | Self::Jt65B
            | Self::Jt65C
            | Self::Jt4
            | Self::Jt4B
            | Self::Jt4C
            | Self::Jt4D
            | Self::Jt4E
            | Self::Js8
            | Self::Msk144
            | Self::Fsq1_5
            | Self::Fsq2
            | Self::Fsq3
            | Self::Fsq4_5
            | Self::Fsq6
            | Self::Ifkp
            | Self::Fmt
            | Self::Olivia
            | Self::Contestia
            | Self::Olivia8_250
            | Self::Olivia16_1000
            | Self::Olivia32_1000
            | Self::Contestia8_250
            | Self::Contestia32_1000
            | Self::Olivia8_500
            | Self::Olivia32_500
            | Self::Olivia64_500
            | Self::Olivia64_1000
            | Self::Olivia64_2000
            | Self::Contestia8_500
            | Self::Contestia32_500
            | Self::Contestia64_500
            | Self::Contestia64_1000
            | Self::Contestia64_2000
            | Self::Olivia4_125
            | Self::Olivia4_250
            | Self::Olivia4_500
            | Self::Olivia4_1000
            | Self::Olivia4_2000
            | Self::Olivia8_125
            | Self::Olivia8_1000
            | Self::Olivia8_2000
            | Self::Olivia16_500
            | Self::Olivia16_2000
            | Self::Olivia32_2000
            | Self::Contestia4_125
            | Self::Contestia4_250
            | Self::Contestia4_500
            | Self::Contestia4_1000
            | Self::Contestia4_2000
            | Self::Contestia8_125
            | Self::Contestia8_1000
            | Self::Contestia8_2000
            | Self::Contestia16_250
            | Self::Contestia16_500
            | Self::Contestia16_1000
            | Self::Contestia16_2000
            | Self::Contestia32_2000
            | Self::Mt63
            | Self::Mt63_500
            | Self::Mt63_2000
            | Self::Mt63_500L
            | Self::Mt63_1000L
            | Self::Mt63_2000L
            | Self::Throb1
            | Self::Throb2
            | Self::Throb4
            | Self::ThrobX1
            | Self::ThrobX2
            | Self::ThrobX4
            | Self::Mfsk4
            | Self::Mfsk8
            | Self::Mfsk11
            | Self::Mfsk16
            | Self::Mfsk22
            | Self::Mfsk31
            | Self::Mfsk32
            | Self::Mfsk64
            | Self::Mfsk64L
            | Self::Mfsk128
            | Self::Mfsk128L
            | Self::Thor16
            | Self::Thor5
            | Self::Thor8
            | Self::Thor4
            | Self::Thor11
            | Self::Thor22
            | Self::ThorMicro
            | Self::Thor25x4
            | Self::Thor50x1
            | Self::Thor50x2
            | Self::Thor100
            | Self::Dominoex16
            | Self::Dominoex5
            | Self::Dominoex8
            | Self::Dominoex4
            | Self::Dominoex11
            | Self::Dominoex22
            | Self::Dominoex44
            | Self::Dominoex88
            | Self::DominoexMicro
            | Self::WeFax
            | Self::WeFax288
            | Self::WeFaxDwd
            | Self::WeFax288_120
            | Self::WeFax576_60
            | Self::WeFax90
            | Self::WeFax240
            | Self::Adsb
            | Self::Hell
            | Self::HellSlow
            | Self::HellX5
            | Self::HellX9
            | Self::Fskh245
            | Self::Fskh105
            | Self::Hell80
            | Self::Apt
            | Self::Vdl2
            | Self::Dcf77
            | Self::Wwvb
            | Self::Wwv
            | Self::Msf
            | Self::Jjy
            | Self::Bpc
            | Self::Lora
            | Self::Dab
            | Self::Dvbt
            | Self::Dvbt2
            | Self::Tetra
            | Self::Vor
            | Self::IlsLoc
            | Self::IlsGs
            | Self::Marker
            | Self::Ism
            | Self::Sstv
            | Self::Navtex
            | Self::SitorB
            | Self::AmtorArq
            | Self::Signalling => 0.0,
        }
    }
}

/// Protocol-specific decode result.  AX.25 packets keep their existing fields
/// on [`DecodedPacket`]; the batch protocols carry the library's message
/// structs so the detail pane can render every recovered field.
#[derive(Clone)]
pub enum ProtocolRecord {
    Ax25,
    Pocsag(PocsagMessage),
    Flex(FlexMessage),
    Acars(AcarsMessage),
    Dv(DvFrame),
    /// Other decoded protocols (SAME, AIS, CW, RTTY, ...) carrying a generic
    /// field list and optional map position.
    Generic(GenericProtocol),
    /// A decoded SSTV picture kept in memory for display/export.
    Sstv(SstvImage),
    /// A decoded Feld-Hell grayscale strip kept in memory.
    Hell(HellImage),
    /// A decoded NOAA APT grayscale strip kept in memory.
    Apt(AptImage),
    /// A decoded HF weather facsimile grayscale strip kept in memory.
    WeFax(WeFaxImage),
    /// A decoded IFKP still image (avatar / colour / greyscale).
    IfkpImage(IfkpImage),
    FsqImage(FsqImage),
    /// A batch-protocol packet restored from a previous session: only the
    /// feed fields survive, not the decoder's native message struct.
    Restored(RestoredProtocol),
}

/// One stream-audio service announced in the DAB FIC, used by the UI service
/// picker.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DabServiceChoice {
    pub service_id: u32,
    pub label: String,
    pub codec: Option<DabAudioCodec>,
    pub bitrate_kbps: u16,
    pub subchannel: Option<u8>,
}

/// Generic protocol record for the lighter-weight decoders.
#[derive(Clone, Debug)]
pub struct GenericProtocol {
    pub protocol: String,
    pub fields: Vec<(String, String)>,
    pub position: Option<(f64, f64)>,
    /// DAB ensemble services (empty for all other protocols).
    pub dab_services: Vec<DabServiceChoice>,
}

/// What a restored batch packet keeps of its protocol.
#[derive(Clone, Debug)]
pub struct RestoredProtocol {
    /// Short protocol name as it was shown live (e.g. "POCSAG", "DMR").
    pub protocol: String,
    /// Digital-voice GNSS latitude/longitude, when the saved packet had one.
    pub position: Option<(f64, f64)>,
    /// Audio passband offset (Hz) for weak-signal/range decoders, when saved.
    pub audio_freq_hz: Option<f64>,
}

impl ProtocolRecord {
    /// Short protocol name for feed headers and hover text.
    pub fn name(&self) -> &str {
        match self {
            Self::Ax25 => "AX.25",
            Self::Pocsag(_) => "POCSAG",
            Self::Flex(_) => "FLEX",
            Self::Acars(_) => "ACARS",
            Self::Dv(frame) => frame.mode.as_str(),
            Self::Generic(generic) => &generic.protocol,
            Self::Sstv(_) => "SSTV",
            Self::Hell(_) => "HELL",
            Self::Apt(_) => "APT",
            Self::WeFax(_) => "WEFAX",
            Self::IfkpImage(_) => "IFKP",
            Self::FsqImage(_) => "FSQ",
            Self::Restored(restored) => &restored.protocol,
        }
    }

    pub fn is_ax25(&self) -> bool {
        matches!(self, Self::Ax25)
    }

    pub fn is_pager(&self) -> bool {
        match self {
            Self::Pocsag(_) | Self::Flex(_) => true,
            Self::Generic(generic) => generic.protocol == "ERMES",
            Self::Restored(restored) => {
                matches!(restored.protocol.as_str(), "POCSAG" | "FLEX" | "ERMES")
            }
            _ => false,
        }
    }

    pub fn is_acars(&self) -> bool {
        match self {
            Self::Acars(_) => true,
            Self::Restored(restored) => restored.protocol == "ACARS",
            _ => false,
        }
    }

    pub fn is_digital_voice(&self) -> bool {
        match self {
            Self::Dv(_) => true,
            Self::Generic(generic) => generic.protocol == "FreeDV",
            Self::Restored(restored) => matches!(
                restored.protocol.as_str(),
                "DMR"
                    | "P25 Phase 1"
                    | "P25 Phase 2"
                    | "NXDN"
                    | "D-STAR"
                    | "System Fusion"
                    | "M17"
                    | "dPMR"
                    | "FreeDV"
            ),
            _ => false,
        }
    }
}

#[derive(Clone, Debug)]
pub struct DecodeConfig {
    pub mode: DecodeMode,
    /// CRC-aided repair level, 0..=4.
    pub fix_level: u8,
    /// Include the slower Dire Wolf A+ detector bank.
    pub aplus: bool,
    /// Keep frames whose NMEA checksum is wrong (off by default).
    pub allow_bad_checksums: bool,
    /// Per-protocol options for the windowed batch decoders.
    pub options: ProtocolOptions,
}

impl Default for DecodeConfig {
    fn default() -> Self {
        Self {
            mode: DecodeMode::Aprs1200,
            fix_level: 2,
            aplus: false,
            allow_bad_checksums: false,
            options: ProtocolOptions::default(),
        }
    }
}

/// Per-protocol options for the windowed batch decoders (POCSAG, FLEX,
/// digital voice).  An empty list means "try everything".
#[derive(Clone, Debug, PartialEq)]
pub struct ProtocolOptions {
    /// POCSAG symbol-timing phases.
    pub pocsag_phases: usize,
    /// POCSAG bit rates, from 512, 1200 and 2400.
    pub pocsag_bauds: Vec<u32>,
    /// FLEX: include pages whose BCH check failed.
    pub flex_invalid: bool,
    /// Digital-voice modes; empty means every mode.
    pub dv_modes: Vec<wavecore::dv::DvMode>,
    /// P25 Phase 2 scrambler seed as `WACN:SYSID:NAC`; empty means none.
    pub p25_seed: String,
    /// Batch decode window, seconds (1..=30).
    pub batch_window_s: f64,
    /// Advance between batch windows, seconds (0.25..=window).
    pub batch_hop_s: f64,
    /// Q65 T/R period in seconds (15/30/60/120/300).
    pub q65_period_s: u32,
    /// Q65 submode: 0=A, 1=B, 2=C, 3=D, 4=E.
    pub q65_submode: u8,
    /// FST4 T/R period in seconds (15/30/60/120/300/900/1800).
    pub fst4_period_s: u32,
    /// FST4W T/R period in seconds (120/300/900/1800).
    pub fst4w_period_s: u32,
    /// FT4 multi-pass decode passes (1..=4).
    pub ft4_passes: u8,
    /// JS8Call multi-pass decode passes (1..=4).
    pub js8_passes: u8,
    /// JT9 submode A-H (0..=7); tone spacing doubles per step (wide modes).
    pub jt9_submode: u8,
    /// LoRa spreading factor 7..=12 (125 kHz bandwidth).
    pub lora_sf: u8,
    /// LoRa low-data-rate optimisation (LDRO) symbol mode.
    pub lora_ldro: bool,
    /// LoRa implicit-header mode (uses the configured length/coding/CRC).
    pub lora_implicit: bool,
    /// LoRa implicit-header payload length in bytes (1..=255).
    pub lora_payload_len: u8,
    /// LoRa implicit-header coding rate field (1=4/5 .. 4=4/8).
    pub lora_coding_rate: u8,
    /// LoRa implicit-header payload CRC enable.
    pub lora_crc: bool,
    /// DAB/DAB+ audio service: empty = auto (first stream audio service),
    /// otherwise a service id (decimal or 0x hex) or a label substring.
    pub dab_service: String,
    /// FMT: expected reference tone audio frequency (Hz).
    pub fmt_expected_hz: f64,
    /// FMT: measurement averaging window (seconds).
    pub fmt_window_s: f64,
    /// SSTV: manual mode override (empty = auto-detect from VIS).
    pub sstv_mode: String,
    /// SSTV: estimate the passband offset from the VIS leader.
    pub sstv_auto_calibrate: bool,
    /// SSTV: correct slant/clock skew from the measured sync period.
    pub sstv_slant_correction: bool,
    /// SSTV: manual frequency offset in Hz (positive = tones are high).
    pub sstv_offset_hz: f32,
}

impl Default for ProtocolOptions {
    fn default() -> Self {
        Self {
            pocsag_phases: 8,
            pocsag_bauds: vec![512, 1200, 2400],
            flex_invalid: false,
            dv_modes: Vec::new(),
            p25_seed: String::new(),
            batch_window_s: BATCH_WINDOW_S,
            batch_hop_s: BATCH_HOP_S,
            q65_period_s: 15,
            q65_submode: 0,
            fst4_period_s: 15,
            fst4w_period_s: 120,
            ft4_passes: 1,
            js8_passes: 1,
            jt9_submode: 0,
            lora_sf: 7,
            lora_ldro: false,
            lora_implicit: false,
            lora_payload_len: 1,
            lora_coding_rate: 1,
            lora_crc: true,
            dab_service: String::new(),
            fmt_expected_hz: 1_000.0,
            fmt_window_s: 2.0,
            sstv_mode: String::new(),
            sstv_auto_calibrate: true,
            sstv_slant_correction: true,
            sstv_offset_hz: 0.0,
        }
    }
}

/// Clamped window and hop for the batch decoders.  The hop may not exceed
/// the window (which would skip audio), and a shorter window must still hold
/// a burst.
pub fn batch_timing(options: &ProtocolOptions) -> (f64, f64) {
    let window = options.batch_window_s.clamp(1.0, 30.0);
    let hop = options.batch_hop_s.clamp(0.25, window);
    (window, hop)
}

impl ProtocolOptions {
    pub fn pocsag(&self) -> PocsagConfig {
        let mut config = PocsagConfig::default();
        config.phases = self.pocsag_phases.clamp(1, 256);
        let bauds = self
            .pocsag_bauds
            .iter()
            .filter_map(|baud| match baud {
                512 => Some(PocsagBaud::B512),
                1200 => Some(PocsagBaud::B1200),
                2400 => Some(PocsagBaud::B2400),
                _ => None,
            })
            .collect::<Vec<_>>();
        if !bauds.is_empty() {
            config.bauds = bauds;
        }
        config
    }

    pub fn flex(&self) -> FlexConfig {
        FlexConfig {
            include_invalid: self.flex_invalid,
            ..FlexConfig::default()
        }
    }

    pub fn dv(&self) -> DvConfig {
        DvConfig {
            modes: self.dv_modes.clone(),
            p25p2_seed: wavecore::dv::p25p2::parse_seed(&self.p25_seed).ok(),
            ..DvConfig::default()
        }
    }

    /// Why the P25 seed text is unusable, or `None` when it is empty or valid.
    pub fn p25_seed_error(&self) -> Option<String> {
        if self.p25_seed.trim().is_empty() {
            None
        } else {
            wavecore::dv::p25p2::parse_seed(&self.p25_seed).err()
        }
    }

    /// Resolve the SSTV decoder options (mode override + calibration).
    pub fn sstv(&self) -> SstvOptions {
        let mode = if self.sstv_mode.trim().is_empty() {
            None
        } else {
            wavecore::sstv::mode_from_name(&self.sstv_mode)
        };
        SstvOptions {
            mode,
            auto_calibrate: self.sstv_auto_calibrate,
            frequency_offset_hz: self.sstv_offset_hz,
            slant_correction: self.sstv_slant_correction,
            ..SstvOptions::default()
        }
    }

    /// Why the SSTV mode override text is unusable, or `None` if empty/valid.
    pub fn sstv_mode_error(&self) -> Option<String> {
        if self.sstv_mode.trim().is_empty() {
            None
        } else if wavecore::sstv::mode_from_name(&self.sstv_mode).is_some() {
            None
        } else {
            Some(format!("unknown SSTV mode '{}'", self.sstv_mode.trim()))
        }
    }
}

/// A decoded frame plus everything the UI needs to explain it.
#[derive(Clone)]
pub struct DecodedPacket {
    pub id: u64,
    /// Local wall-clock time of emission, HH:MM:SS.mmm (compact feed display).
    pub received_at: String,
    /// UTC emission time in RFC 3339 format, for exports/GPX.
    pub received_utc: String,
    /// Seconds since the audio stream started.
    pub stream_time_s: f64,
    /// Absolute audio sample index of the burst start (for replay).
    pub audio_start: u64,
    pub audio_len: u64,
    pub source: String,
    pub dest: String,
    pub digipeaters: Vec<(String, bool)>,
    pub payload: String,
    pub aprs: AprsPacket,
    /// True when the payload was a recognised APRS data type.
    pub is_aprs: bool,
    /// AX.25 frame type: UI, I, RR, RNR, REJ, SREJ, SABM, DISC, UA, DM...
    pub frame_type: String,
    pub control: u8,
    pub pid: Option<u8>,
    pub ns: Option<u8>,
    pub nr: Option<u8>,
    pub poll_final: bool,
    pub raw: Vec<u8>,
    pub corrected: bool,
    pub flips: usize,
    pub hypothesis: String,
    pub mean_confidence: f32,
    pub min_confidence: f32,
    /// Which DSP channel recovered this packet.
    pub channel_id: u32,
    /// Peak in-channel SNR (dB) observed during the burst.
    pub snr_db: Option<f32>,
    /// Typed weak-signal reception metadata for external reporting (PSK
    /// Reporter).  Absent for restored packets, algorithms without SNR, and
    /// protocols that do not carry station callsigns.
    pub spot: Option<ReceptionSpot>,
    /// False for packets restored from a previous session: the audio is gone.
    pub replay_valid: bool,
    pub mode: DecodeMode,
    /// Protocol-specific data behind this record.
    pub protocol: ProtocolRecord,
    pub center_hz: f64,
    pub channel_offset_hz: f64,
}

/// Tagged origin of a decoded packet.  Snapshots the receiving radio and
/// channel identity at emission so the UI does not have to infer it from a
/// reusable channel bit after the channel may have been removed.
#[derive(Clone, Debug)]
pub struct DecodeSource {
    pub radio_id: u32,
    pub radio_label: String,
    pub channel_uid: u64,
    pub channel_bit: u32,
    pub playback: bool,
    pub center_hz: f64,
}

/// Per-decoder source identity assigned when the decoder is spawned.
#[derive(Clone, Debug)]
pub struct DecodeSourceBase {
    pub radio_id: u32,
    pub radio_label: String,
    pub channel_uid: u64,
    pub playback: bool,
}

/// Packet plus its optional source snapshot (restored/APRS-IS packets have
/// no source).
#[derive(Clone)]
pub struct DecodeEvent {
    pub packet: DecodedPacket,
    pub source: Option<DecodeSource>,
}

/// Event destination used by decoder threads.  `Plain` keeps the legacy
/// untagged sender for tests and standalone tools; `Tagged` wraps packets in
/// a [`DecodeEvent`] with the receiver snapshot.
#[derive(Clone)]
pub enum EventSink {
    Plain(Sender<DecodedPacket>),
    Tagged {
        tx: Sender<DecodeEvent>,
        base: DecodeSourceBase,
    },
}

impl EventSink {
    pub fn send(&self, packet: DecodedPacket) {
        match self {
            EventSink::Plain(tx) => {
                let _ = tx.send(packet);
            }
            EventSink::Tagged { tx, base } => {
                let source = DecodeSource {
                    radio_id: base.radio_id,
                    radio_label: base.radio_label.clone(),
                    channel_uid: base.channel_uid,
                    channel_bit: packet.channel_id,
                    playback: base.playback,
                    center_hz: packet.center_hz,
                };
                let _ = tx.send(DecodeEvent {
                    packet,
                    source: Some(source),
                });
            }
        }
    }
}

impl From<Sender<DecodedPacket>> for EventSink {
    fn from(tx: Sender<DecodedPacket>) -> Self {
        EventSink::Plain(tx)
    }
}

/// Typed reception data from a weak-signal decoder slot, carried to the UI
/// for reporting services such as PSK Reporter.  Values are kept separate
/// from the formatted display fields so uploads never parse UI text.
#[derive(Clone, Debug, PartialEq)]
pub struct ReceptionSpot {
    /// ADIF MODE string (e.g. `FT8`, `WSPR`).
    pub mode: &'static str,
    /// Transmitting callsign as decoded (never an unresolved WSPR hash).
    pub callsign: String,
    /// Maidenhead locator transmitted with the message, if any.
    pub locator: Option<String>,
    /// Audio frequency of the signal within the channel passband (Hz).
    pub audio_freq_hz: f64,
    /// Per-message SNR in a 2500 Hz reference bandwidth (dB).
    pub snr_db: f32,
    /// Start of the transmission slot in UTC Unix seconds.
    pub transmission_unix: f64,
}

/// Format a frequency in Hz as MHz with 1 Hz resolution, keeping at least
/// three decimal places and trimming any extra trailing zeros.
/// Station frequency formatted in MHz for the feed, always with four decimal
/// places (`144.8000`, `14.0755`) so the column's decimal points align, or
/// `—` when no RF frequency is known (APRS-IS).
pub fn format_frequency_mhz(hz: f64) -> String {
    if !hz.is_finite() || hz <= 0.0 {
        return "—".to_owned();
    }
    format!("{:.4}", hz / 1e6)
}

impl DecodedPacket {
    pub fn frequency_hz(&self) -> f64 {
        self.center_hz + self.channel_offset_hz
    }

    /// Audio passband offset of the individual station, for decoders that
    /// monitor a wide range and resolve several signals in one passband
    /// (FT8/JS8/WSPR/Olivia etc.).  `None` for channel-wide protocols such as
    /// APRS, ACARS and digital voice.
    pub fn station_audio_hz(&self) -> Option<f64> {
        if let Some(spot) = &self.spot {
            return Some(spot.audio_freq_hz);
        }
        match &self.protocol {
            ProtocolRecord::Restored(restored) => restored.audio_freq_hz,
            ProtocolRecord::Generic(generic) => generic
                .fields
                .iter()
                .find(|(name, _)| name == "Frequency")
                .and_then(|(_, value)| value.trim().strip_suffix(" Hz"))
                .and_then(|value| value.trim().parse::<f64>().ok()),
            _ => None,
        }
    }

    /// RF frequency of the reported station: the tuned channel frequency plus
    /// the station's audio offset for wide-passband modes, and simply the
    /// tuning frequency for APRS and other channel-wide protocols.
    pub fn station_frequency_hz(&self) -> f64 {
        self.frequency_hz() + self.station_audio_hz().unwrap_or(0.0)
    }

    /// Station frequency formatted in MHz for the feed (e.g. `144.8000` or
    /// `14.0755`), or `—` when no RF frequency is known (APRS-IS).
    pub fn frequency_mhz_text(&self) -> String {
        format_frequency_mhz(self.station_frequency_hz())
    }

    /// Local calendar date of reception in `YYYY-MM-DD` form, matching the
    /// local `received_at` time.
    pub fn received_date(&self) -> String {
        chrono::DateTime::parse_from_rfc3339(&self.received_utc)
            .map(|stamp| {
                stamp
                    .with_timezone(&chrono::Local)
                    .format("%Y-%m-%d")
                    .to_string()
            })
            .unwrap_or_else(|_| "—".to_owned())
    }

    pub fn duration_s(&self) -> f64 {
        self.audio_len as f64 / AUDIO_RATE
    }

    /// `SRC>DEST,DIGI1*,DIGI2:payload` monitor form for AX.25, or a
    /// protocol-native one-line form for the batch decoders.
    pub fn monitor_line(&self) -> String {
        match &self.protocol {
            ProtocolRecord::Ax25 => {
                let mut out = format!("{}>{}", self.source, self.dest);
                if !self.digipeaters.is_empty() {
                    out.push(',');
                    let parts: Vec<String> = self
                        .digipeaters
                        .iter()
                        .map(|(call, used)| {
                            if *used {
                                format!("{call}*")
                            } else {
                                call.clone()
                            }
                        })
                        .collect();
                    out.push_str(&parts.join(","));
                }
                out.push(':');
                out.push_str(&self.payload);
                out
            }
            ProtocolRecord::Pocsag(msg) => {
                let text = msg
                    .alphanumeric
                    .as_deref()
                    .or(msg.numeric.as_deref())
                    .unwrap_or("(tone only)");
                format!(
                    "POCSAG {} baud  addr {} F{}  {}",
                    msg.baud, msg.address, msg.function, text
                )
            }
            ProtocolRecord::Flex(msg) => format!(
                "FLEX {} baud  capcode {}  {}",
                msg.baud, msg.capcode, msg.text
            ),
            ProtocolRecord::Acars(msg) => format!(
                "ACARS {} {} {}: {}",
                msg.address,
                msg.label,
                if msg.downlink { "downlink" } else { "uplink" },
                msg.text
            ),
            ProtocolRecord::Sstv(image) => format!(
                "SSTV {} {}x{}  {} bytes RGB",
                image.mode.name(),
                image.width,
                image.height,
                image.rgb.len()
            ),
            ProtocolRecord::Hell(image) => format!(
                "HELL {}x{}  {} bytes gray",
                image.width,
                image.height,
                image.gray.len()
            ),
            ProtocolRecord::Apt(image) => format!(
                "APT {}x{}  {} bytes gray",
                image.width,
                image.height,
                image.gray.len()
            ),
            ProtocolRecord::WeFax(image) => format!(
                "WEFAX {}x{}  {} bytes gray",
                image.width,
                image.height,
                image.gray.len()
            ),
            ProtocolRecord::IfkpImage(image) => format!(
                "IFKP pic%{} {}x{} {}  {} bytes RGB",
                image.mode,
                image.width,
                image.height,
                if image.color { "colour" } else { "greyscale" },
                image.rgb.len()
            ),
            ProtocolRecord::FsqImage(image) => format!(
                "FSQ pic%{} {}x{} {}  {} bytes RGB",
                image.mode,
                image.width,
                image.height,
                if image.color { "colour" } else { "greyscale" },
                image.rgb.len()
            ),
            ProtocolRecord::Generic(generic) => format!(
                "{}  {}{}",
                generic.protocol,
                if self.source.is_empty() {
                    String::new()
                } else {
                    format!("{} > {}  ", self.source, self.dest)
                },
                self.payload
            ),
            ProtocolRecord::Dv(frame) => format!(
                "{} {}  {}{}",
                frame.mode.as_str(),
                frame.frame_type,
                if self.source.is_empty() {
                    String::new()
                } else {
                    format!("{} > {}  ", self.source, self.dest)
                },
                self.payload
            ),
            ProtocolRecord::Restored(restored) => format!(
                "{} {}  {}{}",
                restored.protocol,
                self.frame_type,
                if self.source.is_empty() {
                    String::new()
                } else {
                    format!("{} > {}  ", self.source, self.dest)
                },
                self.payload
            ),
        }
    }

    /// Path as `A>B,C*` (empty for non-AX.25 protocols).
    pub fn path_text(&self) -> String {
        self.digipeaters
            .iter()
            .map(|(call, used)| {
                if *used {
                    format!("{call}*")
                } else {
                    call.clone()
                }
            })
            .collect::<Vec<_>>()
            .join(",")
    }

    pub fn hex(&self) -> String {
        let mut s = String::with_capacity(self.raw.len() * 3);
        for (i, b) in self.raw.iter().enumerate() {
            if i > 0 {
                s.push(' ');
            }
            s.push_str(&format!("{b:02X}"));
        }
        s
    }
}

#[derive(Default)]
pub struct DecodeStats {
    pub blocks: AtomicU64,
    pub audio_samples: AtomicU64,
    pub frames: AtomicU64,
    pub repaired: AtomicU64,
    pub windows: AtomicU64,
    pub decode_us_total: AtomicU64,
    pub decode_us_max: AtomicU64,
    pub backlog: AtomicU32,
    pub rate_frames_per_min: AtomicU32,
}

impl DecodeStats {
    pub fn frames(&self) -> u64 {
        self.frames.load(Ordering::Relaxed)
    }

    pub fn repaired(&self) -> u64 {
        self.repaired.load(Ordering::Relaxed)
    }

    pub fn mean_decode_us(&self) -> f64 {
        let n = self.blocks.load(Ordering::Relaxed).max(1);
        self.decode_us_total.load(Ordering::Relaxed) as f64 / n as f64
    }

    pub fn max_decode_us(&self) -> u64 {
        self.decode_us_max.load(Ordering::Relaxed)
    }
}

pub struct DecodeHandle {
    pub stats: Arc<DecodeStats>,
    config: Arc<RwLock<DecodeConfig>>,
    stop: Arc<AtomicBool>,
    /// Live channel number stamped onto decoded packets.  Kept atomic so
    /// renumbering the channel strip (after a removal) does not require
    /// restarting the decoder or losing its audio history.
    channel_id: Arc<AtomicU32>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl DecodeHandle {
    pub fn set_config(&self, config: DecodeConfig) {
        *self.config.write() = config;
    }

    pub fn set_channel_id(&self, id: u32) {
        self.channel_id.store(id, Ordering::Relaxed);
    }

    pub fn config(&self) -> DecodeConfig {
        self.config.read().clone()
    }

    pub fn stop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

impl Drop for DecodeHandle {
    fn drop(&mut self) {
        self.stop();
    }
}

/// The per-channel decoder chosen by mode: streaming AX.25, a windowed batch
/// protocol decoder, or monitor-only for analogue voice.
struct FreeDvText {
    decoder: FreeDv1600Decoder,
    group: [f32; 6],
    group_len: usize,
    line: String,
    idle_frames: u32,
    status_frames: u32,
    synced: bool,
    saw_signal: bool,
    snr_db: f32,
    foff_hz: f32,
}

impl FreeDvText {
    fn new() -> Self {
        Self {
            decoder: FreeDv1600Decoder::new(),
            group: [0.0; 6],
            group_len: 0,
            line: String::new(),
            idle_frames: 0,
            status_frames: 0,
            synced: false,
            saw_signal: false,
            snr_db: -30.0,
            foff_hz: 0.0,
        }
    }

    fn status_event(&self, origin_sample: u64, summary: String) -> BatchEvent {
        text_event(
            "FreeDV",
            "FREEDV",
            origin_sample,
            0.0,
            summary,
            vec![
                ("Mode".to_owned(), "FreeDV 1600".to_owned()),
                ("Modulation".to_owned(), "FDMDV 16-carrier DQPSK".to_owned()),
                ("Bitrate".to_owned(), "1600 bit/s (Codec 2 1300)".to_owned()),
                ("Sync".to_owned(), "yes".to_owned()),
                ("SNR".to_owned(), format!("{:.1} dB", self.snr_db)),
                ("CFO".to_owned(), format!("{:.1} Hz", self.foff_hz)),
            ],
        )
    }

    fn flush_line(&mut self, out: &mut Vec<BatchEvent>, origin_sample: u64) {
        let text = std::mem::take(&mut self.line);
        if text.is_empty() {
            return;
        }
        out.push(text_event(
            "FreeDV",
            "FREEDV",
            origin_sample,
            0.0,
            text,
            vec![
                ("Mode".to_owned(), "FreeDV 1600".to_owned()),
                ("Modulation".to_owned(), "FDMDV DQPSK + varicode".to_owned()),
                ("SNR".to_owned(), format!("{:.1} dB", self.snr_db)),
                ("CFO".to_owned(), format!("{:.1} Hz", self.foff_hz)),
            ],
        ));
    }

    fn push(&mut self, samples: &[f32], origin_sample: u64) -> Vec<BatchEvent> {
        let mut out = Vec::new();
        let mut audio8 = Vec::with_capacity(samples.len() / 6 + 1);
        for &sample in samples {
            self.group[self.group_len] = sample;
            self.group_len += 1;
            if self.group_len == 6 {
                let sum: f32 = self.group.iter().sum();
                audio8.push(sum / 6.0);
                self.group_len = 0;
            }
        }
        let frames = self.decoder.process(&audio8);
        for frame in &frames {
            if frame.sync {
                let mut voice = text_event(
                    "FreeDV",
                    "FREEDV-VOICE",
                    origin_sample,
                    0.0,
                    String::new(),
                    vec![(
                        "Codec".to_owned(),
                        format!("Codec 2 1300 ({} Golay corrections)", frame.golay_errors),
                    )],
                );
                voice.raw = frame.payload_bytes.to_vec();
                voice.payload.clear();
                voice.summary.clear();
                voice.lead_s = 0.0;
                voice.duration_s = 0.04;
                voice.fingerprint = fingerprint(&["freedv-voice"], &frame.payload_bytes);
                voice.dedupe_s = 0.0;
                out.push(voice);
            }
            if frame.sync && !self.synced {
                self.synced = true;
                self.status_frames = 0;
                if self.saw_signal {
                    out.push(self.status_event(
                        origin_sample,
                        format!(
                            "FreeDV 1600 lock (SNR {:.1} dB, CFO {:.1} Hz)",
                            self.snr_db, self.foff_hz
                        ),
                    ));
                }
            } else if !frame.sync && self.synced {
                self.synced = false;
                out.push(self.status_event(origin_sample, "FreeDV 1600 sync lost".to_owned()));
            }
            self.snr_db = frame.snr_db;
            self.foff_hz = frame.foff_hz;
            self.saw_signal = true;
            if frame.sync {
                self.status_frames += 1;
                if self.status_frames >= 50 {
                    self.status_frames = 0;
                    out.push(self.status_event(
                        origin_sample,
                        format!(
                            "FreeDV 1600 active (SNR {:.1} dB, CFO {:.1} Hz)",
                            self.snr_db, self.foff_hz
                        ),
                    ));
                }
            }
            if let Some(ch) = frame.text_char {
                self.idle_frames = 0;
                if ch == '\r' || ch == '\n' {
                    self.flush_line(&mut out, origin_sample);
                } else if (0x20..0x7f).contains(&(ch as u32)) {
                    self.line.push(ch);
                    if self.line.len() >= 96 {
                        self.flush_line(&mut out, origin_sample);
                    }
                }
            } else if frame.sync {
                self.idle_frames += 1;
                if !self.line.is_empty() && self.idle_frames >= 50 {
                    self.flush_line(&mut out, origin_sample);
                }
            }
        }
        out
    }
}

struct FreeDv700Text {
    decoder: FreeDv700cDecoder,
    group: [f32; 6],
    group_len: usize,
    synced: bool,
    ratio: f32,
    f_est_hz: f32,
}

impl FreeDv700Text {
    fn new() -> Self {
        Self {
            decoder: FreeDv700cDecoder::new(),
            group: [0.0; 6],
            group_len: 0,
            synced: false,
            ratio: 0.0,
            f_est_hz: 1500.0,
        }
    }

    fn status_event(&self, origin_sample: u64, summary: String) -> BatchEvent {
        text_event(
            "FreeDV",
            "FREEDV700",
            origin_sample,
            0.0,
            summary,
            vec![
                ("Mode".to_owned(), "FreeDV 700C".to_owned()),
                (
                    "Modulation".to_owned(),
                    "COHPSK 7-carrier coherent PSK".to_owned(),
                ),
                ("Bitrate".to_owned(), "700 bit/s (Codec 2 700C)".to_owned()),
                ("Sync".to_owned(), "yes".to_owned()),
                ("Sync ratio".to_owned(), format!("{:.2}", self.ratio)),
                ("Freq est".to_owned(), format!("{:.1} Hz", self.f_est_hz)),
            ],
        )
    }

    fn push(&mut self, samples: &[f32], origin_sample: u64) -> Vec<BatchEvent> {
        let mut out = Vec::new();
        let mut audio8 = Vec::with_capacity(samples.len() / 6 + 1);
        for &sample in samples {
            self.group[self.group_len] = sample;
            self.group_len += 1;
            if self.group_len == 6 {
                let sum: f32 = self.group.iter().sum();
                audio8.push(sum / 6.0);
                self.group_len = 0;
            }
        }
        for frame in self.decoder.process(&audio8) {
            if frame.sync {
                self.ratio = frame.ratio;
                self.f_est_hz = frame.f_est_hz;
                if !self.synced {
                    self.synced = true;
                    out.push(self.status_event(
                        origin_sample,
                        format!(
                            "FreeDV 700C lock (ratio {:.2}, freq {:.1} Hz)",
                            self.ratio, self.f_est_hz
                        ),
                    ));
                }
                let mut voice = text_event(
                    "FreeDV",
                    "FREEDV700-VOICE",
                    origin_sample,
                    0.0,
                    String::new(),
                    vec![(
                        "Codec".to_owned(),
                        "Codec 2 700C (2 x 28-bit frames)".to_owned(),
                    )],
                );
                let mut raw = frame.codec_frame_bytes(0).to_vec();
                raw.extend_from_slice(&frame.codec_frame_bytes(1));
                voice.raw = raw.clone();
                voice.payload.clear();
                voice.summary.clear();
                voice.lead_s = 0.0;
                voice.duration_s = 0.04;
                voice.fingerprint = fingerprint(&["freedv700c-voice"], &raw);
                voice.dedupe_s = 0.0;
                out.push(voice);
            } else if self.synced {
                self.synced = false;
            }
        }
        out
    }
}

struct FreeDv700dText {
    decoder: FreeDv700dDemod,
    group: [f32; 6],
    group_len: usize,
    synced: bool,
    snr_db: f32,
    foff_hz: f32,
    v_code: String,
    v_zeros: u8,
    line: String,
    idle_frames: u32,
    saw_signal: bool,
    status_frames: u32,
}

impl FreeDv700dText {
    fn new() -> Self {
        Self {
            decoder: FreeDv700dDemod::new(),
            group: [0.0; 6],
            group_len: 0,
            synced: false,
            snr_db: -30.0,
            foff_hz: 0.0,
            v_code: String::new(),
            v_zeros: 0,
            line: String::new(),
            idle_frames: 0,
            saw_signal: false,
            status_frames: 0,
        }
    }

    fn varicode_bit(&mut self, bit: bool) -> Option<char> {
        if self.v_code.is_empty() && !bit {
            return None;
        }
        if bit {
            self.v_zeros = 0;
            self.v_code.push('1');
        } else {
            self.v_zeros += 1;
            self.v_code.push('0');
            if self.v_zeros >= 2 {
                let mut code = std::mem::take(&mut self.v_code);
                self.v_zeros = 0;
                code.truncate(code.len().saturating_sub(2));
                if code.is_empty() {
                    return None;
                }
                if let Some(ch) = wavecore::psk31::varicode_char(&code) {
                    return Some(ch);
                }
            }
        }
        if self.v_code.len() > 32 {
            self.v_code.clear();
            self.v_zeros = 0;
        }
        None
    }

    fn flush_line(&mut self, out: &mut Vec<BatchEvent>, origin_sample: u64) {
        let text = std::mem::take(&mut self.line);
        if text.is_empty() {
            return;
        }
        out.push(text_event(
            "FreeDV",
            "FREEDV700D",
            origin_sample,
            0.0,
            text,
            vec![
                ("Mode".to_owned(), "FreeDV 700D".to_owned()),
                ("Modulation".to_owned(), "OFDM + LDPC + varicode".to_owned()),
                ("SNR".to_owned(), format!("{:.1} dB", self.snr_db)),
                ("CFO".to_owned(), format!("{:.1} Hz", self.foff_hz)),
            ],
        ));
    }

    fn status_event(&self, origin_sample: u64, summary: String) -> BatchEvent {
        text_event(
            "FreeDV",
            "FREEDV700D",
            origin_sample,
            0.0,
            summary,
            vec![
                ("Mode".to_owned(), "FreeDV 700D".to_owned()),
                (
                    "Modulation".to_owned(),
                    "OFDM + LDPC (HRA 112/112)".to_owned(),
                ),
                ("Bitrate".to_owned(), "700 bit/s (Codec 2 700C)".to_owned()),
                ("Sync".to_owned(), "yes".to_owned()),
                ("SNR".to_owned(), format!("{:.1} dB", self.snr_db)),
                ("CFO".to_owned(), format!("{:.1} Hz", self.foff_hz)),
            ],
        )
    }

    fn push(&mut self, samples: &[f32], origin_sample: u64) -> Vec<BatchEvent> {
        let mut out = Vec::new();
        let mut audio8 = Vec::with_capacity(samples.len() / 6 + 1);
        for &sample in samples {
            self.group[self.group_len] = sample;
            self.group_len += 1;
            if self.group_len == 6 {
                let sum: f32 = self.group.iter().sum();
                audio8.push(sum / 6.0);
                self.group_len = 0;
            }
        }
        for frame in self.decoder.process(&audio8) {
            if frame.sync && !frame.trial_sync {
                self.snr_db = frame.snr_db;
                self.foff_hz = frame.foff_hz;
                if !self.synced {
                    self.synced = true;
                    self.status_frames = 0;
                    if self.saw_signal {
                        out.push(self.status_event(
                            origin_sample,
                            format!(
                                "FreeDV 700D lock (SNR {:.1} dB, CFO {:.1} Hz, Es/N0 {:.1} dB)",
                                self.snr_db, self.foff_hz, frame.esno_db
                            ),
                        ));
                    }
                }
                self.saw_signal = true;
                self.status_frames += 1;
                if self.status_frames >= 50 {
                    self.status_frames = 0;
                    out.push(self.status_event(
                        origin_sample,
                        format!(
                            "FreeDV 700D active (SNR {:.1} dB, CFO {:.1} Hz)",
                            self.snr_db, self.foff_hz
                        ),
                    ));
                }
                let mut raw = Vec::with_capacity(16);
                for i in 0..4 {
                    raw.extend_from_slice(&frame.codec_frame_bytes(i));
                }
                let mut voice = text_event(
                    "FreeDV",
                    "FREEDV700D-VOICE",
                    origin_sample,
                    0.0,
                    String::new(),
                    vec![
                        (
                            "Codec".to_owned(),
                            "Codec 2 700C (4 x 28-bit frames)".to_owned(),
                        ),
                        (
                            "LDPC".to_owned(),
                            format!(
                                "{} iterations, {} parity checks",
                                frame.ldpc_iterations, frame.parity_checks
                            ),
                        ),
                    ],
                );
                voice.raw = raw.clone();
                voice.payload.clear();
                voice.summary.clear();
                voice.lead_s = 0.0;
                voice.duration_s = 0.16;
                voice.fingerprint = fingerprint(&["freedv700d-voice"], &raw);
                voice.dedupe_s = 0.0;
                out.push(voice);
                for &bit in &frame.text_bits {
                    if let Some(ch) = self.varicode_bit(bit != 0) {
                        self.idle_frames = 0;
                        if ch == '\r' || ch == '\n' {
                            self.flush_line(&mut out, origin_sample);
                        } else if (0x20..0x7f).contains(&(ch as u32)) {
                            self.line.push(ch);
                            if self.line.len() >= 96 {
                                self.flush_line(&mut out, origin_sample);
                            }
                        }
                    }
                }
                self.idle_frames += 1;
                if !self.line.is_empty() && self.idle_frames >= 50 {
                    self.flush_line(&mut out, origin_sample);
                }
            } else if frame.sync {
                self.saw_signal = true;
            } else if self.synced && !frame.sync {
                self.synced = false;
                out.push(self.status_event(origin_sample, "FreeDV 700D sync lost".to_owned()));
            }
        }
        out
    }
}

struct PactorText {
    decoder: PactorDecoder,
    group: [f32; 6],
    group_len: usize,
    session: PactorSession,
}

impl PactorText {
    fn new() -> Self {
        Self {
            decoder: PactorDecoder::new(8_000.0),
            group: [0.0; 6],
            group_len: 0,
            session: PactorSession::new(),
        }
    }

    fn push(&mut self, samples: &[f32], origin_sample: u64) -> Vec<BatchEvent> {
        let mut audio8 = Vec::with_capacity(samples.len() / 6 + 1);
        for &sample in samples {
            self.group[self.group_len] = sample;
            self.group_len += 1;
            if self.group_len == 6 {
                let sum: f32 = self.group.iter().sum();
                audio8.push(sum / 6.0);
                self.group_len = 0;
            }
        }
        let events = self.decoder.push(&audio8);
        self.map_events(events, origin_sample)
    }

    fn flush(&mut self, origin_sample: u64) -> Vec<BatchEvent> {
        let events = self.decoder.flush();
        self.map_events(events, origin_sample)
    }

    fn map_events(
        &mut self,
        events: Vec<wavecore::pactor::PactorEvent>,
        origin_sample: u64,
    ) -> Vec<BatchEvent> {
        let mut out = Vec::new();
        for event in events {
            let frame_type = match event.kind {
                PactorEventKind::Connect => "PACTOR-CONNECT",
                PactorEventKind::ControlSignal => "PACTOR-CTRL",
                PactorEventKind::DataPacket => "PACTOR-DATA",
            };
            let text = event
                .text
                .clone()
                .filter(|t| !t.is_empty())
                .unwrap_or_else(|| event.summary.clone());
            let mut fields = event.fields.clone();
            if let Some(baud) = event.baud {
                fields.push(("Baud".to_owned(), baud.to_string()));
            }
            if let Some(inverted) = event.shift_inverted {
                fields.push((
                    "Shift inverted".to_owned(),
                    if inverted { "yes" } else { "no" }.to_owned(),
                ));
            }
            if let Some(errors) = event.bit_errors {
                fields.push(("Bit errors".to_owned(), errors.to_string()));
            }
            fields.push(("Label".to_owned(), event.label.clone()));
            fields.extend(self.session.observe(&event));
            let mut ev = text_event(
                "PACTOR",
                frame_type,
                origin_sample,
                event.time_s,
                text,
                fields,
            );
            if let Some(called) = event.field("called_call") {
                ev.dest = called.to_owned();
            }
            if let Some(calling) = event.field("calling_call")
                && !calling.is_empty()
            {
                ev.source = calling.to_owned();
            } else if let Some(callsign) = event.field("callsign") {
                ev.source = callsign.to_owned();
            }
            out.push(ev);
        }
        out
    }
}

enum TextEngine {
    Cw(CwDecoder, &'static str),
    Rtty(RttyDecoder, &'static str, &'static str),
    Psk(Psk31Decoder, &'static str, &'static str),
    MultiPsk(MultiPskDecoder, &'static str, &'static str, usize),
    Navtex(NavtexDecoder),
    SitorB(SitorBDecoder),
    AmtorArq(AmtorArqDecoder),
    Signalling(SignallingDecoder),
    Mfsk16(Mfsk16Decoder, &'static str, &'static str, &'static str),
    Thor(Thor16Decoder, &'static str, &'static str),
    Dominoex(DominoexDecoder, &'static str, &'static str),
    Fsq(FsqDecoder, &'static str, &'static str),
    Ifkp(IfkpDecoder),
    Fmt(FmtDecoder),
    FreeDv(FreeDvText),
    FreeDv700(FreeDv700Text),
    FreeDv700D(FreeDv700dText),
    Fsk441(Fsk441Decoder),
    Pactor(PactorText),
}

impl TextEngine {
    #[cfg(test)]
    fn new(mode: DecodeMode) -> Self {
        Self::new_with_options(mode, &ProtocolOptions::default())
    }

    fn new_with_options(mode: DecodeMode, options: &ProtocolOptions) -> Self {
        match mode {
            DecodeMode::Cw => Self::Cw(CwDecoder::new(AUDIO_RATE, &CwConfig::default()), "CW"),
            DecodeMode::Qrss => Self::Cw(
                CwDecoder::new(
                    AUDIO_RATE,
                    &CwConfig {
                        tone_hz: 700.0,
                        wpm: Some(0.4),
                    },
                ),
                "QRSS3",
            ),
            DecodeMode::Qrss10 => Self::Cw(
                CwDecoder::new(
                    AUDIO_RATE,
                    &CwConfig {
                        tone_hz: 700.0,
                        wpm: Some(0.12),
                    },
                ),
                "QRSS10",
            ),
            DecodeMode::Rtty
            | DecodeMode::Rtty50
            | DecodeMode::Rtty75
            | DecodeMode::Rtty100
            | DecodeMode::Ascii
            | DecodeMode::Ascii300 => {
                let ascii = matches!(mode, DecodeMode::Ascii | DecodeMode::Ascii300);
                let (baud, label) = match mode {
                    DecodeMode::Rtty50 => (50.0, "RTTY50"),
                    DecodeMode::Rtty75 => (75.0, "RTTY75"),
                    DecodeMode::Rtty100 => (100.0, "RTTY100"),
                    DecodeMode::Ascii => (110.0, "ASCII"),
                    DecodeMode::Ascii300 => (300.0, "ASCII300"),
                    _ => (45.45, "RTTY"),
                };
                let config = RttyConfig {
                    baud,
                    ascii,
                    ..RttyConfig::default()
                };
                Self::Rtty(
                    RttyDecoder::new(AUDIO_RATE, &config),
                    label,
                    match mode {
                        DecodeMode::Rtty50 => "50",
                        DecodeMode::Rtty75 => "75",
                        DecodeMode::Rtty100 => "100",
                        DecodeMode::Ascii => "110",
                        DecodeMode::Ascii300 => "300",
                        _ => "45.45",
                    },
                )
            }
            DecodeMode::Psk31 => Self::Psk(
                Psk31Decoder::new(AUDIO_RATE, &Psk31Config::default()),
                "PSK31",
                "31.25",
            ),
            DecodeMode::Psk63 => Self::Psk(
                Psk31Decoder::new(
                    AUDIO_RATE,
                    &Psk31Config {
                        tone_hz: 1000.0,
                        baud: 62.5,
                    },
                ),
                "PSK63",
                "62.5",
            ),
            DecodeMode::Psk63F => Self::Psk(
                Psk31Decoder::new_psk63f(
                    AUDIO_RATE,
                    &Psk31Config {
                        tone_hz: 1000.0,
                        baud: 62.5,
                    },
                ),
                "PSK63F",
                "62.5",
            ),
            DecodeMode::Psk125R
            | DecodeMode::Psk250R
            | DecodeMode::Psk500R
            | DecodeMode::Psk1000R => {
                let (baud, label) = match mode {
                    DecodeMode::Psk125R => (125.0, "PSK125R"),
                    DecodeMode::Psk250R => (250.0, "PSK250R"),
                    DecodeMode::Psk500R => (500.0, "PSK500R"),
                    _ => (1000.0, "PSK1000R"),
                };
                Self::Psk(
                    Psk31Decoder::new_psk_r(
                        AUDIO_RATE,
                        baud,
                        &Psk31Config {
                            tone_hz: 1000.0,
                            baud,
                        },
                    ),
                    label,
                    match mode {
                        DecodeMode::Psk125R => "125",
                        DecodeMode::Psk250R => "250",
                        DecodeMode::Psk500R => "500",
                        _ => "1000",
                    },
                )
            }
            DecodeMode::Psk8_125
            | DecodeMode::Psk8_250
            | DecodeMode::Psk8_500
            | DecodeMode::Psk8_1000 => {
                let (baud, label, baud_label) = match mode {
                    DecodeMode::Psk8_125 => (125.0, "8PSK125", "125"),
                    DecodeMode::Psk8_250 => (250.0, "8PSK250", "250"),
                    DecodeMode::Psk8_500 => (500.0, "8PSK500", "500"),
                    _ => (1000.0, "8PSK1000", "1000"),
                };
                Self::Psk(
                    Psk31Decoder::new_8psk(
                        AUDIO_RATE,
                        baud,
                        &Psk31Config {
                            tone_hz: 1000.0,
                            baud,
                        },
                    ),
                    label,
                    baud_label,
                )
            }
            DecodeMode::Psk8_125F
            | DecodeMode::Psk8_125FL
            | DecodeMode::Psk8_250F
            | DecodeMode::Psk8_250FL
            | DecodeMode::Psk8_500F
            | DecodeMode::Psk8_1000F
            | DecodeMode::Psk8_1200F => {
                let (baud, label, ba, is_fl) = match mode {
                    DecodeMode::Psk8_125F => (125.0f64, "8PSK125F", "125", false),
                    DecodeMode::Psk8_125FL => (125.0f64, "8PSK125FL", "125", true),
                    DecodeMode::Psk8_250F => (250.0f64, "8PSK250F", "250", false),
                    DecodeMode::Psk8_250FL => (250.0f64, "8PSK250FL", "250", true),
                    DecodeMode::Psk8_500F => (500.0f64, "8PSK500F", "500", false),
                    DecodeMode::Psk8_1000F => (1000.0f64, "8PSK1000F", "1000", false),
                    _ => (16_000.0 / 13.0, "8PSK1200F", "1200", false),
                };
                let config = Psk31Config {
                    tone_hz: 1000.0,
                    baud,
                };
                let decoder = if is_fl {
                    Psk31Decoder::new_8psk_fl(AUDIO_RATE, baud, &config)
                } else {
                    Psk31Decoder::new_8psk_f(AUDIO_RATE, baud, &config)
                };
                Self::Psk(decoder, label, ba)
            }
            DecodeMode::Psk4x63R
            | DecodeMode::Psk5x63R
            | DecodeMode::Psk10x63R
            | DecodeMode::Psk4x125R
            | DecodeMode::Psk5x125R
            | DecodeMode::Psk10x125R
            | DecodeMode::Psk2x250R
            | DecodeMode::Psk3x250R
            | DecodeMode::Psk5x250R
            | DecodeMode::Psk2x500R
            | DecodeMode::Psk3x500R
            | DecodeMode::Psk2x800R
            | DecodeMode::Psk20x63R
            | DecodeMode::Psk12x125R
            | DecodeMode::Psk2x1000R
            | DecodeMode::Psk32x63R
            | DecodeMode::Psk16x125R
            | DecodeMode::Psk7x250R
            | DecodeMode::Psk4x500R
            | DecodeMode::Psk6x250R => {
                let (baud, carriers, depth, label, ba) = match mode {
                    DecodeMode::Psk4x63R => (62.5, 4, 80, "4X-PSK63R", "62.5"),
                    DecodeMode::Psk5x63R => (62.5, 5, 260, "5X-PSK63R", "62.5"),
                    DecodeMode::Psk10x63R => (62.5, 10, 160, "10X-PSK63R", "62.5"),
                    DecodeMode::Psk4x125R => (125.0, 4, 80, "4X-PSK125R", "125"),
                    DecodeMode::Psk5x125R => (125.0, 5, 160, "5X-PSK125R", "125"),
                    DecodeMode::Psk10x125R => (125.0, 10, 160, "10X-PSK125R", "125"),
                    DecodeMode::Psk2x250R => (250.0, 2, 160, "2X-PSK250R", "250"),
                    DecodeMode::Psk3x250R => (250.0, 3, 160, "3X-PSK250R", "250"),
                    DecodeMode::Psk5x250R => (250.0, 5, 160, "5X-PSK250R", "250"),
                    DecodeMode::Psk2x500R => (500.0, 2, 160, "2X-PSK500R", "500"),
                    DecodeMode::Psk3x500R => (500.0, 3, 160, "3X-PSK500R", "500"),
                    DecodeMode::Psk6x250R => (250.0, 6, 160, "6X-PSK250R", "250"),
                    DecodeMode::Psk20x63R => (62.5, 20, 160, "20X-PSK63R", "62.5"),
                    DecodeMode::Psk12x125R => (125.0, 12, 160, "12X-PSK125R", "125"),
                    DecodeMode::Psk2x1000R => (1000.0, 2, 160, "2X-PSK1000R", "1000"),
                    DecodeMode::Psk32x63R => (62.5, 32, 160, "32X-PSK63R", "62.5"),
                    DecodeMode::Psk16x125R => (125.0, 16, 160, "16X-PSK125R", "125"),
                    DecodeMode::Psk7x250R => (250.0, 7, 160, "7X-PSK250R", "250"),
                    DecodeMode::Psk4x500R => (500.0, 4, 160, "4X-PSK500R", "500"),
                    _ => (800.0, 2, 160, "2X-PSK800R", "800"),
                };
                Self::MultiPsk(
                    MultiPskDecoder::new(
                        AUDIO_RATE,
                        baud,
                        carriers,
                        Some(depth),
                        &Psk31Config {
                            tone_hz: 1500.0,
                            baud,
                        },
                    ),
                    label,
                    ba,
                    carriers,
                )
            }
            DecodeMode::Psk6x250
            | DecodeMode::Psk2x500
            | DecodeMode::Psk2x800
            | DecodeMode::Psk12x125
            | DecodeMode::Psk4x500
            | DecodeMode::Psk2x1000 => {
                let (baud, carriers, label, ba) = match mode {
                    DecodeMode::Psk6x250 => (250.0, 6, "6X-PSK250", "250"),
                    DecodeMode::Psk2x500 => (500.0, 2, "2X-PSK500", "500"),
                    DecodeMode::Psk12x125 => (125.0, 12, "12X-PSK125", "125"),
                    DecodeMode::Psk4x500 => (500.0, 4, "4X-PSK500", "500"),
                    DecodeMode::Psk2x1000 => (1000.0, 2, "2X-PSK1000", "1000"),
                    _ => (800.0, 2, "2X-PSK800", "800"),
                };
                Self::MultiPsk(
                    MultiPskDecoder::new_varicode(
                        AUDIO_RATE,
                        baud,
                        carriers,
                        &Psk31Config {
                            tone_hz: 1500.0,
                            baud,
                        },
                    ),
                    label,
                    ba,
                    carriers,
                )
            }
            DecodeMode::Ofdm2000 | DecodeMode::Ofdm3500 => {
                let (carriers, center, label) = if mode == DecodeMode::Ofdm2000 {
                    (4usize, 1325.0f64, "OFDM2000")
                } else {
                    (7usize, 2250.0f64, "OFDM3500")
                };
                Self::MultiPsk(
                    MultiPskDecoder::new_multi_8psk(
                        AUDIO_RATE,
                        250.0,
                        carriers,
                        2.0,
                        &Psk31Config {
                            tone_hz: center,
                            baud: 250.0,
                        },
                    ),
                    label,
                    "250",
                    carriers,
                )
            }
            DecodeMode::Ofdm500F | DecodeMode::Ofdm750F | DecodeMode::Ofdm2000F => {
                let (baud, carriers, center, label, ba) = match mode {
                    DecodeMode::Ofdm500F => (62.5, 4, 1500.0, "OFDM500F", "62.5"),
                    DecodeMode::Ofdm750F => (125.0, 3, 1500.0, "OFDM750F", "125"),
                    _ => (125.0, 8, 1325.0, "OFDM2000F", "125"),
                };
                let cfg = Psk31Config {
                    tone_hz: center,
                    baud,
                };
                let decoder = match mode {
                    DecodeMode::Ofdm500F => MultiPskDecoder::new_ofdm500f(AUDIO_RATE, &cfg),
                    DecodeMode::Ofdm750F => MultiPskDecoder::new_ofdm750f(AUDIO_RATE, &cfg),
                    _ => MultiPskDecoder::new_ofdm2000f(AUDIO_RATE, &cfg),
                };
                Self::MultiPsk(decoder, label, ba, carriers)
            }
            DecodeMode::Psk125 => Self::Psk(
                Psk31Decoder::new(
                    AUDIO_RATE,
                    &Psk31Config {
                        tone_hz: 1000.0,
                        baud: 125.0,
                    },
                ),
                "PSK125",
                "125",
            ),
            DecodeMode::Psk250 => Self::Psk(
                Psk31Decoder::new(
                    AUDIO_RATE,
                    &Psk31Config {
                        tone_hz: 1000.0,
                        baud: 250.0,
                    },
                ),
                "PSK250",
                "250",
            ),
            DecodeMode::Psk500 => Self::Psk(
                Psk31Decoder::new(
                    AUDIO_RATE,
                    &Psk31Config {
                        tone_hz: 1000.0,
                        baud: 500.0,
                    },
                ),
                "PSK500",
                "500",
            ),
            DecodeMode::Psk1000 => Self::Psk(
                Psk31Decoder::new(
                    AUDIO_RATE,
                    &Psk31Config {
                        tone_hz: 1000.0,
                        baud: 1000.0,
                    },
                ),
                "PSK1000",
                "1000",
            ),
            DecodeMode::Qpsk31 => Self::Psk(
                Psk31Decoder::new_qpsk(AUDIO_RATE, &Psk31Config::default()),
                "QPSK31",
                "31.25",
            ),
            DecodeMode::Qpsk63 => Self::Psk(
                Psk31Decoder::new_qpsk(
                    AUDIO_RATE,
                    &Psk31Config {
                        tone_hz: 1000.0,
                        baud: 62.5,
                    },
                ),
                "QPSK63",
                "62.5",
            ),
            DecodeMode::Qpsk125 => Self::Psk(
                Psk31Decoder::new_qpsk(
                    AUDIO_RATE,
                    &Psk31Config {
                        tone_hz: 1000.0,
                        baud: 125.0,
                    },
                ),
                "QPSK125",
                "125",
            ),
            DecodeMode::Qpsk250 => Self::Psk(
                Psk31Decoder::new_qpsk(
                    AUDIO_RATE,
                    &Psk31Config {
                        tone_hz: 1000.0,
                        baud: 250.0,
                    },
                ),
                "QPSK250",
                "250",
            ),
            DecodeMode::Qpsk500 => Self::Psk(
                Psk31Decoder::new_qpsk(
                    AUDIO_RATE,
                    &Psk31Config {
                        tone_hz: 1000.0,
                        baud: 500.0,
                    },
                ),
                "QPSK500",
                "500",
            ),
            DecodeMode::Qpsk1000 => Self::Psk(
                Psk31Decoder::new_qpsk(
                    AUDIO_RATE,
                    &Psk31Config {
                        tone_hz: 1000.0,
                        baud: 1000.0,
                    },
                ),
                "QPSK1000",
                "1000",
            ),
            DecodeMode::Navtex => {
                Self::Navtex(NavtexDecoder::new(AUDIO_RATE, &NavtexConfig::default()))
            }
            DecodeMode::SitorB => {
                Self::SitorB(SitorBDecoder::new(AUDIO_RATE, &NavtexConfig::default()))
            }
            DecodeMode::AmtorArq => Self::AmtorArq(AmtorArqDecoder::new(AUDIO_RATE)),
            DecodeMode::Signalling => Self::Signalling(SignallingDecoder::new(
                AUDIO_RATE,
                &SignallingConfig {
                    dtmf: true,
                    ctcss: true,
                    selcall: true,
                    dcs: true,
                },
            )),
            DecodeMode::Thor16
            | DecodeMode::Thor5
            | DecodeMode::Thor8
            | DecodeMode::Thor4
            | DecodeMode::Thor11
            | DecodeMode::Thor22
            | DecodeMode::ThorMicro
            | DecodeMode::Thor25x4
            | DecodeMode::Thor50x1
            | DecodeMode::Thor50x2
            | DecodeMode::Thor100 => {
                let (variant, label, baud) = match mode {
                    DecodeMode::Thor16 => (ThorVariant::Thor16, "THOR16", "15.625"),
                    DecodeMode::Thor5 => (ThorVariant::Thor5, "THOR5", "5.383"),
                    DecodeMode::Thor8 => (ThorVariant::Thor8, "THOR8", "7.8125"),
                    DecodeMode::Thor4 => (ThorVariant::Thor4, "THOR4", "3.90625"),
                    DecodeMode::Thor11 => (ThorVariant::Thor11, "THOR11", "10.77"),
                    DecodeMode::Thor22 => (ThorVariant::Thor22, "THOR22", "21.53"),
                    DecodeMode::ThorMicro => (ThorVariant::ThorMicro, "THOR Micro", "2"),
                    DecodeMode::Thor25x4 => (ThorVariant::Thor25x4, "THOR25x4", "25"),
                    DecodeMode::Thor50x1 => (ThorVariant::Thor50x1, "THOR50x1", "50"),
                    DecodeMode::Thor50x2 => (ThorVariant::Thor50x2, "THOR50x2", "50"),
                    _ => (ThorVariant::Thor100, "THOR100", "100"),
                };
                let config = Thor16Config {
                    variant,
                    ..Thor16Config::default()
                };
                Self::Thor(Thor16Decoder::new(AUDIO_RATE, &config), label, baud)
            }
            DecodeMode::Fsq1_5
            | DecodeMode::Fsq2
            | DecodeMode::Fsq3
            | DecodeMode::Fsq4_5
            | DecodeMode::Fsq6 => {
                let (variant, label, baud) = match mode {
                    DecodeMode::Fsq1_5 => (FsqVariant::Fsq1_5, "FSQ-1.5", "1.465"),
                    DecodeMode::Fsq2 => (FsqVariant::Fsq2, "FSQ-2", "1.953"),
                    DecodeMode::Fsq3 => (FsqVariant::Fsq3, "FSQ-3", "2.93"),
                    DecodeMode::Fsq4_5 => (FsqVariant::Fsq4_5, "FSQ-4.5", "3.906"),
                    _ => (FsqVariant::Fsq6, "FSQ-6", "5.859"),
                };
                let config = FsqConfig {
                    variant,
                    ..FsqConfig::default()
                };
                Self::Fsq(FsqDecoder::new(AUDIO_RATE, &config), label, baud)
            }
            DecodeMode::Ifkp => Self::Ifkp(IfkpDecoder::new(AUDIO_RATE, &IfkpConfig::default())),
            DecodeMode::Fmt => Self::Fmt(FmtDecoder::new(
                AUDIO_RATE,
                &FmtConfig {
                    expected_hz: options.fmt_expected_hz,
                    window_s: options.fmt_window_s,
                    ..FmtConfig::default()
                },
            )),
            DecodeMode::Dominoex16
            | DecodeMode::Dominoex5
            | DecodeMode::Dominoex8
            | DecodeMode::Dominoex4
            | DecodeMode::Dominoex11
            | DecodeMode::Dominoex22
            | DecodeMode::Dominoex44
            | DecodeMode::Dominoex88
            | DecodeMode::DominoexMicro => {
                let (variant, label, baud) = match mode {
                    DecodeMode::Dominoex16 => (DominoexVariant::Dominoex16, "DominoEX16", "15.625"),
                    DecodeMode::Dominoex5 => (DominoexVariant::Dominoex5, "DominoEX5", "5.383"),
                    DecodeMode::Dominoex8 => (DominoexVariant::Dominoex8, "DominoEX8", "7.8125"),
                    DecodeMode::Dominoex4 => (DominoexVariant::Dominoex4, "DominoEX4", "3.90625"),
                    DecodeMode::Dominoex11 => (DominoexVariant::Dominoex11, "DominoEX11", "10.77"),
                    DecodeMode::Dominoex22 => (DominoexVariant::Dominoex22, "DominoEX22", "21.53"),
                    DecodeMode::Dominoex44 => (DominoexVariant::Dominoex44, "DominoEX44", "43.07"),
                    DecodeMode::Dominoex88 => (DominoexVariant::Dominoex88, "DominoEX88", "86.13"),
                    _ => (DominoexVariant::DominoexMicro, "DominoEX Micro", "2"),
                };
                let config = DominoexConfig {
                    variant,
                    ..DominoexConfig::default()
                };
                Self::Dominoex(DominoexDecoder::new(AUDIO_RATE, &config), label, baud)
            }
            DecodeMode::Mfsk4
            | DecodeMode::Mfsk8
            | DecodeMode::Mfsk11
            | DecodeMode::Mfsk16
            | DecodeMode::Mfsk22
            | DecodeMode::Mfsk31
            | DecodeMode::Mfsk32
            | DecodeMode::Mfsk64
            | DecodeMode::Mfsk64L
            | DecodeMode::Mfsk128
            | DecodeMode::Mfsk128L => {
                let (variant, label, baud, tones) = match mode {
                    DecodeMode::Mfsk4 => (MfskVariant::Mfsk4, "MFSK4", "3.90625", "32"),
                    DecodeMode::Mfsk8 => (MfskVariant::Mfsk8, "MFSK8", "7.8125", "32"),
                    DecodeMode::Mfsk11 => (MfskVariant::Mfsk11, "MFSK11", "10.77", "16"),
                    DecodeMode::Mfsk16 => (MfskVariant::Mfsk16, "MFSK16", "15.625", "16"),
                    DecodeMode::Mfsk22 => (MfskVariant::Mfsk22, "MFSK22", "21.53", "16"),
                    DecodeMode::Mfsk31 => (MfskVariant::Mfsk31, "MFSK31", "31.25", "8"),
                    DecodeMode::Mfsk32 => (MfskVariant::Mfsk32, "MFSK32", "31.25", "16"),
                    DecodeMode::Mfsk64 => (MfskVariant::Mfsk64, "MFSK64", "62.5", "16"),
                    DecodeMode::Mfsk64L => (MfskVariant::Mfsk64L, "MFSK64L", "62.5", "16"),
                    DecodeMode::Mfsk128 => (MfskVariant::Mfsk128, "MFSK128", "125", "16"),
                    _ => (MfskVariant::Mfsk128L, "MFSK128L", "125", "16"),
                };
                let config = Mfsk16Config {
                    variant,
                    ..Mfsk16Config::default()
                };
                Self::Mfsk16(Mfsk16Decoder::new(AUDIO_RATE, &config), label, baud, tones)
            }
            DecodeMode::FreeDv => Self::FreeDv(FreeDvText::new()),
            DecodeMode::FreeDv700C => Self::FreeDv700(FreeDv700Text::new()),
            DecodeMode::FreeDv700D => Self::FreeDv700D(FreeDv700dText::new()),
            DecodeMode::Fsk441 => {
                Self::Fsk441(Fsk441Decoder::new(AUDIO_RATE, &Fsk441Config::default()))
            }
            DecodeMode::Pactor => Self::Pactor(PactorText::new()),
            other => {
                debug_assert!(false, "text engine requested for {other:?}");
                Self::Cw(CwDecoder::new(AUDIO_RATE, &CwConfig::default()), "CW")
            }
        }
    }

    fn push(&mut self, samples: &[f32], origin_sample: u64) -> Vec<BatchEvent> {
        match self {
            Self::Cw(decoder, label) => decoder
                .push(samples)
                .into_iter()
                .map(|message| {
                    let wpm = if message.wpm < 1.0 {
                        format!("{:.2}", message.wpm)
                    } else {
                        format!("{:.0}", message.wpm)
                    };
                    text_event(
                        label,
                        label,
                        origin_sample,
                        message.time_s,
                        message.text,
                        vec![
                            ("Mode".to_owned(), (*label).to_owned()),
                            ("WPM".to_owned(), wpm),
                        ],
                    )
                })
                .collect(),
            Self::Rtty(decoder, label, baud) => decoder
                .push(samples)
                .into_iter()
                .map(|message| {
                    text_event(
                        label,
                        label,
                        origin_sample,
                        message.time_s,
                        message.text,
                        vec![
                            ("Mode".to_owned(), (*label).to_owned()),
                            ("Baud".to_owned(), (*baud).to_owned()),
                        ],
                    )
                })
                .collect(),
            Self::Psk(decoder, protocol, baud) => decoder
                .push(samples)
                .into_iter()
                .map(|message| {
                    text_event(
                        protocol,
                        protocol,
                        origin_sample,
                        message.time_s,
                        message.text,
                        vec![
                            ("Mode".to_owned(), (*protocol).to_owned()),
                            ("Baud".to_owned(), (*baud).to_owned()),
                        ],
                    )
                })
                .collect(),
            Self::MultiPsk(decoder, protocol, baud, carriers) => decoder
                .push(samples)
                .into_iter()
                .map(|message| {
                    text_event(
                        protocol,
                        protocol,
                        origin_sample,
                        message.time_s,
                        message.text,
                        vec![
                            ("Mode".to_owned(), (*protocol).to_owned()),
                            ("Baud".to_owned(), (*baud).to_owned()),
                            ("Carriers".to_owned(), carriers.to_string()),
                        ],
                    )
                })
                .collect(),
            Self::Navtex(decoder) => decoder
                .push(samples)
                .into_iter()
                .map(|message| navtex_event(&message, origin_sample))
                .collect(),
            Self::SitorB(decoder) => decoder
                .push(samples)
                .into_iter()
                .map(|line| sitor_event(&line, origin_sample))
                .collect(),
            Self::AmtorArq(decoder) => decoder
                .push(samples)
                .into_iter()
                .map(|event| amtor_arq_event(&event, origin_sample))
                .collect(),
            Self::Signalling(decoder) => decoder
                .push(samples)
                .into_iter()
                .map(|event| signalling_event(event, origin_sample))
                .collect(),
            Self::Mfsk16(decoder, label, baud, tones) => decoder
                .push(samples)
                .into_iter()
                .map(|message| {
                    text_event(
                        label,
                        label,
                        origin_sample,
                        message.time_s,
                        message.text,
                        vec![
                            ("Mode".to_owned(), (*label).to_owned()),
                            ("Tones".to_owned(), (*tones).to_owned()),
                            ("Baud".to_owned(), (*baud).to_owned()),
                        ],
                    )
                })
                .collect(),
            Self::Thor(decoder, label, baud) => decoder
                .push(samples)
                .into_iter()
                .map(|message| {
                    text_event(
                        label,
                        label,
                        origin_sample,
                        message.time_s,
                        message.text,
                        vec![
                            ("Mode".to_owned(), (*label).to_owned()),
                            ("Tones".to_owned(), "18".to_owned()),
                            ("Baud".to_owned(), (*baud).to_owned()),
                        ],
                    )
                })
                .collect(),
            Self::Dominoex(decoder, label, baud) => decoder
                .push(samples)
                .into_iter()
                .map(|message| {
                    text_event(
                        label,
                        label,
                        origin_sample,
                        message.time_s,
                        message.text,
                        vec![
                            ("Mode".to_owned(), (*label).to_owned()),
                            ("Tones".to_owned(), "18".to_owned()),
                            ("Baud".to_owned(), (*baud).to_owned()),
                        ],
                    )
                })
                .collect(),
            Self::Fsq(decoder, label, baud) => {
                let mut events: Vec<BatchEvent> = decoder
                    .push(samples)
                    .into_iter()
                    .map(|message| {
                        text_event(
                            label,
                            label,
                            origin_sample,
                            message.time_s,
                            message.text,
                            vec![
                                ("Mode".to_owned(), (*label).to_owned()),
                                ("Tones".to_owned(), "33".to_owned()),
                                ("Baud".to_owned(), (*baud).to_owned()),
                            ],
                        )
                    })
                    .collect();
                events.extend(
                    decoder
                        .take_images()
                        .iter()
                        .map(|image| fsq_image_event(image, origin_sample)),
                );
                if let Some(preview) = decoder.take_preview() {
                    events.push(fsq_image_event(&preview, origin_sample));
                }
                events
            }
            Self::Ifkp(decoder) => {
                let mut events: Vec<BatchEvent> = decoder
                    .push(samples)
                    .into_iter()
                    .map(|message| ifkp_event(&message, origin_sample))
                    .collect();
                events.extend(
                    decoder
                        .take_images()
                        .iter()
                        .map(|image| ifkp_image_event(image, origin_sample)),
                );
                if let Some(preview) = decoder.take_preview() {
                    events.push(ifkp_image_event(&preview, origin_sample));
                }
                events
            }
            Self::FreeDv(decoder) => decoder.push(samples, origin_sample),
            Self::FreeDv700(decoder) => decoder.push(samples, origin_sample),
            Self::FreeDv700D(decoder) => decoder.push(samples, origin_sample),
            Self::Fsk441(decoder) => decoder
                .push(samples)
                .into_iter()
                .map(|message| fsk441_event(&message, origin_sample))
                .collect(),
            Self::Pactor(decoder) => decoder.push(samples, origin_sample),
            Self::Fmt(decoder) => decoder
                .push(samples)
                .into_iter()
                .map(|measurement| fmt_event(&measurement, origin_sample))
                .collect(),
        }
    }

    /// Flush trailing partial lines/images from decoders that buffer them, so
    /// stopping at the end of a recording does not lose the last characters.
    fn flush(&mut self, origin_sample: u64) -> Vec<BatchEvent> {
        match self {
            Self::Cw(decoder, label) => decoder
                .flush()
                .into_iter()
                .map(|message| {
                    let wpm = if message.wpm < 1.0 {
                        format!("{:.2}", message.wpm)
                    } else {
                        format!("{:.0}", message.wpm)
                    };
                    text_event(
                        label,
                        label,
                        origin_sample,
                        message.time_s,
                        message.text,
                        vec![
                            ("Mode".to_owned(), (*label).to_owned()),
                            ("WPM".to_owned(), wpm),
                        ],
                    )
                })
                .collect(),
            Self::Rtty(decoder, label, baud) => decoder
                .flush()
                .into_iter()
                .map(|message| {
                    text_event(
                        label,
                        label,
                        origin_sample,
                        message.time_s,
                        message.text,
                        vec![
                            ("Mode".to_owned(), (*label).to_owned()),
                            ("Baud".to_owned(), (*baud).to_owned()),
                        ],
                    )
                })
                .collect(),
            Self::Psk(decoder, protocol, baud) => decoder
                .flush()
                .into_iter()
                .map(|message| {
                    text_event(
                        protocol,
                        protocol,
                        origin_sample,
                        message.time_s,
                        message.text,
                        vec![
                            ("Mode".to_owned(), (*protocol).to_owned()),
                            ("Baud".to_owned(), (*baud).to_owned()),
                        ],
                    )
                })
                .collect(),
            Self::MultiPsk(decoder, protocol, baud, carriers) => decoder
                .flush()
                .into_iter()
                .map(|message| {
                    text_event(
                        protocol,
                        protocol,
                        origin_sample,
                        message.time_s,
                        message.text,
                        vec![
                            ("Mode".to_owned(), (*protocol).to_owned()),
                            ("Baud".to_owned(), (*baud).to_owned()),
                            ("Carriers".to_owned(), carriers.to_string()),
                        ],
                    )
                })
                .collect(),
            Self::Mfsk16(decoder, label, baud, tones) => decoder
                .flush()
                .into_iter()
                .map(|message| {
                    text_event(
                        label,
                        label,
                        origin_sample,
                        message.time_s,
                        message.text,
                        vec![
                            ("Mode".to_owned(), (*label).to_owned()),
                            ("Tones".to_owned(), (*tones).to_owned()),
                            ("Baud".to_owned(), (*baud).to_owned()),
                        ],
                    )
                })
                .collect(),
            Self::Thor(decoder, label, baud) => decoder
                .flush()
                .into_iter()
                .map(|message| {
                    text_event(
                        label,
                        label,
                        origin_sample,
                        message.time_s,
                        message.text,
                        vec![
                            ("Mode".to_owned(), (*label).to_owned()),
                            ("Tones".to_owned(), "18".to_owned()),
                            ("Baud".to_owned(), (*baud).to_owned()),
                        ],
                    )
                })
                .collect(),
            Self::Dominoex(decoder, label, baud) => decoder
                .flush()
                .into_iter()
                .map(|message| {
                    text_event(
                        label,
                        label,
                        origin_sample,
                        message.time_s,
                        message.text,
                        vec![
                            ("Mode".to_owned(), (*label).to_owned()),
                            ("Tones".to_owned(), "18".to_owned()),
                            ("Baud".to_owned(), (*baud).to_owned()),
                        ],
                    )
                })
                .collect(),
            Self::Fsq(decoder, label, baud) => {
                let mut events: Vec<BatchEvent> = decoder
                    .flush()
                    .into_iter()
                    .map(|message| {
                        text_event(
                            label,
                            label,
                            origin_sample,
                            message.time_s,
                            message.text,
                            vec![
                                ("Mode".to_owned(), (*label).to_owned()),
                                ("Tones".to_owned(), "33".to_owned()),
                                ("Baud".to_owned(), (*baud).to_owned()),
                            ],
                        )
                    })
                    .collect();
                events.extend(
                    decoder
                        .take_images()
                        .iter()
                        .map(|image| fsq_image_event(image, origin_sample)),
                );
                if let Some(preview) = decoder.take_preview() {
                    events.push(fsq_image_event(&preview, origin_sample));
                }
                events
            }
            Self::Ifkp(decoder) => {
                let mut events: Vec<BatchEvent> = decoder
                    .flush()
                    .into_iter()
                    .map(|message| ifkp_event(&message, origin_sample))
                    .collect();
                events.extend(
                    decoder
                        .take_images()
                        .iter()
                        .map(|image| ifkp_image_event(image, origin_sample)),
                );
                if let Some(preview) = decoder.take_preview() {
                    events.push(ifkp_image_event(&preview, origin_sample));
                }
                events
            }
            Self::Pactor(decoder) => decoder.flush(origin_sample),
            Self::Navtex(decoder) => decoder
                .flush()
                .into_iter()
                .map(|message| navtex_event(&message, origin_sample))
                .collect(),
            Self::SitorB(decoder) => decoder
                .flush()
                .into_iter()
                .map(|line| sitor_event(&line, origin_sample))
                .collect(),
            Self::Fmt(decoder) => decoder
                .flush()
                .into_iter()
                .map(|measurement| fmt_event(&measurement, origin_sample))
                .collect(),
            Self::FreeDv(decoder) => {
                let mut out = Vec::new();
                decoder.flush_line(&mut out, origin_sample);
                out
            }
            Self::FreeDv700D(decoder) => {
                let mut out = Vec::new();
                decoder.flush_line(&mut out, origin_sample);
                out
            }
            _ => Vec::new(),
        }
    }
}

thread_local! {
    /// UTC Unix time of sample 0 when replaying a recording whose sidecar
    /// carries `started_utc`.  `None` on live radio, where each slot-timed
    /// engine anchors to the wall clock on its first block.
    static STREAM_UNIX0: std::cell::Cell<Option<f64>> = const { std::cell::Cell::new(None) };
}

fn set_stream_unix0(anchor: Option<f64>) {
    STREAM_UNIX0.with(|cell| cell.set(anchor));
}

/// A wall-clock value consistent with `end_sample` for slot scheduling.
/// For recordings this is anchored to the original UTC timeline so FT8/FT4
/// and friends decode correctly regardless of when playback is started.
fn wall_now_for_sample(end_sample: f64) -> f64 {
    STREAM_UNIX0.with(|cell| match cell.get() {
        Some(anchor) => anchor + end_sample / AUDIO_RATE,
        None => SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_secs_f64(),
    })
}

/// UTC start of the slot that ends at `slot_end_unix` (slot-timed decoders).
fn slot_start_unix(slot_end_unix: f64, slot_s: f64) -> f64 {
    slot_end_unix - slot_s
}

/// Live/replay sample-clock mapping for UTC-slot decoders.
///
/// `wall0` maps audio sample 0 to UTC.  Recording replay uses its fixed
/// sidecar anchor.  On live radio the decoder thread's receipt time includes
/// queueing/scheduling delay, so take a rolling minimum over recent blocks
/// (delay is non-negative) to track sample-clock drift and re-anchor after a
/// large clock jump without chasing transient decode backlogs.
struct SlotClock {
    wall0: f64,
    slot_end_unix: f64,
    initialized: bool,
    recent: std::collections::VecDeque<(f64, f64)>,
}

impl SlotClock {
    const SYNC_WINDOW_S: f64 = 30.0;
    const REANCHOR_S: f64 = 0.02;

    fn new() -> Self {
        Self {
            wall0: 0.0,
            slot_end_unix: 0.0,
            initialized: false,
            recent: std::collections::VecDeque::with_capacity(512),
        }
    }

    fn observe(&mut self, block_start: u64, len: usize, slot_s: f64) {
        let end_sample = block_start.saturating_add(len as u64) as f64;
        let measured = wall_now_for_sample(end_sample) - end_sample / AUDIO_RATE;
        self.observe_measured(end_sample, measured, slot_s);
    }

    fn observe_measured(&mut self, end_sample: f64, measured: f64, slot_s: f64) {
        self.recent.push_back((end_sample, measured));
        while let Some(&(at, _)) = self.recent.front() {
            if at + Self::SYNC_WINDOW_S * AUDIO_RATE < end_sample {
                self.recent.pop_front();
            } else {
                break;
            }
        }
        let candidate = self
            .recent
            .iter()
            .map(|&(_, wall0)| wall0)
            .fold(f64::INFINITY, f64::min);
        if !self.initialized {
            self.initialized = true;
            self.wall0 = candidate;
            self.slot_end_unix = ((self.wall0 + slot_s) / slot_s).ceil() * slot_s;
        } else if (candidate - self.wall0).abs() > Self::REANCHOR_S {
            self.wall0 = candidate;
        }
        // A large discontinuity (for example a suspend/resume or dropped
        // burst) can leave the grid far behind the audio clock; jump to the
        // next boundary instead of walking millions of lost slots.
        let audio_now = self.wall0 + end_sample / AUDIO_RATE;
        if self.slot_end_unix < audio_now - slot_s {
            self.slot_end_unix = (audio_now / slot_s).ceil() * slot_s;
        }
    }

    fn advance(&mut self, slot_s: f64) {
        self.slot_end_unix += slot_s;
    }
}

struct Ft8Engine {
    buffer: Vec<f32>,
    /// Read offset within `buffer`; consumed prefixes are compacted lazily
    /// instead of draining ~20 seconds of audio on every 100 ms block.
    head: usize,
    buffer_start: u64,
    expected_start: u64,
    clock: SlotClock,
}

impl Ft8Engine {
    fn new() -> Self {
        Self {
            buffer: Vec::new(),
            head: 0,
            buffer_start: 0,
            expected_start: 0,
            clock: SlotClock::new(),
        }
    }

    fn push(&mut self, samples: &[f32], block_start: u64) -> Vec<BatchEvent> {
        if !self.buffer.is_empty() && block_start != self.expected_start {
            self.buffer.clear();
            self.head = 0;
            self.buffer_start = block_start;
        }
        self.expected_start = block_start + samples.len() as u64;
        self.clock.observe(block_start, samples.len(), 15.0);
        if self.buffer.is_empty() {
            self.buffer_start = block_start;
        }
        self.buffer.extend_from_slice(samples);
        let mut out = Vec::new();
        let wall0 = self.clock.wall0;
        loop {
            let end_idx = ((self.clock.slot_end_unix - wall0) * AUDIO_RATE).round() as i64;
            let have_until = self.buffer_start as i64 + self.buffer.len() as i64;
            if end_idx > have_until {
                break;
            }
            let start_idx = end_idx - (15.0 * AUDIO_RATE) as i64;
            if start_idx >= self.buffer_start as i64 && end_idx > start_idx {
                let a = (start_idx - self.buffer_start as i64) as usize;
                let b = (end_idx - self.buffer_start as i64) as usize;
                if a >= self.head && b <= self.buffer.len() {
                    let slot = &self.buffer[a..b];
                    let slot_start_unix = slot_start_unix(self.clock.slot_end_unix, 15.0);
                    for message in ft8::decode_ft8(slot, AUDIO_RATE) {
                        out.push(ft8_event(&message, start_idx as u64, slot_start_unix));
                    }
                }
            }
            self.clock.advance(15.0);
        }
        let keep = (20.0 * AUDIO_RATE) as usize;
        let total = self.buffer_start as i64 + self.buffer.len() as i64;
        let keep_abs = total - keep as i64;
        let want = (keep_abs - self.buffer_start as i64).max(0) as usize;
        self.head = self.head.max(want.min(self.buffer.len()));
        if self.head >= (4.0 * AUDIO_RATE) as usize {
            self.buffer.drain(..self.head);
            self.buffer_start += self.head as u64;
            self.head = 0;
        }
        out
    }
}

struct Ft4Engine {
    buffer: Vec<f32>,
    head: usize,
    buffer_start: u64,
    expected_start: u64,
    clock: SlotClock,
    passes: usize,
}

impl Ft4Engine {
    fn new(options: &ProtocolOptions) -> Self {
        Self {
            buffer: Vec::new(),
            head: 0,
            buffer_start: 0,
            expected_start: 0,
            clock: SlotClock::new(),
            passes: options.ft4_passes.clamp(1, 4) as usize,
        }
    }

    fn push(&mut self, samples: &[f32], block_start: u64) -> Vec<BatchEvent> {
        if !self.buffer.is_empty() && block_start != self.expected_start {
            self.buffer.clear();
            self.head = 0;
            self.buffer_start = block_start;
        }
        self.expected_start = block_start + samples.len() as u64;
        self.clock.observe(block_start, samples.len(), 7.5);
        if self.buffer.is_empty() {
            self.buffer_start = block_start;
        }
        self.buffer.extend_from_slice(samples);
        let mut out = Vec::new();
        let wall0 = self.clock.wall0;
        loop {
            let end_idx = ((self.clock.slot_end_unix - wall0) * AUDIO_RATE).round() as i64;
            let have_until = self.buffer_start as i64 + self.buffer.len() as i64;
            if end_idx > have_until {
                break;
            }
            let start_idx = end_idx - (7.5 * AUDIO_RATE) as i64;
            if start_idx >= self.buffer_start as i64 && end_idx > start_idx {
                let a = (start_idx - self.buffer_start as i64) as usize;
                let b = (end_idx - self.buffer_start as i64) as usize;
                if a >= self.head && b <= self.buffer.len() {
                    let slot = &self.buffer[a..b];
                    let slot_start_unix = slot_start_unix(self.clock.slot_end_unix, 7.5);
                    for message in ft8::decode_ft4_passes(slot, AUDIO_RATE, self.passes) {
                        out.push(ft4_event(&message, start_idx as u64, slot_start_unix));
                    }
                }
            }
            self.clock.advance(7.5);
        }
        let keep = (12.0 * AUDIO_RATE) as usize;
        let total = self.buffer_start as i64 + self.buffer.len() as i64;
        let keep_abs = total - keep as i64;
        let want = (keep_abs - self.buffer_start as i64).max(0) as usize;
        self.head = self.head.max(want.min(self.buffer.len()));
        if self.head >= (4.0 * AUDIO_RATE) as usize {
            self.buffer.drain(..self.head);
            self.buffer_start += self.head as u64;
            self.head = 0;
        }
        out
    }
}

/// How long to wait after a completed picture for its trailing FSK callsign
/// ID before emitting the picture on its own.
const SSTV_ID_PAIR_WINDOW_S: f64 = 2.5;

/// A finished SSTV picture waiting briefly for a trailing FSK callsign ID so
/// the picture and ID can be emitted as one packet.
struct PendingSstv {
    image: SstvImage,
    origin_sample: u64,
    deadline_sample: u64,
}

struct SstvEngine {
    decoder: SstvDecoder,
    fsk_id: SstvFskIdDecoder,
    avt: AvtHeaderDecoder,
    origin: Option<u64>,
    live: Option<SstvLive>,
    last_publish: Option<Instant>,
    last_stage: SstvStage,
    pending_image: Option<PendingSstv>,
}

impl SstvEngine {
    fn new(options: &ProtocolOptions, live: Option<SstvLive>) -> Self {
        let decoder = SstvDecoder::with_options(AUDIO_RATE, options.sstv());
        let engine = Self {
            decoder,
            fsk_id: SstvFskIdDecoder::new(AUDIO_RATE),
            avt: AvtHeaderDecoder::new(AUDIO_RATE),
            origin: None,
            live: live.clone(),
            last_publish: None,
            last_stage: SstvStage::Idle,
            pending_image: None,
        };
        if let Some(live) = live {
            let mut g = live.lock();
            *g = SstvLiveState {
                generation: g.generation.wrapping_add(1),
                progress: Some(engine.decoder.progress()),
                ..Default::default()
            };
        }
        engine
    }

    fn record_complete(&mut self, image: SstvImage) {
        let progress = self.decoder.progress();
        if let Some(live) = &self.live {
            let mut g = live.lock();
            g.generation = g.generation.wrapping_add(1);
            g.stage = progress.stage;
            g.progress = Some(progress);
            g.partial = None;
            g.diagnostics = image.diagnostics.clone();
            g.last_complete = Some(image);
        }
        self.last_publish = Some(Instant::now());
        self.last_stage = progress.stage;
    }

    /// Emit the picture that was waiting for a callsign ID (either the wait
    /// timed out, a newer picture arrived, or the stream ended).
    fn emit_pending(&mut self, events: &mut Vec<BatchEvent>) {
        if let Some(pending) = self.pending_image.take() {
            events.push(sstv_event(pending.image, pending.origin_sample));
        }
    }

    /// Attach a decoded FSK callsign ID to the pending picture and emit the
    /// combined packet; standalone IDs (no pending picture) stay SSTV-ID.
    fn handle_id(&mut self, id: SstvFskId, origin_sample: u64, events: &mut Vec<BatchEvent>) {
        let mut paired = false;
        if let Some(mut pending) = self.pending_image.take() {
            pending.image.callsign = Some(id.callsign.clone());
            if let Some(live) = &self.live {
                let mut g = live.lock();
                if let Some(last) = g.last_complete.as_mut() {
                    last.callsign = Some(id.callsign.clone());
                }
                g.callsign = Some(id.callsign.clone());
                g.generation = g.generation.wrapping_add(1);
            }
            events.push(sstv_event(pending.image, pending.origin_sample));
            paired = true;
        }
        if let Some(live) = &self.live {
            let mut g = live.lock();
            g.callsign = Some(id.callsign.clone());
            g.generation = g.generation.wrapping_add(1);
        }
        if !paired {
            events.push(text_event(
                "SSTV-ID",
                "SSTV-ID",
                origin_sample,
                id.time_s,
                id.callsign.clone(),
                vec![("Callsign".to_owned(), id.callsign)],
            ));
        }
    }

    fn publish_live(&mut self, force: bool) {
        if self.live.is_none() {
            return;
        }
        let progress = self.decoder.progress();
        let now = Instant::now();
        let due = force
            || progress.stage != self.last_stage
            || self
                .last_publish
                .is_none_or(|t| now.duration_since(t) >= Duration::from_millis(100));
        if !due {
            return;
        }
        let snapshot = if progress.stage == SstvStage::Image {
            self.decoder.snapshot()
        } else {
            None
        };
        let new_capture = progress.stage == SstvStage::Leader && self.last_stage == SstvStage::Idle;
        if let Some(live) = &self.live {
            let mut g = live.lock();
            g.generation = g.generation.wrapping_add(1);
            g.stage = progress.stage;
            g.progress = Some(progress);
            if new_capture {
                g.diagnostics = SstvDiagnostics::default();
            }
            if let Some(snapshot) = snapshot {
                g.diagnostics = snapshot.diagnostics.clone();
                g.partial = Some(snapshot);
            } else if progress.stage == SstvStage::Idle {
                g.partial = None;
            }
        }
        self.last_publish = Some(now);
        self.last_stage = progress.stage;
    }

    fn push(&mut self, samples: &[f32], block_start: u64) -> Vec<BatchEvent> {
        let origin = *self.origin.get_or_insert(block_start);
        let end_sample = block_start.saturating_add(samples.len() as u64);
        let mut events: Vec<BatchEvent> = Vec::new();
        for image in self.decoder.push(samples) {
            // A newer picture starts before the old ID window expired: emit
            // the older one without an ID first.
            self.emit_pending(&mut events);
            let live_image = image.clone();
            self.record_complete(live_image);
            self.pending_image = Some(PendingSstv {
                image,
                origin_sample: origin,
                deadline_sample: end_sample
                    + (SSTV_ID_PAIR_WINDOW_S * AUDIO_RATE as f64) as u64,
            });
        }
        for id in self.fsk_id.push(samples) {
            self.handle_id(id, origin, &mut events);
        }
        for header in self.avt.push(samples) {
            if let Some(live) = &self.live {
                let mut g = live.lock();
                g.avt = Some(header.clone());
                g.generation = g.generation.wrapping_add(1);
            }
            let summary = format!(
                "AVT header mode {} position {} delay {:.3}s",
                header.mode, header.position, header.delay_s
            );
            events.push(text_event(
                "AVT-HDR",
                "AVT-HDR",
                origin,
                header.time_s,
                summary,
                vec![
                    ("Mode".to_owned(), header.mode.to_string()),
                    ("Position".to_owned(), header.position.to_string()),
                    ("Delay".to_owned(), format!("{:.3} s", header.delay_s)),
                    ("Code".to_owned(), format!("0x{:04X}", header.code)),
                ],
            ));
        }
        if self
            .pending_image
            .as_ref()
            .is_some_and(|pending| end_sample >= pending.deadline_sample)
        {
            self.emit_pending(&mut events);
        }
        self.publish_live(false);
        events
    }

    fn flush(&mut self, origin_sample: u64) -> Vec<BatchEvent> {
        let mut events: Vec<BatchEvent> = Vec::new();
        for image in self.decoder.flush() {
            self.emit_pending(&mut events);
            let live_image = image.clone();
            self.record_complete(live_image);
            self.pending_image = Some(PendingSstv {
                image,
                origin_sample,
                deadline_sample: u64::MAX,
            });
        }
        for id in self.fsk_id.flush() {
            self.handle_id(id, origin_sample, &mut events);
        }
        for header in self.avt.flush() {
            if let Some(live) = &self.live {
                let mut g = live.lock();
                g.avt = Some(header.clone());
                g.generation = g.generation.wrapping_add(1);
            }
            let summary = format!(
                "AVT header mode {} position {} delay {:.3}s",
                header.mode, header.position, header.delay_s
            );
            events.push(text_event(
                "AVT-HDR",
                "AVT-HDR",
                origin_sample,
                header.time_s,
                summary,
                vec![
                    ("Mode".to_owned(), header.mode.to_string()),
                    ("Position".to_owned(), header.position.to_string()),
                    ("Delay".to_owned(), format!("{:.3} s", header.delay_s)),
                    ("Code".to_owned(), format!("0x{:04X}", header.code)),
                ],
            ));
        }
        self.emit_pending(&mut events);
        self.publish_live(true);
        events
    }
}

struct MonitorEngine {
    signalling: Option<SignallingDecoder>,
}

impl MonitorEngine {
    fn new(mode: DecodeMode) -> Self {
        let signalling = (mode == DecodeMode::Nfm).then(|| {
            SignallingDecoder::new(
                AUDIO_RATE,
                &SignallingConfig {
                    dtmf: true,
                    ctcss: true,
                    selcall: true,
                    dcs: true,
                },
            )
        });
        Self { signalling }
    }

    fn push(&mut self, samples: &[f32], origin_sample: u64) -> Vec<BatchEvent> {
        let Some(decoder) = self.signalling.as_mut() else {
            return Vec::new();
        };
        decoder
            .push(samples)
            .into_iter()
            .map(|event| signalling_event(event, origin_sample))
            .collect()
    }
}

/// Item returned when a decode engine flushes trailing buffered state.
enum FlushItem {
    Batch(BatchEvent),
    Ax25(LiveFrame),
}

enum DecodeEngine {
    Ax25(LiveDecoder),
    Batch(BatchEngine),
    Text(TextEngine),
    Sstv(SstvEngine),
    Ft8(Ft8Engine),
    Ft4(Ft4Engine),
    Ft2(Ft2Engine),
    Fst4(Fst4Engine),
    Fst4w(Fst4wEngine),
    Q65(Q65Engine),
    Wspr(WsprEngine),
    Wspr15(Wspr15Engine),
    Jt9(Jt9Engine),
    Jt65(Jt65Engine),
    Jt4(Jt4Engine),
    Js8(Js8Engine),
    Msk144(Msk144Engine),
    Olivia(OliviaEngine),
    Mt63(Mt63Engine),
    Throb(ThrobEngine),
    Hell(HellEngine),
    Apt(AptEngine),
    WeFax(WeFaxEngine),
    Monitor(MonitorEngine),
}

impl DecodeEngine {
    fn for_config(cfg: &DecodeConfig, sstv_live: Option<&SstvLive>) -> Self {
        if cfg.mode.is_analog() {
            // NFM/AM/SSB voice is monitor-only, but NFM channels also run
            // in-band signalling detectors (DTMF, CTCSS).
            Self::Monitor(MonitorEngine::new(cfg.mode))
        } else if cfg.mode.is_batch() {
            Self::Batch(BatchEngine::new(cfg.mode, &cfg.options))
        } else if cfg.mode.is_text_modem() {
            Self::Text(TextEngine::new_with_options(cfg.mode, &cfg.options))
        } else if cfg.mode == DecodeMode::Sstv {
            Self::Sstv(SstvEngine::new(&cfg.options, sstv_live.cloned()))
        } else if cfg.mode == DecodeMode::Ft8 {
            Self::Ft8(Ft8Engine::new())
        } else if cfg.mode == DecodeMode::Ft4 {
            Self::Ft4(Ft4Engine::new(&cfg.options))
        } else if cfg.mode == DecodeMode::Ft2 {
            Self::Ft2(Ft2Engine::new())
        } else if cfg.mode == DecodeMode::Fst4 {
            Self::Fst4(Fst4Engine::new(&cfg.options))
        } else if cfg.mode == DecodeMode::Fst4w {
            Self::Fst4w(Fst4wEngine::new(&cfg.options))
        } else if cfg.mode == DecodeMode::Q65 {
            Self::Q65(Q65Engine::new(&cfg.options))
        } else if cfg.mode == DecodeMode::Wspr {
            Self::Wspr(WsprEngine::new())
        } else if cfg.mode == DecodeMode::Wspr15 {
            Self::Wspr15(Wspr15Engine::new())
        } else if cfg.mode == DecodeMode::Jt9 {
            Self::Jt9(Jt9Engine::new(&cfg.options))
        } else if matches!(
            cfg.mode,
            DecodeMode::Jt65 | DecodeMode::Jt65B | DecodeMode::Jt65C
        ) {
            Self::Jt65(Jt65Engine::new(cfg.mode))
        } else if matches!(
            cfg.mode,
            DecodeMode::Jt4
                | DecodeMode::Jt4B
                | DecodeMode::Jt4C
                | DecodeMode::Jt4D
                | DecodeMode::Jt4E
        ) {
            Self::Jt4(Jt4Engine::new(cfg.mode))
        } else if cfg.mode == DecodeMode::Js8 {
            Self::Js8(Js8Engine::new(&cfg.options))
        } else if cfg.mode == DecodeMode::Msk144 {
            Self::Msk144(Msk144Engine::new())
        } else if matches!(
            cfg.mode,
            DecodeMode::Olivia
                | DecodeMode::Contestia
                | DecodeMode::Olivia8_250
                | DecodeMode::Olivia16_1000
                | DecodeMode::Olivia32_1000
                | DecodeMode::Contestia8_250
                | DecodeMode::Contestia32_1000
                | DecodeMode::Olivia8_500
                | DecodeMode::Olivia32_500
                | DecodeMode::Olivia64_500
                | DecodeMode::Olivia64_1000
                | DecodeMode::Olivia64_2000
                | DecodeMode::Contestia8_500
                | DecodeMode::Contestia32_500
                | DecodeMode::Contestia64_500
                | DecodeMode::Contestia64_1000
                | DecodeMode::Contestia64_2000
                | DecodeMode::Olivia4_125
                | DecodeMode::Olivia4_250
                | DecodeMode::Olivia4_500
                | DecodeMode::Olivia4_1000
                | DecodeMode::Olivia4_2000
                | DecodeMode::Olivia8_125
                | DecodeMode::Olivia8_1000
                | DecodeMode::Olivia8_2000
                | DecodeMode::Olivia16_500
                | DecodeMode::Olivia16_2000
                | DecodeMode::Olivia32_2000
                | DecodeMode::Contestia4_125
                | DecodeMode::Contestia4_250
                | DecodeMode::Contestia4_500
                | DecodeMode::Contestia4_1000
                | DecodeMode::Contestia8_125
                | DecodeMode::Contestia8_1000
                | DecodeMode::Contestia8_2000
                | DecodeMode::Contestia16_250
                | DecodeMode::Contestia16_500
                | DecodeMode::Contestia16_1000
                | DecodeMode::Contestia16_2000
                | DecodeMode::Contestia32_2000
                | DecodeMode::Contestia4_2000
        ) {
            Self::Olivia(OliviaEngine::new(cfg.mode))
        } else if matches!(
            cfg.mode,
            DecodeMode::Mt63
                | DecodeMode::Mt63_500
                | DecodeMode::Mt63_2000
                | DecodeMode::Mt63_500L
                | DecodeMode::Mt63_1000L
                | DecodeMode::Mt63_2000L
        ) {
            Self::Mt63(Mt63Engine::new(cfg.mode))
        } else if matches!(
            cfg.mode,
            DecodeMode::Throb1
                | DecodeMode::Throb2
                | DecodeMode::Throb4
                | DecodeMode::ThrobX1
                | DecodeMode::ThrobX2
                | DecodeMode::ThrobX4
        ) {
            Self::Throb(ThrobEngine::new(cfg.mode))
        } else if cfg.mode == DecodeMode::Hell {
            Self::Hell(HellEngine::new(cfg.mode))
        } else if matches!(
            cfg.mode,
            DecodeMode::HellSlow
                | DecodeMode::HellX5
                | DecodeMode::HellX9
                | DecodeMode::Fskh245
                | DecodeMode::Fskh105
                | DecodeMode::Hell80
        ) {
            Self::Hell(HellEngine::new(cfg.mode))
        } else if cfg.mode == DecodeMode::Apt {
            Self::Apt(AptEngine::new())
        } else if cfg.mode == DecodeMode::WeFax {
            Self::WeFax(WeFaxEngine::new(&WeFaxConfig::default()))
        } else if matches!(
            cfg.mode,
            DecodeMode::WeFax288
                | DecodeMode::WeFaxDwd
                | DecodeMode::WeFax288_120
                | DecodeMode::WeFax576_60
                | DecodeMode::WeFax90
                | DecodeMode::WeFax240
        ) {
            let config = match cfg.mode {
                DecodeMode::WeFaxDwd => WeFaxConfig {
                    shift_hz: 850.0,
                    ..WeFaxConfig::default()
                },
                DecodeMode::WeFax288 => WeFaxConfig {
                    line_rate_lpm: 60.0,
                    width: 904,
                    ..WeFaxConfig::default()
                },
                DecodeMode::WeFax288_120 => WeFaxConfig {
                    line_rate_lpm: 120.0,
                    width: 904,
                    ..WeFaxConfig::default()
                },
                DecodeMode::WeFax90 => WeFaxConfig {
                    line_rate_lpm: 90.0,
                    width: 1809,
                    ..WeFaxConfig::default()
                },
                DecodeMode::WeFax240 => WeFaxConfig {
                    line_rate_lpm: 240.0,
                    width: 1809,
                    ..WeFaxConfig::default()
                },
                _ => WeFaxConfig {
                    line_rate_lpm: 60.0,
                    width: 1809,
                    ..WeFaxConfig::default()
                },
            };
            Self::WeFax(WeFaxEngine::new(&config))
        } else {
            let mut decoder =
                LiveDecoder::with_baud(AUDIO_RATE, cfg.fix_level, cfg.aplus, cfg.mode.baud());
            decoder.set_allow_bad_checksums(cfg.allow_bad_checksums);
            Self::Ax25(decoder)
        }
    }

    /// Flush partial windows/lines/images held by non-batch engines at the
    /// end of a stream. Engines without trailing state return no events.
    fn flush(&mut self, origin_sample: u64) -> Vec<FlushItem> {
        let batch = |events: Vec<BatchEvent>| {
            events.into_iter().map(FlushItem::Batch).collect::<Vec<_>>()
        };
        match self {
            Self::Ax25(decoder) => decoder
                .flush()
                .into_iter()
                .map(FlushItem::Ax25)
                .collect(),
            Self::Batch(engine) => batch(engine.flush()),
            Self::Text(engine) => batch(engine.flush(origin_sample)),
            Self::Sstv(engine) => batch(engine.flush(origin_sample)),
            Self::Hell(engine) => batch(engine.flush(origin_sample)),
            Self::Apt(engine) => batch(engine.flush(origin_sample)),
            Self::WeFax(engine) => batch(engine.flush(origin_sample)),
            Self::Olivia(engine) => batch(engine.flush()),
            Self::Mt63(engine) => batch(engine.flush()),
            Self::Throb(engine) => batch(engine.flush()),
            Self::Msk144(engine) => batch(engine.flush()),
            _ => Vec::new(),
        }
    }
}

/// One contiguous span of demodulated audio captured at a fixed tuning.
#[derive(Clone, Copy, Debug, PartialEq)]
struct TuningSegment {
    start_sample: u64,
    center_hz: f64,
    offset_hz: f64,
}

/// Tuning history along a channel's audio-sample timeline.
///
/// Slot and window decoders buffer audio for seconds or minutes before a
/// result is emitted (for example an FT8 slot decoded at the end of its 15 s
/// period).  If the receiver is retuned meanwhile, the block that happens to
/// trigger decoding carries the new tuning, not the one the signal was heard
/// on.  Recording tuning changes against the sample timeline lets each packet
/// be labelled with the frequency its audio was actually received on.
#[derive(Default)]
struct TuningHistory {
    segments: std::collections::VecDeque<TuningSegment>,
}

impl TuningHistory {
    const MAX_SEGMENTS: usize = 4096;
    const MAX_RETENTION_SAMPLES: u64 = 2 * 60 * 60 * AUDIO_RATE as u64;

    fn observe(&mut self, block: &AudioBlock) {
        let start = block.start_sample;
        // A fresh channel sink restarts the audio timeline from zero.
        if self
            .segments
            .back()
            .is_some_and(|last| start < last.start_sample)
        {
            self.segments.clear();
        }
        let changed = self.segments.back().is_none_or(|last| {
            let old_abs = last.center_hz + last.offset_hz;
            let new_abs = block.center_hz + block.offset_hz;
            (old_abs - new_abs).abs() > 0.5
        });
        if changed {
            self.segments.push_back(TuningSegment {
                start_sample: start,
                center_hz: block.center_hz,
                offset_hz: block.offset_hz,
            });
        }
        let end = start.saturating_add(block.samples.len() as u64);
        while self.segments.len() > 1
            && end.saturating_sub(self.segments[1].start_sample) > Self::MAX_RETENTION_SAMPLES
        {
            self.segments.pop_front();
        }
        while self.segments.len() > Self::MAX_SEGMENTS {
            self.segments.pop_front();
        }
    }

    /// Tuning in effect for `sample` (the nearest earlier segment; the first
    /// segment for samples older than the retained history).
    fn resolve(&self, sample: u64) -> Option<(f64, f64)> {
        let first = self.segments.front()?;
        let chosen = self
            .segments
            .iter()
            .rev()
            .find(|segment| segment.start_sample <= sample)
            .unwrap_or(first);
        Some((chosen.center_hz, chosen.offset_hz))
    }
}

/// Relabel a packet with the tuning that was active when its signal audio was
/// captured, instead of the block that completed decoding it.
fn apply_tuning_history(packet: &mut DecodedPacket, tuning: &TuningHistory) {
    let sample = (packet.stream_time_s.max(0.0) * AUDIO_RATE).round() as u64;
    if let Some((center_hz, offset_hz)) = tuning.resolve(sample) {
        packet.center_hz = center_hz;
        packet.channel_offset_hz = offset_hz;
    }
}

/// Emit flushed engine output with the same packet building and SNR fallback
/// used by the live processing paths.
#[allow(clippy::too_many_arguments)]
fn emit_flush_items(
    items: Vec<FlushItem>,
    origin_sample: u64,
    mode: DecodeMode,
    center_hz: f64,
    offset_hz: f64,
    channel_id: u32,
    next_id: &AtomicU64,
    snr_history: &parking_lot::Mutex<crate::dsp::SnrHistory>,
    stats: &DecodeStats,
    events: &EventSink,
    recent: &mut std::collections::VecDeque<Instant>,
    tuning: Option<&TuningHistory>,
) {
    let image_mode = matches!(
        mode,
        DecodeMode::Sstv
            | DecodeMode::Apt
            | DecodeMode::WeFax
            | DecodeMode::WeFax288
            | DecodeMode::WeFaxDwd
            | DecodeMode::WeFax288_120
            | DecodeMode::WeFax576_60
            | DecodeMode::WeFax90
            | DecodeMode::WeFax240
    );
    for item in items {
        match item {
            FlushItem::Batch(event) => {
                let event_snr = event.snr_db;
                let mut packet = build_batch_packet(
                    event,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    mode,
                    center_hz,
                    offset_hz,
                    channel_id,
                );
                let history = snr_history.lock();
                packet.snr_db = event_snr.or_else(|| {
                    if image_mode {
                        history.peak_in_channel(
                            packet.audio_start,
                            packet.audio_start + packet.audio_len,
                        )
                    } else {
                        history.peak(packet.audio_start, packet.audio_start + packet.audio_len)
                    }
                });
                drop(history);
                emit_packet(stats, events, recent, packet, tuning);
            }
            FlushItem::Ax25(frame) => {
                let mut packet = build_packet(
                    &frame,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    origin_sample,
                    mode,
                    center_hz,
                    offset_hz,
                    channel_id,
                );
                packet.snr_db = snr_history
                    .lock()
                    .peak(packet.audio_start, packet.audio_start + packet.audio_len);
                emit_packet(stats, events, recent, packet, tuning);
            }
        }
    }
}

fn record_decode_time(stats: &DecodeStats, started: Instant, windows: u64) {
    let us = started.elapsed().as_micros() as u64;
    stats.decode_us_total.fetch_add(us, Ordering::Relaxed);
    stats.decode_us_max.fetch_max(us, Ordering::Relaxed);
    if windows > 0 {
        stats.windows.fetch_add(windows, Ordering::Relaxed);
    }
}

fn emit_packet(
    stats: &DecodeStats,
    events: &EventSink,
    recent: &mut std::collections::VecDeque<Instant>,
    mut packet: DecodedPacket,
    tuning: Option<&TuningHistory>,
) {
    if let Some(tuning) = tuning {
        apply_tuning_history(&mut packet, tuning);
    }
    stats.frames.fetch_add(1, Ordering::Relaxed);
    if packet.corrected {
        stats.repaired.fetch_add(1, Ordering::Relaxed);
    }
    recent.push_back(Instant::now());
    let cutoff = Instant::now() - Duration::from_secs(60);
    while recent.front().is_some_and(|t| *t < cutoff) {
        recent.pop_front();
    }
    stats
        .rate_frames_per_min
        .store(recent.len() as u32, Ordering::Relaxed);
    let _ = events.send(packet);
}

#[allow(clippy::too_many_arguments)]
fn process_audio_block(
    engine: &mut DecodeEngine,
    block: AudioBlock,
    cfg: &DecodeConfig,
    origin: &mut Option<u64>,
    stats: &DecodeStats,
    events: &EventSink,
    recent: &mut std::collections::VecDeque<Instant>,
    next_id: &AtomicU64,
    snr_history: &parking_lot::Mutex<crate::dsp::SnrHistory>,
    channel_id: u32,
    tuning: &TuningHistory,
) {
    match engine {
        DecodeEngine::WeFax(engine) => {
            let started = Instant::now();
            let batch_events = engine.push(&block.samples, block.start_sample);
            record_decode_time(stats, started, 0);
            for event in batch_events {
                let event_snr = event.snr_db;
                let mut packet = build_batch_packet(
                    event,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    cfg.mode,
                    block.center_hz,
                    block.offset_hz,
                    channel_id,
                );
                packet.snr_db = event_snr.or_else(|| {
                    snr_history
                        .lock()
                        .peak_in_channel(packet.audio_start, packet.audio_start + packet.audio_len)
                });
                emit_packet(stats, events, recent, packet, Some(tuning));
            }
        }
        DecodeEngine::Monitor(engine) => {
            if engine.signalling.is_some() {
                let origin_sample = *origin.get_or_insert(block.start_sample);
                let started = Instant::now();
                let batch_events = engine.push(&block.samples, origin_sample);
                record_decode_time(stats, started, 0);
                for event in batch_events {
                    let mut packet = build_batch_packet(
                        event,
                        next_id.fetch_add(1, Ordering::Relaxed),
                        cfg.mode,
                        block.center_hz,
                        block.offset_hz,
                        channel_id,
                    );
                    packet.snr_db = snr_history
                        .lock()
                        .peak(packet.audio_start, packet.audio_start + packet.audio_len);
                    emit_packet(stats, events, recent, packet, Some(tuning));
                }
            }
        }
        DecodeEngine::Ax25(decoder) => {
            let origin_sample = *origin.get_or_insert(block.start_sample);
            let started = Instant::now();
            let frames = decoder.process(&block.samples);
            record_decode_time(stats, started, 0);
            for frame in frames {
                let mut packet = build_packet(
                    &frame,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    origin_sample,
                    cfg.mode,
                    block.center_hz,
                    block.offset_hz,
                    channel_id,
                );
                packet.snr_db = snr_history
                    .lock()
                    .peak(packet.audio_start, packet.audio_start + packet.audio_len);
                emit_packet(stats, events, recent, packet, Some(tuning));
            }
        }
        DecodeEngine::Text(engine) => {
            let origin_sample = *origin.get_or_insert(block.start_sample);
            let started = Instant::now();
            let batch_events = engine.push(&block.samples, origin_sample);
            record_decode_time(stats, started, 0);
            for event in batch_events {
                let event_snr = event.snr_db;
                let mut packet = build_batch_packet(
                    event,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    cfg.mode,
                    block.center_hz,
                    block.offset_hz,
                    channel_id,
                );
                packet.snr_db = event_snr.or_else(|| {
                    snr_history
                        .lock()
                        .peak(packet.audio_start, packet.audio_start + packet.audio_len)
                });
                emit_packet(stats, events, recent, packet, Some(tuning));
            }
        }
        DecodeEngine::Sstv(engine) => {
            let started = Instant::now();
            let batch_events = engine.push(&block.samples, block.start_sample);
            record_decode_time(stats, started, 0);
            for event in batch_events {
                let event_snr = event.snr_db;
                let mut packet = build_batch_packet(
                    event,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    cfg.mode,
                    block.center_hz,
                    block.offset_hz,
                    channel_id,
                );
                // SSTV is wideband analog: report in-channel SNR so packet
                // SNR matches the primary live metric and noise bandwidth,
                // not the narrower peak-bin SNR.
                packet.snr_db = event_snr.or_else(|| {
                    snr_history
                        .lock()
                        .peak_in_channel(packet.audio_start, packet.audio_start + packet.audio_len)
                });
                emit_packet(stats, events, recent, packet, Some(tuning));
            }
        }
        DecodeEngine::Ft8(engine) => {
            let started = Instant::now();
            let batch_events = engine.push(&block.samples, block.start_sample);
            record_decode_time(stats, started, 0);
            for event in batch_events {
                let event_snr = event.snr_db;
                let mut packet = build_batch_packet(
                    event,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    cfg.mode,
                    block.center_hz,
                    block.offset_hz,
                    channel_id,
                );
                packet.snr_db = event_snr.or_else(|| {
                    snr_history
                        .lock()
                        .peak(packet.audio_start, packet.audio_start + packet.audio_len)
                });
                emit_packet(stats, events, recent, packet, Some(tuning));
            }
        }
        DecodeEngine::Ft4(engine) => {
            let started = Instant::now();
            let batch_events = engine.push(&block.samples, block.start_sample);
            record_decode_time(stats, started, 0);
            for event in batch_events {
                let event_snr = event.snr_db;
                let mut packet = build_batch_packet(
                    event,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    cfg.mode,
                    block.center_hz,
                    block.offset_hz,
                    channel_id,
                );
                packet.snr_db = event_snr.or_else(|| {
                    snr_history
                        .lock()
                        .peak(packet.audio_start, packet.audio_start + packet.audio_len)
                });
                emit_packet(stats, events, recent, packet, Some(tuning));
            }
        }
        DecodeEngine::Ft2(engine) => {
            let started = Instant::now();
            let batch_events = engine.push(&block.samples, block.start_sample);
            record_decode_time(stats, started, 0);
            for event in batch_events {
                let event_snr = event.snr_db;
                let mut packet = build_batch_packet(
                    event,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    cfg.mode,
                    block.center_hz,
                    block.offset_hz,
                    channel_id,
                );
                packet.snr_db = event_snr.or_else(|| {
                    snr_history
                        .lock()
                        .peak(packet.audio_start, packet.audio_start + packet.audio_len)
                });
                emit_packet(stats, events, recent, packet, Some(tuning));
            }
        }
        DecodeEngine::Fst4(engine) => {
            let started = Instant::now();
            let batch_events = engine.push(&block.samples, block.start_sample);
            record_decode_time(stats, started, 0);
            for event in batch_events {
                let event_snr = event.snr_db;
                let mut packet = build_batch_packet(
                    event,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    cfg.mode,
                    block.center_hz,
                    block.offset_hz,
                    channel_id,
                );
                packet.snr_db = event_snr.or_else(|| {
                    snr_history
                        .lock()
                        .peak(packet.audio_start, packet.audio_start + packet.audio_len)
                });
                emit_packet(stats, events, recent, packet, Some(tuning));
            }
        }
        DecodeEngine::Fst4w(engine) => {
            let started = Instant::now();
            let batch_events = engine.push(&block.samples, block.start_sample);
            record_decode_time(stats, started, 0);
            for event in batch_events {
                let event_snr = event.snr_db;
                let mut packet = build_batch_packet(
                    event,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    cfg.mode,
                    block.center_hz,
                    block.offset_hz,
                    channel_id,
                );
                packet.snr_db = event_snr.or_else(|| {
                    snr_history
                        .lock()
                        .peak(packet.audio_start, packet.audio_start + packet.audio_len)
                });
                emit_packet(stats, events, recent, packet, Some(tuning));
            }
        }
        DecodeEngine::Q65(engine) => {
            let started = Instant::now();
            let batch_events = engine.push(&block.samples, block.start_sample);
            record_decode_time(stats, started, 0);
            for event in batch_events {
                let event_snr = event.snr_db;
                let mut packet = build_batch_packet(
                    event,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    cfg.mode,
                    block.center_hz,
                    block.offset_hz,
                    channel_id,
                );
                packet.snr_db = event_snr.or_else(|| {
                    snr_history
                        .lock()
                        .peak(packet.audio_start, packet.audio_start + packet.audio_len)
                });
                emit_packet(stats, events, recent, packet, Some(tuning));
            }
        }
        DecodeEngine::Wspr(engine) => {
            let started = Instant::now();
            let batch_events = engine.push(&block.samples, block.start_sample);
            record_decode_time(stats, started, 0);
            for event in batch_events {
                let event_snr = event.snr_db;
                let mut packet = build_batch_packet(
                    event,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    cfg.mode,
                    block.center_hz,
                    block.offset_hz,
                    channel_id,
                );
                packet.snr_db = event_snr.or_else(|| {
                    snr_history
                        .lock()
                        .peak(packet.audio_start, packet.audio_start + packet.audio_len)
                });
                emit_packet(stats, events, recent, packet, Some(tuning));
            }
        }
        DecodeEngine::Wspr15(engine) => {
            let started = Instant::now();
            let batch_events = engine.push(&block.samples, block.start_sample);
            record_decode_time(stats, started, 0);
            for event in batch_events {
                let event_snr = event.snr_db;
                let mut packet = build_batch_packet(
                    event,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    cfg.mode,
                    block.center_hz,
                    block.offset_hz,
                    channel_id,
                );
                packet.snr_db = event_snr.or_else(|| {
                    snr_history
                        .lock()
                        .peak(packet.audio_start, packet.audio_start + packet.audio_len)
                });
                emit_packet(stats, events, recent, packet, Some(tuning));
            }
        }
        DecodeEngine::Jt9(engine) => {
            let started = Instant::now();
            let batch_events = engine.push(&block.samples, block.start_sample);
            record_decode_time(stats, started, 0);
            for event in batch_events {
                let event_snr = event.snr_db;
                let mut packet = build_batch_packet(
                    event,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    cfg.mode,
                    block.center_hz,
                    block.offset_hz,
                    channel_id,
                );
                packet.snr_db = event_snr.or_else(|| {
                    snr_history
                        .lock()
                        .peak(packet.audio_start, packet.audio_start + packet.audio_len)
                });
                emit_packet(stats, events, recent, packet, Some(tuning));
            }
        }
        DecodeEngine::Jt65(engine) => {
            let started = Instant::now();
            let batch_events = engine.push(&block.samples, block.start_sample);
            record_decode_time(stats, started, 0);
            for event in batch_events {
                let event_snr = event.snr_db;
                let mut packet = build_batch_packet(
                    event,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    cfg.mode,
                    block.center_hz,
                    block.offset_hz,
                    channel_id,
                );
                packet.snr_db = event_snr.or_else(|| {
                    snr_history
                        .lock()
                        .peak(packet.audio_start, packet.audio_start + packet.audio_len)
                });
                emit_packet(stats, events, recent, packet, Some(tuning));
            }
        }
        DecodeEngine::Jt4(engine) => {
            let started = Instant::now();
            let batch_events = engine.push(&block.samples, block.start_sample);
            record_decode_time(stats, started, 0);
            for event in batch_events {
                let event_snr = event.snr_db;
                let mut packet = build_batch_packet(
                    event,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    cfg.mode,
                    block.center_hz,
                    block.offset_hz,
                    channel_id,
                );
                packet.snr_db = event_snr.or_else(|| {
                    snr_history
                        .lock()
                        .peak(packet.audio_start, packet.audio_start + packet.audio_len)
                });
                emit_packet(stats, events, recent, packet, Some(tuning));
            }
        }
        DecodeEngine::Js8(engine) => {
            let started = Instant::now();
            let batch_events = engine.push(&block.samples, block.start_sample);
            record_decode_time(stats, started, 0);
            for event in batch_events {
                let event_snr = event.snr_db;
                let mut packet = build_batch_packet(
                    event,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    cfg.mode,
                    block.center_hz,
                    block.offset_hz,
                    channel_id,
                );
                packet.snr_db = event_snr.or_else(|| {
                    snr_history
                        .lock()
                        .peak(packet.audio_start, packet.audio_start + packet.audio_len)
                });
                emit_packet(stats, events, recent, packet, Some(tuning));
            }
        }
        DecodeEngine::Msk144(engine) => {
            let started = Instant::now();
            let batch_events = engine.push(&block.samples, block.start_sample);
            record_decode_time(stats, started, 0);
            for event in batch_events {
                let event_snr = event.snr_db;
                let mut packet = build_batch_packet(
                    event,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    cfg.mode,
                    block.center_hz,
                    block.offset_hz,
                    channel_id,
                );
                packet.snr_db = event_snr.or_else(|| {
                    snr_history
                        .lock()
                        .peak(packet.audio_start, packet.audio_start + packet.audio_len)
                });
                emit_packet(stats, events, recent, packet, Some(tuning));
            }
        }
        DecodeEngine::Olivia(engine) => {
            let started = Instant::now();
            let batch_events = engine.push(&block.samples, block.start_sample);
            record_decode_time(stats, started, 0);
            for event in batch_events {
                let event_snr = event.snr_db;
                let mut packet = build_batch_packet(
                    event,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    cfg.mode,
                    block.center_hz,
                    block.offset_hz,
                    channel_id,
                );
                packet.snr_db = event_snr.or_else(|| {
                    snr_history
                        .lock()
                        .peak(packet.audio_start, packet.audio_start + packet.audio_len)
                });
                emit_packet(stats, events, recent, packet, Some(tuning));
            }
        }
        DecodeEngine::Mt63(engine) => {
            let started = Instant::now();
            let batch_events = engine.push(&block.samples, block.start_sample);
            record_decode_time(stats, started, 0);
            for event in batch_events {
                let event_snr = event.snr_db;
                let mut packet = build_batch_packet(
                    event,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    cfg.mode,
                    block.center_hz,
                    block.offset_hz,
                    channel_id,
                );
                packet.snr_db = event_snr.or_else(|| {
                    snr_history
                        .lock()
                        .peak(packet.audio_start, packet.audio_start + packet.audio_len)
                });
                emit_packet(stats, events, recent, packet, Some(tuning));
            }
        }
        DecodeEngine::Throb(engine) => {
            let started = Instant::now();
            let batch_events = engine.push(&block.samples, block.start_sample);
            record_decode_time(stats, started, 0);
            for event in batch_events {
                let event_snr = event.snr_db;
                let mut packet = build_batch_packet(
                    event,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    cfg.mode,
                    block.center_hz,
                    block.offset_hz,
                    channel_id,
                );
                packet.snr_db = event_snr.or_else(|| {
                    snr_history
                        .lock()
                        .peak(packet.audio_start, packet.audio_start + packet.audio_len)
                });
                emit_packet(stats, events, recent, packet, Some(tuning));
            }
        }
        DecodeEngine::Hell(engine) => {
            let started = Instant::now();
            let batch_events = engine.push(&block.samples, block.start_sample);
            record_decode_time(stats, started, 0);
            for event in batch_events {
                let event_snr = event.snr_db;
                let mut packet = build_batch_packet(
                    event,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    cfg.mode,
                    block.center_hz,
                    block.offset_hz,
                    channel_id,
                );
                packet.snr_db = event_snr.or_else(|| {
                    snr_history
                        .lock()
                        .peak(packet.audio_start, packet.audio_start + packet.audio_len)
                });
                emit_packet(stats, events, recent, packet, Some(tuning));
            }
        }
        DecodeEngine::Apt(engine) => {
            let started = Instant::now();
            let batch_events = engine.push(&block.samples, block.start_sample);
            record_decode_time(stats, started, 0);
            for event in batch_events {
                let event_snr = event.snr_db;
                let mut packet = build_batch_packet(
                    event,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    cfg.mode,
                    block.center_hz,
                    block.offset_hz,
                    channel_id,
                );
                packet.snr_db = event_snr.or_else(|| {
                    snr_history
                        .lock()
                        .peak_in_channel(packet.audio_start, packet.audio_start + packet.audio_len)
                });
                emit_packet(stats, events, recent, packet, Some(tuning));
            }
        }
        DecodeEngine::Batch(batch) => {
            let windows_before = batch.windows;
            let started = Instant::now();
            let batch_events = batch.push(&block.samples, block.start_sample);
            record_decode_time(stats, started, batch.windows - windows_before);
            for event in batch_events {
                let event_snr = event.snr_db;
                let mut packet = build_batch_packet(
                    event,
                    next_id.fetch_add(1, Ordering::Relaxed),
                    cfg.mode,
                    block.center_hz,
                    block.offset_hz,
                    channel_id,
                );
                packet.snr_db = event_snr.or_else(|| {
                    snr_history
                        .lock()
                        .peak(packet.audio_start, packet.audio_start + packet.audio_len)
                });
                emit_packet(stats, events, recent, packet, Some(tuning));
            }
        }
    }
}

/// Spawn the decoder thread.  Audio blocks are dropped when the channel is
/// full; the UI counts those through `stats.backlog`.
pub fn spawn<E: Into<EventSink>>(
    rx: Receiver<AudioBlock>,
    events: E,
    config: DecodeConfig,
    snr_history: Arc<parking_lot::Mutex<crate::dsp::SnrHistory>>,
    channel_id: u32,
    next_id: Arc<AtomicU64>,
    timeline_unix: Arc<AtomicU64>,
    sstv_live: Option<SstvLive>,
) -> DecodeHandle {
    let events: EventSink = events.into();
    let config = Arc::new(RwLock::new(config));
    let stats = Arc::new(DecodeStats::default());
    let stop = Arc::new(AtomicBool::new(false));
    let channel_id = Arc::new(AtomicU32::new(channel_id));
    let thread_config = config.clone();
    let thread_stats = stats.clone();
    let thread_stop = stop.clone();
    let thread_channel_id = channel_id.clone();
    let thread_sstv_live = sstv_live.clone();

    let join = std::thread::Builder::new()
        .name("ax25-decode".into())
        .spawn(move || {
            let anchor = f64::from_bits(timeline_unix.load(Ordering::Relaxed));
            set_stream_unix0(anchor.is_finite().then_some(anchor));
            let mut engine: Option<DecodeEngine> = None;
            let mut engine_cfg: Option<DecodeConfig> = None;
            let mut mode = None;
            let mut origin: Option<u64> = None;
            let mut recent: std::collections::VecDeque<Instant> = Default::default();
            let mut last_center = 0.0;
            let mut last_offset = 0.0;
            let mut tuning = TuningHistory::default();

            while !thread_stop.load(Ordering::Relaxed) {
                let block = match rx.recv_timeout(Duration::from_millis(50)) {
                    Ok(block) => block,
                    Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {
                        // Do not probe with try_recv() here: a block arriving
                        // between the timeout and the probe would be consumed
                        // and discarded, leaving a hole in the audio timeline.
                        thread_stats.backlog.store(0, Ordering::Relaxed);
                        continue;
                    }
                    Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => break,
                };
                tuning.observe(&block);
                let cfg = thread_config.read().clone();
                let channel_id = thread_channel_id.load(Ordering::Relaxed);
                // Rebuild when any setting baked into the decoder changes,
                // not just the mode; otherwise the repair/A+ controls appear
                // live but do nothing.
                let rebuild = engine_cfg.as_ref().is_none_or(|prev| {
                    prev.mode != cfg.mode
                        || prev.fix_level != cfg.fix_level
                        || prev.aplus != cfg.aplus
                        || prev.allow_bad_checksums != cfg.allow_bad_checksums
                        || prev.options != cfg.options
                });
                if rebuild {
                    if let Some(old) = engine.as_mut() {
                        let flush_origin = origin.unwrap_or(block.start_sample);
                        let items = old.flush(flush_origin);
                        emit_flush_items(
                            items,
                            flush_origin,
                            mode.unwrap_or(cfg.mode),
                            last_center,
                            last_offset,
                            channel_id,
                            &next_id,
                            &snr_history,
                            &thread_stats,
                            &events,
                            &mut recent,
                            Some(&tuning),
                        );
                    }
                    engine = Some(DecodeEngine::for_config(&cfg, thread_sstv_live.as_ref()));
                    engine_cfg = Some(cfg.clone());
                    mode = Some(cfg.mode);
                    origin = None;
                }
                thread_stats.blocks.fetch_add(1, Ordering::Relaxed);
                thread_stats
                    .audio_samples
                    .fetch_add(block.samples.len() as u64, Ordering::Relaxed);
                last_center = block.center_hz;
                last_offset = block.offset_hz;
                if let Some(engine) = engine.as_mut() {
                    process_audio_block(
                        engine,
                        block,
                        &cfg,
                        &mut origin,
                        &thread_stats,
                        &events,
                        &mut recent,
                        &next_id,
                        &snr_history,
                        channel_id,
                        &tuning,
                    );
                }
            }

            // Decode anything still queued, then flush the final partial
            // window so a page or ACARS block in the last seconds before
            // STOP/disconnect is not lost.
            let cfg = thread_config.read().clone();
            let channel_id = thread_channel_id.load(Ordering::Relaxed);
            while let Ok(block) = rx.try_recv() {
                tuning.observe(&block);
                // Stop may arrive before the thread has processed its first
                // block.  Initialize the engine here too so the final drain
                // does not silently drop queued audio (and its final flush).
                if engine.is_none() {
                    engine = Some(DecodeEngine::for_config(&cfg, thread_sstv_live.as_ref()));
                    mode = Some(cfg.mode);
                    origin = None;
                }
                thread_stats.blocks.fetch_add(1, Ordering::Relaxed);
                thread_stats
                    .audio_samples
                    .fetch_add(block.samples.len() as u64, Ordering::Relaxed);
                last_center = block.center_hz;
                last_offset = block.offset_hz;
                if let Some(engine) = engine.as_mut() {
                    process_audio_block(
                        engine,
                        block,
                        &cfg,
                        &mut origin,
                        &thread_stats,
                        &events,
                        &mut recent,
                        &next_id,
                        &snr_history,
                        channel_id,
                        &tuning,
                    );
                }
            }
            if let (Some(engine), Some(mode)) = (engine.as_mut(), mode) {
                let windows_before = match engine {
                    DecodeEngine::Batch(batch) => batch.windows,
                    _ => 0,
                };
                let started = Instant::now();
                let batch_events = engine.flush(origin.unwrap_or(0));
                let windows_after = match engine {
                    DecodeEngine::Batch(batch) => batch.windows,
                    _ => 0,
                };
                record_decode_time(&thread_stats, started, windows_after - windows_before);
                let flush_origin = origin.unwrap_or(0);
                emit_flush_items(
                    batch_events,
                    flush_origin,
                    mode,
                    last_center,
                    last_offset,
                    channel_id,
                    &next_id,
                    &snr_history,
                    &thread_stats,
                    &events,
                    &mut recent,
                    Some(&tuning),
                );
            }
        })
        .expect("spawn decode thread");

    DecodeHandle {
        stats,
        config,
        stop,
        channel_id,
        thread: Some(join),
    }
}

fn utc_timestamp_now() -> String {
    chrono::Utc::now().to_rfc3339_opts(chrono::SecondsFormat::Millis, true)
}

fn build_packet(
    frame: &LiveFrame,
    id: u64,
    origin_sample: u64,
    mode: DecodeMode,
    center_hz: f64,
    offset_hz: f64,
    channel_id: u32,
) -> DecodedPacket {
    let audio_start = origin_sample + (frame.time_s.max(0.0) * AUDIO_RATE) as u64;
    let bit_len = frame.data.len() * 8;
    let audio_len = ((bit_len as f64 / mode.baud()) * AUDIO_RATE + AUDIO_RATE * 0.15) as u64;
    packet_from_ax25(
        &frame.ax25,
        frame.data.clone(),
        PacketParts {
            id,
            received_at: chrono::Local::now().format("%H:%M:%S%.3f").to_string(),
            received_utc: utc_timestamp_now(),
            stream_time_s: audio_start as f64 / AUDIO_RATE,
            audio_start,
            audio_len,
            corrected: frame.corrected,
            flips: frame.flips,
            hypothesis: frame.hypothesis.clone(),
            mean_confidence: frame.mean_confidence,
            min_confidence: frame.min_confidence,
            channel_id,
            snr_db: None,
            replay_valid: true,
            mode,
            center_hz,
            channel_offset_hz: offset_hz,
        },
    )
}

// ---------------------------------------------------------------------------
// Batch (block) protocol decoders
//
// wavecore exposes POCSAG, FLEX, ACARS and the digital-voice modes as block
// decoders over discriminator audio.  Each channel accumulates a window with
// 50% overlap, decodes it, and drops results already reported by the previous
// window.  Overlap means a burst straddling a window boundary is still seen
// whole, while the dedupe keeps one feed entry per burst.
// ---------------------------------------------------------------------------

/// Window length fed to the block decoders.
const BATCH_WINDOW_S: f64 = 4.0;
/// Advance between windows; half the window, so every sample is decoded twice.
/// A message up to two seconds long is guaranteed to fall wholly inside at
/// least one window, which covers POCSAG/FLEX pages and ACARS blocks.
const BATCH_HOP_S: f64 = 2.0;
/// Two results this close in stream time are the same burst seen twice.
const BATCH_DEDUPE_S: f64 = 0.30;
/// Digital voice emits a frame every 20–30 ms while a call is up.  Collapsing
/// same-category frames to one feed row per second keeps a busy talkgroup
/// readable without losing grants or talker changes (those alter the
/// fingerprint).
const DV_REPEAT_S: f64 = 1.0;

/// One protocol message, in the form the decode thread needs for a feed
/// record.  `start_sample` is absolute in the channel's audio stream.
struct BatchEvent {
    start_sample: u64,
    /// Audio to include before the sync/address word when replaying.
    lead_s: f64,
    duration_s: f64,
    source: String,
    dest: String,
    frame_type: String,
    summary: String,
    payload: String,
    raw: Vec<u8>,
    corrected: bool,
    flips: usize,
    protocol: ProtocolRecord,
    fingerprint: u64,
    /// How close a matching fingerprint may be before it is treated as the
    /// same report (window overlap for most protocols, longer for DV bursts).
    dedupe_s: f64,
    /// Per-message SNR where the decoder reports one (FT8/FT4); otherwise the
    /// packet SNR falls back to the channel SNR history peak.
    snr_db: Option<f32>,
    /// Typed weak-signal reception metadata for PSK Reporter.
    spot: Option<ReceptionSpot>,
}

enum BatchState {
    Pocsag(PocsagConfig),
    Flex(FlexConfig, FlexState),
    Ermes(ErmesConfig),
    Acars(AcarsConfig),
    Same,
    Ais(AisConfig),
    Dsc,
    Mpt1327,
    Mdc1200,
    Dv(DvConfig, DvState),
}

struct BatchEngine {
    state: BatchState,
    buf: Vec<f32>,
    buf_start: u64,
    /// Recent reports keyed by fingerprint so overlap dedupe is a lookup on
    /// the matching key rather than a scan of every recent event.
    seen: std::collections::HashMap<u64, Vec<u64>>,
    /// Insertion order of `(start_sample, fingerprint)` for age expiry.
    seen_order: std::collections::VecDeque<(u64, u64)>,
    windows: u64,
    window_samples: usize,
    hop_samples: usize,
}

impl BatchEngine {
    fn new(mode: DecodeMode, options: &ProtocolOptions) -> Self {
        let state = match mode {
            DecodeMode::Pocsag => BatchState::Pocsag(options.pocsag()),
            DecodeMode::Flex => BatchState::Flex(options.flex(), FlexState::default()),
            DecodeMode::Ermes => BatchState::Ermes(ErmesConfig::default()),
            DecodeMode::Acars => BatchState::Acars(AcarsConfig::default()),
            DecodeMode::Same => BatchState::Same,
            DecodeMode::Ais => BatchState::Ais(AisConfig::default()),
            DecodeMode::Dsc => BatchState::Dsc,
            DecodeMode::Mpt1327 => BatchState::Mpt1327,
            DecodeMode::Mdc1200 => BatchState::Mdc1200,
            DecodeMode::DigitalVoice => BatchState::Dv(options.dv(), DvState::default()),
            other => {
                // `for_config` only builds a batch engine for batch modes.
                // Fall back instead of aborting the whole app in release.
                debug_assert!(false, "batch engine requested for {other:?}");
                BatchState::Pocsag(PocsagConfig::default())
            }
        };
        let (window_s, hop_s) = batch_timing(options);
        let window_samples = (window_s * AUDIO_RATE) as usize;
        let hop_samples = (hop_s * AUDIO_RATE) as usize;
        Self {
            state,
            buf: Vec::with_capacity(window_samples + 16_384),
            buf_start: 0,
            seen: Default::default(),
            seen_order: Default::default(),
            windows: 0,
            window_samples,
            hop_samples,
        }
    }

    /// Feed one audio block.  Returns the messages completed by this block.
    fn push(&mut self, samples: &[f32], start_sample: u64) -> Vec<BatchEvent> {
        // A dropped block leaves a gap; restart the window (and the stateful
        // decoders) rather than decoding spliced audio or joining fragments
        // across the discontinuity.
        if !self.buf.is_empty() && start_sample != self.buf_start + self.buf.len() as u64 {
            self.buf.clear();
            self.seen.clear();
            self.seen_order.clear();
            reset_batch_state(&mut self.state);
        }
        if self.buf.is_empty() {
            self.buf_start = start_sample;
        }
        self.buf.extend_from_slice(samples);

        let window = self.window_samples.max(1);
        let hop = self.hop_samples.max(1);
        let mut events = Vec::new();
        while self.buf.len() >= window {
            let now = self.buf_start + self.buf.len() as u64;
            let raw = decode_batch_window(&mut self.state, &self.buf[..window], self.buf_start);
            self.windows += 1;
            events.extend(self.accept(raw, now));
            self.buf.drain(..hop.min(self.buf.len()));
            self.buf_start += hop as u64;
        }
        events
    }

    /// Decode the tail that never filled a window, so STOP or a device
    /// disconnect does not discard the last page/message.
    fn flush(&mut self) -> Vec<BatchEvent> {
        if self.buf.is_empty() {
            return Vec::new();
        }
        let now = self.buf_start + self.buf.len() as u64;
        let raw = decode_batch_window(&mut self.state, &self.buf, self.buf_start);
        self.buf.clear();
        self.windows += 1;
        self.accept(raw, now)
    }

    /// Drop results already reported by an overlapping window or a repeat
    /// burst, and remember the rest.
    fn accept(&mut self, raw: Vec<BatchEvent>, now: u64) -> Vec<BatchEvent> {
        let horizon = (20.0 * AUDIO_RATE) as u64;
        while let Some(&(at, fp)) = self.seen_order.front() {
            if at.saturating_add(horizon) > now {
                break;
            }
            self.seen_order.pop_front();
            if let Some(starts) = self.seen.get_mut(&fp) {
                if let Some(pos) = starts.iter().position(|&start| start == at) {
                    starts.swap_remove(pos);
                }
                if starts.is_empty() {
                    self.seen.remove(&fp);
                }
            }
        }
        let mut events = Vec::new();
        for event in raw {
            let dedupe = (event.dedupe_s * AUDIO_RATE) as u64;
            let duplicate = self.seen.get(&event.fingerprint).is_some_and(|starts| {
                starts
                    .iter()
                    .any(|&at| at.abs_diff(event.start_sample) <= dedupe)
            });
            if !duplicate {
                self.seen
                    .entry(event.fingerprint)
                    .or_default()
                    .push(event.start_sample);
                self.seen_order
                    .push_back((event.start_sample, event.fingerprint));
                events.push(event);
            }
        }
        events
    }
}

fn reset_batch_state(state: &mut BatchState) {
    match state {
        BatchState::Flex(_, flex_state) => *flex_state = FlexState::default(),
        BatchState::Ermes(_) => {}
        BatchState::Dv(_, dv_state) => *dv_state = DvState::default(),
        BatchState::Pocsag(_)
        | BatchState::Acars(_)
        | BatchState::Same
        | BatchState::Ais(_)
        | BatchState::Dsc
        | BatchState::Mpt1327
        | BatchState::Mdc1200 => {}
    }
}

fn decode_batch_window(
    state: &mut BatchState,
    samples: &[f32],
    start_sample: u64,
) -> Vec<BatchEvent> {
    match state {
        BatchState::Pocsag(cfg) => pocsag::decode_pocsag(samples, AUDIO_RATE, cfg)
            .iter()
            .map(|msg| pocsag_event(msg, start_sample))
            .collect(),
        BatchState::Flex(cfg, flex_state) => {
            flex::decode_flex_with_state(samples, AUDIO_RATE, cfg, flex_state)
                .iter()
                .map(|msg| flex_event(msg, start_sample))
                .collect()
        }
        BatchState::Ermes(cfg) => ermes::decode_ermes(samples, AUDIO_RATE, cfg)
            .iter()
            .map(|msg| ermes_event(msg, start_sample))
            .collect(),
        BatchState::Acars(cfg) => acars::decode_acars(samples, AUDIO_RATE, cfg)
            .iter()
            .map(|msg| acars_event(msg, start_sample))
            .collect(),
        BatchState::Same => same::decode_same(samples, AUDIO_RATE)
            .iter()
            .map(|msg| same_event(msg, start_sample))
            .collect(),
        BatchState::Ais(cfg) => ais::decode_ais(samples, AUDIO_RATE, cfg)
            .iter()
            .map(|msg| ais_event(msg, start_sample))
            .collect(),
        BatchState::Dsc => dsc::decode_dsc(samples, AUDIO_RATE)
            .iter()
            .map(|msg| dsc_event(msg, start_sample))
            .collect(),
        BatchState::Mpt1327 => mpt1327::decode_mpt1327(samples, AUDIO_RATE)
            .iter()
            .map(|msg| mpt1327_event(msg, start_sample))
            .collect(),
        BatchState::Mdc1200 => mdc1200::decode_mdc1200(samples, AUDIO_RATE)
            .iter()
            .map(|msg| mdc1200_event(msg, start_sample))
            .collect(),
        BatchState::Dv(cfg, dv_state) => {
            dv::decode_dv_with_state(samples, AUDIO_RATE, cfg, dv_state)
                .iter()
                .map(|frame| dv_event(frame, start_sample))
                .collect()
        }
    }
}

fn at_sample(start_sample: u64, time_s: f64) -> u64 {
    start_sample + (time_s.max(0.0) * AUDIO_RATE) as u64
}

fn fingerprint(parts: &[&str], raw: &[u8]) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    for part in parts {
        part.hash(&mut hasher);
    }
    raw.hash(&mut hasher);
    hasher.finish()
}

/// Pack a bit vector (one 0/1 byte per bit, LSB-first) into bytes.
fn pack_bits(bits: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(bits.len().div_ceil(8));
    for chunk in bits.chunks(8) {
        let mut byte = 0u8;
        for (i, bit) in chunk.iter().enumerate() {
            if *bit != 0 {
                byte |= 1 << i;
            }
        }
        out.push(byte);
    }
    out
}

fn pocsag_event(msg: &PocsagMessage, start_sample: u64) -> BatchEvent {
    let (frame_type, text) = if let Some(alpha) = &msg.alphanumeric {
        ("ALPHA", alpha.clone())
    } else if let Some(numeric) = &msg.numeric {
        ("NUMERIC", numeric.clone())
    } else {
        ("TONE", String::new())
    };
    let summary = if text.is_empty() {
        if msg.tone_only {
            "tone-only page".to_owned()
        } else {
            "(empty page)".to_owned()
        }
    } else {
        text.clone()
    };
    // One address codeword plus the message codewords, rounded up to a batch
    // for the replay window.
    let codewords = 1 + msg.data_bits.len().div_ceil(20);
    let duration_s = (codewords as f64 * 32.0 / msg.baud as f64 + 0.35).max(0.5);
    let raw = pack_bits(&msg.data_bits);
    BatchEvent {
        start_sample: at_sample(start_sample, msg.time_s),
        lead_s: 0.25,
        duration_s,
        source: msg.address.to_string(),
        dest: format!("POCSAG {}", msg.baud),
        frame_type: frame_type.to_owned(),
        summary,
        payload: text,
        raw: raw.clone(),
        corrected: msg.corrected_errors > 0,
        flips: msg.corrected_errors,
        protocol: ProtocolRecord::Pocsag(msg.clone()),
        fingerprint: fingerprint(
            &[
                "pocsag",
                &msg.address.to_string(),
                &msg.function.to_string(),
            ],
            &raw,
        ),
        dedupe_s: BATCH_DEDUPE_S,
        snr_db: None,
        spot: None,
    }
}

pub(crate) fn flex_kind_label(kind: FlexPageKind) -> &'static str {
    match kind {
        FlexPageKind::Alphanumeric => "ALPHA",
        FlexPageKind::Numeric => "NUMERIC",
        FlexPageKind::Tone => "TONE",
        FlexPageKind::ShortInstruction => "SHORT INSTR",
        FlexPageKind::ShortMessage => "SHORT MSG",
        FlexPageKind::Secure => "SECURE",
        FlexPageKind::Binary => "BINARY",
        FlexPageKind::Unknown(_) => "UNKNOWN",
    }
}

fn flex_event(msg: &FlexMessage, start_sample: u64) -> BatchEvent {
    let text = msg.text.clone();
    let summary = if text.is_empty() {
        format!("{} · phase {}", flex_kind_label(msg.kind), msg.phase)
    } else {
        text.clone()
    };
    let raw = text.as_bytes().to_vec();
    BatchEvent {
        start_sample: at_sample(start_sample, msg.time_s),
        lead_s: 0.10,
        duration_s: 2.0,
        source: msg.capcode.to_string(),
        dest: format!("FLEX {}/{}L", msg.baud, msg.levels),
        frame_type: flex_kind_label(msg.kind).to_owned(),
        summary,
        payload: text,
        raw: raw.clone(),
        corrected: msg.corrected_errors > 0,
        flips: msg.corrected_errors,
        protocol: ProtocolRecord::Flex(msg.clone()),
        fingerprint: fingerprint(
            &[
                "flex",
                &msg.capcode.to_string(),
                &msg.cycle.to_string(),
                &msg.frame.to_string(),
            ],
            &raw,
        ),
        dedupe_s: BATCH_DEDUPE_S,
        snr_db: None,
        spot: None,
    }
}

fn ermes_event(msg: &ErmesMessage, start_sample: u64) -> BatchEvent {
    let text = if msg.text.trim().is_empty() {
        format!("ERMES page {:#08X}", msg.address)
    } else {
        msg.text.clone()
    };
    let raw = text.as_bytes().to_vec();
    let batch_letter = (b'A' + (msg.batch & 0x0F)) as char;
    let address_hex = format!("{:X}", msg.address);
    let number_str = msg.number.to_string();
    let mut fields = vec![
        ("Address".to_owned(), format!("{:#X}", msg.address)),
        (
            "Batch".to_owned(),
            format!("{batch_letter} ({})", msg.batch),
        ),
        ("Message number".to_owned(), msg.number.to_string()),
        ("Category".to_owned(), msg.category.clone()),
        (
            "Urgent".to_owned(),
            if msg.urgent { "yes" } else { "no" }.to_owned(),
        ),
        ("Alert".to_owned(), msg.alert.to_string()),
        ("Country".to_owned(), msg.country.to_string()),
        ("Operator".to_owned(), msg.operator.to_string()),
        ("Paging area".to_owned(), msg.paging_area.to_string()),
        ("Cycle/SSN".to_owned(), format!("{}/{}", msg.cycle, msg.ssn)),
        (
            "Corrected bits".to_owned(),
            format!(
                "{} ({} uncorrectable words)",
                msg.corrected_errors, msg.bit_errors
            ),
        ),
    ];
    if let Some(opid) = msg.external_opid {
        fields.push(("External OPID".to_owned(), format!("{opid:#x}")));
    }
    if let Some(ait) = msg.ait {
        fields.push(("AIT".to_owned(), format!("{ait:03b}")));
    }
    if let Some(lc) = msg.link_counter {
        fields.push((
            "Long message".to_owned(),
            format!(
                "{} ({} data bits, {})",
                if msg.complete { "complete" } else { "partial" },
                msg.data_bits,
                lc
            ),
        ));
    }
    if let Some(ctap) = msg.ctap {
        fields.push(("CTAP pointer".to_owned(), ctap.to_string()));
    }
    if let Some(remote) = &msg.remote {
        fields.push(("Remote programming".to_owned(), remote.clone()));
    }
    if !msg.group_members.is_empty() {
        let members = msg
            .group_members
            .iter()
            .map(|(a, n)| format!("{a:06X}/{n}"))
            .collect::<Vec<_>>()
            .join(", ");
        fields.push(("Group members".to_owned(), members));
    }
    BatchEvent {
        start_sample: at_sample(start_sample, msg.time_s),
        lead_s: 0.10,
        duration_s: 1.5,
        source: format!("{:06X}", msg.address),
        dest: format!("ERMES {batch_letter}"),
        frame_type: msg.category.to_uppercase(),
        summary: text.clone(),
        payload: text,
        raw: raw.clone(),
        corrected: msg.corrected_errors > 0,
        flips: msg.corrected_errors as usize,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "ERMES".to_owned(),
            fields,
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["ermes", &address_hex, &number_str], &raw),
        dedupe_s: 2.0,
        snr_db: None,
        spot: None,
    }
}

fn acars_event(msg: &AcarsMessage, start_sample: u64) -> BatchEvent {
    let mut summary = String::new();
    if let Some(flight) = &msg.flight_id {
        summary.push_str(flight.trim());
        summary.push(' ');
    }
    if let Some(station) = &msg.station {
        summary.push_str(station.trim());
        summary.push(' ');
    }
    summary.push_str(msg.text.trim());
    if summary.trim().is_empty() {
        summary = format!("{} {} block {}", msg.mode, msg.label, msg.block_id);
    }
    let bits = msg.raw.len() * 8;
    BatchEvent {
        start_sample: at_sample(start_sample, msg.time_s),
        lead_s: 0.15,
        duration_s: (bits as f64 / 2400.0 + 0.4).max(0.6),
        source: msg.address.clone(),
        dest: msg.label.clone(),
        frame_type: if msg.downlink { "DOWNLINK" } else { "UPLINK" }.to_owned(),
        summary,
        payload: msg.text.clone(),
        raw: msg.raw.clone(),
        corrected: msg.parity_errors > 0 && msg.crc_ok,
        flips: msg.parity_errors,
        protocol: ProtocolRecord::Acars(msg.clone()),
        fingerprint: fingerprint(
            &[
                "acars",
                &msg.address,
                &msg.label,
                &msg.block_id.to_string(),
                &msg.text,
            ],
            &msg.raw,
        ),
        dedupe_s: BATCH_DEDUPE_S,
        snr_db: None,
        spot: None,
    }
}

fn same_event(msg: &SameMessage, start_sample: u64) -> BatchEvent {
    let mut fields = vec![
        (
            "Type".to_owned(),
            if msg.header {
                "Header (ZCZC)"
            } else {
                "End of message (NNNN)"
            }
            .to_owned(),
        ),
        ("Text".to_owned(), msg.text.clone()),
    ];
    if let Some(org) = &msg.org {
        fields.push(("Originator".to_owned(), org.clone()));
    }
    if let Some(event) = &msg.event {
        fields.push(("Event".to_owned(), event.clone()));
    }
    if !msg.locations.is_empty() {
        fields.push(("Locations".to_owned(), msg.locations.join(" ")));
    }
    if let Some(purge) = &msg.purge {
        fields.push(("Purge".to_owned(), purge.clone()));
    }
    if let Some(issue) = &msg.issue {
        fields.push(("Issue (UTC)".to_owned(), issue.clone()));
    }
    if let Some(callsign) = &msg.callsign {
        fields.push(("Station".to_owned(), callsign.clone()));
    }
    let raw = msg.text.as_bytes().to_vec();
    BatchEvent {
        start_sample: at_sample(start_sample, msg.time_s),
        lead_s: 0.1,
        duration_s: ((same::PREAMBLE_BYTES * 8 + msg.text.len() * 8) as f64 / same::BAUD + 0.3)
            .max(0.8),
        source: msg.callsign.clone().unwrap_or_default(),
        dest: "SAME".to_owned(),
        frame_type: if msg.header { "HEADER" } else { "EOM" }.to_owned(),
        summary: msg.summary(),
        payload: msg.text.clone(),
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "SAME".to_owned(),
            fields,
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["same", &msg.text], &raw),
        // A SAME header is transmitted three times with blank audio between;
        // collapse the repeats into one feed row.
        dedupe_s: 8.0,
        snr_db: None,
        spot: None,
    }
}

fn ais_event(msg: &AisMessage, start_sample: u64) -> BatchEvent {
    let raw = msg.raw.clone();
    BatchEvent {
        start_sample: at_sample(start_sample, msg.time_s),
        lead_s: 0.02,
        duration_s: ((msg.payload.len() + 64) as f64 / ais::BAUD + 0.1).max(0.15),
        source: format!("{:09}", msg.mmsi),
        dest: "AIS".to_owned(),
        frame_type: format!("TYPE {}", msg.msg_type),
        summary: msg.summary.clone(),
        payload: msg.summary.clone(),
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "AIS".to_owned(),
            fields: msg.fields.clone(),
            position: msg.position,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(
            &["ais", &msg.mmsi.to_string(), &msg.msg_type.to_string()],
            &raw,
        ),
        dedupe_s: BATCH_DEDUPE_S,
        snr_db: None,
        spot: None,
    }
}

fn signalling_event(event: SignallingEvent, origin_sample: u64) -> BatchEvent {
    let (protocol, frame_type) = match &event.kind {
        SignallingKind::Dtmf { .. } => ("DTMF", "DTMF"),
        SignallingKind::Ctcss { .. } => ("CTCSS", "CTCSS"),
        SignallingKind::Selcall { .. } => ("SELCALL", "SELCALL"),
        SignallingKind::Dcs { .. } => ("DCS", "DCS"),
    };
    let raw = event.summary.as_bytes().to_vec();
    BatchEvent {
        start_sample: at_sample(origin_sample, event.time_s),
        lead_s: 0.1,
        duration_s: 0.8,
        source: String::new(),
        dest: String::new(),
        frame_type: frame_type.to_owned(),
        summary: event.summary.clone(),
        payload: event.summary.clone(),
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: protocol.to_owned(),
            fields: event.fields,
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&[protocol, &event.summary], &raw),
        // CTCSS events are emitted only on tone acquisition so a long hold
        // yields one row; DTMF bursts likewise emit once per pause.
        dedupe_s: 2.0,
        snr_db: None,
        spot: None,
    }
}

fn vdl2_event(frame: &Vdl2Frame) -> BatchEvent {
    let raw = frame.payload.clone();
    let payload = frame.text.clone().unwrap_or_else(|| {
        raw.iter()
            .map(|&b| {
                if (0x20..=0x7E).contains(&b) {
                    b as char
                } else {
                    '.'
                }
            })
            .collect::<String>()
    });
    let corrected = frame.corrected_symbols;
    let mut fields = frame.fields.clone();
    if corrected > 0 {
        fields.push((
            "RS corrected symbols".to_owned(),
            corrected.to_string(),
        ));
    }
    BatchEvent {
        start_sample: (frame.time_s.max(0.0) * AUDIO_RATE as f64) as u64,
        lead_s: 0.0,
        duration_s: 0.5,
        source: format!("{:06X}", frame.src),
        dest: format!("{:06X}", frame.dst),
        frame_type: frame.frame_type.clone(),
        summary: frame.summary.clone(),
        payload,
        raw: raw.clone(),
        corrected: corrected > 0,
        flips: corrected,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "VDL2".to_owned(),
            fields,
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(
            &[
                "vdl2",
                &format!("{:06X}", frame.src),
                &format!("{:06X}", frame.dst),
            ],
            &raw,
        ),
        dedupe_s: 1.0,
        snr_db: None,
        spot: None,
    }
}

fn wwv_event(msg: &WwvTime, absolute_time_s: f64) -> BatchEvent {
    let text = msg.text();
    let mut symbols = String::with_capacity(60);
    for &s in &msg.symbols {
        symbols.push(match s {
            0 => '0',
            1 => '1',
            _ => 'M',
        });
    }
    let dut1 = if msg.dut1_tenths < 0 {
        format!(
            "-{}.{} s",
            msg.dut1_tenths.unsigned_abs() / 10,
            msg.dut1_tenths.unsigned_abs() % 10
        )
    } else {
        format!("+{}.{} s", msg.dut1_tenths / 10, msg.dut1_tenths % 10)
    };
    let fields = vec![
        ("Time".to_owned(), text.clone()),
        ("Station".to_owned(), msg.station_name().to_owned()),
        (
            "Minute tone".to_owned(),
            msg.minute_tone_hz
                .map(|hz| format!("{hz} Hz"))
                .unwrap_or_else(|| "none".to_owned()),
        ),
        ("DUT1".to_owned(), dut1),
        (
            "DST at 00:00Z".to_owned(),
            if msg.dst1 {
                "in effect"
            } else {
                "not in effect"
            }
            .to_owned(),
        ),
        (
            "DST at 24:00Z".to_owned(),
            if msg.dst2 {
                "in effect"
            } else {
                "not in effect"
            }
            .to_owned(),
        ),
        (
            "Leap second warning".to_owned(),
            if msg.leap_second_warning { "yes" } else { "no" }.to_owned(),
        ),
        ("Day of year".to_owned(), msg.day_of_year.to_string()),
        ("Symbols".to_owned(), symbols),
    ];
    BatchEvent {
        start_sample: (absolute_time_s.max(0.0) * AUDIO_RATE) as u64,
        lead_s: 0.8,
        duration_s: 59.0,
        source: "WWV".to_owned(),
        dest: "TIME".to_owned(),
        frame_type: "WWV".to_owned(),
        summary: text.clone(),
        payload: text,
        raw: msg.symbols.to_vec(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "WWV".to_owned(),
            fields,
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["WWV", &format!("{}", msg.time_s)], &msg.symbols),
        dedupe_s: 55.0,
        snr_db: None,
        spot: None,
    }
}

fn wwvb_event(msg: &WwvbTime, absolute_time_s: f64) -> BatchEvent {
    let text = msg.text();
    let mut symbols = String::with_capacity(60);
    for &s in &msg.symbols {
        symbols.push(match s {
            0 => '0',
            1 => '1',
            _ => 'M',
        });
    }
    let dst = match msg.dst_status {
        0 => "not in effect",
        1 => "ends today",
        2 => "begins today",
        _ => "in effect",
    };
    let dut1 = if msg.dut1_tenths < 0 {
        format!(
            "-{}.{} s",
            msg.dut1_tenths.unsigned_abs() / 10,
            msg.dut1_tenths.unsigned_abs() % 10
        )
    } else {
        format!("+{}.{} s", msg.dut1_tenths / 10, msg.dut1_tenths % 10)
    };
    let fields = vec![
        ("Time".to_owned(), text.clone()),
        ("DUT1".to_owned(), dut1),
        ("DST".to_owned(), dst.to_owned()),
        (
            "Leap year indicator".to_owned(),
            if msg.leap_year_indicator { "yes" } else { "no" }.to_owned(),
        ),
        (
            "Leap second".to_owned(),
            if msg.leap_second { "yes" } else { "no" }.to_owned(),
        ),
        ("Symbols".to_owned(), symbols),
    ];
    BatchEvent {
        start_sample: (absolute_time_s.max(0.0) * AUDIO_RATE) as u64,
        lead_s: 0.5,
        duration_s: 59.0,
        source: "WWVB".to_owned(),
        dest: "TIME".to_owned(),
        frame_type: "WWVB".to_owned(),
        summary: text.clone(),
        payload: text,
        raw: msg.symbols.to_vec(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "WWVB".to_owned(),
            fields,
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["WWVB", &format!("{}", msg.time_s)], &msg.symbols),
        dedupe_s: 55.0,
        snr_db: None,
        spot: None,
    }
}

fn msf_event(msg: &MsfTime, absolute_time_s: f64) -> BatchEvent {
    let text = msg.text();
    let mut a_string = String::with_capacity(60);
    for &b in &msg.a_bits {
        a_string.push(if b != 0 { '1' } else { '0' });
    }
    let mut b_string = String::with_capacity(60);
    for &b in &msg.b_bits {
        b_string.push(if b != 0 { '1' } else { '0' });
    }
    let dut1 = if msg.dut1_tenths < 0 {
        format!(
            "-{}.{} s",
            msg.dut1_tenths.unsigned_abs() / 10,
            msg.dut1_tenths.unsigned_abs() % 10
        )
    } else {
        format!("+{}.{} s", msg.dut1_tenths / 10, msg.dut1_tenths % 10)
    };
    let fields = vec![
        ("Time".to_owned(), text.clone()),
        ("DUT1".to_owned(), dut1),
        (
            "Summer time".to_owned(),
            if msg.summer_time { "yes" } else { "no" }.to_owned(),
        ),
        (
            "DST warning".to_owned(),
            if msg.dst_warning { "yes" } else { "no" }.to_owned(),
        ),
        ("A bits".to_owned(), a_string),
        ("B bits".to_owned(), b_string),
    ];
    BatchEvent {
        start_sample: (absolute_time_s.max(0.0) * AUDIO_RATE) as u64,
        lead_s: 0.5,
        duration_s: 59.0,
        source: "MSF".to_owned(),
        dest: "TIME".to_owned(),
        frame_type: "MSF".to_owned(),
        summary: text.clone(),
        payload: text,
        raw: msg.a_bits.to_vec(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "MSF".to_owned(),
            fields,
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["MSF", &format!("{}", msg.time_s)], &msg.a_bits),
        dedupe_s: 55.0,
        snr_db: None,
        spot: None,
    }
}

fn jjy_event(msg: &JjyTime, absolute_time_s: f64) -> BatchEvent {
    let text = msg.text();
    let mut symbols = String::with_capacity(60);
    for &s in &msg.symbols {
        symbols.push(match s {
            0 => '0',
            1 => '1',
            _ => 'M',
        });
    }
    let fields = vec![
        ("Time".to_owned(), text.clone()),
        (
            "Leap second flags".to_owned(),
            format!(
                "{}{}",
                msg.leap_second_flag1 as u8, msg.leap_second_flag2 as u8
            ),
        ),
        (
            "Summer time flags".to_owned(),
            format!(
                "{}{}",
                msg.summer_time_flag1 as u8, msg.summer_time_flag2 as u8
            ),
        ),
        ("Symbols".to_owned(), symbols),
    ];
    BatchEvent {
        start_sample: (absolute_time_s.max(0.0) * AUDIO_RATE) as u64,
        lead_s: 0.5,
        duration_s: 59.0,
        source: "JJY".to_owned(),
        dest: "TIME".to_owned(),
        frame_type: "JJY".to_owned(),
        summary: text.clone(),
        payload: text,
        raw: msg.symbols.to_vec(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "JJY".to_owned(),
            fields,
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["JJY", &format!("{}", msg.time_s)], &msg.symbols),
        dedupe_s: 55.0,
        snr_db: None,
        spot: None,
    }
}

fn bpc_event(msg: &BpcTime, absolute_time_s: f64) -> BatchEvent {
    let text = msg.text();
    let mut symbols = String::with_capacity(20);
    for &s in &msg.symbols {
        symbols.push(char::from(b'0' + s.min(3)));
    }
    let fields = vec![
        ("Time".to_owned(), text.clone()),
        ("Weekday".to_owned(), msg.weekday_name().to_owned()),
        (
            "12h".to_owned(),
            format!("{} {}", msg.hour % 12, if msg.am_pm { "PM" } else { "AM" }),
        ),
        ("Symbols".to_owned(), symbols),
    ];
    BatchEvent {
        start_sample: (absolute_time_s.max(0.0) * AUDIO_RATE) as u64,
        lead_s: 0.5,
        duration_s: 19.0,
        source: "BPC".to_owned(),
        dest: "TIME".to_owned(),
        frame_type: "BPC".to_owned(),
        summary: text.clone(),
        payload: text,
        raw: msg.symbols.to_vec(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "BPC".to_owned(),
            fields,
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["BPC", &format!("{}", msg.time_s)], &msg.symbols),
        dedupe_s: 20.0,
        snr_db: None,
        spot: None,
    }
}

struct BpcEngine {
    decoder: BpcDecoder,
    rate: f64,
    decim: usize,
    started: bool,
    expected_start: u64,
    base_time_s: f64,
    dec_sum: f64,
    dec_count: usize,
}

impl BpcEngine {
    fn new() -> Self {
        Self {
            decoder: BpcDecoder::new(1_000.0),
            rate: 0.0,
            decim: 1,
            started: false,
            expected_start: 0,
            base_time_s: 0.0,
            dec_sum: 0.0,
            dec_count: 0,
        }
    }
    fn reset(&mut self, block: &IqBlock) {
        self.rate = block.sample_rate.max(1.0);
        self.decim = ((self.rate / 1_000.0).round() as usize).max(1);
        let effective_rate = self.rate / self.decim as f64;
        self.decoder = BpcDecoder::new(effective_rate);
        self.base_time_s = block.start_sample as f64 / self.rate;
        self.expected_start = block.start_sample;
        self.started = true;
        self.dec_sum = 0.0;
        self.dec_count = 0;
    }
    fn push(&mut self, block: &IqBlock) -> Vec<BatchEvent> {
        if !self.started
            || (block.sample_rate - self.rate).abs() > 1.0
            || block.start_sample != self.expected_start
        {
            self.reset(block);
        }
        let mut out = Vec::new();
        let mut batch = Vec::new();
        let decim = self.decim;
        for &(re, im) in &block.samples {
            let mag = ((re as f64) * (re as f64) + (im as f64) * (im as f64)).sqrt();
            self.dec_sum += mag;
            self.dec_count += 1;
            if self.dec_count >= decim {
                batch.push((self.dec_sum / self.dec_count as f64) as f32);
                self.dec_sum = 0.0;
                self.dec_count = 0;
                if batch.len() >= 256 {
                    for msg in self.decoder.push(&batch) {
                        out.push(bpc_event(&msg, self.base_time_s + msg.time_s));
                    }
                    batch.clear();
                }
            }
        }
        if !batch.is_empty() {
            for msg in self.decoder.push(&batch) {
                out.push(bpc_event(&msg, self.base_time_s + msg.time_s));
            }
        }
        self.expected_start = block.start_sample + block.samples.len() as u64;
        out
    }
}

fn lora_event(frame: &LoraFrame, absolute_time_s: f64) -> BatchEvent {
    let mut hex = String::with_capacity(frame.payload.len() * 2);
    for &b in &frame.payload {
        use std::fmt::Write;
        let _ = write!(hex, "{b:02X}");
    }
    let text: String = frame
        .payload
        .iter()
        .map(|&b| {
            if (0x20..0x7f).contains(&b) {
                b as char
            } else {
                '.'
            }
        })
        .collect();
    let crc = if frame.crc_present {
        if frame.crc_valid { "valid" } else { "invalid" }
    } else {
        "none"
    };
    let fields = vec![
        ("Payload (text)".to_owned(), text.clone()),
        ("Payload (hex)".to_owned(), hex.clone()),
        (
            "Length".to_owned(),
            format!("{} bytes", frame.payload.len()),
        ),
        ("Spreading factor".to_owned(), format!("SF{}", frame.sf)),
        (
            "Bandwidth".to_owned(),
            format!("{:.0} Hz", frame.bandwidth_hz),
        ),
        (
            "Coding rate".to_owned(),
            format!("4/{}", frame.coding_rate as u32 + 4),
        ),
        ("CRC".to_owned(), crc.to_owned()),
        (
            "Header".to_owned(),
            if frame.implicit_header {
                "implicit"
            } else {
                "explicit"
            }
            .to_owned(),
        ),
        (
            "LDRO".to_owned(),
            if frame.ldro { "yes" } else { "no" }.to_owned(),
        ),
        ("CFO".to_owned(), format!("{:.1} Hz", frame.cfo_hz)),
        (
            "Clock offset".to_owned(),
            format!("{:+.1} ppm", frame.clock_ppm),
        ),
    ];
    let summary = if text.chars().any(|c| c != '.') {
        text.clone()
    } else {
        hex.clone()
    };
    BatchEvent {
        start_sample: (absolute_time_s.max(0.0) * AUDIO_RATE) as u64,
        lead_s: 0.05,
        duration_s: 1.0,
        source: "LoRa".to_owned(),
        dest: "LORA".to_owned(),
        frame_type: "LORA".to_owned(),
        summary: summary.clone(),
        payload: payload_text(&frame.payload),
        raw: frame.payload.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "LoRa".to_owned(),
            fields,
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(
            &["LORA", &format!("{:.3}", absolute_time_s)],
            &frame.payload,
        ),
        dedupe_s: 2.0,
        snr_db: None,
        spot: None,
    }
}

fn payload_text(bytes: &[u8]) -> String {
    bytes
        .iter()
        .map(|&b| {
            if (0x20..0x7f).contains(&b) {
                b as char
            } else {
                '.'
            }
        })
        .collect()
}

/// Accumulates channel IQ blocks and decodes LoRa CSS frames in overlapping
/// windows so frames straddling block boundaries are recovered.
struct LoraEngine {
    rate: f64,
    config: LoraConfig,
    buffer: Vec<(f32, f32)>,
    buffer_start: u64,
    expected_start: u64,
    since_decode: usize,
    started: bool,
    recent_starts: Vec<u64>,
}

impl LoraEngine {
    fn new(options: &ProtocolOptions) -> Self {
        let config = LoraConfig {
            bandwidth_hz: 125_000.0,
            sf: options.lora_sf.clamp(7, 12),
            ldro: options.lora_ldro,
            implicit_header: options.lora_implicit,
            implicit_payload_len: options.lora_payload_len.max(1) as usize,
            coding_rate: options.lora_coding_rate.clamp(1, 4),
            has_crc: options.lora_crc,
            ..LoraConfig::default()
        };
        Self {
            rate: 0.0,
            config,
            buffer: Vec::new(),
            buffer_start: 0,
            expected_start: 0,
            since_decode: 0,
            started: false,
            recent_starts: Vec::new(),
        }
    }

    fn reset(&mut self, block: &IqBlock) {
        self.rate = block.sample_rate.max(1.0);
        self.buffer.clear();
        self.buffer_start = block.start_sample;
        self.expected_start = block.start_sample;
        self.since_decode = 0;
        self.recent_starts.clear();
        self.started = true;
    }

    fn push(&mut self, block: &IqBlock) -> Vec<BatchEvent> {
        if !self.started
            || (block.sample_rate - self.rate).abs() > 1.0
            || block.start_sample != self.expected_start
        {
            self.reset(block);
        }
        self.buffer.extend_from_slice(&block.samples);
        self.expected_start = block.start_sample + block.samples.len() as u64;
        self.since_decode += block.samples.len();
        let interval = ((self.rate * 0.25) as usize).max(1024);
        let max_window = (self.rate * 4.0) as usize;
        if self.buffer.len() > max_window {
            let drop = self.buffer.len() - max_window;
            self.buffer.drain(..drop);
            self.buffer_start += drop as u64;
        }
        if self.since_decode < interval {
            return Vec::new();
        }
        self.since_decode = 0;
        if self.buffer.len() < 1024 {
            return Vec::new();
        }
        let frames = lora::decode_lora(&self.buffer, self.rate, &self.config);
        let mut out = Vec::new();
        let tolerance = (self.rate * 0.05) as u64;
        for frame in frames {
            let abs_sample = self.buffer_start + (frame.time_s * self.rate).round().max(0.0) as u64;
            if self
                .recent_starts
                .iter()
                .any(|&s| s.abs_diff(abs_sample) <= tolerance)
            {
                continue;
            }
            self.recent_starts.push(abs_sample);
            if self.recent_starts.len() > 32 {
                self.recent_starts.remove(0);
            }
            let abs_time_s = self.buffer_start as f64 / self.rate + frame.time_s;
            out.push(lora_event(&frame, abs_time_s));
        }
        out
    }
}

fn nav_ident_event(service: &str, ident: &NavIdent, absolute_time_s: f64) -> BatchEvent {
    let summary = format!("{service} ident: {}", ident.text);
    let fields = vec![
        ("Mode".to_owned(), format!("{service} Morse identifier")),
        ("Callsign".to_owned(), ident.text.clone()),
        ("Tone".to_owned(), "1020 Hz".to_owned()),
    ];
    let raw = ident.text.as_bytes().to_vec();
    BatchEvent {
        start_sample: (absolute_time_s.max(0.0) * AUDIO_RATE) as u64,
        lead_s: 0.0,
        duration_s: 2.5,
        source: service.to_owned(),
        dest: "NAV".to_owned(),
        frame_type: "NAV-ID".to_owned(),
        summary: summary.clone(),
        payload: summary,
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "NAV-ID".to_owned(),
            fields,
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["NAV-ID", service, &ident.text], &raw),
        dedupe_s: 5.0,
        snr_db: None,
        spot: None,
    }
}

fn marker_event(reading: &MarkerReading, absolute_time_s: f64) -> BatchEvent {
    let summary = format!(
        "{} ({} Hz, depth {:.2})",
        reading.kind.label(),
        reading.tone_hz as u32,
        reading.depth
    );
    let fields = vec![
        ("Mode".to_owned(), "ILS marker beacon".to_owned()),
        ("Marker".to_owned(), reading.kind.label().to_owned()),
        ("Tone".to_owned(), format!("{:.0} Hz", reading.tone_hz)),
        ("Depth".to_owned(), format!("{:.3}", reading.depth)),
        ("Signal".to_owned(), format!("{:.4}", reading.signal)),
    ];
    let raw = format!("{}:{:.1}", reading.kind.label(), reading.tone_hz).into_bytes();
    BatchEvent {
        start_sample: (absolute_time_s.max(0.0) * AUDIO_RATE) as u64,
        lead_s: 0.0,
        duration_s: 0.25,
        source: "MARKER".to_owned(),
        dest: "NAV".to_owned(),
        frame_type: "MARKER".to_owned(),
        summary: summary.clone(),
        payload: summary,
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "MARKER".to_owned(),
            fields,
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["MARKER", reading.kind.label()], &raw),
        dedupe_s: 3.0,
        snr_db: None,
        spot: None,
    }
}

struct MarkerEngine {
    decoder: MarkerDecoder,
    rate: f64,
    base_time_s: f64,
    expected_start: u64,
    started: bool,
}

impl MarkerEngine {
    fn new() -> Self {
        Self {
            decoder: MarkerDecoder::new(25_000.0),
            rate: 0.0,
            base_time_s: 0.0,
            expected_start: 0,
            started: false,
        }
    }
    fn reset(&mut self, block: &IqBlock) {
        self.rate = block.sample_rate.max(1.0);
        self.decoder = MarkerDecoder::new(self.rate);
        self.base_time_s = block.start_sample as f64 / self.rate;
        self.expected_start = block.start_sample;
        self.started = true;
    }
    fn push(&mut self, block: &IqBlock) -> Vec<BatchEvent> {
        if !self.started
            || (block.sample_rate - self.rate).abs() > 1.0
            || block.start_sample != self.expected_start
        {
            self.reset(block);
        }
        let readings = self.decoder.push(&block.samples);
        self.expected_start = block.start_sample + block.samples.len() as u64;
        readings
            .iter()
            .map(|r| marker_event(r, self.base_time_s + r.time_s))
            .collect()
    }
}

fn ils_event(reading: &IlsReading, absolute_time_s: f64) -> BatchEvent {
    let summary = format!(
        "{} DDM {:+.3} ({:+.2}°)",
        reading.kind.label(),
        reading.ddm,
        reading.deviation_deg
    );
    let fields = vec![
        ("Mode".to_owned(), reading.kind.label().to_owned()),
        ("DDM".to_owned(), format!("{:+.3}", reading.ddm)),
        (
            "Deviation".to_owned(),
            format!("{:+.2}°", reading.deviation_deg),
        ),
        (
            "90 Hz modulation".to_owned(),
            format!("{:.3}", reading.tone90),
        ),
        (
            "150 Hz modulation".to_owned(),
            format!("{:.3}", reading.tone150),
        ),
        ("Signal".to_owned(), format!("{:.4}", reading.signal)),
    ];
    let raw = format!("{:+.3}", reading.ddm).into_bytes();
    BatchEvent {
        start_sample: (absolute_time_s.max(0.0) * AUDIO_RATE) as u64,
        lead_s: 0.0,
        duration_s: 0.5,
        source: match reading.kind {
            IlsKind::Localizer => "ILS-LOC".to_owned(),
            IlsKind::Glideslope => "ILS-GS".to_owned(),
        },
        dest: "NAV".to_owned(),
        frame_type: match reading.kind {
            IlsKind::Localizer => "ILS-LOC".to_owned(),
            IlsKind::Glideslope => "ILS-GS".to_owned(),
        },
        summary: summary.clone(),
        payload: summary,
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "ILS".to_owned(),
            fields,
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(
            &[
                "ILS",
                reading.kind.label(),
                &format!("{:+.1}", reading.deviation_deg),
            ],
            &raw,
        ),
        dedupe_s: 2.0,
        snr_db: None,
        spot: None,
    }
}

struct IlsEngine {
    kind: IlsKind,
    decoder: IlsDecoder,
    ident: NavIdentDecoder,
    rate: f64,
    base_time_s: f64,
    expected_start: u64,
    started: bool,
}

impl IlsEngine {
    fn new(kind: IlsKind) -> Self {
        Self {
            kind,
            decoder: IlsDecoder::new(25_000.0, kind),
            ident: NavIdentDecoder::new(25_000.0),
            rate: 0.0,
            base_time_s: 0.0,
            expected_start: 0,
            started: false,
        }
    }
    fn reset(&mut self, block: &IqBlock) {
        self.rate = block.sample_rate.max(1.0);
        self.decoder = IlsDecoder::new(self.rate, self.kind);
        self.ident = NavIdentDecoder::new(self.rate);
        self.base_time_s = block.start_sample as f64 / self.rate;
        self.expected_start = block.start_sample;
        self.started = true;
    }
    fn push(&mut self, block: &IqBlock) -> Vec<BatchEvent> {
        if !self.started
            || (block.sample_rate - self.rate).abs() > 1.0
            || block.start_sample != self.expected_start
        {
            self.reset(block);
        }
        let readings = self.decoder.push(&block.samples);
        let idents = self.ident.push(&block.samples);
        self.expected_start = block.start_sample + block.samples.len() as u64;
        let mut out: Vec<BatchEvent> = readings
            .iter()
            .map(|r| ils_event(r, self.base_time_s + r.time_s))
            .collect();
        let service = match self.kind {
            IlsKind::Localizer => "ILS-LOC",
            IlsKind::Glideslope => "ILS-GS",
        };
        out.extend(
            idents
                .iter()
                .map(|i| nav_ident_event(service, i, self.base_time_s + i.time_s)),
        );
        out
    }

    fn flush(&mut self) -> Vec<BatchEvent> {
        let service = match self.kind {
            IlsKind::Localizer => "ILS-LOC",
            IlsKind::Glideslope => "ILS-GS",
        };
        self.ident
            .flush()
            .iter()
            .map(|i| nav_ident_event(service, i, self.base_time_s + i.time_s))
            .collect()
    }
}

fn vor_event(reading: &VorReading, absolute_time_s: f64) -> BatchEvent {
    let radial = reading.radial_deg.rem_euclid(360.0);
    let summary = format!("VOR radial {radial:.1}°");
    let fields = vec![
        (
            "Mode".to_owned(),
            "VOR (analog 30 Hz AM / 9960 Hz FM subcarrier)".to_owned(),
        ),
        ("Radial".to_owned(), format!("{radial:.2}°")),
        (
            "Reference level".to_owned(),
            format!("{:.4}", reading.ref_level),
        ),
        (
            "Variable level".to_owned(),
            format!("{:.4}", reading.var_level),
        ),
        ("Signal".to_owned(), format!("{:.4}", reading.signal)),
    ];
    let raw = format!("{:.2}", radial).into_bytes();
    BatchEvent {
        start_sample: (absolute_time_s.max(0.0) * AUDIO_RATE) as u64,
        lead_s: 0.0,
        duration_s: 0.5,
        source: "VOR".to_owned(),
        dest: "NAV".to_owned(),
        frame_type: "VOR".to_owned(),
        summary: summary.clone(),
        payload: summary,
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "VOR".to_owned(),
            fields,
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["VOR", &format!("{:.1}", radial)], &raw),
        dedupe_s: 2.0,
        snr_db: None,
        spot: None,
    }
}

struct VorEngine {
    decoder: VorDecoder,
    ident: NavIdentDecoder,
    rate: f64,
    base_time_s: f64,
    expected_start: u64,
    started: bool,
}

impl VorEngine {
    fn new() -> Self {
        Self {
            decoder: VorDecoder::new(25_000.0),
            ident: NavIdentDecoder::new(25_000.0),
            rate: 0.0,
            base_time_s: 0.0,
            expected_start: 0,
            started: false,
        }
    }
    fn reset(&mut self, block: &IqBlock) {
        self.rate = block.sample_rate.max(1.0);
        self.decoder = VorDecoder::new(self.rate);
        self.ident = NavIdentDecoder::new(self.rate);
        self.base_time_s = block.start_sample as f64 / self.rate;
        self.expected_start = block.start_sample;
        self.started = true;
    }
    fn push(&mut self, block: &IqBlock) -> Vec<BatchEvent> {
        if !self.started
            || (block.sample_rate - self.rate).abs() > 1.0
            || block.start_sample != self.expected_start
        {
            self.reset(block);
        }
        let readings = self.decoder.push(&block.samples);
        let idents = self.ident.push(&block.samples);
        self.expected_start = block.start_sample + block.samples.len() as u64;
        let mut out: Vec<BatchEvent> = readings
            .iter()
            .map(|r| vor_event(r, self.base_time_s + r.time_s))
            .collect();
        out.extend(
            idents
                .iter()
                .map(|i| nav_ident_event("VOR", i, self.base_time_s + i.time_s)),
        );
        out
    }

    fn flush(&mut self) -> Vec<BatchEvent> {
        self.ident
            .flush()
            .iter()
            .map(|i| nav_ident_event("VOR", i, self.base_time_s + i.time_s))
            .collect()
    }
}

fn tetra_event(sync: &TetraSync, absolute_time_s: f64) -> BatchEvent {
    let summary = if sync.summary.is_empty() {
        format!(
            "TETRA MCC {} MNC {} CC {} TN {} FN {} MN {}",
            sync.mcc, sync.mnc, sync.colour_code, sync.tn, sync.fn_num, sync.mn
        )
    } else {
        sync.summary.clone()
    };
    let bits_string = |bits: &[u8]| -> String {
        bits.iter()
            .map(|&b| if b != 0 { '1' } else { '0' })
            .collect()
    };
    let bit_string = bits_string(&sync.raw);
    let sb2_string = bits_string(&sync.sb2_bits);
    let bbk_string = bits_string(&sync.bbk_bits);
    let blk1_string = bits_string(&sync.block1_bits);
    let blk2_string = bits_string(&sync.block2_bits);
    let kind = if sync.burst_kind.is_empty() {
        "SB"
    } else {
        sync.burst_kind.as_str()
    };
    let mut fields = vec![
        (
            "Mode".to_owned(),
            format!("TETRA {} (pi/4-DQPSK 18 kbaud)", kind),
        ),
        ("Burst".to_owned(), kind.to_owned()),
        ("MCC".to_owned(), sync.mcc.to_string()),
        ("MNC".to_owned(), sync.mnc.to_string()),
        ("Colour code".to_owned(), sync.colour_code.to_string()),
    ];
    if kind == "SB" {
        fields.extend([
            ("Timeslot".to_owned(), sync.tn.to_string()),
            ("Frame number".to_owned(), sync.fn_num.to_string()),
            ("Multiframe".to_owned(), sync.mn.to_string()),
            (
                "SB1 CRC".to_owned(),
                if sync.crc_ok { "ok" } else { "bad" }.to_owned(),
            ),
            ("SB1 bits".to_owned(), bit_string.clone()),
            (
                "SB2 CRC".to_owned(),
                if sync.sb2_crc_ok { "ok" } else { "bad" }.to_owned(),
            ),
            ("SB2 bits".to_owned(), sb2_string),
        ]);
    } else {
        fields.extend([
            (
                "Block 1 CRC".to_owned(),
                if sync.block1_crc_ok { "ok" } else { "bad" }.to_owned(),
            ),
            (
                "Block 1 length".to_owned(),
                format!("{} bits", sync.block1_bits.len()),
            ),
            ("Block 1 bits".to_owned(), blk1_string.clone()),
        ]);
        if !sync.block2_bits.is_empty() {
            fields.extend([
                (
                    "Block 2 CRC".to_owned(),
                    if sync.block2_crc_ok { "ok" } else { "bad" }.to_owned(),
                ),
                ("Block 2 bits".to_owned(), blk2_string.clone()),
            ]);
        }
    }
    fields.extend([
        (
            "BBK parity".to_owned(),
            if sync.bbk_ok { "ok" } else { "bad" }.to_owned(),
        ),
        ("BBK bits".to_owned(), bbk_string),
    ]);
    if let Some(aach) = &sync.aach {
        fields.push(("ACCESS-ASSIGN".to_owned(), aach.summary.clone()));
        if let Some(name) = aach.dl_usage_name() {
            fields.push((
                "DL usage".to_owned(),
                format!("{name} ({})", aach.dl_usage.unwrap_or(0)),
            ));
        }
        if let Some(name) = aach.ul_usage_name() {
            fields.push((
                "UL usage".to_owned(),
                format!("{name} ({})", aach.ul_usage.unwrap_or(0)),
            ));
        }
        if let Some((code, len)) = aach.access1 {
            fields.push((
                "ACCESS 1".to_owned(),
                format!("{}/{}", (b'A' + code) as char, len),
            ));
        }
        if let Some((code, len)) = aach.access2 {
            fields.push((
                "ACCESS 2".to_owned(),
                format!("{}/{}", (b'A' + code) as char, len),
            ));
        }
    }
    for (idx, info) in sync.l3.iter().enumerate() {
        let n = idx + 1;
        fields.push((format!("L3 block {n}"), info.summary.clone()));
        if let Some(ssi) = info.ssi {
            fields.push((format!("SSI {n}"), format!("0x{ssi:X} ({ssi})")));
        }
        if let Some(um) = info.usage_marker {
            fields.push((format!("Usage marker {n}"), um.to_string()));
        }
        if !info.llc_name.is_empty() {
            fields.push((format!("LLC {n}"), info.llc_name.clone()));
        }
        if let Some(ok) = info.llc_fcs_ok {
            fields.push((
                format!("LLC FCS {n}"),
                if ok { "ok" } else { "bad" }.to_owned(),
            ));
        }
        if !info.mle_name.is_empty() {
            let mut mle = info.mle_name.clone();
            if let Some(pdu) = &info.pdu_name {
                mle.push(' ');
                mle.push_str(pdu);
            }
            fields.push((format!("MLE {n}"), mle));
        }
        if let Some((nr, delay)) = info.slot_grant {
            fields.push((
                format!("Slot grant {n}"),
                format!("{nr} slots, delay {delay}"),
            ));
        }
        if let Some(ca) = &info.chan_alloc {
            fields.push((format!("Channel alloc {n}"), ca.summary.clone()));
        }
        if let Some(cmce) = &info.cmce {
            fields.push((format!("CMCE {n}"), cmce.summary.clone()));
            if let Some(sds) = &cmce.sds {
                if let Some(text) = &sds.text {
                    fields.push((format!("SDS text {n}"), text.clone()));
                }
            }
        }
        if let Some(mm) = &info.mm {
            fields.push((format!("MM {n}"), mm.summary.clone()));
        }
        if let Some(frag) = &info.mac_frag {
            fields.push((format!("MAC fragment {n}"), frag.summary.clone()));
        }
        if let Some(ad) = &info.access_define {
            fields.push((format!("Access define {n}"), ad.summary.clone()));
        }
        if let Some(sndcp) = &info.sndcp {
            fields.push((format!("SNDCP {n}"), sndcp.summary.clone()));
        }
    }
    if let Some(info) = &sync.reassembled {
        fields.push(("Reassembled L3".to_owned(), info.summary.clone()));
        if !info.llc_name.is_empty() {
            fields.push(("Reassembled LLC".to_owned(), info.llc_name.clone()));
        }
        if !info.mle_name.is_empty() {
            let mut mle = info.mle_name.clone();
            if let Some(pdu) = &info.pdu_name {
                mle.push(' ');
                mle.push_str(pdu);
            }
            fields.push(("Reassembled MLE".to_owned(), mle));
        }
        if let Some(cmce) = &info.cmce {
            fields.push(("Reassembled CMCE".to_owned(), cmce.summary.clone()));
            if let Some(sds) = &cmce.sds {
                if let Some(text) = &sds.text {
                    fields.push(("Reassembled SDS text".to_owned(), text.clone()));
                }
            }
        }
        if let Some(mm) = &info.mm {
            fields.push(("Reassembled MM".to_owned(), mm.summary.clone()));
        }
        if let Some(sndcp) = &info.sndcp {
            fields.push(("Reassembled SNDCP".to_owned(), sndcp.summary.clone()));
        }
    }
    if let Some(si) = &sync.sysinfo {
        fields.extend([
            ("SYSINFO".to_owned(), si.summary.clone()),
            ("Main carrier".to_owned(), si.main_carrier.to_string()),
            (
                "Downlink frequency".to_owned(),
                format!("{:.3} MHz", si.dl_freq_hz as f64 / 1e6),
            ),
        ]);
        if let Some(ul) = si.ul_freq_hz {
            fields.push((
                "Uplink frequency".to_owned(),
                format!("{:.3} MHz", ul as f64 / 1e6),
            ));
        }
        fields.extend([
            (
                "Duplex spacing".to_owned(),
                format!(
                    "{}{}",
                    si.duplex_spacing,
                    if si.reverse_operation { " reverse" } else { "" }
                ),
            ),
            (
                "Location area".to_owned(),
                format!("0x{:X}", si.location_area),
            ),
            (
                "Subscriber class".to_owned(),
                format!("0x{:04X}", si.subscriber_class),
            ),
            (
                "BS service details".to_owned(),
                format!("0x{:03X}", si.bs_service_details),
            ),
            ("BS services".to_owned(), si.bs_service_flags().join(", ")),
            (
                "Radio DL timeout".to_owned(),
                si.radio_dl_timeout.to_string(),
            ),
            (
                "Hyperframe".to_owned(),
                if si.cck_valid_no_hf {
                    format!("CCK 0x{:04X}", si.cck_id)
                } else {
                    format!("0x{:04X}", si.hyperframe_number)
                },
            ),
            (
                "Option field".to_owned(),
                format!(
                    "{} ({}) 0x{:05X}",
                    si.option_field,
                    si.option_field_name(),
                    si.option_value
                ),
            ),
        ]);
    }
    let payload = format!(
        "{} MCC {} MNC {} CC {}",
        kind, sync.mcc, sync.mnc, sync.colour_code
    );
    let raw = if !sync.block1_bits.is_empty() {
        sync.block1_bits.clone()
    } else {
        sync.raw.clone()
    };
    BatchEvent {
        start_sample: (absolute_time_s.max(0.0) * AUDIO_RATE) as u64,
        lead_s: 0.0,
        duration_s: 0.014,
        source: "TETRA".to_owned(),
        dest: "TETRA".to_owned(),
        frame_type: "TETRA".to_owned(),
        summary: summary.clone(),
        payload,
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "TETRA".to_owned(),
            fields,
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(
            &[
                "TETRA",
                kind,
                &sync.mcc.to_string(),
                &sync.mnc.to_string(),
                &sync.colour_code.to_string(),
                &bit_string,
                &blk1_string,
                &blk2_string,
            ],
            &raw,
        ),
        dedupe_s: 1.0,
        snr_db: None,
        spot: None,
    }
}

struct TetraEngine {
    decoder: TetraDecoder,
    rate: f64,
    base_time_s: f64,
    expected_start: u64,
    started: bool,
}

impl TetraEngine {
    fn new() -> Self {
        Self {
            decoder: TetraDecoder::new(72_000.0),
            rate: 0.0,
            base_time_s: 0.0,
            expected_start: 0,
            started: false,
        }
    }

    fn reset(&mut self, block: &IqBlock) {
        self.rate = block.sample_rate.max(1.0);
        self.decoder = TetraDecoder::new(self.rate);
        self.base_time_s = block.start_sample as f64 / self.rate;
        self.expected_start = block.start_sample;
        self.started = true;
    }

    fn push(&mut self, block: &IqBlock) -> Vec<BatchEvent> {
        if !self.started
            || (block.sample_rate - self.rate).abs() > 1.0
            || block.start_sample != self.expected_start
        {
            self.reset(block);
        }
        let syncs = self.decoder.push(&block.samples);
        self.expected_start = block.start_sample + block.samples.len() as u64;
        syncs
            .iter()
            .map(|sync| tetra_event(sync, self.base_time_s + sync.time_s))
            .collect()
    }
}

fn dab_event(frame: &DabFrame, absolute_time_s: f64) -> BatchEvent {
    let service_names: Vec<String> = frame
        .services
        .iter()
        .map(|s| {
            if s.label.is_empty() {
                format!("SId 0x{:X}", s.service_id)
            } else {
                s.label.clone()
            }
        })
        .collect();
    let summary = if service_names.is_empty() {
        if frame.ensemble.is_empty() {
            format!("DAB ensemble 0x{:04X}", frame.ensemble_id)
        } else {
            format!("DAB {}", frame.ensemble)
        }
    } else if frame.ensemble.is_empty() {
        format!("DAB {}", service_names.join(", "))
    } else {
        format!("DAB {}: {}", frame.ensemble, service_names.join(", "))
    };
    let mut fields = vec![
        ("Mode".to_owned(), "DAB Mode I".to_owned()),
        (
            "Ensemble".to_owned(),
            if frame.ensemble.is_empty() {
                "(unnamed)".to_owned()
            } else {
                frame.ensemble.clone()
            },
        ),
        (
            "Ensemble ID".to_owned(),
            format!("0x{:04X}", frame.ensemble_id),
        ),
        (
            "FIB CRC".to_owned(),
            format!(
                "{}/{} good{}",
                frame.fib_total.saturating_sub(frame.fib_errors),
                frame.fib_total,
                if frame.fib_errors > 0 {
                    format!(" ({} errors)", frame.fib_errors)
                } else {
                    String::new()
                }
            ),
        ),
    ];
    for (i, s) in frame.services.iter().enumerate() {
        let mut desc = format!("SId 0x{:X}", s.service_id);
        if let Some(short) = &s.short_label
            && !short.is_empty()
        {
            desc.push_str(&format!(" ({short})"));
        }
        if let Some(codec) = s.codec {
            desc.push_str(match codec {
                DabAudioCodec::Dab => " · DAB MP2",
                DabAudioCodec::DabPlus => " · DAB+ AAC",
            });
            if s.bitrate_kbps > 0 {
                desc.push_str(&format!(" {} kbps", s.bitrate_kbps));
            }
            if let Some(sub) = s.subchannel {
                desc.push_str(&format!(" subch {sub}"));
            }
        } else if s.component_id != 0 {
            desc.push_str(&format!(" · component 0x{:X}", s.component_id));
        }
        fields.push((format!("Service {}", i + 1), desc));
    }
    let raw_text = format!(
        "{}|{}|{}",
        frame.ensemble,
        frame.ensemble_id,
        frame
            .services
            .iter()
            .map(|s| format!("{}:{:X}:{}", s.label, s.service_id, s.component_id))
            .collect::<Vec<_>>()
            .join(",")
    );
    let raw = raw_text.as_bytes().to_vec();
    let payload = service_names.join(", ");
    BatchEvent {
        start_sample: (absolute_time_s.max(0.0) * AUDIO_RATE) as u64,
        lead_s: 0.0,
        duration_s: 0.096,
        source: "DAB".to_owned(),
        dest: "DAB".to_owned(),
        frame_type: "DAB".to_owned(),
        summary: summary.clone(),
        payload: payload.clone(),
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "DAB".to_owned(),
            fields,
            position: None,
            dab_services: frame
                .services
                .iter()
                .map(|s| DabServiceChoice {
                    service_id: s.service_id,
                    label: s.label.clone(),
                    codec: s.codec,
                    bitrate_kbps: s.bitrate_kbps,
                    subchannel: s.subchannel,
                })
                .collect(),
        }),
        fingerprint: fingerprint(&["DAB", &raw_text], &raw),
        dedupe_s: 2.0,
        snr_db: None,
        spot: None,
    }
}

fn dab_service_id(spec: &str) -> Option<u32> {
    let t = spec.trim();
    if let Some(hex) = t.strip_prefix("0x").or_else(|| t.strip_prefix("0X")) {
        u32::from_str_radix(hex, 16).ok()
    } else {
        t.parse::<u32>().ok()
    }
}

struct DabEngine {
    decoder: DabDecoder,
    rate: f64,
    base_time_s: f64,
    expected_start: u64,
    started: bool,
    /// Configured service selector: empty = auto, id = fixed, label = wait
    /// for a matching service in the FIC.
    service_spec: String,
    pending_label: Option<String>,
    pending_audio: Vec<f32>,
    last_error: Option<String>,
    status: Option<DabStatus>,
}

impl DabEngine {
    fn new(options: &ProtocolOptions, status: Option<DabStatus>) -> Self {
        let service_spec = options.dab_service.trim().to_owned();
        Self {
            decoder: DabDecoder::new(2_048_000.0),
            rate: 0.0,
            base_time_s: 0.0,
            expected_start: 0,
            started: false,
            service_spec,
            pending_label: None,
            pending_audio: Vec::new(),
            last_error: None,
            status,
        }
    }

    fn apply_service_selection(&mut self) {
        let spec = self.service_spec.trim().to_owned();
        self.pending_label = None;
        if spec.is_empty() {
            self.decoder.set_auto_service(true);
        } else if let Some(id) = dab_service_id(&spec) {
            self.decoder.select_service(Some(id));
        } else {
            // Resolve the label once the FIC lists the services.
            self.decoder.select_service(None);
            self.pending_label = Some(spec);
        }
    }

    fn reset(&mut self, block: &IqBlock) {
        self.rate = block.sample_rate.max(1.0);
        self.decoder = DabDecoder::new(self.rate);
        if let Some(status) = &self.status {
            *status.lock() = self.decoder.diagnostics();
        }
        self.apply_service_selection();
        self.pending_audio.clear();
        self.base_time_s = block.start_sample as f64 / self.rate;
        self.expected_start = block.start_sample;
        self.started = true;
    }

    fn push(&mut self, block: &IqBlock) -> Vec<BatchEvent> {
        if !self.started
            || (block.sample_rate - self.rate).abs() > 1.0
            || block.start_sample != self.expected_start
        {
            self.reset(block);
        }
        let frames = self.decoder.push(&block.samples);
        if let Some(status) = &self.status {
            *status.lock() = self.decoder.diagnostics();
        }
        if let Some(label) = self.pending_label.clone() {
            let needle = label.to_lowercase();
            if let Some(svc) = frames.iter().flat_map(|f| f.services.iter()).find(|s| {
                s.codec.is_some() && !s.label.is_empty() && s.label.to_lowercase().contains(&needle)
            }) {
                let id = svc.service_id;
                self.decoder.select_service(Some(id));
                self.pending_label = None;
            }
        }
        for chunk in self.decoder.drain_audio() {
            self.pending_audio.extend_from_slice(&chunk.samples);
        }
        if let Some(error) = self.decoder.take_audio_error() {
            self.last_error = Some(error);
        }
        self.expected_start = block.start_sample + block.samples.len() as u64;
        let mut out: Vec<BatchEvent> = frames
            .iter()
            .map(|frame| dab_event(frame, self.base_time_s + frame.time_s))
            .collect();
        if let Some(error) = self.last_error.take() {
            out.push(dab_error_event(&error, block.center_hz, block.offset_hz));
        }
        out
    }

    fn take_audio(&mut self) -> Vec<f32> {
        std::mem::take(&mut self.pending_audio)
    }
}

enum DvbDecoder {
    T(DvbTDecoder),
    T2(DvbT2Decoder),
}

impl DvbDecoder {
    fn push(&mut self, samples: &[(f32, f32)]) -> Vec<[u8; 188]> {
        match self {
            DvbDecoder::T(d) => d.push(samples),
            DvbDecoder::T2(d) => d.push(samples),
        }
    }
    fn services(&self) -> Vec<wavecore::ts::ServiceInfo> {
        match self {
            DvbDecoder::T(d) => d.services(),
            DvbDecoder::T2(d) => d.services(),
        }
    }
    fn current_programs(&self) -> std::collections::BTreeMap<u16, String> {
        match self {
            DvbDecoder::T(d) => d.current_programs(),
            DvbDecoder::T2(d) => d.current_programs(),
        }
    }
    fn locked(&self) -> bool {
        match self {
            DvbDecoder::T(d) => d.locked(),
            DvbDecoder::T2(d) => d.locked(),
        }
    }
    fn tps(&self) -> Option<wavecore::dvbt::TpsInfo> {
        match self {
            DvbDecoder::T(d) => d.tps(),
            DvbDecoder::T2(_) => None,
        }
    }
    fn t2_info(&self) -> Option<wavecore::dvbt2::DvbT2Info> {
        match self {
            DvbDecoder::T(_) => None,
            DvbDecoder::T2(d) => d.info().cloned(),
        }
    }
    fn cfo_hz(&self) -> Option<f64> {
        match self {
            DvbDecoder::T(d) => d.link_info().map(|(_, _, _, cfo)| cfo),
            DvbDecoder::T2(d) => d.cfo_hz(),
        }
    }
    fn constellation_diag(&self) -> Option<ConstellationDiag> {
        match self {
            DvbDecoder::T(d) => d.constellation().map(|c| ConstellationDiag {
                label: c.constellation.label().to_owned(),
                levels: c.constellation.levels_per_axis(),
                mer_db: c.mer_db,
                points: c.points,
            }),
            DvbDecoder::T2(d) => d.constellation().map(|c| ConstellationDiag {
                label: c.constellation.label().to_owned(),
                levels: c.constellation.levels_per_axis(),
                mer_db: c.mer_db,
                points: c.points,
            }),
        }
    }
    fn diagnostics(
        &self,
        tps: Option<&wavecore::dvbt::TpsInfo>,
        t2: Option<&wavecore::dvbt2::DvbT2Info>,
        services: usize,
    ) -> Vec<(String, String)> {
        let mut out = Vec::new();
        match self {
            DvbDecoder::T(d) => {
                if let Some((mode, guard, int_shift, cfo)) = d.link_info() {
                    out.push((
                        "OFDM".into(),
                        format!("{} · GI {}", mode.label(), guard.label()),
                    ));
                    out.push(("CFO".into(), format!("{cfo:+.1} Hz")));
                    out.push((
                        "Integer shift".into(),
                        int_shift
                            .map(|v| v.to_string())
                            .unwrap_or_else(|| "—".into()),
                    ));
                }
                if let Some(t) = tps {
                    out.push((
                        "Code rate".into(),
                        format!("{} / {}", t.code_rate_hp.label(), t.code_rate_lp.label()),
                    ));
                }
                out.push((
                    "FEC".into(),
                    if d.fec_started() {
                        "running"
                    } else {
                        "waiting"
                    }
                    .into(),
                ));
                out.push(("OFDM symbols".into(), d.symbols_processed().to_string()));
                out.push(("TS packets".into(), d.ts_packet_count().to_string()));
                let attempts = d.rs_attempt_count();
                let failures = d.rs_failure_count();
                out.push((
                    "RS blocks".into(),
                    format!("{attempts} · {failures} failed"),
                ));
                out.push(("Services".into(), services.to_string()));
            }
            DvbDecoder::T2(d) => {
                if let Some(cfo) = d.cfo_hz() {
                    out.push(("CFO".into(), format!("{cfo:+.1} Hz")));
                }
                out.push(("Frames".into(), d.frames_decoded().to_string()));
                out.push(("Decode errors".into(), d.decode_errors().to_string()));
                out.push((
                    "Consecutive fails".into(),
                    d.consecutive_failures().to_string(),
                ));
                out.push(("TS packets".into(), d.ts_packet_count().to_string()));
                out.push(("Services".into(), services.to_string()));
                if let Some((s1, s2)) = d.p1_signal() {
                    out.push(("P1".into(), format!("S1={s1} · S2={s2}")));
                }
                if let Some(i) = t2 {
                    out.push((
                        "IDs".into(),
                        format!(
                            "T2 {} · net {} · cell {}",
                            i.t2_system_id, i.network_id, i.cell_id
                        ),
                    ));
                    out.push(("PLPs".into(), i.plps.len().to_string()));
                }
            }
        }
        out
    }
    fn take_audio_error(&mut self) -> Option<String> {
        match self {
            DvbDecoder::T(d) => d.take_audio_error(),
            DvbDecoder::T2(d) => d.take_audio_error(),
        }
    }
    fn select_service(&mut self, program: Option<u16>) {
        match self {
            DvbDecoder::T(d) => d.select_service(program),
            DvbDecoder::T2(d) => d.select_service(program),
        }
    }
    fn drain_audio(&mut self) -> Vec<wavecore::dvbt::DvbTAudio> {
        match self {
            DvbDecoder::T(d) => d.drain_audio(),
            DvbDecoder::T2(d) => d.drain_audio(),
        }
    }
}

struct DvbTEngine {
    decoder: DvbDecoder,
    is_t2: bool,
    rate: f64,
    base_time_s: f64,
    expected_start: u64,
    started: bool,
    hub: Arc<DvbTHub>,
    applied_program: u16,
    /// Decoded audio chunks `(programme, optional PTS, samples)` received
    /// since the last call.  Alignment onto the monitor output timeline is
    /// performed by the DSP mixer, which knows the absolute ring frame.
    pending_audio: std::collections::VecDeque<(u16, Option<u64>, Vec<f32>)>,
    last_error: Option<String>,
}

/// Decoded DVB audio chunk with the programme timeline that schedules it.
pub(crate) struct TimedPcmChunk {
    pub pts: Option<u64>,
    pub timeline: std::sync::Arc<crate::avsync::ProgramTimeline>,
    pub timeline_generation: u64,
    pub samples: Vec<f32>,
}

impl DvbTEngine {
    fn new(hub: Arc<DvbTHub>) -> Self {
        Self::new_with_mode(hub, false)
    }

    fn new_t2(hub: Arc<DvbTHub>) -> Self {
        Self::new_with_mode(hub, true)
    }

    fn new_with_mode(hub: Arc<DvbTHub>, is_t2: bool) -> Self {
        let decoder = if is_t2 {
            DvbDecoder::T2(DvbT2Decoder::new(10_000_000.0))
        } else {
            DvbDecoder::T(DvbTDecoder::new(10_000_000.0))
        };
        let mut engine = Self {
            decoder,
            is_t2,
            rate: 0.0,
            base_time_s: 0.0,
            expected_start: 0,
            started: false,
            hub,
            applied_program: u16::MAX,
            pending_audio: std::collections::VecDeque::new(),
            last_error: None,
        };
        engine.apply_selection();
        engine
    }

    fn apply_selection(&mut self) {
        let sel = self.hub.selected_program();
        if sel != self.applied_program {
            self.decoder
                .select_service(if sel == 0 { None } else { Some(sel) });
            self.applied_program = sel;
            // Queued chunks carry the previous service's PTS timeline.
            self.pending_audio.clear();
        }
    }

    fn reset(&mut self, block: &IqBlock) {
        self.rate = block.sample_rate.max(1.0);
        self.decoder = if self.is_t2 {
            DvbDecoder::T2(DvbT2Decoder::new(self.rate))
        } else {
            DvbDecoder::T(DvbTDecoder::new(self.rate))
        };
        self.hub.reset_stream();
        self.applied_program = u16::MAX;
        self.apply_selection();
        self.pending_audio.clear();
        self.base_time_s = block.start_sample as f64 / self.rate;
        self.expected_start = block.start_sample;
        self.started = true;
    }

    fn push(&mut self, block: &IqBlock) -> Vec<BatchEvent> {
        if !self.started
            || (block.sample_rate - self.rate).abs() > 1.0
            || block.start_sample != self.expected_start
        {
            self.reset(block);
        }
        self.apply_selection();
        let packets = self.decoder.push(&block.samples);
        let services = self.decoder.services();
        self.hub.update_services(&services);
        self.hub.update_epg(&self.decoder.current_programs());
        let locked = self.decoder.locked();
        let tps = self.decoder.tps();
        let t2 = self.decoder.t2_info();
        let cfo_hz = self.decoder.cfo_hz();
        let mut error = self.decoder.take_audio_error();
        if error.is_some() {
            self.last_error = error.take();
        }
        let mut diag = self
            .decoder
            .diagnostics(tps.as_ref(), t2.as_ref(), services.len());
        if self.applied_program != 0
            && let Some(stats) = self.hub.timeline_stats(self.applied_program)
        {
            let buffer_ms = (crate::avsync::AUDIO_LEAD_FRAMES as f64 + stats.lead_frames as f64)
                .max(0.0)
                * 1000.0
                / 48_000.0;
            diag.push(("Audio buffer".into(), format!("{buffer_ms:.0} ms")));
            diag.push((
                "Audio placement".into(),
                format!(
                    "{:.1} s · {:.1} ms trimmed · {} reanchor",
                    stats.audio_frames_placed as f64 / 48_000.0,
                    stats.audio_frames_trimmed as f64 * 1000.0 / 48_000.0,
                    stats.audio_reanchors
                ),
            ));
            if stats.rate_ppm != 0 {
                diag.push(("Clock trim".into(), format!("{:+} ppm", stats.rate_ppm)));
            }
            if let Some(offset_ms) = self.hub.video_offset_ms() {
                diag.push(("A/V residual".into(), format!("{offset_ms:+} ms")));
            }
        }
        let constellation = self.decoder.constellation_diag();
        self.hub
            .set_status(locked, tps, t2, services.len(), self.last_error.take());
        self.hub.set_cfo_hz(cfo_hz);
        self.hub.set_diagnostics(constellation, diag);
        if self.hub.video_active() {
            self.hub.forward_packets(&packets);
        }
        let program = self.applied_program;
        for chunk in self.decoder.drain_audio() {
            if !chunk.samples.is_empty() {
                self.pending_audio
                    .push_back((program, chunk.pts, chunk.samples));
            }
        }
        // Bound the pending queue (~10 s of AAC chunks) if the decoder thread
        // is not being drained.
        while self.pending_audio.len() > 400 {
            self.pending_audio.pop_front();
        }
        if let Some(err) = self.decoder.take_audio_error() {
            self.last_error = Some(err);
        }
        self.expected_start = block.start_sample + block.samples.len() as u64;
        Vec::new()
    }

    fn take_audio(&mut self) -> Vec<TimedPcmChunk> {
        if self.pending_audio.is_empty() {
            return Vec::new();
        }
        if !self.hub.audio_timeline_live(self.applied_program) {
            // Unselected or channel unmonitored: discard decoded audio; the
            // programme timeline free-runs video until audio resumes.
            self.pending_audio.clear();
            return Vec::new();
        }
        let mut out = Vec::with_capacity(self.pending_audio.len());
        while let Some((program, pts, samples)) = self.pending_audio.pop_front() {
            if samples.is_empty() {
                continue;
            }
            let timeline = self.hub.timeline_for(program);
            let timeline_generation = timeline.generation();
            let _ = program;
            out.push(TimedPcmChunk {
                pts,
                timeline,
                timeline_generation,
                samples,
            });
        }
        out
    }
}

fn dab_error_event(error: &str, center_hz: f64, offset_hz: f64) -> BatchEvent {
    let summary = format!("DAB audio: {error}");
    let raw = error.as_bytes().to_vec();
    BatchEvent {
        start_sample: 0,
        lead_s: 0.0,
        duration_s: 0.0,
        source: "DAB".to_owned(),
        dest: "DAB".to_owned(),
        frame_type: "DAB-AUDIO-ERROR".to_owned(),
        summary: summary.clone(),
        payload: String::new(),
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "DAB".to_owned(),
            fields: vec![
                ("Error".to_owned(), error.to_owned()),
                (
                    "Frequency".to_owned(),
                    format!("{:.3} MHz", (center_hz + offset_hz) / 1e6),
                ),
            ],
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["dab-audio-error", error], &raw),
        dedupe_s: 10.0,
        snr_db: None,
        spot: None,
    }
}

fn dcf77_event(msg: &Dcf77Time, absolute_time_s: f64) -> BatchEvent {
    let text = msg.text();
    let raw = msg.bits.to_vec();
    let mut bit_string = String::with_capacity(59);
    for &b in &msg.bits {
        bit_string.push(if b != 0 { '1' } else { '0' });
    }
    let fields = vec![
        ("Time".to_owned(), text.clone()),
        ("Weekday".to_owned(), msg.weekday_name().to_owned()),
        (
            "Summer time".to_owned(),
            if msg.summer_time {
                "yes (CEST)"
            } else {
                "no (CET)"
            }
            .to_owned(),
        ),
        (
            "Leap second".to_owned(),
            if msg.leap_second { "yes" } else { "no" }.to_owned(),
        ),
        ("Frame bits".to_owned(), bit_string),
    ];
    BatchEvent {
        start_sample: (absolute_time_s.max(0.0) * AUDIO_RATE) as u64,
        lead_s: 0.5,
        duration_s: 59.0,
        source: "DCF77".to_owned(),
        dest: "TIME".to_owned(),
        frame_type: "DCF77".to_owned(),
        summary: text.clone(),
        payload: text,
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "DCF77".to_owned(),
            fields,
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["DCF77", &format!("{}", msg.time_s)], &raw),
        dedupe_s: 55.0,
        snr_db: None,
        spot: None,
    }
}

struct Dcf77Engine {
    decoder: Dcf77Decoder,
    rate: f64,
    decim: usize,
    effective_rate: f64,
    started: bool,
    expected_start: u64,
    base_time_s: f64,
    dec_sum: f64,
    dec_count: usize,
}

impl Dcf77Engine {
    fn new() -> Self {
        Self {
            decoder: Dcf77Decoder::new(1_000.0),
            rate: 0.0,
            decim: 1,
            effective_rate: 1_000.0,
            started: false,
            expected_start: 0,
            base_time_s: 0.0,
            dec_sum: 0.0,
            dec_count: 0,
        }
    }

    fn reset(&mut self, block: &IqBlock) {
        self.rate = block.sample_rate.max(1.0);
        self.decim = ((self.rate / 1_000.0).round() as usize).max(1);
        self.effective_rate = self.rate / self.decim as f64;
        self.decoder = Dcf77Decoder::new(self.effective_rate);
        self.base_time_s = block.start_sample as f64 / self.rate;
        self.expected_start = block.start_sample;
        self.started = true;
        self.dec_sum = 0.0;
        self.dec_count = 0;
    }

    fn push(&mut self, block: &IqBlock) -> Vec<BatchEvent> {
        if !self.started
            || (block.sample_rate - self.rate).abs() > 1.0
            || block.start_sample != self.expected_start
        {
            self.reset(block);
        }
        let mut out = Vec::new();
        let mut batch = Vec::new();
        let decim = self.decim;
        for &(re, im) in &block.samples {
            let mag = ((re as f64) * (re as f64) + (im as f64) * (im as f64)).sqrt();
            self.dec_sum += mag;
            self.dec_count += 1;
            if self.dec_count >= decim {
                batch.push((self.dec_sum / self.dec_count as f64) as f32);
                self.dec_sum = 0.0;
                self.dec_count = 0;
                if batch.len() >= 256 {
                    for msg in self.decoder.push(&batch) {
                        let abs_t = self.base_time_s + msg.time_s;
                        out.push(dcf77_event(&msg, abs_t));
                    }
                    batch.clear();
                }
            }
        }
        if !batch.is_empty() {
            for msg in self.decoder.push(&batch) {
                let abs_t = self.base_time_s + msg.time_s;
                out.push(dcf77_event(&msg, abs_t));
            }
        }
        self.expected_start = block.start_sample + block.samples.len() as u64;
        out
    }
}

struct WwvEngine {
    decoder: WwvDecoder,
    rate: f64,
    started: bool,
    expected_start: u64,
    base_time_s: f64,
    next_pos: f64,
    prev_mag: f32,
    batch: Vec<f32>,
}

impl WwvEngine {
    const TARGET_RATE: f64 = 4_000.0;

    fn new() -> Self {
        Self {
            decoder: WwvDecoder::new(Self::TARGET_RATE),
            rate: 0.0,
            started: false,
            expected_start: 0,
            base_time_s: 0.0,
            next_pos: 0.0,
            prev_mag: 0.0,
            batch: Vec::new(),
        }
    }

    fn reset(&mut self, block: &IqBlock) {
        self.rate = block.sample_rate.max(1.0);
        self.decoder = WwvDecoder::new(Self::TARGET_RATE);
        self.base_time_s = block.start_sample as f64 / self.rate;
        self.expected_start = block.start_sample;
        self.next_pos = block.start_sample as f64;
        self.prev_mag = 0.0;
        self.batch.clear();
        self.started = true;
    }

    fn flush(&mut self, out: &mut Vec<BatchEvent>) {
        if self.batch.is_empty() {
            return;
        }
        for msg in self.decoder.push(&self.batch) {
            out.push(wwv_event(&msg, self.base_time_s + msg.time_s));
        }
        self.batch.clear();
    }

    fn push(&mut self, block: &IqBlock) -> Vec<BatchEvent> {
        if !self.started
            || (block.sample_rate - self.rate).abs() > 1.0
            || block.start_sample != self.expected_start
        {
            self.reset(block);
        }
        let mut out = Vec::new();
        let step = self.rate / Self::TARGET_RATE;
        let first_idx = block.start_sample as f64;
        for (i, &(re, im)) in block.samples.iter().enumerate() {
            let mag = ((re as f64) * (re as f64) + (im as f64) * (im as f64)).sqrt() as f32;
            let idx = first_idx + i as f64;
            if self.next_pos <= idx {
                let prev_idx = idx - 1.0;
                while self.next_pos <= idx {
                    let val = if i == 0 && (self.next_pos - idx).abs() < 1e-9 {
                        mag
                    } else {
                        let frac = (self.next_pos - prev_idx).clamp(0.0, 1.0) as f32;
                        self.prev_mag + (mag - self.prev_mag) * frac
                    };
                    self.batch.push(val);
                    self.next_pos += step;
                }
            }
            self.prev_mag = mag;
            if self.batch.len() >= 256 {
                self.flush(&mut out);
            }
        }
        self.flush(&mut out);
        self.expected_start = block.start_sample + block.samples.len() as u64;
        out
    }
}

struct WwvbEngine {
    decoder: WwvbDecoder,
    rate: f64,
    decim: usize,
    started: bool,
    expected_start: u64,
    base_time_s: f64,
    dec_sum: f64,
    dec_count: usize,
}

impl WwvbEngine {
    fn new() -> Self {
        Self {
            decoder: WwvbDecoder::new(1_000.0),
            rate: 0.0,
            decim: 1,
            started: false,
            expected_start: 0,
            base_time_s: 0.0,
            dec_sum: 0.0,
            dec_count: 0,
        }
    }

    fn reset(&mut self, block: &IqBlock) {
        self.rate = block.sample_rate.max(1.0);
        self.decim = ((self.rate / 1_000.0).round() as usize).max(1);
        let effective_rate = self.rate / self.decim as f64;
        self.decoder = WwvbDecoder::new(effective_rate);
        self.base_time_s = block.start_sample as f64 / self.rate;
        self.expected_start = block.start_sample;
        self.started = true;
        self.dec_sum = 0.0;
        self.dec_count = 0;
    }

    fn push(&mut self, block: &IqBlock) -> Vec<BatchEvent> {
        if !self.started
            || (block.sample_rate - self.rate).abs() > 1.0
            || block.start_sample != self.expected_start
        {
            self.reset(block);
        }
        let mut out = Vec::new();
        let mut batch = Vec::new();
        let decim = self.decim;
        for &(re, im) in &block.samples {
            let mag = ((re as f64) * (re as f64) + (im as f64) * (im as f64)).sqrt();
            self.dec_sum += mag;
            self.dec_count += 1;
            if self.dec_count >= decim {
                batch.push((self.dec_sum / self.dec_count as f64) as f32);
                self.dec_sum = 0.0;
                self.dec_count = 0;
                if batch.len() >= 256 {
                    for msg in self.decoder.push(&batch) {
                        out.push(wwvb_event(&msg, self.base_time_s + msg.time_s));
                    }
                    batch.clear();
                }
            }
        }
        if !batch.is_empty() {
            for msg in self.decoder.push(&batch) {
                out.push(wwvb_event(&msg, self.base_time_s + msg.time_s));
            }
        }
        self.expected_start = block.start_sample + block.samples.len() as u64;
        out
    }
}

struct MsfEngine {
    decoder: MsfDecoder,
    rate: f64,
    decim: usize,
    started: bool,
    expected_start: u64,
    base_time_s: f64,
    dec_sum: f64,
    dec_count: usize,
}

impl MsfEngine {
    fn new() -> Self {
        Self {
            decoder: MsfDecoder::new(1_000.0),
            rate: 0.0,
            decim: 1,
            started: false,
            expected_start: 0,
            base_time_s: 0.0,
            dec_sum: 0.0,
            dec_count: 0,
        }
    }

    fn reset(&mut self, block: &IqBlock) {
        self.rate = block.sample_rate.max(1.0);
        self.decim = ((self.rate / 1_000.0).round() as usize).max(1);
        let effective_rate = self.rate / self.decim as f64;
        self.decoder = MsfDecoder::new(effective_rate);
        self.base_time_s = block.start_sample as f64 / self.rate;
        self.expected_start = block.start_sample;
        self.started = true;
        self.dec_sum = 0.0;
        self.dec_count = 0;
    }

    fn push(&mut self, block: &IqBlock) -> Vec<BatchEvent> {
        if !self.started
            || (block.sample_rate - self.rate).abs() > 1.0
            || block.start_sample != self.expected_start
        {
            self.reset(block);
        }
        let mut out = Vec::new();
        let mut batch = Vec::new();
        let decim = self.decim;
        for &(re, im) in &block.samples {
            let mag = ((re as f64) * (re as f64) + (im as f64) * (im as f64)).sqrt();
            self.dec_sum += mag;
            self.dec_count += 1;
            if self.dec_count >= decim {
                batch.push((self.dec_sum / self.dec_count as f64) as f32);
                self.dec_sum = 0.0;
                self.dec_count = 0;
                if batch.len() >= 256 {
                    for msg in self.decoder.push(&batch) {
                        out.push(msf_event(&msg, self.base_time_s + msg.time_s));
                    }
                    batch.clear();
                }
            }
        }
        if !batch.is_empty() {
            for msg in self.decoder.push(&batch) {
                out.push(msf_event(&msg, self.base_time_s + msg.time_s));
            }
        }
        self.expected_start = block.start_sample + block.samples.len() as u64;
        out
    }
}

struct JjyEngine {
    decoder: JjyDecoder,
    rate: f64,
    decim: usize,
    started: bool,
    expected_start: u64,
    base_time_s: f64,
    dec_sum: f64,
    dec_count: usize,
}

impl JjyEngine {
    fn new() -> Self {
        Self {
            decoder: JjyDecoder::new(1_000.0),
            rate: 0.0,
            decim: 1,
            started: false,
            expected_start: 0,
            base_time_s: 0.0,
            dec_sum: 0.0,
            dec_count: 0,
        }
    }

    fn reset(&mut self, block: &IqBlock) {
        self.rate = block.sample_rate.max(1.0);
        self.decim = ((self.rate / 1_000.0).round() as usize).max(1);
        let effective_rate = self.rate / self.decim as f64;
        self.decoder = JjyDecoder::new(effective_rate);
        self.base_time_s = block.start_sample as f64 / self.rate;
        self.expected_start = block.start_sample;
        self.started = true;
        self.dec_sum = 0.0;
        self.dec_count = 0;
    }

    fn push(&mut self, block: &IqBlock) -> Vec<BatchEvent> {
        if !self.started
            || (block.sample_rate - self.rate).abs() > 1.0
            || block.start_sample != self.expected_start
        {
            self.reset(block);
        }
        let mut out = Vec::new();
        let mut batch = Vec::new();
        let decim = self.decim;
        for &(re, im) in &block.samples {
            let mag = ((re as f64) * (re as f64) + (im as f64) * (im as f64)).sqrt();
            self.dec_sum += mag;
            self.dec_count += 1;
            if self.dec_count >= decim {
                batch.push((self.dec_sum / self.dec_count as f64) as f32);
                self.dec_sum = 0.0;
                self.dec_count = 0;
                if batch.len() >= 256 {
                    for msg in self.decoder.push(&batch) {
                        out.push(jjy_event(&msg, self.base_time_s + msg.time_s));
                    }
                    batch.clear();
                }
            }
        }
        if !batch.is_empty() {
            for msg in self.decoder.push(&batch) {
                out.push(jjy_event(&msg, self.base_time_s + msg.time_s));
            }
        }
        self.expected_start = block.start_sample + block.samples.len() as u64;
        out
    }
}

struct Vdl2Engine {
    buffer: Vec<(f32, f32)>,
    buffer_start: u64,
    expected_start: u64,
    rate: f64,
    started: bool,
    seen: Vec<(u64, f64)>,
}

impl Vdl2Engine {
    fn new() -> Self {
        Self {
            buffer: Vec::new(),
            buffer_start: 0,
            expected_start: 0,
            rate: 0.0,
            started: false,
            seen: Vec::new(),
        }
    }

    fn push(&mut self, block: &IqBlock) -> Vec<BatchEvent> {
        if !self.started
            || (block.sample_rate - self.rate).abs() > 1.0
            || block.start_sample != self.expected_start
        {
            self.buffer.clear();
            self.rate = block.sample_rate;
            self.started = true;
            self.seen.clear();
        }
        if self.buffer.is_empty() {
            self.buffer_start = block.start_sample;
        }
        self.buffer.extend_from_slice(&block.samples);
        let mut out = Vec::new();
        if self.rate < 30_000.0 {
            return out;
        }
        let window_samples = (2.5 * self.rate) as usize;
        let hop_samples = (1.0 * self.rate).max(1.0) as usize;
        while self.buffer.len() >= window_samples {
            let slice = self.buffer[..window_samples].to_vec();
            let base_time = self.buffer_start as f64 / self.rate;
            for frame in vdl2::decode_vdl2(&slice, self.rate) {
                let time_s = base_time + frame.time_s;
                use std::hash::{Hash, Hasher};
                let mut hasher = std::collections::hash_map::DefaultHasher::new();
                frame.src.hash(&mut hasher);
                frame.dst.hash(&mut hasher);
                frame.payload.hash(&mut hasher);
                let key = hasher.finish();
                if self
                    .seen
                    .iter()
                    .any(|(k, t)| *k == key && (t - time_s).abs() < 0.5)
                {
                    continue;
                }
                self.seen.push((key, time_s));
                if self.seen.len() > 256 {
                    self.seen.remove(0);
                }
                let mut event = vdl2_event(&frame);
                event.start_sample = (time_s.max(0.0) * AUDIO_RATE as f64) as u64;
                out.push(event);
            }
            self.buffer.drain(..hop_samples);
            self.buffer_start += hop_samples as u64;
        }
        self.expected_start = block.start_sample + block.samples.len() as u64;
        out
    }
}

fn ism_event(msg: &IsmMessage) -> BatchEvent {
    BatchEvent {
        start_sample: (msg.time_s.max(0.0) * AUDIO_RATE as f64) as u64,
        lead_s: 0.0,
        duration_s: 1.0,
        source: msg.id.clone(),
        dest: msg.model.clone(),
        frame_type: msg.protocol.clone(),
        summary: msg.summary.clone(),
        payload: msg.summary.clone(),
        raw: msg.raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: msg.protocol.clone(),
            fields: msg.fields.clone(),
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["ism", &msg.protocol, &msg.model, &msg.id], &msg.raw),
        dedupe_s: 1.0,
        snr_db: None,
        spot: None,
    }
}

struct IsmEngine {
    buffer: Vec<(f32, f32)>,
    buffer_start: u64,
    expected_start: u64,
    rate: f64,
    started: bool,
    seen: Vec<(u64, f64)>,
}

impl IsmEngine {
    fn new() -> Self {
        Self {
            buffer: Vec::new(),
            buffer_start: 0,
            expected_start: 0,
            rate: 0.0,
            started: false,
            seen: Vec::new(),
        }
    }

    fn push(&mut self, block: &IqBlock) -> Vec<BatchEvent> {
        if !self.started
            || (block.sample_rate - self.rate).abs() > 1.0
            || block.start_sample != self.expected_start
        {
            self.buffer.clear();
            self.rate = block.sample_rate;
            self.started = true;
            self.seen.clear();
        }
        if self.buffer.is_empty() {
            self.buffer_start = block.start_sample;
        }
        self.buffer.extend_from_slice(&block.samples);
        let mut out = Vec::new();
        if self.rate < 100_000.0 {
            self.expected_start = block.start_sample + block.samples.len() as u64;
            return out;
        }
        let window_samples = (2.0 * self.rate) as usize;
        let hop_samples = (1.0 * self.rate).max(1.0) as usize;
        while self.buffer.len() >= window_samples {
            let slice = self.buffer[..window_samples].to_vec();
            let base_time = self.buffer_start as f64 / self.rate;
            let cfg = IsmConfig::default();
            let vfo_hz = block.center_hz + block.offset_hz;
            for msg in ism::decode_ism_at(&slice, self.rate, vfo_hz, &cfg) {
                let time_s = base_time + msg.time_s;
                let key = fingerprint(&["ism", &msg.protocol, &msg.model, &msg.id], &msg.raw);
                if self
                    .seen
                    .iter()
                    .any(|(k, t)| *k == key && (t - time_s).abs() < 1.0)
                {
                    continue;
                }
                self.seen.push((key, time_s));
                if self.seen.len() > 256 {
                    self.seen.remove(0);
                }
                let mut event = ism_event(&msg);
                event.start_sample = (time_s.max(0.0) * AUDIO_RATE as f64) as u64;
                out.push(event);
            }
            self.buffer.drain(..hop_samples);
            self.buffer_start += hop_samples as u64;
        }
        self.expected_start = block.start_sample + block.samples.len() as u64;
        out
    }
}

fn adsb_event(msg: &AdsbMessage) -> BatchEvent {
    let raw = msg.raw.clone();
    let frame_type = match msg.type_code {
        Some(tc) => format!("TC {tc}"),
        None => format!("DF {}", msg.df),
    };
    BatchEvent {
        start_sample: (msg.time_s.max(0.0) * AUDIO_RATE as f64) as u64,
        lead_s: 0.0,
        duration_s: 0.5,
        source: format!("{:06X}", msg.icao),
        dest: "ADS-B".to_owned(),
        frame_type,
        summary: msg.summary.clone(),
        payload: msg.summary.clone(),
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "ADS-B".to_owned(),
            fields: msg.fields.clone(),
            position: msg.position,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["adsb", &format!("{:06X}", msg.icao)], &raw),
        dedupe_s: 1.0,
        snr_db: None,
        spot: None,
    }
}

struct AdsBEngine {
    state: AdsbState,
    carry: Vec<(f32, f32)>,
    expected_start: u64,
    rate: f64,
    started: bool,
}

impl AdsBEngine {
    fn new() -> Self {
        Self {
            state: AdsbState::new(),
            carry: Vec::new(),
            expected_start: 0,
            rate: 0.0,
            started: false,
        }
    }

    fn push(&mut self, block: &IqBlock) -> Vec<BatchEvent> {
        if !self.started
            || (block.sample_rate - self.rate).abs() > 1.0
            || block.start_sample != self.expected_start
        {
            self.carry.clear();
            self.state = AdsbState::new();
            self.rate = block.sample_rate;
            self.started = true;
        }
        let carry_len = self.carry.len() as u64;
        let slice_start = block.start_sample.saturating_sub(carry_len);
        let new_start_time = block.start_sample as f64 / self.rate;
        let mut slice = Vec::with_capacity(self.carry.len() + block.samples.len());
        slice.extend(self.carry.drain(..));
        slice.extend_from_slice(&block.samples);
        let messages = adsb::decode_adsb_with_state(
            &slice,
            self.rate,
            slice_start as f64 / self.rate,
            &mut self.state,
        );
        let mut out = Vec::new();
        for message in messages {
            if message.time_s + 1e-9 >= new_start_time {
                out.push(adsb_event(&message));
            }
        }
        let tail_len = ((self.rate * 0.0005).ceil() as usize).max(1);
        if slice.len() > tail_len {
            self.carry
                .extend_from_slice(&slice[slice.len() - tail_len..]);
        } else {
            self.carry = slice;
        }
        self.expected_start = block.start_sample + block.samples.len() as u64;
        out
    }
}

/// Spawn a decoder thread fed by complex baseband IQ blocks (ADS-B).
pub fn spawn_iq<E: Into<EventSink>>(
    rx: Receiver<IqBlock>,
    events: E,
    config: DecodeConfig,
    snr_history: Arc<parking_lot::Mutex<crate::dsp::SnrHistory>>,
    channel_id: u32,
    next_id: Arc<AtomicU64>,
    hifi_audio: crate::audio::HifiAudioQueue,
    dvbt_hub: Option<Arc<DvbTHub>>,
    dab_status: Option<DabStatus>,
) -> DecodeHandle {
    let events: EventSink = events.into();
    let config = Arc::new(RwLock::new(config));
    let stats = Arc::new(DecodeStats::default());
    let stop = Arc::new(AtomicBool::new(false));
    let channel_id_atomic = Arc::new(AtomicU32::new(channel_id));
    let thread_config = config.clone();
    let thread_stats = stats.clone();
    let thread_stop = stop.clone();
    let thread_channel = channel_id_atomic.clone();
    let join = std::thread::Builder::new()
        .name("adsb-decode".into())
        .spawn(move || {
            enum IqEngine {
                AdsB(AdsBEngine),
                Vdl2(Vdl2Engine),
                Dcf77(Dcf77Engine),
                Wwvb(WwvbEngine),
                Wwv(WwvEngine),
                Msf(MsfEngine),
                Jjy(JjyEngine),
                Bpc(BpcEngine),
                Lora(LoraEngine),
                Dab(DabEngine),
                DvbT(DvbTEngine),
                DvbT2(DvbTEngine),
                Tetra(TetraEngine),
                Vor(VorEngine),
                Ils(IlsEngine),
                Marker(MarkerEngine),
                Ism(IsmEngine),
            }
            impl IqEngine {
                fn push(&mut self, block: &IqBlock) -> Vec<BatchEvent> {
                    match self {
                        Self::AdsB(engine) => engine.push(block),
                        Self::Vdl2(engine) => engine.push(block),
                        Self::Dcf77(engine) => engine.push(block),
                        Self::Wwvb(engine) => engine.push(block),
                        Self::Wwv(engine) => engine.push(block),
                        Self::Msf(engine) => engine.push(block),
                        Self::Jjy(engine) => engine.push(block),
                        Self::Bpc(engine) => engine.push(block),
                        Self::Lora(engine) => engine.push(block),
                        Self::Dab(engine) => engine.push(block),
                        Self::DvbT(engine) => engine.push(block),
                        Self::DvbT2(engine) => engine.push(block),
                        Self::Tetra(engine) => engine.push(block),
                        Self::Vor(engine) => engine.push(block),
                        Self::Ils(engine) => engine.push(block),
                        Self::Marker(engine) => engine.push(block),
                        Self::Ism(engine) => engine.push(block),
                    }
                }

                fn flush(&mut self) -> Vec<BatchEvent> {
                    let mut out = Vec::new();
                    match self {
                        Self::Wwv(engine) => engine.flush(&mut out),
                        Self::Vor(engine) => out.extend(engine.flush()),
                        Self::Ils(engine) => out.extend(engine.flush()),
                        _ => {}
                    }
                    out
                }

                fn take_audio(&mut self) -> Vec<HifiAudioChunk> {
                    match self {
                        Self::Dab(engine) => {
                            let pcm = engine.take_audio();
                            if pcm.is_empty() {
                                Vec::new()
                            } else {
                                vec![HifiAudioChunk {
                                    channel_id: 0,
                                    pts: None,
                                    timeline: None,
                                    timeline_generation: 0,
                                    samples: pcm,
                                }]
                            }
                        }
                        Self::DvbT(engine) => engine
                            .take_audio()
                            .into_iter()
                            .map(|chunk| HifiAudioChunk {
                                channel_id: 0,
                                pts: chunk.pts,
                                timeline: Some(chunk.timeline),
                                timeline_generation: chunk.timeline_generation,
                                samples: chunk.samples,
                            })
                            .collect(),
                        Self::DvbT2(engine) => engine
                            .take_audio()
                            .into_iter()
                            .map(|chunk| HifiAudioChunk {
                                channel_id: 0,
                                pts: chunk.pts,
                                timeline: Some(chunk.timeline),
                                timeline_generation: chunk.timeline_generation,
                                samples: chunk.samples,
                            })
                            .collect(),
                        _ => Vec::new(),
                    }
                }
            }
            let build_engine = |cfg: &DecodeConfig| -> IqEngine {
                match cfg.mode {
                    DecodeMode::Vdl2 => IqEngine::Vdl2(Vdl2Engine::new()),
                    DecodeMode::Dcf77 => IqEngine::Dcf77(Dcf77Engine::new()),
                    DecodeMode::Wwvb => IqEngine::Wwvb(WwvbEngine::new()),
                    DecodeMode::Wwv => IqEngine::Wwv(WwvEngine::new()),
                    DecodeMode::Msf => IqEngine::Msf(MsfEngine::new()),
                    DecodeMode::Jjy => IqEngine::Jjy(JjyEngine::new()),
                    DecodeMode::Bpc => IqEngine::Bpc(BpcEngine::new()),
                    DecodeMode::Lora => IqEngine::Lora(LoraEngine::new(&cfg.options)),
                    DecodeMode::Dab => {
                        IqEngine::Dab(DabEngine::new(&cfg.options, dab_status.clone()))
                    }
                    DecodeMode::Dvbt => IqEngine::DvbT(DvbTEngine::new(
                        dvbt_hub
                            .clone()
                            .unwrap_or_else(|| DvbTHub::new(0, Arc::new(AtomicU64::new(0)))),
                    )),
                    DecodeMode::Dvbt2 => IqEngine::DvbT2(DvbTEngine::new_t2(
                        dvbt_hub
                            .clone()
                            .unwrap_or_else(|| DvbTHub::new(0, Arc::new(AtomicU64::new(0)))),
                    )),
                    DecodeMode::Tetra => IqEngine::Tetra(TetraEngine::new()),
                    DecodeMode::Vor => IqEngine::Vor(VorEngine::new()),
                    DecodeMode::IlsLoc => IqEngine::Ils(IlsEngine::new(IlsKind::Localizer)),
                    DecodeMode::IlsGs => IqEngine::Ils(IlsEngine::new(IlsKind::Glideslope)),
                    DecodeMode::Marker => IqEngine::Marker(MarkerEngine::new()),
                    DecodeMode::Ism => IqEngine::Ism(IsmEngine::new()),
                    _ => IqEngine::AdsB(AdsBEngine::new()),
                }
            };
            let initial_cfg = thread_config.read().clone();
            let mut engine = build_engine(&initial_cfg);
            let mut engine_cfg = initial_cfg;
            let mut recent: std::collections::VecDeque<Instant> = Default::default();
            let mut last_center = 0.0;
            let mut last_offset = 0.0;
            let mut handle_block = |block: IqBlock| {
                last_center = block.center_hz;
                last_offset = block.offset_hz;
                let cfg = thread_config.read().clone();
                let id = thread_channel.load(Ordering::Relaxed);
                // Rebuild when the mode or protocol options change (e.g.
                // LoRa spreading factor or implicit-header settings);
                // otherwise UI option edits are silently ignored.  Flush the
                // old engine first so buffered output is not discarded.
                if cfg.mode != engine_cfg.mode || cfg.options != engine_cfg.options {
                    let items = engine
                        .flush()
                        .into_iter()
                        .map(FlushItem::Batch)
                        .collect();
                    emit_flush_items(
                        items,
                        0,
                        engine_cfg.mode,
                        last_center,
                        last_offset,
                        id,
                        &next_id,
                        &snr_history,
                        &thread_stats,
                        &events,
                        &mut recent,
                        None,
                    );
                    engine = build_engine(&cfg);
                    engine_cfg = cfg.clone();
                }
                let started = Instant::now();
                let batch_events = engine.push(&block);
                let audio = engine.take_audio();
                if !audio.is_empty() {
                    let mut q = hifi_audio.lock();
                    // Bound the backlog to about 10 s of 48 kHz stereo audio;
                    // if the consumer stalls, drop the oldest chunks.
                    const MAX_SAMPLES: usize = 48_000 * 2 * 10;
                    let mut total: usize = q.iter().map(|c| c.samples.len()).sum();
                    for mut chunk in audio {
                        chunk.channel_id = id;
                        while total + chunk.samples.len() > MAX_SAMPLES {
                            if let Some(old) = q.pop_front() {
                                total = total.saturating_sub(old.samples.len());
                            } else {
                                break;
                            }
                        }
                        total += chunk.samples.len();
                        q.push_back(chunk);
                    }
                }
                thread_stats.blocks.fetch_add(1, Ordering::Relaxed);
                record_decode_time(&thread_stats, started, 0);
                for event in batch_events {
                    let mut packet = build_batch_packet(
                        event,
                        next_id.fetch_add(1, Ordering::Relaxed),
                        cfg.mode,
                        block.center_hz,
                        block.offset_hz,
                        id,
                    );
                    packet.snr_db = snr_history
                        .lock()
                        .peak(packet.audio_start, packet.audio_start + packet.audio_len);
                    emit_packet(&thread_stats, &events, &mut recent, packet, None);
                }
            };
            while !thread_stop.load(Ordering::Relaxed) {
                let block = match rx.recv_timeout(Duration::from_millis(50)) {
                    Ok(block) => block,
                    Err(std::sync::mpsc::RecvTimeoutError::Timeout) => continue,
                    Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => break,
                };
                handle_block(block);
            }
            // Consume blocks already queued by the DSP thread so the end of a
            // recording is not lost when stopping right after playback ends.
            // Bound the drain: if a live producer is still attached (e.g. a
            // channel removed while the radio runs), draining until the queue
            // is instantaneously empty can chase new blocks forever and hang
            // the caller's join().
            let drain_start = Instant::now();
            let mut drained = 0usize;
            while drain_start.elapsed() < Duration::from_millis(100) && drained < 32 {
                match rx.try_recv() {
                    Ok(block) => {
                        drained += 1;
                        handle_block(block);
                    }
                    Err(_) => break,
                }
            }
            drop(handle_block);
            let cfg = thread_config.read().clone();
            let id = thread_channel.load(Ordering::Relaxed);
            let items = engine
                .flush()
                .into_iter()
                .map(FlushItem::Batch)
                .collect();
            emit_flush_items(
                items,
                0,
                cfg.mode,
                last_center,
                last_offset,
                id,
                &next_id,
                &snr_history,
                &thread_stats,
                &events,
                &mut recent,
                None,
            );
        })
        .expect("spawn ADS-B decoder thread");
    DecodeHandle {
        stats,
        config,
        stop,
        channel_id: channel_id_atomic,
        thread: Some(join),
    }
}

/// Convert a 4- or 6-character Maidenhead locator to the latitude/longitude
/// of the centre of that square/sub-square.  Used to place WSPR/FT8/etc.
/// stations on the map and in the station list.
pub fn maidenhead_to_latlon(locator: &str) -> Option<(f64, f64)> {
    let b = locator.trim().as_bytes();
    if b.len() != 4 && b.len() != 6 {
        return None;
    }
    let up = |c: u8| c.to_ascii_uppercase();
    let f1 = up(b[0]);
    let f2 = up(b[1]);
    if !(b'A'..=b'R').contains(&f1) || !(b'A'..=b'R').contains(&f2) {
        return None;
    }
    if !b[2].is_ascii_digit() || !b[3].is_ascii_digit() {
        return None;
    }
    // 4-char square: 20 deg lon x 10 deg lat fields, 2 deg x 1 deg squares.
    let mut lon = -180.0 + (f1 - b'A') as f64 * 20.0 + (b[2] - b'0') as f64 * 2.0;
    let mut lat = -90.0 + (f2 - b'A') as f64 * 10.0 + (b[3] - b'0') as f64;
    if b.len() == 4 {
        return Some((lat + 0.5, lon + 1.0));
    }
    let s1 = up(b[4]);
    let s2 = up(b[5]);
    if !(b'A'..=b'X').contains(&s1) || !(b'A'..=b'X').contains(&s2) {
        return None;
    }
    // 6-char subsquare: 24 x 24 divisions of each 2 deg x 1 deg square
    // (longitude 5 arcmin, latitude 2.5 arcmin).  Return its centre.
    lon += (s1 - b'A') as f64 * (2.0 / 24.0) + (2.0 / 48.0);
    lat += (s2 - b'A') as f64 * (1.0 / 24.0) + (1.0 / 48.0);
    Some((lat, lon))
}

/// Find a Maidenhead locator token in decoded message text (returns the
/// normalised upper-case locator and its square-centre coordinates).
pub fn find_maidenhead_position(text: &str) -> Option<(String, (f64, f64))> {
    find_maidenhead_position_excluding(text, &[])
}

/// Like [`find_maidenhead_position`], but ignores tokens matching any of the
/// supplied callsigns.  Some special-event callsigns (for example PI75TS)
/// are also valid Maidenhead locators; skipping the message's own callsign
/// tokens prevents a callsign from being mistaken for a locator.
pub fn find_maidenhead_position_excluding(
    text: &str,
    exclude: &[&str],
) -> Option<(String, (f64, f64))> {
    let normalize = |token: &str| {
        token
            .trim()
            .trim_matches(|c: char| !c.is_ascii_alphanumeric())
            .to_ascii_uppercase()
    };
    let excluded: Vec<String> = exclude
        .iter()
        .map(|token| normalize(token))
        .filter(|token| !token.is_empty())
        .collect();
    for token in text.split_whitespace().rev() {
        let trimmed = token.trim_matches(|c: char| !c.is_ascii_alphanumeric());
        let normal = trimmed.to_ascii_uppercase();
        if excluded.iter().any(|call| *call == normal) {
            continue;
        }
        if trimmed.eq_ignore_ascii_case("RR73") {
            continue; // FT8 acknowledgement looks like an [A-R]{2}[0-9]{2} grid
        }
        if let Some(latlon) = maidenhead_to_latlon(trimmed) {
            return Some((normal, latlon));
        }
    }
    None
}

fn lookup_callsign_like(token: &str) -> bool {
    let t = token.trim();
    if t.len() < 3 || t.len() > 14 {
        return false;
    }
    if t.starts_with('<') && t.ends_with('>') {
        return true;
    }
    let has_alpha = t.bytes().any(|b| b.is_ascii_alphabetic());
    let has_digit = t.bytes().any(|b| b.is_ascii_digit());
    let chars_ok = t
        .bytes()
        .all(|b| b.is_ascii_alphanumeric() || b == b'/' || b == b'-');
    has_alpha && has_digit && chars_ok
}

/// Build PSK Reporter spot metadata from a decoded weak-signal message.
/// Returns `None` when the source token is not a reportable callsign (for
/// example an unresolved WSPR hash or a group/control token) or when the
/// numeric fields are unusable.  The locator is only carried when it is a
/// valid Maidenhead grid sent with the message.
fn reception_spot(
    mode: &'static str,
    callsign: &str,
    locator: Option<&str>,
    audio_freq_hz: f64,
    snr_db: f32,
    transmission_unix: f64,
) -> Option<ReceptionSpot> {
    let callsign = callsign.trim();
    if !lookup_callsign_like(callsign) {
        return None;
    }
    if callsign.starts_with('<') && callsign.ends_with('>') {
        return None;
    }
    // The parser uses the mode name as a fallback source when a JS8 or
    // free-text frame contains no callsign token.
    if ["JS8", "FT8", "FT4", "FT2", "WSPR", "FST4", "FST4W", "Q65", "JT9", "JT65"]
        .iter()
        .any(|label| callsign.eq_ignore_ascii_case(label))
    {
        return None;
    }
    let locator = locator
        .map(str::trim)
        .filter(|grid| maidenhead_to_latlon(grid).is_some())
        .map(str::to_ascii_uppercase);
    if !audio_freq_hz.is_finite() || !snr_db.is_finite() || !transmission_unix.is_finite() {
        return None;
    }
    Some(ReceptionSpot {
        mode,
        callsign: callsign.to_owned(),
        locator,
        audio_freq_hz,
        snr_db,
        transmission_unix,
    })
}

/// Standard WSJT-X-family messages are `<addressee> <sender> [grid/report]`,
/// so the second token is the transmitting station.  `CQ CALL GRID` carries
/// the caller in token 1 and `DE CALL` likewise; free text is left as-is.
fn sender_dest_from_tokens(tokens: &[&str], standard: bool) -> (String, String) {
    if tokens.is_empty() {
        return (String::new(), String::new());
    }
    if tokens[0].eq_ignore_ascii_case("CQ") {
        // WSJT-X CQ messages may carry a modifier such as "DX", "TEST",
        // "NA", "EU", "JA" between CQ and the callsign (e.g. "CQ DX LA9GX
        // JO59"); pick the first callsign-like token as the sender.
        let call = tokens[1..]
            .iter()
            .find(|t| lookup_callsign_like(t))
            .copied()
            .or_else(|| tokens.get(1).copied())
            .unwrap_or("");
        return (call.to_owned(), "CQ".to_owned());
    }
    if tokens[0].eq_ignore_ascii_case("DE") {
        return (
            tokens.get(1).copied().unwrap_or("").to_owned(),
            "DE".to_owned(),
        );
    }
    if (standard || (tokens.len() >= 2 && lookup_callsign_like(tokens[1])))
        && tokens.len() >= 2
        && lookup_callsign_like(tokens[0])
        && lookup_callsign_like(tokens[1])
    {
        return (tokens[1].to_owned(), tokens[0].to_owned());
    }
    (
        tokens[0].to_owned(),
        tokens.get(1).copied().unwrap_or("").to_owned(),
    )
}

fn ft8_standard_i3(payload: &[u8; 10]) -> Option<u8> {
    let i3 = (payload[9] >> 3) & 0x07;
    matches!(i3, 1 | 2 | 4).then_some(i3)
}

fn grid_fields_and_position(
    grid: Option<&str>,
    fields: &mut Vec<(String, String)>,
) -> Option<(f64, f64)> {
    let grid = grid?.trim();
    let pos = maidenhead_to_latlon(grid)?;
    if !fields
        .iter()
        .any(|(name, value)| name == "Grid" && value == grid)
    {
        fields.push(("Grid".to_owned(), grid.to_ascii_uppercase()));
    }
    Some(pos)
}

const FTX_HASH_FILE: &str = "ft8-hashes.txt";

fn ftx_hash_path() -> Option<std::path::PathBuf> {
    let base = std::env::var_os("XDG_CONFIG_HOME")
        .map(std::path::PathBuf::from)
        .or_else(|| {
            std::env::var_os("HOME").map(|h| std::path::PathBuf::from(h).join(".config"))
        })
        .or_else(|| std::env::var_os("APPDATA").map(std::path::PathBuf::from))?;
    Some(base.join("sdrstudio").join(FTX_HASH_FILE))
}

/// Learned WSJT-X 22/12/10-bit callsign hashes.  Type-1/2 messages carry a
/// 22-bit hash for compound or nonstandard calls; type-4 messages carry one
/// full call and a 12-bit hash of the other.  Remember every full call we
/// decode so later hashed references resolve to readable callsigns, matching
/// WSJT-X's hash table behaviour.
#[derive(Default)]
struct FtxHashTable {
    hash22: std::collections::HashMap<u32, String>,
    hash12: std::collections::HashMap<u32, String>,
    hash10: std::collections::HashMap<u32, String>,
    dirty: bool,
}

impl FtxHashTable {
    fn remember(&mut self, call: &str) -> bool {
        let call = call.trim().to_ascii_uppercase();
        if call.len() < 3 || call.starts_with('<') {
            return false;
        }
        let mut changed = false;
        let pairs = [
            (22u32, &mut self.hash22),
            (12, &mut self.hash12),
            (10, &mut self.hash10),
        ];
        for (bits, map) in pairs {
            let hash = wavecore::ft8::callsign_hash(&call, bits as u8);
            if map.get(&hash).map(String::as_str) != Some(call.as_str()) {
                map.insert(hash, call.clone());
                changed = true;
            }
        }
        if changed {
            self.dirty = true;
        }
        changed
    }

    fn resolve22(&self, hash: u32) -> Option<&str> {
        self.hash22.get(&hash).map(String::as_str)
    }

    fn resolve12(&self, hash: u32) -> Option<&str> {
        self.hash12.get(&hash).map(String::as_str)
    }
}

fn ftx_hash_table() -> &'static parking_lot::Mutex<FtxHashTable> {
    static TABLE: std::sync::OnceLock<parking_lot::Mutex<FtxHashTable>> =
        std::sync::OnceLock::new();
    TABLE.get_or_init(|| {
        let mut table = FtxHashTable::default();
        if let Some(path) = ftx_hash_path()
            && let Ok(text) = std::fs::read_to_string(path)
        {
            for line in text.lines() {
                let mut parts = line.split_whitespace();
                let Some(bits) = parts.next().and_then(|v| v.parse::<u32>().ok()) else {
                    continue;
                };
                let Some(hash) = parts.next().and_then(|v| u32::from_str_radix(v, 16).ok()) else {
                    continue;
                };
                let Some(call) = parts.next().filter(|v| v.len() >= 3) else {
                    continue;
                };
                match bits {
                    22 => table.hash22.insert(hash & 0x3f_ffff, call.to_owned()),
                    12 => table.hash12.insert(hash & 0xfff, call.to_owned()),
                    10 => table.hash10.insert(hash & 0x3ff, call.to_owned()),
                    _ => None,
                };
            }
        }
        parking_lot::Mutex::new(table)
    })
}

fn save_ftx_hashes(table: &FtxHashTable) {
    let Some(path) = ftx_hash_path() else {
        return;
    };
    if let Some(dir) = path.parent() {
        let _ = std::fs::create_dir_all(dir);
    }
    let mut text = String::new();
    use std::fmt::Write;
    for (hash, call) in &table.hash22 {
        let _ = writeln!(text, "22 {hash:06X} {call}");
    }
    for (hash, call) in &table.hash12 {
        let _ = writeln!(text, "12 {hash:03X} {call}");
    }
    for (hash, call) in &table.hash10 {
        let _ = writeln!(text, "10 {hash:03X} {call}");
    }
    let _ = std::fs::write(path, text);
}

/// Whether a decoded token is a full callsign worth hashing, as opposed to a
/// grid, report, control token, or an unresolved `<hash>` placeholder.
fn ftx_callsign_token(token: &str) -> Option<String> {
    let t = token.trim();
    if t.len() < 3 || t.len() > 14 || t.starts_with('<') || t.ends_with('>') {
        return None;
    }
    if t.bytes().any(|b| b == b'+' || b == b'-') {
        return None; // signal reports like -15 / R-15
    }
    if maidenhead_to_latlon(t).is_some() {
        return None;
    }
    if !lookup_callsign_like(t) {
        return None;
    }
    let upper = t.to_ascii_uppercase();
    if matches!(
        upper.as_str(),
        "CQ" | "DE"
            | "QRZ"
            | "DX"
            | "TEST"
            | "NA"
            | "EU"
            | "JA"
            | "AS"
            | "AF"
            | "SA"
            | "OC"
            | "RRR"
            | "RR73"
            | "RR"
            | "R"
            | "73"
            | "TU"
            | "TNX"
    ) {
        return None;
    }
    Some(upper)
}

/// Learn full callsigns in a decoded message and replace resolvable `<hash>`
/// tokens with their callsigns.  Keeping this separate from the global table
/// makes it straightforward to test in isolation.
fn resolve_ftx_callsigns_with(message: &str, table: &mut FtxHashTable) -> String {
    let tokens: Vec<&str> = message.split_whitespace().collect();
    for token in &tokens {
        if let Some(call) = ftx_callsign_token(token) {
            table.remember(&call);
        }
    }
    tokens
        .iter()
        .map(|&token| {
            let Some(inner) = token
                .strip_prefix('<')
                .and_then(|rest| rest.strip_suffix('>'))
            else {
                return token.to_owned();
            };
            if let Some(hex) = inner.strip_prefix("12:") {
                if let Ok(hash) = u32::from_str_radix(hex, 16)
                    && let Some(call) = table.resolve12(hash)
                {
                    return call.to_owned();
                }
                return token.to_owned();
            }
            if inner.len() == 6
                && inner.bytes().all(|b| b.is_ascii_hexdigit())
                && let Ok(hash) = u32::from_str_radix(inner, 16)
                && let Some(call) = table.resolve22(hash)
            {
                return call.to_owned();
            }
            token.to_owned()
        })
        .collect::<Vec<_>>()
        .join(" ")
}

fn resolve_ftx_callsigns(message: &str) -> String {
    let mut table = ftx_hash_table().lock();
    let resolved = resolve_ftx_callsigns_with(message, &mut table);
    if table.dirty {
        save_ftx_hashes(&table);
        table.dirty = false;
    }
    resolved
}

/// Learn callsigns from restored FT8/FT4/FT2 history and resolve any hashed
/// tokens in those rows once all known full callsigns have been collected.
pub fn resolve_restored_ftx_packets(packets: &mut [DecodedPacket]) {
    let is_ftx = |packet: &DecodedPacket| {
        matches!(
            packet.mode,
            DecodeMode::Ft8 | DecodeMode::Ft4 | DecodeMode::Ft2
        )
    };
    let mut table = ftx_hash_table().lock();
    for packet in packets.iter().filter(|p| is_ftx(p)) {
        for token in packet.aprs.summary.split_whitespace() {
            if let Some(call) = ftx_callsign_token(token) {
                table.remember(&call);
            }
        }
    }
    for packet in packets.iter_mut().filter(|p| is_ftx(p)) {
        let resolved = resolve_ftx_callsigns_with(&packet.aprs.summary, &mut table);
        if resolved != packet.aprs.summary {
            let tokens: Vec<&str> = resolved.split_whitespace().collect();
            let i3 = packet.raw.get(9).map(|byte| (byte >> 3) & 0x07);
            let standard = matches!(i3, Some(1 | 2 | 4));
            let (source, dest) = sender_dest_from_tokens(&tokens, standard);
            packet.source = source;
            packet.dest = dest;
            packet.payload = resolved.clone();
            packet.aprs.summary = resolved;
        }
        let i3 = packet.raw.get(9).map(|byte| (byte >> 3) & 0x07);
        let standard = matches!(i3, Some(1 | 2 | 4));
        let grid = if standard || packet.mode == DecodeMode::Ft2 {
            find_maidenhead_position_excluding(
                &packet.aprs.summary,
                &[&packet.source, &packet.dest],
            )
            .map(|(g, _)| g)
        } else {
            None
        };
        let position = grid.as_deref().and_then(maidenhead_to_latlon);
        if let ProtocolRecord::Restored(restored) = &mut packet.protocol {
            restored.position = position;
        }
    }
    if table.dirty {
        save_ftx_hashes(&table);
        table.dirty = false;
    }
}

fn ftx_event(
    protocol: &str,
    msg: &Ft8Message,
    origin_sample: u64,
    transmission_unix: f64,
) -> BatchEvent {
    let raw = msg.payload.to_vec();
    let message = resolve_ftx_callsigns(&msg.message);
    let tokens: Vec<&str> = message.split_whitespace().collect();
    let standard = ft8_standard_i3(&msg.payload).is_some();
    let (source, dest) = sender_dest_from_tokens(&tokens, standard);
    let mut fields = vec![
        ("Message".to_owned(), message.clone()),
        ("Frequency".to_owned(), format!("{:.1} Hz", msg.freq_hz)),
        (
            "Payload".to_owned(),
            raw.iter().map(|b| format!("{b:02X}")).collect::<String>(),
        ),
        ("Sync score".to_owned(), format!("{:.2}", msg.sync_score)),
        ("SNR".to_owned(), format!("{:.1} dB", msg.snr_db)),
    ];
    let grid = if standard {
        find_maidenhead_position_excluding(&message, &[&source, &dest]).map(|(g, _)| g)
    } else {
        None
    };
    let spot = reception_spot(
        if protocol == "FT4" { "FT4" } else { "FT8" },
        &source,
        grid.as_deref(),
        msg.freq_hz,
        msg.snr_db,
        transmission_unix,
    );
    let position = grid_fields_and_position(grid.as_deref(), &mut fields);
    BatchEvent {
        start_sample: at_sample(origin_sample, msg.time_s),
        lead_s: 0.2,
        duration_s: 12.8,
        source,
        dest,
        frame_type: protocol.to_owned(),
        summary: message.clone(),
        payload: message,
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: protocol.to_owned(),
            fields,
            position,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&[protocol], &raw),
        dedupe_s: 30.0,
        snr_db: Some(msg.snr_db),
        spot,
    }
}

fn ft8_event(msg: &Ft8Message, origin_sample: u64, transmission_unix: f64) -> BatchEvent {
    ftx_event("FT8", msg, origin_sample, transmission_unix)
}

fn ft4_event(msg: &Ft8Message, origin_sample: u64, transmission_unix: f64) -> BatchEvent {
    ftx_event("FT4", msg, origin_sample, transmission_unix)
}

fn jt9_event(msg: &Jt9Message, origin_sample: u64, transmission_unix: f64) -> BatchEvent {
    let raw = msg.payload.to_vec();
    let tokens: Vec<&str> = msg.message.split_whitespace().collect();
    let (source, dest) = sender_dest_from_tokens(&tokens, false);
    let mut fields = vec![
        ("Message".to_owned(), msg.message.clone()),
        ("Frequency".to_owned(), format!("{:.1} Hz", msg.freq_hz)),
        ("Sync".to_owned(), format!("{:.1}", msg.sync)),
        (
            "Payload".to_owned(),
            raw.iter().map(|b| format!("{b:02X}")).collect::<String>(),
        ),
        ("SNR".to_owned(), format!("{:.1} dB", msg.snr_db)),
    ];
    let grid =
        find_maidenhead_position_excluding(&msg.message, &[&source, &dest]).map(|(g, _)| g);
    let spot = reception_spot(
        "JT9",
        &source,
        grid.as_deref(),
        msg.freq_hz,
        msg.snr_db,
        transmission_unix,
    );
    let position = grid_fields_and_position(grid.as_deref(), &mut fields);
    BatchEvent {
        start_sample: at_sample(origin_sample, msg.time_s),
        lead_s: 0.2,
        duration_s: 49.0,
        source,
        dest,
        frame_type: "JT9".to_owned(),
        summary: msg.message.clone(),
        payload: msg.message.clone(),
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "JT9".to_owned(),
            fields,
            position,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["JT9"], &raw),
        dedupe_s: 90.0,
        snr_db: Some(msg.snr_db),
        spot,
    }
}

fn wspr_event(spot: &WsprSpot, origin_sample: u64, transmission_unix: f64) -> BatchEvent {
    let raw = spot.payload.to_vec();
    let mut fields = vec![
        ("Message".to_owned(), spot.message.clone()),
        ("Callsign".to_owned(), spot.callsign.clone()),
        ("Grid".to_owned(), spot.grid.clone()),
        ("Power".to_owned(), format!("{} dBm", spot.power_dbm)),
        ("Frequency".to_owned(), format!("{:.1} Hz", spot.freq_hz)),
        ("Drift".to_owned(), format!("{:+.2} Hz", spot.drift_hz)),
        ("SNR".to_owned(), format!("{:.0} dB", spot.snr_db)),
        ("Sync".to_owned(), format!("{:.2}", spot.sync)),
        ("Start offset".to_owned(), format!("{:.2} s", spot.time_s)),
        (
            "Payload".to_owned(),
            raw.iter().map(|b| format!("{b:02X}")).collect::<String>(),
        ),
    ];
    let report = reception_spot(
        "WSPR",
        &spot.callsign,
        Some(&spot.grid),
        spot.freq_hz,
        spot.snr_db,
        transmission_unix,
    );
    let position = grid_fields_and_position(Some(&spot.grid), &mut fields);
    BatchEvent {
        start_sample: at_sample(origin_sample, spot.time_s),
        lead_s: 0.2,
        duration_s: 110.6,
        source: spot.callsign.clone(),
        dest: "WSPR".to_owned(),
        frame_type: "WSPR".to_owned(),
        summary: spot.message.clone(),
        payload: spot.message.clone(),
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "WSPR".to_owned(),
            fields,
            position,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["WSPR"], &raw),
        dedupe_s: 150.0,
        snr_db: Some(spot.snr_db),
        spot: report,
    }
}

fn hell_event(image: HellImage, origin_sample: u64, label: &str) -> BatchEvent {
    let summary = format!("{} {}×{} strip", label, image.width, image.height);
    let sample_len = image.gray.len().min(4096);
    let raw = image.gray[..sample_len].to_vec();
    let fp = fingerprint(&["hell"], &raw);
    BatchEvent {
        start_sample: at_sample(origin_sample, image.time_s),
        lead_s: 0.1,
        duration_s: 1.0,
        source: String::new(),
        dest: "HELL".to_owned(),
        frame_type: "HELL".to_owned(),
        summary: summary.clone(),
        payload: summary,
        raw,
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Hell(image),
        fingerprint: fp,
        dedupe_s: 5.0,
        snr_db: None,
        spot: None,
    }
}

struct OliviaEngine {
    buffer: Vec<f32>,
    buffer_start: u64,
    expected_start: u64,
    emitted: VecDeque<(f64, String)>,
    config: OliviaConfig,
    label: &'static str,
}

impl OliviaEngine {
    const WINDOW_S: f64 = 8.0;
    const HOP_S: f64 = 4.0;

    fn new(mode: DecodeMode) -> Self {
        let (contestia, tones, bandwidth_hz, label) = match mode {
            DecodeMode::Contestia => (true, 16usize, 500.0f64, "Contestia 16/500"),
            DecodeMode::Contestia8_250 => (true, 8, 250.0, "Contestia 8/250"),
            DecodeMode::Contestia32_1000 => (true, 32, 1000.0, "Contestia 32/1000"),
            DecodeMode::Olivia8_500 => (false, 8, 500.0, "Olivia 8/500"),
            DecodeMode::Olivia32_500 => (false, 32, 500.0, "Olivia 32/500"),
            DecodeMode::Olivia64_500 => (false, 64, 500.0, "Olivia 64/500"),
            DecodeMode::Olivia64_1000 => (false, 64, 1000.0, "Olivia 64/1000"),
            DecodeMode::Olivia64_2000 => (false, 64, 2000.0, "Olivia 64/2000"),
            DecodeMode::Contestia8_500 => (true, 8, 500.0, "Contestia 8/500"),
            DecodeMode::Contestia32_500 => (true, 32, 500.0, "Contestia 32/500"),
            DecodeMode::Contestia64_500 => (true, 64, 500.0, "Contestia 64/500"),
            DecodeMode::Contestia64_1000 => (true, 64, 1000.0, "Contestia 64/1000"),
            DecodeMode::Contestia64_2000 => (true, 64, 2000.0, "Contestia 64/2000"),
            DecodeMode::Olivia8_250 => (false, 8, 250.0, "Olivia 8/250"),
            DecodeMode::Olivia16_1000 => (false, 16, 1000.0, "Olivia 16/1000"),
            DecodeMode::Olivia32_1000 => (false, 32, 1000.0, "Olivia 32/1000"),
            DecodeMode::Olivia4_125 => (false, 4usize, 125.0f64, "Olivia MFSK (4/125)"),
            DecodeMode::Olivia4_250 => (false, 4usize, 250.0f64, "Olivia MFSK (4/250)"),
            DecodeMode::Olivia4_500 => (false, 4usize, 500.0f64, "Olivia MFSK (4/500)"),
            DecodeMode::Olivia4_1000 => (false, 4usize, 1000.0f64, "Olivia MFSK (4/1000)"),
            DecodeMode::Olivia4_2000 => (false, 4usize, 2000.0f64, "Olivia MFSK (4/2000)"),
            DecodeMode::Olivia8_125 => (false, 8usize, 125.0f64, "Olivia MFSK (8/125)"),
            DecodeMode::Olivia8_1000 => (false, 8usize, 1000.0f64, "Olivia MFSK (8/1000)"),
            DecodeMode::Olivia8_2000 => (false, 8usize, 2000.0f64, "Olivia MFSK (8/2000)"),
            DecodeMode::Olivia16_500 => (false, 16usize, 500.0f64, "Olivia MFSK (16/500)"),
            DecodeMode::Olivia16_2000 => (false, 16usize, 2000.0f64, "Olivia MFSK (16/2000)"),
            DecodeMode::Olivia32_2000 => (false, 32usize, 2000.0f64, "Olivia MFSK (32/2000)"),
            DecodeMode::Contestia4_125 => (true, 4usize, 125.0f64, "Contestia MFSK (4/125)"),
            DecodeMode::Contestia4_250 => (true, 4usize, 250.0f64, "Contestia MFSK (4/250)"),
            DecodeMode::Contestia4_500 => (true, 4usize, 500.0f64, "Contestia MFSK (4/500)"),
            DecodeMode::Contestia4_1000 => (true, 4usize, 1000.0f64, "Contestia MFSK (4/1000)"),
            DecodeMode::Contestia4_2000 => (true, 4usize, 2000.0f64, "Contestia MFSK (4/2000)"),
            DecodeMode::Contestia8_125 => (true, 8usize, 125.0f64, "Contestia MFSK (8/125)"),
            DecodeMode::Contestia8_1000 => (true, 8usize, 1000.0f64, "Contestia MFSK (8/1000)"),
            DecodeMode::Contestia8_2000 => (true, 8usize, 2000.0f64, "Contestia MFSK (8/2000)"),
            DecodeMode::Contestia16_250 => (true, 16usize, 250.0f64, "Contestia MFSK (16/250)"),
            DecodeMode::Contestia16_500 => (true, 16usize, 500.0f64, "Contestia MFSK (16/500)"),
            DecodeMode::Contestia16_1000 => (true, 16usize, 1000.0f64, "Contestia MFSK (16/1000)"),
            DecodeMode::Contestia16_2000 => (true, 16usize, 2000.0f64, "Contestia MFSK (16/2000)"),
            DecodeMode::Contestia32_2000 => (true, 32usize, 2000.0f64, "Contestia MFSK (32/2000)"),
            _ => (false, 16, 500.0, "Olivia 16/500"),
        };
        Self {
            buffer: Vec::new(),
            buffer_start: 0,
            expected_start: 0,
            emitted: VecDeque::new(),
            config: OliviaConfig {
                contestia,
                tones,
                bandwidth_hz,
                ..Default::default()
            },
            label,
        }
    }

    fn push(&mut self, samples: &[f32], block_start: u64) -> Vec<BatchEvent> {
        if !self.buffer.is_empty() && block_start != self.expected_start {
            self.buffer.clear();
            self.buffer_start = block_start;
            self.emitted.clear();
        }
        self.expected_start = block_start + samples.len() as u64;
        if self.buffer.is_empty() {
            self.buffer_start = block_start;
        }
        self.buffer.extend_from_slice(samples);
        let window = (Self::WINDOW_S * AUDIO_RATE) as usize;
        let hop = (Self::HOP_S * AUDIO_RATE) as usize;
        let config = &self.config;
        let protocol = if config.contestia {
            "CONTESTIA"
        } else {
            "OLIVIA"
        };
        let mode_label = self.label;
        let mut out = Vec::new();
        while self.buffer.len() >= window {
            let window_slice = &self.buffer[..window];
            let blocks = olivia::decode_olivia(window_slice, AUDIO_RATE, config);
            let origin_s = self.buffer_start as f64 / AUDIO_RATE;
            let mut new_text = String::new();
            let mut first_time: Option<f64> = None;
            let mut confidence = 0.0f32;
            let mut freq_hz = config.center_hz as f32;
            let mut block_count = 0usize;
            for block in blocks {
                if block.confidence < 2.8 || block.text.is_empty() {
                    continue;
                }
                let abs_time = origin_s + block.time_s;
                if self.emitted.iter().any(|(t, _)| (t - abs_time).abs() < 0.5) {
                    continue;
                }
                self.emitted.push_back((abs_time, block.text.clone()));
                while self.emitted.len() > 64 {
                    self.emitted.pop_front();
                }
                if first_time.is_none() {
                    first_time = Some(block.time_s);
                    confidence = block.confidence;
                    freq_hz = block.freq_hz;
                }
                new_text.push_str(&block.text);
                block_count += 1;
            }
            if let Some(time_s) = first_time {
                let text = new_text.trim_end().to_string();
                if !text.is_empty() {
                    let event = text_event(
                        protocol,
                        protocol,
                        self.buffer_start,
                        time_s,
                        text,
                        vec![
                            ("Mode".to_owned(), mode_label.to_owned()),
                            ("Tones".to_owned(), config.tones.to_string()),
                            (
                                "Bandwidth".to_owned(),
                                format!("{:.0} Hz", config.bandwidth_hz),
                            ),
                            ("Frequency".to_owned(), format!("{freq_hz:.1} Hz")),
                            ("Confidence".to_owned(), format!("{confidence:.1}")),
                            ("Blocks".to_owned(), block_count.to_string()),
                        ],
                    );
                    out.push(event);
                }
            }
            self.buffer.drain(..hop);
            self.buffer_start += hop as u64;
        }
        out
    }

    fn flush(&mut self) -> Vec<BatchEvent> {
        let window = (Self::WINDOW_S * AUDIO_RATE) as usize;
        if self.buffer.is_empty() || self.buffer.len() >= window {
            return Vec::new();
        }
        let pad = window - self.buffer.len();
        let start = self.expected_start;
        let zeros = vec![0.0f32; pad];
        let out = self.push(&zeros, start);
        self.buffer.clear();
        out
    }
}

struct Mt63Engine {
    buffer: Vec<f32>,
    buffer_start: u64,
    expected_start: u64,
    emitted: VecDeque<String>,
    config: Mt63Config,
    label: &'static str,
}

impl Mt63Engine {
    fn new(mode: DecodeMode) -> Self {
        let (bandwidth, long_interleave, label) = match mode {
            DecodeMode::Mt63_500 => (Mt63Bandwidth::Bw500, false, "MT63-500"),
            DecodeMode::Mt63_2000 => (Mt63Bandwidth::Bw2000, false, "MT63-2000"),
            DecodeMode::Mt63_500L => (Mt63Bandwidth::Bw500, true, "MT63-500L"),
            DecodeMode::Mt63_1000L => (Mt63Bandwidth::Bw1000, true, "MT63-1000L"),
            DecodeMode::Mt63_2000L => (Mt63Bandwidth::Bw2000, true, "MT63-2000L"),
            _ => (Mt63Bandwidth::Bw1000, false, "MT63-1000"),
        };
        Self {
            buffer: Vec::new(),
            buffer_start: 0,
            expected_start: 0,
            emitted: VecDeque::new(),
            config: Mt63Config {
                bandwidth,
                long_interleave,
                ..Mt63Config::default()
            },
            label,
        }
    }

    fn push(&mut self, samples: &[f32], block_start: u64) -> Vec<BatchEvent> {
        if !self.buffer.is_empty() && block_start != self.expected_start {
            self.buffer.clear();
            self.buffer_start = block_start;
            self.emitted.clear();
        }
        self.expected_start = block_start + samples.len() as u64;
        if self.buffer.is_empty() {
            self.buffer_start = block_start;
        }
        self.buffer.extend_from_slice(samples);
        let window_s = if self.config.long_interleave {
            24.0
        } else {
            16.0
        };
        let hop_s = if self.config.long_interleave {
            12.0
        } else {
            8.0
        };
        let window = (window_s * AUDIO_RATE) as usize;
        let hop = (hop_s * AUDIO_RATE) as usize;
        let mut out = Vec::new();
        while self.buffer.len() >= window {
            let msgs = mt63::decode_mt63(&self.buffer[..window], AUDIO_RATE, &self.config);
            if let Some(msg) = msgs.first() {
                let text = msg.text.trim().to_string();
                if !text.is_empty() && !self.emitted.iter().any(|t| t == &text) {
                    self.emitted.push_back(text.clone());
                    while self.emitted.len() > 32 {
                        self.emitted.pop_front();
                    }
                    let event = text_event(
                        "MT63",
                        self.label,
                        self.buffer_start,
                        msg.time_s,
                        text,
                        vec![
                            ("Mode".to_owned(), self.label.to_owned()),
                            (
                                "Bandwidth".to_owned(),
                                format!("{:.0} Hz", self.config.bandwidth.hz()),
                            ),
                            (
                                "Interleave".to_owned(),
                                if self.config.long_interleave {
                                    "64 symbols".to_owned()
                                } else {
                                    "32 symbols".to_owned()
                                },
                            ),
                            ("Frequency".to_owned(), format!("{:.1} Hz", msg.freq_hz)),
                            ("Confidence".to_owned(), format!("{:.3}", msg.confidence)),
                        ],
                    );
                    out.push(event);
                }
            }
            self.buffer.drain(..hop);
            self.buffer_start += hop as u64;
        }
        out
    }

    fn flush(&mut self) -> Vec<BatchEvent> {
        let window = ((if self.config.long_interleave {
            24.0
        } else {
            16.0
        }) * AUDIO_RATE) as usize;
        if self.buffer.is_empty() || self.buffer.len() >= window {
            return Vec::new();
        }
        let pad = window - self.buffer.len();
        let start = self.expected_start;
        let zeros = vec![0.0f32; pad];
        let out = self.push(&zeros, start);
        self.buffer.clear();
        out
    }
}

struct ThrobEngine {
    buffer: Vec<f32>,
    buffer_start: u64,
    expected_start: u64,
    emitted: VecDeque<String>,
    config: ThrobConfig,
    label: &'static str,
}

impl ThrobEngine {
    const WINDOW_S: f64 = 24.0;
    const HOP_S: f64 = 12.0;
    fn new(mode: DecodeMode) -> Self {
        let (variant, label) = match mode {
            DecodeMode::Throb1 => (ThrobMode::Throb1, "Throb 1"),
            DecodeMode::Throb2 => (ThrobMode::Throb2, "Throb 2"),
            DecodeMode::Throb4 => (ThrobMode::Throb4, "Throb 4"),
            DecodeMode::ThrobX1 => (ThrobMode::ThrobX1, "ThrobX 1"),
            DecodeMode::ThrobX2 => (ThrobMode::ThrobX2, "ThrobX 2"),
            _ => (ThrobMode::ThrobX4, "ThrobX 4"),
        };
        Self {
            buffer: Vec::new(),
            buffer_start: 0,
            expected_start: 0,
            emitted: VecDeque::new(),
            config: ThrobConfig {
                mode: variant,
                ..ThrobConfig::default()
            },
            label,
        }
    }
    fn push(&mut self, samples: &[f32], block_start: u64) -> Vec<BatchEvent> {
        if !self.buffer.is_empty() && block_start != self.expected_start {
            self.buffer.clear();
            self.buffer_start = block_start;
            self.emitted.clear();
        }
        self.expected_start = block_start + samples.len() as u64;
        if self.buffer.is_empty() {
            self.buffer_start = block_start;
        }
        self.buffer.extend_from_slice(samples);
        let window = (Self::WINDOW_S * AUDIO_RATE) as usize;
        let hop = (Self::HOP_S * AUDIO_RATE) as usize;
        let mut out = Vec::new();
        while self.buffer.len() >= window {
            let msgs = throb::decode_throb(&self.buffer[..window], AUDIO_RATE, &self.config);
            if let Some(msg) = msgs.first() {
                let text = msg.text.trim().to_string();
                if !text.is_empty() && !self.emitted.iter().any(|t| t == &text) {
                    self.emitted.push_back(text.clone());
                    while self.emitted.len() > 32 {
                        self.emitted.pop_front();
                    }
                    out.push(text_event(
                        "THROB",
                        self.label,
                        self.buffer_start,
                        msg.time_s,
                        text,
                        vec![
                            ("Mode".to_owned(), self.label.to_owned()),
                            (
                                "Centre".to_owned(),
                                format!("{:.0} Hz", self.config.center_hz),
                            ),
                            ("Confidence".to_owned(), format!("{:.1}", msg.confidence)),
                        ],
                    ));
                }
            }
            self.buffer.drain(..hop);
            self.buffer_start += hop as u64;
        }
        out
    }

    fn flush(&mut self) -> Vec<BatchEvent> {
        let window = (Self::WINDOW_S * AUDIO_RATE) as usize;
        if self.buffer.is_empty() || self.buffer.len() >= window {
            return Vec::new();
        }
        let pad = window - self.buffer.len();
        let start = self.expected_start;
        let zeros = vec![0.0f32; pad];
        let out = self.push(&zeros, start);
        self.buffer.clear();
        out
    }
}

fn msk144_event(msg: &Msk144Message, origin_sample: u64) -> BatchEvent {
    let raw = msg.message.as_bytes().to_vec();
    let tokens: Vec<&str> = msg.message.split_whitespace().collect();
    let (source, dest) = sender_dest_from_tokens(&tokens, false);
    let mut fields = vec![
        ("Message".to_owned(), msg.message.clone()),
        ("Frequency".to_owned(), format!("{:.1} Hz", msg.freq_hz)),
        ("Sync errors".to_owned(), msg.sync_errors.to_string()),
        (
            "Payload".to_owned(),
            raw.iter().map(|b| format!("{b:02X}")).collect::<String>(),
        ),
    ];
    let grid =
        find_maidenhead_position_excluding(&msg.message, &[&source, &dest]).map(|(g, _)| g);
    let position = grid_fields_and_position(grid.as_deref(), &mut fields);
    BatchEvent {
        start_sample: origin_sample + msg.start_sample as u64,
        lead_s: 0.05,
        duration_s: 0.08,
        source,
        dest,
        frame_type: "MSK144".to_owned(),
        summary: msg.message.clone(),
        payload: msg.message.clone(),
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "MSK144".to_owned(),
            fields,
            position,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["MSK144"], &raw),
        dedupe_s: 15.0,
        snr_db: None,
        spot: None,
    }
}

fn msk40_event(msg: &Msk40Message, origin_sample: u64, resolved: Option<&str>) -> BatchEvent {
    let display = resolved
        .map(|pair| format!("<{}> {}", pair, msk144::msk40_report(msg.report)))
        .unwrap_or_else(|| msg.message.clone());
    let raw = vec![(msg.hash >> 8) as u8, (msg.hash & 0xff) as u8, msg.report];
    let fields = vec![
        ("Shorthand".to_owned(), display.clone()),
        ("Hash".to_owned(), format!("{:03X}", msg.hash)),
        ("Report index".to_owned(), msg.report.to_string()),
        ("Frequency".to_owned(), format!("{:.1} Hz", msg.freq_hz)),
        ("Sync errors".to_owned(), msg.sync_errors.to_string()),
    ];
    BatchEvent {
        start_sample: origin_sample + msg.start_sample as u64,
        lead_s: 0.02,
        duration_s: 0.025,
        source: "MSK40".to_owned(),
        dest: display.clone(),
        frame_type: "MSK40".to_owned(),
        summary: display.clone(),
        payload: display.clone(),
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "MSK40".to_owned(),
            fields,
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["MSK40"], &raw),
        dedupe_s: 15.0,
        snr_db: None,
        spot: None,
    }
}

struct Msk144Engine {
    buffer: Vec<f32>,
    buffer_start: u64,
    expected_start: u64,
    last_emitted: std::collections::HashMap<String, u64>,
    hash_cache: std::collections::HashMap<u16, String>,
}

impl Msk144Engine {
    fn new() -> Self {
        Self {
            buffer: Vec::new(),
            buffer_start: 0,
            expected_start: 0,
            last_emitted: std::collections::HashMap::new(),
            hash_cache: std::collections::HashMap::new(),
        }
    }

    fn push(&mut self, samples: &[f32], block_start: u64) -> Vec<BatchEvent> {
        if !self.buffer.is_empty() && block_start != self.expected_start {
            self.buffer.clear();
            self.buffer_start = block_start;
            self.last_emitted.clear();
            self.hash_cache.clear();
        }
        self.expected_start = block_start + samples.len() as u64;
        if self.buffer.is_empty() {
            self.buffer_start = block_start;
        }
        self.buffer.extend_from_slice(samples);
        let window = (1.5 * AUDIO_RATE) as usize;
        let hop = (0.5 * AUDIO_RATE) as usize;
        let mut out = Vec::new();
        while self.buffer.len() >= window {
            let decoded = msk144::decode_msk144(&self.buffer[..window], AUDIO_RATE);
            for msg in decoded {
                let global = self.buffer_start + msg.start_sample as u64;
                let repeat_window = (15.0 * AUDIO_RATE) as u64;
                let recently = self
                    .last_emitted
                    .get(&msg.message)
                    .is_some_and(|&last| global.saturating_sub(last) < repeat_window);
                if !recently {
                    self.last_emitted.insert(msg.message.clone(), global);
                    let tokens: Vec<&str> = msg.message.split_whitespace().collect();
                    if tokens.len() >= 2 {
                        let a = tokens[0].trim();
                        let b = tokens[1].trim();
                        let h1 = msk144::msk40_hash_pair(a, b);
                        self.hash_cache.insert(h1, format!("{a} {b}"));
                        let h2 = msk144::msk40_hash_pair(b, a);
                        self.hash_cache.insert(h2, format!("{b} {a}"));
                    }
                    out.push(msk144_event(&msg, self.buffer_start));
                }
            }
            for msg in msk144::decode_msk40(&self.buffer[..window], AUDIO_RATE) {
                let global = self.buffer_start + msg.start_sample as u64;
                let repeat_window = (15.0 * AUDIO_RATE) as u64;
                let resolved = self.hash_cache.get(&msg.hash).cloned();
                let display = resolved
                    .as_deref()
                    .map(|pair| format!("<{}> {}", pair, msk144::msk40_report(msg.report)))
                    .unwrap_or_else(|| msg.message.clone());
                let recently = self
                    .last_emitted
                    .get(&display)
                    .is_some_and(|&last| global.saturating_sub(last) < repeat_window);
                if !recently {
                    self.last_emitted.insert(display, global);
                    out.push(msk40_event(&msg, self.buffer_start, resolved.as_deref()));
                }
            }
            self.buffer.drain(..hop);
            self.buffer_start += hop as u64;
        }
        out
    }

    fn flush(&mut self) -> Vec<BatchEvent> {
        let window = (1.5 * AUDIO_RATE) as usize;
        if self.buffer.is_empty() || self.buffer.len() >= window {
            return Vec::new();
        }
        let pad = window - self.buffer.len();
        let start = self.expected_start;
        let zeros = vec![0.0f32; pad];
        let out = self.push(&zeros, start);
        self.buffer.clear();
        out
    }
}

fn jt65_event(msg: &Jt65Message, origin_sample: u64, label: &str) -> BatchEvent {
    let raw = msg.payload.to_vec();
    let tokens: Vec<&str> = msg.message.split_whitespace().collect();
    let (source, dest) = sender_dest_from_tokens(&tokens, false);
    let mut fields = vec![
        ("Message".to_owned(), msg.message.clone()),
        ("Frequency".to_owned(), format!("{:.1} Hz", msg.freq_hz)),
        ("Sync".to_owned(), format!("{:.4}", msg.sync)),
        (
            "Payload".to_owned(),
            raw.iter().map(|b| format!("{b:02X}")).collect::<String>(),
        ),
    ];
    let grid =
        find_maidenhead_position_excluding(&msg.message, &[&source, &dest]).map(|(g, _)| g);
    let position = grid_fields_and_position(grid.as_deref(), &mut fields);
    BatchEvent {
        start_sample: at_sample(origin_sample, msg.time_s),
        lead_s: 0.2,
        duration_s: 47.0,
        source,
        dest,
        frame_type: label.to_owned(),
        summary: msg.message.clone(),
        payload: msg.message.clone(),
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: label.to_owned(),
            fields,
            position,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&[label], &raw),
        dedupe_s: 90.0,
        snr_db: None,
        spot: None,
    }
}

struct Jt65Engine {
    buffer: Vec<f32>,
    buffer_start: u64,
    expected_start: u64,
    clock: SlotClock,
    config: Jt65Config,
    label: &'static str,
}

impl Jt65Engine {
    fn new(mode: DecodeMode) -> Self {
        let (submode, label) = match mode {
            DecodeMode::Jt65B => (Jt65Submode::B, "JT65B"),
            DecodeMode::Jt65C => (Jt65Submode::C, "JT65C"),
            _ => (Jt65Submode::A, "JT65"),
        };
        Self {
            buffer: Vec::new(),
            buffer_start: 0,
            expected_start: 0,
            clock: SlotClock::new(),
            config: Jt65Config {
                submode,
                ..Jt65Config::default()
            },
            label,
        }
    }

    fn push(&mut self, samples: &[f32], block_start: u64) -> Vec<BatchEvent> {
        if !self.buffer.is_empty() && block_start != self.expected_start {
            self.buffer.clear();
            self.buffer_start = block_start;
        }
        self.expected_start = block_start + samples.len() as u64;
        self.clock.observe(block_start, samples.len(), 60.0);
        if self.buffer.is_empty() {
            self.buffer_start = block_start;
        }
        self.buffer.extend_from_slice(samples);
        let mut out = Vec::new();
        let wall0 = self.clock.wall0;
        loop {
            let end_idx = ((self.clock.slot_end_unix - wall0) * AUDIO_RATE).round() as i64;
            let have_until = self.buffer_start as i64 + self.buffer.len() as i64;
            if end_idx > have_until {
                break;
            }
            let start_idx = end_idx - (60.0 * AUDIO_RATE) as i64;
            if start_idx >= self.buffer_start as i64 && end_idx > start_idx {
                let a = (start_idx - self.buffer_start as i64) as usize;
                let b = (end_idx - self.buffer_start as i64) as usize;
                if b <= self.buffer.len() {
                    let slot = &self.buffer[a..b];
                    for message in jt65::decode_jt65(slot, AUDIO_RATE, &self.config) {
                        out.push(jt65_event(&message, start_idx as u64, self.label));
                    }
                }
            }
            self.clock.advance(60.0);
        }
        let keep = (65.0 * AUDIO_RATE) as usize;
        if self.buffer.len() > keep {
            let drop = self.buffer.len() - keep;
            self.buffer.drain(..drop);
            self.buffer_start += drop as u64;
        }
        out
    }
}

fn js8_event(msg: &Js8Message, origin_sample: u64, transmission_unix: f64) -> BatchEvent {
    let raw = msg.symbols.to_vec();
    let source = msg
        .message
        .split_once(':')
        .map(|(call, _)| call.trim())
        .filter(|call| !call.is_empty() && !call.contains(' '))
        .unwrap_or("JS8")
        .to_owned();
    let mut fields = vec![
        ("Frame".to_owned(), msg.frame.clone()),
        ("Header (i3bit)".to_owned(), msg.i3bit.to_string()),
        ("Frequency".to_owned(), format!("{:.1} Hz", msg.freq_hz)),
        ("Sync score".to_owned(), format!("{:.2}", msg.sync_score)),
        ("SNR".to_owned(), format!("{:.1} dB", msg.snr_db)),
        (
            "Symbols".to_owned(),
            msg.symbols
                .iter()
                .map(|b| b.to_string())
                .collect::<Vec<_>>()
                .join(" "),
        ),
    ];
    if msg.message != msg.frame {
        fields.insert(1, ("Decoded text".to_owned(), msg.message.clone()));
    }
    let summary = if msg.message != msg.frame {
        msg.message.clone()
    } else {
        format!("{} (i3={})", msg.frame, msg.i3bit)
    };
    let grid =
        find_maidenhead_position_excluding(&msg.message, &[&source]).map(|(g, _)| g);
    let spot = reception_spot(
        "JS8",
        &source,
        grid.as_deref(),
        msg.freq_hz,
        msg.snr_db,
        transmission_unix,
    );
    let position = grid_fields_and_position(grid.as_deref(), &mut fields);
    BatchEvent {
        start_sample: at_sample(origin_sample, msg.time_s),
        lead_s: 0.2,
        duration_s: 12.8,
        source,
        dest: msg.frame.clone(),
        frame_type: "JS8".to_owned(),
        summary,
        payload: msg.message.clone(),
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "JS8Call".to_owned(),
            fields,
            position,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["JS8"], &raw),
        dedupe_s: 30.0,
        snr_db: Some(msg.snr_db),
        spot,
    }
}

struct Js8Engine {
    buffer: Vec<f32>,
    buffer_start: u64,
    expected_start: u64,
    clock: SlotClock,
    passes: usize,
}

impl Js8Engine {
    fn new(options: &ProtocolOptions) -> Self {
        Self {
            buffer: Vec::new(),
            buffer_start: 0,
            expected_start: 0,
            clock: SlotClock::new(),
            passes: options.js8_passes.clamp(1, 4) as usize,
        }
    }

    fn push(&mut self, samples: &[f32], block_start: u64) -> Vec<BatchEvent> {
        if !self.buffer.is_empty() && block_start != self.expected_start {
            self.buffer.clear();
            self.buffer_start = block_start;
        }
        self.expected_start = block_start + samples.len() as u64;
        self.clock.observe(block_start, samples.len(), 15.0);
        if self.buffer.is_empty() {
            self.buffer_start = block_start;
        }
        self.buffer.extend_from_slice(samples);
        let mut out = Vec::new();
        let wall0 = self.clock.wall0;
        loop {
            let end_idx = ((self.clock.slot_end_unix - wall0) * AUDIO_RATE).round() as i64;
            let have_until = self.buffer_start as i64 + self.buffer.len() as i64;
            if end_idx > have_until {
                break;
            }
            let start_idx = end_idx - (15.0 * AUDIO_RATE) as i64;
            if start_idx >= self.buffer_start as i64 && end_idx > start_idx {
                let a = (start_idx - self.buffer_start as i64) as usize;
                let b = (end_idx - self.buffer_start as i64) as usize;
                if b <= self.buffer.len() {
                    let slot = &self.buffer[a..b];
                    let slot_start_unix = slot_start_unix(self.clock.slot_end_unix, 15.0);
                    for message in js8::decode_js8_passes(slot, AUDIO_RATE, self.passes) {
                        out.push(js8_event(&message, start_idx as u64, slot_start_unix));
                    }
                }
            }
            self.clock.advance(15.0);
        }
        let keep = (20.0 * AUDIO_RATE) as usize;
        if self.buffer.len() > keep {
            let drop = self.buffer.len() - keep;
            self.buffer.drain(..drop);
            self.buffer_start += drop as u64;
        }
        out
    }
}

fn jt4_event(msg: &Jt4Message, origin_sample: u64, label: &str) -> BatchEvent {
    let raw = msg.payload.to_vec();
    let tokens: Vec<&str> = msg.message.split_whitespace().collect();
    let (source, dest) = sender_dest_from_tokens(&tokens, false);
    let mut fields = vec![
        ("Message".to_owned(), msg.message.clone()),
        ("Frequency".to_owned(), format!("{:.1} Hz", msg.freq_hz)),
        ("Sync".to_owned(), format!("{:.1}", msg.sync)),
        (
            "Payload".to_owned(),
            raw.iter().map(|b| format!("{b:02X}")).collect::<String>(),
        ),
        ("SNR".to_owned(), format!("{:.1} dB", msg.snr_db)),
    ];
    let grid =
        find_maidenhead_position_excluding(&msg.message, &[&source, &dest]).map(|(g, _)| g);
    let position = grid_fields_and_position(grid.as_deref(), &mut fields);
    BatchEvent {
        start_sample: at_sample(origin_sample, msg.time_s),
        lead_s: 0.2,
        duration_s: 47.0,
        source,
        dest,
        frame_type: label.to_owned(),
        summary: msg.message.clone(),
        payload: msg.message.clone(),
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: label.to_owned(),
            fields,
            position,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&[label], &raw),
        dedupe_s: 90.0,
        snr_db: Some(msg.snr_db),
        spot: None,
    }
}

struct Jt4Engine {
    buffer: Vec<f32>,
    buffer_start: u64,
    expected_start: u64,
    clock: SlotClock,
    mode: u8,
    label: &'static str,
}

impl Jt4Engine {
    fn new(mode: DecodeMode) -> Self {
        let (mult, label) = match mode {
            DecodeMode::Jt4B => (2u8, "JT4B"),
            DecodeMode::Jt4C => (4, "JT4C"),
            DecodeMode::Jt4D => (9, "JT4D"),
            DecodeMode::Jt4E => (18, "JT4E"),
            _ => (1, "JT4A"),
        };
        Self {
            buffer: Vec::new(),
            buffer_start: 0,
            expected_start: 0,
            clock: SlotClock::new(),
            mode: mult,
            label,
        }
    }

    fn push(&mut self, samples: &[f32], block_start: u64) -> Vec<BatchEvent> {
        if !self.buffer.is_empty() && block_start != self.expected_start {
            self.buffer.clear();
            self.buffer_start = block_start;
        }
        self.expected_start = block_start + samples.len() as u64;
        self.clock.observe(block_start, samples.len(), 60.0);
        if self.buffer.is_empty() {
            self.buffer_start = block_start;
        }
        self.buffer.extend_from_slice(samples);
        let mut out = Vec::new();
        let wall0 = self.clock.wall0;
        loop {
            let end_idx = ((self.clock.slot_end_unix - wall0) * AUDIO_RATE).round() as i64;
            let have_until = self.buffer_start as i64 + self.buffer.len() as i64;
            if end_idx > have_until {
                break;
            }
            let start_idx = end_idx - (60.0 * AUDIO_RATE) as i64;
            if start_idx >= self.buffer_start as i64 && end_idx > start_idx {
                let a = (start_idx - self.buffer_start as i64) as usize;
                let b = (end_idx - self.buffer_start as i64) as usize;
                if b <= self.buffer.len() {
                    let slot = &self.buffer[a..b];
                    let config = Jt4Config {
                        mode: self.mode,
                        ..Jt4Config::default()
                    };
                    for message in jt4::decode_jt4(slot, AUDIO_RATE, &config) {
                        out.push(jt4_event(&message, start_idx as u64, self.label));
                    }
                }
            }
            self.clock.advance(60.0);
        }
        let keep = (65.0 * AUDIO_RATE) as usize;
        if self.buffer.len() > keep {
            let drop = self.buffer.len() - keep;
            self.buffer.drain(..drop);
            self.buffer_start += drop as u64;
        }
        out
    }
}

fn ft2_event(msg: &Ft2Message, origin_sample: u64, transmission_unix: f64) -> BatchEvent {
    let raw = msg.payload.to_vec();
    let tokens: Vec<&str> = msg.message.split_whitespace().collect();
    let (source, dest) = sender_dest_from_tokens(&tokens, false);
    let mut fields = vec![
        ("Message".to_owned(), msg.message.clone()),
        ("Frequency".to_owned(), format!("{:.1} Hz", msg.freq_hz)),
        ("Sync score".to_owned(), format!("{:.2}", msg.sync_score)),
        (
            "Payload".to_owned(),
            raw.iter().map(|b| format!("{b:02X}")).collect::<String>(),
        ),
        ("SNR".to_owned(), format!("{:.1} dB", msg.snr_db)),
    ];
    let grid =
        find_maidenhead_position_excluding(&msg.message, &[&source, &dest]).map(|(g, _)| g);
    let spot = reception_spot(
        "FT2",
        &source,
        grid.as_deref(),
        msg.freq_hz,
        msg.snr_db,
        transmission_unix,
    );
    let position = grid_fields_and_position(grid.as_deref(), &mut fields);
    BatchEvent {
        start_sample: at_sample(origin_sample, msg.time_s),
        lead_s: 0.1,
        duration_s: 1.92,
        source,
        dest,
        frame_type: "FT2".to_owned(),
        summary: msg.message.clone(),
        payload: msg.message.clone(),
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "FT2".to_owned(),
            fields,
            position,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["FT2"], &raw),
        dedupe_s: 10.0,
        snr_db: Some(msg.snr_db),
        spot,
    }
}

struct Ft2Engine {
    buffer: Vec<f32>,
    buffer_start: u64,
    expected_start: u64,
    clock: SlotClock,
}

impl Ft2Engine {
    fn new() -> Self {
        Self {
            buffer: Vec::new(),
            buffer_start: 0,
            expected_start: 0,
            clock: SlotClock::new(),
        }
    }

    fn push(&mut self, samples: &[f32], block_start: u64) -> Vec<BatchEvent> {
        if !self.buffer.is_empty() && block_start != self.expected_start {
            self.buffer.clear();
            self.buffer_start = block_start;
        }
        self.expected_start = block_start + samples.len() as u64;
        self.clock.observe(block_start, samples.len(), 3.0);
        if self.buffer.is_empty() {
            self.buffer_start = block_start;
        }
        self.buffer.extend_from_slice(samples);
        let mut out = Vec::new();
        let wall0 = self.clock.wall0;
        loop {
            let end_idx = ((self.clock.slot_end_unix - wall0) * AUDIO_RATE).round() as i64;
            let have_until = self.buffer_start as i64 + self.buffer.len() as i64;
            if end_idx > have_until {
                break;
            }
            let start_idx = end_idx - (3.0 * AUDIO_RATE) as i64;
            if start_idx >= self.buffer_start as i64 && end_idx > start_idx {
                let a = (start_idx - self.buffer_start as i64) as usize;
                let b = (end_idx - self.buffer_start as i64) as usize;
                if b <= self.buffer.len() {
                    let slot = &self.buffer[a..b];
                    let slot_start_unix = slot_start_unix(self.clock.slot_end_unix, 3.0);
                    let config = Ft2Config::default();
                    for message in ft2::decode_ft2(slot, AUDIO_RATE, &config) {
                        out.push(ft2_event(&message, start_idx as u64, slot_start_unix));
                    }
                }
            }
            self.clock.advance(3.0);
        }
        let keep = (5.0 * AUDIO_RATE) as usize;
        if self.buffer.len() > keep {
            let drop = self.buffer.len() - keep;
            self.buffer.drain(..drop);
            self.buffer_start += drop as u64;
        }
        out
    }
}

fn fst4_event(
    msg: &Fst4Message,
    origin_sample: u64,
    duration_s: f64,
    transmission_unix: f64,
) -> BatchEvent {
    let raw = msg.payload.to_vec();
    let tokens: Vec<&str> = msg.message.split_whitespace().collect();
    let (source, dest) = sender_dest_from_tokens(&tokens, false);
    let mut fields = vec![
        ("Message".to_owned(), msg.message.clone()),
        ("Frequency".to_owned(), format!("{:.1} Hz", msg.freq_hz)),
        ("Sync score".to_owned(), format!("{:.2}", msg.sync_score)),
        ("Time offset".to_owned(), format!("{:.2} s", msg.time_s)),
        (
            "Payload".to_owned(),
            raw.iter().map(|b| format!("{b:02X}")).collect::<String>(),
        ),
        ("SNR".to_owned(), format!("{:.1} dB", msg.snr_db)),
    ];
    let grid =
        find_maidenhead_position_excluding(&msg.message, &[&source, &dest]).map(|(g, _)| g);
    let spot = reception_spot(
        "FST4",
        &source,
        grid.as_deref(),
        msg.freq_hz,
        msg.snr_db,
        transmission_unix,
    );
    let position = grid_fields_and_position(grid.as_deref(), &mut fields);
    BatchEvent {
        start_sample: at_sample(origin_sample, msg.time_s),
        lead_s: 0.2,
        duration_s,
        source,
        dest,
        frame_type: "FST4".to_owned(),
        summary: msg.message.clone(),
        payload: msg.message.clone(),
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "FST4".to_owned(),
            fields,
            position,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["FST4"], &raw),
        dedupe_s: 15.0,
        snr_db: Some(msg.snr_db),
        spot,
    }
}

/// Average groups of four 48 kHz samples to 12 kHz, carrying any partial
/// group across block boundaries.  Returns (decimated samples, group start
/// coordinate offset from `block_start` in original samples).
fn decimate_4(rem: &mut Vec<f32>, samples: &[f32]) -> Vec<f32> {
    if rem.is_empty() {
        let groups = samples.len() / 4;
        let mut out = Vec::with_capacity(groups);
        for g in 0..groups {
            let b = g * 4;
            out.push((samples[b] + samples[b + 1] + samples[b + 2] + samples[b + 3]) * 0.25);
        }
        rem.extend_from_slice(&samples[groups * 4..]);
        out
    } else {
        let mut combined = Vec::with_capacity(rem.len() + samples.len());
        combined.extend_from_slice(rem);
        combined.extend_from_slice(samples);
        let groups = combined.len() / 4;
        let mut out = Vec::with_capacity(groups);
        for g in 0..groups {
            let b = g * 4;
            out.push((combined[b] + combined[b + 1] + combined[b + 2] + combined[b + 3]) * 0.25);
        }
        *rem = combined[groups * 4..].to_vec();
        out
    }
}

struct Fst4Engine {
    buffer: Vec<f32>,
    buffer_start: u64,
    expected_start: u64,
    clock: SlotClock,
    slot_s: f64,
    config: Fst4Config,
    frame_s: f64,
    rem: Vec<f32>,
}

impl Fst4Engine {
    fn new(options: &ProtocolOptions) -> Self {
        let period = match options.fst4_period_s {
            30 => Fst4Period::T30,
            60 => Fst4Period::T60,
            120 => Fst4Period::T120,
            300 => Fst4Period::T300,
            900 => Fst4Period::T900,
            1800 => Fst4Period::T1800,
            _ => Fst4Period::T15,
        };
        let slot_s = period.seconds();
        let frame_s = 160.0 * period.nsps() as f64 / 12_000.0;
        Self {
            buffer: Vec::new(),
            buffer_start: 0,
            expected_start: 0,
            clock: SlotClock::new(),
            slot_s,
            config: Fst4Config {
                period,
                ..Fst4Config::default()
            },
            frame_s,
            rem: Vec::new(),
        }
    }

    fn push(&mut self, samples: &[f32], block_start: u64) -> Vec<BatchEvent> {
        if block_start != self.expected_start {
            self.buffer.clear();
            self.rem.clear();
            self.buffer_start = block_start;
        }
        self.expected_start = block_start + samples.len() as u64;
        self.clock.observe(block_start, samples.len(), self.slot_s);
        let rem_before = self.rem.len() as u64;
        let group_start = block_start.saturating_sub(rem_before);
        let decimated = decimate_4(&mut self.rem, samples);
        if self.buffer.is_empty() && !decimated.is_empty() {
            self.buffer_start = group_start;
        }
        self.buffer.extend_from_slice(&decimated);
        let mut out = Vec::new();
        let wall0 = self.clock.wall0;
        loop {
            let desired_end = ((self.clock.slot_end_unix - wall0) * AUDIO_RATE).round() as i64;
            let base = self.buffer_start as i64;
            let end_idx = base + ((desired_end - base + 2).div_euclid(4)) * 4;
            let have_until = base + self.buffer.len() as i64 * 4;
            if end_idx > have_until {
                break;
            }
            let start_idx = end_idx - (self.slot_s * AUDIO_RATE) as i64;
            if start_idx >= base && end_idx > start_idx {
                let a = ((start_idx - base) / 4) as usize;
                let b = ((end_idx - base) / 4) as usize;
                if b <= self.buffer.len() {
                    let slot = &self.buffer[a..b];
                    let slot_start_unix = slot_start_unix(self.clock.slot_end_unix, self.slot_s);
                    for message in fst4::decode_fst4(slot, 12_000.0, &self.config) {
                        out.push(fst4_event(
                            &message,
                            start_idx as u64,
                            self.frame_s,
                            slot_start_unix,
                        ));
                    }
                }
            }
            self.clock.advance(self.slot_s);
        }
        let keep = ((self.slot_s + 5.0) * 12_000.0) as usize;
        if self.buffer.len() > keep {
            let drop = self.buffer.len() - keep;
            self.buffer.drain(..drop);
            self.buffer_start += drop as u64 * 4;
        }
        out
    }
}

fn q65_event(
    msg: &Q65Message,
    origin_sample: u64,
    duration_s: f64,
    transmission_unix: f64,
) -> BatchEvent {
    let raw = msg.payload.to_vec();
    let tokens: Vec<&str> = msg.message.split_whitespace().collect();
    let (source, dest) = sender_dest_from_tokens(&tokens, false);
    let mut fields = vec![
        ("Message".to_owned(), msg.message.clone()),
        ("Frequency".to_owned(), format!("{:.1} Hz", msg.freq_hz)),
        ("Sync ratio".to_owned(), format!("{:.2}", msg.sync_score)),
        ("Iterations".to_owned(), format!("{}", msg.iterations)),
        ("Time offset".to_owned(), format!("{:.2} s", msg.time_s)),
        (
            "Payload".to_owned(),
            raw.iter().map(|b| format!("{b:02X}")).collect::<String>(),
        ),
        ("SNR".to_owned(), format!("{:.1} dB", msg.snr_db)),
    ];
    let grid =
        find_maidenhead_position_excluding(&msg.message, &[&source, &dest]).map(|(g, _)| g);
    let spot = reception_spot(
        "Q65",
        &source,
        grid.as_deref(),
        msg.freq_hz,
        msg.snr_db,
        transmission_unix,
    );
    let position = grid_fields_and_position(grid.as_deref(), &mut fields);
    BatchEvent {
        start_sample: at_sample(origin_sample, msg.time_s),
        lead_s: 0.2,
        duration_s,
        source,
        dest,
        frame_type: "Q65".to_owned(),
        summary: msg.message.clone(),
        payload: msg.message.clone(),
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "Q65".to_owned(),
            fields,
            position,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["Q65"], &raw),
        dedupe_s: 15.0,
        snr_db: Some(msg.snr_db),
        spot,
    }
}

fn fst4w_event(
    msg: &Fst4Message,
    origin_sample: u64,
    duration_s: f64,
    transmission_unix: f64,
) -> BatchEvent {
    let raw = msg.payload.to_vec();
    let tokens: Vec<&str> = msg.message.split_whitespace().collect();
    let source = tokens.first().copied().unwrap_or("").to_owned();
    let mut fields = vec![
        ("Message".to_owned(), msg.message.clone()),
        ("Frequency".to_owned(), format!("{:.1} Hz", msg.freq_hz)),
        ("Sync score".to_owned(), format!("{:.2}", msg.sync_score)),
        ("Time offset".to_owned(), format!("{:.2} s", msg.time_s)),
        (
            "Payload".to_owned(),
            raw[..7]
                .iter()
                .map(|b| format!("{b:02X}"))
                .collect::<String>(),
        ),
        ("SNR".to_owned(), format!("{:.1} dB", msg.snr_db)),
    ];
    let grid =
        find_maidenhead_position_excluding(&msg.message, &[&source]).map(|(g, _)| g);
    let spot = reception_spot(
        "FST4W",
        &source,
        grid.as_deref(),
        msg.freq_hz,
        msg.snr_db,
        transmission_unix,
    );
    let position = grid_fields_and_position(grid.as_deref(), &mut fields);
    BatchEvent {
        start_sample: at_sample(origin_sample, msg.time_s),
        lead_s: 0.4,
        duration_s,
        source,
        dest: "FST4W".to_owned(),
        frame_type: "FST4W".to_owned(),
        summary: msg.message.clone(),
        payload: msg.message.clone(),
        raw: raw[..7].to_vec(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "FST4W".to_owned(),
            fields,
            position,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["FST4W"], &raw[..7]),
        dedupe_s: 120.0,
        snr_db: Some(msg.snr_db),
        spot,
    }
}

struct Fst4wEngine {
    buffer: Vec<f32>,
    buffer_start: u64,
    expected_start: u64,
    clock: SlotClock,
    slot_s: f64,
    config: Fst4Config,
    frame_s: f64,
    rem: Vec<f32>,
}

impl Fst4wEngine {
    fn new(options: &ProtocolOptions) -> Self {
        let period = match options.fst4w_period_s {
            300 => Fst4Period::T300,
            900 => Fst4Period::T900,
            1800 => Fst4Period::T1800,
            60 => Fst4Period::T60,
            _ => Fst4Period::T120,
        };
        let slot_s = period.seconds();
        let frame_s = 160.0 * period.nsps() as f64 / 12_000.0;
        Self {
            buffer: Vec::new(),
            buffer_start: 0,
            expected_start: 0,
            clock: SlotClock::new(),
            slot_s,
            config: Fst4Config {
                period,
                mode: Fst4Mode::Fst4w,
                ..Fst4Config::default()
            },
            frame_s,
            rem: Vec::new(),
        }
    }

    fn push(&mut self, samples: &[f32], block_start: u64) -> Vec<BatchEvent> {
        if block_start != self.expected_start {
            self.buffer.clear();
            self.rem.clear();
            self.buffer_start = block_start;
        }
        self.expected_start = block_start + samples.len() as u64;
        self.clock.observe(block_start, samples.len(), self.slot_s);
        let rem_before = self.rem.len() as u64;
        let group_start = block_start.saturating_sub(rem_before);
        let decimated = decimate_4(&mut self.rem, samples);
        if self.buffer.is_empty() && !decimated.is_empty() {
            self.buffer_start = group_start;
        }
        self.buffer.extend_from_slice(&decimated);
        let mut out = Vec::new();
        let wall0 = self.clock.wall0;
        loop {
            let desired_end = ((self.clock.slot_end_unix - wall0) * AUDIO_RATE).round() as i64;
            let base = self.buffer_start as i64;
            let end_idx = base + ((desired_end - base + 2).div_euclid(4)) * 4;
            let have_until = base + self.buffer.len() as i64 * 4;
            if end_idx > have_until {
                break;
            }
            let start_idx = end_idx - (self.slot_s * AUDIO_RATE) as i64;
            if start_idx >= base && end_idx > start_idx {
                let a = ((start_idx - base) / 4) as usize;
                let b = ((end_idx - base) / 4) as usize;
                if b <= self.buffer.len() {
                    let slot = &self.buffer[a..b];
                    let slot_start_unix = slot_start_unix(self.clock.slot_end_unix, self.slot_s);
                    for message in fst4::decode_fst4(slot, 12_000.0, &self.config) {
                        out.push(fst4w_event(
                            &message,
                            start_idx as u64,
                            self.frame_s,
                            slot_start_unix,
                        ));
                    }
                }
            }
            self.clock.advance(self.slot_s);
        }
        let keep = ((self.slot_s + 5.0) * 12_000.0) as usize;
        if self.buffer.len() > keep {
            let drop = self.buffer.len() - keep;
            self.buffer.drain(..drop);
            self.buffer_start += drop as u64 * 4;
        }
        out
    }
}

struct Q65Engine {
    buffer: Vec<f32>,
    buffer_start: u64,
    expected_start: u64,
    clock: SlotClock,
    slot_s: f64,
    config: Q65Config,
    frame_s: f64,
    rem: Vec<f32>,
}

impl Q65Engine {
    fn new(options: &ProtocolOptions) -> Self {
        let period = match options.q65_period_s {
            30 => Q65Period::T30,
            60 => Q65Period::T60,
            120 => Q65Period::T120,
            300 => Q65Period::T300,
            _ => Q65Period::T15,
        };
        let submode = match options.q65_submode {
            1 => Q65Submode::B,
            2 => Q65Submode::C,
            3 => Q65Submode::D,
            4 => Q65Submode::E,
            _ => Q65Submode::A,
        };
        let slot_s = period.seconds();
        let frame_s = 85.0 * period.nsps() as f64 / 12_000.0;
        Self {
            buffer: Vec::new(),
            buffer_start: 0,
            expected_start: 0,
            clock: SlotClock::new(),
            slot_s,
            config: Q65Config {
                period,
                submode,
                ..Q65Config::default()
            },
            frame_s,
            rem: Vec::new(),
        }
    }

    fn push(&mut self, samples: &[f32], block_start: u64) -> Vec<BatchEvent> {
        if block_start != self.expected_start {
            self.buffer.clear();
            self.rem.clear();
            self.buffer_start = block_start;
        }
        self.expected_start = block_start + samples.len() as u64;
        self.clock.observe(block_start, samples.len(), self.slot_s);
        let rem_before = self.rem.len() as u64;
        let group_start = block_start.saturating_sub(rem_before);
        let decimated = decimate_4(&mut self.rem, samples);
        if self.buffer.is_empty() && !decimated.is_empty() {
            self.buffer_start = group_start;
        }
        self.buffer.extend_from_slice(&decimated);
        let mut out = Vec::new();
        let wall0 = self.clock.wall0;
        loop {
            let desired_end = ((self.clock.slot_end_unix - wall0) * AUDIO_RATE).round() as i64;
            let base = self.buffer_start as i64;
            let end_idx = base + ((desired_end - base + 2).div_euclid(4)) * 4;
            let have_until = base + self.buffer.len() as i64 * 4;
            if end_idx > have_until {
                break;
            }
            let start_idx = end_idx - (self.slot_s * AUDIO_RATE) as i64;
            if start_idx >= base && end_idx > start_idx {
                let a = ((start_idx - base) / 4) as usize;
                let b = ((end_idx - base) / 4) as usize;
                if b <= self.buffer.len() {
                    let slot = &self.buffer[a..b];
                    let slot_start_unix = slot_start_unix(self.clock.slot_end_unix, self.slot_s);
                    for message in q65::decode_q65(slot, 12_000.0, &self.config) {
                        out.push(q65_event(
                            &message,
                            start_idx as u64,
                            self.frame_s,
                            slot_start_unix,
                        ));
                    }
                }
            }
            self.clock.advance(self.slot_s);
        }
        let keep = ((self.slot_s + 5.0) * 12_000.0) as usize;
        if self.buffer.len() > keep {
            let drop = self.buffer.len() - keep;
            self.buffer.drain(..drop);
            self.buffer_start += drop as u64 * 4;
        }
        out
    }
}

fn wspr15_event(spot: &WsprSpot, origin_sample: u64) -> BatchEvent {
    let raw = spot.payload.to_vec();
    let mut fields = vec![
        ("Message".to_owned(), spot.message.clone()),
        ("Callsign".to_owned(), spot.callsign.clone()),
        ("Grid".to_owned(), spot.grid.clone()),
        ("Power".to_owned(), format!("{} dBm", spot.power_dbm)),
        ("Frequency".to_owned(), format!("{:.1} Hz", spot.freq_hz)),
        ("Drift".to_owned(), format!("{:+.3} Hz", spot.drift_hz)),
        ("SNR".to_owned(), format!("{:.0} dB", spot.snr_db)),
        ("Sync".to_owned(), format!("{:.2}", spot.sync)),
        ("Start offset".to_owned(), format!("{:.2} s", spot.time_s)),
        (
            "Payload".to_owned(),
            raw.iter().map(|b| format!("{b:02X}")).collect::<String>(),
        ),
    ];
    let position = grid_fields_and_position(Some(&spot.grid), &mut fields);
    BatchEvent {
        start_sample: at_sample(origin_sample, spot.time_s),
        lead_s: 0.2,
        duration_s: 884.7,
        source: spot.callsign.clone(),
        dest: "WSPR-15".to_owned(),
        frame_type: "WSPR-15".to_owned(),
        summary: spot.message.clone(),
        payload: spot.message.clone(),
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "WSPR-15".to_owned(),
            fields,
            position,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["WSPR15"], &raw),
        dedupe_s: 950.0,
        snr_db: Some(spot.snr_db),
        spot: None,
    }
}

const WSPR_HASH_FILE: &str = "wspr-hashes.txt";

fn wspr_hash_path() -> Option<std::path::PathBuf> {
    let base = std::env::var_os("XDG_CONFIG_HOME")
        .map(std::path::PathBuf::from)
        .or_else(|| {
            std::env::var_os("HOME").map(|h| std::path::PathBuf::from(h).join(".config"))
        })
        .or_else(|| std::env::var_os("APPDATA").map(std::path::PathBuf::from))?;
    Some(base.join("sdrstudio").join(WSPR_HASH_FILE))
}

fn wspr_hash_table() -> &'static parking_lot::Mutex<std::collections::HashMap<u16, String>> {
    static TABLE: std::sync::OnceLock<parking_lot::Mutex<std::collections::HashMap<u16, String>>> =
        std::sync::OnceLock::new();
    TABLE.get_or_init(|| {
        let mut map = std::collections::HashMap::new();
        if let Some(path) = wspr_hash_path()
            && let Ok(text) = std::fs::read_to_string(path)
        {
            for line in text.lines() {
                let mut parts = line.splitn(2, char::is_whitespace);
                let Some(hash) = parts.next().and_then(|v| v.parse::<u16>().ok()) else {
                    continue;
                };
                let Some(call) = parts.next().map(str::trim).filter(|v| !v.is_empty()) else {
                    continue;
                };
                map.insert(hash & 0x7fff, call.to_owned());
            }
        }
        parking_lot::Mutex::new(map)
    })
}

fn save_wspr_hashes(table: &std::collections::HashMap<u16, String>) {
    let Some(path) = wspr_hash_path() else {
        return;
    };
    if let Some(dir) = path.parent() {
        let _ = std::fs::create_dir_all(dir);
    }
    let mut rows: Vec<(&u16, &String)> = table.iter().collect();
    rows.sort_by_key(|(hash, _)| **hash);
    let mut text = String::new();
    for (hash, call) in rows {
        use std::fmt::Write;
        let _ = writeln!(text, "{hash} {call}");
    }
    let _ = std::fs::write(path, text);
}

/// Resolve a Type-3 `<hash>` callsign from the learned/persisted table, or
/// remember a decoded callsign (Type 1/2) so later Type-3 spots can resolve.
fn resolve_wspr_spot(spot: &mut WsprSpot) {
    if spot.callsign.starts_with('<') && spot.callsign.ends_with('>') {
        let raw = &spot.callsign[1..spot.callsign.len() - 1];
        if let Ok(hash) = raw.parse::<u16>() {
            let resolved = wspr_hash_table().lock().get(&(hash & 0x7fff)).cloned();
            if let Some(call) = resolved {
                spot.callsign = call;
                spot.message = if spot.grid.is_empty() {
                    format!("{} {}", spot.callsign, spot.power_dbm)
                } else {
                    format!("{} {} {}", spot.callsign, spot.grid, spot.power_dbm)
                };
            }
        }
    } else {
        let hash = wavecore::wspr::callsign_hash(&spot.callsign);
        let mut table = wspr_hash_table().lock();
        if table.get(&hash).map(String::as_str) != Some(spot.callsign.as_str()) {
            table.insert(hash, spot.callsign.clone());
            save_wspr_hashes(&table);
        }
    }
}

struct Wspr15Engine {
    buffer: Vec<f32>,
    buffer_start: u64,
    expected_start: u64,
    clock: SlotClock,
}

impl Wspr15Engine {
    fn new() -> Self {
        Self {
            buffer: Vec::new(),
            buffer_start: 0,
            expected_start: 0,
            clock: SlotClock::new(),
        }
    }

    fn push(&mut self, samples: &[f32], block_start: u64) -> Vec<BatchEvent> {
        if !self.buffer.is_empty() && block_start != self.expected_start {
            self.buffer.clear();
            self.buffer_start = block_start;
        }
        self.expected_start = block_start + samples.len() as u64;
        self.clock.observe(block_start, samples.len(), 900.0);
        if self.buffer.is_empty() {
            self.buffer_start = block_start;
        }
        self.buffer.extend_from_slice(samples);
        let mut out = Vec::new();
        let wall0 = self.clock.wall0;
        loop {
            let end_idx = ((self.clock.slot_end_unix - wall0) * AUDIO_RATE).round() as i64;
            let have_until = self.buffer_start as i64 + self.buffer.len() as i64;
            if end_idx > have_until {
                break;
            }
            let start_idx = end_idx - (900.0 * AUDIO_RATE) as i64;
            if start_idx >= self.buffer_start as i64 && end_idx > start_idx {
                let a = (start_idx - self.buffer_start as i64) as usize;
                let b = (end_idx - self.buffer_start as i64) as usize;
                if b <= self.buffer.len() {
                    let slot = &self.buffer[a..b];
                    let config = Wspr15Config::default();
                    for mut spot in wspr15::decode_wspr15(slot, AUDIO_RATE, &config) {
                        resolve_wspr_spot(&mut spot);
                        out.push(wspr15_event(&spot, start_idx as u64));
                    }
                }
            }
            self.clock.advance(900.0);
        }
        let keep = (905.0 * AUDIO_RATE) as usize;
        if self.buffer.len() > keep {
            let drop = self.buffer.len() - keep;
            self.buffer.drain(..drop);
            self.buffer_start += drop as u64;
        }
        out
    }
}

struct Jt9Engine {
    buffer: Vec<f32>,
    buffer_start: u64,
    expected_start: u64,
    clock: SlotClock,
    submode: u8,
}

impl Jt9Engine {
    fn new(options: &ProtocolOptions) -> Self {
        Self {
            buffer: Vec::new(),
            buffer_start: 0,
            expected_start: 0,
            clock: SlotClock::new(),
            submode: options.jt9_submode.min(7),
        }
    }

    fn push(&mut self, samples: &[f32], block_start: u64) -> Vec<BatchEvent> {
        if !self.buffer.is_empty() && block_start != self.expected_start {
            self.buffer.clear();
            self.buffer_start = block_start;
        }
        self.expected_start = block_start + samples.len() as u64;
        self.clock.observe(block_start, samples.len(), 60.0);
        if self.buffer.is_empty() {
            self.buffer_start = block_start;
        }
        self.buffer.extend_from_slice(samples);
        let mut out = Vec::new();
        let wall0 = self.clock.wall0;
        loop {
            let end_idx = ((self.clock.slot_end_unix - wall0) * AUDIO_RATE).round() as i64;
            let have_until = self.buffer_start as i64 + self.buffer.len() as i64;
            if end_idx > have_until {
                break;
            }
            let start_idx = end_idx - (60.0 * AUDIO_RATE) as i64;
            if start_idx >= self.buffer_start as i64 && end_idx > start_idx {
                let a = (start_idx - self.buffer_start as i64) as usize;
                let b = (end_idx - self.buffer_start as i64) as usize;
                if b <= self.buffer.len() {
                    let slot = &self.buffer[a..b];
                    let config = Jt9Config {
                        submode: self.submode,
                        ..Jt9Config::default()
                    };
                    let slot_start_unix = slot_start_unix(self.clock.slot_end_unix, 60.0);
                    for message in jt9::decode_jt9(slot, AUDIO_RATE, &config) {
                        out.push(jt9_event(&message, start_idx as u64, slot_start_unix));
                    }
                }
            }
            self.clock.advance(60.0);
        }
        let keep = (65.0 * AUDIO_RATE) as usize;
        if self.buffer.len() > keep {
            let drop = self.buffer.len() - keep;
            self.buffer.drain(..drop);
            self.buffer_start += drop as u64;
        }
        out
    }
}

struct WsprEngine {
    buffer: Vec<f32>,
    buffer_start: u64,
    expected_start: u64,
    clock: SlotClock,
}

impl WsprEngine {
    fn new() -> Self {
        Self {
            buffer: Vec::new(),
            buffer_start: 0,
            expected_start: 0,
            clock: SlotClock::new(),
        }
    }

    fn push(&mut self, samples: &[f32], block_start: u64) -> Vec<BatchEvent> {
        if !self.buffer.is_empty() && block_start != self.expected_start {
            self.buffer.clear();
            self.buffer_start = block_start;
        }
        self.expected_start = block_start + samples.len() as u64;
        self.clock.observe(block_start, samples.len(), 120.0);
        if self.buffer.is_empty() {
            self.buffer_start = block_start;
        }
        self.buffer.extend_from_slice(samples);
        let mut out = Vec::new();
        let wall0 = self.clock.wall0;
        loop {
            let end_idx = ((self.clock.slot_end_unix - wall0) * AUDIO_RATE).round() as i64;
            let have_until = self.buffer_start as i64 + self.buffer.len() as i64;
            if end_idx > have_until {
                break;
            }
            let start_idx = end_idx - (120.0 * AUDIO_RATE) as i64;
            if start_idx >= self.buffer_start as i64 && end_idx > start_idx {
                let a = (start_idx - self.buffer_start as i64) as usize;
                let b = (end_idx - self.buffer_start as i64) as usize;
                if b <= self.buffer.len() {
                    let slot = &self.buffer[a..b];
                    let config = wspr::WsprConfig::default();
                    let slot_start_unix = slot_start_unix(self.clock.slot_end_unix, 120.0);
                    for mut spot in wspr::decode_wspr(slot, AUDIO_RATE, &config) {
                        resolve_wspr_spot(&mut spot);
                        out.push(wspr_event(&spot, start_idx as u64, slot_start_unix));
                    }
                }
            }
            self.clock.advance(120.0);
        }
        let keep = (125.0 * AUDIO_RATE) as usize;
        if self.buffer.len() > keep {
            let drop = self.buffer.len() - keep;
            self.buffer.drain(..drop);
            self.buffer_start += drop as u64;
        }
        out
    }
}

struct HellEngine {
    decoder: HellDecoder,
    origin: Option<u64>,
    label: &'static str,
}

impl HellEngine {
    fn new(mode: DecodeMode) -> Self {
        let config = match mode {
            DecodeMode::HellSlow => HellConfig {
                column_rate_hz: 2.1875,
                ..HellConfig::default()
            },
            DecodeMode::HellX5 => HellConfig {
                column_rate_hz: 87.5,
                ..HellConfig::default()
            },
            DecodeMode::HellX9 => HellConfig {
                column_rate_hz: 157.5,
                ..HellConfig::default()
            },
            DecodeMode::Fskh245 => HellConfig {
                column_rate_hz: 17.5,
                fm_bandwidth_hz: Some(122.5),
                ..HellConfig::default()
            },
            DecodeMode::Fskh105 => HellConfig {
                column_rate_hz: 17.5,
                fm_bandwidth_hz: Some(55.0),
                ..HellConfig::default()
            },
            DecodeMode::Hell80 => HellConfig {
                column_rate_hz: 35.0,
                fm_bandwidth_hz: Some(300.0),
                ..HellConfig::default()
            },
            _ => HellConfig::default(),
        };
        let label = match mode {
            DecodeMode::HellSlow => "Slow Hell",
            DecodeMode::HellX5 => "Feld-Hell X5",
            DecodeMode::HellX9 => "Feld-Hell X9",
            DecodeMode::Fskh245 => "FSK-Hell 245",
            DecodeMode::Fskh105 => "FSK-Hell 105",
            DecodeMode::Hell80 => "HELL80",
            _ => "Feld-Hell",
        };
        Self {
            decoder: HellDecoder::new(AUDIO_RATE, &config),
            origin: None,
            label,
        }
    }

    fn push(&mut self, samples: &[f32], block_start: u64) -> Vec<BatchEvent> {
        let origin = *self.origin.get_or_insert(block_start);
        let label = self.label;
        self.decoder
            .push(samples)
            .into_iter()
            .map(|image| hell_event(image, origin, label))
            .collect()
    }

    fn flush(&mut self, origin_sample: u64) -> Vec<BatchEvent> {
        let label = self.label;
        self.decoder
            .flush()
            .into_iter()
            .map(|image| hell_event(image, origin_sample, label))
            .collect()
    }
}

fn apt_event(image: AptImage, origin_sample: u64) -> BatchEvent {
    let summary = format!("NOAA APT {}×{} strip", image.width, image.height);
    let sample_len = image.gray.len().min(4096);
    let raw = image.gray[..sample_len].to_vec();
    let fp = fingerprint(&["apt"], &raw);
    BatchEvent {
        start_sample: at_sample(origin_sample, image.time_s),
        lead_s: 0.1,
        duration_s: 32.0,
        source: String::new(),
        dest: "APT".to_owned(),
        frame_type: "APT".to_owned(),
        summary: summary.clone(),
        payload: summary,
        raw,
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Apt(image),
        fingerprint: fp,
        dedupe_s: 5.0,
        snr_db: None,
        spot: None,
    }
}

struct AptEngine {
    decoder: AptDecoder,
    origin: Option<u64>,
}

impl AptEngine {
    fn new() -> Self {
        Self {
            decoder: AptDecoder::new(AUDIO_RATE, &AptConfig::default()),
            origin: None,
        }
    }

    fn push(&mut self, samples: &[f32], block_start: u64) -> Vec<BatchEvent> {
        let origin = *self.origin.get_or_insert(block_start);
        self.decoder
            .push(samples)
            .into_iter()
            .map(|image| apt_event(image, origin))
            .collect()
    }

    fn flush(&mut self, origin_sample: u64) -> Vec<BatchEvent> {
        self.decoder
            .flush()
            .into_iter()
            .map(|image| apt_event(image, origin_sample))
            .collect()
    }
}

fn wefax_event(image: WeFaxImage, origin_sample: u64) -> BatchEvent {
    let summary = format!("WEFAX {}×{} strip", image.width, image.height);
    let sample_len = image.gray.len().min(4096);
    let raw = image.gray[..sample_len].to_vec();
    let fp = fingerprint(&["wefax"], &raw);
    BatchEvent {
        start_sample: at_sample(origin_sample, image.time_s),
        lead_s: 0.1,
        duration_s: 32.0,
        source: String::new(),
        dest: "WEFAX".to_owned(),
        frame_type: "WEFAX".to_owned(),
        summary: summary.clone(),
        payload: summary,
        raw,
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::WeFax(image),
        fingerprint: fp,
        dedupe_s: 5.0,
        snr_db: None,
        spot: None,
    }
}

struct WeFaxEngine {
    decoder: WeFaxDecoder,
    origin: Option<u64>,
}

impl WeFaxEngine {
    fn new(config: &WeFaxConfig) -> Self {
        Self {
            decoder: WeFaxDecoder::new(AUDIO_RATE, config),
            origin: None,
        }
    }

    fn push(&mut self, samples: &[f32], block_start: u64) -> Vec<BatchEvent> {
        let origin = *self.origin.get_or_insert(block_start);
        self.decoder
            .push(samples)
            .into_iter()
            .map(|image| wefax_event(image, origin))
            .collect()
    }

    fn flush(&mut self, origin_sample: u64) -> Vec<BatchEvent> {
        self.decoder
            .flush()
            .into_iter()
            .map(|image| wefax_event(image, origin_sample))
            .collect()
    }
}

fn sstv_event(image: SstvImage, origin_sample: u64) -> BatchEvent {
    let start_sample = at_sample(origin_sample, image.time_s);
    let vis_s = 1.8;
    let recorded_groups = image.diagnostics.line_quality.len();
    let body_s = if image.complete {
        image.mode.image_duration_ms() / 1000.0
    } else {
        recorded_groups as f64 * image.mode.line_duration_ms() / 1000.0
    };
    let callsign = image
        .callsign
        .as_deref()
        .map(|call| format!(" · {call}"))
        .unwrap_or_default();
    let offset = if image.diagnostics.frequency_offset_hz.abs() > 2.0 {
        format!(" · offset {:+.0} Hz", image.diagnostics.frequency_offset_hz)
    } else {
        String::new()
    };
    let summary = format!(
        "{} {}×{} image{}{callsign}{offset}",
        image.mode.name(),
        image.width,
        image.height,
        if image.complete { "" } else { " (partial)" },
    );
    let sample_len = image.rgb.len().min(4096);
    let raw = image.rgb[..sample_len].to_vec();
    let fp = fingerprint(&["sstv", image.mode.name()], &image.rgb);
    let frame_type = image.mode.name().to_uppercase();
    BatchEvent {
        start_sample,
        lead_s: 0.1,
        duration_s: (body_s + vis_s).max(0.5),
        source: String::new(),
        dest: "SSTV".to_owned(),
        frame_type,
        summary: summary.clone(),
        payload: summary,
        raw,
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Sstv(image),
        fingerprint: fp,
        dedupe_s: 30.0,
        snr_db: None,
        spot: None,
    }
}

fn dsc_event(msg: &DscMessage, start_sample: u64) -> BatchEvent {
    let raw: Vec<u8> = msg.info.clone();
    BatchEvent {
        start_sample: at_sample(start_sample, msg.time_s),
        lead_s: 0.1,
        duration_s: 1.5,
        source: msg.self_id.clone(),
        dest: msg.address.clone(),
        frame_type: format!("DSC {}", msg.format_code),
        summary: msg.summary.clone(),
        payload: msg.summary.clone(),
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "DSC".to_owned(),
            fields: msg.fields.clone(),
            position: msg.position,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(
            &[
                "dsc",
                &msg.format_code.to_string(),
                &msg.address,
                &msg.self_id,
                msg.distress_mmsi.as_deref().unwrap_or(""),
            ],
            &raw,
        ),
        dedupe_s: 2.0,
        snr_db: None,
        spot: None,
    }
}

fn mpt1327_event(msg: &Mpt1327Message, start_sample: u64) -> BatchEvent {
    let raw = msg.word.to_be_bytes().to_vec();
    let mut fields = msg.fields.clone();
    fields.push(("Word".to_owned(), format!("0x{:016X}", msg.word)));
    if msg.corrected {
        fields.push(("BCH".to_owned(), "1 bit corrected".to_owned()));
    }
    let source = msg.ident1.map(|id| id.to_string()).unwrap_or_else(|| {
        msg.system
            .map(|s| format!("SYS {s:04X}"))
            .unwrap_or_default()
    });
    let dest = msg.ident2.map(|id| id.to_string()).unwrap_or_default();
    BatchEvent {
        start_sample: at_sample(start_sample, msg.time_s),
        lead_s: 0.02,
        duration_s: 0.12,
        source,
        dest,
        frame_type: msg.kind.clone(),
        summary: msg.summary.clone(),
        payload: msg.summary.clone(),
        raw: raw.clone(),
        corrected: msg.corrected,
        flips: usize::from(msg.corrected),
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "MPT1327".to_owned(),
            fields,
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["mpt1327", &msg.kind], &raw),
        // Control channels repeat idle/system words constantly; collapse
        // identical codewords within a few seconds.
        dedupe_s: 4.0,
        snr_db: None,
        spot: None,
    }
}

fn mdc1200_event(msg: &Mdc1200Message, start_sample: u64) -> BatchEvent {
    let raw = msg.data.to_vec();
    BatchEvent {
        start_sample: at_sample(start_sample, msg.time_s),
        lead_s: 0.05,
        duration_s: 0.2,
        source: msg.unit_id.to_string(),
        dest: "MDC-1200".to_owned(),
        frame_type: format!("OP 0x{:02X}", msg.opcode),
        summary: msg.summary.clone(),
        payload: msg.summary.clone(),
        raw: raw.clone(),
        corrected: msg.corrected,
        flips: usize::from(msg.corrected),
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "MDC-1200".to_owned(),
            fields: msg.fields.clone(),
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(
            &[
                "mdc1200",
                &msg.opcode.to_string(),
                &msg.arg.to_string(),
                &msg.unit_id.to_string(),
            ],
            &raw,
        ),
        // PTT-ID bursts repeat several times per transmission.
        dedupe_s: 1.5,
        snr_db: None,
        spot: None,
    }
}

fn navtex_event(msg: &NavtexMessage, origin_sample: u64) -> BatchEvent {
    let raw = msg.raw.as_bytes().to_vec();
    let first_line = msg.text.lines().next().unwrap_or("").trim();
    let summary = if first_line.is_empty() {
        msg.summary()
    } else {
        format!("{} · {}", msg.summary(), first_line)
    };
    let fields = vec![
        ("Station (B1)".to_owned(), msg.station.to_string()),
        (
            "Subject (B2)".to_owned(),
            format!("{} ({})", msg.subject, msg.subject_name()),
        ),
        ("Serial (B3B4)".to_owned(), msg.serial.clone()),
        ("Text".to_owned(), msg.text.clone()),
    ];
    BatchEvent {
        start_sample: at_sample(origin_sample, msg.time_s),
        lead_s: 0.5,
        duration_s: 5.0,
        source: msg.station.to_string(),
        dest: "NAVTEX".to_owned(),
        frame_type: format!("B2 {}", msg.subject),
        summary,
        payload: msg.text.clone(),
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "NAVTEX".to_owned(),
            fields,
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["navtex", &msg.raw], &raw),
        dedupe_s: 5.0,
        snr_db: None,
        spot: None,
    }
}

fn sitor_event(line: &SitorText, origin_sample: u64) -> BatchEvent {
    let raw = line.text.as_bytes().to_vec();
    let fields = vec![
        ("Mode".to_owned(), "SITOR-B / AMTOR-B".to_owned()),
        ("Baud".to_owned(), "100".to_owned()),
        ("Shift".to_owned(), "170 Hz".to_owned()),
        ("Frequency".to_owned(), "1000 Hz centre".to_owned()),
    ];
    BatchEvent {
        start_sample: at_sample(origin_sample, line.time_s),
        lead_s: 0.2,
        duration_s: (1.0 + line.text.len() as f64 * 0.07).min(12.0),
        source: String::new(),
        dest: "SITOR-B".to_owned(),
        frame_type: "SITOR-B".to_owned(),
        summary: line.text.clone(),
        payload: line.text.clone(),
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "SITOR-B".to_owned(),
            fields,
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&["sitorb", &line.text], &raw),
        dedupe_s: 1.0,
        snr_db: None,
        spot: None,
    }
}

fn amtor_arq_event(event: &AmtorArqEvent, origin_sample: u64) -> BatchEvent {
    let label = if let Some(control) = event.control {
        format!("AMTOR-ARQ: {control}")
    } else if !event.text.is_empty() {
        format!("AMTOR-ARQ: {}", event.text)
    } else {
        "AMTOR-ARQ".to_owned()
    };
    let mut fields = vec![
        ("Mode".to_owned(), "AMTOR / SITOR-A ARQ".to_owned()),
        ("Baud".to_owned(), "100".to_owned()),
        ("Shift".to_owned(), "170 Hz".to_owned()),
        ("Frequency".to_owned(), "1000 Hz centre".to_owned()),
    ];
    if let Some(control) = event.control {
        fields.push(("Control".to_owned(), control.to_owned()));
    }
    if !event.text.is_empty() {
        fields.push(("Text".to_owned(), event.text.clone()));
    }
    let mut raw = event.text.as_bytes().to_vec();
    if let Some(control) = event.control {
        raw.extend_from_slice(control.as_bytes());
    }
    BatchEvent {
        start_sample: at_sample(origin_sample, event.time_s),
        lead_s: 0.2,
        duration_s: 0.45,
        source: String::new(),
        dest: "AMTOR-ARQ".to_owned(),
        frame_type: "AMTOR-ARQ".to_owned(),
        summary: label,
        payload: event.text.clone(),
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: "AMTOR-ARQ".to_owned(),
            fields,
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(
            &["amtor-arq", event.control.unwrap_or(""), &event.text],
            &raw,
        ),
        dedupe_s: 0.3,
        snr_db: None,
        spot: None,
    }
}

fn fsk441_event(msg: &Fsk441Message, origin_sample: u64) -> BatchEvent {
    text_event(
        "FSK441",
        "FSK441",
        origin_sample,
        msg.time_s,
        msg.text.clone(),
        vec![
            ("Mode".to_owned(), "FSK441".to_owned()),
            ("Baud".to_owned(), "441".to_owned()),
            ("Tones".to_owned(), "882/1323/1764/2205 Hz".to_owned()),
            (
                "Frequency offset".to_owned(),
                format!("{:+.1} Hz", msg.df_hz),
            ),
            ("CCF ratio".to_owned(), format!("{:.1}", msg.ccf_ratio)),
        ],
    )
}

fn ifkp_event(msg: &IfkpMessage, origin_sample: u64) -> BatchEvent {
    text_event(
        "IFKP",
        "IFKP",
        origin_sample,
        msg.time_s,
        msg.text.clone(),
        vec![
            ("Mode".to_owned(), "IFKP.V1".to_owned()),
            ("Baud".to_owned(), "3.90625".to_owned()),
            ("Bandwidth".to_owned(), "386 Hz".to_owned()),
        ],
    )
}

fn ifkp_image_event(image: &IfkpImage, origin_sample: u64) -> BatchEvent {
    let kind = if image.color { "colour" } else { "greyscale" };
    let status = if image.complete {
        "complete".to_owned()
    } else {
        format!("preview {}/{} rows", image.rows_done, image.height)
    };
    let summary = format!(
        "IFKP image{} '{}' {}x{} {kind} ({status})",
        if image.complete { "" } else { " preview" },
        image.mode,
        image.width,
        image.height
    );
    let mut raw = vec![image.mode as u8];
    raw.extend_from_slice(&(image.width as u32).to_le_bytes());
    raw.extend_from_slice(&(image.height as u32).to_le_bytes());
    raw.push(u8::from(image.color));
    raw.push(u8::from(image.complete));
    raw.extend_from_slice(&(image.rows_done as u32).to_le_bytes());
    let mut event = text_event(
        "IFKP",
        "IFKP-IMG",
        origin_sample,
        image.time_s,
        summary,
        vec![
            ("Mode".to_owned(), format!("pic%{}", image.mode)),
            (
                "Size".to_owned(),
                format!("{} x {}", image.width, image.height),
            ),
            ("Image type".to_owned(), kind.to_owned()),
            (
                "Status".to_owned(),
                if image.complete {
                    "complete"
                } else {
                    "live preview"
                }
                .to_owned(),
            ),
            (
                "Rows".to_owned(),
                format!("{}/{}", image.rows_done, image.height),
            ),
            ("Pixels".to_owned(), image.rgb.len().to_string()),
        ],
    );
    event.raw = raw;
    event.fingerprint = fingerprint(&["ifkpimg", &format!("{}", image.mode)], &image.rgb);
    event.dedupe_s = 0.1;
    event.protocol = ProtocolRecord::IfkpImage(image.clone());
    event
}

fn fsq_image_event(image: &FsqImage, origin_sample: u64) -> BatchEvent {
    let kind = if image.color { "colour" } else { "greyscale" };
    let status = if image.complete {
        "complete".to_owned()
    } else {
        format!("preview {}/{} rows", image.rows_done, image.height)
    };
    let summary = format!(
        "FSQ image{} '{}' {}x{} {kind} ({status})",
        if image.complete { "" } else { " preview" },
        image.mode,
        image.width,
        image.height
    );
    let mut raw = vec![image.mode as u8];
    raw.extend_from_slice(&(image.width as u32).to_le_bytes());
    raw.extend_from_slice(&(image.height as u32).to_le_bytes());
    raw.push(u8::from(image.color));
    raw.push(u8::from(image.complete));
    raw.extend_from_slice(&(image.rows_done as u32).to_le_bytes());
    let mut event = text_event(
        "FSQ",
        "FSQ-IMG",
        origin_sample,
        image.time_s,
        summary,
        vec![
            ("Mode".to_owned(), format!("pic%{}", image.mode)),
            (
                "Size".to_owned(),
                format!("{} x {}", image.width, image.height),
            ),
            ("Image type".to_owned(), kind.to_owned()),
            (
                "Status".to_owned(),
                if image.complete {
                    "complete"
                } else {
                    "live preview"
                }
                .to_owned(),
            ),
            (
                "Rows".to_owned(),
                format!("{}/{}", image.rows_done, image.height),
            ),
            ("Pixels".to_owned(), image.rgb.len().to_string()),
        ],
    );
    event.raw = raw;
    event.fingerprint = fingerprint(&["fsqimg", &format!("{}", image.mode)], &image.rgb);
    event.dedupe_s = 0.1;
    event.protocol = ProtocolRecord::FsqImage(image.clone());
    event
}

fn fmt_event(msg: &FmtMeasurement, origin_sample: u64) -> BatchEvent {
    text_event(
        "FMT",
        "FMT",
        origin_sample,
        msg.time_s,
        format!(
            "{:.4} Hz ({:+.4} Hz, {:+.2} ppm)",
            msg.measured_hz, msg.offset_hz, msg.ppm
        ),
        vec![
            ("Expected".to_owned(), format!("{:.3} Hz", msg.expected_hz)),
            ("Measured".to_owned(), format!("{:.4} Hz", msg.measured_hz)),
            ("Offset".to_owned(), format!("{:+.4} Hz", msg.offset_hz)),
            ("Error".to_owned(), format!("{:+.2} ppm", msg.ppm)),
            ("Coherence".to_owned(), format!("{:.3}", msg.coherence)),
        ],
    )
}

fn text_event(
    protocol: &str,
    frame_type: &str,
    origin_sample: u64,
    time_s: f64,
    text: String,
    mut fields: Vec<(String, String)>,
) -> BatchEvent {
    fields.insert(0, ("Text".to_owned(), text.clone()));
    let raw = text.as_bytes().to_vec();
    BatchEvent {
        start_sample: at_sample(origin_sample, time_s),
        lead_s: 0.2,
        duration_s: (1.0 + text.len() as f64 * 0.04).min(8.0),
        source: String::new(),
        dest: String::new(),
        frame_type: frame_type.to_owned(),
        summary: text.clone(),
        payload: text.clone(),
        raw: raw.clone(),
        corrected: false,
        flips: 0,
        protocol: ProtocolRecord::Generic(GenericProtocol {
            protocol: protocol.to_owned(),
            fields,
            position: None,
            dab_services: Vec::new(),
        }),
        fingerprint: fingerprint(&[protocol, &text], &raw),
        dedupe_s: 0.5,
        snr_db: None,
        spot: None,
    }
}

/// Fingerprint for collapsing repeated digital-voice bursts.  Mirrors the
/// previous `"dv"` + `"mode|category|source|dest|..."` string hash without
/// formatting intermediate strings for every frame.
fn dv_repeat_fingerprint(frame: &DvFrame, source: &str, dest: &str) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    "dv".hash(&mut hasher);
    frame.mode.as_str().hash(&mut hasher);
    frame
        .frame_type
        .split_whitespace()
        .next()
        .unwrap_or("DV")
        .hash(&mut hasher);
    source.hash(&mut hasher);
    dest.hash(&mut hasher);
    frame.metadata.talkgroup.hash(&mut hasher);
    frame.metadata.color_code.hash(&mut hasher);
    frame.metadata.slot.hash(&mut hasher);
    frame.metadata.nac.hash(&mut hasher);
    frame
        .metadata
        .source_alias
        .as_deref()
        .unwrap_or("")
        .hash(&mut hasher);
    hasher.finish()
}

fn dv_event(frame: &DvFrame, start_sample: u64) -> BatchEvent {
    let meta = &frame.metadata;
    let source = meta
        .source
        .clone()
        .or_else(|| meta.source_id.map(|id| id.to_string()))
        .or_else(|| meta.source_alias.clone())
        .unwrap_or_default();
    let dest = meta
        .destination
        .clone()
        .or_else(|| meta.destination_id.map(|id| id.to_string()))
        .or_else(|| meta.talkgroup.map(|tg| format!("TG {tg}")))
        .unwrap_or_default();

    // Build the summary in one string instead of allocating a String per
    // detail and joining them; voice frames produce many events per window.
    let mut summary = String::new();
    let mut any_detail = false;
    macro_rules! detail {
        ($($arg:tt)*) => {{
            if any_detail {
                summary.push_str(" · ");
            }
            use std::fmt::Write as _;
            let _ = write!(summary, $($arg)*);
            any_detail = true;
        }};
    }
    if let Some(alias) = &meta.source_alias {
        detail!("alias {}", alias);
    }
    if let Some(tg) = meta.talkgroup {
        detail!("TG {}", tg);
    }
    if let Some(cc) = meta.color_code {
        detail!("CC{}", cc);
    }
    if let Some(slot) = meta.slot {
        detail!("TS{}", slot);
    }
    if let Some(nac) = meta.nac {
        detail!("NAC 0x{:03X}", nac);
    }
    if let Some(ran) = meta.ran {
        detail!("RAN {}", ran);
    }
    if let Some(dg) = meta.dg_id {
        detail!("DG-ID {}", dg);
    }
    if meta.encrypted == Some(true) {
        detail!("ENCRYPTED");
    }
    if meta.emergency == Some(true) {
        detail!("EMERGENCY");
    }
    if let Some(text) = &meta.text_message {
        detail!("{}", text);
    }
    if let Some(freq) = meta.frequency_hz {
        detail!("{:.4} MHz", freq as f64 / 1e6);
    }
    let summary = if any_detail {
        summary
    } else {
        frame.frame_type.clone()
    };
    let duration_s = (frame.payload.len() as f64 * 8.0 / 4800.0 + 0.15).max(0.35);
    // Voice bursts repeat every 20–30 ms.  Collapse on the protocol, coarse
    // frame category and addressing, deliberately ignoring the coded voice
    // payload, so a call yields about one feed row per second.  A new talker,
    // talkgroup, slot or grant changes the key and is reported immediately.
    // Hash the fields directly rather than building a formatted key string.
    let fingerprint = dv_repeat_fingerprint(frame, &source, &dest);
    BatchEvent {
        start_sample: at_sample(start_sample, frame.time_s),
        lead_s: 0.05,
        duration_s,
        source,
        dest,
        frame_type: frame.frame_type.clone(),
        summary,
        payload: String::new(),
        raw: frame.payload.clone(),
        corrected: frame.corrected_errors > 0,
        flips: frame.corrected_errors,
        protocol: ProtocolRecord::Dv(frame.clone()),
        fingerprint,
        dedupe_s: DV_REPEAT_S,
        snr_db: None,
        spot: None,
    }
}

fn build_batch_packet(
    event: BatchEvent,
    id: u64,
    mode: DecodeMode,
    center_hz: f64,
    offset_hz: f64,
    channel_id: u32,
) -> DecodedPacket {
    let lead = (event.lead_s * AUDIO_RATE) as u64;
    let audio_start = event.start_sample.saturating_sub(lead);
    let audio_len = (lead as f64 + event.duration_s * AUDIO_RATE) as u64;
    let aprs = AprsPacket {
        kind: crate::aprs::AprsKind::Raw,
        source: event.source.clone(),
        dest: event.dest.clone(),
        payload: event.payload.clone(),
        raw_info: event.raw.clone(),
        summary: event.summary.clone(),
        ..Default::default()
    };
    DecodedPacket {
        id,
        received_at: chrono::Local::now().format("%H:%M:%S%.3f").to_string(),
        received_utc: utc_timestamp_now(),
        stream_time_s: event.start_sample as f64 / AUDIO_RATE,
        audio_start,
        audio_len,
        source: event.source,
        dest: event.dest,
        digipeaters: Vec::new(),
        payload: event.payload,
        aprs,
        is_aprs: false,
        frame_type: event.frame_type,
        control: 0,
        pid: None,
        ns: None,
        nr: None,
        poll_final: false,
        raw: event.raw,
        corrected: event.corrected,
        flips: event.flips,
        hypothesis: "batch".to_owned(),
        mean_confidence: 0.0,
        min_confidence: 0.0,
        channel_id,
        snr_db: None,
        spot: event.spot,
        replay_valid: true,
        mode,
        protocol: event.protocol,
        center_hz,
        channel_offset_hz: offset_hz,
    }
}

/// Metadata needed to rebuild a packet from its raw AX.25 bytes (used when
/// restoring the session feed).
#[derive(Clone)]
pub struct PacketParts {
    pub id: u64,
    pub received_at: String,
    pub received_utc: String,
    pub stream_time_s: f64,
    pub audio_start: u64,
    pub audio_len: u64,
    pub corrected: bool,
    pub flips: usize,
    pub hypothesis: String,
    pub mean_confidence: f32,
    pub min_confidence: f32,
    pub channel_id: u32,
    pub snr_db: Option<f32>,
    /// False for packets restored from a previous session: the audio is gone.
    pub replay_valid: bool,
    pub mode: DecodeMode,
    pub center_hz: f64,
    pub channel_offset_hz: f64,
}

/// Build a full packet record (APRS or raw AX.25) from a parsed frame.
pub fn packet_from_ax25(ax: &Ax25Frame, raw: Vec<u8>, parts: PacketParts) -> DecodedPacket {
    let digipeaters = ax
        .digipeaters
        .iter()
        .map(|d| (d.display(), d.c_bit))
        .collect();
    let payload = String::from_utf8_lossy(&ax.info).into_owned();
    let link = link_info(ax);
    let is_aprs = ax.is_ui()
        && ax.pid == Some(0xF0)
        && ax.info.first().is_some_and(|b| is_aprs_data_type(*b));
    let aprs = if is_aprs {
        parse_ax25(ax)
    } else {
        raw_ax25_record(ax, &link)
    };
    DecodedPacket {
        id: parts.id,
        received_at: parts.received_at,
        received_utc: parts.received_utc,
        stream_time_s: parts.stream_time_s,
        audio_start: parts.audio_start,
        audio_len: parts.audio_len,
        source: ax.src.display(),
        dest: ax.dest.display(),
        digipeaters,
        payload,
        aprs,
        is_aprs,
        frame_type: link.frame_type,
        control: ax.control,
        pid: ax.pid,
        ns: link.ns,
        nr: link.nr,
        poll_final: link.poll_final,
        raw,
        corrected: parts.corrected,
        flips: parts.flips,
        hypothesis: parts.hypothesis,
        mean_confidence: parts.mean_confidence,
        min_confidence: parts.min_confidence,
        channel_id: parts.channel_id,
        snr_db: parts.snr_db,
        spot: None,
        replay_valid: parts.replay_valid,
        mode: parts.mode,
        protocol: ProtocolRecord::Ax25,
        center_hz: parts.center_hz,
        channel_offset_hz: parts.channel_offset_hz,
    }
}

/// Decoded link-layer fields used by the packet-network view.
struct LinkInfo {
    frame_type: String,
    ns: Option<u8>,
    nr: Option<u8>,
    poll_final: bool,
}

fn link_info(ax: &Ax25Frame) -> LinkInfo {
    let control = ax.control;
    let poll_final = control & 0x10 != 0;
    match ax.kind() {
        FrameKind::Information => LinkInfo {
            frame_type: "I".to_owned(),
            ns: Some((control >> 1) & 0x07),
            nr: Some((control >> 5) & 0x07),
            poll_final,
        },
        FrameKind::Supervisory => {
            let label = match control & 0x0F {
                0x01 => "RR",
                0x05 => "RNR",
                0x09 => "REJ",
                0x0D => "SREJ",
                _ => "S",
            };
            LinkInfo {
                frame_type: label.to_owned(),
                ns: None,
                nr: Some((control >> 5) & 0x07),
                poll_final,
            }
        }
        FrameKind::Unnumbered => {
            let label = match control & 0xEF {
                0x03 => "UI",
                0x2F => "SABM",
                0x43 => "DISC",
                0x63 => "UA",
                0x0F => "DM",
                0x87 => "FRMR",
                0xAF => "XID",
                0xE3 => "TEST",
                _ => "U",
            };
            LinkInfo {
                frame_type: label.to_owned(),
                ns: None,
                nr: None,
                poll_final,
            }
        }
    }
}

fn is_aprs_data_type(b: u8) -> bool {
    matches!(
        b,
        b'!' | b'='
            | b'/'
            | b'@'
            | b'\''
            | b'`'
            | b'_'
            | b';'
            | b')'
            | b':'
            | b'>'
            | b'T'
            | b'#'
            | b'*'
            | b'$'
            | b'['
            | b']'
            | b'{'
            | b'}'
            | b'?'
    )
}

fn raw_ax25_record(ax: &Ax25Frame, link: &LinkInfo) -> AprsPacket {
    let text = printable_payload(&ax.info);
    let n = ax.info.len();
    let mut summary = format!(
        "{}>{} {} {}B",
        ax.src.display(),
        ax.dest.display(),
        link.frame_type,
        n
    );
    if let (Some(ns), Some(nr)) = (link.ns, link.nr) {
        summary.push_str(&format!(" N(S){ns} N(R){nr}"));
    }
    if let Some(pid) = ax.pid {
        summary.push_str(&format!(" pid 0x{pid:02X}"));
    }
    if !text.is_empty() {
        summary.push_str(": ");
        summary.push_str(text.lines().next().unwrap_or(""));
    }
    AprsPacket {
        kind: crate::aprs::AprsKind::Raw,
        source: ax.src.display(),
        dest: ax.dest.display(),
        path: ax
            .digipeaters
            .iter()
            .map(|d| crate::aprs::AprsDigi {
                call: d.display(),
                used: d.c_bit,
            })
            .collect(),
        payload: String::from_utf8_lossy(&ax.info).into_owned(),
        raw_info: ax.info.clone(),
        summary,
        ..Default::default()
    }
}

/// Printable representation of a packet payload, or a short hex preview.
pub fn printable_payload(info: &[u8]) -> String {
    if info.is_empty() {
        return String::new();
    }
    let printable = info
        .iter()
        .filter(|b| matches!(**b, 0x09 | 0x0A | 0x0D | 0x20..=0x7E))
        .count();
    if printable * 10 >= info.len() * 9 {
        info.iter()
            .map(|&b| match b {
                0x09 => ' ',
                0x0A | 0x0D => ' ',
                0x20..=0x7E => b as char,
                _ => '.',
            })
            .collect::<String>()
            .trim()
            .to_owned()
    } else {
        let mut s = String::new();
        for (i, b) in info.iter().take(24).enumerate() {
            if i > 0 {
                s.push(' ');
            }
            s.push_str(&format!("{b:02X}"));
        }
        if info.len() > 24 {
            s.push_str(" …");
        }
        s
    }
}

/// Fixed-width hex + ASCII dump.  Missing bytes in the last row are padded so
/// the ASCII column never shifts.
pub fn hex_dump(bytes: &[u8]) -> String {
    let mut text = String::new();
    for (i, chunk) in bytes.chunks(16).enumerate() {
        text.push_str(&format!("{:04X}  ", i * 16));
        for j in 0..16 {
            if let Some(b) = chunk.get(j) {
                text.push_str(&format!("{b:02X} "));
            } else {
                text.push_str("   ");
            }
            if j == 7 {
                text.push(' ');
            }
        }
        text.push_str(" |");
        for j in 0..16 {
            match chunk.get(j) {
                Some(b) if (0x20..0x7f).contains(b) => text.push(*b as char),
                Some(_) => text.push('.'),
                None => text.push(' '),
            }
        }
        text.push_str("|\n");
    }
    text
}

pub fn pid_label(pid: Option<u8>) -> &'static str {
    match pid {
        Some(0xF0) => "no layer 3",
        Some(0xCF) => "NET/ROM",
        Some(0xCC) => "IPv4",
        Some(0xCD) => "ARP",
        Some(0xCE) => "FlexNet",
        Some(0x08) => "Segmentation",
        Some(0x01) => "AX.25 layer 3",
        Some(_) => "other",
        None => "—",
    }
}

/// Header of the packet-feed CSV export.
pub const FEED_CSV_HEADER: &str = "id,time,utc,stream_time_s,channel,protocol,source,dest,path,frame_type,summary,payload,snr_db,corrected,flips,frequency_hz";

fn csv_field(value: &str) -> String {
    if value.contains([',', '"', '\n', '\r']) {
        format!("\"{}\"", value.replace('"', "\"\""))
    } else {
        value.to_string()
    }
}

/// Render the given packets as CSV, one row per packet.  Fields containing a
/// comma, quote or newline are quoted, so free-text payloads and summaries
/// survive a spreadsheet import.
pub fn feed_csv(packets: &[&DecodedPacket]) -> String {
    let mut out = String::with_capacity(FEED_CSV_HEADER.len() + packets.len() * 96);
    out.push_str(FEED_CSV_HEADER);
    out.push('\n');
    for packet in packets {
        let fields = [
            packet.id.to_string(),
            packet.received_at.clone(),
            packet.received_utc.clone(),
            format!("{:.3}", packet.stream_time_s),
            packet.channel_id.to_string(),
            packet.protocol.name().to_string(),
            packet.source.clone(),
            packet.dest.clone(),
            if packet.protocol.is_ax25() {
                packet.path_text()
            } else {
                String::new()
            },
            packet.frame_type.clone(),
            packet.aprs.summary.clone(),
            packet.payload.clone(),
            packet
                .snr_db
                .map(|snr| format!("{snr:.1}"))
                .unwrap_or_default(),
            packet.corrected.to_string(),
            packet.flips.to_string(),
            format!("{:.0}", packet.frequency_hz()),
        ];
        out.push_str(
            &fields
                .iter()
                .map(|field| csv_field(field))
                .collect::<Vec<_>>()
                .join(","),
        );
        out.push('\n');
    }
    out
}

/// Serialize the shown packets as a pretty-printed JSON array with common
/// feed fields, APRS details and DV metadata.
pub fn feed_json(packets: &[&DecodedPacket]) -> String {
    let items: Vec<serde_json::Value> = packets.iter().map(|packet| packet_json(packet)).collect();
    serde_json::to_string_pretty(&items).unwrap_or_else(|_| "[]".into())
}

pub fn packet_json(packet: &DecodedPacket) -> serde_json::Value {
    use serde_json::{Value, json};
    let mut obj = serde_json::Map::new();
    obj.insert("id".into(), json!(packet.id));
    obj.insert("received_at".into(), json!(packet.received_at));
    obj.insert("received_utc".into(), json!(packet.received_utc));
    obj.insert("stream_time_s".into(), json!(packet.stream_time_s));
    obj.insert("channel_id".into(), json!(packet.channel_id));
    obj.insert("protocol".into(), json!(packet.protocol.name()));
    obj.insert("mode".into(), json!(format!("{:?}", packet.mode)));
    obj.insert("source".into(), json!(packet.source));
    obj.insert("dest".into(), json!(packet.dest));
    obj.insert("path".into(), json!(packet.path_text()));
    obj.insert("frame_type".into(), json!(packet.frame_type));
    obj.insert("payload".into(), json!(packet.payload));
    obj.insert("summary".into(), json!(packet.aprs.summary));
    obj.insert("raw_hex".into(), json!(packet.hex()));
    obj.insert("corrected".into(), json!(packet.corrected));
    obj.insert("flips".into(), json!(packet.flips));
    obj.insert("hypothesis".into(), json!(packet.hypothesis));
    obj.insert("mean_confidence".into(), json!(packet.mean_confidence));
    obj.insert("min_confidence".into(), json!(packet.min_confidence));
    obj.insert("snr_db".into(), json!(packet.snr_db));
    obj.insert("frequency_hz".into(), json!(packet.frequency_hz()));
    obj.insert("center_hz".into(), json!(packet.center_hz));
    obj.insert("channel_offset_hz".into(), json!(packet.channel_offset_hz));
    obj.insert("replay_valid".into(), json!(packet.replay_valid));

    if packet.is_aprs {
        let aprs = &packet.aprs;
        let mut map = serde_json::Map::new();
        map.insert("kind".into(), json!(format!("{:?}", aprs.kind)));
        if let Some(pos) = &aprs.position {
            map.insert(
                "position".into(),
                json!({
                    "lat": pos.lat,
                    "lon": pos.lon,
                    "ambiguity": pos.ambiguity,
                    "course_deg": pos.course_deg,
                    "speed_kt": pos.speed_kt,
                    "altitude_ft": pos.altitude_ft,
                    "symbol_table": pos.symbol_table.to_string(),
                    "symbol_code": pos.symbol_code.to_string(),
                    "compressed": pos.compressed,
                    "mice": pos.mice,
                    "comment": pos.comment,
                    "range_miles": pos.range_miles,
                    "frequency_mhz": pos.frequency_mhz,
                    "tone_hz": pos.tone_hz,
                    "tone_off": pos.tone_off,
                    "dcs_code": pos.dcs_code,
                    "offset_khz": pos.offset_khz,
                    "dfs": pos.dfs.as_ref().map(|dfs| json!({
                        "strength": dfs.strength,
                        "height_ft": dfs.height_ft,
                        "gain_db": dfs.gain_db,
                        "directivity_deg": dfs.directivity_deg,
                    })),
                }),
            );
        }
        if let Some(sym) = &aprs.symbol {
            map.insert(
                "symbol".into(),
                json!({
                    "table": sym.table.to_string(),
                    "code": sym.code.to_string(),
                    "description": sym.description,
                }),
            );
        }
        if let Some(comment) = &aprs.comment {
            map.insert("comment".into(), json!(comment));
        }
        if let Some(status) = &aprs.status {
            map.insert("status".into(), json!(status));
        }
        if let Some(weather) = &aprs.weather {
            map.insert(
                "weather".into(),
                json!({
                    "temperature_f": weather.temperature_f,
                    "wind_dir_deg": weather.wind_dir_deg,
                    "wind_speed_mph": weather.wind_speed_mph,
                    "wind_gust_mph": weather.wind_gust_mph,
                    "humidity_pct": weather.humidity_pct,
                    "pressure_hpa": weather.pressure_hpa,
                    "rain_1h_in": weather.rain_1h_in,
                    "rain_24h_in": weather.rain_24h_in,
                    "rain_midnight_in": weather.rain_midnight_in,
                    "luminosity": weather.luminosity,
                    "snow_in": weather.snow_in,
                    "raw": weather.raw,
                }),
            );
        }
        if let Some(telemetry) = &aprs.telemetry {
            map.insert(
                "telemetry".into(),
                json!({
                    "seq": telemetry.seq,
                    "values": telemetry.values,
                    "bits": telemetry.bits,
                    "comment": telemetry.comment,
                }),
            );
        }
        if let Some(def) = &aprs.telemetry_definition {
            map.insert(
                "telemetry_definition".into(),
                json!({
                    "kind": def.kind,
                    "fields": def.fields,
                    "coefficients": def
                        .coefficients
                        .iter()
                        .map(|(a, b, c)| json!([a, b, c]))
                        .collect::<Vec<_>>(),
                    "bit_sense": def.bit_sense,
                    "comment": def.comment,
                }),
            );
        }
        if let Some(message) = &aprs.message {
            map.insert(
                "message".into(),
                json!({
                    "addressee": message.addressee,
                    "text": message.text,
                    "msg_id": message.msg_id,
                    "ack": message.ack,
                    "rej": message.rej,
                    "bulletin": message.bulletin,
                }),
            );
        }
        if let Some(object) = &aprs.object {
            map.insert(
                "object".into(),
                json!({
                    "name": object.name,
                    "live": object.live,
                    "lat": object.position.as_ref().map(|pos| pos.lat),
                    "lon": object.position.as_ref().map(|pos| pos.lon),
                    "comment": object.comment,
                }),
            );
        }
        if let Some(timestamp) = &aprs.timestamp {
            map.insert(
                "timestamp".into(),
                json!({"kind": format!("{:?}", timestamp.kind), "text": timestamp.text}),
            );
        }
        obj.insert("aprs".into(), Value::Object(map));
    }

    if let ProtocolRecord::Dv(frame) = &packet.protocol {
        let metadata = serde_json::to_value(&frame.metadata).unwrap_or(Value::Null);
        obj.insert(
            "dv".into(),
            json!({
                "mode": frame.mode.as_str(),
                "frame_type": frame.frame_type,
                "time_s": frame.time_s,
                "corrected_errors": frame.corrected_errors,
                "valid": frame.valid,
                "inverted": frame.inverted,
                "metadata": metadata,
            }),
        );
    }
    Value::Object(obj)
}

#[cfg(test)]
mod tests {
    use super::*;
    use wavecore::ax25::build_frame;

    fn frame(control: u8, pid: Option<u8>, info: &[u8]) -> Ax25Frame {
        let raw = build_frame(
            ("GB7NWL", 1),
            ("M0ABC", 7),
            &[("MB7UJD", 0, true)],
            &[control],
            pid,
            info,
            true,
        );
        Ax25Frame::parse(&raw).expect("frame parses")
    }

    #[test]
    fn protocol_options_map_to_wavecore_configs() {
        let options = ProtocolOptions {
            pocsag_phases: 12,
            pocsag_bauds: vec![512, 2400],
            flex_invalid: true,
            dv_modes: vec![wavecore::dv::DvMode::Dmr, wavecore::dv::DvMode::P25Phase2],
            p25_seed: "0xBEE00:0x1A5:0x293".into(),
            ..ProtocolOptions::default()
        };
        let pocsag = options.pocsag();
        assert_eq!(pocsag.phases, 12);
        assert_eq!(pocsag.bauds, vec![PocsagBaud::B512, PocsagBaud::B2400]);
        assert!(options.flex().include_invalid);
        assert_eq!(options.dv().modes.len(), 2);
        assert_eq!(
            options.dv().p25p2_seed,
            Some(wavecore::dv::p25p2::P25p2Seed {
                wacn: 0xBEE00,
                sysid: 0x1A5,
                nac: 0x293
            })
        );
        assert!(options.p25_seed_error().is_none());
        assert!(
            ProtocolOptions {
                p25_seed: "nonsense".into(),
                ..ProtocolOptions::default()
            }
            .p25_seed_error()
            .is_some()
        );

        // An empty selection means "everything", and the phase count clamps.
        let defaults = ProtocolOptions {
            pocsag_phases: 0,
            pocsag_bauds: Vec::new(),
            ..ProtocolOptions::default()
        };
        assert_eq!(defaults.pocsag().phases, 1);
        assert_eq!(defaults.pocsag().bauds.len(), 3);
        assert!(defaults.dv().modes.is_empty());
    }

    #[test]
    fn batch_timing_clamps_window_and_hop() {
        assert_eq!(batch_timing(&ProtocolOptions::default()), (4.0, 2.0));
        let short = ProtocolOptions {
            batch_window_s: 0.5,
            batch_hop_s: 100.0,
            ..ProtocolOptions::default()
        };
        assert_eq!(batch_timing(&short), (1.0, 1.0));
        let hop = ProtocolOptions {
            batch_window_s: 10.0,
            batch_hop_s: 0.0,
            ..ProtocolOptions::default()
        };
        assert_eq!(batch_timing(&hop), (10.0, 0.25));
    }

    #[test]
    fn feed_csv_quotes_free_text() {
        use wavecore::ax25::build_ui_frame;
        let raw = build_ui_frame(
            ("N0CALL", 9),
            ("APRS", 0),
            &[],
            b"!4903.50N/07201.75W, \"quoted\"",
        );
        let ax = Ax25Frame::parse(&raw).expect("parse");
        let packet = packet_from_ax25(
            &ax,
            raw,
            PacketParts {
                id: 7,
                received_at: "12:00:00".into(),
                received_utc: "2026-12-27T12:00:00.000Z".into(),
                stream_time_s: 1.5,
                audio_start: 0,
                audio_len: 0,
                corrected: false,
                flips: 0,
                hypothesis: "afsk".into(),
                mean_confidence: 0.5,
                min_confidence: 0.2,
                channel_id: 2,
                snr_db: Some(12.3),
                replay_valid: true,
                mode: DecodeMode::Aprs1200,
                center_hz: 144_800_000.0,
                channel_offset_hz: 0.0,
            },
        );
        let csv = feed_csv(&[&packet]);
        assert!(csv.starts_with(FEED_CSV_HEADER));
        assert!(csv.contains("N0CALL-9"));
        assert!(csv.contains(",12.3,"));
        assert!(
            csv.contains("\"!4903.50N/07201.75W, \"\"quoted\"\"\""),
            "{csv}"
        );
    }

    #[test]
    fn feed_json_exports_structured_packet_fields() {
        use wavecore::ax25::build_ui_frame;
        let raw = build_ui_frame(
            ("N0CALL", 9),
            ("APRS", 0),
            &[],
            b"!4903.50N/07201.75W,test comment",
        );
        let ax = Ax25Frame::parse(&raw).expect("parse");
        let packet = packet_from_ax25(
            &ax,
            raw,
            PacketParts {
                id: 9,
                received_at: "12:34:56".into(),
                received_utc: "2026-12-27T12:34:56.000Z".into(),
                stream_time_s: 2.5,
                audio_start: 0,
                audio_len: 0,
                corrected: true,
                flips: 2,
                hypothesis: "disc0".into(),
                mean_confidence: 0.75,
                min_confidence: 0.5,
                channel_id: 1,
                snr_db: Some(9.5),
                replay_valid: true,
                mode: DecodeMode::Aprs1200,
                center_hz: 144_800_000.0,
                channel_offset_hz: 0.0,
            },
        );
        let text = feed_json(&[&packet]);
        let parsed: serde_json::Value = serde_json::from_str(&text).expect("valid JSON");
        let array = parsed.as_array().expect("array");
        assert_eq!(array.len(), 1);
        let item = &array[0];
        assert_eq!(item["id"], 9);
        assert_eq!(item["source"], "N0CALL-9");
        assert_eq!(item["protocol"], "AX.25");
        assert_eq!(item["received_utc"], "2026-12-27T12:34:56.000Z");
        assert_eq!(item["corrected"], true);
        assert_eq!(item["flips"], 2);
        let lat = item["aprs"]["position"]["lat"].as_f64().expect("lat");
        assert!((lat - 49.0583).abs() < 0.01, "{lat}");
        assert_eq!(item["aprs"]["position"]["comment"], "test comment");
        assert!(
            item["raw_hex"]
                .as_str()
                .is_some_and(|hex| hex.contains("82"))
        );
        assert!(feed_json(&[]).trim().starts_with('['));
    }

    #[test]
    fn restored_protocols_keep_their_feed_classification() {
        let pager = ProtocolRecord::Restored(RestoredProtocol {
            protocol: "POCSAG".into(),
            position: None,
            audio_freq_hz: None,
        });
        assert_eq!(pager.name(), "POCSAG");
        assert!(pager.is_pager());
        assert!(!pager.is_ax25());
        let voice = ProtocolRecord::Restored(RestoredProtocol {
            protocol: "dPMR".into(),
            position: None,
            audio_freq_hz: None,
        });
        assert!(voice.is_digital_voice());
        assert!(!voice.is_pager());
        assert!(!voice.is_acars());
        for protocol in ["FT8", "WSPR", "FT4", "JS8Call"] {
            let weak_signal = ProtocolRecord::Restored(RestoredProtocol {
                protocol: protocol.into(),
                position: None,
                audio_freq_hz: None,
            });
            assert!(
                !weak_signal.is_digital_voice(),
                "{protocol} must not be classified as digital voice"
            );
        }
    }

    #[test]
    fn information_frames_expose_sequence_numbers() {
        let ax = frame(0x3C, Some(0xCF), b"BBS text");
        let link = link_info(&ax);
        assert_eq!(link.frame_type, "I");
        assert_eq!(link.ns, Some(6));
        assert_eq!(link.nr, Some(1));
        let raw = raw_ax25_record(&ax, &link);
        assert!(raw.summary.contains("GB7NWL-1"));
        assert!(raw.summary.contains("M0ABC-7"));
        assert!(raw.summary.contains("BBS text"));
    }

    #[test]
    fn supervisory_and_unnumbered_types() {
        assert_eq!(link_info(&frame(0x41, None, b"")).frame_type, "RR");
        assert_eq!(link_info(&frame(0x2F, None, b"")).frame_type, "SABM");
        assert_eq!(link_info(&frame(0x63, None, b"")).frame_type, "UA");
        assert_eq!(link_info(&frame(0x03, Some(0xF0), b">hi")).frame_type, "UI");
    }

    #[test]
    fn aprs_data_types_are_recognised() {
        assert!(is_aprs_data_type(b'!'));
        assert!(is_aprs_data_type(b'`'));
        assert!(is_aprs_data_type(b'}'));
        assert!(!is_aprs_data_type(b'H'));
        assert!(!is_aprs_data_type(0xFF));
    }

    // ------------------------------------------------------------------
    // Batch protocol decoding
    // ------------------------------------------------------------------

    fn run_batch(mode: DecodeMode, audio: &[f32]) -> Vec<BatchEvent> {
        let mut engine = BatchEngine::new(mode, &ProtocolOptions::default());
        let mut events = Vec::new();
        for (index, chunk) in audio.chunks(4_800).enumerate() {
            events.extend(engine.push(chunk, (index * 4_800) as u64));
        }
        events
    }

    fn pocsag_audio() -> Vec<f32> {
        use wavecore::pocsag::{batch_bits, encode_address_codeword, encode_message_codeword};

        // Address 1234 = frame 2, function 3, message "TEST".
        let mut payload_bits = Vec::new();
        for ch in [b'T', b'E', b'S', b'T', 0x03u8] {
            for i in 0..7 {
                payload_bits.push((ch >> i) & 1);
            }
        }
        while payload_bits.len() % 20 != 0 {
            payload_bits.push(0);
        }
        let mut words = [0x7A89_C197u32; 16];
        let slot = (1234 & 7) as usize * 2;
        words[slot] = encode_address_codeword((1234 >> 3) & 0x3_FFFF, 3);
        for (i, chunk) in payload_bits.chunks(20).enumerate() {
            let value = chunk.iter().fold(0u32, |acc, &b| (acc << 1) | u32::from(b));
            words[slot + 1 + i] = encode_message_codeword(value);
        }
        let mut bits: Vec<u8> = (0..64).map(|i| (i % 2) as u8).collect();
        bits.extend(batch_bits(&words));

        let sps = (AUDIO_RATE / 1200.0).round() as usize;
        // Start at 2.0 s so the page falls inside both overlapping windows
        // ([0, 4] and [2, 6]) and the dedupe path is exercised.
        let mut audio = vec![0.0f32; (2.0 * AUDIO_RATE) as usize];
        for bit in bits {
            audio.extend(std::iter::repeat_n(
                if bit != 0 { 1.0f32 } else { -1.0 },
                sps,
            ));
        }
        audio.resize((6.0 * AUDIO_RATE) as usize, 0.0);
        audio
    }

    fn acars_audio() -> Vec<f32> {
        let wire =
            wavecore::acars::encode_message(b'2', b"N12345.", b'\x15', b"H1", b'1', b"END TO END");
        let sps = (AUDIO_RATE / 2400.0).round() as usize;
        let mut phase = 0.0f64;
        let mut previous = false;
        let mut audio = vec![0.0f32; (0.5 * AUDIO_RATE) as usize];
        for &byte in &wire {
            for i in 0..8 {
                let bit = (byte >> i) & 1 != 0;
                // ACARS differentially encodes the bit on the MSK phase
                // state: 2400 Hz repeats the previous bit, 1200 Hz flips it.
                let freq = if bit == previous { 2400.0 } else { 1200.0 };
                previous = bit;
                for _ in 0..sps {
                    audio.push(phase.cos() as f32);
                    phase += 2.0 * std::f64::consts::PI * freq / AUDIO_RATE;
                    if phase >= 2.0 * std::f64::consts::PI {
                        phase -= 2.0 * std::f64::consts::PI;
                    }
                }
            }
        }
        audio.resize((6.0 * AUDIO_RATE) as usize, 0.0);
        audio
    }

    fn m17_audio() -> Vec<f32> {
        let symbols = wavecore::dv::m17::encode_lsf_frame("N0CALL", "W1AW", [0x00, 0x01]);
        let mut audio = vec![0.0f32; (0.5 * AUDIO_RATE) as usize];
        for symbol in symbols {
            audio.extend(std::iter::repeat_n(symbol, 10));
        }
        audio.resize((6.0 * AUDIO_RATE) as usize, 0.0);
        audio
    }

    #[test]
    fn pocsag_decodes_once_across_overlapping_windows() {
        let events = run_batch(DecodeMode::Pocsag, &pocsag_audio());
        let pages: Vec<_> = events
            .iter()
            .filter_map(|event| match &event.protocol {
                ProtocolRecord::Pocsag(msg) => Some(msg),
                _ => None,
            })
            .collect();
        let page = pages
            .iter()
            .find(|msg| msg.address == 1234)
            .expect("POCSAG page decoded");
        assert_eq!(page.function, 3);
        assert_eq!(page.alphanumeric.as_deref(), Some("TEST"));
        assert_eq!(
            pages.iter().filter(|msg| msg.address == 1234).count(),
            1,
            "overlapping windows must not duplicate the page"
        );
    }

    #[test]
    fn acars_decodes_with_protocol_fields() {
        let events = run_batch(DecodeMode::Acars, &acars_audio());
        let message = events
            .iter()
            .find_map(|event| match &event.protocol {
                ProtocolRecord::Acars(msg) => Some(msg),
                _ => None,
            })
            .expect("ACARS message decoded");
        assert_eq!(message.address, "N12345");
        assert_eq!(message.label, "H1");
        assert!(message.text.contains("END TO END"));
        assert!(message.crc_ok);

        let packet = build_batch_packet(
            events.into_iter().next().unwrap(),
            42,
            DecodeMode::Acars,
            131_725_000.0,
            -12_500.0,
            3,
        );
        assert_eq!(packet.mode, DecodeMode::Acars);
        assert_eq!(packet.protocol.name(), "ACARS");
        assert!(packet.monitor_line().starts_with("ACARS N12345 H1"));
        assert!(!packet.is_aprs);
    }

    #[test]
    fn digital_voice_decodes_m17_header() {
        let events = run_batch(DecodeMode::DigitalVoice, &m17_audio());
        let frame = events
            .iter()
            .find_map(|event| match &event.protocol {
                ProtocolRecord::Dv(frame) if frame.metadata.source.as_deref() == Some("W1AW") => {
                    Some(frame)
                }
                _ => None,
            })
            .expect("M17 LSF decoded");
        assert_eq!(frame.metadata.destination.as_deref(), Some("N0CALL"));
        assert_eq!(frame.mode, wavecore::dv::DvMode::M17);
    }

    #[test]
    fn flush_decodes_a_partial_window() {
        let audio = acars_audio();
        let mut engine = BatchEngine::new(DecodeMode::Acars, &ProtocolOptions::default());
        let mut events = Vec::new();
        // Less than one 4 s window: push() alone must produce nothing.
        for (index, chunk) in audio[..(3.0 * AUDIO_RATE) as usize]
            .chunks(4_800)
            .enumerate()
        {
            events.extend(engine.push(chunk, (index * 4_800) as u64));
        }
        assert!(events.is_empty(), "no full window yet");
        events.extend(engine.flush());
        assert!(
            events
                .iter()
                .any(|event| matches!(&event.protocol, ProtocolRecord::Acars(msg) if msg.text.contains("END TO END"))),
            "flush must decode the tail window"
        );
    }

    #[test]
    fn wspr_engine_decodes_a_utc_aligned_slot() {
        let anchor = 1_700_000_040.0_f64; // multiple of 120 s
        assert_eq!((anchor / 120.0).fract(), 0.0);
        set_stream_unix0(Some(anchor));
        let payload = wavecore::wspr::pack_wspr("K1ABC", "FN42", 33).expect("pack");
        let symbols = wavecore::wspr::encode_wspr_symbols(&payload);
        let rate = wavecore::wspr::WSPR_SYMBOL_RATE;
        let total = 120 * AUDIO_RATE as usize;
        let mut audio = vec![0.0f32; total];
        let start = AUDIO_RATE as usize;
        let mut phase = 0.0f64;
        for (k, &sym) in symbols.iter().enumerate() {
            let freq = 1500.0 + (sym as f64 - 1.5) * rate;
            let s0 = start + (k as f64 * AUDIO_RATE / rate).round() as usize;
            let s1 = (start + ((k + 1) as f64 * AUDIO_RATE / rate).round() as usize).min(total);
            for sample in &mut audio[s0..s1] {
                phase += 2.0 * std::f64::consts::PI * freq / AUDIO_RATE;
                if phase > 2.0 * std::f64::consts::PI {
                    phase -= 2.0 * std::f64::consts::PI;
                }
                *sample = (phase.sin() * 0.3) as f32;
            }
        }
        let mut engine = WsprEngine::new();
        let mut events = Vec::new();
        for (index, chunk) in audio.chunks(4_800).enumerate() {
            events.extend(engine.push(chunk, (index * 4_800) as u64));
        }
        set_stream_unix0(None);
        assert_eq!(events.len(), 1, "expected one WSPR event, got {}", events.len());
        assert_eq!(events[0].summary, "K1ABC FN42 33");
        assert_eq!(events[0].source, "K1ABC");
    }

    #[test]
    fn tuning_history_resolves_the_frequency_at_signal_time() {
        let mut tuning = TuningHistory::default();
        let block = |start: u64, center: f64, offset: f64| AudioBlock {
            channel_id: 1,
            start_sample: start,
            samples: vec![0.0; 4_800],
            center_hz: center,
            offset_hz: offset,
        };
        tuning.observe(&block(0, 14_074_000.0, 0.0));
        tuning.observe(&block(4_800, 14_074_000.0, 0.0));
        tuning.observe(&block(9_600, 399_000_000.0, 0.0));
        assert_eq!(tuning.resolve(1_000), Some((14_074_000.0, 0.0)));
        assert_eq!(tuning.resolve(15_000), Some((399_000_000.0, 0.0)));
        // Locked-VFO centre pan keeps the absolute frequency: no new segment.
        tuning.observe(&block(14_400, 399_100_000.0, -100_000.0));
        assert_eq!(tuning.resolve(14_000), Some((399_000_000.0, 0.0)));
        // A restarted audio timeline drops stale history.
        tuning.observe(&block(0, 144_800_000.0, 0.0));
        assert_eq!(tuning.resolve(15_000), Some((144_800_000.0, 0.0)));
    }

    #[test]
    fn decode_thread_keeps_tuning_of_audio_before_retune() {
        let (audio_tx, audio_rx) = std::sync::mpsc::channel();
        let (event_tx, event_rx) = std::sync::mpsc::channel();
        let snr = Arc::new(parking_lot::Mutex::new(crate::dsp::SnrHistory::new(1_800)));
        let mut handle = spawn(
            audio_rx,
            event_tx,
            DecodeConfig {
                mode: DecodeMode::Acars,
                ..Default::default()
            },
            snr,
            4,
            Arc::new(AtomicU64::new(1)),
            Arc::new(AtomicU64::new(f64::NAN.to_bits())),
            None,
        );
        // The ACARS burst arrives on 14.074 MHz, but the receiver is retuned
        // before the 4 s window that completes decoding.  The packet must
        // carry the old tuning where the signal was heard, not the new one.
        for (index, chunk) in acars_audio().chunks(4_800).enumerate() {
            let retuned = index >= 39; // block that completes the first 4 s window
            audio_tx
                .send(AudioBlock {
                    channel_id: 4,
                    start_sample: (index * 4_800) as u64,
                    samples: chunk.to_vec(),
                    center_hz: if retuned { 399_000_000.0 } else { 14_074_000.0 },
                    offset_hz: 0.0,
                })
                .expect("audio queue");
        }
        let packet = event_rx
            .recv_timeout(Duration::from_secs(10))
            .expect("batch packet emitted by the decode thread");
        handle.stop();
        assert_eq!(packet.mode, DecodeMode::Acars);
        assert_eq!(packet.frequency_hz(), 14_074_000.0);
    }

    #[test]
    fn decode_thread_emits_batch_packets() {
        let (audio_tx, audio_rx) = std::sync::mpsc::channel();
        let (event_tx, event_rx) = std::sync::mpsc::channel();
        let snr = Arc::new(parking_lot::Mutex::new(crate::dsp::SnrHistory::new(1_800)));
        let mut handle = spawn(
            audio_rx,
            event_tx,
            DecodeConfig {
                mode: DecodeMode::Acars,
                ..Default::default()
            },
            snr,
            4,
            Arc::new(AtomicU64::new(1)),
            Arc::new(AtomicU64::new(f64::NAN.to_bits())),
            None,
        );
        for (index, chunk) in acars_audio().chunks(4_800).enumerate() {
            audio_tx
                .send(AudioBlock {
                    channel_id: 4,
                    start_sample: (index * 4_800) as u64,
                    samples: chunk.to_vec(),
                    center_hz: 131_725_000.0,
                    offset_hz: -25_000.0,
                })
                .expect("audio queue");
        }
        let packet = event_rx
            .recv_timeout(Duration::from_secs(10))
            .expect("batch packet emitted by the decode thread");
        handle.stop();
        assert_eq!(packet.mode, DecodeMode::Acars);
        assert_eq!(packet.channel_id, 4);
        assert_eq!(packet.protocol.name(), "ACARS");
        assert_eq!(packet.frequency_hz(), 131_700_000.0);
    }

    #[test]
    fn am_channel_demodulates_acars() {
        use num_complex::Complex32;

        // AM-modulate the ACARS MSK audio onto a carrier and run the real
        // channel DSP with the AM detector enabled.
        let wire =
            wavecore::acars::encode_message(b'2', b"N12345.", b'\x15', b"H1", b'1', b"AM PATH");
        let sps = (AUDIO_RATE / 2400.0).round() as usize;
        let mut phase = 0.0f64;
        let mut previous = false;
        let mut envelope = vec![0.0f32; (0.5 * AUDIO_RATE) as usize];
        for &byte in &wire {
            for i in 0..8 {
                let bit = (byte >> i) & 1 != 0;
                let freq = if bit == previous { 2400.0 } else { 1200.0 };
                previous = bit;
                for _ in 0..sps {
                    envelope.push(phase.cos() as f32);
                    phase += 2.0 * std::f64::consts::PI * freq / AUDIO_RATE;
                    if phase >= 2.0 * std::f64::consts::PI {
                        phase -= 2.0 * std::f64::consts::PI;
                    }
                }
            }
        }
        envelope.resize((6.0 * AUDIO_RATE) as usize, 0.0);

        let iq: Vec<Complex32> = envelope
            .iter()
            .map(|&audio| Complex32::new(1.0 + 0.5 * audio, 0.0))
            .collect();
        let config = crate::dsp::DspConfig {
            channels: vec![crate::dsp::engine::ChannelConfig {
                id: 1,
                offset_hz: 0.0,
                bandwidth_hz: 12_500.0,
                audio_filter_hz: 4_500.0,
                am: true,
                ..Default::default()
            }],
            ..Default::default()
        };
        let audio = crate::dsp::engine::demodulate(&iq, AUDIO_RATE, &config);
        let events = run_batch(DecodeMode::Acars, &audio);
        let message = events
            .iter()
            .find_map(|event| match &event.protocol {
                ProtocolRecord::Acars(msg) => Some(msg),
                _ => None,
            })
            .expect("ACARS decoded through the AM channel path");
        assert!(message.text.contains("AM PATH"));
        assert!(message.crc_ok);
    }
    #[test]
    fn dv_event_reports_talker_alias() {
        let mut frame = DvFrame::new(wavecore::dv::DvMode::P25Phase2, 0.0, "4V voice slot1");
        frame.metadata.source_id = Some(12_345);
        frame.metadata.talkgroup = Some(400);
        frame.metadata.source_alias = Some("ENGINE 1".into());
        let event = dv_event(&frame, 0);
        assert_eq!(event.source, "12345");
        assert!(
            event.summary.contains("alias ENGINE 1"),
            "{}",
            event.summary
        );
        assert!(event.summary.contains("TG 400"), "{}", event.summary);

        // With no numeric source, the alias names the talker.
        let mut frame = DvFrame::new(wavecore::dv::DvMode::P25Phase2, 0.0, "4V voice slot1");
        frame.metadata.source_alias = Some("ENGINE 2".into());
        let event = dv_event(&frame, 0);
        assert_eq!(event.source, "ENGINE 2");
    }

    #[test]
    fn offair_dv_fixtures_decode_through_batch_engine() {
        use wavecore::dv::DvMode;

        let dir = std::path::Path::new("../wavecore/target/offair");
        if !dir.exists() {
            eprintln!("skipping off-air SDR Studio DV test: fixtures not downloaded");
            return;
        }
        let cases: &[(&str, DvMode)] = &[
            ("dmr_voice.wav", DvMode::Dmr),
            ("dpmr.wav", DvMode::Dpmr),
            ("m17_lsf_offair.wav", DvMode::M17),
            ("nxdn48.wav", DvMode::Nxdn),
            ("nxdn96.wav", DvMode::Nxdn),
            ("p25p1_c4fm_vc.wav", DvMode::P25Phase1),
            ("p25p2_cc.wav", DvMode::P25Phase2),
            ("ysf.wav", DvMode::Fusion),
        ];
        for (name, expected) in cases {
            let path = dir.join(name);
            if !path.exists() {
                eprintln!("skipping missing off-air fixture {name}");
                continue;
            }
            let mut reader = hound::WavReader::open(&path).expect("open fixture");
            let spec = reader.spec();
            assert_eq!(spec.sample_rate, 48_000, "{name}: sample rate");
            let samples: Vec<f32> = reader
                .samples::<i16>()
                .map(|sample| sample.expect("sample") as f32 / 32_768.0)
                .collect();
            let mut engine =
                BatchEngine::new(DecodeMode::DigitalVoice, &ProtocolOptions::default());
            let mut events = Vec::new();
            for (index, chunk) in samples.chunks(4_800).enumerate() {
                events.extend(engine.push(chunk, (index * 4_800) as u64));
            }
            events.extend(engine.flush());
            let modes: std::collections::BTreeSet<String> = events
                .iter()
                .filter_map(|event| match &event.protocol {
                    ProtocolRecord::Dv(frame) => Some(frame.mode.as_str().to_string()),
                    _ => None,
                })
                .collect();
            assert!(
                events.iter().any(|event| matches!(
                    &event.protocol,
                    ProtocolRecord::Dv(frame) if frame.mode == *expected
                )),
                "{name}: expected {:?} event, got {:?}",
                expected,
                modes
            );
        }
    }

    fn encode_hdlc(frame: &[u8]) -> Vec<bool> {
        let mut bits = Vec::new();
        for i in 0..8 {
            bits.push((0x7Eu8 >> i) & 1 != 0);
        }
        let mut ones = 0;
        for &byte in frame {
            for i in 0..8 {
                let bit = (byte >> i) & 1 != 0;
                bits.push(bit);
                if bit {
                    ones += 1;
                    if ones == 5 {
                        bits.push(false);
                        ones = 0;
                    }
                } else {
                    ones = 0;
                }
            }
        }
        for i in 0..8 {
            bits.push((0x7Eu8 >> i) & 1 != 0);
        }
        bits
    }

    #[test]
    fn live_packet_timing_and_snr_cover_the_burst() {
        use wavecore::afsk::modulate_afsk;
        use wavecore::ax25::{build_ui_frame, with_fcs};

        let frame = with_fcs(&build_ui_frame(
            ("N0CALL", 9),
            ("APRS", 0),
            &[],
            b"!4903.50N/07201.75W-timing test",
        ));
        let afsk = modulate_afsk(
            &encode_hdlc(&frame),
            AUDIO_RATE,
            1200.0,
            1200.0,
            2200.0,
            0.6,
            0.0,
        );
        let lead = (AUDIO_RATE * 0.2) as usize;
        let mut audio = vec![0.0f32; lead];
        let burst_start = audio.len();
        audio.extend_from_slice(&afsk);
        let burst_end = audio.len();
        audio.resize(burst_end + (AUDIO_RATE * 0.5) as usize, 0.0);

        // Put one high SNR sample at the middle of the burst and low values
        // everywhere else, so only a window actually covering the burst can
        // report it.
        let mut snr = crate::dsp::SnrHistory::new(1_800);
        let midpoint = (burst_start + burst_end) / 2;
        let mut entries: Vec<(u64, f32)> = (0..audio.len() as u64)
            .step_by(4_800)
            .map(|sample| (sample, 1.0))
            .collect();
        entries.push((midpoint as u64, 22.0));
        entries.sort_by_key(|&(sample, _)| sample);
        for (sample, value) in entries {
            snr.push(sample, value);
        }

        let (audio_tx, audio_rx) = std::sync::mpsc::channel();
        let (event_tx, event_rx) = std::sync::mpsc::channel();
        let snr = Arc::new(parking_lot::Mutex::new(snr));
        let mut handle = spawn(
            audio_rx,
            event_tx,
            DecodeConfig {
                mode: DecodeMode::Aprs1200,
                fix_level: 0,
                ..Default::default()
            },
            snr,
            1,
            Arc::new(AtomicU64::new(1)),
            Arc::new(AtomicU64::new(f64::NAN.to_bits())),
            None,
        );
        for (index, chunk) in audio.chunks(4_800).enumerate() {
            audio_tx
                .send(AudioBlock {
                    channel_id: 1,
                    start_sample: (index * 4_800) as u64,
                    samples: chunk.to_vec(),
                    center_hz: 144_800_000.0,
                    offset_hz: 0.0,
                })
                .expect("audio queue");
        }
        let packet = event_rx
            .recv_timeout(Duration::from_secs(10))
            .expect("live packet emitted by the decode thread");
        handle.stop();
        let expected_start = lead as f64 / AUDIO_RATE;
        assert!(
            (packet.stream_time_s - expected_start).abs() < 0.05,
            "stream_time_s {} should be near burst start {expected_start}",
            packet.stream_time_s
        );
        assert!(
            packet.audio_start.abs_diff(burst_start as u64) < AUDIO_RATE as u64 / 20,
            "audio_start {} should be near burst start {burst_start}",
            packet.audio_start
        );
        assert_eq!(
            packet.snr_db,
            Some(22.0),
            "burst SNR must come from the burst window"
        );
    }

    #[test]
    fn same_batch_engine_decodes_header_into_generic_record() {
        let text = "ZCZC-WXR-TOR-039173+0030-3651800-KEAX/NWS-";
        let mut audio = wavecore::same::encode_same(text, AUDIO_RATE, 0.5);
        audio.resize(4 * AUDIO_RATE as usize, 0.0);
        let mut engine = BatchEngine::new(DecodeMode::Same, &ProtocolOptions::default());
        let events = engine.push(&audio, 0);
        let event = events
            .iter()
            .find(|event| matches!(&event.protocol, ProtocolRecord::Generic(g) if g.protocol == "SAME"))
            .expect("SAME event decoded");
        assert_eq!(event.payload, text);
        assert_eq!(event.frame_type, "HEADER");
        assert!(event.summary.contains("TOR"), "{}", event.summary);
        let ProtocolRecord::Generic(generic) = &event.protocol else {
            unreachable!()
        };
        assert!(
            generic
                .fields
                .iter()
                .any(|(k, v)| k == "Locations" && v == "039173")
        );
        assert_eq!(generic.position, None);
    }

    #[test]
    fn ais_parse_and_event_expose_position_and_fields() {
        fn put(bits: &mut [bool], start: usize, len: usize, value: u32) {
            for i in 0..len {
                bits[start + len - 1 - i] = (value >> i) & 1 != 0;
            }
        }
        let mut bits = vec![false; 168];
        put(&mut bits, 0, 6, 1); // type 1
        put(&mut bits, 6, 2, 0);
        put(&mut bits, 8, 30, 211_000_001);
        put(&mut bits, 50, 10, 123); // SOG 12.3 kn
        put(&mut bits, 61, 28, (9.99 * 600_000.0) as u32);
        put(&mut bits, 89, 27, (53.55 * 600_000.0) as u32);
        put(&mut bits, 116, 12, 450);
        let message = wavecore::ais::parse_payload(&bits).expect("AIS message");
        let (lat, lon) = message.position.expect("position");
        assert!((lat - 53.55).abs() < 1e-4);
        assert!((lon - 9.99).abs() < 1e-4);
        let event = ais_event(&message, AUDIO_RATE as u64);
        assert_eq!(event.source, "211000001");
        assert!(event.summary.contains("12.3 kn"), "{}", event.summary);
        let ProtocolRecord::Generic(generic) = &event.protocol else {
            panic!("expected generic protocol record");
        };
        assert_eq!(generic.protocol, "AIS");
        assert_eq!(generic.position, message.position);
        assert!(generic.fields.iter().any(|(k, _)| k == "MMSI"));
    }

    #[test]
    fn text_event_formats_cw_and_rtty_lines() {
        let event = text_event(
            "CW",
            "CW",
            10_000,
            1.5,
            "CQ DE TEST".to_owned(),
            vec![("WPM".to_owned(), "18".to_owned())],
        );
        assert_eq!(
            event.start_sample,
            10_000 + (1.5 * AUDIO_RATE as f64) as u64
        );
        assert_eq!(event.summary, "CQ DE TEST");
        assert_eq!(event.payload, "CQ DE TEST");
        let ProtocolRecord::Generic(generic) = &event.protocol else {
            panic!("expected generic protocol record");
        };
        assert_eq!(generic.protocol, "CW");
        assert!(
            generic
                .fields
                .iter()
                .any(|(k, v)| k == "Text" && v == "CQ DE TEST")
        );
    }

    #[test]
    fn dsc_and_navtex_events_build_generic_records() {
        fn digits(text: &str) -> Vec<u8> {
            text.as_bytes()
                .chunks(2)
                .map(|pair| (pair[0] - b'0') as u8 * 10 + (pair[1] - b'0') as u8)
                .collect()
        }
        fn mmsi(text: &str) -> Vec<u8> {
            let padded = format!("0{text:0>9}");
            digits(&padded[..10])
        }
        let mut info = Vec::new();
        info.extend(mmsi("002320000"));
        info.push(100);
        info.extend(mmsi("002320001"));
        info.push(118);
        info.push(126);
        info.extend(digits("900025"));
        let mut ecc = 120u8;
        for &symbol in &info {
            ecc ^= symbol & 0x7F;
        }
        info.push(ecc);
        info.extend_from_slice(&[117, 117, 117]);
        let message = wavecore::dsc::parse_message(120, &info).expect("DSC message");
        let event = dsc_event(&message, 48_000);
        assert_eq!(event.source, "002320001");
        assert_eq!(event.dest, "002320000");
        assert!(
            event.summary.contains("Individual call"),
            "{}",
            event.summary
        );
        let ProtocolRecord::Generic(generic) = &event.protocol else {
            panic!("expected generic DSC record");
        };
        assert_eq!(generic.protocol, "DSC");
        assert!(
            generic
                .fields
                .iter()
                .any(|(k, v)| k == "Working channel" && v.contains("25"))
        );

        let navtex = wavecore::navtex::NavtexMessage {
            time_s: 1.0,
            station: 'A',
            subject: '1',
            serial: "42".into(),
            text: "TEST NAVTEX".into(),
            raw: "ZCZC A142\r\nTEST NAVTEX\r\nNNNN".into(),
            complete: true,
        };
        let event = navtex_event(&navtex, 48_000);
        assert_eq!(event.source, "A");
        assert!(event.summary.contains("A142"), "{}", event.summary);
        let ProtocolRecord::Generic(generic) = &event.protocol else {
            panic!("expected generic NAVTEX record");
        };
        assert_eq!(generic.protocol, "NAVTEX");
        assert!(
            generic
                .fields
                .iter()
                .any(|(k, v)| k == "Serial (B3B4)" && v == "42")
        );
    }

    #[test]
    fn signalling_events_build_generic_records() {
        let dtmf = signalling_event(
            SignallingEvent {
                time_s: 0.5,
                kind: SignallingKind::Dtmf {
                    digits: "123#".into(),
                },
                summary: "DTMF 123#".into(),
                fields: vec![("Digits".to_owned(), "123#".to_owned())],
            },
            48_000,
        );
        assert_eq!(dtmf.frame_type, "DTMF");
        let ProtocolRecord::Generic(generic) = &dtmf.protocol else {
            panic!("expected generic DTMF record");
        };
        assert_eq!(generic.protocol, "DTMF");
        assert!(
            generic
                .fields
                .iter()
                .any(|(k, v)| k == "Digits" && v == "123#")
        );
        let ctcss = signalling_event(
            SignallingEvent {
                time_s: 1.0,
                kind: SignallingKind::Ctcss { tone_hz: 100.0 },
                summary: "CTCSS 100.0 Hz".into(),
                fields: vec![("Tone".to_owned(), "100.0 Hz".to_owned())],
            },
            48_000,
        );
        assert_eq!(ctcss.frame_type, "CTCSS");
        assert!(ctcss.summary.contains("100.0"));
        let ProtocolRecord::Generic(generic) = &ctcss.protocol else {
            panic!("expected generic CTCSS record");
        };
        assert_eq!(generic.protocol, "CTCSS");
    }

    #[test]
    fn mpt1327_event_builds_generic_record() {
        let message = Mpt1327Message {
            time_s: 0.25,
            kind: "GTC".into(),
            system: None,
            prefix: Some(5),
            ident1: Some(8191),
            ident2: Some(8101),
            channel: Some(12),
            summary: "GTC ALLI -> PSTNGI ch 12".into(),
            fields: vec![("Channel".to_owned(), "12".to_owned())],
            word: 0x1234_5678_9ABC_DEF0,
            corrected: true,
        };
        let event = mpt1327_event(&message, 48_000);
        assert_eq!(event.frame_type, "GTC");
        assert_eq!(event.source, "8191");
        assert_eq!(event.dest, "8101");
        assert!(event.corrected);
        let ProtocolRecord::Generic(generic) = &event.protocol else {
            panic!("expected generic MPT1327 record");
        };
        assert_eq!(generic.protocol, "MPT1327");
        assert!(generic.fields.iter().any(|(k, _)| k == "Word"));
        assert!(
            generic
                .fields
                .iter()
                .any(|(k, v)| k == "BCH" && v.contains("corrected"))
        );
    }

    #[test]
    fn mdc1200_event_builds_generic_record() {
        let message = Mdc1200Message {
            time_s: 0.2,
            opcode: 0x01,
            arg: 0x80,
            unit_id: 4651,
            corrected: false,
            summary: "MDC1200 unit 4651 op 0x01 arg 0x80".into(),
            fields: vec![
                ("Unit ID".to_owned(), "4651".to_owned()),
                ("Opcode".to_owned(), "0x01".to_owned()),
            ],
            data: [0; 14],
        };
        let event = mdc1200_event(&message, 48_000);
        assert_eq!(event.source, "4651");
        assert_eq!(event.frame_type, "OP 0x01");
        assert!(event.summary.contains("4651"));
        let ProtocolRecord::Generic(generic) = &event.protocol else {
            panic!("expected generic MDC-1200 record");
        };
        assert_eq!(generic.protocol, "MDC-1200");
        assert!(generic.fields.iter().any(|(k, _)| k == "Unit ID"));
    }

    #[test]
    fn stream_clock_anchor_offsets_slot_times_for_replay() {
        set_stream_unix0(Some(1_700_000_000.0));
        assert!((wall_now_for_sample(48_000.0) - 1_700_000_001.0).abs() < 1e-6);
        set_stream_unix0(None);
    }

    #[test]
    fn slot_clock_reanchors_live_delay_and_large_gaps() {
        let true_wall0 = 1_700_000_000.0_f64;
        let mut clock = SlotClock::new();
        // First block arrives 80 ms late (queue/scheduling delay).
        clock.observe_measured(0.1 * AUDIO_RATE, true_wall0 + 0.08, 15.0);
        assert!((clock.wall0 - (true_wall0 + 0.08)).abs() < 1e-6);
        assert_eq!(clock.slot_end_unix, 1_700_000_025.0);
        // A timely block in the rolling window removes the delay bias.
        clock.observe_measured(0.2 * AUDIO_RATE, true_wall0, 15.0);
        assert!((clock.wall0 - true_wall0).abs() < 1e-6);
        assert_eq!(clock.slot_end_unix, 1_700_000_025.0);
        // The rolling minimum also tracks slow sample-clock drift once the
        // old measurements age out of the 30 s window.
        let drifted = true_wall0 + 0.10;
        clock.observe_measured(31.0 * AUDIO_RATE, drifted, 15.0);
        assert!((clock.wall0 - drifted).abs() < 1e-6);
        // A huge timeline gap (suspend/resume) jumps to a future slot rather
        // than walking every missed boundary.
        let audio_now = drifted + 3600.0;
        clock.observe_measured(3600.0 * AUDIO_RATE, drifted, 15.0);
        assert!(clock.slot_end_unix >= audio_now);
        assert!(clock.slot_end_unix < audio_now + 15.0);
    }

    #[test]
    fn slot_start_is_slot_length_before_slot_end() {
        assert_eq!(
            slot_start_unix(1_700_000_160.0, 120.0),
            1_700_000_040.0
        );
        assert_eq!(slot_start_unix(1_700_000_025.0, 15.0), 1_700_000_010.0);
        assert_eq!(slot_start_unix(1_700_000_067.5, 7.5), 1_700_000_060.0);
    }

    #[test]
    fn ft8_event_builds_generic_record() {
        let message = Ft8Message {
            time_s: 0.56,
            freq_hz: 1000.0,
            message: "CQ K1ABC FN20".into(),
            payload: [1, 2, 3, 4, 5, 6, 7, 8, 9, 10],
            sync_score: 0.9,
            snr_db: -7.5,
        };
        let event = ft8_event(&message, 48_000, 1_700_000_000.0);
        assert_eq!(event.source, "K1ABC");
        assert_eq!(event.dest, "CQ");
        assert_eq!(event.frame_type, "FT8");
        assert_eq!(event.snr_db, Some(-7.5));
        let ProtocolRecord::Generic(generic) = &event.protocol else {
            panic!("expected generic FT8 record");
        };
        assert_eq!(generic.protocol, "FT8");
        assert!(generic.fields.iter().any(|(k, _)| k == "Frequency"));
        assert!(
            generic
                .fields
                .iter()
                .any(|(k, v)| k == "SNR" && v == "-7.5 dB")
        );
        let spot = event.spot.expect("FT8 reception spot");
        assert_eq!(spot.mode, "FT8");
        assert_eq!(spot.callsign, "K1ABC");
        assert_eq!(spot.locator.as_deref(), Some("FN20"));
        assert_eq!(spot.audio_freq_hz, 1000.0);
        assert_eq!(spot.snr_db, -7.5);
        assert_eq!(spot.transmission_unix, 1_700_000_000.0);
    }

    #[test]
    fn reception_spot_rejects_unresolved_hashes_and_non_callsigns() {
        assert!(
            reception_spot(
                "WSPR",
                "<12345>",
                Some("FN42"),
                1500.0,
                -10.0,
                1_700_000_000.0
            )
            .is_none()
        );
        assert!(
            reception_spot(
                "JS8",
                "@ALLCALL",
                None,
                1500.0,
                -10.0,
                1_700_000_000.0
            )
            .is_none()
        );
        assert!(
            reception_spot("JS8", "JS8", None, 1500.0, -10.0, 1_700_000_000.0).is_none(),
            "mode-name fallback source must not be reported"
        );
        // Invalid grids are dropped rather than uploaded.
        let spot = reception_spot(
            "FT8",
            "K1ABC",
            Some("not-a-grid"),
            1000.0,
            -3.0,
            1_700_000_000.0,
        )
        .expect("valid call");
        assert_eq!(spot.locator, None);
    }

    #[test]
    fn ft8_event_cq_dx_uses_callsign_after_modifier() {
        let message = Ft8Message {
            time_s: 0.5,
            freq_hz: 950.3,
            message: "CQ DX LA9GX JO59".into(),
            payload: [0; 10],
            sync_score: 0.9,
            snr_db: -13.1,
        };
        let event = ft8_event(&message, 48_000, 1_700_000_000.0);
        assert_eq!(event.source, "LA9GX");
        assert_eq!(event.dest, "CQ");
        assert_eq!(event.summary, "CQ DX LA9GX JO59");
        let message = Ft8Message {
            time_s: 0.5,
            freq_hz: 1000.0,
            message: "CQ TEST K1ABC FN20".into(),
            payload: [0; 10],
            sync_score: 0.9,
            snr_db: -5.0,
        };
        let event = ft8_event(&message, 48_000, 1_700_000_000.0);
        assert_eq!(event.source, "K1ABC");
        assert_eq!(event.dest, "CQ");
    }

    #[test]
    fn mfsk16_text_engine_decodes_synthetic_signal() {
        let config = Mfsk16Config::default();
        let text = b"CQ DE K1ABC\r";
        let tones = wavecore::mfsk16::encode_mfsk16_symbols(text);
        let fs = AUDIO_RATE as f64;
        let baud = 15.625f64;
        let sep = (fs / baud).round() as usize;
        let total = tones.len() * sep + 2048;
        let mut audio = vec![0.0f32; total];
        let mut phase = 0.0f64;
        let two_pi = 2.0 * std::f64::consts::PI;
        for (k, &tone) in tones.iter().enumerate() {
            let freq = config.center_hz + (tone as f64 - 7.5) * baud;
            let start = k * sep;
            for i in 0..sep {
                phase += two_pi * freq / fs;
                if phase > two_pi {
                    phase -= two_pi;
                }
                audio[start + i] = (phase.sin() * 0.3) as f32;
            }
        }
        let mut engine = TextEngine::new(DecodeMode::Mfsk16);
        let events = engine.push(&audio, 0);
        let joined: String = events
            .iter()
            .map(|e| e.summary.as_str())
            .collect::<Vec<_>>()
            .join(" ");
        assert!(joined.contains("CQ DE K1ABC"), "decoded: {joined:?}");
        let ProtocolRecord::Generic(generic) = &events[0].protocol else {
            panic!("expected generic MFSK16 record");
        };
        assert_eq!(generic.protocol, "MFSK16");
    }

    #[test]
    fn thor16_text_engine_decodes_synthetic_signal() {
        let config = Thor16Config::default();
        let text = b"CQ DE K1ABC\r";
        let tones = wavecore::thor16::encode_thor16_symbols(text);
        let fs = AUDIO_RATE as f64;
        let baud = 15.625f64;
        let sep = (fs / baud).round() as usize;
        let total = tones.len() * sep + 2048;
        let mut audio = vec![0.0f32; total];
        let mut phase = 0.0f64;
        let two_pi = 2.0 * std::f64::consts::PI;
        for (k, &tone) in tones.iter().enumerate() {
            let freq = config.center_hz + (tone as f64 - 8.5) * baud;
            let start = k * sep;
            for i in 0..sep {
                phase += two_pi * freq / fs;
                if phase > two_pi {
                    phase -= two_pi;
                }
                audio[start + i] = (phase.sin() * 0.3) as f32;
            }
        }
        let mut engine = TextEngine::new(DecodeMode::Thor16);
        let events = engine.push(&audio, 0);
        let joined: String = events
            .iter()
            .map(|e| e.summary.as_str())
            .collect::<Vec<_>>()
            .join(" ");
        assert!(joined.contains("CQ DE K1ABC"), "decoded: {joined:?}");
        let ProtocolRecord::Generic(generic) = &events[0].protocol else {
            panic!("expected generic THOR16 record");
        };
        assert_eq!(generic.protocol, "THOR16");
    }

    #[test]
    fn dominoex_text_engine_decodes_synthetic_signal() {
        let config = DominoexConfig::default();
        let text = b"CQ DE K1ABC\r";
        let tones = wavecore::dominoex::encode_dominoex_symbols(text, DominoexVariant::Dominoex16);
        let fs = AUDIO_RATE as f64;
        let baud = 15.625f64;
        let sep = (fs / baud).round() as usize;
        let total = tones.len() * sep + 2048;
        let mut audio = vec![0.0f32; total];
        let mut phase = 0.0f64;
        let two_pi = 2.0 * std::f64::consts::PI;
        for (k, &tone) in tones.iter().enumerate() {
            let freq = config.center_hz + (tone as f64 - 8.5) * baud;
            let start = k * sep;
            for i in 0..sep {
                phase += two_pi * freq / fs;
                if phase > two_pi {
                    phase -= two_pi;
                }
                audio[start + i] = (phase.sin() * 0.3) as f32;
            }
        }
        let mut engine = TextEngine::new(DecodeMode::Dominoex16);
        let events = engine.push(&audio, 0);
        let joined: String = events
            .iter()
            .map(|e| e.summary.as_str())
            .collect::<Vec<_>>()
            .join(" ");
        assert!(joined.contains("CQ DE K1ABC"), "decoded: {joined:?}");
        let ProtocolRecord::Generic(generic) = &events[0].protocol else {
            panic!("expected generic DominoEX record");
        };
        assert_eq!(generic.protocol, "DominoEX16");
    }

    #[test]
    fn wefax_event_builds_image_record() {
        let image = WeFaxImage {
            time_s: 2.0,
            width: 4,
            height: 2,
            gray: vec![0, 64, 128, 255, 10, 20, 30, 40],
        };
        let event = wefax_event(image, 48_000);
        assert_eq!(event.frame_type, "WEFAX");
        assert_eq!(event.dest, "WEFAX");
        assert!(event.summary.contains("WEFAX 4×2"));
        assert_eq!(event.start_sample, 48_000 * 3);
        match &event.protocol {
            ProtocolRecord::WeFax(img) => {
                assert_eq!(img.width, 4);
                assert_eq!(img.gray[3], 255);
            }
            _ => panic!("expected WEFAX image record"),
        }
    }

    #[test]
    fn olivia_engine_decodes_synthetic_text() {
        let config = OliviaConfig::default();
        let text = b"CQ DE OLIVIA";
        let symbols = olivia::encode_olivia_symbols(text, &config);
        let fs = AUDIO_RATE as f64;
        let baud = config.bandwidth_hz / config.tones as f64;
        let sep = (fs / baud).round() as usize;
        let len = sep * 2;
        let lead_s = 0.2;
        let total = (8.0 * fs) as usize;
        let mut audio = vec![0.0f32; total];
        let shape: Vec<f32> = (0..len)
            .map(|i| {
                let x = 2.0 * std::f64::consts::PI * i as f64 / len as f64;
                (1.0 - x.cos()) as f32
            })
            .collect();
        let mut phases = [0.0f64; 64];
        for (k, &sym) in symbols.iter().enumerate() {
            let carrier = olivia::gray_code(sym) as usize;
            let tone_offset = (carrier as f64 - (config.tones as f64 - 1.0) / 2.0) * baud;
            let freq = config.center_hz + tone_offset;
            let start = (lead_s * fs) as usize + k * sep;
            if start + len > total {
                break;
            }
            let step = 2.0 * std::f64::consts::PI * freq / fs;
            for i in 0..len {
                phases[carrier] += step;
                if phases[carrier] > 2.0 * std::f64::consts::PI {
                    phases[carrier] -= 2.0 * std::f64::consts::PI;
                }
                audio[start + i] += (shape[i] * phases[carrier].sin() as f32) * 0.2;
            }
        }
        let mut engine = OliviaEngine::new(DecodeMode::Olivia);
        let events = engine.push(&audio, 0);
        assert!(!events.is_empty(), "expected an OLIVIA text event");
        let joined: String = events
            .iter()
            .map(|e| e.summary.as_str())
            .collect::<Vec<_>>()
            .join(" ");
        assert!(joined.contains("CQ DE OLIVIA"), "decoded: {joined:?}");
        let ProtocolRecord::Generic(generic) = &events[0].protocol else {
            panic!("expected generic OLIVIA record");
        };
        assert_eq!(generic.protocol, "OLIVIA");
        assert!(
            generic
                .fields
                .iter()
                .any(|(k, v)| k == "Mode" && v == "Olivia 16/500")
        );
    }

    #[test]
    fn contestia_engine_decodes_synthetic_text() {
        let config = OliviaConfig {
            contestia: true,
            ..OliviaConfig::default()
        };
        let text = b"CQ DE K1ABC";
        let symbols = olivia::encode_olivia_symbols(text, &config);
        let fs = AUDIO_RATE as f64;
        let baud = config.bandwidth_hz / config.tones as f64;
        let sep = (fs / baud).round() as usize;
        let len = sep * 2;
        let lead_s = 0.2;
        let total = (8.0 * fs) as usize;
        let mut audio = vec![0.0f32; total];
        let shape: Vec<f32> = (0..len)
            .map(|i| {
                let x = 2.0 * std::f64::consts::PI * i as f64 / len as f64;
                (1.0 - x.cos()) as f32
            })
            .collect();
        let mut phases = [0.0f64; 64];
        for (k, &sym) in symbols.iter().enumerate() {
            let carrier = olivia::gray_code(sym) as usize;
            let tone_offset = (carrier as f64 - (config.tones as f64 - 1.0) / 2.0) * baud;
            let freq = config.center_hz + tone_offset;
            let start = (lead_s * fs) as usize + k * sep;
            if start + len > total {
                break;
            }
            let step = 2.0 * std::f64::consts::PI * freq / fs;
            for i in 0..len {
                phases[carrier] += step;
                if phases[carrier] > 2.0 * std::f64::consts::PI {
                    phases[carrier] -= 2.0 * std::f64::consts::PI;
                }
                audio[start + i] += (shape[i] * phases[carrier].sin() as f32) * 0.2;
            }
        }
        let mut engine = OliviaEngine::new(DecodeMode::Contestia);
        let events = engine.push(&audio, 0);
        assert!(!events.is_empty(), "expected a CONTESTIA text event");
        let joined: String = events
            .iter()
            .map(|e| e.summary.as_str())
            .collect::<Vec<_>>()
            .join(" ");
        assert!(joined.contains("CQ DE K1ABC"), "decoded: {joined:?}");
        let ProtocolRecord::Generic(generic) = &events[0].protocol else {
            panic!("expected generic OLIVIA record");
        };
        assert_eq!(generic.protocol, "CONTESTIA");
        assert!(
            generic
                .fields
                .iter()
                .any(|(k, v)| k == "Mode" && v == "Contestia 16/500")
        );
    }

    #[test]
    fn lora_engine_decodes_synthetic_iq() {
        use wavecore::lora::encode_lora;
        let fs = 500_000.0;
        let config = LoraConfig::default();
        let payload = b"LoRa test";
        let mut samples = vec![(0.0f32, 0.0f32); (fs * 0.1) as usize];
        samples.extend(encode_lora(payload, fs, &config));
        samples.extend(vec![(0.0f32, 0.0f32); (fs * 0.2) as usize]);
        let mut options = ProtocolOptions::default();
        options.lora_sf = 7;
        options.lora_ldro = false;
        let mut engine = LoraEngine::new(&options);
        let block = IqBlock {
            channel_id: 1,
            start_sample: 0,
            sample_rate: fs,
            samples,
            center_hz: 0.0,
            offset_hz: 0.0,
        };
        let events = engine.push(&block);
        assert_eq!(events.len(), 1, "expected one LoRa event");
        assert_eq!(events[0].raw, payload);
        assert_eq!(events[0].frame_type, "LORA");
        // A second push without new signal must not emit a duplicate.
        let tail = IqBlock {
            channel_id: 1,
            start_sample: block.samples.len() as u64,
            sample_rate: fs,
            samples: vec![(0.0f32, 0.0f32); (fs * 0.25) as usize],
            center_hz: 0.0,
            offset_hz: 0.0,
        };
        let more = engine.push(&tail);
        assert!(more.is_empty(), "duplicate LoRa event emitted");
    }

    #[test]
    fn freedv_text_engine_locks_and_emits_status() {
        use wavecore::freedv::FreeDvMod;
        let mut modulator = FreeDvMod::new();
        let mut seed = 0x1357_9BDFu32;
        let mut audio48 = Vec::new();
        for _ in 0..250 {
            let mut bits = [0u8; 32];
            for b in bits.iter_mut() {
                seed = seed.wrapping_mul(1103515245).wrapping_add(12345);
                *b = ((seed >> 16) & 1) as u8;
            }
            for s in modulator.modulate(&bits) {
                let v = s * 0.02;
                for _ in 0..6 {
                    audio48.push(v);
                }
            }
        }
        let mut engine = FreeDvText::new();
        let events = engine.push(&audio48, 0);
        assert!(
            events
                .iter()
                .any(|e| e.summary.contains("FreeDV 1600") && e.frame_type == "FREEDV"),
            "expected FreeDV status event, got {} events",
            events.len()
        );
        assert!(
            events
                .iter()
                .any(|e| e.frame_type == "FREEDV-VOICE" && e.raw.len() == 7),
            "expected FreeDV 7-byte voice frames"
        );
    }

    #[test]
    fn lora_engine_decodes_implicit_header() {
        use wavecore::lora::encode_lora;
        let fs = 500_000.0;
        let payload = b"implicit";
        let mut options = ProtocolOptions::default();
        options.lora_implicit = true;
        options.lora_payload_len = payload.len() as u8;
        options.lora_coding_rate = 2;
        options.lora_crc = true;
        let tx_config = LoraConfig {
            bandwidth_hz: 125_000.0,
            sf: 7,
            coding_rate: 2,
            has_crc: true,
            implicit_header: true,
            implicit_payload_len: payload.len(),
            ..LoraConfig::default()
        };
        let mut samples = vec![(0.0f32, 0.0f32); (fs * 0.05) as usize];
        samples.extend(encode_lora(payload, fs, &tx_config));
        samples.extend(vec![(0.0f32, 0.0f32); (fs * 0.25) as usize]);
        let mut engine = LoraEngine::new(&options);
        let block = IqBlock {
            channel_id: 1,
            start_sample: 0,
            sample_rate: fs,
            samples,
            center_hz: 0.0,
            offset_hz: 0.0,
        };
        let events = engine.push(&block);
        assert_eq!(events.len(), 1, "expected one implicit LoRa event");
        assert_eq!(events[0].raw, payload);
    }

    #[test]
    fn ifkp_image_event_builds_image_record() {
        let image = IfkpImage {
            time_s: 1.5,
            mode: 'T',
            width: 2,
            height: 2,
            color: true,
            rgb: vec![10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120],
            complete: true,
            rows_done: 2,
        };
        let event = ifkp_image_event(&image, 48_000);
        assert_eq!(event.frame_type, "IFKP-IMG");
        assert!(matches!(event.protocol, ProtocolRecord::IfkpImage(_)));
        assert!(event.summary.contains("pic%") || event.summary.contains("IFKP image"));
        assert_eq!(event.raw.len(), 15);
        let mut preview = image.clone();
        preview.complete = false;
        preview.rows_done = 1;
        let pe = ifkp_image_event(&preview, 48_000);
        assert!(pe.summary.contains("preview"));
        assert!(pe.raw != event.raw);
    }

    #[test]
    fn jt9_event_builds_generic_record() {
        let msg = Jt9Message {
            time_s: 1.02,
            freq_hz: 1400.0,
            message: "K1ABC W9XYZ EN37".into(),
            sync: 12.5,
            payload: [1, 2, 3, 4, 5, 6, 7, 8, 9],
            snr_db: -7.5,
        };
        let event = jt9_event(&msg, 48_000, 1_700_000_000.0);
        assert_eq!(event.source, "W9XYZ");
        assert_eq!(event.dest, "K1ABC");
        assert_eq!(event.snr_db, Some(-7.5));
        assert_eq!(event.frame_type, "JT9");
        assert_eq!(event.summary, "K1ABC W9XYZ EN37");
        let ProtocolRecord::Generic(generic) = &event.protocol else {
            panic!("expected generic JT9 record");
        };
        assert_eq!(generic.protocol, "JT9");
        assert!(
            generic
                .fields
                .iter()
                .any(|(k, v)| k == "Frequency" && v == "1400.0 Hz")
        );
    }

    #[test]
    fn wspr_event_builds_generic_record() {
        let spot = WsprSpot {
            time_s: 1.02,
            freq_hz: 1500.0,
            snr_db: -12.0,
            drift_hz: 0.25,
            sync: 0.85,
            message: "K1ABC FN42 33".into(),
            callsign: "K1ABC".into(),
            grid: "FN42".into(),
            power_dbm: 33,
            payload: [0xF7, 0x0C, 0x23, 0x8B, 0x0D, 0x18, 0x40],
        };
        let event = wspr_event(&spot, 48_000, 1_700_000_000.0);
        assert_eq!(event.source, "K1ABC");
        assert_eq!(event.dest, "WSPR");
        assert_eq!(event.frame_type, "WSPR");
        assert_eq!(event.summary, "K1ABC FN42 33");
        let mut hashed = spot.clone();
        hashed.callsign = "<12345>".into();
        let hashed_event = wspr_event(&hashed, 48_000, 1_700_000_000.0);
        assert!(hashed_event.spot.is_none(), "unresolved hash must not be reportable");
        let ProtocolRecord::Generic(generic) = &event.protocol else {
            panic!("expected generic WSPR record");
        };
        assert_eq!(generic.protocol, "WSPR");
        assert!(
            generic
                .fields
                .iter()
                .any(|(k, v)| k == "Grid" && v == "FN42")
        );
        assert!(
            generic
                .fields
                .iter()
                .any(|(k, v)| k == "Power" && v == "33 dBm")
        );
        assert_eq!(
            generic.position,
            Some(maidenhead_to_latlon("FN42").unwrap())
        );
        assert_eq!(event.snr_db, Some(-12.0));
        assert_eq!(event.start_sample, 48_000 + 48_960);
        let report = event.spot.expect("WSPR reception spot");
        assert_eq!(report.mode, "WSPR");
        assert_eq!(report.callsign, "K1ABC");
        assert_eq!(report.locator.as_deref(), Some("FN42"));
        assert_eq!(report.audio_freq_hz, 1500.0);
        assert_eq!(report.snr_db, -12.0);
        assert_eq!(report.transmission_unix, 1_700_000_000.0);
    }


    #[test]
    fn maidenhead_locators_map_to_square_centres() {
        let (lat, lon) = maidenhead_to_latlon("FN42").unwrap();
        assert!((lat - 42.5).abs() < 1e-6 && (lon + 71.0).abs() < 1e-6);
        let (lat, lon) = maidenhead_to_latlon("IO91wm").unwrap();
        assert!((lat - 51.520833).abs() < 1e-4 && (lon + 0.125).abs() < 1e-4);
        assert!(maidenhead_to_latlon("RR73").is_some()); // valid alphabetically
        assert!(find_maidenhead_position("G4LPP F4FRG RR73").is_none());
        let (grid, (lat, lon)) = find_maidenhead_position("CQ K1ABC FN42").unwrap();
        assert_eq!(grid, "FN42");
        assert!((lat - 42.5).abs() < 1e-6 && (lon + 71.0).abs() < 1e-6);
        assert!(maidenhead_to_latlon("FN4").is_none());
        assert!(maidenhead_to_latlon("SN42").is_none());
    }

    #[test]
    fn ftx_hash_table_resolves_wsjtx_nonstandard_callsign_hashes() {
        let mut table = FtxHashTable::default();
        // Standard sender is learned from an ordinary message.
        assert_eq!(
            resolve_ftx_callsigns_with("CQ F5RRS JN36", &mut table),
            "CQ F5RRS JN36"
        );
        // Type 4: full compound destination plus 12-bit hash of the sender.
        let resolved = resolve_ftx_callsigns_with("CT8/DM9EE <12:314> 73", &mut table);
        assert_eq!(resolved, "CT8/DM9EE F5RRS 73");
        // The full compound callsign now resolves its 22-bit hash in type 1.
        let resolved = resolve_ftx_callsigns_with("<11828E> F5RRS R-15", &mut table);
        assert_eq!(resolved, "CT8/DM9EE F5RRS R-15");
        // RX27NY is nonstandard (four-character prefix ending in a second
        // digit) and appears full only in a type-4 message.
        assert_eq!(
            resolve_ftx_callsigns_with("IK0HBN JN62", &mut table),
            "IK0HBN JN62"
        );
        let resolved = resolve_ftx_callsigns_with("RX27NY <12:DF1> 73", &mut table);
        assert_eq!(resolved, "RX27NY IK0HBN 73");
        let resolved = resolve_ftx_callsigns_with("<2242E8> IK0HBN -08", &mut table);
        assert_eq!(resolved, "RX27NY IK0HBN -08");
        // Unknown hashes stay visible rather than being dropped.
        assert_eq!(
            resolve_ftx_callsigns_with("<ABCDEF> K1ABC FN20", &mut table),
            "<ABCDEF> K1ABC FN20"
        );
    }

    #[test]
    fn grid_like_callsign_is_not_mistaken_for_a_locator() {
        // PI75TS is a valid special-event callsign and also a syntactically
        // valid 6-character Maidenhead locator (Indonesia).  It must not
        // become the position of the sender G6MTI.
        let payload = [0x63, 0xC0, 0x00, 0x00, 0x01, 0xF4, 0xB8, 0xDC, 0x67, 0xA3];
        let message = Ft8Message {
            time_s: 0.6,
            freq_hz: 1321.875,
            message: "PI75TS G6MTI 73".into(),
            payload,
            sync_score: 0.8,
            snr_db: -8.0,
        };
        let event = ft8_event(&message, 48_000, 1_700_000_000.0);
        assert_eq!(event.source, "G6MTI");
        assert_eq!(event.dest, "PI75TS");
        let ProtocolRecord::Generic(generic) = &event.protocol else {
            panic!("expected generic FT8");
        };
        assert_eq!(generic.position, None);
        assert!(!generic.fields.iter().any(|(k, _)| k == "Grid"));
        assert!(event.spot.as_ref().is_some_and(|spot| spot.locator.is_none()));

        // A real locator in the same message shape is still accepted.
        let message = Ft8Message {
            message: "PI75TS G6MTI IO81".into(),
            ..message
        };
        let event = ft8_event(&message, 48_000, 1_700_000_000.0);
        let ProtocolRecord::Generic(generic) = &event.protocol else {
            panic!("expected generic FT8");
        };
        assert_eq!(
            generic.position,
            Some(maidenhead_to_latlon("IO81").unwrap())
        );
        assert_eq!(
            find_maidenhead_position_excluding("PI75TS G6MTI 73", &["G6MTI", "PI75TS"]),
            None
        );
    }

    #[test]
    fn directed_ft8_message_attributes_sender_and_grid() {
        let message = Ft8Message {
            time_s: 0.6,
            freq_hz: 1500.0,
            message: "F4FRG G4LPP RR73".into(),
            payload: [8, 221, 7, 144, 72, 113, 32, 31, 157, 73],
            sync_score: 0.8,
            snr_db: 20.0,
        };
        let event = ft8_event(&message, 48_000, 1_700_000_000.0);
        assert_eq!(event.source, "G4LPP", "directed message sender is token 1");
        assert_eq!(event.dest, "F4FRG");
        assert_eq!(event.snr_db, Some(20.0));
        let message = Ft8Message {
            time_s: 0.6,
            freq_hz: 1500.0,
            message: "CQ K1ABC FN42".into(),
            payload: [1, 2, 3, 4, 5, 6, 7, 8, 9, 10],
            sync_score: 0.8,
            snr_db: -4.0,
        };
        let event = ft8_event(&message, 48_000, 1_700_000_000.0);
        assert_eq!(event.source, "K1ABC");
        assert_eq!(event.dest, "CQ");
        let ProtocolRecord::Generic(generic) = &event.protocol else {
            panic!("expected generic FT8");
        };
        assert_eq!(
            generic.position,
            Some(maidenhead_to_latlon("FN42").unwrap())
        );
        assert!(
            generic
                .fields
                .iter()
                .any(|(k, v)| k == "Grid" && v == "FN42")
        );
    }

    #[test]
    fn js8_event_uses_sender_and_maidenhead_position() {
        let msg = Js8Message {
            time_s: 0.4,
            freq_hz: 1500.0,
            frame: "ABCDEFGHIJKL".into(),
            message: "G4ABC: @HB HEARTBEAT IO91".into(),
            i3bit: 0,
            symbols: [0; 12],
            sync_score: 0.7,
            snr_db: -8.0,
        };
        let event = js8_event(&msg, 48_000, 1_700_000_000.0);
        assert_eq!(event.source, "G4ABC");
        assert_eq!(event.snr_db, Some(-8.0));
        let spot = event.spot.expect("JS8 reception spot");
        assert_eq!(spot.mode, "JS8");
        assert_eq!(spot.callsign, "G4ABC");
        assert_eq!(spot.locator.as_deref(), Some("IO91"));
        assert_eq!(spot.audio_freq_hz, 1500.0);
        assert_eq!(spot.transmission_unix, 1_700_000_000.0);
        let ProtocolRecord::Generic(generic) = &event.protocol else {
            panic!("expected generic JS8");
        };
        assert_eq!(
            generic.position,
            Some(maidenhead_to_latlon("IO91").unwrap())
        );
    }

    #[test]
    fn adsb_iq_engine_decodes_synthetic_frame() {
        let hex = "8D4840D6202CC371C32CE0576098";
        let mut frame = [0u8; 14];
        for i in 0..14 {
            frame[i] = u8::from_str_radix(&hex[i * 2..i * 2 + 2], 16).unwrap();
        }
        let fs = 4_000_000.0f64;
        let mut samples = vec![(0.0f32, 0.0f32); 8000];
        let start = 400usize;
        for pulse_us in [0.0f64, 1.0, 3.5, 4.5] {
            let a = start + (pulse_us * fs / 1e6).round() as usize;
            let len = (0.5 * fs / 1e6).round().max(1.0) as usize;
            for sample in samples.iter_mut().skip(a).take(len) {
                *sample = (1.0, 0.0);
            }
        }
        let data_start = start + 32usize;
        for bit in 0..112usize {
            let byte = frame[bit / 8];
            let value = (byte >> (7 - (bit % 8))) & 1 != 0;
            let base = data_start + bit * 4;
            let offset = if value { 0 } else { 2 };
            for sample in samples.iter_mut().skip(base + offset).take(2) {
                *sample = (1.0, 0.0);
            }
        }
        let block = IqBlock {
            channel_id: 1,
            start_sample: 0,
            sample_rate: fs,
            samples,
            center_hz: 1090_000_000.0,
            offset_hz: 0.0,
        };
        let mut engine = AdsBEngine::new();
        let events = engine.push(&block);
        assert_eq!(events.len(), 1);
        let ProtocolRecord::Generic(generic) = &events[0].protocol else {
            panic!("expected generic ADS-B record");
        };
        assert_eq!(generic.protocol, "ADS-B");
        assert!(
            events[0].summary.contains("KLM1023"),
            "{}",
            events[0].summary
        );
    }

    #[test]
    fn decimate_4_carries_partial_groups() {
        let mut rem = Vec::new();
        assert!(decimate_4(&mut rem, &[1.0, 2.0, 3.0]).is_empty());
        assert_eq!(rem, vec![1.0, 2.0, 3.0]);
        let out = decimate_4(&mut rem, &[4.0, 5.0, 6.0, 7.0]);
        assert_eq!(out, vec![2.5]);
        assert_eq!(rem, vec![5.0, 6.0, 7.0]);
        let out = decimate_4(&mut rem, &[8.0, 9.0]);
        assert_eq!(out, vec![6.5]);
        assert_eq!(rem, vec![9.0]);
    }

    #[test]
    fn sstv_engine_decodes_fsk_callsign_id() {
        let fs = AUDIO_RATE;
        let mut audio = Vec::new();
        let mut phase = 0.0f64;
        let mut tone = |audio: &mut Vec<f32>, hz: f64, dur: f64| {
            let n = (dur * fs).round() as usize;
            let w = 2.0 * std::f64::consts::PI * hz / fs as f64;
            for _ in 0..n {
                phase += w;
                audio.push((phase.sin() * 0.5) as f32);
            }
        };
        tone(&mut audio, 1500.0, 0.12);
        tone(&mut audio, 2100.0, 0.10);
        tone(&mut audio, 1900.0, 0.018);
        let call = "W1AW";
        let mut symbols = Vec::new();
        let mut checksum = 0u8;
        for ch in call.chars() {
            let sym = (ch as u8).wrapping_sub(0x20) & 0x3F;
            checksum ^= sym;
            symbols.push(sym);
        }
        let mut frame = vec![0x2Au8];
        frame.extend_from_slice(&symbols);
        frame.push(0x01);
        frame.push(checksum);
        for sym in frame {
            for b in 0..6 {
                let bit = (sym >> b) & 1 != 0;
                tone(&mut audio, if bit { 1900.0 } else { 2100.0 }, 1.0 / 45.4545);
            }
        }
        let mut engine = SstvEngine::new(&ProtocolOptions::default(), None);
        let mut events = Vec::new();
        for block in audio.chunks(512) {
            events.extend(engine.push(block, 0));
        }
        let event = events
            .iter()
            .find(|e| matches!(&e.protocol, ProtocolRecord::Generic(g) if g.protocol == "SSTV-ID"))
            .expect("SSTV-ID event");
        assert_eq!(event.summary, call);
    }

    #[test]
    fn sstv_engine_decodes_avt_header() {
        let fs = AUDIO_RATE;
        let mut audio = Vec::new();
        let mut phase = 0.0f64;
        let mut tone = |audio: &mut Vec<f32>, hz: f64, dur: f64| {
            let n = (dur * fs).round() as usize;
            let w = 2.0 * std::f64::consts::PI * hz / fs as f64;
            for _ in 0..n {
                phase += w;
                audio.push((phase.sin() * 0.5) as f32);
            }
        };
        tone(&mut audio, 1900.0, 0.010);
        let code = 0x40BFu16; // high 0x40 -> mode 2, position 0; low complement 0xBF
        for shift in (0..16).rev() {
            let bit = (code >> shift) & 1 != 0;
            tone(
                &mut audio,
                if bit { 2000.0 } else { 1800.0 },
                wavecore::avt::BITTIME_S,
            );
        }
        let mut engine = SstvEngine::new(&ProtocolOptions::default(), None);
        let mut events = Vec::new();
        for block in audio.chunks(512) {
            events.extend(engine.push(block, 0));
        }
        let event = events
            .iter()
            .find(|e| matches!(&e.protocol, ProtocolRecord::Generic(g) if g.protocol == "AVT-HDR"))
            .expect("AVT-HDR event");
        assert!(
            event.summary.contains("mode 2 position 0"),
            "{}",
            event.summary
        );
        assert!(matches!(
            &event.protocol,
            ProtocolRecord::Generic(g)
                if g.fields.iter().any(|(k, v)| k == "Code" && v == "0x40BF")
        ));
    }

    #[test]
    fn ermes_event_formats_pager_fields() {
        let msg = ErmesMessage {
            time_s: 0.25,
            address: 0x318E40,
            number: 7,
            batch: 0,
            category: "alpha".to_owned(),
            text: "ERMES TEST".to_owned(),
            urgent: false,
            alert: 3,
            corrected_errors: 2,
            bit_errors: 0,
            country: 8,
            operator: 0,
            paging_area: 0,
            cycle: 12,
            ssn: 3,
            external_opid: None,
            ait: None,
            link_counter: None,
            data_bits: 7,
            charset: None,
            ctap: None,
            remote: None,
            complete: true,
            group_members: Vec::new(),
        };
        let event = ermes_event(&msg, 10_000);
        assert_eq!(event.summary, "ERMES TEST");
        assert_eq!(event.frame_type, "ALPHA");
        assert_eq!(event.source, "318E40");
        assert_eq!(event.dest, "ERMES A");
        assert!(event.corrected);
        assert_eq!(event.flips, 2);
        assert!(event.protocol.is_pager());
        assert_eq!(event.protocol.name(), "ERMES");
    }

    #[test]
    fn fsq_image_event_builds_image_record() {
        let image = FsqImage {
            time_s: 1.5,
            mode: 'm',
            width: 120,
            height: 150,
            color: false,
            rgb: vec![128; 120 * 150 * 3],
            complete: true,
            rows_done: 150,
        };
        let event = fsq_image_event(&image, 48_000);
        assert!(event.summary.contains("FSQ image 'm'"));
        assert_eq!(event.frame_type, "FSQ-IMG");
        assert_eq!(event.protocol.name(), "FSQ");
        assert!(matches!(event.protocol, ProtocolRecord::FsqImage(_)));
        assert!(!event.payload.contains("bytes"));
    }

    #[test]
    fn wwv_engine_decodes_iq_envelope_frame() {
        let mut symbols = [0u8; 60];
        for &p in &[0usize, 9, 19, 29, 39, 49, 59] {
            symbols[p] = 2;
        }
        let put = |symbols: &mut [u8; 60], positions: &[(usize, u32)], mut value: u32| {
            for &(pos, w) in positions.iter().rev() {
                if value >= w {
                    symbols[pos] = 1;
                    value -= w;
                }
            }
        };
        // 2026-12-18 (DOY 352) 09:30, DUT1 +0.1, DST1 set.
        put(&mut symbols, &[(4, 1), (5, 2), (6, 4), (7, 8)], 6);
        put(&mut symbols, &[(51, 10), (52, 20), (53, 40), (54, 80)], 20);
        put(&mut symbols, &[(10, 1), (11, 2), (12, 4), (13, 8)], 0);
        put(&mut symbols, &[(15, 10), (16, 20), (17, 40)], 30);
        put(&mut symbols, &[(20, 1), (21, 2), (22, 4), (23, 8)], 9);
        put(&mut symbols, &[(25, 10), (26, 20)], 0);
        put(&mut symbols, &[(30, 1), (31, 2), (32, 4), (33, 8)], 2);
        put(&mut symbols, &[(35, 10), (36, 20), (37, 40), (38, 80)], 50);
        put(&mut symbols, &[(40, 100), (41, 200)], 300);
        symbols[2] = 1;
        symbols[50] = 1;
        put(&mut symbols, &[(56, 1), (57, 2), (58, 4)], 1);

        let rate = 8_000.0f64;
        let marker_start = 1.0f64;
        let total = (62.0 * rate) as usize;
        let mut samples = Vec::with_capacity(total);
        for i in 0..total {
            let t = i as f64 / rate;
            let mut amp = 0.03f64;
            let mut tone = 0.0f64;
            if t < marker_start {
                if (0.03..0.8).contains(&t) {
                    amp = 0.18;
                }
            } else if t < marker_start + 1.0 {
                let rel = t - marker_start;
                amp = 0.0;
                if (0.0..0.8).contains(&rel) {
                    tone = 0.5 * (2.0 * std::f64::consts::PI * 1000.0 * rel).sin();
                }
            } else {
                let rel_total = t - (marker_start + 1.0);
                let second = ((rel_total.floor() as usize) + 1).min(59);
                let rel = rel_total - rel_total.floor();
                let drop = match symbols[second] {
                    0 => 0.2,
                    1 => 0.5,
                    _ => 0.8,
                };
                if rel >= 0.03 && rel < drop {
                    amp = 0.18;
                }
            }
            let env = 1.0 + amp * (2.0 * std::f64::consts::PI * 100.0 * t).sin() + tone;
            samples.push((env as f32, 0.0f32));
        }

        let mut engine = WwvEngine::new();
        let mut events = Vec::new();
        let chunk = 1_600usize;
        let mut start = 0u64;
        for part in samples.chunks(chunk) {
            let block = IqBlock {
                channel_id: 1,
                start_sample: start,
                sample_rate: rate,
                samples: part.to_vec(),
                center_hz: 10_000_000.0,
                offset_hz: 0.0,
            };
            events.extend(engine.push(&block));
            start += part.len() as u64;
        }
        assert_eq!(events.len(), 1);
        let event = &events[0];
        assert_eq!(event.source, "WWV");
        assert_eq!(event.frame_type, "WWV");
        assert!(
            event.summary.contains("2026-12-18 Fri 09:30 UTC"),
            "{}",
            event.summary
        );
        assert!(event.summary.starts_with("WWV "), "{}", event.summary);
        assert!(matches!(
            &event.protocol,
            ProtocolRecord::Generic(g)
                if g.protocol == "WWV" && g.fields.iter().any(|(k, v)| k == "Station" && v == "WWV")
        ));
    }

    #[test]
    fn freedv700c_text_engine_emits_voice_frames() {
        use wavecore::cohpsk::{COHPSK_BITS_PER_FRAME, COHPSK_FS, CohpskMod, test_bits_coh_frame};
        let mut tx = CohpskMod::new();
        let tx_frames: Vec<[u8; COHPSK_BITS_PER_FRAME]> =
            (0..50).map(test_bits_coh_frame).collect();
        let mut c7500 = Vec::new();
        for bits in &tx_frames {
            c7500.extend(tx.modulate(bits));
        }
        // 7500 -> 8000 Hz real audio, then expand 8 kHz -> 48 kHz (x6).
        let step = COHPSK_FS as f64 / 8_000.0;
        let mut audio48 = Vec::new();
        let mut next_t = 0.0f64;
        for i in 0..c7500.len().saturating_sub(1) {
            let idx = i as f64;
            while next_t <= idx + 1e-9 {
                let frac = (next_t - idx) as f32;
                let re = c7500[i].0 + (c7500[i + 1].0 - c7500[i].0) * frac;
                for _ in 0..6 {
                    audio48.push(re);
                }
                next_t += step;
            }
        }
        let mut engine = FreeDv700Text::new();
        let mut events = Vec::new();
        for chunk in audio48.chunks(2_400) {
            events.extend(engine.push(chunk, 0));
        }
        assert!(
            events
                .iter()
                .any(|e| e.frame_type == "FREEDV700-VOICE" && e.raw.len() == 8),
            "no 700C voice frame emitted"
        );
        assert!(
            events.iter().any(|e| e.frame_type == "FREEDV700"),
            "no 700C lock status emitted"
        );
    }

    fn cw_test_audio(text: &str, trailing_s: f64) -> Vec<f32> {
        let fs = AUDIO_RATE as f64;
        let wpm = 18.0f32;
        let unit = (fs * 1.2 / wpm as f64) as usize;
        let mut level = Vec::new();
        let mut key = |on: bool, n: usize| {
            level.extend(std::iter::repeat_n(if on { 0.5f32 } else { 0.0f32 }, n));
        };
        for (wi, word) in text.split(' ').enumerate() {
            if wi > 0 {
                key(false, unit * 7);
            }
            for (ci, ch) in word.chars().enumerate() {
                if ci > 0 {
                    key(false, unit * 3);
                }
                let code = match ch {
                    'T' => "-",
                    'E' => ".",
                    'S' => "...",
                    _ => continue,
                };
                for (ei, el) in code.chars().enumerate() {
                    if ei > 0 {
                        key(false, unit);
                    }
                    key(true, if el == '.' { unit } else { unit * 3 });
                }
            }
        }
        key(false, (fs * trailing_s) as usize);
        let w = 2.0 * std::f64::consts::PI * 700.0 / fs;
        let mut phase = 0.0f64;
        level
            .into_iter()
            .map(|a| {
                phase += w;
                (phase.sin() * a as f64) as f32
            })
            .collect()
    }

    #[test]
    fn fmt_decoder_uses_protocol_options_expected_tone() {
        let options = ProtocolOptions {
            fmt_expected_hz: 800.0,
            fmt_window_s: 0.5,
            ..ProtocolOptions::default()
        };
        let mut engine = TextEngine::new_with_options(DecodeMode::Fmt, &options);
        let fs = AUDIO_RATE;
        let actual = 800.4_f64;
        let samples: Vec<f32> = (0..(fs as usize * 2))
            .map(|i| (2.0 * std::f64::consts::PI * actual * i as f64 / fs).sin() as f32 * 0.5)
            .collect();
        let mut events = Vec::new();
        for (chunk_idx, chunk) in samples.chunks(1_024).enumerate() {
            events.extend(engine.push(chunk, (chunk_idx * 1_024) as u64));
        }
        assert!(!events.is_empty(), "FMT emitted no measurement");
        let summary = &events[0].summary;
        assert!(summary.starts_with("800."), "{summary}");
        assert!(summary.contains("(+0."), "{summary}");

        // The default expected tone (1000 Hz) must ignore the 800 Hz signal.
        let mut default_engine = TextEngine::new(DecodeMode::Fmt);
        let mut none = Vec::new();
        for (chunk_idx, chunk) in samples.chunks(1_024).enumerate() {
            none.extend(default_engine.push(chunk, (chunk_idx * 1_024) as u64));
        }
        assert!(none.is_empty(), "800 Hz tone matched default FMT");
    }

    #[test]
    fn text_engine_flush_emits_pending_cw_line() {
        // Trailing pause longer than a character gap (finishes the last
        // letter) but shorter than the line gap, so push must not emit yet.
        let audio = cw_test_audio("TEST", 0.3);
        let mut engine = TextEngine::new(DecodeMode::Cw);
        let mut events = Vec::new();
        for (i, chunk) in audio.chunks(1_024).enumerate() {
            events.extend(engine.push(chunk, (i * 1_024) as u64));
        }
        assert!(events.is_empty(), "line emitted before flush");
        let flushed = engine.flush(0);
        let joined: String = flushed
            .iter()
            .map(|e| e.summary.as_str())
            .collect::<Vec<_>>()
            .join(" ");
        assert!(
            joined.contains("TEST"),
            "flush lost pending CW line: {joined:?}"
        );
    }

    #[test]
    fn decode_thread_flushes_pending_cw_line_on_stop() {
        let (audio_tx, audio_rx) = std::sync::mpsc::channel();
        let (event_tx, event_rx) = std::sync::mpsc::channel();
        let snr = Arc::new(parking_lot::Mutex::new(crate::dsp::SnrHistory::new(1_800)));
        let mut handle = spawn(
            audio_rx,
            event_tx,
            DecodeConfig {
                mode: DecodeMode::Cw,
                ..Default::default()
            },
            snr,
            2,
            Arc::new(AtomicU64::new(1)),
            Arc::new(AtomicU64::new(f64::NAN.to_bits())),
            None,
        );
        let audio = cw_test_audio("TEST", 0.3);
        let mut start = 0usize;
        for chunk in audio.chunks(1_024) {
            audio_tx
                .send(AudioBlock {
                    channel_id: 2,
                    start_sample: start as u64,
                    samples: chunk.to_vec(),
                    center_hz: 7_000_000.0,
                    offset_hz: 0.0,
                })
                .expect("audio queue");
            start += chunk.len();
        }
        drop(audio_tx);
        // Stop the decoder thread, which joins after flushing pending lines.
        handle.stop();
        let packets: Vec<_> = event_rx.try_iter().collect();
        assert!(
            packets
                .iter()
                .any(|p| p.protocol.name() == "CW" && p.aprs.summary.contains("TEST")),
            "decode thread did not flush pending CW line on stop"
        );
    }

    #[test]
    fn olivia_engine_flush_decodes_short_tail() {
        let config = OliviaConfig::default();
        let text = b"CQ DE OLIVIA";
        let symbols = olivia::encode_olivia_symbols(text, &config);
        let fs = AUDIO_RATE as f64;
        let baud = config.bandwidth_hz / config.tones as f64;
        let sep = (fs / baud).round() as usize;
        let len = sep * 2;
        let lead_s = 0.2;
        let total = (7.5 * fs) as usize; // less than the 8 s decode window
        let mut audio = vec![0.0f32; total];
        let shape: Vec<f32> = (0..len)
            .map(|i| {
                let x = 2.0 * std::f64::consts::PI * i as f64 / len as f64;
                (1.0 - x.cos()) as f32
            })
            .collect();
        let mut phases = [0.0f64; 64];
        for (k, &sym) in symbols.iter().enumerate() {
            let carrier = olivia::gray_code(sym) as usize;
            let tone_offset = (carrier as f64 - (config.tones as f64 - 1.0) / 2.0) * baud;
            let freq = config.center_hz + tone_offset;
            let start = (lead_s * fs) as usize + k * sep;
            if start + len > total {
                break;
            }
            let step = 2.0 * std::f64::consts::PI * freq / fs;
            for i in 0..len {
                phases[carrier] += step;
                if phases[carrier] > 2.0 * std::f64::consts::PI {
                    phases[carrier] -= 2.0 * std::f64::consts::PI;
                }
                audio[start + i] += (shape[i] * phases[carrier].sin() as f32) * 0.2;
            }
        }
        let mut engine = OliviaEngine::new(DecodeMode::Olivia);
        let mut events = Vec::new();
        for (i, chunk) in audio.chunks(4_800).enumerate() {
            events.extend(engine.push(chunk, (i * 4_800) as u64));
        }
        assert!(events.is_empty(), "short tail emitted before flush");
        let flushed = engine.flush();
        let joined: String = flushed
            .iter()
            .map(|e| e.summary.as_str())
            .collect::<Vec<_>>()
            .join(" ");
        assert!(
            joined.contains("CQ DE OLIVIA"),
            "flush lost the partial Olivia window: {joined:?}"
        );
    }
    #[test]
    fn ism_engine_decodes_current_cost_iq() {
        const RATE: f64 = 250_000.0;
        let payload = [0x0f, 0x80, 0x80, 0xce, 0x00, 0x00, 0x00, 0x00];
        let to_bits = |bytes: &[u8]| -> Vec<u8> {
            bytes
                .iter()
                .flat_map(|&b| (0..8).rev().map(move |s| (b >> s) & 1))
                .collect()
        };
        let classic = to_bits(&[0xcc, 0xcc, 0xcc, 0xce, 0x91, 0x5d]);
        let mut bits = vec![0u8; 20];
        bits.extend_from_slice(&classic[..45]);
        for bit in to_bits(&payload) {
            if bit != 0 {
                bits.extend_from_slice(&[0, 1]);
            } else {
                bits.extend_from_slice(&[1, 0]);
            }
        }
        let n = (2.0 * RATE) as usize;
        let mut samples = vec![(0.0f32, 0.0f32); n];
        let mut phase = 0.0f64;
        let period = 250.0e-6;
        let active_n = ((bits.len() as f64 * period) * RATE) as usize;
        for (i, s) in samples.iter_mut().enumerate() {
            let noise_i = ((i % 97) as f32 / 97.0 - 0.5) * 0.02;
            let noise_q = ((i % 89) as f32 / 89.0 - 0.5) * 0.02;
            if i < active_n {
                let idx = ((i as f64 / RATE / period).floor() as usize).min(bits.len() - 1);
                let freq = if bits[idx] != 0 { 30_000.0 } else { -30_000.0 };
                phase += 2.0 * std::f64::consts::PI * freq / RATE;
                *s = (phase.cos() as f32 + noise_i, phase.sin() as f32 + noise_q);
            } else {
                *s = (noise_i, noise_q);
            }
        }
        let block = IqBlock {
            channel_id: 1,
            start_sample: 0,
            sample_rate: RATE,
            samples,
            center_hz: 433_920_000.0,
            offset_hz: 0.0,
        };
        let mut engine = IsmEngine::new();
        let events = engine.push(&block);
        assert_eq!(events.len(), 1);
        let event = &events[0];
        assert!(event.summary.contains("206 W"), "{}", event.summary);
        assert_eq!(event.source, "3968");
        assert_eq!(event.dest, "CurrentCost-TX");
        assert!(matches!(
            &event.protocol,
            ProtocolRecord::Generic(g) if g.protocol == "CurrentCost"
        ));
    }

    fn test_dvb_engine(program: u16, monitored: bool) -> (DvbTEngine, Arc<DvbTHub>) {
        let mask = Arc::new(AtomicU64::new(if monitored { 1u64 << 1 } else { 0 }));
        let hub = DvbTHub::new(1, mask);
        hub.update_services(&[wavecore::ts::ServiceInfo {
            program_number: program,
            pmt_pid: 0x100,
            pcr_pid: Some(100),
            streams: vec![wavecore::ts::StreamInfo {
                pid: 101,
                stream_type: 0x11,
                kind: wavecore::ts::StreamKind::Audio,
                language: None,
            }],
            name: Some("Test".to_owned()),
            provider: None,
        }]);
        hub.select_program(program);
        if !monitored {
            hub.monitor_mask.store(0, Ordering::Relaxed);
        }
        let mut engine = DvbTEngine::new(hub.clone());
        engine.applied_program = program;
        (engine, hub)
    }

    #[test]
    fn dvbt_take_audio_emits_raw_pts_chunks_with_timeline() {
        let (mut engine, hub) = test_dvb_engine(7, true);
        let samples: Vec<f32> = (0..2048).map(|i| i as f32 * 0.001).collect();
        engine
            .pending_audio
            .push_back((7, Some(90_000), samples.clone()));
        let chunks = engine.take_audio();
        assert_eq!(chunks.len(), 1);
        assert_eq!(chunks[0].timeline.program(), 7);
        assert_eq!(chunks[0].pts, Some(90_000));
        assert_eq!(chunks[0].samples, samples);
        assert!(Arc::ptr_eq(&chunks[0].timeline, &hub.timeline_for(7)));
        // Decode thread no longer pads or trims: the mixer owns alignment.
        assert!(engine.take_audio().is_empty());
    }

    #[test]
    fn dvbt_take_audio_drops_when_unmonitored() {
        let (mut engine, _hub) = test_dvb_engine(7, false);
        engine
            .pending_audio
            .push_back((7, Some(90_000), vec![0.25; 8]));
        assert!(engine.take_audio().is_empty());
        assert!(engine.pending_audio.is_empty());
    }

    #[test]
    fn dvbt_engine_pipeline_smoke() {
        let Ok(path) = std::env::var("DVBT_TEST_IQ") else {
            return;
        };
        let file = std::fs::File::open(&path).expect("open dvbt test iq");
        let mut reader = std::io::BufReader::new(file);
        let mask = Arc::new(std::sync::atomic::AtomicU64::new(0));
        let hub = DvbTHub::new(1, mask);
        hub.set_video_active(true);
        let mut engine = DvbTEngine::new(hub.clone());
        let mut raw = vec![0u8; 1 << 18];
        let mut pos = 0u64;
        let mut selected = false;
        use std::io::Read;
        let mut audio: Vec<f32> = Vec::new();
        // Read ~4 s of the 10 MS/s capture.
        while pos < 100_000_000 {
            let n = reader.read(&mut raw).expect("read iq");
            if n == 0 {
                break;
            }
            let mut samples = Vec::with_capacity(n / 4);
            for c in raw[..n - n % 4].chunks_exact(4) {
                let i = i16::from_le_bytes([c[0], c[1]]) as f32 / 32768.0;
                let q = i16::from_le_bytes([c[2], c[3]]) as f32 / 32768.0;
                samples.push((i, q));
            }
            let count = samples.len() as u64;
            let block = IqBlock {
                channel_id: 1,
                start_sample: pos,
                sample_rate: 10_000_000.0,
                samples,
                center_hz: 561_947_550.0,
                offset_hz: 0.0,
            };
            engine.push(&block);
            for chunk in engine.take_audio() {
                audio.extend(chunk.samples);
            }
            pos += count;
            if !selected && pos > 15_000_000 {
                let programs = hub.programs();
                eprintln!("programs: {}", programs.len());
                assert!(!programs.is_empty(), "service list discovered");
                if let Some(p) = programs.iter().find(|p| p.playable()) {
                    hub.select_program(p.program_number);
                    selected = true;
                }
            }
        }
        // Drain audio whose PCR-paced playout time falls after the last push;
        // stay within the late-drop window by polling as each chunk matures.
        for _ in 0..60 {
            std::thread::sleep(std::time::Duration::from_millis(10));
            for chunk in engine.take_audio() {
                audio.extend(chunk.samples);
            }
        }
        eprintln!("audio samples: {} (selected={selected})", audio.len());
        assert!(
            selected && !audio.is_empty(),
            "selected programme audio decoded"
        );
        let programs = hub.programs();
        let video_frames: Vec<(u16, u64)> = programs
            .iter()
            .filter(|p| p.is_video())
            .filter_map(|p| {
                hub.frame_for(p.program_number)
                    .map(|f| (p.program_number, f.slot.lock().frames))
            })
            .collect();
        eprintln!("video frames: {:?}", video_frames);
        assert!(
            video_frames.iter().any(|(_, n)| *n > 0),
            "video worker produced frames"
        );
        hub.set_video_active(false);
    }
    #[test]
    fn dvbt2_engine_pipeline_smoke() {
        let Ok(path) = std::env::var("DVBT2_TEST_IQ") else {
            return;
        };
        let file = std::fs::File::open(&path).expect("open dvbt2 test iq");
        let mut reader = std::io::BufReader::new(file);
        let mask = Arc::new(std::sync::atomic::AtomicU64::new(0));
        let hub = DvbTHub::new(1, mask);
        hub.set_video_active(true);
        let mut engine = DvbTEngine::new_t2(hub.clone());
        let mut raw = vec![0u8; 1 << 18];
        let mut pos = 0u64;
        let mut selected = false;
        use std::io::Read;
        let mut audio: Vec<f32> = Vec::new();
        // Read ~3.5 s of the 10 MS/s capture.
        while pos < 35_000_000 {
            let n = reader.read(&mut raw).expect("read iq");
            if n == 0 {
                break;
            }
            let mut samples = Vec::with_capacity(n / 4);
            for c in raw[..n - n % 4].chunks_exact(4) {
                let i = i16::from_le_bytes([c[0], c[1]]) as f32 / 32768.0;
                let q = i16::from_le_bytes([c[2], c[3]]) as f32 / 32768.0;
                samples.push((i, q));
            }
            let count = samples.len() as u64;
            let block = IqBlock {
                channel_id: 1,
                start_sample: pos,
                sample_rate: 10_000_000.0,
                samples,
                center_hz: 674_000_000.0,
                offset_hz: 0.0,
            };
            engine.push(&block);
            for chunk in engine.take_audio() {
                audio.extend(chunk.samples);
            }
            pos += count;
            if !selected && pos > 25_000_000 {
                let programs = hub.programs();
                eprintln!("T2 programs: {}", programs.len());
                assert!(!programs.is_empty(), "T2 service list discovered");
                if let Some(p) = programs.iter().find(|p| p.playable()) {
                    hub.select_program(p.program_number);
                    selected = true;
                }
            }
        }
        for _ in 0..60 {
            std::thread::sleep(std::time::Duration::from_millis(10));
            for chunk in engine.take_audio() {
                audio.extend(chunk.samples);
            }
        }
        eprintln!("T2 audio samples: {} (selected={selected})", audio.len());
        assert!(
            selected && !audio.is_empty(),
            "selected T2 programme audio decoded"
        );
        let programs = hub.programs();
        let video_frames: Vec<(u16, u64)> = programs
            .iter()
            .filter(|p| p.is_video())
            .filter_map(|p| {
                hub.frame_for(p.program_number)
                    .map(|f| (p.program_number, f.slot.lock().frames))
            })
            .collect();
        eprintln!("T2 video frames: {:?}", video_frames);
        assert!(
            video_frames.iter().any(|(_, n)| *n > 0),
            "T2 video worker produced frames"
        );
        hub.set_video_active(false);
    }

    #[test]
    fn iq_decoder_stop_returns_promptly_with_live_producer() {
        // Regression: draining queued IQ blocks after stop must not chase a
        // live producer forever (removing a DVB-T decoder while the radio is
        // streaming used to freeze the UI).
        let cfg = DecodeConfig {
            mode: DecodeMode::Dvbt,
            ..Default::default()
        };
        let (tx, rx) = std::sync::mpsc::sync_channel::<IqBlock>(16);
        let mask = Arc::new(AtomicU64::new(0));
        let hub = DvbTHub::new(1, mask);
        let (events, _evrx) = std::sync::mpsc::channel();
        let mut handle = spawn_iq(
            rx,
            events,
            cfg,
            Arc::new(parking_lot::Mutex::new(crate::dsp::SnrHistory::new(64))),
            1,
            Arc::new(AtomicU64::new(1)),
            Arc::new(parking_lot::Mutex::new(Default::default())),
            Some(hub),
            None,
        );
        let stop_prod = Arc::new(AtomicBool::new(false));
        let sp = stop_prod.clone();
        let prod = std::thread::spawn(move || {
            let mut x = 0x1234_5678u32;
            let mut pos = 0u64;
            let mut samples = vec![(0.0f32, 0.0f32); 131_072];
            while !sp.load(Ordering::Relaxed) {
                for s in samples.iter_mut() {
                    x = x.wrapping_mul(1664525).wrapping_add(1013904223);
                    let i = (x as i32 as f32) / 2_147_483_648.0;
                    x = x.wrapping_mul(1664525).wrapping_add(1013904223);
                    let q = (x as i32 as f32) / 2_147_483_648.0;
                    *s = (i, q);
                }
                let blk = IqBlock {
                    channel_id: 1,
                    start_sample: pos,
                    sample_rate: 10_000_000.0,
                    samples: samples.clone(),
                    center_hz: 0.0,
                    offset_hz: 0.0,
                };
                pos += blk.samples.len() as u64;
                if tx.send(blk).is_err() {
                    break;
                }
            }
        });
        std::thread::sleep(Duration::from_millis(300));
        let start = Instant::now();
        handle.stop();
        let elapsed = start.elapsed();
        stop_prod.store(true, Ordering::Relaxed);
        let _ = prod.join();
        assert!(
            elapsed < Duration::from_millis(2500),
            "decoder stop took {elapsed:?} with a live producer"
        );
    }

    #[test]
    fn sstv_engine_publishes_live_preview_and_rich_event() {
        let mode = wavecore::sstv::SstvMode::Bw8;
        let source = wavecore::sstv::SstvImage::blank(mode);
        let mut audio = wavecore::sstv::SstvEncoder::new(AUDIO_RATE)
            .encode(&source, &wavecore::sstv::SstvEncodeOptions::default())
            .expect("encode");
        audio.resize(audio.len() + (3.0 * AUDIO_RATE) as usize, 0.0);
        let live: SstvLive = Arc::new(Mutex::new(SstvLiveState::default()));
        let mut engine =
            SstvEngine::new(&ProtocolOptions::default(), Some(live.clone()));
        let mut events = Vec::new();
        let mut saw_partial = false;
        let mut mid_rows = 0usize;
        let mut offset = 0u64;
        for (index, block) in audio.chunks(4_800).enumerate() {
            events.extend(engine.push(block, offset));
            offset += block.len() as u64;
            if index > 5 && !saw_partial {
                let state = live.lock();
                if let (Some(partial), Some(progress)) = (&state.partial, state.progress) {
                    assert_eq!(progress.stage, SstvStage::Image);
                    assert!(progress.rows_done > 0);
                    assert_eq!(partial.rgb.len(), mode.width() * mode.height() * 3);
                    mid_rows = progress.rows_done;
                    saw_partial = true;
                }
            }
        }
        assert!(saw_partial, "live partial picture was never published");
        assert!(mid_rows > 0);
        let image_event = events
            .iter()
            .find(|event| matches!(event.protocol, ProtocolRecord::Sstv(_)))
            .expect("SSTV image event");
        assert!(
            image_event.duration_s > 9.0,
            "duration {}",
            image_event.duration_s
        );
        let guard = live.lock();
        let complete = guard.last_complete.as_ref().expect("last complete");
        assert!(complete.complete);
        assert_eq!(complete.mode, mode);
        assert!(complete.diagnostics.line_quality.len() >= 100);
        assert!(guard.partial.is_none());
        assert!(guard.generation > 0);
    }

    #[test]
    fn sstv_engine_combines_callsign_id_into_image_event() {
        let mode = wavecore::sstv::SstvMode::Bw8;
        let source = wavecore::sstv::SstvImage::blank(mode);
        let mut audio = wavecore::sstv::SstvEncoder::new(AUDIO_RATE)
            .encode(
                &source,
                &wavecore::sstv::SstvEncodeOptions {
                    callsign: Some("N0CALL".into()),
                    ..wavecore::sstv::SstvEncodeOptions::default()
                },
            )
            .expect("encode");
        audio.resize(audio.len() + (0.5 * AUDIO_RATE) as usize, 0.0);
        let live: SstvLive = Arc::new(Mutex::new(SstvLiveState::default()));
        let mut engine =
            SstvEngine::new(&ProtocolOptions::default(), Some(live.clone()));
        let mut events = Vec::new();
        let mut offset = 0u64;
        for block in audio.chunks(4_800) {
            events.extend(engine.push(block, offset));
            offset += block.len() as u64;
        }
        let image_events: Vec<_> = events
            .iter()
            .filter(|event| matches!(event.protocol, ProtocolRecord::Sstv(_)))
            .collect();
        assert_eq!(image_events.len(), 1, "expected one combined image packet");
        let ProtocolRecord::Sstv(image) = &image_events[0].protocol else {
            unreachable!()
        };
        assert_eq!(image.callsign.as_deref(), Some("N0CALL"));
        assert!(image.complete);
        assert!(
            image_events[0].summary.contains("N0CALL"),
            "summary {}",
            image_events[0].summary
        );
        assert!(
            !events.iter().any(|event| {
                matches!(&event.protocol, ProtocolRecord::Generic(g) if g.protocol == "SSTV-ID")
            }),
            "SSTV-ID should not be emitted as a separate packet when paired"
        );
        let guard = live.lock();
        assert_eq!(guard.callsign.as_deref(), Some("N0CALL"));
        assert_eq!(
            guard
                .last_complete
                .as_ref()
                .and_then(|image| image.callsign.as_deref()),
            Some("N0CALL")
        );
    }

    #[test]
    fn sstv_options_parse_mode_override_and_offset() {
        let options = ProtocolOptions {
            sstv_mode: "Martin M1".into(),
            sstv_auto_calibrate: false,
            sstv_slant_correction: false,
            sstv_offset_hz: 25.0,
            ..ProtocolOptions::default()
        };
        let parsed = options.sstv();
        assert_eq!(parsed.mode, Some(wavecore::sstv::SstvMode::MartinM1));
        assert!(!parsed.auto_calibrate);
        assert!(!parsed.slant_correction);
        assert_eq!(parsed.frequency_offset_hz, 25.0);
        assert!(options.sstv_mode_error().is_none());
        let bad = ProtocolOptions {
            sstv_mode: "not-a-mode".into(),
            ..ProtocolOptions::default()
        };
        assert!(bad.sstv_mode_error().is_some());
        assert!(bad.sstv().mode.is_none());
    }

    #[test]
    fn flush_emits_pending_freedv_and_ax25_state() {
        let mut text = TextEngine::new_with_options(DecodeMode::FreeDv, &ProtocolOptions::default());
        if let TextEngine::FreeDv(decoder) = &mut text {
            decoder.line = "HELLO".into();
        } else {
            panic!("FreeDv did not build a FreeDv text engine");
        }
        let out = text.flush(48_000);
        assert_eq!(out.len(), 1);
        assert!(out[0].summary.contains("HELLO"));

        let cfg = DecodeConfig {
            mode: DecodeMode::Aprs1200,
            ..DecodeConfig::default()
        };
        let mut engine = DecodeEngine::for_config(&cfg, None);
        assert!(engine.flush(0).is_empty());
    }

    #[test]
    fn canonical_mode_keys_round_trip_for_every_mode() {
        for mode in DecodeMode::all() {
            let key = mode.key();
            assert!(!key.is_empty(), "{mode:?}");
            assert_eq!(
                DecodeMode::from_key(key),
                Some(mode),
                "key {key:?} did not round-trip"
            );
        }
        assert_eq!(DecodeMode::from_key("  APRS "), Some(DecodeMode::Aprs1200));
        assert_eq!(
            DecodeMode::from_key("digital"),
            Some(DecodeMode::DigitalVoice)
        );
        assert_eq!(DecodeMode::from_key("not-a-mode"), None);
    }

    #[test]
    fn every_audio_mode_routes_to_its_intended_engine() {
        for mode in DecodeMode::all() {
            if mode.uses_iq() {
                continue;
            }
            let cfg = DecodeConfig {
                mode,
                ..DecodeConfig::default()
            };
            let engine = DecodeEngine::for_config(&cfg, None);
            match engine {
                DecodeEngine::Ax25(_) => assert!(
                    matches!(
                        mode,
                        DecodeMode::Aprs1200
                            | DecodeMode::Ax25_1200
                            | DecodeMode::Packet9600
                            | DecodeMode::Ax25_300
                    ),
                    "mode {mode:?} fell back to the AX.25 decoder"
                ),
                DecodeEngine::Monitor(_) => {
                    assert!(mode.is_analog(), "mode {mode:?} built a monitor engine")
                }
                DecodeEngine::Batch(_) => {
                    assert!(mode.is_batch(), "mode {mode:?} built a batch engine")
                }
                _ => {}
            }
            if mode.is_text_modem() {
                let text = TextEngine::new_with_options(mode, &ProtocolOptions::default());
                if !matches!(mode, DecodeMode::Cw | DecodeMode::Qrss | DecodeMode::Qrss10) {
                    assert!(
                        !matches!(text, TextEngine::Cw(..)),
                        "text mode {mode:?} fell back to CW"
                    );
                }
            }
        }
    }
}
