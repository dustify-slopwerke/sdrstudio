//! Headless receiver probe: start an SDR (or replay an IQ recording), run the
//! DSP/decode chain and print decoded packets, channel metrics, analog/WFM
//! stereo audio and RDS metadata.  Useful for validating an antenna or a new
//! backend without opening the GUI.

use std::collections::VecDeque;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, sync_channel};
use std::time::{Duration, Instant};

use anyhow::{Context, Result, bail};
use clap::Parser;
use parking_lot::{Mutex, RwLock};

use sdrstudio::audio::{
    AUDIO_RATE, AudioHistory, HifiAudioChunk, HifiAudioQueue, MonitorBus, StereoHistory,
};
use sdrstudio::decode::{self, DecodeConfig};
use sdrstudio::dsp::{self, ChannelMetrics, DspConfig, WaterfallStore};
use sdrstudio::radio::{self, BackendKind, RadioConfig};

static STOP_REQUESTED: AtomicBool = AtomicBool::new(false);

#[cfg(unix)]
extern "C" fn request_stop(_signal: libc::c_int) {
    STOP_REQUESTED.store(true, Ordering::Relaxed);
}

#[derive(Parser, Debug)]
#[command(about = "Headless SDR + APRS probe")]
struct Args {
    /// List available SDR devices and exit.
    #[arg(long)]
    list: bool,
    /// Centre frequency in Hz.
    #[arg(long, default_value_t = 144_800_000.0)]
    freq: f64,
    /// Sample rate in Hz.
    #[arg(long, default_value_t = 2_048_000.0)]
    rate: f64,
    /// Seconds to run (0 = until Ctrl-C; default 20 s live, unlimited for --play).
    #[arg(long)]
    seconds: Option<f64>,
    /// SDRplay LNA state.
    #[arg(long, default_value_t = 4)]
    lna: u8,
    /// SDRplay IF gain reduction in dB.
    #[arg(long, default_value_t = 40)]
    ifgr: i32,
    /// Channel bandwidth in Hz (defaults to 200 kHz for WFM and 12.5 kHz otherwise).
    #[arg(long)]
    bw: Option<f64>,
    /// Channel offset from the tuned centre in Hz (for off-centre IQ recordings).
    #[arg(long, default_value_t = 0.0)]
    offset_hz: f64,
    /// Override de-emphasis in microseconds (0 disables it).
    #[arg(long)]
    deemphasis_us: Option<f64>,
    /// Force WFM output to mono even when a stereo pilot is present.
    #[arg(long)]
    force_mono: bool,
    /// Save 48 kHz demodulated audio here at exit.
    #[arg(long)]
    wav: Option<std::path::PathBuf>,
    /// Record raw IQ into this directory (i16 files + JSON sidecar).
    #[arg(long)]
    record_dir: Option<std::path::PathBuf>,
    /// Replay an IQ recording instead of using an SDR (no hardware needed).
    #[arg(long)]
    play: Option<std::path::PathBuf>,
    /// Decode/audio mode: any decoder-tree mode alias (e.g. aprs, ax25, 9600,
    /// nfm, am, wfm, pocsag, flex, acars, dv, sstv, dab, dvbt, ism).
    #[arg(long, default_value = "aprs")]
    mode: String,
    /// DAB audio service selector: empty = auto, a service label substring
    /// (e.g. BBC, Heart) or a SId (decimal or 0x hex).
    #[arg(long, default_value = "")]
    dab_service: String,
    /// Disable packet decoding (spectrum/audio/RDS only).
    #[arg(long)]
    no_decode: bool,
    /// Emit JSON Lines (packet objects, status objects and a final done object).
    #[arg(long)]
    json: bool,
}

fn info_line(json: bool, line: &str) {
    if json {
        eprintln!("{line}");
    } else {
        println!("{line}");
    }
}

fn print_rds_line(data: &sdrstudio::rds::RdsData) {
    let summary = data.summary();
    if !summary.is_empty() {
        println!("  RDS: {summary}");
    }
}

fn parse_mode(raw: &str) -> Result<decode::DecodeMode> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return Ok(decode::DecodeMode::Aprs1200);
    }
    decode::DecodeMode::from_key(trimmed).ok_or_else(|| {
        anyhow::anyhow!(
            "unknown --mode '{trimmed}' (expected a decoder mode alias such as aprs, ax25, 9600, nfm, am, wfm, pocsag, flex, acars, dv, sstv, dab, dvbt or ism)"
        )
    })
}

/// Start the probe's decoder, or drop the channel receivers when no decoder
/// will consume them.  Keeping an undrained receiver alive would fill its
/// bounded sync channel and block the DSP thread (sample drops / stalled IQ
/// recordings) whenever audio decoding is disabled or the mode is analog.
#[allow(clippy::too_many_arguments)]
fn spawn_probe_decoder(
    no_decode: bool,
    mode: decode::DecodeMode,
    audio_rx: mpsc::Receiver<dsp::engine::AudioBlock>,
    iq_rx: Option<mpsc::Receiver<dsp::engine::IqBlock>>,
    event_tx: mpsc::Sender<decode::DecodedPacket>,
    decode_config: DecodeConfig,
    snr_history: Arc<Mutex<dsp::SnrHistory>>,
    hifi_audio: HifiAudioQueue,
    timeline_unix: Arc<std::sync::atomic::AtomicU64>,
) -> Option<decode::DecodeHandle> {
    if no_decode || mode.is_analog() {
        drop(audio_rx);
        drop(iq_rx);
        return None;
    }
    let next_id = Arc::new(std::sync::atomic::AtomicU64::new(1));
    if let Some(iq_rx) = iq_rx {
        drop(audio_rx);
        Some(decode::spawn_iq(
            iq_rx,
            event_tx,
            decode_config,
            snr_history,
            1,
            next_id,
            hifi_audio,
            None,
            None,
        ))
    } else {
        Some(decode::spawn(
            audio_rx,
            event_tx,
            decode_config,
            snr_history,
            1,
            next_id,
            timeline_unix,
            None,
        ))
    }
}

fn main() -> Result<()> {
    let args = Args::parse();
    // Let SIGTERM/SIGINT stop the loop cleanly so IQ recordings, WAV output
    // and the final JSON/RDS summary are flushed.
    #[cfg(unix)]
    unsafe {
        libc::signal(
            libc::SIGTERM,
            request_stop as *const () as libc::sighandler_t,
        );
        libc::signal(
            libc::SIGINT,
            request_stop as *const () as libc::sighandler_t,
        );
    }
    if args.list {
        let (devices, notes) = radio::enumerate_devices();
        for (i, d) in devices.iter().enumerate() {
            println!("[{i}] {} {} serial={}", d.backend.label(), d.name, d.serial);
        }
        for note in notes {
            eprintln!("note: {note}");
        }
        return Ok(());
    }

    let mode = parse_mode(&args.mode)?;
    let is_wfm = mode == decode::DecodeMode::Wfm;
    let bandwidth_hz = args
        .bw
        .or_else(|| mode.analog_bandwidth_hz())
        .unwrap_or(12_500.0);

    let config = RadioConfig {
        center_hz: args.freq,
        sample_rate: args.rate,
        lna_state: args.lna,
        if_gr_db: args.ifgr,
        ..RadioConfig::default()
    };
    let playing = args.play.is_some();
    let seconds_limit = args.seconds.unwrap_or(if playing { 0.0 } else { 20.0 });
    let mut session = if let Some(path) = &args.play {
        info_line(args.json, &format!("replaying IQ file {}", path.display()));
        radio::playback::start(path, &config, radio::playback::PlaybackOptions::default())
            .context("starting IQ playback")?
    } else {
        let (devices, notes) = radio::enumerate_devices();
        for note in notes {
            eprintln!("note: {note}");
        }
        let Some(device) = devices
            .iter()
            .find(|d| d.backend == BackendKind::Sdrplay)
            .or_else(|| devices.first())
        else {
            bail!("no SDR devices found (use --play FILE for a recording)");
        };
        info_line(
            args.json,
            &format!("device: {} {}", device.backend.label(), device.name),
        );
        radio::check_rate(device.backend, config.sample_rate)?;
        radio::start(device, &config).context("starting radio")?
    };
    let timeline_unix = Arc::new(std::sync::atomic::AtomicU64::new(
        session
            .status
            .started_unix()
            .filter(|v| v.is_finite())
            .unwrap_or(f64::NAN)
            .to_bits(),
    ));
    let consumer = session.take_consumer();

    let (monitor, _audio_consumer) = MonitorBus::new(48_000 * 2);
    let monitor = Arc::new(RwLock::new(monitor));
    let history = Arc::new(Mutex::new(AudioHistory::new(60.0, AUDIO_RATE)));
    let stereo_history = is_wfm.then(|| Arc::new(Mutex::new(StereoHistory::new(60.0, AUDIO_RATE))));
    let spectrum = Arc::new(Mutex::new(Default::default()));
    let waterfall = Arc::new(Mutex::new(WaterfallStore::new(2048, 512)));
    let metrics = Arc::new(ChannelMetrics::default());
    let (audio_tx, audio_rx) = sync_channel(16);
    let (iq_tx, iq_rx) = if mode.uses_iq() {
        let (tx, rx) = sync_channel(16);
        (Some(tx), Some(rx))
    } else {
        (None, None)
    };
    let (event_tx, event_rx) = std::sync::mpsc::channel();
    let hifi_queue: HifiAudioQueue = Arc::new(Mutex::new(VecDeque::new()));
    let snr_history = Arc::new(Mutex::new(sdrstudio::dsp::SnrHistory::new(1_800)));
    let channel_sinks = Arc::new(Mutex::new(vec![sdrstudio::dsp::engine::ChannelSinks {
        id: 1,
        metrics: metrics.clone(),
        audio_tx,
        iq_tx,
        history: history.clone(),
        stereo_history: stereo_history.clone(),
        snr_history: snr_history.clone(),
        generation: 1,
    }]));
    let monitor_mask = Arc::new(std::sync::atomic::AtomicU64::new(1u64 << 1));
    let recorder = Arc::new(Mutex::new(radio::RecorderControl::default()));
    if let Some(dir) = &args.record_dir {
        match recorder
            .lock()
            .start(dir, session.status.rate(), session.status.center())
        {
            Ok(path) => info_line(args.json, &format!("recording IQ to {}", path.display())),
            Err(error) => eprintln!("{error}"),
        }
    }
    let sinks = dsp::DspSinks {
        spectrum,
        waterfall,
        channels: channel_sinks,
        monitor,
        monitor_enabled: Arc::new(std::sync::atomic::AtomicBool::new(false)),
        monitor_paused: Arc::new(std::sync::atomic::AtomicBool::new(false)),
        monitor_mask,
        voice_audio: Arc::new(Mutex::new(std::collections::VecDeque::new())),
        hifi_audio: None,
        mixer_feed: None,
        display_active: None,
        recorder: recorder.clone(),
    };
    let audio_filter = match mode {
        decode::DecodeMode::Packet9600
        | decode::DecodeMode::Pocsag
        | decode::DecodeMode::Flex
        | decode::DecodeMode::DigitalVoice => 6_000.0,
        decode::DecodeMode::Ermes => 10_000.0,
        decode::DecodeMode::Nfm => 3_000.0,
        decode::DecodeMode::Am => 4_000.0,
        decode::DecodeMode::Usb | decode::DecodeMode::Lsb | decode::DecodeMode::Dsb => 3_000.0,
        decode::DecodeMode::Same => 4_500.0,
        decode::DecodeMode::Ais => 6_000.0,
        decode::DecodeMode::Cw | decode::DecodeMode::Qrss | decode::DecodeMode::Qrss10 => 1_500.0,
        decode::DecodeMode::Rtty
        | decode::DecodeMode::Rtty50
        | decode::DecodeMode::Rtty75
        | decode::DecodeMode::Rtty100
        | decode::DecodeMode::Ascii
        | decode::DecodeMode::Ascii300
        | decode::DecodeMode::FreeDv
        | decode::DecodeMode::FreeDv700C
        | decode::DecodeMode::FreeDv700D
        | decode::DecodeMode::Fsk441
        | decode::DecodeMode::Pactor => 3_000.0,
        decode::DecodeMode::Psk31
        | decode::DecodeMode::Psk63
        | decode::DecodeMode::Psk63F
        | decode::DecodeMode::Psk125R
        | decode::DecodeMode::Psk250R
        | decode::DecodeMode::Psk500R
        | decode::DecodeMode::Psk1000R
        | decode::DecodeMode::Psk4x63R
        | decode::DecodeMode::Psk5x63R
        | decode::DecodeMode::Psk10x63R
        | decode::DecodeMode::Psk4x125R
        | decode::DecodeMode::Psk5x125R
        | decode::DecodeMode::Psk10x125R
        | decode::DecodeMode::Psk2x250R
        | decode::DecodeMode::Psk3x250R
        | decode::DecodeMode::Psk5x250R
        | decode::DecodeMode::Psk2x500R
        | decode::DecodeMode::Psk3x500R
        | decode::DecodeMode::Psk2x800R
        | decode::DecodeMode::Psk6x250
        | decode::DecodeMode::Psk6x250R
        | decode::DecodeMode::Psk20x63R
        | decode::DecodeMode::Psk32x63R
        | decode::DecodeMode::Psk16x125R
        | decode::DecodeMode::Psk7x250R
        | decode::DecodeMode::Psk4x500R
        | decode::DecodeMode::Psk12x125R
        | decode::DecodeMode::Psk12x125
        | decode::DecodeMode::Psk4x500
        | decode::DecodeMode::Psk2x1000
        | decode::DecodeMode::Psk2x1000R
        | decode::DecodeMode::Psk2x500
        | decode::DecodeMode::Psk2x800
        | decode::DecodeMode::Psk8_125
        | decode::DecodeMode::Psk8_250
        | decode::DecodeMode::Psk8_500
        | decode::DecodeMode::Psk8_1000
        | decode::DecodeMode::Psk8_125F
        | decode::DecodeMode::Psk8_125FL
        | decode::DecodeMode::Psk8_250F
        | decode::DecodeMode::Psk8_250FL
        | decode::DecodeMode::Psk8_500F
        | decode::DecodeMode::Psk8_1000F
        | decode::DecodeMode::Psk8_1200F
        | decode::DecodeMode::Psk125
        | decode::DecodeMode::Qpsk31
        | decode::DecodeMode::Qpsk63
        | decode::DecodeMode::Qpsk125 => 2_500.0,
        decode::DecodeMode::Ofdm2000 | decode::DecodeMode::Ofdm2000F => 5_000.0,
        decode::DecodeMode::Ofdm3500 => 7_000.0,
        decode::DecodeMode::Ofdm500F => 2_500.0,
        decode::DecodeMode::Ofdm750F => 3_000.0,
        decode::DecodeMode::Psk250 | decode::DecodeMode::Qpsk250 => 3_000.0,
        decode::DecodeMode::Psk500 | decode::DecodeMode::Qpsk500 => 4_000.0,
        decode::DecodeMode::Psk1000 | decode::DecodeMode::Qpsk1000 => 5_000.0,
        decode::DecodeMode::Ax25_300 => 3_000.0,
        decode::DecodeMode::Ft8
        | decode::DecodeMode::Ft4
        | decode::DecodeMode::Ft2
        | decode::DecodeMode::Fst4
        | decode::DecodeMode::Q65
        | decode::DecodeMode::Fst4w
        | decode::DecodeMode::Wspr
        | decode::DecodeMode::Wspr15
        | decode::DecodeMode::Jt9
        | decode::DecodeMode::Jt65
        | decode::DecodeMode::Jt65B
        | decode::DecodeMode::Jt65C
        | decode::DecodeMode::Jt4
        | decode::DecodeMode::Jt4B
        | decode::DecodeMode::Jt4C
        | decode::DecodeMode::Jt4D
        | decode::DecodeMode::Jt4E
        | decode::DecodeMode::Js8
        | decode::DecodeMode::Msk144
        | decode::DecodeMode::Fsq1_5
        | decode::DecodeMode::Fsq2
        | decode::DecodeMode::Fsq3
        | decode::DecodeMode::Fsq4_5
        | decode::DecodeMode::Fsq6
        | decode::DecodeMode::Ifkp
        | decode::DecodeMode::Fmt
        | decode::DecodeMode::Olivia
        | decode::DecodeMode::Contestia
        | decode::DecodeMode::Olivia8_250
        | decode::DecodeMode::Olivia16_1000
        | decode::DecodeMode::Olivia32_1000
        | decode::DecodeMode::Contestia8_250
        | decode::DecodeMode::Contestia32_1000
        | decode::DecodeMode::Olivia8_500
        | decode::DecodeMode::Olivia32_500
        | decode::DecodeMode::Olivia64_500
        | decode::DecodeMode::Olivia64_1000
        | decode::DecodeMode::Olivia64_2000
        | decode::DecodeMode::Contestia8_500
        | decode::DecodeMode::Contestia32_500
        | decode::DecodeMode::Contestia64_500
        | decode::DecodeMode::Contestia64_1000
        | decode::DecodeMode::Contestia64_2000
        | decode::DecodeMode::Olivia4_125
        | decode::DecodeMode::Olivia4_250
        | decode::DecodeMode::Olivia4_500
        | decode::DecodeMode::Olivia4_1000
        | decode::DecodeMode::Olivia4_2000
        | decode::DecodeMode::Olivia8_125
        | decode::DecodeMode::Olivia8_1000
        | decode::DecodeMode::Olivia8_2000
        | decode::DecodeMode::Olivia16_500
        | decode::DecodeMode::Olivia16_2000
        | decode::DecodeMode::Olivia32_2000
        | decode::DecodeMode::Contestia4_125
        | decode::DecodeMode::Contestia4_250
        | decode::DecodeMode::Contestia4_500
        | decode::DecodeMode::Contestia4_1000
        | decode::DecodeMode::Contestia4_2000
        | decode::DecodeMode::Contestia8_125
        | decode::DecodeMode::Contestia8_1000
        | decode::DecodeMode::Contestia8_2000
        | decode::DecodeMode::Contestia16_250
        | decode::DecodeMode::Contestia16_500
        | decode::DecodeMode::Contestia16_1000
        | decode::DecodeMode::Contestia16_2000
        | decode::DecodeMode::Contestia32_2000
        | decode::DecodeMode::Mt63
        | decode::DecodeMode::Mt63_500
        | decode::DecodeMode::Mt63_2000
        | decode::DecodeMode::Mt63_500L
        | decode::DecodeMode::Mt63_1000L
        | decode::DecodeMode::Mt63_2000L
        | decode::DecodeMode::Throb1
        | decode::DecodeMode::Throb2
        | decode::DecodeMode::Throb4
        | decode::DecodeMode::ThrobX1
        | decode::DecodeMode::ThrobX2
        | decode::DecodeMode::ThrobX4
        | decode::DecodeMode::Mfsk4
        | decode::DecodeMode::Mfsk8
        | decode::DecodeMode::Mfsk11
        | decode::DecodeMode::Mfsk16
        | decode::DecodeMode::Mfsk22
        | decode::DecodeMode::Mfsk31
        | decode::DecodeMode::Mfsk32
        | decode::DecodeMode::Mfsk64
        | decode::DecodeMode::Mfsk128
        | decode::DecodeMode::Thor16
        | decode::DecodeMode::Thor5
        | decode::DecodeMode::Thor8
        | decode::DecodeMode::Thor4
        | decode::DecodeMode::Thor11
        | decode::DecodeMode::Thor22
        | decode::DecodeMode::ThorMicro
        | decode::DecodeMode::Thor25x4
        | decode::DecodeMode::Thor50x1
        | decode::DecodeMode::Thor50x2
        | decode::DecodeMode::Thor100
        | decode::DecodeMode::Dominoex16
        | decode::DecodeMode::Dominoex5
        | decode::DecodeMode::Dominoex8
        | decode::DecodeMode::Dominoex4
        | decode::DecodeMode::Dominoex11
        | decode::DecodeMode::Dominoex22
        | decode::DecodeMode::Dominoex44
        | decode::DecodeMode::Dominoex88
        | decode::DecodeMode::DominoexMicro => 3_000.0,
        decode::DecodeMode::Adsb
        | decode::DecodeMode::Dab
        | decode::DecodeMode::Tetra
        | decode::DecodeMode::Vor
        | decode::DecodeMode::IlsLoc
        | decode::DecodeMode::IlsGs
        | decode::DecodeMode::Marker => 3_000.0,
        decode::DecodeMode::Sstv
        | decode::DecodeMode::WeFax
        | decode::DecodeMode::WeFax288
        | decode::DecodeMode::WeFaxDwd
        | decode::DecodeMode::WeFax288_120
        | decode::DecodeMode::WeFax576_60
        | decode::DecodeMode::WeFax90
        | decode::DecodeMode::WeFax240 => 3_000.0,
        decode::DecodeMode::Hell
        | decode::DecodeMode::HellSlow
        | decode::DecodeMode::HellX5
        | decode::DecodeMode::HellX9
        | decode::DecodeMode::Fskh245
        | decode::DecodeMode::Fskh105
        | decode::DecodeMode::Hell80 => 2_500.0,
        decode::DecodeMode::Apt => 8_000.0,
        decode::DecodeMode::Dsc | decode::DecodeMode::Mpt1327 => 3_000.0,
        decode::DecodeMode::Mdc1200 => 4_000.0,
        decode::DecodeMode::Navtex | decode::DecodeMode::SitorB | decode::DecodeMode::AmtorArq => {
            2_000.0
        }
        decode::DecodeMode::Signalling => 3_000.0,
        decode::DecodeMode::Wfm => 15_000.0,
        _ => 4_500.0,
    };
    let deemphasis = args.deemphasis_us.map(|us| us > 0.0).unwrap_or(matches!(
        mode,
        decode::DecodeMode::Nfm | decode::DecodeMode::Wfm
    ));
    let deemphasis_us = args
        .deemphasis_us
        .unwrap_or(if is_wfm { 50.0 } else { 300.0 });
    let dsp_config = DspConfig {
        center_hz: args.freq,
        channels: vec![sdrstudio::dsp::engine::ChannelConfig {
            offset_hz: args.offset_hz,
            bandwidth_hz,
            audio_filter_hz: audio_filter,
            deemphasis,
            deemphasis_us,
            am: mode.uses_am(),
            ssb: mode.ssb_side(),
            analog: mode.is_analog(),
            wfm: is_wfm,
            iq: mode.uses_iq(),
            force_mono: args.force_mono,
            ..Default::default()
        }],
        ..DspConfig::default()
    };
    let mut dsp = dsp::spawn(consumer, session.status.clone(), sinks, dsp_config);

    let decode_config = DecodeConfig {
        mode,
        options: decode::ProtocolOptions {
            dab_service: args.dab_service.clone(),
            ..decode::ProtocolOptions::default()
        },
        ..DecodeConfig::default()
    };
    let mut decoder = spawn_probe_decoder(
        args.no_decode,
        mode,
        audio_rx,
        iq_rx,
        event_tx,
        decode_config,
        snr_history,
        hifi_queue.clone(),
        timeline_unix,
    );

    let started = Instant::now();
    let mut last_report = Instant::now();
    let mut dab_audio: Vec<f32> = Vec::new();
    let mut last_rds_summary: Option<String> = None;
    let mut packets = 0usize;
    let mut peak_snr = -120.0f32;
    let mut playback_finished = false;
    loop {
        if STOP_REQUESTED.load(Ordering::Relaxed) {
            break;
        }
        {
            let mut q = hifi_queue.lock();
            if !q.is_empty() {
                let chunks: Vec<HifiAudioChunk> = q.drain(..).collect();
                drop(q);
                if mode == decode::DecodeMode::Dab && args.wav.is_some() {
                    for chunk in chunks {
                        dab_audio.extend_from_slice(&chunk.samples);
                    }
                }
            }
        }
        if seconds_limit > 0.0 && started.elapsed().as_secs_f64() >= seconds_limit {
            break;
        }
        if playing
            && session
                .status
                .finished
                .load(std::sync::atomic::Ordering::Relaxed)
        {
            playback_finished = true;
            break;
        }
        while let Ok(packet) = event_rx.try_recv() {
            packets += 1;
            let pos = packet
                .aprs
                .position
                .as_ref()
                .map(|p| format!(" {:.5},{:.5}", p.lat, p.lon))
                .unwrap_or_default();
            if args.json {
                println!(
                    "{}",
                    serde_json::to_string(&decode::packet_json(&packet))
                        .unwrap_or_else(|_| "{}".into())
                );
            } else {
                println!(
                    "[{}] {}{} | {} | peak SNR {:.1} dB | {}",
                    packet.received_at,
                    packet.aprs.summary,
                    pos,
                    packet.monitor_line(),
                    packet.snr_db.unwrap_or(dsp::load_f32(&metrics.snr_db)),
                    packet.hypothesis
                );
            }
        }
        peak_snr = peak_snr.max(dsp::load_f32(&metrics.snr_db));
        if last_report.elapsed() >= Duration::from_secs(1) {
            last_report = Instant::now();
            let snap = dsp.spectrum.lock().clone();
            let center = session.status.center();
            let channel_center = center + args.offset_hz;
            let peak = snap.peak_in(
                channel_center - bandwidth_hz / 2.0,
                channel_center + bandwidth_hz / 2.0,
            );
            let rds = metrics.rds.lock().clone();
            if args.json {
                println!(
                    "{}",
                    serde_json::json!({
                        "status": {
                            "time_s": started.elapsed().as_secs_f64(),
                            "samples": session.status.samples.load(std::sync::atomic::Ordering::Relaxed),
                            "dropped": session.status.dropped_samples(),
                            "mode": mode.label(),
                            "bandwidth_hz": bandwidth_hz,
                            "audio_filter_hz": audio_filter,
                            "deemphasis_us": if deemphasis { deemphasis_us } else { 0.0 },
                            "force_mono": args.force_mono,
                            "am_detector": mode.uses_am(),
                            "audio_rms_db": dsp::load_f32(&metrics.audio_rms_db),
                            "snr_db": peak_snr,
                            "in_channel_snr_db": dsp::load_f32(&metrics.in_channel_snr_db),
                            "freq_error_hz": dsp::load_f32(&metrics.peak_offset_hz),
                            "peak_hz": peak.map(|(f, _)| f),
                            "peak_db": peak.map(|(_, db)| db),
                            "frames": decoder.as_ref().map(|d| d.stats.frames()).unwrap_or(0),
                            "repaired": decoder.as_ref().map(|d| d.stats.repaired()).unwrap_or(0),
                            "stereo_pilot": dsp::load_f32(&metrics.stereo_pilot),
                            "stereo_locked": metrics.stereo_locked.load(std::sync::atomic::Ordering::Relaxed),
                            "rds": rds.as_ref().map(|data| data.to_json()),
                        }
                    })
                );
            } else {
                let stereo = metrics
                    .stereo_locked
                    .load(std::sync::atomic::Ordering::Relaxed);
                println!(
                    "  {:.1}s: samples={} dropped={} audio={:.1} dBfs snr={:.1} dB off={:.0} Hz peak={:?} frames={} repaired={}{}",
                    started.elapsed().as_secs_f64(),
                    session
                        .status
                        .samples
                        .load(std::sync::atomic::Ordering::Relaxed),
                    session.status.dropped_samples(),
                    dsp::load_f32(&metrics.audio_rms_db),
                    peak_snr,
                    dsp::load_f32(&metrics.peak_offset_hz),
                    peak.map(|(f, db)| format!("{:.0} Hz {:.0} dB", f, db)),
                    decoder.as_ref().map(|d| d.stats.frames()).unwrap_or(0),
                    decoder.as_ref().map(|d| d.stats.repaired()).unwrap_or(0),
                    if stereo { " stereo" } else { "" },
                );
                if let Some(data) = &rds {
                    let summary = data.summary();
                    if last_rds_summary.as_deref() != Some(summary.as_str()) {
                        print_rds_line(data);
                        last_rds_summary = Some(summary);
                    }
                }
            }
            peak_snr = -120.0;
        }
        std::thread::sleep(Duration::from_millis(20));
    }

    // Stop the source first so no more IQ arrives, then stop the DSP (which
    // drains the remaining ring and flushes audio), then stop the decoder
    // (which flushes its final partial batch window) and deliver tail packets.
    session.stop();
    dsp.stop();
    if let Some(d) = decoder.as_mut() {
        d.stop();
    }
    while let Ok(packet) = event_rx.try_recv() {
        packets += 1;
        let pos = packet
            .aprs
            .position
            .as_ref()
            .map(|p| format!(" {:.5},{:.5}", p.lat, p.lon))
            .unwrap_or_default();
        if args.json {
            println!(
                "{}",
                serde_json::to_string(&decode::packet_json(&packet))
                    .unwrap_or_else(|_| "{}".into())
            );
        } else {
            println!(
                "[{}] {}{} | {} | peak SNR {:.1} dB | {}",
                packet.received_at,
                packet.aprs.summary,
                pos,
                packet.monitor_line(),
                packet.snr_db.unwrap_or(dsp::load_f32(&metrics.snr_db)),
                packet.hypothesis
            );
        }
    }
    {
        let mut control = recorder.lock();
        if let Some((path, samples, error)) = control.status() {
            info_line(
                args.json,
                &format!(
                    "recorded {} IQ samples to {} ({} bytes){}",
                    samples,
                    path.display(),
                    samples * 4,
                    error.map(|e| format!(" [{e}]")).unwrap_or_default()
                ),
            );
        }
        control.stop();
    }
    if let Some(path) = args.wav {
        if let Some(stereo) = &stereo_history {
            let guard = stereo.lock();
            let frames = guard.written_frames() as usize;
            let samples = guard.slice_interleaved(0, frames);
            drop(guard);
            let spec = hound::WavSpec {
                channels: 2,
                sample_rate: AUDIO_RATE as u32,
                bits_per_sample: 16,
                sample_format: hound::SampleFormat::Int,
            };
            let mut writer = hound::WavWriter::create(&path, spec)?;
            for &sample in &samples {
                writer.write_sample((sample.clamp(-1.0, 1.0) * 32767.0) as i16)?;
            }
            writer.finalize()?;
            info_line(
                args.json,
                &format!(
                    "wrote {} stereo frames to {}",
                    samples.len() / 2,
                    path.display()
                ),
            );
        } else if mode == decode::DecodeMode::Dab && !dab_audio.is_empty() {
            let spec = hound::WavSpec {
                channels: 2,
                sample_rate: AUDIO_RATE as u32,
                bits_per_sample: 16,
                sample_format: hound::SampleFormat::Int,
            };
            let mut writer = hound::WavWriter::create(&path, spec)?;
            for &sample in &dab_audio {
                writer.write_sample((sample.clamp(-1.0, 1.0) * 32767.0) as i16)?;
            }
            writer.finalize()?;
            info_line(
                args.json,
                &format!(
                    "wrote {} stereo frames to {}",
                    dab_audio.len() / 2,
                    path.display()
                ),
            );
        } else {
            let audio = history.lock();
            let samples = audio.slice(0, audio.written() as usize);
            wavecore::audio::write_wav_mono(&path, AUDIO_RATE as u32, &samples)?;
            info_line(
                args.json,
                &format!("wrote {} samples to {}", samples.len(), path.display()),
            );
        }
    }
    if is_wfm && let Some(data) = metrics.rds.lock().clone() {
        if args.json {
            println!(
                "{}",
                serde_json::json!({
                    "rds_final": data.to_json()
                })
            );
        } else {
            print_rds_line(&data);
        }
    }
    if playback_finished {
        info_line(args.json, "playback finished");
    }
    if args.json {
        let rds_groups = metrics
            .rds
            .lock()
            .as_ref()
            .map(|data| data.groups)
            .unwrap_or(0);
        let rds_corrected_groups = metrics
            .rds
            .lock()
            .as_ref()
            .map(|data| data.corrected_groups)
            .unwrap_or(0);
        println!(
            "{}",
            serde_json::json!({
                "done": true,
                "packets": packets,
                "mode": mode.label(),
                "am_detector": mode.uses_am(),
                "bandwidth_hz": bandwidth_hz,
                "audio_filter_hz": audio_filter,
                "deemphasis_us": if deemphasis { deemphasis_us } else { 0.0 },
                "force_mono": args.force_mono,
                "stereo_locked": metrics.stereo_locked.load(Ordering::Relaxed),
                "rds_groups": rds_groups,
                "rds_corrected_groups": rds_corrected_groups,
            })
        );
    } else {
        println!("packets decoded: {packets}");
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mode_aliases_parse() {
        assert_eq!(parse_mode("aprs").unwrap(), decode::DecodeMode::Aprs1200);
        assert_eq!(parse_mode("ax25").unwrap(), decode::DecodeMode::Ax25_1200);
        assert_eq!(parse_mode("ax25-1200").unwrap(), decode::DecodeMode::Ax25_1200);
        assert_eq!(parse_mode("dvbt").unwrap(), decode::DecodeMode::Dvbt);
        assert_eq!(parse_mode("dvb-t2").unwrap(), decode::DecodeMode::Dvbt2);
        assert_eq!(parse_mode("wfm").unwrap(), decode::DecodeMode::Wfm);
        assert_eq!(parse_mode("Pager").unwrap(), decode::DecodeMode::Pocsag);
        assert_eq!(parse_mode("flex").unwrap(), decode::DecodeMode::Flex);
        assert_eq!(parse_mode("ACARS").unwrap(), decode::DecodeMode::Acars);
        assert_eq!(parse_mode("dv").unwrap(), decode::DecodeMode::DigitalVoice);
        assert!(parse_mode("bogus").is_err());
    }

    #[test]
    fn no_decode_and_analog_drop_channel_receivers() {
        use std::sync::mpsc::TrySendError;

        for (no_decode, mode) in [
            (true, decode::DecodeMode::Aprs1200),
            (false, decode::DecodeMode::Nfm),
            (false, decode::DecodeMode::Wfm),
        ] {
            let (audio_tx, audio_rx) = sync_channel(0);
            let (iq_tx, iq_rx) = sync_channel(0);
            let (event_tx, _event_rx) = mpsc::channel();
            let snr_history = Arc::new(Mutex::new(dsp::SnrHistory::new(16)));
            let handle = spawn_probe_decoder(
                no_decode,
                mode,
                audio_rx,
                Some(iq_rx),
                event_tx,
                DecodeConfig {
                    mode,
                    ..DecodeConfig::default()
                },
                snr_history,
                Arc::new(Mutex::new(VecDeque::new())),
                Arc::new(std::sync::atomic::AtomicU64::new(f64::NAN.to_bits())),
            );
            assert!(handle.is_none());
            let audio = dsp::engine::AudioBlock {
                channel_id: 1,
                start_sample: 0,
                samples: vec![0.0],
                center_hz: 0.0,
                offset_hz: 0.0,
            };
            assert!(matches!(
                audio_tx.try_send(audio),
                Err(TrySendError::Disconnected(_))
            ));
            let iq = dsp::engine::IqBlock {
                channel_id: 1,
                start_sample: 0,
                sample_rate: 0.0,
                samples: Vec::new(),
                center_hz: 0.0,
                offset_hz: 0.0,
            };
            assert!(matches!(
                iq_tx.try_send(iq),
                Err(TrySendError::Disconnected(_))
            ));
        }
    }
}
