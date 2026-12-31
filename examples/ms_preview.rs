//! Standalone harness for visually checking the DVB-T multiscreen viewport.
//! Plays a DVB-T IQ capture in real time into a DvbTHub and opens the
//! multiscreen window over a small dummy root window.

use std::fs::File;
use std::io::{BufReader, Read};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::time::{Duration, Instant};

use sdrstudio::multiscreen::DvbTHub;
use sdrstudio::ui::multiscreen::{MultiGeometry, MultiScreenUi};
use wavecore::dvbt::DvbTDecoder;

struct PreviewApp {
    multi: Arc<parking_lot::Mutex<MultiScreenUi>>,
}

impl eframe::App for PreviewApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        sdrstudio::ui::multiscreen::show(ui.ctx(), self.multi.clone());
        ui.ctx().request_repaint_after(Duration::from_millis(33));
    }
}

fn main() -> eframe::Result {
    let mut args = std::env::args().skip(1);
    let iq_path = args.next().unwrap_or_else(|| {
        eprintln!("usage: ms_preview <iq-file> [sample-rate]");
        std::process::exit(2);
    });
    let rate: f64 = args
        .next()
        .and_then(|s| s.parse().ok())
        .unwrap_or(10_000_000.0);

    let hub = DvbTHub::new(1, Arc::new(AtomicU32::new(0)));
    let video_on = std::env::var("MS_NO_VIDEO")
        .map(|v| v != "1")
        .unwrap_or(true);
    hub.set_video_active(video_on);
    let mask = hub.monitor_mask.clone();
    let monitor_on = Arc::new(AtomicBool::new(false));
    hub.set_monitor_enabled_handle(monitor_on.clone());
    let stop = Arc::new(AtomicBool::new(false));

    let decode_hub = hub.clone();
    let decode_stop = stop.clone();
    let monitor_on_for_thread = monitor_on.clone();
    std::thread::spawn(move || {
        let file = File::open(&iq_path).expect("open iq");
        let mut reader = BufReader::with_capacity(1 << 20, file);
        let mut decoder = DvbTDecoder::new(rate);
        let mut raw = vec![0u8; 1 << 18];
        let mut pairs: Vec<(f32, f32)> = Vec::with_capacity(raw.len() / 4);
        let started = Instant::now();
        let mut samples_done = 0u64;
        let mut applied_prog = u16::MAX;
        let mut audio_samples = 0u64;
        let mut last_report = Instant::now();
        let mut selected = false;
        let auto_select = std::env::var("MS_AUTO_SELECT")
            .map(|v| v != "0")
            .unwrap_or(true);
        while !decode_stop.load(Ordering::Relaxed) {
            let n = match reader.read(&mut raw) {
                Ok(0) | Err(_) => break,
                Ok(n) => n,
            };
            pairs.clear();
            for b in raw[..n - n % 4].chunks_exact(4) {
                let i = i16::from_le_bytes([b[0], b[1]]) as f32 / 32768.0;
                let q = i16::from_le_bytes([b[2], b[3]]) as f32 / 32768.0;
                pairs.push((i, q));
            }
            // Start audio on the first playable programme automatically.
            if auto_select && !selected && samples_done > 8_000_000 {
                let progs = decode_hub.programs();
                if let Some(p) = progs.iter().find(|p| p.playable()) {
                    decode_hub.select_program(p.program_number);
                    selected = true;
                    eprintln!(
                        "[preview] selected program {} {}",
                        p.program_number,
                        p.title()
                    );
                }
            }
            let sel = decode_hub.selected_program();
            if sel != applied_prog {
                decoder.select_service(if sel == 0 { None } else { Some(sel) });
                applied_prog = sel;
            }
            let packets = decoder.push(&pairs);
            let services = decoder.services();
            decode_hub.update_services(&services);
            decode_hub.set_status(
                decoder.locked(),
                decoder.tps(),
                None,
                services.len(),
                decoder.take_audio_error(),
            );
            if decode_hub.video_active() {
                decode_hub.forward_packets(&packets);
            }
            for chunk in decoder.drain_audio() {
                audio_samples += chunk.samples.len() as u64 / 2;
            }
            samples_done += pairs.len() as u64;
            if last_report.elapsed() >= Duration::from_secs(2) {
                last_report = Instant::now();
                let frames: Vec<String> = decode_hub
                    .programs()
                    .iter()
                    .filter(|p| p.is_video())
                    .map(|p| {
                        format!(
                            "{}:{}",
                            p.program_number,
                            decode_hub
                                .frame_for(p.program_number)
                                .map(|f| f.slot.lock().frames)
                                .unwrap_or(0)
                        )
                    })
                    .collect();
                eprintln!(
                    "[preview] t={:.1}s locked={} programs={} selected={} audio_s={} frames=[{}] mask={:#x} monitor={} vdrop={}",
                    started.elapsed().as_secs_f64(),
                    decoder.locked(),
                    decode_hub.programs().len(),
                    sel,
                    audio_samples as f64 / 48000.0,
                    frames.join(" "),
                    mask.load(Ordering::Relaxed),
                    monitor_on_for_thread.load(Ordering::Relaxed),
                    decode_hub.dropped_video_packets()
                );
            }
            // Realtime pacing.
            let target = Duration::from_secs_f64(samples_done as f64 / rate);
            let elapsed = started.elapsed();
            if target > elapsed {
                std::thread::sleep((target - elapsed).min(Duration::from_millis(50)));
            }
        }
    });

    let mut ui = MultiScreenUi::default();
    ui.open = true;
    ui.hub = Some(hub);
    ui.geometry = MultiGeometry {
        x: Some(330.0),
        y: Some(60.0),
        w: Some(1280.0),
        h: Some(720.0),
        maximized: false,
    };
    let state = Arc::new(parking_lot::Mutex::new(ui));

    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("SDR Studio root preview")
            .with_inner_size([300.0, 160.0])
            .with_position([10.0, 10.0]),
        ..Default::default()
    };
    eframe::run_native(
        "sdrstudio-ms-preview",
        options,
        Box::new(move |_cc| Ok(Box::new(PreviewApp { multi: state }))),
    )
}
