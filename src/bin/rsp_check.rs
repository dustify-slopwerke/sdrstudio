//! Minimal hardware smoke test: stream IQ and report level/peaks.

use std::sync::atomic::Ordering;

use anyhow::{Result, bail};
use sdrstudio::radio::{self, BackendKind, RadioConfig};

fn main() -> Result<()> {
    let (devices, notes) = radio::enumerate_devices();
    for note in &notes {
        eprintln!("note: {note}");
    }
    for (i, d) in devices.iter().enumerate() {
        println!("[{i}] {} {} serial={}", d.backend.label(), d.name, d.serial);
    }
    let Some(device) = devices.iter().find(|d| d.backend == BackendKind::Sdrplay) else {
        bail!("no SDRplay device");
    };
    let config = RadioConfig::default();
    let mut session = radio::start(device, &config)?;
    let mut consumer = session.take_consumer();
    let mut iq = Vec::new();
    let mut n = 0usize;
    let start = std::time::Instant::now();
    while start.elapsed().as_secs_f32() < 3.0 {
        let pairs = radio::ring::read_iq_complex(&mut consumer, &mut iq, 65536);
        if pairs == 0 {
            std::thread::sleep(std::time::Duration::from_millis(2));
            continue;
        }
        n += pairs;
        if n >= 2_000_000 {
            let power: f64 = iq.iter().map(|z| z.norm_sqr() as f64).sum::<f64>() / iq.len() as f64;
            let dc_i: f32 = iq.iter().map(|z| z.re).sum::<f32>() / iq.len() as f32;
            let dc_q: f32 = iq.iter().map(|z| z.im).sum::<f32>() / iq.len() as f32;
            println!(
                "samples={} rate={} power={:.1} dBFS dc=({:.4},{:.4}) dropped={} overflows={}",
                session.status.samples.load(Ordering::Relaxed),
                session.status.rate(),
                10.0 * power.max(1e-20).log10(),
                dc_i,
                dc_q,
                session.status.dropped_samples(),
                session.status.overrun_count()
            );
            n = 0;
            if iq.len() > 0 {
                break;
            }
        }
    }
    session.stop();
    std::thread::sleep(std::time::Duration::from_millis(100));
    if let Some(err) = session.status.take_error() {
        bail!("radio error: {err}");
    }
    println!("ok: streamed IQ");
    Ok(())
}
