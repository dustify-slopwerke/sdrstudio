//! egui interface.

pub mod app;
pub mod decoder_tree;
pub mod feed_filter;
pub mod map;
pub mod multiscreen;
pub mod spectrum;
pub mod theme;
pub mod widgets;

pub use app::StudioApp;

use std::sync::atomic::{AtomicBool, Ordering};

static SHUTDOWN_REQUESTED: AtomicBool = AtomicBool::new(false);

pub(crate) fn shutdown_requested() -> bool {
    SHUTDOWN_REQUESTED.load(Ordering::Relaxed)
}

#[cfg(unix)]
extern "C" fn request_shutdown(_signal: libc::c_int) {
    SHUTDOWN_REQUESTED.store(true, Ordering::Relaxed);
}

pub fn run() -> eframe::Result {
    // Treat SIGTERM/SIGINT as a window-close request so the SDR stream is
    // stopped cleanly (Uninit) and config/session state is saved instead of
    // leaving the SDRplay service needing a restart.  Windows closes the
    // window normally and has no SIGTERM equivalent.
    #[cfg(unix)]
    unsafe {
        libc::signal(
            libc::SIGTERM,
            request_shutdown as *const () as libc::sighandler_t,
        );
        libc::signal(
            libc::SIGINT,
            request_shutdown as *const () as libc::sighandler_t,
        );
    }
    let saved = app::load_config();
    let mut viewport = egui::ViewportBuilder::default()
        .with_title("SDR Studio")
        .with_inner_size([1500.0, 930.0])
        .with_min_inner_size([1180.0, 720.0])
        .with_app_id("sdrstudio");
    if let Some(saved) = &saved {
        let (position, size, maximized) = saved.viewport_state();
        if let Some([w, h]) = size {
            viewport = viewport.with_inner_size([w.max(1180.0), h.max(720.0)]);
        }
        if let Some(position) = position {
            viewport = viewport.with_position(position);
        }
        if maximized {
            viewport = viewport.with_maximized(true);
        }
    }
    let options = eframe::NativeOptions {
        viewport,
        ..Default::default()
    };
    eframe::run_native(
        "SDR Studio",
        options,
        Box::new(|cc| Ok(Box::new(StudioApp::new(cc)))),
    )
}
