//! SDR Studio: a digital-first SDR receiver.
#![cfg_attr(all(windows, not(debug_assertions)), windows_subsystem = "windows")]

fn main() -> eframe::Result {
    sdrstudio::ui::run()
}
