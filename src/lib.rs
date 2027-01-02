#![recursion_limit = "256"]
//! Digital-first SDR receiver built on the `wavecore` softmodem library.
//!
//! The crate is split into a hardware layer ([`radio`]), a streaming DSP
//! pipeline ([`dsp`]), protocol decoders ([`decode`], [`aprs`]), audio routing
//! ([`audio`]) and the egui interface ([`ui`]).

pub mod aprs;
pub mod audio;
pub mod avsync;
pub mod decode;
pub mod dsp;
pub mod kiss_monitor;
pub mod monitor_mixer;
pub mod mpx;
pub mod multiscreen;
pub mod radio;
pub mod rds;
pub mod session;
pub mod tiles;
pub mod ui;
pub mod video;
pub mod wfm;
