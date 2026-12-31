//! APRS 1.0.1 information-field decoding.
//!
//! The parser lives in [`wavecore::aprs`] so the modem library and SDR Studio
//! share one implementation.  This module re-exports it for existing callers.

pub use wavecore::aprs::*;
