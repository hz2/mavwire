//! A `no_std`, allocation-free parser and encoder for `MAVLink` v1/v2
//! telemetry messages, the wire protocol used by most drone/autopilot
//! flight stacks (`ArduPilot`, PX4) and ground control stations.
//!
//! This crate is a skeleton under active development; frame parsing and
//! message decoding are not yet implemented.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub mod crc;
pub mod error;
pub mod frame;
