//! C FFI bindings for the `mavwire` `MAVLink` v1/v2 decoder.
//!
//! Exposes a decode-only subset of `mavwire`'s API: decode a single v2 (or
//! v1) frame from a raw byte buffer into an opaque message handle, then
//! read its fields via a `mavwire_message_as_<type>` function that fills a
//! plain C struct - one call per message, rather than one accessor call
//! per field, since `MAVLink` has many small messages with several fields
//! each. See `include/mavwire.h` for the generated C declarations.
//!
//! This crate is a plain (non-`no_std`) library: it targets host
//! environments linking a shared or static C library, not the embedded
//! `no_alloc` use case `mavwire` itself supports. Embedded consumers
//! should use the `mavwire` Rust crate directly.

use std::ffi::c_char;
use std::ptr;

use mavwire::MavMessage;
use mavwire::message::{
    Attitude, CommandAck, CommandLong, GlobalPositionInt, GpsRawInt, Heartbeat, ParamValue,
    RcChannels, StatusText, SysStatus, VfrHud,
};

/// Opaque handle to a decoded `MAVLink` message, owned by the caller until
/// freed with [`mavwire_message_free`].
pub struct MavwireMessage {
    system_id: u8,
    component_id: u8,
    sequence: u8,
    message: MavMessage,
}

/// Error codes returned by [`mavwire_decode`].
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MavwireError {
    /// No error.
    Ok = 0,
    /// The `buf` pointer was NULL.
    NullInput = 1,
    /// The frame itself was malformed (bad magic byte, wrong length,
    /// unsupported v2 signing).
    Frame = 2,
    /// The message id is unknown/undecoded, or the checksum didn't match.
    Message = 3,
}

impl From<mavwire::MavError> for MavwireError {
    fn from(e: mavwire::MavError) -> Self {
        match e {
            mavwire::MavError::Frame(_) => Self::Frame,
            // covers Message(_) and any future non_exhaustive variant
            _ => Self::Message,
        }
    }
}

/// Decodes a single `MAVLink` v1 or v2 frame from the start of `buf`
/// (`len` bytes long). `buf` may contain trailing bytes after the frame
/// (e.g. the start of the next frame in a stream); only the leading frame
/// is parsed.
///
/// On success, returns a non-NULL handle (free it with
/// [`mavwire_message_free`] when done) and, if `out_error` is non-NULL,
/// writes [`MavwireError::Ok`] through it. On failure, returns NULL and,
/// if `out_error` is non-NULL, writes the reason through it.
///
/// # Safety
/// `buf` must be NULL or valid for reads of `len` bytes. `out_error` must
/// be NULL or a pointer valid for a single `u8`-sized write.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mavwire_decode(
    buf: *const u8,
    len: usize,
    out_error: *mut MavwireError,
) -> *mut MavwireMessage {
    let set_error = |code: MavwireError| {
        if !out_error.is_null() {
            // SAFETY: caller guarantees `out_error` is a valid write target or NULL.
            unsafe {
                out_error.write(code);
            }
        }
    };

    if buf.is_null() {
        set_error(MavwireError::NullInput);
        return ptr::null_mut();
    }

    // SAFETY: caller guarantees `buf` is valid for reads of `len` bytes.
    let bytes = unsafe { core::slice::from_raw_parts(buf, len) };

    let frame = match mavwire::Frame::parse(bytes) {
        Ok(frame) => frame,
        Err(e) => {
            set_error(MavwireError::from(mavwire::MavError::from(e)));
            return ptr::null_mut();
        }
    };

    match MavMessage::decode(&frame) {
        Ok(message) => {
            set_error(MavwireError::Ok);
            Box::into_raw(Box::new(MavwireMessage {
                system_id: frame.system_id(),
                component_id: frame.component_id(),
                sequence: frame.sequence(),
                message,
            }))
        }
        Err(e) => {
            set_error(MavwireError::from(mavwire::MavError::from(e)));
            ptr::null_mut()
        }
    }
}

/// Frees a message handle returned by [`mavwire_decode`]. Passing NULL is
/// a no-op.
///
/// # Safety
/// `msg` must be NULL or a pointer previously returned by [`mavwire_decode`]
/// that has not already been freed.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mavwire_message_free(msg: *mut MavwireMessage) {
    if !msg.is_null() {
        // SAFETY: caller guarantees `msg` is a live handle from `mavwire_decode`.
        drop(unsafe { Box::from_raw(msg) });
    }
}

/// The message's `MAVLink` message id (e.g. `0` for HEARTBEAT), or
/// `0xFFFFFFFF` for a NULL handle.
///
/// # Safety
/// `msg` must be NULL or a valid, non-freed handle from [`mavwire_decode`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mavwire_message_id(msg: *const MavwireMessage) -> u32 {
    // SAFETY: caller guarantees `msg` is a valid handle or NULL.
    match unsafe { msg.as_ref() } {
        Some(m) => match m.message {
            MavMessage::Heartbeat(_) => 0,
            MavMessage::SysStatus(_) => 1,
            MavMessage::ParamValue(_) => 22,
            MavMessage::GpsRawInt(_) => 24,
            MavMessage::Attitude(_) => 30,
            MavMessage::GlobalPositionInt(_) => 33,
            MavMessage::RcChannels(_) => 65,
            MavMessage::VfrHud(_) => 74,
            MavMessage::CommandLong(_) => 76,
            MavMessage::CommandAck(_) => 77,
            MavMessage::StatusText(_) => 253,
            _ => u32::MAX,
        },
        None => u32::MAX,
    }
}

/// The sending system's ID, or `0` for a NULL handle.
///
/// # Safety
/// `msg` must be NULL or a valid, non-freed handle from [`mavwire_decode`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mavwire_message_system_id(msg: *const MavwireMessage) -> u8 {
    // SAFETY: caller guarantees `msg` is a valid handle or NULL.
    unsafe { msg.as_ref() }.map_or(0, |m| m.system_id)
}

/// The sending component's ID, or `0` for a NULL handle.
///
/// # Safety
/// `msg` must be NULL or a valid, non-freed handle from [`mavwire_decode`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mavwire_message_component_id(msg: *const MavwireMessage) -> u8 {
    // SAFETY: caller guarantees `msg` is a valid handle or NULL.
    unsafe { msg.as_ref() }.map_or(0, |m| m.component_id)
}

/// The frame's sequence number, or `0` for a NULL handle.
///
/// # Safety
/// `msg` must be NULL or a valid, non-freed handle from [`mavwire_decode`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mavwire_message_sequence(msg: *const MavwireMessage) -> u8 {
    // SAFETY: caller guarantees `msg` is a valid handle or NULL.
    unsafe { msg.as_ref() }.map_or(0, |m| m.sequence)
}

/// Copies a Rust `&str` into a fixed-size C buffer, truncating to fit and
/// always NUL-terminating (so `cap` must be at least 1).
fn copy_str_into(s: &str, buf: &mut [c_char]) {
    let bytes = s.as_bytes();
    let n = bytes.len().min(buf.len() - 1);
    for (dst, &b) in buf.iter_mut().zip(bytes.iter().take(n)) {
        #[allow(
            clippy::cast_possible_wrap,
            reason = "reinterpreting a UTF-8 byte (always < 0x80 for callsign/status text) as c_char"
        )]
        {
            *dst = b as c_char;
        }
    }
    buf[n] = 0;
}

/// HEARTBEAT (id 0): system presence/type/mode.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct MavwireHeartbeat {
    /// Vehicle/component type (`MAV_TYPE`).
    pub mav_type: u8,
    /// Autopilot type/class (`MAV_AUTOPILOT`).
    pub autopilot: u8,
    /// System mode bitmask (`MAV_MODE_FLAG`).
    pub base_mode: u8,
    /// Autopilot-specific navigation mode.
    pub custom_mode: u32,
    /// System status (`MAV_STATE`).
    pub system_status: u8,
    /// `MAVLink` version this node speaks.
    pub mavlink_version: u8,
}

impl From<Heartbeat> for MavwireHeartbeat {
    fn from(m: Heartbeat) -> Self {
        Self {
            mav_type: m.mav_type,
            autopilot: m.autopilot,
            base_mode: m.base_mode,
            custom_mode: m.custom_mode,
            system_status: m.system_status,
            mavlink_version: m.mavlink_version,
        }
    }
}

/// `SYS_STATUS` (id 1): onboard sensor and battery health.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct MavwireSysStatus {
    /// Battery voltage, millivolts.
    pub voltage_battery: u16,
    /// Battery current, centiamps (`-1` if not measured).
    pub current_battery: i16,
    /// Remaining battery, percent (`-1` if not measured).
    pub battery_remaining: i8,
    /// Autopilot main loop load, permille.
    pub load: u16,
}

impl From<SysStatus> for MavwireSysStatus {
    fn from(m: SysStatus) -> Self {
        Self {
            voltage_battery: m.voltage_battery,
            current_battery: m.current_battery,
            battery_remaining: m.battery_remaining,
            load: m.load,
        }
    }
}

/// `GPS_RAW_INT` (id 24): raw GPS fix.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct MavwireGpsRawInt {
    /// GPS fix type.
    pub fix_type: u8,
    /// Latitude in `WGS84`, degrees * 1e7.
    pub lat: i32,
    /// Longitude in `WGS84`, degrees * 1e7.
    pub lon: i32,
    /// Altitude (MSL), millimeters.
    pub alt: i32,
    /// Number of visible satellites (`0xFF` if unknown).
    pub satellites_visible: u8,
}

impl From<GpsRawInt> for MavwireGpsRawInt {
    fn from(m: GpsRawInt) -> Self {
        Self {
            fix_type: m.fix_type,
            lat: m.lat,
            lon: m.lon,
            alt: m.alt,
            satellites_visible: m.satellites_visible,
        }
    }
}

/// ATTITUDE (id 30): roll/pitch/yaw and their rates.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct MavwireAttitude {
    /// Roll angle, radians.
    pub roll: f32,
    /// Pitch angle, radians.
    pub pitch: f32,
    /// Yaw angle, radians.
    pub yaw: f32,
    /// Roll angular speed, rad/s.
    pub rollspeed: f32,
    /// Pitch angular speed, rad/s.
    pub pitchspeed: f32,
    /// Yaw angular speed, rad/s.
    pub yawspeed: f32,
}

impl From<Attitude> for MavwireAttitude {
    fn from(m: Attitude) -> Self {
        Self {
            roll: m.roll,
            pitch: m.pitch,
            yaw: m.yaw,
            rollspeed: m.rollspeed,
            pitchspeed: m.pitchspeed,
            yawspeed: m.yawspeed,
        }
    }
}

/// `GLOBAL_POSITION_INT` (id 33): fused global position.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct MavwireGlobalPositionInt {
    /// Latitude in `WGS84`, degrees * 1e7.
    pub lat: i32,
    /// Longitude in `WGS84`, degrees * 1e7.
    pub lon: i32,
    /// Altitude (MSL), millimeters.
    pub alt: i32,
    /// Altitude above ground/home, millimeters.
    pub relative_alt: i32,
    /// Vehicle heading, centidegrees.
    pub hdg: u16,
}

impl From<GlobalPositionInt> for MavwireGlobalPositionInt {
    fn from(m: GlobalPositionInt) -> Self {
        Self {
            lat: m.lat,
            lon: m.lon,
            alt: m.alt,
            relative_alt: m.relative_alt,
            hdg: m.hdg,
        }
    }
}

/// `RC_CHANNELS` (id 65): raw RC receiver channel values.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct MavwireRcChannels {
    /// Raw channel values, microseconds (18 channels).
    pub channels: [u16; 18],
    /// Total number of RC channels received.
    pub chancount: u8,
    /// Receive signal strength (`0`-`254`, `255` if unknown).
    pub rssi: u8,
}

impl From<RcChannels> for MavwireRcChannels {
    fn from(m: RcChannels) -> Self {
        Self {
            channels: m.channels,
            chancount: m.chancount,
            rssi: m.rssi,
        }
    }
}

/// `VFR_HUD` (id 74): airspeed/altitude/heading HUD data.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct MavwireVfrHud {
    /// Indicated airspeed, m/s.
    pub airspeed: f32,
    /// Ground speed, m/s.
    pub groundspeed: f32,
    /// Altitude (MSL), meters.
    pub alt: f32,
    /// Climb rate, m/s.
    pub climb: f32,
    /// Heading, degrees.
    pub heading: i16,
    /// Throttle, percent.
    pub throttle: u16,
}

impl From<VfrHud> for MavwireVfrHud {
    fn from(m: VfrHud) -> Self {
        Self {
            airspeed: m.airspeed,
            groundspeed: m.groundspeed,
            alt: m.alt,
            climb: m.climb,
            heading: m.heading,
            throttle: m.throttle,
        }
    }
}

/// `PARAM_VALUE` (id 22): a single parameter's current value.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct MavwireParamValue {
    /// Parameter name, NUL-terminated.
    pub param_id: [c_char; 17],
    /// Parameter value (always `MAVLink`'s generic `f32` encoding).
    pub param_value: f32,
    /// Onboard parameter type (`MAV_PARAM_TYPE`).
    pub param_type: u8,
    /// Total number of onboard parameters.
    pub param_count: u16,
    /// Index of this parameter among all onboard parameters.
    pub param_index: u16,
}

impl From<ParamValue> for MavwireParamValue {
    fn from(m: ParamValue) -> Self {
        let mut param_id = [0 as c_char; 17];
        copy_str_into(m.param_id.as_str(), &mut param_id);
        Self {
            param_id,
            param_value: m.param_value,
            param_type: m.param_type,
            param_count: m.param_count,
            param_index: m.param_index,
        }
    }
}

/// `COMMAND_LONG` (id 76): sends a command with up to seven parameters.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct MavwireCommandLong {
    /// System id of the target.
    pub target_system: u8,
    /// Component id of the target.
    pub target_component: u8,
    /// Command to execute (`MAV_CMD`).
    pub command: u16,
    /// `0`: first transmission, `1+`: confirmation/retransmission count.
    pub confirmation: u8,
    /// Command-specific parameters 1-7.
    pub params: [f32; 7],
}

impl From<CommandLong> for MavwireCommandLong {
    fn from(m: CommandLong) -> Self {
        Self {
            target_system: m.target_system,
            target_component: m.target_component,
            command: m.command,
            confirmation: m.confirmation,
            params: m.params,
        }
    }
}

/// `COMMAND_ACK` (id 77): the result of executing a `COMMAND_LONG`.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct MavwireCommandAck {
    /// The command being acknowledged (`MAV_CMD`).
    pub command: u16,
    /// The command's result (`MAV_RESULT`).
    pub result: u8,
    /// Completion progress, `0`-`100`.
    pub progress: u8,
}

impl From<CommandAck> for MavwireCommandAck {
    fn from(m: CommandAck) -> Self {
        Self {
            command: m.command,
            result: m.result,
            progress: m.progress,
        }
    }
}

/// `STATUSTEXT` (id 253): a human-readable status/log message.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct MavwireStatusText {
    /// Severity (`MAV_SEVERITY`, syslog levels: `0` = emergency, `7` = debug).
    pub severity: u8,
    /// The status text, NUL-terminated.
    pub text: [c_char; 51],
}

impl From<StatusText> for MavwireStatusText {
    fn from(m: StatusText) -> Self {
        let mut text = [0 as c_char; 51];
        copy_str_into(m.text.as_str(), &mut text);
        Self {
            severity: m.severity,
            text,
        }
    }
}

// Each `mavwire_message_as_<type>` accessor below has the same shape
// (return false and leave `*out` untouched unless `msg` holds that exact
// variant, otherwise fill `*out` and return true), written out by hand
// rather than generated by a macro: `cbindgen` does static analysis of
// the source, not macro expansion, so a `macro_rules!`-generated function
// (and the struct types it references) is invisible to it and silently
// missing from the generated header - confirmed by generating the header
// once with a macro version of these and finding every one of them, and
// every Mavwire* struct, absent from the output.

/// Reads this message's fields into `*out` if it is a HEARTBEAT message.
///
/// Returns `true` and fills `*out` on a match; returns `false` (leaving
/// `*out` untouched) otherwise.
///
/// # Safety
/// `msg` must be NULL or a valid, non-freed handle from [`mavwire_decode`].
/// `out` must be a valid pointer to writable memory of the matching type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mavwire_message_as_heartbeat(
    msg: *const MavwireMessage,
    out: *mut MavwireHeartbeat,
) -> bool {
    // SAFETY: caller guarantees `msg` is a valid handle or NULL.
    let Some(m) = (unsafe { msg.as_ref() }) else {
        return false;
    };
    let MavMessage::Heartbeat(inner) = m.message else {
        return false;
    };
    // SAFETY: caller guarantees `out` is a valid write target.
    unsafe {
        out.write(inner.into());
    }
    true
}

/// Reads this message's fields into `*out` if it is a `SYS_STATUS` message.
///
/// Returns `true` and fills `*out` on a match; returns `false` (leaving
/// `*out` untouched) otherwise.
///
/// # Safety
/// `msg` must be NULL or a valid, non-freed handle from [`mavwire_decode`].
/// `out` must be a valid pointer to writable memory of the matching type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mavwire_message_as_sys_status(
    msg: *const MavwireMessage,
    out: *mut MavwireSysStatus,
) -> bool {
    // SAFETY: caller guarantees `msg` is a valid handle or NULL.
    let Some(m) = (unsafe { msg.as_ref() }) else {
        return false;
    };
    let MavMessage::SysStatus(inner) = m.message else {
        return false;
    };
    // SAFETY: caller guarantees `out` is a valid write target.
    unsafe {
        out.write(inner.into());
    }
    true
}

/// Reads this message's fields into `*out` if it is a `GPS_RAW_INT` message.
///
/// Returns `true` and fills `*out` on a match; returns `false` (leaving
/// `*out` untouched) otherwise.
///
/// # Safety
/// `msg` must be NULL or a valid, non-freed handle from [`mavwire_decode`].
/// `out` must be a valid pointer to writable memory of the matching type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mavwire_message_as_gps_raw_int(
    msg: *const MavwireMessage,
    out: *mut MavwireGpsRawInt,
) -> bool {
    // SAFETY: caller guarantees `msg` is a valid handle or NULL.
    let Some(m) = (unsafe { msg.as_ref() }) else {
        return false;
    };
    let MavMessage::GpsRawInt(inner) = m.message else {
        return false;
    };
    // SAFETY: caller guarantees `out` is a valid write target.
    unsafe {
        out.write(inner.into());
    }
    true
}

/// Reads this message's fields into `*out` if it is an ATTITUDE message.
///
/// Returns `true` and fills `*out` on a match; returns `false` (leaving
/// `*out` untouched) otherwise.
///
/// # Safety
/// `msg` must be NULL or a valid, non-freed handle from [`mavwire_decode`].
/// `out` must be a valid pointer to writable memory of the matching type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mavwire_message_as_attitude(
    msg: *const MavwireMessage,
    out: *mut MavwireAttitude,
) -> bool {
    // SAFETY: caller guarantees `msg` is a valid handle or NULL.
    let Some(m) = (unsafe { msg.as_ref() }) else {
        return false;
    };
    let MavMessage::Attitude(inner) = m.message else {
        return false;
    };
    // SAFETY: caller guarantees `out` is a valid write target.
    unsafe {
        out.write(inner.into());
    }
    true
}

/// Reads this message's fields into `*out` if it is a
/// `GLOBAL_POSITION_INT` message.
///
/// Returns `true` and fills `*out` on a match; returns `false` (leaving
/// `*out` untouched) otherwise.
///
/// # Safety
/// `msg` must be NULL or a valid, non-freed handle from [`mavwire_decode`].
/// `out` must be a valid pointer to writable memory of the matching type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mavwire_message_as_global_position_int(
    msg: *const MavwireMessage,
    out: *mut MavwireGlobalPositionInt,
) -> bool {
    // SAFETY: caller guarantees `msg` is a valid handle or NULL.
    let Some(m) = (unsafe { msg.as_ref() }) else {
        return false;
    };
    let MavMessage::GlobalPositionInt(inner) = m.message else {
        return false;
    };
    // SAFETY: caller guarantees `out` is a valid write target.
    unsafe {
        out.write(inner.into());
    }
    true
}

/// Reads this message's fields into `*out` if it is an `RC_CHANNELS`
/// message.
///
/// Returns `true` and fills `*out` on a match; returns `false` (leaving
/// `*out` untouched) otherwise.
///
/// # Safety
/// `msg` must be NULL or a valid, non-freed handle from [`mavwire_decode`].
/// `out` must be a valid pointer to writable memory of the matching type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mavwire_message_as_rc_channels(
    msg: *const MavwireMessage,
    out: *mut MavwireRcChannels,
) -> bool {
    // SAFETY: caller guarantees `msg` is a valid handle or NULL.
    let Some(m) = (unsafe { msg.as_ref() }) else {
        return false;
    };
    let MavMessage::RcChannels(inner) = m.message else {
        return false;
    };
    // SAFETY: caller guarantees `out` is a valid write target.
    unsafe {
        out.write(inner.into());
    }
    true
}

/// Reads this message's fields into `*out` if it is a `VFR_HUD` message.
///
/// Returns `true` and fills `*out` on a match; returns `false` (leaving
/// `*out` untouched) otherwise.
///
/// # Safety
/// `msg` must be NULL or a valid, non-freed handle from [`mavwire_decode`].
/// `out` must be a valid pointer to writable memory of the matching type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mavwire_message_as_vfr_hud(
    msg: *const MavwireMessage,
    out: *mut MavwireVfrHud,
) -> bool {
    // SAFETY: caller guarantees `msg` is a valid handle or NULL.
    let Some(m) = (unsafe { msg.as_ref() }) else {
        return false;
    };
    let MavMessage::VfrHud(inner) = m.message else {
        return false;
    };
    // SAFETY: caller guarantees `out` is a valid write target.
    unsafe {
        out.write(inner.into());
    }
    true
}

/// Reads this message's fields into `*out` if it is a `PARAM_VALUE`
/// message.
///
/// Returns `true` and fills `*out` on a match; returns `false` (leaving
/// `*out` untouched) otherwise.
///
/// # Safety
/// `msg` must be NULL or a valid, non-freed handle from [`mavwire_decode`].
/// `out` must be a valid pointer to writable memory of the matching type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mavwire_message_as_param_value(
    msg: *const MavwireMessage,
    out: *mut MavwireParamValue,
) -> bool {
    // SAFETY: caller guarantees `msg` is a valid handle or NULL.
    let Some(m) = (unsafe { msg.as_ref() }) else {
        return false;
    };
    let MavMessage::ParamValue(inner) = m.message else {
        return false;
    };
    // SAFETY: caller guarantees `out` is a valid write target.
    unsafe {
        out.write(inner.into());
    }
    true
}

/// Reads this message's fields into `*out` if it is a `COMMAND_LONG`
/// message.
///
/// Returns `true` and fills `*out` on a match; returns `false` (leaving
/// `*out` untouched) otherwise.
///
/// # Safety
/// `msg` must be NULL or a valid, non-freed handle from [`mavwire_decode`].
/// `out` must be a valid pointer to writable memory of the matching type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mavwire_message_as_command_long(
    msg: *const MavwireMessage,
    out: *mut MavwireCommandLong,
) -> bool {
    // SAFETY: caller guarantees `msg` is a valid handle or NULL.
    let Some(m) = (unsafe { msg.as_ref() }) else {
        return false;
    };
    let MavMessage::CommandLong(inner) = m.message else {
        return false;
    };
    // SAFETY: caller guarantees `out` is a valid write target.
    unsafe {
        out.write(inner.into());
    }
    true
}

/// Reads this message's fields into `*out` if it is a `COMMAND_ACK`
/// message.
///
/// Returns `true` and fills `*out` on a match; returns `false` (leaving
/// `*out` untouched) otherwise.
///
/// # Safety
/// `msg` must be NULL or a valid, non-freed handle from [`mavwire_decode`].
/// `out` must be a valid pointer to writable memory of the matching type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mavwire_message_as_command_ack(
    msg: *const MavwireMessage,
    out: *mut MavwireCommandAck,
) -> bool {
    // SAFETY: caller guarantees `msg` is a valid handle or NULL.
    let Some(m) = (unsafe { msg.as_ref() }) else {
        return false;
    };
    let MavMessage::CommandAck(inner) = m.message else {
        return false;
    };
    // SAFETY: caller guarantees `out` is a valid write target.
    unsafe {
        out.write(inner.into());
    }
    true
}

/// Reads this message's fields into `*out` if it is a `STATUSTEXT` message.
///
/// Returns `true` and fills `*out` on a match; returns `false` (leaving
/// `*out` untouched) otherwise.
///
/// # Safety
/// `msg` must be NULL or a valid, non-freed handle from [`mavwire_decode`].
/// `out` must be a valid pointer to writable memory of the matching type.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mavwire_message_as_statustext(
    msg: *const MavwireMessage,
    out: *mut MavwireStatusText,
) -> bool {
    // SAFETY: caller guarantees `msg` is a valid handle or NULL.
    let Some(m) = (unsafe { msg.as_ref() }) else {
        return false;
    };
    let MavMessage::StatusText(inner) = m.message else {
        return false;
    };
    // SAFETY: caller guarantees `out` is a valid write target.
    unsafe {
        out.write(inner.into());
    }
    true
}

/// The `mavwire` crate version, as a NUL-terminated, statically allocated
/// string (e.g. `"0.1.0"`). Do not free.
#[unsafe(no_mangle)]
pub extern "C" fn mavwire_version() -> *const c_char {
    const VERSION: &str = concat!(env!("CARGO_PKG_VERSION"), "\0");
    VERSION.as_ptr().cast::<c_char>()
}
