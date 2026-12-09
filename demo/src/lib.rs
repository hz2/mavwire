//! Browser demo for mavwire. The page writes its input into the input buffer,
//! calls [`decode`], and reads the result text back out of the output buffer.
//! No wasm-bindgen: three exports and a few lines of JavaScript.

use std::cell::RefCell;

const INPUT_CAP: usize = 4096;

thread_local! {
    static INPUT: RefCell<Vec<u8>> = RefCell::new(vec![0; INPUT_CAP]);
    static OUTPUT: RefCell<String> = const { RefCell::new(String::new()) };
}

/// Returns the address of the input buffer the page writes into.
#[unsafe(no_mangle)]
pub extern "C" fn input_ptr() -> *mut u8 {
    INPUT.with(|b| b.borrow_mut().as_mut_ptr())
}

/// Decodes the first `len` bytes of the input buffer and returns the length
/// of the result text, which [`output_ptr`] points at.
#[unsafe(no_mangle)]
pub extern "C" fn decode(len: usize) -> usize {
    let text = INPUT.with(|b| {
        let b = b.borrow();
        let s = core::str::from_utf8(&b[..len.min(INPUT_CAP)]).unwrap_or("");
        render(s.trim())
    });
    OUTPUT.with(|o| {
        *o.borrow_mut() = text;
        o.borrow().len()
    })
}

/// Returns the address of the last result text.
#[unsafe(no_mangle)]
pub extern "C" fn output_ptr() -> *const u8 {
    OUTPUT.with(|o| o.borrow().as_ptr())
}

fn parse_hex(s: &str) -> Result<Vec<u8>, String> {
    let digits: String = s.chars().filter(|c| !c.is_whitespace()).collect();
    if digits.len() % 2 != 0 {
        return Err(format!("odd number of hex digits ({})", digits.len()));
    }
    (0..digits.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&digits[i..i + 2], 16).map_err(|_| format!("not hex at {i}")))
        .collect()
}

fn render(input: &str) -> String {
    let bytes = match parse_hex(input) {
        Ok(b) => b,
        Err(e) => return format!("input error: {e}"),
    };
    let header = mavwire::Frame::parse(&bytes).map_or(String::new(), |f| {
        format!(
            "from system {} component {}, sequence {}\n",
            f.system_id(),
            f.component_id(),
            f.sequence()
        )
    });
    match mavwire::decode(&bytes) {
        Ok(msg) => format!(
            "{header}{}\n--- decoded fields ---\n{msg:#?}",
            summary(&msg)
        ),
        Err(e) => format!("error: {e}"),
    }
}

// one plain-language line per message, in everyday units
fn summary(msg: &mavwire::MavMessage) -> String {
    use mavwire::MavMessage as M;
    match msg {
        M::Heartbeat(h) => {
            let vehicle = match h.mav_type {
                1 => "fixed wing",
                2 => "quadrotor",
                10 => "ground rover",
                12 => "submarine",
                13 => "hexarotor",
                14 => "octorotor",
                _ => "other vehicle",
            };
            let autopilot = match h.autopilot {
                3 => "ArduPilot",
                12 => "PX4",
                8 => "no autopilot (e.g. a ground station)",
                _ => "other autopilot",
            };
            let armed = if h.base_mode & 0x80 != 0 {
                "armed"
            } else {
                "disarmed"
            };
            format!(
                "heartbeat: {vehicle} (type {}), {autopilot} (autopilot {}), {armed}",
                h.mav_type, h.autopilot
            )
        }
        M::Attitude(a) => format!(
            "roll {:.1} deg, pitch {:.1} deg, yaw {:.1} deg at {:.1} s since boot",
            a.roll.to_degrees(),
            a.pitch.to_degrees(),
            a.yaw.to_degrees(),
            f64::from(a.time_boot_ms) / 1000.0
        ),
        M::ParamValue(p) => format!(
            "parameter {} = {} ({} of {})",
            p.param_id.as_str(),
            p.param_value,
            p.param_index + 1,
            p.param_count
        ),
        M::GlobalPositionInt(g) => format!(
            "position {:.7}, {:.7}, {:.1} m above sea level, {:.1} m above home",
            f64::from(g.lat) / 1e7,
            f64::from(g.lon) / 1e7,
            f64::from(g.alt) / 1000.0,
            f64::from(g.relative_alt) / 1000.0
        ),
        M::GpsRawInt(g) => format!(
            "GPS fix type {}, {:.7}, {:.7}, {} satellites",
            g.fix_type,
            f64::from(g.lat) / 1e7,
            f64::from(g.lon) / 1e7,
            g.satellites_visible
        ),
        M::VfrHud(v) => format!(
            "airspeed {:.1} m/s, ground speed {:.1} m/s, altitude {:.1} m, climb {:.1} m/s, heading {} deg",
            v.airspeed, v.groundspeed, v.alt, v.climb, v.heading
        ),
        M::SysStatus(s) => format!(
            "battery {:.2} V, load {:.1}%",
            f64::from(s.voltage_battery) / 1000.0,
            f64::from(s.load) / 10.0
        ),
        other => format!(
            "{}",
            format!("{other:?}").split('(').next().unwrap_or_default()
        ),
    }
}
