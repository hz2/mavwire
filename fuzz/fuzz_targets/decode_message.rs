#![no_main]
// patches in the correct checksum so every parsed frame reaches the message decoders
use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: &[u8]| {
    let Ok(frame) = mavwire::Frame::parse(data) else { return };
    let Some(extra) = mavwire::MavMessage::crc_extra(frame.message_id()) else { return };
    let len = frame.byte_len();
    let mut buf = data[..len].to_vec();
    let sum = mavwire::crc::checksum(&buf[1..len - 2], extra).to_le_bytes();
    buf[len - 2..].copy_from_slice(&sum);
    if let Ok(frame) = mavwire::Frame::parse(&buf) {
        let _ = mavwire::MavMessage::decode(&frame);
    }
});
