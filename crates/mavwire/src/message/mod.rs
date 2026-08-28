//! Message-id-dispatched decoding/encoding of a frame's payload into a
//! typed [`MavMessage`].

mod heartbeat;
mod payload;

pub use heartbeat::Heartbeat;

use crate::error::MessageError;
use crate::frame::Frame;

/// A decoded `MAVLink` message, one variant per supported message id.
///
/// `#[non_exhaustive]`: more message ids will be added.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub enum MavMessage {
    /// HEARTBEAT (id 0).
    Heartbeat(Heartbeat),
}

impl MavMessage {
    /// The `crc_extra` byte for a given message id, or `None` if this crate
    /// doesn't decode that message.
    #[must_use]
    pub const fn crc_extra(message_id: u32) -> Option<u8> {
        match message_id {
            heartbeat::ID => Some(heartbeat::CRC_EXTRA),
            _ => None,
        }
    }

    /// Decodes a parsed [`Frame`]'s payload, first verifying its checksum
    /// using this message's `crc_extra` byte.
    ///
    /// # Errors
    /// Returns [`MessageError::UnknownMessageId`] if the frame's message id
    /// isn't one this crate decodes, or [`MessageError::ChecksumMismatch`]
    /// if the checksum doesn't match.
    pub fn decode(frame: &Frame<'_>) -> Result<Self, MessageError> {
        let message_id = frame.message_id();
        let crc_extra =
            Self::crc_extra(message_id).ok_or(MessageError::UnknownMessageId(message_id))?;
        if !frame.verify_checksum(crc_extra) {
            return Err(MessageError::ChecksumMismatch);
        }
        match message_id {
            heartbeat::ID => Ok(Self::Heartbeat(Heartbeat::decode(frame.payload()))),
            other => Err(MessageError::UnknownMessageId(other)),
        }
    }

    /// Encodes this message into a v2 frame in `buf`, returning the number
    /// of bytes written. See [`crate::frame::encode_v2`] for the buffer
    /// sizing/error contract.
    ///
    /// # Errors
    /// Returns a [`crate::error::FrameError`] under the same conditions as
    /// [`crate::frame::encode_v2`].
    pub fn encode_v2(
        &self,
        buf: &mut [u8],
        system_id: u8,
        component_id: u8,
        sequence: u8,
    ) -> Result<usize, crate::error::FrameError> {
        match self {
            Self::Heartbeat(m) => crate::frame::encode_v2(
                buf,
                system_id,
                component_id,
                sequence,
                heartbeat::ID,
                &m.encode(),
                heartbeat::CRC_EXTRA,
            ),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame::MAX_V2_FRAME_LEN;

    #[test]
    fn decodes_a_real_heartbeat_frame() {
        let hex = "fd090000000101000000000000000203510403e71e";
        let mut buf = [0u8; 32];
        for (i, chunk) in hex.as_bytes().chunks(2).enumerate() {
            buf[i] = u8::from_str_radix(core::str::from_utf8(chunk).unwrap(), 16).unwrap();
        }
        let frame = Frame::parse(&buf[..hex.len() / 2]).unwrap();
        let msg = MavMessage::decode(&frame).unwrap();
        let MavMessage::Heartbeat(hb) = msg;
        assert_eq!(hb.mav_type, 2);
        assert_eq!(hb.mavlink_version, 3);
    }

    #[test]
    fn rejects_an_unknown_message_id() {
        let mut buf = [0u8; 32];
        // v2 header for message id 9999, empty-ish payload, bogus checksum.
        buf[0] = 0xFD;
        buf[1] = 1;
        buf[7] = 0x0F;
        buf[8] = 0x27; // 9999 = 0x270F, low16
        let frame = Frame::parse(&buf[..13]).unwrap();
        assert_eq!(
            MavMessage::decode(&frame),
            Err(MessageError::UnknownMessageId(9999))
        );
    }

    #[test]
    fn rejects_a_bad_checksum() {
        let hex = "fd090000000101000000000000000203510403e71e";
        let mut buf = [0u8; 32];
        for (i, chunk) in hex.as_bytes().chunks(2).enumerate() {
            buf[i] = u8::from_str_radix(core::str::from_utf8(chunk).unwrap(), 16).unwrap();
        }
        buf[19] ^= 0xFF; // flip a checksum byte
        let frame = Frame::parse(&buf[..hex.len() / 2]).unwrap();
        assert_eq!(
            MavMessage::decode(&frame),
            Err(MessageError::ChecksumMismatch)
        );
    }

    #[test]
    fn encode_then_decode_round_trips_through_a_real_frame() {
        let original = MavMessage::Heartbeat(Heartbeat {
            mav_type: 2,
            autopilot: 3,
            base_mode: 81,
            custom_mode: 0,
            system_status: 4,
            mavlink_version: 3,
        });

        let mut buf = [0u8; MAX_V2_FRAME_LEN];
        let n = original.encode_v2(&mut buf, 1, 1, 0).unwrap();

        let frame = Frame::parse(&buf[..n]).unwrap();
        let decoded = MavMessage::decode(&frame).unwrap();
        assert_eq!(decoded, original);
    }
}

// Fuzzes MavMessage::decode over arbitrary frame bytes, not just the
// hand-picked fixtures above: every byte pattern is a legal input (decode
// only rejects on message id/checksum), so this exercises the same
// zero-extension logic in payload.rs against arbitrary truncation lengths.
#[cfg(test)]
mod proptests {
    use proptest::prelude::*;

    use super::MavMessage;
    use crate::frame::Frame;

    proptest! {
        #[test]
        fn decode_never_panics(bytes in prop::collection::vec(any::<u8>(), 0..40)) {
            if let Ok(frame) = Frame::parse(&bytes) {
                let _ = MavMessage::decode(&frame);
            }
        }

        #[test]
        fn decode_never_panics_on_valid_heartbeat_ids_with_arbitrary_payload(
            payload in prop::collection::vec(any::<u8>(), 0..20),
            system_id: u8,
            component_id: u8,
            sequence: u8,
        ) {
            let mut buf = [0u8; crate::frame::MAX_V2_FRAME_LEN];
            if let Ok(n) = crate::frame::encode_v2(&mut buf, system_id, component_id, sequence, super::heartbeat::ID, &payload, super::heartbeat::CRC_EXTRA) {
                let frame = Frame::parse(&buf[..n]).unwrap();
                let _ = MavMessage::decode(&frame);
            }
        }
    }
}
