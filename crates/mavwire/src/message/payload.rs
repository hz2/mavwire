//! Little-endian field reads that treat any offset past the end of the
//! slice as zero.
//!
//! A `MAVLink` v2 sender strips trailing zero bytes off the wire (see
//! `frame.rs`), so a frame's payload can be shorter than a message's full
//! defined length; reading a trailing field must reconstruct the zero it
//! was encoding, not panic or silently read garbage.

fn bytes_at<const N: usize>(payload: &[u8], offset: usize) -> [u8; N] {
    let mut buf = [0u8; N];
    if offset < payload.len() {
        let end = (offset + N).min(payload.len());
        buf[..end - offset].copy_from_slice(&payload[offset..end]);
    }
    buf
}

pub(crate) fn u8_at(payload: &[u8], offset: usize) -> u8 {
    payload.get(offset).copied().unwrap_or(0)
}

pub(crate) fn u32_at(payload: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes(bytes_at(payload, offset))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_fields_within_bounds() {
        let payload = [0x01, 0x02, 0x03, 0x04, 0x05];
        assert_eq!(u8_at(&payload, 4), 0x05);
        assert_eq!(u32_at(&payload, 0), 0x0403_0201);
    }

    #[test]
    fn zero_extends_past_a_truncated_payload() {
        let payload = [0x01, 0x02];
        assert_eq!(u8_at(&payload, 5), 0);
        assert_eq!(u32_at(&payload, 0), 0x0000_0201);
        assert_eq!(u32_at(&payload, 10), 0);
    }
}
