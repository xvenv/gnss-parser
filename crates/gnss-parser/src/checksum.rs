//! Wire-format integrity checks shared by the protocol framers.
//!
//! Each function takes exactly the bytes covered by the check and returns the
//! wire value. The caller slices the covered range; the functions do not
//! inspect framing.
//!
//! - NMEA 0183: XOR of the sentence content between `$` and `*`, both excluded.
//! - u-blox UBX: 8-bit Fletcher over class, ID, length, and payload.
//! - RTCM 3.x: CRC-24Q over the preamble, header, and payload.

/// Polynomial used by CRC-24Q, including the implicit `x^24` term.
const CRC24Q_POLYNOMIAL: u32 = 0x0186_4CFB;

/// Computes the NMEA 0183 XOR checksum over `payload`.
///
/// `payload` is the sentence content between the leading `$` and the trailing
/// `*`, excluding both. The returned byte is transmitted as two hexadecimal
/// digits after the `*` delimiter.
///
/// # Examples
///
/// ```
/// use gnss_parser::checksum::nmea_checksum;
///
/// let payload = b"GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000";
/// assert_eq!(nmea_checksum(payload), 0x5B);
/// ```
#[must_use]
pub const fn nmea_checksum(payload: &[u8]) -> u8 {
    let mut checksum = 0u8;
    let mut remaining = payload;
    // Bitwise XOR cannot overflow, so the plain loop is exact.
    while let Some((&byte, rest)) = remaining.split_first() {
        checksum ^= byte;
        remaining = rest;
    }
    checksum
}

/// Computes the u-blox UBX 8-bit Fletcher checksum over `data`.
///
/// `data` is the covered range of a UBX frame: the class byte, the message ID
/// byte, the two little-endian length bytes, and the payload. The two `B5 62`
/// sync bytes and the two trailing checksum bytes are excluded. The returned
/// array is `[CK_A, CK_B]`, transmitted in that order.
///
/// # Examples
///
/// ```
/// use gnss_parser::checksum::ubx_checksum;
///
/// // UBX-MON-VER poll: class 0x0A, ID 0x04, empty payload.
/// assert_eq!(ubx_checksum(&[0x0A, 0x04, 0x00, 0x00]), [0x0E, 0x34]);
/// ```
#[must_use]
pub const fn ubx_checksum(data: &[u8]) -> [u8; 2] {
    let mut ck_a = 0u8;
    let mut ck_b = 0u8;
    let mut remaining = data;
    // The UBX checksum is defined modulo 256; wrapping is the specification.
    while let Some((&byte, rest)) = remaining.split_first() {
        ck_a = ck_a.wrapping_add(byte);
        ck_b = ck_b.wrapping_add(ck_a);
        remaining = rest;
    }
    [ck_a, ck_b]
}

/// Computes the RTCM CRC-24Q over `data`.
///
/// `data` is the covered range of an RTCM frame: the `D3` preamble, the two
/// header bytes (six reserved bits and a ten-bit big-endian length), and the
/// payload. The trailing three CRC bytes are excluded. The CRC uses polynomial
/// `0x1864CFB`, initial value zero, and is transmitted big-endian.
///
/// # Examples
///
/// ```
/// use gnss_parser::checksum::crc24q;
///
/// // CRC-24/LTE-A catalogue check value.
/// assert_eq!(crc24q(b"123456789"), 0x00CD_E703);
/// ```
#[must_use]
pub const fn crc24q(data: &[u8]) -> u32 {
    let mut crc = 0u32;
    let mut remaining = data;
    while let Some((&byte, rest)) = remaining.split_first() {
        // The widening conversion is lossless, and the shift places the byte
        // in the top eight bits of the 24-bit register.
        crc ^= (byte as u32).wrapping_shl(16);
        let mut bit = 0u8;
        while bit < 8 {
            // The register is at most 25 bits wide here and the polynomial
            // clears bit 24, so the wrapping shift matches the bitwise shift.
            let shifted = crc.wrapping_shl(1);
            if shifted & 0x0100_0000 != 0 {
                crc = shifted ^ CRC24Q_POLYNOMIAL;
            } else {
                crc = shifted;
            }
            bit = bit.wrapping_add(1);
        }
        remaining = rest;
    }
    crc & 0x00FF_FFFF
}

#[cfg(test)]
mod tests {
    use super::{crc24q, nmea_checksum, ubx_checksum};

    #[test]
    fn nmea_xor_empty_payload_is_zero() {
        assert_eq!(nmea_checksum(b""), 0x00);
    }

    #[test]
    fn nmea_xor_single_byte_returns_the_byte() {
        assert_eq!(nmea_checksum(b"A"), 0x41);
        assert_eq!(nmea_checksum(&[0x00]), 0x00);
        assert_eq!(nmea_checksum(&[0xFF]), 0xFF);
    }

    #[test]
    fn nmea_xor_standard_gga_example() {
        let payload = b"GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000";
        assert_eq!(nmea_checksum(payload), 0x5B);
    }

    #[test]
    fn nmea_xor_is_commutative_over_bytes() {
        assert_eq!(nmea_checksum(b"123456789"), 0x31);
        assert_eq!(nmea_checksum(b"987654321"), 0x31);
    }

    #[test]
    fn nmea_xor_long_payload_counts_every_byte() {
        assert_eq!(nmea_checksum(&[0xAA; 255]), 0xAA);
        assert_eq!(nmea_checksum(&[0xAA; 300]), 0x00);
    }

    #[test]
    fn ubx_fletcher_empty_and_zero_inputs() {
        assert_eq!(ubx_checksum(b""), [0x00, 0x00]);
        assert_eq!(ubx_checksum(&[0x00]), [0x00, 0x00]);
    }

    #[test]
    fn ubx_fletcher_single_nonzero_byte_is_duplicated() {
        assert_eq!(ubx_checksum(&[0xFF]), [0xFF, 0xFF]);
        assert_eq!(ubx_checksum(&[0x01]), [0x01, 0x01]);
    }

    #[test]
    fn ubx_fletcher_mon_ver_poll_vector() {
        assert_eq!(ubx_checksum(&[0x0A, 0x04, 0x00, 0x00]), [0x0E, 0x34]);
    }

    #[test]
    fn ubx_fletcher_wraps_modulo_256() {
        assert_eq!(ubx_checksum(&[0xFF, 0x02]), [0x01, 0x00]);
        assert_eq!(ubx_checksum(&[0xFF; 255]), [0x01, 0x80]);
    }

    #[test]
    fn ubx_fletcher_long_payload() {
        assert_eq!(ubx_checksum(&[0x01; 300]), [0x2C, 0x5E]);
    }

    #[test]
    fn crc24q_known_answer_check_value() {
        assert_eq!(crc24q(b"123456789"), 0x00CD_E703);
    }

    #[test]
    fn crc24q_empty_and_single_byte_inputs() {
        assert_eq!(crc24q(b""), 0);
        assert_eq!(crc24q(&[0x00]), 0);
        assert_eq!(crc24q(&[0xD3]), 0x00E3_3309);
    }

    #[test]
    fn crc24q_matches_rtcm_1005_example_and_includes_the_preamble() {
        // RTCM 10403.3 section 4.2 example message 1005. The frame is 25 bytes:
        // three header bytes, 19 payload bytes, and three CRC bytes.
        const FRAME: [u8; 25] = [
            0xD3, 0x00, 0x13, 0x3E, 0xD7, 0xD3, 0x02, 0x02, 0x98, 0x0E, 0xDE, 0xEF, 0x34, 0xB4,
            0xBD, 0x62, 0xAC, 0x09, 0x41, 0x98, 0x6F, 0x33, 0x36, 0x0B, 0x98,
        ];
        let (covered, crc) = FRAME.split_at(22);
        assert_eq!(crc, [0x36, 0x0B, 0x98].as_slice());
        assert_eq!(crc24q(covered), 0x0036_0B98);
        // Excluding the preamble changes the value and must not match.
        assert!(
            FRAME
                .get(1..22)
                .is_some_and(|without_preamble| crc24q(without_preamble) != 0x0036_0B98)
        );
    }

    #[test]
    fn crc24q_handles_the_maximum_rtcm_frame_payload() {
        // Header for 1023 payload bytes (0x3FF) followed by 1023 zero bytes.
        let frame: [u8; 1_026] = core::array::from_fn(|index| match index {
            0 => 0xD3,
            1 => 0x03,
            2 => 0xFF,
            _ => 0x00,
        });
        assert_eq!(crc24q(&frame), 0x00FC_D801);
        assert_eq!(crc24q(&[0xFF; 1_026]), 0x00C2_F1AC);
    }
}
