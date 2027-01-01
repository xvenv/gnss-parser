#![no_main]

use gnss_parser::checksum::{crc24q, nmea_checksum, ubx_checksum};
use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: &[u8]| {
    // Every integrity check is a total, deterministic function of its input.
    assert_eq!(nmea_checksum(data), nmea_checksum(data));
    assert_eq!(ubx_checksum(data), ubx_checksum(data));
    assert_eq!(crc24q(data), crc24q(data));

    // XOR over a concatenation equals the XOR of the parts.
    if let Some((left, right)) = data.split_at_checked(data.len() / 2) {
        assert_eq!(
            nmea_checksum(data),
            nmea_checksum(left) ^ nmea_checksum(right)
        );
    }

    // Wire-width invariants.
    assert_eq!(crc24q(data) & 0xFF00_0000, 0);
    if data.is_empty() {
        assert_eq!(nmea_checksum(data), 0);
        assert_eq!(ubx_checksum(data), [0, 0]);
        assert_eq!(crc24q(data), 0);
    }
});
