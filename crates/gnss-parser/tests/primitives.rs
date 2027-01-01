//! Integration coverage for the baseline public API.

use gnss_parser::checksum::{crc24q, nmea_checksum, ubx_checksum};
use gnss_parser::{Error, LimitKind, Limits, Protocol};

#[test]
fn nmea_gga_example_checksum_is_supported() {
    let payload = b"GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000";
    assert_eq!(nmea_checksum(payload), 0x5B);
}

#[test]
fn ubx_mon_ver_poll_checksum_matches_the_wire() {
    assert_eq!(ubx_checksum(&[0x0A, 0x04, 0x00, 0x00]), [0x0E, 0x34]);
}

#[test]
fn crc24q_matches_published_vectors() {
    assert_eq!(crc24q(b"123456789"), 0x00CD_E703);

    // RTCM 10403.3 section 4.2 example message 1005, without its CRC bytes.
    const COVERED: [u8; 22] = [
        0xD3, 0x00, 0x13, 0x3E, 0xD7, 0xD3, 0x02, 0x02, 0x98, 0x0E, 0xDE, 0xEF, 0x34, 0xB4, 0xBD,
        0x62, 0xAC, 0x09, 0x41, 0x98, 0x6F, 0x33,
    ];
    assert_eq!(crc24q(&COVERED), 0x0036_0B98);
}

#[test]
fn checksum_functions_are_deterministic_and_width_bounded() {
    let input: [u8; 64] = core::array::from_fn(|index| (index as u8).wrapping_mul(37));
    assert_eq!(nmea_checksum(&input), nmea_checksum(&input));
    assert_eq!(ubx_checksum(&input), ubx_checksum(&input));
    assert_eq!(crc24q(&input) & 0xFF00_0000, 0);
}

#[test]
fn default_limits_have_documented_values() {
    let limits = Limits::default();
    assert_eq!(limits.max_nmea_bytes(), 256);
    assert_eq!(limits.max_ubx_payload(), u16::MAX);
    assert_eq!(limits.max_rtcm_bytes(), 1_029);
    assert_eq!(limits.max_resync_work_bytes(), 262_144);
}

#[test]
fn limits_builder_accepts_boundary_and_custom_values() -> Result<(), Error> {
    let minimums = Limits::default()
        .with_max_nmea_bytes(82)?
        .with_max_ubx_payload(1)?
        .with_max_rtcm_bytes(6)?
        .with_max_resync_work_bytes(1)?;
    assert_eq!(minimums.max_nmea_bytes(), 82);
    assert_eq!(minimums.max_ubx_payload(), 1);
    assert_eq!(minimums.max_rtcm_bytes(), 6);
    assert_eq!(minimums.max_resync_work_bytes(), 1);

    let maximums = Limits::default()
        .with_max_nmea_bytes(4_096)?
        .with_max_ubx_payload(u16::MAX)?
        .with_max_rtcm_bytes(1_029)?
        .with_max_resync_work_bytes(1_048_576)?;
    assert_eq!(maximums.max_nmea_bytes(), 4_096);
    assert_eq!(maximums.max_ubx_payload(), u16::MAX);
    assert_eq!(maximums.max_rtcm_bytes(), 1_029);
    assert_eq!(maximums.max_resync_work_bytes(), 1_048_576);

    Ok(())
}

#[test]
fn limits_builder_rejects_out_of_range_values() {
    assert_eq!(
        Limits::default().with_max_nmea_bytes(81),
        Err(Error::InvalidLimit {
            limit: LimitKind::MaxNmeaBytes,
            value: 81,
            minimum: 82,
            maximum: None,
        })
    );
    assert_eq!(
        Limits::default().with_max_ubx_payload(0),
        Err(Error::InvalidLimit {
            limit: LimitKind::MaxUbxPayload,
            value: 0,
            minimum: 1,
            maximum: Some(65_535),
        })
    );
    assert_eq!(
        Limits::default().with_max_rtcm_bytes(1_030),
        Err(Error::InvalidLimit {
            limit: LimitKind::MaxRtcmBytes,
            value: 1_030,
            minimum: 6,
            maximum: Some(1_029),
        })
    );
    assert_eq!(
        Limits::default().with_max_resync_work_bytes(0),
        Err(Error::InvalidLimit {
            limit: LimitKind::MaxResyncWorkBytes,
            value: 0,
            minimum: 1,
            maximum: None,
        })
    );
}

#[test]
fn error_display_and_core_error_are_public() {
    let error = Error::ChecksumMismatch {
        protocol: Protocol::Nmea,
        expected: 0x5B,
        actual: 0x00,
    };
    assert_eq!(
        error.to_string(),
        "checksum mismatch in NMEA frame: expected 0x5b, got 0x0"
    );
    let dynamic: &dyn core::error::Error = &error;
    assert!(dynamic.source().is_none());
}

#[test]
fn limits_is_send_sync_and_copy() {
    fn assert_traits<T: Send + Sync + Copy>() {}
    assert_traits::<Limits>();
}
