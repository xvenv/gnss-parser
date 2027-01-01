//! NMEA decoding coverage: valid and invalid vectors for the typed catalog,
//! version and talker matrices, policies, and framing errors.

use gnss_parser::checksum::nmea_checksum;
use gnss_parser::nmea::{
    FixQuality, FixStatus, GnsNavStatus, GrsMode, GsaFixMode, GsaSelectionMode, ModeIndicator,
    NmeaMessage, PubxMessage, PubxNavStatus, PubxSatelliteState, RmcNavStatus, TalkerId,
    decode_frame as decode_nmea_frame, decode_frame_with_config as decode_nmea_with_config,
    decode_str, decode_str_with_config,
};
use gnss_parser::{
    ChecksumPolicy, Error, FieldPolicy, LimitKind, Limits, Message, ParserConfig, Protocol,
    decode_frame, decode_frame_with, decode_frame_with_config,
};

type TestResult = Result<(), String>;

fn build(payload: &str) -> Vec<u8> {
    let checksum = nmea_checksum(payload.as_bytes());
    format!("${payload}*{checksum:02X}\r\n").into_bytes()
}

fn build_lf(payload: &str) -> Vec<u8> {
    let checksum = nmea_checksum(payload.as_bytes());
    format!("${payload}*{checksum:02X}\n").into_bytes()
}

fn pubx_frame<S: AsRef<str>>(fields: &[S]) -> Vec<u8> {
    let joined = fields
        .iter()
        .map(AsRef::as_ref)
        .collect::<Vec<_>>()
        .join(",");
    build(&format!("PUBX,{joined}"))
}

fn pubx_with<S: AsRef<str>>(fields: &[S], index: usize, value: &str) -> Vec<String> {
    let mut fields: Vec<String> = fields
        .iter()
        .map(|field| field.as_ref().to_owned())
        .collect();
    if let Some(slot) = fields.get_mut(index) {
        *slot = value.to_owned();
    }
    fields
}

fn decode<'a>(frame: &'a [u8]) -> Result<Message<'a>, String> {
    decode_frame(frame).map_err(|error| format!("{error:?}"))
}

fn decode_nmea<'a>(frame: &'a [u8]) -> Result<NmeaMessage<'a>, String> {
    decode_nmea_frame(frame).map_err(|error| format!("{error:?}"))
}

fn near(actual: f64, expected: f64) -> bool {
    (actual - expected).abs() < 1e-9
}

const GGA_FRAME: &[u8] =
    b"$GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000*5B\r\n";

const PUBX_00_FIELDS: [&str; 20] = [
    "00",
    "081350.00",
    "4717.113210",
    "N",
    "00833.915187",
    "E",
    "546.589",
    "G3",
    "2.1",
    "2.0",
    "0.007",
    "77.52",
    "0.007",
    "",
    "0.92",
    "1.19",
    "0.77",
    "9",
    "0",
    "0",
];

const PUBX_00_FRAME: &[u8] =
    b"$PUBX,00,081350.00,4717.113210,N,00833.915187,E,546.589,G3,2.1,2.0,0.007,77.52,0.007,,0.92,1.19,0.77,9,0,0*5F\r\n";

const PUBX_03_FRAME: &[u8] =
    b"$PUBX,03,11,23,-,,,45,010,29,-,,,46,013,07,-,,,42,015,08,U,067,31,42,025,10,U,195,33,46,026,18,U,326,08,39,026,17,-,,,32,015,26,U,306,66,48,025,27,U,073,10,36,026,28,U,089,61,46,024,15,-,,,39,014*0D\r\n";

const PUBX_03_ONE_FIELDS: [&str; 8] = ["03", "1", "23", "U", "67", "31", "42", "25"];

const PUBX_04_FIELDS: [&str; 9] = [
    "04",
    "073731.00",
    "091202",
    "113851.00",
    "1196",
    "15D",
    "1930035",
    "-2660.664",
    "43",
];

const PUBX_04_FRAME: &[u8] =
    b"$PUBX,04,073731.00,091202,113851.00,1196,15D,1930035,-2660.664,43,*5D\r\n";

#[test]
fn gga_valid_vector_exposes_every_field_and_raw_bytes() -> TestResult {
    let frame = GGA_FRAME;
    let message = decode(frame)?;
    let Message::Nmea(NmeaMessage::Gga(gga)) = message else {
        return Err("expected GGA".to_string());
    };
    assert_eq!(gga.raw, frame);
    assert_eq!(gga.talker, TalkerId::Gps);
    let Some(time) = gga.time else {
        return Err("expected time".to_string());
    };
    assert_eq!(
        (time.hour(), time.minute(), time.second(), time.nanosecond()),
        (9, 27, 25, 0)
    );
    assert_eq!(
        gga.latitude
            .map(|value| near(value.degrees(), 47.285_233_166_666_67)),
        Some(true)
    );
    assert_eq!(
        gga.longitude.map(|value| near(value.degrees(), 8.565_265)),
        Some(true)
    );
    assert_eq!(gga.fix_quality, FixQuality::Gps);
    assert_eq!(gga.satellites_used, Some(8));
    assert_eq!(gga.hdop.map(|value| near(value, 1.01)), Some(true));
    assert_eq!(gga.altitude_m.map(|value| near(value, 499.6)), Some(true));
    assert_eq!(
        gga.geoid_separation_m.map(|value| near(value, 48.0)),
        Some(true)
    );
    assert_eq!(gga.age_of_differential_s, None);
    assert_eq!(gga.differential_station_id, Some(0));
    Ok(())
}

#[test]
fn gga_no_fix_allows_empty_position_and_optional_fields() -> TestResult {
    let frame = build("GPGGA,000000.00,,,,,0,00,99.99,,,,,,");
    let message = decode_nmea(&frame)?;
    let NmeaMessage::Gga(gga) = message else {
        return Err("expected GGA".to_string());
    };
    assert_eq!(gga.fix_quality, FixQuality::NoFix);
    assert_eq!(gga.latitude, None);
    assert_eq!(gga.longitude, None);
    assert_eq!(gga.satellites_used, Some(0));
    assert_eq!(gga.hdop.map(|value| near(value, 99.99)), Some(true));
    assert_eq!(gga.altitude_m, None);
    assert_eq!(gga.geoid_separation_m, None);
    assert_eq!(gga.age_of_differential_s, None);
    assert_eq!(gga.differential_station_id, None);
    Ok(())
}

#[test]
fn gga_rejects_empty_position_with_a_fix_quality() {
    let frame = build("GPGGA,000000.00,,,,,1,00,99.99,,,,,,");
    assert_eq!(
        decode_frame(&frame).err(),
        Some(Error::MalformedField {
            protocol: Protocol::Nmea,
            field: 2,
        })
    );
}

#[test]
fn gga_rejects_malformed_fields_coordinates_and_units() {
    let bad_quality =
        build("GPGGA,092725.00,4717.11399,N,00833.91590,E,,08,1.01,499.6,M,48.0,M,,0000");
    assert_eq!(
        decode_frame(&bad_quality).err(),
        Some(Error::MalformedField {
            protocol: Protocol::Nmea,
            field: 6,
        })
    );

    let bad_coordinate =
        build("GPGGA,092725.00,4799.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000");
    assert_eq!(
        decode_frame(&bad_coordinate).err(),
        Some(Error::OutOfRange {
            protocol: Protocol::Nmea,
            field: 2,
        })
    );

    let bad_hemisphere =
        build("GPGGA,092725.00,4717.11399,X,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000");
    assert_eq!(
        decode_frame(&bad_hemisphere).err(),
        Some(Error::MalformedField {
            protocol: Protocol::Nmea,
            field: 3,
        })
    );

    let bad_unit =
        build("GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,F,48.0,M,,0000");
    assert_eq!(
        decode_frame(&bad_unit).err(),
        Some(Error::MalformedField {
            protocol: Protocol::Nmea,
            field: 10,
        })
    );

    let missing_station =
        build("GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,ABC");
    assert_eq!(
        decode_frame(&missing_station).err(),
        Some(Error::MalformedField {
            protocol: Protocol::Nmea,
            field: 14,
        })
    );

    let short = build("GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08");
    let result = decode_frame(&short).err();
    assert_eq!(
        result,
        Some(Error::MissingField {
            protocol: Protocol::Nmea,
            field: 8,
        })
    );
}

#[test]
fn gga_accepts_twelve_field_legacy_form_without_differential_tail() -> TestResult {
    let frame = build("GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M");
    let message = decode_nmea(&frame)?;
    let NmeaMessage::Gga(gga) = message else {
        return Err("expected GGA".to_string());
    };
    assert_eq!(gga.age_of_differential_s, None);
    assert_eq!(gga.differential_station_id, None);
    assert_eq!(gga.fix_quality, FixQuality::Gps);
    Ok(())
}

#[test]
fn talker_matrix_preserves_every_talker_identifier() -> TestResult {
    let fields = "GGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000";
    let cases = [
        ("GP", TalkerId::Gps),
        ("GL", TalkerId::Glonass),
        ("GA", TalkerId::Galileo),
        ("GB", TalkerId::BeiDou),
        ("BD", TalkerId::BeiDouLegacy),
        ("QZ", TalkerId::Qzss),
        ("GN", TalkerId::Multi),
        ("XX", TalkerId::Other(*b"XX")),
    ];
    for (prefix, expected) in cases {
        let frame = build(&format!("{prefix}{fields}"));
        let message = decode_nmea(&frame)?;
        let NmeaMessage::Gga(gga) = message else {
            return Err(format!("expected GGA for talker {prefix}"));
        };
        assert_eq!(gga.talker, expected, "talker {prefix}");
        assert_eq!(gga.talker.to_bytes(), expected.to_bytes());
    }
    Ok(())
}

const RMC_FRAME: &[u8] = b"$GPRMC,001031.00,A,4404.13993,N,12118.86023,W,0.146,,100117,,,A*65\r\n";

#[test]
fn rmc_valid_vector_decodes_position_speed_date_and_mode() -> TestResult {
    let frame = RMC_FRAME;
    let message = decode_nmea(frame)?;
    let NmeaMessage::Rmc(rmc) = message else {
        return Err("expected RMC".to_string());
    };
    assert_eq!(rmc.raw, frame);
    assert_eq!(rmc.talker, TalkerId::Gps);
    assert_eq!(rmc.status, FixStatus::Valid);
    assert_eq!(
        rmc.latitude
            .map(|value| near(value.degrees(), 44.068_998_833_333_33)),
        Some(true)
    );
    assert_eq!(
        rmc.longitude
            .map(|value| near(value.degrees(), -121.314_337_166_666_67)),
        Some(true)
    );
    assert_eq!(
        rmc.speed_over_ground_knots.map(|value| near(value, 0.146)),
        Some(true)
    );
    assert!(matches!(
        rmc.speed_over_ground_mps,
        Some(value) if near(value, 0.146 * 1852.0 / 3600.0)
    ));
    assert_eq!(rmc.course_over_ground_deg, None);
    let Some(date) = rmc.date else {
        return Err("expected date".to_string());
    };
    assert_eq!((date.year(), date.month(), date.day()), (2017, 1, 10));
    assert_eq!(rmc.magnetic_variation_deg, None);
    assert_eq!(rmc.mode_indicator, Some(ModeIndicator::Autonomous));
    assert_eq!(rmc.nav_status, None);
    Ok(())
}

#[test]
fn rmc_nmea_410_vector_decodes_magnetic_variation_mode_and_nav_status() -> TestResult {
    let frame =
        build("GPRMC,001031.00,A,4404.13993,N,12118.86023,W,0.146,084.4,100117,003.1,W,A,D");
    let message = decode_nmea(&frame)?;
    let NmeaMessage::Rmc(rmc) = message else {
        return Err("expected RMC".to_string());
    };
    assert_eq!(
        rmc.course_over_ground_deg.map(|value| near(value, 84.4)),
        Some(true)
    );
    assert_eq!(
        rmc.magnetic_variation_deg.map(|value| near(value, -3.1)),
        Some(true)
    );
    assert_eq!(rmc.mode_indicator, Some(ModeIndicator::Autonomous));
    assert_eq!(rmc.nav_status, Some(RmcNavStatus::Differential));
    Ok(())
}

#[test]
fn rmc_invalid_status_allows_empty_position_and_null_mode() -> TestResult {
    let frame = build("GPRMC,000000.00,V,,,,,,,010100,,,N");
    let message = decode_nmea(&frame)?;
    let NmeaMessage::Rmc(rmc) = message else {
        return Err("expected RMC".to_string());
    };
    assert_eq!(rmc.status, FixStatus::Invalid);
    assert_eq!(rmc.latitude, None);
    assert_eq!(rmc.longitude, None);
    let Some(date) = rmc.date else {
        return Err("expected date".to_string());
    };
    assert_eq!((date.year(), date.month(), date.day()), (2000, 1, 1));
    assert_eq!(rmc.mode_indicator, Some(ModeIndicator::NotValid));
    Ok(())
}

#[test]
fn rmc_valid_status_requires_position_and_validates_date() {
    let empty_position = build("GPRMC,000000.00,A,,,,,,,010100,,,");
    assert_eq!(
        decode_frame(&empty_position).err(),
        Some(Error::MalformedField {
            protocol: Protocol::Nmea,
            field: 3,
        })
    );

    let bad_date = build("GPRMC,001031.00,A,4404.13993,N,12118.86023,W,0.146,,320117,,,A");
    assert_eq!(
        decode_frame(&bad_date).err(),
        Some(Error::InvalidDateTime {
            protocol: Protocol::Nmea,
            field: 9,
        })
    );

    let bad_status = build("GPRMC,001031.00,AA,4404.13993,N,12118.86023,W,0.146,,100117,,,A");
    assert_eq!(
        decode_frame(&bad_status).err(),
        Some(Error::MalformedField {
            protocol: Protocol::Nmea,
            field: 2,
        })
    );
}

#[test]
fn rmc_unknown_single_letter_status_and_mode_are_preserved() -> TestResult {
    let frame = build("GPRMC,001031.00,X,4404.13993,N,12118.86023,W,0.146,,100117,,,Z");
    let message = decode_nmea(&frame)?;
    let NmeaMessage::Rmc(rmc) = message else {
        return Err("expected RMC".to_string());
    };
    assert_eq!(rmc.status, FixStatus::Other(b'X'));
    assert_eq!(rmc.mode_indicator, Some(ModeIndicator::Other(b'Z')));
    Ok(())
}

const GSA_FRAME: &[u8] = b"$GNGSA,A,3,80,71,73,79,69,,,,,,,,1.83,1.09,1.47*17\r\n";

#[test]
fn gsa_valid_vector_decodes_satellite_slots_and_dop() -> TestResult {
    let message = decode_nmea(GSA_FRAME)?;
    let NmeaMessage::Gsa(gsa) = message else {
        return Err("expected GSA".to_string());
    };
    assert_eq!(gsa.raw, GSA_FRAME);
    assert_eq!(gsa.talker, TalkerId::Multi);
    assert_eq!(gsa.selection_mode, GsaSelectionMode::Automatic);
    assert_eq!(gsa.fix_mode, GsaFixMode::ThreeD);
    assert_eq!(
        gsa.satellite_ids,
        [
            Some(80),
            Some(71),
            Some(73),
            Some(79),
            Some(69),
            None,
            None,
            None,
            None,
            None,
            None,
            None
        ]
    );
    assert_eq!(gsa.pdop.map(|value| near(value, 1.83)), Some(true));
    assert_eq!(gsa.hdop.map(|value| near(value, 1.09)), Some(true));
    assert_eq!(gsa.vdop.map(|value| near(value, 1.47)), Some(true));
    assert_eq!(gsa.system_id, None);
    Ok(())
}

#[test]
fn gsa_nmea_410_vector_decodes_system_id() -> TestResult {
    let frame = build("GNGSA,A,3,80,71,73,79,69,,,,,,,,1.83,1.09,1.47,1");
    let message = decode_nmea(&frame)?;
    let NmeaMessage::Gsa(gsa) = message else {
        return Err("expected GSA".to_string());
    };
    assert_eq!(gsa.system_id, Some(1));
    assert_eq!(gsa.fix_mode, GsaFixMode::ThreeD);
    Ok(())
}

#[test]
fn gsa_rejects_malformed_mode_and_missing_dop() {
    let bad_mode = build("GNGSA,A,X,80,71,73,79,69,,,,,,,,1.83,1.09,1.47");
    assert_eq!(
        decode_frame(&bad_mode).err(),
        Some(Error::MalformedField {
            protocol: Protocol::Nmea,
            field: 2,
        })
    );

    let missing_dop = build("GNGSA,A,3,80,71,73,79,69,,,,,,,,1.83,1.09");
    assert_eq!(
        decode_frame(&missing_dop).err(),
        Some(Error::MissingField {
            protocol: Protocol::Nmea,
            field: 17,
        })
    );
}

#[test]
fn gsa_unknown_digit_mode_and_letter_selection_are_preserved() -> TestResult {
    let frame = build("GNGSA,X,9,80,71,73,79,69,,,,,,,,1.83,1.09,1.47");
    let message = decode_nmea(&frame)?;
    let NmeaMessage::Gsa(gsa) = message else {
        return Err("expected GSA".to_string());
    };
    assert_eq!(gsa.selection_mode, GsaSelectionMode::Other(b'X'));
    assert_eq!(gsa.fix_mode, GsaFixMode::Other(9));
    Ok(())
}

const GSV_PAGE_1: &[u8] =
    b"$GPGSV,3,1,11,03,03,111,00,04,15,270,00,06,01,010,00,13,06,292,00*74\r\n";
const GSV_PAGE_2: &[u8] =
    b"$GPGSV,3,2,11,14,25,170,00,16,57,208,39,18,67,296,40,19,40,246,00*74\r\n";
const GSV_PAGE_3: &[u8] = b"$GPGSV,3,3,11,22,42,067,42,24,14,311,43,27,05,244,00,,,,*4D\r\n";

#[test]
fn gsv_pages_decode_satellites_and_page_metadata() -> TestResult {
    let page_1 = decode_nmea(GSV_PAGE_1)?;
    let NmeaMessage::Gsv(gsv) = page_1 else {
        return Err("expected GSV".to_string());
    };
    assert_eq!((gsv.total_messages, gsv.message_number), (3, 1));
    assert_eq!(gsv.satellites_in_view, 11);
    assert_eq!(gsv.signal_id, None);
    assert_eq!(
        gsv.satellites,
        [
            Some(gnss_parser::nmea::GsvSatellite {
                prn: 3,
                elevation_deg: Some(3),
                azimuth_deg: Some(111),
                snr_db_hz: Some(0)
            }),
            Some(gnss_parser::nmea::GsvSatellite {
                prn: 4,
                elevation_deg: Some(15),
                azimuth_deg: Some(270),
                snr_db_hz: Some(0)
            }),
            Some(gnss_parser::nmea::GsvSatellite {
                prn: 6,
                elevation_deg: Some(1),
                azimuth_deg: Some(10),
                snr_db_hz: Some(0)
            }),
            Some(gnss_parser::nmea::GsvSatellite {
                prn: 13,
                elevation_deg: Some(6),
                azimuth_deg: Some(292),
                snr_db_hz: Some(0)
            }),
        ]
    );

    let page_2 = decode_nmea(GSV_PAGE_2)?;
    let NmeaMessage::Gsv(gsv) = page_2 else {
        return Err("expected GSV".to_string());
    };
    assert_eq!((gsv.total_messages, gsv.message_number), (3, 2));
    assert_eq!(
        gsv.satellites[2],
        Some(gnss_parser::nmea::GsvSatellite {
            prn: 18,
            elevation_deg: Some(67),
            azimuth_deg: Some(296),
            snr_db_hz: Some(40)
        })
    );

    let page_3 = decode_nmea(GSV_PAGE_3)?;
    let NmeaMessage::Gsv(gsv) = page_3 else {
        return Err("expected GSV".to_string());
    };
    assert_eq!((gsv.total_messages, gsv.message_number), (3, 3));
    assert_eq!(
        gsv.satellites.iter().filter(|slot| slot.is_some()).count(),
        3
    );
    assert_eq!(gsv.satellites[3], None);
    Ok(())
}

#[test]
fn gsv_counts_zero_to_four_satellites_and_signal_id() -> TestResult {
    let zero = build("GPGSV,1,1,00,1");
    let message = decode_nmea(&zero)?;
    let NmeaMessage::Gsv(gsv) = message else {
        return Err("expected GSV".to_string());
    };
    assert_eq!(gsv.satellites, [None, None, None, None]);
    assert_eq!(gsv.signal_id, Some(1));

    let two = build("GPGSV,1,1,02,01,40,083,46,02,17,308,41,1");
    let message = decode_nmea(&two)?;
    let NmeaMessage::Gsv(gsv) = message else {
        return Err("expected GSV".to_string());
    };
    assert_eq!(
        gsv.satellites.iter().filter(|slot| slot.is_some()).count(),
        2
    );
    assert_eq!(gsv.signal_id, Some(1));
    assert_eq!(gsv.satellites[1].map(|sat| sat.snr_db_hz), Some(Some(41)));

    let four = build("GPGSV,1,1,04,01,40,083,46,02,17,308,41,12,07,344,39,14,22,228,45,1");
    let message = decode_nmea(&four)?;
    let NmeaMessage::Gsv(gsv) = message else {
        return Err("expected GSV".to_string());
    };
    assert_eq!(
        gsv.satellites.iter().filter(|slot| slot.is_some()).count(),
        4
    );
    assert_eq!(gsv.signal_id, Some(1));
    Ok(())
}

#[test]
fn gsv_accepts_empty_optional_satellite_fields() -> TestResult {
    let frame = build("GPGSV,1,1,01,07,,,00");
    let message = decode_nmea(&frame)?;
    let NmeaMessage::Gsv(gsv) = message else {
        return Err("expected GSV".to_string());
    };
    let Some(satellite) = gsv.satellites[0] else {
        return Err("expected satellite".to_string());
    };
    assert_eq!(satellite.prn, 7);
    assert_eq!(satellite.elevation_deg, None);
    assert_eq!(satellite.azimuth_deg, None);
    assert_eq!(satellite.snr_db_hz, Some(0));
    Ok(())
}

#[test]
fn gsv_rejects_bad_page_numbers_alignment_and_ranges() {
    let number_over_total = build("GPGSV,1,2,00,1");
    assert_eq!(
        decode_frame(&number_over_total).err(),
        Some(Error::OutOfRange {
            protocol: Protocol::Nmea,
            field: 2,
        })
    );

    let zero_total = build("GPGSV,0,1,00,1");
    assert_eq!(
        decode_frame(&zero_total).err(),
        Some(Error::OutOfRange {
            protocol: Protocol::Nmea,
            field: 1,
        })
    );

    let misaligned = build("GPGSV,1,1,01,01,40,083");
    assert_eq!(
        decode_frame(&misaligned).err(),
        Some(Error::MissingField {
            protocol: Protocol::Nmea,
            field: 7,
        })
    );

    let too_many =
        build("GPGSV,1,1,05,01,40,083,46,02,17,308,41,03,10,100,30,04,20,200,40,05,30,300,50,1");
    assert_eq!(
        decode_frame(&too_many).err(),
        Some(Error::ExtraField {
            protocol: Protocol::Nmea,
            field: 21,
        })
    );

    let bad_elevation = build("GPGSV,1,1,01,01,91,083,46");
    assert_eq!(
        decode_frame(&bad_elevation).err(),
        Some(Error::OutOfRange {
            protocol: Protocol::Nmea,
            field: 5,
        })
    );

    let bad_azimuth = build("GPGSV,1,1,01,01,40,360,46");
    assert_eq!(
        decode_frame(&bad_azimuth).err(),
        Some(Error::OutOfRange {
            protocol: Protocol::Nmea,
            field: 6,
        })
    );

    let bad_snr = build("GPGSV,1,1,01,01,40,083,100");
    assert_eq!(
        decode_frame(&bad_snr).err(),
        Some(Error::OutOfRange {
            protocol: Protocol::Nmea,
            field: 7,
        })
    );

    let empty_prn = build("GPGSV,1,1,01,,40,083,46");
    assert_eq!(
        decode_frame(&empty_prn).err(),
        Some(Error::MalformedField {
            protocol: Protocol::Nmea,
            field: 4,
        })
    );
}

const GLL_FRAME: &[u8] = b"$GNGLL,4404.14012,N,12118.85993,W,001037.00,A,A*67\r\n";

#[test]
fn gll_valid_vector_decodes_position_time_status_and_mode() -> TestResult {
    let message = decode_nmea(GLL_FRAME)?;
    let NmeaMessage::Gll(gll) = message else {
        return Err("expected GLL".to_string());
    };
    assert_eq!(gll.raw, GLL_FRAME);
    assert_eq!(gll.talker, TalkerId::Multi);
    assert_eq!(
        gll.latitude.map(|value| near(value.degrees(), 44.069_002)),
        Some(true)
    );
    assert_eq!(
        gll.longitude
            .map(|value| near(value.degrees(), -121.314_332_166_666_67)),
        Some(true)
    );
    let Some(time) = gll.time else {
        return Err("expected time".to_string());
    };
    assert_eq!((time.hour(), time.minute(), time.second()), (0, 10, 37));
    assert_eq!(gll.status, FixStatus::Valid);
    assert_eq!(gll.mode_indicator, Some(ModeIndicator::Autonomous));
    Ok(())
}

#[test]
fn gll_pre_23_vector_without_mode_is_accepted() -> TestResult {
    let frame = build("GPGLL,4916.45,N,12311.12,W,225444,A");
    let message = decode_nmea(&frame)?;
    let NmeaMessage::Gll(gll) = message else {
        return Err("expected GLL".to_string());
    };
    assert_eq!(
        gll.latitude
            .map(|value| near(value.degrees(), 49.274_166_666_666_67)),
        Some(true)
    );
    assert_eq!(
        gll.longitude
            .map(|value| near(value.degrees(), -123.185_333_333_333_34)),
        Some(true)
    );
    assert_eq!(gll.status, FixStatus::Valid);
    assert_eq!(gll.mode_indicator, None);
    Ok(())
}

#[test]
fn gll_invalid_status_allows_empty_position_but_valid_status_does_not() -> TestResult {
    let invalid = build("GPGLL,,,,,,V,N");
    let message = decode_nmea(&invalid)?;
    let NmeaMessage::Gll(gll) = message else {
        return Err("expected GLL".to_string());
    };
    assert_eq!(gll.latitude, None);
    assert_eq!(gll.longitude, None);
    assert_eq!(gll.status, FixStatus::Invalid);
    assert_eq!(gll.mode_indicator, Some(ModeIndicator::NotValid));

    let valid = build("GPGLL,,,,,120000.00,A,A");
    assert_eq!(
        decode_frame(&valid).err(),
        Some(Error::MalformedField {
            protocol: Protocol::Nmea,
            field: 1,
        })
    );
    Ok(())
}

const VTG_FRAME: &[u8] = b"$GPVTG,220.86,T,,M,2.550,N,4.724,K,A*34\r\n";

#[test]
fn vtg_valid_vector_decodes_courses_speeds_and_mode() -> TestResult {
    let message = decode_nmea(VTG_FRAME)?;
    let NmeaMessage::Vtg(vtg) = message else {
        return Err("expected VTG".to_string());
    };
    assert_eq!(vtg.raw, VTG_FRAME);
    assert_eq!(
        vtg.course_true_deg.map(|value| near(value, 220.86)),
        Some(true)
    );
    assert_eq!(vtg.course_magnetic_deg, None);
    assert_eq!(vtg.speed_knots.map(|value| near(value, 2.55)), Some(true));
    assert_eq!(vtg.speed_kmh.map(|value| near(value, 4.724)), Some(true));
    assert!(matches!(vtg.speed_mps, Some(value) if near(value, 4.724 / 3.6)));
    assert_eq!(vtg.mode_indicator, Some(ModeIndicator::Autonomous));
    Ok(())
}

#[test]
fn vtg_mode_is_optional_and_old_four_field_form_is_rejected() {
    let without_mode = build("GPVTG,220.86,T,,M,2.550,N,4.724,K");
    let result = decode_nmea(&without_mode);
    assert!(matches!(
        result,
        Ok(NmeaMessage::Vtg(vtg)) if vtg.mode_indicator.is_none()
    ));

    let old_form = build("GPVTG,220.86,220.0,2.550,4.724");
    assert_eq!(
        decode_frame(&old_form).err(),
        Some(Error::MalformedField {
            protocol: Protocol::Nmea,
            field: 2,
        })
    );

    let bad_unit = build("GPVTG,220.86,X,,M,2.550,N,4.724,K");
    assert_eq!(
        decode_frame(&bad_unit).err(),
        Some(Error::MalformedField {
            protocol: Protocol::Nmea,
            field: 2,
        })
    );
}

const ZDA_FRAME: &[u8] = b"$GPZDA,160012.71,11,03,2004,-1,00*7D\r\n";

#[test]
fn zda_valid_vector_decodes_time_date_and_zone() -> TestResult {
    let message = decode_nmea(ZDA_FRAME)?;
    let NmeaMessage::Zda(zda) = message else {
        return Err("expected ZDA".to_string());
    };
    assert_eq!(zda.raw, ZDA_FRAME);
    let Some(time) = zda.time else {
        return Err("expected time".to_string());
    };
    assert_eq!(
        (time.hour(), time.minute(), time.second(), time.nanosecond()),
        (16, 0, 12, 710_000_000)
    );
    assert_eq!(
        (zda.date.year(), zda.date.month(), zda.date.day()),
        (2004, 3, 11)
    );
    assert_eq!(zda.local_zone_hours, Some(-1));
    assert_eq!(zda.local_zone_minutes, Some(0));
    Ok(())
}

#[test]
fn zda_minimal_form_without_local_zone_is_accepted() -> TestResult {
    let frame = build("GPZDA,160012.71,11,03,2004");
    let message = decode_nmea(&frame)?;
    let NmeaMessage::Zda(zda) = message else {
        return Err("expected ZDA".to_string());
    };
    assert_eq!(zda.local_zone_hours, None);
    assert_eq!(zda.local_zone_minutes, None);
    Ok(())
}

#[test]
fn zda_rejects_invalid_dates_times_and_zone_values() {
    let bad_day = build("GPZDA,160012.71,32,03,2004,-1,00");
    assert_eq!(
        decode_frame(&bad_day).err(),
        Some(Error::InvalidDateTime {
            protocol: Protocol::Nmea,
            field: 2,
        })
    );

    let bad_february = build("GPZDA,160012.71,30,02,2004,-1,00");
    assert_eq!(
        decode_frame(&bad_february).err(),
        Some(Error::InvalidDateTime {
            protocol: Protocol::Nmea,
            field: 2,
        })
    );

    let bad_time = build("GPZDA,240012.71,11,03,2004,-1,00");
    assert_eq!(
        decode_frame(&bad_time).err(),
        Some(Error::InvalidDateTime {
            protocol: Protocol::Nmea,
            field: 1,
        })
    );

    let bad_zone_hours = build("GPZDA,160012.71,11,03,2004,14,00");
    assert_eq!(
        decode_frame(&bad_zone_hours).err(),
        Some(Error::OutOfRange {
            protocol: Protocol::Nmea,
            field: 5,
        })
    );

    let bad_zone_minutes = build("GPZDA,160012.71,11,03,2004,-1,60");
    assert_eq!(
        decode_frame(&bad_zone_minutes).err(),
        Some(Error::OutOfRange {
            protocol: Protocol::Nmea,
            field: 6,
        })
    );

    let missing_year = build("GPZDA,160012.71,11,03");
    assert_eq!(
        decode_frame(&missing_year).err(),
        Some(Error::MissingField {
            protocol: Protocol::Nmea,
            field: 4,
        })
    );
}

const GNS_FRAME: &[u8] = b"$GPGNS,112257.00,3844.24011,N,00908.43828,W,AN,03,10.5,,*57\r\n";
const GNS_FULL_FRAME: &[u8] =
    b"$GPGNS,224749.00,3333.4268304,N,11153.3538273,W,D,19,0.6,406.110,-26.294,6.0,0138,S*6A\r\n";

#[test]
fn gns_valid_and_full_vectors_decode_modes_altitude_and_nav_status() -> TestResult {
    let message = decode_nmea(GNS_FRAME)?;
    let NmeaMessage::Gns(gns) = message else {
        return Err("expected GNS".to_string());
    };
    assert_eq!(gns.raw, GNS_FRAME);
    assert_eq!(
        gns.mode.as_slice(),
        [ModeIndicator::Autonomous, ModeIndicator::NotValid].as_slice()
    );
    assert_eq!(gns.satellites_used, Some(3));
    assert_eq!(gns.hdop.map(|value| near(value, 10.5)), Some(true));
    assert_eq!(gns.altitude_m, None);
    assert_eq!(gns.geoid_separation_m, None);
    assert_eq!(gns.age_of_differential_s, None);
    assert_eq!(gns.differential_station_id, None);
    assert_eq!(gns.nav_status, None);

    let message = decode_nmea(GNS_FULL_FRAME)?;
    let NmeaMessage::Gns(gns) = message else {
        return Err("expected GNS".to_string());
    };
    assert_eq!(
        gns.mode.as_slice(),
        [ModeIndicator::Differential].as_slice()
    );
    assert_eq!(gns.satellites_used, Some(19));
    assert_eq!(gns.hdop.map(|value| near(value, 0.6)), Some(true));
    assert_eq!(gns.altitude_m.map(|value| near(value, 406.11)), Some(true));
    assert_eq!(
        gns.geoid_separation_m.map(|value| near(value, -26.294)),
        Some(true)
    );
    assert_eq!(
        gns.age_of_differential_s.map(|value| near(value, 6.0)),
        Some(true)
    );
    assert_eq!(gns.differential_station_id, Some(138));
    assert_eq!(gns.nav_status, Some(GnsNavStatus::Safe));
    Ok(())
}

#[test]
fn gns_minimal_eight_field_form_and_no_fix_positions() -> TestResult {
    let minimal = build("GPGNS,120000.00,4807.038,N,01131.000,E,AN,08,1.0");
    let message = decode_nmea(&minimal)?;
    let NmeaMessage::Gns(gns) = message else {
        return Err("expected GNS".to_string());
    };
    assert_eq!(gns.altitude_m, None);
    assert_eq!(gns.geoid_separation_m, None);
    assert_eq!(gns.age_of_differential_s, None);
    assert_eq!(gns.differential_station_id, None);
    assert_eq!(gns.nav_status, None);

    let no_fix = build("GPGNS,120000.00,,,,,N,00,99.0");
    let message = decode_nmea(&no_fix)?;
    let NmeaMessage::Gns(gns) = message else {
        return Err("expected GNS".to_string());
    };
    assert_eq!(gns.latitude, None);
    assert_eq!(gns.longitude, None);
    assert_eq!(gns.mode.as_slice(), [ModeIndicator::NotValid].as_slice());

    let missing_hdop = build("GPGNS,120000.00,4807.038,N,01131.000,E,AN,08");
    assert_eq!(
        decode_frame(&missing_hdop).err(),
        Some(Error::MissingField {
            protocol: Protocol::Nmea,
            field: 8,
        })
    );
    Ok(())
}

#[test]
fn gns_rejects_bad_mode_strings_and_fix_with_empty_position() {
    let long_mode = build("GPGNS,120000.00,4807.038,N,01131.000,E,AAAAA,08,1.0");
    assert_eq!(
        decode_frame(&long_mode).err(),
        Some(Error::MalformedField {
            protocol: Protocol::Nmea,
            field: 6,
        })
    );

    let digit_mode = build("GPGNS,120000.00,4807.038,N,01131.000,E,A1,08,1.0");
    assert_eq!(
        decode_frame(&digit_mode).err(),
        Some(Error::MalformedField {
            protocol: Protocol::Nmea,
            field: 6,
        })
    );

    let empty_fix_position = build("GPGNS,120000.00,,,,,A,08,1.0");
    assert_eq!(
        decode_frame(&empty_fix_position).err(),
        Some(Error::MalformedField {
            protocol: Protocol::Nmea,
            field: 2,
        })
    );
}

const GST_FRAME: &[u8] = b"$GPGST,182141.000,15.5,15.3,7.2,21.8,0.9,0.5,0.8*54\r\n";

#[test]
fn gst_valid_vector_decodes_all_noise_statistics() -> TestResult {
    let message = decode_nmea(GST_FRAME)?;
    let NmeaMessage::Gst(gst) = message else {
        return Err("expected GST".to_string());
    };
    assert_eq!(gst.raw, GST_FRAME);
    let Some(time) = gst.time else {
        return Err("expected time".to_string());
    };
    assert_eq!((time.hour(), time.minute(), time.second()), (18, 21, 41));
    assert_eq!(
        gst.rms_range_input_stddev_m.map(|v| near(v, 15.5)),
        Some(true)
    );
    assert_eq!(gst.semi_major_stddev_m.map(|v| near(v, 15.3)), Some(true));
    assert_eq!(gst.semi_minor_stddev_m.map(|v| near(v, 7.2)), Some(true));
    assert_eq!(gst.orientation_deg.map(|v| near(v, 21.8)), Some(true));
    assert_eq!(
        gst.latitude_error_stddev_m.map(|v| near(v, 0.9)),
        Some(true)
    );
    assert_eq!(
        gst.longitude_error_stddev_m.map(|v| near(v, 0.5)),
        Some(true)
    );
    assert_eq!(
        gst.altitude_error_stddev_m.map(|v| near(v, 0.8)),
        Some(true)
    );
    Ok(())
}

#[test]
fn gst_empty_values_and_range_errors() {
    let empty_values = build("GPGST,182141.000,,,,,,,");
    let result = decode_nmea(&empty_values);
    assert!(matches!(
        result,
        Ok(NmeaMessage::Gst(gst)) if gst.time.is_some() && gst.rms_range_input_stddev_m.is_none()
    ));

    let negative_stddev = build("GPGST,182141.000,-1.0,15.3,7.2,21.8,0.9,0.5,0.8");
    assert_eq!(
        decode_frame(&negative_stddev).err(),
        Some(Error::OutOfRange {
            protocol: Protocol::Nmea,
            field: 2,
        })
    );

    let bad_orientation = build("GPGST,182141.000,15.5,15.3,7.2,361.0,0.9,0.5,0.8");
    assert_eq!(
        decode_frame(&bad_orientation).err(),
        Some(Error::OutOfRange {
            protocol: Protocol::Nmea,
            field: 5,
        })
    );

    let missing = build("GPGST,182141.000,15.5,15.3,7.2,21.8,0.9,0.5");
    assert_eq!(
        decode_frame(&missing).err(),
        Some(Error::MissingField {
            protocol: Protocol::Nmea,
            field: 8,
        })
    );
}

const GBS_FRAME: &[u8] = b"$GPGBS,015509.00,1.5,2.5,3.5,12,0.1,4.5,0.5*64\r\n";
const GBS_410_FRAME: &[u8] = b"$GPGBS,015509.00,1.5,2.5,3.5,12,0.1,4.5,0.5,1,2*67\r\n";

#[test]
fn gbs_vectors_decode_fault_statistics_and_410_tail() -> TestResult {
    let message = decode_nmea(GBS_FRAME)?;
    let NmeaMessage::Gbs(gbs) = message else {
        return Err("expected GBS".to_string());
    };
    assert_eq!(gbs.raw, GBS_FRAME);
    assert_eq!(
        gbs.expected_latitude_error_m.map(|v| near(v, 1.5)),
        Some(true)
    );
    assert_eq!(
        gbs.expected_longitude_error_m.map(|v| near(v, 2.5)),
        Some(true)
    );
    assert_eq!(
        gbs.expected_altitude_error_m.map(|v| near(v, 3.5)),
        Some(true)
    );
    assert_eq!(gbs.failed_satellite_id, Some(12));
    assert_eq!(
        gbs.probability_of_missed_detection.map(|v| near(v, 0.1)),
        Some(true)
    );
    assert_eq!(gbs.bias_estimate_m.map(|v| near(v, 4.5)), Some(true));
    assert_eq!(gbs.bias_stddev_m.map(|v| near(v, 0.5)), Some(true));
    assert_eq!(gbs.system_id, None);
    assert_eq!(gbs.signal_id, None);

    let message = decode_nmea(GBS_410_FRAME)?;
    let NmeaMessage::Gbs(gbs) = message else {
        return Err("expected GBS".to_string());
    };
    assert_eq!(gbs.system_id, Some(1));
    assert_eq!(gbs.signal_id, Some(2));
    Ok(())
}

#[test]
fn gbs_rejects_out_of_range_probability_and_satellite_id() {
    let bad_probability = build("GPGBS,015509.00,1.5,2.5,3.5,12,1.5,4.5,0.5");
    assert_eq!(
        decode_frame(&bad_probability).err(),
        Some(Error::OutOfRange {
            protocol: Protocol::Nmea,
            field: 6,
        })
    );

    let bad_satellite = build("GPGBS,015509.00,1.5,2.5,3.5,139,0.1,4.5,0.5");
    assert_eq!(
        decode_frame(&bad_satellite).err(),
        Some(Error::OutOfRange {
            protocol: Protocol::Nmea,
            field: 5,
        })
    );

    let missing = build("GPGBS,015509.00,1.5,2.5,3.5,12,0.1,4.5");
    assert_eq!(
        decode_frame(&missing).err(),
        Some(Error::MissingField {
            protocol: Protocol::Nmea,
            field: 8,
        })
    );
}

const GRS_FRAME: &[u8] = b"$GPGRS,024603.00,1,-1.8,-2.7,0.3,,,,,,,*6C\r\n";
const GRS_411_FRAME: &[u8] = b"$GPGRS,024603.00,1,-1.8,-2.7,0.3,,,,,,,,,,1,5*68\r\n";

#[test]
fn grs_vectors_decode_residuals_and_410_tail() -> TestResult {
    let message = decode_nmea(GRS_FRAME)?;
    let NmeaMessage::Grs(grs) = message else {
        return Err("expected GRS".to_string());
    };
    assert_eq!(grs.raw, GRS_FRAME);
    assert_eq!(grs.mode, GrsMode::CalculatedAfterGga);
    assert_eq!(grs.residuals_m[0].map(|v| near(v, -1.8)), Some(true));
    assert_eq!(grs.residuals_m[1].map(|v| near(v, -2.7)), Some(true));
    assert_eq!(grs.residuals_m[2].map(|v| near(v, 0.3)), Some(true));
    assert_eq!(grs.residuals_m[3], None);
    assert_eq!(grs.residuals_m[11], None);
    assert_eq!(grs.system_id, None);
    assert_eq!(grs.signal_id, None);

    let message = decode_nmea(GRS_411_FRAME)?;
    let NmeaMessage::Grs(grs) = message else {
        return Err("expected GRS".to_string());
    };
    assert_eq!(
        grs.residuals_m.iter().filter(|slot| slot.is_some()).count(),
        3
    );
    assert_eq!(grs.residuals_m[11], None);
    assert_eq!(grs.system_id, Some(1));
    assert_eq!(grs.signal_id, Some(5));
    Ok(())
}

#[test]
fn grs_short_residual_list_and_errors() {
    let short = build("GPGRS,024603.00,0,-1.0");
    let result = decode_nmea(&short);
    assert!(matches!(
        result,
        Ok(NmeaMessage::Grs(grs))
            if grs.mode == GrsMode::UsedInGga
                && grs.residuals_m[0] == Some(-1.0)
                && grs.residuals_m[1].is_none()
    ));

    let bad_mode = build("GPGRS,024603.00,A,-1.0");
    assert_eq!(
        decode_frame(&bad_mode).err(),
        Some(Error::MalformedField {
            protocol: Protocol::Nmea,
            field: 2,
        })
    );

    let unknown_digit_mode = build("GPGRS,024603.00,2,-1.0");
    let result = decode_nmea(&unknown_digit_mode);
    assert!(matches!(
        result,
        Ok(NmeaMessage::Grs(grs)) if grs.mode == GrsMode::Other(2)
    ));

    let missing_mode = build("GPGRS,024603.00");
    assert_eq!(
        decode_frame(&missing_mode).err(),
        Some(Error::MissingField {
            protocol: Protocol::Nmea,
            field: 2,
        })
    );

    let mut payload = String::from("GPGRS,024603.00,1,");
    for _ in 0..16 {
        payload.push('1');
        payload.push(',');
    }
    payload.push('1');
    let too_many = build(&payload);
    assert_eq!(
        decode_frame(&too_many).err(),
        Some(Error::ExtraField {
            protocol: Protocol::Nmea,
            field: 17,
        })
    );
}

#[test]
fn version_matrix_accepts_23_301_410_and_411_layouts() -> TestResult {
    // RMC 2.3/3.01 carry the mode indicator but no nav status (12 fields);
    // 4.10/4.11 add nav status (13 fields).
    let rmc_301 = build("GPRMC,001031.00,A,4404.13993,N,12118.86023,W,0.146,,100117,,,A");
    let message = decode_nmea(&rmc_301)?;
    let NmeaMessage::Rmc(rmc) = message else {
        return Err("expected RMC".to_string());
    };
    assert_eq!(rmc.mode_indicator, Some(ModeIndicator::Autonomous));
    assert_eq!(rmc.nav_status, None);

    // GSA 3.01 has 17 fields with no system ID; 4.10/4.11 add system ID.
    let gsa_301 = build("GNGSA,A,3,80,71,73,79,69,,,,,,,,1.83,1.09,1.47");
    let message = decode_nmea(&gsa_301)?;
    let NmeaMessage::Gsa(gsa) = message else {
        return Err("expected GSA".to_string());
    };
    assert_eq!(gsa.system_id, None);
    let gsa_411 = build("GNGSA,A,3,80,71,73,79,69,,,,,,,,1.83,1.09,1.47,2");
    let message = decode_nmea(&gsa_411)?;
    let NmeaMessage::Gsa(gsa) = message else {
        return Err("expected GSA".to_string());
    };
    assert_eq!(gsa.system_id, Some(2));

    // GSV 3.01 has no signal ID; 4.10/4.11 append it as the trailing field.
    let gsv_301 = build("GPGSV,1,1,04,01,40,083,46,02,17,308,41,12,07,344,39,14,22,228,45");
    let message = decode_nmea(&gsv_301)?;
    let NmeaMessage::Gsv(gsv) = message else {
        return Err("expected GSV".to_string());
    };
    assert_eq!(gsv.signal_id, None);
    let gsv_411 = build("GPGSV,1,1,04,01,40,083,46,02,17,308,41,12,07,344,39,14,22,228,45,7");
    let message = decode_nmea(&gsv_411)?;
    let NmeaMessage::Gsv(gsv) = message else {
        return Err("expected GSV".to_string());
    };
    assert_eq!(gsv.signal_id, Some(7));

    // GLL and VTG gained the mode indicator in 2.3.
    let gll_301 = build("GNGLL,4404.14012,N,12118.85993,W,001037.00,A,A");
    assert!(matches!(decode_nmea(&gll_301), Ok(NmeaMessage::Gll(_))));
    let vtg_301 = build("GPVTG,220.86,T,,M,2.550,N,4.724,K,A");
    assert!(matches!(decode_nmea(&vtg_301), Ok(NmeaMessage::Vtg(_))));

    // GNS 3.01 has 12 fields; 4.10/4.11 add nav status as field 13.
    let gns_301 = build("GPGNS,112257.00,3844.24011,N,00908.43828,W,AN,03,10.5,,,");
    let message = decode_nmea(&gns_301)?;
    let NmeaMessage::Gns(gns) = message else {
        return Err("expected GNS".to_string());
    };
    assert_eq!(gns.nav_status, None);
    let gns_411 = build("GPGNS,112257.00,3844.24011,N,00908.43828,W,AN,03,10.5,,,,,C");
    let message = decode_nmea(&gns_411)?;
    let NmeaMessage::Gns(gns) = message else {
        return Err("expected GNS".to_string());
    };
    assert_eq!(gns.nav_status, Some(GnsNavStatus::Caution));

    // GBS 3.01 ends after the bias standard deviation; 4.10/4.11 append
    // system and signal IDs.
    let gbs_301 = build("GPGBS,015509.00,1.5,2.5,3.5,12,0.1,4.5,0.5");
    let message = decode_nmea(&gbs_301)?;
    let NmeaMessage::Gbs(gbs) = message else {
        return Err("expected GBS".to_string());
    };
    assert_eq!((gbs.system_id, gbs.signal_id), (None, None));
    let gbs_411 = build("GPGBS,015509.00,1.5,2.5,3.5,12,0.1,4.5,0.5,1,5");
    let message = decode_nmea(&gbs_411)?;
    let NmeaMessage::Gbs(gbs) = message else {
        return Err("expected GBS".to_string());
    };
    assert_eq!((gbs.system_id, gbs.signal_id), (Some(1), Some(5)));

    // GRS 3.01 carries residuals only; 4.10/4.11 append system and signal IDs
    // after the twelve residual slots.
    let grs_301 = build("GPGRS,024603.00,1,-1.8,-2.7,0.3,,,,,,,");
    let message = decode_nmea(&grs_301)?;
    let NmeaMessage::Grs(grs) = message else {
        return Err("expected GRS".to_string());
    };
    assert_eq!((grs.system_id, grs.signal_id), (None, None));
    let grs_411 = build("GPGRS,024603.00,1,-1.8,-2.7,0.3,,,,,,,,,,1,5");
    let message = decode_nmea(&grs_411)?;
    let NmeaMessage::Grs(grs) = message else {
        return Err("expected GRS".to_string());
    };
    assert_eq!((grs.system_id, grs.signal_id), (Some(1), Some(5)));
    Ok(())
}

const DTM_MIN_FRAME: &[u8] = b"$GPDTM,W84,C*52\r\n";
const DTM_FULL_FRAME: &[u8] = b"$GPDTM,W84,,0.0,N,0.0,E,0.0,W84*6F\r\n";

#[test]
fn dtm_minimal_and_full_vectors_decode_offsets() -> TestResult {
    let message = decode_nmea(DTM_MIN_FRAME)?;
    let NmeaMessage::Dtm(dtm) = message else {
        return Err("expected DTM".to_string());
    };
    assert_eq!(dtm.raw, DTM_MIN_FRAME);
    assert_eq!(dtm.datum_code, b"W84");
    assert_eq!(dtm.datum_subcode, b"C");
    assert_eq!(dtm.latitude_offset_min, None);
    assert_eq!(dtm.longitude_offset_min, None);
    assert_eq!(dtm.altitude_offset_m, None);
    assert_eq!(dtm.reference_datum, None);

    let message = decode_nmea(DTM_FULL_FRAME)?;
    let NmeaMessage::Dtm(dtm) = message else {
        return Err("expected DTM".to_string());
    };
    assert_eq!(dtm.datum_code, b"W84");
    assert_eq!(dtm.datum_subcode, b"");
    assert_eq!(dtm.latitude_offset_min.map(|v| near(v, 0.0)), Some(true));
    assert_eq!(dtm.longitude_offset_min.map(|v| near(v, 0.0)), Some(true));
    assert_eq!(dtm.altitude_offset_m.map(|v| near(v, 0.0)), Some(true));
    assert_eq!(dtm.reference_datum, Some(b"W84".as_slice()));
    Ok(())
}

#[test]
fn dtm_offsets_take_their_sign_from_the_hemisphere_field() -> TestResult {
    let frame = build("GPDTM,W84,,1.5,S,2.5,W,-3.5,W84");
    let message = decode_nmea(&frame)?;
    let NmeaMessage::Dtm(dtm) = message else {
        return Err("expected DTM".to_string());
    };
    assert_eq!(dtm.latitude_offset_min.map(|v| near(v, -1.5)), Some(true));
    assert_eq!(dtm.longitude_offset_min.map(|v| near(v, -2.5)), Some(true));
    assert_eq!(dtm.altitude_offset_m.map(|v| near(v, -3.5)), Some(true));
    Ok(())
}

#[test]
fn dtm_rejects_empty_datum_and_malformed_offsets() {
    let empty_datum = build("GPDTM,,C");
    assert_eq!(
        decode_frame(&empty_datum).err(),
        Some(Error::MalformedField {
            protocol: Protocol::Nmea,
            field: 1,
        })
    );

    let missing_hemisphere = build("GPDTM,W84,,1.5");
    assert_eq!(
        decode_frame(&missing_hemisphere).err(),
        Some(Error::MissingField {
            protocol: Protocol::Nmea,
            field: 4,
        })
    );

    let bad_hemisphere = build("GPDTM,W84,,1.5,X,2.5,W,-3.5,W84");
    assert_eq!(
        decode_frame(&bad_hemisphere).err(),
        Some(Error::MalformedField {
            protocol: Protocol::Nmea,
            field: 4,
        })
    );

    let negative_magnitude = build("GPDTM,W84,,-1.5,N,2.5,E,0.0,W84");
    assert_eq!(
        decode_frame(&negative_magnitude).err(),
        Some(Error::OutOfRange {
            protocol: Protocol::Nmea,
            field: 3,
        })
    );
}

const TXT_FRAME: &[u8] = b"$GPTXT,01,01,02,u-blox AG - www.u-blox.com*50\r\n";

#[test]
fn txt_valid_vector_decodes_metadata_and_text() -> TestResult {
    let message = decode_nmea(TXT_FRAME)?;
    let NmeaMessage::Txt(txt) = message else {
        return Err("expected TXT".to_string());
    };
    assert_eq!(txt.raw, TXT_FRAME);
    assert_eq!(txt.total_messages, 1);
    assert_eq!(txt.message_number, 1);
    assert_eq!(txt.message_type, 2);
    assert_eq!(txt.text, b"u-blox AG - www.u-blox.com");
    Ok(())
}

#[test]
fn txt_accepts_empty_text_and_rejects_bad_counts_and_missing_field() {
    let empty_text = build("GPTXT,01,01,00,");
    let result = decode_nmea(&empty_text);
    assert!(matches!(
        result,
        Ok(NmeaMessage::Txt(txt)) if txt.text.is_empty() && txt.message_type == 0
    ));

    let number_over_total = build("GPTXT,01,02,02,text");
    assert_eq!(
        decode_frame(&number_over_total).err(),
        Some(Error::OutOfRange {
            protocol: Protocol::Nmea,
            field: 2,
        })
    );

    let missing_text = build("GPTXT,01,01,02");
    assert_eq!(
        decode_frame(&missing_text).err(),
        Some(Error::MissingField {
            protocol: Protocol::Nmea,
            field: 4,
        })
    );
}

#[test]
fn proprietary_and_unknown_sentences_are_preserved_not_rejected() -> TestResult {
    let pubx = b"$PUBX,00*33\r\n";
    let message = decode_nmea(pubx)?;
    let NmeaMessage::Proprietary(proprietary) = message else {
        return Err("expected proprietary".to_string());
    };
    assert_eq!(proprietary.raw, pubx);
    assert_eq!(proprietary.address, b"PUBX");
    assert_eq!(proprietary.manufacturer, b"UBX");
    assert_eq!(proprietary.payload, b"00");

    let grmz = b"$PGRMZ,93,3,1*76\r\n";
    let message = decode_nmea(grmz)?;
    let NmeaMessage::Proprietary(proprietary) = message else {
        return Err("expected proprietary".to_string());
    };
    assert_eq!(proprietary.address, b"PGRMZ");
    assert_eq!(proprietary.manufacturer, b"GRM");
    assert_eq!(proprietary.payload, b"93,3,1");

    let unknown = b"$GPXYZ,1,2,3*50\r\n";
    let message = decode_nmea(unknown)?;
    let NmeaMessage::Unknown(sentence) = message else {
        return Err("expected unknown".to_string());
    };
    assert_eq!(sentence.raw, unknown);
    assert_eq!(sentence.talker, TalkerId::Gps);
    assert_eq!(sentence.formatter, b"XYZ");
    assert_eq!(sentence.payload, b"1,2,3");

    let unknown_talker = build("XXXYZ,1,2,3");
    let message = decode_nmea(&unknown_talker)?;
    let NmeaMessage::Unknown(sentence) = message else {
        return Err("expected unknown".to_string());
    };
    assert_eq!(sentence.talker, TalkerId::Other(*b"XX"));
    assert_eq!(sentence.formatter, b"XYZ");
    Ok(())
}

#[test]
fn nmea_message_raw_matches_every_sentence_type() -> TestResult {
    let frames: Vec<Vec<u8>> = vec![
        GGA_FRAME.to_vec(),
        RMC_FRAME.to_vec(),
        GSA_FRAME.to_vec(),
        GSV_PAGE_1.to_vec(),
        GLL_FRAME.to_vec(),
        VTG_FRAME.to_vec(),
        ZDA_FRAME.to_vec(),
        GNS_FRAME.to_vec(),
        GST_FRAME.to_vec(),
        GBS_FRAME.to_vec(),
        GRS_FRAME.to_vec(),
        DTM_FULL_FRAME.to_vec(),
        TXT_FRAME.to_vec(),
        PUBX_00_FRAME.to_vec(),
        PUBX_03_FRAME.to_vec(),
        PUBX_04_FRAME.to_vec(),
        b"$PUBX,00*33\r\n".to_vec(),
        b"$GPXYZ,1,2,3*50\r\n".to_vec(),
    ];
    for frame in &frames {
        let message = decode_nmea(frame)?;
        assert_eq!(message.raw(), frame.as_slice());
    }
    Ok(())
}

#[test]
fn checksum_policies_control_missing_and_mismatched_values() -> TestResult {
    let valid = GGA_FRAME;
    let payload = "GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000";

    // A wrong checksum is rejected under Required and Optional.
    let wrong = format!("${payload}*00\r\n").into_bytes();
    assert_eq!(
        decode_frame(&wrong).err(),
        Some(Error::ChecksumMismatch {
            protocol: Protocol::Nmea,
            expected: 0x5B,
            actual: 0x00,
        })
    );
    let optional = ParserConfig::new().with_checksum_policy(ChecksumPolicy::Optional);
    assert_eq!(
        decode_nmea_with_config(&wrong, &optional).err(),
        Some(Error::ChecksumMismatch {
            protocol: Protocol::Nmea,
            expected: 0x5B,
            actual: 0x00,
        })
    );
    let ignore = ParserConfig::new().with_checksum_policy(ChecksumPolicy::Ignore);
    assert!(decode_nmea_with_config(&wrong, &ignore).is_ok());

    // A missing checksum is rejected under Required and accepted under Optional.
    let missing = format!("${payload}\r\n").into_bytes();
    assert_eq!(
        decode_frame(&missing).err(),
        Some(Error::MissingChecksum {
            protocol: Protocol::Nmea,
        })
    );
    assert!(decode_nmea_with_config(&missing, &optional).is_ok());
    assert!(decode_nmea_with_config(&missing, &ignore).is_ok());

    // Lowercase checksum digits are accepted.
    let lowercase = format!("${payload}*5b\r\n").into_bytes();
    assert!(decode_nmea(&lowercase).is_ok());

    // Malformed checksum fields are framing errors under every policy.
    for suffix in ["*5", "*5B0", "*5G", "*"] {
        let bad = format!("${payload}{suffix}\r\n").into_bytes();
        let result = decode_frame(&bad).err();
        assert!(
            matches!(
                result,
                Some(Error::MalformedFrame {
                    protocol: Protocol::Nmea,
                    ..
                })
            ),
            "suffix {suffix}: {result:?}"
        );
    }
    assert!(decode_nmea(valid).is_ok());
    Ok(())
}

#[test]
fn field_policy_controls_extra_trailing_fields() -> TestResult {
    let extra_gga =
        build("GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000,99");
    assert_eq!(
        decode_frame(&extra_gga).err(),
        Some(Error::ExtraField {
            protocol: Protocol::Nmea,
            field: 15,
        })
    );
    let lenient = ParserConfig::new().with_field_policy(FieldPolicy::Lenient);
    let result = decode_nmea_with_config(&extra_gga, &lenient);
    assert!(matches!(result, Ok(NmeaMessage::Gga(gga)) if gga.satellites_used == Some(8)));

    let extra_txt = build("GPTXT,01,01,02,hello,world");
    assert_eq!(
        decode_frame(&extra_txt).err(),
        Some(Error::ExtraField {
            protocol: Protocol::Nmea,
            field: 5,
        })
    );
    let result = decode_nmea_with_config(&extra_txt, &lenient);
    assert!(matches!(result, Ok(NmeaMessage::Txt(txt)) if txt.text == b"hello"));

    // Lenient still validates the known fields.
    let lenient_bad = build("GPTXT,01,02,02,hello,world");
    assert_eq!(
        decode_nmea_with_config(&lenient_bad, &lenient).err(),
        Some(Error::OutOfRange {
            protocol: Protocol::Nmea,
            field: 2,
        })
    );
    Ok(())
}

#[test]
fn framing_accepts_all_terminators_and_rejects_trailing_bytes() -> TestResult {
    let payload = "GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000";
    for frame in [build(payload), build_lf(payload), {
        let checksum = nmea_checksum(payload.as_bytes());
        format!("${payload}*{checksum:02X}\r").into_bytes()
    }] {
        let message = decode_nmea(&frame)?;
        assert_eq!(message.raw(), frame.as_slice());
    }

    let with_trailing = format!("${payload}*5B\r\nX").into_bytes();
    assert_eq!(
        decode_frame(&with_trailing).err(),
        Some(Error::MalformedFrame {
            protocol: Protocol::Nmea,
            offset: 79,
        })
    );

    let unterminated = format!("${payload}*5B").into_bytes();
    assert_eq!(
        decode_frame(&unterminated).err(),
        Some(Error::Truncated {
            protocol: Protocol::Nmea,
            needed: 78,
            available: 77,
        })
    );

    let control =
        b"$GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000\x01*5B\r\n";
    assert_eq!(
        decode_frame(control).err(),
        Some(Error::MalformedFrame {
            protocol: Protocol::Nmea,
            offset: 74,
        })
    );
    Ok(())
}

#[test]
fn address_errors_report_offsets() {
    let short = build("GP,1");
    assert_eq!(
        decode_frame(&short).err(),
        Some(Error::InvalidAddress {
            protocol: Protocol::Nmea,
            offset: 1,
        })
    );

    let bad_char = build("GP-GGA,1");
    assert_eq!(
        decode_frame(&bad_char).err(),
        Some(Error::InvalidAddress {
            protocol: Protocol::Nmea,
            offset: 3,
        })
    );

    let too_long = build("GPGGAX,1");
    assert_eq!(
        decode_frame(&too_long).err(),
        Some(Error::InvalidAddress {
            protocol: Protocol::Nmea,
            offset: 1,
        })
    );

    let bare_dollar = build("");
    assert_eq!(
        decode_frame(&bare_dollar).err(),
        Some(Error::InvalidAddress {
            protocol: Protocol::Nmea,
            offset: 1,
        })
    );
}

#[test]
fn top_level_decode_frame_detects_nmea_and_reports_unknown_sync() {
    assert_eq!(
        decode_frame(&[0x00, 0x62, 0x01, 0x07]).err(),
        Some(Error::UnknownProtocol { offset: 0 })
    );
    assert_eq!(
        decode_frame(&[]).err(),
        Some(Error::Truncated {
            protocol: Protocol::Nmea,
            needed: 1,
            available: 0,
        })
    );
}

#[test]
fn limits_control_sentence_length_and_decode_frame_with_uses_them() -> TestResult {
    let long_payload = format!("GPXYZ,{}", "A".repeat(200));
    let long = build(&long_payload);
    assert!(decode_frame(&long).is_ok());

    let tight = Limits::default().with_max_nmea_bytes(82);
    let Ok(tight) = tight else {
        return Err("82 is a valid limit".to_string());
    };
    assert_eq!(
        decode_frame_with(&long, &tight).err(),
        Some(Error::LimitExceeded {
            limit: LimitKind::MaxNmeaBytes,
            value: long.len(),
            maximum: 82,
        })
    );
    let config = ParserConfig::new().with_limits(tight);
    assert_eq!(
        decode_frame_with_config(&long, &config).err(),
        Some(Error::LimitExceeded {
            limit: LimitKind::MaxNmeaBytes,
            value: long.len(),
            maximum: 82,
        })
    );

    let over_default = {
        let payload = format!("GPXYZ,{}", "A".repeat(300));
        build(&payload)
    };
    assert_eq!(
        decode_frame(&over_default).err(),
        Some(Error::LimitExceeded {
            limit: LimitKind::MaxNmeaBytes,
            value: over_default.len(),
            maximum: 256,
        })
    );
    Ok(())
}

#[test]
fn decode_str_accepts_text_with_or_without_terminator() -> TestResult {
    let text = "$GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000*5B";
    let message = decode_str(text).map_err(|error| format!("{error:?}"))?;
    assert_eq!(message.raw(), text.as_bytes());
    assert!(matches!(message, NmeaMessage::Gga(_)));

    let with_terminator =
        "$GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000*5B\r\n";
    let message = decode_str(with_terminator).map_err(|error| format!("{error:?}"))?;
    assert_eq!(message.raw(), with_terminator.as_bytes());

    let config = ParserConfig::new().with_field_policy(FieldPolicy::Lenient);
    let payload = "GPTXT,01,01,02,hello,world";
    let extra = format!("${payload}*{:02X}", nmea_checksum(payload.as_bytes()));
    let result = decode_str_with_config(extra.as_str(), &config);
    assert!(matches!(result, Ok(NmeaMessage::Txt(txt)) if txt.text == b"hello"));
    Ok(())
}

#[test]
fn decoded_types_expose_raw_accessors() -> TestResult {
    let frame = build("GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000");
    let message = decode_nmea(&frame)?;
    assert_eq!(message.raw(), frame.as_slice());
    let top = decode(&frame)?;
    let Message::Nmea(nmea) = top else {
        return Err("expected NMEA message".to_string());
    };
    assert_eq!(nmea.raw(), frame.as_slice());
    assert_eq!(top.raw(), frame.as_slice());
    Ok(())
}

#[test]
fn pubx00_public_example_decodes_every_field_and_derived_speed() -> TestResult {
    let frame = PUBX_00_FRAME;
    let message = decode_nmea(frame)?;
    let NmeaMessage::Pubx(PubxMessage::Position(position)) = message else {
        return Err("expected PUBX,00".to_string());
    };
    assert_eq!(position.raw, frame);
    let Some(time) = position.time else {
        return Err("expected PUBX time".to_string());
    };
    assert_eq!(
        (time.hour(), time.minute(), time.second(), time.nanosecond()),
        (8, 13, 50, 0)
    );
    assert_eq!(
        position
            .latitude
            .map(|value| near(value.degrees(), 47.285_220_166_666_67)),
        Some(true)
    );
    assert_eq!(
        position
            .longitude
            .map(|value| near(value.degrees(), 8.565_253_116_666_667)),
        Some(true)
    );
    assert_eq!(
        position.altitude_m.map(|value| near(value, 546.589)),
        Some(true)
    );
    assert_eq!(position.nav_status, PubxNavStatus::Standalone3d);
    assert_eq!(
        position.horizontal_accuracy_m.map(|value| near(value, 2.1)),
        Some(true)
    );
    assert_eq!(
        position.vertical_accuracy_m.map(|value| near(value, 2.0)),
        Some(true)
    );
    assert_eq!(
        position
            .speed_over_ground_kmh
            .map(|value| near(value, 0.007)),
        Some(true)
    );
    assert_eq!(
        position
            .speed_over_ground_mps
            .map(|value| near(value, 0.007 * 1000.0 / 3600.0)),
        Some(true)
    );
    assert_eq!(
        position
            .course_over_ground_deg
            .map(|value| near(value, 77.52)),
        Some(true)
    );
    assert_eq!(
        position
            .vertical_velocity_mps
            .map(|value| near(value, 0.007)),
        Some(true)
    );
    assert_eq!(position.age_of_differential_s, None);
    assert_eq!(position.hdop.map(|value| near(value, 0.92)), Some(true));
    assert_eq!(position.vdop.map(|value| near(value, 1.19)), Some(true));
    assert_eq!(position.tdop.map(|value| near(value, 0.77)), Some(true));
    assert_eq!(position.satellites_used, Some(9));
    assert_eq!(position.reserved, Some(0));
    assert_eq!(position.dead_reckoning_used, Some(0));

    let top = decode(frame)?;
    let Message::Nmea(NmeaMessage::Pubx(PubxMessage::Position(top_position))) = top else {
        return Err("expected top-level PUBX,00".to_string());
    };
    assert_eq!(top_position, position);
    Ok(())
}

#[test]
fn pubx00_no_fix_allows_empty_fields() -> TestResult {
    let fields = [
        "00", "", "", "", "", "", "", "NF", "", "", "", "", "", "", "", "", "", "0", "0", "0",
    ];
    let frame = pubx_frame(&fields);
    let message = decode_nmea(&frame)?;
    let NmeaMessage::Pubx(PubxMessage::Position(position)) = message else {
        return Err("expected PUBX,00".to_string());
    };
    assert_eq!(position.raw, frame.as_slice());
    assert_eq!(position.nav_status, PubxNavStatus::NoFix);
    assert_eq!(position.time, None);
    assert_eq!(position.latitude, None);
    assert_eq!(position.longitude, None);
    assert_eq!(position.altitude_m, None);
    assert_eq!(position.horizontal_accuracy_m, None);
    assert_eq!(position.vertical_accuracy_m, None);
    assert_eq!(position.speed_over_ground_kmh, None);
    assert_eq!(position.speed_over_ground_mps, None);
    assert_eq!(position.course_over_ground_deg, None);
    assert_eq!(position.vertical_velocity_mps, None);
    assert_eq!(position.age_of_differential_s, None);
    assert_eq!(position.hdop, None);
    assert_eq!(position.vdop, None);
    assert_eq!(position.tdop, None);
    assert_eq!(position.satellites_used, Some(0));
    assert_eq!(position.reserved, Some(0));
    assert_eq!(position.dead_reckoning_used, Some(0));
    Ok(())
}

#[test]
fn pubx00_nav_status_codes_map_and_unknown_codes_are_preserved() -> TestResult {
    let cases: [(&str, PubxNavStatus); 9] = [
        ("NF", PubxNavStatus::NoFix),
        ("DR", PubxNavStatus::DeadReckoningOnly),
        ("G2", PubxNavStatus::Standalone2d),
        ("G3", PubxNavStatus::Standalone3d),
        ("D2", PubxNavStatus::Differential2d),
        ("D3", PubxNavStatus::Differential3d),
        ("RK", PubxNavStatus::CombinedDeadReckoning),
        ("TT", PubxNavStatus::TimeOnly),
        ("XY", PubxNavStatus::Other(*b"XY")),
    ];
    for (code, expected) in cases {
        let fields = [
            "00", "", "", "", "", "", "", code, "", "", "", "", "", "", "", "", "", "", "", "",
        ];
        let frame = pubx_frame(&fields);
        let message = decode_nmea(&frame)?;
        let NmeaMessage::Pubx(PubxMessage::Position(position)) = message else {
            return Err(format!("expected PUBX,00 for {code}"));
        };
        assert_eq!(position.nav_status, expected, "code {code}");
        assert_eq!(position.latitude, None, "code {code}");
        assert_eq!(position.reserved, None, "code {code}");
    }
    Ok(())
}

#[test]
fn pubx00_invalid_fields_report_wire_indices() -> TestResult {
    let cases: [(usize, &str, Error); 14] = [
        (
            7,
            "G",
            Error::MalformedField {
                protocol: Protocol::Nmea,
                field: 8,
            },
        ),
        (
            7,
            "",
            Error::MalformedField {
                protocol: Protocol::Nmea,
                field: 8,
            },
        ),
        (
            6,
            "1.2.3",
            Error::MalformedField {
                protocol: Protocol::Nmea,
                field: 7,
            },
        ),
        (
            6,
            "1e3",
            Error::MalformedField {
                protocol: Protocol::Nmea,
                field: 7,
            },
        ),
        (
            8,
            "-1.0",
            Error::OutOfRange {
                protocol: Protocol::Nmea,
                field: 9,
            },
        ),
        (
            10,
            "-0.1",
            Error::OutOfRange {
                protocol: Protocol::Nmea,
                field: 11,
            },
        ),
        (
            11,
            "360.1",
            Error::OutOfRange {
                protocol: Protocol::Nmea,
                field: 12,
            },
        ),
        (
            13,
            "-1",
            Error::OutOfRange {
                protocol: Protocol::Nmea,
                field: 14,
            },
        ),
        (
            14,
            "-0.1",
            Error::OutOfRange {
                protocol: Protocol::Nmea,
                field: 15,
            },
        ),
        (
            17,
            "256",
            Error::OutOfRange {
                protocol: Protocol::Nmea,
                field: 18,
            },
        ),
        (
            1,
            "250000",
            Error::InvalidDateTime {
                protocol: Protocol::Nmea,
                field: 2,
            },
        ),
        (
            2,
            "9100.000000",
            Error::OutOfRange {
                protocol: Protocol::Nmea,
                field: 3,
            },
        ),
        (
            3,
            "",
            Error::MalformedField {
                protocol: Protocol::Nmea,
                field: 4,
            },
        ),
        (
            3,
            "X",
            Error::MalformedField {
                protocol: Protocol::Nmea,
                field: 4,
            },
        ),
    ];
    for (index, value, expected) in cases {
        let frame = pubx_frame(&pubx_with(&PUBX_00_FIELDS, index, value));
        assert_eq!(
            decode_nmea_frame(&frame).err(),
            Some(expected),
            "index {index} value {value}"
        );
    }
    Ok(())
}

#[test]
fn pubx00_extra_and_missing_fields_follow_field_policy() -> TestResult {
    let missing = pubx_frame(PUBX_00_FIELDS.get(..19).unwrap_or(&[]));
    assert_eq!(
        decode_nmea_frame(&missing).err(),
        Some(Error::MissingField {
            protocol: Protocol::Nmea,
            field: 20,
        })
    );

    let mut extra = PUBX_00_FIELDS.to_vec();
    extra.push("X");
    let extra_frame = pubx_frame(&extra);
    assert_eq!(
        decode_nmea_frame(&extra_frame).err(),
        Some(Error::ExtraField {
            protocol: Protocol::Nmea,
            field: 21,
        })
    );
    let lenient = ParserConfig::new().with_field_policy(FieldPolicy::Lenient);
    let message =
        decode_nmea_with_config(&extra_frame, &lenient).map_err(|error| format!("{error:?}"))?;
    assert!(matches!(
        message,
        NmeaMessage::Pubx(PubxMessage::Position(_))
    ));

    let mut trailing_empty = PUBX_00_FIELDS.to_vec();
    trailing_empty.push("");
    let trailing_frame = pubx_frame(&trailing_empty);
    let message = decode_nmea(&trailing_frame)?;
    assert_eq!(message.raw(), trailing_frame.as_slice());

    let mut two_empty = PUBX_00_FIELDS.to_vec();
    two_empty.push("");
    two_empty.push("");
    assert_eq!(
        decode_nmea_frame(&pubx_frame(&two_empty)).err(),
        Some(Error::ExtraField {
            protocol: Protocol::Nmea,
            field: 21,
        })
    );

    let mut empty_then_text = PUBX_00_FIELDS.to_vec();
    empty_then_text.push("");
    empty_then_text.push("X");
    assert_eq!(
        decode_nmea_frame(&pubx_frame(&empty_then_text)).err(),
        Some(Error::ExtraField {
            protocol: Protocol::Nmea,
            field: 21,
        })
    );
    Ok(())
}

#[test]
fn pubx00_checksum_policies_apply_to_typed_pubx() -> TestResult {
    let payload = format!("PUBX,{}", PUBX_00_FIELDS.join(","));
    let no_checksum = format!("${payload}\r\n").into_bytes();
    assert_eq!(
        decode_nmea_frame(&no_checksum).err(),
        Some(Error::MissingChecksum {
            protocol: Protocol::Nmea,
        })
    );
    let optional = ParserConfig::new().with_checksum_policy(ChecksumPolicy::Optional);
    assert!(matches!(
        decode_nmea_with_config(&no_checksum, &optional),
        Ok(NmeaMessage::Pubx(PubxMessage::Position(_)))
    ));

    let wrong_checksum = format!("${payload}*00\r\n").into_bytes();
    assert_eq!(
        decode_nmea_frame(&wrong_checksum).err(),
        Some(Error::ChecksumMismatch {
            protocol: Protocol::Nmea,
            expected: 0x5F,
            actual: 0x00,
        })
    );
    let ignore = ParserConfig::new().with_checksum_policy(ChecksumPolicy::Ignore);
    assert!(matches!(
        decode_nmea_with_config(&wrong_checksum, &ignore),
        Ok(NmeaMessage::Pubx(PubxMessage::Position(_)))
    ));
    Ok(())
}

#[test]
fn pubx03_public_example_decodes_satellites_on_demand() -> TestResult {
    let frame = PUBX_03_FRAME;
    let message = decode_nmea(frame)?;
    let NmeaMessage::Pubx(PubxMessage::SatelliteStatus(status)) = message else {
        return Err("expected PUBX,03".to_string());
    };
    assert_eq!(status.raw, frame);
    assert_eq!(status.satellite_count, 11);
    assert_eq!(status.satellites().len(), 11);
    assert_eq!(status.satellites().count(), 11);
    assert_eq!(status.satellite(11), None);
    let states: Vec<PubxSatelliteState> = status.satellites().map(|item| item.status).collect();
    assert_eq!(
        states,
        vec![
            PubxSatelliteState::NotUsed,
            PubxSatelliteState::NotUsed,
            PubxSatelliteState::NotUsed,
            PubxSatelliteState::Used,
            PubxSatelliteState::Used,
            PubxSatelliteState::Used,
            PubxSatelliteState::NotUsed,
            PubxSatelliteState::Used,
            PubxSatelliteState::Used,
            PubxSatelliteState::Used,
            PubxSatelliteState::NotUsed,
        ]
    );

    let Some(first) = status.satellite(0) else {
        return Err("expected satellite 0".to_string());
    };
    assert_eq!(first.satellite_id, 23);
    assert_eq!(first.status, PubxSatelliteState::NotUsed);
    assert_eq!(first.azimuth_deg, None);
    assert_eq!(first.elevation_deg, None);
    assert_eq!(first.cnr_db_hz, Some(45));
    assert_eq!(first.carrier_lock_time_s, Some(10));

    let Some(used) = status.satellite(3) else {
        return Err("expected satellite 3".to_string());
    };
    assert_eq!(used.satellite_id, 8);
    assert_eq!(used.status, PubxSatelliteState::Used);
    assert_eq!(used.azimuth_deg.map(|value| near(value, 67.0)), Some(true));
    assert_eq!(
        used.elevation_deg.map(|value| near(value, 31.0)),
        Some(true)
    );
    assert_eq!(used.cnr_db_hz, Some(42));
    assert_eq!(used.carrier_lock_time_s, Some(25));

    assert_eq!(status.satellite(10).map(|item| item.satellite_id), Some(15));
    assert_eq!(status.satellite(5), status.satellites().nth(5));
    Ok(())
}

#[test]
fn pubx03_satellite_states_optional_fields_and_limits() -> TestResult {
    let fields = [
        "03", "4", "1", "U", "", "", "", "", "2", "-", "359", "90", "99", "64", "3", "e", "0", "0",
        "0", "0", "4", "?", "12.5", "45.5", "50", "10",
    ];
    let frame = pubx_frame(&fields);
    let message = decode_nmea(&frame)?;
    let NmeaMessage::Pubx(PubxMessage::SatelliteStatus(status)) = message else {
        return Err("expected PUBX,03".to_string());
    };
    assert_eq!(status.satellite_count, 4);
    let satellites: Vec<_> = status.satellites().collect();
    assert_eq!(satellites.len(), 4);

    let Some(first) = satellites.first() else {
        return Err("expected first satellite".to_string());
    };
    assert_eq!(first.satellite_id, 1);
    assert_eq!(first.status, PubxSatelliteState::Used);
    assert_eq!(first.azimuth_deg, None);
    assert_eq!(first.elevation_deg, None);
    assert_eq!(first.cnr_db_hz, None);
    assert_eq!(first.carrier_lock_time_s, None);

    let Some(second) = satellites.get(1) else {
        return Err("expected second satellite".to_string());
    };
    assert_eq!(second.satellite_id, 2);
    assert_eq!(second.status, PubxSatelliteState::NotUsed);
    assert_eq!(
        second.azimuth_deg.map(|value| near(value, 359.0)),
        Some(true)
    );
    assert_eq!(
        second.elevation_deg.map(|value| near(value, 90.0)),
        Some(true)
    );
    assert_eq!(second.cnr_db_hz, Some(99));
    assert_eq!(second.carrier_lock_time_s, Some(64));

    let Some(third) = satellites.get(2) else {
        return Err("expected third satellite".to_string());
    };
    assert_eq!(third.status, PubxSatelliteState::EphemerisOnly);
    assert_eq!(third.azimuth_deg, Some(0.0));
    assert_eq!(third.elevation_deg, Some(0.0));
    assert_eq!(third.cnr_db_hz, Some(0));
    assert_eq!(third.carrier_lock_time_s, Some(0));

    let Some(fourth) = satellites.get(3) else {
        return Err("expected fourth satellite".to_string());
    };
    assert_eq!(fourth.status, PubxSatelliteState::Other(b'?'));
    assert_eq!(
        fourth.azimuth_deg.map(|value| near(value, 12.5)),
        Some(true)
    );
    assert_eq!(
        fourth.elevation_deg.map(|value| near(value, 45.5)),
        Some(true)
    );

    let boundary = pubx_frame(&[
        "03", "2", "0", "-", "", "", "", "", "255", "U", "0", "0", "0", "0",
    ]);
    let message = decode_nmea(&boundary)?;
    let NmeaMessage::Pubx(PubxMessage::SatelliteStatus(status)) = message else {
        return Err("expected PUBX,03".to_string());
    };
    assert_eq!(status.satellite_count, 2);
    assert_eq!(status.satellite(0).map(|item| item.satellite_id), Some(0));
    assert_eq!(status.satellite(1).map(|item| item.satellite_id), Some(255));

    let empty = pubx_frame(&["03", "0"]);
    let message = decode_nmea(&empty)?;
    let NmeaMessage::Pubx(PubxMessage::SatelliteStatus(status)) = message else {
        return Err("expected PUBX,03".to_string());
    };
    assert_eq!(status.satellite_count, 0);
    assert_eq!(status.satellites().len(), 0);
    assert_eq!(status.satellites().next(), None);
    assert_eq!(status.satellite(0), None);
    Ok(())
}

#[test]
fn pubx03_invalid_groups_report_wire_indices() -> TestResult {
    let cases: [(usize, &str, Error); 11] = [
        (
            1,
            "x",
            Error::MalformedField {
                protocol: Protocol::Nmea,
                field: 2,
            },
        ),
        (
            1,
            "256",
            Error::OutOfRange {
                protocol: Protocol::Nmea,
                field: 2,
            },
        ),
        (
            2,
            "256",
            Error::OutOfRange {
                protocol: Protocol::Nmea,
                field: 3,
            },
        ),
        (
            2,
            "-1",
            Error::MalformedField {
                protocol: Protocol::Nmea,
                field: 3,
            },
        ),
        (
            3,
            "UU",
            Error::MalformedField {
                protocol: Protocol::Nmea,
                field: 4,
            },
        ),
        (
            3,
            "",
            Error::MalformedField {
                protocol: Protocol::Nmea,
                field: 4,
            },
        ),
        (
            4,
            "360",
            Error::OutOfRange {
                protocol: Protocol::Nmea,
                field: 5,
            },
        ),
        (
            5,
            "90.1",
            Error::OutOfRange {
                protocol: Protocol::Nmea,
                field: 6,
            },
        ),
        (
            5,
            "-0.1",
            Error::OutOfRange {
                protocol: Protocol::Nmea,
                field: 6,
            },
        ),
        (
            6,
            "100",
            Error::OutOfRange {
                protocol: Protocol::Nmea,
                field: 7,
            },
        ),
        (
            7,
            "65",
            Error::OutOfRange {
                protocol: Protocol::Nmea,
                field: 8,
            },
        ),
    ];
    for (index, value, expected) in cases {
        let frame = pubx_frame(&pubx_with(&PUBX_03_ONE_FIELDS, index, value));
        assert_eq!(
            decode_nmea_frame(&frame).err(),
            Some(expected),
            "index {index} value {value}"
        );
    }

    let one_group_missing = pubx_with(&PUBX_03_ONE_FIELDS, 1, "2");
    assert_eq!(
        decode_nmea_frame(&pubx_frame(&one_group_missing)).err(),
        Some(Error::MissingField {
            protocol: Protocol::Nmea,
            field: 9,
        })
    );
    let many_missing = pubx_with(&PUBX_03_ONE_FIELDS, 1, "255");
    assert_eq!(
        decode_nmea_frame(&pubx_frame(&many_missing)).err(),
        Some(Error::MissingField {
            protocol: Protocol::Nmea,
            field: 9,
        })
    );

    let bad_second_group_cno = pubx_frame(&[
        "03", "2", "23", "U", "1", "2", "3", "4", "29", "U", "5", "6", "100", "7",
    ]);
    assert_eq!(
        decode_nmea_frame(&bad_second_group_cno).err(),
        Some(Error::OutOfRange {
            protocol: Protocol::Nmea,
            field: 13,
        })
    );
    let bad_second_group_state = pubx_frame(&[
        "03", "2", "23", "U", "1", "2", "3", "4", "29", "UU", "5", "6", "7", "8",
    ]);
    assert_eq!(
        decode_nmea_frame(&bad_second_group_state).err(),
        Some(Error::MalformedField {
            protocol: Protocol::Nmea,
            field: 10,
        })
    );
    Ok(())
}

#[test]
fn pubx03_extra_and_missing_fields_follow_field_policy() -> TestResult {
    let missing = pubx_frame(PUBX_03_ONE_FIELDS.get(..7).unwrap_or(&[]));
    assert_eq!(
        decode_nmea_frame(&missing).err(),
        Some(Error::MissingField {
            protocol: Protocol::Nmea,
            field: 8,
        })
    );

    let mut extra = PUBX_03_ONE_FIELDS.to_vec();
    extra.push("X");
    let extra_frame = pubx_frame(&extra);
    assert_eq!(
        decode_nmea_frame(&extra_frame).err(),
        Some(Error::ExtraField {
            protocol: Protocol::Nmea,
            field: 9,
        })
    );
    let lenient = ParserConfig::new().with_field_policy(FieldPolicy::Lenient);
    let message =
        decode_nmea_with_config(&extra_frame, &lenient).map_err(|error| format!("{error:?}"))?;
    assert!(matches!(
        message,
        NmeaMessage::Pubx(PubxMessage::SatelliteStatus(_))
    ));

    let mut trailing_empty = PUBX_03_ONE_FIELDS.to_vec();
    trailing_empty.push("");
    let trailing_frame = pubx_frame(&trailing_empty);
    let message = decode_nmea(&trailing_frame)?;
    assert_eq!(message.raw(), trailing_frame.as_slice());

    let mut empty_then_text = PUBX_03_ONE_FIELDS.to_vec();
    empty_then_text.push("");
    empty_then_text.push("X");
    assert_eq!(
        decode_nmea_frame(&pubx_frame(&empty_then_text)).err(),
        Some(Error::ExtraField {
            protocol: Protocol::Nmea,
            field: 9,
        })
    );

    let zero_with_comma = pubx_frame(&["03", "0", ""]);
    let message = decode_nmea(&zero_with_comma)?;
    let NmeaMessage::Pubx(PubxMessage::SatelliteStatus(status)) = message else {
        return Err("expected PUBX,03".to_string());
    };
    assert_eq!(status.satellite_count, 0);
    assert_eq!(status.satellites().next(), None);

    let zero_extra = pubx_frame(&["03", "0", "X"]);
    assert_eq!(
        decode_nmea_frame(&zero_extra).err(),
        Some(Error::ExtraField {
            protocol: Protocol::Nmea,
            field: 3,
        })
    );
    let message =
        decode_nmea_with_config(&zero_extra, &lenient).map_err(|error| format!("{error:?}"))?;
    assert!(matches!(
        message,
        NmeaMessage::Pubx(PubxMessage::SatelliteStatus(_))
    ));
    Ok(())
}

#[test]
fn pubx04_public_example_decodes_time_and_clock() -> TestResult {
    let frame = PUBX_04_FRAME;
    let message = decode_nmea(frame)?;
    let NmeaMessage::Pubx(PubxMessage::Time(time)) = message else {
        return Err("expected PUBX,04".to_string());
    };
    assert_eq!(time.raw, frame);
    let Some(utc) = time.time else {
        return Err("expected PUBX time".to_string());
    };
    assert_eq!(
        (utc.hour(), utc.minute(), utc.second(), utc.nanosecond()),
        (7, 37, 31, 0)
    );
    let Some(date) = time.date else {
        return Err("expected PUBX date".to_string());
    };
    assert_eq!((date.year(), date.month(), date.day()), (2002, 12, 9));
    assert_eq!(
        time.utc_time_of_week_s.map(|value| near(value, 113_851.0)),
        Some(true)
    );
    assert_eq!(time.utc_week, Some(1196));
    assert_eq!(time.leap_seconds, Some(15));
    assert!(time.leap_seconds_is_default);
    assert_eq!(
        time.clock_bias_ns.map(|value| near(value, 1_930_035.0)),
        Some(true)
    );
    assert_eq!(
        time.clock_drift_ns_per_s
            .map(|value| near(value, -2660.664)),
        Some(true)
    );
    assert_eq!(
        time.time_pulse_granularity_ns
            .map(|value| near(value, 43.0)),
        Some(true)
    );

    // The same fields without the documentation's trailing comma use the
    // recomputed checksum and decode to the same values.
    let without_trailing = pubx_frame(&PUBX_04_FIELDS);
    let message = decode_nmea(&without_trailing)?;
    let NmeaMessage::Pubx(PubxMessage::Time(time)) = message else {
        return Err("expected PUBX,04".to_string());
    };
    assert_eq!(time.raw, without_trailing.as_slice());
    assert_eq!(time.leap_seconds, Some(15));
    assert!(time.leap_seconds_is_default);
    assert_eq!(time.utc_week, Some(1196));
    assert_eq!(
        time.clock_bias_ns.map(|value| near(value, 1_930_035.0)),
        Some(true)
    );
    Ok(())
}

#[test]
fn pubx04_leap_second_marker_and_blank_fields() -> TestResult {
    let without_marker = pubx_frame(&pubx_with(&PUBX_04_FIELDS, 5, "15"));
    let message = decode_nmea(&without_marker)?;
    let NmeaMessage::Pubx(PubxMessage::Time(time)) = message else {
        return Err("expected PUBX,04".to_string());
    };
    assert_eq!(time.leap_seconds, Some(15));
    assert!(!time.leap_seconds_is_default);

    let zero_default = pubx_frame(&pubx_with(&PUBX_04_FIELDS, 5, "0D"));
    let message = decode_nmea(&zero_default)?;
    let NmeaMessage::Pubx(PubxMessage::Time(time)) = message else {
        return Err("expected PUBX,04".to_string());
    };
    assert_eq!(time.leap_seconds, Some(0));
    assert!(time.leap_seconds_is_default);

    let negative_bias = pubx_frame(&pubx_with(
        &pubx_with(&PUBX_04_FIELDS, 6, "-193003"),
        7,
        "2660.664",
    ));
    let message = decode_nmea(&negative_bias)?;
    let NmeaMessage::Pubx(PubxMessage::Time(time)) = message else {
        return Err("expected PUBX,04".to_string());
    };
    assert_eq!(time.clock_bias_ns, Some(-193_003.0));
    assert_eq!(time.clock_drift_ns_per_s, Some(2660.664));

    let boundary_week = pubx_frame(&pubx_with(&PUBX_04_FIELDS, 4, "65535"));
    let message = decode_nmea(&boundary_week)?;
    let NmeaMessage::Pubx(PubxMessage::Time(time)) = message else {
        return Err("expected PUBX,04".to_string());
    };
    assert_eq!(time.utc_week, Some(65_535));

    let fields = ["04", "", "", "", "", "", "", "", ""];
    let frame = pubx_frame(&fields);
    let message = decode_nmea(&frame)?;
    let NmeaMessage::Pubx(PubxMessage::Time(time)) = message else {
        return Err("expected PUBX,04".to_string());
    };
    assert_eq!(time.raw, frame.as_slice());
    assert_eq!(time.time, None);
    assert_eq!(time.date, None);
    assert_eq!(time.utc_time_of_week_s, None);
    assert_eq!(time.utc_week, None);
    assert_eq!(time.leap_seconds, None);
    assert!(!time.leap_seconds_is_default);
    assert_eq!(time.clock_bias_ns, None);
    assert_eq!(time.clock_drift_ns_per_s, None);
    assert_eq!(time.time_pulse_granularity_ns, None);
    Ok(())
}

#[test]
fn pubx04_invalid_fields_report_wire_indices() -> TestResult {
    let cases: [(usize, &str, Error); 12] = [
        (
            1,
            "250000",
            Error::InvalidDateTime {
                protocol: Protocol::Nmea,
                field: 2,
            },
        ),
        (
            1,
            "12345",
            Error::MalformedField {
                protocol: Protocol::Nmea,
                field: 2,
            },
        ),
        (
            2,
            "311302",
            Error::InvalidDateTime {
                protocol: Protocol::Nmea,
                field: 3,
            },
        ),
        (
            2,
            "290223",
            Error::InvalidDateTime {
                protocol: Protocol::Nmea,
                field: 3,
            },
        ),
        (
            2,
            "0912",
            Error::MalformedField {
                protocol: Protocol::Nmea,
                field: 3,
            },
        ),
        (
            3,
            "-1",
            Error::OutOfRange {
                protocol: Protocol::Nmea,
                field: 4,
            },
        ),
        (
            4,
            "65536",
            Error::OutOfRange {
                protocol: Protocol::Nmea,
                field: 5,
            },
        ),
        (
            5,
            "D",
            Error::MalformedField {
                protocol: Protocol::Nmea,
                field: 6,
            },
        ),
        (
            5,
            "256",
            Error::OutOfRange {
                protocol: Protocol::Nmea,
                field: 6,
            },
        ),
        (
            5,
            "15X",
            Error::MalformedField {
                protocol: Protocol::Nmea,
                field: 6,
            },
        ),
        (
            8,
            "-1",
            Error::OutOfRange {
                protocol: Protocol::Nmea,
                field: 9,
            },
        ),
        (
            6,
            "nan",
            Error::MalformedField {
                protocol: Protocol::Nmea,
                field: 7,
            },
        ),
    ];
    for (index, value, expected) in cases {
        let frame = pubx_frame(&pubx_with(&PUBX_04_FIELDS, index, value));
        assert_eq!(
            decode_nmea_frame(&frame).err(),
            Some(expected),
            "index {index} value {value}"
        );
    }
    Ok(())
}

#[test]
fn pubx04_extra_and_missing_fields_follow_field_policy() -> TestResult {
    let missing = pubx_frame(PUBX_04_FIELDS.get(..8).unwrap_or(&[]));
    assert_eq!(
        decode_nmea_frame(&missing).err(),
        Some(Error::MissingField {
            protocol: Protocol::Nmea,
            field: 9,
        })
    );

    let mut extra = PUBX_04_FIELDS.to_vec();
    extra.push("X");
    let extra_frame = pubx_frame(&extra);
    assert_eq!(
        decode_nmea_frame(&extra_frame).err(),
        Some(Error::ExtraField {
            protocol: Protocol::Nmea,
            field: 10,
        })
    );
    let lenient = ParserConfig::new().with_field_policy(FieldPolicy::Lenient);
    let message =
        decode_nmea_with_config(&extra_frame, &lenient).map_err(|error| format!("{error:?}"))?;
    assert!(matches!(message, NmeaMessage::Pubx(PubxMessage::Time(_))));

    let mut trailing_empty = PUBX_04_FIELDS.to_vec();
    trailing_empty.push("");
    let trailing_frame = pubx_frame(&trailing_empty);
    let message = decode_nmea(&trailing_frame)?;
    assert_eq!(message.raw(), trailing_frame.as_slice());

    let mut two_empty = PUBX_04_FIELDS.to_vec();
    two_empty.push("");
    two_empty.push("");
    assert_eq!(
        decode_nmea_frame(&pubx_frame(&two_empty)).err(),
        Some(Error::ExtraField {
            protocol: Protocol::Nmea,
            field: 10,
        })
    );

    let mut empty_then_text = PUBX_04_FIELDS.to_vec();
    empty_then_text.push("");
    empty_then_text.push("X");
    assert_eq!(
        decode_nmea_frame(&pubx_frame(&empty_then_text)).err(),
        Some(Error::ExtraField {
            protocol: Protocol::Nmea,
            field: 10,
        })
    );
    Ok(())
}

#[test]
fn pubx_polls_and_unknown_message_ids_stay_generic() -> TestResult {
    for (raw, payload) in [
        (b"$PUBX,00*33\r\n".as_slice(), b"00".as_slice()),
        (b"$PUBX,03*30\r\n".as_slice(), b"03".as_slice()),
        (b"$PUBX,04*37\r\n".as_slice(), b"04".as_slice()),
    ] {
        let message = decode_nmea(raw)?;
        let NmeaMessage::Proprietary(proprietary) = message else {
            return Err(format!("expected generic proprietary for {:?}", raw));
        };
        assert_eq!(proprietary.raw, raw);
        assert_eq!(proprietary.address, b"PUBX");
        assert_eq!(proprietary.manufacturer, b"UBX");
        assert_eq!(proprietary.payload, payload);
    }

    for (payload, expected_payload) in [
        (
            "PUBX,01,075142.00,467125.245,E,5236949.763,N,498.235,G3,2.1,1.9,0.005,85.63,0.00,,0.78,0.90,0.52,12,0,0",
            "01,075142.00,467125.245,E,5236949.763,N,498.235,G3,2.1,1.9,0.005,85.63,0.00,,0.78,0.90,0.52,12,0,0",
        ),
        ("PUBX,41,1,0007,0003,19200,0", "41,1,0007,0003,19200,0"),
        ("PUBX,99,anything,goes", "99,anything,goes"),
    ] {
        let frame = build(payload);
        let message = decode_nmea(&frame)?;
        let NmeaMessage::Proprietary(proprietary) = message else {
            return Err(format!("expected generic proprietary for {payload}"));
        };
        assert_eq!(proprietary.raw, frame.as_slice());
        assert_eq!(proprietary.address, b"PUBX");
        assert_eq!(proprietary.manufacturer, b"UBX");
        assert_eq!(proprietary.payload, expected_payload.as_bytes());
    }

    let no_fields = build("PUBX");
    let message = decode_nmea(&no_fields)?;
    let NmeaMessage::Proprietary(proprietary) = message else {
        return Err("expected generic proprietary for empty PUBX".to_string());
    };
    assert_eq!(proprietary.payload, b"");
    Ok(())
}

#[test]
fn gsv_lenient_parses_the_maximum_layout_and_ignores_trailing_fields() -> TestResult {
    let lenient = ParserConfig::new().with_field_policy(FieldPolicy::Lenient);
    let cases: [(&str, Option<u8>, bool); 5] = [
        (
            "GPGSV,1,1,04,01,40,083,46,02,17,308,41,03,10,100,30,04,20,200,40,1",
            Some(1),
            false,
        ),
        (
            "GPGSV,1,1,04,01,40,083,46,02,17,308,41,03,10,100,30,04,20,200,40,",
            None,
            false,
        ),
        (
            "GPGSV,1,1,04,01,40,083,46,02,17,308,41,03,10,100,30,04,20,200,40,1,X",
            Some(1),
            true,
        ),
        (
            "GPGSV,1,1,04,01,40,083,46,02,17,308,41,03,10,100,30,04,20,200,40,1,",
            Some(1),
            true,
        ),
        (
            "GPGSV,1,1,05,01,40,083,46,02,17,308,41,03,10,100,30,04,20,200,40,05,30,300,50,1",
            Some(5),
            true,
        ),
    ];
    for (payload, expected_signal, strict_extra) in cases {
        let frame = build(payload);
        if strict_extra {
            assert_eq!(
                decode_nmea_frame(&frame).err(),
                Some(Error::ExtraField {
                    protocol: Protocol::Nmea,
                    field: 21,
                }),
                "payload {payload}"
            );
        } else {
            let message = decode_nmea(&frame)?;
            let NmeaMessage::Gsv(gsv) = message else {
                return Err(format!("expected strict GSV for {payload}"));
            };
            assert_eq!(gsv.signal_id, expected_signal, "payload {payload}");
        }
        let message = decode_nmea_with_config(&frame, &lenient)
            .map_err(|error| format!("{payload}: {error:?}"))?;
        let NmeaMessage::Gsv(gsv) = message else {
            return Err(format!("expected lenient GSV for {payload}"));
        };
        assert_eq!(gsv.signal_id, expected_signal, "payload {payload}");
        assert_eq!(
            gsv.satellites.iter().flatten().count(),
            4,
            "payload {payload}"
        );
        assert_eq!(gsv.raw, frame.as_slice(), "payload {payload}");
    }

    let incomplete = build("GPGSV,1,1,01,01,40,083");
    let expected = Some(Error::MissingField {
        protocol: Protocol::Nmea,
        field: 7,
    });
    assert_eq!(decode_nmea_frame(&incomplete).err(), expected);
    assert_eq!(
        decode_nmea_with_config(&incomplete, &lenient).err(),
        expected
    );
    Ok(())
}

#[test]
fn dtm_offsets_accept_plain_finite_decimal_values() -> TestResult {
    let frame = build("GPDTM,W84,,99999.9,N,99999.9,E,-999999.9,W84");
    let message = decode_nmea(&frame)?;
    let NmeaMessage::Dtm(dtm) = message else {
        return Err("expected DTM".to_string());
    };
    assert_eq!(
        dtm.latitude_offset_min.map(|value| near(value, 99_999.9)),
        Some(true)
    );
    assert_eq!(
        dtm.longitude_offset_min.map(|value| near(value, 99_999.9)),
        Some(true)
    );
    assert_eq!(
        dtm.altitude_offset_m.map(|value| near(value, -999_999.9)),
        Some(true)
    );

    let exponent = build("GPDTM,W84,,1e3,N,2.5,E,0.0,W84");
    assert_eq!(
        decode_nmea_frame(&exponent).err(),
        Some(Error::MalformedField {
            protocol: Protocol::Nmea,
            field: 3,
        })
    );
    Ok(())
}

#[test]
fn module_level_decoders_report_truncated_empty_input() {
    let truncated_nmea = Error::Truncated {
        protocol: Protocol::Nmea,
        needed: 1,
        available: 0,
    };
    assert_eq!(decode_nmea_frame(&[]).err(), Some(truncated_nmea));
    assert_eq!(decode_str("").err(), Some(truncated_nmea));
    assert_eq!(
        decode_str_with_config("", &ParserConfig::default()).err(),
        Some(truncated_nmea)
    );
    assert_eq!(
        gnss_parser::ubx::decode_frame(&[]).err(),
        Some(Error::Truncated {
            protocol: Protocol::Ubx,
            needed: 8,
            available: 0,
        })
    );
    assert_eq!(
        gnss_parser::rtcm::decode_frame(&[]).err(),
        Some(Error::Truncated {
            protocol: Protocol::Rtcm,
            needed: 8,
            available: 0,
        })
    );
    assert_eq!(
        decode_frame(&[0x00]).err(),
        Some(Error::UnknownProtocol { offset: 0 })
    );
}

#[test]
fn pubx00_preserves_signed_values_and_nonzero_reserved_fields() -> TestResult {
    let mut fields = pubx_with(&PUBX_00_FIELDS, 3, "S");
    fields = pubx_with(&fields, 5, "W");
    fields = pubx_with(&fields, 6, "-12.5");
    fields = pubx_with(&fields, 12, "-0.25");
    fields = pubx_with(&fields, 18, "7");
    fields = pubx_with(&fields, 19, "3");
    let frame = pubx_frame(&fields);
    let message = decode_nmea(&frame)?;
    let NmeaMessage::Pubx(PubxMessage::Position(position)) = message else {
        return Err("expected PUBX,00".to_string());
    };
    assert_eq!(
        position
            .latitude
            .map(|value| near(value.degrees(), -47.285_220_166_666_67)),
        Some(true)
    );
    assert_eq!(
        position
            .longitude
            .map(|value| near(value.degrees(), -8.565_253_116_666_667)),
        Some(true)
    );
    assert_eq!(
        position.altitude_m.map(|value| near(value, -12.5)),
        Some(true)
    );
    assert_eq!(
        position
            .vertical_velocity_mps
            .map(|value| near(value, -0.25)),
        Some(true)
    );
    assert_eq!(position.reserved, Some(7));
    assert_eq!(position.dead_reckoning_used, Some(3));
    Ok(())
}

#[test]
fn pubx03_max_255_satellites_requires_a_raised_nmea_limit() -> TestResult {
    let mut payload = String::from("PUBX,03,255");
    for id in 0u16..255 {
        payload.push_str(&format!(",{id},U,,,0,0"));
    }
    let frame = build(&payload);
    assert_eq!(
        decode_nmea_frame(&frame).err(),
        Some(Error::LimitExceeded {
            limit: LimitKind::MaxNmeaBytes,
            value: frame.len(),
            maximum: 256,
        })
    );

    let limits = Limits::default()
        .with_max_nmea_bytes(4_096)
        .map_err(|error| format!("{error:?}"))?;
    let config = ParserConfig::new().with_limits(limits);
    let message = decode_nmea_with_config(&frame, &config).map_err(|error| format!("{error:?}"))?;
    let NmeaMessage::Pubx(PubxMessage::SatelliteStatus(status)) = message else {
        return Err("expected PUBX,03".to_string());
    };
    assert_eq!(status.satellite_count, 255);
    assert_eq!(status.satellites().len(), 255);
    assert_eq!(status.satellites().count(), 255);
    assert_eq!(status.satellite(0).map(|item| item.satellite_id), Some(0));
    assert_eq!(
        status.satellite(254).map(|item| item.satellite_id),
        Some(254)
    );
    assert_eq!(status.satellite(255), None);
    assert_eq!(status.raw, frame.as_slice());
    Ok(())
}
