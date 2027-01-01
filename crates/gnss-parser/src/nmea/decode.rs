//! NMEA sentence decoding.
//!
//! Each typed decoder reads fields in wire order, validates grammar and value
//! ranges, and enforces the configured [`FieldPolicy`]. Optional trailing
//! revision fields are accepted when present and left as `None` when absent.

use crate::config::FieldPolicy;
use crate::error::Error;
use crate::nmea::fields::{
    Fields, Reader, exact, extra_field, invalid_datetime, malformed, missing_field, out_of_range,
    parse_date_ddmmyy, parse_f64, parse_fixed_digits, parse_i8_in_range, parse_latitude,
    parse_longitude, parse_optional_course_deg, parse_optional_f64, parse_optional_hex_u8,
    parse_optional_non_negative_f64, parse_optional_time, parse_optional_u8_bounded,
    parse_optional_u16_bounded, parse_u8_bounded, parse_u8_range, parse_u16_bounded,
};
use crate::nmea::sentence::{
    Dtm, FixQuality, FixStatus, Gbs, Gga, Gll, Gns, GnsModes, GnsNavStatus, Grs, GrsMode, Gsa,
    GsaFixMode, GsaSelectionMode, Gst, Gsv, GsvSatellite, ModeIndicator, NmeaMessage, Rmc,
    RmcNavStatus, TalkerId, Txt, UnknownSentence, Vtg, Zda,
};
use crate::time::UtcDate;

/// One knot in meters per second: 1852 meters per hour divided by 3600.
const METRES_PER_KNOT: f64 = 1852.0 / 3600.0;

/// Converts a speed from knots to meters per second.
fn knots_to_mps(knots: f64) -> f64 {
    knots * METRES_PER_KNOT
}

fn mode_indicator_from_byte(byte: u8) -> ModeIndicator {
    match byte {
        b'A' => ModeIndicator::Autonomous,
        b'D' => ModeIndicator::Differential,
        b'E' => ModeIndicator::Estimated,
        b'F' => ModeIndicator::RtkFloat,
        b'M' => ModeIndicator::Manual,
        b'N' => ModeIndicator::NotValid,
        b'P' => ModeIndicator::Precise,
        b'R' => ModeIndicator::RtkInteger,
        b'S' => ModeIndicator::Simulator,
        other => ModeIndicator::Other(other),
    }
}

fn single_byte(field: &[u8], index: usize) -> Result<u8, Error> {
    match field {
        [byte] => Ok(*byte),
        _ => Err(malformed(index)),
    }
}

fn upper_letter(field: &[u8], index: usize) -> Result<u8, Error> {
    let byte = single_byte(field, index)?;
    if byte.is_ascii_uppercase() {
        Ok(byte)
    } else {
        Err(malformed(index))
    }
}

fn digit_byte(field: &[u8], index: usize) -> Result<u8, Error> {
    let byte = single_byte(field, index)?;
    match byte {
        b'0'..=b'9' => Ok(byte.saturating_sub(b'0')),
        _ => Err(malformed(index)),
    }
}

fn parse_fix_quality(field: &[u8], index: usize) -> Result<FixQuality, Error> {
    let value = digit_byte(field, index)?;
    Ok(match value {
        0 => FixQuality::NoFix,
        1 => FixQuality::Gps,
        2 => FixQuality::Differential,
        3 => FixQuality::Pps,
        4 => FixQuality::Rtk,
        5 => FixQuality::FloatRtk,
        6 => FixQuality::Estimated,
        7 => FixQuality::Manual,
        8 => FixQuality::Simulation,
        other => FixQuality::Other(other),
    })
}

fn parse_fix_status(field: &[u8], index: usize) -> Result<FixStatus, Error> {
    let byte = upper_letter(field, index)?;
    Ok(match byte {
        b'A' => FixStatus::Valid,
        b'V' => FixStatus::Invalid,
        other => FixStatus::Other(other),
    })
}

fn parse_mode_indicator(field: &[u8], index: usize) -> Result<ModeIndicator, Error> {
    let byte = upper_letter(field, index)?;
    Ok(mode_indicator_from_byte(byte))
}

fn parse_optional_mode_indicator(
    field: &[u8],
    index: usize,
) -> Result<Option<ModeIndicator>, Error> {
    if field.is_empty() {
        return Ok(None);
    }
    parse_mode_indicator(field, index).map(Some)
}

fn parse_optional_rmc_nav_status(
    field: &[u8],
    index: usize,
) -> Result<Option<RmcNavStatus>, Error> {
    if field.is_empty() {
        return Ok(None);
    }
    let byte = upper_letter(field, index)?;
    let status = match byte {
        b'A' => RmcNavStatus::Autonomous,
        b'D' => RmcNavStatus::Differential,
        b'E' => RmcNavStatus::Estimated,
        b'M' => RmcNavStatus::Manual,
        b'N' => RmcNavStatus::NotValid,
        b'S' => RmcNavStatus::Simulator,
        b'V' => RmcNavStatus::Valid,
        other => RmcNavStatus::Other(other),
    };
    Ok(Some(status))
}

fn parse_optional_gns_nav_status(
    field: &[u8],
    index: usize,
) -> Result<Option<GnsNavStatus>, Error> {
    if field.is_empty() {
        return Ok(None);
    }
    let byte = upper_letter(field, index)?;
    let status = match byte {
        b'S' => GnsNavStatus::Safe,
        b'C' => GnsNavStatus::Caution,
        b'U' => GnsNavStatus::Unsafe,
        b'V' => GnsNavStatus::NotValid,
        other => GnsNavStatus::Other(other),
    };
    Ok(Some(status))
}

fn parse_gsa_selection_mode(field: &[u8], index: usize) -> Result<GsaSelectionMode, Error> {
    let byte = upper_letter(field, index)?;
    Ok(match byte {
        b'A' => GsaSelectionMode::Automatic,
        b'M' => GsaSelectionMode::Manual,
        other => GsaSelectionMode::Other(other),
    })
}

fn parse_gsa_fix_mode(field: &[u8], index: usize) -> Result<GsaFixMode, Error> {
    let value = digit_byte(field, index)?;
    Ok(match value {
        1 => GsaFixMode::NoFix,
        2 => GsaFixMode::TwoD,
        3 => GsaFixMode::ThreeD,
        other => GsaFixMode::Other(other),
    })
}

fn parse_grs_mode(field: &[u8], index: usize) -> Result<GrsMode, Error> {
    let value = digit_byte(field, index)?;
    Ok(match value {
        0 => GrsMode::UsedInGga,
        1 => GrsMode::CalculatedAfterGga,
        other => GrsMode::Other(other),
    })
}

fn parse_gns_modes(field: &[u8], index: usize) -> Result<GnsModes, Error> {
    if field.is_empty() || field.len() > 4 {
        return Err(malformed(index));
    }
    let mut modes = [ModeIndicator::Other(0); 4];
    for (slot, &byte) in field.iter().enumerate() {
        if !byte.is_ascii_uppercase() {
            return Err(malformed(index));
        }
        if let Some(position) = modes.get_mut(slot) {
            *position = mode_indicator_from_byte(byte);
        }
    }
    let len = u8::try_from(field.len()).map_err(|_| malformed(index))?;
    Ok(GnsModes::new(modes, len))
}

fn expect_no_extra(reader: &Reader<'_>, policy: FieldPolicy) -> Result<(), Error> {
    if policy == FieldPolicy::Strict && reader.remaining_count() > 0 {
        return Err(extra_field(reader.next_index()));
    }
    Ok(())
}

fn validate_metre_unit(field: &[u8], index: usize, value_present: bool) -> Result<(), Error> {
    if field.is_empty() {
        if value_present {
            return Err(malformed(index));
        }
        return Ok(());
    }
    if exact(field, b"M") {
        Ok(())
    } else {
        Err(malformed(index))
    }
}

fn expect_unit(field: &[u8], index: usize, expected: u8) -> Result<(), Error> {
    if field.len() == 1 && field.first() == Some(&expected) {
        Ok(())
    } else {
        Err(malformed(index))
    }
}

fn parse_magnetic_variation(
    value: &[u8],
    value_index: usize,
    hemisphere: &[u8],
    hemisphere_index: usize,
) -> Result<Option<f64>, Error> {
    if value.is_empty() && hemisphere.is_empty() {
        return Ok(None);
    }
    if value.is_empty() || hemisphere.is_empty() {
        return Err(malformed(hemisphere_index));
    }
    let magnitude = parse_f64(value, value_index)?;
    if !(0.0..=180.0).contains(&magnitude) {
        return Err(out_of_range(value_index));
    }
    let is_west = match hemisphere.first() {
        Some(&b'E') => false,
        Some(&b'W') => true,
        _ => return Err(malformed(hemisphere_index)),
    };
    Ok(Some(if is_west { -magnitude } else { magnitude }))
}

fn parse_offset_minutes(
    value: &[u8],
    value_index: usize,
    hemisphere: &[u8],
    hemisphere_index: usize,
    positive: u8,
    negative: u8,
) -> Result<Option<f64>, Error> {
    if value.is_empty() && hemisphere.is_empty() {
        return Ok(None);
    }
    if value.is_empty() || hemisphere.is_empty() {
        return Err(malformed(hemisphere_index));
    }
    let magnitude = parse_f64(value, value_index)?;
    if magnitude < 0.0 {
        return Err(out_of_range(value_index));
    }
    let is_negative = match hemisphere.first() {
        Some(&byte) if byte == positive => false,
        Some(&byte) if byte == negative => true,
        _ => return Err(malformed(hemisphere_index)),
    };
    Ok(Some(if is_negative { -magnitude } else { magnitude }))
}

/// Dispatches a standard sentence by formatter.
///
/// `payload` is the raw field text after the first comma (empty when the
/// sentence has no comma). An unrecognized formatter becomes an
/// [`UnknownSentence`] rather than an error.
pub(crate) fn decode_standard<'a>(
    raw: &'a [u8],
    fields: Fields<'a>,
    talker: TalkerId,
    formatter: &'a [u8],
    payload: &'a [u8],
    policy: FieldPolicy,
) -> Result<NmeaMessage<'a>, Error> {
    if exact(formatter, b"GGA") {
        return decode_gga(raw, fields, talker, policy);
    }
    if exact(formatter, b"RMC") {
        return decode_rmc(raw, fields, talker, policy);
    }
    if exact(formatter, b"GSA") {
        return decode_gsa(raw, fields, talker, policy);
    }
    if exact(formatter, b"GSV") {
        return decode_gsv(raw, fields, talker, policy);
    }
    if exact(formatter, b"GLL") {
        return decode_gll(raw, fields, talker, policy);
    }
    if exact(formatter, b"VTG") {
        return decode_vtg(raw, fields, talker, policy);
    }
    if exact(formatter, b"ZDA") {
        return decode_zda(raw, fields, talker, policy);
    }
    if exact(formatter, b"GNS") {
        return decode_gns(raw, fields, talker, policy);
    }
    if exact(formatter, b"GST") {
        return decode_gst(raw, fields, talker, policy);
    }
    if exact(formatter, b"GBS") {
        return decode_gbs(raw, fields, talker, policy);
    }
    if exact(formatter, b"GRS") {
        return decode_grs(raw, fields, talker, policy);
    }
    if exact(formatter, b"DTM") {
        return decode_dtm(raw, fields, talker, policy);
    }
    if exact(formatter, b"TXT") {
        return decode_txt(raw, fields, talker, policy);
    }
    Ok(NmeaMessage::Unknown(UnknownSentence {
        raw,
        talker,
        formatter,
        payload,
    }))
}

fn decode_gga<'a>(
    raw: &'a [u8],
    fields: Fields<'a>,
    talker: TalkerId,
    policy: FieldPolicy,
) -> Result<NmeaMessage<'a>, Error> {
    let mut reader = Reader::new(fields);
    let (time_field, time_index) = reader.required()?;
    let time = parse_optional_time(time_field, time_index)?;
    let (lat_field, lat_index) = reader.required()?;
    let (ns_field, ns_index) = reader.required()?;
    let latitude = parse_latitude(lat_field, lat_index, ns_field, ns_index)?;
    let (lon_field, lon_index) = reader.required()?;
    let (ew_field, ew_index) = reader.required()?;
    let longitude = parse_longitude(lon_field, lon_index, ew_field, ew_index)?;
    let (quality_field, quality_index) = reader.required()?;
    let fix_quality = parse_fix_quality(quality_field, quality_index)?;
    let (sats_field, sats_index) = reader.required()?;
    let satellites_used = parse_optional_u8_bounded(sats_field, sats_index, 99)?;
    let (hdop_field, hdop_index) = reader.required()?;
    let hdop = parse_optional_non_negative_f64(hdop_field, hdop_index)?;
    let (altitude_field, altitude_index) = reader.required()?;
    let altitude_m = parse_optional_f64(altitude_field, altitude_index)?;
    let (altitude_unit_field, altitude_unit_index) = reader.required()?;
    validate_metre_unit(
        altitude_unit_field,
        altitude_unit_index,
        altitude_m.is_some(),
    )?;
    let (separation_field, separation_index) = reader.required()?;
    let geoid_separation_m = parse_optional_f64(separation_field, separation_index)?;
    let (separation_unit_field, separation_unit_index) = reader.required()?;
    validate_metre_unit(
        separation_unit_field,
        separation_unit_index,
        geoid_separation_m.is_some(),
    )?;
    let (age_of_differential_s, differential_station_id) = match reader.next() {
        None => (None, None),
        Some((age_field, age_index)) => {
            let age = parse_optional_non_negative_f64(age_field, age_index)?;
            let station = match reader.next() {
                None => None,
                Some((station_field, station_index)) => {
                    parse_optional_u16_bounded(station_field, station_index, 4095)?
                }
            };
            (age, station)
        }
    };
    expect_no_extra(&reader, policy)?;
    if fix_quality != FixQuality::NoFix {
        if latitude.is_none() {
            return Err(malformed(lat_index));
        }
        if longitude.is_none() {
            return Err(malformed(lon_index));
        }
    }
    Ok(NmeaMessage::Gga(Gga {
        raw,
        talker,
        time,
        latitude,
        longitude,
        fix_quality,
        satellites_used,
        hdop,
        altitude_m,
        geoid_separation_m,
        age_of_differential_s,
        differential_station_id,
    }))
}

fn decode_rmc<'a>(
    raw: &'a [u8],
    fields: Fields<'a>,
    talker: TalkerId,
    policy: FieldPolicy,
) -> Result<NmeaMessage<'a>, Error> {
    let mut reader = Reader::new(fields);
    let (time_field, time_index) = reader.required()?;
    let time = parse_optional_time(time_field, time_index)?;
    let (status_field, status_index) = reader.required()?;
    let status = parse_fix_status(status_field, status_index)?;
    let (lat_field, lat_index) = reader.required()?;
    let (ns_field, ns_index) = reader.required()?;
    let latitude = parse_latitude(lat_field, lat_index, ns_field, ns_index)?;
    let (lon_field, lon_index) = reader.required()?;
    let (ew_field, ew_index) = reader.required()?;
    let longitude = parse_longitude(lon_field, lon_index, ew_field, ew_index)?;
    let (speed_field, speed_index) = reader.required()?;
    let speed_over_ground_knots = parse_optional_non_negative_f64(speed_field, speed_index)?;
    let speed_over_ground_mps = speed_over_ground_knots.map(knots_to_mps);
    let (course_field, course_index) = reader.required()?;
    let course_over_ground_deg = parse_optional_course_deg(course_field, course_index)?;
    let (date_field, date_index) = reader.required()?;
    let date = if date_field.is_empty() {
        None
    } else {
        Some(parse_date_ddmmyy(date_field, date_index)?)
    };
    let (variation_field, variation_index) = reader.required()?;
    let (variation_unit_field, variation_unit_index) = reader.required()?;
    let magnetic_variation_deg = parse_magnetic_variation(
        variation_field,
        variation_index,
        variation_unit_field,
        variation_unit_index,
    )?;
    let (mode_indicator, nav_status) = match reader.next() {
        None => (None, None),
        Some((mode_field, mode_index)) => {
            let mode = parse_optional_mode_indicator(mode_field, mode_index)?;
            let nav = match reader.next() {
                None => None,
                Some((nav_field, nav_index)) => {
                    parse_optional_rmc_nav_status(nav_field, nav_index)?
                }
            };
            (mode, nav)
        }
    };
    expect_no_extra(&reader, policy)?;
    if status != FixStatus::Invalid {
        if latitude.is_none() {
            return Err(malformed(lat_index));
        }
        if longitude.is_none() {
            return Err(malformed(lon_index));
        }
    }
    Ok(NmeaMessage::Rmc(Rmc {
        raw,
        talker,
        time,
        status,
        latitude,
        longitude,
        speed_over_ground_knots,
        speed_over_ground_mps,
        course_over_ground_deg,
        date,
        magnetic_variation_deg,
        mode_indicator,
        nav_status,
    }))
}

fn decode_gsa<'a>(
    raw: &'a [u8],
    fields: Fields<'a>,
    talker: TalkerId,
    policy: FieldPolicy,
) -> Result<NmeaMessage<'a>, Error> {
    let mut reader = Reader::new(fields);
    let (selection_field, selection_index) = reader.required()?;
    let selection_mode = parse_gsa_selection_mode(selection_field, selection_index)?;
    let (mode_field, mode_index) = reader.required()?;
    let fix_mode = parse_gsa_fix_mode(mode_field, mode_index)?;
    let mut satellite_ids = [None; 12];
    for slot in satellite_ids.iter_mut() {
        let (field, index) = reader.required()?;
        *slot = parse_optional_u8_bounded(field, index, 99)?;
    }
    let (pdop_field, pdop_index) = reader.required()?;
    let pdop = parse_optional_non_negative_f64(pdop_field, pdop_index)?;
    let (hdop_field, hdop_index) = reader.required()?;
    let hdop = parse_optional_non_negative_f64(hdop_field, hdop_index)?;
    let (vdop_field, vdop_index) = reader.required()?;
    let vdop = parse_optional_non_negative_f64(vdop_field, vdop_index)?;
    let system_id = match reader.next() {
        None => None,
        Some((field, index)) => parse_optional_hex_u8(field, index)?,
    };
    expect_no_extra(&reader, policy)?;
    Ok(NmeaMessage::Gsa(Gsa {
        raw,
        talker,
        selection_mode,
        fix_mode,
        satellite_ids,
        pdop,
        hdop,
        vdop,
        system_id,
    }))
}

fn decode_gsv<'a>(
    raw: &'a [u8],
    fields: Fields<'a>,
    talker: TalkerId,
    policy: FieldPolicy,
) -> Result<NmeaMessage<'a>, Error> {
    let mut reader = Reader::new(fields);
    let (total_field, total_index) = reader.required()?;
    let total_messages = parse_u8_range(total_field, total_index, 1, 9)?;
    let (number_field, number_index) = reader.required()?;
    let message_number = parse_u8_range(number_field, number_index, 1, 9)?;
    if message_number > total_messages {
        return Err(out_of_range(number_index));
    }
    let (view_field, view_index) = reader.required()?;
    let satellites_in_view = parse_u8_bounded(view_field, view_index, 99)?;
    let remaining = reader.remaining_count();
    if policy == FieldPolicy::Strict && remaining > 17 {
        return Err(extra_field(reader.next_index().saturating_add(17)));
    }
    // Strict parses exactly the inferred layout. Lenient parses the documented
    // maximum window of four satellite blocks plus an optional signal ID and
    // ignores fields beyond it; an incomplete remainder inside the window is
    // still a missing field under both policies.
    let window = remaining.min(17);
    let groups = window.checked_div(4).unwrap_or(0);
    let remainder = window.checked_rem(4).unwrap_or(0);
    if remainder == 2 || remainder == 3 {
        return Err(missing_field(reader.next_index().saturating_add(window)));
    }
    let mut satellites = [None; 4];
    for slot in satellites.iter_mut().take(groups) {
        let (prn_field, prn_index) = reader.required()?;
        let (elevation_field, elevation_index) = reader.required()?;
        let (azimuth_field, azimuth_index) = reader.required()?;
        let (snr_field, snr_index) = reader.required()?;
        let all_empty = prn_field.is_empty()
            && elevation_field.is_empty()
            && azimuth_field.is_empty()
            && snr_field.is_empty();
        if all_empty {
            continue;
        }
        if prn_field.is_empty() {
            return Err(malformed(prn_index));
        }
        let prn = parse_u8_bounded(prn_field, prn_index, 99)?;
        let elevation_deg = if elevation_field.is_empty() {
            None
        } else {
            Some(parse_i8_in_range(
                elevation_field,
                elevation_index,
                -90,
                90,
            )?)
        };
        let azimuth_deg = if azimuth_field.is_empty() {
            None
        } else {
            Some(parse_u16_bounded(azimuth_field, azimuth_index, 359)?)
        };
        let snr_db_hz = if snr_field.is_empty() {
            None
        } else {
            Some(parse_u8_bounded(snr_field, snr_index, 99)?)
        };
        *slot = Some(GsvSatellite {
            prn,
            elevation_deg,
            azimuth_deg,
            snr_db_hz,
        });
    }
    let signal_id = if remainder == 1 {
        let (signal_field, signal_index) = reader.required()?;
        parse_optional_hex_u8(signal_field, signal_index)?
    } else {
        None
    };
    expect_no_extra(&reader, policy)?;
    Ok(NmeaMessage::Gsv(Gsv {
        raw,
        talker,
        total_messages,
        message_number,
        satellites_in_view,
        satellites,
        signal_id,
    }))
}

fn decode_gll<'a>(
    raw: &'a [u8],
    fields: Fields<'a>,
    talker: TalkerId,
    policy: FieldPolicy,
) -> Result<NmeaMessage<'a>, Error> {
    let mut reader = Reader::new(fields);
    let (lat_field, lat_index) = reader.required()?;
    let (ns_field, ns_index) = reader.required()?;
    let latitude = parse_latitude(lat_field, lat_index, ns_field, ns_index)?;
    let (lon_field, lon_index) = reader.required()?;
    let (ew_field, ew_index) = reader.required()?;
    let longitude = parse_longitude(lon_field, lon_index, ew_field, ew_index)?;
    let (time_field, time_index) = reader.required()?;
    let time = parse_optional_time(time_field, time_index)?;
    let (status_field, status_index) = reader.required()?;
    let status = parse_fix_status(status_field, status_index)?;
    let mode_indicator = match reader.next() {
        None => None,
        Some((field, index)) => parse_optional_mode_indicator(field, index)?,
    };
    expect_no_extra(&reader, policy)?;
    if status != FixStatus::Invalid {
        if latitude.is_none() {
            return Err(malformed(lat_index));
        }
        if longitude.is_none() {
            return Err(malformed(lon_index));
        }
    }
    Ok(NmeaMessage::Gll(Gll {
        raw,
        talker,
        latitude,
        longitude,
        time,
        status,
        mode_indicator,
    }))
}

fn decode_vtg<'a>(
    raw: &'a [u8],
    fields: Fields<'a>,
    talker: TalkerId,
    policy: FieldPolicy,
) -> Result<NmeaMessage<'a>, Error> {
    let mut reader = Reader::new(fields);
    let (course_true_field, course_true_index) = reader.required()?;
    let course_true_deg = parse_optional_course_deg(course_true_field, course_true_index)?;
    let (true_unit_field, true_unit_index) = reader.required()?;
    expect_unit(true_unit_field, true_unit_index, b'T')?;
    let (course_magnetic_field, course_magnetic_index) = reader.required()?;
    let course_magnetic_deg =
        parse_optional_course_deg(course_magnetic_field, course_magnetic_index)?;
    let (magnetic_unit_field, magnetic_unit_index) = reader.required()?;
    expect_unit(magnetic_unit_field, magnetic_unit_index, b'M')?;
    let (knots_field, knots_index) = reader.required()?;
    let speed_knots = parse_optional_non_negative_f64(knots_field, knots_index)?;
    let (knots_unit_field, knots_unit_index) = reader.required()?;
    expect_unit(knots_unit_field, knots_unit_index, b'N')?;
    let (kmh_field, kmh_index) = reader.required()?;
    let speed_kmh = parse_optional_non_negative_f64(kmh_field, kmh_index)?;
    let (kmh_unit_field, kmh_unit_index) = reader.required()?;
    expect_unit(kmh_unit_field, kmh_unit_index, b'K')?;
    let speed_mps = speed_kmh
        .map(|value| value / 3.6)
        .or_else(|| speed_knots.map(knots_to_mps));
    let mode_indicator = match reader.next() {
        None => None,
        Some((field, index)) => parse_optional_mode_indicator(field, index)?,
    };
    expect_no_extra(&reader, policy)?;
    Ok(NmeaMessage::Vtg(Vtg {
        raw,
        talker,
        course_true_deg,
        course_magnetic_deg,
        speed_knots,
        speed_kmh,
        speed_mps,
        mode_indicator,
    }))
}

fn decode_zda<'a>(
    raw: &'a [u8],
    fields: Fields<'a>,
    talker: TalkerId,
    policy: FieldPolicy,
) -> Result<NmeaMessage<'a>, Error> {
    let mut reader = Reader::new(fields);
    let (time_field, time_index) = reader.required()?;
    let time = parse_optional_time(time_field, time_index)?;
    let (day_field, day_index) = reader.required()?;
    let day_value = parse_fixed_digits(day_field, day_index, 2)?;
    let (month_field, month_index) = reader.required()?;
    let month_value = parse_fixed_digits(month_field, month_index, 2)?;
    let (year_field, year_index) = reader.required()?;
    let year_value = parse_fixed_digits(year_field, year_index, 4)?;
    if !(1..=31).contains(&day_value) {
        return Err(invalid_datetime(day_index));
    }
    if !(1..=12).contains(&month_value) {
        return Err(invalid_datetime(month_index));
    }
    if !(1..=9999).contains(&year_value) {
        return Err(invalid_datetime(year_index));
    }
    let day = u8::try_from(day_value).map_err(|_| invalid_datetime(day_index))?;
    let month = u8::try_from(month_value).map_err(|_| invalid_datetime(month_index))?;
    let year = u16::try_from(year_value).map_err(|_| invalid_datetime(year_index))?;
    let date = UtcDate::new(year, month, day).map_err(|_| invalid_datetime(day_index))?;
    let local_zone_hours = match reader.next() {
        None => None,
        Some((field, index)) => {
            if field.is_empty() {
                None
            } else {
                Some(parse_i8_in_range(field, index, -13, 13)?)
            }
        }
    };
    let local_zone_minutes = match reader.next() {
        None => None,
        Some((field, index)) => parse_optional_u8_bounded(field, index, 59)?,
    };
    expect_no_extra(&reader, policy)?;
    Ok(NmeaMessage::Zda(Zda {
        raw,
        talker,
        time,
        date,
        local_zone_hours,
        local_zone_minutes,
    }))
}

fn decode_gns<'a>(
    raw: &'a [u8],
    fields: Fields<'a>,
    talker: TalkerId,
    policy: FieldPolicy,
) -> Result<NmeaMessage<'a>, Error> {
    let mut reader = Reader::new(fields);
    let (time_field, time_index) = reader.required()?;
    let time = parse_optional_time(time_field, time_index)?;
    let (lat_field, lat_index) = reader.required()?;
    let (ns_field, ns_index) = reader.required()?;
    let latitude = parse_latitude(lat_field, lat_index, ns_field, ns_index)?;
    let (lon_field, lon_index) = reader.required()?;
    let (ew_field, ew_index) = reader.required()?;
    let longitude = parse_longitude(lon_field, lon_index, ew_field, ew_index)?;
    let (mode_field, mode_index) = reader.required()?;
    let mode = parse_gns_modes(mode_field, mode_index)?;
    let (sats_field, sats_index) = reader.required()?;
    let satellites_used = parse_optional_u8_bounded(sats_field, sats_index, 99)?;
    let (hdop_field, hdop_index) = reader.required()?;
    let hdop = parse_optional_non_negative_f64(hdop_field, hdop_index)?;
    let altitude_m = match reader.next() {
        None => None,
        Some((field, index)) => parse_optional_f64(field, index)?,
    };
    let geoid_separation_m = match reader.next() {
        None => None,
        Some((field, index)) => parse_optional_f64(field, index)?,
    };
    let age_of_differential_s = match reader.next() {
        None => None,
        Some((field, index)) => parse_optional_non_negative_f64(field, index)?,
    };
    let differential_station_id = match reader.next() {
        None => None,
        Some((field, index)) => parse_optional_u16_bounded(field, index, 4095)?,
    };
    let nav_status = match reader.next() {
        None => None,
        Some((field, index)) => parse_optional_gns_nav_status(field, index)?,
    };
    expect_no_extra(&reader, policy)?;
    if mode.as_slice().first().copied() != Some(ModeIndicator::NotValid) {
        if latitude.is_none() {
            return Err(malformed(lat_index));
        }
        if longitude.is_none() {
            return Err(malformed(lon_index));
        }
    }
    Ok(NmeaMessage::Gns(Gns {
        raw,
        talker,
        time,
        latitude,
        longitude,
        mode,
        satellites_used,
        hdop,
        altitude_m,
        geoid_separation_m,
        age_of_differential_s,
        differential_station_id,
        nav_status,
    }))
}

fn decode_gst<'a>(
    raw: &'a [u8],
    fields: Fields<'a>,
    talker: TalkerId,
    policy: FieldPolicy,
) -> Result<NmeaMessage<'a>, Error> {
    let mut reader = Reader::new(fields);
    let (time_field, time_index) = reader.required()?;
    let time = parse_optional_time(time_field, time_index)?;
    let (rms_field, rms_index) = reader.required()?;
    let rms_range_input_stddev_m = parse_optional_non_negative_f64(rms_field, rms_index)?;
    let (major_field, major_index) = reader.required()?;
    let semi_major_stddev_m = parse_optional_non_negative_f64(major_field, major_index)?;
    let (minor_field, minor_index) = reader.required()?;
    let semi_minor_stddev_m = parse_optional_non_negative_f64(minor_field, minor_index)?;
    let (orientation_field, orientation_index) = reader.required()?;
    let orientation_deg = parse_optional_course_deg(orientation_field, orientation_index)?;
    let (lat_error_field, lat_error_index) = reader.required()?;
    let latitude_error_stddev_m =
        parse_optional_non_negative_f64(lat_error_field, lat_error_index)?;
    let (lon_error_field, lon_error_index) = reader.required()?;
    let longitude_error_stddev_m =
        parse_optional_non_negative_f64(lon_error_field, lon_error_index)?;
    let (alt_error_field, alt_error_index) = reader.required()?;
    let altitude_error_stddev_m =
        parse_optional_non_negative_f64(alt_error_field, alt_error_index)?;
    expect_no_extra(&reader, policy)?;
    Ok(NmeaMessage::Gst(Gst {
        raw,
        talker,
        time,
        rms_range_input_stddev_m,
        semi_major_stddev_m,
        semi_minor_stddev_m,
        orientation_deg,
        latitude_error_stddev_m,
        longitude_error_stddev_m,
        altitude_error_stddev_m,
    }))
}

fn decode_gbs<'a>(
    raw: &'a [u8],
    fields: Fields<'a>,
    talker: TalkerId,
    policy: FieldPolicy,
) -> Result<NmeaMessage<'a>, Error> {
    let mut reader = Reader::new(fields);
    let (time_field, time_index) = reader.required()?;
    let time = parse_optional_time(time_field, time_index)?;
    let (lat_error_field, lat_error_index) = reader.required()?;
    let expected_latitude_error_m =
        parse_optional_non_negative_f64(lat_error_field, lat_error_index)?;
    let (lon_error_field, lon_error_index) = reader.required()?;
    let expected_longitude_error_m =
        parse_optional_non_negative_f64(lon_error_field, lon_error_index)?;
    let (alt_error_field, alt_error_index) = reader.required()?;
    let expected_altitude_error_m =
        parse_optional_non_negative_f64(alt_error_field, alt_error_index)?;
    let (failed_field, failed_index) = reader.required()?;
    let failed_satellite_id = parse_optional_u16_bounded(failed_field, failed_index, 138)?;
    let (probability_field, probability_index) = reader.required()?;
    let probability_of_missed_detection =
        match parse_optional_f64(probability_field, probability_index)? {
            None => None,
            Some(value) => {
                if !(0.0..=1.0).contains(&value) {
                    return Err(out_of_range(probability_index));
                }
                Some(value)
            }
        };
    let (bias_field, bias_index) = reader.required()?;
    let bias_estimate_m = parse_optional_f64(bias_field, bias_index)?;
    let (bias_stddev_field, bias_stddev_index) = reader.required()?;
    let bias_stddev_m = parse_optional_non_negative_f64(bias_stddev_field, bias_stddev_index)?;
    let system_id = match reader.next() {
        None => None,
        Some((field, index)) => parse_optional_hex_u8(field, index)?,
    };
    let signal_id = match reader.next() {
        None => None,
        Some((field, index)) => parse_optional_hex_u8(field, index)?,
    };
    expect_no_extra(&reader, policy)?;
    Ok(NmeaMessage::Gbs(Gbs {
        raw,
        talker,
        time,
        expected_latitude_error_m,
        expected_longitude_error_m,
        expected_altitude_error_m,
        failed_satellite_id,
        probability_of_missed_detection,
        bias_estimate_m,
        bias_stddev_m,
        system_id,
        signal_id,
    }))
}

fn decode_grs<'a>(
    raw: &'a [u8],
    fields: Fields<'a>,
    talker: TalkerId,
    policy: FieldPolicy,
) -> Result<NmeaMessage<'a>, Error> {
    let mut reader = Reader::new(fields);
    let (time_field, time_index) = reader.required()?;
    let time = parse_optional_time(time_field, time_index)?;
    let (mode_field, mode_index) = reader.required()?;
    let mode = parse_grs_mode(mode_field, mode_index)?;
    let mut residuals_m = [None; 12];
    let mut residuals_complete = true;
    for slot in residuals_m.iter_mut() {
        match reader.next() {
            Some((field, index)) => {
                *slot = parse_optional_f64(field, index)?;
            }
            None => {
                residuals_complete = false;
                break;
            }
        }
    }
    let (system_id, signal_id) = if residuals_complete {
        let system_id = match reader.next() {
            None => None,
            Some((field, index)) => parse_optional_hex_u8(field, index)?,
        };
        let signal_id = match reader.next() {
            None => None,
            Some((field, index)) => parse_optional_hex_u8(field, index)?,
        };
        (system_id, signal_id)
    } else {
        (None, None)
    };
    expect_no_extra(&reader, policy)?;
    Ok(NmeaMessage::Grs(Grs {
        raw,
        talker,
        time,
        mode,
        residuals_m,
        system_id,
        signal_id,
    }))
}

fn decode_dtm<'a>(
    raw: &'a [u8],
    fields: Fields<'a>,
    talker: TalkerId,
    policy: FieldPolicy,
) -> Result<NmeaMessage<'a>, Error> {
    let mut reader = Reader::new(fields);
    let (datum_code, datum_code_index) = reader.required()?;
    if datum_code.is_empty() {
        return Err(malformed(datum_code_index));
    }
    let (datum_subcode, _) = reader.required()?;
    let mut latitude_offset_min = None;
    let mut longitude_offset_min = None;
    let mut altitude_offset_m = None;
    let mut reference_datum = None;
    if let Some((latitude_field, latitude_index)) = reader.next() {
        let (hemisphere_field, hemisphere_index) = reader.required()?;
        latitude_offset_min = parse_offset_minutes(
            latitude_field,
            latitude_index,
            hemisphere_field,
            hemisphere_index,
            b'N',
            b'S',
        )?;
        let (longitude_field, longitude_index) = reader.required()?;
        let (longitude_hemisphere_field, longitude_hemisphere_index) = reader.required()?;
        longitude_offset_min = parse_offset_minutes(
            longitude_field,
            longitude_index,
            longitude_hemisphere_field,
            longitude_hemisphere_index,
            b'E',
            b'W',
        )?;
        let (altitude_field, altitude_index) = reader.required()?;
        altitude_offset_m = parse_optional_f64(altitude_field, altitude_index)?;
        if let Some((datum_field, _)) = reader.next()
            && !datum_field.is_empty()
        {
            reference_datum = Some(datum_field);
        }
    }
    expect_no_extra(&reader, policy)?;
    Ok(NmeaMessage::Dtm(Dtm {
        raw,
        talker,
        datum_code,
        datum_subcode,
        latitude_offset_min,
        longitude_offset_min,
        altitude_offset_m,
        reference_datum,
    }))
}

fn decode_txt<'a>(
    raw: &'a [u8],
    fields: Fields<'a>,
    talker: TalkerId,
    policy: FieldPolicy,
) -> Result<NmeaMessage<'a>, Error> {
    let mut reader = Reader::new(fields);
    let (total_field, total_index) = reader.required()?;
    let total_messages = parse_u8_range(total_field, total_index, 1, 99)?;
    let (number_field, number_index) = reader.required()?;
    let message_number = parse_u8_range(number_field, number_index, 1, 99)?;
    if message_number > total_messages {
        return Err(out_of_range(number_index));
    }
    let (type_field, type_index) = reader.required()?;
    let message_type = parse_u8_bounded(type_field, type_index, 99)?;
    let (text, _) = reader.required()?;
    expect_no_extra(&reader, policy)?;
    Ok(NmeaMessage::Txt(Txt {
        raw,
        talker,
        total_messages,
        message_number,
        message_type,
        text,
    }))
}
