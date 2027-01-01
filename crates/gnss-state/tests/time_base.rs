//! Time-base normalization tests: UTC/GPS conversion and message mapping.

mod common;

use common::{
    nav_pvt_payload, nav_timegps_payload, nav_timeutc_payload, put_i32, put_u8, update_nmea,
    update_ubx,
};
use gnss_parser::{UtcDate, UtcTime};
use gnss_state::{Aggregator, NormalizedTime, Origin, StateConfig, TimeError};

type TestResult = Result<(), String>;

// Each reference vector lists the civil components explicitly for readability.
#[allow(clippy::too_many_arguments)]
fn utc_instant(
    year: u16,
    month: u8,
    day: u8,
    hour: u8,
    minute: u8,
    second: u8,
    nanosecond: u32,
    leap_seconds: u8,
) -> Result<NormalizedTime, String> {
    let date = UtcDate::new(year, month, day).map_err(|error| format!("{error:?}"))?;
    let time =
        UtcTime::new(hour, minute, second, nanosecond).map_err(|error| format!("{error:?}"))?;
    NormalizedTime::from_utc(date, time, leap_seconds).map_err(|error| format!("{error:?}"))
}

#[test]
fn utc_to_gps_reference_vectors() -> TestResult {
    let epoch = utc_instant(1980, 1, 6, 0, 0, 0, 0, 0)?;
    assert_eq!((epoch.gps_week(), epoch.gps_tow_ns()), (0, 0));

    let epoch_18 = utc_instant(1980, 1, 6, 0, 0, 0, 0, 18)?;
    assert_eq!(
        (epoch_18.gps_week(), epoch_18.gps_tow_ns()),
        (0, 18_000_000_000)
    );

    let y2027 = utc_instant(2027, 1, 1, 0, 0, 0, 0, 18)?;
    assert_eq!(y2027.gps_week(), 2451);
    assert_eq!(y2027.gps_tow_ns(), 432_018_000_000_000);
    assert_eq!(y2027.gps_tow_ms(), 432_018_000);
    assert_eq!(
        (
            y2027.utc_date().year(),
            y2027.utc_date().month(),
            y2027.utc_date().day()
        ),
        (2027, 1, 1)
    );
    assert_eq!(
        (
            y2027.utc_time().hour(),
            y2027.utc_time().minute(),
            y2027.utc_time().second()
        ),
        (0, 0, 0)
    );

    let feb29 = utc_instant(2024, 2, 29, 23, 59, 59, 0, 18)?;
    assert_eq!(feb29.gps_week(), 2303);
    assert_eq!(feb29.gps_tow_ns(), 432_017_000_000_000);

    let pubx_example = utc_instant(2002, 12, 9, 7, 37, 31, 0, 13)?;
    assert_eq!(pubx_example.gps_week(), 1196);
    assert_eq!(pubx_example.gps_tow_ns(), 113_864_000_000_000);
    Ok(())
}

#[test]
fn gps_to_utc_reference_vectors() -> TestResult {
    let y2027 = NormalizedTime::from_gps(2451, 432_018_000_000_000, 18)
        .map_err(|error| format!("{error:?}"))?;
    assert_eq!(
        (
            y2027.utc_date().year(),
            y2027.utc_date().month(),
            y2027.utc_date().day()
        ),
        (2027, 1, 1)
    );
    assert_eq!(
        (
            y2027.utc_time().hour(),
            y2027.utc_time().minute(),
            y2027.utc_time().second()
        ),
        (0, 0, 0)
    );

    let pubx_example = NormalizedTime::from_gps(1196, 113_864_000_000_000, 13)
        .map_err(|error| format!("{error:?}"))?;
    assert_eq!(
        (
            pubx_example.utc_date().year(),
            pubx_example.utc_date().month(),
            pubx_example.utc_date().day()
        ),
        (2002, 12, 9)
    );
    assert_eq!(
        (
            pubx_example.utc_time().hour(),
            pubx_example.utc_time().minute(),
            pubx_example.utc_time().second()
        ),
        (7, 37, 31)
    );

    let epoch = NormalizedTime::from_gps(0, 0, 0).map_err(|error| format!("{error:?}"))?;
    assert_eq!(
        (
            epoch.utc_date().year(),
            epoch.utc_date().month(),
            epoch.utc_date().day()
        ),
        (1980, 1, 6)
    );

    for (year, month, day, hour, minute, second, leap) in [
        (1980u16, 1u8, 6u8, 0u8, 0u8, 0u8, 0u8),
        (2002, 12, 9, 7, 37, 31, 13),
        (2017, 1, 10, 0, 10, 31, 18),
        (2024, 2, 29, 23, 59, 59, 18),
        (2027, 1, 1, 0, 0, 0, 18),
        (2027, 1, 1, 11, 59, 59, 18),
        (9999, 12, 31, 23, 59, 59, 18),
    ] {
        let instant = utc_instant(year, month, day, hour, minute, second, 0, leap)?;
        let back = NormalizedTime::from_gps(instant.gps_week(), instant.gps_tow_ns(), leap)
            .map_err(|error| format!("{error:?}"))?;
        assert_eq!(back, instant, "roundtrip {year}-{month}-{day}");
    }
    Ok(())
}

#[test]
fn normalization_reports_out_of_range_and_leap_second_values() {
    if let (Ok(date), Ok(time)) = (UtcDate::new(1979, 12, 31), UtcTime::new(23, 59, 59, 0)) {
        assert_eq!(
            NormalizedTime::from_utc(date, time, 18),
            Err(TimeError::OutOfRange)
        );
    }
    if let (Ok(date), Ok(time)) = (UtcDate::new(2027, 1, 1), UtcTime::new(23, 59, 60, 0)) {
        assert_eq!(
            NormalizedTime::from_utc(date, time, 18),
            Err(TimeError::LeapSecond)
        );
    }
    assert_eq!(
        NormalizedTime::from_gps(0, 604_800_000_000_000, 18),
        Err(TimeError::OutOfRange)
    );
    assert_eq!(
        NormalizedTime::from_gps(u32::MAX, 0, 18),
        Err(TimeError::OutOfRange)
    );
}

#[test]
fn gps_epoch_boundary_uses_the_configured_leap_seconds() -> TestResult {
    let early = NormalizedTime::from_gps(0, 0, 18).map_err(|error| format!("{error:?}"))?;
    assert_eq!(
        (
            early.utc_date().year(),
            early.utc_date().month(),
            early.utc_date().day(),
            early.utc_time().hour(),
            early.utc_time().minute(),
            early.utc_time().second()
        ),
        (1980, 1, 5, 23, 59, 42)
    );
    assert_eq!((early.gps_week(), early.gps_tow_ns()), (0, 0));

    let within_offset = utc_instant(1980, 1, 5, 23, 59, 50, 0, 18)?;
    assert_eq!(
        (within_offset.gps_week(), within_offset.gps_tow_ns()),
        (0, 8_000_000_000)
    );
    assert_eq!(
        (
            within_offset.utc_date().year(),
            within_offset.utc_date().month(),
            within_offset.utc_date().day()
        ),
        (1980, 1, 5)
    );

    let early_date = UtcDate::new(1980, 1, 5);
    let early_time = UtcTime::new(23, 59, 41, 0);
    assert!(early_date.is_ok());
    assert!(early_time.is_ok());
    if let (Ok(date), Ok(time)) = (early_date, early_time) {
        assert_eq!(
            NormalizedTime::from_utc(date, time, 18),
            Err(TimeError::OutOfRange)
        );
    }

    let early_255 = NormalizedTime::from_gps(0, 0, 255).map_err(|error| format!("{error:?}"))?;
    assert_eq!(
        (
            early_255.utc_date().year(),
            early_255.utc_date().month(),
            early_255.utc_date().day(),
            early_255.utc_time().hour(),
            early_255.utc_time().minute(),
            early_255.utc_time().second()
        ),
        (1980, 1, 5, 23, 55, 45)
    );
    let within_255 = utc_instant(1980, 1, 5, 23, 55, 45, 0, 255)?;
    assert_eq!((within_255.gps_week(), within_255.gps_tow_ns()), (0, 0));
    let early_255_date = UtcDate::new(1980, 1, 5);
    let early_255_time = UtcTime::new(23, 55, 44, 0);
    assert!(early_255_date.is_ok());
    assert!(early_255_time.is_ok());
    if let (Ok(date), Ok(time)) = (early_255_date, early_255_time) {
        assert_eq!(
            NormalizedTime::from_utc(date, time, 255),
            Err(TimeError::OutOfRange)
        );
    }
    Ok(())
}

#[test]
fn gps_week_tow_and_year_limits_are_enforced() -> TestResult {
    let last_tow = NormalizedTime::from_gps(0, 604_799_999_999_999, 18)
        .map_err(|error| format!("{error:?}"))?;
    assert_eq!(
        (last_tow.gps_week(), last_tow.gps_tow_ns()),
        (0, 604_799_999_999_999)
    );
    assert_eq!(
        (
            last_tow.utc_date().year(),
            last_tow.utc_date().month(),
            last_tow.utc_date().day(),
            last_tow.utc_time().hour(),
            last_tow.utc_time().minute(),
            last_tow.utc_time().second(),
            last_tow.utc_time().nanosecond()
        ),
        (1980, 1, 12, 23, 59, 41, 999_999_999)
    );
    assert_eq!(last_tow.gps_tow_ms(), 604_799_999);
    assert_eq!(
        NormalizedTime::from_gps(0, 604_800_000_000_000, 18),
        Err(TimeError::OutOfRange)
    );

    let next_week = NormalizedTime::from_gps(1, 0, 18).map_err(|error| format!("{error:?}"))?;
    assert_eq!(
        (
            next_week.utc_date().year(),
            next_week.utc_date().month(),
            next_week.utc_date().day(),
            next_week.utc_time().hour(),
            next_week.utc_time().minute(),
            next_week.utc_time().second()
        ),
        (1980, 1, 12, 23, 59, 42)
    );
    assert_eq!((next_week.gps_week(), next_week.gps_tow_ns()), (1, 0));

    let max_week = NormalizedTime::from_gps(418_462, 518_417_999_999_999, 18)
        .map_err(|error| format!("{error:?}"))?;
    assert_eq!(
        (
            max_week.utc_date().year(),
            max_week.utc_date().month(),
            max_week.utc_date().day(),
            max_week.utc_time().hour(),
            max_week.utc_time().minute(),
            max_week.utc_time().second(),
            max_week.utc_time().nanosecond()
        ),
        (9999, 12, 31, 23, 59, 59, 999_999_999)
    );
    assert_eq!(
        NormalizedTime::from_gps(418_462, 518_418_000_000_000, 18),
        Err(TimeError::OutOfRange)
    );
    assert_eq!(
        NormalizedTime::from_gps(418_463, 0, 18),
        Err(TimeError::OutOfRange)
    );

    let sub_ms = NormalizedTime::from_gps(0, 999_999, 0).map_err(|error| format!("{error:?}"))?;
    assert_eq!(sub_ms.gps_tow_ms(), 0);
    let one_ms = NormalizedTime::from_gps(0, 1_999_999, 0).map_err(|error| format!("{error:?}"))?;
    assert_eq!(one_ms.gps_tow_ms(), 1);
    Ok(())
}

#[test]
fn nmea_rmc_and_zda_update_time_of_day_and_absolute_time() -> TestResult {
    let mut rmc_state = Aggregator::default();
    let rmc = "GPRMC,001031.00,A,4404.13993,N,12118.86023,W,0.146,,100117,,,A";
    update_nmea(&mut rmc_state, rmc, 10)?;
    let snapshot = rmc_state.snapshot(10);
    let time = snapshot.time.ok_or("expected RMC absolute time")?;
    assert_eq!(
        (
            time.value.utc_date().year(),
            time.value.utc_date().month(),
            time.value.utc_date().day()
        ),
        (2017, 1, 10)
    );
    assert_eq!(
        (
            time.value.utc_time().hour(),
            time.value.utc_time().minute(),
            time.value.utc_time().second()
        ),
        (0, 10, 31)
    );
    assert_eq!(time.value.gps_week(), 1931);
    assert_eq!(time.value.gps_tow_ms(), 173_449_000);
    assert_eq!(time.provenance.origin, Origin::NmeaRmc);
    assert!(snapshot.time_of_day.is_some());

    let mut zda_state = Aggregator::default();
    update_nmea(&mut zda_state, "GPZDA,160012.71,11,03,2004,-1,00", 10)?;
    let snapshot = zda_state.snapshot(10);
    let time = snapshot.time.ok_or("expected ZDA absolute time")?;
    assert_eq!(
        (
            time.value.utc_date().year(),
            time.value.utc_date().month(),
            time.value.utc_date().day()
        ),
        (2004, 3, 11)
    );
    assert_eq!(
        (
            time.value.utc_time().hour(),
            time.value.utc_time().minute(),
            time.value.utc_time().second(),
            time.value.utc_time().nanosecond()
        ),
        (16, 0, 12, 710_000_000)
    );
    assert_eq!(time.value.gps_week(), 1261);
    assert_eq!(time.value.gps_tow_ms(), 403_230_710);
    assert_eq!(time.provenance.source, gnss_state::Source::Nmea);
    Ok(())
}

#[test]
fn gga_time_only_updates_time_of_day_without_inventing_a_date() -> TestResult {
    let mut state = Aggregator::default();
    let gga = "GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000";
    update_nmea(&mut state, gga, 1)?;
    let snapshot = state.snapshot(1);
    assert!(snapshot.time.is_none());
    let time_of_day = snapshot.time_of_day.ok_or("expected time of day")?;
    assert_eq!(
        (
            time_of_day.value.hour(),
            time_of_day.value.minute(),
            time_of_day.value.second()
        ),
        (9, 27, 25)
    );
    assert_eq!(time_of_day.provenance.origin, Origin::NmeaGga);
    Ok(())
}

#[test]
fn pubx04_normalizes_utc_with_the_configured_leap_seconds() -> TestResult {
    let payload = "PUBX,04,073731.00,091202,113851.00,1196,15D,1930035,-2660.664,43,";
    let mut default_state = Aggregator::default();
    update_nmea(&mut default_state, payload, 1)?;
    let default_time = default_state
        .snapshot(1)
        .time
        .ok_or("expected PUBX,04 absolute time")?;
    assert_eq!(default_time.value.gps_week(), 1196);
    assert_eq!(default_time.value.gps_tow_ms(), 113_869_000);
    assert_eq!(default_time.provenance.origin, Origin::NmeaPubxTime);

    let config = StateConfig::default().with_leap_seconds(13);
    let mut historical_state = Aggregator::new(config);
    update_nmea(&mut historical_state, payload, 1)?;
    let historical_time = historical_state
        .snapshot(1)
        .time
        .ok_or("expected PUBX,04 absolute time")?;
    assert_eq!(historical_time.value.gps_week(), 1196);
    assert_eq!(historical_time.value.gps_tow_ms(), 113_864_000);
    assert_eq!(historical_time.value.utc_date().year(), 2002);
    Ok(())
}

#[test]
fn ubx_nav_pvt_normalizes_utc_and_gps_when_valid() -> TestResult {
    let mut state = Aggregator::default();
    update_ubx(&mut state, 0x01, 0x07, &nav_pvt_payload(), 1)?;
    let snapshot = state.snapshot(1);
    let time = snapshot.time.ok_or("expected NAV-PVT time")?;
    assert_eq!(
        (
            time.value.utc_date().year(),
            time.value.utc_date().month(),
            time.value.utc_date().day()
        ),
        (2027, 1, 1)
    );
    assert_eq!(
        (
            time.value.utc_time().hour(),
            time.value.utc_time().minute(),
            time.value.utc_time().second()
        ),
        (0, 0, 0)
    );
    assert_eq!(time.value.gps_week(), 2451);
    assert_eq!(time.value.gps_tow_ns(), 432_018_000_000_000);
    assert_eq!(time.provenance.origin, Origin::UbxNavPvt);
    assert!(snapshot.time_of_day.is_some());
    assert!(snapshot.position.is_some());
    Ok(())
}

#[test]
fn ubx_nav_pvt_without_valid_flags_still_updates_other_facts() -> TestResult {
    let mut payload = nav_pvt_payload();
    put_u8(&mut payload, 11, 0);
    let mut state = Aggregator::default();
    update_ubx(&mut state, 0x01, 0x07, &payload, 1)?;
    let snapshot = state.snapshot(1);
    assert!(snapshot.time.is_none());
    assert!(snapshot.time_of_day.is_none());
    assert!(snapshot.position.is_some());
    assert_eq!(
        snapshot.fix_mode.map(|fact| fact.value),
        Some(gnss_state::FixMode::Autonomous)
    );
    Ok(())
}

#[test]
fn ubx_negative_nanoseconds_normalize_time_only_fallbacks() -> TestResult {
    let mut payload = nav_pvt_payload();
    put_u8(&mut payload, 11, 0x02);
    put_u8(&mut payload, 8, 12);
    put_u8(&mut payload, 9, 34);
    put_u8(&mut payload, 10, 56);
    put_i32(&mut payload, 16, -250_000_000);
    let mut state = Aggregator::default();
    update_ubx(&mut state, 0x01, 0x07, &payload, 1)?;
    let snapshot = state.snapshot(1);
    assert!(snapshot.time.is_none());
    let time_of_day = snapshot
        .time_of_day
        .ok_or("expected normalized time of day")?;
    assert_eq!(
        (
            time_of_day.value.hour(),
            time_of_day.value.minute(),
            time_of_day.value.second(),
            time_of_day.value.nanosecond()
        ),
        (12, 34, 55, 750_000_000)
    );

    let mut midnight = nav_pvt_payload();
    put_u8(&mut midnight, 11, 0x02);
    put_i32(&mut midnight, 16, -250_000_000);
    let mut midnight_state = Aggregator::default();
    update_ubx(&mut midnight_state, 0x01, 0x07, &midnight, 1)?;
    let midnight_snapshot = midnight_state.snapshot(1);
    assert!(midnight_snapshot.time.is_none());
    let wrapped = midnight_snapshot
        .time_of_day
        .ok_or("expected wrapped time of day")?;
    assert_eq!(
        (
            wrapped.value.hour(),
            wrapped.value.minute(),
            wrapped.value.second(),
            wrapped.value.nanosecond()
        ),
        (23, 59, 59, 750_000_000)
    );

    let mut invalid_date = nav_pvt_payload();
    put_u8(&mut invalid_date, 6, 2);
    put_u8(&mut invalid_date, 7, 30);
    put_u8(&mut invalid_date, 8, 23);
    put_u8(&mut invalid_date, 9, 59);
    put_u8(&mut invalid_date, 10, 59);
    put_i32(&mut invalid_date, 16, -250_000_000);
    let mut invalid_state = Aggregator::default();
    update_ubx(&mut invalid_state, 0x01, 0x07, &invalid_date, 1)?;
    let invalid_snapshot = invalid_state.snapshot(1);
    assert!(invalid_snapshot.time.is_none());
    let fallback = invalid_snapshot
        .time_of_day
        .ok_or("expected fallback time of day")?;
    assert_eq!(
        (
            fallback.value.hour(),
            fallback.value.minute(),
            fallback.value.second(),
            fallback.value.nanosecond()
        ),
        (23, 59, 58, 750_000_000)
    );
    Ok(())
}

#[test]
fn ubx_negative_nanoseconds_roll_across_the_second_boundary() -> TestResult {
    let mut payload = nav_pvt_payload();
    put_u8(&mut payload, 8, 12);
    put_u8(&mut payload, 9, 0);
    put_u8(&mut payload, 10, 0);
    put_i32(&mut payload, 16, -250_000_000);
    let mut state = Aggregator::default();
    update_ubx(&mut state, 0x01, 0x07, &payload, 1)?;
    let snapshot = state.snapshot(1);
    let time = snapshot.time.ok_or("expected normalized time")?;
    assert_eq!(
        (
            time.value.utc_date().day(),
            time.value.utc_time().hour(),
            time.value.utc_time().minute(),
            time.value.utc_time().second(),
            time.value.utc_time().nanosecond()
        ),
        (1, 11, 59, 59, 750_000_000)
    );
    assert_eq!(time.value.gps_week(), 2451);
    assert_eq!(time.value.gps_tow_ns(), 475_217_750_000_000);
    Ok(())
}

#[test]
fn ubx_nav_timeutc_requires_valid_utc_and_normalizes_fraction() -> TestResult {
    let mut state = Aggregator::default();
    let valid = nav_timeutc_payload(2027, 1, 1, 0, 0, 0, 250_000_000, 0x04);
    update_ubx(&mut state, 0x01, 0x21, &valid, 1)?;
    let snapshot = state.snapshot(1);
    let time = snapshot.time.ok_or("expected NAV-TIMEUTC time")?;
    assert_eq!(
        (
            time.value.utc_time().hour(),
            time.value.utc_time().minute(),
            time.value.utc_time().second(),
            time.value.utc_time().nanosecond()
        ),
        (0, 0, 0, 250_000_000)
    );
    assert_eq!(time.value.gps_week(), 2451);
    assert_eq!(time.value.gps_tow_ns(), 432_018_250_000_000);
    assert_eq!(time.provenance.origin, Origin::UbxNavTimeutc);

    let mut invalid_state = Aggregator::default();
    let invalid = nav_timeutc_payload(2027, 1, 1, 0, 0, 0, 0, 0);
    update_ubx(&mut invalid_state, 0x01, 0x21, &invalid, 1)?;
    assert!(invalid_state.snapshot(1).time.is_none());
    Ok(())
}

#[test]
fn ubx_nav_timegps_normalizes_gps_to_utc_and_requires_valid_flags() -> TestResult {
    let mut state = Aggregator::default();
    let valid = nav_timegps_payload(2451, 432_018_000, 0, 0x03);
    update_ubx(&mut state, 0x01, 0x20, &valid, 1)?;
    let snapshot = state.snapshot(1);
    let time = snapshot.time.ok_or("expected NAV-TIMEGPS time")?;
    assert_eq!(
        (
            time.value.utc_date().year(),
            time.value.utc_date().month(),
            time.value.utc_date().day()
        ),
        (2027, 1, 1)
    );
    assert_eq!(
        (
            time.value.utc_time().hour(),
            time.value.utc_time().minute(),
            time.value.utc_time().second()
        ),
        (0, 0, 0)
    );
    assert_eq!(time.value.gps_week(), 2451);
    assert_eq!(time.value.gps_tow_ns(), 432_018_000_000_000);
    assert_eq!(time.provenance.origin, Origin::UbxNavTimegps);
    assert!(snapshot.time_of_day.is_some());

    for (week, valid_bits) in [(-1i16, 0x03u8), (2451, 0x01), (2451, 0x00)] {
        let mut invalid_state = Aggregator::default();
        let invalid = nav_timegps_payload(week, 432_018_000, 0, valid_bits);
        update_ubx(&mut invalid_state, 0x01, 0x20, &invalid, 1)?;
        assert!(
            invalid_state.snapshot(1).time.is_none(),
            "week {week} valid {valid_bits}"
        );
    }

    let config = StateConfig::default().with_leap_seconds(0);
    let mut negative_fraction_state = Aggregator::new(config);
    let payload = nav_timegps_payload(0, 1_000, -500_000, 0x03);
    update_ubx(&mut negative_fraction_state, 0x01, 0x20, &payload, 1)?;
    let time = negative_fraction_state
        .snapshot(1)
        .time
        .ok_or("expected fractional NAV-TIMEGPS time")?;
    assert_eq!(time.value.gps_week(), 0);
    assert_eq!(time.value.gps_tow_ns(), 999_500_000);
    assert_eq!(time.value.utc_time().nanosecond(), 999_500_000);
    Ok(())
}

#[test]
fn ubx_signed_nanosecond_extremes_are_normalized() -> TestResult {
    let time_only_cases = [
        (1_000_000_000i32, (12u8, 0u8, 1u8, 0u32)),
        (i32::MIN, (11, 59, 57, 852_516_352)),
        (i32::MAX, (12, 0, 2, 147_483_647)),
    ];
    for (nano, expected) in time_only_cases {
        let mut payload = nav_pvt_payload();
        put_u8(&mut payload, 11, 0x02);
        put_u8(&mut payload, 8, 12);
        put_u8(&mut payload, 9, 0);
        put_u8(&mut payload, 10, 0);
        put_i32(&mut payload, 16, nano);
        let mut state = Aggregator::default();
        update_ubx(&mut state, 0x01, 0x07, &payload, 1)?;
        let snapshot = state.snapshot(1);
        assert!(snapshot.time.is_none());
        let tod = snapshot.time_of_day.ok_or("expected time of day")?;
        assert_eq!(
            (
                tod.value.hour(),
                tod.value.minute(),
                tod.value.second(),
                tod.value.nanosecond()
            ),
            expected,
            "nano {nano}"
        );
    }

    let mut max_payload = nav_pvt_payload();
    put_i32(&mut max_payload, 16, i32::MAX);
    let mut max_state = Aggregator::default();
    update_ubx(&mut max_state, 0x01, 0x07, &max_payload, 1)?;
    let max_time = max_state.snapshot(1).time.ok_or("expected max nano time")?;
    assert_eq!(
        (
            max_time.value.utc_date().year(),
            max_time.value.utc_date().month(),
            max_time.value.utc_date().day(),
            max_time.value.utc_time().hour(),
            max_time.value.utc_time().minute(),
            max_time.value.utc_time().second(),
            max_time.value.utc_time().nanosecond()
        ),
        (2027, 1, 1, 0, 0, 2, 147_483_647)
    );

    let mut min_payload = nav_pvt_payload();
    put_i32(&mut min_payload, 16, i32::MIN);
    let mut min_state = Aggregator::default();
    update_ubx(&mut min_state, 0x01, 0x07, &min_payload, 1)?;
    let min_time = min_state.snapshot(1).time.ok_or("expected min nano time")?;
    assert_eq!(
        (
            min_time.value.utc_date().year(),
            min_time.value.utc_date().month(),
            min_time.value.utc_date().day(),
            min_time.value.utc_time().hour(),
            min_time.value.utc_time().minute(),
            min_time.value.utc_time().second(),
            min_time.value.utc_time().nanosecond()
        ),
        (2026, 12, 31, 23, 59, 57, 852_516_352)
    );

    let gps_payload = nav_timegps_payload(2451, 0, i32::MAX, 0x03);
    let mut gps_state = Aggregator::default();
    update_ubx(&mut gps_state, 0x01, 0x20, &gps_payload, 1)?;
    let gps_time = gps_state.snapshot(1).time.ok_or("expected GPS time")?;
    assert_eq!(gps_time.value.gps_week(), 2451);
    assert_eq!(gps_time.value.gps_tow_ns(), 2_147_483_647);
    assert_eq!(gps_time.value.utc_time().nanosecond(), 147_483_647);

    let mut negative_fraction_state = Aggregator::default();
    let negative_fraction = nav_timegps_payload(2451, 0, -500_000, 0x03);
    update_ubx(
        &mut negative_fraction_state,
        0x01,
        0x20,
        &negative_fraction,
        1,
    )?;
    let negative_time = negative_fraction_state
        .snapshot(1)
        .time
        .ok_or("expected previous-week borrow")?;
    assert_eq!(negative_time.value.gps_week(), 2450);
    assert_eq!(negative_time.value.gps_tow_ns(), 604_799_999_500_000);
    assert_eq!(
        (
            negative_time.value.utc_date().year(),
            negative_time.value.utc_date().month(),
            negative_time.value.utc_date().day(),
            negative_time.value.utc_time().hour(),
            negative_time.value.utc_time().minute(),
            negative_time.value.utc_time().second(),
            negative_time.value.utc_time().nanosecond()
        ),
        (2026, 12, 26, 23, 59, 41, 999_500_000)
    );

    let mut carry_state = Aggregator::default();
    let carry_payload = nav_timegps_payload(2451, 604_799_999, i32::MAX, 0x03);
    update_ubx(&mut carry_state, 0x01, 0x20, &carry_payload, 1)?;
    let carry_time = carry_state.snapshot(1).time.ok_or("expected week carry")?;
    assert_eq!(carry_time.value.gps_week(), 2452);
    assert_eq!(carry_time.value.gps_tow_ns(), 2_146_483_647);

    let mut before_epoch_state = Aggregator::default();
    let before_epoch = nav_timegps_payload(0, 0, -1, 0x03);
    update_ubx(&mut before_epoch_state, 0x01, 0x20, &before_epoch, 1)?;
    assert!(before_epoch_state.snapshot(1).time.is_none());
    Ok(())
}
