//! Precedence, freshness, partial-update, and fix-mode tests.

mod common;

use common::{
    hnr_pvt_payload, nav_dop_payload, nav_posllh_payload, nav_pvt_payload, nav_velned_payload,
    put_i32, put_u8, put_u32, update_nmea, update_ubx,
};
use gnss_state::{Aggregator, Altitude, Dop, FixMode, Origin, Precedence, Source, StateConfig};

type TestResult = Result<(), String>;

const GGA: &str = "GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000";
const GLL: &str = "GNGLL,4404.14012,N,12118.85993,W,001037.00,A,A";
const VTG: &str = "GPVTG,220.86,T,,M,2.550,N,4.724,K,A";
const GSA: &str = "GNGSA,A,3,80,71,73,79,69,,,,,,,,1.83,1.09,1.47";
const GNS: &str = "GPGNS,112257.00,3844.24011,N,00908.43828,W,AN,03,10.5,,";
const NO_FIX_GGA: &str = "GPGGA,000000.00,,,,,0,00,99.99,,,,,,";
const INVALID_RMC: &str = "GPRMC,000005.00,V,,,,,,,010127,,,N";

fn near(actual: f64, expected: f64) -> bool {
    (actual - expected).abs() < 1e-6
}

fn rmc_with_time(seconds: u8) -> String {
    format!("GPRMC,0000{seconds:02}.00,A,4404.13993,N,12118.86023,W,0.146,,010127,,,A")
}

#[test]
fn source_precedence_breaks_freshness_ties() -> TestResult {
    let pvt = nav_pvt_payload();
    let mut ubx_first = Aggregator::default();
    update_ubx(&mut ubx_first, 0x01, 0x07, &pvt, 10)?;
    update_nmea(&mut ubx_first, GGA, 10)?;
    let position = ubx_first.snapshot(10).position.ok_or("expected position")?;
    assert_eq!(position.provenance.source, Source::Ubx);
    assert_eq!(position.provenance.origin, Origin::UbxNavPvt);
    assert!(near(position.value.latitude.degrees(), 44.0));
    assert!(near(position.value.longitude.degrees(), -121.3));

    let mut nmea_first = Aggregator::default();
    update_nmea(&mut nmea_first, GGA, 10)?;
    update_ubx(&mut nmea_first, 0x01, 0x07, &pvt, 10)?;
    let position = nmea_first
        .snapshot(10)
        .position
        .ok_or("expected position")?;
    assert_eq!(position.provenance.source, Source::Ubx);
    assert!(near(position.value.latitude.degrees(), 44.0));

    let nmea_config = StateConfig::default().with_precedence(Precedence::NmeaOverUbx);
    let mut nmea_first_preferred = Aggregator::new(nmea_config);
    update_nmea(&mut nmea_first_preferred, GGA, 10)?;
    update_ubx(&mut nmea_first_preferred, 0x01, 0x07, &pvt, 10)?;
    let position = nmea_first_preferred
        .snapshot(10)
        .position
        .ok_or("expected position")?;
    assert_eq!(position.provenance.source, Source::Nmea);
    assert_eq!(position.provenance.origin, Origin::NmeaGga);
    assert!(near(position.value.latitude.degrees(), 47.285_233));

    let mut ubx_first_preferred = Aggregator::new(nmea_config);
    update_ubx(&mut ubx_first_preferred, 0x01, 0x07, &pvt, 10)?;
    update_nmea(&mut ubx_first_preferred, GGA, 10)?;
    let position = ubx_first_preferred
        .snapshot(10)
        .position
        .ok_or("expected position")?;
    assert_eq!(position.provenance.source, Source::Nmea);
    assert!(near(position.value.latitude.degrees(), 47.285_233));

    // Equal normalized protocol instants also fall through to precedence.
    let same_instant_rmc = "GPRMC,000000.00,A,4404.13993,N,12118.86023,W,0.146,,010127,,,A";
    let mut same_instant = Aggregator::default();
    update_nmea(&mut same_instant, same_instant_rmc, 10)?;
    update_ubx(&mut same_instant, 0x01, 0x07, &pvt, 10)?;
    let position = same_instant
        .snapshot(10)
        .position
        .ok_or("expected position")?;
    assert_eq!(position.provenance.source, Source::Ubx);
    Ok(())
}

#[test]
fn freshness_comparison_precedes_source_precedence() -> TestResult {
    let pvt = nav_pvt_payload();
    let mut state = Aggregator::default();
    update_nmea(&mut state, GGA, 10)?;
    update_ubx(&mut state, 0x01, 0x07, &pvt, 5)?;
    let position = state.snapshot(10).position.ok_or("expected position")?;
    assert_eq!(position.provenance.source, Source::Nmea);

    update_ubx(&mut state, 0x01, 0x07, &pvt, 20)?;
    let position = state.snapshot(20).position.ok_or("expected position")?;
    assert_eq!(position.provenance.source, Source::Ubx);

    update_nmea(&mut state, GGA, 15)?;
    let position = state.snapshot(20).position.ok_or("expected position")?;
    assert_eq!(position.provenance.source, Source::Ubx);

    update_nmea(&mut state, GGA, 30)?;
    let position = state.snapshot(30).position.ok_or("expected position")?;
    assert_eq!(position.provenance.source, Source::Nmea);
    assert_eq!(position.provenance.observed_at, 30);
    Ok(())
}

#[test]
fn protocol_time_freshness_compares_normalized_nmea_and_ubx() -> TestResult {
    let pvt = nav_pvt_payload();
    let mut newer_nmea = Aggregator::default();
    update_ubx(&mut newer_nmea, 0x01, 0x07, &pvt, 100)?;
    update_nmea(&mut newer_nmea, &rmc_with_time(1), 50)?;
    let snapshot = newer_nmea.snapshot(100);
    let position = snapshot.position.ok_or("expected position")?;
    assert_eq!(position.provenance.source, Source::Nmea);
    assert_eq!(position.provenance.origin, Origin::NmeaRmc);
    assert!(near(position.value.latitude.degrees(), 44.068_999));
    assert_eq!(
        position
            .provenance
            .protocol_time
            .map(|time| time.gps_tow_ms()),
        Some(432_019_000)
    );
    let time = snapshot.time.ok_or("expected normalized time")?;
    assert_eq!(time.value.gps_tow_ms(), 432_019_000);

    let mut older_ubx = Aggregator::default();
    update_nmea(&mut older_ubx, &rmc_with_time(10), 10)?;
    update_ubx(&mut older_ubx, 0x01, 0x07, &pvt, 100)?;
    let position = older_ubx
        .snapshot(100)
        .position
        .ok_or("expected position")?;
    assert_eq!(position.provenance.source, Source::Nmea);
    assert_eq!(
        position
            .provenance
            .protocol_time
            .map(|time| time.gps_tow_ms()),
        Some(432_028_000)
    );
    assert_eq!(
        older_ubx
            .snapshot(100)
            .time
            .map(|fact| fact.value.gps_tow_ms()),
        Some(432_028_000)
    );

    let mut newer_ubx = nav_pvt_payload();
    put_u8(&mut newer_ubx, 10, 20);
    let mut mixed = Aggregator::default();
    update_nmea(&mut mixed, &rmc_with_time(10), 100)?;
    update_ubx(&mut mixed, 0x01, 0x07, &newer_ubx, 5)?;
    let position = mixed.snapshot(100).position.ok_or("expected position")?;
    assert_eq!(position.provenance.source, Source::Ubx);
    assert!(near(position.value.latitude.degrees(), 44.0));
    assert_eq!(
        mixed.snapshot(100).time.map(|fact| fact.value.gps_tow_ms()),
        Some(432_038_000)
    );
    Ok(())
}

#[test]
fn partial_updates_merge_groups_and_keep_unrelated_facts() -> TestResult {
    let pvt = nav_pvt_payload();
    let mut state = Aggregator::default();
    update_nmea(&mut state, GGA, 1)?;
    update_nmea(&mut state, GLL, 2)?;
    update_nmea(&mut state, VTG, 3)?;
    update_nmea(&mut state, GSA, 4)?;

    let snapshot = state.snapshot(4);
    let position = snapshot.position.ok_or("expected GLL position")?;
    assert_eq!(position.provenance.origin, Origin::NmeaGll);
    assert!(near(position.value.latitude.degrees(), 44.069_002));
    let altitude = snapshot.altitude.ok_or("expected GGA altitude")?;
    assert_eq!(altitude.provenance.origin, Origin::NmeaGga);
    let Altitude {
        msl_m,
        ellipsoid_m,
        geoid_separation_m,
        ..
    } = altitude.value;
    assert!(near(msl_m.unwrap_or(0.0), 499.6));
    assert!(near(geoid_separation_m.unwrap_or(0.0), 48.0));
    assert!(near(ellipsoid_m.unwrap_or(0.0), 547.6));
    let velocity = snapshot.velocity.ok_or("expected VTG velocity")?;
    assert_eq!(velocity.provenance.origin, Origin::NmeaVtg);
    assert!(near(velocity.value.speed_mps.unwrap_or(0.0), 4.724 / 3.6));
    assert!(near(velocity.value.course_deg.unwrap_or(0.0), 220.86));
    assert_eq!(snapshot.satellites_used.map(|fact| fact.value), Some(8));
    let dop = snapshot.dop.ok_or("expected DOP")?;
    let Dop {
        gdop,
        pdop,
        hdop,
        vdop,
        tdop,
        ..
    } = dop.value;
    assert_eq!(gdop, None);
    assert!(near(pdop.unwrap_or(0.0), 1.83));
    assert!(near(hdop.unwrap_or(0.0), 1.09));
    assert!(near(vdop.unwrap_or(0.0), 1.47));
    assert_eq!(tdop, None);

    update_ubx(&mut state, 0x01, 0x07, &pvt, 5)?;
    let snapshot = state.snapshot(5);
    let position = snapshot.position.ok_or("expected UBX position")?;
    assert_eq!(position.provenance.source, Source::Ubx);
    assert!(near(position.value.latitude.degrees(), 44.0));
    let altitude = snapshot.altitude.ok_or("expected UBX altitude")?;
    let Altitude {
        msl_m,
        ellipsoid_m,
        geoid_separation_m,
        ..
    } = altitude.value;
    assert!(near(msl_m.unwrap_or(0.0), 50.0));
    assert!(near(ellipsoid_m.unwrap_or(0.0), 100.0));
    assert!(near(geoid_separation_m.unwrap_or(0.0), 50.0));
    let velocity = snapshot.velocity.ok_or("expected UBX velocity")?;
    assert!(near(velocity.value.speed_mps.unwrap_or(0.0), 10.0));
    assert!(near(velocity.value.course_deg.unwrap_or(0.0), 90.0));
    assert!(near(
        velocity.value.vertical_velocity_mps.unwrap_or(0.0),
        0.5
    ));
    let dop = snapshot.dop.ok_or("expected merged DOP")?;
    let Dop {
        gdop,
        pdop,
        hdop,
        vdop,
        tdop,
        ..
    } = dop.value;
    assert_eq!(gdop, None);
    assert!(near(pdop.unwrap_or(0.0), 1.5));
    assert!(near(hdop.unwrap_or(0.0), 1.09));
    assert!(near(vdop.unwrap_or(0.0), 1.47));
    assert_eq!(tdop, None);
    assert_eq!(dop.provenance.origin, Origin::UbxNavPvt);
    let accuracy = snapshot.accuracy.ok_or("expected accuracy")?;
    assert!(near(accuracy.value.horizontal_m.unwrap_or(0.0), 2.0));
    assert!(near(accuracy.value.vertical_m.unwrap_or(0.0), 3.0));
    assert_eq!(snapshot.satellites_used.map(|fact| fact.value), Some(9));

    // A DOP-only message updates DOP only and leaves position/altitude intact.
    update_ubx(&mut state, 0x01, 0x04, &nav_dop_payload(), 6)?;
    let snapshot = state.snapshot(6);
    let dop = snapshot.dop.ok_or("expected NAV-DOP")?;
    let Dop {
        gdop,
        pdop,
        hdop,
        vdop,
        tdop,
        ..
    } = dop.value;
    assert!(near(gdop.unwrap_or(0.0), 2.0));
    assert!(near(pdop.unwrap_or(0.0), 1.8));
    assert!(near(hdop.unwrap_or(0.0), 1.4));
    assert!(near(vdop.unwrap_or(0.0), 1.6));
    assert!(near(tdop.unwrap_or(0.0), 1.5));
    assert_eq!(dop.provenance.origin, Origin::UbxNavDop);
    assert_eq!(
        snapshot.position.map(|fact| fact.provenance.origin),
        Some(Origin::UbxNavPvt)
    );

    // A position-only message updates position/altitude/accuracy only.
    update_ubx(&mut state, 0x01, 0x02, &nav_posllh_payload(), 7)?;
    let snapshot = state.snapshot(7);
    let position = snapshot.position.ok_or("expected NAV-POSLLH position")?;
    assert_eq!(position.provenance.origin, Origin::UbxNavPosllh);
    assert!(near(position.value.latitude.degrees(), 44.0));
    let altitude = snapshot.altitude.ok_or("expected NAV-POSLLH altitude")?;
    assert!(near(altitude.value.msl_m.unwrap_or(0.0), 70.0));
    assert!(near(altitude.value.ellipsoid_m.unwrap_or(0.0), 120.0));
    assert!(near(altitude.value.geoid_separation_m.unwrap_or(0.0), 50.0));
    let accuracy = snapshot.accuracy.ok_or("expected NAV-POSLLH accuracy")?;
    assert!(near(accuracy.value.horizontal_m.unwrap_or(0.0), 1.5));
    assert!(near(accuracy.value.vertical_m.unwrap_or(0.0), 2.5));
    assert_eq!(
        snapshot.velocity.map(|fact| fact.provenance.observed_at),
        Some(5)
    );

    // A velocity-only message updates velocity only.
    update_ubx(&mut state, 0x01, 0x12, &nav_velned_payload(), 8)?;
    let snapshot = state.snapshot(8);
    let velocity = snapshot.velocity.ok_or("expected NAV-VELNED velocity")?;
    assert_eq!(velocity.provenance.origin, Origin::UbxNavVelned);
    assert!(near(velocity.value.speed_mps.unwrap_or(0.0), 10.0));
    assert!(near(velocity.value.course_deg.unwrap_or(0.0), 90.0));
    assert!(near(
        velocity.value.vertical_velocity_mps.unwrap_or(0.0),
        0.5
    ));
    assert_eq!(
        snapshot.position.map(|fact| fact.provenance.observed_at),
        Some(7)
    );
    Ok(())
}

#[test]
fn nofix_and_time_only_do_not_replace_solution_facts() -> TestResult {
    let mut state = Aggregator::default();
    update_nmea(&mut state, GGA, 1)?;
    update_nmea(&mut state, VTG, 2)?;
    update_nmea(&mut state, NO_FIX_GGA, 3)?;
    let snapshot = state.snapshot(3);
    assert_eq!(
        snapshot.fix_mode.map(|fact| fact.value),
        Some(FixMode::NoFix)
    );
    let position = snapshot.position.ok_or("expected retained position")?;
    assert_eq!(position.provenance.observed_at, 1);
    assert!(snapshot.altitude.is_some());
    let velocity = snapshot.velocity.ok_or("expected retained velocity")?;
    assert_eq!(velocity.provenance.observed_at, 2);
    assert_eq!(
        snapshot.time_of_day.map(|fact| fact.provenance.observed_at),
        Some(3)
    );

    update_nmea(&mut state, INVALID_RMC, 4)?;
    let snapshot = state.snapshot(4);
    assert_eq!(
        snapshot.fix_mode.map(|fact| fact.value),
        Some(FixMode::NoFix)
    );
    assert_eq!(
        snapshot.position.map(|fact| fact.provenance.observed_at),
        Some(1)
    );
    assert_eq!(
        snapshot.time.map(|fact| fact.provenance.observed_at),
        Some(4)
    );

    let time_only_pubx = "PUBX,00,081350.00,4717.113210,N,00833.915187,E,546.589,TT,2.1,2.0,0.007,77.52,0.007,,0.92,1.19,0.77,9,0,0";
    update_nmea(&mut state, time_only_pubx, 5)?;
    let snapshot = state.snapshot(5);
    assert_eq!(
        snapshot.fix_mode.map(|fact| fact.value),
        Some(FixMode::TimeOnly)
    );
    assert_eq!(
        snapshot.position.map(|fact| fact.provenance.observed_at),
        Some(1)
    );
    assert_eq!(
        snapshot.altitude.map(|fact| fact.provenance.observed_at),
        Some(1)
    );
    assert_eq!(
        snapshot.velocity.map(|fact| fact.provenance.observed_at),
        Some(2)
    );
    Ok(())
}

#[test]
fn clear_and_ignored_messages_do_not_change_the_snapshot() -> TestResult {
    let mut state = Aggregator::default();
    update_nmea(&mut state, GGA, 1)?;
    let page = "GPGSV,1,1,01,03,03,111,00";
    update_nmea(&mut state, page, 2)?;
    let before = state.snapshot(2);
    assert!(before.position.is_some());
    assert!(before.gsv.is_some());

    update_nmea(&mut state, "GPTXT,01,01,02,hello", 3)?;
    update_ubx(&mut state, 0x05, 0x01, &[0x06, 0x01], 4)?;
    let after_ignored = state.snapshot(4);
    assert_eq!(after_ignored.position, before.position);
    assert_eq!(after_ignored.gsv, before.gsv);

    state.clear();
    let cleared = state.snapshot(5);
    assert!(cleared.position.is_none());
    assert!(cleared.time.is_none());
    assert!(cleared.gsv.is_none());
    Ok(())
}

#[test]
fn snapshot_omits_facts_older_than_the_stale_limit() -> TestResult {
    let config = StateConfig::default().with_stale_after_ticks(Some(10));
    let mut state = Aggregator::new(config);
    update_nmea(&mut state, GGA, 100)?;
    assert!(state.snapshot(110).position.is_some());
    let stale = state.snapshot(111);
    assert!(stale.position.is_none());
    assert!(stale.altitude.is_none());
    assert!(stale.dop.is_none());
    assert!(stale.time_of_day.is_none());
    assert!(stale.fix_mode.is_none());
    assert!(stale.satellites_used.is_none());

    update_nmea(&mut state, &rmc_with_time(10), 105)?;
    let fresh = state.snapshot(111);
    assert_eq!(
        fresh.position.map(|fact| fact.provenance.origin),
        Some(Origin::NmeaRmc)
    );
    assert!(fresh.time.is_some());
    assert!(fresh.time_of_day.is_some());
    assert!(state.snapshot(116).position.is_none());
    assert!(state.snapshot(116).time.is_none());
    Ok(())
}

#[test]
fn no_fix_keeps_previous_solution_and_accuracy_but_updates_other_facts() -> TestResult {
    let mut state = Aggregator::default();
    let valid = nav_pvt_payload();
    update_ubx(&mut state, 0x01, 0x07, &valid, 1)?;

    let mut no_fix = nav_pvt_payload();
    put_u8(&mut no_fix, 21, 0);
    put_u32(&mut no_fix, 40, 9_000);
    put_u32(&mut no_fix, 44, 9_000);
    update_ubx(&mut state, 0x01, 0x07, &no_fix, 2)?;

    let snapshot = state.snapshot(2);
    assert_eq!(
        snapshot.fix_mode.map(|fact| fact.value),
        Some(FixMode::NoFix)
    );
    let accuracy = snapshot.accuracy.ok_or("expected retained accuracy")?;
    assert_eq!(accuracy.provenance.observed_at, 1);
    assert!(near(accuracy.value.horizontal_m.unwrap_or(0.0), 2.0));
    assert!(near(accuracy.value.vertical_m.unwrap_or(0.0), 3.0));
    let position = snapshot.position.ok_or("expected retained position")?;
    assert_eq!(position.provenance.observed_at, 1);
    assert!(near(position.value.latitude.degrees(), 44.0));
    let velocity = snapshot.velocity.ok_or("expected retained velocity")?;
    assert_eq!(velocity.provenance.observed_at, 1);

    assert_eq!(
        snapshot.dop.map(|fact| fact.provenance.observed_at),
        Some(2)
    );
    assert_eq!(
        snapshot
            .satellites_used
            .map(|fact| fact.provenance.observed_at),
        Some(2)
    );
    assert_eq!(
        snapshot.time.map(|fact| fact.provenance.observed_at),
        Some(2)
    );
    Ok(())
}

#[test]
fn fix_mode_maps_nmea_quality_and_mode_indicators() -> TestResult {
    let gga_cases: [(u8, FixMode); 10] = [
        (0, FixMode::NoFix),
        (1, FixMode::Autonomous),
        (2, FixMode::Differential),
        (3, FixMode::Unknown),
        (4, FixMode::RtkFixed),
        (5, FixMode::RtkFloat),
        (6, FixMode::Estimated),
        (7, FixMode::Manual),
        (8, FixMode::Simulation),
        (9, FixMode::Unknown),
    ];
    for (quality, expected) in gga_cases {
        let mut state = Aggregator::default();
        let payload =
            format!("GPGGA,120000.00,4404.13993,N,12118.86023,W,{quality},08,1.01,10.0,M,0.0,M,,");
        update_nmea(&mut state, &payload, 1)?;
        assert_eq!(
            state.snapshot(1).fix_mode.map(|fact| fact.value),
            Some(expected),
            "GGA quality {quality}"
        );
    }

    let rmc_cases: [(char, FixMode); 8] = [
        ('A', FixMode::Autonomous),
        ('D', FixMode::Differential),
        ('E', FixMode::Estimated),
        ('F', FixMode::RtkFloat),
        ('M', FixMode::Manual),
        ('N', FixMode::NoFix),
        ('P', FixMode::Precise),
        ('R', FixMode::RtkFixed),
    ];
    for (mode, expected) in rmc_cases {
        let mut state = Aggregator::default();
        let payload =
            format!("GPRMC,120000.00,A,4404.13993,N,12118.86023,W,1.5,90.0,010120,,,{mode}");
        update_nmea(&mut state, &payload, 1)?;
        assert_eq!(
            state.snapshot(1).fix_mode.map(|fact| fact.value),
            Some(expected),
            "RMC mode {mode}"
        );
    }

    let mut simulator_state = Aggregator::default();
    update_nmea(
        &mut simulator_state,
        "GPRMC,120000.00,A,4404.13993,N,12118.86023,W,1.5,90.0,010120,,,S",
        1,
    )?;
    assert_eq!(
        simulator_state.snapshot(1).fix_mode.map(|fact| fact.value),
        Some(FixMode::Simulation)
    );

    let mut invalid_rmc_state = Aggregator::default();
    update_nmea(&mut invalid_rmc_state, INVALID_RMC, 1)?;
    assert_eq!(
        invalid_rmc_state
            .snapshot(1)
            .fix_mode
            .map(|fact| fact.value),
        Some(FixMode::NoFix)
    );

    let mut gll_state = Aggregator::default();
    update_nmea(
        &mut gll_state,
        "GNGLL,4404.14012,N,12118.85993,W,001037.00,A,R",
        1,
    )?;
    assert_eq!(
        gll_state.snapshot(1).fix_mode.map(|fact| fact.value),
        Some(FixMode::RtkFixed)
    );
    let mut invalid_gll_state = Aggregator::default();
    update_nmea(&mut invalid_gll_state, "GNGLL,,,,,,V,N", 1)?;
    assert_eq!(
        invalid_gll_state
            .snapshot(1)
            .fix_mode
            .map(|fact| fact.value),
        Some(FixMode::NoFix)
    );

    let mut gns_state = Aggregator::default();
    update_nmea(&mut gns_state, GNS, 1)?;
    assert_eq!(
        gns_state.snapshot(1).fix_mode.map(|fact| fact.value),
        Some(FixMode::Autonomous)
    );
    let mut gns_nofix_state = Aggregator::default();
    update_nmea(&mut gns_nofix_state, "GPGNS,120000.00,,,,,N,03,1.0,,", 1)?;
    let snapshot = gns_nofix_state.snapshot(1);
    assert_eq!(
        snapshot.fix_mode.map(|fact| fact.value),
        Some(FixMode::NoFix)
    );
    assert!(snapshot.position.is_none());
    assert_eq!(snapshot.satellites_used.map(|fact| fact.value), Some(3));
    Ok(())
}

#[test]
fn merged_fields_compare_against_their_own_provenance() -> TestResult {
    let mut state = Aggregator::default();
    update_ubx(&mut state, 0x01, 0x07, &nav_pvt_payload(), 100)?;

    let mut hnr = hnr_pvt_payload();
    put_u8(&mut hnr, 10, 1);
    update_ubx(&mut state, 0x28, 0x00, &hnr, 1)?;
    let velocity = state.snapshot(100).velocity.ok_or("expected velocity")?;
    assert!(near(velocity.value.speed_mps.unwrap_or(0.0), 9.0));
    assert!(near(velocity.value.course_deg.unwrap_or(0.0), 180.0));
    assert!(near(
        velocity.value.vertical_velocity_mps.unwrap_or(0.0),
        0.5
    ));

    let mut velned = nav_velned_payload();
    put_i32(&mut velned, 12, 90);
    update_ubx(&mut state, 0x01, 0x12, &velned, 50)?;
    let velocity = state
        .snapshot(100)
        .velocity
        .ok_or("expected merged velocity")?;
    assert!(near(velocity.value.speed_mps.unwrap_or(0.0), 10.0));
    assert!(near(velocity.value.course_deg.unwrap_or(0.0), 90.0));
    assert!(near(
        velocity.value.vertical_velocity_mps.unwrap_or(0.0),
        0.5
    ));
    assert_eq!(velocity.provenance.origin, Origin::UbxNavPvt);
    assert_eq!(velocity.provenance.observed_at, 100);
    Ok(())
}

#[test]
fn stale_limit_filters_retained_merged_fields() -> TestResult {
    let config = StateConfig::default().with_stale_after_ticks(Some(10));
    let mut state = Aggregator::new(config);
    update_nmea(&mut state, GGA, 100)?;
    let pubx_g3 = "PUBX,00,081350.00,4717.113210,N,00833.915187,E,546.589,G3,2.1,2.0,0.007,77.52,0.007,,0.92,1.19,0.77,9,0,0";
    update_nmea(&mut state, pubx_g3, 200)?;
    let snapshot = state.snapshot(205);
    let altitude = snapshot.altitude.ok_or("expected merged altitude")?;
    assert!(altitude.value.msl_m.is_none());
    assert!(altitude.value.geoid_separation_m.is_none());
    assert!(near(altitude.value.ellipsoid_m.unwrap_or(0.0), 546.589));
    assert_eq!(altitude.provenance.origin, Origin::NmeaPubxPosition);
    assert_eq!(altitude.provenance.observed_at, 200);
    Ok(())
}

#[test]
fn future_ticks_are_fresh_and_zero_limit_keeps_only_the_current_tick() -> TestResult {
    let config = StateConfig::default().with_stale_after_ticks(Some(0));
    let mut state = Aggregator::new(config);
    update_nmea(&mut state, GGA, 100)?;
    assert!(state.snapshot(100).position.is_some());
    assert!(state.snapshot(101).position.is_none());
    assert!(state.snapshot(50).position.is_some());
    Ok(())
}

#[test]
fn public_provenance_uses_arrival_order_for_same_source_ties() -> TestResult {
    let pubx_g3 = "PUBX,00,081350.00,4717.113210,N,00833.915187,E,546.589,G3,2.1,2.0,0.007,77.52,0.007,,0.92,1.19,0.77,9,0,0";
    let mut pubx_first = Aggregator::default();
    update_nmea(&mut pubx_first, pubx_g3, 10)?;
    update_nmea(&mut pubx_first, GSA, 10)?;
    let dop = pubx_first.snapshot(10).dop.ok_or("expected DOP")?;
    assert_eq!(dop.provenance.origin, Origin::NmeaGsa);
    assert!(near(dop.value.pdop.unwrap_or(0.0), 1.83));
    assert!(near(dop.value.hdop.unwrap_or(0.0), 1.09));
    assert!(near(dop.value.vdop.unwrap_or(0.0), 1.47));
    assert!(near(dop.value.tdop.unwrap_or(0.0), 0.77));

    let mut gsa_first = Aggregator::default();
    update_nmea(&mut gsa_first, GSA, 10)?;
    update_nmea(&mut gsa_first, pubx_g3, 10)?;
    let dop = gsa_first.snapshot(10).dop.ok_or("expected DOP")?;
    assert_eq!(dop.provenance.origin, Origin::NmeaPubxPosition);
    assert!(near(dop.value.pdop.unwrap_or(0.0), 1.83));
    assert!(near(dop.value.hdop.unwrap_or(0.0), 0.92));
    assert!(near(dop.value.vdop.unwrap_or(0.0), 1.19));
    assert!(near(dop.value.tdop.unwrap_or(0.0), 0.77));
    Ok(())
}

#[test]
fn nmea_gst_and_gbs_supply_accuracy_without_other_solution_facts() -> TestResult {
    let mut state = Aggregator::default();
    let gst = "GPGST,182141.000,15.5,15.3,7.2,21.8,0.9,0.5,0.8";
    update_nmea(&mut state, gst, 1)?;
    let snapshot = state.snapshot(1);
    let accuracy = snapshot.accuracy.ok_or("expected GST accuracy")?;
    assert_eq!(accuracy.provenance.origin, Origin::NmeaGst);
    assert_eq!(accuracy.provenance.observed_at, 1);
    assert!(near(accuracy.value.horizontal_m.unwrap_or(0.0), 15.3));
    assert!(near(accuracy.value.vertical_m.unwrap_or(0.0), 0.8));
    let time_of_day = snapshot.time_of_day.ok_or("expected GST time of day")?;
    assert_eq!(
        (
            time_of_day.value.hour(),
            time_of_day.value.minute(),
            time_of_day.value.second()
        ),
        (18, 21, 41)
    );
    assert!(snapshot.position.is_none());
    assert!(snapshot.altitude.is_none());
    assert!(snapshot.fix_mode.is_none());

    let gbs = "GPGBS,015509.00,1.5,2.5,3.5,12,0.1,4.5,0.5";
    update_nmea(&mut state, gbs, 2)?;
    let snapshot = state.snapshot(2);
    let accuracy = snapshot.accuracy.ok_or("expected GBS accuracy")?;
    assert_eq!(accuracy.provenance.origin, Origin::NmeaGbs);
    assert_eq!(accuracy.provenance.observed_at, 2);
    assert!(near(accuracy.value.horizontal_m.unwrap_or(0.0), 2.5));
    assert!(near(accuracy.value.vertical_m.unwrap_or(0.0), 3.5));
    let time_of_day = snapshot.time_of_day.ok_or("expected GBS time of day")?;
    assert_eq!(
        (
            time_of_day.value.hour(),
            time_of_day.value.minute(),
            time_of_day.value.second()
        ),
        (1, 55, 9)
    );
    assert!(snapshot.position.is_none());
    assert!(snapshot.fix_mode.is_none());

    // When the GST semi-major axis is empty, horizontal accuracy falls back
    // to the larger latitude/longitude 1-sigma error.
    let mut fallback = Aggregator::default();
    let gst_fallback = "GPGST,182141.000,15.5,,7.2,21.8,0.9,0.5,0.8";
    update_nmea(&mut fallback, gst_fallback, 1)?;
    let accuracy = fallback
        .snapshot(1)
        .accuracy
        .ok_or("expected fallback accuracy")?;
    assert!(near(accuracy.value.horizontal_m.unwrap_or(0.0), 0.9));
    assert!(near(accuracy.value.vertical_m.unwrap_or(0.0), 0.8));
    Ok(())
}

#[test]
fn fix_mode_maps_pubx_and_ubx_fix_types() -> TestResult {
    let pubx_cases: [(&str, FixMode); 8] = [
        ("NF", FixMode::NoFix),
        ("DR", FixMode::DeadReckoning),
        ("G2", FixMode::Autonomous),
        ("G3", FixMode::Autonomous),
        ("D2", FixMode::Differential),
        ("D3", FixMode::Differential),
        ("RK", FixMode::CombinedDeadReckoning),
        ("TT", FixMode::TimeOnly),
    ];
    for (code, expected) in pubx_cases {
        let mut state = Aggregator::default();
        let payload = format!(
            "PUBX,00,081350.00,4717.113210,N,00833.915187,E,546.589,{code},2.1,2.0,0.007,77.52,0.007,,0.92,1.19,0.77,9,0,0"
        );
        update_nmea(&mut state, &payload, 1)?;
        assert_eq!(
            state.snapshot(1).fix_mode.map(|fact| fact.value),
            Some(expected),
            "PUBX navStat {code}"
        );
    }

    let pvt_cases: [(u8, u8, FixMode); 10] = [
        (3, 0x01, FixMode::Autonomous),
        (2, 0x01, FixMode::Autonomous),
        (3, 0x03, FixMode::Differential),
        (3, 0x41, FixMode::RtkFloat),
        (3, 0x81, FixMode::RtkFixed),
        (3, 0x00, FixMode::NoFix),
        (5, 0x01, FixMode::TimeOnly),
        (1, 0x01, FixMode::DeadReckoning),
        (4, 0x01, FixMode::CombinedDeadReckoning),
        (9, 0x01, FixMode::Unknown),
    ];
    for (fix_type, flags, expected) in pvt_cases {
        let mut payload = nav_pvt_payload();
        put_u8(&mut payload, 20, fix_type);
        put_u8(&mut payload, 21, flags);
        let mut state = Aggregator::default();
        update_ubx(&mut state, 0x01, 0x07, &payload, 1)?;
        let snapshot = state.snapshot(1);
        assert_eq!(
            snapshot.fix_mode.map(|fact| fact.value),
            Some(expected),
            "NAV-PVT fix {fix_type} flags {flags:#04x}"
        );
        if matches!(expected, FixMode::NoFix | FixMode::TimeOnly) {
            assert!(
                snapshot.position.is_none(),
                "no solution for fix {fix_type} flags {flags:#04x}"
            );
            assert!(snapshot.velocity.is_none());
        }
    }

    let hnr_cases: [(u8, u8, FixMode); 4] = [
        (3, 0x01, FixMode::Autonomous),
        (3, 0x03, FixMode::Differential),
        (3, 0x00, FixMode::NoFix),
        (5, 0x01, FixMode::TimeOnly),
    ];
    for (fix_type, flags, expected) in hnr_cases {
        let mut payload = hnr_pvt_payload();
        put_u8(&mut payload, 16, fix_type);
        put_u8(&mut payload, 17, flags);
        let mut state = Aggregator::default();
        update_ubx(&mut state, 0x28, 0x00, &payload, 1)?;
        assert_eq!(
            state.snapshot(1).fix_mode.map(|fact| fact.value),
            Some(expected),
            "HNR-PVT fix {fix_type} flags {flags:#04x}"
        );
    }
    Ok(())
}
