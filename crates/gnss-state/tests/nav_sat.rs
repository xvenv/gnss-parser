//! UBX NAV-SAT satellite storage tests.

mod common;

use common::{nav_sat_payload, update_nmea, update_ubx};
use gnss_state::{Aggregator, Origin, StateConfig};

type TestResult = Result<(), String>;

const GGA: &str = "GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000";

#[test]
fn nav_sat_frame_is_stored_and_exposes_decoded_fields() -> TestResult {
    let mut state = Aggregator::default();
    update_ubx(&mut state, 0x01, 0x35, &nav_sat_payload(2), 1)?;
    let snapshot = state.snapshot(1);
    let nav_sat = snapshot.nav_sat.ok_or("expected NAV-SAT snapshot")?;
    assert_eq!(nav_sat.observed_at, 1);
    assert_eq!(nav_sat.satellites.len(), 2);

    let first = nav_sat
        .satellites
        .first()
        .ok_or("expected first satellite")?;
    assert_eq!(first.gnss_id, 0);
    assert_eq!(first.sv_id, 1);
    assert_eq!(first.cno_db_hz, 40);
    assert_eq!(first.elevation_deg, 30);
    assert_eq!(first.azimuth_deg, 100);
    // flags 0x3A: qualityInd = 0x3A & 0x07 = 2; svUsed = bit 3 set; health =
    // (0x3A >> 4) & 0x03 = 3.
    assert_eq!(first.quality_ind, 2);
    assert!(first.sv_used);
    assert_eq!(first.health, 3);

    let second = nav_sat
        .satellites
        .get(1)
        .ok_or("expected second satellite")?;
    assert_eq!(second.gnss_id, 1);
    assert_eq!(second.sv_id, 2);
    assert_eq!(second.cno_db_hz, 41);
    Ok(())
}

#[test]
fn empty_nav_sat_frame_stores_an_empty_list() -> TestResult {
    let mut state = Aggregator::default();
    update_ubx(&mut state, 0x01, 0x35, &nav_sat_payload(0), 1)?;
    let snapshot = state.snapshot(1);
    let nav_sat = snapshot.nav_sat.ok_or("expected NAV-SAT snapshot")?;
    assert!(nav_sat.satellites.is_empty());
    assert_eq!(nav_sat.observed_at, 1);
    Ok(())
}

#[test]
fn newer_tick_replaces_the_stored_frame() -> TestResult {
    let mut state = Aggregator::default();
    update_ubx(&mut state, 0x01, 0x35, &nav_sat_payload(1), 1)?;
    update_ubx(&mut state, 0x01, 0x35, &nav_sat_payload(3), 5)?;
    let nav_sat = state
        .snapshot(5)
        .nav_sat
        .ok_or("expected NAV-SAT snapshot")?;
    assert_eq!(nav_sat.observed_at, 5);
    assert_eq!(nav_sat.satellites.len(), 3);
    Ok(())
}

#[test]
fn older_tick_does_not_replace_a_newer_frame() -> TestResult {
    let mut state = Aggregator::default();
    update_ubx(&mut state, 0x01, 0x35, &nav_sat_payload(3), 10)?;
    update_ubx(&mut state, 0x01, 0x35, &nav_sat_payload(1), 4)?;
    let nav_sat = state
        .snapshot(10)
        .nav_sat
        .ok_or("expected NAV-SAT snapshot")?;
    assert_eq!(nav_sat.observed_at, 10);
    assert_eq!(nav_sat.satellites.len(), 3);
    Ok(())
}

#[test]
fn stale_nav_sat_frame_is_omitted_from_the_snapshot() -> TestResult {
    let config = StateConfig::default().with_stale_after_ticks(Some(3));
    let mut state = Aggregator::new(config);
    update_ubx(&mut state, 0x01, 0x35, &nav_sat_payload(2), 10)?;
    assert!(state.snapshot(12).nav_sat.is_some());
    assert!(state.snapshot(14).nav_sat.is_none());
    Ok(())
}

#[test]
fn frame_larger_than_the_entry_ceiling_is_ignored() -> TestResult {
    let config = StateConfig::default()
        .with_max_nav_sat_entries(2)
        .map_err(|error| error.to_string())?;
    let mut state = Aggregator::new(config);
    // A 3-satellite frame exceeds the ceiling of 2 and is ignored entirely.
    update_ubx(&mut state, 0x01, 0x35, &nav_sat_payload(3), 1)?;
    assert!(state.snapshot(1).nav_sat.is_none());
    // A frame within the ceiling is still accepted.
    update_ubx(&mut state, 0x01, 0x35, &nav_sat_payload(2), 2)?;
    let nav_sat = state
        .snapshot(2)
        .nav_sat
        .ok_or("expected NAV-SAT snapshot")?;
    assert_eq!(nav_sat.satellites.len(), 2);
    Ok(())
}

#[test]
fn nav_sat_does_not_change_gsv_or_other_facts() -> TestResult {
    let mut state = Aggregator::default();
    update_nmea(&mut state, GGA, 1)?;
    let before = state.snapshot(1);
    assert!(before.position.is_some());
    assert!(before.gsv.is_none());

    update_ubx(&mut state, 0x01, 0x35, &nav_sat_payload(2), 2)?;
    let after = state.snapshot(2);
    // NAV-SAT updates only nav_sat; position and GSV are unchanged.
    assert_eq!(
        after.position.map(|fact| fact.provenance.observed_at),
        before.position.map(|fact| fact.provenance.observed_at)
    );
    assert_eq!(after.gsv, before.gsv);
    assert!(after.nav_sat.is_some());
    Ok(())
}

#[test]
fn clear_resets_the_nav_sat_frame() -> TestResult {
    let mut state = Aggregator::default();
    update_ubx(&mut state, 0x01, 0x35, &nav_sat_payload(2), 1)?;
    assert!(state.snapshot(1).nav_sat.is_some());
    state.clear();
    assert!(state.snapshot(1).nav_sat.is_none());
    Ok(())
}

#[test]
fn nav_sat_origin_is_ubx() {
    assert_eq!(Origin::UbxNavSat.source(), gnss_state::Source::Ubx);
}
