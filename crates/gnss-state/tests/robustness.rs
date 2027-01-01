//! Hostile decoded-value and boundary tests for the state layer.

mod common;

use common::{
    nav_posllh_payload, nav_pvt_payload, nav_timegps_payload, put_i32, put_u8, update_ubx,
};
use gnss_state::{Aggregator, FixMode};

type TestResult = Result<(), String>;

#[test]
fn invalid_ubx_coordinates_are_ignored_without_dropping_other_facts() -> TestResult {
    let mut payload = nav_pvt_payload();
    put_i32(&mut payload, 24, -2_000_000_000);
    put_i32(&mut payload, 28, 1_000_000_000);
    let mut state = Aggregator::default();
    update_ubx(&mut state, 0x01, 0x07, &payload, 1)?;
    let snapshot = state.snapshot(1);
    assert!(snapshot.position.is_none());
    assert_eq!(
        snapshot.fix_mode.map(|fact| fact.value),
        Some(FixMode::Autonomous)
    );
    assert!(snapshot.altitude.is_some());
    assert!(snapshot.accuracy.is_some());
    assert!(snapshot.velocity.is_some());
    assert!(snapshot.time.is_some());

    let mut out_of_range = nav_pvt_payload();
    put_i32(&mut out_of_range, 28, i32::MAX);
    let mut second_state = Aggregator::default();
    update_ubx(&mut second_state, 0x01, 0x07, &out_of_range, 1)?;
    assert!(second_state.snapshot(1).position.is_none());
    Ok(())
}

#[test]
fn invalid_ubx_utc_fields_do_not_produce_time_facts() -> TestResult {
    let mut payload = nav_pvt_payload();
    put_u8(&mut payload, 6, 13);
    put_u8(&mut payload, 7, 40);
    put_u8(&mut payload, 8, 25);
    let mut state = Aggregator::default();
    update_ubx(&mut state, 0x01, 0x07, &payload, 1)?;
    let snapshot = state.snapshot(1);
    assert!(snapshot.time.is_none());
    assert!(snapshot.time_of_day.is_none());
    assert!(snapshot.position.is_some());
    assert_eq!(
        snapshot.fix_mode.map(|fact| fact.value),
        Some(FixMode::Autonomous)
    );
    Ok(())
}

#[test]
fn leap_second_civil_time_updates_time_of_day_only() -> TestResult {
    let mut payload = nav_pvt_payload();
    put_u8(&mut payload, 8, 23);
    put_u8(&mut payload, 9, 59);
    put_u8(&mut payload, 10, 60);
    let mut state = Aggregator::default();
    update_ubx(&mut state, 0x01, 0x07, &payload, 1)?;
    let snapshot = state.snapshot(1);
    assert!(snapshot.time.is_none());
    let time_of_day = snapshot
        .time_of_day
        .ok_or("expected leap-second time of day")?;
    assert_eq!(
        (
            time_of_day.value.hour(),
            time_of_day.value.minute(),
            time_of_day.value.second()
        ),
        (23, 59, 60)
    );
    assert!(snapshot.position.is_some());
    Ok(())
}

#[test]
fn position_only_message_leaves_fix_mode_and_time_unset() -> TestResult {
    let mut state = Aggregator::default();
    update_ubx(&mut state, 0x01, 0x02, &nav_posllh_payload(), 1)?;
    let snapshot = state.snapshot(1);
    assert!(snapshot.position.is_some());
    assert!(snapshot.altitude.is_some());
    assert!(snapshot.accuracy.is_some());
    assert!(snapshot.fix_mode.is_none());
    assert!(snapshot.time.is_none());
    assert!(snapshot.time_of_day.is_none());
    assert!(snapshot.velocity.is_none());
    assert!(snapshot.dop.is_none());
    assert!(snapshot.satellites_used.is_none());
    Ok(())
}

#[test]
fn out_of_range_gps_time_of_week_is_ignored() -> TestResult {
    let payload = nav_timegps_payload(0, 604_800_000, 0, 0x03);
    let mut state = Aggregator::default();
    update_ubx(&mut state, 0x01, 0x20, &payload, 1)?;
    let snapshot = state.snapshot(1);
    assert!(snapshot.time.is_none());
    assert!(snapshot.time_of_day.is_none());
    Ok(())
}
