//! Multi-page GSV assembly tests.

mod common;

use common::update_nmea;
use gnss_parser::nmea::TalkerId;
use gnss_state::{Aggregator, StateConfig};

type TestResult = Result<(), String>;

const PAGE1: &str = "GPGSV,3,1,11,03,03,111,00,04,15,270,00,06,01,010,00,13,06,292,00";
const PAGE2: &str = "GPGSV,3,2,11,14,25,170,00,16,57,208,39,18,67,296,40,19,40,246,00";
const PAGE3: &str = "GPGSV,3,3,11,22,42,067,42,24,14,311,43,27,05,244,00,,,,";
const GGA: &str = "GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000";

#[test]
fn gsv_pages_assemble_out_of_order_and_report_partial_then_complete() -> TestResult {
    let mut state = Aggregator::default();
    update_nmea(&mut state, PAGE2, 1)?;
    let snapshot = state.snapshot(1);
    let gsv = snapshot.gsv.ok_or("expected partial GSV")?;
    assert!(!gsv.complete);
    assert_eq!(gsv.groups.len(), 1);
    assert_eq!(gsv.satellites.len(), 4);
    let group = gsv.groups.first().ok_or("expected GSV group")?;
    assert_eq!(group.talker, TalkerId::Gps);
    assert_eq!(group.signal_id, None);
    assert_eq!(group.total_messages, 3);
    assert_eq!(group.pages_received, 1);
    assert_eq!(group.satellites_in_view, Some(11));
    assert!(!group.complete);
    let first = gsv.satellites.first().ok_or("expected satellite")?;
    assert_eq!(first.talker, TalkerId::Gps);
    assert_eq!(first.signal_id, None);
    assert_eq!(first.prn, 14);
    assert_eq!(first.elevation_deg, Some(25));
    assert_eq!(first.azimuth_deg, Some(170));
    assert_eq!(first.snr_db_hz, Some(0));
    assert_eq!(first.page_number, 2);
    assert_eq!(first.total_messages, 3);
    assert_eq!(first.observed_at, 1);

    update_nmea(&mut state, PAGE1, 2)?;
    let gsv = state.snapshot(2).gsv.ok_or("expected two-page GSV")?;
    assert!(!gsv.complete);
    assert_eq!(gsv.satellites.len(), 8);
    assert_eq!(
        gsv.satellites.first().map(|satellite| satellite.prn),
        Some(3)
    );
    assert_eq!(
        gsv.groups.first().map(|group| group.pages_received),
        Some(2)
    );

    update_nmea(&mut state, PAGE3, 3)?;
    let snapshot = state.snapshot(3);
    let gsv = snapshot.gsv.ok_or("expected complete GSV")?;
    assert!(gsv.complete);
    assert_eq!(gsv.satellites.len(), 11);
    let group = gsv.groups.first().ok_or("expected GSV group")?;
    assert_eq!(group.pages_received, 3);
    assert!(group.complete);
    assert_eq!(group.satellites_in_view, Some(11));
    let last = gsv.satellites.last().ok_or("expected last satellite")?;
    assert_eq!(last.prn, 27);
    assert_eq!(last.elevation_deg, Some(5));
    assert_eq!(last.azimuth_deg, Some(244));
    assert_eq!(last.page_number, 3);

    let updated_page2 = "GPGSV,3,2,11,14,26,171,05,16,57,208,39,18,67,296,40,19,40,246,00";
    update_nmea(&mut state, updated_page2, 4)?;
    let gsv = state.snapshot(4).gsv.ok_or("expected updated GSV")?;
    assert_eq!(gsv.satellites.len(), 11);
    assert!(gsv.complete);
    let updated = gsv
        .satellites
        .iter()
        .find(|satellite| satellite.page_number == 2 && satellite.prn == 14)
        .ok_or("expected updated page 2 satellite")?;
    assert_eq!(updated.elevation_deg, Some(26));
    assert_eq!(updated.azimuth_deg, Some(171));
    assert_eq!(updated.snr_db_hz, Some(5));
    assert_eq!(updated.observed_at, 4);

    // An older page for an already-stored slot is ignored.
    update_nmea(&mut state, PAGE1, 1)?;
    let gsv = state.snapshot(4).gsv.ok_or("expected GSV")?;
    let page1_satellite = gsv
        .satellites
        .iter()
        .find(|satellite| satellite.page_number == 1 && satellite.prn == 3)
        .ok_or("expected page 1 satellite")?;
    assert_eq!(page1_satellite.observed_at, 2);
    Ok(())
}

#[test]
fn gsv_groups_separate_talkers_and_signal_ids_in_deterministic_order() -> TestResult {
    let mut state = Aggregator::default();
    update_nmea(&mut state, "GPGSV,1,1,01,06,20,200,40", 1)?;
    update_nmea(&mut state, "GPGSV,1,1,01,05,10,100,30,1", 2)?;
    update_nmea(&mut state, "GLGSV,1,1,01,70,30,300,25", 3)?;
    let gsv = state.snapshot(3).gsv.ok_or("expected GSV")?;
    assert!(gsv.complete);
    assert_eq!(gsv.groups.len(), 3);
    let keys: Vec<(TalkerId, Option<u8>)> = gsv
        .groups
        .iter()
        .map(|group| (group.talker, group.signal_id))
        .collect();
    assert_eq!(
        keys,
        vec![
            (TalkerId::Glonass, None),
            (TalkerId::Gps, None),
            (TalkerId::Gps, Some(1)),
        ]
    );
    let prns: Vec<u8> = gsv
        .satellites
        .iter()
        .map(|satellite| satellite.prn)
        .collect();
    assert_eq!(prns, vec![70, 6, 5]);
    assert_eq!(
        gsv.satellites
            .get(2)
            .and_then(|satellite| satellite.signal_id),
        Some(1)
    );
    Ok(())
}

#[test]
fn gsv_total_messages_change_resets_the_group() -> TestResult {
    let mut state = Aggregator::default();
    update_nmea(
        &mut state,
        "GPGSV,2,1,05,01,10,100,30,02,20,200,40,03,30,300,50,04,40,040,60",
        1,
    )?;
    update_nmea(&mut state, "GPGSV,2,2,05,05,50,050,70", 2)?;
    let gsv = state.snapshot(2).gsv.ok_or("expected complete GSV")?;
    assert!(gsv.complete);
    assert_eq!(gsv.satellites.len(), 5);
    assert_eq!(
        gsv.groups.first().map(|group| group.total_messages),
        Some(2)
    );

    update_nmea(&mut state, "GPGSV,1,1,01,09,10,100,30", 3)?;
    let gsv = state.snapshot(3).gsv.ok_or("expected reset GSV")?;
    assert!(gsv.complete);
    assert_eq!(gsv.groups.len(), 1);
    let group = gsv.groups.first().ok_or("expected GSV group")?;
    assert_eq!(group.total_messages, 1);
    assert_eq!(group.pages_received, 1);
    assert_eq!(gsv.satellites.len(), 1);
    assert_eq!(
        gsv.satellites.first().map(|satellite| satellite.prn),
        Some(9)
    );
    Ok(())
}

#[test]
fn gsv_older_different_total_page_does_not_reset_newer_pages() -> TestResult {
    let mut state = Aggregator::default();
    update_nmea(&mut state, PAGE1, 100)?;
    update_nmea(&mut state, PAGE2, 101)?;
    update_nmea(&mut state, PAGE3, 102)?;
    update_nmea(&mut state, "GPGSV,2,1,01,99,10,100,30", 50)?;
    let gsv = state.snapshot(102).gsv.ok_or("expected complete GSV")?;
    assert!(gsv.complete);
    assert_eq!(gsv.satellites.len(), 11);
    let group = gsv.groups.first().ok_or("expected GSV group")?;
    assert_eq!(group.total_messages, 3);
    assert_eq!(group.pages_received, 3);

    let config = StateConfig::default().with_stale_after_ticks(Some(10));
    let mut limited = Aggregator::new(config);
    update_nmea(&mut limited, PAGE1, 100)?;
    update_nmea(&mut limited, PAGE2, 101)?;
    update_nmea(&mut limited, PAGE3, 102)?;
    update_nmea(&mut limited, "GPGSV,2,1,01,99,10,100,30", 50)?;
    let gsv = limited.snapshot(102).gsv.ok_or("expected fresh GSV")?;
    assert!(gsv.complete);
    assert_eq!(gsv.satellites.len(), 11);
    Ok(())
}

#[test]
fn gsv_stale_groups_free_slots_for_new_groups() -> TestResult {
    let config = StateConfig::default()
        .with_max_gsv_groups(1)
        .map_err(|error| format!("{error:?}"))?
        .with_stale_after_ticks(Some(10));
    let mut state = Aggregator::new(config);
    update_nmea(&mut state, "GPGSV,1,1,01,06,20,200,40", 100)?;
    update_nmea(&mut state, "GLGSV,1,1,01,70,30,300,25", 105)?;
    let gsv = state.snapshot(105).gsv.ok_or("expected GPGSV")?;
    assert_eq!(gsv.groups.len(), 1);
    assert_eq!(
        gsv.satellites.first().map(|satellite| satellite.prn),
        Some(6)
    );

    update_nmea(&mut state, "GLGSV,1,1,01,70,30,300,25", 120)?;
    let gsv = state.snapshot(120).gsv.ok_or("expected GLGSV")?;
    assert_eq!(gsv.groups.len(), 1);
    assert_eq!(
        gsv.groups.first().map(|group| group.talker),
        Some(TalkerId::Glonass)
    );
    assert_eq!(
        gsv.satellites.first().map(|satellite| satellite.prn),
        Some(70)
    );
    Ok(())
}

#[test]
fn gsv_empty_page_is_complete_with_no_satellites() -> TestResult {
    let mut state = Aggregator::default();
    update_nmea(&mut state, "GPGSV,1,1,00,,,,", 1)?;
    let gsv = state.snapshot(1).gsv.ok_or("expected empty GSV")?;
    assert!(gsv.complete);
    assert!(gsv.satellites.is_empty());
    let group = gsv.groups.first().ok_or("expected GSV group")?;
    assert!(group.complete);
    assert_eq!(group.satellites_in_view, Some(0));
    Ok(())
}

#[test]
fn gsv_stale_pages_are_filtered_by_the_age_limit() -> TestResult {
    let config = StateConfig::default().with_stale_after_ticks(Some(10));
    let mut state = Aggregator::new(config);
    update_nmea(
        &mut state,
        "GPGSV,2,1,05,01,10,100,30,02,20,200,40,03,30,300,50,04,40,040,60",
        100,
    )?;
    update_nmea(&mut state, "GPGSV,2,2,05,05,50,050,70", 105)?;

    let gsv = state.snapshot(110).gsv.ok_or("expected fresh GSV")?;
    assert!(gsv.complete);
    assert_eq!(gsv.satellites.len(), 5);

    let partial = state.snapshot(111).gsv.ok_or("expected partial GSV")?;
    assert!(!partial.complete);
    assert_eq!(partial.satellites.len(), 1);
    let group = partial.groups.first().ok_or("expected GSV group")?;
    assert_eq!(group.pages_received, 1);
    assert_eq!(group.total_messages, 2);

    assert!(state.snapshot(116).gsv.is_none());
    Ok(())
}

#[test]
fn max_gsv_groups_bounds_new_groups_while_existing_groups_update() -> TestResult {
    let config = StateConfig::default()
        .with_max_gsv_groups(1)
        .map_err(|error| format!("{error:?}"))?;
    let mut state = Aggregator::new(config);
    update_nmea(&mut state, "GPGSV,1,1,01,06,20,200,40", 1)?;
    update_nmea(&mut state, "GLGSV,1,1,01,70,30,300,25", 2)?;
    let gsv = state.snapshot(2).gsv.ok_or("expected GSV")?;
    assert_eq!(gsv.groups.len(), 1);
    assert_eq!(gsv.satellites.len(), 1);
    assert_eq!(
        gsv.satellites.first().map(|satellite| satellite.prn),
        Some(6)
    );

    update_nmea(&mut state, "GPGSV,1,1,01,07,25,250,45", 3)?;
    let gsv = state.snapshot(3).gsv.ok_or("expected updated GSV")?;
    assert_eq!(gsv.groups.len(), 1);
    assert_eq!(
        gsv.satellites.first().map(|satellite| satellite.prn),
        Some(7)
    );
    Ok(())
}

#[test]
fn gsv_pages_do_not_change_other_facts() -> TestResult {
    let mut state = Aggregator::default();
    update_nmea(&mut state, GGA, 1)?;
    let before = state.snapshot(1);
    assert!(before.position.is_some());
    assert!(before.gsv.is_none());
    update_nmea(&mut state, PAGE1, 2)?;
    let after = state.snapshot(2);
    assert_eq!(after.position, before.position);
    assert_eq!(after.altitude, before.altitude);
    assert_eq!(after.dop, before.dop);
    assert!(after.gsv.is_some());
    Ok(())
}
