//! Streaming NMEA coverage: chunk invariance, resynchronization, capacity,
//! work budget, statistics, policies, and `finish`.

use gnss_parser::checksum::nmea_checksum;
use gnss_parser::{
    ChecksumPolicy, Error, FieldPolicy, LimitKind, Limits, Message, ParserConfig, Protocol,
    ProtocolMode, Stats, StreamParser,
};

type TestResult = Result<(), String>;

#[derive(Debug, Clone, PartialEq, Eq)]
enum Event {
    Frame(Vec<u8>),
    Error(Error),
    Other,
}

fn convert(event: Result<Message<'_>, Error>) -> Event {
    match event {
        Ok(Message::Nmea(nmea)) => Event::Frame(nmea.raw().to_vec()),
        Ok(_) => Event::Other,
        Err(error) => Event::Error(error),
    }
}

fn observe<const CAP: usize>(
    parser: &mut StreamParser<CAP>,
    chunks: &[&[u8]],
    finish: bool,
) -> Vec<Event> {
    let mut events = Vec::new();
    for chunk in chunks {
        parser.feed(chunk, |event| events.push(convert(event)));
    }
    if finish {
        parser.finish(|event| events.push(convert(event)));
    }
    events
}

fn frame(payload: &str, terminator: &str) -> Vec<u8> {
    let checksum = nmea_checksum(payload.as_bytes());
    format!("${payload}*{checksum:02X}{terminator}").into_bytes()
}

fn has_frame(events: &[Event], raw: &[u8]) -> bool {
    events
        .iter()
        .any(|event| matches!(event, Event::Frame(bytes) if bytes == raw))
}

const GGA_PAYLOAD: &str =
    "GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000";
const RMC_PAYLOAD: &str = "GPRMC,001031.00,A,4404.13993,N,12118.86023,W,0.146,,100117,,,A";
const SHORT_PAYLOAD: &str = "GPXYZ";
const PUBX_00_PAYLOAD: &str = "PUBX,00,081350.00,4717.113210,N,00833.915187,E,546.589,G3,2.1,2.0,0.007,77.52,0.007,,0.92,1.19,0.77,9,0,0";
const PUBX_03_PAYLOAD: &str = "PUBX,03,11,23,-,,,45,010,29,-,,,46,013,07,-,,,42,015,08,U,067,31,42,025,10,U,195,33,46,026,18,U,326,08,39,026,17,-,,,32,015,26,U,306,66,48,025,27,U,073,10,36,026,28,U,089,61,46,024,15,-,,,39,014";
const PUBX_04_PAYLOAD: &str = "PUBX,04,073731.00,091202,113851.00,1196,15D,1930035,-2660.664,43,";

#[test]
fn default_parser_config_is_strict() {
    let parser = StreamParser::<8192>::default();
    assert_eq!(parser.config(), ParserConfig::default());
    assert_eq!(parser.config().checksum_policy(), ChecksumPolicy::Required);
    assert_eq!(parser.config().field_policy(), FieldPolicy::Strict);
    assert_eq!(parser.config().protocol_mode(), ProtocolMode::Auto);
    assert_eq!(parser.stats(), Stats::default());
}

#[test]
fn stream_with_noise_errors_and_all_terminators_is_chunk_invariant() -> TestResult {
    let gga = frame(GGA_PAYLOAD, "\r\n");
    let rmc = frame(RMC_PAYLOAD, "\n");
    let zda = frame("GPZDA,160012.71,11,03,2004,-1,00", "\r");
    let unknown = frame("GPXYZ,1,2,3", "\r\n");
    let proprietary = frame("PUBX,00", "\r\n");
    let bad_checksum = b"$GPXYZ,1,2,3*00\r\n".to_vec();
    let bad_field = frame("GPGGA,000000.00,,,,,1,00,99.99,,,,,,", "\r\n");
    // The first candidate fails its checksum; rescanning reaches a valid GGA.
    let recoverable = {
        let mut bytes = b"$X$".to_vec();
        bytes.extend_from_slice(gga.get(1..).unwrap_or(&[]));
        bytes
    };
    let trailing_partial = b"$GPGGA,092725".to_vec();

    let mut stream = Vec::new();
    stream.extend_from_slice(b"noise ");
    stream.extend_from_slice(&gga);
    stream.extend_from_slice(b"garbage");
    stream.extend_from_slice(&bad_checksum);
    stream.extend_from_slice(&unknown);
    stream.extend_from_slice(&rmc);
    stream.extend_from_slice(&proprietary);
    stream.extend_from_slice(&zda);
    stream.extend_from_slice(&bad_field);
    stream.extend_from_slice(&recoverable);
    stream.extend_from_slice(&trailing_partial);

    let mut parser = StreamParser::<8192>::default();
    let whole_events = observe(&mut parser, &[&stream], true);
    let whole_stats = parser.stats();

    // Structural expectation for the whole stream.
    let frames: Vec<&[u8]> = whole_events
        .iter()
        .filter_map(|event| match event {
            Event::Frame(raw) => Some(raw.as_slice()),
            Event::Error(_) | Event::Other => None,
        })
        .collect();
    assert_eq!(
        frames,
        vec![
            gga.as_slice(),
            unknown.as_slice(),
            rmc.as_slice(),
            proprietary.as_slice(),
            zda.as_slice(),
            gga.as_slice(),
        ]
    );
    let errors: Vec<Error> = whole_events
        .iter()
        .filter_map(|event| match event {
            Event::Error(error) => Some(*error),
            Event::Frame(_) | Event::Other => None,
        })
        .collect();
    assert_eq!(
        errors,
        vec![
            Error::ChecksumMismatch {
                protocol: Protocol::Nmea,
                expected: 0x50,
                actual: 0x00,
            },
            Error::MalformedField {
                protocol: Protocol::Nmea,
                field: 2,
            },
            Error::ChecksumMismatch {
                protocol: Protocol::Nmea,
                expected: 0x27,
                actual: 0x5B,
            },
            Error::Truncated {
                protocol: Protocol::Nmea,
                needed: trailing_partial.len().saturating_add(1),
                available: trailing_partial.len(),
            },
        ]
    );
    assert_eq!(whole_stats.valid_frames(), 6);
    assert_eq!(whole_stats.unknown_messages(), 1);
    assert_eq!(whole_stats.checksum_failures(), 2);
    assert_eq!(whole_stats.malformed_frames(), 2);
    assert_eq!(whole_stats.too_long_frames(), 0);
    assert!(whole_stats.skipped_noise_bytes() > 0);
    assert!(whole_stats.resync_work_bytes() > 0);

    // Every two-way split produces the same events and statistics.
    for split in 0..=stream.len() {
        let Some((head, tail)) = stream.split_at_checked(split) else {
            return Err(format!("split {split} out of range"));
        };
        let mut parser = StreamParser::<8192>::default();
        let events = observe(&mut parser, &[head, tail], true);
        assert_eq!(events, whole_events, "events differ at split {split}");
        assert_eq!(parser.stats(), whole_stats, "stats differ at split {split}");
    }

    // One-byte chunks also produce the same result.
    let chunks: Vec<&[u8]> = stream.chunks(1).collect();
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &chunks, true);
    assert_eq!(events, whole_events, "events differ for one-byte chunks");
    assert_eq!(
        parser.stats(),
        whole_stats,
        "stats differ for one-byte chunks"
    );
    Ok(())
}

#[test]
fn multiple_frames_in_one_chunk_are_decoded_in_order() -> TestResult {
    let gga = frame(GGA_PAYLOAD, "\r\n");
    let rmc = frame(RMC_PAYLOAD, "\r\n");
    let unknown = frame("GPXYZ,1,2,3", "\r\n");
    let proprietary = frame("PUBX,00", "\r\n");
    let mut stream = Vec::new();
    stream.extend_from_slice(&gga);
    stream.extend_from_slice(&rmc);
    stream.extend_from_slice(&unknown);
    stream.extend_from_slice(&proprietary);

    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&stream], false);
    assert_eq!(
        events,
        vec![
            Event::Frame(gga),
            Event::Frame(rmc),
            Event::Frame(unknown),
            Event::Frame(proprietary),
        ]
    );
    assert_eq!(parser.stats().valid_frames(), 4);
    assert_eq!(parser.stats().unknown_messages(), 1);
    assert_eq!(parser.stats().skipped_noise_bytes(), 0);
    assert_eq!(parser.stats().resync_work_bytes(), 0);
    Ok(())
}

#[test]
fn resynchronization_continues_after_a_checksum_failure() -> TestResult {
    let bad = b"$GPXYZ,1,2,3*00\r\n".to_vec();
    let good = frame(GGA_PAYLOAD, "\r\n");
    let mut stream = Vec::new();
    stream.extend_from_slice(b"ab");
    stream.extend_from_slice(&bad);
    stream.extend_from_slice(&good);

    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&stream], false);
    assert_eq!(
        events,
        vec![
            Event::Error(Error::ChecksumMismatch {
                protocol: Protocol::Nmea,
                expected: 0x50,
                actual: 0x00,
            }),
            Event::Frame(good),
        ]
    );
    let stats = parser.stats();
    assert_eq!(stats.valid_frames(), 1);
    assert_eq!(stats.checksum_failures(), 1);
    assert_eq!(stats.malformed_frames(), 0);
    // Two leading noise bytes, then the failed candidate's bytes after `$`.
    assert_eq!(
        stats.skipped_noise_bytes(),
        u64::try_from(2usize.saturating_add(bad.len().saturating_sub(1))).unwrap_or(u64::MAX)
    );
    Ok(())
}

#[test]
fn resynchronization_continues_after_a_decode_failure() -> TestResult {
    let bad = frame("GPGGA,000000.00,,,,,1,00,99.99,,,,,,", "\r\n");
    let good = frame(SHORT_PAYLOAD, "\r\n");
    let mut stream = Vec::new();
    stream.extend_from_slice(&bad);
    stream.extend_from_slice(&good);

    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&stream], false);
    assert_eq!(
        events,
        vec![
            Event::Error(Error::MalformedField {
                protocol: Protocol::Nmea,
                field: 2,
            }),
            Event::Frame(good),
        ]
    );
    let stats = parser.stats();
    assert_eq!(stats.valid_frames(), 1);
    assert_eq!(stats.malformed_frames(), 1);
    assert_eq!(stats.checksum_failures(), 0);
    Ok(())
}

#[test]
fn crlf_split_between_cr_and_lf_keeps_the_full_terminator() -> TestResult {
    let gga = frame(GGA_PAYLOAD, "\r\n");
    let Some(cr_position) = gga.iter().position(|&byte| byte == b'\r') else {
        return Err("expected a CR in the frame".to_string());
    };
    let split_position = cr_position.saturating_add(1);
    let Some((head, tail)) = gga.split_at_checked(split_position) else {
        return Err("split out of range".to_string());
    };
    assert_eq!(tail, b"\n");

    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[head, tail], false);
    assert_eq!(events, vec![Event::Frame(gga)]);
    assert_eq!(parser.stats().skipped_noise_bytes(), 0);
    assert_eq!(parser.stats().valid_frames(), 1);
    Ok(())
}

#[test]
fn cr_at_capacity_is_resolved_by_the_next_byte_or_finish() -> TestResult {
    // `short` is 11 bytes: `$GPXYZ*HH\r\n`. With CAP = 10 the buffer fills with
    // the first ten bytes and ends in CR at the capacity boundary.
    let short = frame(SHORT_PAYLOAD, "\r\n");
    let Some((head, tail)) = short.split_at_checked(10) else {
        return Err("short frame is 11 bytes".to_string());
    };
    assert_eq!(tail, b"\n");
    let short_cr = frame(SHORT_PAYLOAD, "\r");
    assert_eq!(short_cr.len(), 10);

    // An LF after the capacity-boundary CR would exceed the bound; the LF is
    // not consumed, the candidate fails, and the remaining bytes are noised.
    let expected = Event::Error(Error::LimitExceeded {
        limit: LimitKind::MaxNmeaBytes,
        value: 11,
        maximum: 10,
    });
    for chunks in [vec![short.as_slice()], vec![head, tail]] {
        let mut parser = StreamParser::<10>::default();
        let events = observe(&mut parser, &chunks, true);
        assert_eq!(events, vec![expected.clone()]);
        let stats = parser.stats();
        assert_eq!(stats.too_long_frames(), 1);
        assert_eq!(stats.valid_frames(), 0);
        assert_eq!(stats.skipped_noise_bytes(), 10);
        assert_eq!(stats.resync_work_bytes(), 10);
    }

    // At finish, a CR at the capacity boundary terminates the sentence.
    let mut parser = StreamParser::<10>::default();
    let events = observe(&mut parser, &[head], true);
    assert_eq!(events, vec![Event::Frame(head.to_vec())]);
    assert_eq!(parser.stats().valid_frames(), 1);
    assert_eq!(parser.stats().skipped_noise_bytes(), 0);

    // A non-LF byte makes the CR a complete terminator; the next sentence is
    // decoded normally even though the first sentence ended at capacity.
    let mut parser = StreamParser::<10>::default();
    let events = observe(&mut parser, &[head, &short_cr], true);
    assert_eq!(
        events,
        vec![Event::Frame(head.to_vec()), Event::Frame(short_cr.clone()),]
    );
    let stats = parser.stats();
    assert_eq!(stats.valid_frames(), 2);
    assert_eq!(stats.too_long_frames(), 0);
    assert_eq!(stats.skipped_noise_bytes(), 0);
    Ok(())
}

#[test]
fn checksum_policies_apply_to_the_stream() -> TestResult {
    let missing = format!("${GGA_PAYLOAD}\r\n").into_bytes();
    let wrong = format!("${GGA_PAYLOAD}*00\r\n").into_bytes();

    let mut required = StreamParser::<8192>::default();
    let events = observe(&mut required, &[&missing], false);
    assert_eq!(
        events,
        vec![Event::Error(Error::MissingChecksum {
            protocol: Protocol::Nmea,
        })]
    );
    assert_eq!(required.stats().checksum_failures(), 1);
    assert_eq!(required.stats().valid_frames(), 0);

    let optional_config = ParserConfig::new().with_checksum_policy(ChecksumPolicy::Optional);
    let mut optional = StreamParser::<8192>::new(optional_config);
    let events = observe(&mut optional, &[&missing], false);
    assert_eq!(events.len(), 1);
    assert!(matches!(events.first(), Some(Event::Frame(_))));

    let ignore_config = ParserConfig::new().with_checksum_policy(ChecksumPolicy::Ignore);
    let mut ignore = StreamParser::<8192>::new(ignore_config);
    let events = observe(&mut ignore, &[&wrong], false);
    assert_eq!(events.len(), 1);
    assert!(matches!(events.first(), Some(Event::Frame(_))));
    assert_eq!(ignore.stats().checksum_failures(), 0);
    Ok(())
}

#[test]
fn field_policy_controls_extra_fields_in_the_stream() -> TestResult {
    let extra = frame(
        "GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000,99",
        "\r\n",
    );

    let mut strict = StreamParser::<8192>::default();
    let events = observe(&mut strict, &[&extra], false);
    assert_eq!(
        events,
        vec![Event::Error(Error::ExtraField {
            protocol: Protocol::Nmea,
            field: 15,
        })]
    );
    assert_eq!(strict.stats().malformed_frames(), 1);

    let mut lenient =
        StreamParser::<8192>::new(ParserConfig::new().with_field_policy(FieldPolicy::Lenient));
    let events = observe(&mut lenient, &[&extra], false);
    assert_eq!(events, vec![Event::Frame(extra)]);
    assert_eq!(lenient.stats().valid_frames(), 1);
    Ok(())
}

#[test]
fn finish_reports_only_a_pending_incomplete_frame() -> TestResult {
    let partial = b"$GPGGA,092725";
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[partial], true);
    assert_eq!(
        events,
        vec![Event::Error(Error::Truncated {
            protocol: Protocol::Nmea,
            needed: partial.len().saturating_add(1),
            available: partial.len(),
        })]
    );
    assert_eq!(parser.stats().malformed_frames(), 1);

    // A fresh finish on the emptied parser emits nothing.
    let mut after = Vec::new();
    parser.finish(|event| after.push(convert(event)));
    assert!(after.is_empty());

    // A buffered CR-terminated sentence is completed by finish.
    let zda = frame("GPZDA,160012.71,11,03,2004,-1,00", "\r");
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&zda], true);
    assert_eq!(events, vec![Event::Frame(zda)]);
    assert_eq!(parser.stats().valid_frames(), 1);

    // A complete frame followed by finish emits nothing extra.
    let gga = frame(GGA_PAYLOAD, "\r\n");
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&gga], true);
    assert_eq!(events, vec![Event::Frame(gga)]);

    // Empty parser with finish emits nothing.
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[], true);
    assert!(events.is_empty());
    assert_eq!(parser.stats(), Stats::default());

    // The parser accepts new data after finish.
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[b"$GPGGA,1"], true);
    assert_eq!(
        events,
        vec![Event::Error(Error::Truncated {
            protocol: Protocol::Nmea,
            needed: 9,
            available: 8,
        })]
    );
    let short = frame(SHORT_PAYLOAD, "\r\n");
    let events = observe(&mut parser, &[&short], true);
    assert_eq!(events, vec![Event::Frame(short)]);
    Ok(())
}

#[test]
fn empty_chunks_do_not_change_the_event_sequence() -> TestResult {
    let gga = frame(GGA_PAYLOAD, "\r\n");
    let Some(middle) = gga.len().checked_div(2) else {
        return Err("unable to split".to_string());
    };
    let Some((head, tail)) = gga.split_at_checked(middle) else {
        return Err("split out of range".to_string());
    };
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[b"", head, b"", tail, b""], false);
    assert_eq!(events, vec![Event::Frame(gga)]);
    assert_eq!(parser.stats().valid_frames(), 1);
    assert_eq!(parser.stats().skipped_noise_bytes(), 0);
    Ok(())
}

#[test]
fn capacity_bounds_the_assembled_frame_and_reports_a_limit_error() -> TestResult {
    let gga = frame(GGA_PAYLOAD, "\r\n");
    let short = frame(SHORT_PAYLOAD, "\r\n");
    let mut stream = Vec::new();
    stream.extend_from_slice(&gga);
    stream.extend_from_slice(&short);

    let mut parser = StreamParser::<32>::default();
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(
        events.first(),
        Some(&Event::Error(Error::LimitExceeded {
            limit: LimitKind::MaxNmeaBytes,
            value: 33,
            maximum: 32,
        }))
    );
    assert!(has_frame(&events, &short));
    let stats = parser.stats();
    assert_eq!(stats.too_long_frames(), 1);
    assert_eq!(stats.valid_frames(), 1);
    Ok(())
}

#[test]
fn configured_nmea_limit_bounds_the_stream_and_accepts_short_frames() -> TestResult {
    let long_payload = format!("GPXYZ,{}", "A".repeat(300));
    let long = frame(&long_payload, "\r\n");
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&long], true);
    assert_eq!(
        events,
        vec![Event::Error(Error::LimitExceeded {
            limit: LimitKind::MaxNmeaBytes,
            value: 257,
            maximum: 256,
        })]
    );
    let stats = parser.stats();
    assert_eq!(stats.too_long_frames(), 1);
    assert_eq!(stats.valid_frames(), 0);
    assert_eq!(
        stats.skipped_noise_bytes(),
        u64::try_from(long.len().saturating_sub(1)).unwrap_or(u64::MAX)
    );

    let Ok(limits) = Limits::default().with_max_nmea_bytes(82) else {
        return Err("82 is a valid limit".to_string());
    };
    let config = ParserConfig::new().with_limits(limits);
    let mut parser = StreamParser::<8192>::new(config);
    let short = frame(SHORT_PAYLOAD, "\r\n");
    let events = observe(&mut parser, &[&short], false);
    assert_eq!(events, vec![Event::Frame(short)]);
    assert_eq!(parser.stats().valid_frames(), 1);
    Ok(())
}

#[test]
fn resync_work_budget_reports_exceeded_and_resets() -> TestResult {
    let bad = b"$GPXYZ,1,2,3*00\r\n".to_vec();
    let short = frame(SHORT_PAYLOAD, "\r\n");
    let mut stream = Vec::new();
    stream.extend_from_slice(&bad);
    stream.extend_from_slice(&short);

    let Ok(limits) = Limits::default().with_max_resync_work_bytes(1) else {
        return Err("1 is a valid work budget".to_string());
    };
    let config = ParserConfig::new().with_limits(limits);
    let mut parser = StreamParser::<8192>::new(config);
    let events = observe(&mut parser, &[&stream], false);
    assert_eq!(events.len(), 3);
    assert_eq!(
        events.first(),
        Some(&Event::Error(Error::ChecksumMismatch {
            protocol: Protocol::Nmea,
            expected: 0x50,
            actual: 0x00,
        }))
    );
    assert_eq!(
        events.get(1),
        Some(&Event::Error(Error::ScanWorkExceeded { budget: 1 }))
    );
    assert!(has_frame(&events, &short));
    let stats = parser.stats();
    assert_eq!(stats.checksum_failures(), 1);
    assert_eq!(stats.valid_frames(), 1);
    assert_eq!(
        stats.resync_work_bytes(),
        u64::try_from(bad.len()).unwrap_or(u64::MAX)
    );

    // With the default budget the same stream produces no work error.
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&stream], false);
    assert_eq!(events.len(), 2);
    assert_eq!(
        events.first(),
        Some(&Event::Error(Error::ChecksumMismatch {
            protocol: Protocol::Nmea,
            expected: 0x50,
            actual: 0x00,
        }))
    );
    assert!(has_frame(&events, &short));
    Ok(())
}

#[test]
fn overlapping_candidates_stay_within_the_default_work_budget() -> TestResult {
    // A hostile run of failing candidates with nested `$` bytes.
    let mut stream = Vec::new();
    for _ in 0..64 {
        stream.extend_from_slice(b"$");
    }
    stream.extend_from_slice(b"\r\n");
    let good = frame(SHORT_PAYLOAD, "\r\n");
    stream.extend_from_slice(&good);

    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&stream], true);
    assert!(has_frame(&events, &good));
    assert!(
        parser.stats().resync_work_bytes()
            <= (Limits::default().max_resync_work_bytes() as u64).saturating_add(256)
    );
    Ok(())
}

#[test]
fn pinned_nmea_mode_and_auto_mode_both_decode_nmea() -> TestResult {
    let gga = frame(GGA_PAYLOAD, "\r\n");
    let pinned = ParserConfig::new().with_protocol_mode(ProtocolMode::Nmea);
    let mut parser = StreamParser::<8192>::new(pinned);
    assert_eq!(parser.config().protocol_mode(), ProtocolMode::Nmea);
    let events = observe(&mut parser, &[&gga], false);
    assert_eq!(events.len(), 1);
    assert!(has_frame(&events, &gga));

    let mut parser = StreamParser::<8192>::default();
    assert_eq!(parser.config().protocol_mode(), ProtocolMode::Auto);
    let events = observe(&mut parser, &[&gga], false);
    assert_eq!(events.len(), 1);
    assert!(has_frame(&events, &gga));
    Ok(())
}

#[test]
fn non_frame_start_bytes_are_counted_as_noise() -> TestResult {
    let gga = frame(GGA_PAYLOAD, "\r\n");
    let mut stream = Vec::new();
    // `0xB5` alone (not followed by `0x62`) cannot start a UBX candidate, so
    // every byte before `$` is noise in automatic mode.
    stream.extend_from_slice(&[0x00, 0xFF, 0xB5, 0x00, b'X']);
    stream.extend_from_slice(&gga);

    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&stream], false);
    assert_eq!(events, vec![Event::Frame(gga)]);
    assert_eq!(parser.stats().skipped_noise_bytes(), 5);
    Ok(())
}

#[test]
fn zero_capacity_parser_skips_every_byte_as_noise() -> TestResult {
    let gga = frame(GGA_PAYLOAD, "\r\n");
    let mut parser = StreamParser::<0>::default();
    let events = observe(&mut parser, &[&gga], true);
    assert!(events.is_empty());
    assert_eq!(
        parser.stats().skipped_noise_bytes(),
        u64::try_from(gga.len()).unwrap_or(u64::MAX)
    );
    assert_eq!(parser.stats().valid_frames(), 0);
    Ok(())
}

#[test]
fn unknown_and_proprietary_frames_count_as_valid_and_unknown_once() -> TestResult {
    let unknown = frame("GPXYZ,1,2,3", "\r\n");
    let proprietary = frame("PUBX,00", "\r\n");
    let mut stream = Vec::new();
    stream.extend_from_slice(&unknown);
    stream.extend_from_slice(&proprietary);

    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&stream], false);
    assert_eq!(
        events,
        vec![Event::Frame(unknown), Event::Frame(proprietary)]
    );
    let stats = parser.stats();
    assert_eq!(stats.valid_frames(), 2);
    assert_eq!(stats.unknown_messages(), 1);
    assert_eq!(stats.malformed_frames(), 0);
    Ok(())
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Outcome {
    Frame,
    Error,
}

fn outcomes<const CAP: usize>(parser: &mut StreamParser<CAP>, chunks: &[&[u8]]) -> Vec<Outcome> {
    let mut outcomes = Vec::new();
    for chunk in chunks {
        parser.feed(chunk, |event| {
            outcomes.push(match event {
                Ok(_) => Outcome::Frame,
                Err(_) => Outcome::Error,
            });
        });
    }
    outcomes
}

#[test]
fn large_chunk_exceeding_capacity_still_decodes_trailing_frame() -> TestResult {
    let mut stream = Vec::new();
    for _ in 0..10 {
        stream.extend_from_slice(b"0123456789abcdef");
    }
    let gga = frame(GGA_PAYLOAD, "\r\n");
    stream.extend_from_slice(&gga);

    let mut parser = StreamParser::<96>::default();
    let outcomes = outcomes(&mut parser, &[&stream]);
    assert_eq!(outcomes, vec![Outcome::Frame]);
    Ok(())
}

const LCG_MULTIPLIER: u64 = 6_364_136_223_846_793_005;
const LCG_INCREMENT: u64 = 1_442_695_040_888_963_407;

fn next_random(state: &mut u64) -> u64 {
    *state = state
        .wrapping_mul(LCG_MULTIPLIER)
        .wrapping_add(LCG_INCREMENT);
    *state
}

fn random_rounds<const CAP: usize>() -> TestResult {
    let alphabet =
        b"$*,0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz\r\n \x00\xff";
    let mut state = 0x9E37_79B9_7F4A_7C15u64;
    for round in 0..200usize {
        let target_len =
            usize::try_from(next_random(&mut state).checked_rem(300).unwrap_or(0)).unwrap_or(0);
        let mut stream = Vec::new();
        while stream.len() < target_len {
            let index = usize::try_from(
                next_random(&mut state)
                    .checked_rem(alphabet.len() as u64)
                    .unwrap_or(0),
            )
            .unwrap_or(0);
            if let Some(&byte) = alphabet.get(index) {
                stream.push(byte);
            }
        }

        let mut whole = StreamParser::<CAP>::default();
        let whole_events = observe(&mut whole, &[&stream], true);
        let whole_stats = whole.stats();

        let mut chunks: Vec<&[u8]> = Vec::new();
        let mut rest: &[u8] = &stream;
        while !rest.is_empty() {
            let take = usize::try_from(next_random(&mut state).checked_rem(17).unwrap_or(0))
                .unwrap_or(0)
                .saturating_add(1)
                .min(rest.len());
            let Some((head, tail)) = rest.split_at_checked(take) else {
                return Err(format!("round {round}: split failed"));
            };
            chunks.push(head);
            rest = tail;
        }
        let mut split = StreamParser::<CAP>::default();
        let split_events = observe(&mut split, &chunks, true);
        assert_eq!(split_events, whole_events, "round {round} events");
        assert_eq!(split.stats(), whole_stats, "round {round} stats");

        for event in &whole_events {
            if let Event::Frame(raw) = event {
                assert!(raw.len() <= Limits::default().max_nmea_bytes());
                assert_eq!(raw.first(), Some(&b'$'));
                let mut fresh = StreamParser::<CAP>::default();
                let events = observe(&mut fresh, &[raw], true);
                assert_eq!(
                    events,
                    vec![Event::Frame(raw.clone())],
                    "round {round}: accepted frame must decode alone"
                );
            }
        }
    }
    Ok(())
}

#[test]
fn pseudo_random_streams_are_chunk_invariant_at_default_capacity() -> TestResult {
    random_rounds::<8192>()
}

#[test]
fn pseudo_random_streams_are_chunk_invariant_at_small_capacity() -> TestResult {
    random_rounds::<64>()
}

#[test]
fn pubx_frames_stream_typed_and_count_as_known_valid() -> TestResult {
    let gga = frame(GGA_PAYLOAD, "\r\n");
    let pubx00 = frame(PUBX_00_PAYLOAD, "\r\n");
    let pubx03 = frame(PUBX_03_PAYLOAD, "\r\n");
    let pubx04 = frame(PUBX_04_PAYLOAD, "\r\n");
    let poll = frame("PUBX,00", "\r\n");
    let malformed = frame("PUBX,00,bad", "\r\n");

    let mut stream = Vec::new();
    stream.extend_from_slice(b"noise");
    stream.extend_from_slice(&gga);
    stream.extend_from_slice(&pubx00);
    stream.extend_from_slice(&pubx03);
    stream.extend_from_slice(&pubx04);
    stream.extend_from_slice(&poll);
    stream.extend_from_slice(&malformed);
    stream.extend_from_slice(&gga);

    let mut whole = StreamParser::<8192>::default();
    let events = observe(&mut whole, &[&stream], true);
    let stats = whole.stats();
    assert_eq!(
        events,
        vec![
            Event::Frame(gga.clone()),
            Event::Frame(pubx00.clone()),
            Event::Frame(pubx03.clone()),
            Event::Frame(pubx04.clone()),
            Event::Frame(poll.clone()),
            Event::Error(Error::MalformedField {
                protocol: Protocol::Nmea,
                field: 2,
            }),
            Event::Frame(gga.clone()),
        ]
    );
    assert_eq!(stats.valid_frames(), 6);
    assert_eq!(stats.unknown_messages(), 0);
    assert_eq!(stats.malformed_frames(), 1);
    assert_eq!(stats.checksum_failures(), 0);
    assert!(stats.resync_work_bytes() > 0);

    let mut bytewise = StreamParser::<8192>::default();
    let chunks: Vec<&[u8]> = stream.chunks(1).collect();
    let byte_events = observe(&mut bytewise, &chunks, true);
    assert_eq!(byte_events, events);
    assert_eq!(bytewise.stats(), stats);

    let mut chunked = StreamParser::<8192>::default();
    let chunks: Vec<&[u8]> = stream.chunks(7).collect();
    let chunk_events = observe(&mut chunked, &chunks, true);
    assert_eq!(chunk_events, events);
    assert_eq!(chunked.stats(), stats);

    for raw in [&pubx00, &pubx03, &pubx04] {
        let message = gnss_parser::nmea::decode_frame(raw).map_err(|error| format!("{error:?}"))?;
        assert!(matches!(message, gnss_parser::nmea::NmeaMessage::Pubx(_)));
    }
    let poll_message =
        gnss_parser::nmea::decode_frame(&poll).map_err(|error| format!("{error:?}"))?;
    assert!(matches!(
        poll_message,
        gnss_parser::nmea::NmeaMessage::Proprietary(_)
    ));
    Ok(())
}

#[test]
fn pubx03_stream_respects_capacity_and_reports_effective_limit() -> TestResult {
    let raw = frame(PUBX_03_PAYLOAD, "\r\n");
    let mut roomy = StreamParser::<256>::default();
    let events = observe(&mut roomy, &[&raw], true);
    assert_eq!(events, vec![Event::Frame(raw.clone())]);
    assert_eq!(roomy.stats().valid_frames(), 1);
    assert_eq!(roomy.stats().too_long_frames(), 0);

    let mut tight = StreamParser::<128>::default();
    let events = observe(&mut tight, &[&raw], true);
    assert_eq!(
        events,
        vec![Event::Error(Error::LimitExceeded {
            limit: LimitKind::MaxNmeaBytes,
            value: 129,
            maximum: 128,
        })]
    );
    assert_eq!(tight.stats().valid_frames(), 0);
    assert_eq!(tight.stats().too_long_frames(), 1);
    Ok(())
}

#[test]
fn resync_work_budget_is_a_window_budget_not_a_cumulative_cap() -> TestResult {
    let limits = Limits::default()
        .with_max_resync_work_bytes(1_000)
        .map_err(|error| format!("{error:?}"))?;
    let config = ParserConfig::new().with_limits(limits);
    let input = vec![b'$'; 8_192];

    // One feed spans multiple work windows: each window that would exceed the
    // budget emits ScanWorkExceeded, drops the failed candidate's span, and
    // resets the window, so the cumulative work exceeds the budget.
    let mut whole = StreamParser::<8192>::new(config);
    let whole_events = observe(&mut whole, &[&input], true);
    let whole_exceeded = whole_events
        .iter()
        .filter(|event| {
            matches!(
                event,
                Event::Error(Error::ScanWorkExceeded { budget }) if *budget == 1_000
            )
        })
        .count();
    assert!(
        whole_exceeded >= 2,
        "expected several work windows, got {whole_exceeded}"
    );
    let whole_work = whole.stats().resync_work_bytes();
    assert!(whole_work > 1_000);

    // Byte-at-a-time feeding starts a new window for every call, so no
    // ScanWorkExceeded is emitted even though cumulative work is far above the
    // budget. Chunking changes events and statistics once a window is exceeded.
    let mut bytewise = StreamParser::<8192>::new(config);
    let chunks: Vec<&[u8]> = input.chunks(1).collect();
    let byte_events = observe(&mut bytewise, &chunks, true);
    let byte_exceeded = byte_events
        .iter()
        .filter(|event| matches!(event, Event::Error(Error::ScanWorkExceeded { .. })))
        .count();
    assert_eq!(byte_exceeded, 0);
    let byte_work = bytewise.stats().resync_work_bytes();
    assert!(byte_work > 1_000);
    assert!(whole_work < byte_work);
    assert_ne!(byte_events, whole_events);
    assert_ne!(bytewise.stats(), whole.stats());
    Ok(())
}
