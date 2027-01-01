//! Streaming UBX coverage: chunk invariance, protocol modes, resynchronization,
//! capacity bounds, work budget, statistics, and `finish`.

use gnss_parser::checksum::{nmea_checksum, ubx_checksum};
use gnss_parser::{
    Error, LimitKind, Limits, Message, ParserConfig, Protocol, ProtocolMode, Stats, StreamParser,
};

type TestResult = Result<(), String>;

#[derive(Debug, Clone, PartialEq, Eq)]
enum Event {
    Ubx(Vec<u8>),
    Nmea(Vec<u8>),
    Error(Error),
    Other,
}

fn convert(event: Result<Message<'_>, Error>) -> Event {
    match event {
        Ok(Message::Ubx(message)) => Event::Ubx(message.raw().to_vec()),
        Ok(Message::Nmea(message)) => Event::Nmea(message.raw().to_vec()),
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

fn ubx_frame(class: u8, id: u8, payload: &[u8]) -> Vec<u8> {
    let mut raw = Vec::with_capacity(payload.len().saturating_add(8));
    raw.extend_from_slice(&[0xB5, 0x62, class, id]);
    let len = u16::try_from(payload.len()).unwrap_or(u16::MAX);
    raw.extend_from_slice(&len.to_le_bytes());
    raw.extend_from_slice(payload);
    let checksum = ubx_checksum(raw.get(2..).unwrap_or_default());
    raw.extend_from_slice(&checksum);
    raw
}

fn nmea_frame(payload: &str) -> Vec<u8> {
    let checksum = nmea_checksum(payload.as_bytes());
    format!("${payload}*{checksum:02X}\r\n").into_bytes()
}

fn check_invariance<const CAP: usize>(stream: &[u8]) -> TestResult {
    let mut parser = StreamParser::<CAP>::default();
    let whole_events = observe(&mut parser, &[stream], true);
    let whole_stats = parser.stats();

    for split in 0..=stream.len() {
        let Some((head, tail)) = stream.split_at_checked(split) else {
            return Err(format!("split {split} out of range"));
        };
        let mut parser = StreamParser::<CAP>::default();
        let events = observe(&mut parser, &[head, tail], true);
        assert_eq!(events, whole_events, "events differ at split {split}");
        assert_eq!(parser.stats(), whole_stats, "stats differ at split {split}");
    }

    let chunks: Vec<&[u8]> = stream.chunks(1).collect();
    let mut parser = StreamParser::<CAP>::default();
    let events = observe(&mut parser, &chunks, true);
    assert_eq!(events, whole_events, "events differ for one-byte chunks");
    assert_eq!(
        parser.stats(),
        whole_stats,
        "stats differ for one-byte chunks"
    );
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

fn check_random_chunks<const CAP: usize>(stream: &[u8]) -> TestResult {
    let mut whole = StreamParser::<CAP>::default();
    let whole_events = observe(&mut whole, &[stream], true);
    let whole_stats = whole.stats();
    let mut state = 0x1234_5678_9ABC_DEF0u64;
    for round in 0..200usize {
        let mut chunks: Vec<&[u8]> = Vec::new();
        let mut rest: &[u8] = stream;
        while !rest.is_empty() {
            let take = usize::try_from(next_random(&mut state).checked_rem(11).unwrap_or(0))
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
        let events = observe(&mut split, &chunks, true);
        assert_eq!(events, whole_events, "round {round} events");
        assert_eq!(split.stats(), whole_stats, "round {round} stats");
    }
    Ok(())
}

#[test]
fn single_ack_frame_decodes_and_counts() {
    let raw = ubx_frame(0x05, 0x01, &[0x06, 0x01]);
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&raw], false);
    assert_eq!(events, vec![Event::Ubx(raw)]);
    let stats = parser.stats();
    assert_eq!(stats.valid_frames(), 1);
    assert_eq!(stats.unknown_messages(), 0);
    assert_eq!(stats.checksum_failures(), 0);
    assert_eq!(stats.malformed_frames(), 0);
    assert_eq!(stats.too_long_frames(), 0);
    assert_eq!(stats.skipped_noise_bytes(), 0);
    assert_eq!(stats.resync_work_bytes(), 0);
}

#[test]
fn unknown_frame_counts_as_valid_and_unknown() {
    let raw = ubx_frame(
        0x06,
        0x01,
        &[0xF0, 0x05, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00],
    );
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&raw], false);
    assert_eq!(events, vec![Event::Ubx(raw)]);
    let stats = parser.stats();
    assert_eq!(stats.valid_frames(), 1);
    assert_eq!(stats.unknown_messages(), 1);
    assert_eq!(stats.malformed_frames(), 0);
}

#[test]
fn mixed_nmea_and_ubx_auto_stream_is_chunk_invariant() -> TestResult {
    let nmea = nmea_frame("GPXYZ,1,2,3");
    let ack = ubx_frame(0x05, 0x01, &[0x06, 0x01]);
    let pose = ubx_frame(0x01, 0x01, &[0u8; 20]);
    let mut stream = Vec::new();
    stream.extend_from_slice(b"abc");
    stream.extend_from_slice(&nmea);
    stream.extend_from_slice(b"xy");
    stream.extend_from_slice(&ack);
    stream.extend_from_slice(&pose);

    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(
        events,
        vec![
            Event::Nmea(nmea.clone()),
            Event::Ubx(ack.clone()),
            Event::Ubx(pose.clone()),
        ]
    );
    let stats = parser.stats();
    assert_eq!(stats.valid_frames(), 3);
    assert_eq!(stats.unknown_messages(), 1);
    assert_eq!(stats.skipped_noise_bytes(), 5);
    assert_eq!(stats.resync_work_bytes(), 0);

    check_invariance::<8192>(&stream)?;
    check_invariance::<128>(&stream)?;
    check_random_chunks::<8192>(&stream)?;
    check_random_chunks::<128>(&stream)
}

#[test]
fn stream_with_noise_errors_resync_and_truncation_is_chunk_invariant() -> TestResult {
    let nmea = nmea_frame("GPXYZ,1,2,3");
    let ack = ubx_frame(0x05, 0x01, &[0x06, 0x01]);
    let mut corrupt_ack = ack.clone();
    if let Some(last) = corrupt_ack.last_mut() {
        *last ^= 0x01;
    }
    let pose = ubx_frame(0x01, 0x01, &[0u8; 20]);
    let mut nested = vec![0xB5];
    nested.extend_from_slice(&pose);
    let cfg = ubx_frame(
        0x06,
        0x01,
        &[0xF0, 0x05, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00],
    );
    let tail = ack.get(..7).unwrap_or_default();

    let mut stream = Vec::new();
    stream.extend_from_slice(b"junk");
    stream.extend_from_slice(&nmea);
    stream.extend_from_slice(&[0xB5, 0x00]);
    stream.extend_from_slice(&ack);
    stream.extend_from_slice(&corrupt_ack);
    stream.extend_from_slice(&nested);
    stream.extend_from_slice(&cfg);
    stream.extend_from_slice(tail);

    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(
        events,
        vec![
            Event::Nmea(nmea.clone()),
            Event::Ubx(ack.clone()),
            Event::Error(Error::ChecksumMismatch {
                protocol: Protocol::Ubx,
                expected: 0x0F38,
                actual: 0x0F39,
            }),
            Event::Ubx(pose.clone()),
            Event::Ubx(cfg.clone()),
            Event::Error(Error::Truncated {
                protocol: Protocol::Ubx,
                needed: 10,
                available: 7,
            }),
        ]
    );
    let stats = parser.stats();
    assert_eq!(stats.valid_frames(), 4);
    assert_eq!(stats.unknown_messages(), 2);
    assert_eq!(stats.checksum_failures(), 1);
    assert_eq!(stats.malformed_frames(), 1);
    assert_eq!(stats.too_long_frames(), 0);
    assert_eq!(stats.skipped_noise_bytes(), 16);
    assert_eq!(stats.resync_work_bytes(), 10);

    check_invariance::<8192>(&stream)?;
    check_invariance::<64>(&stream)?;
    check_random_chunks::<8192>(&stream)?;
    check_random_chunks::<64>(&stream)
}

#[test]
fn auto_mode_recovers_across_protocol_syncs() -> TestResult {
    // A stray `$` makes the NMEA scanner reject the next byte; the parser then
    // skips `$` and decodes the UBX frame that follows.
    let ack = ubx_frame(0x05, 0x01, &[0x06, 0x01]);
    let mut stream = vec![b'$'];
    stream.extend_from_slice(&ack);
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(
        events,
        vec![
            Event::Error(Error::MalformedFrame {
                protocol: Protocol::Nmea,
                offset: 1,
            }),
            Event::Ubx(ack),
        ]
    );
    let stats = parser.stats();
    assert_eq!(stats.valid_frames(), 1);
    assert_eq!(stats.malformed_frames(), 1);
    assert_eq!(stats.resync_work_bytes(), 2);
    assert_eq!(stats.skipped_noise_bytes(), 0);

    // A UBX header with an oversized declared length is rejected from its
    // header; the parser then skips it and decodes a following NMEA sentence.
    let nmea = nmea_frame("GPXYZ,1,2,3");
    let mut stream = vec![0xB5, 0x62, 0x00, 0x00, 0xFF, 0xFF];
    stream.extend_from_slice(&nmea);
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(
        events,
        vec![
            Event::Error(Error::LimitExceeded {
                limit: LimitKind::MaxUbxPayload,
                value: 65_535,
                maximum: 8_184,
            }),
            Event::Nmea(nmea),
        ]
    );
    let stats = parser.stats();
    assert_eq!(stats.valid_frames(), 1);
    assert_eq!(stats.unknown_messages(), 1);
    assert_eq!(stats.too_long_frames(), 1);
    assert_eq!(stats.resync_work_bytes(), 6);
    assert_eq!(stats.skipped_noise_bytes(), 5);
    Ok(())
}

#[test]
fn pinned_modes_filter_the_other_protocol() -> TestResult {
    let ack = ubx_frame(0x05, 0x01, &[0x06, 0x01]);
    let nmea = nmea_frame("GPXYZ,1,2,3");

    // Ubx mode: the NMEA sentence is noise; only the UBX frame is decoded.
    let config = ParserConfig::new().with_protocol_mode(ProtocolMode::Ubx);
    assert_eq!(config.protocol_mode(), ProtocolMode::Ubx);
    let mut parser = StreamParser::<8192>::new(config);
    let mut stream = Vec::new();
    stream.extend_from_slice(&nmea);
    stream.extend_from_slice(&ack);
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(events, vec![Event::Ubx(ack.clone())]);
    let stats = parser.stats();
    assert_eq!(stats.valid_frames(), 1);
    assert_eq!(
        stats.skipped_noise_bytes(),
        u64::try_from(nmea.len()).unwrap_or(u64::MAX)
    );
    assert_eq!(stats.malformed_frames(), 0);
    assert_eq!(stats.checksum_failures(), 0);

    // Nmea mode: UBX frame bytes are noise; only the NMEA sentence is decoded.
    let config = ParserConfig::new().with_protocol_mode(ProtocolMode::Nmea);
    let mut parser = StreamParser::<8192>::new(config);
    let mut stream = Vec::new();
    stream.extend_from_slice(&ack);
    stream.extend_from_slice(&nmea);
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(events, vec![Event::Nmea(nmea)]);
    let stats = parser.stats();
    assert_eq!(stats.valid_frames(), 1);
    assert_eq!(
        stats.skipped_noise_bytes(),
        u64::try_from(ack.len()).unwrap_or(u64::MAX)
    );
    assert_eq!(stats.malformed_frames(), 0);
    assert_eq!(stats.checksum_failures(), 0);
    Ok(())
}

#[test]
fn resynchronization_continues_after_checksum_and_decode_failures() -> TestResult {
    // After a checksum failure the first sync byte is skipped, so the rest of
    // the rejected frame becomes noise before the next frame.
    let ack = ubx_frame(0x05, 0x01, &[0x06, 0x01]);
    let mut bad = ack.clone();
    if let Some(last) = bad.last_mut() {
        *last ^= 0xFF;
    }
    let mut stream = bad.clone();
    stream.extend_from_slice(&ack);
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(
        events,
        vec![
            Event::Error(Error::ChecksumMismatch {
                protocol: Protocol::Ubx,
                expected: 0x0F38,
                actual: 0x0FC7,
            }),
            Event::Ubx(ack.clone()),
        ]
    );
    let stats = parser.stats();
    assert_eq!(stats.valid_frames(), 1);
    assert_eq!(stats.checksum_failures(), 1);
    assert_eq!(stats.malformed_frames(), 0);
    assert_eq!(stats.skipped_noise_bytes(), 9);
    assert_eq!(stats.resync_work_bytes(), 10);

    // A well-formed frame for a known message with a wrong payload length is a
    // decode failure; the parser reports it and finds the next frame.
    let short_len = ubx_frame(0x05, 0x01, &[0x00, 0x00, 0x00]);
    let mut stream = short_len;
    stream.extend_from_slice(&ack);
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(
        events,
        vec![
            Event::Error(Error::LengthMismatch {
                protocol: Protocol::Ubx,
                expected: 2,
                actual: 3,
            }),
            Event::Ubx(ack),
        ]
    );
    let stats = parser.stats();
    assert_eq!(stats.valid_frames(), 1);
    assert_eq!(stats.malformed_frames(), 1);
    assert_eq!(stats.checksum_failures(), 0);
    assert_eq!(stats.skipped_noise_bytes(), 10);
    assert_eq!(stats.resync_work_bytes(), 11);
    Ok(())
}

#[test]
fn resync_work_budget_reports_exceeded_and_resets() -> TestResult {
    let valid = ubx_frame(0x05, 0x01, &[0x06, 0x01]);
    let mut bad = valid.clone();
    if let Some(last) = bad.last_mut() {
        *last ^= 0x01;
    }
    let mut stream = bad.clone();
    stream.extend_from_slice(&valid);

    let Ok(limits) = Limits::default().with_max_resync_work_bytes(1) else {
        return Err("1 is a valid work budget".to_string());
    };
    let config = ParserConfig::new().with_limits(limits);
    let mut parser = StreamParser::<8192>::new(config);
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(
        events,
        vec![
            Event::Error(Error::ChecksumMismatch {
                protocol: Protocol::Ubx,
                expected: 0x0F38,
                actual: 0x0F39,
            }),
            Event::Error(Error::ScanWorkExceeded { budget: 1 }),
            Event::Ubx(valid),
        ]
    );
    let stats = parser.stats();
    assert_eq!(stats.checksum_failures(), 1);
    assert_eq!(stats.valid_frames(), 1);
    assert_eq!(stats.skipped_noise_bytes(), 0);
    assert_eq!(
        stats.resync_work_bytes(),
        u64::try_from(bad.len()).unwrap_or(u64::MAX)
    );
    Ok(())
}

#[test]
fn too_long_payload_against_configured_limit_reports_and_resyncs() -> TestResult {
    // Declared payload length 33 exceeds the configured limit 32.
    let ack = ubx_frame(0x05, 0x01, &[0x06, 0x01]);
    let mut stream = vec![0xB5, 0x62, 0x42, 0x00, 33, 0];
    stream.extend_from_slice(&[0u8; 33]);
    stream.extend_from_slice(&ack);

    let Ok(limits) = Limits::default().with_max_ubx_payload(32) else {
        return Err("32 is a valid UBX payload limit".to_string());
    };
    let config = ParserConfig::new().with_limits(limits);
    let mut parser = StreamParser::<8192>::new(config);
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(
        events,
        vec![
            Event::Error(Error::LimitExceeded {
                limit: LimitKind::MaxUbxPayload,
                value: 33,
                maximum: 32,
            }),
            Event::Ubx(ack),
        ]
    );
    let stats = parser.stats();
    assert_eq!(stats.too_long_frames(), 1);
    assert_eq!(stats.valid_frames(), 1);
    assert_eq!(stats.skipped_noise_bytes(), 38);
    assert_eq!(stats.resync_work_bytes(), 6);

    check_invariance::<8192>(&stream)?;
    check_random_chunks::<8192>(&stream)
}

#[test]
fn capacity_bounds_ubx_payload_and_disables_ubx_below_frame_overhead() -> TestResult {
    // CAP 64 leaves 56 payload bytes; a payload of exactly 56 fits.
    let ack = ubx_frame(0x05, 0x01, &[0x06, 0x01]);
    let fits = ubx_frame(0x42, 0x00, &[0u8; 56]);
    assert_eq!(fits.len(), 64);
    let mut parser = StreamParser::<64>::default();
    let events = observe(&mut parser, &[&fits], true);
    assert_eq!(events, vec![Event::Ubx(fits)]);
    let stats = parser.stats();
    assert_eq!(stats.valid_frames(), 1);
    assert_eq!(stats.unknown_messages(), 1);

    // A declared payload of 57 exceeds CAP - 8 = 56.
    let mut stream = vec![0xB5, 0x62, 0x42, 0x00, 57, 0];
    stream.extend_from_slice(&[0u8; 57]);
    stream.extend_from_slice(&ack);
    let mut parser = StreamParser::<64>::default();
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(
        events,
        vec![
            Event::Error(Error::LimitExceeded {
                limit: LimitKind::MaxUbxPayload,
                value: 57,
                maximum: 56,
            }),
            Event::Ubx(ack.clone()),
        ]
    );
    let stats = parser.stats();
    assert_eq!(stats.too_long_frames(), 1);
    assert_eq!(stats.valid_frames(), 1);
    assert_eq!(stats.skipped_noise_bytes(), 62);
    assert_eq!(stats.resync_work_bytes(), 6);
    check_invariance::<64>(&stream)?;
    check_random_chunks::<64>(&stream)?;

    // CAP 8 accepts only an empty payload; a one-byte payload is too long.
    let empty = ubx_frame(0x42, 0x00, &[]);
    assert_eq!(empty.len(), 8);
    let mut parser = StreamParser::<8>::default();
    let events = observe(&mut parser, &[&empty], true);
    assert_eq!(events, vec![Event::Ubx(empty)]);
    let one_byte = ubx_frame(0x42, 0x00, &[0x00]);
    let mut parser = StreamParser::<8>::default();
    let events = observe(&mut parser, &[&one_byte], true);
    assert_eq!(
        events,
        vec![Event::Error(Error::LimitExceeded {
            limit: LimitKind::MaxUbxPayload,
            value: 1,
            maximum: 0,
        })]
    );
    let stats = parser.stats();
    assert_eq!(stats.too_long_frames(), 1);
    assert_eq!(stats.valid_frames(), 0);
    assert_eq!(stats.skipped_noise_bytes(), 8);

    // A capacity below eight bytes cannot recognize UBX; all bytes are noise.
    let mut parser = StreamParser::<7>::default();
    let events = observe(&mut parser, &[&ack], true);
    assert!(events.is_empty());
    let stats = parser.stats();
    assert_eq!(stats.valid_frames(), 0);
    assert_eq!(
        stats.skipped_noise_bytes(),
        u64::try_from(ack.len()).unwrap_or(u64::MAX)
    );
    Ok(())
}

#[test]
fn finish_reports_truncated_ubx_and_trailing_sync() -> TestResult {
    let ack = ubx_frame(0x05, 0x01, &[0x06, 0x01]);

    // A partial frame with its header present reports the length it declared.
    let partial = ack.get(..7).unwrap_or_default();
    let mut parser = StreamParser::<8192>::default();
    let mut events = observe(&mut parser, &[partial], false);
    assert!(events.is_empty());
    parser.finish(|event| events.push(convert(event)));
    assert_eq!(
        events,
        vec![Event::Error(Error::Truncated {
            protocol: Protocol::Ubx,
            needed: 10,
            available: 7,
        })]
    );
    assert_eq!(parser.stats().malformed_frames(), 1);
    let mut after = Vec::new();
    parser.finish(|event| after.push(convert(event)));
    assert!(after.is_empty());

    // A lone trailing `0xB5` is an incomplete UBX candidate at end of input.
    let mut parser = StreamParser::<8192>::default();
    let mut events = observe(&mut parser, &[&[0xB5]], false);
    assert!(events.is_empty());
    parser.finish(|event| events.push(convert(event)));
    assert_eq!(
        events,
        vec![Event::Error(Error::Truncated {
            protocol: Protocol::Ubx,
            needed: 8,
            available: 1,
        })]
    );
    assert_eq!(parser.stats().malformed_frames(), 1);
    assert_eq!(parser.stats().skipped_noise_bytes(), 0);

    // Both sync bytes without a header report the eight-byte frame minimum.
    let mut parser = StreamParser::<8192>::default();
    let mut events = observe(&mut parser, &[&[0xB5, 0x62]], false);
    assert!(events.is_empty());
    parser.finish(|event| events.push(convert(event)));
    assert_eq!(
        events,
        vec![Event::Error(Error::Truncated {
            protocol: Protocol::Ubx,
            needed: 8,
            available: 2,
        })]
    );

    // A complete frame followed by finish emits nothing extra.
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&ack], true);
    assert_eq!(events, vec![Event::Ubx(ack.clone())]);

    // Empty parser with finish emits nothing.
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[], true);
    assert!(events.is_empty());
    assert_eq!(parser.stats(), Stats::default());

    // The parser accepts new data after a reported truncation.
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&[0xB5]], true);
    assert_eq!(
        events,
        vec![Event::Error(Error::Truncated {
            protocol: Protocol::Ubx,
            needed: 8,
            available: 1,
        })]
    );
    let events = observe(&mut parser, &[&ack], true);
    assert_eq!(events, vec![Event::Ubx(ack)]);
    Ok(())
}

#[test]
fn large_chunk_exceeding_capacity_still_decodes_trailing_frame() -> TestResult {
    let ack = ubx_frame(0x05, 0x01, &[0x06, 0x01]);
    let mut stream = Vec::new();
    for _ in 0..10 {
        stream.extend_from_slice(b"0123456789abcdef");
    }
    stream.extend_from_slice(&ack);

    let mut parser = StreamParser::<96>::default();
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(events, vec![Event::Ubx(ack)]);
    let stats = parser.stats();
    assert_eq!(stats.valid_frames(), 1);
    assert_eq!(stats.skipped_noise_bytes(), 160);
    Ok(())
}

#[test]
fn empty_chunks_do_not_change_the_event_sequence() -> TestResult {
    let ack = ubx_frame(0x05, 0x01, &[0x06, 0x01]);
    let Some(middle) = ack.len().checked_div(2) else {
        return Err("unable to split".to_string());
    };
    let Some((head, tail)) = ack.split_at_checked(middle) else {
        return Err("split out of range".to_string());
    };
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[b"", head, b"", tail, b""], false);
    assert_eq!(events, vec![Event::Ubx(ack)]);
    assert_eq!(parser.stats().valid_frames(), 1);
    assert_eq!(parser.stats().skipped_noise_bytes(), 0);
    Ok(())
}

#[test]
fn zero_capacity_parser_skips_every_ubx_byte_as_noise() -> TestResult {
    let ack = ubx_frame(0x05, 0x01, &[0x06, 0x01]);
    let mut parser = StreamParser::<0>::default();
    let events = observe(&mut parser, &[&ack], true);
    assert!(events.is_empty());
    assert_eq!(
        parser.stats().skipped_noise_bytes(),
        u64::try_from(ack.len()).unwrap_or(u64::MAX)
    );
    assert_eq!(parser.stats().valid_frames(), 0);
    Ok(())
}

#[test]
fn pseudo_random_streams_are_chunk_invariant_at_default_and_small_capacity() -> TestResult {
    random_rounds::<8192>()?;
    random_rounds::<64>()
}

fn random_rounds<const CAP: usize>() -> TestResult {
    let alphabet: &[u8] = b"20123456789$*,ABCDEF\r\n\xb5\x62\x01\x07\x02\x00\xff";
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
            if let Event::Ubx(raw) | Event::Nmea(raw) = event {
                assert!(raw.len() <= CAP, "round {round}: frame exceeds capacity");
                let starts =
                    raw.first() == Some(&b'$') || matches!(raw.get(..2), Some([0xB5, 0x62]));
                assert!(starts, "round {round}: accepted frame start");
                let mut fresh = StreamParser::<CAP>::default();
                let events = observe(&mut fresh, &[raw], true);
                assert_eq!(
                    events,
                    vec![if raw.first() == Some(&b'$') {
                        Event::Nmea(raw.clone())
                    } else {
                        Event::Ubx(raw.clone())
                    }],
                    "round {round}: accepted frame must decode alone"
                );
            }
        }
    }
    Ok(())
}
