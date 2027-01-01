//! Streaming RTCM coverage: mixed-protocol automatic detection, pinned modes,
//! resynchronization, capacity and configured bounds, resync work budget,
//! `finish`, and chunk invariance.

use gnss_parser::checksum::{crc24q, nmea_checksum, ubx_checksum};
use gnss_parser::{
    Error, LimitKind, Limits, Message, ParserConfig, Protocol, ProtocolMode, Stats, StreamParser,
};

type TestResult = Result<(), String>;

#[derive(Debug, Clone, PartialEq, Eq)]
enum Event {
    Rtcm(Vec<u8>),
    Nmea(Vec<u8>),
    Ubx(Vec<u8>),
    Error(Error),
    Other,
}

fn convert(event: Result<Message<'_>, Error>) -> Event {
    match event {
        Ok(Message::Rtcm(message)) => Event::Rtcm(message.raw().to_vec()),
        Ok(Message::Nmea(message)) => Event::Nmea(message.raw().to_vec()),
        Ok(Message::Ubx(message)) => Event::Ubx(message.raw().to_vec()),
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

fn rtcm_with_reserved(reserved: u8, payload: &[u8]) -> Vec<u8> {
    let length = u16::try_from(payload.len()).unwrap_or(u16::MAX);
    let mut raw = Vec::with_capacity(payload.len().saturating_add(6));
    raw.push(0xD3);
    raw.push((reserved << 2) | u8::try_from((length >> 8) & 0x03).unwrap_or(0));
    raw.push(u8::try_from(length & 0xFF).unwrap_or(0));
    raw.extend_from_slice(payload);
    let crc = crc24q(&raw);
    raw.push(u8::try_from((crc >> 16) & 0xFF).unwrap_or(0));
    raw.push(u8::try_from((crc >> 8) & 0xFF).unwrap_or(0));
    raw.push(u8::try_from(crc & 0xFF).unwrap_or(0));
    raw
}

fn rtcm_frame(payload: &[u8]) -> Vec<u8> {
    rtcm_with_reserved(0, payload)
}

fn nmea_frame(payload: &str) -> Vec<u8> {
    let checksum = nmea_checksum(payload.as_bytes());
    format!("${payload}*{checksum:02X}\r\n").into_bytes()
}

fn ubx_frame(class: u8, id: u8, payload: &[u8]) -> Vec<u8> {
    let mut raw = vec![0xB5, 0x62, class, id];
    let length = u16::try_from(payload.len()).unwrap_or(u16::MAX);
    raw.extend_from_slice(&length.to_le_bytes());
    raw.extend_from_slice(payload);
    let checksum = ubx_checksum(raw.get(2..).unwrap_or(&[]));
    raw.extend_from_slice(&checksum);
    raw
}

const GGA: &[u8] =
    b"$GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000*5B\r\n";
const FRAME_1005: [u8; 25] = [
    0xD3, 0x00, 0x13, 0x3E, 0xD7, 0xD3, 0x02, 0x02, 0x98, 0x0E, 0xDE, 0xEF, 0x34, 0xB4, 0xBD, 0x62,
    0xAC, 0x09, 0x41, 0x98, 0x6F, 0x33, 0x36, 0x0B, 0x98,
];
const FRAME_1006: [u8; 27] = [
    0xD3, 0x00, 0x15, 0x3E, 0xE0, 0x2A, 0x03, 0xB9, 0xB6, 0xAC, 0xAD, 0x2E, 0x8A, 0x03, 0x00, 0x04,
    0x2E, 0x08, 0xF6, 0xC7, 0x61, 0x01, 0x3B, 0x6A, 0x97, 0x4F, 0x61,
];
const FRAME_1074: [u8; 65] = [
    0xD3, 0x00, 0x3B, 0x43, 0x20, 0x2A, 0x52, 0x41, 0x21, 0x00, 0x00, 0x00, 0x12, 0x08, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x40, 0x00, 0x76, 0x8C, 0x8E, 0x91, 0x00, 0x20, 0x18, 0x00,
    0x3E, 0x8F, 0x06, 0x00, 0x00, 0x00, 0xFA, 0x7D, 0x12, 0x01, 0x38, 0x83, 0xF8, 0xAD, 0x00, 0x09,
    0xC4, 0x00, 0x61, 0xA8, 0xFF, 0x15, 0xA1, 0x9E, 0x26, 0x89, 0x6D, 0x74, 0x5F, 0x50, 0xA0, 0x21,
    0x25,
];

fn unknown_rtcm_frame(payload_len: usize) -> Vec<u8> {
    let mut payload = Vec::with_capacity(payload_len.max(2));
    payload.extend_from_slice(&[0xFF, 0xF0]);
    while payload.len() < payload_len {
        payload.push(0x00);
    }
    let payload = payload.get(..payload_len).unwrap_or(&payload);
    rtcm_frame(payload)
}

fn corrupt_last(mut raw: Vec<u8>) -> Vec<u8> {
    if let Some(last) = raw.last_mut() {
        *last ^= 0x01;
    }
    raw
}

fn checksum_error(raw: &[u8]) -> Error {
    let end = raw.len().saturating_sub(3);
    let expected = crc24q(raw.get(..end).unwrap_or(&[]));
    let actual = u32::from_be_bytes([
        0,
        raw.get(end).copied().unwrap_or(0),
        raw.get(end.saturating_add(1)).copied().unwrap_or(0),
        raw.get(end.saturating_add(2)).copied().unwrap_or(0),
    ]);
    Error::ChecksumMismatch {
        protocol: Protocol::Rtcm,
        expected,
        actual,
    }
}

#[test]
fn mixed_stream_auto_detects_nmea_ubx_and_rtcm() -> TestResult {
    let ubx_ack = ubx_frame(0x05, 0x01, &[0x06, 0x01]);
    let ubx_unknown = ubx_frame(0x99, 0x01, &[0xD3, 0x00, 0x00, 0xFF, 0xFF, 0xFF]);
    let rtcm_unknown = unknown_rtcm_frame(4);
    let gga = GGA.to_vec();
    let rmc = nmea_frame("GPRMC,001031.00,A,4404.13993,N,12118.86023,W,0.146,,100117,,,A");
    let mut stream = Vec::new();
    stream.extend_from_slice(b"noise");
    stream.extend_from_slice(&gga);
    stream.extend_from_slice(&ubx_ack);
    stream.extend_from_slice(&FRAME_1005);
    stream.extend_from_slice(&rtcm_unknown);
    stream.extend_from_slice(&FRAME_1006);
    stream.extend_from_slice(&rmc);
    stream.extend_from_slice(&ubx_unknown);
    stream.extend_from_slice(b"tail");

    let expected = vec![
        Event::Nmea(gga),
        Event::Ubx(ubx_ack),
        Event::Rtcm(FRAME_1005.to_vec()),
        Event::Rtcm(rtcm_unknown),
        Event::Rtcm(FRAME_1006.to_vec()),
        Event::Nmea(rmc),
        Event::Ubx(ubx_unknown),
    ];
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(events, expected);
    let stats = parser.stats();
    assert_eq!(stats.valid_frames(), 7);
    assert_eq!(stats.unknown_messages(), 2);
    assert_eq!(stats.checksum_failures(), 0);
    assert_eq!(stats.malformed_frames(), 0);
    assert_eq!(stats.too_long_frames(), 0);
    assert_eq!(stats.skipped_noise_bytes(), 9);
    assert_eq!(stats.resync_work_bytes(), 0);

    // Byte-by-byte feeding yields the same events and statistics.
    let mut parser = StreamParser::<8192>::default();
    let mut byte_chunks: Vec<Vec<u8>> = Vec::new();
    for &byte in &stream {
        byte_chunks.push(vec![byte]);
    }
    let chunk_refs: Vec<&[u8]> = byte_chunks.iter().map(|chunk| chunk.as_slice()).collect();
    let events = observe(&mut parser, &chunk_refs, true);
    assert_eq!(events, expected);
    assert_eq!(parser.stats(), stats);
    Ok(())
}

#[test]
fn pinned_modes_only_accept_their_protocol() -> TestResult {
    let ubx = ubx_frame(0x05, 0x01, &[0x06, 0x01]);
    let nmea = GGA.to_vec();
    let rtcm = FRAME_1005.to_vec();
    let mut stream = Vec::new();
    stream.extend_from_slice(&ubx);
    stream.extend_from_slice(&nmea);
    stream.extend_from_slice(&rtcm);

    // Auto recognizes all three in order.
    let mut parser = StreamParser::<8192>::default();
    assert_eq!(
        observe(&mut parser, &[&stream], true),
        vec![
            Event::Ubx(ubx.clone()),
            Event::Nmea(nmea.clone()),
            Event::Rtcm(rtcm.clone()),
        ]
    );

    // NMEA pinned: only the sentence, other protocols are noise.
    let config = ParserConfig::new().with_protocol_mode(ProtocolMode::Nmea);
    let mut parser = StreamParser::<8192>::new(config);
    assert_eq!(
        observe(&mut parser, &[&stream], true),
        vec![Event::Nmea(nmea.clone())]
    );
    assert_eq!(
        parser.stats().skipped_noise_bytes(),
        u64::try_from(ubx.len().saturating_add(rtcm.len())).unwrap_or(u64::MAX)
    );

    // UBX pinned: only the UBX frame.
    let config = ParserConfig::new().with_protocol_mode(ProtocolMode::Ubx);
    let mut parser = StreamParser::<8192>::new(config);
    assert_eq!(
        observe(&mut parser, &[&stream], true),
        vec![Event::Ubx(ubx.clone())]
    );
    assert_eq!(
        parser.stats().skipped_noise_bytes(),
        u64::try_from(nmea.len().saturating_add(rtcm.len())).unwrap_or(u64::MAX)
    );

    // RTCM pinned: only the RTCM frame.
    let config = ParserConfig::new().with_protocol_mode(ProtocolMode::Rtcm);
    let mut parser = StreamParser::<8192>::new(config);
    assert_eq!(
        observe(&mut parser, &[&stream], true),
        vec![Event::Rtcm(rtcm.clone())]
    );
    assert_eq!(
        parser.stats().skipped_noise_bytes(),
        u64::try_from(ubx.len().saturating_add(nmea.len())).unwrap_or(u64::MAX)
    );

    // RTCM pinned treats NMEA and UBX bytes as noise and emits no errors.
    let config = ParserConfig::new().with_protocol_mode(ProtocolMode::Rtcm);
    let mut parser = StreamParser::<8192>::new(config);
    let events = observe(&mut parser, &[&ubx, &nmea], true);
    assert!(events.is_empty());
    assert_eq!(
        parser.stats().skipped_noise_bytes(),
        u64::try_from(ubx.len().saturating_add(nmea.len())).unwrap_or(u64::MAX)
    );
    assert_eq!(parser.stats().valid_frames(), 0);
    Ok(())
}

fn check_invariance(stream: &[u8]) -> TestResult {
    let mut parser = StreamParser::<8192>::default();
    let whole_events = observe(&mut parser, &[stream], true);
    let whole_stats = parser.stats();

    // Every two-way split, including empty head and tail.
    for split in 0..=stream.len() {
        let (head, tail) = stream.split_at(split);
        let mut parser = StreamParser::<8192>::default();
        let events = observe(&mut parser, &[head, tail], true);
        assert_eq!(events, whole_events, "split at {split}");
        assert_eq!(parser.stats(), whole_stats, "stats at split {split}");
    }

    // Byte-by-byte and fixed-size chunkings with empty chunks interleaved.
    let mut parser = StreamParser::<8192>::default();
    let mut events = Vec::new();
    for &byte in stream {
        parser.feed(&[], |event| events.push(convert(event)));
        parser.feed(&[byte], |event| events.push(convert(event)));
    }
    parser.feed(&[], |event| events.push(convert(event)));
    parser.finish(|event| events.push(convert(event)));
    assert_eq!(events, whole_events, "byte-by-byte");
    assert_eq!(parser.stats(), whole_stats, "byte-by-byte stats");

    for size in [2usize, 3, 7, 19] {
        let mut parser = StreamParser::<8192>::default();
        let mut events = Vec::new();
        for chunk in stream.chunks(size) {
            parser.feed(chunk, |event| events.push(convert(event)));
        }
        parser.finish(|event| events.push(convert(event)));
        assert_eq!(events, whole_events, "chunks of {size}");
        assert_eq!(parser.stats(), whole_stats, "chunks of {size} stats");
    }
    Ok(())
}

#[test]
fn rtcm_stream_is_chunk_invariant() -> TestResult {
    let mut stream = Vec::new();
    stream.extend_from_slice(b"x");
    stream.extend_from_slice(&FRAME_1005);
    stream.extend_from_slice(&FRAME_1074);
    stream.extend_from_slice(&unknown_rtcm_frame(4));
    stream.extend_from_slice(&FRAME_1006);
    stream.extend_from_slice(GGA);
    check_invariance(&stream)?;
    // Also check the single maximum-size frame.
    let maximum = unknown_rtcm_frame(1023);
    assert_eq!(maximum.len(), 1029);
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&maximum], true);
    assert_eq!(events, vec![Event::Rtcm(maximum.clone())]);
    Ok(())
}

#[test]
fn stale_rtcm_frame_is_rejected_and_trailing_frame_resynchronizes() -> TestResult {
    // An unknown 24-byte RTCM frame has no embedded 0xD3, so after its CRC
    // failure the scanner reaches the next valid frame directly.
    let raw = unknown_rtcm_frame(18);
    let corrupted = corrupt_last(raw.to_vec());
    let expected_error = checksum_error(&corrupted);
    let next = unknown_rtcm_frame(18);
    let mut stream = corrupted;
    stream.extend_from_slice(&next);
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(
        events,
        vec![Event::Error(expected_error), Event::Rtcm(next),]
    );
    let stats = parser.stats();
    assert_eq!(stats.checksum_failures(), 1);
    assert_eq!(stats.valid_frames(), 1);
    assert_eq!(stats.skipped_noise_bytes(), 23);
    assert_eq!(stats.resync_work_bytes(), 24);
    Ok(())
}

#[test]
fn nested_rtcm_frame_inside_a_rejected_candidate_is_recovered() -> TestResult {
    // An otherwise valid outer frame whose CRC is broken and whose payload is
    // a complete inner RTCM frame (1005).
    let inner = FRAME_1005.to_vec();
    let outer = corrupt_last(rtcm_frame(&inner));
    let expected_error = checksum_error(&outer);
    let mut stream = outer;
    stream.extend_from_slice(&FRAME_1006);
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(
        events,
        vec![
            Event::Error(expected_error),
            Event::Rtcm(inner),
            Event::Rtcm(FRAME_1006.to_vec()),
        ]
    );
    let stats = parser.stats();
    assert_eq!(stats.checksum_failures(), 1);
    assert_eq!(stats.valid_frames(), 2);
    // Two header bytes before the nested preamble and the three trailing
    // outer CRC bytes are skipped as noise.
    assert_eq!(stats.skipped_noise_bytes(), 5);
    assert_eq!(stats.resync_work_bytes(), 31);
    Ok(())
}

#[test]
fn header_errors_resynchronize_to_the_next_candidate() -> TestResult {
    // Nonzero reserved bits followed by a valid frame.
    let mut stream = vec![0xD3, 0x04, 0x02];
    stream.extend_from_slice(&FRAME_1005);
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(
        events,
        vec![
            Event::Error(Error::MalformedFrame {
                protocol: Protocol::Rtcm,
                offset: 1,
            }),
            Event::Rtcm(FRAME_1005.to_vec()),
        ]
    );
    let stats = parser.stats();
    assert_eq!(stats.malformed_frames(), 1);
    assert_eq!(stats.valid_frames(), 1);
    assert_eq!(stats.skipped_noise_bytes(), 2);
    assert_eq!(stats.resync_work_bytes(), 3);

    // Payload shorter than the 12-bit message type followed by a valid frame.
    let mut stream = vec![0xD3, 0x00, 0x01];
    stream.extend_from_slice(&FRAME_1005);
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(
        events,
        vec![
            Event::Error(Error::MalformedFrame {
                protocol: Protocol::Rtcm,
                offset: 1,
            }),
            Event::Rtcm(FRAME_1005.to_vec()),
        ]
    );
    let stats = parser.stats();
    assert_eq!(stats.malformed_frames(), 1);
    assert_eq!(stats.valid_frames(), 1);
    assert_eq!(stats.skipped_noise_bytes(), 2);
    assert_eq!(stats.resync_work_bytes(), 3);
    Ok(())
}

#[test]
fn decode_failure_resynchronizes_to_the_next_candidate() -> TestResult {
    // A well-framed 1005 with a 20-byte payload (valid CRC, wrong layout).
    let mut payload = vec![0x3E, 0xD0];
    payload.extend_from_slice(&[0u8; 18]);
    let bad = rtcm_frame(&payload);
    assert_eq!(bad.len(), 26);
    let mut stream = bad;
    stream.extend_from_slice(&FRAME_1005);
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(
        events,
        vec![
            Event::Error(Error::LengthMismatch {
                protocol: Protocol::Rtcm,
                expected: 19,
                actual: 20,
            }),
            Event::Rtcm(FRAME_1005.to_vec()),
        ]
    );
    let stats = parser.stats();
    assert_eq!(stats.malformed_frames(), 1);
    assert_eq!(stats.valid_frames(), 1);
    assert_eq!(stats.skipped_noise_bytes(), 25);
    assert_eq!(stats.resync_work_bytes(), 26);
    Ok(())
}

#[test]
fn lenient_field_policy_accepts_reserved_header_bits_in_the_stream() -> TestResult {
    // An unknown-typed frame whose reserved bits are nonzero and whose bytes
    // contain no other 0xD3.
    let raw = rtcm_with_reserved(3, &[0xFF, 0xF0]);
    assert_eq!(raw.len(), 8);
    let config = ParserConfig::new().with_protocol_mode(ProtocolMode::Rtcm);
    let mut parser = StreamParser::<8192>::new(config);
    assert_eq!(
        observe(&mut parser, &[&raw], true),
        vec![Event::Error(Error::MalformedFrame {
            protocol: Protocol::Rtcm,
            offset: 1,
        })]
    );
    assert_eq!(parser.stats().skipped_noise_bytes(), 7);
    let config = ParserConfig::new()
        .with_protocol_mode(ProtocolMode::Rtcm)
        .with_field_policy(gnss_parser::FieldPolicy::Lenient);
    let mut parser = StreamParser::<8192>::new(config);
    assert_eq!(
        observe(&mut parser, &[&raw], true),
        vec![Event::Rtcm(raw.clone())]
    );
    assert_eq!(parser.stats().valid_frames(), 1);
    assert_eq!(parser.stats().skipped_noise_bytes(), 0);
    Ok(())
}

#[test]
fn false_preamble_before_nmea_and_rtcm_payloads_at_other_syncs() -> TestResult {
    // A stray 0xD3 directly before an NMEA sentence: the RTCM header is
    // rejected by its reserved bits and the sentence is still decoded.
    let mut stream = vec![0xD3];
    stream.extend_from_slice(GGA);
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(
        events,
        vec![
            Event::Error(Error::MalformedFrame {
                protocol: Protocol::Rtcm,
                offset: 1,
            }),
            Event::Nmea(GGA.to_vec()),
        ]
    );

    // A valid UBX frame whose payload contains 0xD3, and a valid RTCM frame
    // whose payload contains `$GPGGA` and `B5 62`, are each consumed whole.
    let ubx = ubx_frame(0x99, 0x01, &[0xD3, 0x00, 0x00, 0x24, 0x47, 0x50]);
    let mut rtcm_payload = vec![0xFF, 0xF0];
    rtcm_payload.extend_from_slice(GGA);
    rtcm_payload.extend_from_slice(&[0xB5, 0x62, 0x01, 0x02]);
    let rtcm = rtcm_frame(&rtcm_payload);
    let nmea = GGA.to_vec();
    let mut stream = Vec::new();
    stream.extend_from_slice(&ubx);
    stream.extend_from_slice(&rtcm);
    stream.extend_from_slice(&nmea);
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(
        events,
        vec![Event::Ubx(ubx), Event::Rtcm(rtcm), Event::Nmea(nmea),]
    );
    let stats = parser.stats();
    assert_eq!(stats.valid_frames(), 3);
    assert_eq!(stats.unknown_messages(), 2);
    assert_eq!(stats.checksum_failures(), 0);
    assert_eq!(stats.malformed_frames(), 0);
    assert_eq!(stats.skipped_noise_bytes(), 0);
    Ok(())
}

#[test]
fn capacity_bounds_rtcm_frames() -> TestResult {
    // CAP = 24: the 25-byte 1005 frame is too long, the next 24-byte frame
    // (18-byte payload) is accepted.
    let unknown_24 = unknown_rtcm_frame(18);
    let unknown_25 = unknown_rtcm_frame(19);
    assert_eq!(unknown_25.len(), 25);
    assert_eq!(unknown_24.len(), 24);
    let mut stream = unknown_25;
    stream.extend_from_slice(&unknown_24);
    let mut parser = StreamParser::<24>::default();
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(
        events,
        vec![
            Event::Error(Error::LimitExceeded {
                limit: LimitKind::MaxRtcmBytes,
                value: 25,
                maximum: 24,
            }),
            Event::Rtcm(unknown_24.clone()),
        ]
    );
    let stats = parser.stats();
    assert_eq!(stats.too_long_frames(), 1);
    assert_eq!(stats.valid_frames(), 1);
    // The over-limit header is three bytes, one byte is dropped, and the
    // remaining 24 bytes of the rejected candidate are skipped as noise.
    assert_eq!(stats.skipped_noise_bytes(), 24);
    assert_eq!(stats.resync_work_bytes(), 3);

    // CAP = 24 accepts a frame that fills the buffer exactly, fed in chunks.
    let Some((head, tail)) = unknown_24.split_at_checked(20) else {
        return Err("split failed".to_string());
    };
    let mut parser = StreamParser::<24>::default();
    let events = observe(&mut parser, &[head, tail], true);
    assert_eq!(events, vec![Event::Rtcm(unknown_24)]);

    // CAP = 8 accepts the shortest complete RTCM message (2-byte payload).
    let shortest = unknown_rtcm_frame(2);
    assert_eq!(shortest.len(), 8);
    let mut parser = StreamParser::<8>::default();
    let events = observe(&mut parser, &[&shortest], true);
    assert_eq!(events, vec![Event::Rtcm(shortest.clone())]);

    // CAP = 8 rejects a 9-byte frame from its header.
    let nine = unknown_rtcm_frame(3);
    assert_eq!(nine.len(), 9);
    let mut parser = StreamParser::<8>::default();
    let events = observe(&mut parser, &[&nine], true);
    assert_eq!(
        events,
        vec![Event::Error(Error::LimitExceeded {
            limit: LimitKind::MaxRtcmBytes,
            value: 9,
            maximum: 8,
        })]
    );

    // CAP = 7 disables RTCM recognition: every byte is noise.
    let mut parser = StreamParser::<7>::default();
    let events = observe(&mut parser, &[&FRAME_1005], true);
    assert!(events.is_empty());
    assert_eq!(parser.stats().skipped_noise_bytes(), 25);
    assert_eq!(parser.stats().valid_frames(), 0);
    Ok(())
}

#[test]
fn configured_rtcm_limit_bounds_the_stream() -> TestResult {
    let limits = Limits::default()
        .with_max_rtcm_bytes(24)
        .map_err(|error| format!("{error:?}"))?;
    let config = ParserConfig::new().with_limits(limits);
    let unknown_25 = unknown_rtcm_frame(19);
    let unknown_24 = unknown_rtcm_frame(18);
    let mut stream = unknown_25;
    stream.extend_from_slice(&unknown_24);
    let mut parser = StreamParser::<8192>::new(config);
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(
        events,
        vec![
            Event::Error(Error::LimitExceeded {
                limit: LimitKind::MaxRtcmBytes,
                value: 25,
                maximum: 24,
            }),
            Event::Rtcm(unknown_24),
        ]
    );
    Ok(())
}

#[test]
fn finish_reports_pending_rtcm_frames() -> TestResult {
    // Lone preamble, then finish.
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&[0xD3]], false);
    assert!(events.is_empty());
    let events = observe(&mut parser, &[], true);
    assert_eq!(
        events,
        vec![Event::Error(Error::Truncated {
            protocol: Protocol::Rtcm,
            needed: 8,
            available: 1,
        })]
    );

    // Two header bytes: still shorter than the shortest complete message.
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&[0xD3, 0x00]], true);
    assert_eq!(
        events,
        vec![Event::Error(Error::Truncated {
            protocol: Protocol::Rtcm,
            needed: 8,
            available: 2,
        })]
    );

    // Partial 1005: header declares 19 payload bytes, total 25.
    let partial = FRAME_1005.get(..10).unwrap_or(&[]);
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[partial], true);
    assert_eq!(
        events,
        vec![Event::Error(Error::Truncated {
            protocol: Protocol::Rtcm,
            needed: 25,
            available: 10,
        })]
    );

    // A complete frame followed by a partial one: finish reports only the
    // partial one.
    let mut stream = FRAME_1005.to_vec();
    stream.extend_from_slice(partial);
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(
        events,
        vec![
            Event::Rtcm(FRAME_1005.to_vec()),
            Event::Error(Error::Truncated {
                protocol: Protocol::Rtcm,
                needed: 25,
                available: 10,
            }),
        ]
    );

    // A complete frame leaves nothing pending at finish.
    let mut parser = StreamParser::<8192>::default();
    let events = observe(&mut parser, &[&FRAME_1005], true);
    assert_eq!(events, vec![Event::Rtcm(FRAME_1005.to_vec())]);
    assert_eq!(parser.stats().valid_frames(), 1);
    Ok(())
}

#[test]
fn resync_work_budget_reports_exceeded_and_resets_for_rtcm() -> TestResult {
    // Budget 10: the failed 25-byte candidate exceeds it, so the whole span
    // is dropped and the next valid frame is processed in a new window.
    let bad = corrupt_last(FRAME_1005.to_vec());
    let expected_error = checksum_error(&bad);
    let mut stream = bad;
    stream.extend_from_slice(&FRAME_1005);
    let limits = Limits::default()
        .with_max_resync_work_bytes(10)
        .map_err(|error| format!("{error:?}"))?;
    let config = ParserConfig::new().with_limits(limits);
    let mut parser = StreamParser::<8192>::new(config);
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(
        events,
        vec![
            Event::Error(expected_error),
            Event::Error(Error::ScanWorkExceeded { budget: 10 }),
            Event::Rtcm(FRAME_1005.to_vec()),
        ]
    );
    let stats = parser.stats();
    assert_eq!(stats.checksum_failures(), 1);
    assert_eq!(stats.valid_frames(), 1);
    assert_eq!(stats.resync_work_bytes(), 25);
    assert_eq!(stats.skipped_noise_bytes(), 0);

    // Budget 2: a three-byte malformed header exceeds the budget; its span is
    // dropped and the following valid frame is decoded.
    let mut stream = vec![0xD3, 0x04, 0x02];
    stream.extend_from_slice(&FRAME_1005);
    let limits = Limits::default()
        .with_max_resync_work_bytes(2)
        .map_err(|error| format!("{error:?}"))?;
    let config = ParserConfig::new().with_limits(limits);
    let mut parser = StreamParser::<8192>::new(config);
    let events = observe(&mut parser, &[&stream], true);
    assert_eq!(
        events,
        vec![
            Event::Error(Error::MalformedFrame {
                protocol: Protocol::Rtcm,
                offset: 1,
            }),
            Event::Error(Error::ScanWorkExceeded { budget: 2 }),
            Event::Rtcm(FRAME_1005.to_vec()),
        ]
    );
    assert_eq!(parser.stats().resync_work_bytes(), 3);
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
    let alphabet = b"$*,0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz\r\n \x00\xff\xb5\x62\xd3";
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
        let mut whole_events = Vec::new();
        whole.feed(&stream, |event| whole_events.push(convert(event)));
        whole.finish(|event| whole_events.push(convert(event)));
        let whole_stats: Stats = whole.stats();

        let mut split = StreamParser::<CAP>::default();
        let mut split_events = Vec::new();
        let mut offset = 0usize;
        while offset < stream.len() {
            let width = usize::try_from(next_random(&mut state).checked_rem(17).unwrap_or(0))
                .unwrap_or(0)
                .saturating_add(1);
            let end = offset.saturating_add(width).min(stream.len());
            let Some(chunk) = stream.get(offset..end) else {
                return Err(format!("round {round}: chunk failed"));
            };
            split.feed(chunk, |event| split_events.push(convert(event)));
            offset = end;
        }
        split.finish(|event| split_events.push(convert(event)));
        assert_eq!(split_events, whole_events, "round {round} events");
        assert_eq!(split.stats(), whole_stats, "round {round} stats");

        for event in &whole_events {
            if let Event::Rtcm(raw) = event {
                assert!(
                    raw.len() <= CAP,
                    "round {round}: accepted frame exceeds CAP"
                );
                assert_eq!(raw.first(), Some(&0xD3));
                assert!(
                    gnss_parser::decode_frame(raw).is_ok(),
                    "round {round}: accepted frame must decode alone"
                );
            }
        }
    }
    Ok(())
}

#[test]
fn pseudo_random_mixed_streams_are_chunk_invariant_at_default_capacity() -> TestResult {
    random_rounds::<8192>()
}

#[test]
fn pseudo_random_mixed_streams_are_chunk_invariant_at_small_capacity() -> TestResult {
    random_rounds::<64>()
}
