#![no_main]

use gnss_parser::{Error, Message, ParserConfig, StreamParser};
use libfuzzer_sys::fuzz_target;

fn unbounded_config() -> ParserConfig {
    // The whole-input and byte-by-byte comparisons are asserted only while the
    // resync work stays within the configured budget; an effectively unbounded
    // budget removes the work-window budget boundary from this invariant check.
    let limits = gnss_parser::Limits::default()
        .with_max_resync_work_bytes(usize::MAX)
        .unwrap_or_default();
    ParserConfig::new().with_limits(limits)
}

fn observe(event: Result<Message<'_>, Error>) -> Result<Vec<u8>, Error> {
    match event {
        Ok(Message::Nmea(nmea)) => Ok(nmea.raw().to_vec()),
        Ok(Message::Ubx(ubx)) => Ok(ubx.raw().to_vec()),
        Ok(Message::Rtcm(rtcm)) => Ok(rtcm.raw().to_vec()),
        Ok(_) => Ok(Vec::new()),
        Err(error) => Err(error),
    }
}

fn check<const CAP: usize>(data: &[u8]) {
    // Feeding the input as one chunk and byte by byte must produce the same
    // events and statistics. Every accepted frame must be bounded and decode
    // again on its own.
    let config = unbounded_config();
    let mut whole = StreamParser::<CAP>::new(config);
    let mut whole_events: Vec<Result<Vec<u8>, Error>> = Vec::new();
    whole.feed(data, |event| whole_events.push(observe(event)));
    whole.finish(|event| whole_events.push(observe(event)));

    let mut split = StreamParser::<CAP>::new(config);
    let mut split_events: Vec<Result<Vec<u8>, Error>> = Vec::new();
    for byte in data {
        split.feed(&[*byte], |event| split_events.push(observe(event)));
    }
    split.finish(|event| split_events.push(observe(event)));

    assert_eq!(whole_events, split_events);
    assert_eq!(whole.stats(), split.stats());

    let max_nmea = config.limits().max_nmea_bytes();
    let max_ubx = usize::from(config.limits().max_ubx_payload());
    let max_rtcm = config.limits().max_rtcm_bytes();
    for event in &whole_events {
        if let Ok(raw) = event {
            let is_nmea = raw.first() == Some(&b'$');
            let is_ubx = matches!(raw.get(..2), Some([0xB5, 0x62]));
            let is_rtcm = raw.first() == Some(&0xD3);
            assert!(
                is_nmea || is_ubx || is_rtcm,
                "accepted frame must start with a sync sequence"
            );
            if is_nmea {
                assert!(raw.len() <= max_nmea);
            } else if is_ubx {
                assert!(raw.len() <= CAP);
                assert!(raw.len() <= max_ubx.saturating_add(8));
            } else {
                assert!(raw.len() <= CAP);
                assert!(raw.len() <= max_rtcm);
            }
            assert!(
                gnss_parser::decode_frame(raw).is_ok(),
                "an accepted stream frame must decode alone"
            );
        }
    }
}

fuzz_target!(|data: &[u8]| {
    // 1024 exercises the configured NMEA limit; 64 exercises the capacity
    // bound, including a candidate that reaches the buffer capacity.
    check::<1024>(data);
    check::<64>(data);
});
