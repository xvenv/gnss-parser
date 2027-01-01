#![no_main]

use gnss_parser::{Error, Message, ParserConfig, ProtocolMode, StreamParser};
use libfuzzer_sys::fuzz_target;

fn unbounded_config(mode: ProtocolMode) -> ParserConfig {
    // The whole-input and byte-by-byte comparisons are asserted only while the
    // resync work stays within the configured budget; an effectively unbounded
    // budget removes the work-window budget boundary from this invariant check.
    let limits = gnss_parser::Limits::default()
        .with_max_resync_work_bytes(usize::MAX)
        .unwrap_or_default();
    ParserConfig::new()
        .with_limits(limits)
        .with_protocol_mode(mode)
}

fn observe(event: Result<Message<'_>, Error>) -> Result<Vec<u8>, Error> {
    match event {
        Ok(Message::Rtcm(message)) => Ok(message.raw().to_vec()),
        Ok(Message::Nmea(message)) => Ok(message.raw().to_vec()),
        Ok(Message::Ubx(message)) => Ok(message.raw().to_vec()),
        Ok(_) => Ok(Vec::new()),
        Err(error) => Err(error),
    }
}

fn check<const CAP: usize>(data: &[u8]) {
    // Whole-input and byte-by-byte feeding must produce the same events and
    // statistics in automatic and RTCM-pinned modes. Every accepted frame
    // must respect the effective bounds and decode again on its own.
    let configs = [
        unbounded_config(ProtocolMode::Auto),
        unbounded_config(ProtocolMode::Rtcm),
    ];
    for config in configs {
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
                let is_rtcm = raw.first() == Some(&0xD3);
                let is_nmea = raw.first() == Some(&b'$');
                let is_ubx = matches!(raw.get(..2), Some([0xB5, 0x62]));
                assert!(
                    is_rtcm || is_nmea || is_ubx,
                    "accepted frame must start with a sync sequence"
                );
                if is_rtcm {
                    assert!(raw.len() <= CAP);
                    assert!(raw.len() <= max_rtcm);
                } else if is_nmea {
                    assert!(raw.len() <= max_nmea);
                } else {
                    assert!(raw.len() <= CAP);
                    assert!(raw.len() <= max_ubx.saturating_add(8));
                }
                assert!(
                    gnss_parser::decode_frame(raw).is_ok(),
                    "an accepted stream frame must decode alone"
                );
            }
        }
    }
}

fuzz_target!(|data: &[u8]| {
    // 1029 is the protocol maximum, 64 exercises the capacity bound, and 8 is
    // the shortest complete RTCM message where RTCM recognition is enabled.
    check::<1029>(data);
    check::<64>(data);
    check::<8>(data);
});
