#![no_main]

use gnss_parser::{Error, Message, ParserConfig, ProtocolMode, StreamParser};
use libfuzzer_sys::fuzz_target;

fn unbounded_config(mode: ProtocolMode) -> ParserConfig {
    // The whole-input and byte-by-byte comparisons are asserted only while the
    // resync work stays within the configured work window; an effectively
    // unbounded budget removes the work-window boundary from this check.
    let limits = gnss_parser::Limits::default()
        .with_max_resync_work_bytes(usize::MAX)
        .unwrap_or_default();
    ParserConfig::new()
        .with_limits(limits)
        .with_protocol_mode(mode)
}

fn observe(event: Result<Message<'_>, Error>) -> Result<Vec<u8>, Error> {
    match event {
        Ok(Message::Nmea(message)) => Ok(message.raw().to_vec()),
        Ok(Message::Ubx(message)) => Ok(message.raw().to_vec()),
        Ok(Message::Rtcm(message)) => Ok(message.raw().to_vec()),
        Ok(_) => Ok(Vec::new()),
        Err(error) => Err(error),
    }
}

fn check<const CAP: usize>(data: &[u8], config: ParserConfig) {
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
    let budget = config.limits().max_resync_work_bytes();
    let mode = config.protocol_mode();
    for event in &whole_events {
        match event {
            Ok(raw) => {
                let is_nmea = raw.first() == Some(&b'$');
                let is_ubx = matches!(raw.get(..2), Some([0xB5, 0x62]));
                let is_rtcm = raw.first() == Some(&0xD3);
                assert!(is_nmea || is_ubx || is_rtcm);
                match mode {
                    ProtocolMode::Nmea => assert!(is_nmea),
                    ProtocolMode::Ubx => assert!(is_ubx),
                    ProtocolMode::Rtcm => assert!(is_rtcm),
                    _ => {}
                }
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
            Err(Error::ScanWorkExceeded { budget: reported }) => {
                assert_eq!(*reported, budget);
            }
            Err(_) => {}
        }
    }
}

fn check_small_budget<const CAP: usize>(
    data: &[u8],
    mode: ProtocolMode,
    limits: gnss_parser::Limits,
) {
    let config = ParserConfig::new()
        .with_limits(limits)
        .with_protocol_mode(mode);
    let mut parser = StreamParser::<CAP>::new(config);
    let mut handle = |event: Result<Message<'_>, Error>| match event {
        Ok(Message::Nmea(message)) => {
            assert!(gnss_parser::decode_frame(message.raw()).is_ok());
        }
        Ok(Message::Ubx(message)) => {
            assert!(gnss_parser::decode_frame(message.raw()).is_ok());
        }
        Ok(Message::Rtcm(message)) => {
            assert!(gnss_parser::decode_frame(message.raw()).is_ok());
        }
        Ok(_) => {}
        Err(Error::ScanWorkExceeded { budget }) => assert_eq!(budget, 32),
        Err(_) => {}
    };
    parser.feed(data, &mut handle);
    parser.finish(&mut handle);
}

fuzz_target!(|data: &[u8]| {
    let modes = [
        ProtocolMode::Auto,
        ProtocolMode::Nmea,
        ProtocolMode::Ubx,
        ProtocolMode::Rtcm,
    ];
    for mode in modes {
        let config = unbounded_config(mode);
        // 1029 is the protocol maximum for RTCM; 64 and 8 exercise capacity
        // boundaries, including the RTCM/UBX minimum frame length.
        check::<1029>(data, config);
        check::<64>(data, config);
        check::<8>(data, config);
    }

    // A small budget must still terminate, report the configured budget, and
    // decode any accepted frame on its own, across every protocol mode and
    // capacity. Chunking invariance is not asserted here because the budget is
    // a work-window budget: a window starts at each feed or finish call and
    // resets when ScanWorkExceeded is emitted, so chunking can change the event
    // sequence once a window exceeds the budget.
    let limits = gnss_parser::Limits::default()
        .with_max_resync_work_bytes(32)
        .unwrap_or_default();
    for mode in [
        ProtocolMode::Auto,
        ProtocolMode::Nmea,
        ProtocolMode::Ubx,
        ProtocolMode::Rtcm,
    ] {
        check_small_budget::<1029>(data, mode, limits);
        check_small_budget::<64>(data, mode, limits);
        check_small_budget::<8>(data, mode, limits);
    }
});
