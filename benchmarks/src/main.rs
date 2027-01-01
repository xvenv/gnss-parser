//! Deterministic benchmark harness for `gnss-parser`.
//!
//! Run from this directory with `cargo run --release`. Inputs are built
//! deterministically from the public protocol examples and fixed builders used
//! by the crate tests; the harness has no randomness and no third-party
//! dependencies. Timings depend on the host; the parser work counters are
//! deterministic for a given binary and configuration.

use std::hint::black_box;
use std::time::{Duration, Instant};

use gnss_parser::checksum::{nmea_checksum, ubx_checksum};
use gnss_parser::nmea::{NmeaMessage, PubxMessage};
use gnss_parser::{Error, Limits, Message, ParserConfig, StreamParser, decode_frame_with_config};

const DECODE_ITERATIONS: usize = 100_000;
const DECODE_MAX_ITERATIONS: usize = 20_000;
const DECODE_WARMUP: usize = 1_000;
const STREAM_ITERATIONS: usize = 10_000;
const STREAM_WARMUP: usize = 100;
const STREAM_CHUNK: usize = 64;
const WORK_ITERATIONS: usize = 8;
const WORK_MAX_ITERATIONS: usize = 200;

const GGA_FRAME: &[u8] =
    b"$GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000*5B\r\n";
const RMC_FRAME: &[u8] = b"$GPRMC,001031.00,A,4404.13993,N,12118.86023,W,0.146,,100117,,,A*65\r\n";
const GSA_FRAME: &[u8] = b"$GNGSA,A,3,80,71,73,79,69,,,,,,,,1.83,1.09,1.47*17\r\n";
const GSV_FRAME: &[u8] =
    b"$GPGSV,3,1,11,03,03,111,00,04,15,270,00,06,01,010,00,13,06,292,00*74\r\n";
const GLL_FRAME: &[u8] = b"$GNGLL,4404.14012,N,12118.85993,W,001037.00,A,A*67\r\n";
const VTG_FRAME: &[u8] = b"$GPVTG,220.86,T,,M,2.550,N,4.724,K,A*34\r\n";
const ZDA_FRAME: &[u8] = b"$GPZDA,160012.71,11,03,2004,-1,00*7D\r\n";

const PUBX_00_PAYLOAD: &str = "PUBX,00,081350.00,4717.113210,N,00833.915187,E,546.589,G3,2.1,2.0,0.007,77.52,0.007,,0.92,1.19,0.77,9,0,0";
const PUBX_03_PAYLOAD: &str = "PUBX,03,11,23,-,,,45,010,29,-,,,46,013,07,-,,,42,015,08,U,067,31,42,025,10,U,195,33,46,026,18,U,326,08,39,026,17,-,,,32,015,26,U,306,66,48,025,27,U,073,10,36,026,28,U,089,61,46,024,15,-,,,39,014";
const PUBX_04_PAYLOAD: &str = "PUBX,04,073731.00,091202,113851.00,1196,15D,1930035,-2660.664,43,";

const RTCM_1005: [u8; 25] = [
    0xD3, 0x00, 0x13, 0x3E, 0xD7, 0xD3, 0x02, 0x02, 0x98, 0x0E, 0xDE, 0xEF, 0x34, 0xB4, 0xBD, 0x62,
    0xAC, 0x09, 0x41, 0x98, 0x6F, 0x33, 0x36, 0x0B, 0x98,
];
const RTCM_1074: [u8; 65] = [
    0xD3, 0x00, 0x3B, 0x43, 0x20, 0x2A, 0x52, 0x41, 0x21, 0x00, 0x00, 0x00, 0x12, 0x08, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x40, 0x00, 0x76, 0x8C, 0x8E, 0x91, 0x00, 0x20, 0x18, 0x00,
    0x3E, 0x8F, 0x06, 0x00, 0x00, 0x00, 0xFA, 0x7D, 0x12, 0x01, 0x38, 0x83, 0xF8, 0xAD, 0x00, 0x09,
    0xC4, 0x00, 0x61, 0xA8, 0xFF, 0x15, 0xA1, 0x9E, 0x26, 0x89, 0x6D, 0x74, 0x5F, 0x50, 0xA0, 0x21,
    0x25,
];
const RTCM_1077: [u8; 57] = [
    0xD3, 0x00, 0x33, 0x43, 0x57, 0xD3, 0x52, 0x65, 0xC0, 0x00, 0x00, 0x00, 0x40, 0x08, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x68, 0xC9, 0x80, 0x10, 0x00, 0xC9, 0xF6, 0x40,
    0x33, 0x5F, 0x9F, 0x8E, 0x01, 0x15, 0xC2, 0x5A, 0xD0, 0xFF, 0xFF, 0xF9, 0x36, 0x05, 0x80, 0x5A,
    0x14, 0x56, 0xF1, 0xF0, 0x7D, 0x00, 0xF3, 0xB2, 0x84,
];

fn nmea_frame(payload: &str) -> Vec<u8> {
    let mut raw = Vec::new();
    raw.push(b'$');
    raw.extend_from_slice(payload.as_bytes());
    let checksum = nmea_checksum(payload.as_bytes());
    raw.extend_from_slice(format!("*{checksum:02X}\r\n").as_bytes());
    raw
}

fn ubx_frame(class: u8, id: u8, payload: &[u8]) -> Vec<u8> {
    let Ok(length) = u16::try_from(payload.len()) else {
        return Vec::new();
    };
    let mut body = Vec::new();
    body.push(class);
    body.push(id);
    body.extend_from_slice(&length.to_le_bytes());
    body.extend_from_slice(payload);
    let checksum = ubx_checksum(&body);
    let mut raw = Vec::new();
    raw.extend_from_slice(&[0xB5, 0x62]);
    raw.extend_from_slice(&body);
    raw.extend_from_slice(&checksum);
    raw
}

fn pubx03_max_frame() -> Vec<u8> {
    let mut payload = String::from("PUBX,03,255");
    for _ in 0..255 {
        payload.push_str(",0,U,,,0,0");
    }
    nmea_frame(&payload)
}

fn wide_config() -> Result<ParserConfig, String> {
    let limits = Limits::default()
        .with_max_nmea_bytes(4096)
        .map_err(|error| format!("{error:?}"))?;
    Ok(ParserConfig::new().with_limits(limits))
}

#[derive(Debug, Clone, Copy)]
struct DecodeRow {
    name: &'static str,
    frames_per_iter: usize,
    bytes_per_iter: usize,
    iterations: usize,
    accepted_per_iter: usize,
    duration: Duration,
}

impl DecodeRow {
    fn total_frames(&self) -> usize {
        self.frames_per_iter.saturating_mul(self.iterations)
    }

    fn total_bytes(&self) -> usize {
        self.bytes_per_iter.saturating_mul(self.iterations)
    }

    fn ns_per_frame(&self) -> f64 {
        let frames = self.total_frames();
        if frames == 0 {
            return 0.0;
        }
        self.duration.as_secs_f64() * 1e9 / (frames as f64)
    }

    fn mib_per_sec(&self) -> f64 {
        let seconds = self.duration.as_secs_f64();
        if seconds <= 0.0 {
            return 0.0;
        }
        (self.total_bytes() as f64) / seconds / (1024.0 * 1024.0)
    }
}

fn decode_run<F>(frames: &[&[u8]], config: &ParserConfig, decode: &mut F) -> usize
where
    F: FnMut(&[u8], &ParserConfig) -> bool,
{
    let mut accepted = 0usize;
    for frame in frames {
        if decode(frame, config) {
            accepted = accepted.saturating_add(1);
        }
    }
    accepted
}

fn measure_decode<F>(
    name: &'static str,
    frames: &[&[u8]],
    iterations: usize,
    config: &ParserConfig,
    mut decode: F,
) -> Result<DecodeRow, String>
where
    F: FnMut(&[u8], &ParserConfig) -> bool,
{
    let accepted = decode_run(frames, config, &mut decode);
    if accepted != frames.len() {
        return Err(format!(
            "{name}: expected {} accepted frames, got {accepted}",
            frames.len()
        ));
    }
    for _ in 0..DECODE_WARMUP {
        black_box(decode_run(frames, config, &mut decode));
    }
    let start = Instant::now();
    for _ in 0..iterations {
        black_box(decode_run(frames, config, &mut decode));
    }
    let duration = start.elapsed();
    let bytes_per_iter = frames
        .iter()
        .map(|frame| frame.len())
        .fold(0usize, |total, len| total.saturating_add(len));
    Ok(DecodeRow {
        name,
        frames_per_iter: frames.len(),
        bytes_per_iter,
        iterations,
        accepted_per_iter: accepted,
        duration,
    })
}

#[derive(Debug, Clone, Copy)]
struct StreamRow {
    name: &'static str,
    frames_per_iter: usize,
    bytes_per_iter: usize,
    chunk: usize,
    iterations: usize,
    accepted_per_iter: usize,
    errors_per_iter: usize,
    duration: Duration,
}

impl StreamRow {
    fn total_frames(&self) -> usize {
        self.frames_per_iter.saturating_mul(self.iterations)
    }

    fn total_bytes(&self) -> usize {
        self.bytes_per_iter.saturating_mul(self.iterations)
    }

    fn ns_per_byte(&self) -> f64 {
        let bytes = self.total_bytes();
        if bytes == 0 {
            return 0.0;
        }
        self.duration.as_secs_f64() * 1e9 / (bytes as f64)
    }

    fn mib_per_sec(&self) -> f64 {
        let seconds = self.duration.as_secs_f64();
        if seconds <= 0.0 {
            return 0.0;
        }
        (self.total_bytes() as f64) / seconds / (1024.0 * 1024.0)
    }

    fn frames_per_sec(&self) -> f64 {
        let seconds = self.duration.as_secs_f64();
        if seconds <= 0.0 {
            return 0.0;
        }
        (self.total_frames() as f64) / seconds
    }
}

fn stream_run<const CAP: usize>(
    stream: &[u8],
    chunk: usize,
    config: &ParserConfig,
) -> (usize, usize) {
    let mut parser = StreamParser::<CAP>::new(*config);
    let mut accepted = 0usize;
    let mut errors = 0usize;
    {
        let mut on_event = |event: Result<Message<'_>, Error>| match event {
            Ok(_) => accepted = accepted.saturating_add(1),
            Err(_) => errors = errors.saturating_add(1),
        };
        for part in stream.chunks(chunk) {
            parser.feed(part, &mut on_event);
        }
        parser.finish(&mut on_event);
    }
    (accepted, errors)
}

fn measure_stream<const CAP: usize>(
    name: &'static str,
    stream: &[u8],
    frames_per_iter: usize,
    chunk: usize,
    iterations: usize,
    config: &ParserConfig,
) -> Result<StreamRow, String> {
    let (accepted, errors) = stream_run::<CAP>(stream, chunk, config);
    if accepted != frames_per_iter || errors != 0 {
        return Err(format!(
            "{name}: expected {frames_per_iter} frames and 0 errors, got {accepted} frames and {errors} errors"
        ));
    }
    for _ in 0..STREAM_WARMUP {
        black_box(stream_run::<CAP>(stream, chunk, config));
    }
    let start = Instant::now();
    for _ in 0..iterations {
        black_box(stream_run::<CAP>(stream, chunk, config));
    }
    let duration = start.elapsed();
    Ok(StreamRow {
        name,
        frames_per_iter,
        bytes_per_iter: stream.len(),
        chunk,
        iterations,
        accepted_per_iter: accepted,
        errors_per_iter: errors,
        duration,
    })
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct WorkCounters {
    valid_frames: u64,
    errors: u64,
    scan_work_exceeded: u64,
    malformed_frames: u64,
    too_long_frames: u64,
    checksum_failures: u64,
    skipped_noise_bytes: u64,
    resync_work_bytes: u64,
}

fn work_run<const CAP: usize>(input: &[u8], config: &ParserConfig) -> WorkCounters {
    let mut parser = StreamParser::<CAP>::new(*config);
    let mut counters = WorkCounters::default();
    {
        let mut on_event = |event: Result<Message<'_>, Error>| match event {
            Ok(_) => counters.valid_frames = counters.valid_frames.saturating_add(1),
            Err(Error::ScanWorkExceeded { .. }) => {
                counters.errors = counters.errors.saturating_add(1);
                counters.scan_work_exceeded = counters.scan_work_exceeded.saturating_add(1);
            }
            Err(_) => counters.errors = counters.errors.saturating_add(1),
        };
        parser.feed(input, &mut on_event);
        parser.finish(&mut on_event);
    }
    let stats = parser.stats();
    counters.malformed_frames = stats.malformed_frames();
    counters.too_long_frames = stats.too_long_frames();
    counters.checksum_failures = stats.checksum_failures();
    counters.skipped_noise_bytes = stats.skipped_noise_bytes();
    counters.resync_work_bytes = stats.resync_work_bytes();
    counters
}

#[derive(Debug, Clone, Copy)]
struct WorkRow {
    name: &'static str,
    bytes: usize,
    iterations: usize,
    counters: WorkCounters,
    duration: Duration,
}

impl WorkRow {
    fn per_run_secs(&self) -> f64 {
        if self.iterations == 0 {
            return 0.0;
        }
        self.duration.as_secs_f64() / (self.iterations as f64)
    }

    fn ns_per_byte(&self) -> f64 {
        if self.bytes == 0 {
            return 0.0;
        }
        self.per_run_secs() * 1e9 / (self.bytes as f64)
    }

    fn work_per_input_byte(&self) -> f64 {
        if self.bytes == 0 {
            return 0.0;
        }
        self.counters.resync_work_bytes as f64 / (self.bytes as f64)
    }
}

fn measure_work<const CAP: usize>(
    name: &'static str,
    input: &[u8],
    iterations: usize,
    config: &ParserConfig,
) -> Result<WorkRow, String> {
    let first = work_run::<CAP>(input, config);
    let second = work_run::<CAP>(input, config);
    if first != second {
        return Err(format!("{name}: non-deterministic work counters"));
    }
    let start = Instant::now();
    for _ in 0..iterations {
        black_box(work_run::<CAP>(input, config));
    }
    let duration = start.elapsed();
    Ok(WorkRow {
        name,
        bytes: input.len(),
        iterations,
        counters: first,
        duration,
    })
}

fn repeat_frames(frames: &[&[u8]], repeats: usize) -> Vec<u8> {
    let mut out = Vec::new();
    for _ in 0..repeats {
        for frame in frames {
            out.extend_from_slice(frame);
        }
    }
    out
}

fn dense_nmea_starts() -> Vec<u8> {
    let mut out = Vec::new();
    for _ in 0..256 {
        out.extend(std::iter::repeat_n(b'$', 250));
        out.extend_from_slice(b"*00\r\n");
    }
    out
}

fn dense_ubx_sync() -> Vec<u8> {
    let mut out = Vec::new();
    for _ in 0..32_768 {
        out.extend_from_slice(&[0xB5, 0x62]);
    }
    out
}

fn dense_rtcm_preamble() -> Vec<u8> {
    let mut out = Vec::new();
    for _ in 0..21_760 {
        out.extend_from_slice(&[0xD3, 0x03, 0xFF]);
    }
    out
}

fn pubx03_missing_groups() -> Vec<u8> {
    let frame = nmea_frame("PUBX,03,255");
    let mut out = Vec::new();
    for _ in 0..3_840 {
        out.extend_from_slice(&frame);
    }
    out
}

struct Corpus {
    nmea: Vec<&'static [u8]>,
    pubx: Vec<Vec<u8>>,
    ubx: Vec<Vec<u8>>,
    rtcm: Vec<Vec<u8>>,
    mixed: Vec<Vec<u8>>,
}

fn corpora() -> Corpus {
    let pubx00 = nmea_frame(PUBX_00_PAYLOAD);
    let pubx03 = nmea_frame(PUBX_03_PAYLOAD);
    let pubx04 = nmea_frame(PUBX_04_PAYLOAD);
    let ubx_pvt = ubx_frame(0x01, 0x07, &[0u8; 92]);
    let ubx_posllh = ubx_frame(0x01, 0x02, &[0u8; 28]);
    let ubx_monver = ubx_frame(0x0A, 0x04, &[0u8; 70]);
    let rtcm_1005 = RTCM_1005.to_vec();
    let rtcm_1074 = RTCM_1074.to_vec();
    let rtcm_1077 = RTCM_1077.to_vec();
    let mixed = vec![
        GGA_FRAME.to_vec(),
        pubx00.clone(),
        ubx_pvt.clone(),
        rtcm_1005.clone(),
        RMC_FRAME.to_vec(),
        rtcm_1074.clone(),
        pubx03.clone(),
    ];
    Corpus {
        nmea: vec![
            GGA_FRAME, RMC_FRAME, GSA_FRAME, GSV_FRAME, GLL_FRAME, VTG_FRAME, ZDA_FRAME,
        ],
        pubx: vec![pubx00, pubx03, pubx04],
        ubx: vec![ubx_pvt, ubx_posllh, ubx_monver],
        rtcm: vec![rtcm_1005, rtcm_1074, rtcm_1077],
        mixed,
    }
}

fn as_slices(frames: &[Vec<u8>]) -> Vec<&[u8]> {
    frames.iter().map(Vec::as_slice).collect()
}

fn run_decode_section() -> Result<(), String> {
    let corpus = corpora();
    let pubx_slices = as_slices(&corpus.pubx);
    let ubx_slices = as_slices(&corpus.ubx);
    let rtcm_slices = as_slices(&corpus.rtcm);
    let mixed_slices = as_slices(&corpus.mixed);
    let default_config = ParserConfig::default();
    let wide = wide_config()?;
    let pubx_max = pubx03_max_frame();
    let pubx_max_slices = [pubx_max.as_slice()];

    let rows = vec![
        measure_decode(
            "nmea",
            &corpus.nmea,
            DECODE_ITERATIONS,
            &default_config,
            |frame, config| gnss_parser::nmea::decode_frame_with_config(frame, config).is_ok(),
        )?,
        measure_decode(
            "pubx",
            &pubx_slices,
            DECODE_ITERATIONS,
            &default_config,
            |frame, config| gnss_parser::nmea::decode_frame_with_config(frame, config).is_ok(),
        )?,
        measure_decode(
            "ubx",
            &ubx_slices,
            DECODE_ITERATIONS,
            &default_config,
            |frame, config| gnss_parser::ubx::decode_frame_with_config(frame, config).is_ok(),
        )?,
        measure_decode(
            "rtcm",
            &rtcm_slices,
            DECODE_ITERATIONS,
            &default_config,
            |frame, config| gnss_parser::rtcm::decode_frame_with_config(frame, config).is_ok(),
        )?,
        measure_decode(
            "mixed",
            &mixed_slices,
            DECODE_ITERATIONS,
            &default_config,
            |frame, config| decode_frame_with_config(frame, config).is_ok(),
        )?,
        measure_decode(
            "pubx03_max",
            &pubx_max_slices,
            DECODE_MAX_ITERATIONS,
            &wide,
            |frame, config| gnss_parser::nmea::decode_frame_with_config(frame, config).is_ok(),
        )?,
    ];

    let message = gnss_parser::nmea::decode_frame_with_config(&pubx_max, &wide)
        .map_err(|error| format!("pubx03_max: {error:?}"))?;
    let NmeaMessage::Pubx(PubxMessage::SatelliteStatus(status)) = message else {
        return Err("pubx03_max: expected PUBX,03".to_string());
    };
    if status.satellite_count != 255 || status.satellites().count() != 255 {
        return Err("pubx03_max: expected 255 satellites".to_string());
    }

    println!();
    println!("== Decode throughput (per-protocol decoder, default config unless noted) ==");
    println!(
        "{:<12} {:>6} {:>7} {:>8} {:>8} {:>10} {:>8} {:>9}",
        "case", "frames", "bytes", "iters", "ms", "ns/frame", "MiB/s", "accepted"
    );
    for row in &rows {
        println!(
            "{:<12} {:>6} {:>7} {:>8} {:>8.2} {:>10.1} {:>8.2} {:>9}",
            row.name,
            row.frames_per_iter,
            row.bytes_per_iter,
            row.iterations,
            row.duration.as_secs_f64() * 1e3,
            row.ns_per_frame(),
            row.mib_per_sec(),
            row.accepted_per_iter
        );
    }
    println!("note: pubx03_max uses max_nmea_bytes = 4096 and 255 satellite groups;");
    println!("      mixed uses the top-level auto-detecting decoder.");
    Ok(())
}

fn run_stream_section() -> Result<(), String> {
    let corpus = corpora();
    let pubx_slices = as_slices(&corpus.pubx);
    let ubx_slices = as_slices(&corpus.ubx);
    let rtcm_slices = as_slices(&corpus.rtcm);
    let default_config = ParserConfig::default();

    let nmea_rounds = 8usize;
    let pubx_rounds = 12usize;
    let ubx_rounds = 20usize;
    let rtcm_rounds = 30usize;
    let mixed_rounds = 8usize;

    let nmea_stream = repeat_frames(&corpus.nmea, nmea_rounds);
    let pubx_stream = repeat_frames(&pubx_slices, pubx_rounds);
    let ubx_stream = repeat_frames(&ubx_slices, ubx_rounds);
    let rtcm_stream = repeat_frames(&rtcm_slices, rtcm_rounds);
    let mut mixed_stream = Vec::new();
    for _ in 0..mixed_rounds {
        mixed_stream.extend_from_slice(b"noise ");
        for frame in &corpus.mixed {
            mixed_stream.extend_from_slice(frame);
        }
        mixed_stream.extend_from_slice(b"gap");
    }

    let rows = vec![
        measure_stream::<8192>(
            "nmea",
            &nmea_stream,
            corpus.nmea.len().saturating_mul(nmea_rounds),
            STREAM_CHUNK,
            STREAM_ITERATIONS,
            &default_config,
        )?,
        measure_stream::<8192>(
            "pubx",
            &pubx_stream,
            corpus.pubx.len().saturating_mul(pubx_rounds),
            STREAM_CHUNK,
            STREAM_ITERATIONS,
            &default_config,
        )?,
        measure_stream::<8192>(
            "ubx",
            &ubx_stream,
            corpus.ubx.len().saturating_mul(ubx_rounds),
            STREAM_CHUNK,
            STREAM_ITERATIONS,
            &default_config,
        )?,
        measure_stream::<8192>(
            "rtcm",
            &rtcm_stream,
            corpus.rtcm.len().saturating_mul(rtcm_rounds),
            STREAM_CHUNK,
            STREAM_ITERATIONS,
            &default_config,
        )?,
        measure_stream::<8192>(
            "mixed",
            &mixed_stream,
            corpus.mixed.len().saturating_mul(mixed_rounds),
            STREAM_CHUNK,
            STREAM_ITERATIONS,
            &default_config,
        )?,
    ];

    println!();
    println!("== Stream throughput (StreamParser<8192>, auto mode, 64-byte chunks) ==");
    println!(
        "{:<8} {:>6} {:>7} {:>5} {:>8} {:>8} {:>10} {:>10} {:>9} {:>9}",
        "case",
        "frames",
        "bytes",
        "chunk",
        "iters",
        "ms",
        "MiB/s",
        "frames/s",
        "ns/byte",
        "accepted"
    );
    for row in &rows {
        println!(
            "{:<8} {:>6} {:>7} {:>5} {:>8} {:>8.2} {:>10.2} {:>10.1} {:>9.2} {:>9}",
            row.name,
            row.frames_per_iter,
            row.bytes_per_iter,
            row.chunk,
            row.iterations,
            row.duration.as_secs_f64() * 1e3,
            row.mib_per_sec(),
            row.frames_per_sec(),
            row.ns_per_byte(),
            row.accepted_per_iter
        );
    }
    println!("note: the mixed stream interleaves NMEA, PUBX, UBX, and RTCM frames with noise;");
    println!(
        "      {:>4} errors per iteration were observed in every case.",
        rows.iter()
            .map(|row| row.errors_per_iter)
            .max()
            .unwrap_or(0)
    );
    Ok(())
}

fn run_work_section() -> Result<(), String> {
    let default_config = ParserConfig::default();
    let wide = wide_config()?;
    let nmea_dense = dense_nmea_starts();
    let ubx_dense = dense_ubx_sync();
    let rtcm_dense = dense_rtcm_preamble();
    let pubx_missing = pubx03_missing_groups();
    let pubx_max = pubx03_max_frame();

    let nmea_row = measure_work::<8192>(
        "nmea_dense_starts",
        &nmea_dense,
        WORK_ITERATIONS,
        &default_config,
    )?;
    let ubx_row = measure_work::<8192>(
        "ubx_dense_sync",
        &ubx_dense,
        WORK_ITERATIONS,
        &default_config,
    )?;
    let rtcm_row = measure_work::<8192>(
        "rtcm_dense_preamble",
        &rtcm_dense,
        WORK_ITERATIONS,
        &default_config,
    )?;
    let pubx_max_row =
        measure_work::<4096>("pubx03_max_255_sats", &pubx_max, WORK_MAX_ITERATIONS, &wide)?;
    let pubx_missing_row = measure_work::<8192>(
        "pubx03_missing_groups",
        &pubx_missing,
        WORK_ITERATIONS,
        &default_config,
    )?;

    let nmea_bytes = u64::try_from(nmea_row.bytes).unwrap_or(u64::MAX);
    if nmea_row.counters.errors == 0 || nmea_row.counters.resync_work_bytes <= nmea_bytes {
        return Err("nmea_dense_starts: expected resync amplification".to_string());
    }
    let ubx_bytes = u64::try_from(ubx_row.bytes).unwrap_or(u64::MAX);
    if ubx_row.counters.too_long_frames == 0 || ubx_row.counters.resync_work_bytes <= ubx_bytes {
        return Err("ubx_dense_sync: expected over-limit resync amplification".to_string());
    }
    let rtcm_bytes = u64::try_from(rtcm_row.bytes).unwrap_or(u64::MAX);
    if rtcm_row.counters.checksum_failures == 0 || rtcm_row.counters.resync_work_bytes <= rtcm_bytes
    {
        return Err("rtcm_dense_preamble: expected CRC resync amplification".to_string());
    }
    if pubx_max_row.counters.valid_frames != 1
        || pubx_max_row.counters.errors != 0
        || pubx_max_row.counters.resync_work_bytes != 0
    {
        return Err("pubx03_max_255_sats: expected one valid frame and no resync work".to_string());
    }
    if pubx_missing_row.counters.errors == 0 || pubx_missing_row.counters.malformed_frames == 0 {
        return Err("pubx03_missing_groups: expected malformed frames".to_string());
    }

    let rows = [nmea_row, ubx_row, rtcm_row, pubx_max_row, pubx_missing_row];
    println!();
    println!("== Worst-case work (single feed, then finish; counters are per run) ==");
    println!(
        "{:<24} {:>6} {:>5} {:>8} {:>8} {:>5} {:>6} {:>5} {:>7} {:>8} {:>8} {:>7} {:>10} {:>9}",
        "case",
        "bytes",
        "iters",
        "ms/run",
        "ns/byte",
        "valid",
        "errors",
        "scan",
        "malfrm",
        "toolong",
        "chkfail",
        "skip",
        "resync",
        "work/in"
    );
    for row in &rows {
        let counters = row.counters;
        println!(
            "{:<24} {:>6} {:>5} {:>8.3} {:>8.2} {:>5} {:>6} {:>5} {:>7} {:>8} {:>8} {:>7} {:>10} {:>9.1}",
            row.name,
            row.bytes,
            row.iterations,
            row.per_run_secs() * 1e3,
            row.ns_per_byte(),
            counters.valid_frames,
            counters.errors,
            counters.scan_work_exceeded,
            counters.malformed_frames,
            counters.too_long_frames,
            counters.checksum_failures,
            counters.skipped_noise_bytes,
            counters.resync_work_bytes,
            row.work_per_input_byte()
        );
    }
    println!("note: nmea_dense_starts = 256 repeats of 250 '$' bytes followed by '*00\\r\\n';");
    println!("      ubx_dense_sync = 32768 repeats of B5 62; rtcm_dense_preamble = 21760 repeats");
    println!("      of D3 03 FF; pubx03_max_255_sats = one valid 2561-byte-payload PUBX,03 frame");
    println!(
        "      with 255 groups and max_nmea_bytes = 4096; pubx03_missing_groups = 3840 repeats"
    );
    println!("      of $PUBX,03,255 with a valid checksum and no groups.");
    Ok(())
}

fn main() -> Result<(), String> {
    let profile = if cfg!(debug_assertions) {
        "debug"
    } else {
        "release"
    };
    println!("gnss-parser deterministic benchmark harness");
    println!(
        "profile={profile}; decode_iterations={DECODE_ITERATIONS}; stream_iterations={STREAM_ITERATIONS}; chunk={STREAM_CHUNK}; work_iterations={WORK_ITERATIONS}"
    );
    run_decode_section()?;
    run_stream_section()?;
    run_work_section()?;
    Ok(())
}
