# gnss-parser

A platform-agnostic, sans-I/O Rust parser for GNSS receiver protocols:
NMEA 0183 (including u-blox PUBX), u-blox UBX, and RTCM 3.x. The workspace also
contains an optional aggregate state layer that combines selected decoded facts
into a current navigation view.

The parser takes caller-supplied bytes and returns typed messages or typed
errors. It performs no I/O, keeps no clock, and makes no assumption about the
consumer that embeds it.

## Workspace

| Crate | Role |
|---|---|
| `gnss-parser` | Framing, validation, and typed decoding for NMEA 0183, PUBX, UBX, and RTCM 3. `#![no_std]`, zero third-party runtime dependencies, no allocator on the core path. |
| `gnss-state` | Optional aggregate state view over decoded messages: fact merging, source precedence, freshness, UTC/GPS normalization, and GSV page assembly. `#![no_std]` with `alloc`; depends only on `gnss-parser`. |

The repository layout is:

```text
.
|-- crates/gnss-parser   Core parser and streaming API
|-- crates/gnss-state    Optional state layer
|-- fuzz/                Detached libFuzzer workspace
|-- benchmarks/          Detached deterministic benchmark workspace
|-- scripts/verify.sh    Local verification gate
`-- rust-toolchain.toml  Pinned Rust 1.101.0 toolchain
```

## Protocol coverage

### NMEA 0183 and u-blox PUBX

- Framing with checksum validation and configurable policies.
- Typed decoding for GGA, RMC, GSA, GSV, GLL, VTG, ZDA, GNS, GST, GBS, GRS,
  DTM, and TXT sentences.
- Typed u-blox `PUBX,00` (position), `PUBX,03` (satellite status), and
  `PUBX,04` (time and clock) output messages.
- Generic proprietary `$P...` sentences and unknown sentence types are
  preserved rather than discarded.

### u-blox UBX

- Framing with `B5 62` sync, length validation, and Fletcher checksum.
- Typed decoding for 30 messages: NAV-POSECEF, NAV-POSLLH, NAV-STATUS,
  NAV-DOP, NAV-PVT, NAV-VELECEF, NAV-VELNED, NAV-TIMEGPS, NAV-TIMEUTC,
  NAV-CLOCK, NAV-TIMELS, NAV-SVINFO, NAV-SAT, NAV-SVIN, NAV-RELPOSNED,
  NAV-SIG, HNR-PVT, MON-VER, MON-HW, MON-IO, MON-MSGPP, ACK-ACK, ACK-NAK,
  RXM-RAWX, RXM-SFRBX, RXM-RTCM, RXM-MEASX, TIM-TP, TIM-TM2, and TIM-SVIN.
- Every typed message keeps its raw frame bytes and exposes raw wire integers
  alongside converted values. Well-formed frames outside the typed catalog are
  preserved as raw UBX frames.

### RTCM 3

- Framing with `D3` preamble, reserved bits, payload length, and CRC-24Q.
- Typed decoding for station coordinates (1005, 1006), antenna descriptors
  (1007, 1008), receiver and antenna descriptors (1033), GLONASS code-phase
  biases (1230), GPS/GLONASS/BeiDou/QZSS/Galileo F/NAV/Galileo I/NAV
  ephemerides (1019, 1020, 1042, 1044, 1045, 1046), and the shared
  MSM4/MSM5/MSM7 message numbers 107x-113x.
- Well-formed messages outside the typed catalog are preserved as raw RTCM
  frames.

### Aggregate state (`gnss-state`)

- Merges selected NMEA and UBX facts into time, time-of-day, position,
  altitude, velocity, DOP, accuracy, fix mode, satellites-used, assembled GSV
  satellite lists, and the latest UBX NAV-SAT satellite frame.
- Supports GGA, RMC, GLL, GNS, GSA, VTG, ZDA, GST, GBS, PUBX,00, PUBX,04, GSV,
  NAV-PVT, HNR-PVT, NAV-POSLLH, NAV-VELNED, NAV-DOP, NAV-TIMEGPS, NAV-TIMEUTC,
  and NAV-SAT as state sources. GST and GBS contribute accuracy and time of day
  only. NAV-SAT is stored separately from GSV and replaces the previous frame
  wholesale.
- Explicit policy: configurable source precedence (default UBX over NMEA),
  freshness by normalized protocol instant and caller tick, per-field merge
  and staleness for grouped facts, and `NoFix`/`TimeOnly` gating of solution
  facts.
- UTC/GPS normalization uses one explicit GPS-minus-UTC offset (default 18
  seconds) rather than a wall clock or historical leap-second table.
- Bounded multi-page GSV assembly grouped by talker and signal ID, with
  optional stale-page filtering and a configurable group limit.
- Bounded UBX NAV-SAT storage keeping only the latest frame, with a configurable
  entry ceiling and stale filtering.
- RTCM messages and other NMEA/UBX messages are ignored by the state layer.
  Callers supply observation ticks explicitly; there is no clock or global
  state.

## Quick start

The crates are not published to crates.io. Add them as path dependencies from
a checkout, or run the workspace commands directly:

```text
cargo test --workspace
./scripts/verify.sh all
```

The examples below assume `gnss-parser` is available as a dependency (and
`gnss-state` for the state example).

### Parse one frame

```rust
use gnss_parser::{decode_frame, Message, NmeaMessage};

fn main() -> Result<(), gnss_parser::Error> {
    let raw = b"$GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000*5B\r\n";

    match decode_frame(raw)? {
        Message::Nmea(NmeaMessage::Gga(gga)) => {
            if let (Some(latitude), Some(longitude)) = (gga.latitude, gga.longitude) {
                println!(
                    "lat={:.6}, lon={:.6}",
                    latitude.degrees(),
                    longitude.degrees()
                );
            }
            println!("satellites used: {:?}", gga.satellites_used);
        }
        _ => println!("not a GGA sentence"),
    }
    Ok(())
}
```

`decode_frame` detects the protocol from the leading byte: `$` selects NMEA,
`0xB5` selects UBX, and `0xD3` selects RTCM. Use `decode_frame_with` or
`decode_frame_with_config` to supply explicit limits and policies.

### Stream frames incrementally

`StreamParser` assembles frames from arbitrary input chunks in a fixed inline
buffer (default 8192 bytes). Decoded messages borrow the parser buffer and are
valid only during the callback; copy the fields that must be retained.

```rust
use gnss_parser::{Message, ParserConfig, StreamParser};

fn main() {
    let mut parser = StreamParser::<8192>::new(ParserConfig::default());
    let chunks: [&[u8]; 2] = [
        b"$GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000*5B\r\n",
        b"$GPRMC,001031.00,A,4404.13993,N,12118.86023,W,0.146,,100117,,,A*65\r\n",
    ];

    let mut decoded = 0usize;
    for chunk in chunks {
        parser.feed(chunk, |event| {
            if matches!(event, Ok(Message::Nmea(_))) {
                decoded += 1;
            }
        });
    }
    parser.finish(|event| {
        if matches!(event, Ok(Message::Nmea(_))) {
            decoded += 1;
        }
    });

    println!("decoded frames: {decoded}");
    println!("parser stats: {:?}", parser.stats());
}
```

### Aggregate facts with `gnss-state`

```rust
use gnss_parser::decode_frame;
use gnss_state::Aggregator;

fn main() -> Result<(), Box<dyn core::error::Error>> {
    let mut state = Aggregator::default();
    let gga = b"$GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000*5B\r\n";
    state.update(&decode_frame(gga)?, 1);

    let snapshot = state.snapshot(1);
    if let Some(position) = snapshot.position {
        println!(
            "lat={:.6}, lon={:.6}",
            position.value.latitude.degrees(),
            position.value.longitude.degrees()
        );
    }
    Ok(())
}
```

See the crate-level Rust documentation (`cargo doc --workspace --no-deps
--open`) for the complete policy, field mappings, and validation rules of both
crates.

## Design guarantees

- **Safe Rust:** `unsafe` is forbidden throughout the workspace.
- **No `std` required:** both crates are `#![no_std]`. The parser needs no
  allocator; `gnss-state` uses `alloc` for owned snapshot lists and bounded GSV
  group storage.
- **Zero third-party runtime dependencies:** the product workspace contains
  only first-party crates. `libfuzzer-sys` is confined to the detached fuzz
  workspace.
- **Hostile input:** frame lengths, field counts, offsets, and arithmetic are
  checked. Malformed input produces a typed `Error`; decoding does not panic
  or silently fall back on malformed input.
- **Bounded work:** `Limits` and `ParserConfig` bound NMEA sentence size, UBX
  payload size, RTCM frame size, and resynchronization work. `StreamParser`
  exposes saturating statistics and reports incomplete input on `finish`.
- **Raw bytes retained:** every decoded message borrows and retains its raw
  frame bytes, so callers can log or re-emit exactly what was received.
- **Explicit decoding boundary:** this workspace decodes messages. Encoding,
  device configuration, FFI, platform adapters, networking, storage, and
  session management are outside its scope.

## Verification, fuzzing, and benchmarks

The product verification gate is:

```text
./scripts/verify.sh all
```

It checks the pinned Rust 1.101.0 toolchain, formatting, clippy with
`-D warnings`, workspace tests and doctests, third-party runtime dependencies,
and host compile-level `no_std` builds for both crates. Additional stages:

```text
./scripts/verify.sh miri
./scripts/verify.sh fuzz
```

These require a nightly toolchain with Miri, or `cargo-fuzz`, respectively; a
missing prerequisite is reported as a failure rather than silently skipped. A
bare-metal target such as `thumbv7em-none-eabi` enables the target-level
`no_std` check when installed.

The detached workspaces are not part of the product dependency graph:

- `fuzz/` contains nine libFuzzer targets covering checksums, NMEA/UBX/RTCM
  framing and decoding, PUBX decoding, and streaming. Run it from `fuzz/`
  using `cargo fuzz` with a nightly toolchain.
- `benchmarks/` contains a deterministic benchmark harness for decode and
  stream throughput and worst-case resynchronization work. Run it from
  `benchmarks/` with `cargo run --release`. Timings are host-dependent; the
  harness validates corpus behavior and deterministic work counters.

## Status and limitations

- Workspace version is `0.1.0`; the crates are marked `publish = false` and are
  not published to crates.io.
- The state layer's precedence, freshness, fix-mode mapping, and GSV grouping
  are project policy, not protocol conformance claims. It merges GSV satellite
  lists only; UBX NAV-SAT/NAV-SVINFO and PUBX,03 lists are not merged.
- Time normalization uses one configured UTC offset rather than a historical
  leap-second table.
- The parser tests and fuzz targets use public protocol examples, documented
  layouts, and synthetic frames; no real receiver output or device log is
  bundled, and no receiver interoperability claim is made.
- The state layer has no wire parser and no separate fuzz or benchmark target.

## References

Links used during design and implementation. The primary NMEA 0183 standard
and the paid RTCM 10403.x standard were not read directly; their fields were
implemented from the public and vendor references below and from cross-checks
between them. Referenced documents remain the property of their respective
owners; no vendor code or fixtures were copied.

### NMEA 0183 and PUBX

- GPSD, *NMEA Revealed*: <https://gpsd.gitlab.io/gpsd/NMEA.html>. Used for
  field order, value meanings, and public sentence examples for GGA, RMC, GSA,
  GSV, GLL, VTG, ZDA, GNS, GST, GBS, GRS, and DTM.
- ArduSimple, NMEA PUBX,00 and PUBX,04 message pages (secondary):
  <https://www.ardusimple.com/nmea-protocol-and-message-description/nmea-pubx00-message/>
  and
  <https://www.ardusimple.com/nmea-protocol-and-message-description/nmea-pubx04-message/>.
- u-blox F9 HPG 1.32 Interface Description, `UBX-22008968`, NMEA-PUBX
  sections: <https://content.u-blox.com/sites/default/files/documents/u-blox-F9-HPG-1.32_InterfaceDescription_UBX-22008968.pdf>.
  Primary field tables and examples for `PUBX,00`, `PUBX,03`, and `PUBX,04`.
- u-blox F9 DBD 1.30 (`UBX-23006360`):
  <https://content.u-blox.com/sites/default/files/documents/u-blox-F9-DBD-1.30_InterfaceDescription_UBX-23006360.pdf>;
  F9 LAP 1.30 (`UBX-22005157`):
  <https://content.u-blox.com/sites/default/files/documents/u-blox-F9-LAP-1.30_InterfaceDescription_UBX-22005157.pdf>;
  M9 SPG 4.04 (`UBX-21022436`):
  <https://content.u-blox.com/sites/default/files/u-blox-M9-SPG-4.04_InterfaceDescription_UBX-21022436.pdf>.
  PUBX field-table and example cross-checks.
- u-blox 6 Receiver Description and Protocol Specification
  (`GPS.G6-SW-10018`):
  <https://www.u-blox.com/sites/default/files/products/documents/u-blox6_ReceiverDescrProtSpec_%28GPS.G6-SW-10018%29_Public.pdf>.
  Earliest `PUBX,00` table and the differential-age note.
- u-blox F10 TIM 3.01 (`UBX-23003447`):
  <https://content.u-blox.com/sites/default/files/documents/u-blox-F10-TIM-3.01_InterfaceDescription_UBX-23003447.pdf>.
  `PUBX,03` lock-status and `TIM-SVIN` reference.

### UBX

- u-blox F9 HPG 1.51 Interface Description, `UBXDOC-963802114-13124`:
  <https://content.u-blox.com/sites/default/files/documents/u-blox-F9-HPG-1.51_InterfaceDescription_UBXDOC-963802114-13124.pdf>.
  Primary layout and scale reference for ACK, MON, TIM, RXM, and most NAV
  messages.
- u-blox 8 / M8 Receiver Description Including Protocol Specification,
  `UBX-13003221` (public copy):
  <https://content.arduino.cc/assets/Arduino-MKR-GPS-Shield_u-blox8-M8_ReceiverDescrProtSpec_UBX-13003221_Public.pdf>.
  `HNR-PVT` and legacy `NAV-SVINFO`.
- u-blox M9 ADR 5.10 Interface Description, `UBX-20048972`:
  <https://content.u-blox.com/sites/default/files/M9-ADR-5.10_InterfaceDescription_UBX-20048972_C1-Public.pdf>.
  Cross-check for high-rate message naming.
- u-blox F10 TIM 3.01 (`UBX-23003447`), linked above, for `TIM-SVIN`.

### RTCM 3

- `pyrtcm` (semuconsulting/pyrtcm): <https://github.com/semuconsulting/pyrtcm>.
  Field order, DF types, widths, and scale factors.
- RTKLIB (tomojitakasu/RTKLIB): <https://github.com/tomojitakasu/RTKLIB>.
  Field order, sign-magnitude reads, payload lengths, and MSM offsets.
- Kalmix AN-002, RTCM SC-104 Frame Structure and Message Type Reference:
  <https://www.kalmixtech.com/blogs/blog/an002-rtcm-3-frame-structure-msm-reference>.
  Frame envelope, CRC-24Q, MSM layout, and worked frames.
- BeiDou national standard BD 410003-2015:
  <http://m.beidou.gov.cn/zt/bdbz/202407/W020240718521101974763.pdf>.
  Cross-check for field tables and GLONASS resolutions.
- `ados-rtcm` CRC-24Q cross-check:
  <https://docs.rs/ados-rtcm/latest/src/ados_rtcm/lib.rs.html>.

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))
- MIT license ([LICENSE-MIT](LICENSE-MIT))

at your option.
