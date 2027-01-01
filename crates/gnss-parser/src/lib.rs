//! Platform-agnostic, sans-I/O parser for GNSS protocols.
//!
//! The crate parses NMEA 0183 GNSS sentences, u-blox UBX binary messages, and
//! RTCM 3.x messages from caller-supplied bytes. It performs no I/O, keeps no
//! clock, and makes no assumption about the consumer that embeds it. Platform
//! adapters, FFI, networking, storage, state aggregation, and message encoding
//! are outside this crate.
//!
//! # Guarantees
//!
//! - `#![no_std]` with zero third-party dependencies and no allocator use.
//! - `#![forbid(unsafe_code)]`; every operation is safe Rust.
//! - Every input byte is treated as hostile: malformed input produces a typed
//!   [`Error`], never a panic or a silent fallback.
//! - Frame and payload bounds are explicit and configurable through [`Limits`],
//!   including a budget for resynchronization work.
//! - Decoded messages borrow their input so callers can retain raw frame bytes.
//!
//! # Status
//!
//! This release implements NMEA 0183 GNSS framing and typed decoding for GGA,
//! RMC, GSA, GSV, GLL, VTG, ZDA, GNS, GST, GBS, GRS, DTM, and TXT, plus
//! generic proprietary and unknown sentences, typed u-blox `PUBX,00`,
//! `PUBX,03`, and `PUBX,04` output messages, u-blox UBX framing with typed
//! decoding for the NAV, MON, ACK, RXM, TIM, and HNR messages listed in
//! [`ubx`], and RTCM 3 framing with typed decoding for station, antenna,
//! descriptor, GLONASS code-phase bias, broadcast ephemeris, and shared
//! MSM4/MSM5/MSM7 messages in [`rtcm`]. See the crate documentation of
//! [`nmea`], [`ubx`], and [`rtcm`] for their field and validation rules.
//!
//! # Layout
//!
//! - [`checksum`] implements the NMEA 0183 XOR checksum, the u-blox UBX 8-bit
//!   Fletcher checksum, and the RTCM CRC-24Q.
//! - [`nmea`] implements NMEA framing, address parsing, and typed sentences.
//! - [`ubx`] implements UBX framing and typed binary messages.
//! - [`rtcm`] implements RTCM 3 framing and typed binary messages.
//! - [`config`] defines the validation policies and [`ParserConfig`].
//! - [`limits`] defines [`Limits`] with its validated builder methods.
//! - [`error`] defines [`Error`], [`Protocol`], and [`LimitKind`].
//! - [`coordinate`] and [`time`] define validated coordinate and UTC types.
//! - [`stream`] defines [`StreamParser`], the bounded incremental parser.
//! - [`stats`] defines the saturating counters exposed by the stream parser.
//! - [`message`] defines [`Message`], the top-level decoded message enum.
//!
//! # Example
//!
//! ```
//! use gnss_parser::{decode_frame, Message, ParserConfig};
//!
//! let raw = b"$GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000*5B\r\n";
//! let message = decode_frame(raw)?;
//! let Message::Nmea(nmea) = message else {
//!     return Ok(());
//! };
//! assert_eq!(nmea.raw(), raw.as_slice());
//!
//! // A copy of the default strict configuration is explicit at the call site.
//! let config = ParserConfig::default();
//! let with_config = gnss_parser::nmea::decode_frame_with_config(raw, &config)?;
//! assert!(matches!(with_config, gnss_parser::NmeaMessage::Gga(_)));
//! # Ok::<(), gnss_parser::Error>(())
//! ```

#![no_std]
#![forbid(unsafe_code)]

#[cfg(test)]
extern crate std;

pub mod checksum;
pub mod config;
pub mod coordinate;
pub mod error;
pub mod limits;
pub mod message;
pub mod nmea;
pub mod rtcm;
pub mod stats;
pub mod stream;
pub mod time;
pub mod ubx;

pub use config::{ChecksumPolicy, FieldPolicy, ParserConfig, ProtocolMode};
pub use coordinate::{CoordinateError, Latitude, Longitude};
pub use error::{Error, LimitKind, Protocol};
pub use limits::Limits;
pub use message::Message;
pub use nmea::NmeaMessage;
pub use rtcm::{RtcmFrame, RtcmMessage};
pub use stats::Stats;
pub use stream::StreamParser;
pub use time::{DateTimeError, UtcDate, UtcTime};
pub use ubx::{UbxFixType, UbxFrame, UbxMessage};

/// Decodes one complete frame with the default strict configuration.
///
/// The input must be exactly one complete frame, including its terminator for
/// NMEA sentences. Protocol detection uses the leading byte: `$` selects NMEA
/// 0183, any `0xB5` selects u-blox UBX, and `0xD3` selects RTCM 3. A leading
/// `0xB5` followed by anything other than `0x62` is a UBX framing error
/// (`MalformedFrame { protocol: Ubx, offset: 1 }`); a lone `0xB5` is
/// reported as `Truncated { protocol: Ubx, needed: 8, available: 1 }`. A lone
/// leading `0xD3` is `Truncated { protocol: Rtcm, needed: 8, available: 1 }`.
/// Empty input is `Truncated { protocol: Nmea, needed: 1, available: 0 }`.
/// Any other leading byte returns [`Error::UnknownProtocol`] at offset 0.
///
/// # Errors
///
/// Returns a typed [`Error`] for an unrecognized sync sequence, a length or
/// framing failure, a checksum failure, or a decoding failure. See
/// [`nmea::decode_frame`], [`ubx::decode_frame`], and [`rtcm::decode_frame`]
/// for protocol-specific conditions.
pub fn decode_frame(input: &[u8]) -> Result<Message<'_>, Error> {
    decode_frame_with_config(input, &ParserConfig::default())
}

/// Decodes one complete frame with the caller's [`Limits`] and strict policies.
///
/// This is the limits-only convenience form of
/// [`decode_frame_with_config`]: checksum and field policies stay at their
/// strict defaults. The message borrows `input`, not `limits`.
///
/// # Errors
///
/// Returns a typed [`Error`] as described on [`decode_frame`], enforcing the
/// supplied limits.
pub fn decode_frame_with<'a>(input: &'a [u8], limits: &Limits) -> Result<Message<'a>, Error> {
    let config = ParserConfig::new().with_limits(*limits);
    decode_frame_with_config(input, &config)
}

/// Decodes one complete frame with explicit configuration.
///
/// `config` supplies the limits, checksum policy, field policy, and protocol
/// mode. The returned lifetime is tied to `input`, not to `config`.
///
/// # Errors
///
/// Returns a typed [`Error`] as described on [`decode_frame`], using the
/// limits and policies in `config`.
pub fn decode_frame_with_config<'a>(
    input: &'a [u8],
    config: &ParserConfig,
) -> Result<Message<'a>, Error> {
    match input.first() {
        Some(b'$') => nmea::decode_frame_with_config(input, config).map(Message::Nmea),
        Some(0xB5) => ubx::decode_frame_with_config(input, config).map(Message::Ubx),
        Some(0xD3) => rtcm::decode_frame_with_config(input, config).map(Message::Rtcm),
        Some(_) => Err(Error::UnknownProtocol { offset: 0 }),
        None => Err(Error::Truncated {
            protocol: Protocol::Nmea,
            needed: 1,
            available: 0,
        }),
    }
}
