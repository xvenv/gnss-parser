//! NMEA 0183 GNSS sentence framing and decoding.
//!
//! A sentence starts with `$`, contains printable ASCII, and ends with a
//! terminator (CRLF, LF, or CR). The checksum between `*` and the terminator
//! is the XOR of the bytes between `$` and `*`. Addresses are either a
//! standard five-character alphanumeric talker/formatter token or a
//! proprietary `P...` token of two to sixteen alphanumeric characters with a
//! manufacturer mnemonic of up to three characters after `P`.
//!
//! # Entry points
//!
//! - [`decode_frame`] and [`decode_frame_with_config`] decode one complete
//!   sentence that includes its terminator.
//! - [`decode_str`] and [`decode_str_with_config`] decode sentence text; a
//!   trailing terminator is optional.
//! - [`crate::StreamParser`] frames sentences from arbitrary byte chunks.
//!
//! # Validation
//!
//! Defaults are strict: checksums are required and verified, and each
//! sentence's documented field count is enforced. Unknown well-formed
//! sentences with a standard address are returned as [`NmeaMessage::Unknown`].
//! An `Option` field is `None` when the corresponding wire field is absent or
//! empty; an empty required field is an error unless the sentence's status
//! permits it (for example a no-fix position). System and signal ID fields
//! accept one or two hexadecimal digits.
//!
//! Generic proprietary `$P...` sentences are returned as
//! [`NmeaMessage::Proprietary`]. u-blox `PUBX,00` (position), `PUBX,03`
//! (satellite status), and `PUBX,04` (time and clock) output messages are
//! decoded as [`NmeaMessage::Pubx`] with typed [`PubxMessage`] variants.
//! PUBX poll requests (`$PUBX,00*33`, `$PUBX,03*30`, `$PUBX,04*37`), other
//! PUBX identifiers, and all other proprietary sentences stay generic. A
//! known PUBX,00/03/04 output with a wrong field count or an invalid field is
//! a typed error, not a generic fallback. One trailing empty field before
//! `*cs` is accepted under strict mode because some u-blox structure diagrams
//! show that comma; any other extra field follows [`crate::FieldPolicy`].
//!
//! # Examples
//!
//! ```
//! use gnss_parser::nmea::{NmeaMessage, PubxMessage, decode_str};
//!
//! // A PUBX poll request has only the message identifier and stays generic.
//! let message = decode_str("$PUBX,00*33")?;
//! assert!(matches!(message, NmeaMessage::Proprietary(_)));
//!
//! // A PUBX,04 output is typed; its published fields use checksum *5D with
//! // the trailing comma shown in the u-blox structure.
//! let output = "$PUBX,04,073731.00,091202,113851.00,1196,15D,1930035,-2660.664,43,*5D";
//! let message = decode_str(output)?;
//! let NmeaMessage::Pubx(PubxMessage::Time(time)) = message else {
//!     return Err(gnss_parser::Error::MalformedFrame {
//!         protocol: gnss_parser::Protocol::Nmea,
//!         offset: 0,
//!     });
//! };
//! assert_eq!(time.utc_week, Some(1196));
//! assert_eq!(time.leap_seconds, Some(15));
//! assert!(time.leap_seconds_is_default);
//! # Ok::<(), gnss_parser::Error>(())
//! ```

mod address;
mod decode;
mod fields;
pub(crate) mod frame;
mod pubx;
mod sentence;

pub use pubx::{
    PubxMessage, PubxNavStatus, PubxPosition, PubxSatellite, PubxSatelliteState,
    PubxSatelliteStatus, PubxSatellites, PubxTime,
};
pub use sentence::{
    Dtm, FixQuality, FixStatus, Gbs, Gga, Gll, Gns, GnsModes, GnsNavStatus, Grs, GrsMode, Gsa,
    GsaFixMode, GsaSelectionMode, Gst, Gsv, GsvSatellite, ModeIndicator, NmeaMessage, Proprietary,
    Rmc, RmcNavStatus, TalkerId, Txt, UnknownSentence, Vtg, Zda,
};

use crate::checksum::nmea_checksum;
use crate::config::{ChecksumPolicy, ParserConfig};
use crate::error::{Error, LimitKind, Protocol};
use crate::nmea::address::Address;
use crate::nmea::decode::decode_standard;
use crate::nmea::fields::Fields;
use crate::nmea::frame::Scan;

/// Decodes one complete NMEA sentence with the default strict configuration.
///
/// `input` must be exactly one sentence, including `$`, the `*HH` checksum
/// (syntactically optional for [`ChecksumPolicy::Optional`], required by the
/// default [`ParserConfig`]), and its terminator (CRLF, LF, or CR). Field
/// counts are strict by default.
///
/// # Errors
///
/// Returns a typed [`Error`] for length limits, bad framing or termination,
/// checksum failures, invalid addresses, missing, extra, malformed, or
/// out-of-range fields, and invalid dates or times. Empty input is a
/// truncated sentence (`needed: 1`, `available: 0`). An unknown standard
/// formatter or a generic proprietary sentence is decoded, not rejected; a
/// known PUBX,00/03/04 output with invalid fields is an error.
///
/// # Examples
///
/// ```
/// use gnss_parser::nmea::{decode_frame, NmeaMessage};
///
/// let raw = b"$GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000*5B\r\n";
/// let message = decode_frame(raw)?;
/// let NmeaMessage::Gga(gga) = message else {
///     return Err(gnss_parser::Error::MalformedFrame {
///         protocol: gnss_parser::Protocol::Nmea,
///         offset: 0,
///     });
/// };
/// assert_eq!(gga.satellites_used, Some(8));
/// assert_eq!(gga.raw, raw.as_slice());
/// # Ok::<(), gnss_parser::Error>(())
/// ```
pub fn decode_frame(input: &[u8]) -> Result<NmeaMessage<'_>, Error> {
    decode_frame_with_config(input, &ParserConfig::default())
}

/// Decodes one complete NMEA sentence with explicit configuration.
///
/// `input` has the same requirements as [`decode_frame`]. The returned
/// message borrows `input`, so it may outlive `config`.
///
/// # Errors
///
/// Returns a typed [`Error`] as described on [`decode_frame`], using the
/// limits and policies in `config`. Empty input is a truncated sentence
/// (`needed: 1`, `available: 0`).
pub fn decode_frame_with_config<'a>(
    input: &'a [u8],
    config: &ParserConfig,
) -> Result<NmeaMessage<'a>, Error> {
    decode_candidate(input, config)
}

/// Decodes NMEA sentence text with the default strict configuration.
///
/// A trailing CRLF, LF, or CR is accepted and included in the raw frame
/// bytes. Without a terminator, the sentence ends at the end of the string
/// and the raw frame bytes are the string bytes.
///
/// # Errors
///
/// Returns a typed [`Error`] as described on [`decode_frame`]. Empty text is
/// a truncated sentence (`needed: 1`, `available: 0`).
///
/// # Examples
///
/// ```
/// use gnss_parser::nmea::{NmeaMessage, decode_str};
///
/// let message = decode_str("$GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000*5B")?;
/// assert!(matches!(&message, NmeaMessage::Gga(_)));
/// assert_eq!(
///     message.raw(),
///     b"$GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000*5B".as_slice()
/// );
/// # Ok::<(), gnss_parser::Error>(())
/// ```
pub fn decode_str(input: &str) -> Result<NmeaMessage<'_>, Error> {
    decode_str_with_config(input, &ParserConfig::default())
}

/// Decodes NMEA sentence text with explicit configuration.
///
/// # Errors
///
/// Returns a typed [`Error`] as described on [`decode_frame`], using the
/// limits and policies in `config`.
pub fn decode_str_with_config<'a>(
    input: &'a str,
    config: &ParserConfig,
) -> Result<NmeaMessage<'a>, Error> {
    let raw = input.as_bytes();
    if raw.is_empty() {
        return Err(Error::Truncated {
            protocol: Protocol::Nmea,
            needed: 1,
            available: 0,
        });
    }
    let max = config.limits().max_nmea_bytes();
    if raw.len() > max {
        return Err(limit_exceeded(raw.len(), max));
    }
    if raw.first() != Some(&b'$') {
        return Err(Error::MalformedFrame {
            protocol: Protocol::Nmea,
            offset: 0,
        });
    }
    if matches!(raw.last(), Some(&b'\r') | Some(&b'\n')) {
        return decode_candidate(raw, config);
    }
    let Some(body) = raw.get(1..) else {
        return Err(Error::MalformedFrame {
            protocol: Protocol::Nmea,
            offset: 0,
        });
    };
    verify_and_decode(raw, body, config)
}

fn limit_exceeded(value: usize, maximum: usize) -> Error {
    Error::LimitExceeded {
        limit: LimitKind::MaxNmeaBytes,
        value,
        maximum,
    }
}

/// Decodes a complete candidate frame previously located by the framer.
///
/// The candidate must be a single complete sentence including its terminator.
pub(crate) fn decode_candidate<'a>(
    raw: &'a [u8],
    config: &ParserConfig,
) -> Result<NmeaMessage<'a>, Error> {
    if raw.is_empty() {
        return Err(Error::Truncated {
            protocol: Protocol::Nmea,
            needed: 1,
            available: 0,
        });
    }
    let max = config.limits().max_nmea_bytes();
    if raw.len() > max {
        return Err(limit_exceeded(raw.len(), max));
    }
    if raw.first() != Some(&b'$') {
        return Err(Error::MalformedFrame {
            protocol: Protocol::Nmea,
            offset: 0,
        });
    }
    match frame::scan(raw, max, true) {
        Scan::Complete { end } if end == raw.len() => {
            let Some(body_end) = frame::body_end(raw) else {
                return Err(Error::MalformedFrame {
                    protocol: Protocol::Nmea,
                    offset: 0,
                });
            };
            let Some(body) = raw.get(1..body_end) else {
                return Err(Error::MalformedFrame {
                    protocol: Protocol::Nmea,
                    offset: 0,
                });
            };
            verify_and_decode(raw, body, config)
        }
        Scan::Complete { end } => Err(Error::MalformedFrame {
            protocol: Protocol::Nmea,
            offset: end,
        }),
        Scan::InvalidAt { offset } => Err(Error::MalformedFrame {
            protocol: Protocol::Nmea,
            offset,
        }),
        Scan::TooLong => Err(limit_exceeded(max.saturating_add(1), max)),
        Scan::Incomplete | Scan::PendingCr => Err(Error::Truncated {
            protocol: Protocol::Nmea,
            needed: raw.len().saturating_add(1),
            available: raw.len(),
        }),
    }
}

fn verify_and_decode<'a>(
    raw: &'a [u8],
    body: &'a [u8],
    config: &ParserConfig,
) -> Result<NmeaMessage<'a>, Error> {
    for (index, &byte) in body.iter().enumerate() {
        if !(0x20..=0x7E).contains(&byte) {
            return Err(Error::MalformedFrame {
                protocol: Protocol::Nmea,
                offset: 1usize.saturating_add(index),
            });
        }
    }
    let (payload, checksum) = split_checksum(body)?;
    match (checksum, config.checksum_policy()) {
        (Some(_), ChecksumPolicy::Ignore) => {}
        (Some(actual), _) => {
            let expected = u32::from(nmea_checksum(payload));
            let actual = u32::from(actual);
            if expected != actual {
                return Err(Error::ChecksumMismatch {
                    protocol: Protocol::Nmea,
                    expected,
                    actual,
                });
            }
        }
        (None, ChecksumPolicy::Required) => {
            return Err(Error::MissingChecksum {
                protocol: Protocol::Nmea,
            });
        }
        (None, _) => {}
    }
    let (address_token, fields_bytes) = split_address(payload);
    let fields = match fields_bytes {
        Some(bytes) => Fields::new(bytes),
        None => Fields::empty(),
    };
    let payload_fields = fields_bytes.unwrap_or(&[]);
    match address::parse(address_token)? {
        Address::Standard { talker, formatter } => decode_standard(
            raw,
            fields,
            talker,
            formatter,
            payload_fields,
            config.field_policy(),
        ),
        Address::Proprietary {
            address,
            manufacturer,
        } => {
            if address == b"PUBX" {
                return pubx::decode(
                    raw,
                    address,
                    manufacturer,
                    fields,
                    payload_fields,
                    config.field_policy(),
                );
            }
            Ok(NmeaMessage::Proprietary(Proprietary {
                raw,
                address,
                manufacturer,
                payload: payload_fields,
            }))
        }
    }
}

fn split_checksum(body: &[u8]) -> Result<(&[u8], Option<u8>), Error> {
    let Some(star) = body.iter().position(|&byte| byte == b'*') else {
        return Ok((body, None));
    };
    let payload = body.get(..star).unwrap_or(&[]);
    let digits = body.get(star.saturating_add(1)..).unwrap_or(&[]);
    let offset = 2usize.saturating_add(star);
    let malformed = || Error::MalformedFrame {
        protocol: Protocol::Nmea,
        offset,
    };
    let [high_byte, low_byte] = digits else {
        return Err(malformed());
    };
    let Some(high) = hex_digit(*high_byte) else {
        return Err(malformed());
    };
    let Some(low) = hex_digit(*low_byte) else {
        return Err(malformed());
    };
    let value = high
        .checked_mul(16)
        .and_then(|partial| partial.checked_add(low))
        .ok_or_else(malformed)?;
    Ok((payload, Some(value)))
}

fn hex_digit(byte: u8) -> Option<u8> {
    match byte {
        b'0'..=b'9' => Some(byte.saturating_sub(b'0')),
        b'a'..=b'f' => Some(byte.saturating_sub(b'a').saturating_add(10)),
        b'A'..=b'F' => Some(byte.saturating_sub(b'A').saturating_add(10)),
        _ => None,
    }
}

fn split_address(payload: &[u8]) -> (&[u8], Option<&[u8]>) {
    match payload.iter().position(|&byte| byte == b',') {
        Some(comma) => (
            payload.get(..comma).unwrap_or(&[]),
            Some(payload.get(comma.saturating_add(1)..).unwrap_or(&[])),
        ),
        None => (payload, None),
    }
}
