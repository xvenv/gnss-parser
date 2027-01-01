//! RTCM 3.x binary protocol framing and decoding.
//!
//! An RTCM 3 frame is the preamble `0xD3`, two header bytes holding six
//! reserved bits followed by a ten-bit big-endian payload length, the payload,
//! and a 24-bit big-endian CRC-24Q computed over the preamble, the two header
//! bytes, and the payload. The payload's first 12 bits are the message number
//! (DF002).
//!
//! # Entry points
//!
//! - [`decode_frame`] and [`decode_frame_with_config`] decode one complete
//!   frame that starts with `0xD3`.
//! - [`crate::StreamParser`] frames RTCM candidates from arbitrary byte chunks.
//!
//! # Validation
//!
//! Defaults are strict: the preamble, reserved header bits (zero), payload
//! length bound, CRC-24Q, and the documented payload layout for known message
//! numbers are enforced. The CRC is verified in every
//! [`ChecksumPolicy`](crate::ChecksumPolicy) mode, like UBX. A well-formed
//! frame whose message number has no typed decoder is returned as
//! [`RtcmMessage::Unknown`] with its raw bytes, message number, and payload
//! preserved; that is not an error.
//!
//! Typed decoding covers:
//!
//! - station coordinates and antenna height: 1005, 1006;
//! - antenna and receiver descriptors: 1007, 1008, 1033;
//! - GLONASS code-phase biases: 1230;
//! - broadcast ephemerides: 1019, 1020, 1042, 1044, 1045, 1046;
//! - MSM4/MSM5/MSM7 through one shared decoder: 1074/1075/1077,
//!   1084/1085/1087, 1094/1095/1097, 1104/1105/1107, 1114/1115/1117,
//!   1124/1125/1127, 1134/1135/1137.
//!
//! All other message numbers remain generic raw frames.
//!
//! # Examples
//!
//! ```
//! use gnss_parser::rtcm::{RtcmMessage, decode_frame};
//!
//! // RTCM 10403.3 section 4.2 example message 1005.
//! let raw = [
//!     0xD3, 0x00, 0x13, 0x3E, 0xD7, 0xD3, 0x02, 0x02, 0x98, 0x0E, 0xDE, 0xEF, 0x34,
//!     0xB4, 0xBD, 0x62, 0xAC, 0x09, 0x41, 0x98, 0x6F, 0x33, 0x36, 0x0B, 0x98,
//! ];
//! let message = decode_frame(&raw)?;
//! let RtcmMessage::StationCoordinates(station) = message else {
//!     return Ok(());
//! };
//! assert_eq!(station.message_type, 1005);
//! assert_eq!(station.reference_station_id, 2003);
//! assert_eq!(station.arp_ecef_x_raw, 11_141_045_999);
//! assert_eq!(station.raw, raw.as_slice());
//! # Ok::<(), gnss_parser::Error>(())
//! ```

mod bits;
pub(crate) mod decode;
pub(crate) mod frame;
pub mod message;

pub use message::{
    AntennaDescriptor, BeidouEphemeris, GalileoFnavEphemeris, GalileoInavEphemeris,
    GlonassCodePhaseBiases, GlonassEphemeris, GpsEphemeris, MsmCell, MsmMessage, MsmSatellite,
    MsmType, QzssEphemeris, ReceiverAntennaDescriptors, RtcmConstellation, RtcmFrame, RtcmMessage,
    StationCoordinates,
};

use crate::config::ParserConfig;
use crate::error::{Error, Protocol};

/// Decodes one complete RTCM 3 frame with the default strict configuration.
///
/// `input` must be exactly one frame: the `0xD3` preamble, the two header
/// bytes, the payload, and the three CRC-24Q bytes. A frame whose message
/// number has no typed decoder is returned as [`RtcmMessage::Unknown`].
///
/// # Errors
///
/// Returns a typed [`Error`] for a missing preamble, a truncated frame,
/// trailing bytes after the frame, a payload length bound above
/// [`Limits::max_rtcm_bytes`](crate::Limits), nonzero reserved header bits in
/// strict field mode, a payload shorter than the 12-bit message number, a
/// CRC-24Q mismatch, or a payload length or structural field that disagrees
/// with the documented layout of a known message number.
///
/// # Examples
///
/// ```
/// use gnss_parser::rtcm::{RtcmMessage, decode_frame};
///
/// let raw = [
///     0xD3, 0x00, 0x13, 0x3E, 0xD7, 0xD3, 0x02, 0x02, 0x98, 0x0E, 0xDE, 0xEF, 0x34, 0xB4, 0xBD, 0x62,
///     0xAC, 0x09, 0x41, 0x98, 0x6F, 0x33, 0x36, 0x0B, 0x98,
/// ];
/// let message = decode_frame(&raw)?;
/// assert_eq!(message.message_type(), 1005);
/// let RtcmMessage::StationCoordinates(station) = message else {
///     return Err(gnss_parser::Error::MalformedFrame {
///         protocol: gnss_parser::Protocol::Rtcm,
///         offset: 0,
///     });
/// };
/// assert_eq!(station.reference_station_id, 2003);
/// assert_eq!(message.frame().payload.len(), 19);
/// # Ok::<(), gnss_parser::Error>(())
/// ```
pub fn decode_frame(input: &[u8]) -> Result<RtcmMessage<'_>, Error> {
    decode_frame_with_config(input, &ParserConfig::default())
}

/// Decodes one complete RTCM 3 frame with explicit configuration.
///
/// `input` has the same requirements as [`decode_frame`]. The returned
/// message borrows `input`, so it may outlive `config`. The checksum policy is
/// not relaxed for RTCM: a frame without a valid CRC-24Q is rejected in every
/// policy mode. In [`FieldPolicy::Strict`](crate::FieldPolicy::Strict) mode the
/// six reserved header bits must be zero; in
/// [`FieldPolicy::Lenient`](crate::FieldPolicy::Lenient) mode nonzero reserved
/// bits are accepted and preserved only in `raw`.
///
/// # Errors
///
/// Returns a typed [`Error`] as described on [`decode_frame`], using the
/// limits and policies in `config`.
pub fn decode_frame_with_config<'a>(
    input: &'a [u8],
    config: &ParserConfig,
) -> Result<RtcmMessage<'a>, Error> {
    match input.first() {
        None => Err(Error::Truncated {
            protocol: Protocol::Rtcm,
            needed: frame::MIN_FRAME_LEN,
            available: 0,
        }),
        Some(&frame::PREAMBLE) => frame::decode_candidate(input, config),
        Some(_) => Err(Error::MalformedFrame {
            protocol: Protocol::Rtcm,
            offset: 0,
        }),
    }
}
