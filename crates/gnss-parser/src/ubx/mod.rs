//! u-blox UBX binary protocol framing and decoding.
//!
//! A UBX frame is `0xB5 0x62`, a class byte, an ID byte, a little-endian 16-bit
//! payload length, the payload, and the two 8-bit Fletcher checksum bytes
//! computed over class, ID, the two length bytes, and the payload. The minimum
//! frame is eight bytes (empty payload); the frame length is always the
//! declared payload length plus eight.
//!
//! # Entry points
//!
//! - [`decode_frame`] and [`decode_frame_with_config`] decode one complete
//!   frame that starts with `0xB5 0x62`.
//! - [`crate::StreamParser`] frames UBX candidates from arbitrary byte chunks.
//!
//! # Validation
//!
//! Defaults are strict: the sync bytes, declared length, checksum, payload
//! limit, and the documented payload layout for known class/ID pairs are
//! enforced. A well-formed frame whose class/ID has no typed decoder is
//! returned as [`UbxMessage::Unknown`] with its raw bytes, class, ID, and
//! payload preserved; that is not an error. Multi-byte integers are
//! little-endian and IEEE 754 floats are little-endian.
//!
//! The payload length of a known message must match its documented layout
//! exactly. Messages whose layout has revision-dependent trailing fields or a
//! repeated block accept only their documented sizes; any other length for a
//! known class/ID is reported as [`Error::LengthMismatch`].
//!
//! Field-level range statements in the message documentation describe the
//! u-blox wire meaning. Unless a field's documentation says it is validated or
//! converted, the decoder preserves the raw integer or bit pattern and does
//! not range-check or mask it. Structural fields that determine a payload
//! length, repeated-block count, or layout are validated as described.

pub(crate) mod decode;
pub(crate) mod frame;
pub mod message;
mod read;

pub use message::{
    AckAck, AckNak, HnrPvt, MonHw, MonIo, MonIoPort, MonMsgpp, MonVer, NavClock, NavDop,
    NavPosecef, NavPosllh, NavPvt, NavRelposned, NavSat, NavSatSv, NavSig, NavSigSignal, NavStatus,
    NavSvInfoChannel, NavSvin, NavSvinfo, NavTimegps, NavTimels, NavTimeutc, NavVelecef, NavVelned,
    RxmMeasx, RxmMeasxMeasurement, RxmRawx, RxmRawxMeasurement, RxmRtcm, RxmSfrbx, TimSvin, TimTm2,
    TimTp, UbxFixType, UbxFrame, UbxMessage,
};

use crate::config::ParserConfig;
use crate::error::{Error, Protocol};

/// Decodes one complete UBX frame with the default strict configuration.
///
/// `input` must be exactly one frame, including both sync bytes and both
/// checksum bytes. A frame whose class/ID has no typed decoder is returned as
/// [`UbxMessage::Unknown`].
///
/// # Errors
///
/// Returns a typed [`Error`] for a missing sync sequence, a truncated frame,
/// trailing bytes after the frame, a payload length above
/// [`Limits::max_ubx_payload`](crate::Limits), a checksum mismatch, or a
/// payload length or structural field that disagrees with the documented
/// layout of a known class/ID.
///
/// # Examples
///
/// ```
/// use gnss_parser::ubx::{decode_frame, UbxMessage};
///
/// let raw = [
///     0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x01, 0x0F, 0x38,
/// ];
/// let message = decode_frame(&raw)?;
/// let UbxMessage::AckAck(ack) = message else {
///     return Err(gnss_parser::Error::MalformedFrame {
///         protocol: gnss_parser::Protocol::Ubx,
///         offset: 0,
///     });
/// };
/// assert_eq!(ack.cls_id, 0x06);
/// assert_eq!(ack.msg_id, 0x01);
/// assert_eq!(ack.raw, raw.as_slice());
/// # Ok::<(), gnss_parser::Error>(())
/// ```
pub fn decode_frame(input: &[u8]) -> Result<UbxMessage<'_>, Error> {
    decode_frame_with_config(input, &ParserConfig::default())
}

/// Decodes one complete UBX frame with explicit configuration.
///
/// `input` has the same requirements as [`decode_frame`]. The returned
/// message borrows `input`, so it may outlive `config`. The checksum policy is
/// not relaxed for UBX: a frame without a valid checksum is rejected in every
/// policy mode.
///
/// # Errors
///
/// Returns a typed [`Error`] as described on [`decode_frame`], using the
/// limits in `config`.
pub fn decode_frame_with_config<'a>(
    input: &'a [u8],
    config: &ParserConfig,
) -> Result<UbxMessage<'a>, Error> {
    match input {
        [] => Err(Error::Truncated {
            protocol: Protocol::Ubx,
            needed: frame::FRAME_OVERHEAD,
            available: 0,
        }),
        [first, ..] if *first != frame::SYNC_1 => Err(Error::MalformedFrame {
            protocol: Protocol::Ubx,
            offset: 0,
        }),
        [_] => Err(Error::Truncated {
            protocol: Protocol::Ubx,
            needed: frame::FRAME_OVERHEAD,
            available: 1,
        }),
        [_, second, ..] if *second != frame::SYNC_2 => Err(Error::MalformedFrame {
            protocol: Protocol::Ubx,
            offset: 1,
        }),
        _ => frame::decode_candidate(input, config),
    }
}
