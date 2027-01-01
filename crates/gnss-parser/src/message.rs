//! Top-level decoded message type.

use crate::nmea::NmeaMessage;
use crate::rtcm::RtcmMessage;
use crate::ubx::UbxMessage;

/// One decoded GNSS message.
///
/// The enum is `#[non_exhaustive]`. Each variant owns the typed message and
/// keeps the raw frame bytes borrowed from the input.
///
/// # Examples
///
/// ```
/// use gnss_parser::{Message, decode_frame};
///
/// let raw = b"$GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000*5B\r\n";
/// let message = decode_frame(raw)?;
/// assert!(matches!(message, Message::Nmea(_)));
/// assert_eq!(message.raw(), raw.as_slice());
/// # Ok::<(), gnss_parser::Error>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub enum Message<'a> {
    /// A decoded NMEA 0183 sentence.
    Nmea(NmeaMessage<'a>),
    /// A decoded u-blox UBX message.
    Ubx(UbxMessage<'a>),
    /// A decoded RTCM 3 message.
    Rtcm(RtcmMessage<'a>),
}

impl Message<'_> {
    /// Returns the raw frame bytes of the wrapped message.
    #[must_use]
    pub fn raw(&self) -> &[u8] {
        match self {
            Self::Nmea(message) => message.raw(),
            Self::Ubx(message) => message.raw(),
            Self::Rtcm(message) => message.raw(),
        }
    }
}
