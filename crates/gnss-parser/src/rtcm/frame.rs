//! RTCM 3 frame scanning, CRC-24Q verification, and candidate decoding.
//!
//! An RTCM frame is the preamble `0xD3`, two header bytes holding six reserved
//! bits followed by a ten-bit big-endian payload length, the payload, and a
//! 24-bit big-endian CRC-24Q over the preamble, header, and payload.

use crate::checksum::crc24q;
use crate::config::{FieldPolicy, ParserConfig};
use crate::error::{Error, LimitKind, Protocol};
use crate::rtcm::decode::decode_typed;
use crate::rtcm::message::RtcmMessage;

/// RTCM 3 preamble byte.
pub(crate) const PREAMBLE: u8 = 0xD3;
/// Length of the RTCM header: preamble, reserved bits, and payload length.
pub(crate) const HEADER_LEN: usize = 3;
/// Length of the trailing CRC-24Q.
pub(crate) const CRC_LEN: usize = 3;
/// Fixed frame overhead: header plus CRC.
pub(crate) const FRAME_OVERHEAD: usize = HEADER_LEN + CRC_LEN;
/// Shortest payload that holds the 12-bit message number.
pub(crate) const MIN_PAYLOAD_LEN: usize = 2;
/// Shortest complete RTCM message: header, two-byte minimum payload, and CRC.
pub(crate) const MIN_FRAME_LEN: usize = FRAME_OVERHEAD + MIN_PAYLOAD_LEN;

/// Result of scanning an RTCM candidate that begins with `0xD3`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Scan {
    /// The full frame is present and ends at this offset.
    Complete {
        /// Offset one past the last CRC byte.
        end: usize,
    },
    /// The frame is not complete yet; `needed` is the minimum total frame
    /// length required (the shortest complete message when the header is not
    /// yet available, otherwise `6 + payload length`).
    Incomplete {
        /// Total frame length needed to complete the candidate.
        needed: usize,
    },
    /// The declared frame length exceeds the effective bound.
    TooLong {
        /// Declared total frame length in bytes.
        declared: usize,
        /// Effective maximum frame length in bytes.
        maximum: usize,
    },
    /// The header is structurally invalid.
    Malformed {
        /// Byte offset within the candidate where the defect was detected.
        offset: usize,
    },
}

/// Returns the payload slice of a complete raw RTCM frame, or `None` when the
/// slice is too short to hold a header and CRC.
pub(crate) fn payload_of(raw: &[u8]) -> Option<&[u8]> {
    let end = raw.len().checked_sub(CRC_LEN)?;
    raw.get(HEADER_LEN..end)
}

/// Scans an RTCM candidate.
///
/// `max_frame` is the effective maximum frame length in bytes.
/// `require_zero_reserved` enforces the six reserved header bits as zero
/// (strict validation).
pub(crate) fn scan(raw: &[u8], max_frame: usize, require_zero_reserved: bool) -> Scan {
    let Some(first) = raw.first() else {
        return Scan::Incomplete {
            needed: MIN_FRAME_LEN,
        };
    };
    if *first != PREAMBLE {
        return Scan::Malformed { offset: 0 };
    }
    let Some([_, header0, header1]) = raw.get(..HEADER_LEN) else {
        return Scan::Incomplete {
            needed: MIN_FRAME_LEN,
        };
    };
    let reserved = *header0 >> 2;
    let payload_len = (usize::from(*header0 & 0x03) << 8) | usize::from(*header1);
    if require_zero_reserved && reserved != 0 {
        return Scan::Malformed { offset: 1 };
    }
    if payload_len < MIN_PAYLOAD_LEN {
        return Scan::Malformed { offset: 1 };
    }
    let total = FRAME_OVERHEAD.saturating_add(payload_len);
    if total > max_frame {
        return Scan::TooLong {
            declared: total,
            maximum: max_frame,
        };
    }
    if raw.len() < total {
        return Scan::Incomplete { needed: total };
    }
    Scan::Complete { end: total }
}

/// Decodes one complete RTCM candidate using the given configuration.
///
/// The candidate must be exactly one frame: preamble, header, payload, and
/// CRC-24Q. A well-formed frame whose message type has no typed decoder
/// becomes [`crate::rtcm::RtcmMessage::Unknown`] with the frame preserved.
pub(crate) fn decode_candidate<'a>(
    raw: &'a [u8],
    config: &ParserConfig,
) -> Result<RtcmMessage<'a>, Error> {
    let require_zero_reserved = matches!(config.field_policy(), FieldPolicy::Strict);
    let maximum = config.limits().max_rtcm_bytes();
    match scan(raw, maximum, require_zero_reserved) {
        Scan::Incomplete { needed } => Err(Error::Truncated {
            protocol: Protocol::Rtcm,
            needed,
            available: raw.len(),
        }),
        Scan::TooLong { declared, maximum } => Err(Error::LimitExceeded {
            limit: LimitKind::MaxRtcmBytes,
            value: declared,
            maximum,
        }),
        Scan::Malformed { offset } => Err(Error::MalformedFrame {
            protocol: Protocol::Rtcm,
            offset,
        }),
        Scan::Complete { end } => {
            if raw.len() > end {
                return Err(Error::MalformedFrame {
                    protocol: Protocol::Rtcm,
                    offset: end,
                });
            }
            let Some(covered_end) = end.checked_sub(CRC_LEN) else {
                return Err(Error::MalformedFrame {
                    protocol: Protocol::Rtcm,
                    offset: 0,
                });
            };
            let Some(covered) = raw.get(..covered_end) else {
                return Err(Error::MalformedFrame {
                    protocol: Protocol::Rtcm,
                    offset: 0,
                });
            };
            let Some(crc_bytes) = raw.get(covered_end..end) else {
                return Err(Error::MalformedFrame {
                    protocol: Protocol::Rtcm,
                    offset: covered_end,
                });
            };
            let [crc_a, crc_b, crc_c] = crc_bytes else {
                return Err(Error::MalformedFrame {
                    protocol: Protocol::Rtcm,
                    offset: covered_end,
                });
            };
            let actual = u32::from_be_bytes([0, *crc_a, *crc_b, *crc_c]);
            let expected = crc24q(covered);
            if expected != actual {
                return Err(Error::ChecksumMismatch {
                    protocol: Protocol::Rtcm,
                    expected,
                    actual,
                });
            }
            let Some(payload) = raw.get(HEADER_LEN..covered_end) else {
                return Err(Error::MalformedFrame {
                    protocol: Protocol::Rtcm,
                    offset: HEADER_LEN,
                });
            };
            decode_typed(raw, payload)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{FRAME_OVERHEAD, MIN_FRAME_LEN, Scan, decode_candidate, payload_of, scan};
    use crate::checksum::crc24q;
    use crate::config::ParserConfig;
    use crate::error::{Error, LimitKind, Protocol};
    use crate::limits::Limits;
    use std::vec;
    use std::vec::Vec;

    fn frame(payload: &[u8]) -> Vec<u8> {
        let mut raw = vec![0xD3, 0x00, 0x00];
        let length = u16::try_from(payload.len()).unwrap_or(0);
        if let Some(slot) = raw.get_mut(1) {
            *slot = u8::try_from((length >> 8) & 0x03).unwrap_or(0);
        }
        if let Some(slot) = raw.get_mut(2) {
            *slot = u8::try_from(length & 0xFF).unwrap_or(0);
        }
        raw.extend_from_slice(payload);
        let crc = crc24q(&raw);
        raw.extend_from_slice(&[
            u8::try_from((crc >> 16) & 0xFF).unwrap_or(0),
            u8::try_from((crc >> 8) & 0xFF).unwrap_or(0),
            u8::try_from(crc & 0xFF).unwrap_or(0),
        ]);
        raw
    }

    #[test]
    fn scan_reports_complete_and_incomplete_lengths() {
        let raw = frame(&[0x3E, 0xD0]);
        assert_eq!(scan(&raw, 1029, true), Scan::Complete { end: raw.len() });
        assert_eq!(
            scan(raw.get(..1).unwrap_or(&[]), 1029, true),
            Scan::Incomplete {
                needed: MIN_FRAME_LEN
            }
        );
        assert_eq!(
            scan(
                raw.get(..raw.len().saturating_sub(1)).unwrap_or(&[]),
                1029,
                true
            ),
            Scan::Incomplete { needed: raw.len() }
        );
    }

    #[test]
    fn scan_reports_malformed_candidates() {
        // Preamble mismatch.
        assert_eq!(
            scan(&[0x00, 0x00, 0x02], 1029, true),
            Scan::Malformed { offset: 0 }
        );
        // Nonzero reserved bits in strict mode, accepted when relaxed.
        let reserved = [0xD3, 0x04, 0x02];
        assert_eq!(scan(&reserved, 1029, true), Scan::Malformed { offset: 1 });
        assert_eq!(scan(&reserved, 1029, false), Scan::Incomplete { needed: 8 });
        // Payload shorter than the 12-bit message number.
        assert_eq!(
            scan(&[0xD3, 0x00, 0x01], 1029, true),
            Scan::Malformed { offset: 1 }
        );
    }

    #[test]
    fn scan_reports_too_long_against_the_effective_bound() {
        let raw = frame(&[0x3E, 0xD0]);
        let maximum = raw.len().saturating_sub(1);
        assert_eq!(
            scan(&raw, maximum, true),
            Scan::TooLong {
                declared: raw.len(),
                maximum,
            }
        );
    }

    #[test]
    fn payload_of_returns_the_payload_and_none_for_short_frames() {
        let raw = frame(&[0x3E, 0xD0, 0x01]);
        assert_eq!(payload_of(&raw), Some([0x3E, 0xD0, 0x01].as_slice()));
        assert_eq!(
            payload_of(raw.get(..FRAME_OVERHEAD.saturating_sub(1)).unwrap_or(&[])),
            None
        );
    }

    #[test]
    fn decode_candidate_reports_typed_errors() {
        let config = ParserConfig::default();
        let mut raw = frame(&[0x3E, 0xD0, 0x01]);
        // Message type 1005 with a three-byte payload is a length mismatch;
        // corrupt the CRC to check the checksum error path first.
        if let Some(last) = raw.last_mut() {
            *last ^= 0xFF;
        }
        let covered_end = raw.len().saturating_sub(3);
        let expected = crc24q(raw.get(..covered_end).unwrap_or(&[]));
        let actual = u32::from_be_bytes([
            0,
            raw.get(covered_end).copied().unwrap_or(0),
            raw.get(covered_end.saturating_add(1)).copied().unwrap_or(0),
            raw.get(covered_end.saturating_add(2)).copied().unwrap_or(0),
        ]);
        assert_eq!(
            decode_candidate(&raw, &config).err(),
            Some(Error::ChecksumMismatch {
                protocol: Protocol::Rtcm,
                expected,
                actual,
            })
        );
        assert_eq!(
            decode_candidate(raw.get(..2).unwrap_or(&[]), &config).err(),
            Some(Error::Truncated {
                protocol: Protocol::Rtcm,
                needed: MIN_FRAME_LEN,
                available: 2,
            })
        );
        let limits = Limits::default().with_max_rtcm_bytes(8).unwrap_or_default();
        let limited = ParserConfig::new().with_limits(limits);
        assert_eq!(
            decode_candidate(&raw, &limited).err(),
            Some(Error::LimitExceeded {
                limit: LimitKind::MaxRtcmBytes,
                value: raw.len(),
                maximum: 8,
            })
        );
    }
}
