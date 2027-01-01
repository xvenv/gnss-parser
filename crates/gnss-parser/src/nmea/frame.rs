//! NMEA sentence framing: candidate scanning and terminator handling.
//!
//! The scanner works on a byte slice that starts with `$`. It reports where a
//! complete candidate ends (including its terminator), or why the candidate
//! cannot be completed. Printable ASCII is enforced inside the sentence;
//! terminators are CRLF, LF, or CR because receiver output varies.

/// Result of scanning a candidate that begins with `$`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Scan {
    /// A complete sentence ends at this offset, including its terminator.
    Complete {
        /// Offset one past the last byte of the candidate.
        end: usize,
    },
    /// The slice ends with a CR; the next byte decides between CR and CRLF.
    PendingCr,
    /// No terminator was found and the candidate is shorter than the limit.
    Incomplete,
    /// A non-printable byte was found at this offset before any terminator.
    InvalidAt {
        /// Offset of the invalid byte within the candidate.
        offset: usize,
    },
    /// The candidate cannot complete within the effective byte limit.
    TooLong,
}

/// Scans a candidate starting at `raw[0] == b'$'`.
///
/// `max` is the effective sentence limit in bytes including the terminator.
/// `eof` makes a trailing CR a complete terminator; otherwise the scanner
/// reports [`Scan::PendingCr`] so the caller can wait for the next byte.
pub(crate) fn scan(raw: &[u8], max: usize, eof: bool) -> Scan {
    let limit = raw.len().min(max);
    let mut index = 1usize;
    while index < limit {
        let Some(&byte) = raw.get(index) else {
            break;
        };
        match byte {
            b'\n' => {
                return Scan::Complete {
                    end: index.saturating_add(1),
                };
            }
            b'\r' => {
                if let Some(&next) = raw.get(index.saturating_add(1)) {
                    if next == b'\n' {
                        let end = index.saturating_add(2);
                        if end > max {
                            return Scan::TooLong;
                        }
                        return Scan::Complete { end };
                    }
                    return Scan::Complete {
                        end: index.saturating_add(1),
                    };
                }
                if eof {
                    return Scan::Complete {
                        end: index.saturating_add(1),
                    };
                }
                return Scan::PendingCr;
            }
            0x20..=0x7E => {}
            _ => {
                return Scan::InvalidAt { offset: index };
            }
        }
        index = index.saturating_add(1);
    }
    if raw.len() >= max {
        return Scan::TooLong;
    }
    Scan::Incomplete
}

/// Returns the end offset of a sentence body (the bytes between `$` and its
/// terminator) for a slice that ends with a valid terminator.
pub(crate) fn body_end(raw: &[u8]) -> Option<usize> {
    let length = raw.len();
    match raw.last()? {
        b'\n' if length >= 2 && raw.get(length.saturating_sub(2)) == Some(&b'\r') => {
            Some(length.saturating_sub(2))
        }
        b'\n' | b'\r' => Some(length.saturating_sub(1)),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::{Scan, body_end, scan};

    #[test]
    fn scan_accepts_all_three_terminators() {
        assert_eq!(scan(b"$A*00\r\n", 256, false), Scan::Complete { end: 7 });
        assert_eq!(scan(b"$A*00\n", 256, false), Scan::Complete { end: 6 });
        assert_eq!(scan(b"$A*00\r", 256, false), Scan::PendingCr);
        assert_eq!(scan(b"$A*00\r", 256, true), Scan::Complete { end: 6 });
        assert_eq!(scan(b"$A*00\rX", 256, false), Scan::Complete { end: 6 });
    }

    #[test]
    fn scan_preserves_bytes_after_a_cr_terminated_frame() {
        let raw = b"$A*00\rnext";
        assert_eq!(scan(raw, 256, false), Scan::Complete { end: 6 });
        assert_eq!(raw.get(..6), Some(b"$A*00\r".as_slice()));
    }

    #[test]
    fn scan_reports_incomplete_until_the_limit() {
        assert_eq!(scan(b"$GPGGA,", 256, false), Scan::Incomplete);
        assert_eq!(scan(b"$GPGGA,", 7, false), Scan::TooLong);
        assert_eq!(scan(b"$GPGGA,", 6, false), Scan::TooLong);
    }

    #[test]
    fn scan_rejects_non_printable_bytes_inside_a_candidate() {
        assert_eq!(
            scan(b"$GP\x00GGA*00\r\n", 256, false),
            Scan::InvalidAt { offset: 3 }
        );
        assert_eq!(
            scan(b"$GP\x7fGGA*00\r\n", 256, false),
            Scan::InvalidAt { offset: 3 }
        );
        assert_eq!(
            scan(b"$GP\x80GGA*00\r\n", 256, false),
            Scan::InvalidAt { offset: 3 }
        );
    }

    #[test]
    fn scan_counts_the_terminator_against_the_limit() {
        // "$A\n" is 3 bytes and fits a 3-byte limit; a CRLF terminator makes
        // "$A\r\n" 4 bytes and does not.
        assert_eq!(scan(b"$A\n", 3, false), Scan::Complete { end: 3 });
        assert_eq!(scan(b"$A\r\n", 3, false), Scan::TooLong);
        assert_eq!(scan(b"$A\r\n", 4, false), Scan::Complete { end: 4 });
        assert_eq!(scan(b"$A\r", 3, false), Scan::PendingCr);
        assert_eq!(scan(b"$A\r", 2, false), Scan::TooLong);
    }

    #[test]
    fn body_end_identifies_the_terminator_length() {
        assert_eq!(body_end(b"$A*00\r\n"), Some(5));
        assert_eq!(body_end(b"$A*00\n"), Some(5));
        assert_eq!(body_end(b"$A*00\r"), Some(5));
        assert_eq!(body_end(b"$A*00"), None);
        assert_eq!(body_end(b""), None);
    }
}
