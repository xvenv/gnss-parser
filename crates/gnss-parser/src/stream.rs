//! Incremental, bounded stream parser.
//!
//! [`StreamParser`] owns a fixed inline buffer of `CAP` bytes and framing
//! state only; it never allocates. Bytes are appended from arbitrary chunks,
//! scanned for a candidate start, and validated once a complete candidate is
//! buffered. A candidate that fails validation is reported and the scanner
//! resumes at the byte after the failed sync start (for UBX and RTCM, only the
//! first sync byte is skipped, so overlapping starts are rescanned). Bytes
//! examined while validating failed candidates are charged to a work window
//! that starts at each `feed` or `finish` call. When a charge would take the
//! window above [`Limits::max_resync_work_bytes`](crate::Limits), the parser
//! emits [`Error::ScanWorkExceeded`], drops the failed candidate's buffered
//! span, and starts a new window. One feed can therefore emit several
//! `ScanWorkExceeded` events and account cumulative work above the budget;
//! byte-at-a-time feeding resets the window between calls. The budget bounds
//! work between resets, not cumulative work across a feed or stream.

use core::fmt;

use crate::config::{FieldPolicy, ParserConfig, ProtocolMode};
use crate::error::{Error, LimitKind, Protocol};
use crate::message::Message;
use crate::nmea;
use crate::nmea::NmeaMessage;
use crate::nmea::frame::{self, Scan};
use crate::rtcm;
use crate::rtcm::RtcmMessage;
use crate::stats::Stats;
use crate::ubx;
use crate::ubx::UbxMessage;

/// Result of searching the buffered bytes for a candidate start.
enum SyncSearch {
    /// A candidate starts at this buffer offset.
    Found {
        /// Offset of the candidate's first sync byte.
        offset: usize,
        /// Protocol selected by the sync sequence.
        protocol: Protocol,
    },
    /// A trailing `0xB5` at the end of the buffered bytes may become a UBX
    /// sync once the next byte arrives.
    PendingUbx {
        /// Offset of the trailing `0xB5`.
        offset: usize,
    },
    /// No candidate start is present; every buffered byte is noise.
    None,
}

/// Streaming GNSS parser with a fixed inline buffer.
///
/// `CAP` bounds the largest frame the parser assembles. It defaults to 8192
/// bytes, which covers NMEA sentences, RTCM frames, and normal UBX messages.
/// The effective NMEA sentence bound is the smaller of
/// `Limits::max_nmea_bytes` and `CAP`; the effective UBX payload bound is the
/// smaller of `Limits::max_ubx_payload` and `CAP - 8`; the effective RTCM
/// frame bound is the smaller of `Limits::max_rtcm_bytes` and `CAP`. A
/// capacity below eight bytes disables UBX and RTCM recognition.
///
/// `ProtocolMode::Auto` recognizes NMEA candidates starting with `$`, UBX
/// candidates starting with `0xB5 0x62`, and RTCM candidates starting with
/// `0xD3`, choosing the earliest start in the buffered bytes.
/// `ProtocolMode::Nmea` recognizes only `$`, `ProtocolMode::Ubx` recognizes
/// only `0xB5 0x62`, and `ProtocolMode::Rtcm` recognizes only `0xD3`; bytes of
/// the other protocols are noise in a pinned mode. A trailing `0xB5` at the
/// end of a chunk is held until the next byte or `finish` decides whether it
/// starts a UBX frame.
///
/// [`feed`](Self::feed) consumes any chunk size and delivers zero or more
/// events through a callback. A delivered [`Message`] borrows the parser's
/// buffer and is valid only while the callback is executing; copy the fields
/// to retain them. The parser cannot be re-entered from inside the callback:
/// the borrow checker rejects it.
///
/// ```
/// use gnss_parser::{Message, ParserConfig, StreamParser};
///
/// let mut parser = StreamParser::<8192>::new(ParserConfig::default());
/// let mut frames = 0usize;
/// let sentence = b"$GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000*5B\r\n";
/// parser.feed(sentence, |event| {
///     if let Ok(Message::Nmea(_)) = event {
///         frames += 1;
///     }
/// });
/// assert_eq!(frames, 1);
/// assert_eq!(parser.stats().valid_frames(), 1);
/// ```
#[derive(Clone)]
pub struct StreamParser<const CAP: usize = 8192> {
    config: ParserConfig,
    buf: [u8; CAP],
    len: usize,
    stats: Stats,
}

impl<const CAP: usize> StreamParser<CAP> {
    /// Creates a parser with the given configuration.
    ///
    /// `CAP` should be at least the largest frame the caller expects to
    /// assemble; a smaller capacity produces a typed length error instead of
    /// overflow.
    #[must_use]
    pub fn new(config: ParserConfig) -> Self {
        Self {
            config,
            buf: [0u8; CAP],
            len: 0,
            stats: Stats::new(),
        }
    }

    /// Returns the parser's configuration.
    #[must_use]
    pub const fn config(&self) -> ParserConfig {
        self.config
    }

    /// Returns the parser's statistics.
    #[must_use]
    pub const fn stats(&self) -> Stats {
        self.stats
    }

    /// Feeds an arbitrary byte chunk and delivers decoded messages or errors.
    ///
    /// Events are delivered by the callback in stream order. Errors do not
    /// stop the parser; it resynchronizes and continues with the bytes that
    /// follow. Bytes skipped while looking for the next candidate start are
    /// counted as noise.
    ///
    /// Resynchronization work is charged to a work window that starts at this
    /// call. When a charge would exceed
    /// [`Limits::max_resync_work_bytes`](crate::Limits), the parser emits
    /// [`Error::ScanWorkExceeded`] and starts a new window, so one call can
    /// emit several such errors.
    pub fn feed(&mut self, chunk: &[u8], mut on_event: impl FnMut(Result<Message<'_>, Error>)) {
        if CAP == 0 {
            self.stats.add_noise(chunk.len());
            return;
        }
        let mut work = 0usize;
        let mut input = chunk;
        loop {
            if self.len == CAP {
                // A full buffer that starts with `$` holds an NMEA candidate
                // ending with CR at the capacity boundary. The next byte
                // decides whether the terminator is CR or CRLF.
                let Some((&first, _rest)) = input.split_first() else {
                    return;
                };
                if self.buf.first() == Some(&b'$') {
                    let max = self.nmea_effective_max();
                    if first == b'\n' {
                        // A CRLF terminator would exceed the effective limit.
                        let err = Error::LimitExceeded {
                            limit: LimitKind::MaxNmeaBytes,
                            value: max.saturating_add(1),
                            maximum: max,
                        };
                        self.stats.record_error(&err);
                        on_event(Err(err));
                        // The LF stays in the input; if the failed candidate is
                        // dropped, it can still terminate a later candidate.
                        self.account_failure(max, max, &mut on_event, &mut work);
                        continue;
                    }
                    // A CR alone terminates the candidate at capacity.
                    let end = self.len;
                    self.handle_complete(end, Protocol::Nmea, &mut on_event, &mut work);
                    continue;
                }
                // A full buffer that does not start an NMEA candidate cannot
                // stay pending forever: a UBX candidate either fits within
                // CAP or is rejected from its header. Re-run candidate
                // handling so the buffer makes progress.
                self.process(false, &mut on_event, &mut work);
                continue;
            }
            if input.is_empty() {
                return;
            }
            let space = CAP.saturating_sub(self.len);
            let take = space.min(input.len());
            let Some((head, rest)) = input.split_at_checked(take) else {
                return;
            };
            let start = self.len;
            let end = start.saturating_add(take);
            let Some(destination) = self.buf.get_mut(start..end) else {
                return;
            };
            destination.copy_from_slice(head);
            self.len = end;
            input = rest;
            self.process(false, &mut on_event, &mut work);
        }
    }

    /// Reports a pending incomplete frame and resets the parser.
    ///
    /// A buffered frame that ends with CR is completed and decoded as usual.
    /// A buffered candidate without a terminator produces one
    /// [`Error::Truncated`] event, and the remaining bytes are discarded. The
    /// callback signature matches [`feed`](Self::feed), so trailing errors and
    /// statistics share the same path. Calling `finish` on an empty parser
    /// emits nothing.
    ///
    /// # Examples
    ///
    /// ```
    /// use gnss_parser::{Error, ParserConfig, Protocol, StreamParser};
    ///
    /// let mut parser = StreamParser::<128>::new(ParserConfig::default());
    /// let sentence = b"$GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000*5B\r\n";
    /// let (head, tail) = sentence.split_at(20);
    /// let mut frames = 0usize;
    /// parser.feed(head, |event| {
    ///     if event.is_ok() {
    ///         frames += 1;
    ///     }
    /// });
    /// assert_eq!(frames, 0);
    /// parser.feed(tail, |event| {
    ///     if event.is_ok() {
    ///         frames += 1;
    ///     }
    /// });
    /// assert_eq!(frames, 1);
    ///
    /// let mut pending = StreamParser::<128>::new(ParserConfig::default());
    /// let mut truncated = None;
    /// pending.feed(b"$GPGGA,092725", |_| {});
    /// pending.finish(|event| truncated = Some(event.err()));
    /// assert!(matches!(
    ///     truncated,
    ///     Some(Some(Error::Truncated {
    ///         protocol: Protocol::Nmea,
    ///         ..
    ///     }))
    /// ));
    /// ```
    pub fn finish(&mut self, mut on_event: impl FnMut(Result<Message<'_>, Error>)) {
        if CAP == 0 {
            self.len = 0;
            return;
        }
        let mut work = 0usize;
        self.process(true, &mut on_event, &mut work);
        self.len = 0;
    }

    fn nmea_effective_max(&self) -> usize {
        self.config.limits().max_nmea_bytes().min(CAP)
    }

    fn rtcm_effective_max(&self) -> usize {
        self.config.limits().max_rtcm_bytes().min(CAP)
    }

    fn drop_prefix(&mut self, count: usize) {
        let count = count.min(self.len);
        if count == 0 {
            return;
        }
        self.buf.copy_within(count..self.len, 0);
        self.len = self.len.saturating_sub(count);
    }

    fn process(
        &mut self,
        eof: bool,
        on_event: &mut impl FnMut(Result<Message<'_>, Error>),
        work: &mut usize,
    ) {
        loop {
            if self.len == 0 {
                return;
            }
            match self.find_sync(eof) {
                SyncSearch::Found { offset, protocol } => {
                    if offset > 0 {
                        self.stats.add_noise(offset);
                        self.drop_prefix(offset);
                    }
                    let keep_going = match protocol {
                        Protocol::Nmea => self.process_nmea(eof, on_event, work),
                        Protocol::Ubx => self.process_ubx(eof, on_event, work),
                        Protocol::Rtcm => self.process_rtcm(eof, on_event, work),
                    };
                    if !keep_going {
                        return;
                    }
                }
                SyncSearch::PendingUbx { offset } => {
                    if offset > 0 {
                        self.stats.add_noise(offset);
                        self.drop_prefix(offset);
                    }
                    return;
                }
                SyncSearch::None => {
                    let len = self.len;
                    if len > 0 {
                        self.stats.add_noise(len);
                        self.len = 0;
                    }
                    return;
                }
            }
        }
    }

    /// Finds the earliest candidate start in the buffered bytes for the
    /// configured protocol mode.
    fn find_sync(&self, eof: bool) -> SyncSearch {
        let bytes = self.buf.get(..self.len).unwrap_or(&[]);
        let mode = self.config.protocol_mode();
        let allow_nmea = matches!(mode, ProtocolMode::Auto | ProtocolMode::Nmea);
        let allow_ubx = CAP >= ubx::frame::FRAME_OVERHEAD
            && matches!(mode, ProtocolMode::Auto | ProtocolMode::Ubx);
        let allow_rtcm = CAP >= rtcm::frame::MIN_FRAME_LEN
            && matches!(mode, ProtocolMode::Auto | ProtocolMode::Rtcm);
        let mut index = 0usize;
        while index < bytes.len() {
            let Some(&byte) = bytes.get(index) else {
                break;
            };
            if byte == b'$' && allow_nmea {
                return SyncSearch::Found {
                    offset: index,
                    protocol: Protocol::Nmea,
                };
            }
            if byte == rtcm::frame::PREAMBLE && allow_rtcm {
                return SyncSearch::Found {
                    offset: index,
                    protocol: Protocol::Rtcm,
                };
            }
            if byte == ubx::frame::SYNC_1 && allow_ubx {
                match bytes.get(index.saturating_add(1)) {
                    Some(&ubx::frame::SYNC_2) => {
                        return SyncSearch::Found {
                            offset: index,
                            protocol: Protocol::Ubx,
                        };
                    }
                    Some(_) => {}
                    None if !eof => return SyncSearch::PendingUbx { offset: index },
                    None => {
                        // At end of input a lone `0xB5` is an incomplete UBX
                        // candidate; let the UBX scanner report it as truncated.
                        return SyncSearch::Found {
                            offset: index,
                            protocol: Protocol::Ubx,
                        };
                    }
                }
            }
            index = index.saturating_add(1);
        }
        SyncSearch::None
    }

    fn process_nmea(
        &mut self,
        eof: bool,
        on_event: &mut impl FnMut(Result<Message<'_>, Error>),
        work: &mut usize,
    ) -> bool {
        let max = self.nmea_effective_max();
        let Some(raw) = self.buf.get(..self.len) else {
            self.len = 0;
            return false;
        };
        match frame::scan(raw, max, eof) {
            Scan::Complete { end } => {
                self.handle_complete(end, Protocol::Nmea, on_event, work);
                true
            }
            Scan::InvalidAt { offset } => {
                let err = Error::MalformedFrame {
                    protocol: Protocol::Nmea,
                    offset,
                };
                self.stats.record_error(&err);
                on_event(Err(err));
                let examined = offset.saturating_add(1);
                self.account_failure(examined, examined, on_event, work);
                true
            }
            Scan::TooLong => {
                let err = Error::LimitExceeded {
                    limit: LimitKind::MaxNmeaBytes,
                    value: max.saturating_add(1),
                    maximum: max,
                };
                self.stats.record_error(&err);
                on_event(Err(err));
                self.account_failure(max, max, on_event, work);
                true
            }
            Scan::Incomplete | Scan::PendingCr => {
                if !eof {
                    return false;
                }
                let err = Error::Truncated {
                    protocol: Protocol::Nmea,
                    needed: self.len.saturating_add(1),
                    available: self.len,
                };
                self.stats.record_error(&err);
                on_event(Err(err));
                self.len = 0;
                false
            }
        }
    }

    fn process_ubx(
        &mut self,
        eof: bool,
        on_event: &mut impl FnMut(Result<Message<'_>, Error>),
        work: &mut usize,
    ) -> bool {
        let max_payload = self.config.limits().max_ubx_payload();
        let Some(raw) = self.buf.get(..self.len) else {
            self.len = 0;
            return false;
        };
        match ubx::frame::scan(raw, max_payload, CAP) {
            ubx::frame::Scan::Complete { end } => {
                self.handle_complete(end, Protocol::Ubx, on_event, work);
                true
            }
            ubx::frame::Scan::Incomplete { needed } => {
                if !eof {
                    return false;
                }
                let err = Error::Truncated {
                    protocol: Protocol::Ubx,
                    needed,
                    available: self.len,
                };
                self.stats.record_error(&err);
                on_event(Err(err));
                self.len = 0;
                false
            }
            ubx::frame::Scan::TooLong { declared, maximum } => {
                let err = Error::LimitExceeded {
                    limit: LimitKind::MaxUbxPayload,
                    value: declared,
                    maximum,
                };
                self.stats.record_error(&err);
                on_event(Err(err));
                // The header through the length field is what rejected the
                // candidate. On budget exhaustion that whole span is dropped;
                // otherwise one byte is skipped and the rest rescanned.
                let examined = self.len.min(ubx::frame::PAYLOAD_OFFSET);
                self.account_failure(examined, examined, on_event, work);
                true
            }
        }
    }

    fn process_rtcm(
        &mut self,
        eof: bool,
        on_event: &mut impl FnMut(Result<Message<'_>, Error>),
        work: &mut usize,
    ) -> bool {
        let max = self.rtcm_effective_max();
        let require_zero_reserved = matches!(self.config.field_policy(), FieldPolicy::Strict);
        let Some(raw) = self.buf.get(..self.len) else {
            self.len = 0;
            return false;
        };
        match rtcm::frame::scan(raw, max, require_zero_reserved) {
            rtcm::frame::Scan::Complete { end } => {
                self.handle_complete(end, Protocol::Rtcm, on_event, work);
                true
            }
            rtcm::frame::Scan::Incomplete { needed } => {
                if !eof {
                    return false;
                }
                let err = Error::Truncated {
                    protocol: Protocol::Rtcm,
                    needed,
                    available: self.len,
                };
                self.stats.record_error(&err);
                on_event(Err(err));
                self.len = 0;
                false
            }
            rtcm::frame::Scan::TooLong { declared, maximum } => {
                let err = Error::LimitExceeded {
                    limit: LimitKind::MaxRtcmBytes,
                    value: declared,
                    maximum,
                };
                self.stats.record_error(&err);
                on_event(Err(err));
                // The three header bytes are what rejected the candidate. On
                // budget exhaustion that whole span is dropped; otherwise one
                // byte is skipped and the rest rescanned for a nested `0xD3`.
                let examined = self.len.min(rtcm::frame::HEADER_LEN);
                self.account_failure(examined, examined, on_event, work);
                true
            }
            rtcm::frame::Scan::Malformed { offset } => {
                let err = Error::MalformedFrame {
                    protocol: Protocol::Rtcm,
                    offset,
                };
                self.stats.record_error(&err);
                on_event(Err(err));
                let examined = self.len.min(rtcm::frame::HEADER_LEN);
                self.account_failure(examined, examined, on_event, work);
                true
            }
        }
    }

    fn handle_complete(
        &mut self,
        end: usize,
        protocol: Protocol,
        on_event: &mut impl FnMut(Result<Message<'_>, Error>),
        work: &mut usize,
    ) {
        let Some(raw) = self.buf.get(..end) else {
            self.len = 0;
            return;
        };
        let result = match protocol {
            Protocol::Nmea => nmea::decode_candidate(raw, &self.config).map(Message::Nmea),
            Protocol::Ubx => ubx::frame::decode_candidate(raw, &self.config).map(Message::Ubx),
            Protocol::Rtcm => rtcm::frame::decode_candidate(raw, &self.config).map(Message::Rtcm),
        };
        let unknown = matches!(
            &result,
            Ok(Message::Nmea(NmeaMessage::Unknown(_))
                | Message::Ubx(UbxMessage::Unknown(_))
                | Message::Rtcm(RtcmMessage::Unknown(_)))
        );
        match &result {
            Ok(_) => self.stats.record_valid(unknown),
            Err(err) => self.stats.record_error(err),
        }
        match result {
            Ok(message) => {
                on_event(Ok(message));
                self.drop_prefix(end);
            }
            Err(err) => {
                on_event(Err(err));
                self.account_failure(end, end, on_event, work);
            }
        }
    }

    fn account_failure(
        &mut self,
        examined: usize,
        span: usize,
        on_event: &mut impl FnMut(Result<Message<'_>, Error>),
        work: &mut usize,
    ) {
        let next = (*work).saturating_add(examined);
        *work = next;
        self.stats.add_resync_work(examined);
        let budget = self.config.limits().max_resync_work_bytes();
        if next > budget {
            on_event(Err(Error::ScanWorkExceeded { budget }));
            self.drop_prefix(span);
            *work = 0;
        } else {
            self.drop_prefix(1);
        }
    }
}

impl<const CAP: usize> Default for StreamParser<CAP> {
    fn default() -> Self {
        Self::new(ParserConfig::default())
    }
}

impl<const CAP: usize> fmt::Debug for StreamParser<CAP> {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("StreamParser")
            .field("capacity", &CAP)
            .field("buffered", &self.len)
            .field("config", &self.config)
            .field("stats", &self.stats)
            .finish()
    }
}

#[cfg(test)]
mod tests {
    use super::StreamParser;
    use crate::config::ParserConfig;
    use crate::error::Error;
    use crate::message::Message;
    use crate::nmea::NmeaMessage;

    const GGA: &[u8] =
        b"$GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000*5B\r\n";
    const RMC: &[u8] = b"$GPRMC,001031.00,A,4404.13993,N,12118.86023,W,0.146,,100117,,,A*65\r\n";

    #[derive(Default)]
    struct Observed {
        events: usize,
        valid: usize,
        gga: usize,
        rmc: usize,
        errors: std::vec::Vec<Error>,
        raw: std::vec::Vec<std::vec::Vec<u8>>,
    }

    fn feed_observed<const CAP: usize>(parser: &mut StreamParser<CAP>, chunk: &[u8]) -> Observed {
        let mut observed = Observed::default();
        parser.feed(chunk, |event| match event {
            Ok(Message::Nmea(message)) => {
                observed.events = observed.events.saturating_add(1);
                observed.valid = observed.valid.saturating_add(1);
                match message {
                    NmeaMessage::Gga(_) => observed.gga = observed.gga.saturating_add(1),
                    NmeaMessage::Rmc(_) => observed.rmc = observed.rmc.saturating_add(1),
                    _ => {}
                }
                observed.raw.push(message.raw().to_vec());
            }
            Ok(Message::Ubx(_)) => {
                observed.events = observed.events.saturating_add(1);
                observed.valid = observed.valid.saturating_add(1);
            }
            Ok(Message::Rtcm(_)) => {
                observed.events = observed.events.saturating_add(1);
                observed.valid = observed.valid.saturating_add(1);
            }
            Err(error) => {
                observed.events = observed.events.saturating_add(1);
                observed.errors.push(error);
            }
        });
        observed
    }

    #[test]
    fn single_sentence_is_decoded_and_counted() {
        let mut parser = StreamParser::<8192>::default();
        let observed = feed_observed(&mut parser, GGA);
        assert_eq!(observed.events, 1);
        assert_eq!(observed.gga, 1);
        assert_eq!(observed.raw.len(), 1);
        assert_eq!(observed.raw.first().map(|raw| raw.as_slice()), Some(GGA));
        assert_eq!(parser.stats().valid_frames(), 1);
        assert_eq!(parser.stats().skipped_noise_bytes(), 0);
    }

    #[test]
    fn multiple_sentences_and_noise_are_handled() {
        let mut parser = StreamParser::<8192>::default();
        let mut stream = std::vec::Vec::new();
        stream.extend_from_slice(b"noise");
        stream.extend_from_slice(GGA);
        stream.extend_from_slice(b"junk");
        stream.extend_from_slice(RMC);
        let observed = feed_observed(&mut parser, &stream);
        assert_eq!(observed.events, 2);
        assert_eq!(observed.gga, 1);
        assert_eq!(observed.rmc, 1);
        assert!(observed.errors.is_empty());
        assert_eq!(parser.stats().valid_frames(), 2);
        assert_eq!(parser.stats().skipped_noise_bytes(), 9);
    }

    #[test]
    fn debug_reports_capacity_and_buffered_bytes() {
        let mut parser = StreamParser::<64>::new(ParserConfig::default());
        let observed = feed_observed(&mut parser, b"$GPGGA,");
        assert_eq!(observed.events, 0);
        let rendered = std::format!("{parser:?}");
        assert!(rendered.contains("capacity: 64"));
        assert!(rendered.contains("buffered: 7"));
    }
}
