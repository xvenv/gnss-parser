//! RTCM 3 payload dispatch and typed field decoders.
//!
//! Every decoder first validates that the payload length matches the layout
//! implied by the message's counters or masks, then reads fields
//! most-significant-bit first. A payload whose length disagrees with the
//! layout yields [`Error::LengthMismatch`]; a structurally impossible MSM mask
//! yields [`Error::MalformedFrame`].

use crate::error::{Error, Protocol};
use crate::rtcm::bits::BitReader;
use crate::rtcm::message::{
    AntennaDescriptor, BeidouEphemeris, GalileoFnavEphemeris, GalileoInavEphemeris,
    GlonassCodePhaseBiases, GlonassEphemeris, GpsEphemeris, MSM_HEADER_BITS, MSM_MAX_CELL_BITS,
    MsmMessage, MsmType, QzssEphemeris, ReceiverAntennaDescriptors, RtcmConstellation, RtcmFrame,
    RtcmMessage, StationCoordinates,
};

/// Shortest payload that carries a 12-bit message number.
const MIN_PAYLOAD_BYTES: usize = 2;
/// Shortest MSM payload: the 169-bit header through the signal mask needs 22
/// bytes.
const MSM_MIN_PAYLOAD_BYTES: usize = 22;
/// Frame byte offset where the MSM cell mask begins: three header bytes plus
/// the 169 header bits.
const MSM_CELL_MASK_OFFSET: usize = 24;
/// Payload length of a 1005 message.
const LEN_1005: usize = 19;
/// Payload length of a 1006 message.
const LEN_1006: usize = 21;
/// Payload length of a 1019 message.
const LEN_1019: usize = 61;
/// Payload length of a 1020 message.
const LEN_1020: usize = 45;
/// Payload length of a 1042 message.
const LEN_1042: usize = 64;
/// Payload length of a 1044 message.
const LEN_1044: usize = 61;
/// Payload length of a 1045 message.
const LEN_1045: usize = 62;
/// Payload length of a 1046 message.
const LEN_1046: usize = 63;
/// Resolution of the ECEF coordinates: `0.0001` m.
const ECEF_SCALE: f64 = 0.0001;
/// Resolution of the antenna height: `0.0001` m.
const ANTENNA_HEIGHT_SCALE: f64 = 0.0001;
/// Resolution of the GLONASS code-phase biases: `0.02` m.
const GLONASS_BIAS_SCALE: f64 = 0.02;
/// Resolution of GPS/QZSS `toc` and `toe`: `2^4` s.
const GPS_SECONDS_SCALE: f64 = 16.0;
/// Resolution of BeiDou `toc` and `toe`: `2^3` s.
const BDS_SECONDS_SCALE: f64 = 8.0;
/// Resolution of Galileo `toc` and `toe`: `60` s.
const GALILEO_SECONDS_SCALE: f64 = 60.0;
/// Resolution of BeiDou `TGD1`/`TGD2`: `0.1` ns = `1e-10` s.
const BDS_TGD_SCALE: f64 = 1.0e-10;
/// Conversion from kilometers to meters for GLONASS ephemeris terms.
const KM_TO_M: f64 = 1000.0;
/// `2^-5`, used by harmonic correction terms.
const P2_M5: f64 = 0.03125;
/// `2^-6`, used by BeiDou `Crc`.
const P2_M6: f64 = 0.015625;
/// `2^-11`, used by GLONASS position terms.
const P2_M11: f64 = 0.00048828125;
/// `2^-19` sqrt(m), used by `sqrt(A)`.
const P2_M19: f64 = 1.907_348_632_812_5e-6;
/// `2^-20`, used by GLONASS velocity terms.
const P2_M20: f64 = 9.536_743_164_062_5e-7;
/// `2^-29`, used by fine phase ranges and cosine/sine terms.
const P2_M29: f64 = 1.862_645_149_230_957e-9;
/// `2^-30`, used by GLONASS clock terms.
const P2_M30: f64 = 9.313_225_746_154_785e-10;
/// `2^-31`, used by clock biases and angular terms.
const P2_M31: f64 = 4.656_612_873_077_393e-10;
/// `2^-32` s, used by Galileo broadcast group delays.
const P2_M32: f64 = 2.328_306_436_538_696_3e-10;
/// `2^-33`, used by eccentricity.
const P2_M33: f64 = 1.164_153_218_269_348_1e-10;
/// `2^-34` s, used by Galileo `af0`.
const P2_M34: f64 = 5.820_766_091_346_741e-11;
/// `2^-40`, used by GLONASS `gamma`.
const P2_M40: f64 = 9.094_947_017_729_282e-13;
/// `2^-43`, used by `IDOT` and mean motion terms.
const P2_M43: f64 = 1.136_868_377_216_160_3e-13;
/// `2^-46` s/s, used by Galileo `af1`.
const P2_M46: f64 = 1.421_085_471_520_200_4e-14;
/// `2^-50` s/s, used by BeiDou `a1`.
const P2_M50: f64 = 8.881_784_197_001_252e-16;
/// `2^-55` s/s^2, used by GPS/QZSS `af2`.
const P2_M55: f64 = 2.775_557_561_562_891_4e-17;
/// `2^-59` s/s^2, used by Galileo `af2`.
const P2_M59: f64 = 1.734_723_475_976_807e-18;
/// `2^-66` s/s^2, used by BeiDou `a2`.
const P2_M66: f64 = 1.355_252_715_606_880_5e-20;

fn length_mismatch(expected: usize, actual: usize) -> Error {
    Error::LengthMismatch {
        protocol: Protocol::Rtcm,
        expected,
        actual,
    }
}

/// Bounded bit reader that maps an unexpected end of payload to
/// [`Error::LengthMismatch`].
struct FieldReader<'a> {
    bits: BitReader<'a>,
    actual: usize,
    expected: usize,
}

impl<'a> FieldReader<'a> {
    fn new(payload: &'a [u8]) -> Self {
        let len = payload.len();
        Self {
            bits: BitReader::new(payload),
            actual: len,
            expected: len,
        }
    }

    fn require_len(&mut self, expected: usize) -> Result<(), Error> {
        if self.actual != expected {
            return Err(length_mismatch(expected, self.actual));
        }
        self.expected = expected;
        Ok(())
    }

    fn u8(&mut self, bits: u32) -> Result<u8, Error> {
        self.bits
            .read_u8(bits)
            .ok_or_else(|| length_mismatch(self.expected, self.actual))
    }

    fn u16(&mut self, bits: u32) -> Result<u16, Error> {
        self.bits
            .read_u16(bits)
            .ok_or_else(|| length_mismatch(self.expected, self.actual))
    }

    fn u32(&mut self, bits: u32) -> Result<u32, Error> {
        self.bits
            .read_u32(bits)
            .ok_or_else(|| length_mismatch(self.expected, self.actual))
    }

    fn u64(&mut self, bits: u32) -> Result<u64, Error> {
        self.bits
            .read_u64(bits)
            .ok_or_else(|| length_mismatch(self.expected, self.actual))
    }

    fn i8(&mut self, bits: u32) -> Result<i8, Error> {
        self.bits
            .read_i8(bits)
            .ok_or_else(|| length_mismatch(self.expected, self.actual))
    }

    fn i16(&mut self, bits: u32) -> Result<i16, Error> {
        self.bits
            .read_i16(bits)
            .ok_or_else(|| length_mismatch(self.expected, self.actual))
    }

    fn i32(&mut self, bits: u32) -> Result<i32, Error> {
        self.bits
            .read_i32(bits)
            .ok_or_else(|| length_mismatch(self.expected, self.actual))
    }

    fn i64(&mut self, bits: u32) -> Result<i64, Error> {
        self.bits
            .read_i64(bits)
            .ok_or_else(|| length_mismatch(self.expected, self.actual))
    }

    fn sm_i8(&mut self, bits: u32) -> Result<i8, Error> {
        let value = self
            .bits
            .read_sign_magnitude(bits)
            .ok_or_else(|| length_mismatch(self.expected, self.actual))?;
        i8::try_from(value).map_err(|_| length_mismatch(self.expected, self.actual))
    }

    fn sm_i16(&mut self, bits: u32) -> Result<i16, Error> {
        let value = self
            .bits
            .read_sign_magnitude(bits)
            .ok_or_else(|| length_mismatch(self.expected, self.actual))?;
        i16::try_from(value).map_err(|_| length_mismatch(self.expected, self.actual))
    }

    fn sm_i32(&mut self, bits: u32) -> Result<i32, Error> {
        let value = self
            .bits
            .read_sign_magnitude(bits)
            .ok_or_else(|| length_mismatch(self.expected, self.actual))?;
        i32::try_from(value).map_err(|_| length_mismatch(self.expected, self.actual))
    }
}

/// Byte-aligned cursor over the counted descriptor strings of 1007, 1008, and
/// 1033.
struct ByteCursor<'a> {
    data: &'a [u8],
    position: usize,
}

impl<'a> ByteCursor<'a> {
    const fn new(data: &'a [u8]) -> Self {
        Self { data, position: 0 }
    }

    fn remaining(&self) -> usize {
        self.data.len().saturating_sub(self.position)
    }

    fn read_u8(&mut self) -> Option<u8> {
        let byte = *self.data.get(self.position)?;
        self.position = self.position.saturating_add(1);
        Some(byte)
    }

    fn read_bytes(&mut self, count: usize) -> Option<&'a [u8]> {
        let end = self.position.checked_add(count)?;
        let slice = self.data.get(self.position..end)?;
        self.position = end;
        Some(slice)
    }
}

/// Returns `(constellation, msm_type)` for one of the 21 supported MSM
/// message numbers.
fn msm_kind(message_type: u16) -> Option<(RtcmConstellation, MsmType)> {
    match message_type {
        1074 => Some((RtcmConstellation::Gps, MsmType::Msm4)),
        1075 => Some((RtcmConstellation::Gps, MsmType::Msm5)),
        1077 => Some((RtcmConstellation::Gps, MsmType::Msm7)),
        1084 => Some((RtcmConstellation::Glonass, MsmType::Msm4)),
        1085 => Some((RtcmConstellation::Glonass, MsmType::Msm5)),
        1087 => Some((RtcmConstellation::Glonass, MsmType::Msm7)),
        1094 => Some((RtcmConstellation::Galileo, MsmType::Msm4)),
        1095 => Some((RtcmConstellation::Galileo, MsmType::Msm5)),
        1097 => Some((RtcmConstellation::Galileo, MsmType::Msm7)),
        1104 => Some((RtcmConstellation::Sbas, MsmType::Msm4)),
        1105 => Some((RtcmConstellation::Sbas, MsmType::Msm5)),
        1107 => Some((RtcmConstellation::Sbas, MsmType::Msm7)),
        1114 => Some((RtcmConstellation::Qzss, MsmType::Msm4)),
        1115 => Some((RtcmConstellation::Qzss, MsmType::Msm5)),
        1117 => Some((RtcmConstellation::Qzss, MsmType::Msm7)),
        1124 => Some((RtcmConstellation::BeiDou, MsmType::Msm4)),
        1125 => Some((RtcmConstellation::BeiDou, MsmType::Msm5)),
        1127 => Some((RtcmConstellation::BeiDou, MsmType::Msm7)),
        1134 => Some((RtcmConstellation::Navic, MsmType::Msm4)),
        1135 => Some((RtcmConstellation::Navic, MsmType::Msm5)),
        1137 => Some((RtcmConstellation::Navic, MsmType::Msm7)),
        _ => None,
    }
}

/// Returns the number of satellite field bits per satellite.
fn satellite_bits_per(msm_type: MsmType) -> usize {
    match msm_type {
        MsmType::Msm4 => 18,
        MsmType::Msm5 | MsmType::Msm7 => 36,
    }
}

/// Returns the number of cell field bits per active cell.
fn cell_bits_per(msm_type: MsmType) -> usize {
    match msm_type {
        MsmType::Msm4 => 48,
        MsmType::Msm5 => 63,
        MsmType::Msm7 => 80,
    }
}

/// Dispatches a validated payload to its typed decoder.
pub(crate) fn decode_typed<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<RtcmMessage<'a>, Error> {
    let Some(message_type) = BitReader::at(payload, 0).and_then(|mut reader| reader.read_u16(12))
    else {
        return Err(length_mismatch(MIN_PAYLOAD_BYTES, payload.len()));
    };
    match message_type {
        1005 | 1006 => decode_station_coordinates(raw, payload, message_type)
            .map(RtcmMessage::StationCoordinates),
        1007 | 1008 => decode_antenna_descriptor(raw, payload, message_type)
            .map(RtcmMessage::AntennaDescriptor),
        1033 => decode_receiver_antenna_descriptors(raw, payload)
            .map(RtcmMessage::ReceiverAntennaDescriptors),
        1230 => {
            decode_glonass_code_phase_biases(raw, payload).map(RtcmMessage::GlonassCodePhaseBiases)
        }
        1019 => decode_gps_ephemeris(raw, payload).map(RtcmMessage::GpsEphemeris),
        1020 => decode_glonass_ephemeris(raw, payload).map(RtcmMessage::GlonassEphemeris),
        1042 => decode_beidou_ephemeris(raw, payload).map(RtcmMessage::BeidouEphemeris),
        1044 => decode_qzss_ephemeris(raw, payload).map(RtcmMessage::QzssEphemeris),
        1045 => decode_galileo_fnav_ephemeris(raw, payload).map(RtcmMessage::GalileoFnavEphemeris),
        1046 => decode_galileo_inav_ephemeris(raw, payload).map(RtcmMessage::GalileoInavEphemeris),
        1074 | 1075 | 1077 | 1084 | 1085 | 1087 | 1094 | 1095 | 1097 | 1104 | 1105 | 1107
        | 1114 | 1115 | 1117 | 1124 | 1125 | 1127 | 1134 | 1135 | 1137 => {
            decode_msm(raw, payload, message_type).map(RtcmMessage::Msm)
        }
        _ => Ok(RtcmMessage::Unknown(RtcmFrame {
            raw,
            message_type,
            payload,
        })),
    }
}

fn decode_station_coordinates<'a>(
    raw: &'a [u8],
    payload: &'a [u8],
    message_type: u16,
) -> Result<StationCoordinates<'a>, Error> {
    let expected = if message_type == 1005 {
        LEN_1005
    } else {
        LEN_1006
    };
    let mut reader = FieldReader::new(payload);
    reader.require_len(expected)?;
    let _message_type = reader.u16(12)?;
    let reference_station_id = reader.u16(12)?;
    let itrf_realization_year = reader.u8(6)?;
    let gps_indicator = reader.u64(1)? != 0;
    let glonass_indicator = reader.u64(1)? != 0;
    let galileo_indicator = reader.u64(1)? != 0;
    let reference_station_indicator = reader.u64(1)? != 0;
    let arp_ecef_x_raw = reader.i64(38)?;
    let single_receiver_oscillator = reader.u64(1)? != 0;
    let _reserved = reader.u64(1)?;
    let arp_ecef_y_raw = reader.i64(38)?;
    let quarter_cycle_indicator = reader.u8(2)?;
    let arp_ecef_z_raw = reader.i64(38)?;
    let (antenna_height_raw, antenna_height_m) = if message_type == 1006 {
        let antenna_height_raw = reader.u16(16)?;
        (
            Some(antenna_height_raw),
            Some(f64::from(antenna_height_raw) * ANTENNA_HEIGHT_SCALE),
        )
    } else {
        (None, None)
    };
    Ok(StationCoordinates {
        raw,
        message_type,
        reference_station_id,
        itrf_realization_year,
        gps_indicator,
        glonass_indicator,
        galileo_indicator,
        reference_station_indicator,
        arp_ecef_x_raw,
        arp_ecef_x_m: (arp_ecef_x_raw as f64) * ECEF_SCALE,
        single_receiver_oscillator,
        arp_ecef_y_raw,
        arp_ecef_y_m: (arp_ecef_y_raw as f64) * ECEF_SCALE,
        quarter_cycle_indicator,
        arp_ecef_z_raw,
        arp_ecef_z_m: (arp_ecef_z_raw as f64) * ECEF_SCALE,
        antenna_height_raw,
        antenna_height_m,
    })
}

fn decode_antenna_descriptor<'a>(
    raw: &'a [u8],
    payload: &'a [u8],
    message_type: u16,
) -> Result<AntennaDescriptor<'a>, Error> {
    // Smallest valid payload for this message with a zero-length descriptor:
    // 1007 ends at the setup ID, 1008 also needs the serial counter.
    let minimum = if message_type == 1007 { 5usize } else { 6usize };
    if payload.len() < 3 {
        return Err(length_mismatch(minimum, payload.len()));
    }
    let mut reader = FieldReader::new(payload);
    let _message_type = reader.u16(12)?;
    let reference_station_id = reader.u16(12)?;
    let mut cursor = ByteCursor::new(payload.get(3..).unwrap_or(&[]));
    let Some(descriptor_count) = cursor.read_u8() else {
        return Err(length_mismatch(minimum, payload.len()));
    };
    let descriptor_len = usize::from(descriptor_count);
    let Some(antenna_descriptor) = cursor.read_bytes(descriptor_len) else {
        return Err(length_mismatch(
            minimum.saturating_add(descriptor_len),
            payload.len(),
        ));
    };
    let Some(antenna_setup_id) = cursor.read_u8() else {
        return Err(length_mismatch(
            minimum.saturating_add(descriptor_len),
            payload.len(),
        ));
    };
    if message_type == 1007 {
        if cursor.remaining() != 0 {
            return Err(length_mismatch(
                5usize.saturating_add(descriptor_len),
                payload.len(),
            ));
        }
        return Ok(AntennaDescriptor {
            raw,
            message_type,
            reference_station_id,
            antenna_descriptor,
            antenna_setup_id,
            antenna_serial_number: None,
        });
    }
    let Some(serial_count) = cursor.read_u8() else {
        return Err(length_mismatch(
            6usize.saturating_add(descriptor_len),
            payload.len(),
        ));
    };
    let serial_len = usize::from(serial_count);
    let expected = 6usize
        .saturating_add(descriptor_len)
        .saturating_add(serial_len);
    let Some(antenna_serial_number) = cursor.read_bytes(serial_len) else {
        return Err(length_mismatch(expected, payload.len()));
    };
    if cursor.remaining() != 0 {
        return Err(length_mismatch(expected, payload.len()));
    }
    Ok(AntennaDescriptor {
        raw,
        message_type,
        reference_station_id,
        antenna_descriptor,
        antenna_setup_id,
        antenna_serial_number: Some(antenna_serial_number),
    })
}

fn decode_receiver_antenna_descriptors<'a>(
    raw: &'a [u8],
    payload: &'a [u8],
) -> Result<ReceiverAntennaDescriptors<'a>, Error> {
    if payload.len() < 3 {
        return Err(length_mismatch(9, payload.len()));
    }
    let mut reader = FieldReader::new(payload);
    let _message_type = reader.u16(12)?;
    let reference_station_id = reader.u16(12)?;
    let mut cursor = ByteCursor::new(payload.get(3..).unwrap_or(&[]));
    // The minimum 1033 payload is nine bytes: three header bytes, five
    // one-byte counters, and the antenna setup ID.
    let mut expected = 9usize;

    let descriptor_count = cursor
        .read_u8()
        .ok_or_else(|| length_mismatch(expected, payload.len()))?;
    expected = expected.saturating_add(usize::from(descriptor_count));
    let antenna_descriptor = cursor
        .read_bytes(usize::from(descriptor_count))
        .ok_or_else(|| length_mismatch(expected, payload.len()))?;
    let antenna_setup_id = cursor
        .read_u8()
        .ok_or_else(|| length_mismatch(expected, payload.len()))?;
    let serial_count = cursor
        .read_u8()
        .ok_or_else(|| length_mismatch(expected, payload.len()))?;
    expected = expected.saturating_add(usize::from(serial_count));
    let antenna_serial_number = cursor
        .read_bytes(usize::from(serial_count))
        .ok_or_else(|| length_mismatch(expected, payload.len()))?;
    let receiver_type_count = cursor
        .read_u8()
        .ok_or_else(|| length_mismatch(expected, payload.len()))?;
    expected = expected.saturating_add(usize::from(receiver_type_count));
    let receiver_type = cursor
        .read_bytes(usize::from(receiver_type_count))
        .ok_or_else(|| length_mismatch(expected, payload.len()))?;
    let firmware_count = cursor
        .read_u8()
        .ok_or_else(|| length_mismatch(expected, payload.len()))?;
    expected = expected.saturating_add(usize::from(firmware_count));
    let receiver_firmware_version = cursor
        .read_bytes(usize::from(firmware_count))
        .ok_or_else(|| length_mismatch(expected, payload.len()))?;
    let receiver_serial_count = cursor
        .read_u8()
        .ok_or_else(|| length_mismatch(expected, payload.len()))?;
    expected = expected.saturating_add(usize::from(receiver_serial_count));
    let receiver_serial_number = cursor
        .read_bytes(usize::from(receiver_serial_count))
        .ok_or_else(|| length_mismatch(expected, payload.len()))?;
    if cursor.remaining() != 0 {
        return Err(length_mismatch(expected, payload.len()));
    }
    Ok(ReceiverAntennaDescriptors {
        raw,
        message_type: 1033,
        reference_station_id,
        antenna_descriptor,
        antenna_setup_id,
        antenna_serial_number,
        receiver_type,
        receiver_firmware_version,
        receiver_serial_number,
    })
}

fn glonass_bias_meters(raw: Option<i16>) -> Option<f64> {
    let value = raw?;
    if value == i16::MIN {
        None
    } else {
        Some(f64::from(value) * GLONASS_BIAS_SCALE)
    }
}

fn decode_glonass_code_phase_biases<'a>(
    raw: &'a [u8],
    payload: &'a [u8],
) -> Result<GlonassCodePhaseBiases<'a>, Error> {
    if payload.len() < 4 {
        return Err(length_mismatch(4, payload.len()));
    }
    let mut reader = FieldReader::new(payload);
    let _message_type = reader.u16(12)?;
    let reference_station_id = reader.u16(12)?;
    let code_phase_bias_indicator = reader.u64(1)? != 0;
    let _reserved = reader.u64(3)?;
    let fdma_signals_mask = reader.u8(4)?;
    let expected = 4usize.saturating_add(
        usize::try_from(fdma_signals_mask.count_ones())
            .unwrap_or(usize::MAX)
            .saturating_mul(2),
    );
    reader.require_len(expected)?;
    let l1_ca_bias_raw = if fdma_signals_mask & 0x08 != 0 {
        Some(reader.i16(16)?)
    } else {
        None
    };
    let l1_p_bias_raw = if fdma_signals_mask & 0x04 != 0 {
        Some(reader.i16(16)?)
    } else {
        None
    };
    let l2_ca_bias_raw = if fdma_signals_mask & 0x02 != 0 {
        Some(reader.i16(16)?)
    } else {
        None
    };
    let l2_p_bias_raw = if fdma_signals_mask & 0x01 != 0 {
        Some(reader.i16(16)?)
    } else {
        None
    };
    Ok(GlonassCodePhaseBiases {
        raw,
        message_type: 1230,
        reference_station_id,
        code_phase_bias_indicator,
        fdma_signals_mask,
        l1_ca_bias_raw,
        l1_ca_bias_m: glonass_bias_meters(l1_ca_bias_raw),
        l1_p_bias_raw,
        l1_p_bias_m: glonass_bias_meters(l1_p_bias_raw),
        l2_ca_bias_raw,
        l2_ca_bias_m: glonass_bias_meters(l2_ca_bias_raw),
        l2_p_bias_raw,
        l2_p_bias_m: glonass_bias_meters(l2_p_bias_raw),
    })
}

fn decode_gps_ephemeris<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<GpsEphemeris<'a>, Error> {
    let mut reader = FieldReader::new(payload);
    reader.require_len(LEN_1019)?;
    let _message_type = reader.u16(12)?;
    let satellite_id = reader.u8(6)?;
    let week_number = reader.u16(10)?;
    let sv_accuracy = reader.u8(4)?;
    let code_on_l2 = reader.u8(2)?;
    let idot_raw = reader.i32(14)?;
    let iode = reader.u8(8)?;
    let toc_raw = reader.u16(16)?;
    let af2_raw = reader.i8(8)?;
    let af1_raw = reader.i16(16)?;
    let af0_raw = reader.i32(22)?;
    let iodc = reader.u16(10)?;
    let crs_raw = reader.i16(16)?;
    let delta_n_raw = reader.i16(16)?;
    let m0_raw = reader.i32(32)?;
    let cuc_raw = reader.i16(16)?;
    let eccentricity_raw = reader.u32(32)?;
    let cus_raw = reader.i16(16)?;
    let sqrt_a_raw = reader.u32(32)?;
    let toe_raw = reader.u16(16)?;
    let cic_raw = reader.i16(16)?;
    let omega0_raw = reader.i32(32)?;
    let cis_raw = reader.i16(16)?;
    let i0_raw = reader.i32(32)?;
    let crc_raw = reader.i16(16)?;
    let omega_raw = reader.i32(32)?;
    let omega_dot_raw = reader.i32(24)?;
    let tgd_raw = reader.i8(8)?;
    let sv_health = reader.u8(6)?;
    let l2_p_data_flag = reader.u64(1)? != 0;
    let fit_interval = reader.u64(1)? != 0;
    Ok(GpsEphemeris {
        raw,
        message_type: 1019,
        satellite_id,
        week_number,
        sv_accuracy,
        code_on_l2,
        idot_raw,
        idot_rad_s: f64::from(idot_raw) * P2_M43 * core::f64::consts::PI,
        iode,
        toc_raw,
        toc_s: f64::from(toc_raw) * GPS_SECONDS_SCALE,
        af2_raw,
        af2_s_s2: f64::from(af2_raw) * P2_M55,
        af1_raw,
        af1_s_s: f64::from(af1_raw) * P2_M43,
        af0_raw,
        af0_s: f64::from(af0_raw) * P2_M31,
        iodc,
        crs_raw,
        crs_m: f64::from(crs_raw) * P2_M5,
        delta_n_raw,
        delta_n_rad_s: f64::from(delta_n_raw) * P2_M43 * core::f64::consts::PI,
        m0_raw,
        m0_rad: f64::from(m0_raw) * P2_M31 * core::f64::consts::PI,
        cuc_raw,
        cuc_rad: f64::from(cuc_raw) * P2_M29,
        eccentricity_raw,
        eccentricity: f64::from(eccentricity_raw) * P2_M33,
        cus_raw,
        cus_rad: f64::from(cus_raw) * P2_M29,
        sqrt_a_raw,
        sqrt_a_sqrt_m: f64::from(sqrt_a_raw) * P2_M19,
        toe_raw,
        toe_s: f64::from(toe_raw) * GPS_SECONDS_SCALE,
        cic_raw,
        cic_rad: f64::from(cic_raw) * P2_M29,
        omega0_raw,
        omega0_rad: f64::from(omega0_raw) * P2_M31 * core::f64::consts::PI,
        cis_raw,
        cis_rad: f64::from(cis_raw) * P2_M29,
        i0_raw,
        i0_rad: f64::from(i0_raw) * P2_M31 * core::f64::consts::PI,
        crc_raw,
        crc_m: f64::from(crc_raw) * P2_M5,
        omega_raw,
        omega_rad: f64::from(omega_raw) * P2_M31 * core::f64::consts::PI,
        omega_dot_raw,
        omega_dot_rad_s: f64::from(omega_dot_raw) * P2_M43 * core::f64::consts::PI,
        tgd_raw,
        tgd_s: f64::from(tgd_raw) * P2_M31,
        sv_health,
        l2_p_data_flag,
        fit_interval,
    })
}

fn decode_glonass_ephemeris<'a>(
    raw: &'a [u8],
    payload: &'a [u8],
) -> Result<GlonassEphemeris<'a>, Error> {
    let mut reader = FieldReader::new(payload);
    reader.require_len(LEN_1020)?;
    let _message_type = reader.u16(12)?;
    let satellite_id = reader.u8(6)?;
    let frequency_channel_raw = reader.u8(5)?;
    let almanac_health = reader.u64(1)? != 0;
    let almanac_health_available = reader.u64(1)? != 0;
    let p1 = reader.u8(2)?;
    let tk_raw = reader.u16(12)?;
    let bn_msb = reader.u64(1)? != 0;
    let p2 = reader.u64(1)? != 0;
    let tb_raw = reader.u8(7)?;
    let x_velocity_raw = reader.sm_i32(24)?;
    let x_raw = reader.sm_i32(27)?;
    let x_acceleration_raw = reader.sm_i32(5)?;
    let y_velocity_raw = reader.sm_i32(24)?;
    let y_raw = reader.sm_i32(27)?;
    let y_acceleration_raw = reader.sm_i32(5)?;
    let z_velocity_raw = reader.sm_i32(24)?;
    let z_raw = reader.sm_i32(27)?;
    let z_acceleration_raw = reader.sm_i32(5)?;
    let p3 = reader.u64(1)? != 0;
    let gamma_raw = reader.sm_i16(11)?;
    let p = reader.u8(2)?;
    let ln_third = reader.u64(1)? != 0;
    let tau_n_raw = reader.sm_i32(22)?;
    let delta_tau_n_raw = reader.sm_i8(5)?;
    let en = reader.u8(5)?;
    let p4 = reader.u64(1)? != 0;
    let ft = reader.u8(4)?;
    let nt = reader.u16(11)?;
    let m = reader.u8(2)?;
    let additional_data_available = reader.u64(1)? != 0;
    let na = reader.u16(11)?;
    let tau_c_raw = reader.sm_i32(32)?;
    let n4 = reader.u8(5)?;
    let tau_gps_raw = reader.sm_i32(22)?;
    let ln_fifth = reader.u64(1)? != 0;

    let tk_hours = u32::from((tk_raw >> 7) & 0x1F);
    let tk_minutes = u32::from((tk_raw >> 1) & 0x3F);
    let tk_half_minutes = u32::from(tk_raw & 1);
    let tk_s = tk_hours
        .saturating_mul(3600)
        .saturating_add(tk_minutes.saturating_mul(60))
        .saturating_add(tk_half_minutes.saturating_mul(30));

    Ok(GlonassEphemeris {
        raw,
        message_type: 1020,
        satellite_id,
        frequency_channel_raw,
        frequency_channel: (frequency_channel_raw as i8).saturating_sub(7),
        almanac_health,
        almanac_health_available,
        p1,
        tk_raw,
        tk_s,
        bn_msb,
        p2,
        tb_raw,
        tb_s: u32::from(tb_raw).saturating_mul(900),
        x_velocity_raw,
        x_velocity_m_s: f64::from(x_velocity_raw) * P2_M20 * KM_TO_M,
        x_raw,
        x_m: f64::from(x_raw) * P2_M11 * KM_TO_M,
        x_acceleration_raw,
        x_acceleration_m_s2: f64::from(x_acceleration_raw) * P2_M30 * KM_TO_M,
        y_velocity_raw,
        y_velocity_m_s: f64::from(y_velocity_raw) * P2_M20 * KM_TO_M,
        y_raw,
        y_m: f64::from(y_raw) * P2_M11 * KM_TO_M,
        y_acceleration_raw,
        y_acceleration_m_s2: f64::from(y_acceleration_raw) * P2_M30 * KM_TO_M,
        z_velocity_raw,
        z_velocity_m_s: f64::from(z_velocity_raw) * P2_M20 * KM_TO_M,
        z_raw,
        z_m: f64::from(z_raw) * P2_M11 * KM_TO_M,
        z_acceleration_raw,
        z_acceleration_m_s2: f64::from(z_acceleration_raw) * P2_M30 * KM_TO_M,
        p3,
        gamma_raw,
        gamma: f64::from(gamma_raw) * P2_M40,
        p,
        ln_third,
        tau_n_raw,
        tau_n_s: f64::from(tau_n_raw) * P2_M30,
        delta_tau_n_raw,
        delta_tau_n_s: f64::from(delta_tau_n_raw) * P2_M30,
        en,
        p4,
        ft,
        nt,
        m,
        additional_data_available,
        na,
        tau_c_raw,
        tau_c_s: f64::from(tau_c_raw) * P2_M31,
        n4,
        tau_gps_raw,
        tau_gps_s: f64::from(tau_gps_raw) * P2_M30,
        ln_fifth,
    })
}

fn decode_beidou_ephemeris<'a>(
    raw: &'a [u8],
    payload: &'a [u8],
) -> Result<BeidouEphemeris<'a>, Error> {
    let mut reader = FieldReader::new(payload);
    reader.require_len(LEN_1042)?;
    let _message_type = reader.u16(12)?;
    let satellite_id = reader.u8(6)?;
    let week_number = reader.u16(13)?;
    let urai = reader.u8(4)?;
    let idot_raw = reader.i32(14)?;
    let aode = reader.u8(5)?;
    let toc_raw = reader.u32(17)?;
    let a2_raw = reader.i16(11)?;
    let a1_raw = reader.i32(22)?;
    let a0_raw = reader.i32(24)?;
    let aodc = reader.u8(5)?;
    let crs_raw = reader.i32(18)?;
    let delta_n_raw = reader.i16(16)?;
    let m0_raw = reader.i32(32)?;
    let cuc_raw = reader.i32(18)?;
    let eccentricity_raw = reader.u32(32)?;
    let cus_raw = reader.i32(18)?;
    let sqrt_a_raw = reader.u32(32)?;
    let toe_raw = reader.u32(17)?;
    let cic_raw = reader.i32(18)?;
    let omega0_raw = reader.i32(32)?;
    let cis_raw = reader.i32(18)?;
    let i0_raw = reader.i32(32)?;
    let crc_raw = reader.i32(18)?;
    let omega_raw = reader.i32(32)?;
    let omega_dot_raw = reader.i32(24)?;
    let tgd1_raw = reader.i16(10)?;
    let tgd2_raw = reader.i16(10)?;
    let sv_health = reader.u8(1)?;
    Ok(BeidouEphemeris {
        raw,
        message_type: 1042,
        satellite_id,
        week_number,
        urai,
        idot_raw,
        idot_rad_s: f64::from(idot_raw) * P2_M43 * core::f64::consts::PI,
        aode,
        toc_raw,
        toc_s: f64::from(toc_raw) * BDS_SECONDS_SCALE,
        a2_raw,
        a2_s_s2: f64::from(a2_raw) * P2_M66,
        a1_raw,
        a1_s_s: f64::from(a1_raw) * P2_M50,
        a0_raw,
        a0_s: f64::from(a0_raw) * P2_M33,
        aodc,
        crs_raw,
        crs_m: f64::from(crs_raw) * P2_M6,
        delta_n_raw,
        delta_n_rad_s: f64::from(delta_n_raw) * P2_M43 * core::f64::consts::PI,
        m0_raw,
        m0_rad: f64::from(m0_raw) * P2_M31 * core::f64::consts::PI,
        cuc_raw,
        cuc_rad: f64::from(cuc_raw) * P2_M31,
        eccentricity_raw,
        eccentricity: f64::from(eccentricity_raw) * P2_M33,
        cus_raw,
        cus_rad: f64::from(cus_raw) * P2_M31,
        sqrt_a_raw,
        sqrt_a_sqrt_m: f64::from(sqrt_a_raw) * P2_M19,
        toe_raw,
        toe_s: f64::from(toe_raw) * BDS_SECONDS_SCALE,
        cic_raw,
        cic_rad: f64::from(cic_raw) * P2_M31,
        omega0_raw,
        omega0_rad: f64::from(omega0_raw) * P2_M31 * core::f64::consts::PI,
        cis_raw,
        cis_rad: f64::from(cis_raw) * P2_M31,
        i0_raw,
        i0_rad: f64::from(i0_raw) * P2_M31 * core::f64::consts::PI,
        crc_raw,
        crc_m: f64::from(crc_raw) * P2_M6,
        omega_raw,
        omega_rad: f64::from(omega_raw) * P2_M31 * core::f64::consts::PI,
        omega_dot_raw,
        omega_dot_rad_s: f64::from(omega_dot_raw) * P2_M43 * core::f64::consts::PI,
        tgd1_raw,
        tgd1_s: f64::from(tgd1_raw) * BDS_TGD_SCALE,
        tgd2_raw,
        tgd2_s: f64::from(tgd2_raw) * BDS_TGD_SCALE,
        sv_health,
    })
}

fn decode_qzss_ephemeris<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<QzssEphemeris<'a>, Error> {
    let mut reader = FieldReader::new(payload);
    reader.require_len(LEN_1044)?;
    let _message_type = reader.u16(12)?;
    let satellite_id = reader.u8(4)?;
    let toc_raw = reader.u16(16)?;
    let af2_raw = reader.i8(8)?;
    let af1_raw = reader.i16(16)?;
    let af0_raw = reader.i32(22)?;
    let iode = reader.u8(8)?;
    let crs_raw = reader.i16(16)?;
    let delta_n_raw = reader.i16(16)?;
    let m0_raw = reader.i32(32)?;
    let cuc_raw = reader.i16(16)?;
    let eccentricity_raw = reader.u32(32)?;
    let cus_raw = reader.i16(16)?;
    let sqrt_a_raw = reader.u32(32)?;
    let toe_raw = reader.u16(16)?;
    let cic_raw = reader.i16(16)?;
    let omega0_raw = reader.i32(32)?;
    let cis_raw = reader.i16(16)?;
    let i0_raw = reader.i32(32)?;
    let crc_raw = reader.i16(16)?;
    let omega_raw = reader.i32(32)?;
    let omega_dot_raw = reader.i32(24)?;
    let idot_raw = reader.i32(14)?;
    let code_on_l2 = reader.u8(2)?;
    let week_number = reader.u16(10)?;
    let ura = reader.u8(4)?;
    let sv_health = reader.u8(6)?;
    let tgd_raw = reader.i8(8)?;
    let iodc = reader.u16(10)?;
    let fit_interval = reader.u64(1)? != 0;
    Ok(QzssEphemeris {
        raw,
        message_type: 1044,
        satellite_id,
        prn: u16::from(satellite_id).saturating_add(192),
        toc_raw,
        toc_s: f64::from(toc_raw) * GPS_SECONDS_SCALE,
        af2_raw,
        af2_s_s2: f64::from(af2_raw) * P2_M55,
        af1_raw,
        af1_s_s: f64::from(af1_raw) * P2_M43,
        af0_raw,
        af0_s: f64::from(af0_raw) * P2_M31,
        iode,
        crs_raw,
        crs_m: f64::from(crs_raw) * P2_M5,
        delta_n_raw,
        delta_n_rad_s: f64::from(delta_n_raw) * P2_M43 * core::f64::consts::PI,
        m0_raw,
        m0_rad: f64::from(m0_raw) * P2_M31 * core::f64::consts::PI,
        cuc_raw,
        cuc_rad: f64::from(cuc_raw) * P2_M29,
        eccentricity_raw,
        eccentricity: f64::from(eccentricity_raw) * P2_M33,
        cus_raw,
        cus_rad: f64::from(cus_raw) * P2_M29,
        sqrt_a_raw,
        sqrt_a_sqrt_m: f64::from(sqrt_a_raw) * P2_M19,
        toe_raw,
        toe_s: f64::from(toe_raw) * GPS_SECONDS_SCALE,
        cic_raw,
        cic_rad: f64::from(cic_raw) * P2_M29,
        omega0_raw,
        omega0_rad: f64::from(omega0_raw) * P2_M31 * core::f64::consts::PI,
        cis_raw,
        cis_rad: f64::from(cis_raw) * P2_M29,
        i0_raw,
        i0_rad: f64::from(i0_raw) * P2_M31 * core::f64::consts::PI,
        crc_raw,
        crc_m: f64::from(crc_raw) * P2_M5,
        omega_raw,
        omega_rad: f64::from(omega_raw) * P2_M31 * core::f64::consts::PI,
        omega_dot_raw,
        omega_dot_rad_s: f64::from(omega_dot_raw) * P2_M43 * core::f64::consts::PI,
        idot_raw,
        idot_rad_s: f64::from(idot_raw) * P2_M43 * core::f64::consts::PI,
        code_on_l2,
        week_number,
        ura,
        sv_health,
        tgd_raw,
        tgd_s: f64::from(tgd_raw) * P2_M31,
        iodc,
        fit_interval,
    })
}

/// Galileo ephemeris fields shared by 1045 (F/NAV) and 1046 (I/NAV).
struct GalileoCommon {
    satellite_id: u8,
    week_number: u16,
    iod_nav: u16,
    sisa: u8,
    idot_raw: i32,
    toc_raw: u16,
    af2_raw: i8,
    af1_raw: i32,
    af0_raw: i32,
    crs_raw: i16,
    delta_n_raw: i16,
    m0_raw: i32,
    cuc_raw: i16,
    eccentricity_raw: u32,
    cus_raw: i16,
    sqrt_a_raw: u32,
    toe_raw: u16,
    cic_raw: i16,
    omega0_raw: i32,
    cis_raw: i16,
    i0_raw: i32,
    crc_raw: i16,
    omega_raw: i32,
    omega_dot_raw: i32,
    bgd_e1_e5a_raw: i16,
}

fn read_galileo_common(reader: &mut FieldReader<'_>) -> Result<GalileoCommon, Error> {
    let _message_type = reader.u16(12)?;
    let satellite_id = reader.u8(6)?;
    let week_number = reader.u16(12)?;
    let iod_nav = reader.u16(10)?;
    let sisa = reader.u8(8)?;
    let idot_raw = reader.i32(14)?;
    let toc_raw = reader.u16(14)?;
    let af2_raw = reader.i8(6)?;
    let af1_raw = reader.i32(21)?;
    let af0_raw = reader.i32(31)?;
    let crs_raw = reader.i16(16)?;
    let delta_n_raw = reader.i16(16)?;
    let m0_raw = reader.i32(32)?;
    let cuc_raw = reader.i16(16)?;
    let eccentricity_raw = reader.u32(32)?;
    let cus_raw = reader.i16(16)?;
    let sqrt_a_raw = reader.u32(32)?;
    let toe_raw = reader.u16(14)?;
    let cic_raw = reader.i16(16)?;
    let omega0_raw = reader.i32(32)?;
    let cis_raw = reader.i16(16)?;
    let i0_raw = reader.i32(32)?;
    let crc_raw = reader.i16(16)?;
    let omega_raw = reader.i32(32)?;
    let omega_dot_raw = reader.i32(24)?;
    let bgd_e1_e5a_raw = reader.i16(10)?;
    Ok(GalileoCommon {
        satellite_id,
        week_number,
        iod_nav,
        sisa,
        idot_raw,
        toc_raw,
        af2_raw,
        af1_raw,
        af0_raw,
        crs_raw,
        delta_n_raw,
        m0_raw,
        cuc_raw,
        eccentricity_raw,
        cus_raw,
        sqrt_a_raw,
        toe_raw,
        cic_raw,
        omega0_raw,
        cis_raw,
        i0_raw,
        crc_raw,
        omega_raw,
        omega_dot_raw,
        bgd_e1_e5a_raw,
    })
}

fn decode_galileo_fnav_ephemeris<'a>(
    raw: &'a [u8],
    payload: &'a [u8],
) -> Result<GalileoFnavEphemeris<'a>, Error> {
    let mut reader = FieldReader::new(payload);
    reader.require_len(LEN_1045)?;
    let common = read_galileo_common(&mut reader)?;
    let e5a_signal_health = reader.u8(2)?;
    let e5a_data_validity = reader.u8(1)?;
    Ok(GalileoFnavEphemeris {
        raw,
        message_type: 1045,
        satellite_id: common.satellite_id,
        week_number: common.week_number,
        iod_nav: common.iod_nav,
        sisa: common.sisa,
        idot_raw: common.idot_raw,
        idot_rad_s: f64::from(common.idot_raw) * P2_M43 * core::f64::consts::PI,
        toc_raw: common.toc_raw,
        toc_s: f64::from(common.toc_raw) * GALILEO_SECONDS_SCALE,
        af2_raw: common.af2_raw,
        af2_s_s2: f64::from(common.af2_raw) * P2_M59,
        af1_raw: common.af1_raw,
        af1_s_s: f64::from(common.af1_raw) * P2_M46,
        af0_raw: common.af0_raw,
        af0_s: f64::from(common.af0_raw) * P2_M34,
        crs_raw: common.crs_raw,
        crs_m: f64::from(common.crs_raw) * P2_M5,
        delta_n_raw: common.delta_n_raw,
        delta_n_rad_s: f64::from(common.delta_n_raw) * P2_M43 * core::f64::consts::PI,
        m0_raw: common.m0_raw,
        m0_rad: f64::from(common.m0_raw) * P2_M31 * core::f64::consts::PI,
        cuc_raw: common.cuc_raw,
        cuc_rad: f64::from(common.cuc_raw) * P2_M29,
        eccentricity_raw: common.eccentricity_raw,
        eccentricity: f64::from(common.eccentricity_raw) * P2_M33,
        cus_raw: common.cus_raw,
        cus_rad: f64::from(common.cus_raw) * P2_M29,
        sqrt_a_raw: common.sqrt_a_raw,
        sqrt_a_sqrt_m: f64::from(common.sqrt_a_raw) * P2_M19,
        toe_raw: common.toe_raw,
        toe_s: f64::from(common.toe_raw) * GALILEO_SECONDS_SCALE,
        cic_raw: common.cic_raw,
        cic_rad: f64::from(common.cic_raw) * P2_M29,
        omega0_raw: common.omega0_raw,
        omega0_rad: f64::from(common.omega0_raw) * P2_M31 * core::f64::consts::PI,
        cis_raw: common.cis_raw,
        cis_rad: f64::from(common.cis_raw) * P2_M29,
        i0_raw: common.i0_raw,
        i0_rad: f64::from(common.i0_raw) * P2_M31 * core::f64::consts::PI,
        crc_raw: common.crc_raw,
        crc_m: f64::from(common.crc_raw) * P2_M5,
        omega_raw: common.omega_raw,
        omega_rad: f64::from(common.omega_raw) * P2_M31 * core::f64::consts::PI,
        omega_dot_raw: common.omega_dot_raw,
        omega_dot_rad_s: f64::from(common.omega_dot_raw) * P2_M43 * core::f64::consts::PI,
        bgd_e1_e5a_raw: common.bgd_e1_e5a_raw,
        bgd_e1_e5a_s: f64::from(common.bgd_e1_e5a_raw) * P2_M32,
        e5a_signal_health,
        e5a_data_validity,
    })
}

fn decode_galileo_inav_ephemeris<'a>(
    raw: &'a [u8],
    payload: &'a [u8],
) -> Result<GalileoInavEphemeris<'a>, Error> {
    let mut reader = FieldReader::new(payload);
    reader.require_len(LEN_1046)?;
    let common = read_galileo_common(&mut reader)?;
    let bgd_e5b_e1_raw = reader.i16(10)?;
    let e5b_signal_health = reader.u8(2)?;
    let e5b_data_validity = reader.u8(1)?;
    let e1b_signal_health = reader.u8(2)?;
    let e1b_data_validity = reader.u8(1)?;
    Ok(GalileoInavEphemeris {
        raw,
        message_type: 1046,
        satellite_id: common.satellite_id,
        week_number: common.week_number,
        iod_nav: common.iod_nav,
        sisa: common.sisa,
        idot_raw: common.idot_raw,
        idot_rad_s: f64::from(common.idot_raw) * P2_M43 * core::f64::consts::PI,
        toc_raw: common.toc_raw,
        toc_s: f64::from(common.toc_raw) * GALILEO_SECONDS_SCALE,
        af2_raw: common.af2_raw,
        af2_s_s2: f64::from(common.af2_raw) * P2_M59,
        af1_raw: common.af1_raw,
        af1_s_s: f64::from(common.af1_raw) * P2_M46,
        af0_raw: common.af0_raw,
        af0_s: f64::from(common.af0_raw) * P2_M34,
        crs_raw: common.crs_raw,
        crs_m: f64::from(common.crs_raw) * P2_M5,
        delta_n_raw: common.delta_n_raw,
        delta_n_rad_s: f64::from(common.delta_n_raw) * P2_M43 * core::f64::consts::PI,
        m0_raw: common.m0_raw,
        m0_rad: f64::from(common.m0_raw) * P2_M31 * core::f64::consts::PI,
        cuc_raw: common.cuc_raw,
        cuc_rad: f64::from(common.cuc_raw) * P2_M29,
        eccentricity_raw: common.eccentricity_raw,
        eccentricity: f64::from(common.eccentricity_raw) * P2_M33,
        cus_raw: common.cus_raw,
        cus_rad: f64::from(common.cus_raw) * P2_M29,
        sqrt_a_raw: common.sqrt_a_raw,
        sqrt_a_sqrt_m: f64::from(common.sqrt_a_raw) * P2_M19,
        toe_raw: common.toe_raw,
        toe_s: f64::from(common.toe_raw) * GALILEO_SECONDS_SCALE,
        cic_raw: common.cic_raw,
        cic_rad: f64::from(common.cic_raw) * P2_M29,
        omega0_raw: common.omega0_raw,
        omega0_rad: f64::from(common.omega0_raw) * P2_M31 * core::f64::consts::PI,
        cis_raw: common.cis_raw,
        cis_rad: f64::from(common.cis_raw) * P2_M29,
        i0_raw: common.i0_raw,
        i0_rad: f64::from(common.i0_raw) * P2_M31 * core::f64::consts::PI,
        crc_raw: common.crc_raw,
        crc_m: f64::from(common.crc_raw) * P2_M5,
        omega_raw: common.omega_raw,
        omega_rad: f64::from(common.omega_raw) * P2_M31 * core::f64::consts::PI,
        omega_dot_raw: common.omega_dot_raw,
        omega_dot_rad_s: f64::from(common.omega_dot_raw) * P2_M43 * core::f64::consts::PI,
        bgd_e1_e5a_raw: common.bgd_e1_e5a_raw,
        bgd_e1_e5a_s: f64::from(common.bgd_e1_e5a_raw) * P2_M32,
        bgd_e5b_e1_raw,
        bgd_e5b_e1_s: f64::from(bgd_e5b_e1_raw) * P2_M32,
        e5b_signal_health,
        e5b_data_validity,
        e1b_signal_health,
        e1b_data_validity,
    })
}

fn decode_msm<'a>(
    raw: &'a [u8],
    payload: &'a [u8],
    message_type: u16,
) -> Result<MsmMessage<'a>, Error> {
    let Some((constellation, msm_type)) = msm_kind(message_type) else {
        return Err(Error::MalformedFrame {
            protocol: Protocol::Rtcm,
            offset: 0,
        });
    };
    if payload.len() < MSM_MIN_PAYLOAD_BYTES {
        return Err(length_mismatch(MSM_MIN_PAYLOAD_BYTES, payload.len()));
    }
    let mut reader = FieldReader::new(payload);
    let _message_type = reader.u16(12)?;
    let reference_station_id = reader.u16(12)?;
    let epoch_time_raw = reader.u32(30)?;
    let epoch_time_ms = if constellation == RtcmConstellation::Glonass {
        let day = epoch_time_raw >> 27;
        let ms_of_day = epoch_time_raw & 0x07FF_FFFF;
        u64::from(day)
            .saturating_mul(86_400_000)
            .saturating_add(u64::from(ms_of_day))
    } else {
        u64::from(epoch_time_raw)
    };
    let multiple_message = reader.u64(1)? != 0;
    let issue_of_data_station = reader.u8(3)?;
    let _reserved = reader.u64(7)?;
    let clock_steering_indicator = reader.u8(2)?;
    let external_clock_indicator = reader.u8(2)?;
    let divergence_free_smoothing = reader.u64(1)? != 0;
    let smoothing_interval = reader.u8(3)?;
    let satellite_mask = reader.u64(64)?;
    let signal_mask = reader.u32(32)?;
    let satellite_count = usize::try_from(satellite_mask.count_ones()).unwrap_or(usize::MAX);
    let signal_count = usize::try_from(signal_mask.count_ones()).unwrap_or(usize::MAX);
    let cell_bits = satellite_count.saturating_mul(signal_count);
    if cell_bits > MSM_MAX_CELL_BITS {
        return Err(Error::MalformedFrame {
            protocol: Protocol::Rtcm,
            offset: MSM_CELL_MASK_OFFSET,
        });
    }
    // The masks end at bit 169; the cell mask adds one bit per satellite and
    // signal pair. Reject a payload that cannot even hold them before reading.
    let mask_bits = MSM_HEADER_BITS.saturating_add(cell_bits);
    let mask_bytes = mask_bits.saturating_add(7).checked_div(8).unwrap_or(0);
    if payload.len() < mask_bytes {
        return Err(length_mismatch(mask_bytes, payload.len()));
    }
    let mut cell_mask = 0u64;
    for _ in 0..cell_bits {
        cell_mask = (cell_mask << 1) | reader.u64(1)?;
    }
    let cell_count = usize::try_from(cell_mask.count_ones()).unwrap_or(usize::MAX);
    let expected_bits = MSM_HEADER_BITS
        .checked_add(cell_bits)
        .and_then(|value| {
            value.checked_add(satellite_bits_per(msm_type).checked_mul(satellite_count)?)
        })
        .and_then(|value| value.checked_add(cell_bits_per(msm_type).checked_mul(cell_count)?))
        .ok_or_else(|| length_mismatch(MSM_MIN_PAYLOAD_BYTES, payload.len()))?;
    let expected_bytes = expected_bits.saturating_add(7).checked_div(8).unwrap_or(0);
    reader.require_len(expected_bytes)?;
    Ok(MsmMessage {
        raw,
        message_type,
        constellation,
        msm_type,
        reference_station_id,
        epoch_time_raw,
        epoch_time_ms,
        multiple_message,
        issue_of_data_station,
        clock_steering_indicator,
        external_clock_indicator,
        divergence_free_smoothing,
        smoothing_interval,
        satellite_mask,
        signal_mask,
        cell_mask,
    })
}
