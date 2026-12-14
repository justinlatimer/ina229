use byteorder::{BigEndian, ByteOrder};

pub const MAX_FRAME_LEN: usize = 4;

pub trait ReadableRegister {
    type Value;

    const ADDRESS: u8;
    const FRAME_LEN: usize;

    fn decode(data: &[u8]) -> Self::Value;
}

pub trait WritableRegister: ReadableRegister {
    fn encode(value: Self::Value, data: &mut [u8]);
}

/// Marker trait for device-specific register layouts.
#[allow(private_bounds, missing_docs)]
pub trait InaRegisters {
    #[doc(hidden)]
    type ShuntVoltageRegister: ReadableRegister<Value = i32>;
    #[doc(hidden)]
    type BusVoltageRegister: ReadableRegister<Value = u32>;
    #[doc(hidden)]
    type DieTemperatureRegister: ReadableRegister<Value = i16>;
    #[doc(hidden)]
    type CurrentRegister: ReadableRegister<Value = i32>;
    #[doc(hidden)]
    type TemperatureOverLimitRegister: WritableRegister<Value = i16>;

    // Register minimum/maximum raw values
    #[doc(hidden)]
    const TEMP_LIMIT_MIN_RAW: i16 = i16::MIN; // From Datasheet (INA229 Tab. 7-21), 16-bit two's complement
    #[doc(hidden)]
    const TEMP_LIMIT_MAX_RAW: i16 = i16::MAX; // From Datasheet (INA229 Tab. 7-21), 16-bit two's complement
}

pub fn read_register_buffer<Register: ReadableRegister>() -> [u8; MAX_FRAME_LEN] {
    let mut buffer = [0; MAX_FRAME_LEN];
    buffer[0] = (Register::ADDRESS << 2) | 1;
    buffer
}

pub fn write_register_buffer<Register: WritableRegister>(
    value: Register::Value,
) -> [u8; MAX_FRAME_LEN] {
    let mut buffer = [0; MAX_FRAME_LEN];
    buffer[0] = Register::ADDRESS << 2;
    Register::encode(value, &mut buffer[1..Register::FRAME_LEN]);
    buffer
}

pub fn decode_u16(data: &[u8]) -> u16 {
    BigEndian::read_u16(data)
}

pub fn encode_u16(value: u16, data: &mut [u8]) {
    BigEndian::write_u16(data, value);
}

pub fn decode_i16(data: &[u8]) -> i16 {
    BigEndian::read_i16(data)
}

pub fn encode_i16(value: i16, data: &mut [u8]) {
    BigEndian::write_i16(data, value);
}

pub fn decode_u24(data: &[u8]) -> u32 {
    BigEndian::read_u24(data)
}

pub fn decode_u20(data: &[u8]) -> u32 {
    decode_u24(data) >> 4
}

pub fn decode_i20(data: &[u8]) -> i32 {
    BigEndian::read_i24(data) >> 4
}

pub fn decode_i16_as_i32(data: &[u8]) -> i32 {
    i32::from(decode_i16(data))
}

pub fn decode_u16_as_u32(data: &[u8]) -> u32 {
    u32::from(decode_u16(data))
}

pub fn decode_i12(data: &[u8]) -> i16 {
    BigEndian::read_i16(data) >> 4
}

pub fn encode_i12(value: i16, data: &mut [u8]) {
    BigEndian::write_u16(data, (value as u16) << 4);
}

macro_rules! readable_register {
    ($name:ident, $address:expr, $frame_len:expr, $value:ty, $decode:path) => {
        pub enum $name {}

        impl $crate::registers::ReadableRegister for $name {
            type Value = $value;

            const ADDRESS: u8 = $address;
            const FRAME_LEN: usize = $frame_len;

            fn decode(data: &[u8]) -> Self::Value {
                $decode(data)
            }
        }
    };
}

macro_rules! read_write_register {
    (
        $name:ident,
        $address:expr,
        $frame_len:expr,
        $value:ty,
        $decode:path,
        $encode:path
    ) => {
        readable_register!($name, $address, $frame_len, $value, $decode);

        impl $crate::registers::WritableRegister for $name {
            fn encode(value: Self::Value, data: &mut [u8]) {
                $encode(value, data);
            }
        }
    };
}

// CONFIG
read_write_register!(ConfigurationRegister, 0x00, 3, u16, decode_u16, encode_u16);
// SHUNT_CAL
read_write_register!(
    ShuntCalibrationRegister,
    0x02,
    3,
    u16,
    decode_u16,
    encode_u16
);
// POWER
readable_register!(PowerRegister, 0x08, 4, u32, decode_u24);
// DIAG_ALRT
read_write_register!(DiagAlertRegister, 0x0B, 3, u16, decode_u16, encode_u16);
// SOVL
read_write_register!(
    ShuntOverVoltageRegister,
    0x0C,
    3,
    i16,
    decode_i16,
    encode_i16
);
// SUVL
read_write_register!(
    ShuntUnderVoltageRegister,
    0x0D,
    3,
    i16,
    decode_i16,
    encode_i16
);
// BOVL
read_write_register!(BusOverVoltageRegister, 0x0E, 3, u16, decode_u16, encode_u16);
// BUVL
read_write_register!(
    BusUnderVoltageRegister,
    0x0F,
    3,
    u16,
    decode_u16,
    encode_u16
);
// PWR_LIMIT
read_write_register!(PowerOverLimitRegister, 0x11, 3, u16, decode_u16, encode_u16);
// MANUFACTURER_ID
readable_register!(ManufacturerIdRegister, 0x3E, 3, u16, decode_u16);
// DEVICE_ID
readable_register!(DeviceIdRegister, 0x3F, 3, u16, decode_u16);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shared_register_values_are_decoded() {
        assert_eq!(ConfigurationRegister::decode(&[0x12, 0x34]), 0x1234);
        assert_eq!(ShuntOverVoltageRegister::decode(&[0xFF, 0xFE]), -2);
        assert_eq!(PowerRegister::decode(&[0x12, 0x34, 0x56]), 0x123456);
    }
}
