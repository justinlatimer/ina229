use crate::registers::{
    decode_i12, decode_i16_as_i32, decode_u16_as_u32, encode_i12, InaRegisters,
};

/// Register layout marker for the INA239.
pub struct Ina239Registers;

impl InaRegisters for Ina239Registers {
    type ShuntVoltageRegister = ShuntVoltageRegister;
    type BusVoltageRegister = BusVoltageRegister;
    type DieTemperatureRegister = DieTemperatureRegister;
    type CurrentRegister = CurrentRegister;
    type TemperatureOverLimitRegister = TemperatureOverLimitRegister;

    // Register minimum/maximum raw values
    const TEMP_LIMIT_MIN_RAW: i16 = -2048; // From Datasheet (Tab. 7-18), bits 3-0 reserved
    const TEMP_LIMIT_MAX_RAW: i16 = 2047; // From Datasheet (Tab. 7-18), bits 3-0 reserved
}

// VSHUNT
readable_register!(ShuntVoltageRegister, 0x04, 3, i32, decode_i16_as_i32);
// VBUS
readable_register!(BusVoltageRegister, 0x05, 3, u32, decode_u16_as_u32);
// DIETEMP
readable_register!(DieTemperatureRegister, 0x06, 3, i16, decode_i12);
// CURRENT
readable_register!(CurrentRegister, 0x07, 3, i32, decode_i16_as_i32);
// TEMP_LIMIT
read_write_register!(
    TemperatureOverLimitRegister,
    0x10,
    3,
    i16,
    decode_i12,
    encode_i12
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::registers::{ReadableRegister, WritableRegister};

    #[test]
    fn ina239_register_values_are_decoded_and_encoded() {
        assert_eq!(BusVoltageRegister::decode(&[0x3C, 0x00]), 15360);
        assert_eq!(BusVoltageRegister::decode(&[0xFF, 0xFF]), 0xFFFF);
        assert_eq!(ShuntVoltageRegister::decode(&[0x00, 0x00]), 0);
        assert_eq!(ShuntVoltageRegister::decode(&[0x4B, 0xF0]), 19440);
        assert_eq!(ShuntVoltageRegister::decode(&[0xB4, 0x10]), -19440);
        assert_eq!(ShuntVoltageRegister::decode(&[0xFF, 0xFF]), -1);
        assert_eq!(ShuntVoltageRegister::decode(&[0x80, 0x00]), -(1 << 15));
        assert_eq!(ShuntVoltageRegister::decode(&[0x7F, 0xFF]), (1 << 15) - 1);
        assert_eq!(CurrentRegister::decode(&[0x4C, 0xCC]), 19660);

        assert_eq!(DieTemperatureRegister::decode(&[0x0C, 0x80]), 200);
        assert_eq!(DieTemperatureRegister::decode(&[0xFF, 0xF0]), -1);
        assert_eq!(DieTemperatureRegister::decode(&[0x80, 0x00]), -2048);
        assert_eq!(DieTemperatureRegister::decode(&[0x7F, 0xF0]), 2047);

        let mut encoded = [0u8; 2];
        TemperatureOverLimitRegister::encode(200, &mut encoded);
        assert_eq!(encoded, [0x0C, 0x80]);
        assert_eq!(TemperatureOverLimitRegister::decode(&encoded), 200);

        TemperatureOverLimitRegister::encode(-1, &mut encoded);
        assert_eq!(encoded, [0xFF, 0xF0]);
        assert_eq!(TemperatureOverLimitRegister::decode(&encoded), -1);

        TemperatureOverLimitRegister::encode(-2048, &mut encoded);
        assert_eq!(encoded, [0x80, 0x00]);
        assert_eq!(TemperatureOverLimitRegister::decode(&encoded), -2048);

        TemperatureOverLimitRegister::encode(2047, &mut encoded);
        assert_eq!(encoded, [0x7F, 0xF0]);
        assert_eq!(TemperatureOverLimitRegister::decode(&encoded), 2047);
    }
}
