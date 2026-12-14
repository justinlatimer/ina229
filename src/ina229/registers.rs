use crate::registers::{decode_i16, decode_i20, decode_u20, encode_i16, InaRegisters};

/// Register layout marker for the INA229.
pub struct Ina229Registers;

impl InaRegisters for Ina229Registers {
    type ShuntVoltageRegister = ShuntVoltageRegister;
    type BusVoltageRegister = BusVoltageRegister;
    type DieTemperatureRegister = DieTemperatureRegister;
    type CurrentRegister = CurrentRegister;
    type TemperatureOverLimitRegister = TemperatureOverLimitRegister;
}

// VSHUNT
readable_register!(ShuntVoltageRegister, 0x04, 4, i32, decode_i20);
// VBUS
readable_register!(BusVoltageRegister, 0x05, 4, u32, decode_u20);
// DIETEMP
readable_register!(DieTemperatureRegister, 0x06, 3, i16, decode_i16);
// CURRENT
readable_register!(CurrentRegister, 0x07, 4, i32, decode_i20);
// TEMP_LIMIT
read_write_register!(
    TemperatureOverLimitRegister,
    0x10,
    3,
    i16,
    decode_i16,
    encode_i16
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::registers::ReadableRegister;

    #[test]
    fn ina229_register_values_are_decoded() {
        assert_eq!(BusVoltageRegister::decode(&[0xFF, 0xFF, 0xF0]), 0xFFFFF);
        assert_eq!(ShuntVoltageRegister::decode(&[0x00, 0x00, 0x00]), 0);
        assert_eq!(ShuntVoltageRegister::decode(&[0xFF, 0xFF, 0xF0]), -1);
        assert_eq!(
            ShuntVoltageRegister::decode(&[0x80, 0x00, 0x00]),
            -(1 << 19)
        );
        assert_eq!(
            ShuntVoltageRegister::decode(&[0x7F, 0xFF, 0xF0]),
            (1 << 19) - 1
        );
        assert_eq!(DieTemperatureRegister::decode(&[0x0C, 0x80]), 3200);
        assert_eq!(TemperatureOverLimitRegister::decode(&[0x0C, 0x80]), 3200);
    }
}
