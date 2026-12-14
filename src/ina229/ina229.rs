use super::registers::Ina229Registers;
use crate::blocking::INA;
use crate::ina::InaVariant;

#[cfg(feature = "async")]
use crate::asynchronous::INAAsync;

/// Variant marker for the INA229.
pub struct Ina229Variant;

impl InaVariant for Ina229Variant {
    // Conversion constants
    const BUS_VOLTAGE_UV_PER_LSB: f64 = 195.3125; // From Datasheet (Tab. 8-1)
    const SHUNT_VOLTAGE_NV_PER_LSB_MODE_0: f64 = 312.5; // From Datasheet (Tab. 8-1)
    const SHUNT_VOLTAGE_NV_PER_LSB_MODE_1: f64 = 78.125; // From Datasheet (Tab. 8-1)
    const TEMPERATURE_MC_PER_LSB: f64 = 7.8125; // From Datasheet (Tab. 8-1)
    const POWER_SCALING_FACTOR: f64 = 3.2; // From Datasheet (Eq. 5)

    // Alert threshold conversion constants
    const TEMPERATURE_THRESHOLD_MC_PER_LSB: f64 = 7.8125; // From Datasheet (Tab. 7-21), same as TEMPERATURE_MC_PER_LSB

    // Calibration constants
    const DENOMINATOR: f64 = (1 << 19) as f64; // From Datasheet (Eq. 3), 2^19
    const INTERNAL_SCALING: f64 = 13107200000.0; // From Datasheet (Eq. 2), 13107.2 * 10^6
}

/// Blocking INA229 voltage/current/power monitor.
pub type INA229<SPI> = INA<Ina229Variant, Ina229Registers, SPI>;

/// Asynchronous INA229 voltage/current/power monitor.
#[cfg(feature = "async")]
pub type INA229Async<SPI> = INAAsync<Ina229Variant, Ina229Registers, SPI>;
