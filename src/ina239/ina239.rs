use super::registers::Ina239Registers;
use crate::blocking::INA;
use crate::ina::InaVariant;

#[cfg(feature = "async")]
use crate::asynchronous::INAAsync;

/// Variant marker for the INA239.
pub struct Ina239Variant;

impl InaVariant for Ina239Variant {
    // Conversion constants
    const BUS_VOLTAGE_UV_PER_LSB: f64 = 3125.0; // From Datasheet (Tab. 8-1)
    const SHUNT_VOLTAGE_NV_PER_LSB_MODE_0: f64 = 5000.0; // From Datasheet (Tab. 8-1)
    const SHUNT_VOLTAGE_NV_PER_LSB_MODE_1: f64 = 1250.0; // From Datasheet (Tab. 8-1)
    const TEMPERATURE_MC_PER_LSB: f64 = 125.0; // From Datasheet (Tab. 8-1)
    const POWER_SCALING_FACTOR: f64 = 0.2; // From Datasheet (Eq. 4)

    // Alert threshold conversion constants
    const TEMPERATURE_THRESHOLD_MC_PER_LSB: f64 = 125.0; // From Datasheet (Tab. 7-18), same as TEMPERATURE_MC_PER_LSB

    // Calibration constants
    const DENOMINATOR: f64 = (1 << 15) as f64; // From Datasheet (Eq. 2), 2^15
    const INTERNAL_SCALING: f64 = 819200000.0; // From Datasheet (Eq. 1), 819.2 * 10^6
}

/// Blocking INA239 voltage/current/power monitor.
pub type INA239<SPI> = INA<Ina239Variant, Ina239Registers, SPI>;

/// Asynchronous INA239 voltage/current/power monitor.
#[cfg(feature = "async")]
pub type INA239Async<SPI> = INAAsync<Ina239Variant, Ina239Registers, SPI>;
