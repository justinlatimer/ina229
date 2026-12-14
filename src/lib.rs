//! This is a platform agnostic Rust driver for the [`INA229`] and [`INA239`] SPI output
//! current/voltage/power monitors with alerts, using the [`embedded-hal`] traits.
//!
//! [`INA229`] and [`INA239`] use blocking SPI. Enabling the `async` Cargo feature additionally
//! provides `INA229Async` and `INA239Async`, which use `embedded-hal-async` SPI.
//!
//! [`INA229`]: https://www.ti.com/product/INA229
//! [`INA239`]: https://www.ti.com/product/INA239
//! [`embedded-hal`]: https://github.com/rust-embedded/embedded-hal
//!
//! This driver allows you to:
//! - Calibrate the device. See [`calibrate()`].
//! - Read the shunt voltage. See [`shunt_voltage_nanovolts()`].
//! - Read the bus voltage. See [`bus_voltage_microvolts()`].
//! - Read the current. See [`current_amps()`].
//! - Read the power. See [`power_watts()`].
//! - Read the die temperature. See [`temperature_millidegrees_celsius()`].
//! - Configure the ALERT pin and read the alert status. See [`set_alert_configuration()`].
//! - Set alert thresholds for shunt voltage, bus voltage, temperature and power:
//!   - Shunt overvoltage: [`set_shunt_overvoltage_threshold_microvolts()`]
//!   - Shunt undervoltage: [`set_shunt_undervoltage_threshold_microvolts()`]
//!   - Bus overvoltage: [`set_bus_overvoltage_threshold_millivolts()`]
//!   - Bus undervoltage: [`set_bus_undervoltage_threshold_millivolts()`]
//!   - Temperature over-limit: [`set_temperature_overlimit_threshold_millidegrees_celsius()`]
//!   - Power over-limit: [`set_power_overlimit_threshold_watts()`]
//! - Read the manufacturer and device ID. See [`manufacturer_id()`].
//!
//! [`calibrate()`]: INA::calibrate
//! [`shunt_voltage_nanovolts()`]: INA::shunt_voltage_nanovolts
//! [`bus_voltage_microvolts()`]: INA::bus_voltage_microvolts
//! [`current_amps()`]: INA::current_amps
//! [`power_watts()`]: INA::power_watts
//! [`temperature_millidegrees_celsius()`]: INA::temperature_millidegrees_celsius
//! [`set_alert_configuration()`]: INA::set_alert_configuration
//! [`set_shunt_overvoltage_threshold_microvolts()`]: INA::set_shunt_overvoltage_threshold_microvolts
//! [`set_shunt_undervoltage_threshold_microvolts()`]: INA::set_shunt_undervoltage_threshold_microvolts
//! [`set_bus_overvoltage_threshold_millivolts()`]: INA::set_bus_overvoltage_threshold_millivolts
//! [`set_bus_undervoltage_threshold_millivolts()`]: INA::set_bus_undervoltage_threshold_millivolts
//! [`set_temperature_overlimit_threshold_millidegrees_celsius()`]: INA::set_temperature_overlimit_threshold_millidegrees_celsius
//! [`set_power_overlimit_threshold_watts()`]: INA::set_power_overlimit_threshold_watts
//! [`manufacturer_id()`]: INA::manufacturer_id
//!
//! ## The devices
//!
//! The INA229 (20-bit delta-sigma ADC) and INA239 (16-bit delta-sigma ADC) are ultra-precise
//! digital power monitors specifically designed for current-sensing applications. Both devices
//! can measure a full-scale differential input of ±163.84 mV or ±40.96 mV across a resistive
//! shunt sense element with common-mode voltage support from –0.3 V to +85 V.
//!
//! Datasheets:
//! - [INA229](https://www.ti.com/lit/gpn/ina229)
//! - [INA239](https://www.ti.com/lit/gpn/ina239)

#![warn(unsafe_code, missing_docs)]
#![no_std]

#[macro_use]
mod registers;
mod blocking;
mod ina;

#[cfg(feature = "async")]
mod asynchronous;

pub mod ina229;
pub mod ina239;

pub use blocking::INA;
pub use ina::{Configuration, DiagAlert, Error, InaVariant, MODE};
pub use ina229::{Ina229Registers, Ina229Variant, INA229};
pub use ina239::{Ina239Registers, Ina239Variant, INA239};
pub use registers::InaRegisters;

#[cfg(feature = "async")]
pub use asynchronous::INAAsync;
#[cfg(feature = "async")]
pub use ina229::INA229Async;
#[cfg(feature = "async")]
pub use ina239::INA239Async;
