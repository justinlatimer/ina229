//! The INA229 driver and variant definitions.

#[allow(clippy::module_inception)]
mod ina229;
mod registers;

pub use crate::blocking::INA;
pub use crate::ina::{Configuration, DiagAlert, Error, InaVariant, MODE};
pub use crate::registers::InaRegisters;
pub use ina229::{Ina229Variant, INA229};
pub use registers::Ina229Registers;

#[cfg(feature = "async")]
pub use crate::asynchronous::INAAsync;
#[cfg(feature = "async")]
pub use ina229::INA229Async;
