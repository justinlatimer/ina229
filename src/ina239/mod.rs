//! The INA239 driver and variant definitions.

#[allow(clippy::module_inception)]
mod ina239;
mod registers;

pub use crate::blocking::INA;
pub use crate::ina::{Configuration, DiagAlert, Error, InaVariant, MODE};
pub use crate::registers::InaRegisters;
pub use ina239::{Ina239Variant, INA239};
pub use registers::Ina239Registers;

#[cfg(feature = "async")]
pub use crate::asynchronous::INAAsync;
#[cfg(feature = "async")]
pub use ina239::INA239Async;
