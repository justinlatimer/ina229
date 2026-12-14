# ina229

[![Build](https://img.shields.io/github/actions/workflow/status/justinlatimer/ina229/ci.yml?branch=master)](https://github.com/justinlatimer/ina229/actions/workflows/ci.yml)
[![Crates.io](https://img.shields.io/crates/v/ina229)](https://crates.io/crates/ina229)
[![docs.rs](https://img.shields.io/docsrs/ina229)](https://docs.rs/ina229)

Rust `embedded-hal` driver for the Texas Instruments INA229 (20-bit) and INA239 (16-bit).

## Features

- Blocking SPI drivers (`INA229`, `INA239`) using `embedded_hal::spi::SpiDevice`.
- Optional async drivers (`INA229Async`, `INA239Async`) using `embedded_hal_async::spi::SpiDevice`.
- Bus voltage, shunt voltage, current, power, and die temperature measurements.
- Shunt calibration with range validation.
- ALERT configuration, diagnostic status, and threshold alerts for shunt voltage,
  bus voltage, temperature, and power.

## Blocking and async SPI

The default API uses `embedded_hal::spi::SpiDevice` and provides blocking
methods for both `INA229` and `INA239`:

```rust,ignore
let mut monitor = ina229::INA229::new(spi);
let voltage = monitor.bus_voltage_microvolts()?;

let mut monitor_239 = ina229::INA239::new(spi_239);
let voltage_239 = monitor_239.bus_voltage_microvolts()?;
```

Enable the `async` feature to additionally provide `INA229Async` and `INA239Async`,
which use `embedded_hal_async::spi::SpiDevice`:

```toml
[dependencies]
ina229 = { version = "1.0", features = ["async"] }
```

```rust,ignore
let mut monitor = ina229::INA229Async::new(spi);
let voltage = monitor.bus_voltage_microvolts().await?;

let mut monitor_239 = ina229::INA239Async::new(spi_239);
let voltage_239 = monitor_239.bus_voltage_microvolts().await?;
```

The blocking drivers remain available when the `async` feature is enabled, so blocking
and async instances can be used together in the same build.

## Changelog

See [CHANGELOG.md](CHANGELOG.md).

## License

ina229 is distributed under the terms of both the MIT license and the
Apache License (Version 2.0).

See [LICENSE-APACHE](LICENSE-APACHE) and [LICENSE-MIT](LICENSE-MIT) for details.
