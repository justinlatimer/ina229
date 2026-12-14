macro_rules! ina239_cases {
    () => {
        #[test]
        fn read_bus_voltage_microvolts_works() {
            // INA239 Table 8-4: VBUS is 16-bit (3-byte SPI frame), 15360 * 3.125 mV = 48 V.
            let spi_expectations = [
                SPITransaction::transaction_start(),
                SPITransaction::transfer_in_place(vec![0x15, 0x00, 0x00], vec![0x00, 0x3C, 0x00]),
                SPITransaction::transaction_end(),
            ];
            let spi = SPIMock::new(&spi_expectations);
            let mut ina239 = Driver::new(spi);

            let reading = invoke!(ina239.bus_voltage_microvolts()).expect("reading to be returned");

            let mut spi = ina239.release();
            assert_eq!(reading, 48000000.0);
            spi.done();
        }

        #[test]
        fn read_shunt_voltage_nanovolts_adcmode_0_works() {
            // INA239 Table 8-4: VSHUNT is 16-bit (3-byte SPI frame), 19440 * 5 uV = 97.2 mV.
            let spi_expectations = [
                SPITransaction::transaction_start(),
                SPITransaction::write_vec(vec![0x00, 0x00, 0x00]),
                SPITransaction::transaction_end(),
                SPITransaction::transaction_start(),
                SPITransaction::transfer_in_place(vec![0x11, 0x00, 0x00], vec![0x00, 0x4B, 0xF0]),
                SPITransaction::transaction_end(),
            ];
            let spi = SPIMock::new(&spi_expectations);
            let mut ina239 = Driver::new(spi);
            invoke!(ina239.set_configuration(Configuration::empty())).expect("config to be set");

            let reading =
                invoke!(ina239.shunt_voltage_nanovolts()).expect("reading to be returned");

            let mut spi = ina239.release();
            assert_eq!(reading, 97200000.0);
            spi.done();
        }

        #[test]
        fn read_shunt_voltage_nanovolts_adcmode_1_works() {
            // ADCRANGE = 1: 19440 * 1.25 uV = 24.3 mV.
            let spi_expectations = [
                SPITransaction::transaction_start(),
                SPITransaction::write_vec(vec![0x00, 0x00, 0x10]),
                SPITransaction::transaction_end(),
                SPITransaction::transaction_start(),
                SPITransaction::transfer_in_place(vec![0x11, 0x00, 0x00], vec![0x00, 0x4B, 0xF0]),
                SPITransaction::transaction_end(),
            ];
            let spi = SPIMock::new(&spi_expectations);
            let mut ina239 = Driver::new(spi);
            invoke!(ina239.set_configuration(Configuration::ADCRANGE)).expect("config to be set");

            let reading =
                invoke!(ina239.shunt_voltage_nanovolts()).expect("reading to be returned");

            let mut spi = ina239.release();
            assert_eq!(reading, 24300000.0);
            spi.done();
        }

        #[test]
        fn read_current_amps_works() {
            // INA239 Table 8-4: SHUNT_CAL = 4050 (0x0FD2), CURRENT = 19660 * (10 / 2^15) = ~5.99976 A.
            let spi_expectations = [
                SPITransaction::transaction_start(),
                SPITransaction::write_vec(vec![0x00, 0x00, 0x00]),
                SPITransaction::transaction_end(),
                SPITransaction::transaction_start(),
                SPITransaction::write_vec(vec![0x08, 0x0F, 0xD2]),
                SPITransaction::transaction_end(),
                SPITransaction::transaction_start(),
                SPITransaction::transfer_in_place(vec![0x1D, 0x00, 0x00], vec![0x00, 0x4C, 0xCC]),
                SPITransaction::transaction_end(),
            ];
            let spi = SPIMock::new(&spi_expectations);
            let mut ina239 = Driver::new(spi);
            invoke!(ina239.configure_and_calibrate(Configuration::empty(), 0.0162, 10.0))
                .expect("calibration to be set");

            let reading = invoke!(ina239.current_amps()).expect("reading to be returned");

            let mut spi = ina239.release();
            assert_relative_eq!(reading, 5.99975586, max_relative = 0.00001);
            spi.done();
        }

        #[test]
        fn read_power_watts_and_overlimit_threshold_work() {
            // INA239 Table 8-4: POWER = 4718604 * 0.2 * (10 / 2^15) = ~288.0 W; 100 W -> PWR_LIMIT = 6400 (0x1900).
            let spi_expectations = [
                SPITransaction::transaction_start(),
                SPITransaction::write_vec(vec![0x00, 0x00, 0x00]),
                SPITransaction::transaction_end(),
                SPITransaction::transaction_start(),
                SPITransaction::write_vec(vec![0x08, 0x0F, 0xD2]),
                SPITransaction::transaction_end(),
                SPITransaction::transaction_start(),
                SPITransaction::transfer_in_place(
                    vec![0x21, 0x00, 0x00, 0x00],
                    vec![0x00, 0x48, 0x00, 0x0C],
                ),
                SPITransaction::transaction_end(),
                SPITransaction::transaction_start(),
                SPITransaction::write_vec(vec![0x44, 0x19, 0x00]),
                SPITransaction::transaction_end(),
            ];
            let spi = SPIMock::new(&spi_expectations);
            let mut ina239 = Driver::new(spi);
            invoke!(ina239.configure_and_calibrate(Configuration::empty(), 0.0162, 10.0))
                .expect("calibration to be set");

            let watts = invoke!(ina239.power_watts()).expect("reading to be returned");
            invoke!(ina239.set_power_overlimit_threshold_watts(100.0))
                .expect("threshold to be written");

            let mut spi = ina239.release();
            assert_relative_eq!(watts, 288.0, max_relative = 0.00001);
            spi.done();
        }

        #[test]
        fn read_temperature_raw_and_millidegrees_celsius_work() {
            // INA239 Table 8-4: DIETEMP[15:4] = 200d (wire 0x0C80), 200 * 125 mC = 25000 mC.
            let spi_expectations = [
                SPITransaction::transaction_start(),
                SPITransaction::transfer_in_place(vec![0x19, 0x00, 0x00], vec![0x00, 0x0C, 0x80]),
                SPITransaction::transaction_end(),
                SPITransaction::transaction_start(),
                SPITransaction::transfer_in_place(vec![0x19, 0x00, 0x00], vec![0x00, 0x0C, 0x80]),
                SPITransaction::transaction_end(),
            ];
            let spi = SPIMock::new(&spi_expectations);
            let mut ina239 = Driver::new(spi);

            let raw = invoke!(ina239.temperature_raw()).expect("raw reading to be returned");
            let mc = invoke!(ina239.temperature_millidegrees_celsius())
                .expect("temperature to be returned");

            let mut spi = ina239.release();
            assert_eq!(raw, 200);
            assert_eq!(mc, 25000.0);
            spi.done();
        }

        #[test]
        fn temperature_overlimit_threshold_read_and_write_work() {
            // TEMP_LIMIT[15:4]: 25 C -> raw 200 <-> wire 0x0C80.
            let spi_expectations = [
                SPITransaction::transaction_start(),
                SPITransaction::write_vec(vec![0x40, 0x0C, 0x80]),
                SPITransaction::transaction_end(),
                SPITransaction::transaction_start(),
                SPITransaction::transfer_in_place(vec![0x41, 0x00, 0x00], vec![0x00, 0x0C, 0x80]),
                SPITransaction::transaction_end(),
            ];
            let spi = SPIMock::new(&spi_expectations);
            let mut ina239 = Driver::new(spi);

            invoke!(ina239.set_temperature_overlimit_threshold_millidegrees_celsius(25000.0))
                .expect("threshold to be written");
            let raw = invoke!(ina239.temperature_overlimit_threshold_raw())
                .expect("raw threshold to be returned");

            let mut spi = ina239.release();
            assert_eq!(raw, 200);
            spi.done();
        }

        #[test]
        fn set_temperature_overlimit_threshold_rejects_out_of_12bit_range() {
            let spi_expectations = [];
            let spi = SPIMock::new(&spi_expectations);
            let mut ina239 = Driver::new(spi);

            let high = invoke!(ina239.set_temperature_overlimit_threshold_raw(2048));
            let low = invoke!(ina239.set_temperature_overlimit_threshold_raw(-2049));
            let over_mc =
                invoke!(ina239.set_temperature_overlimit_threshold_millidegrees_celsius(300000.0));

            let mut spi = ina239.release();
            assert_eq!(high, Err(ina229::Error::InvalidRawValue(2048)));
            assert_eq!(low, Err(ina229::Error::InvalidRawValue((-2049i16) as u16)));
            assert_eq!(over_mc, Err(ina229::Error::InvalidRawValue(2400)));
            spi.done();
        }
    };
}

mod blocking {
    use approx::assert_relative_eq;
    use embedded_hal_mock::eh1::spi::{Mock as SPIMock, Transaction as SPITransaction};
    use ina229::{Configuration, INA239 as Driver};

    macro_rules! invoke {
        ($operation:expr) => {
            $operation
        };
    }

    ina239_cases!();
}

#[cfg(feature = "async")]
mod asynchronous {
    use approx::assert_relative_eq;
    use embedded_hal_mock::eh1::spi::{Mock as SPIMock, Transaction as SPITransaction};
    use ina229::{Configuration, INA239Async as Driver};

    macro_rules! invoke {
        ($operation:expr) => {
            futures_lite::future::block_on($operation)
        };
    }

    ina239_cases!();
}
