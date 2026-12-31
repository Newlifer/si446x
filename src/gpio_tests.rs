use super::*;
use crate::{
    DriveStrength, GpioConfig, GpioFunction, GpioPinSettings, GpioStatus, PinMode, PinStatus,
    RadioError, blocking::Si446x,
};

fn setup(steps: Vec<Step>) -> (Si446x<Spi, Pin>, Delay, Script) {
    let script = Script::new(steps);
    let mut radio = Si446x::new(Spi(script.clone()), Pin(script.clone()));
    radio.set_cts_config(CtsConfig {
        max_attempts: 1,
        poll_interval_ns: 0,
    });
    (radio, Delay(script.clone()), script)
}
#[test]
fn every_named_function_maps_on_each_gpio_without_enabling_other_features() {
    for (function, code) in [
        (GpioFunction::Cts, 8),
        (GpioFunction::Sdo, 11),
        (GpioFunction::PowerOnReset, 12),
        (GpioFunction::WakeupTimer, 14),
        (GpioFunction::TxData, 19),
        (GpioFunction::RxData, 20),
        (GpioFunction::ValidPreamble, 24),
        (GpioFunction::SyncDetect, 26),
        (GpioFunction::Cca, 27),
        (GpioFunction::TxState, 32),
        (GpioFunction::RxState, 33),
        (GpioFunction::RxFifoFull, 34),
        (GpioFunction::TxFifoEmpty, 35),
        (GpioFunction::LowBattery, 36),
    ] {
        for pin in 0..4 {
            let mut config = GpioConfig::default();
            config.pins[pin].mode = PinMode::Output { function };
            let mut request = [0x13, 0, 0, 0, 0, 0, 0, 0];
            request[pin + 1] = code;
            let (mut radio, mut delay, script) = setup(exchange(&request, &[0; 7]));
            assert!(radio.configure_gpio(config, &mut delay).is_ok());
            script.done();
        }
    }
}

#[test]
fn raw_codes_are_validated_without_truncating_reserved_or_high_bits() {
    for pin in 0..4 {
        for code in 0..=255 {
            let mut config = GpioConfig::default();
            config.pins[pin].mode = PinMode::Output {
                function: GpioFunction::Raw(code),
            };
            let valid = matches!(code,0..=29|31..=39);
            let steps = if valid {
                let mut r = [0x13, 0, 0, 0, 0, 0, 0, 0];
                r[pin + 1] = code;
                exchange(&r, &[0; 7])
            } else {
                vec![]
            };
            let (mut radio, mut delay, script) = setup(steps);
            let result = radio.configure_gpio(config, &mut delay);
            if valid {
                assert!(result.is_ok());
            } else {
                assert_eq!(result, Err(RadioError::InvalidGpioConfig));
            }
            script.done();
        }
    }
}

#[test]
fn unchanged_applies_pullup_and_status_comes_from_reply_not_request() {
    let config = GpioConfig {
        pins: [
            GpioPinSettings {
                mode: PinMode::Unchanged,
                pull_up: true,
            },
            GpioPinSettings {
                mode: PinMode::Input,
                pull_up: false,
            },
            GpioPinSettings {
                mode: PinMode::DriveLow,
                pull_up: true,
            },
            GpioPinSettings {
                mode: PinMode::DriveHigh,
                pull_up: false,
            },
        ],
        drive_strength: DriveStrength::Low,
    };
    let (mut radio, mut delay, script) = setup(exchange(
        &[0x13, 0x40, 4, 0x42, 3, 0, 0, 0x60],
        &[0xc8, 0x7f, 0x82, 3, 0xff, 0xff, 0xbf],
    ));
    assert_eq!(
        radio.configure_gpio(config, &mut delay),
        Ok(GpioStatus {
            pins: [
                PinStatus {
                    mode: 8,
                    high: true
                },
                PinStatus {
                    mode: 63,
                    high: false
                },
                PinStatus {
                    mode: 2,
                    high: true
                },
                PinStatus {
                    mode: 3,
                    high: false
                },
            ],
            drive_strength: DriveStrength::MediumHigh
        })
    );
    script.done();
}

#[test]
fn disabled_and_all_drive_strength_settings_encode_reserved_bits_as_zero() {
    for (strength, bits) in [
        (DriveStrength::High, 0),
        (DriveStrength::MediumHigh, 0x20),
        (DriveStrength::MediumLow, 0x40),
        (DriveStrength::Low, 0x60),
    ] {
        let config = GpioConfig {
            pins: [GpioPinSettings {
                mode: PinMode::Disabled,
                pull_up: false,
            }; 4],
            drive_strength: strength,
        };
        let (mut radio, mut delay, script) = setup(exchange(
            &[0x13, 1, 1, 1, 1, 0, 0, bits],
            &[1, 1, 1, 1, 0, 0, bits],
        ));
        assert_eq!(
            radio
                .configure_gpio(config, &mut delay)
                .map(|s| s.drive_strength),
            Ok(strength)
        );
        script.done();
    }
}

#[test]
fn errors_stop_at_each_spi_stage_and_invalid_cts_causes_no_io() {
    let request = [0x13, 0, 0, 0, 0, 0, 0, 0];
    for index in 0..exchange(&request, &[0; 7]).len() {
        let mut steps = exchange(&request, &[0; 7]);
        let failed = failing(steps.remove(index));
        steps.truncate(index);
        steps.push(failed);
        let (mut radio, mut delay, script) = setup(steps);
        assert_eq!(
            radio.configure_gpio(GpioConfig::default(), &mut delay),
            Err(RadioError::Driver(Error::Spi(MockError)))
        );
        script.done();
    }
    let (mut radio, mut delay, script) = setup(vec![cts(0)]);
    assert_eq!(
        radio.configure_gpio(GpioConfig::default(), &mut delay),
        Err(RadioError::Driver(Error::CtsTimeout))
    );
    script.done();
    let (mut radio, mut delay, script) = setup(vec![]);
    radio.set_cts_config(CtsConfig {
        max_attempts: 0,
        poll_interval_ns: 0,
    });
    assert_eq!(
        radio.configure_gpio(GpioConfig::default(), &mut delay),
        Err(RadioError::Driver(Error::InvalidConfig))
    );
    script.done();
}
