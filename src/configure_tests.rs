use super::*;
use crate::{PollBudget, ProfileError, RadioError, RadioProfile, blocking::Si446x};
use core::num::NonZeroU32;

fn profile() -> RadioProfile<'static> {
    RadioProfile {
        xo_frequency_hz: 30_000_000,
        commands: &[5, 0x11, 0x20, 1, 1, 0x55, 0],
    }
}
fn budget() -> PollBudget {
    PollBudget {
        max_attempts: NonZeroU32::MIN,
        interval_ns: 17,
    }
}
fn setup(steps: Vec<Step>) -> (Si446x<Spi, Pin>, Delay, Script) {
    let script = Script::new(steps);
    let mut radio = Si446x::new(Spi(script.clone()), Pin(script.clone()));
    radio.set_cts_config(CtsConfig {
        max_attempts: 1,
        poll_interval_ns: 0,
    });
    (radio, Delay(script.clone()), script)
}
fn boot(part: &[u8; 8]) -> Vec<Step> {
    let mut steps = vec![
        Step::Pin(true, Ok(())),
        Step::Delay(20_000),
        Step::Pin(false, Ok(())),
        Step::Delay(20_000_000),
        Step::Spi(vec![Wire::Write(vec![0])], Ok(())),
    ];
    steps.extend(exchange(&[2, 1, 0, 1, 0xc9, 0xc3, 0x80], &[]));
    steps.extend(exchange(&[1], part));
    steps
}
const PART: [u8; 8] = [0x11, 0x44, 0x63, 0x22, 0x33, 0x44, 0x55, 6];
fn through_wds() -> Vec<Step> {
    let mut steps = boot(&PART);
    steps.extend(exchange(&[0x11, 0x20, 1, 1, 0x55], &[]));
    steps
}
fn success() -> Vec<Step> {
    let mut steps = through_wds();
    steps.extend(exchange(&[0x34, 3], &[]));
    steps.extend(exchange(&[0x33], &[4, 0])); // READY2 accepted.
    steps.extend(exchange(&[0x15, 3], &[0, 64]));
    steps
}

#[test]
fn configures_with_bootstrap_identification_wds_and_ready_without_property_reads() {
    let (mut radio, mut delay, script) = setup(success());
    assert_eq!(
        radio.configure(&profile(), budget(), &mut delay),
        Ok(crate::PartInfo::from_bytes(PART))
    );
    script.done();
}

#[test]
fn packet_properties_are_loaded_verbatim_without_validation_or_repair() {
    // Deliberately arbitrary packet and modem settings. Configure trusts WDS;
    // it does not claim that these bytes suit a later packet operation.
    let commands = [5, 0x11, 0x12, 1, 6, 0xff, 5, 0x11, 0x20, 1, 0, 0xff, 0];
    let p = RadioProfile {
        commands: &commands,
        ..profile()
    };
    let mut steps = boot(&PART);
    steps.extend(exchange(&[0x11, 0x12, 1, 6, 0xff], &[]));
    steps.extend(exchange(&[0x11, 0x20, 1, 0, 0xff], &[]));
    steps.extend(exchange(&[0x34, 3], &[]));
    steps.extend(exchange(&[0x33], &[3, 0]));
    steps.extend(exchange(&[0x15, 3], &[0, 64]));
    let (mut radio, mut delay, script) = setup(steps);
    assert_eq!(
        radio.configure(&p, budget(), &mut delay),
        Ok(crate::PartInfo::from_bytes(PART))
    );
    script.done();
}

#[test]
fn bootstrap_cts_timeout_stops_before_power_up() {
    let mut steps = boot(&PART);
    steps.truncate(5);
    steps.push(cts(0));
    let (mut radio, mut delay, script) = setup(steps);
    assert_eq!(
        radio.configure(&profile(), budget(), &mut delay),
        Err(RadioError::Driver(Error::CtsTimeout))
    );
    script.done();
}

#[test]
fn invalid_inputs_have_no_pin_or_spi_effect() {
    let (mut radio, mut delay, script) = setup(vec![]);
    for p in [
        RadioProfile {
            xo_frequency_hz: 1,
            ..profile()
        },
        RadioProfile {
            commands: &[2, 0x34, 3, 0],
            ..profile()
        },
        RadioProfile {
            commands: &[1],
            ..profile()
        },
    ] {
        assert!(matches!(
            radio.configure(&p, budget(), &mut delay),
            Err(RadioError::Profile(_))
        ));
    }
    radio.set_cts_config(CtsConfig {
        max_attempts: 0,
        poll_interval_ns: 0,
    });
    assert_eq!(
        radio.configure(&profile(), budget(), &mut delay),
        Err(RadioError::Driver(Error::InvalidConfig))
    );
    script.done();
}

#[test]
fn wrong_part_or_rom_stops_before_wds() {
    for index in [1, 7] {
        let mut part = PART;
        part[index] ^= 1;
        let (mut radio, mut delay, script) = setup(boot(&part));
        assert_eq!(
            radio.configure(&profile(), budget(), &mut delay),
            Err(RadioError::UnsupportedDevice {
                part: crate::PartInfo::from_bytes(part)
            })
        );
        script.done();
    }
}

#[test]
fn each_hardware_error_stops_the_sequence() {
    for index in 0..success().len() {
        let mut steps = success();
        if matches!(steps[index], Step::Delay(_)) {
            continue;
        }
        let error = if matches!(steps[index], Step::Pin(..)) {
            Error::Sdn(MockError)
        } else {
            Error::Spi(MockError)
        };
        let failed = failing(steps.remove(index));
        steps.truncate(index);
        steps.push(failed);
        let (mut radio, mut delay, script) = setup(steps);
        assert_eq!(
            radio.configure(&profile(), budget(), &mut delay),
            Err(RadioError::Driver(error))
        );
        script.done();
    }
}

#[test]
fn ready_budget_has_n_checks_and_n_minus_one_delays() {
    let mut steps = through_wds();
    steps.extend(exchange(&[0x34, 3], &[]));
    steps.extend(exchange(&[0x33], &[7, 0]));
    steps.push(Step::Delay(17));
    steps.extend(exchange(&[0x33], &[0xff, 0]));
    let (mut radio, mut delay, script) = setup(steps);
    let attempts = NonZeroU32::MIN.saturating_add(1);
    assert_eq!(
        radio.configure(
            &profile(),
            PollBudget {
                max_attempts: attempts,
                interval_ns: 17
            },
            &mut delay
        ),
        Err(RadioError::Timeout {
            operation: crate::Operation::Configure,
            phase: crate::WaitPhase::Ready
        })
    );
    script.done();
}

#[test]
fn parses_wds_and_rejects_lifecycle_and_patch() {
    let mut bytes = vec![7, 2, 1, 0, 1, 0xc9, 0xc3, 0x80];
    bytes.extend(profile().commands);
    let parsed = RadioProfile::from_wds(&bytes);
    assert!(parsed.is_ok());
    for (index, value) in [(2, 0), (2, 0x81), (3, 1)] {
        let mut invalid = bytes.clone();
        invalid[index] = value;
        assert_eq!(
            RadioProfile::from_wds(&invalid).err(),
            Some(ProfileError::UnsupportedBootOptions)
        );
    }
    for opcode in [2, 4, 0x31, 0x32, 0x34, 0x36, 0x37] {
        let p = RadioProfile {
            commands: &[1, opcode, 0],
            ..profile()
        };
        assert_eq!(p.validate().err(), Some(ProfileError::UnsupportedProfile));
    }
}

#[test]
fn profile_checks_transport_before_reset_but_trusts_other_wds_payloads() {
    let opaque = RadioProfile {
        commands: &[4, 0x11, 0x20, 0, 0, 1, 0xee, 0],
        ..profile()
    };
    assert!(opaque.validate().is_ok());
    let (mut radio, mut delay, script) = setup(vec![]);
    let mut oversized = vec![17];
    oversized.extend([0; 17]);
    oversized.push(0);
    for (bytes, expected) in [
        (
            oversized.as_slice(),
            crate::ConfigurationError::InvalidLength {
                offset: 0,
                length: 17,
            },
        ),
        (
            &[1, 0x77, 0][..],
            crate::ConfigurationError::InvalidCommand { offset: 0 },
        ),
        (&[1, 0xee][..], crate::ConfigurationError::MissingTerminator),
    ] {
        let p = RadioProfile {
            commands: bytes,
            ..profile()
        };
        assert_eq!(
            radio.configure(&p, budget(), &mut delay),
            Err(RadioError::Profile(ProfileError::InvalidCommandStream(
                expected
            )))
        );
        let mut export = vec![7, 2, 1, 0, 1, 0xc9, 0xc3, 0x80];
        export.extend(bytes);
        assert_eq!(
            RadioProfile::from_wds(&export).err(),
            Some(ProfileError::InvalidCommandStream(expected))
        );
    }
    // Both entry points enforce lifecycle restrictions, independently of framing.
    for opcode in [2, 4, 0x31, 0x32, 0x34, 0x36, 0x37] {
        let p = RadioProfile {
            commands: &[1, opcode, 0],
            ..profile()
        };
        assert_eq!(
            radio.configure(&p, budget(), &mut delay),
            Err(RadioError::Profile(ProfileError::UnsupportedProfile))
        );
    }
    script.done();
}
