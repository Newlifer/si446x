use super::*;
use crate::{DeviceState, PollBudget, RadioError, State, WaitPhase, blocking::Si446x};
use core::num::NonZeroU32;

fn setup(steps: Vec<Step>) -> (Si446x<Spi, Pin>, Delay, Script) {
    let script = Script::new(steps);
    let mut radio = Si446x::new(Spi(script.clone()), Pin(script.clone()));
    radio.set_cts_config(CtsConfig {
        max_attempts: 1,
        poll_interval_ns: 0,
    });
    (radio, Delay(script.clone()), script)
}
fn budget() -> PollBudget {
    PollBudget {
        max_attempts: NonZeroU32::MIN,
        interval_ns: 17,
    }
}
fn wake_steps() -> Vec<Step> {
    let mut steps = exchange(&[0x34, 3], &[]);
    steps.extend(exchange(&[0x33], &[3, 5]));
    steps
}

#[test]
fn status_preserves_channel_and_unknown_codes_and_recognizes_ready2() {
    for (raw, known) in [(0xf4, Some(State::Ready)), (0xff, None)] {
        let (mut radio, mut delay, script) = setup(exchange(&[0x33], &[raw, 42]));
        let result = radio.status(&mut delay);
        assert_eq!(
            result,
            Ok(DeviceState {
                main_state: raw & 0x0f,
                channel: 42
            })
        );
        if let Ok(state) = result {
            assert_eq!(state.state(), known);
        }
        script.done();
    }
}

#[test]
fn sleep_has_only_pre_cts_and_no_waking_completion_read() {
    let (mut radio, mut delay, script) = setup(vec![
        cts(0xff),
        Step::Spi(vec![Wire::Write(vec![0x34, 1])], Ok(())),
    ]);
    assert_eq!(radio.sleep(&mut delay), Ok(()));
    script.done();
}

#[test]
fn sleep_status_and_wake_have_no_cached_state_gate_or_implicit_reset() {
    let mut steps = vec![
        cts(0xff),
        Step::Spi(vec![Wire::Write(vec![0x34, 1])], Ok(())),
    ];
    steps.extend(exchange(&[0x33], &[2, 0]));
    steps.extend(wake_steps());
    let (mut radio, mut delay, script) = setup(steps);
    assert_eq!(radio.sleep(&mut delay), Ok(()));
    assert_eq!(
        radio.status(&mut delay),
        Ok(DeviceState {
            main_state: 2,
            channel: 0
        })
    );
    // Unlike the historical cache design, status does not prevent wake.
    assert_eq!(radio.wake(budget(), &mut delay), Ok(()));
    script.done();
}

#[test]
fn wake_checks_ready_instead_of_treating_cts_as_ready() {
    for interval_ns in [0, 17] {
        for final_state in [3, 4, 7, 0xff] {
            let mut steps = exchange(&[0x34, 3], &[]);
            steps.extend(exchange(&[0x33], &[2, 0]));
            steps.push(Step::Delay(interval_ns));
            steps.extend(exchange(&[0x33], &[final_state, 0]));
            let (mut radio, mut delay, script) = setup(steps);
            let result = radio.wake(
                PollBudget {
                    max_attempts: NonZeroU32::MIN.saturating_add(1),
                    interval_ns,
                },
                &mut delay,
            );
            let expected = if matches!(final_state, 3 | 4) {
                Ok(())
            } else {
                Err(RadioError::Timeout {
                    operation: crate::Operation::Wake,
                    phase: WaitPhase::Ready,
                })
            };
            assert_eq!(result, expected);
            script.done();
        }
    }
}

#[test]
fn one_attempt_has_no_delay_on_success_or_timeout() {
    for state in [3, 2] {
        let mut steps = exchange(&[0x34, 3], &[]);
        steps.extend(exchange(&[0x33], &[state, 0]));
        let (mut radio, mut delay, script) = setup(steps);
        let expected = if state == 3 {
            Ok(())
        } else {
            Err(RadioError::Timeout {
                operation: crate::Operation::Wake,
                phase: WaitPhase::Ready,
            })
        };
        assert_eq!(radio.wake(budget(), &mut delay), expected);
        script.done();
    }
}

#[test]
fn every_spi_error_stops_each_state_operation() {
    // 0 status, 1 sleep, 2 wake. No SDN operation or retry is expected.
    for operation in 0..3 {
        let make_steps = || match operation {
            0 => exchange(&[0x33], &[3, 0]),
            1 => vec![
                cts(0xff),
                Step::Spi(vec![Wire::Write(vec![0x34, 1])], Ok(())),
            ],
            _ => wake_steps(),
        };
        for index in 0..make_steps().len() {
            let mut steps = make_steps();
            let failed = failing(steps.remove(index));
            steps.truncate(index);
            steps.push(failed);
            let (mut radio, mut delay, script) = setup(steps);
            let result = match operation {
                0 => radio.status(&mut delay).map(|_| ()),
                1 => radio.sleep(&mut delay),
                _ => radio.wake(budget(), &mut delay),
            };
            assert_eq!(result, Err(RadioError::Driver(Error::Spi(MockError))));
            script.done();
        }
    }
}

#[test]
fn invalid_cts_config_has_no_io_for_all_operations() {
    let (mut radio, mut delay, script) = setup(vec![]);
    radio.set_cts_config(CtsConfig {
        max_attempts: 0,
        poll_interval_ns: 0,
    });
    assert_eq!(
        radio.status(&mut delay),
        Err(RadioError::Driver(Error::InvalidConfig))
    );
    assert_eq!(
        radio.sleep(&mut delay),
        Err(RadioError::Driver(Error::InvalidConfig))
    );
    assert_eq!(
        radio.wake(budget(), &mut delay),
        Err(RadioError::Driver(Error::InvalidConfig))
    );
    script.done();
}

#[test]
fn wake_reports_cts_timeout_at_each_command_phase() {
    let scenarios = [
        vec![cts(0)],
        vec![
            cts(0xff),
            Step::Spi(vec![Wire::Write(vec![0x34, 3])], Ok(())),
            cts(0),
        ],
        {
            let mut steps = exchange(&[0x34, 3], &[]);
            steps.push(cts(0));
            steps
        },
        {
            let mut steps = exchange(&[0x34, 3], &[]);
            steps.extend([
                cts(0xff),
                Step::Spi(vec![Wire::Write(vec![0x33])], Ok(())),
                cts(0),
            ]);
            steps
        },
    ];
    for steps in scenarios {
        let (mut radio, mut delay, script) = setup(steps);
        assert_eq!(
            radio.wake(budget(), &mut delay),
            Err(RadioError::Driver(Error::CtsTimeout))
        );
        script.done();
    }
}
