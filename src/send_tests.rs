use super::*;
use crate::{CompletionCause, PollBudget, RadioError, RecoveryError, WaitPhase, blocking::Si446x};
use core::num::NonZeroU32;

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
fn snapshot(ph: u8, chip: u8, current_fault: bool) -> Vec<Step> {
    // Zero summary and unrelated group bits must not hide owned events.
    exchange(
        &[0x20, 0xdf, 0xff, 0x5f],
        &[
            0,
            0,
            ph,
            0,
            0xff,
            0xff,
            chip,
            if current_fault { 0x20 } else { 0 },
        ],
    )
}
fn prepare(payload: &[u8]) -> Vec<Step> {
    // Stale sent/fault in the ACK response must not leak into this operation.
    let mut steps = snapshot(0xff, 0xff, true);
    steps.extend(exchange(&[0x15, 1], &[0, 64]));
    steps.push(Step::Spi(
        vec![Wire::Write(vec![0x66]), Wire::Write(payload.to_vec())],
        Ok(()),
    ));
    steps
}
fn started(payload: &[u8]) -> Vec<Step> {
    let mut steps = prepare(payload);
    steps.extend(exchange(&[0x31, 0, 0x30, 0, 0, 0, 0], &[]));
    steps.push(Step::Delay(30_000_000));
    steps
}
fn shutdown(steps: &mut Vec<Step>, fail: bool) {
    steps.push(Step::Pin(true, if fail { Err(MockError) } else { Ok(()) }));
    if !fail {
        steps.push(Step::Delay(20_000));
    }
}
fn success(payload: &[u8]) -> Vec<Step> {
    let mut steps = started(payload);
    steps.extend(snapshot(0x20, 0, false));
    steps.extend(exchange(&[0x33], &[4, 0]));
    steps.extend(snapshot(0, 0, false));
    steps.extend(exchange(&[0x15, 1], &[0, 64]));
    steps
}

#[test]
fn sends_whole_fifo_payload_and_confirms_ready_before_cleanup() {
    for len in [1, 4, 64] {
        let payload = vec![0xa6; len];
        let mut steps = success(&payload);
        steps.extend(success(&payload));
        let (mut radio, mut delay, script) = setup(steps);
        assert_eq!(radio.send(&payload, budget(), &mut delay), Ok(()));
        assert_eq!(radio.send(&payload, budget(), &mut delay), Ok(()));
        script.done();
    }
}

#[test]
fn invalid_length_and_cts_config_have_no_hardware_effect() {
    let (mut radio, mut delay, script) = setup(vec![]);
    for len in [0, 65] {
        assert_eq!(
            radio.send(&vec![0; len], budget(), &mut delay),
            Err(RadioError::InvalidPayloadLength { actual: len })
        );
    }
    radio.set_cts_config(CtsConfig {
        max_attempts: 0,
        poll_interval_ns: 0,
    });
    assert_eq!(
        radio.send(&[1], budget(), &mut delay),
        Err(RadioError::Driver(Error::InvalidConfig))
    );
    script.done();
}

#[test]
fn each_spi_failure_stops_and_only_possible_tx_attempts_shutdown() {
    let payload = [1];
    let boundary = prepare(&payload).len();
    for index in 0..success(&payload).len() {
        for sdn_fails in [false, true] {
            if index < boundary && sdn_fails {
                continue;
            }
            let mut steps = success(&payload);
            // The committed TX startup delay cannot report a HAL error.
            if matches!(steps[index], Step::Delay(_)) {
                continue;
            }
            let failed = failing(steps.remove(index));
            steps.truncate(index);
            steps.push(failed);
            if index >= boundary {
                shutdown(&mut steps, sdn_fails);
            }
            let (mut radio, mut delay, script) = setup(steps);
            let expected = if sdn_fails {
                RadioError::RecoveryFailed {
                    operation: crate::Operation::Send,
                    original: CompletionCause::Driver(Error::Spi(MockError)),
                    recovery: RecoveryError::Driver(Error::Sdn(MockError)),
                }
            } else {
                RadioError::Driver(Error::Spi(MockError))
            };
            assert_eq!(radio.send(&payload, budget(), &mut delay), Err(expected));
            script.done();
        }
    }
}

#[test]
fn cts_timeout_at_each_wait_is_preserved_and_shuts_down_only_after_preparation() {
    let payload = [1];
    let boundary = prepare(&payload).len();
    for index in 0..success(&payload).len() {
        let mut steps = success(&payload);
        let is_cts = matches!(&steps[index], Step::Spi(wires,_) if matches!(wires.as_slice(), [Wire::Write(op),Wire::Read(bytes)] if op == &[0x44] && bytes.len()==1));
        if !is_cts {
            continue;
        }
        steps.truncate(index);
        steps.push(cts(0));
        if index >= boundary {
            shutdown(&mut steps, false);
        }
        let (mut radio, mut delay, script) = setup(steps);
        assert_eq!(
            radio.send(&payload, budget(), &mut delay),
            Err(RadioError::Driver(Error::CtsTimeout))
        );
        script.done();
    }
}

#[test]
fn fault_wins_over_packet_sent_ready_and_exhausted_budget() {
    for late in [false, true] {
        for current in [false, true] {
            for fail in [false, true] {
                let mut steps = started(&[1]);
                if late {
                    steps.extend(snapshot(0x20, 0, false));
                    steps.extend(exchange(&[0x33], &[3, 0]));
                }
                steps.extend(snapshot(0x20, if current { 0 } else { 0x20 }, current));
                shutdown(&mut steps, fail);
                let (mut radio, mut delay, script) = setup(steps);
                let expected = if fail {
                    RadioError::RecoveryFailed {
                        operation: crate::Operation::Send,
                        original: CompletionCause::TxFifoFault,
                        recovery: RecoveryError::Driver(Error::Sdn(MockError)),
                    }
                } else {
                    RadioError::TxFifoFault
                };
                assert_eq!(radio.send(&[1], budget(), &mut delay), Err(expected));
                script.done();
            }
        }
    }
}

#[test]
fn both_phases_have_independent_budgets_and_timeout_preserves_cause() {
    for phase in [WaitPhase::PacketSent, WaitPhase::Ready] {
        for fail in [false, true] {
            let mut steps = started(&[1]);
            if phase == WaitPhase::Ready {
                steps.extend(snapshot(0x20, 0, false));
            }
            for attempt in 0..2 {
                if phase == WaitPhase::Ready {
                    steps.extend(exchange(&[0x33], &[7, 0]));
                }
                steps.extend(snapshot(0, 0, false));
                if attempt == 0 {
                    steps.push(Step::Delay(17));
                }
            }
            shutdown(&mut steps, fail);
            let (mut radio, mut delay, script) = setup(steps);
            let expected = if fail {
                RadioError::RecoveryFailed {
                    operation: crate::Operation::Send,
                    original: CompletionCause::Timeout { phase },
                    recovery: RecoveryError::Driver(Error::Sdn(MockError)),
                }
            } else {
                RadioError::Timeout {
                    operation: crate::Operation::Send,
                    phase,
                }
            };
            let budget = PollBudget {
                max_attempts: NonZeroU32::MIN.saturating_add(1),
                interval_ns: 17,
            };
            assert_eq!(radio.send(&[1], budget, &mut delay), Err(expected));
            script.done();
        }
    }
}

#[test]
fn success_on_last_check_in_each_phase_has_no_extra_delay() {
    for interval_ns in [0, 17] {
        let mut steps = started(&[1]);
        steps.extend(snapshot(0, 0, false));
        steps.push(Step::Delay(interval_ns));
        steps.extend(snapshot(0x20, 0, false));
        steps.extend(exchange(&[0x33], &[7, 0]));
        steps.extend(snapshot(0, 0, false));
        steps.push(Step::Delay(interval_ns));
        steps.extend(exchange(&[0x33], &[3, 0]));
        steps.extend(snapshot(0, 0, false));
        steps.extend(exchange(&[0x15, 1], &[0, 64]));
        let (mut radio, mut delay, script) = setup(steps);
        assert_eq!(
            radio.send(
                &[1],
                PollBudget {
                    max_attempts: NonZeroU32::MIN.saturating_add(1),
                    interval_ns
                },
                &mut delay
            ),
            Ok(())
        );
        script.done();
    }
}

#[test]
fn late_fault_wins_over_ready_timeout_on_last_check() {
    let mut steps = started(&[1]);
    steps.extend(snapshot(0x20, 0, false));
    steps.extend(exchange(&[0x33], &[7, 0]));
    steps.extend(snapshot(0, 0x20, false));
    shutdown(&mut steps, false);
    let (mut radio, mut delay, script) = setup(steps);
    assert_eq!(
        radio.send(&[1], budget(), &mut delay),
        Err(RadioError::TxFifoFault)
    );
    script.done();
}
