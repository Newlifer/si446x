use super::*;
use crate::{
    CompletionCause, PacketInfo, PollBudget, RadioError, RecoveryError, WaitPhase, blocking::Si446x,
};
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
fn snapshot(ph: u8, chip: u8) -> Vec<Step> {
    exchange(&[0x20, 0xe7, 0xff, 0x5f], &[0, 0, ph, 0, 0xff, 0, chip, 0])
}
fn prepare() -> Vec<Step> {
    let mut s = snapshot(0xff, 0xff);
    s.extend(exchange(&[0x15, 2], &[0, 64]));
    s.extend(exchange(&[0x32, 0, 0, 0, 0, 0, 3, 3], &[]));
    s
}
fn cleanup(both: bool) -> Vec<Step> {
    let mut s = exchange(&[0x15, if both { 3 } else { 2 }], &[0, 64]);
    s.extend(snapshot(0x18, 0x20)); // old pre-clear pending is deliberately nonzero
    s.extend(exchange(&[0x20, 0xff, 0xff, 0x7f], &[0; 8]));
    s.extend(exchange(&[0x15, 0], &[0, 64]));
    s
}
fn completion(count: u8, capacity: usize, ph: u8, chip: u8, late_fault: bool) -> Vec<Step> {
    let mut s = exchange(&[0x34, 3], &[]);
    s.extend(exchange(&[0x33], &[4, 0]));
    s.extend(snapshot(0, 0));
    let mut both = chip & 0x20 != 0;
    if ph & 0x10 != 0 && ph & 8 == 0 && !both {
        s.extend(exchange(&[0x15, 0], &[count, 64]));
        if count == 0 || count > 64 {
            both = true;
        } else if usize::from(count) <= capacity {
            s.push(Step::Spi(
                vec![
                    Wire::Write(vec![0x77]),
                    Wire::Read(vec![0xa6; usize::from(count)]),
                ],
                Ok(()),
            ));
            s.extend(snapshot(0, if late_fault { 0x20 } else { 0 }));
            both = late_fault;
        }
    }
    s.extend(cleanup(both));
    s
}
fn scenario(count: u8, capacity: usize, ph: u8, chip: u8) -> Vec<Step> {
    let mut s = prepare();
    s.extend(snapshot(ph, chip));
    s.extend(completion(count, capacity, ph, chip, false));
    s
}

#[test]
fn receives_fifo_count_bytes_and_can_receive_again_after_cleanup() {
    for count in [1, 4, 64] {
        let mut s = scenario(count, 80, 0x10, 0);
        s.extend(scenario(count, 80, 0x10, 0));
        let (mut radio, mut delay, script) = setup(s);
        for _ in 0..2 {
            let mut buffer = [0x55; 80];
            assert_eq!(
                radio.receive(&mut buffer, budget(), &mut delay),
                Ok(PacketInfo {
                    len: usize::from(count)
                })
            );
            assert!(buffer[..usize::from(count)].iter().all(|b| *b == 0xa6));
            assert!(buffer[usize::from(count)..].iter().all(|b| *b == 0x55));
        }
        script.done();
    }
}

#[test]
fn outcomes_have_fault_crc_packet_timeout_priority_and_small_buffer_cleans_up() {
    for (ph, chip, count, capacity, expected) in [
        (0x18, 0x20, 4, 4, RadioError::RxFifoFault),
        (0x18, 0, 4, 4, RadioError::InvalidPacket),
        (
            0,
            0,
            4,
            4,
            RadioError::Timeout {
                operation: crate::Operation::Receive,
                phase: WaitPhase::PacketReceived,
            },
        ),
        (0x10, 0, 0, 4, RadioError::RxFifoFault),
        (0x10, 0, 65, 80, RadioError::RxFifoFault),
        (
            0x10,
            0,
            4,
            2,
            RadioError::BufferTooSmall {
                required: 4,
                actual: 2,
            },
        ),
    ] {
        let mut s = scenario(count, capacity, ph, chip);
        s.extend(scenario(1, capacity, 0x10, 0));
        let (mut radio, mut delay, script) = setup(s);
        let mut buffer = vec![0x55; capacity];
        assert_eq!(
            radio.receive(&mut buffer, budget(), &mut delay),
            Err(expected)
        );
        assert!(buffer.iter().all(|b| *b == 0x55));
        assert_eq!(
            radio.receive(&mut buffer, budget(), &mut delay),
            Ok(PacketInfo { len: 1 })
        );
        script.done();
    }
}

#[test]
fn late_packet_does_not_promote_timeout_and_late_fault_invalidates_payload() {
    let mut s = prepare();
    s.extend(snapshot(0, 0));
    s.extend(exchange(&[0x34, 3], &[]));
    s.extend(exchange(&[0x33], &[3, 0]));
    s.extend(snapshot(0x10, 0));
    s.extend(cleanup(false));
    let (mut radio, mut delay, script) = setup(s);
    assert_eq!(
        radio.receive(&mut [0; 4], budget(), &mut delay),
        Err(RadioError::Timeout {
            operation: crate::Operation::Receive,
            phase: WaitPhase::PacketReceived
        })
    );
    script.done();
    let mut s = prepare();
    s.extend(snapshot(0x10, 0));
    s.extend(completion(4, 4, 0x10, 0, true));
    let (mut radio, mut delay, script) = setup(s);
    assert_eq!(
        radio.receive(&mut [0; 4], budget(), &mut delay),
        Err(RadioError::RxFifoFault)
    );
    script.done();
}

#[test]
fn each_spi_error_distinguishes_driver_from_failed_completion_and_never_retries() {
    let boundary = prepare().len() + snapshot(0x10, 0).len();
    for index in 0..scenario(4, 4, 0x10, 0).len() {
        let mut s = scenario(4, 4, 0x10, 0);
        let failed = failing(s.remove(index));
        s.truncate(index);
        s.push(failed);
        let (mut radio, mut delay, script) = setup(s);
        let expected = if index < boundary {
            RadioError::Driver(Error::Spi(MockError))
        } else {
            RadioError::RecoveryFailed {
                operation: crate::Operation::Receive,
                original: CompletionCause::PacketCompleted,
                recovery: RecoveryError::Driver(Error::Spi(MockError)),
            }
        };
        assert_eq!(
            radio.receive(&mut [0; 4], budget(), &mut delay),
            Err(expected)
        );
        script.done();
    }
}

#[test]
fn cts_errors_preserve_outcome_in_completion_and_stop_without_sdn() {
    let boundary = prepare().len() + snapshot(0x10, 0).len();
    for index in 0..scenario(4, 4, 0x10, 0).len() {
        let mut s = scenario(4, 4, 0x10, 0);
        if !matches!(&s[index],Step::Spi(w,_) if matches!(w.as_slice(),[Wire::Write(op),Wire::Read(b)] if op==&[0x44] && b.len()==1))
        {
            continue;
        }
        s.truncate(index);
        s.push(cts(0));
        let (mut radio, mut delay, script) = setup(s);
        let expected = if index < boundary {
            RadioError::Driver(Error::CtsTimeout)
        } else {
            RadioError::RecoveryFailed {
                operation: crate::Operation::Receive,
                original: CompletionCause::PacketCompleted,
                recovery: RecoveryError::Driver(Error::CtsTimeout),
            }
        };
        assert_eq!(
            radio.receive(&mut [0; 4], budget(), &mut delay),
            Err(expected)
        );
        script.done();
    }
}

#[test]
fn budgets_are_independent_and_ready_timeout_is_recovery_failure() {
    for ready in [true, false] {
        let mut s = prepare();
        s.extend(snapshot(0, 0));
        s.push(Step::Delay(17));
        s.extend(snapshot(0x10, 0));
        s.extend(exchange(&[0x34, 3], &[]));
        s.extend(exchange(&[0x33], &[8, 0]));
        s.push(Step::Delay(17));
        s.extend(exchange(&[0x33], &[if ready { 3 } else { 0xff }, 0]));
        if ready {
            s.extend(snapshot(0, 0));
            s.extend(exchange(&[0x15, 0], &[1, 64]));
            s.push(Step::Spi(
                vec![Wire::Write(vec![0x77]), Wire::Read(vec![0xa6])],
                Ok(()),
            ));
            s.extend(snapshot(0, 0));
            s.extend(cleanup(false));
        }
        let (mut radio, mut delay, script) = setup(s);
        let expected = if ready {
            Ok(PacketInfo { len: 1 })
        } else {
            Err(RadioError::RecoveryFailed {
                operation: crate::Operation::Receive,
                original: CompletionCause::PacketCompleted,
                recovery: RecoveryError::ReadyTimeout,
            })
        };
        assert_eq!(
            radio.receive(
                &mut [0; 4],
                PollBudget {
                    max_attempts: NonZeroU32::MIN.saturating_add(1),
                    interval_ns: 17
                },
                &mut delay
            ),
            expected
        );
        script.done();
    }
}

#[test]
fn cleanup_detects_residual_fault_pending_and_fifo_count() {
    for variant in 0..3 {
        let mut s = prepare();
        s.extend(snapshot(8, 0));
        s.extend(exchange(&[0x34, 3], &[]));
        s.extend(exchange(&[0x33], &[3, 0]));
        s.extend(snapshot(0, 0));
        s.extend(exchange(&[0x15, 2], &[0, 64]));
        s.extend(snapshot(8, 0));
        let mut final_status = [0; 8];
        if variant == 0 {
            final_status[7] = 0x20;
        }
        if variant == 1 {
            final_status[2] = 0x10;
        }
        s.extend(exchange(&[0x20, 0xff, 0xff, 0x7f], &final_status));
        if variant == 2 {
            s.extend(exchange(&[0x15, 0], &[1, 64]));
        }
        let (mut radio, mut delay, script) = setup(s);
        assert_eq!(
            radio.receive(&mut [0; 4], budget(), &mut delay),
            Err(RadioError::RecoveryFailed {
                operation: crate::Operation::Receive,
                original: CompletionCause::InvalidPacket,
                recovery: RecoveryError::Driver(Error::InvalidResponse)
            })
        );
        script.done();
    }
}

#[test]
fn preconditions_fail_without_hardware_effects() {
    let (mut radio, mut delay, script) = setup(vec![]);
    assert_eq!(
        radio.receive(&mut [], budget(), &mut delay),
        Err(RadioError::BufferTooSmall {
            required: 1,
            actual: 0
        })
    );
    radio.set_cts_config(CtsConfig {
        max_attempts: 0,
        poll_interval_ns: 0,
    });
    assert_eq!(
        radio.receive(&mut [0; 4], budget(), &mut delay),
        Err(RadioError::Driver(Error::InvalidConfig))
    );
    script.done();
}

#[test]
fn cleanup_failure_preserves_each_selected_outcome() {
    for (ph, chip, capacity, original) in [
        (
            0,
            0,
            4,
            CompletionCause::Timeout {
                phase: WaitPhase::PacketReceived,
            },
        ),
        (8, 0, 4, CompletionCause::InvalidPacket),
        (0x18, 0x20, 4, CompletionCause::RxFifoFault),
        (
            0x10,
            0,
            2,
            CompletionCause::BufferTooSmall {
                required: 4,
                actual: 2,
            },
        ),
    ] {
        let both = chip != 0;
        let mut steps = scenario(4, capacity, ph, chip);
        let index = steps.len() - cleanup(both).len();
        let failed = failing(steps.remove(index));
        steps.truncate(index);
        steps.push(failed);
        let (mut radio, mut delay, script) = setup(steps);
        assert_eq!(
            radio.receive(&mut vec![0; capacity], budget(), &mut delay),
            Err(RadioError::RecoveryFailed {
                operation: crate::Operation::Receive,
                original,
                recovery: RecoveryError::Driver(Error::Spi(MockError)),
            })
        );
        script.done();
    }
}

#[test]
fn late_crc_or_fault_before_count_prevents_payload_read() {
    for (ph, chip, expected) in [
        (0x18, 0, RadioError::InvalidPacket),
        (0x18, 0x20, RadioError::RxFifoFault),
    ] {
        let mut steps = prepare();
        steps.extend(snapshot(0x10, 0));
        steps.extend(exchange(&[0x34, 3], &[]));
        steps.extend(exchange(&[0x33], &[3, 0]));
        steps.extend(snapshot(ph, chip));
        steps.extend(cleanup(chip != 0));
        let (mut radio, mut delay, script) = setup(steps);
        assert_eq!(
            radio.receive(&mut [0; 4], budget(), &mut delay),
            Err(expected)
        );
        script.done();
    }
}
