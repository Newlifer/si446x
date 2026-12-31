#![forbid(unsafe_code)]

#[path = "configure_tests.rs"]
mod configure;
#[path = "gpio_tests.rs"]
mod gpio;
#[path = "receive_tests.rs"]
mod receive;
#[path = "send_tests.rs"]
mod send;
#[path = "state_tests.rs"]
mod state;

// The scripted mock mirrors tests/transport.rs so these unit tests can reach
// private E3 helpers without exporting a public FIFO API.

use std::{cell::RefCell, collections::VecDeque, rc::Rc, vec, vec::Vec};

use crate::{CtsConfig, Error, InterruptClear, InterruptStatus};
use embedded_hal::spi::Operation;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct MockError;

impl embedded_hal::spi::Error for MockError {
    fn kind(&self) -> embedded_hal::spi::ErrorKind {
        embedded_hal::spi::ErrorKind::Other
    }
}

impl embedded_hal::digital::Error for MockError {
    fn kind(&self) -> embedded_hal::digital::ErrorKind {
        embedded_hal::digital::ErrorKind::Other
    }
}

#[derive(Debug)]
enum Wire {
    Write(Vec<u8>),
    Read(Vec<u8>),
}

#[derive(Debug)]
enum Step {
    Spi(Vec<Wire>, Result<(), MockError>),
    Pin(bool, Result<(), MockError>),
    Delay(u32),
}

fn cts(value: u8) -> Step {
    Step::Spi(
        vec![Wire::Write(vec![0x44]), Wire::Read(vec![value])],
        Ok(()),
    )
}

fn request() -> Step {
    Step::Spi(vec![Wire::Write(vec![0x01])], Ok(()))
}

fn response(status: u8) -> Step {
    Step::Spi(
        vec![
            Wire::Write(vec![0x44]),
            Wire::Read(vec![status]),
            Wire::Read(vec![0x44, 0x60]),
        ],
        Ok(()),
    )
}

fn exchange(request: &[u8], data: &[u8]) -> Vec<Step> {
    let mut steps = vec![
        cts(0xff),
        Step::Spi(vec![Wire::Write(request.to_vec())], Ok(())),
        cts(0xff),
    ];
    if !data.is_empty() {
        steps.push(Step::Spi(
            vec![
                Wire::Write(vec![0x44]),
                Wire::Read(vec![0xff]),
                Wire::Read(data.to_vec()),
            ],
            Ok(()),
        ));
    }
    steps
}

fn failing(mut step: Step) -> Step {
    match &mut step {
        Step::Spi(_, result) | Step::Pin(_, result) => *result = Err(MockError),
        Step::Delay(_) => unreachable!("a delay cannot return an error"),
    }
    step
}

// One shared script verifies ordering across SPI, SDN and delay calls. Each
// Spi step must correspond to exactly one SpiDevice transaction (one CS scope).
#[derive(Clone)]
struct Script(Rc<RefCell<VecDeque<Step>>>);

impl Script {
    fn new(steps: Vec<Step>) -> Self {
        Self(Rc::new(RefCell::new(steps.into())))
    }

    fn next(&self) -> Option<Step> {
        let step = self.0.borrow_mut().pop_front();
        assert!(step.is_some(), "unexpected hardware operation");
        step
    }

    fn done(&self) {
        assert!(self.0.borrow().is_empty(), "unconsumed steps: {:?}", self.0);
    }

    fn spi(&self, operations: &mut [Operation<'_, u8>]) -> Result<(), MockError> {
        let step = self.next();
        assert!(
            matches!(step, Some(Step::Spi(..))),
            "expected SPI: {step:?}"
        );
        let Some(Step::Spi(wires, result)) = step else {
            return Err(MockError);
        };
        assert_eq!(operations.len(), wires.len());
        for (operation, wire) in operations.iter_mut().zip(wires) {
            match (operation, wire) {
                (Operation::Write(actual), Wire::Write(expected)) => {
                    assert_eq!(*actual, expected);
                }
                (Operation::Read(actual), Wire::Read(data)) => {
                    assert_eq!(actual.len(), data.len());
                    if result.is_ok() {
                        actual.copy_from_slice(&data);
                    }
                }
                (actual, expected) => {
                    unreachable!("operation mismatch: {actual:?} vs {expected:?}");
                }
            }
        }
        result
    }

    fn pin(&self, high: bool) -> Result<(), MockError> {
        let step = self.next();
        assert!(
            matches!(step, Some(Step::Pin(..))),
            "expected pin: {step:?}"
        );
        let Some(Step::Pin(expected, result)) = step else {
            return Err(MockError);
        };
        assert_eq!(high, expected);
        result
    }

    fn delay(&self, ns: u32) {
        let step = self.next();
        assert!(
            matches!(step, Some(Step::Delay(..))),
            "expected delay: {step:?}"
        );
        if let Some(Step::Delay(expected)) = step {
            assert_eq!(ns, expected);
        }
    }
}

struct Spi(Script);
struct Pin(Script);
struct Delay(Script);

impl embedded_hal::spi::ErrorType for Spi {
    type Error = MockError;
}

impl embedded_hal::spi::SpiDevice for Spi {
    fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), MockError> {
        self.0.spi(operations)
    }
}

#[cfg(feature = "async")]
impl embedded_hal_async::spi::SpiDevice for Spi {
    async fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), MockError> {
        self.0.spi(operations)
    }
}

impl embedded_hal::digital::ErrorType for Pin {
    type Error = MockError;
}

impl embedded_hal::digital::OutputPin for Pin {
    fn set_low(&mut self) -> Result<(), MockError> {
        self.0.pin(false)
    }

    fn set_high(&mut self) -> Result<(), MockError> {
        self.0.pin(true)
    }
}

impl embedded_hal::delay::DelayNs for Delay {
    fn delay_ns(&mut self, ns: u32) {
        self.0.delay(ns);
    }
}

#[cfg(feature = "async")]
impl embedded_hal_async::delay::DelayNs for Delay {
    async fn delay_ns(&mut self, ns: u32) {
        self.0.delay(ns);
    }
}

macro_rules! primitive_tests {
    () => {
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
        fn interrupt_snapshot_ack_and_accumulation_ignore_summary() {
            let mut steps = exchange(
                &[0x20, 0xe7, 0xff, 0x5f],
                &[0, 0, 0x98, 0x40, 0x81, 0x12, 0xa0, 0x80],
            );
            steps.extend(exchange(&[0x20, 0xe7, 0xff, 0x5f], &[0; 8]));
            let (mut radio, mut delay, script) = setup(steps);
            let mut events = crate::packet::Events::default();
            let snapshot =
                run!(radio.poll_events_inner(InterruptClear::PACKET_RX, &mut events, &mut delay));
            assert_eq!(
                snapshot,
                Ok(InterruptStatus::from_bytes([
                    0, 0, 0x98, 0x40, 0x81, 0x12, 0xa0, 0x80
                ]))
            );
            assert!(
                run!(radio.poll_events_inner(InterruptClear::PACKET_RX, &mut events, &mut delay))
                    .is_ok()
            );
            assert!(events.fifo_fault && events.crc_error && events.packet_received);
            assert!(!events.packet_sent);
            script.done();
        }

        #[test]
        fn public_interrupt_api_rejects_reserved_ack_without_io() {
            let (mut radio, mut delay, script) = setup(vec![]);
            assert_eq!(
                run!(radio.get_int_status(
                    InterruptClear {
                        chip: 0x80,
                        ..InterruptClear::NONE
                    },
                    &mut delay
                )),
                Err(Error::InvalidConfig)
            );
            script.done();
            let (mut radio, mut delay, script) = setup(exchange(
                &[0x20, 0xff, 0xff, 0x7f],
                &[1, 2, 3, 4, 5, 6, 7, 8],
            ));
            assert_eq!(
                run!(radio.get_int_status(InterruptClear::NONE, &mut delay)),
                Ok(InterruptStatus::from_bytes([1, 2, 3, 4, 5, 6, 7, 8]))
            );
            script.done();
        }

        #[test]
        fn interrupt_errors_at_every_exchange_stage_do_not_invent_events() {
            let steps = exchange(&[0x20, 0xdf, 0xff, 0x5f], &[0; 8]);
            for index in 0..steps.len() {
                let mut failed = exchange(&[0x20, 0xdf, 0xff, 0x5f], &[0; 8]);
                let last = failed.remove(index);
                failed.truncate(index);
                failed.push(failing(last));
                let (mut radio, mut delay, script) = setup(failed);
                let mut events = crate::packet::Events::default();
                assert_eq!(
                    run!(radio.poll_events_inner(
                        InterruptClear::PACKET_TX,
                        &mut events,
                        &mut delay
                    )),
                    Err(Error::Spi(MockError))
                );
                assert!(!events.fifo_fault && !events.packet_sent);
                script.done();
            }
            let (mut radio, mut delay, script) = setup(vec![cts(0)]);
            assert_eq!(
                run!(radio.get_int_status(InterruptClear::NONE, &mut delay)),
                Err(Error::CtsTimeout)
            );
            script.done();
        }

        #[test]
        fn fifo_and_bootstrap_have_one_cs_scope_and_no_cts() {
            for len in [1, 64] {
                let payload = vec![0x44; len];
                let (mut radio, _, script) = setup(vec![
                    Step::Spi(vec![Wire::Write(vec![0])], Ok(())),
                    Step::Spi(
                        vec![Wire::Write(vec![0x66]), Wire::Write(payload.clone())],
                        Ok(()),
                    ),
                    Step::Spi(
                        vec![Wire::Write(vec![0x77]), Wire::Read(payload.clone())],
                        Ok(()),
                    ),
                ]);
                assert_eq!(run!(radio.bootstrap_nop_inner()), Ok(()));
                assert_eq!(run!(radio.write_tx_fifo_inner(&payload)), Ok(()));
                let mut buffer = vec![0; len];
                assert_eq!(run!(radio.read_rx_fifo_inner(&mut buffer)), Ok(()));
                assert_eq!(buffer, payload);
                script.done();
            }
        }

        #[test]
        fn direct_transfer_errors_stop_without_cts_or_retry() {
            let (mut radio, _, script) =
                setup(vec![Step::Spi(vec![Wire::Write(vec![0])], Err(MockError))]);
            assert_eq!(
                run!(radio.bootstrap_nop_inner()),
                Err(Error::Spi(MockError))
            );
            script.done();
            let (mut radio, _, script) = setup(vec![Step::Spi(
                vec![Wire::Write(vec![0x66]), Wire::Write(vec![1])],
                Err(MockError),
            )]);
            assert_eq!(
                run!(radio.write_tx_fifo_inner(&[1])),
                Err(Error::Spi(MockError))
            );
            script.done();
            let (mut radio, _, script) = setup(vec![Step::Spi(
                vec![Wire::Write(vec![0x77]), Wire::Read(vec![1])],
                Err(MockError),
            )]);
            assert_eq!(
                run!(radio.read_rx_fifo_inner(&mut [0])),
                Err(Error::Spi(MockError))
            );
            script.done();
        }

        #[test]
        fn invalid_fifo_lengths_do_not_touch_spi() {
            let (mut radio, _, script) = setup(vec![]);
            for len in [0, 65] {
                assert_eq!(
                    run!(radio.write_tx_fifo_inner(&vec![0; len])),
                    Err(Error::InvalidConfig)
                );
                assert_eq!(
                    run!(radio.read_rx_fifo_inner(&mut vec![0; len])),
                    Err(Error::InvalidConfig)
                );
            }
            script.done();
        }

        #[test]
        fn start_and_fifo_info_use_command_transport() {
            let mut steps = exchange(&[0x31, 0, 0x30, 0, 0, 0, 0], &[]);
            steps.extend(exchange(&[0x32, 0, 0, 0, 0, 0, 3, 3], &[]));
            for bits in 0..4 {
                steps.extend(exchange(&[0x15, bits], &[0, 64]));
            }
            let (mut radio, mut delay, script) = setup(steps);
            assert_eq!(run!(radio.start_tx_inner(&mut delay)), Ok(()));
            assert_eq!(run!(radio.start_rx_inner(&mut delay)), Ok(()));
            for reset in [
                crate::packet::FifoReset::None,
                crate::packet::FifoReset::Tx,
                crate::packet::FifoReset::Rx,
                crate::packet::FifoReset::Both,
            ] {
                assert_eq!(
                    run!(radio.fifo_info_inner(reset, &mut delay)),
                    Ok(crate::packet::FifoInfo {
                        rx_count: 0,
                        tx_space: 64
                    })
                );
            }
            script.done();
        }
    };
}

mod blocking {
    use super::*;
    use crate::blocking::Si446x;
    macro_rules! run {
        ($value:expr) => {
            $value
        };
    }
    primitive_tests!();
}

#[cfg(feature = "async")]
mod asynch {
    use super::*;
    use crate::asynch::Si446x;
    use std::{
        future::Future,
        pin::pin,
        task::{Context, Poll, Waker},
    };
    fn ready<F: Future>(future: F) -> F::Output {
        let mut context = Context::from_waker(Waker::noop());
        match pin!(future).poll(&mut context) {
            Poll::Ready(value) => value,
            Poll::Pending => unreachable!("mock unexpectedly suspended"),
        }
    }
    macro_rules! run {
        ($value:expr) => {
            ready($value)
        };
    }
    primitive_tests!();

    struct SuspendedSpi {
        script: Script,
        suspend_at: usize,
        calls: usize,
    }

    impl embedded_hal::spi::ErrorType for SuspendedSpi {
        type Error = MockError;
    }

    impl embedded_hal_async::spi::SpiDevice for SuspendedSpi {
        async fn transaction(
            &mut self,
            operations: &mut [Operation<'_, u8>],
        ) -> Result<(), MockError> {
            self.script.spi(operations)?;
            self.calls += 1;
            if self.calls == self.suspend_at {
                std::future::pending::<()>().await;
            }
            Ok(())
        }
    }

    #[test]
    fn cancelled_fifo_read_does_not_retry_or_run_cleanup() {
        let script = Script::new(vec![Step::Spi(
            vec![Wire::Write(vec![0x77]), Wire::Read(vec![0x44])],
            Ok(()),
        )]);
        let spi = SuspendedSpi {
            script: script.clone(),
            suspend_at: 1,
            calls: 0,
        };
        let mut radio = Si446x::new(spi, Pin(script.clone()));
        let mut buffer = [0];
        {
            let mut future = pin!(radio.read_rx_fifo_inner(&mut buffer));
            let mut context = Context::from_waker(Waker::noop());
            assert!(future.as_mut().poll(&mut context).is_pending());
        }
        script.done();
    }

    #[test]
    fn cancelled_interrupt_snapshot_does_not_fabricate_accumulated_events() {
        let script = Script::new(exchange(
            &[0x20, 0xdf, 0xff, 0x5f],
            &[0, 0, 0x20, 0, 0, 0, 0x20, 0],
        ));
        let spi = SuspendedSpi {
            script: script.clone(),
            suspend_at: 4,
            calls: 0,
        };
        let mut radio = Si446x::new(spi, Pin(script.clone()));
        let mut delay = Delay(script.clone());
        let mut events = crate::packet::Events::default();
        {
            let mut future =
                pin!(radio.poll_events_inner(InterruptClear::PACKET_TX, &mut events, &mut delay));
            let mut context = Context::from_waker(Waker::noop());
            assert!(future.as_mut().poll(&mut context).is_pending());
        }
        assert!(!events.packet_sent && !events.fifo_fault);
        script.done();
    }
}
