//! One-shot packet TX for the trusted, fixed-length C2A WDS profile.
use super::*;
use crate::{
    CompletionCause, InterruptClear, Operation, PollBudget, RadioError, RecoveryError, WaitPhase,
    packet::{Events, FIFO_CAPACITY, FifoReset},
};

impl<SPI: SpiDevice<u8>, SDN: OutputPin> Si446x<SPI, SDN> {
    /// Transmits one complete payload and confirms automatic READY.
    ///
    /// The caller must ensure configured idle READY, split FIFO and a WDS
    /// fixed Field 1 length exactly equal to payload.len() (1..=64). Neither
    /// state nor WDS properties are validated or cached. No other consumer may
    /// acknowledge the operation's packet/FIFO events concurrently.
    /// TX uses channel 0, WDS length (TX_LEN=0), and automatic READY.
    /// Each PacketSent/Ready phase has up to N checks and N-1 delays from
    /// `budget`; CTS waits are independent. This is not a wall-clock deadline.
    /// Success confirms PACKET_SENT, READY and no detected FIFO fault, not
    /// delivery to another radio.
    ///
    /// Any failure after START_TX might have been sent causes one independent
    /// SDN-high shutdown attempt (20 us hold, pin left high). Configure again
    /// before further use, restoring SPI at the platform level if needed.
    /// RecoveryFailed preserves both errors; shutdown is then unconfirmed.
    /// Preparation errors before START_TX do not cause SDN shutdown; hardware
    /// configuration may still be partial. No state persists across calls.
    pub fn send<D: DelayNs>(
        &mut self,
        payload: &[u8],
        budget: PollBudget,
        delay: &mut D,
    ) -> Result<(), RadioError<SPI::Error, SDN::Error>> {
        if payload.is_empty() || payload.len() > FIFO_CAPACITY {
            return Err(RadioError::InvalidPayloadLength {
                actual: payload.len(),
            });
        }
        if self.inner.cts.max_attempts == 0 {
            return Err(Error::InvalidConfig.into());
        }
        // Discard the pre-clear snapshot of old events before starting TX.
        self.get_int_status_inner(InterruptClear::PACKET_TX, delay)?;
        self.fifo_info_inner(FifoReset::Tx, delay)?;
        self.write_tx_fifo_inner(payload)?;

        // From here even a failed/partial START_TX can mean active RF. Do not
        // attempt a manual READY transition (C2A no-patch TX FIFO erratum).
        match self.send_started_inner(budget, delay) {
            Ok(()) => Ok(()),
            Err(original) => {
                if let Err(error) = self.inner.sdn.set_high() {
                    return Err(RadioError::RecoveryFailed {
                        operation: Operation::Send,
                        original,
                        recovery: RecoveryError::Driver(Error::Sdn(error)),
                    });
                }
                delay.delay_us(20);
                Err(match original {
                    CompletionCause::Driver(error) => RadioError::Driver(error),
                    CompletionCause::Timeout { phase } => RadioError::Timeout {
                        operation: Operation::Send,
                        phase,
                    },
                    CompletionCause::TxFifoFault => RadioError::TxFifoFault,
                    // RX-only outcomes are never produced by send_started_inner.
                    CompletionCause::PacketCompleted => RadioError::Driver(Error::InvalidResponse),
                    CompletionCause::InvalidPacket => RadioError::InvalidPacket,
                    CompletionCause::RxFifoFault => RadioError::RxFifoFault,
                    CompletionCause::BufferTooSmall { required, actual } => {
                        RadioError::BufferTooSmall { required, actual }
                    }
                })
            }
        }
    }

    fn send_started_inner<D: DelayNs>(
        &mut self,
        budget: PollBudget,
        delay: &mut D,
    ) -> Result<(), CompletionCause<SPI::Error, SDN::Error>> {
        self.start_tx_inner(delay)?;
        delay.delay_ms(30);
        let mut events = Events::default();
        for attempt in 0..budget.max_attempts.get() {
            self.tx_snapshot_inner(&mut events, delay)?;
            if events.packet_sent {
                break;
            }
            if attempt + 1 == budget.max_attempts.get() {
                return Err(CompletionCause::Timeout {
                    phase: WaitPhase::PacketSent,
                });
            }
            delay.delay_ns(budget.interval_ns);
        }
        for attempt in 0..budget.max_attempts.get() {
            let state = self.request_device_state_inner(delay)?;
            // Final fault snapshot follows the state read, including the last
            // timeout iteration. A late fault takes priority over READY/timeout.
            self.tx_snapshot_inner(&mut events, delay)?;
            if state.state() == Some(State::Ready) {
                self.fifo_info_inner(FifoReset::Tx, delay)?;
                return Ok(());
            }
            if attempt + 1 < budget.max_attempts.get() {
                delay.delay_ns(budget.interval_ns);
            }
        }
        Err(CompletionCause::Timeout {
            phase: WaitPhase::Ready,
        })
    }

    fn tx_snapshot_inner<D: DelayNs>(
        &mut self,
        events: &mut Events,
        delay: &mut D,
    ) -> Result<(), CompletionCause<SPI::Error, SDN::Error>> {
        let snapshot = self.poll_events_inner(InterruptClear::PACKET_TX, events, delay)?;
        events.fifo_fault |= snapshot.chip_status & 0x20 != 0;
        if events.fifo_fault {
            return Err(CompletionCause::TxFifoFault);
        }
        Ok(())
    }
}
