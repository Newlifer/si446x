//! One-shot RX with local events and a single completion phase; no state cache.
use super::*;
use crate::{
    CompletionCause, InterruptClear, Operation, PacketInfo, PollBudget, RadioError, RecoveryError,
    WaitPhase,
    packet::{Events, FIFO_CAPACITY, FifoReset},
};

impl<SPI: SpiDevice<u8>, SDN: OutputPin> Si446x<SPI, SDN> {
    /// Receives one packet, confirms READY, reads its FIFO count, and cleans up.
    ///
    /// The caller ensures configured idle READY and a trusted WDS fixed-length
    /// packet of 1..=64 bytes, split FIFO and primary CRC or no CRC. No state,
    /// packet metadata or property readback is used. FIFO count determines len;
    /// equality to the WDS length is not checked. Other consumers must not ACK
    /// the operation's packet/FIFO events concurrently. TX is not permitted as
    /// an automatic next state in the trusted profile.
    ///
    /// Each PacketReceived/Ready phase has up to N checks and N-1 delays from
    /// `budget`, independent of CTS; this is not a wall-clock deadline.
    /// Fault beats CRC error, packet received and timeout. A late packet never
    /// turns an already selected timeout into success.
    /// After an event/timeout, one completion stops RX, confirms READY and
    /// resets RX FIFO (both FIFOs for a fault), with final pending/count checks.
    /// BufferTooSmall after reception also completes cleanup before returning.
    /// An empty buffer is rejected before I/O with required=1.
    ///
    /// Driver errors before completion leave hardware uncertain without cleanup.
    /// Any failure within completion returns RecoveryFailed and stops further
    /// I/O. There is no SDN fallback or automatic retry; restore SPI if needed
    /// and configure again. After any error, buffer contents are not a packet.
    pub fn receive<D: DelayNs>(
        &mut self,
        buffer: &mut [u8],
        budget: PollBudget,
        delay: &mut D,
    ) -> Result<PacketInfo, RadioError<SPI::Error, SDN::Error>> {
        if buffer.is_empty() {
            return Err(RadioError::BufferTooSmall {
                required: 1,
                actual: 0,
            });
        }
        if self.inner.cts.max_attempts == 0 {
            return Err(Error::InvalidConfig.into());
        }
        self.get_int_status_inner(InterruptClear::PACKET_RX, delay)?;
        self.fifo_info_inner(FifoReset::Rx, delay)?;
        self.start_rx_inner(delay)?;
        let mut events = Events::default();
        let mut cause = CompletionCause::Timeout {
            phase: WaitPhase::PacketReceived,
        };
        for attempt in 0..budget.max_attempts.get() {
            self.rx_snapshot_inner(&mut events, delay)?;
            if events.fifo_fault {
                cause = CompletionCause::RxFifoFault;
                break;
            }
            if events.crc_error {
                cause = CompletionCause::InvalidPacket;
                break;
            }
            if events.packet_received {
                cause = CompletionCause::PacketCompleted;
                break;
            }
            if attempt + 1 < budget.max_attempts.get() {
                delay.delay_ns(budget.interval_ns);
            }
        }
        let length = match self.rx_complete_inner(buffer, budget, &mut cause, &mut events, delay) {
            Ok(length) => length,
            Err(recovery) => {
                return Err(RadioError::RecoveryFailed {
                    operation: Operation::Receive,
                    original: cause,
                    recovery,
                });
            }
        };
        match cause {
            CompletionCause::PacketCompleted => Ok(PacketInfo { len: length }),
            CompletionCause::Timeout { phase } => Err(RadioError::Timeout {
                operation: Operation::Receive,
                phase,
            }),
            CompletionCause::InvalidPacket => Err(RadioError::InvalidPacket),
            CompletionCause::RxFifoFault => Err(RadioError::RxFifoFault),
            CompletionCause::BufferTooSmall { required, actual } => {
                Err(RadioError::BufferTooSmall { required, actual })
            }
            CompletionCause::Driver(error) => Err(RadioError::Driver(error)),
            CompletionCause::TxFifoFault => Err(RadioError::TxFifoFault),
        }
    }

    fn rx_snapshot_inner<D: DelayNs>(
        &mut self,
        events: &mut Events,
        delay: &mut D,
    ) -> Result<(), Error<SPI::Error, SDN::Error>> {
        let snapshot = self.poll_events_inner(InterruptClear::PACKET_RX, events, delay)?;
        events.fifo_fault |= snapshot.chip_status & 0x20 != 0;
        Ok(())
    }

    fn rx_complete_inner<D: DelayNs>(
        &mut self,
        buffer: &mut [u8],
        budget: PollBudget,
        cause: &mut CompletionCause<SPI::Error, SDN::Error>,
        events: &mut Events,
        delay: &mut D,
    ) -> Result<usize, RecoveryError<SPI::Error, SDN::Error>> {
        let driver = RecoveryError::Driver;
        // RX never enters TX under the trusted profile; a manual READY is safe
        // here and necessary for a software receive timeout.
        self.change_state_inner(State::Ready, delay)
            .map_err(driver)?;
        let mut ready = false;
        for attempt in 0..budget.max_attempts.get() {
            ready = self
                .request_device_state_inner(delay)
                .map_err(driver)?
                .state()
                == Some(State::Ready);
            if ready {
                break;
            }
            if attempt + 1 < budget.max_attempts.get() {
                delay.delay_ns(budget.interval_ns);
            }
        }
        if !ready {
            return Err(RecoveryError::ReadyTimeout);
        }
        self.rx_snapshot_inner(events, delay).map_err(driver)?;
        upgrade(cause, events);
        let mut length = 0;
        if matches!(cause, CompletionCause::PacketCompleted) {
            length = usize::from(
                self.fifo_info_inner(FifoReset::None, delay)
                    .map_err(driver)?
                    .rx_count,
            );
            if !(1..=FIFO_CAPACITY).contains(&length) {
                *cause = CompletionCause::RxFifoFault;
            } else if length > buffer.len() {
                *cause = CompletionCause::BufferTooSmall {
                    required: length,
                    actual: buffer.len(),
                };
            } else {
                self.read_rx_fifo_inner(&mut buffer[..length])
                    .map_err(driver)?;
                self.rx_snapshot_inner(events, delay).map_err(driver)?;
                upgrade(cause, events);
            }
        }
        let reset = if matches!(cause, CompletionCause::RxFifoFault) {
            FifoReset::Both
        } else {
            FifoReset::Rx
        };
        self.fifo_info_inner(reset, delay).map_err(driver)?;
        // The ACK reply contains old pending: do not mistake it for residual
        // events. A separate snapshot verifies what remains after cleanup.
        self.get_int_status_inner(InterruptClear::PACKET_RX, delay)
            .map_err(driver)?;
        let final_status = self
            .get_int_status_inner(InterruptClear::NONE, delay)
            .map_err(driver)?;
        if final_status.chip_status & 0x20 != 0
            || final_status.chip_pending & 0x20 != 0
            || final_status.ph_pending & 0x18 != 0
        {
            return Err(driver(Error::InvalidResponse));
        }
        if self
            .fifo_info_inner(FifoReset::None, delay)
            .map_err(driver)?
            .rx_count
            != 0
        {
            return Err(driver(Error::InvalidResponse));
        }
        Ok(length)
    }
}

fn upgrade<SpiE, SdnE>(cause: &mut CompletionCause<SpiE, SdnE>, events: &Events) {
    if events.fifo_fault {
        *cause = CompletionCause::RxFifoFault;
    } else if events.crc_error && !matches!(cause, CompletionCause::RxFifoFault) {
        *cause = CompletionCause::InvalidPacket;
    }
}
