//! Blocking state operations without a persistent state cache.
use super::*;
use crate::{Operation, PollBudget, RadioError, WaitPhase};

impl<SPI: SpiDevice<u8>, SDN: OutputPin> Si446x<SPI, SDN> {
    /// Reads the current state and channel in one REQUEST_DEVICE_STATE exchange.
    ///
    /// Unknown state codes are preserved in DeviceState; READY2 is recognized
    /// by DeviceState::state(). SPI access wakes a sleeping radio, so this is
    /// not a passive observation of sleep. No state or readiness is cached.
    /// The caller must have initialized the radio before using this operation.
    pub fn status<D: DelayNs>(
        &mut self,
        delay: &mut D,
    ) -> Result<DeviceState, RadioError<SPI::Error, SDN::Error>> {
        self.request_device_state_inner(delay).map_err(Into::into)
    }

    /// Requests SLEEP without a subsequent SPI access that would wake the radio.
    ///
    /// The caller must ensure the radio is configured and idle in READY; there
    /// is no cached-state guard or implicit stop of TX/RX. This waits for CTS
    /// before writing CHANGE_STATE(SLEEP), but performs no completion poll.
    /// Success confirms the request was written, not that SLEEP was reached.
    pub fn sleep<D: DelayNs>(
        &mut self,
        delay: &mut D,
    ) -> Result<(), RadioError<SPI::Error, SDN::Error>> {
        self.change_state_inner(State::Sleep, delay)
            .map_err(Into::into)
    }

    /// Wakes the radio through SPI, requests READY, and confirms that state.
    ///
    /// The caller must have configured the radio and completed a sleep request.
    /// This is not a stop/recovery operation for active TX/RX. No state guard
    /// is applied and the WDS profile is not reloaded or reset.
    /// The pre-command CTS read wakes the chip before CHANGE_STATE(READY).
    /// `budget` allows N state checks and at most N-1 delays, not a wall-clock
    /// deadline; CTS waits have their own budget. On error the physical state
    /// may be uncertain; no automatic recovery or state caching is performed.
    pub fn wake<D: DelayNs>(
        &mut self,
        budget: PollBudget,
        delay: &mut D,
    ) -> Result<(), RadioError<SPI::Error, SDN::Error>> {
        self.change_state_inner(State::Ready, delay)?;
        self.wait_ready_inner(Operation::Wake, budget, delay)
    }

    pub(super) fn wait_ready_inner<D: DelayNs>(
        &mut self,
        operation: Operation,
        budget: PollBudget,
        delay: &mut D,
    ) -> Result<(), RadioError<SPI::Error, SDN::Error>> {
        for attempt in 0..budget.max_attempts.get() {
            if self.request_device_state_inner(delay)?.state() == Some(State::Ready) {
                return Ok(());
            }
            if attempt + 1 < budget.max_attempts.get() {
                delay.delay_ns(budget.interval_ns);
            }
        }
        Err(RadioError::Timeout {
            operation,
            phase: WaitPhase::Ready,
        })
    }
}
