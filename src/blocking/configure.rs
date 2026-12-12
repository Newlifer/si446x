//! C2A configure without a persistent state cache.
use super::*;
use crate::{BootFunction, Operation, PollBudget, RadioError, RadioProfile, WaitPhase};

impl<SPI: SpiDevice<u8>, SDN: OutputPin> Si446x<SPI, SDN> {
    /// Resets and configures an unpatched Si4463-C2A using trusted WDS settings.
    ///
    /// The platform must keep the first bootstrap NSEL-low transaction below
    /// 4 ms; this generic driver cannot measure or guarantee that timing.
    /// `budget` allows N READY checks and at most N-1 delays, not a wall-clock
    /// deadline. CTS waits use the independent CTS configuration.
    /// Success confirms profile loading, identification and READY. Packet/RF
    /// properties are not read back or validated. The caller guarantees that
    /// WDS settings suit the intended packet operations and board.
    /// No profile or radio state is retained. After an
    /// I/O error, configuration may be partial; restore an unusable SPI device
    /// at the platform level before retrying configure.
    pub fn configure<D: DelayNs>(
        &mut self,
        profile: &RadioProfile<'_>,
        budget: PollBudget,
        delay: &mut D,
    ) -> Result<PartInfo, RadioError<SPI::Error, SDN::Error>> {
        let commands = profile.validate().map_err(RadioError::Profile)?;
        if self.inner.cts.max_attempts == 0 {
            return Err(Error::InvalidConfig.into());
        }
        self.reset_inner(delay)?;
        self.bootstrap_nop_inner()?;
        self.power_up_inner(
            PowerUp {
                function: BootFunction::MainApplication,
                patch: false,
                xo_frequency_hz: profile.xo_frequency_hz,
            },
            delay,
        )?;
        let part = self.part_info_inner(delay)?;
        if part.part != 0x4463 || part.rom_id != 6 {
            return Err(RadioError::UnsupportedDevice { part });
        }
        for request in commands.commands() {
            self.command_inner(request, &mut [], delay)?;
        }
        self.change_state_inner(State::Ready, delay)?;
        for attempt in 0..budget.max_attempts.get() {
            if self.request_device_state_inner(delay)?.state() == Some(State::Ready) {
                // Apply the FIFO mode only after READY is confirmed.
                self.fifo_info_inner(crate::packet::FifoReset::Both, delay)?;
                return Ok(part);
            }
            if attempt + 1 < budget.max_attempts.get() {
                delay.delay_ns(budget.interval_ns);
            }
        }
        Err(RadioError::Timeout {
            operation: Operation::Configure,
            phase: WaitPhase::Ready,
        })
    }
}
