//! GPIO configuration without a radio-state guard or state cache.
use super::*;
use crate::{GpioConfig, GpioStatus, RadioError};

impl<SPI: SpiDevice<u8>, SDN: OutputPin> Si446x<SPI, SDN> {
    /// Configures GPIO0–3 and returns the actual mux selections and pin levels.
    ///
    /// The caller ensures configured idle READY; no state check/cache is used.
    /// Invalid Raw modes return InvalidGpioConfig before I/O. Unchanged keeps
    /// the mux but explicitly applies pull_up. The shared drive strength always
    /// applies to all output drivers, including NIRQ/SDO. Their mux selections
    /// are preserved with DONOTHING; their weak pull-ups are disabled by this
    /// command. Use low-level gpio_pin_cfg for explicit NIRQ/SDO control.
    /// PinStatus reports mode/level, not pull-up readback. Assigning a signal
    /// does not enable its radio feature (for example WUT or Direct OOK).
    /// Transport errors return Driver without automatic recovery.
    pub fn configure_gpio<D: DelayNs>(
        &mut self,
        config: GpioConfig,
        delay: &mut D,
    ) -> Result<GpioStatus, RadioError<SPI::Error, SDN::Error>> {
        let raw = config.to_raw().ok_or(RadioError::InvalidGpioConfig)?;
        self.gpio_pin_cfg_inner(raw, delay)
            .map(GpioStatus::from)
            .map_err(Into::into)
    }
}
