//! Blocking Si446x API

mod configure;
mod gpio;
mod receive;
mod send;
mod state;
mod transport;

use embedded_hal::{delay::DelayNs, digital::OutputPin, spi::SpiDevice};

use crate::{
    CtsConfig, DeviceState, FuncInfo, GpioPinConfig, GpioPinStatus, PartInfo, PowerUp, State,
    device::Device, error::Error,
};

/// Blocking Si446x driver.
pub struct Si446x<SPI, SDN> {
    inner: Device<SPI, SDN>,
}

impl<SPI, SDN> Si446x<SPI, SDN> {
    /// Creates a driver with the default CTS polling configuration.
    pub fn new(spi: SPI, sdn: SDN) -> Self {
        Self {
            inner: Device::new(spi, sdn),
        }
    }

    /// Releases the owned SPI device and SDN pin.
    pub fn release(self) -> (SPI, SDN) {
        self.inner.release()
    }

    /// Returns the active CTS polling configuration.
    pub const fn cts_config(&self) -> CtsConfig {
        self.inner.cts
    }

    /// Replaces the CTS polling configuration.
    pub fn set_cts_config(&mut self, config: CtsConfig) {
        self.inner.cts = config;
    }
}

impl<SPI, SDN> Si446x<SPI, SDN>
where
    SPI: SpiDevice<u8>,
    SDN: OutputPin,
{
    /// Writes 1–12 contiguous properties within a single group.
    ///
    /// Empty/oversized writes and group-boundary crossing return `InvalidConfig`
    /// before SPI I/O. Property IDs and values remain the caller's responsibility.
    pub fn set_property<D: DelayNs>(
        &mut self,
        group: u8,
        start: u8,
        values: &[u8],
        delay: &mut D,
    ) -> Result<(), Error<SPI::Error, SDN::Error>> {
        self.set_property_inner(group, start, values, delay)
    }

    /// Reads 1–16 contiguous properties into the caller's buffer.
    ///
    /// The buffer length determines the count. Invalid counts and group-boundary
    /// crossing return `InvalidConfig` before SPI I/O. Buffer contents are
    /// unspecified after a transport error.
    pub fn get_property<D: DelayNs>(
        &mut self,
        group: u8,
        start: u8,
        values: &mut [u8],
        delay: &mut D,
    ) -> Result<(), Error<SPI::Error, SDN::Error>> {
        self.get_property_inner(group, start, values, delay)
    }

    /// Validates and loads a WDS-style length-prefixed command stream.
    ///
    /// Checks framing and loader limits (1–16 byte records, no direct FIFO/FRR
    /// or READ_CMD_BUFF operations). Other command payloads are trusted WDS
    /// output; their parameters and target compatibility are not validated.
    ///
    /// The entire stream is validated before the first SPI operation. Commands
    /// execute in order, with CTS waits; response data is discarded. Does not
    /// implicitly reset or power up the radio. SPI/CTS failures stop loading,
    /// leaving earlier commands applied; reset and reinitialize before retrying
    /// if the state is uncertain. See [`crate::Configuration`] for the format and limits.
    /// `CHANGE_STATE(SLEEP)` skips the completion poll as in [`Self::change_state`].
    pub fn load_configuration<D: DelayNs>(
        &mut self,
        bytes: &[u8],
        delay: &mut D,
    ) -> Result<(), Error<SPI::Error, SDN::Error>> {
        self.load_configuration_inner(bytes, delay)
    }

    /// Configures GPIO/NIRQ/SDO pins and returns their current modes and levels.
    ///
    /// Invalid per-pin mode codes return `InvalidConfig` before SPI I/O.
    pub fn gpio_pin_cfg<D: DelayNs>(
        &mut self,
        config: GpioPinConfig,
        delay: &mut D,
    ) -> Result<GpioPinStatus, Error<SPI::Error, SDN::Error>> {
        self.gpio_pin_cfg_inner(config, delay)
    }

    /// Requests a state transition using previously configured radio parameters.
    ///
    /// CTS confirms command handling, not that the physical transition finished.
    /// Check [`Self::request_device_state`] for the current state; SPI traffic can
    /// wake a sleeping device. TX/RX require prior radio configuration.
    /// For `Sleep`, only the pre-command CTS wait is performed, so the driver
    /// does not immediately wake the radio with a completion poll. Returning
    /// success then confirms the write, not completion of the sleep transition.
    pub fn change_state<D: DelayNs>(
        &mut self,
        state: State,
        delay: &mut D,
    ) -> Result<(), Error<SPI::Error, SDN::Error>> {
        self.change_state_inner(state, delay)
    }

    /// Reads the current operating state and channel.
    ///
    /// The SPI request wakes a sleeping device into SPI_ACTIVE, so this cannot
    /// be used to observe it remaining asleep.
    pub fn request_device_state<D: DelayNs>(
        &mut self,
        delay: &mut D,
    ) -> Result<DeviceState, Error<SPI::Error, SDN::Error>> {
        self.request_device_state_inner(delay)
    }

    /// Boots the selected firmware image after hardware reset.
    ///
    /// Returns `InvalidConfig` without SPI I/O for an oscillator frequency
    /// outside 25–32 MHz. Waits for command completion, but does not configure
    /// radio properties or download a patch. See [`Self::command`] for error
    /// recovery behavior.
    ///
    /// ```no_run
    /// use embedded_hal::{delay::DelayNs, digital::OutputPin, spi::SpiDevice};
    /// use si446x::{Error, FuncInfo, PartInfo, PowerUp, blocking::Si446x};
    ///
    /// fn identify<SPI: SpiDevice<u8>, SDN: OutputPin, D: DelayNs>(
    ///     radio: &mut Si446x<SPI, SDN>,
    ///     delay: &mut D,
    /// ) -> Result<(PartInfo, FuncInfo), Error<SPI::Error, SDN::Error>> {
    ///     radio.reset(delay)?;
    ///     let config = PowerUp {
    ///         xo_frequency_hz: 30_000_000, // Must match the board oscillator.
    ///         ..PowerUp::default()
    ///     };
    ///     radio.power_up(config, delay)?;
    ///     Ok((radio.part_info(delay)?, radio.func_info(delay)?))
    /// }
    /// ```
    pub fn power_up<D: DelayNs>(
        &mut self,
        config: PowerUp,
        delay: &mut D,
    ) -> Result<(), Error<SPI::Error, SDN::Error>> {
        self.power_up_inner(config, delay)
    }

    /// Reads chip identification information.
    pub fn part_info<D: DelayNs>(
        &mut self,
        delay: &mut D,
    ) -> Result<PartInfo, Error<SPI::Error, SDN::Error>> {
        self.part_info_inner(delay)
    }

    /// Reads the currently loaded firmware information.
    pub fn func_info<D: DelayNs>(
        &mut self,
        delay: &mut D,
    ) -> Result<FuncInfo, Error<SPI::Error, SDN::Error>> {
        self.func_info_inner(delay)
    }

    /// Performs a hardware reset through the SDN pin.
    pub fn reset<D: DelayNs>(
        &mut self,
        delay: &mut D,
    ) -> Result<(), Error<SPI::Error, SDN::Error>> {
        self.reset_inner(delay)
    }

    /// Sends a raw command and reads its response after CTS becomes ready.
    ///
    /// Waits for CTS before writing the request and again before reading its
    /// response, including for commands with no response bytes. The attempt
    /// limit applies independently to each wait. Invalid inputs cause no SPI I/O.
    /// After a timeout, a subsequent call checks CTS again before sending.
    /// After an SPI error the request may have been partially sent; reset and
    /// reinitialize the radio if its state is uncertain. An error does not undo
    /// a command already sent, and response contents are unspecified on error.
    pub fn command<D: DelayNs>(
        &mut self,
        request: &[u8],
        response: &mut [u8],
        delay: &mut D,
    ) -> Result<(), Error<SPI::Error, SDN::Error>> {
        self.command_inner(request, response, delay)
    }

    /// Checks command readiness once.
    pub fn poll_cts(&mut self) -> Result<bool, Error<SPI::Error, SDN::Error>> {
        self.poll_cts_inner()
    }

    /// Polls command readiness until CTS is ready or the configured limit is reached.
    pub fn wait_cts<D: DelayNs>(
        &mut self,
        delay: &mut D,
    ) -> Result<(), Error<SPI::Error, SDN::Error>> {
        self.wait_cts_inner(delay)
    }
    /// Reads all interrupt groups and acknowledges only the selected events.
    ///
    /// Set bits in `clear` mean acknowledge. Reserved CHIP bit 7 is rejected
    /// before I/O. The response is a pre-clear snapshot, including unknown bits.
    /// An SPI error or async cancellation may lose events already acknowledged;
    /// this method provides no event queue or automatic recovery.
    pub fn get_int_status<D: DelayNs>(
        &mut self,
        clear: crate::InterruptClear,
        delay: &mut D,
    ) -> Result<crate::InterruptStatus, Error<SPI::Error, SDN::Error>> {
        self.get_int_status_inner(clear, delay)
    }
}
