//! High-level GPIO0–GPIO3 configuration for Si4463-C2A, without cached state.
//!
//! ```no_run
//! use embedded_hal::{delay::DelayNs, digital::OutputPin, spi::SpiDevice};
//! use si446x::{blocking::Si446x, GpioConfig, GpioFunction, PinMode, RadioError};
//! fn configure_pins<SPI: SpiDevice<u8>, SDN: OutputPin, D: DelayNs>(
//!     radio: &mut Si446x<SPI, SDN>, delay: &mut D,
//! ) -> Result<(), RadioError<SPI::Error, SDN::Error>> {
//!     // The caller has configured the radio and ensured idle READY.
//!     let mut config = GpioConfig::default();
//!     config.pins[0].mode = PinMode::Input;
//!     config.pins[1].mode = PinMode::Output { function: GpioFunction::Cts };
//!     let status = radio.configure_gpio(config, delay)?;
//!     // status.pins contains actual modes and sampled levels, not pull-ups.
//!     let _ = status;
//!     Ok(())
//! }
//! ```
use crate::{DriveStrength, GpioPinConfig, GpioPinStatus, PinConfig, PinStatus};

/// GPIO0 through GPIO3 settings and the shared output drive strength.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct GpioConfig {
    /// Settings ordered GPIO0, GPIO1, GPIO2, GPIO3.
    pub pins: [GpioPinSettings; 4],
    /// Shared drive strength, applied also to NIRQ/SDO output drivers.
    pub drive_strength: DriveStrength,
}

/// Mux and explicit weak pull-up setting for one radio GPIO.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct GpioPinSettings {
    /// Pin function or electrical mode.
    pub mode: PinMode,
    /// Weak pull-up enable, applied even when mode is Unchanged.
    pub pull_up: bool,
}

/// GPIO electrical mode or signal assignment.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PinMode {
    /// Keep the mux selection; pull_up is still applied explicitly.
    #[default]
    Unchanged,
    /// Disable input/output drivers (tri-state).
    Disabled,
    /// CMOS input; selecting a direct data source requires separate settings.
    Input,
    /// Assign a radio signal or a documented raw mode code.
    Output {
        /// Function to assign.
        function: GpioFunction,
    },
    /// Constant low output.
    DriveLow,
    /// Constant high output.
    DriveHigh,
}

/// Named GPIO signals or an explicit C2A GPIO mode code.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GpioFunction {
    /// Clear-to-send output.
    Cts,
    /// SPI serial data output on a GPIO (not the dedicated SDO pin).
    Sdo,
    /// Power-on reset indication.
    PowerOnReset,
    /// Wake-up timer output; this does not enable the timer.
    WakeupTimer,
    /// TX data output, not the Direct OOK data input.
    TxData,
    /// Re-timed RX data output.
    RxData,
    /// Valid preamble indication.
    ValidPreamble,
    /// Sync detection indication.
    SyncDetect,
    /// Clear channel assessment signal.
    Cca,
    /// TX state indication.
    TxState,
    /// RX state indication.
    RxState,
    /// RX FIFO threshold indication.
    RxFifoFull,
    /// TX FIFO threshold indication.
    TxFifoEmpty,
    /// Low-battery indication.
    LowBattery,
    /// Documented GPIO0–3 mode code: 0–29 or 31–39. Other values are rejected.
    /// The code may select a non-output mode; this does not bypass validation.
    Raw(u8),
}

/// Real mux selections, sampled pin levels and shared drive strength.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GpioStatus {
    /// GPIO0 through GPIO3. Raw mode codes, including unknown replies, are kept.
    pub pins: [PinStatus; 4],
    /// Shared drive strength decoded from the command response.
    pub drive_strength: DriveStrength,
}

impl GpioConfig {
    pub(crate) fn to_raw(self) -> Option<GpioPinConfig> {
        let gpio = self.pins.map(|pin| PinConfig {
            mode: match pin.mode {
                PinMode::Unchanged => 0,
                PinMode::Disabled => 1,
                PinMode::DriveLow => 2,
                PinMode::DriveHigh => 3,
                PinMode::Input => 4,
                PinMode::Output { function } => match function {
                    GpioFunction::Cts => 8,
                    GpioFunction::Sdo => 11,
                    GpioFunction::PowerOnReset => 12,
                    GpioFunction::WakeupTimer => 14,
                    GpioFunction::TxData => 19,
                    GpioFunction::RxData => 20,
                    GpioFunction::ValidPreamble => 24,
                    GpioFunction::SyncDetect => 26,
                    GpioFunction::Cca => 27,
                    GpioFunction::TxState => 32,
                    GpioFunction::RxState => 33,
                    GpioFunction::RxFifoFull => 34,
                    GpioFunction::TxFifoEmpty => 35,
                    GpioFunction::LowBattery => 36,
                    GpioFunction::Raw(code) => code,
                },
            },
            pull_up: pin.pull_up,
        });
        let raw = GpioPinConfig {
            gpio,
            drive_strength: self.drive_strength,
            nirq: PinConfig::UNCHANGED,
            sdo: PinConfig::UNCHANGED,
        };
        // Reuse the low-level per-pin sets; do not mask invalid Raw codes.
        raw.encode()?;
        Some(raw)
    }
}

impl From<GpioPinStatus> for GpioStatus {
    fn from(raw: GpioPinStatus) -> Self {
        Self {
            pins: raw.gpio,
            drive_strength: raw.drive_strength,
        }
    }
}
