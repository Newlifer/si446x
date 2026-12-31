#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]
//! An allocation-free driver for Silicon Labs Si446x radios.

#[cfg(feature = "async")]
pub mod asynch;
pub mod blocking;
pub mod configuration;
mod device;
#[allow(
    dead_code,
    reason = "E3 primitives are consumed by subsequent high-level operations"
)]
mod packet;
#[cfg(test)]
extern crate std;
pub mod error;
pub mod gpio;
pub use gpio::{GpioConfig, GpioFunction, GpioPinSettings, GpioStatus, PinMode};
#[cfg(test)]
#[allow(
    dead_code,
    reason = "shared scripted mock includes helpers for other transport scenarios"
)]
mod primitive_tests;
pub mod profile;
pub mod protocol;
pub mod radio;
pub use profile::{ProfileError, RadioProfile};
pub use radio::{
    CompletionCause, Operation, PacketInfo, PollBudget, RadioError, RecoveryError, WaitPhase,
};

pub use configuration::{Configuration, ConfigurationError};
pub use device::CtsConfig;
pub use error::Error;
pub use protocol::{
    command::{BootFunction, GetProperty, InterruptClear, PowerUp, SetProperty},
    gpio::{DriveStrength, GpioPinConfig, PinConfig},
    response::{DeviceState, FuncInfo, GpioPinStatus, InterruptStatus, PartInfo, PinStatus},
    state::State,
};
