//! Shared operation budgets and high-level errors. No radio state is cached.
use crate::{Error, PartInfo, ProfileError};
use core::num::NonZeroU32;

/// Iteration budget; does not bound HAL call durations or wall-clock time.
#[derive(Debug, Clone, Copy)]
pub struct PollBudget {
    /// Maximum state checks per phase.
    pub max_attempts: NonZeroU32,
    /// Delay between checks; zero is allowed.
    pub interval_ns: u32,
}

/// High-level operation reporting an error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Operation {
    /// Configure and verify the radio.
    Configure,
    /// Wake the radio and confirm READY.
    Wake,
    /// Transmit one packet and confirm automatic READY.
    Send,
}

/// State/event being awaited.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WaitPhase {
    /// Confirmed READY state.
    Ready,
    /// Packet-handler PACKET_SENT event.
    PacketSent,
}

/// Errors returned by the implemented high-level blocking operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RadioError<SpiE, SdnE> {
    /// Low-level transport or pin error.
    Driver(Error<SpiE, SdnE>),
    /// Profile framing, loader or boot-sequence validation failure.
    Profile(ProfileError),
    /// Chip does not identify as Si4463-C2A.
    UnsupportedDevice {
        /// Complete identification reply.
        part: PartInfo,
    },
    /// Iteration budget exhausted (not a wall-clock deadline).
    Timeout {
        /// Operation in progress.
        operation: Operation,
        /// Phase whose budget was exhausted.
        phase: WaitPhase,
    },
    /// Payload is empty or exceeds the supported 64-byte FIFO.
    InvalidPayloadLength {
        /// Supplied payload length; WDS length is not read back.
        actual: usize,
    },
    /// A shared FIFO underflow/overflow fault was detected during TX.
    TxFifoFault,
    /// TX failed and the subsequent shutdown attempt also failed.
    RecoveryFailed {
        /// Operation whose recovery failed.
        operation: Operation,
        /// Original failure after TX might have started.
        original: CompletionCause<SpiE, SdnE>,
        /// Failure of the independent shutdown attempt.
        recovery: RecoveryError<SpiE, SdnE>,
    },
}

/// Original failure preserved when TX shutdown fails.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CompletionCause<SpiE, SdnE> {
    /// Low-level transport failure.
    Driver(Error<SpiE, SdnE>),
    /// Exhausted event/state polling budget.
    Timeout {
        /// Phase whose budget was exhausted.
        phase: WaitPhase,
    },
    /// Shared FIFO underflow/overflow fault.
    TxFifoFault,
}

impl<SpiE, SdnE> From<Error<SpiE, SdnE>> for CompletionCause<SpiE, SdnE> {
    fn from(error: Error<SpiE, SdnE>) -> Self {
        Self::Driver(error)
    }
}

/// Failure during an attempted hardware recovery.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RecoveryError<SpiE, SdnE> {
    /// Low-level failure (SDN for packet TX shutdown).
    Driver(Error<SpiE, SdnE>),
}

impl<SpiE, SdnE> From<Error<SpiE, SdnE>> for RadioError<SpiE, SdnE> {
    fn from(error: Error<SpiE, SdnE>) -> Self {
        Self::Driver(error)
    }
}
