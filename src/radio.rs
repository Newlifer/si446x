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
    /// Receive one packet and complete RX cleanup.
    Receive,
}

/// State/event being awaited.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WaitPhase {
    /// Confirmed READY state.
    Ready,
    /// Packet-handler PACKET_SENT event.
    PacketSent,
    /// Packet-handler PACKET_RX event.
    PacketReceived,
}

/// Received payload information; no CRC bytes are included.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PacketInfo {
    /// Number of bytes read from RX FIFO.
    pub len: usize,
}

/// Errors returned by the implemented high-level blocking operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RadioError<SpiE, SdnE> {
    /// Low-level transport or pin error.
    Driver(Error<SpiE, SdnE>),
    /// Profile framing, loader or boot-sequence validation failure.
    Profile(ProfileError),
    /// A GPIO mode is not documented for the selected radio GPIO.
    InvalidGpioConfig,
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
    /// A shared FIFO fault or an invalid RX FIFO count was detected.
    RxFifoFault,
    /// The packet handler reported a primary CRC error.
    InvalidPacket,
    /// The caller's buffer cannot hold the received payload.
    BufferTooSmall {
        /// Received FIFO count (one for an empty buffer rejected before I/O).
        required: usize,
        /// Supplied buffer capacity.
        actual: usize,
    },
    /// A required completion or hardware recovery failed.
    RecoveryFailed {
        /// Operation whose recovery failed.
        operation: Operation,
        /// Outcome selected before completion failed.
        original: CompletionCause<SpiE, SdnE>,
        /// Failure of RX completion or TX shutdown.
        recovery: RecoveryError<SpiE, SdnE>,
    },
}

/// Selected outcome preserved when completion or recovery fails.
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
    /// A packet was received; completion must still succeed.
    PacketCompleted,
    /// Primary CRC error.
    InvalidPacket,
    /// Shared FIFO fault or invalid RX count.
    RxFifoFault,
    /// Received data exceeds the caller's buffer capacity.
    BufferTooSmall {
        /// Received byte count.
        required: usize,
        /// Supplied capacity.
        actual: usize,
    },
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
    /// RX completion exhausted its READY budget.
    ReadyTimeout,
}

impl<SpiE, SdnE> From<Error<SpiE, SdnE>> for RadioError<SpiE, SdnE> {
    fn from(error: Error<SpiE, SdnE>) -> Self {
        Self::Driver(error)
    }
}
