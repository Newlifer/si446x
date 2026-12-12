//! Validation of prepared, length-prefixed radio command streams.

use crate::protocol::opcode;

/// Structural error or unsupported record in a prepared command stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConfigurationError {
    /// No final zero-length terminator was found.
    MissingTerminator,
    /// A record exceeds the loader's 16-byte command buffer.
    InvalidLength {
        /// Byte offset of the record's length prefix.
        offset: usize,
        /// Encoded command length.
        length: u8,
    },
    /// A record's payload extends beyond the provided slice.
    Truncated {
        /// Byte offset of the record's length prefix.
        offset: usize,
    },
    /// Bytes follow the zero terminator.
    TrailingData {
        /// Byte offset immediately after the terminator.
        offset: usize,
    },
    /// A command cannot use the loader transport, or an expected command is malformed.
    InvalidCommand {
        /// Byte offset of the record's length prefix.
        offset: usize,
    },
}

/// A borrowed configuration stream with validated framing, without allocation.
///
/// Format: `[length, command bytes..., length, command bytes..., 0]`.
/// Records contain 1–255 opaque bytes. The final zero must be the last byte;
/// `[0]` is a valid empty stream. Opcodes and parameters are not validated.
/// Compatibility with the target chip, revision and board is the caller's
/// responsibility. Radio loaders separately check transport restrictions.
///
/// ```
/// use si446x::{Configuration, ConfigurationError};
///
/// // Set one property in group 0x20, then request READY state.
/// let bytes = [5, 0x11, 0x20, 1, 0, 3, 2, 0x34, 3, 0];
/// let config = Configuration::new(&bytes)?;
/// assert_eq!(config.commands().count(), 2);
/// # Ok::<(), ConfigurationError>(())
/// ```
#[derive(Debug, Clone, Copy)]
pub struct Configuration<'a> {
    bytes: &'a [u8],
}

impl<'a> Configuration<'a> {
    /// Validates framing only, without interpreting commands or touching hardware.
    pub fn new(bytes: &'a [u8]) -> Result<Self, ConfigurationError> {
        let mut offset = 0;
        while offset < bytes.len() {
            let length = bytes[offset];
            if length == 0 {
                if offset + 1 != bytes.len() {
                    return Err(ConfigurationError::TrailingData { offset: offset + 1 });
                }
                return Ok(Self { bytes });
            }
            let start = offset + 1;
            let count = usize::from(length);
            if count > bytes.len() - start {
                return Err(ConfigurationError::Truncated { offset });
            }
            let end = start + count;
            offset = end;
        }
        Err(ConfigurationError::MissingTerminator)
    }

    /// Returns the original stream, including prefixes and terminator.
    pub const fn as_bytes(self) -> &'a [u8] {
        self.bytes
    }

    /// Iterates over command payloads, excluding length prefixes and terminator.
    pub fn commands(self) -> impl Iterator<Item = &'a [u8]> {
        let mut bytes = self.bytes;
        core::iter::from_fn(move || {
            let length = usize::from(bytes[0]);
            if length == 0 {
                return None;
            }
            let payload = &bytes[1..1 + length];
            bytes = &bytes[1 + length..];
            Some(payload)
        })
    }

    /// Checks the normal command/CTS loader, not command parameters or RF settings.
    pub(crate) fn validate_loader(self) -> Result<(), ConfigurationError> {
        let mut offset = 0;
        for command in self.commands() {
            if command.len() > 16 {
                return Err(ConfigurationError::InvalidLength {
                    offset,
                    length: command.len() as u8,
                });
            }
            if matches!(
                command[0],
                opcode::READ_CMD_BUFF
                    | opcode::WRITE_TX_FIFO
                    | opcode::READ_RX_FIFO
                    | opcode::FRR_A_READ
                    | opcode::FRR_B_READ
                    | opcode::FRR_C_READ
                    | opcode::FRR_D_READ
            ) {
                return Err(ConfigurationError::InvalidCommand { offset });
            }
            offset += 1 + command.len();
        }
        Ok(())
    }
}
