//! Trusted WDS profiles and structural validation without I/O.
use crate::{Configuration, ConfigurationError, protocol::opcode};

/// Borrowed WDS settings; no RF parameters are calculated by the driver.
#[derive(Debug, Clone, Copy)]
pub struct RadioProfile<'a> {
    /// Board oscillator frequency in Hz, 25 through 32 MHz.
    pub xo_frequency_hz: u32,
    /// Length-prefixed commands after POWER_UP, including the final zero.
    pub commands: &'a [u8],
}

/// Invalid profile structure or unsupported configure boot sequence.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProfileError {
    /// Oscillator frequency outside the supported range.
    InvalidXoFrequency,
    /// Bootloader, patch, or reserved boot options requested.
    UnsupportedBootOptions,
    /// The WDS export does not start with POWER_UP.
    MissingPowerUp,
    /// Malformed framing or a record unsupported by the command loader.
    InvalidCommandStream(ConfigurationError),
    /// A command interferes with the configure lifecycle.
    UnsupportedProfile,
}

impl<'a> RadioProfile<'a> {
    /// Parses a WDS export beginning with an unpatched main-application POWER_UP.
    /// Validates framing, loader limits, boot options and XO, and
    /// rejects lifecycle commands. Other WDS command payloads are trusted;
    /// RF correctness and compatibility with the board are not validated.
    /// No packet metadata is required and configure performs no property readback.
    ///
    /// ```
    /// use si446x::RadioProfile;
    /// # fn example(wds_export: &[u8]) -> Result<(), si446x::ProfileError> {
    /// let profile = RadioProfile::from_wds(wds_export)?;
    /// // Pass &profile to blocking::Si446x::configure().
    /// # let _ = profile;
    /// # Ok(())
    /// # }
    /// ```
    pub fn from_wds(bytes: &'a [u8]) -> Result<Self, ProfileError> {
        if bytes.len() < 2 || bytes[0] == 0 || bytes[1] != opcode::POWER_UP {
            return Err(ProfileError::MissingPowerUp);
        }
        if bytes[0] != 7 || bytes.len() < 8 {
            return Err(ProfileError::InvalidCommandStream(
                ConfigurationError::InvalidCommand { offset: 0 },
            ));
        }
        if bytes[2] != 1 || bytes[3] != 0 {
            return Err(ProfileError::UnsupportedBootOptions);
        }
        let profile = Self {
            xo_frequency_hz: u32::from_be_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]),
            commands: &bytes[8..],
        };
        profile.validate()?;
        Ok(profile)
    }

    pub(crate) fn validate(&self) -> Result<Configuration<'a>, ProfileError> {
        if !(25_000_000..=32_000_000).contains(&self.xo_frequency_hz) {
            return Err(ProfileError::InvalidXoFrequency);
        }
        let config =
            Configuration::new(self.commands).map_err(ProfileError::InvalidCommandStream)?;
        config
            .validate_loader()
            .map_err(ProfileError::InvalidCommandStream)?;
        // Only lifecycle restrictions are interpreted; other WDS payloads are trusted.
        for command in config.commands() {
            if matches!(command[0], 0x02 | 0x04 | 0x31 | 0x32 | 0x34 | 0x36 | 0x37) {
                return Err(ProfileError::UnsupportedProfile);
            }
        }
        Ok(config)
    }
}
