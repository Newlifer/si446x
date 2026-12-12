//! Private I/O paths shared by public low-level wrappers and future high-level operations.
//! Internal calls must stay on these paths rather than re-entering public wrappers.

use super::*;
use crate::{
    Configuration, GetProperty, SetProperty,
    protocol::{command, opcode::READ_CMD_BUFF, response::is_cts_ready},
};
use embedded_hal::spi::Operation;

impl<SPI, SDN> Si446x<SPI, SDN>
where
    SPI: SpiDevice<u8>,
    SDN: OutputPin,
{
    pub(super) fn set_property_inner<D: DelayNs>(
        &mut self,
        group: u8,
        start: u8,
        values: &[u8],
        delay: &mut D,
    ) -> Result<(), Error<SPI::Error, SDN::Error>> {
        let (request, length) = SetProperty {
            group,
            start,
            values,
        }
        .encode()
        .ok_or(Error::InvalidConfig)?;
        self.command_inner(&request[..length], &mut [], delay)
    }

    pub(super) fn get_property_inner<D: DelayNs>(
        &mut self,
        group: u8,
        start: u8,
        values: &mut [u8],
        delay: &mut D,
    ) -> Result<(), Error<SPI::Error, SDN::Error>> {
        let count = u8::try_from(values.len()).map_err(|_| Error::InvalidConfig)?;
        let request = GetProperty {
            group,
            start,
            count,
        }
        .encode()
        .ok_or(Error::InvalidConfig)?;
        self.command_inner(&request, values, delay)
    }

    pub(super) fn load_configuration_inner<D: DelayNs>(
        &mut self,
        bytes: &[u8],
        delay: &mut D,
    ) -> Result<(), Error<SPI::Error, SDN::Error>> {
        let config = Configuration::new(bytes).map_err(Error::InvalidConfiguration)?;
        config
            .validate_loader()
            .map_err(Error::InvalidConfiguration)?;
        for request in config.commands() {
            if request == command::ChangeState(State::Sleep).encode() {
                self.change_state_inner(State::Sleep, delay)?;
            } else {
                self.command_inner(request, &mut [], delay)?;
            }
        }
        Ok(())
    }

    pub(super) fn gpio_pin_cfg_inner<D: DelayNs>(
        &mut self,
        config: GpioPinConfig,
        delay: &mut D,
    ) -> Result<GpioPinStatus, Error<SPI::Error, SDN::Error>> {
        let request = config.encode().ok_or(Error::InvalidConfig)?;
        let mut bytes = [0; GpioPinStatus::LEN];
        self.command_inner(&request, &mut bytes, delay)?;
        Ok(GpioPinStatus::from_bytes(bytes))
    }

    pub(super) fn change_state_inner<D: DelayNs>(
        &mut self,
        state: State,
        delay: &mut D,
    ) -> Result<(), Error<SPI::Error, SDN::Error>> {
        let request = command::ChangeState(state).encode();
        if state == State::Sleep {
            self.wait_cts_inner(delay)?;
            self.write_request(&request)
        } else {
            self.command_inner(&request, &mut [], delay)
        }
    }

    pub(super) fn request_device_state_inner<D: DelayNs>(
        &mut self,
        delay: &mut D,
    ) -> Result<DeviceState, Error<SPI::Error, SDN::Error>> {
        let mut bytes = [0; DeviceState::LEN];
        self.command_inner(&command::RequestDeviceState.encode(), &mut bytes, delay)?;
        Ok(DeviceState::from_bytes(bytes))
    }

    pub(super) fn power_up_inner<D: DelayNs>(
        &mut self,
        config: PowerUp,
        delay: &mut D,
    ) -> Result<(), Error<SPI::Error, SDN::Error>> {
        let request = config.encode().ok_or(Error::InvalidConfig)?;
        self.command_inner(&request, &mut [], delay)
    }

    pub(super) fn part_info_inner<D: DelayNs>(
        &mut self,
        delay: &mut D,
    ) -> Result<PartInfo, Error<SPI::Error, SDN::Error>> {
        let mut bytes = [0; PartInfo::LEN];
        self.command_inner(&command::PartInfo.encode(), &mut bytes, delay)?;
        Ok(PartInfo::from_bytes(bytes))
    }

    pub(super) fn func_info_inner<D: DelayNs>(
        &mut self,
        delay: &mut D,
    ) -> Result<FuncInfo, Error<SPI::Error, SDN::Error>> {
        let mut bytes = [0; FuncInfo::LEN];
        self.command_inner(&command::FuncInfo.encode(), &mut bytes, delay)?;
        Ok(FuncInfo::from_bytes(bytes))
    }

    pub(super) fn reset_inner<D: DelayNs>(
        &mut self,
        delay: &mut D,
    ) -> Result<(), Error<SPI::Error, SDN::Error>> {
        self.inner.sdn.set_high().map_err(Error::Sdn)?;
        delay.delay_us(20);
        self.inner.sdn.set_low().map_err(Error::Sdn)?;
        delay.delay_ms(20);
        Ok(())
    }

    pub(super) fn command_inner<D: DelayNs>(
        &mut self,
        request: &[u8],
        response: &mut [u8],
        delay: &mut D,
    ) -> Result<(), Error<SPI::Error, SDN::Error>> {
        if request.is_empty() {
            return Err(Error::InvalidCommand);
        }
        self.wait_cts_inner(delay)?;
        self.write_request(request)?;
        self.wait_cts_inner(delay)?;
        if !response.is_empty() {
            self.read_response(response)?;
        }
        Ok(())
    }

    pub(super) fn poll_cts_inner(&mut self) -> Result<bool, Error<SPI::Error, SDN::Error>> {
        let command = [READ_CMD_BUFF];
        let mut status = [0];
        self.inner
            .spi
            .transaction(&mut [Operation::Write(&command), Operation::Read(&mut status)])
            .map_err(Error::Spi)?;
        Ok(is_cts_ready(status[0]))
    }

    pub(super) fn wait_cts_inner<D: DelayNs>(
        &mut self,
        delay: &mut D,
    ) -> Result<(), Error<SPI::Error, SDN::Error>> {
        let config = self.inner.cts;
        if config.max_attempts == 0 {
            return Err(Error::InvalidConfig);
        }
        for attempt in 0..config.max_attempts {
            if self.poll_cts_inner()? {
                return Ok(());
            }
            if attempt + 1 < config.max_attempts {
                delay.delay_ns(config.poll_interval_ns);
            }
        }
        Err(Error::CtsTimeout)
    }

    fn write_request(&mut self, request: &[u8]) -> Result<(), Error<SPI::Error, SDN::Error>> {
        self.inner.spi.write(request).map_err(Error::Spi)
    }

    fn read_response(&mut self, response: &mut [u8]) -> Result<(), Error<SPI::Error, SDN::Error>> {
        let command = [READ_CMD_BUFF];
        let mut status = [0];
        self.inner
            .spi
            .transaction(&mut [
                Operation::Write(&command),
                Operation::Read(&mut status),
                Operation::Read(response),
            ])
            .map_err(Error::Spi)?;
        if is_cts_ready(status[0]) {
            Ok(())
        } else {
            Err(Error::InvalidResponse)
        }
    }
}

// These paths will be called by high-level operations; they remain private.
#[allow(dead_code, reason = "E3 primitives await high-level callers")]
impl<SPI: SpiDevice<u8>, SDN: OutputPin> Si446x<SPI, SDN> {
    pub(crate) fn get_int_status_inner<D: DelayNs>(
        &mut self,
        clear: crate::InterruptClear,
        delay: &mut D,
    ) -> Result<crate::InterruptStatus, Error<SPI::Error, SDN::Error>> {
        let request = clear.encode().ok_or(Error::InvalidConfig)?;
        let mut bytes = [0; crate::InterruptStatus::LEN];
        self.command_inner(&request, &mut bytes, delay)?;
        Ok(crate::InterruptStatus::from_bytes(bytes))
    }

    pub(crate) fn poll_events_inner<D: DelayNs>(
        &mut self,
        owned: crate::InterruptClear,
        events: &mut crate::packet::Events,
        delay: &mut D,
    ) -> Result<crate::InterruptStatus, Error<SPI::Error, SDN::Error>> {
        let snapshot = self.get_int_status_inner(owned, delay)?;
        events.observe(snapshot, owned);
        Ok(snapshot)
    }

    pub(crate) fn fifo_info_inner<D: DelayNs>(
        &mut self,
        reset: crate::packet::FifoReset,
        delay: &mut D,
    ) -> Result<crate::packet::FifoInfo, Error<SPI::Error, SDN::Error>> {
        let mut bytes = [0; 2];
        self.command_inner(&reset.encode(), &mut bytes, delay)?;
        Ok(crate::packet::FifoInfo::from_bytes(bytes))
    }

    pub(crate) fn start_tx_inner<D: DelayNs>(
        &mut self,
        delay: &mut D,
    ) -> Result<(), Error<SPI::Error, SDN::Error>> {
        self.command_inner(&crate::packet::start_tx(), &mut [], delay)
    }

    pub(crate) fn start_rx_inner<D: DelayNs>(
        &mut self,
        delay: &mut D,
    ) -> Result<(), Error<SPI::Error, SDN::Error>> {
        self.command_inner(&crate::packet::start_rx(), &mut [], delay)
    }

    // First SPI transaction after reset: deliberately no CTS poll.
    pub(crate) fn bootstrap_nop_inner(&mut self) -> Result<(), Error<SPI::Error, SDN::Error>> {
        self.write_request(&[crate::protocol::opcode::NOP])
    }

    // Direct FIFO operations use a single CS scope and no command/CTS framing.
    pub(crate) fn write_tx_fifo_inner(
        &mut self,
        payload: &[u8],
    ) -> Result<(), Error<SPI::Error, SDN::Error>> {
        if payload.is_empty() || payload.len() > crate::packet::FIFO_CAPACITY {
            return Err(Error::InvalidConfig);
        }
        self.inner
            .spi
            .transaction(&mut [
                Operation::Write(&[crate::protocol::opcode::WRITE_TX_FIFO]),
                Operation::Write(payload),
            ])
            .map_err(Error::Spi)
    }

    pub(crate) fn read_rx_fifo_inner(
        &mut self,
        payload: &mut [u8],
    ) -> Result<(), Error<SPI::Error, SDN::Error>> {
        if payload.is_empty() || payload.len() > crate::packet::FIFO_CAPACITY {
            return Err(Error::InvalidConfig);
        }
        self.inner
            .spi
            .transaction(&mut [
                Operation::Write(&[crate::protocol::opcode::READ_RX_FIFO]),
                Operation::Read(payload),
            ])
            .map_err(Error::Spi)
    }
}
