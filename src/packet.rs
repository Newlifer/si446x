//! C2A packet primitives; wire layouts are recorded in API10_C2A_TABLES.md.
//! No state cache, interrupt enables, or high-level recovery lives here.

use crate::{InterruptClear, InterruptStatus, protocol::opcode};

pub(crate) const FIFO_CAPACITY: usize = 64;

#[derive(Clone, Copy)]
pub(crate) enum FifoReset {
    None,
    Tx,
    Rx,
    Both,
}

impl FifoReset {
    pub(crate) const fn encode(self) -> [u8; 2] {
        [
            opcode::FIFO_INFO,
            match self {
                Self::None => 0,
                Self::Tx => 1,
                Self::Rx => 2,
                Self::Both => 3,
            },
        ]
    }
}

#[derive(Debug, PartialEq, Eq)]
pub(crate) struct FifoInfo {
    pub(crate) rx_count: u8,
    pub(crate) tx_space: u8,
}

impl FifoInfo {
    pub(crate) const fn from_bytes(bytes: [u8; 2]) -> Self {
        Self {
            rx_count: bytes[0],
            tx_space: bytes[1],
        }
    }
}

// Complete parameter sets avoid retaining WUT/repeat/length settings from a
// previous operation. Length zero selects WDS fields, not an empty packet.
pub(crate) const fn start_tx() -> [u8; 7] {
    [opcode::START_TX, 0, 0x30, 0, 0, 0, 0]
}

pub(crate) const fn start_rx() -> [u8; 8] {
    [opcode::START_RX, 0, 0, 0, 0, 0, 3, 3]
}

/// Local to one operation; never retained as radio state or readiness.
#[derive(Debug, Default)]
pub(crate) struct Events {
    pub(crate) packet_sent: bool,
    pub(crate) packet_received: bool,
    pub(crate) crc_error: bool,
    pub(crate) fifo_fault: bool,
}

impl Events {
    // Consume only owned pending bits. Current STATUS is checked separately at
    // completion: an acknowledged pre-clear PEND is not residual STATUS.
    pub(crate) fn observe(&mut self, snapshot: InterruptStatus, owned: InterruptClear) {
        let ph = snapshot.ph_pending & owned.ph;
        self.packet_sent |= ph & 0x20 != 0;
        self.packet_received |= ph & 0x10 != 0;
        self.crc_error |= ph & 0x08 != 0;
        self.fifo_fault |= snapshot.chip_pending & owned.chip & 0x20 != 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wire_layouts_clear_reserved_bits_and_select_wds_lengths() {
        assert_eq!(start_tx(), [0x31, 0, 0x30, 0, 0, 0, 0]);
        assert_eq!(start_rx(), [0x32, 0, 0, 0, 0, 0, 3, 3]);
        for (reset, bits) in [
            (FifoReset::None, 0),
            (FifoReset::Tx, 1),
            (FifoReset::Rx, 2),
            (FifoReset::Both, 3),
        ] {
            assert_eq!(reset.encode(), [0x15, bits]);
        }
        assert_eq!(
            FifoInfo::from_bytes([12, 64]),
            FifoInfo {
                rx_count: 12,
                tx_space: 64
            }
        );
    }

    #[test]
    fn events_survive_ack_and_ignore_summary_and_unowned_sources() {
        let mut events = Events::default();
        events.observe(
            InterruptStatus::from_bytes([0, 0, 0xff, 0, 0xff, 0, 0xff, 0]),
            InterruptClear::PACKET_TX,
        );
        events.observe(
            InterruptStatus::from_bytes([0; 8]),
            InterruptClear::PACKET_TX,
        );
        assert!(events.packet_sent && events.fifo_fault);
        assert!(!events.crc_error && !events.packet_received);
        events.observe(
            InterruptStatus::from_bytes([0, 0, 0x18, 0, 0, 0, 0, 0]),
            InterruptClear::PACKET_RX,
        );
        assert!(events.crc_error && events.packet_received && events.fifo_fault);
    }
}
