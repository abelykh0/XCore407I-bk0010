//! DP83848 10/100-Mbit/s Ethernet PHY register definitions.
//!
//! This describes the external PHY's Clause 22 MDIO register map. MDIO
//! transactions themselves are performed by the STM32 MAC driver.

/// Standard IEEE 802.3 Clause 22 registers.
pub(super) mod register {
    pub const BASIC_CONTROL: u8 = 0x00;
    /// Link and autonegotiation-complete status bits are latch-low.
    pub const BASIC_STATUS: u8 = 0x01;
    pub const PHY_ID1: u8 = 0x02;
    pub const PHY_ID2: u8 = 0x03;
    pub const AUTO_NEGOTIATION_ADVERTISEMENT: u8 = 0x04;
    pub const AUTO_NEGOTIATION_PARTNER_ABILITY: u8 = 0x05;
    pub const AUTO_NEGOTIATION_EXPANSION: u8 = 0x06;
    pub const AUTO_NEGOTIATION_NEXT_PAGE: u8 = 0x07;
    /// DP83848 vendor-specific PHY Status Register.
    pub const PHY_STATUS: u8 = 0x10;
}

pub(super) mod basic_status {
    pub const AUTO_NEGOTIATION_COMPLETE: u16 = 1 << 5;
}

/// DP83848 PHYSTS (register 0x10).
pub(super) mod phy_status {
    pub const LINK: u16 = 1 << 0;
    /// 1 = 10 Mb/s; 0 = 100 Mb/s.
    pub const SPEED_10_MBPS: u16 = 1 << 1;
    pub const FULL_DUPLEX: u16 = 1 << 2;
    pub const AUTO_NEGOTIATION_COMPLETE: u16 = 1 << 4;
}

/// DP83848 identifiers; the low nibble of ID2 is revision-dependent.
pub(super) mod identification {
    pub const ID1: u16 = 0x2000;
    pub const ID2_MASK: u16 = 0xfff0;
    pub const ID2: u16 = 0x5c90;
}

/// Result of a bounded MDIO scan for the board's DP83848 PHY.
#[derive(Clone, Copy)]
pub struct PhyStatus {
    pub found: bool,
    pub address: u8,
    pub id1: u16,
    pub id2: u16,
    pub bmsr: u16,
    pub physts: u16,
    pub mdio_timeout: bool,
}


/// Safe interface to the IEEE 802.3 Clause 22 management bus.
pub(super) trait Mdio {
    fn read(&mut self, phy_address: u8, register: u8) -> Option<u16>;
}

/// Scan all 32 Clause 22 addresses for the configured DP83848 identifier.
pub(super) fn probe<M: Mdio>(mdio: &mut M) -> PhyStatus {
    for address in 0u8..32 {
        let id1 = match mdio.read(address, register::PHY_ID1) {
            Some(value) => value,
            None => return empty_status(true),
        };
        if id1 != identification::ID1 { continue; }
        let id2 = match mdio.read(address, register::PHY_ID2) {
            Some(value) => value,
            None => return empty_status(true),
        };
        if id2 & identification::ID2_MASK != identification::ID2 { continue; }

        // BMSR link and autonegotiation bits are latch-low; read twice.
        if mdio.read(address, register::BASIC_STATUS).is_none() {
            return empty_status(true);
        }
        let bmsr = match mdio.read(address, register::BASIC_STATUS) {
            Some(value) => value,
            None => return empty_status(true),
        };
        let physts = match mdio.read(address, register::PHY_STATUS) {
            Some(value) => value,
            None => return empty_status(true),
        };
        return PhyStatus { found: true, address, id1, id2, bmsr, physts, mdio_timeout: false };
    }
    empty_status(false)
}

fn empty_status(mdio_timeout: bool) -> PhyStatus {
    PhyStatus { found: false, address: 0xff, id1: 0, id2: 0, bmsr: 0, physts: 0, mdio_timeout }
}

/// Wait a bounded number of polls for link and autonegotiation completion.
pub(super) fn wait_for_negotiation<M: Mdio>(mdio: &mut M, mut phy: PhyStatus) -> PhyStatus {
    const POLLS: u32 = 5_000;
    const DELAY: u32 = 50_000;
    for _ in 0..POLLS {
        let _ = mdio.read(phy.address, register::BASIC_STATUS);
        if let Some(value) = mdio.read(phy.address, register::BASIC_STATUS) {
            phy.bmsr = value;
        } else { break; }
        if let Some(value) = mdio.read(phy.address, register::PHY_STATUS) {
            phy.physts = value;
        } else { break; }
        if phy.negotiation_complete() { break; }
        for _ in 0..DELAY { core::hint::spin_loop(); }
    }
    phy
}

impl PhyStatus {
    /// Both standard and vendor status registers report completed negotiation
    /// and a valid link.
    pub(super) const fn negotiation_complete(&self) -> bool {
        self.bmsr & basic_status::AUTO_NEGOTIATION_COMPLETE != 0
            && self.physts
                & (phy_status::AUTO_NEGOTIATION_COMPLETE | phy_status::LINK)
                == (phy_status::AUTO_NEGOTIATION_COMPLETE | phy_status::LINK)
    }

    /// PHYSTS fields are valid once negotiation and link are both established.
    pub(super) const fn status_valid_for_mac(&self) -> bool {
        self.physts
            & (phy_status::AUTO_NEGOTIATION_COMPLETE | phy_status::LINK)
            == (phy_status::AUTO_NEGOTIATION_COMPLETE | phy_status::LINK)
    }

    pub(super) const fn is_full_duplex(&self) -> bool {
        self.physts & phy_status::FULL_DUPLEX != 0
    }

    pub(super) const fn is_100_mbps(&self) -> bool {
        self.physts & phy_status::SPEED_10_MBPS == 0
    }
}
