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
