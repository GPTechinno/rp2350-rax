//! POWMAN (datasheet 6.4): the registers of the always-on power manager.
//!
//! The registers up to 0xAC take a write only with the password 0x5AFE in
//! bits 31:16; without it the write is ignored and BADPASSWD set. Reads give
//! no password. SCRATCH0-7, BOOT0-3 and the interrupt registers take plain
//! 32-bit writes. The registers keep what is written (the regulator, the
//! brown-out detector, the power sequencer and the always-on timer are not
//! modelled further); CHIP_RESET tells what reset the chip last. POWMAN is
//! in the always-on domain: a chip reset leaves its registers.

use std::collections::BTreeMap;

const PASSWORD: u32 = 0x5AFE;
const LAST_PROTECTED: u32 = 0xAC;
const BADPASSWD: u32 = 0x00;
const VREG: u32 = 0x0C;
const CHIP_RESET: u32 = 0x2C;
/// VREG.UPDATE_IN_PROGRESS: never set, the regulator follows at once.
const VREG_UPDATE: u32 = 1 << 15;

/// CHIP_RESET bits.
pub mod chip_reset {
    pub const HAD_POR: u32 = 1 << 16;
    pub const HAD_DP_RESET_REQ: u32 = 1 << 19;
    pub const HAD_WATCHDOG_RESET_PSM: u32 = 1 << 28;
}

#[derive(Debug, Clone)]
pub struct Powman {
    regs: BTreeMap<u32, u32>,
}

impl Default for Powman {
    fn default() -> Self {
        let regs = [
            // VREG_CTRL: RST_N, HT_TH
            (0x04, 0x8050),
            // VREG_STS: VOUT_OK
            (0x08, 0x10),
            // VREG: VSEL 1.10 V
            (VREG, 0x00B0),
            // BOD: VSEL, EN
            (0x1C, 0x00B1),
            (CHIP_RESET, chip_reset::HAD_POR),
        ];
        Self {
            regs: regs.into_iter().collect(),
        }
    }
}

impl Powman {
    /// CHIP_RESET's record of what reset the chip last.
    pub fn set_reset_cause(&mut self, cause: u32) {
        let keep = self.read(CHIP_RESET) & 0xFFFF;
        self.regs.insert(CHIP_RESET, keep | cause);
    }

    pub fn read(&self, offset: u32) -> u32 {
        self.regs.get(&(offset & !3)).copied().unwrap_or(0)
    }

    /// A write; whether it was refused for its password.
    pub fn write(&mut self, offset: u32, value: u32) -> bool {
        let offset = offset & !3;
        if offset > LAST_PROTECTED {
            self.regs.insert(offset, value);
            return false;
        }
        if value >> 16 != PASSWORD {
            self.regs.insert(BADPASSWD, 1);
            return true;
        }
        let value = value & 0xFFFF;
        match offset {
            // write 1 to clear
            BADPASSWD => {
                let old = self.read(BADPASSWD);
                self.regs.insert(BADPASSWD, old & !value);
            }
            VREG => {
                self.regs.insert(VREG, value & !VREG_UPDATE);
            }
            CHIP_RESET => {
                // DOUBLE_TAP writable, RESCUE_FLAG write 1 to clear, the rest
                // read-only
                let old = self.read(CHIP_RESET);
                let rescue = old & 0x10 & !value;
                self.regs
                    .insert(CHIP_RESET, (old & !0x11) | (value & 1) | rescue);
            }
            _ => {
                self.regs.insert(offset, value);
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_write_without_the_password_is_refused() {
        let mut p = Powman::default();
        assert!(p.write(VREG, 0x00C0));
        assert_eq!((p.read(VREG), p.read(BADPASSWD)), (0x00B0, 1));
        assert!(!p.write(VREG, (PASSWORD << 16) | 0x00C0));
        assert_eq!(p.read(VREG), 0x00C0);
        p.write(BADPASSWD, (PASSWORD << 16) | 1);
        assert_eq!(p.read(BADPASSWD), 0);
        // the scratch registers take 32 bits
        assert!(!p.write(0xB0, 0xDEAD_BEEF));
        assert_eq!(p.read(0xB0), 0xDEAD_BEEF);
    }
}
