//! The SIO of core 0 (datasheet 3.1): CPUID, the GPIO's outputs and output
//! enables (GPIO0-31, and GPIO32-47 with the QSPI and USB pins in the HI
//! registers) and their inputs, the FIFOs between the cores, the spinlocks
//! and the doorbells. Not the interpolators, the RISC-V platform timer nor
//! the TMDS encoder (registers that keep what is written).
//!
//! Core 1 is not run: it stays in the boot ROM, waiting on its FIFO, where
//! it echoes what core 0 sends, as the ROM does while core 0 goes through
//! the launch sequence (0, 0, 1, vector table, stack pointer, entry). A
//! complete sequence is noted in [`Sio::core1_launch`].

use std::collections::VecDeque;

const FIFO_DEPTH: usize = 4;
const ST_VLD: u32 = 1 << 0;
const ST_RDY: u32 = 1 << 1;
const ST_WOF: u32 = 1 << 2;
const ST_ROE: u32 = 1 << 3;
/// The bits of GPIO_HI_OUT and GPIO_HI_OE: GPIO32-47 in 15:0, USB DP and
/// DM in 25:24, QSPI SCK, CSn and SD0-3 in 31:26.
const HI_MASK: u32 = 0xFF00_FFFF;

#[derive(Debug, Clone, Default)]
pub struct Sio {
    pub gpio_out: u32,
    pub gpio_oe: u32,
    pub gpio_hi_out: u32,
    pub gpio_hi_oe: u32,
    /// From core 1 to core 0.
    rx: VecDeque<u32>,
    wof: bool,
    roe: bool,
    /// What core 1's ROM has received of the launch sequence.
    launch: Vec<u32>,
    /// The vector table, stack pointer and entry core 1 was launched with.
    pub core1_launch: Option<(u32, u32, u32)>,
    spinlocks: u32,
    /// The doorbells rung for core 0, and those rung for core 1.
    doorbell_in: u32,
    pub doorbell_out: u32,
    other: std::collections::BTreeMap<u32, u32>,
}

impl Sio {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// SIO_IRQ_FIFO: data in the FIFO, or an error flag.
    pub fn irq_fifo(&self) -> bool {
        !self.rx.is_empty() || self.wof || self.roe
    }

    /// SIO_IRQ_BELL: a doorbell rung for core 0.
    pub fn irq_bell(&self) -> bool {
        self.doorbell_in != 0
    }

    fn fifo_st(&self) -> u32 {
        let mut st = ST_RDY;
        if !self.rx.is_empty() {
            st |= ST_VLD;
        }
        if self.wof {
            st |= ST_WOF;
        }
        if self.roe {
            st |= ST_ROE;
        }
        st
    }

    /// Core 1, in the ROM, gets `value`.
    fn send_to_core1(&mut self, value: u32) {
        const SEQUENCE: [Option<u32>; 3] = [Some(0), Some(0), Some(1)];
        let step = self.launch.len();
        let expected = SEQUENCE.get(step).copied().flatten();
        if step < 3 && expected != Some(value) {
            self.launch.clear();
            if value == 0 {
                self.launch.push(0);
            }
        } else {
            self.launch.push(value);
        }
        if self.launch.len() == 6 {
            self.core1_launch = Some((self.launch[3], self.launch[4], self.launch[5]));
            self.launch.clear();
        }
        // the ROM echoes each word
        if self.rx.len() < FIFO_DEPTH {
            self.rx.push_back(value);
        }
    }

    /// Whether the offset is a register modelled here (the others keep
    /// what is written).
    pub fn modelled(offset: u32) -> bool {
        matches!(offset, 0x000..=0x05C | 0x100..=0x18C)
    }

    /// A read; `pins` are the levels of GPIO0-31, `hi` those of GPIO_HI_IN
    /// (GPIO32-47, the USB and QSPI pins).
    pub fn read(&mut self, offset: u32, pins: u32, hi: u32) -> u32 {
        match offset {
            0x000 => 0,
            0x004 => pins,
            0x008 => hi,
            0x010 | 0x018 | 0x020 | 0x028 => self.gpio_out,
            0x014 | 0x01C | 0x024 | 0x02C => self.gpio_hi_out,
            0x030 | 0x038 | 0x040 | 0x048 => self.gpio_oe,
            0x034 | 0x03C | 0x044 | 0x04C => self.gpio_hi_oe,
            0x050 => self.fifo_st(),
            0x054 => 0,
            0x058 => match self.rx.pop_front() {
                Some(v) => v,
                None => {
                    self.roe = true;
                    0
                }
            },
            0x05C => self.spinlocks,
            0x100..=0x17C => {
                let bit = 1 << ((offset - 0x100) / 4);
                if self.spinlocks & bit != 0 {
                    0
                } else {
                    self.spinlocks |= bit;
                    bit
                }
            }
            0x180 | 0x184 => self.doorbell_out,
            0x188 | 0x18C => self.doorbell_in,
            _ => self.other.get(&(offset & !3)).copied().unwrap_or(0),
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        let set = |reg: &mut u32, op: u32, mask: u32| {
            *reg = match op {
                0 => value,
                1 => *reg | value,
                2 => *reg & !value,
                _ => *reg ^ value,
            } & mask;
        };
        match offset {
            // OUT, OUT_SET, OUT_CLR, OUT_XOR and OE..., low and HI in turn
            0x010..=0x04C => {
                let op = ((offset - 0x010) / 8) % 4;
                let hi = offset & 4 != 0;
                match (offset >= 0x030, hi) {
                    (false, false) => set(&mut self.gpio_out, op, u32::MAX),
                    (false, true) => set(&mut self.gpio_hi_out, op, HI_MASK),
                    (true, false) => set(&mut self.gpio_oe, op, u32::MAX),
                    (true, true) => set(&mut self.gpio_hi_oe, op, HI_MASK),
                }
            }
            // FIFO_ST: write to clear WOF and ROE
            0x050 => {
                if value & ST_WOF != 0 {
                    self.wof = false;
                }
                if value & ST_ROE != 0 {
                    self.roe = false;
                }
            }
            0x054 => self.send_to_core1(value),
            0x100..=0x17C => self.spinlocks &= !(1 << ((offset - 0x100) / 4)),
            0x180 => self.doorbell_out |= value & 0xFF,
            0x184 => self.doorbell_out &= !(value & 0xFF),
            0x188 => self.doorbell_in |= value & 0xFF,
            0x18C => self.doorbell_in &= !(value & 0xFF),
            0x000..=0x00C | 0x058 | 0x05C => {}
            _ => {
                self.other.insert(offset & !3, value);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_gpio_aliases_set_clear_and_toggle_low_and_high_pins() {
        let mut sio = Sio::default();
        sio.write(0x018, 0b101);
        sio.write(0x028, 0b110);
        assert_eq!(sio.read(0x010, 0, 0), 0b011);
        // GPIO40 is bit 8 of the HI registers
        sio.write(0x03C, 1 << 8);
        sio.write(0x01C, 1 << 8);
        sio.write(0x02C, (1 << 8) | (1 << 20));
        assert_eq!((sio.gpio_hi_oe, sio.gpio_hi_out), (1 << 8, 0));
        sio.write(0x024, 0);
        sio.write(0x014, 0xFFFF_FFFF);
        assert_eq!(sio.gpio_hi_out, HI_MASK);
    }

    #[test]
    fn a_spinlock_is_taken_once_and_core1_echoes_the_launch_sequence() {
        let mut sio = Sio::default();
        assert_eq!(sio.read(0x17C, 0, 0), 1 << 31);
        assert_eq!(sio.read(0x17C, 0, 0), 0);
        sio.write(0x17C, 1);
        assert_eq!(sio.read(0x05C, 0, 0), 0);
        for v in [0, 0, 1, 0x1000_0000, 0x2008_2000, 0x1000_0201] {
            sio.write(0x054, v);
            assert_eq!(sio.read(0x058, 0, 0), v);
        }
        assert_eq!(
            sio.core1_launch,
            Some((0x1000_0000, 0x2008_2000, 0x1000_0201))
        );
        // a doorbell for core 0 raises SIO_IRQ_BELL until cleared
        sio.write(0x188, 1 << 3);
        assert!(sio.irq_bell());
        sio.write(0x18C, 1 << 3);
        assert!(!sio.irq_bell());
    }
}
