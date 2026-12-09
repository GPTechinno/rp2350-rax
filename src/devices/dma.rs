//! The DMA (datasheet 12.6): sixteen channels, each moving TRANS_COUNT
//! words of DATA_SIZE from READ_ADDR to WRITE_ADDR, paced by its data
//! request (TREQ_SEL: a peripheral's DREQ, a pacing timer, or none, 0x3F).
//!
//! A write to a channel's trigger register (CTRL_TRIG and the last register
//! of each alias group; a write of zero is a null trigger) starts it with
//! the count written to TRANS_COUNT, if CTRL.EN; so does MULTI_CHAN_TRIGGER
//! and the end of the channel that chains to it. TRANS_COUNT's MODE: normal,
//! TRIGGER_SELF (the channel starts again at its end), ENDLESS (the count
//! does not go down). The addresses go up, or down with INCR_*_REV, within
//! a ring of RING_SIZE bits if asked. At its end a channel raises its
//! interrupt (unless IRQ_QUIET) on DMA_IRQ_0 to 3, as INTE0 to INTE3 ask.
//! The sniffer computes the CRC-32 or the sum of what a channel reads.
//! Unpaced channels move a word each time the machine looks (instantly, as
//! seen from the core); the pacing timers are not modelled (always ready).
//! The security and MPU registers keep what is written.

use std::collections::BTreeMap;

pub const CHANNELS: usize = 16;
const CTRL_EN: u32 = 1 << 0;
const CTRL_HIGH_PRIORITY: u32 = 1 << 1;
const CTRL_INCR_READ: u32 = 1 << 4;
const CTRL_INCR_READ_REV: u32 = 1 << 5;
const CTRL_INCR_WRITE: u32 = 1 << 6;
const CTRL_INCR_WRITE_REV: u32 = 1 << 7;
const CTRL_RING_SEL: u32 = 1 << 12;
const CTRL_IRQ_QUIET: u32 = 1 << 23;
const CTRL_BSWAP: u32 = 1 << 24;
const CTRL_SNIFF_EN: u32 = 1 << 25;
const CTRL_BUSY: u32 = 1 << 26;
const CTRL_WRITE_ERROR: u32 = 1 << 29;
const CTRL_READ_ERROR: u32 = 1 << 30;
const CTRL_AHB_ERROR: u32 = 1 << 31;
/// The bits a CTRL write sets.
const CTRL_WRITABLE: u32 = 0x03FF_FFFF;
/// TRANS_COUNT's MODE.
const MODE_TRIGGER_SELF: u32 = 0x1;
const MODE_ENDLESS: u32 = 0xF;

#[derive(Debug, Clone, Copy, Default)]
struct Channel {
    read: u32,
    write: u32,
    /// Transfers left.
    count: u32,
    /// TRANS_COUNT as written (its MODE and COUNT): loaded at the next
    /// trigger.
    reload: u32,
    ctrl: u32,
    busy: bool,
}

#[derive(Debug, Clone, Default)]
pub struct Dma {
    ch: [Channel; CHANNELS],
    intr: u32,
    inte: [u32; 4],
    intf: [u32; 4],
    timers: [u32; 4],
    sniff_ctrl: u32,
    sniff_data: u32,
    /// SECCFG and MPU registers, kept.
    other: BTreeMap<u32, u32>,
    /// The channel served last, for the round robin.
    last: usize,
}

impl Dma {
    pub fn busy(&self) -> bool {
        self.ch.iter().any(|c| c.busy)
    }

    pub fn treq(&self, ch: usize) -> u32 {
        (self.ch[ch].ctrl >> 17) & 0x3F
    }

    fn size(&self, ch: usize) -> u32 {
        1 << ((self.ch[ch].ctrl >> 2) & 3)
    }

    fn mode(&self, ch: usize) -> u32 {
        self.ch[ch].reload >> 28
    }

    fn trigger(&mut self, n: usize) {
        let c = &mut self.ch[n];
        if c.ctrl & CTRL_EN == 0 {
            return;
        }
        c.count = c.reload & 0x0FFF_FFFF;
        c.busy = true;
        if c.count == 0 && c.reload >> 28 != MODE_ENDLESS {
            self.finish(n);
        }
    }

    fn finish(&mut self, n: usize) {
        let c = &mut self.ch[n];
        c.busy = false;
        let ctrl = c.ctrl;
        if ctrl & CTRL_IRQ_QUIET == 0 {
            self.intr |= 1 << n;
        }
        if self.mode(n) == MODE_TRIGGER_SELF {
            self.trigger(n);
        }
        let chain = ((ctrl >> 13) & 0xF) as usize;
        if chain != n {
            self.trigger(chain);
        }
    }

    /// The next transfer to make, the requests asserted being `dreq(treq)`:
    /// the channel, the read and write addresses, the size in bytes. High
    /// priority channels first, then in turn.
    pub fn next_transfer(&mut self, dreq: impl Fn(u32) -> bool) -> Option<(usize, u32, u32, u32)> {
        let ready = |d: &Self, n: usize| d.ch[n].busy && dreq(d.treq(n));
        let order: Vec<usize> = (1..=CHANNELS).map(|k| (self.last + k) % CHANNELS).collect();
        let pick = order
            .iter()
            .copied()
            .find(|&n| ready(self, n) && self.ch[n].ctrl & CTRL_HIGH_PRIORITY != 0)
            .or_else(|| order.iter().copied().find(|&n| ready(self, n)))?;
        self.last = pick;
        let c = self.ch[pick];
        Some((pick, c.read, c.write, self.size(pick)))
    }

    /// Passes the value read through the sniffer and the byte swap.
    pub fn through(&mut self, n: usize, value: u32) -> u32 {
        let ctrl = self.ch[n].ctrl;
        let size = self.size(n);
        if ctrl & CTRL_SNIFF_EN != 0
            && self.sniff_ctrl & 1 != 0
            && ((self.sniff_ctrl >> 1) & 0xF) as usize == n
        {
            self.sniff(value, size);
        }
        if ctrl & CTRL_BSWAP != 0 {
            match size {
                4 => value.swap_bytes(),
                2 => (value as u16).swap_bytes() as u32,
                _ => value,
            }
        } else {
            value
        }
    }

    fn sniff(&mut self, value: u32, size: u32) {
        match (self.sniff_ctrl >> 5) & 0xF {
            // CRC-32 (IEEE 802.3), most significant bit first, byte by byte
            0x0 => {
                for i in 0..size {
                    let byte = (value >> (8 * i)) as u8;
                    self.sniff_data ^= u32::from(byte) << 24;
                    for _ in 0..8 {
                        self.sniff_data = if self.sniff_data & 0x8000_0000 != 0 {
                            (self.sniff_data << 1) ^ 0x04C1_1DB7
                        } else {
                            self.sniff_data << 1
                        };
                    }
                }
            }
            0xF => self.sniff_data = self.sniff_data.wrapping_add(value),
            0xE => self.sniff_data ^= u32::from(value.count_ones() & 1 == 1),
            _ => {}
        }
    }

    /// A transfer of channel `n` was made (`read_ok`, `write_ok`: no bus
    /// error): its addresses and count move on.
    pub fn transferred(&mut self, n: usize, read_ok: bool, write_ok: bool) {
        let size = self.size(n);
        let mode = self.mode(n);
        let c = &mut self.ch[n];
        let ring = (c.ctrl >> 8) & 0xF;
        let step = |addr: u32, down: bool, ring_here: bool| -> u32 {
            let next = if down {
                addr.wrapping_sub(size)
            } else {
                addr.wrapping_add(size)
            };
            if ring != 0 && ring_here {
                let mask = (1u32 << ring) - 1;
                (addr & !mask) | (next & mask)
            } else {
                next
            }
        };
        if c.ctrl & CTRL_INCR_READ != 0 {
            let down = c.ctrl & CTRL_INCR_READ_REV != 0;
            c.read = step(c.read, down, c.ctrl & CTRL_RING_SEL == 0);
        }
        if c.ctrl & CTRL_INCR_WRITE != 0 {
            let down = c.ctrl & CTRL_INCR_WRITE_REV != 0;
            c.write = step(c.write, down, c.ctrl & CTRL_RING_SEL != 0);
        }
        if !read_ok {
            c.ctrl |= CTRL_READ_ERROR;
        }
        if !write_ok {
            c.ctrl |= CTRL_WRITE_ERROR;
        }
        if !(read_ok && write_ok) {
            // an error stops the channel
            c.busy = false;
            return;
        }
        if mode == MODE_ENDLESS {
            return;
        }
        c.count = c.count.saturating_sub(1);
        if c.count == 0 {
            self.finish(n);
        }
    }

    pub fn peek(&self, offset: u32) -> u32 {
        if offset < 0x40 * CHANNELS as u32 {
            let c = &self.ch[offset as usize / 0x40];
            let errors = c.ctrl & (CTRL_READ_ERROR | CTRL_WRITE_ERROR);
            let ctrl = (c.ctrl & CTRL_WRITABLE & !CTRL_BUSY)
                | errors
                | if c.busy { CTRL_BUSY } else { 0 }
                | if errors != 0 { CTRL_AHB_ERROR } else { 0 };
            return match offset % 0x40 {
                0x00 | 0x14 | 0x28 | 0x3C => c.read,
                0x04 | 0x18 | 0x2C | 0x34 => c.write,
                0x08 | 0x1C | 0x24 | 0x38 => (c.reload & 0xF000_0000) | c.count,
                _ => ctrl,
            };
        }
        match offset {
            0x400 | 0x410 | 0x420 | 0x430 => self.intr,
            0x404..=0x43C => {
                let i = (offset - 0x400) as usize / 0x10;
                match offset % 0x10 {
                    0x4 => self.inte[i],
                    0x8 => self.intf[i],
                    _ => (self.intr & self.inte[i]) | self.intf[i],
                }
            }
            0x440..=0x44C => self.timers[(offset - 0x440) as usize / 4],
            0x454 => self.sniff_ctrl,
            0x458 => self.sniff_data,
            0x468 => CHANNELS as u32,
            0x800..=0xBFC => {
                let n = (offset - 0x800) as usize / 0x40;
                match (offset % 0x40, self.ch.get(n)) {
                    (0x04, Some(c)) => c.reload & 0x0FFF_FFFF,
                    _ => 0,
                }
            }
            o => self.other.get(&o).copied().unwrap_or(0),
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        if offset < 0x40 * CHANNELS as u32 {
            let n = offset as usize / 0x40;
            let c = &mut self.ch[n];
            let reg = offset % 0x40;
            match reg {
                0x00 | 0x14 | 0x28 | 0x3C => c.read = value,
                0x04 | 0x18 | 0x2C | 0x34 => c.write = value,
                0x08 | 0x1C | 0x24 | 0x38 => c.reload = value,
                _ => {
                    // WRITE_ERROR and READ_ERROR: write 1 to clear
                    let errors = c.ctrl
                        & (CTRL_READ_ERROR | CTRL_WRITE_ERROR)
                        & !(value & (CTRL_READ_ERROR | CTRL_WRITE_ERROR));
                    c.ctrl = (value & CTRL_WRITABLE & !CTRL_BUSY) | errors;
                }
            }
            // the trigger registers; a write of zero to one is a null trigger
            if matches!(reg, 0x0C | 0x1C | 0x2C | 0x3C) && value != 0 {
                self.trigger(n);
            }
            return;
        }
        match offset {
            0x400 | 0x410 | 0x420 | 0x430 => self.intr &= !value,
            0x404..=0x43C => {
                let i = (offset - 0x400) as usize / 0x10;
                match offset % 0x10 {
                    0x4 => self.inte[i] = value & 0xFFFF,
                    0x8 => self.intf[i] = value & 0xFFFF,
                    // INTS: write 1 to clear the raw bits
                    _ => self.intr &= !value,
                }
            }
            0x440..=0x44C => self.timers[(offset - 0x440) as usize / 4] = value,
            0x450 => {
                for n in 0..CHANNELS {
                    if value & (1 << n) != 0 {
                        self.trigger(n);
                    }
                }
            }
            0x454 => self.sniff_ctrl = value,
            0x458 => self.sniff_data = value,
            0x464 => {
                for (n, c) in self.ch.iter_mut().enumerate() {
                    if value & (1 << n) != 0 {
                        c.busy = false;
                    }
                }
            }
            0x460 | 0x468 | 0x800..=0xBFC => {}
            o => {
                self.other.insert(o, value);
            }
        }
    }

    /// DMA_IRQ_0 to DMA_IRQ_3.
    pub fn irq(&self) -> [bool; 4] {
        [0, 1, 2, 3].map(|i| (self.intr & self.inte[i]) | self.intf[i] != 0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_channel_counts_down_chains_and_raises_its_interrupt() {
        let mut dma = Dma::default();
        // channel 0: 3 words, unpaced, incrementing both, chained to 1
        dma.write(0x00, 0x2000_0000);
        dma.write(0x04, 0x2000_1000);
        dma.write(0x08, 3);
        dma.write(0x40 + 0x08, 0xF000_0000 | 2);
        dma.write(0x40 + 0x10, CTRL_EN | (0x3F << 17) | (1 << 13));
        dma.write(0x404, 1);
        dma.write(0x414, 2);
        dma.write(
            0x0C,
            CTRL_EN | (2 << 2) | CTRL_INCR_READ | CTRL_INCR_WRITE | (0x3F << 17) | (1 << 13),
        );
        let mut moves = Vec::new();
        while let Some((n, read, write, size)) = dma.next_transfer(|_| true) {
            moves.push((n, read, write, size));
            dma.transferred(n, true, true);
            if moves.len() > 6 {
                break;
            }
        }
        assert_eq!(
            moves[..3],
            [
                (0, 0x2000_0000, 0x2000_1000, 4),
                (0, 0x2000_0004, 0x2000_1004, 4),
                (0, 0x2000_0008, 0x2000_1008, 4)
            ]
        );
        assert_eq!(dma.irq(), [true, false, false, false]);
        // channel 1, ENDLESS: it keeps moving, its count stays
        assert!(moves[3..].iter().all(|m| m.0 == 1));
        assert!(dma.busy());
        assert_eq!(dma.peek(0x40 + 0x08), 0xF000_0002);
        dma.write(0x464, 2);
        assert!(!dma.busy());
    }
}
