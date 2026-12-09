//! RESETS (datasheet 7.5), the oscillators, PLLs and clock generators
//! (chapter 8), the tick generators (8.5) and the watchdog (12.9).
//!
//! The ring oscillator runs at its nominal 11 MHz, the low-power oscillator
//! at 32.768 kHz, the crystal oscillator at 12 MHz once enabled (stable at
//! once), a PLL at `xosc / REFDIV × FBDIV / (POSTDIV1 × POSTDIV2)` once
//! powered (locked at once). The clocks follow their source and divider; a
//! glitchless mux (clk_ref, clk_sys) switches at once, and its SELECTED
//! shows the source.
//!
//! Each tick generator divides clk_ref by its CYCLES while enabled: the
//! system timers, the watchdog, the processors' SysTick and the RISC-V
//! platform timer count its ticks. The watchdog's counter goes down by one
//! a tick and resets the chip when it reaches zero.

use super::{PLL_SYS, PLL_USB, ROSC, XOSC};

pub const PS_PER_S: u64 = 1_000_000_000_000;

/// The frequencies of the clocks, Hz (0 for a clock stopped).
#[derive(Debug, Clone, Copy, Default)]
pub struct Freqs {
    pub rosc: u64,
    pub xosc: u64,
    pub lposc: u64,
    pub pll_sys: u64,
    pub pll_usb: u64,
    pub reference: u64,
    pub sys: u64,
    pub peri: u64,
    pub hstx: u64,
    pub usb: u64,
    pub adc: u64,
}

impl Freqs {
    /// Picoseconds per cycle of `hz` (0 for a clock stopped).
    pub fn period(hz: u64) -> u64 {
        PS_PER_S.checked_div(hz).unwrap_or(0)
    }
}

/// RESETS bits (datasheet 7.5.3).
pub mod reset_bit {
    pub const ADC: u32 = 1 << 0;
    pub const BUSCTRL: u32 = 1 << 1;
    pub const DMA: u32 = 1 << 2;
    pub const HSTX: u32 = 1 << 3;
    pub const I2C0: u32 = 1 << 4;
    pub const I2C1: u32 = 1 << 5;
    pub const IO_BANK0: u32 = 1 << 6;
    pub const IO_QSPI: u32 = 1 << 7;
    pub const JTAG: u32 = 1 << 8;
    pub const PADS_BANK0: u32 = 1 << 9;
    pub const PADS_QSPI: u32 = 1 << 10;
    pub const PIO0: u32 = 1 << 11;
    pub const PIO1: u32 = 1 << 12;
    pub const PIO2: u32 = 1 << 13;
    pub const PLL_SYS: u32 = 1 << 14;
    pub const PLL_USB: u32 = 1 << 15;
    pub const PWM: u32 = 1 << 16;
    pub const SHA256: u32 = 1 << 17;
    pub const SPI0: u32 = 1 << 18;
    pub const SPI1: u32 = 1 << 19;
    pub const SYSCFG: u32 = 1 << 20;
    pub const SYSINFO: u32 = 1 << 21;
    pub const TBMAN: u32 = 1 << 22;
    pub const TIMER0: u32 = 1 << 23;
    pub const TIMER1: u32 = 1 << 24;
    pub const TRNG: u32 = 1 << 25;
    pub const UART0: u32 = 1 << 26;
    pub const UART1: u32 = 1 << 27;
    pub const USBCTRL: u32 = 1 << 28;
    pub const ALL: u32 = 0x1FFF_FFFF;
}

#[derive(Debug, Clone)]
pub struct Resets {
    reset: u32,
    wdsel: u32,
}

impl Default for Resets {
    fn default() -> Self {
        Self {
            reset: reset_bit::ALL,
            wdsel: 0,
        }
    }
}

impl Resets {
    pub fn read(&self, offset: u32) -> u32 {
        match offset {
            0x00 => self.reset,
            0x04 => self.wdsel,
            0x08 => !self.reset & reset_bit::ALL,
            _ => 0,
        }
    }

    /// A write; returns the blocks newly put into reset.
    pub fn write(&mut self, offset: u32, value: u32) -> u32 {
        match offset {
            0x00 => {
                let value = value & reset_bit::ALL;
                let asserted = value & !self.reset;
                self.reset = value;
                asserted
            }
            0x04 => {
                self.wdsel = value & reset_bit::ALL;
                0
            }
            _ => 0,
        }
    }

    /// Whether the blocks of `bits` are out of reset.
    pub fn running(&self, bits: u32) -> bool {
        self.reset & bits == 0
    }
}

const ROSC_HZ: u64 = 11_000_000;
const LPOSC_HZ: u64 = 32_768;
pub const XOSC_HZ: u64 = 12_000_000;
const ENABLE_MAGIC: u32 = 0xFAB;
const DISABLE_MAGIC: u32 = 0xD1E;

#[derive(Debug, Clone)]
pub struct Pll {
    cs: u32,
    pwr: u32,
    fbdiv: u32,
    prim: u32,
    inte: u32,
    intf: u32,
}

impl Default for Pll {
    fn default() -> Self {
        Self {
            cs: 1,
            pwr: 0x2D,
            fbdiv: 0,
            prim: 0x0007_7000,
            inte: 0,
            intf: 0,
        }
    }
}

const PLL_LOCK: u32 = 1 << 31;
const PLL_BYPASS: u32 = 1 << 8;
const PWR_PD: u32 = 1 << 0;
const PWR_POSTDIVPD: u32 = 1 << 3;
const PWR_VCOPD: u32 = 1 << 5;

impl Pll {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    fn refdiv(&self) -> u64 {
        u64::from(self.cs & 0x3F)
    }

    fn locked(&self) -> bool {
        self.pwr & (PWR_PD | PWR_VCOPD) == 0
            && self.refdiv() > 0
            && (16..=320).contains(&self.fbdiv)
    }

    /// The output, from the crystal's `xosc`.
    fn freq(&self, xosc: u64) -> u64 {
        if self.cs & PLL_BYPASS != 0 {
            return xosc;
        }
        if !self.locked() || self.pwr & PWR_POSTDIVPD != 0 {
            return 0;
        }
        let pd1 = u64::from((self.prim >> 16) & 7);
        let pd2 = u64::from((self.prim >> 12) & 7);
        if pd1 == 0 || pd2 == 0 {
            return 0;
        }
        xosc / self.refdiv() * u64::from(self.fbdiv) / (pd1 * pd2)
    }

    fn read(&self, offset: u32) -> u32 {
        match offset {
            0x00 => (self.cs & !PLL_LOCK) | if self.locked() { PLL_LOCK } else { 0 },
            0x04 => self.pwr,
            0x08 => self.fbdiv,
            0x0C => self.prim,
            // INTR: LOCK_N_STICKY, never set (the lock is never lost)
            0x10 => 0,
            0x14 => self.inte,
            0x18 => self.intf,
            0x1C => self.inte & self.intf,
            _ => 0,
        }
    }

    fn write(&mut self, offset: u32, value: u32) {
        match offset {
            0x00 => self.cs = value & (PLL_BYPASS | 0x3F),
            0x04 => self.pwr = value & 0x2D,
            0x08 => self.fbdiv = value & 0xFFF,
            0x0C => self.prim = value & 0x0007_7000,
            0x14 => self.inte = value & 1,
            0x18 => self.intf = value & 1,
            _ => {}
        }
    }
}

/// The clock generators, by index: their CTRL, DIV, SELECTED at `0x0C ×
/// index` (GPOUT0-3, then these).
const CLK_REF: usize = 4;
const CLK_SYS: usize = 5;
const CLK_PERI: usize = 6;
const CLK_HSTX: usize = 7;
const CLK_USB: usize = 8;
const CLK_ADC: usize = 9;
const SLICES: usize = 10;
/// CTRL.ENABLE, and the read-only ENABLED.
const ENABLE: u32 = 1 << 11;
const ENABLED: u32 = 1 << 28;

#[derive(Debug, Clone)]
pub struct Clocks {
    ctrl: [u32; SLICES],
    div: [u32; SLICES],
    dftclk: [u32; 3],
    resus_ctrl: u32,
    fc0: [u32; 6],
    fc0_result: u32,
    wake_sleep: [u32; 4],
    inte: u32,
    intf: u32,
    xosc_ctrl: u32,
    xosc_regs: [u32; 5],
    rosc_ctrl: u32,
    rosc_regs: [u32; 10],
    pub pll_sys: Pll,
    pub pll_usb: Pll,
    /// The ring oscillator's random bits.
    rng: u64,
}

impl Clocks {
    pub fn new(seed: u64) -> Self {
        let mut ctrl = [0; SLICES];
        // clk_sys from its aux mux, the ring oscillator
        ctrl[CLK_SYS] = (2 << 5) | 1;
        Self {
            ctrl,
            div: [0x0001_0000; SLICES],
            dftclk: [0; 3],
            resus_ctrl: 0xFF,
            fc0: [0, 0, 0x01FF_FFFF, 1, 8, 0],
            fc0_result: 0,
            wake_sleep: [u32::MAX; 4],
            inte: 0,
            intf: 0,
            xosc_ctrl: 0,
            xosc_regs: [0, 0, 0, 0xC4, 0],
            rosc_ctrl: 0x0000_0AA0,
            rosc_regs: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
            pll_sys: Pll::default(),
            pll_usb: Pll::default(),
            rng: seed | 1,
        }
    }

    /// The registers back to their reset values (a chip reset).
    pub fn reset(&mut self) {
        let rng = self.rng;
        *self = Self::new(rng);
    }

    fn xosc_on(&self) -> bool {
        (self.xosc_ctrl >> 12) & 0xFFF == ENABLE_MAGIC
    }

    fn rosc_on(&self) -> bool {
        (self.rosc_ctrl >> 12) & 0xFFF != DISABLE_MAGIC
    }

    pub fn freqs(&self) -> Freqs {
        let rosc = if self.rosc_on() { ROSC_HZ } else { 0 };
        let xosc = if self.xosc_on() { XOSC_HZ } else { 0 };
        let lposc = LPOSC_HZ;
        let pll_sys = self.pll_sys.freq(xosc);
        let pll_usb = self.pll_usb.freq(xosc);
        let aux = |ctrl: u32, sources: &[u64]| -> u64 {
            sources
                .get(((ctrl >> 5) & 7) as usize)
                .copied()
                .unwrap_or(0)
        };
        // the integer divider in bits 16 and up, `bits` wide (0 meaning
        // 2^bits), with a 16-bit fraction below for clk_sys
        let divide = |freq: u64, div: u32, bits: u32, frac: bool| -> u64 {
            let int = u64::from((div >> 16) & ((1u32 << bits) - 1));
            let int = if int == 0 { 1u64 << bits } else { int };
            let fixed = (int << 16) + if frac { u64::from(div & 0xFFFF) } else { 0 };
            (freq << 16) / fixed
        };
        let enabled = |slice: usize, freq: u64| -> u64 {
            if self.ctrl[slice] & ENABLE != 0 {
                freq
            } else {
                0
            }
        };
        let ref_ctrl = self.ctrl[CLK_REF];
        let ref_src = match ref_ctrl & 3 {
            0 => rosc,
            1 => aux(ref_ctrl & 0x60, &[pll_usb]),
            2 => xosc,
            _ => lposc,
        };
        let reference = divide(ref_src, self.div[CLK_REF], 8, false);
        let sys_ctrl = self.ctrl[CLK_SYS];
        let sys_src = match sys_ctrl & 1 {
            0 => reference,
            _ => aux(sys_ctrl, &[pll_sys, pll_usb, rosc, xosc]),
        };
        let sys = divide(sys_src, self.div[CLK_SYS], 16, true);
        let peri = enabled(
            CLK_PERI,
            divide(
                aux(self.ctrl[CLK_PERI], &[sys, pll_sys, pll_usb, rosc, xosc]),
                self.div[CLK_PERI],
                2,
                false,
            ),
        );
        let hstx = enabled(
            CLK_HSTX,
            divide(
                aux(self.ctrl[CLK_HSTX], &[sys, pll_sys, pll_usb]),
                self.div[CLK_HSTX],
                2,
                false,
            ),
        );
        let usb = enabled(
            CLK_USB,
            divide(
                aux(self.ctrl[CLK_USB], &[pll_usb, pll_sys, rosc, xosc]),
                self.div[CLK_USB],
                4,
                false,
            ),
        );
        let adc = enabled(
            CLK_ADC,
            divide(
                aux(self.ctrl[CLK_ADC], &[pll_usb, pll_sys, rosc, xosc]),
                self.div[CLK_ADC],
                4,
                false,
            ),
        );
        Freqs {
            rosc,
            xosc,
            lposc,
            pll_sys,
            pll_usb,
            reference,
            sys,
            peri,
            hstx,
            usb,
            adc,
        }
    }

    pub fn peek(&self, base: u32, offset: u32) -> u32 {
        match base {
            XOSC => match offset {
                0x00 => self.xosc_ctrl,
                // STATUS: STABLE, ENABLED, FREQ_RANGE 1-15 MHz
                0x04 => {
                    if self.xosc_on() {
                        (1 << 31) | (1 << 12)
                    } else {
                        0
                    }
                }
                o => self.xosc_regs.get(o as usize / 4).copied().unwrap_or(0),
            },
            ROSC => match offset {
                0x00 => self.rosc_ctrl,
                // STATUS: STABLE, DIV_RUNNING, ENABLED
                0x1C => {
                    if self.rosc_on() {
                        (1 << 31) | (1 << 16) | (1 << 12)
                    } else {
                        0
                    }
                }
                0x20 => (self.rng >> 63) as u32,
                o => self.rosc_regs.get(o as usize / 4).copied().unwrap_or(0),
            },
            PLL_SYS => self.pll_sys.read(offset),
            PLL_USB => self.pll_usb.read(offset),
            _ => self.clocks_read(offset),
        }
    }

    pub fn read(&mut self, base: u32, offset: u32) -> u32 {
        let value = self.peek(base, offset);
        if base == ROSC && offset == 0x20 {
            // xorshift
            self.rng ^= self.rng << 13;
            self.rng ^= self.rng >> 7;
            self.rng ^= self.rng << 17;
        }
        value
    }

    fn clocks_read(&self, offset: u32) -> u32 {
        let slice = (offset / 0x0C) as usize;
        if slice < SLICES {
            return match offset % 0x0C {
                0x00 => {
                    let ctrl = self.ctrl[slice];
                    if ctrl & ENABLE != 0 {
                        ctrl | ENABLED
                    } else {
                        ctrl & !ENABLED
                    }
                }
                0x04 => self.div[slice],
                // SELECTED: one-hot source of a glitchless mux, 1 elsewhere
                _ => match slice {
                    CLK_REF => 1 << (self.ctrl[CLK_REF] & 3),
                    CLK_SYS => 1 << (self.ctrl[CLK_SYS] & 1),
                    _ => 1,
                },
            };
        }
        match offset {
            0x78..=0x80 => self.dftclk[(offset - 0x78) as usize / 4],
            0x84 => self.resus_ctrl,
            0x88 => 0,
            0x8C..=0xA0 => self.fc0[(offset - 0x8C) as usize / 4],
            // FC0_STATUS: DONE, PASS
            0xA4 => 0x11,
            0xA8 => self.fc0_result,
            0xAC..=0xB8 => self.wake_sleep[(offset - 0xAC) as usize / 4],
            // ENABLED0, ENABLED1: every clock enabled
            0xBC => u32::MAX,
            0xC0 => u32::MAX,
            0xC4 => 0,
            0xC8 => self.inte,
            0xCC => self.intf,
            0xD0 => self.intf & self.inte,
            _ => 0,
        }
    }

    pub fn write(&mut self, base: u32, offset: u32, value: u32) {
        match base {
            XOSC => match offset {
                0x00 => {
                    let enable = (value >> 12) & 0xFFF;
                    if enable == ENABLE_MAGIC || enable == DISABLE_MAGIC {
                        self.xosc_ctrl = value & 0x00FF_FFFF;
                    } else {
                        self.xosc_ctrl = (self.xosc_ctrl & 0x00FF_F000) | (value & 0xFFF);
                    }
                }
                0x04 => {}
                o => {
                    if let Some(r) = self.xosc_regs.get_mut(o as usize / 4) {
                        *r = value;
                    }
                }
            },
            ROSC => match offset {
                0x00 => self.rosc_ctrl = value & 0x00FF_FFFF,
                0x1C | 0x20 => {}
                o => {
                    if let Some(r) = self.rosc_regs.get_mut(o as usize / 4) {
                        *r = value;
                    }
                }
            },
            PLL_SYS => self.pll_sys.write(offset, value),
            PLL_USB => self.pll_usb.write(offset, value),
            _ => self.clocks_write(offset, value),
        }
    }

    fn clocks_write(&mut self, offset: u32, value: u32) {
        let slice = (offset / 0x0C) as usize;
        if slice < SLICES {
            match offset % 0x0C {
                0x00 => self.ctrl[slice] = value & !ENABLED,
                0x04 => self.div[slice] = value,
                _ => {}
            }
            return;
        }
        match offset {
            0x78..=0x80 => self.dftclk[(offset - 0x78) as usize / 4] = value,
            0x84 => self.resus_ctrl = value,
            0x8C..=0x9C => self.fc0[(offset - 0x8C) as usize / 4] = value,
            // FC0_SRC: counts at once
            0xA0 => {
                self.fc0[5] = value;
                let f = self.freqs();
                let hz = match value & 0xFF {
                    0x01 => f.pll_sys,
                    0x02 => f.pll_usb,
                    0x03 | 0x04 => f.rosc,
                    0x05 => f.xosc,
                    0x08 => f.reference,
                    0x09 => f.sys,
                    0x0A => f.peri,
                    0x0B => f.usb,
                    0x0C => f.adc,
                    0x0D => f.hstx,
                    0x0E => f.lposc,
                    _ => 0,
                };
                // KHZ in 29:5, a fraction of 1/32 kHz below
                self.fc0_result = ((hz * 32 / 1000) as u32) & 0x3FFF_FFFF;
            }
            0xAC..=0xB8 => self.wake_sleep[(offset - 0xAC) as usize / 4] = value,
            0xC8 => self.inte = value & 1,
            0xCC => self.intf = value & 1,
            _ => {}
        }
    }
}

/// The tick generators, by index: their CTRL, CYCLES, COUNT at `0x0C ×
/// index`.
pub mod tick {
    pub const PROC0: usize = 0;
    pub const PROC1: usize = 1;
    pub const TIMER0: usize = 2;
    pub const TIMER1: usize = 3;
    pub const WATCHDOG: usize = 4;
    pub const RISCV: usize = 5;
    pub const COUNT: usize = 6;
}

/// The tick generators (datasheet 8.5): each divides clk_ref by CYCLES
/// while CTRL.ENABLE.
#[derive(Debug, Clone, Default)]
pub struct Ticks {
    ctrl: [u32; tick::COUNT],
    cycles: [u32; tick::COUNT],
}

impl Ticks {
    /// The period of tick generator `n`, picoseconds; `None` while it does
    /// not run.
    pub fn period(&self, n: usize, freqs: &Freqs) -> Option<u64> {
        let cycles = u64::from(self.cycles[n]);
        if self.ctrl[n] & 1 == 0 || cycles == 0 || freqs.reference == 0 {
            return None;
        }
        Some(cycles * PS_PER_S / freqs.reference)
    }

    pub fn read(&self, offset: u32, freqs: &Freqs) -> u32 {
        let n = (offset / 0x0C) as usize;
        if n >= tick::COUNT {
            return 0;
        }
        match offset % 0x0C {
            // CTRL: ENABLE, RUNNING
            0x00 => {
                let running = self.period(n, freqs).is_some();
                (self.ctrl[n] & 1) | (u32::from(running) << 1)
            }
            0x04 => self.cycles[n],
            _ => 0,
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        let n = (offset / 0x0C) as usize;
        if n >= tick::COUNT {
            return;
        }
        match offset % 0x0C {
            0x00 => self.ctrl[n] = value & 1,
            0x04 => self.cycles[n] = value & 0x1FF,
            _ => {}
        }
    }
}

/// CTRL.TRIGGER, ENABLE.
const WD_TRIGGER: u32 = 1 << 31;
const WD_ENABLE: u32 = 1 << 30;
/// REASON.TIMER, FORCE.
const REASON_TIMER: u32 = 1;
const REASON_FORCE: u32 = 2;

#[derive(Debug, Clone)]
pub struct Watchdog {
    ctrl: u32,
    reason: u32,
    pub scratch: [u32; 8],
    /// The counter, in ticks.
    count: u32,
    /// When `count` was last brought up to date, and the picoseconds of the
    /// tick under way then.
    synced: u64,
    partial: u64,
    /// The next reset was asked by TRIGGER.
    forced: bool,
}

impl Default for Watchdog {
    fn default() -> Self {
        Self {
            ctrl: 0x0700_0000,
            reason: 0,
            scratch: [0; 8],
            count: 0,
            synced: 0,
            partial: 0,
            forced: false,
        }
    }
}

impl Watchdog {
    /// The reset of the chip by the watchdog: the scratch registers stay,
    /// REASON tells why.
    pub fn chip_reset(&mut self) {
        self.reason = if self.forced {
            REASON_FORCE
        } else {
            REASON_TIMER
        };
        self.ctrl = 0x0700_0000;
        self.count = 0;
        self.forced = false;
    }

    /// Brings the counter up to `now`, with the watchdog tick's `period`.
    fn sync(&mut self, now: u64, period: Option<u64>) {
        let elapsed = now.saturating_sub(self.synced) + self.partial;
        self.synced = now;
        match period {
            Some(period) => {
                let ticks = elapsed / period;
                self.partial = elapsed % period;
                if self.ctrl & WD_ENABLE != 0 {
                    self.count = self
                        .count
                        .saturating_sub(u32::try_from(ticks).unwrap_or(u32::MAX));
                }
            }
            None => self.partial = 0,
        }
    }

    pub fn peek(&self, offset: u32) -> u32 {
        match offset {
            0x00 => (self.ctrl & !0x00FF_FFFF) | (self.count & 0x00FF_FFFF),
            0x04 => 0,
            0x08 => self.reason,
            0x0C..=0x28 => self.scratch[(offset - 0x0C) as usize / 4],
            _ => 0,
        }
    }

    pub fn read(&mut self, offset: u32, now: u64, period: Option<u64>) -> u32 {
        self.sync(now, period);
        self.peek(offset)
    }

    /// A write; whether it resets the chip (CTRL.TRIGGER).
    pub fn write(&mut self, offset: u32, value: u32, now: u64, period: Option<u64>) -> bool {
        self.sync(now, period);
        match offset {
            0x00 => {
                self.ctrl = value & 0x4700_0000;
                if value & WD_TRIGGER != 0 {
                    self.forced = true;
                    return true;
                }
            }
            0x04 => self.count = value & 0x00FF_FFFF,
            0x0C..=0x28 => self.scratch[(offset - 0x0C) as usize / 4] = value,
            _ => {}
        }
        false
    }

    /// The time it runs out, and whether it ran out by `now`.
    pub fn update(&mut self, now: u64, period: Option<u64>) -> (Option<u64>, bool) {
        self.sync(now, period);
        if self.ctrl & WD_ENABLE == 0 {
            return (None, false);
        }
        if self.count == 0 {
            return (None, true);
        }
        let Some(period) = period else {
            return (None, false);
        };
        (
            Some(now + u64::from(self.count) * period - self.partial),
            false,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::super::CLOCKS;
    use super::*;

    #[test]
    fn the_clocks_reach_150_mhz_from_the_crystal_and_pll_sys() {
        let mut c = Clocks::new(1);
        // at reset: clk_ref and clk_sys from the ring oscillator
        assert_eq!((c.freqs().reference, c.freqs().sys), (ROSC_HZ, ROSC_HZ));
        c.write(XOSC, 0x00, (ENABLE_MAGIC << 12) | 0xAA0);
        assert_eq!(c.peek(XOSC, 0x04) >> 31, 1, "stable");
        // 12 MHz / 1 × 125 / (5 × 2)
        c.write(PLL_SYS, 0x00, 1);
        c.write(PLL_SYS, 0x08, 125);
        c.write(PLL_SYS, 0x04, PWR_POSTDIVPD);
        assert!(c.peek(PLL_SYS, 0x00) & PLL_LOCK != 0);
        c.write(PLL_SYS, 0x0C, (5 << 16) | (2 << 12));
        c.write(PLL_SYS, 0x04, 0);
        assert_eq!(c.freqs().pll_sys, 150_000_000);
        // clk_ref from the crystal, clk_sys from its aux mux's PLL_SYS
        c.write(CLOCKS, 0x30, 2);
        assert_eq!(c.peek(CLOCKS, 0x38), 1 << 2);
        c.write(CLOCKS, 0x3C, 1);
        assert_eq!(c.peek(CLOCKS, 0x44), 1 << 1);
        let f = c.freqs();
        assert_eq!((f.reference, f.sys), (12_000_000, 150_000_000));
        // clk_sys ÷ 1.5 by its fraction; clk_peri from clk_sys
        c.write(CLOCKS, 0x40, (1 << 16) | 0x8000);
        assert_eq!(c.freqs().sys, 100_000_000);
        c.write(CLOCKS, 0x48, ENABLE);
        assert_eq!(c.freqs().peri, 100_000_000);
        assert!(c.peek(CLOCKS, 0x48) & ENABLED != 0);
    }

    #[test]
    fn the_watchdog_counts_its_ticks_down_once_each() {
        let freqs = Freqs {
            reference: 12_000_000,
            ..Freqs::default()
        };
        let mut ticks = Ticks::default();
        assert_eq!(ticks.period(tick::WATCHDOG, &freqs), None);
        ticks.write(0x34, 12);
        ticks.write(0x30, 1);
        let period = ticks.period(tick::WATCHDOG, &freqs);
        assert_eq!(period, Some(1_000_000));
        let mut wd = Watchdog::default();
        wd.write(0x04, 1000, 0, period);
        wd.write(0x00, WD_ENABLE, 0, period);
        // 1000 ticks of 1 µs: 1 ms
        assert_eq!(wd.update(0, period), (Some(1_000_000_000), false));
        assert_eq!(wd.read(0x00, 400_000_000, period) & 0x00FF_FFFF, 600);
        assert_eq!(wd.update(1_000_000_000, period), (None, true));
    }
}
