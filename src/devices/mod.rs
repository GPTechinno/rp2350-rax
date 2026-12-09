//! The peripherals and their place in the memory map (datasheet 2.2,
//! "Address map"): the APB peripherals from 0x4000_0000 every 32 KB, the AHB
//! ones from 0x5000_0000 (DMA, the USB controller and its DPRAM, the PIOs,
//! the XIP's auxiliary port, HSTX's FIFO), the OTP's read aliases at
//! 0x4013_0000, and the SIO at 0xD000_0000.
//!
//! Each register of a peripheral other than the SIO, the DPRAM and the OTP
//! data has three more addresses (datasheet 2.1.3): +0x1000 XORs the
//! written bits into it, +0x2000 sets them, +0x3000 clears them; the
//! peripheral sees one write of the result. A byte or halfword written to a
//! peripheral reaches the whole register, replicated across its bytes, as on
//! the chip's buses (2.1.5). A block RESETS holds in reset ignores writes and
//! keeps its reset values; the first such write to each is reported.
//!
//! The peripherals not modelled are registers that keep what is written; the
//! first access to each is reported in [`Peripherals::log`], with the PC
//! that made it.

pub mod clocks;
pub mod dma;
pub mod gpio;
pub mod i2c;
pub mod otp;
pub mod pio;
pub mod powman;
pub mod regfile;
pub mod sio;
pub mod timer;
pub mod uart;
pub mod usb;

use std::collections::BTreeMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};

use clocks::{Clocks, Freqs, Resets, Ticks, Watchdog, reset_bit, tick};
use dma::Dma;
use gpio::Io;
use i2c::I2c;
use otp::Otp;
use pio::Pio;
use powman::{Powman, chip_reset};
use regfile::RegFile;
use sio::Sio;
use timer::{Source, Timer};
use uart::Uart;
use usb::Usb;

/// The virtual time in picoseconds and the PC of the instruction running,
/// shared by the machine with the peripherals; `kick` asks the machine to
/// service the peripherals after the instruction (a register was written).
#[derive(Default)]
pub struct Clock {
    pub now: AtomicU64,
    pub pc: AtomicU32,
    pub kick: AtomicBool,
}

impl Clock {
    pub fn now(&self) -> u64 {
        self.now.load(Ordering::Relaxed)
    }

    pub fn pc(&self) -> u32 {
        self.pc.load(Ordering::Relaxed)
    }
}

/// Memory as the DMA sees it, apart from the peripherals: the ROM, the
/// flash through the XIP, the SRAM.
pub trait Memory {
    /// Reads `buf.len()` bytes at `address`; `false` if nothing is there.
    fn read(&mut self, address: u32, buf: &mut [u8]) -> bool;
    /// Writes `data` at `address`; `false` if nothing writable is there.
    fn write(&mut self, address: u32, data: &[u8]) -> bool;
}

/// What an access to a peripheral may need of the machine.
pub struct Ctx {
    /// Virtual time, picoseconds.
    pub now: u64,
}

impl Ctx {
    pub fn at(now: u64) -> Self {
        Ctx { now }
    }
}

/// Interrupt numbers (datasheet 3.2).
pub mod irq {
    pub const TIMER0_0: u32 = 0;
    pub const TIMER1_0: u32 = 4;
    pub const DMA_0: u32 = 10;
    pub const USBCTRL: u32 = 14;
    pub const PIO0_0: u32 = 15;
    pub const IO_BANK0: u32 = 21;
    pub const SIO_FIFO: u32 = 25;
    pub const SIO_BELL: u32 = 26;
    pub const UART0: u32 = 33;
    pub const UART1: u32 = 34;
    pub const I2C0: u32 = 36;
    /// The NVIC's interrupt lines.
    pub const COUNT: usize = 52;
}

pub const SYSINFO: u32 = 0x4000_0000;
pub const SYSCFG: u32 = 0x4000_8000;
pub const CLOCKS: u32 = 0x4001_0000;
pub const PSM: u32 = 0x4001_8000;
pub const RESETS: u32 = 0x4002_0000;
pub const IO_BANK0: u32 = 0x4002_8000;
pub const IO_QSPI: u32 = 0x4003_0000;
pub const PADS_BANK0: u32 = 0x4003_8000;
pub const PADS_QSPI: u32 = 0x4004_0000;
pub const XOSC: u32 = 0x4004_8000;
pub const PLL_SYS: u32 = 0x4005_0000;
pub const PLL_USB: u32 = 0x4005_8000;
pub const ACCESSCTRL: u32 = 0x4006_0000;
pub const BUSCTRL: u32 = 0x4006_8000;
pub const UART0: u32 = 0x4007_0000;
pub const UART1: u32 = 0x4007_8000;
pub const SPI0: u32 = 0x4008_0000;
pub const SPI1: u32 = 0x4008_8000;
pub const I2C0: u32 = 0x4009_0000;
pub const I2C1: u32 = 0x4009_8000;
pub const ADC: u32 = 0x400A_0000;
pub const PWM: u32 = 0x400A_8000;
pub const TIMER0: u32 = 0x400B_0000;
pub const TIMER1: u32 = 0x400B_8000;
pub const HSTX_CTRL: u32 = 0x400C_0000;
pub const XIP_CTRL: u32 = 0x400C_8000;
pub const QMI: u32 = 0x400D_0000;
pub const WATCHDOG: u32 = 0x400D_8000;
pub const BOOTRAM: u32 = 0x400E_0000;
pub const ROSC: u32 = 0x400E_8000;
pub const TRNG: u32 = 0x400F_0000;
pub const SHA256: u32 = 0x400F_8000;
pub const POWMAN: u32 = 0x4010_0000;
pub const TICKS: u32 = 0x4010_8000;
pub const OTP: u32 = 0x4012_0000;
/// The OTP's read aliases: ECC, raw, and their guarded views.
pub const OTP_DATA: u32 = 0x4013_0000;
const OTP_DATA_END: u32 = 0x4014_0000;
pub const GLITCH_DETECTOR: u32 = 0x4015_8000;
pub const TBMAN: u32 = 0x4016_0000;
pub const DMA: u32 = 0x5000_0000;
pub const USBCTRL_DPRAM: u32 = 0x5010_0000;
pub const USBCTRL_REGS: u32 = 0x5011_0000;
pub const PIO0: u32 = 0x5020_0000;
pub const PIO1: u32 = 0x5030_0000;
pub const PIO2: u32 = 0x5040_0000;
pub const XIP_AUX: u32 = 0x5050_0000;
pub const HSTX_FIFO: u32 = 0x5060_0000;
pub const CORESIGHT_TRACE: u32 = 0x5070_0000;
pub const SIO: u32 = 0xD000_0000;
const SIO_SIZE: u32 = 0x200;
const DPRAM_SIZE: usize = 0x1000;
const BOOTRAM_SIZE: usize = 0x400;

/// The blocks with the atomic aliases, by base.
const ALIASED: [u32; 45] = [
    SYSINFO,
    SYSCFG,
    CLOCKS,
    PSM,
    RESETS,
    IO_BANK0,
    IO_QSPI,
    PADS_BANK0,
    PADS_QSPI,
    XOSC,
    PLL_SYS,
    PLL_USB,
    ACCESSCTRL,
    BUSCTRL,
    UART0,
    UART1,
    SPI0,
    SPI1,
    I2C0,
    I2C1,
    ADC,
    PWM,
    TIMER0,
    TIMER1,
    HSTX_CTRL,
    XIP_CTRL,
    QMI,
    WATCHDOG,
    BOOTRAM,
    ROSC,
    TRNG,
    SHA256,
    POWMAN,
    TICKS,
    OTP,
    GLITCH_DETECTOR,
    TBMAN,
    DMA,
    USBCTRL_REGS,
    PIO0,
    PIO1,
    PIO2,
    XIP_AUX,
    HSTX_FIFO,
    CORESIGHT_TRACE,
];

/// SYSINFO.CHIP_ID of an RP2350 A2: revision 2, part 4, manufacturer 0x493.
pub const CHIP_ID: u32 = 0x2000_4927;
/// SYSINFO.PLATFORM: ASIC.
const PLATFORM_ASIC: u32 = 1 << 1;
/// PSM.DONE: every stage of the power-on state machine done.
const PSM_DONE: u32 = 0x01FF_FFFF;
/// OTP.USR: DCTRL, the read aliases enabled.
const OTP_USR_DCTRL: u32 = 1;

/// Why the chip was reset, for the machine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResetCause {
    /// The watchdog's timer ran out, or its CTRL.TRIGGER was written.
    Watchdog,
}

/// The blocks a boot ROM leaves out of reset when it enters an image: the
/// TRNG, SHA-256 and SYSINFO it used for the per-boot random, TIMER0, the
/// IO and pad banks it resets on each boot, the USB controller whose RAM it
/// used.
pub const ROM_UNRESET: u32 = reset_bit::TRNG
    | reset_bit::SHA256
    | reset_bit::SYSINFO
    | reset_bit::TIMER0
    | reset_bit::PADS_QSPI
    | reset_bit::IO_QSPI
    | reset_bit::IO_BANK0
    | reset_bit::PADS_BANK0
    | reset_bit::USBCTRL;

/// The boot RAM (datasheet 2.2.4): 1 KB of memory, then its registers at
/// 0x800 (WRITE_ONCE0-1, BOOTLOCK_STAT, BOOTLOCK0-7).
#[derive(Debug, Clone)]
pub struct BootRam {
    pub ram: Vec<u8>,
    write_once: [u32; 2],
    locks: u32,
}

impl Default for BootRam {
    fn default() -> Self {
        Self {
            ram: vec![0; BOOTRAM_SIZE],
            write_once: [0; 2],
            locks: 0,
        }
    }
}

impl BootRam {
    fn read(&mut self, offset: u32) -> u32 {
        match offset {
            0x000..0x400 => {
                let o = (offset & !3) as usize;
                u32::from_le_bytes(self.ram[o..o + 4].try_into().unwrap_or([0; 4]))
            }
            0x800 | 0x804 => self.write_once[(offset as usize - 0x800) / 4],
            0x808 => self.locks,
            // a boot lock is claimed by the read that finds it free
            0x80C..=0x828 => {
                let bit = 1 << ((offset - 0x80C) / 4);
                if self.locks & bit != 0 {
                    0
                } else {
                    self.locks |= bit;
                    bit
                }
            }
            _ => 0,
        }
    }

    fn peek(&self, offset: u32) -> u32 {
        match offset {
            0x000..0x400 => {
                let o = (offset & !3) as usize;
                u32::from_le_bytes(self.ram[o..o + 4].try_into().unwrap_or([0; 4]))
            }
            0x800 | 0x804 => self.write_once[(offset as usize - 0x800) / 4],
            0x808 => self.locks,
            _ => 0,
        }
    }

    fn write(&mut self, offset: u32, size: u32, value: u32) {
        match offset {
            0x000..0x400 => {
                let o = offset as usize;
                let bytes = value.to_le_bytes();
                let n = size as usize;
                self.ram[o..o + n].copy_from_slice(&bytes[..n]);
            }
            // bits can only be set
            0x800 | 0x804 => self.write_once[(offset as usize - 0x800) / 4] |= value,
            0x808 => self.locks = value & 0xFF,
            0x80C..=0x828 => self.locks &= !(1 << ((offset - 0x80C) / 4)),
            _ => {}
        }
    }
}

pub struct Peripherals {
    pub clock: Arc<Clock>,
    pub resets: Resets,
    pub clocks: Clocks,
    pub ticks: Ticks,
    pub watchdog: Watchdog,
    pub timer: [Timer; 2],
    pub sio: Sio,
    pub io: Io,
    pub uart: [Uart; 2],
    pub i2c: [I2c; 2],
    pub dma: Dma,
    pub pio: [Pio; 3],
    pub otp: Otp,
    pub powman: Powman,
    pub bootram: BootRam,
    pub usb: Usb,
    /// The blocks not modelled, by base.
    other: BTreeMap<u32, RegFile>,
    /// The registers of modelled blocks not modelled themselves (the
    /// SIO's) already reported.
    seen: std::collections::HashSet<u32>,
    /// The blocks already reported written while held in reset.
    held: std::collections::HashSet<u32>,
    /// Reported once each: accesses to registers not modelled, and the
    /// peripherals' notes.
    pub log: Vec<String>,
    reset_request: Option<ResetCause>,
    /// SYSINFO.PACKAGE_SEL: 1 for QFN-60 (RP2350A), 0 for QFN-80.
    package_sel: u32,
}

fn other_blocks(package_sel: u32) -> BTreeMap<u32, RegFile> {
    // QMI's ATRANS0-7: 4 MB windows onto the flash's first 16 MB, in order
    let atrans: Vec<(u32, u32)> = (0..8)
        .map(|n| (0x34 + 4 * n, (0x400 << 16) | (0x400 * (n % 4))))
        .collect();
    [
        (
            SYSINFO,
            RegFile::with(&[(0x00, CHIP_ID), (0x04, package_sel), (0x08, PLATFORM_ASIC)]),
        ),
        (SYSCFG, RegFile::default()),
        (PSM, RegFile::with(&[(0x0C, PSM_DONE)])),
        (ACCESSCTRL, RegFile::default()),
        (BUSCTRL, RegFile::default()),
        (SPI0, RegFile::default()),
        (SPI1, RegFile::default()),
        (ADC, RegFile::default()),
        (PWM, RegFile::default()),
        (HSTX_CTRL, RegFile::default()),
        (XIP_CTRL, RegFile::default()),
        (QMI, RegFile::with(&atrans)),
        (TRNG, RegFile::default()),
        (SHA256, RegFile::default()),
        (OTP, RegFile::with(&[(0x128, OTP_USR_DCTRL)])),
        (GLITCH_DETECTOR, RegFile::default()),
        (TBMAN, RegFile::with(&[(0x00, 0x5)])),
        (XIP_AUX, RegFile::default()),
        (HSTX_FIFO, RegFile::default()),
        (CORESIGHT_TRACE, RegFile::default()),
    ]
    .into_iter()
    .collect()
}

/// PIO0, PIO1 or PIO2's index.
fn pio_index(base: u32) -> usize {
    match base {
        PIO0 => 0,
        PIO1 => 1,
        _ => 2,
    }
}

/// The RESETS bit of the block at `base`, if RESETS holds it.
fn reset_bit_of(base: u32) -> Option<u32> {
    Some(match base {
        ADC => reset_bit::ADC,
        BUSCTRL => reset_bit::BUSCTRL,
        DMA => reset_bit::DMA,
        HSTX_CTRL | HSTX_FIFO => reset_bit::HSTX,
        I2C0 => reset_bit::I2C0,
        I2C1 => reset_bit::I2C1,
        IO_BANK0 => reset_bit::IO_BANK0,
        IO_QSPI => reset_bit::IO_QSPI,
        PADS_BANK0 => reset_bit::PADS_BANK0,
        PADS_QSPI => reset_bit::PADS_QSPI,
        PIO0 => reset_bit::PIO0,
        PIO1 => reset_bit::PIO1,
        PIO2 => reset_bit::PIO2,
        PLL_SYS => reset_bit::PLL_SYS,
        PLL_USB => reset_bit::PLL_USB,
        PWM => reset_bit::PWM,
        SHA256 => reset_bit::SHA256,
        SPI0 => reset_bit::SPI0,
        SPI1 => reset_bit::SPI1,
        SYSCFG => reset_bit::SYSCFG,
        SYSINFO => reset_bit::SYSINFO,
        TBMAN => reset_bit::TBMAN,
        TIMER0 => reset_bit::TIMER0,
        TIMER1 => reset_bit::TIMER1,
        TRNG => reset_bit::TRNG,
        UART0 => reset_bit::UART0,
        UART1 => reset_bit::UART1,
        USBCTRL_DPRAM | USBCTRL_REGS => reset_bit::USBCTRL,
        _ => return None,
    })
}

/// The blocks that keep what is written which RESETS returns to their reset
/// values: each block's bit and base.
const REGFILE_RESETS: [(u32, u32); 9] = [
    (reset_bit::ADC, ADC),
    (reset_bit::BUSCTRL, BUSCTRL),
    (reset_bit::HSTX, HSTX_CTRL),
    (reset_bit::PWM, PWM),
    (reset_bit::SHA256, SHA256),
    (reset_bit::SPI0, SPI0),
    (reset_bit::SPI1, SPI1),
    (reset_bit::SYSCFG, SYSCFG),
    (reset_bit::TRNG, TRNG),
];

impl Peripherals {
    /// The peripherals of a chip with `pins` GPIOs in bank 0 (30 or 48), the
    /// ring oscillator's random bits from `seed`, the 64-bit `chip_id` in the
    /// OTP.
    pub fn new(clock: Arc<Clock>, pins: usize, seed: u64, chip_id: u64) -> Self {
        let package_sel = u32::from(pins < gpio::MAX_PINS);
        Self {
            clock,
            resets: Resets::default(),
            clocks: Clocks::new(seed),
            ticks: Ticks::default(),
            watchdog: Watchdog::default(),
            timer: [Timer::default(), Timer::default()],
            sio: Sio::default(),
            io: Io::new(pins),
            uart: [Uart::default(), Uart::default()],
            i2c: [I2c::default(), I2c::default()],
            dma: Dma::default(),
            pio: [Pio::default(), Pio::default(), Pio::default()],
            otp: Otp::new(chip_id),
            powman: Powman::default(),
            bootram: BootRam::default(),
            usb: Usb::default(),
            other: other_blocks(package_sel),
            seen: Default::default(),
            held: Default::default(),
            log: Vec::new(),
            reset_request: None,
            package_sel,
        }
    }

    /// The frequencies of the clocks, Hz.
    pub fn freqs(&self) -> Freqs {
        self.clocks.freqs()
    }

    /// A chip reset (the watchdog's): the peripherals back to their reset
    /// values, but for the watchdog's scratch registers and reason, POWMAN,
    /// the pads' isolation latches and the board's side (pins driven,
    /// devices on the buses, the flash).
    pub fn reset(&mut self, cause: ResetCause) {
        let ResetCause::Watchdog = cause;
        self.resets = Resets::default();
        self.clocks.reset();
        self.ticks = Ticks::default();
        self.watchdog.chip_reset();
        self.timer = [Timer::default(), Timer::default()];
        self.io.reset(&self.sio);
        self.sio.reset();
        for uart in &mut self.uart {
            uart.reset();
        }
        for i2c in &mut self.i2c {
            i2c.reset();
        }
        self.dma = Dma::default();
        for pio in &mut self.pio {
            pio.reset();
        }
        self.bootram = BootRam::default();
        self.usb.reset(self.clock.now());
        self.other = other_blocks(self.package_sel);
        self.reset_request = None;
        self.powman
            .set_reset_cause(chip_reset::HAD_WATCHDOG_RESET_PSM);
    }

    /// A power-on reset: also the watchdog's scratch registers, POWMAN and
    /// the pads' latches.
    pub fn power_on_reset(&mut self) {
        self.reset(ResetCause::Watchdog);
        self.watchdog = Watchdog::default();
        self.powman = Powman::default();
        self.io.power_on();
    }

    /// What the boot ROM does to the peripherals before it enters an image:
    /// it resets and releases TIMER0 and the IO and pad banks (bank 0's pads
    /// isolated first, so that their latches keep what they presented),
    /// takes the QSPI pads out of isolation, and leaves the blocks of
    /// [`ROM_UNRESET`] out of reset.
    pub fn rom_boot(&mut self) {
        let cycled = reset_bit::TIMER0
            | reset_bit::PADS_QSPI
            | reset_bit::IO_QSPI
            | reset_bit::IO_BANK0
            | reset_bit::PADS_BANK0;
        self.reset_blocks(cycled);
        self.io.rom_boot();
        let reset = self.resets.read(0x00) & !ROM_UNRESET;
        self.resets.write(0x00, reset);
    }

    /// The reset a peripheral asked for, taken.
    pub fn take_reset(&mut self) -> Option<ResetCause> {
        self.reset_request.take()
    }

    /// Asks the machine for a chip reset (the watchdog's).
    pub fn request_reset(&mut self) {
        self.reset_request = Some(ResetCause::Watchdog);
    }

    /// Puts the blocks of `bits` into reset, which returns their registers
    /// to their reset values.
    fn reset_blocks(&mut self, bits: u32) {
        if bits & reset_bit::IO_BANK0 != 0 {
            self.io.reset_bank0();
        }
        if bits & reset_bit::IO_QSPI != 0 {
            self.io.reset_qspi();
        }
        if bits & reset_bit::PADS_BANK0 != 0 {
            self.io.reset_pads_bank0(&self.sio);
        }
        if bits & reset_bit::PADS_QSPI != 0 {
            self.io.reset_pads_qspi();
        }
        if bits & reset_bit::PLL_SYS != 0 {
            self.clocks.pll_sys.reset();
        }
        if bits & reset_bit::PLL_USB != 0 {
            self.clocks.pll_usb.reset();
        }
        if bits & reset_bit::TIMER0 != 0 {
            self.timer[0] = Timer::default();
        }
        if bits & reset_bit::TIMER1 != 0 {
            self.timer[1] = Timer::default();
        }
        if bits & reset_bit::DMA != 0 {
            self.dma = Dma::default();
        }
        for (i, bit) in [reset_bit::PIO0, reset_bit::PIO1, reset_bit::PIO2]
            .into_iter()
            .enumerate()
        {
            if bits & bit != 0 {
                self.pio[i].reset();
            }
        }
        if bits & reset_bit::I2C0 != 0 {
            self.i2c[0].reset();
        }
        if bits & reset_bit::I2C1 != 0 {
            self.i2c[1].reset();
        }
        if bits & reset_bit::UART0 != 0 {
            self.uart[0].reset();
        }
        if bits & reset_bit::UART1 != 0 {
            self.uart[1].reset();
        }
        if bits & reset_bit::USBCTRL != 0 {
            self.usb.reset(self.clock.now());
        }
        let fresh = other_blocks(self.package_sel);
        for (bit, base) in REGFILE_RESETS {
            if bits & bit != 0
                && let Some(regs) = fresh.get(&base)
            {
                self.other.insert(base, regs.clone());
            }
        }
    }

    /// The base of the block `address` falls in, its alias (0 plain, 1 XOR,
    /// 2 set, 3 clear) and the offset of the register.
    fn decode(address: u32) -> Option<(u32, u32, u32)> {
        if (SIO..SIO + SIO_SIZE).contains(&address) {
            return Some((SIO, 0, address - SIO));
        }
        if (OTP_DATA..OTP_DATA_END).contains(&address) {
            return Some((OTP_DATA, 0, address - OTP_DATA));
        }
        if (USBCTRL_DPRAM..USBCTRL_DPRAM + DPRAM_SIZE as u32).contains(&address) {
            return Some((USBCTRL_DPRAM, 0, address - USBCTRL_DPRAM));
        }
        let base = address & !0x7FFF;
        if address & 0x4000 == 0 && ALIASED.contains(&base) {
            return Some((base, (address >> 12) & 3, address & 0xFFF));
        }
        None
    }

    /// Whether `address` is a peripheral's.
    pub fn maps(address: u32) -> bool {
        Self::decode(address).is_some()
    }

    /// A read of `size` bytes at `address`; `None` where nothing is mapped.
    pub fn read(&mut self, address: u32, size: u32, ctx: &mut Ctx) -> Option<u32> {
        let (base, _, offset) = Self::decode(address)?;
        if base == USBCTRL_DPRAM {
            let word = self.usb.dpram_read(offset);
            return Some(regfile::sub_read(word, offset, size));
        }
        if base == OTP_DATA {
            let word = self.otp.read(offset & !3)?;
            return Some(regfile::sub_read(word, offset, size));
        }
        let word = self.read_reg(base, offset & !3, ctx);
        Some(regfile::sub_read(word, offset, size))
    }

    /// A write of `size` bytes at `address`; `false` where nothing is mapped.
    pub fn write(&mut self, address: u32, size: u32, value: u32, ctx: &mut Ctx) -> bool {
        let Some((base, alias, offset)) = Self::decode(address) else {
            return false;
        };
        // a block held in reset keeps its reset values
        if let Some(bit) = reset_bit_of(base)
            && !self.resets.running(bit)
        {
            if self.held.insert(base) {
                let pc = self.clock.pc();
                self.log.push(format!(
                    "write to {address:#010x} while its block is held in reset (RESETS bit {}) at {pc:#010x}: ignored",
                    bit.trailing_zeros()
                ));
            }
            return true;
        }
        match base {
            // memory: only the bytes written
            USBCTRL_DPRAM => {
                self.usb.dpram_write(offset, size, value, ctx.now);
                self.clock.kick.store(true, Ordering::Relaxed);
                return true;
            }
            // read-only
            OTP_DATA => return false,
            BOOTRAM if offset < BOOTRAM_SIZE as u32 && alias == 0 => {
                self.bootram.write(offset, size, value);
                return true;
            }
            _ => {}
        }
        // narrow writes reach the whole register, replicated
        let value = match size {
            1 => (value & 0xFF) * 0x0101_0101,
            2 => (value & 0xFFFF) * 0x0001_0001,
            _ => value,
        };
        let offset = offset & !3;
        let value = match alias {
            0 => value,
            alias => {
                let old = self.peek_reg(base, offset);
                match alias {
                    1 => old ^ value,
                    2 => old | value,
                    _ => old & !value,
                }
            }
        };
        self.write_reg(base, offset, value, ctx);
        self.clock.kick.store(true, Ordering::Relaxed);
        true
    }

    /// What the timer `n` counts on.
    fn timer_source(&self, n: usize, freqs: &Freqs) -> Source {
        let generator = if n == 0 { tick::TIMER0 } else { tick::TIMER1 };
        Source {
            tick: self.ticks.period(generator, freqs),
            sys: Freqs::period(freqs.sys),
        }
    }

    fn watchdog_tick(&self, freqs: &Freqs) -> Option<u64> {
        self.ticks.period(tick::WATCHDOG, freqs)
    }

    /// The register at `offset` of the block at `base`, without side effects
    /// (for the atomic aliases).
    fn peek_reg(&self, base: u32, offset: u32) -> u32 {
        match base {
            RESETS => self.resets.read(offset),
            CLOCKS | XOSC | ROSC | PLL_SYS | PLL_USB => self.clocks.peek(base, offset),
            TICKS => self.ticks.read(offset, &self.freqs()),
            WATCHDOG => self.watchdog.peek(offset),
            TIMER0 => self.timer[0].peek(offset),
            TIMER1 => self.timer[1].peek(offset),
            IO_BANK0 | IO_QSPI | PADS_BANK0 | PADS_QSPI => self.io.peek(base, offset),
            UART0 => self.uart[0].peek(offset),
            UART1 => self.uart[1].peek(offset),
            I2C0 => self.i2c[0].peek(offset),
            I2C1 => self.i2c[1].peek(offset),
            DMA => self.dma.peek(offset),
            USBCTRL_REGS => self.usb.peek(offset),
            PIO0 | PIO1 | PIO2 => self.pio[pio_index(base)].peek(offset),
            POWMAN => self.powman.read(offset),
            BOOTRAM => self.bootram.peek(offset),
            _ => self.other.get(&base).map_or(0, |r| r.get(offset)),
        }
    }

    fn read_reg(&mut self, base: u32, offset: u32, ctx: &mut Ctx) -> u32 {
        let freqs = self.freqs();
        match base {
            SIO => {
                if !Sio::modelled(offset) {
                    self.note(SIO, offset);
                }
                let pins = self.io.levels(&self.sio) as u32;
                let hi = self.io.hi_levels(&self.sio);
                self.sio.read(offset, pins, hi)
            }
            UART0 => self.uart[0].read(offset, ctx.now, &freqs),
            UART1 => self.uart[1].read(offset, ctx.now, &freqs),
            I2C0 => self.i2c[0].read(offset, ctx.now, &freqs),
            I2C1 => self.i2c[1].read(offset, ctx.now, &freqs),
            PIO0 | PIO1 | PIO2 => {
                let i = pio_index(base);
                self.pio[i].inputs = self.io.pio_inputs(&self.sio, self.pio[i].gpiobase());
                let value = self.pio[i].read(offset, ctx.now, &freqs);
                self.io.outputs_changed(ctx.now, &self.sio, &mut self.pio);
                value
            }
            TIMER0 | TIMER1 => {
                let n = usize::from(base == TIMER1);
                let source = self.timer_source(n, &freqs);
                self.timer[n].read(offset, ctx.now, source)
            }
            WATCHDOG => {
                let period = self.watchdog_tick(&freqs);
                self.watchdog.read(offset, ctx.now, period)
            }
            CLOCKS | XOSC | ROSC | PLL_SYS | PLL_USB => self.clocks.read(base, offset),
            IO_BANK0 | IO_QSPI | PADS_BANK0 | PADS_QSPI => self.io.read(base, offset, &self.sio),
            BOOTRAM => self.bootram.read(offset),
            RESETS | TICKS | POWMAN | DMA | USBCTRL_REGS => self.peek_reg(base, offset),
            _ => {
                let value = self.peek_reg(base, offset);
                self.note(base, offset);
                value
            }
        }
    }

    fn write_reg(&mut self, base: u32, offset: u32, value: u32, ctx: &mut Ctx) {
        let freqs = self.freqs();
        match base {
            SIO => {
                if !Sio::modelled(offset) {
                    self.note(SIO, offset);
                }
                self.sio.write(offset, value);
                // the outputs of the SIO's GPIO may have changed
                self.io.outputs_changed(ctx.now, &self.sio, &mut self.pio);
            }
            RESETS => {
                let asserted = self.resets.write(offset, value);
                if asserted != 0 {
                    self.reset_blocks(asserted);
                }
            }
            CLOCKS | XOSC | ROSC | PLL_SYS | PLL_USB | TICKS => {
                // the timers' ticks and the peripherals' clocks change with
                // them
                self.sync_counters(ctx.now, &freqs);
                if base == TICKS {
                    self.ticks.write(offset, value);
                } else {
                    self.clocks.write(base, offset, value);
                }
            }
            WATCHDOG => {
                let period = self.watchdog_tick(&freqs);
                if self.watchdog.write(offset, value, ctx.now, period) {
                    self.reset_request = Some(ResetCause::Watchdog);
                }
            }
            TIMER0 | TIMER1 => {
                let n = usize::from(base == TIMER1);
                let source = self.timer_source(n, &freqs);
                self.timer[n].write(offset, value, ctx.now, source);
            }
            IO_BANK0 | IO_QSPI | PADS_BANK0 | PADS_QSPI => {
                self.io.write(base, offset, value, ctx.now, &self.sio);
            }
            UART0 => self.uart[0].write(offset, value, ctx.now, &freqs),
            UART1 => self.uart[1].write(offset, value, ctx.now, &freqs),
            I2C0 => self.i2c[0].write(offset, value, ctx.now, &freqs),
            I2C1 => self.i2c[1].write(offset, value, ctx.now, &freqs),
            DMA => self.dma.write(offset, value),
            USBCTRL_REGS => self.usb.write(offset, value, ctx.now),
            PIO0 | PIO1 | PIO2 => {
                let i = pio_index(base);
                self.pio[i].inputs = self.io.pio_inputs(&self.sio, self.pio[i].gpiobase());
                self.pio[i].write(offset, value, ctx.now, &freqs);
                self.io.outputs_changed(ctx.now, &self.sio, &mut self.pio);
            }
            POWMAN => {
                if self.powman.write(offset, value) {
                    let pc = self.clock.pc();
                    self.log.push(format!(
                        "POWMAN write to {:#010x} without its password at {pc:#010x}",
                        base + offset
                    ));
                }
            }
            BOOTRAM => self.bootram.write(offset, 4, value),
            _ => {
                self.note(base, offset);
                if let Some(regs) = self.other.get_mut(&base) {
                    regs.set(offset, value);
                }
            }
        }
    }

    /// Brings the timers and the watchdog up to `now` at the clocks they
    /// had until then.
    fn sync_counters(&mut self, now: u64, freqs: &Freqs) {
        for n in 0..2 {
            let source = self.timer_source(n, freqs);
            self.timer[n].sync(now, source);
        }
        let period = self.watchdog_tick(freqs);
        self.watchdog.update(now, period);
    }

    fn note(&mut self, base: u32, offset: u32) {
        let quiet = matches!(base, SYSINFO | SYSCFG | PSM | TBMAN | ACCESSCTRL | BUSCTRL);
        if let Some(regs) = self.other.get_mut(&base) {
            if !regs.first(offset) || quiet {
                return;
            }
        } else if !self.seen.insert(base + offset) {
            return;
        }
        let pc = self.clock.pc();
        self.log.push(format!(
            "first access to {:#010x} (not modelled) at {pc:#010x}",
            base + offset
        ));
    }

    /// Advances the peripherals to `now`: their transfers, the DMA (through
    /// `mem`); returns the time of the next thing to happen.
    pub fn update(&mut self, now: u64, mem: &mut dyn Memory) -> Option<u64> {
        let freqs = self.freqs();
        let mut next: Option<u64> = None;
        let mut at = |t: Option<u64>| {
            if let Some(t) = t {
                next = Some(next.map_or(t, |n| n.min(t)));
            }
        };
        for n in 0..2 {
            let source = self.timer_source(n, &freqs);
            at(self.timer[n].update(now, source));
        }
        let period = self.watchdog_tick(&freqs);
        let (wd, reset) = self.watchdog.update(now, period);
        at(wd);
        if reset {
            self.reset_request = Some(ResetCause::Watchdog);
        }
        for uart in &mut self.uart {
            at(uart.update(now, &freqs));
        }
        for i2c in &mut self.i2c {
            at(i2c.update(now, &freqs));
        }
        self.update_pios(now, &freqs, &mut at);
        at(self.usb.update(now));
        // the DMA moves what the peripherals ask for; then they move on
        if self.dma.busy() {
            self.run_dma(now, mem);
            self.update_pios(now, &freqs, &mut at);
            if self.dma.busy() {
                // paced by a peripheral, or the timers: look again soon
                at(Some(now + 1_000_000));
            }
        }
        self.io.outputs_changed(now, &self.sio, &mut self.pio);
        for i in 0..3 {
            let notes = self.pio[i].take_notes();
            self.log
                .extend(notes.into_iter().map(|n| format!("PIO{i}: {n}")));
        }
        let notes = self.usb.take_notes();
        self.log.extend(notes);
        next
    }

    fn update_pios(&mut self, now: u64, freqs: &Freqs, at: &mut impl FnMut(Option<u64>)) {
        for i in 0..3 {
            self.pio[i].inputs = self.io.pio_inputs(&self.sio, self.pio[i].gpiobase());
            at(self.pio[i].update(now, freqs));
        }
    }

    /// Runs the DMA's channels as far as their data requests allow.
    fn run_dma(&mut self, now: u64, mem: &mut dyn Memory) {
        // the transfers of a channel, word by word, so that a paced one
        // stops when its peripheral does
        for _ in 0..4096 {
            let dreqs: Vec<bool> = (0..64).map(|t| self.dreq(t)).collect();
            let Some((ch, read, write, size)) = self.dma.next_transfer(|treq| dreqs[treq as usize])
            else {
                break;
            };
            let mut ctx = Ctx::at(now);
            let (value, read_ok) = self.dma_read(read, size, mem, &mut ctx);
            let value = self.dma.through(ch, value);
            let write_ok = self.dma_write(write, size, value, mem, &mut ctx);
            self.dma.transferred(ch, read_ok, write_ok);
        }
    }

    fn dma_read(
        &mut self,
        address: u32,
        size: u32,
        mem: &mut dyn Memory,
        ctx: &mut Ctx,
    ) -> (u32, bool) {
        if Self::decode(address).is_some() {
            return match self.read(address, size, ctx) {
                Some(value) => (value, true),
                None => (0, false),
            };
        }
        let mut buf = [0u8; 4];
        let ok = mem.read(address, &mut buf[..size as usize]);
        if !ok {
            self.log
                .push(format!("DMA read from {address:#010x}: nothing there"));
        }
        (u32::from_le_bytes(buf), ok)
    }

    fn dma_write(
        &mut self,
        address: u32,
        size: u32,
        value: u32,
        mem: &mut dyn Memory,
        ctx: &mut Ctx,
    ) -> bool {
        if Self::decode(address).is_some() {
            return self.write(address, size, value, ctx);
        }
        let ok = mem.write(address, &value.to_le_bytes()[..size as usize]);
        if !ok {
            self.log
                .push(format!("DMA write to {address:#010x}: nothing there"));
        }
        ok
    }

    /// Whether the data request `treq` is asserted (datasheet 12.6.4.1).
    fn dreq(&self, treq: u32) -> bool {
        let n = treq as usize;
        match treq {
            0x00..=0x17 => {
                let pio = &self.pio[n / 8];
                if n % 8 < 4 {
                    pio.tx_dreq(n % 4)
                } else {
                    pio.rx_dreq(n % 4)
                }
            }
            0x1C => self.uart[0].tx_dreq(),
            0x1D => self.uart[0].rx_dreq(),
            0x1E => self.uart[1].tx_dreq(),
            0x1F => self.uart[1].rx_dreq(),
            // the pacing timers (not modelled: always ready), unpaced
            0x3B..=0x3F => true,
            _ => false,
        }
    }

    /// The interrupt lines that are high, as a mask by IRQ number.
    pub fn irq_lines(&self) -> u64 {
        let mut lines = u64::from(self.timer[0].irq_lines()) << irq::TIMER0_0;
        lines |= u64::from(self.timer[1].irq_lines()) << irq::TIMER1_0;
        for (i, [l0, l1]) in self.pio.iter().map(|p| p.irq()).enumerate() {
            lines |= u64::from(l0) << (irq::PIO0_0 + 2 * i as u32);
            lines |= u64::from(l1) << (irq::PIO0_0 + 1 + 2 * i as u32);
        }
        for (i, line) in self.dma.irq().into_iter().enumerate() {
            lines |= u64::from(line) << (irq::DMA_0 + i as u32);
        }
        if self.usb.irq() {
            lines |= 1 << irq::USBCTRL;
        }
        if self.io.irq_bank0() {
            lines |= 1 << irq::IO_BANK0;
        }
        if self.sio.irq_fifo() {
            lines |= 1 << irq::SIO_FIFO;
        }
        if self.sio.irq_bell() {
            lines |= 1 << irq::SIO_BELL;
        }
        for (i, uart) in self.uart.iter().enumerate() {
            if uart.irq() {
                lines |= 1 << (irq::UART0 + i as u32);
            }
        }
        for (i, i2c) in self.i2c.iter().enumerate() {
            if i2c.irq() {
                lines |= 1 << (irq::I2C0 + i as u32);
            }
        }
        lines
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn periph() -> Peripherals {
        Peripherals::new(Arc::new(Clock::default()), 48, 1, 0x1122_3344_5566_7788)
    }

    #[test]
    fn the_atomic_aliases_xor_set_and_clear() {
        let mut p = periph();
        let mut ctx = Ctx::at(0);
        let scratch = WATCHDOG + 0x0C;
        p.write(scratch, 4, 0xF0F0, &mut ctx);
        p.write(scratch + 0x1000, 4, 0xFF00, &mut ctx);
        assert_eq!(p.read(scratch, 4, &mut ctx), Some(0x0FF0));
        p.write(scratch + 0x2000, 4, 0x000F, &mut ctx);
        p.write(scratch + 0x3000, 4, 0x0F00, &mut ctx);
        assert_eq!(p.read(scratch, 4, &mut ctx), Some(0x00FF));
        // a byte write reaches the whole register, replicated
        p.write(scratch, 1, 0xA5, &mut ctx);
        assert_eq!(p.read(scratch, 4, &mut ctx), Some(0xA5A5_A5A5));
        // beyond a block's 16 KB of aliases, nothing
        assert_eq!(p.read(WATCHDOG + 0x4000, 4, &mut ctx), None);
    }

    #[test]
    fn the_boot_rom_leaves_its_blocks_out_of_reset() {
        let mut p = periph();
        p.rom_boot();
        let mut ctx = Ctx::at(0);
        let done = p.read(RESETS + 0x08, 4, &mut ctx).unwrap();
        assert_eq!(done, ROM_UNRESET);
        // the chip ID in SYSINFO and in the OTP
        assert_eq!(p.read(SYSINFO, 4, &mut ctx), Some(CHIP_ID));
        assert_eq!(p.read(OTP_DATA, 4, &mut ctx), Some(0x5566_7788));
        assert_eq!(p.read(OTP_DATA + 4, 4, &mut ctx), Some(0x1122_3344));
        // an RP2350A says QFN-60
        let mut a = Peripherals::new(Arc::new(Clock::default()), 30, 1, 0);
        assert_eq!(a.read(SYSINFO + 4, 4, &mut ctx), Some(1));
    }
}
