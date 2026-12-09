//! The chip: core 0, a Cortex-M33 running Secure, on the bus, booted from
//! the flash as the boot ROM boots it, run in virtual time.
//!
//! Time advances by one cycle of clk_sys per instruction (11 MHz from the
//! ring oscillator at power-on, what the firmware sets after). While the
//! core sleeps (WFI, WFE), time jumps to the next peripheral event or
//! SysTick interrupt, or to the end of the run, and SysTick counts the
//! cycles skipped. The peripherals are serviced between slices of
//! instructions, and after any instruction that wrote one of their
//! registers: they advance and their interrupt lines are raised (as levels:
//! an interrupt is pended while its line is high and it is neither pending
//! nor active).
//!
//! The boot (power-on, a chip reset by the watchdog, the core's
//! SYSRESETREQ) is the ROM's, done here: its work on the peripherals, the
//! watchdog's boot vector, BOOTSEL (the board holding the flash's chip
//! select low, or the one-shot boot a `reboot` into BOOTSEL leaves) and the
//! flash boot: VTOR at the image's vector table, MSP and PC from it (or from
//! its IMAGE_DEF's ENTRY_POINT), the core in Thread mode, privileged,
//! Secure. In BOOTSEL the chip is in its USB boot loader, which is not
//! modelled: the core does not run ([`Event::UsbBoot`]).
//!
//! The ROM's API functions run natively at their stubs ([`crate::rom`]),
//! each charged [`ROM_CALL_CYCLES`]; a call to one not modelled stops the
//! run ([`Event::RomFunction`]).
//!
//! Core 1 is not run (see [`crate::devices::sio`]).
//!
//! With [`Rp2350::set_fast`], the instructions run in rax's fast loop where
//! it can: the same instructions in the same virtual time. The memory the
//! board changes ([`Rp2350::write_u32`]) is reported to the core's cache of
//! decoded code.

mod bus;

use std::sync::atomic::Ordering;
use std::sync::{Arc, Mutex, MutexGuard};

use rax::isa::arm::common::cpu::{ArmCpu, CpuExit};
use rax::isa::arm::common::memory::ArmMemory;
use rax::isa::arm::cortex_m::{CortexMCpu, CortexMVariant, Nvic};

use bus::Bus;
pub use bus::{ROM_SIZE, SRAM_BASE, SRAM_SIZE, XIP_BASE};

use crate::devices::clocks::{Freqs, tick};
use crate::devices::{Clock, Ctx, Memory, PSM, Peripherals, SYSCFG, TICKS, WATCHDOG, irq};
use crate::rom::{self, Stub, WatchdogBoot, reboot};

/// Instructions between two looks at the peripherals.
const SLICE: u32 = 256;
/// The cycles a call of a ROM function is charged.
pub const ROM_CALL_CYCLES: u64 = 100;
/// The flash bytes the ROM looks for an IMAGE_DEF in.
const IMAGE_DEF_WINDOW: usize = 4096;

/// The package: 30 GPIOs in bank 0 (QFN-60) or 48 (QFN-80).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Variant {
    A,
    B,
}

impl Variant {
    pub fn pins(self) -> usize {
        match self {
            Variant::A => 30,
            Variant::B => 48,
        }
    }
}

pub struct Config {
    pub variant: Variant,
    /// The flash's size, bytes.
    pub flash_size: usize,
    /// Seed of the ring oscillator's random bits.
    pub seed: u64,
    /// The chip's 64-bit random ID, in the OTP's rows 0-3.
    pub chip_id: u64,
    /// Images loaded before the ELF: (address, bytes) in the flash (through
    /// its XIP address) or the SRAM.
    pub images: Vec<(u32, Vec<u8>)>,
}

impl Config {
    pub fn new(variant: Variant) -> Self {
        Self {
            variant,
            flash_size: 16 << 20,
            seed: 1,
            chip_id: 0xE660_5838_8B44_1C2F,
            images: Vec::new(),
        }
    }
}

/// Why a run stopped early.
#[derive(Debug, Clone)]
pub enum Event {
    /// A BKPT instruction, with its immediate.
    Breakpoint { pc: u32, imm: u32 },
    /// An instruction the core reports instead of taking a fault: undefined
    /// or unimplemented, a bus error, a lockup.
    Fault { pc: u32, message: String },
    /// A call, from `caller`, of a ROM function not modelled; the core stays
    /// at its stub.
    RomFunction { name: &'static str, caller: u32 },
    /// The chip went into its USB boot loader (BOOTSEL): `flags` and `gpio`
    /// are what `reboot` was given (0 when the board held BOOTSEL).
    UsbBoot { flags: u32, gpio: u32 },
}

pub struct Rp2350 {
    cpu: CortexMCpu,
    periph: Arc<Mutex<Peripherals>>,
    clock: Arc<Clock>,
    /// Picoseconds.
    now: u64,
    next_event: Option<u64>,
    /// One cycle of clk_sys, picoseconds.
    cycle: u64,
    pub instructions: u64,
    /// Time spent asleep, picoseconds.
    pub asleep: u64,
    /// The resets since power-on.
    pub resets: Vec<&'static str>,
    /// Run in rax's fast loop.
    fast: bool,
    flash_size: usize,
    /// In the USB boot loader: the core does not run.
    usb_boot: bool,
    /// An event of the boot, for the next run.
    pending: Option<Event>,
}

impl Rp2350 {
    /// The chip with the images of `cfg` and `elf` loaded (its loadable
    /// segments, at their physical addresses), powered on and booted.
    pub fn new(cfg: Config, elf: &[u8]) -> Result<Self, String> {
        let clock = Arc::new(Clock::default());
        let periph = Arc::new(Mutex::new(Peripherals::new(
            clock.clone(),
            cfg.variant.pins(),
            cfg.seed,
            cfg.chip_id,
        )));
        let mut bus = Bus::new(
            periph.clone(),
            clock.clone(),
            rom::image(cfg.flash_size),
            cfg.flash_size,
        );
        let mut images = cfg.images;
        images.extend(rom::segments(elf)?);
        for (address, bytes) in &images {
            if !bus.load(*address, bytes) {
                return Err(format!(
                    "image of {} bytes at {address:#010x} outside the memories",
                    bytes.len()
                ));
            }
        }
        rom::find_image(&bus.flash[..IMAGE_DEF_WINDOW.min(bus.flash.len())])?;
        let mut cpu = CortexMCpu::new(CortexMVariant::CortexM33, Box::new(bus));
        cpu.set_floating_point(true);
        cpu.map_private_peripheral_bus(true);
        *cpu.nvic_mut() = Nvic::new(irq::COUNT, 4);
        let mut machine = Self {
            cpu,
            periph,
            clock,
            now: 0,
            next_event: None,
            cycle: 0,
            instructions: 0,
            asleep: 0,
            resets: Vec::new(),
            fast: false,
            flash_size: cfg.flash_size,
            usb_boot: false,
            pending: None,
        };
        machine.boot();
        machine.service();
        Ok(machine)
    }

    /// The boot ROM's boot path, from a reset of the core.
    fn boot(&mut self) {
        self.usb_boot = false;
        let (watchdog, bootsel) = {
            let mut p = self.periph();
            p.rom_boot();
            (rom::watchdog_boot(&mut p.watchdog.scratch), p.io.bootsel)
        };
        match watchdog {
            WatchdogBoot::Special {
                kind: reboot::BOOTSEL,
                p0,
                p1,
            } => self.enter_usb_boot(p0, p1),
            _ if bootsel => self.enter_usb_boot(0, 0),
            WatchdogBoot::Vector { pc, sp } => {
                // the vector is called from the ROM, and may return to it
                self.cpu.set_initial_vtor(0);
                self.cpu.reset();
                self.cpu.set_sp(u64::from(sp));
                self.cpu.set_pc(u64::from(pc));
                self.cpu.set_lr(u64::from(rom::CONTINUE | 1));
            }
            WatchdogBoot::Special { kind, .. } => {
                if kind != reboot::FLASH_UPDATE {
                    self.periph()
                        .log
                        .push(format!("boot type {kind} not modelled: flash boot"));
                }
                self.flash_boot();
            }
            WatchdogBoot::None => self.flash_boot(),
        }
    }

    /// The flash boot: the image of the IMAGE_DEF in the flash's first 4 KB
    /// entered as the ROM enters it, or BOOTSEL without one.
    fn flash_boot(&mut self) {
        let window = self
            .read_bytes(XIP_BASE, IMAGE_DEF_WINDOW.min(self.flash_size))
            .unwrap_or_default();
        let image = match rom::find_image(&window) {
            Ok(image) => image,
            Err(e) => {
                self.periph().log.push(format!("flash boot: {e}"));
                self.enter_usb_boot(0, 0);
                return;
            }
        };
        self.cpu.set_initial_vtor(image.vector_table);
        self.cpu.reset();
        if let Some((pc, sp, _limit)) = image.entry {
            self.cpu.set_sp(u64::from(sp));
            self.cpu.set_pc(u64::from(pc));
        }
        self.cpu.set_lr(u64::from(rom::HANG | 1));
    }

    fn enter_usb_boot(&mut self, flags: u32, gpio: u32) {
        self.usb_boot = true;
        self.pending = Some(Event::UsbBoot { flags, gpio });
    }

    /// Whether the chip is in its USB boot loader (the core not running).
    pub fn in_usb_boot(&self) -> bool {
        self.usb_boot
    }

    /// A chip reset by the watchdog.
    fn reset_chip(&mut self) {
        self.periph().reset(crate::devices::ResetCause::Watchdog);
        self.resets.push("watchdog");
        self.boot();
        self.service();
    }

    /// The supply comes back after going away: a power-on reset. The SRAM is
    /// lost (it reads zero), so are the watchdog's scratch registers and
    /// POWMAN's; the flash stays, and so does the board's side (pins driven).
    pub fn power_on(&mut self) {
        let sram = vec![0u8; SRAM_SIZE];
        let _ = self.cpu.memory_mut().write(u64::from(SRAM_BASE), &sram);
        self.cpu.note_write(SRAM_BASE, SRAM_SIZE as u32);
        self.periph().power_on_reset();
        self.resets.push("power on");
        self.boot();
        self.service();
    }

    pub fn periph(&self) -> MutexGuard<'_, Peripherals> {
        self.periph.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// The peripherals, shared: for a board part that reaches them while
    /// the chip does not run.
    pub fn periph_handle(&self) -> Arc<Mutex<Peripherals>> {
        self.periph.clone()
    }

    pub fn cpu(&self) -> &CortexMCpu {
        &self.cpu
    }

    /// Virtual time, picoseconds.
    pub fn now(&self) -> u64 {
        self.now
    }

    pub fn pc(&self) -> u32 {
        self.cpu.get_pc() as u32
    }

    /// R0-R12, SP, LR, PC.
    pub fn registers(&self) -> [u32; 16] {
        let mut regs = [0; 16];
        for (i, r) in regs.iter_mut().enumerate().take(13) {
            *r = self.cpu.get_gpr(i as u8) as u32;
        }
        regs[13] = self.cpu.get_sp() as u32;
        regs[14] = self.cpu.get_lr() as u32;
        regs[15] = self.pc();
        regs
    }

    /// `len` bytes of memory at `address` (the memories, not the
    /// peripherals).
    pub fn read_bytes(&self, address: u32, len: usize) -> Option<Vec<u8>> {
        let mut buf = vec![0; len];
        self.cpu
            .memory()
            .read_plain(u64::from(address), &mut buf)
            .then_some(buf)
    }

    pub fn read_u32(&self, address: u32) -> Option<u32> {
        let bytes = self.read_bytes(address, 4)?;
        Some(u32::from_le_bytes(bytes.try_into().ok()?))
    }

    /// Writes a word of SRAM.
    pub fn write_u32(&mut self, address: u32, value: u32) -> bool {
        let ok = self
            .cpu
            .memory_mut()
            .write_plain(u64::from(address), &value.to_le_bytes());
        if ok {
            self.cpu.note_write(address, 4);
        }
        ok
    }

    /// Runs the core's instructions in rax's fast loop where it can (off by
    /// default): the same instructions in the same virtual time, faster.
    pub fn set_fast(&mut self, on: bool) {
        self.fast = on;
    }

    /// The flash, as the firmware left it.
    pub fn flash(&self) -> Vec<u8> {
        self.read_bytes(XIP_BASE, self.flash_size)
            .unwrap_or_default()
    }

    /// Runs for `duration` picoseconds of virtual time, or until an event.
    pub fn run_for(&mut self, duration: u64) -> Option<Event> {
        if let Some(event) = self.pending.take() {
            return Some(event);
        }
        let end = self.now.saturating_add(duration);
        // the board may have given the peripherals work between two runs (a
        // character arriving on a UART, a pin's level): their next event
        // first
        self.service();
        while self.now < end {
            if self.usb_boot {
                // the core does not run: the peripherals go on
                let target = self.next_event.map_or(end, |t| t.clamp(self.now + 1, end));
                self.now = target;
                self.clock.now.store(self.now, Ordering::Relaxed);
                self.service();
                if self.periph().take_reset().is_some() {
                    self.reset_chip();
                    if let Some(event) = self.pending.take() {
                        return Some(event);
                    }
                }
                continue;
            }
            let target = self.next_event.map_or(end, |t| t.clamp(self.now + 1, end));
            let mut slice = 0;
            while self.now < target && slice < SLICE {
                if self.fast {
                    let ran = self.run_fast(target, SLICE - slice);
                    if ran > 0 {
                        slice += ran as u32;
                        continue;
                    }
                }
                let pc = self.pc();
                self.clock.pc.store(pc, Ordering::Relaxed);
                match self.cpu.step() {
                    Ok(CpuExit::Wfi | CpuExit::Wfe) => {
                        self.sleep(target);
                        break;
                    }
                    Ok(CpuExit::Breakpoint(imm)) => match rom::stub(pc, imm) {
                        Some(stub) => {
                            if let Some(event) = self.rom_call(stub) {
                                return Some(event);
                            }
                            self.now += ROM_CALL_CYCLES * self.cycle;
                            self.instructions += 1;
                            self.clock.now.store(self.now, Ordering::Relaxed);
                            // the call may have written peripherals
                            break;
                        }
                        None => return Some(Event::Breakpoint { pc, imm }),
                    },
                    Ok(_) => {}
                    Err(e) => {
                        return Some(Event::Fault {
                            pc,
                            message: e.to_string(),
                        });
                    }
                }
                self.now += self.cycle;
                self.instructions += 1;
                slice += 1;
                self.clock.now.store(self.now, Ordering::Relaxed);
                if self.clock.kick.load(Ordering::Relaxed) {
                    break;
                }
            }
            self.clock.kick.store(false, Ordering::Relaxed);
            self.clock.now.store(self.now, Ordering::Relaxed);
            if self.cpu.scb_mut().take_reset_request() {
                // SYSRESETREQ: the core alone, which runs the boot path
                self.resets.push("SYSRESETREQ");
                self.boot();
                if let Some(event) = self.pending.take() {
                    return Some(event);
                }
                continue;
            }
            self.service();
            if self.periph().take_reset().is_some() {
                self.reset_chip();
                if let Some(event) = self.pending.take() {
                    return Some(event);
                }
            }
        }
        None
    }

    /// Runs in the core's fast loop up to `target`, at most `room`
    /// instructions (one cycle each); how many ran.
    fn run_fast(&mut self, target: u64, room: u32) -> u64 {
        let budget = (target - self.now)
            .div_ceil(self.cycle.max(1))
            .min(u64::from(room));
        let ran = self.cpu.run_fast(budget);
        self.now += ran * self.cycle;
        self.instructions += ran;
        self.clock.now.store(self.now, Ordering::Relaxed);
        ran
    }

    /// Sleeps until `target`, or SysTick's next interrupt before it.
    fn sleep(&mut self, target: u64) {
        let systick = self.cpu.systick();
        let mut wake = target.max(self.now + self.cycle);
        if systick.is_enabled()
            && systick.is_interrupt_enabled()
            && let Some(cycles) = systick.cycles_until_tick()
        {
            wake = wake.min(self.now + cycles.max(1) * self.cycle);
        }
        let cycles = (wake - self.now) / self.cycle.max(1);
        if cycles > 0 {
            self.cpu.systick_mut().tick(cycles);
        }
        self.asleep += wake - self.now;
        self.now = wake;
    }

    /// Advances the peripherals, raises the interrupts.
    fn service(&mut self) {
        let periph = self.periph.clone();
        let (lines, written, freqs) = {
            let mut p = periph.lock().unwrap_or_else(|e| e.into_inner());
            let mut dma = DmaMemory {
                memory: self.cpu.memory_mut(),
                written: Vec::new(),
            };
            self.next_event = p.update(self.now, &mut dma);
            (p.irq_lines(), dma.written, p.freqs())
        };
        for (address, len) in written {
            self.cpu.note_write(address, len);
        }
        self.cycle = Freqs::period(freqs.sys).max(1);
        let nvic = self.cpu.nvic_mut();
        for irq in 0..irq::COUNT as u16 {
            if lines & (1 << irq) != 0 && !nvic.is_pending(irq) && !nvic.is_active(irq) {
                nvic.set_pending(irq);
            }
        }
    }

    /// Serves a ROM stub the core reached: the function's work, then the
    /// return to its caller. `Some` for a function not modelled.
    fn rom_call(&mut self, stub: Stub) -> Option<Event> {
        let arg = |cpu: &CortexMCpu, n: u8| cpu.get_gpr(n) as u32;
        let lr = self.cpu.get_lr() as u32;
        let result: i32 = match stub {
            Stub::Lookup => rom::lookup(arg(&self.cpu, 0), arg(&self.cpu, 1)) as i32,
            Stub::Continue => {
                self.flash_boot();
                return None;
            }
            Stub::Function(index) => match rom::API[index].name {
                "reboot" => {
                    let args = [0, 1, 2, 3].map(|n| arg(&self.cpu, n));
                    match self.reboot(args) {
                        Some(result) => result,
                        // no return: the core waits for the watchdog
                        None => {
                            self.cpu.set_pc(u64::from(rom::PARK));
                            return None;
                        }
                    }
                }
                // the XIP serves the flash whatever the QMI is set to, and
                // there is no cache: nothing to do
                "bootrom_state_reset"
                | "connect_internal_flash"
                | "flash_exit_xip"
                | "flash_flush_cache"
                | "flash_enter_cmd_xip"
                | "flash_select_xip_read_mode"
                | "flash_reset_address_trans" => 0,
                "flash_runtime_to_storage_addr" => {
                    let address = arg(&self.cpu, 0);
                    let window = XIP_BASE..XIP_BASE + self.flash_size as u32;
                    if window.contains(&address) {
                        (address - XIP_BASE) as i32
                    } else {
                        rom::ERROR_INVALID_ADDRESS
                    }
                }
                name => {
                    return Some(Event::RomFunction { name, caller: lr });
                }
            },
        };
        self.cpu.set_gpr(0, u64::from(result as u32));
        self.cpu.set_pc(u64::from(lr));
        None
    }

    /// `reboot(flags, delay_ms, p0, p1)` as the ROM does it: the watchdog's
    /// scratch registers for the boot after, its counter loaded with the
    /// delay and started (its tick started at 12 cycles of clk_ref if it was
    /// not running). The result to return, or `None` when the call does not
    /// return.
    fn reboot(&mut self, [flags, delay_ms, p0, p1]: [u32; 4]) -> Option<i32> {
        let kind = flags & 0xF;
        let known = matches!(
            kind,
            reboot::NORMAL
                | reboot::BOOTSEL
                | reboot::RAM_IMAGE
                | reboot::FLASH_UPDATE
                | reboot::PC_SP
        );
        if !known {
            return Some(rom::ERROR_INVALID_ARG);
        }
        if flags & reboot::TO_RISCV != 0 {
            return Some(rom::ERROR_NOT_PERMITTED);
        }
        let mut p = self.periph();
        let mut ctx = Ctx::at(self.now);
        let mut write = |p: &mut Peripherals, address: u32, value: u32| {
            p.write(address, 4, value, &mut ctx);
        };
        write(&mut p, WATCHDOG, 0);
        // a full reset but for the processors' cold domain
        write(&mut p, PSM + 0x08, !1);
        for (index, value) in rom::reboot_scratch(kind, p0, p1) {
            write(&mut p, WATCHDOG + 0x0C + 4 * index as u32, value);
        }
        write(&mut p, WATCHDOG + 0x04, delay_ms.wrapping_mul(1000));
        let watchdog_tick = TICKS + 0x0C * tick::WATCHDOG as u32;
        let mut ctx2 = Ctx::at(self.now);
        if p.read(watchdog_tick, 4, &mut ctx2).unwrap_or(0) & 1 == 0 {
            write(&mut p, watchdog_tick + 4, 12);
            write(&mut p, watchdog_tick, 1);
        }
        // AUXCTRL bit 0: POWMAN off clk_ref before the watchdog resets it
        write(&mut p, SYSCFG + 0x2000 + 0x14, 1);
        write(&mut p, WATCHDOG, 1 << 30);
        drop(p);
        self.clock.kick.store(true, Ordering::Relaxed);
        (flags & reboot::NO_RETURN_ON_SUCCESS == 0).then_some(0)
    }

    /// The bytes waiting in RTT up buffer `channel` of the control block at
    /// `control_block`, which are then consumed.
    pub fn rtt_read(&mut self, control_block: u32, channel: u32) -> Vec<u8> {
        // Control block: id[16], max_up, max_down, then up buffers of 24
        // bytes: name, buffer, size, write offset, read offset, flags.
        let Some(max_up) = self.read_u32(control_block + 16) else {
            return Vec::new();
        };
        if channel >= max_up {
            return Vec::new();
        }
        let desc = control_block + 24 + 24 * channel;
        let field = |m: &Self, i: u32| m.read_u32(desc + 4 * i).unwrap_or(0);
        let (buf, size, wr, rd) = (
            field(self, 1),
            field(self, 2),
            field(self, 3),
            field(self, 4),
        );
        if size == 0 || wr >= size || rd >= size || wr == rd {
            return Vec::new();
        }
        let out = if wr > rd {
            self.read_bytes(buf + rd, (wr - rd) as usize)
                .unwrap_or_default()
        } else {
            let mut out = self
                .read_bytes(buf + rd, (size - rd) as usize)
                .unwrap_or_default();
            out.extend(self.read_bytes(buf, wr as usize).unwrap_or_default());
            out
        };
        self.write_u32(desc + 16, wr);
        out
    }
}

/// The DMA's view of the memories: plain accesses only (the peripherals are
/// reached by [`Peripherals`] itself).
struct DmaMemory<'a> {
    memory: &'a mut dyn ArmMemory,
    /// What it wrote: address, length.
    written: Vec<(u32, u32)>,
}

impl Memory for DmaMemory<'_> {
    fn read(&mut self, address: u32, buf: &mut [u8]) -> bool {
        self.memory.read_plain(u64::from(address), buf)
    }

    fn write(&mut self, address: u32, data: &[u8]) -> bool {
        let ok = self.memory.write_plain(u64::from(address), data);
        if ok {
            self.written.push((address, data.len() as u32));
        }
        ok
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An ELF with no segment: the program comes as an image in the flash.
    fn empty_elf() -> Vec<u8> {
        let mut elf = vec![0u8; 52];
        elf[..7].copy_from_slice(b"\x7fELF\x01\x01\x01");
        elf[16..18].copy_from_slice(&2u16.to_le_bytes()); // ET_EXEC
        elf[18..20].copy_from_slice(&40u16.to_le_bytes()); // EM_ARM
        elf[20..24].copy_from_slice(&1u32.to_le_bytes());
        elf[40..42].copy_from_slice(&52u16.to_le_bytes());
        elf[42..44].copy_from_slice(&32u16.to_le_bytes());
        elf[46..48].copy_from_slice(&40u16.to_le_bytes());
        elf
    }

    const STACK: u32 = SRAM_BASE + 0x4_0000;
    const FUNCTION: u32 = SRAM_BASE + 0x1000;

    /// A flash image: the vector table (the stack, the reset handler at
    /// 0x100, SysTick's at 0x80), a Secure Arm IMAGE_DEF at 0x40, the
    /// halfwords of `code` at 0x100 and the words of `literals` after them.
    fn flash(code: &[u16], literals: &[u32]) -> Vec<u8> {
        let mut flash = vec![0xFFu8; 0x200];
        let mut put = |at: usize, bytes: &[u8]| flash[at..at + bytes.len()].copy_from_slice(bytes);
        put(0x00, &STACK.to_le_bytes());
        put(0x04, &(XIP_BASE + 0x101).to_le_bytes());
        put(0x3C, &(XIP_BASE + 0x81).to_le_bytes());
        let block = [0xFFFF_DED3u32, 0x1021_0142, 0x0000_01FF, 0, 0xAB12_3579];
        for (i, w) in block.iter().enumerate() {
            put(0x40 + 4 * i, &w.to_le_bytes());
        }
        // SysTick: adds r7, #1 ; bx lr
        put(0x80, &[0x01, 0x37, 0x70, 0x47]);
        for (i, h) in code.iter().enumerate() {
            put(0x100 + 2 * i, &h.to_le_bytes());
        }
        let pool = 0x100 + 2 * code.len();
        for (i, w) in literals.iter().enumerate() {
            put(pool + 4 * i, &w.to_le_bytes());
        }
        flash
    }

    fn chip(flash: Vec<u8>) -> Rp2350 {
        let mut config = Config::new(Variant::B);
        config.images.push((XIP_BASE, flash));
        Rp2350::new(config, &empty_elf()).unwrap()
    }

    /// Code in SRAM: `movs r0, #imm; bx lr`.
    fn returns(imm: u32) -> u32 {
        0x4770_2000 | imm
    }

    /// SysTick every 1000 cycles, its interrupts counted in r7; then, over
    /// and over, a call to a function in SRAM, which the program rewrites
    /// after each call to return 5 or 9 in turn, summed in r5.
    fn busy_chip() -> Rp2350 {
        let main: [u16; 18] = [
            0x4808, // ldr r0, =0xE000E010
            0x4909, // ldr r1, =999
            0x6041, // str r1, [r0, #4]
            0x2107, // movs r1, #7
            0x6001, // str r1, [r0]
            0x4A08, // ldr r2, =FUNCTION
            0x4B08, // ldr r3, =returns(5)
            0x6013, // str r3, [r2]
            0x4C08, // top: ldr r4, =FUNCTION + 1
            0x47A0, // blx r4
            0x182D, // adds r5, r5, r0
            0x260C, // movs r6, #12
            0x4073, // eors r3, r6: returns 5 <-> 9
            0x6013, // str r3, [r2]
            0x6816, // ldr r6, [r2]
            0x1976, // adds r6, r6, r5
            0xE7F6, // b top
            0x0000,
        ];
        let literals = [0xE000_E010, 999, FUNCTION, returns(5), FUNCTION + 1];
        chip(flash(&main, &literals))
    }

    /// The core's registers, its counts, the time and the SRAM.
    fn state(chip: &Rp2350) -> ([u32; 16], u64, u64, Vec<u8>) {
        let sram = chip.read_bytes(SRAM_BASE, SRAM_SIZE).unwrap();
        (chip.registers(), chip.instructions, chip.now, sram)
    }

    #[test]
    fn the_rom_enters_the_image_as_the_boot_rom_does() {
        let chip = busy_chip();
        let r = chip.registers();
        assert_eq!(
            (r[13], r[14], r[15]),
            (STACK, rom::HANG | 1, XIP_BASE + 0x100)
        );
        assert_eq!(chip.cpu().scb().vtor(), XIP_BASE);
        // the boot ROM's blocks out of reset, the QSPI pads out of isolation
        let mut p = chip.periph();
        let mut ctx = Ctx::at(0);
        let done = p.read(crate::devices::RESETS + 0x08, 4, &mut ctx).unwrap();
        assert_eq!(done, crate::devices::ROM_UNRESET);
        let ss = p
            .read(crate::devices::PADS_QSPI + 0x18, 4, &mut ctx)
            .unwrap();
        assert_eq!(ss & (1 << 8), 0);
        drop(p);
        // without an IMAGE_DEF, nothing to boot
        let mut config = Config::new(Variant::B);
        config.images.push((XIP_BASE, vec![0; 0x100]));
        assert!(Rp2350::new(config, &empty_elf()).is_err());
    }

    #[test]
    fn the_fast_loop_gives_the_same_runs() {
        let run = |fast: bool| {
            let mut chip = busy_chip();
            chip.set_fast(fast);
            let mut states = Vec::new();
            // the board rewrites the function between runs too
            for (i, value) in [returns(11), returns(17), returns(23)]
                .into_iter()
                .enumerate()
            {
                assert!(
                    chip.run_for(3_000_000_000 + 77_777_777 * i as u64)
                        .is_none()
                );
                states.push(state(&chip));
                chip.write_u32(FUNCTION, value);
            }
            assert!(chip.run_for(1_000_000_000).is_none());
            states.push(state(&chip));
            states
        };
        let reference = run(false);
        let last = &reference.last().unwrap().0;
        assert!(last[7] > 10, "SysTick's interrupts: {}", last[7]);
        assert!(last[5] > 1_000, "the calls: {}", last[5]);
        assert_eq!(run(true), reference);
    }

    #[test]
    fn a_reboot_into_bootsel_reaches_the_usb_boot_loader() {
        // the ROM's lookup at the 16-bit pointer at 0x16, then
        // reboot(BOOTSEL | NO_RETURN_ON_SUCCESS, 10 ms, 0x21, 25)
        let code: [u16; 14] = [
            0x2016, // movs r0, #0x16
            0x8804, // ldrh r4, [r0]
            0xF244, 0x2052, // movw r0, #0x4252 ('R', 'B')
            0x2104, // movs r1, #4 (Arm Secure)
            0x47A0, // blx r4
            0x4604, // mov r4, r0
            0xF44F, 0x7081, // mov.w r0, #0x102
            0x210A, // movs r1, #10
            0x2221, // movs r2, #0x21
            0x2319, // movs r3, #25
            0x47A0, // blx r4
            0xE7FE, // b .
        ];
        let mut chip = chip(flash(&code, &[]));
        let ms = 1_000_000_000;
        // the ring oscillator's 11 MHz: the watchdog's tick of 12 cycles is
        // 1.09 µs, 10,000 of them 10.9 ms
        assert!(chip.run_for(10 * ms).is_none());
        assert!(!chip.in_usb_boot());
        assert_eq!(chip.pc(), rom::PARK + 2, "waiting for the watchdog");
        match chip.run_for(2 * ms) {
            Some(Event::UsbBoot { flags, gpio }) => assert_eq!((flags, gpio), (0x21, 25)),
            other => panic!("{other:?}"),
        }
        assert!(chip.in_usb_boot());
        assert_eq!(chip.resets, ["watchdog"]);
        // the core no longer runs; a power-on boots the image again
        let pc = chip.pc();
        assert!(chip.run_for(ms).is_none());
        assert_eq!(chip.pc(), pc);
        chip.power_on();
        assert!(!chip.in_usb_boot());
        assert_eq!(chip.pc(), XIP_BASE + 0x100);
    }
}
