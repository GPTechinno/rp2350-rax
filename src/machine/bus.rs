//! The memory map (datasheet 2.2): the boot ROM's 32 KB at 0, the flash on
//! the QMI's chip select 0 at 0x1000_0000 and in its other XIP windows
//! (0x1400_0000 not cached, 0x1C00_0000 not translated: the flash repeating
//! every `size` bytes in their first 16 MB; 0x1800_0000 takes the cache
//! maintenance writes, to no effect), the 520 KB of SRAM at 0x2000_0000, and
//! the peripherals ([`Peripherals`]).
//!
//! The memories answer the core's plain accesses (rax's fast loop); the ROM
//! and the flash take no store. The peripherals take no instruction fetch.

use std::fmt;
use std::sync::{Arc, Mutex};

use rax::isa::arm::common::cpu::AccessType;
use rax::isa::arm::common::memory::{ArmMemory, MemResult, MemoryError, MmioHandler};

use crate::devices::{Clock, Ctx, Peripherals};

pub const ROM_SIZE: usize = 0x8000;
pub const XIP_BASE: u32 = 0x1000_0000;
const XIP_END: u32 = 0x2000_0000;
/// Each XIP window: the QMI's two 16 MB chip selects, then reserved space.
const XIP_WINDOW: u32 = 0x0400_0000;
const CHIP_SELECT: u32 = 0x0100_0000;
/// The window whose writes maintain the cache.
const XIP_MAINTENANCE: u32 = 2;
pub const SRAM_BASE: u32 = 0x2000_0000;
pub const SRAM_SIZE: usize = 0x8_2000;

pub struct Bus {
    pub rom: Vec<u8>,
    pub flash: Vec<u8>,
    pub sram: Vec<u8>,
    periph: Arc<Mutex<Peripherals>>,
    clock: Arc<Clock>,
    exclusive: Option<(u64, u8)>,
}

impl fmt::Debug for Bus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Bus")
            .field("flash", &self.flash.len())
            .finish_non_exhaustive()
    }
}

fn unmapped(address: u64, size: usize, access: AccessType) -> MemoryError {
    MemoryError::Unmapped {
        addr: address,
        size,
        access,
    }
}

/// Where an access lands among the memories.
#[derive(Debug, Clone, Copy)]
enum Area {
    Rom(usize),
    Flash(usize),
    Sram(usize),
}

impl Bus {
    pub fn new(
        periph: Arc<Mutex<Peripherals>>,
        clock: Arc<Clock>,
        rom: Vec<u8>,
        flash_size: usize,
    ) -> Self {
        let mut rom = rom;
        rom.resize(ROM_SIZE, 0);
        Self {
            rom,
            flash: vec![0xFF; flash_size.max(1)],
            sram: vec![0; SRAM_SIZE],
            periph,
            clock,
            exclusive: None,
        }
    }

    /// The memory `address..address + len` falls in, if all of it does.
    fn area(&self, address: u64, len: usize) -> Option<Area> {
        let a = u32::try_from(address).ok()?;
        let end = u64::from(a) + len as u64;
        let within = |base: u32, size: usize| -> Option<usize> {
            (a >= base && end <= u64::from(base) + size as u64).then(|| (a - base) as usize)
        };
        if let Some(o) = within(0, ROM_SIZE) {
            return Some(Area::Rom(o));
        }
        if (XIP_BASE..XIP_END).contains(&a) {
            let window = (a - XIP_BASE) / XIP_WINDOW;
            let o = (a - XIP_BASE) % XIP_WINDOW;
            if window == XIP_MAINTENANCE || o >= CHIP_SELECT {
                return None;
            }
            let o = o as usize % self.flash.len();
            return (o + len <= self.flash.len()).then_some(Area::Flash(o));
        }
        if let Some(o) = within(SRAM_BASE, SRAM_SIZE) {
            return Some(Area::Sram(o));
        }
        None
    }

    /// Whether `address` is in the cache maintenance window.
    fn maintenance(address: u64) -> bool {
        let start = u64::from(XIP_BASE + XIP_MAINTENANCE * XIP_WINDOW);
        (start..start + u64::from(XIP_WINDOW)).contains(&address)
    }

    fn bytes(&self, area: Area, len: usize) -> &[u8] {
        match area {
            Area::Rom(o) => &self.rom[o..o + len],
            Area::Flash(o) => &self.flash[o..o + len],
            Area::Sram(o) => &self.sram[o..o + len],
        }
    }

    /// Writes `bytes` at `address` whatever the memory (loading an image):
    /// the ROM, the flash or the SRAM.
    pub fn load(&mut self, address: u32, bytes: &[u8]) -> bool {
        let Some(area) = self.area(u64::from(address), bytes.len()) else {
            return false;
        };
        let target = match area {
            Area::Rom(o) => &mut self.rom[o..],
            Area::Flash(o) => &mut self.flash[o..],
            Area::Sram(o) => &mut self.sram[o..],
        };
        target[..bytes.len()].copy_from_slice(bytes);
        true
    }

    /// A store to the SRAM, `false` elsewhere.
    fn store(&mut self, area: Area, data: &[u8]) -> bool {
        let Area::Sram(o) = area else {
            return false;
        };
        self.sram[o..o + data.len()].copy_from_slice(data);
        true
    }

    fn mmio_read(&self, address: u64, buf: &mut [u8]) -> MemResult<()> {
        let len = buf.len();
        if Self::maintenance(address) {
            buf.fill(0);
            return Ok(());
        }
        let a = u32::try_from(address).map_err(|_| unmapped(address, len, AccessType::Read))?;
        let mut p = self.periph.lock().unwrap_or_else(|e| e.into_inner());
        let mut ctx = Ctx::at(self.clock.now());
        let mut done = 0;
        while done < len {
            let at = a + done as u32;
            let size = access_size(at, len - done);
            let value = p
                .read(at, size, &mut ctx)
                .ok_or_else(|| unmapped(address, len, AccessType::Read))?;
            buf[done..done + size as usize].copy_from_slice(&value.to_le_bytes()[..size as usize]);
            done += size as usize;
        }
        Ok(())
    }

    fn mmio_write(&mut self, address: u64, data: &[u8]) -> MemResult<()> {
        let len = data.len();
        if Self::maintenance(address) {
            return Ok(());
        }
        let a = u32::try_from(address).map_err(|_| unmapped(address, len, AccessType::Write))?;
        let mut p = self.periph.lock().unwrap_or_else(|e| e.into_inner());
        let mut ctx = Ctx::at(self.clock.now());
        let mut done = 0;
        while done < len {
            let at = a + done as u32;
            let size = access_size(at, len - done);
            let mut word = [0u8; 4];
            word[..size as usize].copy_from_slice(&data[done..done + size as usize]);
            if !p.write(at, size, u32::from_le_bytes(word), &mut ctx) {
                return Err(unmapped(address, len, AccessType::Write));
            }
            done += size as usize;
        }
        Ok(())
    }
}

/// The widest aligned access at `address` for `remaining` bytes.
fn access_size(address: u32, remaining: usize) -> u32 {
    match remaining {
        n if n >= 4 && address.is_multiple_of(4) => 4,
        n if n >= 2 && address.is_multiple_of(2) => 2,
        _ => 1,
    }
}

impl ArmMemory for Bus {
    fn read(&self, address: u64, buf: &mut [u8]) -> MemResult<()> {
        match self.area(address, buf.len()) {
            Some(area) => {
                buf.copy_from_slice(self.bytes(area, buf.len()));
                Ok(())
            }
            None => self.mmio_read(address, buf),
        }
    }

    fn fetch(&self, address: u64, buf: &mut [u8]) -> MemResult<()> {
        match self.area(address, buf.len()) {
            Some(area) => {
                buf.copy_from_slice(self.bytes(area, buf.len()));
                Ok(())
            }
            None => Err(unmapped(address, buf.len(), AccessType::InstructionFetch)),
        }
    }

    fn read_plain(&self, address: u64, buf: &mut [u8]) -> bool {
        match self.area(address, buf.len()) {
            Some(area) => {
                buf.copy_from_slice(self.bytes(area, buf.len()));
                true
            }
            None => false,
        }
    }

    fn write_plain(&mut self, address: u64, data: &[u8]) -> bool {
        match self.area(address, data.len()) {
            Some(area) => self.store(area, data),
            None => false,
        }
    }

    fn write(&mut self, address: u64, data: &[u8]) -> MemResult<()> {
        match self.area(address, data.len()) {
            // the ROM and the flash ignore stores
            Some(area) => {
                self.store(area, data);
                Ok(())
            }
            None => self.mmio_write(address, data),
        }
    }

    fn mark_exclusive(&mut self, address: u64, size: u8) {
        self.exclusive = Some((address, size));
    }

    fn check_exclusive(&mut self, address: u64, size: u8) -> bool {
        self.exclusive.take() == Some((address, size))
    }

    fn clear_exclusive(&mut self) {
        self.exclusive = None;
    }

    fn register_mmio(&mut self, _base: u64, _size: u64, _handler: Box<dyn MmioHandler>) {}

    fn unregister_mmio(&mut self, _base: u64) {}
}
