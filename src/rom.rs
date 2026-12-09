//! The boot ROM this crate puts at address 0 in place of the chip's, and
//! what the chip's ROM does at boot, which the machine does itself.
//!
//! The ROM holds the words a firmware reads at fixed addresses (datasheet
//! 5.4.1): the magic 'M', 'u', 2 at 0x10, the version at 0x13 (2, A2
//! silicon), the 16-bit pointer at 0x16 to `rom_table_lookup`. That lookup
//! and each API function (5.4.8) are stubs: a BKPT whose immediate names
//! them, which the machine serves natively ([`Rom::call`]) before returning
//! to the caller. The lookup gives every Arm function of the ROM's table to
//! Secure callers (and the ones the table offers Non-secure callers to
//! those), and the data entries `GR` (git revision), `PT` (the resident
//! partition table's pointer, none) and `FD` (the flash device info).
//!
//! The boot itself (5.2): what the ROM does to the hardware before it enters
//! an image (`Peripherals::rom_boot`), the watchdog's boot vector and its
//! one-shot BOOTSEL boot, and the flash boot of an image whose IMAGE_DEF
//! block is in the flash's first 4 KB ([`find_image`]).

use goblin::elf::{Elf, program_header::PT_LOAD};

use crate::machine::{ROM_SIZE, SRAM_BASE, SRAM_SIZE, XIP_BASE};

/// Where the stubs are.
const TABLE: u32 = 0x0100;
/// `b .`: where an image that returns, and the ROM's exceptions, end.
pub const HANG: u32 = 0x0200;
/// `wfi; b PARK`: where a reboot that does not return waits.
pub const PARK: u32 = 0x0204;
/// A BKPT: a watchdog boot vector returned, the boot goes on.
pub const CONTINUE: u32 = 0x0208;
const LOOKUP: u32 = 0x0210;
const DATA: u32 = 0x0300;
const GIT_REVISION: u32 = DATA;
const PARTITION_TABLE_PTR: u32 = DATA + 4;
const FLASH_DEVINFO: u32 = DATA + 8;
const FUNCTIONS: u32 = 0x0400;

/// The BKPT immediates of the lookup and of the boot's continuation; an API
/// function's is its index in [`API`].
const BKPT_LOOKUP: u32 = 0x80;
const BKPT_CONTINUE: u32 = 0x81;

/// rom_table_lookup's flags (datasheet 5.4.1).
const RT_FLAG_FUNC_ARM_SEC: u32 = 0x0004;
const RT_FLAG_FUNC_ARM_NONSEC: u32 = 0x0010;
const RT_FLAG_DATA: u32 = 0x0040;

/// The watchdog boot vector's magic (5.2.4), and what SCRATCH5 holds: the
/// entry point XORed with its negation.
pub const VECTORED_BOOT_MAGIC: u32 = 0xB007_C0D3;
const VECTOR_XOR: u32 = 0x4FF8_3F2D;

/// An API function of the ROM: its table code, its name, whether Secure and
/// Non-secure Arm code may look it up.
#[derive(Debug, Clone, Copy)]
pub struct Function {
    pub code: [u8; 2],
    pub name: &'static str,
    secure: bool,
    non_secure: bool,
}

const fn f(code: &[u8; 2], name: &'static str, secure: bool, non_secure: bool) -> Function {
    Function {
        code: *code,
        name,
        secure,
        non_secure,
    }
}

/// The ROM's Arm API functions (datasheet 5.4.8).
pub const API: [Function; 25] = [
    f(b"SR", "bootrom_state_reset", true, false),
    f(b"CI", "chain_image", true, false),
    f(b"IF", "connect_internal_flash", true, false),
    f(b"EB", "explicit_buy", true, false),
    f(b"CX", "flash_enter_cmd_xip", true, false),
    f(b"EX", "flash_exit_xip", true, false),
    f(b"FC", "flash_flush_cache", true, false),
    f(b"FO", "flash_op", true, true),
    f(b"RE", "flash_range_erase", true, false),
    f(b"RP", "flash_range_program", true, false),
    f(b"RA", "flash_reset_address_trans", true, false),
    f(b"FA", "flash_runtime_to_storage_addr", true, true),
    f(b"XM", "flash_select_xip_read_mode", true, false),
    f(b"GB", "get_b_partition", true, false),
    f(b"GP", "get_partition_table_info", true, true),
    f(b"GS", "get_sys_info", true, true),
    f(b"GU", "get_uf2_target_partition", true, false),
    f(b"LP", "load_partition_table", true, false),
    f(b"OA", "otp_access", true, true),
    f(b"AB", "pick_ab_partition", true, false),
    f(b"RB", "reboot", true, true),
    f(b"SC", "secure_call", false, true),
    f(b"SP", "set_ns_api_permission", true, false),
    f(b"RC", "set_rom_callback", true, false),
    f(b"VB", "validate_ns_buffer", true, false),
];

/// The address of API function `index`'s stub.
fn function_address(index: usize) -> u32 {
    FUNCTIONS + 4 * index as u32
}

/// The ROM's 32 KB for a flash of `flash_size` bytes.
pub fn image(flash_size: usize) -> Vec<u8> {
    let mut rom = vec![0u8; ROM_SIZE];
    let mut put = |address: u32, bytes: &[u8]| {
        let a = address as usize;
        rom[a..a + bytes.len()].copy_from_slice(bytes);
    };
    // the ROM's own vector table: its stack, and its handlers hang
    put(0x00, &(SRAM_BASE + SRAM_SIZE as u32).to_le_bytes());
    for vector in [0x04, 0x08, 0x0C] {
        put(vector, &(HANG | 1).to_le_bytes());
    }
    put(0x10, &[b'M', b'u', 0x02, 0x02]);
    put(0x14, &(TABLE as u16).to_le_bytes());
    put(0x16, &((LOOKUP | 1) as u16).to_le_bytes());
    put(0x18, &((LOOKUP | 1) as u16).to_le_bytes());
    // an empty table: its end
    put(TABLE, &[0, 0]);
    // b . ; wfi ; b PARK ; bkpt CONTINUE
    put(HANG, &0xE7FEu16.to_le_bytes());
    put(PARK, &[0x30, 0xBF, 0xFD, 0xE7]);
    put(CONTINUE, &(0xBE00 | BKPT_CONTINUE as u16).to_le_bytes());
    // bkpt LOOKUP ; bx lr
    put(LOOKUP, &(0xBE00 | BKPT_LOOKUP as u16).to_le_bytes());
    put(LOOKUP + 2, &0x4770u16.to_le_bytes());
    put(GIT_REVISION, &0u32.to_le_bytes());
    put(PARTITION_TABLE_PTR, &0u32.to_le_bytes());
    put(FLASH_DEVINFO, &flash_devinfo(flash_size).to_le_bytes());
    for index in 0..API.len() {
        let stub = [0x00, 0xBE, 0x70, 0x47];
        put(function_address(index), &stub);
        put(function_address(index), &[index as u8]);
    }
    rom
}

/// FLASH_DEVINFO: the size of chip select 0's flash in CS0_SIZE (bits 11:8,
/// 4 KB shifted left by it), nothing on chip select 1.
fn flash_devinfo(flash_size: usize) -> u16 {
    let code = (flash_size.max(4096) / 4096).ilog2().min(12) as u16;
    code << 8
}

/// What a stub at `pc` with the BKPT immediate `imm` is, if it is one.
pub fn stub(pc: u32, imm: u32) -> Option<Stub> {
    if pc == LOOKUP && imm == BKPT_LOOKUP {
        return Some(Stub::Lookup);
    }
    if pc == CONTINUE && imm == BKPT_CONTINUE {
        return Some(Stub::Continue);
    }
    let index = imm as usize;
    (index < API.len() && pc == function_address(index)).then_some(Stub::Function(index))
}

/// A stub the core reached.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stub {
    Lookup,
    /// A watchdog boot vector returned.
    Continue,
    /// An API function, by its index in [`API`].
    Function(usize),
}

/// rom_table_lookup(code, mask): the function or data `code` names for the
/// flags of `mask`, 0 when there is none.
pub fn lookup(code: u32, mask: u32) -> u32 {
    let bytes = [code as u8, (code >> 8) as u8];
    if mask & RT_FLAG_DATA != 0 {
        return match &bytes {
            b"GR" => GIT_REVISION,
            b"PT" => PARTITION_TABLE_PTR,
            b"FD" => FLASH_DEVINFO,
            _ => 0,
        };
    }
    let Some(index) = API.iter().position(|f| f.code == bytes) else {
        return 0;
    };
    let function = API[index];
    let allowed = (mask & RT_FLAG_FUNC_ARM_SEC != 0 && function.secure)
        || (mask & RT_FLAG_FUNC_ARM_NONSEC != 0 && function.non_secure);
    if allowed {
        function_address(index) | 1
    } else {
        0
    }
}

/// The reboot types of `reboot` and of the watchdog's one-shot boots.
pub mod reboot {
    pub const NORMAL: u32 = 0x0;
    pub const BOOTSEL: u32 = 0x2;
    pub const RAM_IMAGE: u32 = 0x3;
    pub const FLASH_UPDATE: u32 = 0x4;
    pub const PC_SP: u32 = 0xD;
    pub const TO_ARM: u32 = 0x10;
    pub const TO_RISCV: u32 = 0x20;
    pub const NO_RETURN_ON_SUCCESS: u32 = 0x100;
}

/// BOOTROM_ERROR_INVALID_ARG, BOOTROM_ERROR_NOT_PERMITTED,
/// BOOTROM_ERROR_INVALID_ADDRESS.
pub const ERROR_INVALID_ARG: i32 = -5;
pub const ERROR_NOT_PERMITTED: i32 = -4;
pub const ERROR_INVALID_ADDRESS: i32 = -10;

/// What the watchdog's scratch registers ask of the next boot (5.2.4).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WatchdogBoot {
    /// Nothing: the normal boot path.
    None,
    /// A call to `pc` with `sp`, which may return to the boot path.
    Vector { pc: u32, sp: u32 },
    /// One of the one-shot boot types, with its parameters (SCRATCH2-3).
    Special { kind: u32, p0: u32, p1: u32 },
}

/// The watchdog boot of the scratch registers `scratch`, which it clears
/// (SCRATCH4) as the ROM does.
pub fn watchdog_boot(scratch: &mut [u32; 8]) -> WatchdogBoot {
    let (magic, check, sp, pc) = (scratch[4], scratch[5], scratch[6], scratch[7]);
    if magic != VECTORED_BOOT_MAGIC || check != pc ^ VECTOR_XOR {
        return WatchdogBoot::None;
    }
    scratch[4] = 0;
    if pc == VECTORED_BOOT_MAGIC {
        WatchdogBoot::Special {
            kind: sp,
            p0: scratch[2],
            p1: scratch[3],
        }
    } else {
        WatchdogBoot::Vector { pc, sp }
    }
}

/// The watchdog's scratch registers `reboot` writes for a reboot of `kind`
/// with `p0` and `p1`, in order: their indices and values. A normal reboot
/// leaves no boot vector; the others leave the one-shot boot type (PC_SP:
/// the vector `p0` with the stack `p1`).
pub fn reboot_scratch(kind: u32, p0: u32, p1: u32) -> Vec<(usize, u32)> {
    let mut writes = Vec::new();
    if kind != reboot::PC_SP {
        writes.extend([(2, p0), (3, p1)]);
    }
    writes.push((4, 0));
    if kind == reboot::NORMAL {
        return writes;
    }
    let (pc, sp) = if kind == reboot::PC_SP {
        (p0, p1)
    } else {
        (VECTORED_BOOT_MAGIC, kind)
    };
    writes.extend([
        (6, sp),
        (7, pc),
        (4, VECTORED_BOOT_MAGIC),
        (5, pc ^ VECTOR_XOR),
    ]);
    writes
}

/// IMAGE_DEF items (datasheet 5.9).
const BLOCK_MARKER_START: u32 = 0xFFFF_DED3;
const BLOCK_MARKER_END: u32 = 0xAB12_3579;
const ITEM_VECTOR_TABLE: u8 = 0x03;
const ITEM_IMAGE_TYPE: u8 = 0x42;
const ITEM_ENTRY_POINT: u8 = 0x44;
const ITEM_LAST: u8 = 0xFF;
/// IMAGE_TYPE: an executable, its security, CPU and chip.
const IMAGE_TYPE_EXE: u32 = 0x0001;
const IMAGE_TYPE_SECURITY_NS: u32 = 0x0010;
const IMAGE_TYPE_CPU_RISCV: u32 = 0x0100;
const IMAGE_TYPE_CHIP_RP2350: u32 = 0x1000;

/// How the ROM enters an image.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Image {
    /// The IMAGE_DEF block's address.
    pub block: u32,
    /// VTOR: the VECTOR_TABLE item's, the image's start otherwise.
    pub vector_table: u32,
    /// The ENTRY_POINT item's PC, SP and SP limit, if the block has one;
    /// otherwise the vector table's SP and reset handler.
    pub entry: Option<(u32, u32, u32)>,
}

/// The IMAGE_DEF the ROM would boot from the flash's first 4 KB: an Arm
/// executable for the RP2350, Secure or of unspecified security.
pub fn find_image(flash: &[u8]) -> Result<Image, String> {
    let word = |o: usize| -> Option<u32> {
        flash
            .get(o..o + 4)
            .map(|b| u32::from_le_bytes(b.try_into().unwrap_or([0; 4])))
    };
    let mut refused = None;
    for start in (0..4096.min(flash.len())).step_by(4) {
        if word(start) != Some(BLOCK_MARKER_START) {
            continue;
        }
        let mut o = start + 4;
        let mut image_type = None;
        let mut vector_table = None;
        let mut entry = None;
        let valid = loop {
            let Some(header) = word(o) else {
                break false;
            };
            let kind = header as u8;
            let size = if kind & 0x80 != 0 {
                (header >> 8) & 0xFFFF
            } else {
                (header >> 8) & 0xFF
            } as usize;
            if kind == ITEM_LAST {
                // the link to the next block, then the end marker
                break word(o + 8) == Some(BLOCK_MARKER_END);
            }
            if size == 0 {
                break false;
            }
            match kind & 0x7F {
                k if k == ITEM_IMAGE_TYPE => image_type = Some(header >> 16),
                k if k == ITEM_VECTOR_TABLE => vector_table = word(o + 4),
                k if k == ITEM_ENTRY_POINT => {
                    let pc = word(o + 4).unwrap_or(0);
                    let sp = word(o + 8).unwrap_or(0);
                    let limit = if size >= 4 {
                        word(o + 12).unwrap_or(0)
                    } else {
                        0
                    };
                    entry = Some((pc, sp, limit));
                }
                _ => {}
            }
            o += 4 * size;
        };
        let Some(image_type) = image_type.filter(|_| valid) else {
            continue;
        };
        if image_type & 0xF != IMAGE_TYPE_EXE {
            continue;
        }
        if image_type & 0x7000 != IMAGE_TYPE_CHIP_RP2350 {
            refused = Some("an IMAGE_DEF for another chip".to_string());
            continue;
        }
        if image_type & IMAGE_TYPE_CPU_RISCV != 0 {
            refused = Some("a RISC-V IMAGE_DEF (the Hazard3 cores are not modelled)".into());
            continue;
        }
        if image_type & 0x30 == IMAGE_TYPE_SECURITY_NS {
            refused = Some("an IMAGE_DEF marked Non-secure, which the ROM does not boot".into());
            continue;
        }
        return Ok(Image {
            block: XIP_BASE + start as u32,
            vector_table: vector_table.unwrap_or(XIP_BASE),
            entry,
        });
    }
    Err(refused.unwrap_or_else(|| "no IMAGE_DEF block in the flash's first 4 KB".into()))
}

/// The loadable segments of `elf`: their physical addresses and bytes.
pub fn segments(elf: &[u8]) -> Result<Vec<(u32, Vec<u8>)>, String> {
    let image = Elf::parse(elf).map_err(|e| format!("ELF: {e}"))?;
    let mut out = Vec::new();
    for ph in image
        .program_headers
        .iter()
        .filter(|ph| ph.p_type == PT_LOAD && ph.p_filesz > 0)
    {
        let start = ph.p_offset as usize;
        let bytes = elf
            .get(start..start + ph.p_filesz as usize)
            .ok_or("ELF: segment beyond the file")?;
        out.push((ph.p_paddr as u32, bytes.to_vec()));
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A flash with a Secure Arm IMAGE_DEF at 0x114, after a vector
    /// table.
    fn flash() -> Vec<u8> {
        let mut flash = vec![0xFF; 0x1000];
        let block: [u32; 5] = [
            BLOCK_MARKER_START,
            // IMAGE_TYPE, 1 word: EXE, Secure, Arm, RP2350
            (0x1021 << 16) | (1 << 8) | u32::from(ITEM_IMAGE_TYPE),
            // LAST: 1 word of items
            (1 << 8) | u32::from(ITEM_LAST),
            0,
            BLOCK_MARKER_END,
        ];
        for (i, w) in block.iter().enumerate() {
            flash[0x114 + 4 * i..0x118 + 4 * i].copy_from_slice(&w.to_le_bytes());
        }
        flash
    }

    #[test]
    fn the_rom_finds_a_secure_arm_image_def() {
        let image = find_image(&flash()).unwrap();
        assert_eq!(image.block, XIP_BASE + 0x114);
        assert_eq!(image.vector_table, XIP_BASE);
        assert_eq!(image.entry, None);
        // a Non-secure one is refused
        let mut ns = flash();
        ns[0x11A] = 0x11;
        assert!(find_image(&ns).unwrap_err().contains("Non-secure"));
        assert!(find_image(&[0xFF; 4096]).is_err());
    }

    #[test]
    fn the_lookup_gives_the_stubs_and_the_data() {
        let code = |c: &[u8; 2]| u32::from(c[0]) | (u32::from(c[1]) << 8);
        let reboot = lookup(code(b"RB"), RT_FLAG_FUNC_ARM_SEC);
        assert_eq!(reboot & 1, 1, "Thumb");
        let index = API.iter().position(|f| f.name == "reboot").unwrap();
        assert_eq!(stub(reboot & !1, index as u32), Some(Stub::Function(index)));
        // not for Non-secure callers: flash_range_erase; nothing for RISC-V
        assert_eq!(lookup(code(b"RE"), RT_FLAG_FUNC_ARM_NONSEC), 0);
        assert_eq!(lookup(code(b"RB"), 0x0001), 0);
        assert_eq!(lookup(code(b"GR"), RT_FLAG_DATA), GIT_REVISION);
        assert_eq!(lookup(code(b"ZZ"), RT_FLAG_FUNC_ARM_SEC), 0);
        // the ROM's fixed words
        let rom = image(16 << 20);
        assert_eq!(&rom[0x10..0x14], b"Mu\x02\x02");
        assert_eq!(
            u16::from_le_bytes([rom[0x16], rom[0x17]]),
            (LOOKUP | 1) as u16
        );
        assert_eq!(&rom[FLASH_DEVINFO as usize..][..2], &[0x00, 0x0C]);
    }

    #[test]
    fn a_bootsel_reboot_round_trips_through_the_scratch_registers() {
        let mut scratch = [0u32; 8];
        for (i, v) in reboot_scratch(reboot::BOOTSEL, 0x21, 25) {
            scratch[i] = v;
        }
        assert_eq!(
            watchdog_boot(&mut scratch),
            WatchdogBoot::Special {
                kind: reboot::BOOTSEL,
                p0: 0x21,
                p1: 25
            }
        );
        // one shot: SCRATCH4 cleared
        assert_eq!(watchdog_boot(&mut scratch), WatchdogBoot::None);
    }
}
