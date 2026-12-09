//! RP2350 SoC emulator: core 0 is rax's Cortex-M core as a Cortex-M33 with
//! its single-precision FPU and its Private Peripheral Bus mapped, running
//! Secure; around it the memory map (the boot ROM, the flash through the
//! XIP, the SRAM) and the peripheral models. [`machine::Rp2350`] loads an
//! ELF image into the flash and the SRAM and boots it as the chip's boot
//! ROM does, from the IMAGE_DEF block in the flash's first 4 KB; the board
//! around the chip talks to it through the peripherals (pin levels and a
//! watcher of their changes, the UART lines).
//!
//! The chip's boot ROM is not run: the crate puts its own at address 0
//! ([`rom`]), whose API functions the machine serves natively.

pub mod devices;
pub mod host;
pub mod machine;
pub mod rom;

pub use machine::{Config, Event, Rp2350, Variant};
