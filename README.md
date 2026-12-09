# rp2350-rax

An emulator of the Raspberry Pi RP2350 on [rax](https://github.com/HexRaysSA/rax)'s Cortex-M core,
as a library: core 0, a Cortex-M33 running Secure with its single-precision FPU, with the chip's
memory map and peripheral models, booted as the chip's boot ROM boots a flash image: from the
IMAGE_DEF block in the flash's first 4 KB.

It was made to run the RP2350B hashboard firmware of the Braiins Forge Axe board emulator
(embassy-rp 0.10, `thumbv8m.main-none-eabihf`): the core, the boot, the clocks, the timers, the
GPIO, the UARTs, I2C, the DMA, the PIOs, and the USB controller in device mode with a USB host on
its port, which enumerates the device and drives its CDC-ACM ports and its vendor interfaces'
postcard-rpc frames.

## The boot ROM

The chip's boot ROM is not run. The crate puts its own 32 KB at address 0 (`rp2350_rax::rom`), with
the words a firmware reads at fixed addresses: the magic and the version byte at 0x10 (2, A2
silicon), the 16-bit pointer at 0x16 to `rom_table_lookup`. The lookup and the API functions are
stubs, a BKPT each, which the machine serves natively, as a host function, before returning to the
caller (100 cycles a call):

- `rom_table_lookup`: every Arm function of the ROM's API to Secure callers, those the ROM offers
  them to Non-secure callers, the data `GR` (git revision, 0), `PT` (no resident partition table)
  and `FD` (the flash's size); nothing for RISC-V.
- `reboot`, as the ROM does it: the watchdog's scratch registers set for the boot after (BOOTSEL
  and the other one-shot boot types, or a PC and SP), its counter loaded with the delay and
  started, its tick started at 12 cycles of clk_ref if it was not running; with
  `NO_RETURN_ON_SUCCESS` the core waits in the ROM for the watchdog.
- `connect_internal_flash`, `flash_exit_xip`, `flash_enter_cmd_xip`, `flash_flush_cache`,
  `flash_select_xip_read_mode`, `flash_reset_address_trans`, `bootrom_state_reset`: nothing to do,
  the XIP serving the flash whatever the QMI is set to; `flash_runtime_to_storage_addr` without
  address translation.
- The other functions (`flash_range_erase`, `flash_range_program`, `flash_op`, `otp_access`,
  `get_sys_info`, the partition functions...) stop the run with `Event::RomFunction`.

The boot (at power-on, after the watchdog's reset or the core's SYSRESETREQ) is the ROM's, done by
the machine: TIMER0 and the IO and pad banks reset and released (bank 0's pads isolated first, the
QSPI pads out of isolation), TRNG, SHA-256, SYSINFO and the USB controller left out of reset; the
watchdog's boot vector (`SCRATCH4-7`); BOOTSEL when the board holds the flash's chip select low or
after a `reboot` into it; otherwise the flash boot of an Arm, Secure (or unspecified) IMAGE_DEF:
VTOR at its VECTOR_TABLE item or at the image's start, MSP and PC from the vector table or its
ENTRY_POINT item, LR into the ROM, the core in Thread mode, privileged. In BOOTSEL the chip is in
its USB boot loader, which is not modelled: the run reports `Event::UsbBoot` and the core stops
until a power-on.

## Running a firmware

```sh
cargo run --release --example run -- --ms 3000 --fast FIRMWARE.elf
```

prints the firmware's defmt log (RTT), what the UARTs send, the GPIO changes, the first access to
each register not modelled, and the speed. `--variant A` makes it an RP2350A (30 GPIOs),
`--flash MB` sets the flash's size (16 MB by default), `--pins MASK` the GPIOs whose changes are
printed. `--i2c BUS:ADDR[:REG=HEX,...]` puts a device of registers on I2C0 or I2C1: the first byte
written to it chooses a register, the next ones are its bytes; a read gives them in turn, 0xFF past
them, as `--i2c 1:71:20=01,FC=F001` preloads two. The USB host's notes (the device it
configured) are printed; once the device is configured, `--send PORT:HEX` writes bytes to a CDC-ACM
port and `--frame PORT:HEX` a frame to a vendor interface's port, one every 10 ms, and what the
ports receive is printed. `--uart UART:HEX` sends bytes to UART0 or UART1 at its baud rate, one
`--uart` a second from 1 s on, as the board would.

`test-firmware/` is a cargo project of its own (embassy-rp 0.10 on an RP2350B,
`thumbv8m.main-none-eabihf`):

```sh
devenv shell -- bash -c 'cd test-firmware && cargo build --release'
cargo run --release --example run -- --ms 3000 --fast \
    test-firmware/target/thumbv8m.main-none-eabihf/release/rp2350-rax-test-firmware
```

embassy-rp brings the clocks to 150 MHz from the crystal and PLL_SYS and reads the chip's ID from
the OTP; then every second of its time driver (TIMER0), the firmware logs, toggles GPIO40 (in the
SIO's HI registers) and writes a line on UART0 at 115200 baud, after a float series on the FPU and
a CRC-32 that grow each second; UART0 is a buffered one, on its interrupts, which echoes what it
receives (`--uart 0:68656c6c6f` sends it `hello`); a second task counts on an atomic:

```
     1.000 ms  INFO  rp2350 test firmware: clk_sys 150000000 Hz, chip id e66058388b441c2f
     0.147 ms  GPIO0 high
  1001.000 ms  INFO  second 1: 1.000017 s, 3 ticks, GPIO40 true
  1000.148 ms  GPIO40 high
  1002.000 ms  INFO  series 1: 1.6447253 in 1066 us
  1003.000 ms  INFO  crc 1: a2912082 in 1693 us
  1004.000 ms  UART0 sent at 115207 baud: "tick 1\r\n" (74 69 63 6b 20 31 0d 0a)
```

Ten seconds of virtual time take 0.57 s with rax's fast loop (33 MIPS) and 0.82 s without (23
MIPS), the same 18,728,553 instructions either way; the FPU's instructions run with `step` in both.

The Forge Axe's hashboard firmware (embassy-rp 0.10, postcard-rpc over USB) runs unmodified: with
`--i2c` devices of registers for its regulator, or none, it probes its I2C bus, drives its LED ring
(sixteen WS2812, PIO1 and the DMA on GPIO45), and the host enumerates `0000:1337` "GPTechinno"
"Nebula-HB-ForgeAxe", serial number from the OTP's chip ID, one vendor interface; a `nebula/info`
request frame (`--frame 0:c0f861d4f5bf80d36201`) comes back with the board's info, "Forge Axe",
"BM1370", 4.

## What is modelled

- **Core 0**: rax's Cortex-M33 (Armv8-M Mainline with the DSP extension and FPv5-SP-D16), its NVIC
  with 52 interrupts and 4 priority bits, SysTick, the SCB, MSPLIM and PSPLIM (kept, not
  enforced), running Secure without the Security Extension's state changes (no SAU, no Non-secure
  state, no TT, SG or BXNS); one cycle of clk_sys per instruction; WFI and WFE sleep to the next
  event. rax's fast loop (`Rp2350::set_fast`) runs the instructions that need nothing else from a
  cache of decoded code; the memory the board changes is reported to that cache.
- **Core 1** is not run: it stays in the boot ROM, waiting on its FIFO, where it echoes what core 0
  sends, as the ROM does during the launch sequence; a complete sequence is noted.
- **Memory**: the ROM, the flash on the QMI's chip select 0 in the XIP windows at 0x1000_0000,
  0x1400_0000 and 0x1C00_0000 (served directly, repeating every flash size in their first 16 MB;
  no cache, no address translation), the cache maintenance window taking writes to no effect, the
  520 KB of SRAM, the boot RAM and its boot locks.
- **Peripheral bus**: the atomic XOR, set and clear aliases; narrow writes replicated across the
  register; a block RESETS holds in reset ignores writes (the first one reported) and keeps its
  reset values.
- **Resets, clocks, oscillators, PLLs, ticks**: RESETS; the ring oscillator at 11 MHz, the
  low-power one at 32.768 kHz, the crystal at 12 MHz; the PLLs from REFDIV, FBDIV and the post
  dividers; the clock generators (clk_ref, clk_sys with its fractional divider, clk_peri,
  clk_hstx, clk_usb, clk_adc), their glitchless muxes and SELECTED, the frequency counter; the
  tick generators dividing clk_ref for the timers and the watchdog.
- **TIMER0 and TIMER1**: the 64-bit count of their ticks (or of clk_sys, SOURCE), the four alarms
  and their interrupts, PAUSE, LOCKED.
- **Watchdog**: its counter (one a tick), its reset of the chip, the scratch registers kept, REASON.
- **POWMAN**: the password of its protected registers, BADPASSWD, VREG, CHIP_RESET's last reset,
  the registers kept across chip resets.
- **SIO**: CPUID, GPIO_IN, GPIO_HI_IN (GPIO32-47, the QSPI pins), the outputs and output enables
  with their set, clear and XOR registers, the FIFOs (4 deep), the spinlocks, the doorbells.
- **GPIO**: 48 pins on the RP2350B, 30 on the RP2350A; function select (SIO, PIO, UART TX idling
  high),
  output, output-enable and input overrides, pads (pulls, input enable, output disable) and their
  isolation latches (ISO: the pad keeps what it presented), level and edge interrupts on
  IO_IRQ_BANK0 with IRQSUMMARY; the board drives inputs and watches levels. The QSPI pins' SS
  (BOOTSEL).
- **UART0/1** (PL011): baud rate from clk_peri, FIFOs, the RX, RX timeout, TX and overrun
  interrupts; the line a character at a time, with a framing error when the two ends' baud rates
  differ by more than 3 %.
- **I2C0/1** (DW_apb_i2c master): commands at the bus's pace, START, RESTART, STOP, NACKed address
  or data aborting with TX_ABRT and its source; devices of the board on the bus
  (`devices::i2c::I2cDevice`).
- **DMA**: sixteen channels, triggers and their null writes, chaining, TRANS_COUNT's modes
  (TRIGGER_SELF, ENDLESS), IRQ_QUIET, the four interrupt lines, ring wrapping, decrementing
  addresses, byte swap, the sniffer (CRC-32 and sum), CHAN_ABORT; paced by the PIOs' and UARTs'
  requests. The pacing timers are not modelled (always ready); the security and MPU registers keep
  what is written.
- **PIO0/1/2**: the instructions with the RP2350's (WAIT JMPPIN, MOV to PINDIRS, MOV to and from
  the RX FIFO as registers), side-set, delays, wrap, autopush and autopull, joined FIFOs, the eight
  IRQ flags and STATUS of one, IN_COUNT, the clock dividers, SMn_INSTR run at once, GPIOBASE (a PIO
  reaches GPIO0-31 or GPIO16-47); pin changes kept with their times, for the board's
  `io.take_events()`. The IRQ flags of the neighbouring PIOs are not reached.
- **OTP**: the ECC and raw read aliases (and their guarded views), rows of 16 bits with their
  modified Hamming ECC; the chip's ID in rows 0-3 (`Config::chip_id`).
- **USB**: the controller in device mode and its DPRAM (endpoint 0 and the endpoint buffers, buffer
  control, BUFF_STATUS, SETUP_REC, BUS_RESET, RX_SHORT_PACKET, stalls), shown on the bus once
  enabled, out of isolation (MAIN_CTRL.PHY_ISO), muxed to the PHY and pulled up; VBUS detected
  unless USB_PWR overrides it low. The host (`host::Host`): connection, reset, enumeration
  (descriptors, address, strings, configuration), CDC-ACM ports (line coding, DTR and RTS, bulk OUT
  and IN), vendor interfaces' bulk endpoints carrying frames, each a transfer ended by a short
  packet (postcard-rpc's USB transport); a transaction takes the time of its bytes at 12 Mbit/s.
  With `Usb::external_host`, the host stays idle and another emulator's host drives the device's
  transactions (`usb::Device`, through `Rp2350::periph_handle`).
- **SYSINFO**: CHIP_ID of an RP2350 A2, PACKAGE_SEL of the variant, PLATFORM.
- Registers that keep what is written, the first access to each reported: SPI, ADC, PWM, HSTX,
  TRNG, SHA-256, QMI (ATRANS at their reset values), XIP_CTRL, ACCESSCTRL, SYSCFG, PSM, BUSCTRL,
  TBMAN, the glitch detector, the OTP's control block, the SIO's interpolators, its RISC-V
  platform timer and its TMDS encoder.

## Not modelled yet

SPI, ADC, PWM, the USB controller in host mode, HSTX, the TRNG and SHA-256, the always-on timer,
the flash's programming (the QMI's direct mode and the ROM's flash functions) and `otp_access`, the
XIP cache and address translation, PSRAM on chip select 1, the GPIO and double-precision
coprocessors, the Security Extension, core 1, the Hazard3 RISC-V cores.

## Building

rax comes by git from a commit of the fork's `feat/cortex-m33` branch (rax's fast loop, the
Cortex-M33's FPU, the Armv8-M load-acquire and store-release instructions and stack limit
registers, CCR's Armv8-M reset value), named by its `rev` in `Cargo.toml`, so that a crate taking
this one builds the rax it was tested with. A devenv (Rust with the `thumbv8m.main-none-eabihf`
target, to build firmware for it), kept out of git.

## License

MIT (`LICENSE`), as rax.
