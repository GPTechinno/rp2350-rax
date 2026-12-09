//! Headless runner: boots an ELF on the emulated chip, as its boot ROM does,
//! for a while, printing the defmt logs (RTT up buffer 0), what the UARTs
//! send, the changes of the GPIOs, the first accesses to peripherals not
//! modelled, and why it stopped.
//!
//! run [--ms N] [--fast] [--flash MB] [--variant A|B] [--pins MASK]
//!     [--i2c BUS:ADDR[:REG=HEX,...]]... [--send PORT:HEX]... [--frame PORT:HEX]...
//!     [--uart UART:HEX]... ELF
//!
//! `--pins` takes the mask of the GPIOs whose changes are printed (hex, all
//! of them by default).

use std::collections::BTreeMap;
use std::time::Instant;

use defmt_decoder::{DecodeError, Table};
use rp2350_rax::devices::i2c::I2cDevice;
use rp2350_rax::{Config, Event, Rp2350, Variant};

const PS_PER_MS: u64 = 1_000_000_000;

fn symbol(elf: &[u8], name: &str) -> Option<u32> {
    let obj = goblin::elf::Elf::parse(elf).ok()?;
    obj.syms
        .iter()
        .find(|s| obj.strtab.get_at(s.st_name) == Some(name))
        .map(|s| s.st_value as u32)
}

fn hex(bytes: &[u8]) -> String {
    bytes
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect::<Vec<_>>()
        .join(" ")
}

/// The bytes as text where they are printable, escaped elsewhere.
fn text(bytes: &[u8]) -> String {
    bytes
        .iter()
        .map(|&b| match b {
            b'\r' => "\\r".to_string(),
            b'\n' => "\\n".to_string(),
            0x20..=0x7E => (b as char).to_string(),
            _ => format!("\\x{b:02x}"),
        })
        .collect()
}

/// A device of registers on an I2C bus: the first byte a write brings is the
/// register, the next ones its bytes; a read gives the register's bytes in
/// turn, 0xFF past them.
struct Registers {
    regs: BTreeMap<u8, Vec<u8>>,
    reg: u8,
    pos: usize,
    first: bool,
}

impl I2cDevice for Registers {
    fn start(&mut self, read: bool) -> bool {
        self.first = !read;
        self.pos = 0;
        true
    }

    fn write(&mut self, byte: u8) -> bool {
        if self.first {
            self.reg = byte;
            self.first = false;
        } else {
            let data = self.regs.entry(self.reg).or_default();
            if self.pos < data.len() {
                data[self.pos] = byte;
            } else {
                data.push(byte);
            }
            self.pos += 1;
        }
        true
    }

    fn read(&mut self, _ack: bool) -> u8 {
        let byte = self
            .regs
            .get(&self.reg)
            .and_then(|data| data.get(self.pos))
            .copied()
            .unwrap_or(0xFF);
        self.pos += 1;
        byte
    }
}

/// `BUS:ADDR[:REG=HEX,...]` (hex numbers): a [`Registers`] device.
fn parse_i2c(spec: &str) -> Result<(usize, u8, Registers), String> {
    let usage = || format!("--i2c BUS:ADDR[:REG=HEX,...], not {spec}");
    let mut parts = spec.splitn(3, ':');
    let bus = parts
        .next()
        .and_then(|b| b.parse().ok())
        .ok_or_else(usage)?;
    let addr = parts
        .next()
        .and_then(|a| u8::from_str_radix(a.trim_start_matches("0x"), 16).ok())
        .ok_or_else(usage)?;
    let mut regs = BTreeMap::new();
    for item in parts
        .next()
        .unwrap_or("")
        .split(',')
        .filter(|s| !s.is_empty())
    {
        let (reg, data) = item.split_once('=').ok_or_else(usage)?;
        let reg = u8::from_str_radix(reg.trim_start_matches("0x"), 16).map_err(|_| usage())?;
        let bytes = (0..data.len() / 2)
            .map(|i| u8::from_str_radix(&data[2 * i..2 * i + 2], 16))
            .collect::<Result<Vec<u8>, _>>()
            .map_err(|_| usage())?;
        regs.insert(reg, bytes);
    }
    let device = Registers {
        regs,
        reg: 0,
        pos: 0,
        first: false,
    };
    Ok((bus, addr, device))
}

/// `PORT:HEX`: a port and its bytes.
fn parse_port_hex(spec: &str) -> Result<(usize, Vec<u8>), String> {
    let usage = || format!("PORT:HEX, not {spec}");
    let (port, data) = spec.split_once(':').ok_or_else(usage)?;
    let port = port.parse().map_err(|_| usage())?;
    let data = data.replace(' ', "");
    let bytes = (0..data.len() / 2)
        .map(|i| u8::from_str_radix(&data[2 * i..2 * i + 2], 16))
        .collect::<Result<Vec<u8>, _>>()
        .map_err(|_| usage())?;
    Ok((port, bytes))
}

fn main() -> Result<(), String> {
    let mut ms = 1000u64;
    let mut fast = false;
    let mut flash_mb = 16usize;
    let mut variant = Variant::B;
    let mut pins = u64::MAX;
    let mut i2c = Vec::new();
    // what the USB host sends, once the device is configured: port, bytes,
    // whether a frame
    let mut sends: Vec<(usize, Vec<u8>, bool)> = Vec::new();
    // what the board sends to a UART, from 1 s on, one a second
    let mut uart_sends: Vec<(usize, Vec<u8>)> = Vec::new();
    let mut elf_path = None;
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--ms" => ms = args.next().and_then(|v| v.parse().ok()).ok_or("--ms N")?,
            "--fast" => fast = true,
            "--flash" => {
                flash_mb = args
                    .next()
                    .and_then(|v| v.parse().ok())
                    .ok_or("--flash MB")?
            }
            "--variant" => {
                variant = match args.next().as_deref() {
                    Some("A" | "a") => Variant::A,
                    Some("B" | "b") => Variant::B,
                    _ => return Err("--variant A|B".into()),
                }
            }
            "--send" | "--frame" => {
                let spec = args.next().ok_or("--send|--frame PORT:HEX")?;
                sends.push((
                    parse_port_hex(&spec)?.0,
                    parse_port_hex(&spec)?.1,
                    arg == "--frame",
                ));
            }
            "--uart" => {
                let spec = args.next().ok_or("--uart UART:HEX")?;
                uart_sends.push(parse_port_hex(&spec)?);
            }
            "--i2c" => i2c.push(parse_i2c(
                &args.next().ok_or("--i2c BUS:ADDR[:REG=HEX,...]")?,
            )?),
            "--pins" => {
                let mask = args.next().ok_or("--pins MASK")?;
                pins = u64::from_str_radix(mask.trim_start_matches("0x"), 16)
                    .map_err(|e| format!("--pins: {e}"))?;
            }
            path => elf_path = Some(path.to_string()),
        }
    }
    let elf_path = elf_path
        .ok_or("usage: run [--ms N] [--fast] [--flash MB] [--variant A|B] [--pins MASK] [--i2c BUS:ADDR[:REG=HEX,...]]... [--send PORT:HEX]... [--frame PORT:HEX]... [--uart UART:HEX]... ELF")?;
    let elf = std::fs::read(&elf_path).map_err(|e| format!("{elf_path}: {e}"))?;

    let table = Table::parse(&elf).ok().flatten();
    let mut decoder = table.as_ref().map(|t| t.new_stream_decoder());
    let rtt = symbol(&elf, "_SEGGER_RTT");

    let mut config = Config::new(variant);
    config.flash_size = flash_mb << 20;
    let mut chip = Rp2350::new(config, &elf)?;
    chip.set_fast(fast);
    chip.periph().io.watch(pins);
    for (bus, addr, device) in i2c {
        chip.periph().i2c[bus.min(1)]
            .bus
            .insert(addr, Box::new(device));
    }

    let started = Instant::now();
    let mut logged = 0;
    let mut stop = None;
    let mut last_levels = 0u64;
    for elapsed_ms in 1..=ms {
        let event = chip.run_for(PS_PER_MS);
        let chip_now = chip.now();
        let now_ms = chip_now as f64 / PS_PER_MS as f64;
        if let Some(rtt) = rtt {
            let bytes = chip.rtt_read(rtt, 0);
            match decoder.as_mut() {
                Some(decoder) => {
                    decoder.received(&bytes);
                    loop {
                        match decoder.decode() {
                            Ok(frame) => {
                                let level = frame
                                    .level()
                                    .map(|l| l.as_str().to_uppercase())
                                    .unwrap_or_default();
                                println!(
                                    "{now_ms:>10.3} ms  {level:<5} {}",
                                    frame.display_message()
                                );
                            }
                            Err(DecodeError::UnexpectedEof) => break,
                            Err(DecodeError::Malformed) => println!("(malformed defmt frame)"),
                        }
                    }
                }
                None if !bytes.is_empty() => print!("{}", String::from_utf8_lossy(&bytes)),
                None => {}
            }
        }
        let mut p = chip.periph();
        if elapsed_ms.is_multiple_of(1000) && !uart_sends.is_empty() {
            // the board's bytes at the UART's baud rate, 8N1, back to back
            let (n, bytes) = uart_sends.remove(0);
            let freqs = p.freqs();
            let uart = &mut p.uart[n.min(1)];
            let baud = uart.baud(&freqs).max(1);
            let char_time = 10 * 1_000_000_000_000 / u64::from(baud);
            let start = chip_now;
            for (i, &byte) in bytes.iter().enumerate() {
                uart.receive(start + (i as u64 + 1) * char_time, byte, baud);
            }
            println!(
                "{now_ms:>10.3} ms  UART{n} receives at {baud} baud: \"{}\" ({})",
                text(&bytes),
                hex(&bytes)
            );
        }
        for (i, uart) in p.uart.iter_mut().enumerate() {
            let out = uart.take_sent();
            if !out.is_empty() {
                let bytes: Vec<u8> = out.iter().map(|s| s.1).collect();
                println!(
                    "{now_ms:>10.3} ms  UART{i} sent at {} baud: \"{}\" ({})",
                    out[0].2,
                    text(&bytes),
                    hex(&bytes)
                );
            }
        }
        for (at, levels) in p.io.take_events() {
            let changed = (levels ^ last_levels) & pins;
            last_levels = levels;
            for pin in (0..64).filter(|pin| changed & (1 << pin) != 0) {
                println!(
                    "{:>10.3} ms  GPIO{pin} {}",
                    at as f64 / PS_PER_MS as f64,
                    if levels & (1 << pin) != 0 {
                        "high"
                    } else {
                        "low"
                    }
                );
            }
        }
        let host = &mut p.usb.host;
        if host.configured() {
            // one --send or --frame every 10 ms, as a program waiting for each
            // answer
            if elapsed_ms.is_multiple_of(10) && !sends.is_empty() {
                let (port, bytes, frame) = sends.remove(0);
                println!(
                    "{now_ms:>10.3} ms  host sends {} to port {port}: {}",
                    if frame { "a frame" } else { "bytes" },
                    hex(&bytes)
                );
                if frame {
                    host.send_frame(port, &bytes);
                } else {
                    host.send(port, &bytes);
                }
            }
            for n in 0..host.ports.len() {
                for frame in host.take_frames(n) {
                    println!(
                        "{now_ms:>10.3} ms  port {n} frame: {} \"{}\"",
                        hex(&frame),
                        text(&frame)
                    );
                }
                let got = host.take_received(n);
                if !got.is_empty() {
                    println!("{now_ms:>10.3} ms  port {n} received: {}", hex(&got));
                }
            }
        }
        for line in &p.log[logged..] {
            println!("{now_ms:>10.3} ms  {line}");
        }
        logged = p.log.len();
        drop(p);
        if let Some(event) = event {
            let usb_boot = matches!(event, Event::UsbBoot { .. });
            println!("{now_ms:>10.3} ms  {event:?}");
            if !usb_boot {
                stop = Some(event);
                break;
            }
        }
    }
    let host = started.elapsed().as_secs_f64();
    if let Some(event) = &stop {
        println!("stopped: {event:?}");
        let r = chip.registers();
        println!(
            "r0 {:08x} r1 {:08x} r2 {:08x} r3 {:08x} r12 {:08x} sp {:08x} lr {:08x} pc {:08x}",
            r[0], r[1], r[2], r[3], r[12], r[13], r[14], r[15]
        );
    }
    let virtual_s = chip.now() as f64 / 1e12;
    println!(
        "{:.3} s virtual in {host:.2} s ({:.2}x real time), {} instructions ({:.1} MIPS), asleep {:.1} %, clk_sys {} MHz, resets {:?}",
        virtual_s,
        virtual_s / host,
        chip.instructions,
        chip.instructions as f64 / host / 1e6,
        100.0 * chip.asleep as f64 / chip.now().max(1) as f64,
        chip.periph().freqs().sys / 1_000_000,
        chip.resets
    );
    Ok(())
}
