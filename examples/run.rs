//! Headless runner: boots an ELF on the emulated chip, as its boot ROM does,
//! for a while, printing the defmt logs (RTT up buffer 0), what the UARTs
//! send, the changes of the GPIOs, the first accesses to peripherals not
//! modelled, and why it stopped.
//!
//! run [--ms N] [--fast] [--flash MB] [--variant A|B] [--pins MASK] ELF
//!
//! `--pins` takes the mask of the GPIOs whose changes are printed (hex, all
//! of them by default).

use std::time::Instant;

use defmt_decoder::{DecodeError, Table};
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

fn main() -> Result<(), String> {
    let mut ms = 1000u64;
    let mut fast = false;
    let mut flash_mb = 16usize;
    let mut variant = Variant::B;
    let mut pins = u64::MAX;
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
            "--pins" => {
                let mask = args.next().ok_or("--pins MASK")?;
                pins = u64::from_str_radix(mask.trim_start_matches("0x"), 16)
                    .map_err(|e| format!("--pins: {e}"))?;
            }
            path => elf_path = Some(path.to_string()),
        }
    }
    let elf_path = elf_path
        .ok_or("usage: run [--ms N] [--fast] [--flash MB] [--variant A|B] [--pins MASK] ELF")?;
    let elf = std::fs::read(&elf_path).map_err(|e| format!("{elf_path}: {e}"))?;

    let table = Table::parse(&elf).ok().flatten();
    let mut decoder = table.as_ref().map(|t| t.new_stream_decoder());
    let rtt = symbol(&elf, "_SEGGER_RTT");

    let mut config = Config::new(variant);
    config.flash_size = flash_mb << 20;
    let mut chip = Rp2350::new(config, &elf)?;
    chip.set_fast(fast);
    chip.periph().io.watch(pins);

    let started = Instant::now();
    let mut logged = 0;
    let mut stop = None;
    let mut last_levels = 0u64;
    for _ in 0..ms {
        let event = chip.run_for(PS_PER_MS);
        let now_ms = chip.now() as f64 / PS_PER_MS as f64;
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
