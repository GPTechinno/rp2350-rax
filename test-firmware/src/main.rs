//! A firmware for the emulator's tests, on an RP2350B: embassy-rp brings the
//! clocks up, then every second of the time driver a log over RTT, a toggle
//! of GPIO40 (above the 32 pins of GPIO_OUT) and a line on UART0 (GPIO0 TX,
//! 115200 baud), after two busy computations that grow each second, a float
//! series on the Cortex-M33's FPU and a CRC-32 on its integer unit. Its
//! atomics run on the load-acquire and store-release exclusives.

#![no_std]
#![no_main]

use core::sync::atomic::{AtomicU32, Ordering};

use defmt::info;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_rp::gpio::{Level, Output};
use embassy_rp::uart::{Blocking, Config as UartConfig, Uart};
use embassy_time::{Duration, Instant, Ticker};
use panic_probe as _;

static TICKS: AtomicU32 = AtomicU32::new(0);

#[embassy_executor::task]
async fn counter() {
    let mut ticker = Ticker::every(Duration::from_millis(250));
    loop {
        ticker.next().await;
        TICKS.fetch_add(1, Ordering::AcqRel);
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());
    let sys = embassy_rp::clocks::clk_sys_freq();
    let id = embassy_rp::otp::get_chipid().unwrap_or(0);
    info!(
        "rp2350 test firmware: clk_sys {} Hz, chip id {=u64:016x}",
        sys, id
    );

    let mut pin = Output::new(p.PIN_40, Level::Low);
    let mut uart: Uart<'_, Blocking> =
        Uart::new_blocking(p.UART0, p.PIN_0, p.PIN_1, UartConfig::default());
    spawner.spawn(counter().unwrap());

    let mut ticker = Ticker::every(Duration::from_secs(1));
    let mut n = 0u32;
    loop {
        ticker.next().await;
        n += 1;
        pin.toggle();
        let t = Instant::now().as_micros() as f32 / 1e6;
        let ticks = TICKS.load(Ordering::Acquire);
        info!(
            "second {}: {} s, {} ticks, GPIO40 {}",
            n,
            t,
            ticks,
            pin.is_set_high()
        );
        let (sum, us) = series(n);
        info!("series {}: {} in {} us", n, sum, us);
        let (crc, us) = crc(n);
        info!("crc {}: {=u32:08x} in {} us", n, crc, us);
        let mut line = [0u8; 32];
        let len = format_line(&mut line, n);
        uart.blocking_write(&line[..len]).unwrap();
    }
}

/// A busy computation on the FPU, its length growing with `n`: the sum of
/// 1 / k² up to 20000 × n (π² / 6 in the limit), and the microseconds it
/// took.
fn series(n: u32) -> (f32, u64) {
    let start = Instant::now();
    let mut sum = 0.0f32;
    for k in 1..=20_000 * n {
        let k = k as f32;
        sum += 1.0 / (k * k);
    }
    (sum, start.elapsed().as_micros())
}

/// A busy computation on the integer unit, its length growing with `n`:
/// the CRC-32 of 4 KB × n bytes of a counter, bit by bit, and the
/// microseconds it took.
fn crc(n: u32) -> (u32, u64) {
    let start = Instant::now();
    let mut crc = u32::MAX;
    for i in 0..4096 * n {
        crc ^= i & 0xFF;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    (!crc, start.elapsed().as_micros())
}

/// `tick N\r\n` into `buf`; its length.
fn format_line(buf: &mut [u8; 32], n: u32) -> usize {
    let mut len = 0;
    for b in b"tick " {
        buf[len] = *b;
        len += 1;
    }
    let mut digits = [0u8; 10];
    let mut k = 0;
    let mut v = n;
    loop {
        digits[k] = b'0' + (v % 10) as u8;
        k += 1;
        v /= 10;
        if v == 0 {
            break;
        }
    }
    while k > 0 {
        k -= 1;
        buf[len] = digits[k];
        len += 1;
    }
    buf[len] = b'\r';
    buf[len + 1] = b'\n';
    len + 2
}
