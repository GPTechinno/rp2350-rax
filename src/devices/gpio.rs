//! IO_BANK0 and IO_QSPI (the pins' functions, overrides and interrupts),
//! PADS_BANK0 and PADS_QSPI (datasheet chapter 9).
//!
//! Bank 0 has 48 pins on an RP2350B (QFN-80), 30 on an RP2350A (QFN-60),
//! whose registers exist without pins. A pin's level: what its function
//! drives when its output is enabled (the SIO, a PIO, a UART's TX idling high),
//! after the overrides and the pad's output disable; otherwise what the
//! board drives ([`Io::set_input`]), or its pull. While a pad's ISO bit is
//! set its isolation latches hold the output, output enable and pulls it had
//! when the bit was set (at power-on: not driven, pulled down); the input
//! from the pad is not isolated. A level or edge on a pin's input raises
//! IO_IRQ_BANK0 as PROC0_INTE asks. The board sees the levels change in
//! [`Io::take_events`], for the pins of [`Io::watch`].
//!
//! The QSPI bank: the USB DP and DM pins and the flash's SCLK, SS and SD0-3.
//! SS is high while the board does not hold it low (BOOTSEL) and nothing
//! drives it.

use super::pio::Pio;
use super::sio::Sio;
use super::{IO_BANK0, IO_QSPI, PADS_BANK0};

pub const MAX_PINS: usize = 48;
const QSPI_PINS: usize = 8;
/// IO_QSPI's pins, by index: USB DP, DM, then the flash's.
const QSPI_SS: usize = 3;
/// FUNCSEL values.
const F_UART: u32 = 2;
const F_SIO: u32 = 5;
const F_UART_AUX: u32 = 11;
/// PIO0, PIO1, PIO2.
const F_PIO: [u32; 3] = [6, 7, 8];
const F_NULL: u32 = 0x1F;
/// Pad bits.
const PAD_PDE: u32 = 1 << 2;
const PAD_PUE: u32 = 1 << 3;
const PAD_IE: u32 = 1 << 6;
const PAD_OD: u32 = 1 << 7;
const PAD_ISO: u32 = 1 << 8;
/// A bank 0 pad at reset: isolated, input disabled, pulled down.
const PAD_RESET: u32 = 0x116;
/// SWCLK and SWD: input enabled, pulled up.
const PAD_SWD: u32 = 0x5A;
/// PADS_QSPI at reset: SCLK, SD0 and SD1 pulled down, SD2, SD3 and SS
/// pulled up, inputs enabled, isolated.
const PADS_QSPI_RESET: [u32; 7] = [0, 0x156, 0x156, 0x156, 0x15A, 0x15A, 0x15A];
/// CTRL overrides: OUTOVER, OEOVER, INOVER, IRQOVER.
const OUTOVER: u32 = 12;
const OEOVER: u32 = 14;
const INOVER: u32 = 16;

/// A UART TX pin: function 2 on GPIO 0, 4, 8, ... (UART0 or UART1), or the
/// auxiliary function 11 on GPIO 2, 6, 10, ...
fn uart_tx(pin: usize, funcsel: u32) -> bool {
    (funcsel == F_UART && pin.is_multiple_of(4)) || (funcsel == F_UART_AUX && pin % 4 == 2)
}

/// Applies a 2-bit override: 0 as is, 1 inverted, 2 low, 3 high.
fn over(value: bool, over: u32) -> bool {
    match over & 3 {
        0 => value,
        1 => !value,
        2 => false,
        _ => true,
    }
}

/// What a pad presents: its output, output enable and pulls.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct PadState {
    out: bool,
    oe: bool,
    pull_up: bool,
    pull_down: bool,
}

/// At power-on: not driven, pulled down.
const POR_LATCH: PadState = PadState {
    out: false,
    oe: false,
    pull_up: false,
    pull_down: true,
};

#[derive(Debug, Clone)]
pub struct Io {
    /// The pins of the package.
    pins: usize,
    ctrl: [u32; MAX_PINS],
    qspi_ctrl: [u32; QSPI_PINS],
    /// VOLTAGE_SELECT, GPIO0-47, SWCLK, SWD.
    pads: [u32; MAX_PINS + 3],
    /// VOLTAGE_SELECT, SCLK, SD0-3, SS.
    pads_qspi: [u32; 7],
    /// What each bank 0 pad's isolation latches hold.
    latched: [PadState; MAX_PINS],
    /// Latched edges of bank 0 (bits 2, 3 of each pin's nibble).
    edges: [u32; 6],
    proc0_inte: [u32; 6],
    proc0_intf: [u32; 6],
    /// PROC1 and DORMANT_WAKE's INTE and INTF, kept.
    other: [u32; 24],
    qspi_regs: [u32; 16],
    /// What the board drives on each pin.
    external: [Option<bool>; MAX_PINS],
    /// Whether the board holds SS low (the BOOTSEL button).
    pub bootsel: bool,
    /// The PIOs' outputs and output enables on the GPIOs, as last told.
    pio_pins: [(u64, u64); 3],
    /// The levels at the last look, for the edges.
    last: u64,
    /// The pins whose changes the board sees.
    watch: u64,
    events: Vec<(u64, u64)>,
}

impl Io {
    pub fn new(pins: usize) -> Self {
        let mut pads = [PAD_RESET; MAX_PINS + 3];
        pads[0] = 0;
        pads[MAX_PINS + 1] = PAD_SWD;
        pads[MAX_PINS + 2] = PAD_SWD;
        Self {
            pins: pins.min(MAX_PINS),
            ctrl: [F_NULL; MAX_PINS],
            qspi_ctrl: [F_NULL; QSPI_PINS],
            pads,
            pads_qspi: PADS_QSPI_RESET,
            latched: [POR_LATCH; MAX_PINS],
            edges: [0; 6],
            proc0_inte: [0; 6],
            proc0_intf: [0; 6],
            other: [0; 24],
            qspi_regs: [0; 16],
            external: [None; MAX_PINS],
            bootsel: false,
            pio_pins: [(0, 0); 3],
            last: 0,
            watch: 0,
            events: Vec::new(),
        }
    }

    /// The pins of the package.
    pub fn pins(&self) -> usize {
        self.pins
    }

    /// The registers back to their reset values; the board's side and the
    /// isolation latches stay.
    pub fn reset(&mut self, sio: &Sio) {
        self.reset_pads_bank0(sio);
        self.reset_bank0();
        self.reset_qspi();
        self.reset_pads_qspi();
    }

    pub fn reset_bank0(&mut self) {
        self.ctrl = [F_NULL; MAX_PINS];
        self.edges = [0; 6];
        self.proc0_inte = [0; 6];
        self.proc0_intf = [0; 6];
        self.other = [0; 24];
    }

    pub fn reset_qspi(&mut self) {
        self.qspi_ctrl = [F_NULL; QSPI_PINS];
        self.qspi_regs = [0; 16];
    }

    /// The pads back to their reset values, isolated: the latches take what
    /// the pads not isolated yet presented.
    pub fn reset_pads_bank0(&mut self, sio: &Sio) {
        for pin in 0..MAX_PINS {
            if self.pads[pin + 1] & PAD_ISO == 0 {
                self.latched[pin] = self.pad_state(pin, sio);
            }
        }
        let fresh = Self::new(self.pins);
        self.pads = fresh.pads;
    }

    pub fn reset_pads_qspi(&mut self) {
        self.pads_qspi = PADS_QSPI_RESET;
    }

    /// A power-on reset: the latches too.
    pub fn power_on(&mut self) {
        let (external, bootsel, watch) = (self.external, self.bootsel, self.watch);
        *self = Self::new(self.pins);
        self.external = external;
        self.bootsel = bootsel;
        self.watch = watch;
    }

    /// The boot ROM's work on the pads before it enters an image: the QSPI
    /// pads out of isolation.
    pub fn rom_boot(&mut self) {
        for pad in &mut self.pads_qspi[1..] {
            *pad &= !PAD_ISO;
        }
    }

    /// The board drives `pin` to `level`, or lets it go (`None`).
    pub fn set_input(&mut self, pin: usize, level: Option<bool>) {
        if pin < self.pins {
            self.external[pin] = level;
        }
    }

    /// The board sees the changes of the pins of `mask`.
    pub fn watch(&mut self, mask: u64) {
        self.watch |= mask;
    }

    /// The changes of the watched pins since the last call: the time and the
    /// levels of all the pins after it.
    pub fn take_events(&mut self) -> Vec<(u64, u64)> {
        std::mem::take(&mut self.events)
    }

    pub fn funcsel(&self, pin: usize) -> u32 {
        self.ctrl[pin] & 0x1F
    }

    /// What the pin's function drives, after the overrides and the pad's
    /// output disable: its output and output enable.
    fn drive(&self, pin: usize, sio: &Sio) -> (bool, bool) {
        let funcsel = self.funcsel(pin);
        let (out, oe) = match funcsel {
            F_SIO => {
                let (out, oe) = if pin < 32 {
                    (sio.gpio_out >> pin, sio.gpio_oe >> pin)
                } else {
                    (sio.gpio_hi_out >> (pin - 32), sio.gpio_hi_oe >> (pin - 32))
                };
                (out & 1 != 0, oe & 1 != 0)
            }
            f if F_PIO.contains(&f) => {
                let (out, oe) = self.pio_pins[(f - F_PIO[0]) as usize];
                (out >> pin & 1 != 0, oe >> pin & 1 != 0)
            }
            f if uart_tx(pin, f) => (true, true),
            _ => (false, false),
        };
        let ctrl = self.ctrl[pin];
        let out = over(out, ctrl >> OUTOVER);
        let oe = over(oe, ctrl >> OEOVER) && self.pads[pin + 1] & PAD_OD == 0;
        (out, oe)
    }

    /// What the pad presents, its isolation latches or what reaches it.
    fn pad_state(&self, pin: usize, sio: &Sio) -> PadState {
        let pad = self.pads[pin + 1];
        if pad & PAD_ISO != 0 {
            return self.latched[pin];
        }
        let (out, oe) = self.drive(pin, sio);
        PadState {
            out,
            oe,
            pull_up: pad & PAD_PUE != 0,
            pull_down: pad & PAD_PDE != 0,
        }
    }

    /// The level on `pin`.
    fn level(&self, pin: usize, sio: &Sio) -> bool {
        if pin >= self.pins {
            return false;
        }
        let state = self.pad_state(pin, sio);
        if state.oe {
            return state.out;
        }
        if let Some(level) = self.external[pin] {
            return level;
        }
        match (state.pull_up, state.pull_down) {
            (true, false) => true,
            // both: the bus keeper holds the last level
            (true, true) => self.last & (1 << pin) != 0,
            _ => false,
        }
    }

    /// The levels of GPIO0-47 as their inputs see them.
    pub fn levels(&self, sio: &Sio) -> u64 {
        (0..self.pins).fold(0, |acc, pin| {
            let pad = self.pads[pin + 1];
            let level = pad & PAD_IE != 0 && self.level(pin, sio);
            let level = over(level, self.ctrl[pin] >> INOVER);
            acc | (u64::from(level) << pin)
        })
    }

    /// The levels of GPIO0-47 on the pins (for the board).
    pub fn pin_levels(&self, sio: &Sio) -> u64 {
        (0..self.pins).fold(0, |acc, pin| acc | (u64::from(self.level(pin, sio)) << pin))
    }

    /// The level on the QSPI SS pin: high unless its output override drives
    /// it or the board holds it low (BOOTSEL).
    fn ss_level(&self) -> bool {
        let ctrl = self.qspi_ctrl[QSPI_SS];
        let drives = (ctrl >> OEOVER) & 3 == 3;
        match (drives, (ctrl >> OUTOVER) & 3) {
            (true, 2) => false,
            (true, 3) => true,
            _ => !self.bootsel,
        }
    }

    /// GPIO_HI_IN of the SIO: GPIO32-47 in bits 15:0, the USB DP and DM
    /// pins (pulled down) in 25:24, QSPI SCK, CSn and SD0-3 in 31:26 (SD2
    /// and SD3 pulled up, SD0 and SD1 down while the flash is not selected).
    pub fn hi_levels(&self, sio: &Sio) -> u32 {
        let gpio = (self.levels(sio) >> 32) as u32 & 0xFFFF;
        let ss = u32::from(self.ss_level()) << 27;
        gpio | ss | (0b1100 << 28)
    }

    /// Takes in the PIOs' pin changes, in time order, and the SIO's outputs at
    /// `now`: the edges they make, and the events of the watched pins.
    pub fn outputs_changed(&mut self, now: u64, sio: &Sio, pio: &mut [Pio; 3]) {
        let mut changes: Vec<(u64, usize, u64, u64)> = Vec::new();
        for (i, p) in pio.iter_mut().enumerate() {
            let base = p.gpiobase();
            changes.extend(
                p.take_pin_changes()
                    .into_iter()
                    .map(|(t, o, e)| (t, i, u64::from(o) << base, u64::from(e) << base)),
            );
        }
        changes.sort_by_key(|c| c.0);
        for (t, i, out, oe) in changes {
            self.pio_pins[i] = (out, oe);
            self.look(t, sio);
        }
        for (i, p) in pio.iter().enumerate() {
            let (out, oe) = p.pins();
            let base = p.gpiobase();
            self.pio_pins[i] = (u64::from(out) << base, u64::from(oe) << base);
        }
        self.look(now, sio);
    }

    /// The levels the PIO with GPIOBASE `base` sees on its 32 inputs.
    pub fn pio_inputs(&self, sio: &Sio, base: u32) -> u32 {
        (self.levels(sio) >> base) as u32
    }

    /// Latches the edges since the last look, and notes the watched pins'
    /// changes.
    fn look(&mut self, now: u64, sio: &Sio) {
        let levels = self.pin_levels(sio);
        let changed = levels ^ self.last;
        if changed == 0 {
            return;
        }
        for pin in 0..self.pins {
            let bit = 1u64 << pin;
            if changed & bit == 0 {
                continue;
            }
            let edge = if levels & bit != 0 { 8 } else { 4 };
            self.edges[pin / 8] |= edge << (4 * (pin % 8));
        }
        if changed & self.watch != 0 {
            self.events.push((now, levels));
        }
        self.last = levels;
    }

    /// INTR of bank 0, register `n` (pins 8n to 8n + 7): live levels and
    /// latched edges.
    fn intr(&self, n: usize) -> u32 {
        let mut value = self.edges[n];
        for k in 0..8 {
            let pin = n * 8 + k;
            if pin >= self.pins {
                break;
            }
            let level = self.last & (1 << pin) != 0;
            value |= (if level { 2 } else { 1 }) << (4 * k);
        }
        value
    }

    fn proc0_ints(&self, n: usize) -> u32 {
        (self.intr(n) & self.proc0_inte[n]) | self.proc0_intf[n]
    }

    /// IO_IRQ_BANK0 for core 0.
    pub fn irq_bank0(&self) -> bool {
        (0..6).any(|n| self.proc0_ints(n) != 0)
    }

    /// IRQSUMMARY_PROC0_SECURE for pins 32 × `half` to 32 × `half` + 31.
    fn irq_summary(&self, half: usize) -> u32 {
        (0..32).fold(0, |acc, k| {
            let pin = half * 32 + k;
            let pending = pin < MAX_PINS && self.proc0_ints(pin / 8) >> (4 * (pin % 8)) & 0xF != 0;
            acc | (u32::from(pending) << k)
        })
    }

    pub fn peek(&self, base: u32, offset: u32) -> u32 {
        match base {
            IO_BANK0 => match offset {
                0x000..=0x17C if offset % 8 == 4 => self.ctrl[offset as usize / 8],
                0x000..=0x17C => 0,
                0x200 | 0x204 => self.irq_summary((offset - 0x200) as usize / 4),
                0x208..=0x22C => 0,
                0x230..=0x244 => self.intr((offset - 0x230) as usize / 4),
                0x248..=0x25C => self.proc0_inte[(offset - 0x248) as usize / 4],
                0x260..=0x274 => self.proc0_intf[(offset - 0x260) as usize / 4],
                0x278..=0x28C => self.proc0_ints((offset - 0x278) as usize / 4),
                // PROC1 and DORMANT_WAKE: INTE, INTF kept, INTS computed
                0x290..=0x31C => {
                    let (block, reg) = ((offset - 0x290) / 0x48, (offset - 0x290) % 0x48 / 4);
                    let at = |r: u32| self.other[(block * 12 + r) as usize];
                    match reg {
                        0..=11 => at(reg),
                        r => {
                            let n = r - 12;
                            let intr = self.intr(n as usize);
                            (intr & at(n)) | at(n + 6)
                        }
                    }
                }
                _ => 0,
            },
            IO_QSPI => match offset {
                0x00..=0x3C if offset % 8 == 4 => self.qspi_ctrl[offset as usize / 8],
                // STATUS of SS: its level from the pad (INFROMPAD) and to the
                // peripherals (INTOPERI)
                0x18 => {
                    let level = u32::from(self.ss_level());
                    (level << 17) | (level << 19)
                }
                0x00..=0x3C => 0,
                0x200..=0x23C => self.qspi_regs[((offset - 0x200) / 4) as usize],
                _ => 0,
            },
            PADS_BANK0 => self.pads.get(offset as usize / 4).copied().unwrap_or(0),
            _ => self
                .pads_qspi
                .get(offset as usize / 4)
                .copied()
                .unwrap_or(0),
        }
    }

    pub fn read(&mut self, base: u32, offset: u32, sio: &Sio) -> u32 {
        if base == IO_BANK0 && offset < 0x180 && offset.is_multiple_of(8) {
            let pin = offset as usize / 8;
            if pin >= self.pins {
                return 0;
            }
            let (out, oe) = self.drive(pin, sio);
            let level = self.level(pin, sio);
            let input = over(level, self.ctrl[pin] >> INOVER);
            return (u32::from(out) << 9) | (u32::from(oe) << 13) | (u32::from(input) << 17);
        }
        self.peek(base, offset)
    }

    pub fn write(&mut self, base: u32, offset: u32, value: u32, now: u64, sio: &Sio) {
        match base {
            IO_BANK0 => match offset {
                0x000..=0x17C if offset % 8 == 4 => self.ctrl[offset as usize / 8] = value,
                // INTR: write 1 to clear an edge
                0x230..=0x244 => self.edges[(offset - 0x230) as usize / 4] &= !value,
                0x248..=0x25C => self.proc0_inte[(offset - 0x248) as usize / 4] = value,
                0x260..=0x274 => self.proc0_intf[(offset - 0x260) as usize / 4] = value,
                0x290..=0x31C => {
                    let (block, reg) = ((offset - 0x290) / 0x48, (offset - 0x290) % 0x48 / 4);
                    if reg < 12 {
                        self.other[(block * 12 + reg) as usize] = value;
                    }
                }
                _ => {}
            },
            IO_QSPI => match offset {
                0x00..=0x3C if offset % 8 == 4 => self.qspi_ctrl[offset as usize / 8] = value,
                0x200..=0x23C => self.qspi_regs[((offset - 0x200) / 4) as usize] = value,
                _ => {}
            },
            PADS_BANK0 => {
                let i = offset as usize / 4;
                if (1..=MAX_PINS).contains(&i) {
                    let pin = i - 1;
                    // ISO set: the latches take what the pad presents
                    if self.pads[i] & PAD_ISO == 0 && value & PAD_ISO != 0 {
                        self.latched[pin] = self.pad_state(pin, sio);
                    }
                }
                if let Some(pad) = self.pads.get_mut(i) {
                    *pad = value & 0x1FF;
                }
            }
            _ => {
                if let Some(pad) = self.pads_qspi.get_mut(offset as usize / 4) {
                    *pad = value & 0x1FF;
                }
            }
        }
        self.look(now, sio);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// GPIO40 as an SIO output, high.
    fn gpio40_high(io: &mut Io, sio: &mut Sio) {
        sio.write(0x03C, 1 << 8);
        sio.write(0x01C, 1 << 8);
        io.write(IO_BANK0, 40 * 8 + 4, F_SIO, 0, sio);
    }

    #[test]
    fn a_pin_reaches_its_pad_once_isolation_is_removed() {
        let (mut io, mut sio) = (Io::new(48), Sio::default());
        gpio40_high(&mut io, &mut sio);
        // isolated: the pad holds its power-on state, pulled down
        assert_eq!(io.pin_levels(&sio) >> 40 & 1, 0);
        io.write(PADS_BANK0, 41 * 4, 0x56, 0, &sio);
        assert_eq!(io.pin_levels(&sio) >> 40 & 1, 1);
        assert_eq!(io.hi_levels(&sio) & (1 << 8), 1 << 8, "GPIO_HI_IN");
        // isolated again: the latches keep it driven high while the SIO lets go
        io.write(PADS_BANK0, 41 * 4, 0x156, 0, &sio);
        sio.write(0x024, 1 << 8);
        assert_eq!(io.pin_levels(&sio) >> 40 & 1, 1);
        // an RP2350A has no GPIO40
        let (mut io, mut sio) = (Io::new(30), Sio::default());
        gpio40_high(&mut io, &mut sio);
        io.write(PADS_BANK0, 41 * 4, 0x56, 0, &sio);
        assert_eq!(io.pin_levels(&sio), 0);
    }

    #[test]
    fn an_edge_on_an_input_raises_io_irq_bank0() {
        let (mut io, sio) = (Io::new(48), Sio::default());
        io.write(PADS_BANK0, 34 * 4, 0x56, 0, &sio);
        // GPIO33, edge high: PROC0_INTE4 bit 4 × 1 + 3
        io.write(IO_BANK0, 0x248 + 4 * 4, 8 << 4, 0, &sio);
        assert!(!io.irq_bank0());
        io.set_input(33, Some(true));
        io.outputs_changed(1, &sio, &mut Default::default());
        assert!(io.irq_bank0());
        assert_eq!(io.peek(IO_BANK0, 0x204), 1 << 1, "IRQSUMMARY");
        io.write(IO_BANK0, 0x230 + 4 * 4, 8 << 4, 2, &sio);
        assert!(!io.irq_bank0());
    }
}
