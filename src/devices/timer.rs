//! TIMER0 and TIMER1 (datasheet 12.8): a 64-bit count of the ticks of their
//! tick generator (1 µs once the ticks are set up), or of clk_sys cycles
//! with SOURCE.CLK_SYS; four alarms on its low 32 bits.
//!
//! An armed alarm fires when the count reaches its value: it disarms and
//! raises its interrupt (TIMERn_IRQ_m). Reading TIMELR latches the high half
//! for TIMEHR; writing TIMELW then TIMEHW sets the count. LOCKED, once set,
//! makes the other registers ignore writes.

#[derive(Debug, Clone)]
pub struct Timer {
    time: u64,
    /// When `time` was last brought up to date, and the picoseconds of the
    /// count under way then.
    synced: u64,
    partial: u64,
    latched_high: u32,
    written_low: u32,
    alarm: [u32; 4],
    armed: u32,
    intr: u32,
    inte: u32,
    intf: u32,
    pause: bool,
    dbgpause: u32,
    locked: bool,
    /// SOURCE.CLK_SYS.
    clk_sys: bool,
}

impl Default for Timer {
    fn default() -> Self {
        Self {
            time: 0,
            synced: 0,
            partial: 0,
            latched_high: 0,
            written_low: 0,
            alarm: [0; 4],
            armed: 0,
            intr: 0,
            inte: 0,
            intf: 0,
            pause: false,
            dbgpause: 0x6,
            locked: false,
            clk_sys: false,
        }
    }
}

/// What the count advances on, picoseconds per count: the tick generator's
/// period and clk_sys's.
#[derive(Debug, Clone, Copy)]
pub struct Source {
    pub tick: Option<u64>,
    pub sys: u64,
}

impl Timer {
    fn period(&self, source: Source) -> Option<u64> {
        if self.pause {
            return None;
        }
        if self.clk_sys {
            Some(source.sys).filter(|&p| p > 0)
        } else {
            source.tick
        }
    }

    /// Brings the count up to `now`, firing the alarms it passes.
    pub fn sync(&mut self, now: u64, source: Source) {
        let elapsed = now.saturating_sub(self.synced) + self.partial;
        self.synced = now;
        let Some(period) = self.period(source) else {
            self.partial = 0;
            return;
        };
        let ticks = elapsed / period;
        self.partial = elapsed % period;
        if ticks == 0 {
            return;
        }
        let old = self.time as u32;
        for n in 0..4 {
            let bit = 1 << n;
            if self.armed & bit == 0 {
                continue;
            }
            // the alarm is in (old, old + ticks]
            let ahead = u64::from(self.alarm[n].wrapping_sub(old).wrapping_sub(1)) + 1;
            if ahead <= ticks {
                self.armed &= !bit;
                self.intr |= bit;
            }
        }
        self.time += ticks;
    }

    pub fn peek(&self, offset: u32) -> u32 {
        match offset {
            0x08 => self.latched_high,
            0x0C | 0x28 => self.time as u32,
            0x24 => (self.time >> 32) as u32,
            0x10..=0x1C => self.alarm[(offset - 0x10) as usize / 4],
            0x20 => self.armed,
            0x2C => self.dbgpause,
            0x30 => u32::from(self.pause),
            0x34 => u32::from(self.locked),
            0x38 => u32::from(self.clk_sys),
            0x3C => self.intr,
            0x40 => self.inte,
            0x44 => self.intf,
            0x48 => (self.intr | self.intf) & self.inte,
            _ => 0,
        }
    }

    pub fn read(&mut self, offset: u32, now: u64, source: Source) -> u32 {
        self.sync(now, source);
        if offset == 0x0C {
            self.latched_high = (self.time >> 32) as u32;
        }
        self.peek(offset)
    }

    pub fn write(&mut self, offset: u32, value: u32, now: u64, source: Source) {
        self.sync(now, source);
        if self.locked {
            return;
        }
        match offset {
            0x00 => self.time = (u64::from(value) << 32) | u64::from(self.written_low),
            0x04 => self.written_low = value,
            0x10..=0x1C => {
                let n = (offset - 0x10) as usize / 4;
                self.alarm[n] = value;
                self.armed |= 1 << n;
            }
            0x20 => self.armed &= !(value & 0xF),
            0x2C => self.dbgpause = value & 6,
            0x30 => self.pause = value & 1 != 0,
            0x34 => self.locked = value & 1 != 0,
            0x38 => {
                self.clk_sys = value & 1 != 0;
                self.partial = 0;
            }
            0x3C => self.intr &= !(value & 0xF),
            0x40 => self.inte = value & 0xF,
            0x44 => self.intf = value & 0xF,
            _ => {}
        }
    }

    /// Advances to `now`; the time of the next alarm.
    pub fn update(&mut self, now: u64, source: Source) -> Option<u64> {
        self.sync(now, source);
        let period = self.period(source)?;
        let low = self.time as u32;
        (0..4)
            .filter(|n| self.armed & (1 << n) != 0)
            .map(|n| {
                let ahead = u64::from(self.alarm[n].wrapping_sub(low).wrapping_sub(1)) + 1;
                now + ahead * period - self.partial
            })
            .min()
    }

    /// The four interrupt lines, as bits 0 to 3.
    pub fn irq_lines(&self) -> u32 {
        (self.intr | self.intf) & self.inte
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const US: u64 = 1_000_000;

    #[test]
    fn an_alarm_fires_at_its_count_and_locked_ignores_writes() {
        let source = Source {
            tick: Some(US),
            sys: 6_667,
        };
        let mut t = Timer::default();
        t.write(0x10, 250, 0, source);
        t.write(0x40, 1, 0, source);
        assert_eq!(t.update(0, source), Some(250 * US));
        t.sync(249 * US, source);
        assert_eq!(t.irq_lines(), 0);
        t.sync(250 * US, source);
        assert_eq!((t.irq_lines(), t.peek(0x20)), (1, 0));
        assert_eq!(t.read(0x0C, 250 * US, source), 250);
        // locked: the count cannot be set
        t.write(0x34, 1, 250 * US, source);
        t.write(0x04, 0, 250 * US, source);
        t.write(0x00, 0, 250 * US, source);
        assert_eq!(t.read(0x28, 300 * US, source), 300);
        // without its tick the count stands still
        let stopped = Source {
            tick: None,
            ..source
        };
        assert_eq!(t.read(0x28, 900 * US, stopped), 300);
    }
}
