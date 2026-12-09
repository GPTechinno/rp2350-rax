//! The OTP's read aliases (datasheet 13.1): 4096 rows of 16 bits of data,
//! each stored with 6 bits of modified Hamming ECC (13.6.2).
//!
//! - 0x4013_0000 (and its guarded alias 0x4013_8000): a 32-bit read gives
//!   two neighbouring rows, the even one in the low half, ECC-corrected.
//! - 0x4013_4000 (and 0x4013_C000): a 32-bit read gives one row's 24 raw
//!   bits, the data with its ECC in bits 21:16.
//!
//! Rows 0 to 3 hold the chip's 64-bit random ID, the lowest row its lowest
//! 16 bits; the other rows are unprogrammed (zero). No row is protected.
//! The programming interface (the SBPI bridge, the otp_access ROM function)
//! is not modelled.

pub const ROWS: usize = 4096;

/// The parity masks of the modified Hamming code: five Hamming bits, then
/// the even parity of the data and those bits.
const ECC_PARITY: [u32; 6] = [
    0b00_0000_1010_1101_0101_1011,
    0b00_0000_0011_0110_0110_1101,
    0b00_0000_1100_0111_1000_1110,
    0b00_0000_0000_0111_1111_0000,
    0b00_0000_1111_1000_0000_0000,
    0b01_1111_1111_1111_1111_1111,
];

/// `data` with its six ECC bits in 21:16.
pub fn with_ecc(data: u16) -> u32 {
    let mut p = u32::from(data);
    for (i, mask) in ECC_PARITY.iter().enumerate() {
        p |= ((p & mask).count_ones() & 1) << (16 + i);
    }
    p
}

#[derive(Debug, Clone)]
pub struct Otp {
    rows: Vec<u16>,
}

impl Otp {
    pub fn new(chip_id: u64) -> Self {
        let mut rows = vec![0; ROWS];
        for (k, row) in rows.iter_mut().take(4).enumerate() {
            *row = (chip_id >> (16 * k)) as u16;
        }
        Self { rows }
    }

    /// Programs row `row` with `data` (the board's or a test's provisioning).
    pub fn set_row(&mut self, row: usize, data: u16) {
        if let Some(r) = self.rows.get_mut(row) {
            *r = data;
        }
    }

    pub fn row(&self, row: usize) -> u16 {
        self.rows.get(row).copied().unwrap_or(0)
    }

    /// A read at `offset` from 0x4013_0000; `None` beyond the populated
    /// rows.
    pub fn read(&self, offset: u32) -> Option<u32> {
        let raw = offset & 0x4000 != 0;
        let word = (offset & 0x3FFF) as usize / 4;
        if raw {
            (word < ROWS).then(|| with_ecc(self.row(word)))
        } else {
            (word < ROWS / 2)
                .then(|| u32::from(self.row(2 * word)) | (u32::from(self.row(2 * word + 1)) << 16))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rows_read_in_pairs_through_ecc_and_one_by_one_raw() {
        let otp = Otp::new(0x0123_4567_89AB_CDEF);
        assert_eq!(otp.read(0x0000), Some(0x89AB_CDEF));
        assert_eq!(otp.read(0x0004), Some(0x0123_4567));
        assert_eq!(otp.read(0x4000).map(|r| r & 0xFFFF), Some(0xCDEF));
        assert_eq!(otp.read(0x400C).map(|r| r & 0xFFFF), Some(0x0123));
        // an unprogrammed row is zero with its ECC
        assert_eq!(otp.read(0x4010), Some(0));
        assert_eq!(otp.read(0x2000), None);
    }

    #[test]
    fn the_ecc_tells_apart_every_single_data_bit_error() {
        // a single-error-correcting code: each flipped data bit changes the
        // ECC bits in its own way
        for data in [0x0000u16, 0x1234, 0xFFFF] {
            let good = with_ecc(data) >> 16;
            let mut differences = std::collections::HashSet::new();
            for bit in 0..16 {
                let difference = good ^ (with_ecc(data ^ (1 << bit)) >> 16);
                assert_ne!(difference, 0, "{data:#x} bit {bit}");
                assert!(differences.insert(difference), "{data:#x} bit {bit}");
            }
        }
    }
}
