//! Register access over I2C, with the page bits folded into the address byte.

use embedded_hal_async::i2c::I2c;

use crate::registers::{Reg, animation::BLOCK_LEN};

/// The longest run of registers the driver ever writes: one animation block.
const MAX_BURST: usize = BLOCK_LEN;

/// The 7-bit I2C address that reaches register `reg` on the chip with five-bit address
/// `chip`: register bits 9:8 ride in the two low bits.
pub(crate) const fn address(chip: u8, reg: u16) -> u8 {
    chip << 2 | (reg >> 8) as u8
}

/// How many registers from `reg` onwards share its page.
///
/// What auto-increment does at a page boundary is undocumented, and the page lives in the
/// address byte, so every transfer stops there and the next starts on the next address.
/// Only the LED_A0 and LED_D1 animation blocks straddle one.
const fn room_in_page(reg: u16) -> usize {
    0x100 - (reg & 0xFF) as usize
}

pub(crate) struct Bus<I2C> {
    i2c: I2C,
    chip: u8,
}

impl<I2C> Bus<I2C> {
    pub(crate) fn new(i2c: I2C, chip: u8) -> Self {
        Self { i2c, chip }
    }

    pub(crate) fn release(self) -> I2C {
        self.i2c
    }
}

impl<I2C: I2c> Bus<I2C> {
    /// Writes `data` to consecutive registers from `reg`. At most one animation block.
    pub(crate) async fn write(&mut self, reg: Reg, data: &[u8]) -> Result<(), I2C::Error> {
        assert!(data.len() <= MAX_BURST);
        let mut frame = [0u8; 1 + MAX_BURST];
        let (mut reg, mut data) = (reg.addr(), data);
        while !data.is_empty() {
            let n = data.len().min(room_in_page(reg));
            frame[0] = reg as u8;
            frame[1..=n].copy_from_slice(&data[..n]);
            self.i2c.write(address(self.chip, reg), &frame[..=n]).await?;
            reg += n as u16;
            data = &data[n..];
        }
        Ok(())
    }

    pub(crate) async fn write_byte(&mut self, reg: Reg, value: u8) -> Result<(), I2C::Error> {
        self.write(reg, &[value]).await
    }

    /// Reads consecutive registers from `reg` into `buf`.
    pub(crate) async fn read(&mut self, reg: Reg, buf: &mut [u8]) -> Result<(), I2C::Error> {
        let (mut reg, mut buf) = (reg.addr(), buf);
        while !buf.is_empty() {
            let n = buf.len().min(room_in_page(reg));
            let (chunk, rest) = buf.split_at_mut(n);
            self.i2c.write_read(address(self.chip, reg), &[reg as u8], chunk).await?;
            reg += n as u16;
            buf = rest;
        }
        Ok(())
    }

    pub(crate) async fn read_byte(&mut self, reg: Reg) -> Result<u8, I2C::Error> {
        let mut b = [0];
        self.read(reg, &mut b).await?;
        Ok(b[0])
    }
}
