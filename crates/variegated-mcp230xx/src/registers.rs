//! MCP23017 and MCP23008 register definitions and constants

/// One register of one port, independent of chip.
///
/// Both chips have the same eleven registers per port, with the same bits meaning the same
/// things; only where they sit differs. The discriminant is the register's index, which is
/// its MCP23008 address outright and half its MCP23017 address in the `IOCON.BANK = 0`
/// mapping, where the two ports' copies are interleaved. [`crate::chip::Chip::addr`] turns
/// this and a [`Port`] into an address.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum RegisterKind {
    /// Data direction register (1 = input, 0 = output)
    IoDir = 0x00,
    /// Input polarity register (1 = inverted, 0 = same)
    IPol = 0x01,
    /// Interrupt-on-change enable register
    GpIntEn = 0x02,
    /// Default compare register for interrupt-on-change
    DefVal = 0x03,
    /// Interrupt control register (1 = compare to DEFVAL, 0 = compare to previous)
    IntCon = 0x04,
    /// Configuration register, shared by both ports; see [`iocon`]
    IoCon = 0x05,
    /// Pull-up enable register (1 = enabled, 0 = disabled)
    GpPu = 0x06,
    /// Interrupt flag register (read-only)
    Intf = 0x07,
    /// Interrupt capture register (read-only)
    IntCap = 0x08,
    /// GPIO register
    Gpio = 0x09,
    /// Output latch register
    OLat = 0x0A,
}

/// The MCP23017's register addresses, as its datasheet lists them.
///
/// The driver addresses registers through [`RegisterKind`] instead, so that one code path
/// serves both chips; this is the map that path is tested against.
#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Register {
    /// Port A data direction register (1 = input, 0 = output)
    IoDirA = 0x00,
    /// Port B data direction register (1 = input, 0 = output)
    IoDirB = 0x01,
    /// Port A input polarity register (1 = inverted, 0 = same)
    IPolA = 0x02,
    /// Port B input polarity register (1 = inverted, 0 = same)
    IPolB = 0x03,
    /// Port A interrupt-on-change enable register
    GpIntEnA = 0x04,
    /// Port B interrupt-on-change enable register
    GpIntEnB = 0x05,
    /// Port A default compare register for interrupt-on-change
    DefValA = 0x06,
    /// Port B default compare register for interrupt-on-change
    DefValB = 0x07,
    /// Port A interrupt control register (1 = compare to DEFVAL, 0 = compare to previous)
    IntConA = 0x08,
    /// Port B interrupt control register (1 = compare to DEFVAL, 0 = compare to previous)
    IntConB = 0x09,
    /// Configuration register
    IoCon = 0x0A,
    /// Configuration register (mirror of 0x0A)
    IoConMirror = 0x0B,
    /// Port A pull-up enable register (1 = enabled, 0 = disabled)
    GpPuA = 0x0C,
    /// Port B pull-up enable register (1 = enabled, 0 = disabled)
    GpPuB = 0x0D,
    /// Port A interrupt flag register (read-only)
    IntfA = 0x0E,
    /// Port B interrupt flag register (read-only)
    IntfB = 0x0F,
    /// Port A interrupt capture register (read-only)
    IntCapA = 0x10,
    /// Port B interrupt capture register (read-only)
    IntCapB = 0x11,
    /// Port A GPIO register
    GpioA = 0x12,
    /// Port B GPIO register
    GpioB = 0x13,
    /// Port A output latch register
    OLatA = 0x14,
    /// Port B output latch register
    OLatB = 0x15,
}

impl Register {
    /// The register's address in IOCON.BANK = 0 mapping, which is the chip's reset default
    /// and the only one this driver configures.
    pub const fn addr(&self) -> u8 {
        *self as u8
    }
}

/// IOCON register bits
pub mod iocon {
    /// Interrupt polarity bit (1 = active-high, 0 = active-low)
    pub const INTPOL: u8 = 1 << 1;
    /// Interrupt output configuration (1 = open-drain, 0 = active driver)
    pub const ODR: u8 = 1 << 2;
    /// Hardware address enable bit (1 = enable, 0 = disable)
    pub const HAEN: u8 = 1 << 3;
    /// Slew rate control bit for SDA output (1 = disabled, 0 = enabled)
    pub const DISSLW: u8 = 1 << 4;
    /// Sequential operation mode bit (1 = sequential disabled, 0 = enabled)
    pub const SEQOP: u8 = 1 << 5;
    /// Interrupt mirror bit (1 = INT pins are connected, 0 = separate).
    /// MCP23017 only; unimplemented on the MCP23008, which has one INT pin.
    pub const MIRROR: u8 = 1 << 6;
    /// Bank bit (1 = separate banks, 0 = sequential registers).
    /// MCP23017 only; unimplemented on the MCP23008, which has one port.
    pub const BANK: u8 = 1 << 7;
}

/// Port enumeration
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Port {
    /// Port A (pins 0-7)
    A,
    /// Port B (pins 8-15). MCP23017 only.
    B,
}

/// Pin configuration for interrupt behavior
#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum InterruptMode {
    /// No interrupt
    Disabled,
    /// Interrupt on change from previous value
    OnChange,
    /// Interrupt when pin differs from default value
    OnDefault(bool),
}

/// Default I2C address (when A0=A1=A2=0). The same on both chips.
pub const DEFAULT_ADDRESS: u8 = 0x20;
