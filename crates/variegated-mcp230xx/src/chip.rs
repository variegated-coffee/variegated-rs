//! Which chip the driver is talking to, and where that chip keeps each register.

use crate::registers::{Port, RegisterKind};

mod sealed {
    pub trait Sealed {}
}

/// A chip in the family. Sealed: the address mapping is a fact about the silicon, not
/// something a caller can usefully supply.
pub trait Chip: sealed::Sealed {
    /// Number of 8-bit ports.
    const PORTS: u8;

    /// The address of `kind` for `port`, or `None` if this chip has no such port.
    fn addr(kind: RegisterKind, port: Port) -> Option<u8>;
}

/// The 16-bit MCP23017, addressed in `IOCON.BANK = 0` mapping (the reset default, and the
/// only one this driver configures), where each register's two port copies are adjacent.
pub struct Mcp23017;

/// The 8-bit MCP23008: port A only, registers packed from 0x00.
pub struct Mcp23008;

impl sealed::Sealed for Mcp23017 {}
impl sealed::Sealed for Mcp23008 {}

impl Chip for Mcp23017 {
    const PORTS: u8 = 2;

    fn addr(kind: RegisterKind, port: Port) -> Option<u8> {
        Some(kind as u8 * 2 + port as u8)
    }
}

impl Chip for Mcp23008 {
    const PORTS: u8 = 1;

    fn addr(kind: RegisterKind, port: Port) -> Option<u8> {
        match port {
            Port::A => Some(kind as u8),
            Port::B => None,
        }
    }
}
