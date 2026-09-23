//! # MCP23017 / MCP23008 GPIO Expander Driver
//!
//! Async and blocking driver for the MCP23017 16-bit and MCP23008 8-bit I2C GPIO expanders.
//!
//! The MCP23017 provides 16 GPIO pins arranged as two 8-bit ports (A and B); the MCP23008
//! is the same design with port A only. Both have individual pin configuration for
//! direction, pull-ups, and interrupts, and speak the same I2C protocol; they differ only in
//! where each register sits, which [`chip::Chip`] captures. Pick the chip with the
//! [`Mcp23017`] or [`Mcp23008`] alias. Port B's whole-port methods exist only on the
//! former; asking an MCP23008 for pin 8 or above is [`Error::InvalidPin`], and for port B
//! anywhere else is [`Error::InvalidPort`].
//!
//! ## Features
//! - 16 or 8 GPIO pins (2 or 1 x 8-bit ports)
//! - Individual pin direction control
//! - Configurable pull-up resistors
//! - Interrupt-on-change capability
//! - Both blocking and async pin implementations
//! - Feature-gated async digital pin traits (requires `async-digital-pins` feature)
//!
//! ## Example
//! ```no_run
//! use variegated_mcp230xx::{Error, Mcp23008, Mcp230xxConfig, Mcp230xxExt};
//! use embassy_sync::mutex::Mutex;
//! use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
//! use embedded_hal_async::{delay::DelayNs, i2c::I2c};
//!
//! # async fn example<I: I2c, D: DelayNs>(i2c: I, delay: D) -> Result<(), Error<I::Error>> {
//! // Configure the driver
//! let config = Mcp230xxConfig {
//!     address: 0x20, // Default address
//!     ..Default::default()
//! };
//!
//! let driver = Mcp23008::new(i2c, delay, config);
//! let shared_driver = Mutex::<CriticalSectionRawMutex, _>::new(driver);
//!
//! // Initialize the device
//! {
//!     let mut driver = shared_driver.lock().await;
//!     driver.init().await?;
//! }
//!
//! // Create pin instances
//! let pin0 = shared_driver.pin(0);
//! let pin1 = shared_driver.pin(1);
//!
//! // Configure pins and use them...
//! # Ok(())
//! # }
//! ```
//!
//! ## Feature Gates
//!
//! - `async-digital-pins`: Enables async `InputPin` and `OutputPin` trait implementations.
//!   These traits are only available in embedded_hal_async master branch. The `Wait` trait
//!   is always available as it's in embedded_hal_async 1.0.0.
//!
//! ```toml
//! [dependencies]
//! variegated-mcp230xx = { version = "0.1", features = ["async-digital-pins"] }
//! ```

#![cfg_attr(not(test), no_std)]
#![warn(missing_docs)]

use core::fmt;
use core::marker::PhantomData;
use embedded_hal::digital::{InputPin as BlockingInputPin, OutputPin as BlockingOutputPin};
#[cfg(not(feature = "async-digital-pins"))]
use embedded_hal_async::delay::DelayNs;
#[cfg(not(feature = "async-digital-pins"))]
use embedded_hal_async::i2c::I2c as AsyncI2c;

#[cfg(feature = "async-digital-pins")]
use embedded_hal_async_git::delay::DelayNs;
#[cfg(feature = "async-digital-pins")]
use embedded_hal_async_git::i2c::I2c as AsyncI2c;
use embassy_sync::blocking_mutex::raw::RawMutex;
use embassy_sync::mutex::Mutex;

// `pub`, for the reason `variegated-tlc59108` gives and `variegated-ads124s08` already
// followed: a general MCP230xx driver should hand out the register map. IOCON's HAEN,
// DISSLW and BANK bits have no method here and are still part of the chip.
pub mod registers;
use registers::*;

pub mod chip;
use chip::Chip;

// Re-export types that users may need
pub use registers::{Port, InterruptMode};

/// Errors that can occur when communicating with the chip
#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error<E> {
    /// I2C communication error
    I2c(E),
    /// Invalid pin number (must be 0-15 on the MCP23017, 0-7 on the MCP23008)
    InvalidPin,
    /// The chip has no such port (port B on the MCP23008)
    InvalidPort,
    /// Device initialization failed
    InitializationFailed,
}

impl<E: fmt::Debug> fmt::Display for Error<E> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::I2c(e) => write!(f, "I2C error: {:?}", e),
            Error::InvalidPin => write!(f, "Invalid pin number"),
            Error::InvalidPort => write!(f, "Invalid port"),
            Error::InitializationFailed => write!(f, "Device initialization failed"),
        }
    }
}

// Note: embedded_hal_async::digital::Error trait doesn't exist in stable 1.0.0

#[cfg(feature = "async-digital-pins")]
impl<E> embedded_hal_async_git::digital::Error for Error<E>
where
    E: fmt::Debug,
{
    fn kind(&self) -> embedded_hal_async_git::digital::ErrorKind {
        embedded_hal_async_git::digital::ErrorKind::Other
    }
}

impl<E> embedded_hal::digital::Error for Error<E>
where
    E: fmt::Debug,
{
    fn kind(&self) -> embedded_hal::digital::ErrorKind {
        embedded_hal::digital::ErrorKind::Other
    }
}

/// Pin direction configuration
#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PinDirection {
    /// Pin configured as output
    Output,
    /// Pin configured as input
    Input,
}

/// Configuration for the driver
#[derive(Debug, Clone)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Mcp230xxConfig {
    /// I2C address (0x20-0x27 based on A0-A2 pins)
    pub address: u8,
    /// Enable sequential register operation
    pub sequential_operation: bool,
    /// Enable interrupt mirroring (both INT pins reflect OR of interrupts).
    ///
    /// No effect on the MCP23008, whose IOCON has no MIRROR bit: it has one port and one INT
    /// pin, so its pin already reflects every interrupt it has.
    pub mirror_interrupts: bool,
    /// Interrupt polarity (true = active high, false = active low)
    pub interrupt_active_high: bool,
    /// Use open-drain output for interrupt pins
    pub interrupt_open_drain: bool,
}

impl Default for Mcp230xxConfig {
    fn default() -> Self {
        Self {
            address: DEFAULT_ADDRESS,
            sequential_operation: true,
            mirror_interrupts: false,
            interrupt_active_high: false,
            interrupt_open_drain: false,
        }
    }
}

/// MCP23017 / MCP23008 GPIO expander driver. Name it through [`Mcp23017`] or [`Mcp23008`].
pub struct Mcp230xx<I2C, D, C: Chip> {
    i2c: I2C,
    delay: D,
    config: Mcp230xxConfig,
    /// Cached register values to optimize I2C operations, indexed by port. An MCP23008
    /// never touches index 1.
    iodir_cache: [u8; 2],    // IODIRA, IODIRB
    gpio_cache: [u8; 2],     // GPIOA, GPIOB
    gppu_cache: [u8; 2],     // GPPUA, GPPUB
    cache_valid: bool,
    chip: PhantomData<C>,
}

/// Driver for the 16-bit MCP23017.
pub type Mcp23017<I2C, D> = Mcp230xx<I2C, D, chip::Mcp23017>;

/// Driver for the 8-bit MCP23008.
pub type Mcp23008<I2C, D> = Mcp230xx<I2C, D, chip::Mcp23008>;

impl<I2C, D, C> Mcp230xx<I2C, D, C>
where
    I2C: AsyncI2c,
    D: DelayNs,
    C: Chip,
{
    /// Create a new driver with the given configuration
    pub fn new(i2c: I2C, delay: D, config: Mcp230xxConfig) -> Self {
        Self {
            i2c,
            delay,
            config,
            iodir_cache: [0xFF; 2], // Default: all inputs
            gpio_cache: [0x00; 2],  // Default: all low
            gppu_cache: [0x00; 2],  // Default: no pull-ups
            cache_valid: false,
            chip: PhantomData,
        }
    }

    /// Initialize the chip
    pub async fn init(&mut self) -> Result<(), Error<I2C::Error>> {
        // Configure IOCON register
        let mut iocon = 0u8;

        if !self.config.sequential_operation {
            iocon |= iocon::SEQOP;
        }
        if self.config.mirror_interrupts && C::PORTS == 2 {
            iocon |= iocon::MIRROR;
        }
        if self.config.interrupt_active_high {
            iocon |= iocon::INTPOL;
        }
        if self.config.interrupt_open_drain {
            iocon |= iocon::ODR;
        }

        self.write_register(RegisterKind::IoCon, Port::A, iocon).await?;

        // Initialize all pins as inputs with no pull-ups
        for port in Self::ports() {
            self.write_register(RegisterKind::IoDir, port, 0xFF).await?;
        }
        for port in Self::ports() {
            self.write_register(RegisterKind::GpPu, port, 0x00).await?;
        }

        // Clear all interrupt enables
        for port in Self::ports() {
            self.write_register(RegisterKind::GpIntEn, port, 0x00).await?;
        }

        // Read current GPIO states to initialize cache
        for port in Self::ports() {
            self.gpio_cache[port as usize] = self.read_register(RegisterKind::Gpio, port).await?;
        }
        self.iodir_cache = [0xFF; 2];
        self.gppu_cache = [0x00; 2];
        self.cache_valid = true;

        Ok(())
    }

    /// Configure a pin's direction
    pub async fn set_pin_direction(&mut self, pin: u8, direction: PinDirection) -> Result<(), Error<I2C::Error>> {
        let (port, bit) = Self::pin_to_port_bit(pin)?;

        let mut iodir = if self.cache_valid {
            self.iodir_cache[port as usize]
        } else {
            self.read_register(RegisterKind::IoDir, port).await?
        };

        match direction {
            PinDirection::Input => iodir |= 1 << bit,
            PinDirection::Output => iodir &= !(1 << bit),
        }

        self.write_register(RegisterKind::IoDir, port, iodir).await?;
        self.iodir_cache[port as usize] = iodir;
        self.cache_valid = true;

        Ok(())
    }

    /// Enable or disable pull-up for a pin
    pub async fn set_pin_pullup(&mut self, pin: u8, enabled: bool) -> Result<(), Error<I2C::Error>> {
        let (port, bit) = Self::pin_to_port_bit(pin)?;

        let mut gppu = if self.cache_valid {
            self.gppu_cache[port as usize]
        } else {
            self.read_register(RegisterKind::GpPu, port).await?
        };

        if enabled {
            gppu |= 1 << bit;
        } else {
            gppu &= !(1 << bit);
        }

        self.write_register(RegisterKind::GpPu, port, gppu).await?;
        self.gppu_cache[port as usize] = gppu;
        self.cache_valid = true;

        Ok(())
    }

    /// Read the state of a pin
    pub async fn read_pin(&mut self, pin: u8) -> Result<bool, Error<I2C::Error>> {
        let (port, bit) = Self::pin_to_port_bit(pin)?;

        let gpio = self.read_register(RegisterKind::Gpio, port).await?;
        self.gpio_cache[port as usize] = gpio;

        Ok((gpio & (1 << bit)) != 0)
    }

    /// Write the state of a pin (must be configured as output)
    pub async fn write_pin(&mut self, pin: u8, high: bool) -> Result<(), Error<I2C::Error>> {
        let (port, bit) = Self::pin_to_port_bit(pin)?;

        let mut gpio = if self.cache_valid {
            self.gpio_cache[port as usize]
        } else {
            self.read_register(RegisterKind::Gpio, port).await?
        };

        if high {
            gpio |= 1 << bit;
        } else {
            gpio &= !(1 << bit);
        }

        self.write_register(RegisterKind::Gpio, port, gpio).await?;
        self.gpio_cache[port as usize] = gpio;
        self.cache_valid = true;

        Ok(())
    }

    /// Write an entire 8-bit value to Port A (pins 0-7)
    pub async fn write_port_a(&mut self, value: u8) -> Result<(), Error<I2C::Error>> {
        self.write_port(Port::A, value).await
    }

    /// Read the entire 8-bit value from Port A (pins 0-7)
    pub async fn read_port_a(&mut self) -> Result<u8, Error<I2C::Error>> {
        self.read_port(Port::A).await
    }

    async fn write_port(&mut self, port: Port, value: u8) -> Result<(), Error<I2C::Error>> {
        self.write_register(RegisterKind::Gpio, port, value).await?;
        self.gpio_cache[port as usize] = value;
        self.cache_valid = true;
        Ok(())
    }

    async fn read_port(&mut self, port: Port) -> Result<u8, Error<I2C::Error>> {
        let value = self.read_register(RegisterKind::Gpio, port).await?;
        self.gpio_cache[port as usize] = value;
        self.cache_valid = true;
        Ok(value)
    }

    /// Configure interrupt for a pin
    pub async fn set_pin_interrupt(&mut self, pin: u8, mode: InterruptMode) -> Result<(), Error<I2C::Error>> {
        let (port, bit) = Self::pin_to_port_bit(pin)?;

        let mut gpinten = self.read_register(RegisterKind::GpIntEn, port).await?;
        let mut intcon = self.read_register(RegisterKind::IntCon, port).await?;
        let mut defval = self.read_register(RegisterKind::DefVal, port).await?;

        match mode {
            InterruptMode::Disabled => {
                gpinten &= !(1 << bit);
            }
            InterruptMode::OnChange => {
                gpinten |= 1 << bit;
                intcon &= !(1 << bit); // Compare to previous value
            }
            InterruptMode::OnDefault(default_high) => {
                gpinten |= 1 << bit;
                intcon |= 1 << bit; // Compare to default value
                if default_high {
                    defval |= 1 << bit;
                } else {
                    defval &= !(1 << bit);
                }
                self.write_register(RegisterKind::DefVal, port, defval).await?;
            }
        }

        self.write_register(RegisterKind::GpIntEn, port, gpinten).await?;
        self.write_register(RegisterKind::IntCon, port, intcon).await?;

        Ok(())
    }

    /// Configure interrupt for all pins in a port at once
    /// This is more efficient than calling set_pin_interrupt multiple times
    pub async fn set_port_interrupt(&mut self, port: Port, mode: InterruptMode) -> Result<(), Error<I2C::Error>> {
        match mode {
            InterruptMode::Disabled => {
                // Disable interrupts for all pins in this port
                self.write_register(RegisterKind::GpIntEn, port, 0x00).await?;
            }
            InterruptMode::OnChange => {
                // Enable interrupts for all pins, compare to previous value
                self.write_register(RegisterKind::GpIntEn, port, 0xFF).await?;
                self.write_register(RegisterKind::IntCon, port, 0x00).await?;
            }
            InterruptMode::OnDefault(default_high) => {
                // Enable interrupts for all pins, compare to default value
                self.write_register(RegisterKind::GpIntEn, port, 0xFF).await?;
                self.write_register(RegisterKind::IntCon, port, 0xFF).await?;
                let defval = if default_high { 0xFF } else { 0x00 };
                self.write_register(RegisterKind::DefVal, port, defval).await?;
            }
        }

        Ok(())
    }

    /// Read interrupt flags for all pins. Port B is the high byte, and is always 0 on the
    /// MCP23008.
    pub async fn read_interrupt_flags(&mut self) -> Result<u16, Error<I2C::Error>> {
        self.read_both_ports(RegisterKind::Intf).await
    }

    /// Read interrupt capture register for all pins. Port B is the high byte, and is always 0
    /// on the MCP23008.
    pub async fn read_interrupt_capture(&mut self) -> Result<u16, Error<I2C::Error>> {
        self.read_both_ports(RegisterKind::IntCap).await
    }

    async fn read_both_ports(&mut self, kind: RegisterKind) -> Result<u16, Error<I2C::Error>> {
        let a = self.read_register(kind, Port::A).await?;
        let b = if C::PORTS == 2 {
            self.read_register(kind, Port::B).await?
        } else {
            0
        };
        Ok(((b as u16) << 8) | (a as u16))
    }

    fn ports() -> impl Iterator<Item = Port> {
        [Port::A, Port::B].into_iter().take(C::PORTS as usize)
    }

    /// Helper to convert pin number to port and bit position
    fn pin_to_port_bit(pin: u8) -> Result<(Port, u8), Error<I2C::Error>> {
        if pin >= C::PORTS * 8 {
            Err(Error::InvalidPin)
        } else if pin < 8 {
            Ok((Port::A, pin))
        } else {
            Ok((Port::B, pin - 8))
        }
    }

    /// The address of `kind` for `port` on this chip. Every register access goes through
    /// here, which is what keeps a port the chip does not have off the bus.
    fn register_addr(kind: RegisterKind, port: Port) -> Result<u8, Error<I2C::Error>> {
        C::addr(kind, port).ok_or(Error::InvalidPort)
    }

    /// Write to a register
    async fn write_register(&mut self, kind: RegisterKind, port: Port, value: u8) -> Result<(), Error<I2C::Error>> {
        let data = [Self::register_addr(kind, port)?, value];
        AsyncI2c::write(&mut self.i2c, self.config.address, &data)
            .await
            .map_err(Error::I2c)?;
        Ok(())
    }

    /// Read from a register
    async fn read_register(&mut self, kind: RegisterKind, port: Port) -> Result<u8, Error<I2C::Error>> {
        let addr = Self::register_addr(kind, port)?;
        let mut buf = [0u8; 1];
        AsyncI2c::write_read(&mut self.i2c, self.config.address, &[addr], &mut buf)
            .await
            .map_err(Error::I2c)?;
        Ok(buf[0])
    }

    /// Release the I2C bus and delay provider
    pub fn release(self) -> (I2C, D) {
        (self.i2c, self.delay)
    }
}

impl<I2C, D> Mcp23017<I2C, D>
where
    I2C: AsyncI2c,
    D: DelayNs,
{
    /// Write an entire 8-bit value to Port B (pins 8-15)
    pub async fn write_port_b(&mut self, value: u8) -> Result<(), Error<I2C::Error>> {
        self.write_port(Port::B, value).await
    }

    /// Read the entire 8-bit value from Port B (pins 8-15)
    pub async fn read_port_b(&mut self) -> Result<u8, Error<I2C::Error>> {
        self.read_port(Port::B).await
    }
}

/// Extension trait for creating pin instances from a shared driver
pub trait Mcp230xxExt<M: RawMutex, I2C, D, C: Chip> {
    /// Create a pin instance for the given pin number
    fn pin(&self, pin: u8) -> Mcp230xxPin<'_, M, I2C, D, C>;

    /// Create an interrupt-capable pin instance
    fn interrupt_pin<INT>(&self, pin: u8, interrupt_pin: INT) -> Mcp230xxInterruptPin<'_, M, I2C, D, C, INT>;
}

// Neither constructor splits the pin number into a port and a bit any more. Both wrappers
// stored that split and nothing ever read it: every operation on a pin goes through
// `driver.read_pin(self.pin_number)` / `write_pin(self.pin_number)`, and those call
// `pin_to_port_bit` themselves. Two derivations of the same thing, one of them unused, is
// how they end up disagreeing.
impl<M: RawMutex, I2C, D, C: Chip> Mcp230xxExt<M, I2C, D, C> for Mutex<M, Mcp230xx<I2C, D, C>> {
    fn pin(&self, pin: u8) -> Mcp230xxPin<'_, M, I2C, D, C> {
        Mcp230xxPin {
            driver: self,
            pin_number: pin,
        }
    }

    fn interrupt_pin<INT>(&self, pin: u8, interrupt_pin: INT) -> Mcp230xxInterruptPin<'_, M, I2C, D, C, INT> {
        Mcp230xxInterruptPin {
            driver: self,
            interrupt_pin,
            pin_number: pin,
        }
    }
}

/// Pin wrapper for accessing individual expander pins
pub struct Mcp230xxPin<'a, M: RawMutex, I2C, D, C: Chip> {
    driver: &'a Mutex<M, Mcp230xx<I2C, D, C>>,
    pin_number: u8,
}

/// Interrupt-capable pin wrapper
pub struct Mcp230xxInterruptPin<'a, M: RawMutex, I2C, D, C: Chip, INT> {
    driver: &'a Mutex<M, Mcp230xx<I2C, D, C>>,
    interrupt_pin: INT,
    pin_number: u8,
}

// Blocking trait implementations for standard embedded_hal
impl<M, I2C, D, C> embedded_hal::digital::ErrorType for Mcp230xxPin<'_, M, I2C, D, C>
where
    M: RawMutex,
    C: Chip,
    I2C: AsyncI2c,
{
    type Error = Error<I2C::Error>;
}

impl<M, I2C, D, C> BlockingInputPin for Mcp230xxPin<'_, M, I2C, D, C>
where
    M: RawMutex,
    C: Chip,
    I2C: AsyncI2c,
    D: DelayNs,
{
    fn is_high(&mut self) -> Result<bool, Self::Error> {
        // Use embassy's blocking operations within an async context
        embassy_futures::block_on(async {
            let mut driver = self.driver.lock().await;
            driver.read_pin(self.pin_number).await
        })
    }

    fn is_low(&mut self) -> Result<bool, Self::Error> {
        self.is_high().map(|high| !high)
    }
}

impl<M, I2C, D, C> BlockingOutputPin for Mcp230xxPin<'_, M, I2C, D, C>
where
    M: RawMutex,
    C: Chip,
    I2C: AsyncI2c,
    D: DelayNs,
{
    fn set_high(&mut self) -> Result<(), Self::Error> {
        embassy_futures::block_on(async {
            let mut driver = self.driver.lock().await;
            driver.write_pin(self.pin_number, true).await
        })
    }

    fn set_low(&mut self) -> Result<(), Self::Error> {
        embassy_futures::block_on(async {
            let mut driver = self.driver.lock().await;
            driver.write_pin(self.pin_number, false).await
        })
    }
}

// Async trait implementations for embedded_hal_async (feature gated)
#[cfg(feature = "async-digital-pins")]
impl<M, I2C, D, C> embedded_hal_async_git::digital::ErrorType for Mcp230xxPin<'_, M, I2C, D, C>
where
    M: RawMutex,
    C: Chip,
    I2C: AsyncI2c,
{
    type Error = Error<I2C::Error>;
}

#[cfg(feature = "async-digital-pins")]
impl<M, I2C, D, C> embedded_hal_async_git::digital::InputPin for Mcp230xxPin<'_, M, I2C, D, C>
where
    M: RawMutex,
    C: Chip,
    I2C: AsyncI2c,
    D: DelayNs,
{
    async fn is_high(&mut self) -> Result<bool, Self::Error> {
        let mut driver = self.driver.lock().await;
        driver.read_pin(self.pin_number).await
    }

    async fn is_low(&mut self) -> Result<bool, Self::Error> {
        let high = embedded_hal_async_git::digital::InputPin::is_high(self).await?;
        Ok(!high)
    }
}

#[cfg(feature = "async-digital-pins")]
impl<M, I2C, D, C> embedded_hal_async_git::digital::OutputPin for Mcp230xxPin<'_, M, I2C, D, C>
where
    M: RawMutex,
    C: Chip,
    I2C: AsyncI2c,
    D: DelayNs,
{
    async fn set_high(&mut self) -> Result<(), Self::Error> {
        let mut driver = self.driver.lock().await;
        driver.write_pin(self.pin_number, true).await
    }

    async fn set_low(&mut self) -> Result<(), Self::Error> {
        let mut driver = self.driver.lock().await;
        driver.write_pin(self.pin_number, false).await
    }
}

// Wait trait implementation for interrupt pins (always available)
#[cfg(not(feature = "async-digital-pins"))]
impl<M, I2C, D, C, INT> embedded_hal_async::digital::Wait for Mcp230xxInterruptPin<'_, M, I2C, D, C, INT>
where
    M: RawMutex,
    C: Chip,
    I2C: AsyncI2c,
    D: DelayNs,
    INT: embedded_hal_async::digital::Wait,
{
    async fn wait_for_high(&mut self) -> Result<(), Self::Error> {
        // Enable interrupt for this pin
        {
            let mut driver = self.driver.lock().await;
            driver.set_pin_interrupt(self.pin_number, InterruptMode::OnChange).await?;
        }

        // Wait for interrupt
        self.interrupt_pin.wait_for_high().await.map_err(|_| Error::InitializationFailed)?;

        // Check if this specific pin caused the interrupt
        let mut driver = self.driver.lock().await;
        let flags = driver.read_interrupt_flags().await?;
        if (flags & (1 << self.pin_number)) != 0 {
            // Clear interrupt by reading capture register
            let _ = driver.read_interrupt_capture().await?;
            // Verify pin is actually high
            let is_high = driver.read_pin(self.pin_number).await?;
            if is_high {
                Ok(())
            } else {
                // Pin changed but went low, wait again
                self.wait_for_high().await
            }
        } else {
            // Not our interrupt, wait again
            self.wait_for_high().await
        }
    }

    async fn wait_for_low(&mut self) -> Result<(), Self::Error> {
        // Enable interrupt for this pin
        {
            let mut driver = self.driver.lock().await;
            driver.set_pin_interrupt(self.pin_number, InterruptMode::OnChange).await?;
        }

        // Wait for interrupt
        self.interrupt_pin.wait_for_low().await.map_err(|_| Error::InitializationFailed)?;

        // Check if this specific pin caused the interrupt
        let mut driver = self.driver.lock().await;
        let flags = driver.read_interrupt_flags().await?;
        if (flags & (1 << self.pin_number)) != 0 {
            // Clear interrupt by reading capture register
            let _ = driver.read_interrupt_capture().await?;
            // Verify pin is actually low
            let is_high = driver.read_pin(self.pin_number).await?;
            if !is_high {
                Ok(())
            } else {
                // Pin changed but went high, wait again
                self.wait_for_low().await
            }
        } else {
            // Not our interrupt, wait again
            self.wait_for_low().await
        }
    }

    async fn wait_for_rising_edge(&mut self) -> Result<(), Self::Error> {
        self.wait_for_high().await
    }

    async fn wait_for_falling_edge(&mut self) -> Result<(), Self::Error> {
        self.wait_for_low().await
    }

    async fn wait_for_any_edge(&mut self) -> Result<(), Self::Error> {
        // Enable interrupt for this pin
        {
            let mut driver = self.driver.lock().await;
            driver.set_pin_interrupt(self.pin_number, InterruptMode::OnChange).await?;
        }

        // Wait for interrupt on either edge
        self.interrupt_pin.wait_for_any_edge().await.map_err(|_| Error::InitializationFailed)?;

        // Check if this specific pin caused the interrupt
        let mut driver = self.driver.lock().await;
        let flags = driver.read_interrupt_flags().await?;
        if (flags & (1 << self.pin_number)) != 0 {
            // Clear interrupt by reading capture register
            let _ = driver.read_interrupt_capture().await?;
            Ok(())
        } else {
            // Not our interrupt, wait again
            self.wait_for_any_edge().await
        }
    }
}

#[cfg(feature = "async-digital-pins")]
impl<M, I2C, D, C, INT> embedded_hal_async_git::digital::Wait for Mcp230xxInterruptPin<'_, M, I2C, D, C, INT>
where
    M: RawMutex,
    C: Chip,
    I2C: AsyncI2c,
    D: DelayNs,
    INT: embedded_hal_async_git::digital::Wait,
{
    async fn wait_for_high(&mut self) -> Result<(), Self::Error> {
        // Enable interrupt for this pin
        {
            let mut driver = self.driver.lock().await;
            driver.set_pin_interrupt(self.pin_number, InterruptMode::OnChange).await?;
        }

        // Wait for interrupt
        self.interrupt_pin.wait_for_high().await.map_err(|_| Error::InitializationFailed)?;

        // Check if this specific pin caused the interrupt
        let mut driver = self.driver.lock().await;
        let flags = driver.read_interrupt_flags().await?;
        if (flags & (1 << self.pin_number)) != 0 {
            // Clear interrupt by reading capture register
            let _ = driver.read_interrupt_capture().await?;
            // Verify pin is actually high
            let is_high = driver.read_pin(self.pin_number).await?;
            if is_high {
                Ok(())
            } else {
                // Pin changed but went low, wait again
                self.wait_for_high().await
            }
        } else {
            // Not our interrupt, wait again
            self.wait_for_high().await
        }
    }

    async fn wait_for_low(&mut self) -> Result<(), Self::Error> {
        // Enable interrupt for this pin
        {
            let mut driver = self.driver.lock().await;
            driver.set_pin_interrupt(self.pin_number, InterruptMode::OnChange).await?;
        }

        // Wait for interrupt
        self.interrupt_pin.wait_for_low().await.map_err(|_| Error::InitializationFailed)?;

        // Check if this specific pin caused the interrupt
        let mut driver = self.driver.lock().await;
        let flags = driver.read_interrupt_flags().await?;
        if (flags & (1 << self.pin_number)) != 0 {
            // Clear interrupt by reading capture register
            let _ = driver.read_interrupt_capture().await?;
            // Verify pin is actually low
            let is_high = driver.read_pin(self.pin_number).await?;
            if !is_high {
                Ok(())
            } else {
                // Pin changed but went high, wait again
                self.wait_for_low().await
            }
        } else {
            // Not our interrupt, wait again
            self.wait_for_low().await
        }
    }

    async fn wait_for_rising_edge(&mut self) -> Result<(), Self::Error> {
        self.wait_for_high().await
    }

    async fn wait_for_falling_edge(&mut self) -> Result<(), Self::Error> {
        self.wait_for_low().await
    }

    async fn wait_for_any_edge(&mut self) -> Result<(), Self::Error> {
        // Enable interrupt for this pin
        {
            let mut driver = self.driver.lock().await;
            driver.set_pin_interrupt(self.pin_number, InterruptMode::OnChange).await?;
        }

        // Wait for interrupt on either edge
        self.interrupt_pin.wait_for_any_edge().await.map_err(|_| Error::InitializationFailed)?;

        // Check if this specific pin caused the interrupt
        let mut driver = self.driver.lock().await;
        let flags = driver.read_interrupt_flags().await?;
        if (flags & (1 << self.pin_number)) != 0 {
            // Clear interrupt by reading capture register
            let _ = driver.read_interrupt_capture().await?;
            Ok(())
        } else {
            // Not our interrupt, wait again
            self.wait_for_any_edge().await
        }
    }
}

// Wait trait in stable 1.0.0 requires embedded_hal::digital::ErrorType
#[cfg(not(feature = "async-digital-pins"))]
impl<M, I2C, D, C, INT> embedded_hal::digital::ErrorType for Mcp230xxInterruptPin<'_, M, I2C, D, C, INT>
where
    M: RawMutex,
    C: Chip,
    I2C: AsyncI2c,
{
    type Error = Error<I2C::Error>;
}

#[cfg(feature = "async-digital-pins")]
impl<M, I2C, D, C, INT> embedded_hal_async_git::digital::ErrorType for Mcp230xxInterruptPin<'_, M, I2C, D, C, INT>
where
    M: RawMutex,
    C: Chip,
    I2C: AsyncI2c,
{
    type Error = Error<I2C::Error>;
}

// A register sent to the wrong address is not an I2C error -- the chip ACKs it and does
// something else -- so nothing on the hardware says it happened. These pin every address the
// driver puts on the bus, against the datasheet maps.
#[cfg(all(test, not(feature = "async-digital-pins")))]
mod tests {
    use super::*;
    use core::convert::Infallible;
    use embassy_futures::block_on;
    use embedded_hal_async::i2c::{ErrorType, Operation};

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum Access {
        Write(u8, u8),
        Read(u8),
    }

    /// Records register accesses, and answers reads with the register's address.
    #[derive(Default)]
    struct Bus {
        log: Vec<Access>,
    }

    impl ErrorType for Bus {
        type Error = Infallible;
    }

    impl AsyncI2c for Bus {
        async fn transaction(
            &mut self,
            _address: u8,
            operations: &mut [Operation<'_>],
        ) -> Result<(), Infallible> {
            match operations {
                [Operation::Write([reg, value])] => self.log.push(Access::Write(*reg, *value)),
                [Operation::Write([reg]), Operation::Read(buf)] => {
                    self.log.push(Access::Read(*reg));
                    buf.fill(*reg);
                }
                other => panic!("unexpected transaction shape: {} operations", other.len()),
            }
            Ok(())
        }
    }

    struct NoDelay;

    impl DelayNs for NoDelay {
        async fn delay_ns(&mut self, _ns: u32) {}
    }

    fn mcp23017() -> Mcp23017<Bus, NoDelay> {
        Mcp23017::new(Bus::default(), NoDelay, Mcp230xxConfig::default())
    }

    fn mcp23008() -> Mcp23008<Bus, NoDelay> {
        Mcp23008::new(Bus::default(), NoDelay, Mcp230xxConfig::default())
    }

    fn log<C: Chip>(driver: Mcp230xx<Bus, NoDelay, C>) -> Vec<Access> {
        driver.release().0.log
    }

    #[test]
    fn addresses_match_the_datasheet_maps() {
        use RegisterKind::*;
        let kinds = [IoDir, IPol, GpIntEn, DefVal, IntCon, IoCon, GpPu, Intf, IntCap, Gpio, OLat];
        let mcp23017 = [
            (Register::IoDirA, Register::IoDirB),
            (Register::IPolA, Register::IPolB),
            (Register::GpIntEnA, Register::GpIntEnB),
            (Register::DefValA, Register::DefValB),
            (Register::IntConA, Register::IntConB),
            (Register::IoCon, Register::IoConMirror),
            (Register::GpPuA, Register::GpPuB),
            (Register::IntfA, Register::IntfB),
            (Register::IntCapA, Register::IntCapB),
            (Register::GpioA, Register::GpioB),
            (Register::OLatA, Register::OLatB),
        ];
        // MCP23008 datasheet, table 1-3: the same order, packed from 0x00.
        for (addr, (kind, (a, b))) in kinds.into_iter().zip(mcp23017).enumerate() {
            assert_eq!(chip::Mcp23017::addr(kind, Port::A), Some(a.addr()), "{kind:?} A");
            assert_eq!(chip::Mcp23017::addr(kind, Port::B), Some(b.addr()), "{kind:?} B");
            assert_eq!(chip::Mcp23008::addr(kind, Port::A), Some(addr as u8), "{kind:?}");
            assert_eq!(chip::Mcp23008::addr(kind, Port::B), None, "{kind:?}");
        }
    }

    /// The exact sequence the MCP23017 driver sent before it learned about the MCP23008.
    #[test]
    fn mcp23017_init_is_unchanged() {
        let mut driver = mcp23017();
        block_on(driver.init()).unwrap();
        assert_eq!(
            log(driver),
            [
                Access::Write(0x0A, 0x00), // IOCON
                Access::Write(0x00, 0xFF), // IODIRA
                Access::Write(0x01, 0xFF), // IODIRB
                Access::Write(0x0C, 0x00), // GPPUA
                Access::Write(0x0D, 0x00), // GPPUB
                Access::Write(0x04, 0x00), // GPINTENA
                Access::Write(0x05, 0x00), // GPINTENB
                Access::Read(0x12),        // GPIOA
                Access::Read(0x13),        // GPIOB
            ]
        );
    }

    #[test]
    fn mcp23008_init_addresses_its_own_map() {
        let mut driver = mcp23008();
        block_on(driver.init()).unwrap();
        assert_eq!(
            log(driver),
            [
                Access::Write(0x05, 0x00), // IOCON
                Access::Write(0x00, 0xFF), // IODIR
                Access::Write(0x06, 0x00), // GPPU
                Access::Write(0x02, 0x00), // GPINTEN
                Access::Read(0x09),        // GPIO
            ]
        );
    }

    #[test]
    fn mcp23008_leaves_mirror_unset() {
        let mut driver = Mcp23008::new(
            Bus::default(),
            NoDelay,
            Mcp230xxConfig { mirror_interrupts: true, ..Default::default() },
        );
        block_on(driver.init()).unwrap();
        assert_eq!(log(driver)[0], Access::Write(0x05, 0x00));
    }

    #[test]
    fn mcp23008_pin_writes_go_to_gpio() {
        let mut driver = mcp23008();
        block_on(driver.init()).unwrap();
        block_on(driver.write_pin(3, true)).unwrap();
        // `init` cached the fake bus's answer for GPIO, which is its own address.
        assert_eq!(log(driver).last(), Some(&Access::Write(0x09, 0x09 | 1 << 3)));
    }

    #[test]
    fn mcp23008_rejects_port_b_without_touching_the_bus() {
        let mut driver = mcp23008();
        assert!(matches!(block_on(driver.write_pin(8, true)), Err(Error::InvalidPin)));
        assert!(matches!(
            block_on(driver.set_port_interrupt(Port::B, InterruptMode::OnChange)),
            Err(Error::InvalidPort)
        ));
        assert_eq!(log(driver), []);
    }

    #[test]
    fn mcp23008_interrupt_reads_port_a_only() {
        let mut driver = mcp23008();
        assert_eq!(block_on(driver.read_interrupt_flags()).unwrap(), 0x07);
        assert_eq!(block_on(driver.read_interrupt_capture()).unwrap(), 0x08);
        assert_eq!(log(driver), [Access::Read(0x07), Access::Read(0x08)]);
    }
}