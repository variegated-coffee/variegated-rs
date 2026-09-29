#![doc = include_str!("../README.md")]
//!
//! ## Example
//!
//! Four common-anode RGB LEDs in a 4-scan matrix, reds on the `x1` positions as TI
//! recommends. The reds run at 51 mA and the other colours at 80 % of that. LED 0 is set to
//! a fixed orange, and LED 1 cycles red, blue, off on its own.
//!
//! ```no_run
//! use variegated_lp5813::{
//!     BoostVoltage, Color, DriveMode, Error, Lp5813, Lp5813Rgb, LsdThreshold, MaxCurrent,
//!     Out, Rgb, RgbAnimationBuilder, RgbLayout, TimeCode, Variant,
//! };
//! use embedded_hal_async::i2c::I2c;
//!
//! # async fn example<I: I2c>(i2c: I) -> Result<(), Error<I::Error>> {
//! // EN is already high and has been for at least 1 ms.
//! let mut chip = Lp5813::new(i2c, Variant::A);
//! chip.reset().await?;
//! chip.enable().await?;
//!
//! let mut config = *chip.config();
//! config.boost = BoostVoltage::from_decivolts(45).unwrap();
//! config.max_current = MaxCurrent::Ma51;
//! config.drive_mode = DriveMode::tcm(&Out::ALL).unwrap();
//! config.lsd_threshold = LsdThreshold::V0_65;
//! chip.configure(config).await?;
//!
//! let layout = RgbLayout::common_anode([Color::Green, Color::Red, Color::Blue]).unwrap();
//! let mut leds = Lp5813Rgb::new(chip, layout);
//! leds.set_balance(Rgb::new(255, 204, 204)).await?;
//! leds.enable().await?;
//!
//! leds.set_color(0, Rgb::new(255, 64, 0)).await?;
//!
//! let cycle = RgbAnimationBuilder::starting_at(Rgb::BLACK)
//!     .fade_to(Rgb::new(255, 0, 0), TimeCode::Ms540)
//!     .fade_to(Rgb::new(0, 0, 255), TimeCode::Ms1070)
//!     .fade_to(Rgb::BLACK, TimeCode::Ms540)
//!     .hold(TimeCode::Ms800)
//!     .build()
//!     .unwrap();
//! leds.set_animation(1, &cycle).await?;
//! leds.start().await?;
//! # Ok(())
//! # }
//! ```

#![cfg_attr(not(test), no_std)]
#![warn(missing_docs)]

use core::fmt;

use embedded_hal_async::i2c::{Error as _, ErrorKind, I2c};

// `pub` for the reason `variegated-tlc59108` gives: a general LP5813 driver hands out the
// whole register map, including the parts no method here uses.
pub mod registers;

mod animation;
mod bus;
mod color;
mod pattern;
mod types;

pub use animation::*;
pub use color::*;
pub use pattern::*;
pub use types::*;

use bus::Bus;
use registers::*;

/// Errors from the driver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error<E> {
    /// The I2C transfer failed.
    I2c(E),
    /// The chip set `config_err_status` after the update command: the drive mode and scan
    /// order are an invalid combination. [`DriveMode`] is built to rule this out, so this
    /// means the chip disagrees with the documentation.
    ConfigRejected,
    /// The channel cannot be lit in the configured [`DriveMode`].
    ChannelUnavailable(Channel),
    /// A run of channel values extends past the last channel.
    OutOfRange,
    /// [`Lp5813::resync`] read a configuration the driver cannot represent.
    Unrecognised,
}

impl<E> From<E> for Error<E> {
    fn from(e: E) -> Self {
        Error::I2c(e)
    }
}

impl<E: fmt::Debug> fmt::Display for Error<E> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::I2c(e) => write!(f, "I2C error: {:?}", e),
            Error::ConfigRejected => write!(f, "chip rejected the drive mode configuration"),
            Error::ChannelUnavailable(ch) => write!(f, "{:?} is unavailable in this drive mode", ch),
            Error::OutOfRange => write!(f, "channel run extends past the last channel"),
            Error::Unrecognised => write!(f, "chip holds an unrecognised configuration"),
        }
    }
}

mod sealed {
    use crate::{Channel, ChannelMask};

    pub trait Sealed {
        /// Whether reads are possible: only one chip answers.
        const READABLE: bool;
        /// The chip was just reset.
        fn after_reset(&mut self);
        /// The first channel of `mask` that cannot be lit, if any.
        fn unavailable(&self, mask: ChannelMask) -> Option<Channel>;
        /// `mask` was just written to the LED enable registers.
        fn enabled_written(&mut self, mask: ChannelMask);
    }
}

/// Which chips a handle addresses: one ([`Device`]) or every LP581x on the bus
/// ([`Broadcast`]).
pub trait Target: sealed::Sealed {}

/// A handle's state when it addresses one chip: its variant, and a copy of the
/// configuration and LED enables the driver has written.
///
/// The copy is what lets [`Lp5813::configure`] write only what changed and
/// [`Lp5813::enable_channels`] set bits without reading. It assumes the chip is in its reset
/// state when the handle is made. If it may not be, call [`Lp5813::reset`] or
/// [`Lp5813::resync`] first.
#[derive(Debug)]
pub struct Device {
    variant: Variant,
    config: DeviceConfig,
    enabled: ChannelMask,
}

/// A handle's state when it addresses the broadcast address. Several chips answer there, so
/// nothing can be read back and there is no single state to keep a copy of.
#[derive(Debug)]
pub struct Broadcast;

impl sealed::Sealed for Device {
    const READABLE: bool = true;

    fn after_reset(&mut self) {
        self.config = DeviceConfig::default();
        self.enabled = ChannelMask::EMPTY;
    }

    fn unavailable(&self, mask: ChannelMask) -> Option<Channel> {
        (mask & !self.config.drive_mode.available_channels()).first()
    }

    fn enabled_written(&mut self, mask: ChannelMask) {
        self.enabled = mask;
    }
}

impl Target for Device {}

impl sealed::Sealed for Broadcast {
    const READABLE: bool = false;

    fn after_reset(&mut self) {}

    fn unavailable(&self, _mask: ChannelMask) -> Option<Channel> {
        None
    }

    fn enabled_written(&mut self, _mask: ChannelMask) {}
}

impl Target for Broadcast {}

/// The PWM and phase of every animation engine at one instant.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct AutoSnapshot {
    /// The PWM each engine is producing, indexed by [`Channel::index`].
    pub pwm: [u8; 16],
    /// Where each engine is, indexed by [`Channel::index`].
    pub phase: [AnimationPhase; 16],
}

/// An LP5813, or with [`Broadcast`] every LP581x on the bus.
///
/// Owns its I2C bus. To share one bus between several chips and a broadcast handle, give each
/// an `embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice`.
pub struct Lp5813<I2C, T: Target = Device> {
    bus: Bus<I2C>,
    target: T,
}

/// A handle that writes to every LP581x on the bus at once.
pub type Lp5813Broadcast<I2C> = Lp5813<I2C, Broadcast>;

impl<I2C> Lp5813<I2C, Device> {
    /// A handle for the chip of `variant` on `i2c`. Sends nothing.
    pub fn new(i2c: I2C, variant: Variant) -> Self {
        Lp5813 {
            bus: Bus::new(i2c, variant.chip_address()),
            target: Device {
                variant,
                config: DeviceConfig::default(),
                enabled: ChannelMask::EMPTY,
            },
        }
    }

    /// The chip's variant.
    pub fn variant(&self) -> Variant {
        self.target.variant
    }

    /// The configuration last sent with [`Self::configure`] or read with [`Self::resync`].
    pub fn config(&self) -> &DeviceConfig {
        &self.target.config
    }

    /// The LED enables last written.
    pub fn enabled(&self) -> ChannelMask {
        self.target.enabled
    }
}

impl<I2C> Lp5813<I2C, Broadcast> {
    /// A handle that writes to every LP581x on `i2c` at once. Sends nothing.
    ///
    /// Useful for starting animations on several chips together. For them to stay together,
    /// one chip should also drive its clock out on SYNC ([`SyncMode::Output`]) to the others.
    pub fn broadcast(i2c: I2C) -> Self {
        Lp5813 { bus: Bus::new(i2c, CHIP_ADDRESS_BROADCAST), target: Broadcast }
    }
}

impl<I2C, T: Target> Lp5813<I2C, T> {
    /// Gives the bus back.
    pub fn release(self) -> I2C {
        self.bus.release()
    }
}

impl<I2C: I2c, T: Target> Lp5813<I2C, T> {
    /// Software reset: every register returns to its reset value.
    ///
    /// On hardware, the write carrying the reset key reports lost arbitration -- on an RP2350,
    /// every time -- even though the chip has reset and the bus works straight afterwards. So
    /// that one error from this one write is taken as the reset having happened. A single chip
    /// is then checked by reading `chip_en` back as cleared, which catches a lost reset on a
    /// chip that was enabled; one that never was reads the same either way. The broadcast
    /// address cannot be read, so there it is taken unchecked.
    pub async fn reset(&mut self) -> Result<(), Error<I2C::Error>> {
        if let Err(e) = self.bus.write_byte(RESET, RESET_KEY).await {
            if e.kind() != ErrorKind::ArbitrationLoss {
                return Err(Error::I2c(e));
            }
            if T::READABLE && self.bus.read_byte(CHIP_EN).await? & chip_en::CHIP_EN != 0 {
                return Err(Error::I2c(e));
            }
        }
        self.target.after_reset();
        Ok(())
    }

    /// Sets `chip_en`, moving the chip from INITIAL to STANDBY. Nothing lights until then.
    pub async fn enable(&mut self) -> Result<(), Error<I2C::Error>> {
        self.bus.write_byte(CHIP_EN, chip_en::CHIP_EN).await?;
        Ok(())
    }

    /// Clears `chip_en`: the lowest-power state that keeps I2C alive.
    pub async fn disable(&mut self) -> Result<(), Error<I2C::Error>> {
        self.bus.write_byte(CHIP_EN, 0).await?;
        Ok(())
    }

    /// Enables exactly the channels in `mask`. On a single chip, fails without writing if
    /// any of them is unavailable in the configured drive mode.
    ///
    /// A manual-mode LED lights once it is enabled and both its manual DC and PWM are
    /// non-zero; an autonomous one once it is enabled and [`Self::start`] has been sent.
    pub async fn set_enabled(&mut self, mask: ChannelMask) -> Result<(), Error<I2C::Error>> {
        if let Some(ch) = self.target.unavailable(mask) {
            return Err(Error::ChannelUnavailable(ch));
        }
        self.write_enabled(mask).await
    }

    async fn write_enabled(&mut self, mask: ChannelMask) -> Result<(), Error<I2C::Error>> {
        self.bus.write(LED_EN_1, &mask.to_le_bytes()).await?;
        self.target.enabled_written(mask);
        Ok(())
    }

    /// Sets `ch`'s manual-mode dot current. Takes effect immediately.
    pub async fn set_manual_dc(&mut self, ch: Channel, dc: u8) -> Result<(), Error<I2C::Error>> {
        self.bus.write_byte(manual_dc(ch), dc).await?;
        Ok(())
    }

    /// Sets `ch`'s manual-mode PWM duty. Takes effect immediately.
    pub async fn set_manual_pwm(&mut self, ch: Channel, pwm: u8) -> Result<(), Error<I2C::Error>> {
        self.bus.write_byte(manual_pwm(ch), pwm).await?;
        Ok(())
    }

    /// Sets `ch`'s manual-mode dot current and PWM duty.
    pub async fn set_manual(&mut self, ch: Channel, dc: u8, pwm: u8) -> Result<(), Error<I2C::Error>> {
        self.set_manual_dc(ch, dc).await?;
        self.set_manual_pwm(ch, pwm).await
    }

    /// Sets the manual-mode dot currents of consecutive channels from `first`, in one
    /// transfer.
    pub async fn write_manual_dc(&mut self, first: Channel, dc: &[u8]) -> Result<(), Error<I2C::Error>> {
        self.write_run(manual_dc(first), first, dc).await
    }

    /// Sets the manual-mode PWM duties of consecutive channels from `first`, in one transfer.
    pub async fn write_manual_pwm(&mut self, first: Channel, pwm: &[u8]) -> Result<(), Error<I2C::Error>> {
        self.write_run(manual_pwm(first), first, pwm).await
    }

    /// Sets `ch`'s autonomous-mode dot current.
    pub async fn set_auto_dc(&mut self, ch: Channel, dc: u8) -> Result<(), Error<I2C::Error>> {
        self.bus.write_byte(auto_dc(ch), dc).await?;
        Ok(())
    }

    /// Sets the autonomous-mode dot currents of consecutive channels from `first`, in one
    /// transfer.
    pub async fn write_auto_dc(&mut self, first: Channel, dc: &[u8]) -> Result<(), Error<I2C::Error>> {
        self.write_run(auto_dc(first), first, dc).await
    }

    async fn write_run(&mut self, start: Reg, first: Channel, values: &[u8]) -> Result<(), Error<I2C::Error>> {
        if first.index() + values.len() > Channel::ALL.len() {
            return Err(Error::OutOfRange);
        }
        self.bus.write(start, values).await?;
        Ok(())
    }

    /// Writes `ch`'s animation pattern. It takes effect on the next [`Self::start`], which
    /// may be sent while animations are running to restart them with the new pattern.
    pub async fn set_animation(&mut self, ch: Channel, animation: &Animation) -> Result<(), Error<I2C::Error>> {
        self.bus.write(animation_block(ch), &animation.to_bytes()).await?;
        Ok(())
    }

    /// Starts every autonomous channel's animation, or restarts it with the latest settings.
    pub async fn start(&mut self) -> Result<(), Error<I2C::Error>> {
        self.bus.write_byte(CMD_START, START_KEY).await?;
        Ok(())
    }

    /// Stops LED output immediately.
    ///
    /// The documentation disagrees on whether this returns the chip to STANDBY or to
    /// INITIAL; if it is INITIAL, `chip_en` reads 0 afterwards and [`Self::enable`] is needed.
    pub async fn stop(&mut self) -> Result<(), Error<I2C::Error>> {
        self.bus.write_byte(CMD_STOP, STOP_KEY).await?;
        Ok(())
    }

    /// Freezes every animation engine. Scanning continues with the last PWM values.
    pub async fn pause(&mut self) -> Result<(), Error<I2C::Error>> {
        self.bus.write_byte(CMD_PAUSE, PAUSE_KEY).await?;
        Ok(())
    }

    /// Resumes animation engines frozen by [`Self::pause`]. This is the chip's Continue
    /// command.
    pub async fn resume(&mut self) -> Result<(), Error<I2C::Error>> {
        self.bus.write_byte(CMD_CONTINUE, CONTINUE_KEY).await?;
        Ok(())
    }

    /// Clears the selected fault flags.
    pub async fn clear_faults(&mut self, clear: FaultClear) -> Result<(), Error<I2C::Error>> {
        let mut bits = 0;
        if clear.thermal {
            bits |= fault_clear::TSD_CLEAR;
        }
        if clear.short {
            bits |= fault_clear::LSD_CLEAR;
        }
        if clear.open {
            bits |= fault_clear::LOD_CLEAR;
        }
        self.bus.write_byte(FAULT_CLEAR, bits).await?;
        Ok(())
    }
}

impl<I2C: I2c> Lp5813<I2C, Device> {
    /// Sends `config` and latches it with the update command, then checks that the chip
    /// accepted the drive mode.
    ///
    /// Only the span of registers that differs from the last configuration is written. The
    /// update command is sent regardless.
    pub async fn configure(&mut self, config: DeviceConfig) -> Result<(), Error<I2C::Error>> {
        let new = config.to_bytes();
        let old = self.target.config.to_bytes();
        let differs = |i: &usize| new[*i] != old[*i];
        if let (Some(first), Some(last)) =
            ((0..DEV_CONFIG_LEN).find(differs), (0..DEV_CONFIG_LEN).rev().find(differs))
        {
            self.bus.write(DEV_CONFIG_0.offset(first), &new[first..=last]).await?;
        }
        self.target.config = config;

        self.bus.write_byte(CMD_UPDATE, UPDATE_KEY).await?;
        if self.bus.read_byte(TSD_CONFIG_STATUS).await? & tsd_config_status::CONFIG_ERR_STATUS != 0 {
            return Err(Error::ConfigRejected);
        }
        Ok(())
    }

    /// Enables the channels in `mask` as well as those already enabled. Fails without
    /// writing if any channel in `mask` is unavailable in the configured drive mode.
    pub async fn enable_channels(&mut self, mask: ChannelMask) -> Result<(), Error<I2C::Error>> {
        if let Some(ch) = sealed::Sealed::unavailable(&self.target, mask) {
            return Err(Error::ChannelUnavailable(ch));
        }
        self.write_enabled(self.target.enabled | mask).await
    }

    /// Disables the channels in `mask`, leaving the others as they are.
    pub async fn disable_channels(&mut self, mask: ChannelMask) -> Result<(), Error<I2C::Error>> {
        self.write_enabled(self.target.enabled & !mask).await
    }

    /// Replaces the driver's copy of the configuration and LED enables with what the chip
    /// holds. For a host that restarted while the chip kept running.
    pub async fn resync(&mut self) -> Result<(), Error<I2C::Error>> {
        let mut config = [0u8; DEV_CONFIG_LEN];
        self.bus.read(DEV_CONFIG_0, &mut config).await?;
        let mut enabled = [0u8; 2];
        self.bus.read(LED_EN_1, &mut enabled).await?;
        self.target.config = DeviceConfig::from_bytes(&config).ok_or(Error::Unrecognised)?;
        self.target.enabled = ChannelMask::from_le_bytes(enabled);
        Ok(())
    }

    /// Whether `chip_en` is still set.
    ///
    /// A boost thermal shutdown or a brown-out resets the chip without telling anyone. If
    /// this returns `false` after [`Self::enable`], the chip needs setting up again from
    /// [`Self::reset`].
    pub async fn is_alive(&mut self) -> Result<bool, Error<I2C::Error>> {
        Ok(self.bus.read_byte(CHIP_EN).await? & chip_en::CHIP_EN != 0)
    }

    /// Resets the chip and checks it reads back the LP5813's reset values. There is no ID
    /// register, so this is as close to identification as the chip allows.
    pub async fn probe(&mut self) -> Result<bool, Error<I2C::Error>> {
        self.reset().await?;
        Ok(self.bus.read_byte(DEV_CONFIG_2).await? == DEV_CONFIG_2_RESET
            && self.bus.read_byte(DEV_CONFIG_12).await? == DEV_CONFIG_12_RESET
            && self.bus.read_byte(aep_status(Channel::Led0)).await? == AEP_STATUS_RESET)
    }

    /// Reads every fault flag. The chip has no interrupt pin, so this has to be polled.
    pub async fn faults(&mut self) -> Result<Faults, Error<I2C::Error>> {
        let mut b = [0u8; 5];
        self.bus.read(TSD_CONFIG_STATUS, &mut b).await?;
        Ok(Faults {
            thermal: b[0] & tsd_config_status::TSD_STATUS != 0,
            config_error: b[0] & tsd_config_status::CONFIG_ERR_STATUS != 0,
            open: ChannelMask::from_le_bytes([b[1], b[2]]),
            short: ChannelMask::from_le_bytes([b[3], b[4]]),
        })
    }

    /// Reads `ch`'s animation pattern back.
    pub async fn animation(&mut self, ch: Channel) -> Result<Animation, Error<I2C::Error>> {
        let mut b = [0u8; registers::animation::BLOCK_LEN];
        self.bus.read(animation_block(ch), &mut b).await?;
        Ok(Animation::from_bytes(&b))
    }

    /// The PWM `ch`'s animation engine is producing right now. Exact only while paused.
    pub async fn auto_pwm(&mut self, ch: Channel) -> Result<u8, Error<I2C::Error>> {
        Ok(self.bus.read_byte(auto_pwm(ch)).await?)
    }

    /// Where `ch`'s animation engine is right now.
    pub async fn animation_phase(&mut self, ch: Channel) -> Result<AnimationPhase, Error<I2C::Error>> {
        let b = self.bus.read_byte(aep_status(ch)).await?;
        Ok(AnimationPhase::from_code(b >> aep_status_shift(ch)))
    }

    /// Pauses the engines, reads every engine's PWM and phase in one transfer, and resumes
    /// them, which is how TI recommends taking a consistent reading.
    ///
    /// It resumes regardless, so while the engines are deliberately held with
    /// [`Self::pause`], read [`Self::auto_pwm`] and [`Self::animation_phase`] instead.
    pub async fn snapshot(&mut self) -> Result<AutoSnapshot, Error<I2C::Error>> {
        self.pause().await?;
        let mut b = [0u8; 16 + AEP_STATUS_LEN];
        let read = self.bus.read(auto_pwm(Channel::Led0), &mut b).await;
        self.resume().await?;
        read?;

        let mut snapshot = AutoSnapshot { pwm: [0; 16], phase: [AnimationPhase::Idle(7); 16] };
        snapshot.pwm.copy_from_slice(&b[..16]);
        for ch in Channel::ALL {
            let status = b[16 + ch.index() / 2];
            snapshot.phase[ch.index()] = AnimationPhase::from_code(status >> aep_status_shift(ch));
        }
        Ok(snapshot)
    }
}

impl<I2C: I2c> Lp5813<I2C, Broadcast> {
    /// Sends all of `config` to every chip and latches it with the update command. Nothing
    /// can be read back from the broadcast address, so whether the chips accepted it is
    /// unchecked; ask each chip with [`Lp5813::faults`].
    pub async fn configure_all(&mut self, config: &DeviceConfig) -> Result<(), Error<I2C::Error>> {
        self.bus.write(DEV_CONFIG_0, &config.to_bytes()).await?;
        self.bus.write_byte(CMD_UPDATE, UPDATE_KEY).await?;
        Ok(())
    }
}

// An address byte with the wrong page bits is ACKed and lands in a different register, and a
// burst that runs past a page boundary does something the documentation does not describe, so
// the hardware reports neither. These pin every transfer against the datasheet's own examples.
#[cfg(test)]
mod tests {
    use super::*;
    use core::convert::Infallible;
    use embassy_futures::block_on;
    use embedded_hal_async::i2c::{ErrorKind, ErrorType, Operation};

    #[derive(Debug, Clone, PartialEq, Eq)]
    enum Access {
        /// I2C address, then the bytes after it: sub-address first.
        Write(u8, Vec<u8>),
        /// I2C address, sub-address, byte count.
        Read(u8, u8, usize),
    }

    /// What the write carrying the reset key does.
    #[derive(Clone, Copy)]
    enum ResetWrite {
        /// Resets the chip and completes.
        Clean,
        /// Resets the chip and then reports lost arbitration, which is what the LP5813 does on
        /// hardware.
        ResetsThenLosesArbitration,
        /// Reports lost arbitration without resetting anything: the write really was lost.
        LostWithoutReset,
    }

    /// A register file behind the LP5813's addressing, logging every transfer.
    struct Chip {
        regs: [u8; 0x400],
        log: Vec<Access>,
        reset_write: ResetWrite,
    }

    impl Chip {
        fn new() -> Chip {
            let mut chip = Chip { regs: [0; 0x400], log: Vec::new(), reset_write: ResetWrite::Clean };
            chip.reset();
            chip
        }

        fn reset(&mut self) {
            self.regs = [0; 0x400];
            self.regs[0x003] = DEV_CONFIG_2_RESET;
            self.regs[0x00D] = DEV_CONFIG_12_RESET;
            self.regs[0x315..0x31D].fill(AEP_STATUS_RESET);
        }
    }

    impl ErrorType for Chip {
        type Error = ErrorKind;
    }

    impl I2c for Chip {
        async fn transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), ErrorKind> {
            let page = ((address & 3) as usize) << 8;
            match operations {
                [Operation::Write(frame)] => {
                    let reg = page | frame[0] as usize;
                    assert!(frame[0] as usize + frame.len() - 1 <= 0x100, "write crosses a page");
                    self.log.push(Access::Write(address, frame.to_vec()));
                    if reg == RESET.addr() as usize && frame[1] == RESET_KEY {
                        match self.reset_write {
                            ResetWrite::Clean => self.reset(),
                            ResetWrite::ResetsThenLosesArbitration => {
                                self.reset();
                                return Err(ErrorKind::ArbitrationLoss);
                            }
                            ResetWrite::LostWithoutReset => return Err(ErrorKind::ArbitrationLoss),
                        }
                    } else {
                        self.regs[reg..reg + frame.len() - 1].copy_from_slice(&frame[1..]);
                    }
                }
                [Operation::Write([sub]), Operation::Read(buf)] => {
                    let reg = page | *sub as usize;
                    assert!(*sub as usize + buf.len() <= 0x100, "read crosses a page");
                    buf.copy_from_slice(&self.regs[reg..reg + buf.len()]);
                    self.log.push(Access::Read(address, *sub, buf.len()));
                }
                other => panic!("unexpected transaction shape: {} operations", other.len()),
            }
            Ok(())
        }
    }

    fn device(variant: Variant) -> Lp5813<Chip> {
        Lp5813::new(Chip::new(), variant)
    }

    fn log<T: Target>(driver: Lp5813<Chip, T>) -> Vec<Access> {
        driver.release().log
    }

    fn w(address: u8, bytes: &[u8]) -> Access {
        Access::Write(address, bytes.to_vec())
    }

    #[test]
    fn addresses_follow_variant_and_page() {
        // Ref 4.2's table.
        let expected = [
            (Variant::A, [0x50, 0x51, 0x52, 0x53]),
            (Variant::B, [0x54, 0x55, 0x56, 0x57]),
            (Variant::C, [0x58, 0x59, 0x5A, 0x5B]),
            (Variant::D, [0x5C, 0x5D, 0x5E, 0x5F]),
        ];
        for (variant, addresses) in expected {
            assert_eq!(variant.i2c_addresses(), addresses);
            for (page, address) in addresses.into_iter().enumerate() {
                assert_eq!(bus::address(variant.chip_address(), (page as u16) << 8 | 0x42), address);
            }
        }
        for page in 0..4u16 {
            assert_eq!(bus::address(CHIP_ADDRESS_BROADCAST, page << 8), 0x6C + page as u8);
        }
    }

    #[test]
    fn every_register_goes_to_its_page() {
        let mut driver = device(Variant::B);
        block_on(driver.faults()).unwrap();
        block_on(driver.set_manual(Channel::D2, 1, 2)).unwrap();
        block_on(driver.set_animation(Channel::C0, &Animation::default())).unwrap();
        let log = log(driver);
        assert_eq!(log[0], Access::Read(0x57, 0x00, 5));
        assert_eq!(log[1], w(0x54, &[0x3F, 1]));
        assert_eq!(log[2], w(0x54, &[0x4F, 2]));
        // LED_C0's block is 0x184-0x19D.
        let Access::Write(0x55, ref frame) = log[3] else { panic!("{:?}", log[3]) };
        assert_eq!((frame[0], frame.len()), (0x84, 27));
    }

    #[test]
    fn animation_blocks_split_at_page_boundaries() {
        for ch in Channel::ALL {
            let mut driver = device(Variant::A);
            let animation = Animation::breathe(0xFF, TimeCode::Ms800, TimeCode::Ms360);
            block_on(driver.set_animation(ch, &animation)).unwrap();
            let bytes = animation.to_bytes();
            let log = log(driver);
            match ch {
                // 0x0E8-0x101: 24 registers on page 0, 2 on page 1.
                Channel::A0 => assert_eq!(
                    log,
                    [
                        w(0x50, &[[0xE8].as_slice(), &bytes[..24]].concat()),
                        w(0x51, &[[0x00].as_slice(), &bytes[24..]].concat()),
                    ]
                ),
                // 0x1EC-0x205: 20 on page 1, 6 on page 2.
                Channel::D1 => assert_eq!(
                    log,
                    [
                        w(0x51, &[[0xEC].as_slice(), &bytes[..20]].concat()),
                        w(0x52, &[[0x00].as_slice(), &bytes[20..]].concat()),
                    ]
                ),
                _ => assert_eq!(log.len(), 1, "{ch:?}"),
            }
        }
    }

    #[test]
    fn animations_read_back_across_the_page_boundary() {
        let mut driver = device(Variant::A);
        let animation = Animation {
            start_pause: TimeCode::Ms90,
            end_pause: TimeCode::Ms8050,
            repeat: PatternRepeat::times(3).unwrap(),
            aeus: AeuSet::Two(
                Aeu { pwm: [1, 2, 3, 4, 5], time: [TimeCode::Ms180, TimeCode::Ms360, TimeCode::Ms540, TimeCode::Ms800], repeat: AeuRepeat::Twice },
                Aeu { pwm: [6, 7, 8, 9, 10], time: [TimeCode::Ms1070; 4], repeat: AeuRepeat::Forever },
            ),
        };
        block_on(driver.set_animation(Channel::A0, &animation)).unwrap();
        assert_eq!(block_on(driver.animation(Channel::A0)).unwrap(), animation);
    }

    /// Ref 6.2, the datasheet's manual-mode example (9.2.3.5), byte for byte. Its three
    /// configuration writes become one burst over 0x001-0x00D carrying the same values.
    #[test]
    fn manual_mode_example() {
        let mut driver = device(Variant::A);
        block_on(driver.enable()).unwrap();

        let mut config = *driver.config();
        config.boost = BoostVoltage::from_millivolts(4500).unwrap();
        config.max_current = MaxCurrent::Ma51;
        config.drive_mode = DriveMode::tcm(&Out::ALL).unwrap();
        config.lsd_threshold = LsdThreshold::V0_65;
        block_on(driver.configure(config)).unwrap();

        block_on(driver.set_enabled(ChannelMask::MATRIX)).unwrap();
        let dc = [0xCC, 0xFF, 0xCC, 0xCC, 0xFF, 0xCC, 0xCC, 0xFF, 0xCC, 0xCC, 0xFF, 0xCC];
        block_on(driver.write_manual_dc(Channel::A0, &dc)).unwrap();
        block_on(driver.write_manual_pwm(Channel::A0, &[0xFF; 12])).unwrap();

        assert_eq!(
            log(driver),
            [
                w(0x50, &[0x00, 0x01]),
                w(0x50, &[0x01, 0x1F, 0x40, 0xE4, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x0B]),
                w(0x50, &[0x10, 0x55]),
                Access::Read(0x53, 0x00, 1),
                w(0x50, &[0x20, 0xF0, 0xFF]),
                w(0x50, &[[0x34].as_slice(), &dc].concat()),
                w(0x50, &[[0x44].as_slice(), &[0xFF; 12]].concat()),
            ]
        );
    }

    /// Ref 6.3: breathing LED_0 in direct mode.
    #[test]
    fn autonomous_mode_example() {
        let mut driver = device(Variant::A);
        block_on(driver.enable()).unwrap();

        let mut config = *driver.config();
        config.autonomous = Channel::Led0.into();
        config.exponential = Channel::Led0.into();
        block_on(driver.configure(config)).unwrap();

        block_on(driver.set_auto_dc(Channel::Led0, 0x80)).unwrap();
        let animation = Animation::breathe(0xFF, TimeCode::Ms800, TimeCode::Ms360);
        block_on(driver.set_animation(Channel::Led0, &animation)).unwrap();
        block_on(driver.set_enabled(Channel::Led0.into())).unwrap();
        block_on(driver.start()).unwrap();

        let mut block = vec![0x80, 0x00, 0x0F, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x35, 0x35, 0x01];
        block.resize(27, 0);
        assert_eq!(
            log(driver),
            [
                w(0x50, &[0x00, 0x01]),
                // Only 0x004-0x006 changed.
                w(0x50, &[0x04, 0x01, 0x00, 0x01]),
                w(0x50, &[0x10, 0x55]),
                Access::Read(0x53, 0x00, 1),
                w(0x50, &[0x50, 0x80]),
                w(0x50, &block),
                w(0x50, &[0x20, 0x01, 0x00]),
                w(0x50, &[0x11, 0xFF]),
            ]
        );
    }

    #[test]
    fn configure_writes_only_what_changed() {
        let mut driver = device(Variant::C);
        let mut config = *driver.config();
        config.lsd_threshold = LsdThreshold::V0_65;
        block_on(driver.configure(config)).unwrap();
        block_on(driver.configure(config)).unwrap();
        assert_eq!(
            log(driver),
            [
                w(0x58, &[0x0D, 0x0B]),
                w(0x58, &[0x10, 0x55]),
                Access::Read(0x5B, 0x00, 1),
                w(0x58, &[0x10, 0x55]),
                Access::Read(0x5B, 0x00, 1),
            ]
        );
    }

    #[test]
    fn configure_reports_a_rejected_configuration() {
        let mut chip = Chip::new();
        chip.regs[0x300] = tsd_config_status::CONFIG_ERR_STATUS;
        let mut driver = Lp5813::new(chip, Variant::A);
        let config = *driver.config();
        assert_eq!(block_on(driver.configure(config)), Err(Error::ConfigRejected));
    }

    #[test]
    fn channel_positions_match_the_datasheet_table() {
        // Ref 3.3, datasheet table 7-1: (anode, cathode) for A0 to D2.
        let table = [
            (0, 1), (0, 2), (0, 3),
            (1, 2), (1, 3), (1, 0),
            (2, 3), (2, 0), (2, 1),
            (3, 0), (3, 1), (3, 2),
        ];
        for (ch, (anode, cathode)) in Channel::ALL[4..].iter().zip(table) {
            assert_eq!(ch.anode(), Some(Out::ALL[anode]), "{ch:?}");
            assert_eq!(ch.cathode(), Out::ALL[cathode], "{ch:?}");
        }
        for (i, ch) in Channel::ALL[..4].iter().enumerate() {
            assert_eq!((ch.anode(), ch.cathode()), (None, Out::ALL[i]));
        }
    }

    #[test]
    fn available_channels() {
        use Channel::*;
        assert_eq!(DriveMode::direct().available_channels(), ChannelMask::DIRECT);
        for (scans, expected) in [(1, 3), (2, 6), (3, 9), (4, 12)] {
            let mode = DriveMode::tcm(&Out::ALL[..scans]).unwrap();
            assert_eq!(mode.available_channels().iter().count(), expected);
            assert_eq!(mode.available_channels() & ChannelMask::DIRECT, ChannelMask::EMPTY);
        }
        assert_eq!(
            DriveMode::tcm(&[Out::Out2]).unwrap().available_channels(),
            ChannelMask::of(&[C0, C1, C2])
        );
        // Ref 3.3's mix examples, all with OUT3 direct.
        let direct = OutMask::of(&[Out::Out3]);
        let examples: [(&[Out], &[Channel]); 3] = [
            (&[Out::Out0], &[A0, A1, Led3]),
            (&[Out::Out0, Out::Out1], &[A0, A1, B0, B2, Led3]),
            (&[Out::Out0, Out::Out1, Out::Out2], &[A0, A1, B0, B2, C1, C2, Led3]),
        ];
        for (scan, expected) in examples {
            let mode = DriveMode::mix(scan, direct).unwrap();
            assert_eq!(mode.available_channels(), ChannelMask::of(expected), "{scan:?}");
        }
    }

    #[test]
    fn drive_mode_rejects_what_the_chip_would() {
        use DriveModeError::*;
        assert_eq!(DriveMode::tcm(&[]), Err(ScanLineCount));
        assert_eq!(DriveMode::tcm(&[Out::Out1, Out::Out1]), Err(RepeatedScanLine));
        let direct = OutMask::of(&[Out::Out3]);
        assert_eq!(DriveMode::mix(&Out::ALL, direct), Err(ScanLineCount));
        assert_eq!(DriveMode::mix(&[Out::Out0], OutMask::EMPTY), Err(NoDirectOutputs));
        assert_eq!(DriveMode::mix(&[Out::Out3], direct), Err(DirectOutputIsScanLine));
    }

    #[test]
    fn drive_mode_encoding() {
        let bytes = |drive_mode| DeviceConfig { drive_mode, ..Default::default() }.to_bytes();
        let tcm4 = bytes(DriveMode::tcm(&Out::ALL).unwrap());
        assert_eq!((tcm4[1], tcm4[2]), (0x40, 0xE4));
        let mix = bytes(DriveMode::mix(&[Out::Out0], OutMask::of(&[Out::Out3])).unwrap());
        assert_eq!((mix[1], mix[2]), (0x58, 0xE4));
        // Scan OUT2 then OUT0; the unused slots take OUT1 and OUT3.
        let reordered = bytes(DriveMode::tcm(&[Out::Out2, Out::Out0]).unwrap());
        assert_eq!((reordered[1], reordered[2]), (0x20, 0b11_01_00_10));
    }

    #[test]
    fn default_config_is_the_reset_image() {
        assert_eq!(DeviceConfig::default().to_bytes(), DEV_CONFIG_RESET_IMAGE);
        assert_eq!(DeviceConfig::from_bytes(&DEV_CONFIG_RESET_IMAGE), Some(DeviceConfig::default()));
    }

    #[test]
    fn config_round_trips() {
        let mut phase = [PhaseAlign::Forward; 16];
        phase[1] = PhaseAlign::Middle;
        phase[14] = PhaseAlign::Backward;
        let config = DeviceConfig {
            boost: BoostVoltage::MAX,
            max_current: MaxCurrent::Ma51,
            pwm_frequency: PwmFrequency::Khz12,
            drive_mode: DriveMode::mix(&[Out::Out2, Out::Out0], OutMask::of(&[Out::Out1, Out::Out3])).unwrap(),
            autonomous: ChannelMask::from_bits(0x8421),
            exponential: ChannelMask::from_bits(0x1248),
            phase,
            blank_time: BlankTime::Us1_7,
            sync: SyncMode::Output,
            deghost: Deghost::Enabled { window: ClampWindow::SinkOff, voltage: ClampVoltage::Minus1_5V },
            lod_action: LodAction::Report,
            lsd_action: LsdAction::AllOff,
            lsd_threshold: LsdThreshold::V0_45,
        };
        let bytes = config.to_bytes();
        assert_eq!(bytes[0], 25 << 1 | 1);
        assert_eq!(bytes[7], 0b00_00_10_00); // LED_1 middle
        assert_eq!(bytes[10], 0b00_11_00_00); // LED_D1 backward
        assert_eq!(bytes[11], 0x06);
        assert_eq!(bytes[12], 0b10_1_0_0_1_01);
        assert_eq!(DeviceConfig::from_bytes(&bytes), Some(config));

        let disabled = DeviceConfig { deghost: Deghost::Disabled, ..Default::default() };
        assert_eq!(disabled.to_bytes()[12], 0x18);
        assert_eq!(DeviceConfig::from_bytes(&disabled.to_bytes()), Some(disabled));
    }

    #[test]
    fn resync_adopts_the_chips_configuration() {
        let mut config = DeviceConfig::default();
        config.drive_mode = DriveMode::tcm(&[Out::Out1, Out::Out3]).unwrap();
        config.boost = BoostVoltage::from_decivolts(42).unwrap();
        let mut chip = Chip::new();
        chip.regs[0x001..0x00E].copy_from_slice(&config.to_bytes());
        chip.regs[0x020..0x022].copy_from_slice(&[0x80, 0x01]);

        let mut driver = Lp5813::new(chip, Variant::A);
        block_on(driver.resync()).unwrap();
        assert_eq!(driver.config(), &config);
        assert_eq!(driver.enabled(), ChannelMask::of(&[Channel::B0, Channel::B1]));

        // A mode that is not a valid combination is reported, not guessed at.
        let mut chip = Chip::new();
        chip.regs[0x002] = 0x20;
        chip.regs[0x003] = 0x00; // both scan slots OUT0
        let mut driver = Lp5813::new(chip, Variant::A);
        assert_eq!(block_on(driver.resync()), Err(Error::Unrecognised));
    }

    #[test]
    fn enables_are_checked_against_the_drive_mode() {
        let mut driver = device(Variant::A);
        assert_eq!(
            block_on(driver.enable_channels(ChannelMask::of(&[Channel::Led1, Channel::A0]))),
            Err(Error::ChannelUnavailable(Channel::A0))
        );
        assert_eq!(
            block_on(driver.set_enabled(ChannelMask::of(&[Channel::B2]))),
            Err(Error::ChannelUnavailable(Channel::B2))
        );
        block_on(driver.enable_channels(Channel::Led1.into())).unwrap();
        block_on(driver.enable_channels(Channel::Led3.into())).unwrap();
        block_on(driver.disable_channels(Channel::Led1.into())).unwrap();
        assert_eq!(
            log(driver),
            [w(0x50, &[0x20, 0x02, 0x00]), w(0x50, &[0x20, 0x0A, 0x00]), w(0x50, &[0x20, 0x08, 0x00])]
        );
    }

    #[test]
    fn channel_runs_stop_at_the_last_channel() {
        let mut driver = device(Variant::A);
        assert_eq!(block_on(driver.write_manual_dc(Channel::D2, &[1, 2])), Err(Error::OutOfRange));
        block_on(driver.write_auto_dc(Channel::D1, &[1, 2])).unwrap();
        assert_eq!(log(driver), [w(0x50, &[0x5E, 1, 2])]);
    }

    #[test]
    fn probe_recognises_a_reset_chip() {
        let mut chip = Chip::new();
        chip.regs[0x003] = 0x1B; // left configured by someone else
        let mut driver = Lp5813::new(chip, Variant::D);
        assert!(block_on(driver.probe()).unwrap());
        assert_eq!(log(driver)[0], w(0x5C, &[0x23, 0x66]));

        // Something at the address that ignores the reset.
        struct Other;
        impl ErrorType for Other {
            type Error = Infallible;
        }
        impl I2c for Other {
            async fn transaction(&mut self, _: u8, operations: &mut [Operation<'_>]) -> Result<(), Infallible> {
                if let [_, Operation::Read(buf)] = operations {
                    buf.fill(0xFF);
                }
                Ok(())
            }
        }
        assert!(!block_on(Lp5813::new(Other, Variant::D).probe()).unwrap());
    }

    #[test]
    fn reset_accepts_the_arbitration_loss_its_own_key_causes() {
        let mut chip = Chip::new();
        chip.reset_write = ResetWrite::ResetsThenLosesArbitration;
        let mut driver = Lp5813::new(chip, Variant::A);
        block_on(driver.enable()).unwrap();
        block_on(driver.reset()).unwrap();
        // Checked, not assumed: `chip_en` is read back, and a chip that is still enabled
        // did not reset.
        assert_eq!(log(driver)[1..], [w(0x50, &[0x23, 0x66]), Access::Read(0x50, 0x00, 1)]);
    }

    #[test]
    fn a_lost_reset_is_still_an_error() {
        let mut chip = Chip::new();
        chip.reset_write = ResetWrite::LostWithoutReset;
        let mut driver = Lp5813::new(chip, Variant::A);
        block_on(driver.enable()).unwrap();
        assert_eq!(block_on(driver.reset()), Err(Error::I2c(ErrorKind::ArbitrationLoss)));
    }

    #[test]
    fn a_broadcast_reset_accepts_the_arbitration_loss_unchecked() {
        let mut chip = Chip::new();
        chip.reset_write = ResetWrite::ResetsThenLosesArbitration;
        let mut driver = Lp5813::broadcast(chip);
        block_on(driver.reset()).unwrap();
        // Nothing to read back from the broadcast address.
        assert_eq!(log(driver), [w(0x6C, &[0x23, 0x66])]);
    }

    #[test]
    fn faults_decode_every_flag() {
        let mut chip = Chip::new();
        chip.regs[0x300..0x305].copy_from_slice(&[0x02, 0x10, 0x80, 0x00, 0x01]);
        let mut driver = Lp5813::new(chip, Variant::A);
        let faults = block_on(driver.faults()).unwrap();
        assert_eq!(
            faults,
            Faults {
                thermal: true,
                config_error: false,
                open: ChannelMask::of(&[Channel::A0, Channel::D2]),
                short: ChannelMask::of(&[Channel::B1]),
            }
        );
        block_on(driver.clear_faults(FaultClear::ALL)).unwrap();
        block_on(driver.clear_faults(FaultClear { short: true, ..Default::default() })).unwrap();
        let log = log(driver);
        assert_eq!(log[1..], [w(0x50, &[0x22, 0x07]), w(0x50, &[0x22, 0x02])]);
    }

    #[test]
    fn snapshot_pauses_reads_once_and_resumes() {
        let mut chip = Chip::new();
        chip.regs[0x305] = 0x42;
        chip.regs[0x314] = 0x99;
        chip.regs[0x315] = 1 << 3 | 0; // LED_1 in AEU1, LED_0 in the start pause
        chip.regs[0x31C] = 4 << 3 | 3; // D2 in the end pause, D1 in AEU3
        let mut driver = Lp5813::new(chip, Variant::A);
        let snapshot = block_on(driver.snapshot()).unwrap();
        assert_eq!((snapshot.pwm[0], snapshot.pwm[15]), (0x42, 0x99));
        assert_eq!(snapshot.phase[0], AnimationPhase::StartPause);
        assert_eq!(snapshot.phase[1], AnimationPhase::Aeu1);
        assert_eq!(snapshot.phase[2], AnimationPhase::Idle(7));
        assert_eq!(snapshot.phase[14], AnimationPhase::Aeu3);
        assert_eq!(snapshot.phase[15], AnimationPhase::EndPause);
        assert_eq!(block_on(driver.animation_phase(Channel::D2)).unwrap(), AnimationPhase::EndPause);
        assert_eq!(block_on(driver.auto_pwm(Channel::D2)).unwrap(), 0x99);
        let log = log(driver);
        assert_eq!(
            log[..3],
            [w(0x50, &[0x13, 0x33]), Access::Read(0x53, 0x05, 24), w(0x50, &[0x14, 0xCC])]
        );
    }

    #[test]
    fn broadcast_only_writes() {
        let mut all = Lp5813::broadcast(Chip::new());
        block_on(all.configure_all(&DeviceConfig::default())).unwrap();
        block_on(all.set_enabled(ChannelMask::ALL)).unwrap();
        block_on(all.set_animation(Channel::D1, &Animation::default())).unwrap();
        block_on(all.start()).unwrap();
        let log = log(all);
        assert_eq!(log[0], w(0x6C, &[[0x01].as_slice(), &DEV_CONFIG_RESET_IMAGE].concat()));
        assert_eq!(log[1], w(0x6C, &[0x10, 0x55]));
        assert_eq!(log[2], w(0x6C, &[0x20, 0xFF, 0xFF]));
        assert!(matches!(&log[3], Access::Write(0x6D, f) if f[0] == 0xEC && f.len() == 21));
        assert!(matches!(&log[4], Access::Write(0x6E, f) if f[0] == 0x00 && f.len() == 7));
        assert_eq!(log[5], w(0x6C, &[0x11, 0xFF]));
    }

    #[test]
    fn animation_encoding() {
        let animation = Animation {
            start_pause: TimeCode::Ms2060,
            end_pause: TimeCode::Ms90,
            repeat: PatternRepeat::times(14).unwrap(),
            aeus: AeuSet::Three(
                Aeu { pwm: [1, 2, 3, 4, 5], time: [TimeCode::Ms90, TimeCode::Ms180, TimeCode::Ms360, TimeCode::Ms540], repeat: AeuRepeat::Zero },
                Aeu { pwm: [6; 5], time: [TimeCode::Ms8050; 4], repeat: AeuRepeat::Once },
                Aeu { pwm: [7; 5], time: [TimeCode::Ms0; 4], repeat: AeuRepeat::Forever },
            ),
        };
        let b = animation.to_bytes();
        assert_eq!(&b[..2], &[0x81, 0x2E]);
        assert_eq!(&b[2..10], &[1, 2, 3, 4, 5, 0x21, 0x43, 0x00]);
        assert_eq!(&b[10..18], &[6, 6, 6, 6, 6, 0xFF, 0xFF, 0x01]);
        assert_eq!(&b[18..26], &[7, 7, 7, 7, 7, 0x00, 0x00, 0x03]);
        assert_eq!(Animation::from_bytes(&b), animation);

        let one = Animation::breathe(0x80, TimeCode::Ms540, TimeCode::Ms0).to_bytes();
        assert_eq!(one[1], 0x0F);
        assert_eq!(&one[10..], &[0; 16]);
    }

    #[test]
    fn time_codes() {
        assert_eq!(TimeCode::nearest(0), TimeCode::Ms0);
        assert_eq!(TimeCode::nearest(1000), TimeCode::Ms1070);
        assert_eq!(TimeCode::nearest(u16::MAX), TimeCode::Ms8050);
        assert_eq!(TimeCode::at_least(801), Some(TimeCode::Ms1070));
        assert_eq!(TimeCode::at_least(8051), None);
        for code in TimeCode::ALL {
            assert_eq!(TimeCode::from_code(code.code()), code);
            assert_eq!(TimeCode::nearest(code.typical_ms()), code);
        }
        assert_eq!(BoostVoltage::from_millivolts(4550), None);
        assert_eq!(BoostVoltage::from_millivolts(2900), None);
        assert_eq!(BoostVoltage::from_millivolts(5500), Some(BoostVoltage::MAX));
        assert_eq!(BoostVoltage::MAX.millivolts(), 5500);
    }

    #[test]
    fn builder_reproduces_breathe() {
        let built = AnimationBuilder::starting_at(0)
            .fade_to(255, TimeCode::Ms800)
            .hold(TimeCode::Ms360)
            .fade_to(0, TimeCode::Ms800)
            .hold(TimeCode::Ms360)
            .build();
        assert_eq!(built, Ok(Animation::breathe(255, TimeCode::Ms800, TimeCode::Ms360)));
    }

    #[test]
    fn builder_continues_each_aeu_where_the_last_ended() {
        use TimeCode::*;
        let built = AnimationBuilder::starting_at(10)
            .fade_to(20, Ms90)
            .fade_to(30, Ms180)
            .fade_to(40, Ms360)
            .fade_to(50, Ms540)
            .fade_to(60, Ms800)
            .start_pause(Ms1070)
            .end_pause(Ms2060)
            .repeat(PatternRepeat::times(2).unwrap())
            .build()
            .unwrap();
        let once = |pwm, time| Aeu { pwm, time, repeat: AeuRepeat::Once };
        assert_eq!(
            built,
            Animation {
                start_pause: Ms1070,
                end_pause: Ms2060,
                repeat: PatternRepeat::times(2).unwrap(),
                aeus: AeuSet::Two(
                    once([10, 20, 30, 40, 50], [Ms90, Ms180, Ms360, Ms540]),
                    once([50, 60, 60, 60, 60], [Ms800, Ms0, Ms0, Ms0]),
                ),
            }
        );
    }

    #[test]
    fn builder_holds_twelve_segments() {
        let twelve = (0..12).fold(AnimationBuilder::starting_at(0), |b, i| b.fade_to(i * 20, TimeCode::Ms90));
        let Ok(Animation { aeus: AeuSet::Three(_, _, last), .. }) = twelve.build() else {
            panic!("{:?}", twelve.build())
        };
        assert_eq!(last.pwm, [140, 160, 180, 200, 220]);
        assert_eq!(twelve.fade_to(0, TimeCode::Ms90).build(), Err(PatternError::TooManySegments));
        assert_eq!(AnimationBuilder::starting_at(0).build(), Err(PatternError::Empty));
    }

    #[test]
    fn jump_is_a_skipped_slope() {
        let built = AnimationBuilder::starting_at(0).jump_to(200).hold(TimeCode::Ms540).build().unwrap();
        let AeuSet::One(aeu) = built.aeus else { panic!() };
        assert_eq!(aeu.pwm, [0, 200, 200, 200, 200]);
        assert_eq!(aeu.time, [TimeCode::Ms0, TimeCode::Ms540, TimeCode::Ms0, TimeCode::Ms0]);
    }

    #[test]
    fn rgb_animations_share_their_timing() {
        let built = RgbAnimationBuilder::starting_at(Rgb::BLACK)
            .fade_to(Rgb::new(255, 128, 0), TimeCode::Ms540)
            .hold(TimeCode::Ms1070)
            .fade_to(Rgb::new(0, 0, 255), TimeCode::Ms2060)
            .fade_to(Rgb::WHITE, TimeCode::Ms90)
            .fade_to(Rgb::BLACK, TimeCode::Ms90)
            .build()
            .unwrap();
        let [r, g, b] = [built.red, built.green, built.blue].map(|a| a.to_bytes());
        // Pause, playback, then per AEU: 5 PWM points, T12, T34, playback.
        for offset in [0, 1, 7, 8, 9, 15, 16, 17] {
            assert_eq!((r[offset], g[offset]), (b[offset], b[offset]), "offset {offset}");
        }
        assert_eq!(&r[2..7], &[0, 255, 255, 0, 255]);
        assert_eq!(&g[2..7], &[0, 128, 128, 0, 255]);
        assert_eq!(&b[2..7], &[0, 0, 0, 255, 255]);
    }

    #[test]
    fn common_anode_layout() {
        let layout = RgbLayout::common_anode([Color::Green, Color::Red, Color::Blue]).unwrap();
        assert_eq!(
            layout.leds()[2],
            RgbLed { red: Channel::C1, green: Channel::C0, blue: Channel::C2 }
        );
        assert_eq!(layout.channels(), ChannelMask::MATRIX);
        assert_eq!(
            RgbLayout::common_anode([Color::Red, Color::Blue, Color::Red]),
            Err(LayoutError::RepeatedColor(Color::Red))
        );
        let a = RgbLed { red: Channel::A0, green: Channel::A1, blue: Channel::A2 };
        let b = RgbLed { red: Channel::B0, green: Channel::A1, blue: Channel::B2 };
        assert_eq!(RgbLayout::new([a, b]), Err(LayoutError::SharedChannel(Channel::A1)));
    }

    /// Four common-anode LEDs on a chip already configured for 4-scan TCM.
    fn rgb_leds() -> Lp5813Rgb<Chip> {
        let mut chip = device(Variant::A);
        let mut config = *chip.config();
        config.drive_mode = DriveMode::tcm(&Out::ALL).unwrap();
        block_on(chip.configure(config)).unwrap();
        let layout = RgbLayout::common_anode([Color::Green, Color::Red, Color::Blue]).unwrap();
        Lp5813Rgb::new(chip, layout)
    }

    /// Everything after the setup `rgb_leds` does: a config write, the update, the check.
    fn rgb_log<const N: usize>(leds: Lp5813Rgb<Chip, N>) -> Vec<Access> {
        log(leds.into_inner()).split_off(3)
    }

    #[test]
    fn colours_are_one_burst_per_run() {
        let mut leds = rgb_leds();
        block_on(leds.set_color(2, Rgb::new(1, 2, 3))).unwrap();
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9), Rgb::new(10, 11, 12)];
        block_on(leds.set_colors(&colors)).unwrap();
        assert_eq!(block_on(leds.set_color(4, Rgb::WHITE)), Err(Error::OutOfRange));
        assert_eq!(
            rgb_log(leds),
            [
                // C0 green, C1 red, C2 blue.
                w(0x50, &[0x4A, 2, 1, 3]),
                w(0x50, &[0x44, 2, 1, 3, 5, 4, 6, 8, 7, 9, 11, 10, 12]),
            ]
        );

        // Scattered dies: a burst for each consecutive run, here A1-A2, and one for LED_0.
        let led = RgbLed { red: Channel::A2, green: Channel::Led0, blue: Channel::A1 };
        let mut leds = Lp5813Rgb::new(device(Variant::A), RgbLayout::new([led]).unwrap());
        block_on(leds.set_color(0, Rgb::new(1, 2, 3))).unwrap();
        assert_eq!(log(leds.into_inner()), [w(0x50, &[0x40, 2]), w(0x50, &[0x45, 3, 1])]);
    }

    #[test]
    fn currents_are_balance_times_brightness_in_both_modes() {
        let mut leds = rgb_leds();
        block_on(leds.enable()).unwrap();
        block_on(leds.set_balance(Rgb::new(255, 204, 0))).unwrap();
        block_on(leds.set_brightness(1, 128)).unwrap();
        let white = [0xFF; 12];
        let balanced = [204, 255, 0, 204, 255, 0, 204, 255, 0, 204, 255, 0];
        let with = |reg: u8, values: &[u8]| w(0x50, &[[reg].as_slice(), values].concat());
        assert_eq!(
            rgb_log(leds),
            [
                w(0x50, &[0x20, 0xF0, 0xFF]),
                with(0x34, &white),
                with(0x54, &white),
                with(0x34, &balanced),
                with(0x54, &balanced),
                // 204 * 128 / 255 = 102.4, 255 * 128 / 255 = 128.
                with(0x37, &[102, 128, 0]),
                with(0x57, &[102, 128, 0]),
            ]
        );
    }

    #[test]
    fn enabling_an_unlit_layout_writes_nothing() {
        let layout = RgbLayout::common_anode([Color::Green, Color::Red, Color::Blue]).unwrap();
        let mut leds = Lp5813Rgb::new(device(Variant::A), layout);
        assert_eq!(block_on(leds.enable()), Err(Error::ChannelUnavailable(Channel::A0)));
        assert_eq!(log(leds.into_inner()), []);
    }

    #[test]
    fn rgb_animation_and_autonomy() {
        let mut leds = rgb_leds();
        let animation = RgbAnimationBuilder::starting_at(Rgb::BLACK)
            .fade_to(Rgb::new(10, 20, 30), TimeCode::Ms540)
            .build()
            .unwrap();
        block_on(leds.set_animation(1, &animation)).unwrap();
        block_on(leds.start()).unwrap();
        let log = rgb_log(leds);
        // B1 red at 0x150, B0 green at 0x136, B2 blue at 0x16A: all on page 1.
        let firsts: Vec<_> = log[..3].iter().map(|a| match a {
            Access::Write(address, frame) => (*address, frame[0], frame[3]),
            other => panic!("{other:?}"),
        }).collect();
        assert_eq!(firsts, [(0x51, 0x50, 0), (0x51, 0x36, 0), (0x51, 0x6A, 0)]);
        assert_eq!(
            log[3..],
            [
                // B0, B1, B2 are channels 7, 8, 9.
                w(0x50, &[0x04, 0x80, 0x03]),
                w(0x50, &[0x10, 0x55]),
                Access::Read(0x53, 0x00, 1),
                w(0x50, &[0x11, 0xFF]),
            ]
        );
    }

    #[test]
    fn the_last_call_decides_the_mode() {
        let mut leds = rgb_leds();
        let animation = RgbAnimationBuilder::starting_at(Rgb::BLACK)
            .fade_to(Rgb::WHITE, TimeCode::Ms540)
            .build()
            .unwrap();
        block_on(leds.set_animation(0, &animation)).unwrap();
        // Already animated: no second configuration update.
        block_on(leds.set_animation(0, &animation)).unwrap();
        block_on(leds.set_curve(0, Curve::Exponential)).unwrap();
        block_on(leds.set_curve(0, Curve::Exponential)).unwrap();
        block_on(leds.set_color(0, Rgb::new(1, 2, 3))).unwrap();
        // Already manual: one write.
        block_on(leds.set_color(0, Rgb::new(4, 5, 6))).unwrap();
        let log = rgb_log(leds);
        let config = |bytes: &[u8]| [w(0x50, bytes), w(0x50, &[0x10, 0x55]), Access::Read(0x53, 0x00, 1)];
        // Longer than any configuration write; the shortest is A0's two-register tail.
        let is_block = |a: &Access| matches!(a, Access::Write(0x50 | 0x51, f) if f.len() >= 3);
        // Each animation is four transfers: red on A1, green on A0 (which straddles a page),
        // blue on A2. A0-A2 are channels 4-6, bits 0x70 of the low register.
        assert!(log[0..4].iter().all(is_block));
        assert_eq!(log[4..7], config(&[0x04, 0x70]));
        assert!(log[7..11].iter().all(is_block));
        assert_eq!(log[11..14], config(&[0x06, 0x70]));
        // The colour goes out before the mode changes, so the LED never shows a stale one.
        assert_eq!(log[14], w(0x50, &[0x44, 2, 1, 3]));
        assert_eq!(log[15..18], config(&[0x04, 0x00]));
        assert_eq!(log[18..], [w(0x50, &[0x44, 5, 4, 6])]);
    }

    #[test]
    fn faults_are_attributed_to_leds() {
        // C1 open, A0 short.
        let mut chip = Chip::new();
        chip.regs[0x301..0x305].copy_from_slice(&[0x00, 0x08, 0x10, 0x00]);
        let layout = RgbLayout::common_anode([Color::Green, Color::Red, Color::Blue]).unwrap();
        let mut leds = Lp5813Rgb::new(Lp5813::new(chip, Variant::A), layout);
        let faults = block_on(leds.faults()).unwrap();
        assert_eq!(faults.open, [false, false, true, false]);
        assert_eq!(faults.short, [true, false, false, false]);
    }

    #[cfg(feature = "embedded-graphics")]
    #[test]
    fn converts_to_and_from_rgb888() {
        use embedded_graphics_core::pixelcolor::Rgb888;
        assert_eq!(Rgb::from(Rgb888::new(1, 2, 3)), Rgb::new(1, 2, 3));
        assert_eq!(Rgb888::from(Rgb::new(1, 2, 3)), Rgb888::new(1, 2, 3));
    }

    #[cfg(feature = "rgb")]
    #[test]
    fn converts_to_and_from_rgb8() {
        assert_eq!(Rgb::from(::rgb::RGB8::new(1, 2, 3)), Rgb::new(1, 2, 3));
        assert_eq!(::rgb::RGB8::from(Rgb::new(1, 2, 3)), ::rgb::RGB8::new(1, 2, 3));
    }
}
