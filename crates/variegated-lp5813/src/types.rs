//! Channels, drive topology and the device configuration.

use core::ops::{BitAnd, BitOr, BitOrAssign, Not};

use crate::registers::{
    CHIP_ADDRESS_BASE, DEV_CONFIG_2_RESET, DEV_CONFIG_12_RESET, DEV_CONFIG_LEN, dev_config_0, dev_config_1,
    dev_config_11, dev_config_12, phase_align_shift,
};

/// The orderable variant, which fixes the chip's I2C address.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Variant {
    /// LP5813A: 7-bit addresses 0x50-0x53.
    A = 0,
    /// LP5813B: 7-bit addresses 0x54-0x57.
    B = 1,
    /// LP5813C: 7-bit addresses 0x58-0x5B.
    C = 2,
    /// LP5813D: 7-bit addresses 0x5C-0x5F.
    D = 3,
}

impl Variant {
    /// The five-bit chip address carried in the top of the I2C address byte.
    pub const fn chip_address(self) -> u8 {
        CHIP_ADDRESS_BASE | self as u8
    }

    /// The four 7-bit I2C addresses the chip answers on, one per register page. All four are
    /// taken, which matters when planning a bus: 0x50-0x57 is also where 24-series EEPROMs
    /// live.
    pub const fn i2c_addresses(self) -> [u8; 4] {
        let base = self.chip_address() << 2;
        [base, base + 1, base + 2, base + 3]
    }
}

/// One of the four OUT pins. Each is both a current sink and a high-side scan switch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Out {
    /// OUT0.
    Out0 = 0,
    /// OUT1.
    Out1 = 1,
    /// OUT2.
    Out2 = 2,
    /// OUT3.
    Out3 = 3,
}

impl Out {
    /// All four, in pin order.
    pub const ALL: [Out; 4] = [Out::Out0, Out::Out1, Out::Out2, Out::Out3];

    /// The pin number.
    pub const fn index(self) -> usize {
        self as usize
    }

    const fn from_index(i: usize) -> Out {
        Out::ALL[i % 4]
    }
}

/// A set of OUT pins.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct OutMask(u8);

impl OutMask {
    /// No pins.
    pub const EMPTY: OutMask = OutMask(0);

    /// The set holding exactly `outs`.
    pub const fn of(outs: &[Out]) -> OutMask {
        let mut bits = 0;
        let mut i = 0;
        while i < outs.len() {
            bits |= 1 << outs[i].index();
            i += 1;
        }
        OutMask(bits)
    }

    /// Whether `out` is in the set.
    pub const fn contains(self, out: Out) -> bool {
        self.0 & (1 << out.index()) != 0
    }

    /// Whether the set is empty.
    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }

    /// Bit n set = OUTn in the set. This is the `mix_sel_led` encoding.
    pub const fn bits(self) -> u8 {
        self.0
    }
}

/// One LED position, addressed the way the datasheet names it.
///
/// `Led0` to `Led3` are direct-drive LEDs: anode on VOUT, cathode on OUT0 to OUT3. The
/// matrix LEDs `A0` to `D2` are named by anode and cathode: the letter is the OUT carrying
/// the anode (A = OUT0 ... D = OUT3), and the digit counts the other three OUTs, starting
/// from the one after the anode, as the cathode. So `B2` has its anode on OUT1 and its
/// cathode on OUT0. TI recommends putting red LEDs on the `x1` positions.
///
/// The discriminant is the channel index every per-LED register is laid out by.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Channel {
    /// Direct drive, cathode on OUT0.
    Led0 = 0,
    /// Direct drive, cathode on OUT1.
    Led1 = 1,
    /// Direct drive, cathode on OUT2.
    Led2 = 2,
    /// Direct drive, cathode on OUT3.
    Led3 = 3,
    /// Anode OUT0, cathode OUT1.
    A0 = 4,
    /// Anode OUT0, cathode OUT2.
    A1 = 5,
    /// Anode OUT0, cathode OUT3.
    A2 = 6,
    /// Anode OUT1, cathode OUT2.
    B0 = 7,
    /// Anode OUT1, cathode OUT3.
    B1 = 8,
    /// Anode OUT1, cathode OUT0.
    B2 = 9,
    /// Anode OUT2, cathode OUT3.
    C0 = 10,
    /// Anode OUT2, cathode OUT0.
    C1 = 11,
    /// Anode OUT2, cathode OUT1.
    C2 = 12,
    /// Anode OUT3, cathode OUT0.
    D0 = 13,
    /// Anode OUT3, cathode OUT1.
    D1 = 14,
    /// Anode OUT3, cathode OUT2.
    D2 = 15,
}

impl Channel {
    /// All sixteen, in index order.
    pub const ALL: [Channel; 16] = [
        Channel::Led0,
        Channel::Led1,
        Channel::Led2,
        Channel::Led3,
        Channel::A0,
        Channel::A1,
        Channel::A2,
        Channel::B0,
        Channel::B1,
        Channel::B2,
        Channel::C0,
        Channel::C1,
        Channel::C2,
        Channel::D0,
        Channel::D1,
        Channel::D2,
    ];

    /// The channel index, 0 to 15.
    pub const fn index(self) -> usize {
        self as usize
    }

    /// The channel with index `i`, if there is one.
    pub const fn from_index(i: usize) -> Option<Channel> {
        if i < 16 { Some(Channel::ALL[i]) } else { None }
    }

    /// Whether this is a direct-drive LED (`Led0` to `Led3`).
    pub const fn is_direct(self) -> bool {
        self.index() < 4
    }

    /// The OUT carrying the anode, or `None` for a direct-drive LED, whose anode is on VOUT.
    pub const fn anode(self) -> Option<Out> {
        if self.is_direct() {
            None
        } else {
            Some(Out::from_index((self.index() - 4) / 3))
        }
    }

    /// The OUT carrying the cathode, which is the current sink.
    pub const fn cathode(self) -> Out {
        if self.is_direct() {
            Out::from_index(self.index())
        } else {
            let anode = (self.index() - 4) / 3;
            let digit = (self.index() - 4) % 3;
            Out::from_index(anode + 1 + digit)
        }
    }
}

/// A set of channels. Bit *i* is channel *i*, so the two little-endian bytes of the mask are
/// exactly the chip's low and high bitmask registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ChannelMask(u16);

impl ChannelMask {
    /// No channels.
    pub const EMPTY: ChannelMask = ChannelMask(0);
    /// Every channel.
    pub const ALL: ChannelMask = ChannelMask(0xFFFF);
    /// `Led0` to `Led3`.
    pub const DIRECT: ChannelMask = ChannelMask(0x000F);
    /// `A0` to `D2`.
    pub const MATRIX: ChannelMask = ChannelMask(0xFFF0);

    /// The set holding exactly `channels`.
    pub const fn of(channels: &[Channel]) -> ChannelMask {
        let mut bits = 0;
        let mut i = 0;
        while i < channels.len() {
            bits |= 1 << channels[i].index();
            i += 1;
        }
        ChannelMask(bits)
    }

    /// The set with bit *i* standing for channel *i*.
    pub const fn from_bits(bits: u16) -> ChannelMask {
        ChannelMask(bits)
    }

    /// Bit *i* set = channel *i* in the set.
    pub const fn bits(self) -> u16 {
        self.0
    }

    /// The low and high bitmask register values.
    pub const fn to_le_bytes(self) -> [u8; 2] {
        self.0.to_le_bytes()
    }

    /// The set a low and high bitmask register pair describes.
    pub const fn from_le_bytes(bytes: [u8; 2]) -> ChannelMask {
        ChannelMask(u16::from_le_bytes(bytes))
    }

    /// Whether `ch` is in the set.
    pub const fn contains(self, ch: Channel) -> bool {
        self.0 & (1 << ch.index()) != 0
    }

    /// Whether the set is empty.
    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }

    /// The lowest-indexed channel in the set.
    pub const fn first(self) -> Option<Channel> {
        if self.0 == 0 {
            None
        } else {
            Channel::from_index(self.0.trailing_zeros() as usize)
        }
    }

    /// The channels in the set, in index order.
    pub fn iter(self) -> impl Iterator<Item = Channel> {
        Channel::ALL.into_iter().filter(move |ch| self.contains(*ch))
    }
}

impl From<Channel> for ChannelMask {
    fn from(ch: Channel) -> Self {
        ChannelMask(1 << ch.index())
    }
}

impl BitOr for ChannelMask {
    type Output = ChannelMask;
    fn bitor(self, rhs: ChannelMask) -> ChannelMask {
        ChannelMask(self.0 | rhs.0)
    }
}

impl BitOrAssign for ChannelMask {
    fn bitor_assign(&mut self, rhs: ChannelMask) {
        self.0 |= rhs.0;
    }
}

impl BitAnd for ChannelMask {
    type Output = ChannelMask;
    fn bitand(self, rhs: ChannelMask) -> ChannelMask {
        ChannelMask(self.0 & rhs.0)
    }
}

impl Not for ChannelMask {
    type Output = ChannelMask;
    fn not(self) -> ChannelMask {
        ChannelMask(!self.0)
    }
}

/// Why a [`DriveMode`] could not be built.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DriveModeError {
    /// Too few or too many scan lines: TCM takes 1 to 4, mix 1 to 3.
    ScanLineCount,
    /// An OUT appears twice in the scan order.
    RepeatedScanLine,
    /// Mix mode needs at least one direct-drive OUT.
    NoDirectOutputs,
    /// An OUT is both a scan line and a direct-drive output.
    DirectOutputIsScanLine,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
enum Topology {
    Direct,
    Tcm,
    Mix,
}

/// How the four OUTs are wired: `led_mode`, `scan_order` and `mix_sel_led` together.
///
/// Built only through constructors that reject every combination the chip would flag with
/// `config_err_status`, so a `DriveMode` that exists is one the chip accepts, as far as the
/// documentation says.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DriveMode {
    topology: Topology,
    /// The scan order, with the first `scans` entries in use and the rest filled with the
    /// unused OUTs in pin order, so all four slots are distinct and equality is well-defined.
    order: [Out; 4],
    scans: u8,
    direct: OutMask,
}

impl DriveMode {
    /// Up to four LEDs, anodes on VOUT and cathodes on OUT0 to OUT3. The reset state.
    pub const fn direct() -> DriveMode {
        DriveMode { topology: Topology::Direct, order: Out::ALL, scans: 0, direct: OutMask::EMPTY }
    }

    /// Time-cross-multiplexing with `scan_order.len()` scan lines, switched in that order.
    /// Up to three LEDs per scan line.
    pub const fn tcm(scan_order: &[Out]) -> Result<DriveMode, DriveModeError> {
        match fill_order(scan_order, 4) {
            Ok(order) => Ok(DriveMode {
                topology: Topology::Tcm,
                order,
                scans: scan_order.len() as u8,
                direct: OutMask::EMPTY,
            }),
            Err(e) => Err(e),
        }
    }

    /// TCM on `scan_order`, with the OUTs in `direct` driving a direct LED each instead.
    /// Matrix positions whose cathode lands on a direct OUT are unavailable.
    pub const fn mix(scan_order: &[Out], direct: OutMask) -> Result<DriveMode, DriveModeError> {
        let order = match fill_order(scan_order, 3) {
            Ok(order) => order,
            Err(e) => return Err(e),
        };
        if direct.is_empty() {
            return Err(DriveModeError::NoDirectOutputs);
        }
        if OutMask::of(scan_order).bits() & direct.bits() != 0 {
            return Err(DriveModeError::DirectOutputIsScanLine);
        }
        Ok(DriveMode { topology: Topology::Mix, order, scans: scan_order.len() as u8, direct })
    }

    /// The scan lines in switching order. Empty in direct mode.
    pub fn scan_order(&self) -> &[Out] {
        &self.order[..self.scans as usize]
    }

    /// The direct-drive OUTs. Empty except in mix mode.
    pub const fn direct_outputs(&self) -> OutMask {
        self.direct
    }

    /// Whether this is direct drive.
    pub const fn is_direct(&self) -> bool {
        matches!(self.topology, Topology::Direct)
    }

    /// Whether this is mix drive.
    pub const fn is_mix(&self) -> bool {
        matches!(self.topology, Topology::Mix)
    }

    /// The channels this wiring can light.
    ///
    /// Direct mode: `Led0` to `Led3`. TCM: matrix LEDs whose anode is a scan line. Mix: the
    /// direct LEDs of the direct OUTs, plus matrix LEDs whose anode is a scan line and whose
    /// cathode is not a direct OUT.
    ///
    /// This assumes the datasheet's names follow the pins regardless of scan order, which
    /// is the only reading its tables support but which it does not state outright.
    pub fn available_channels(&self) -> ChannelMask {
        if self.is_direct() {
            return ChannelMask::DIRECT;
        }
        let scan = OutMask::of(self.scan_order());
        let mut mask = ChannelMask::EMPTY;
        for ch in Channel::ALL {
            let usable = match ch.anode() {
                None => self.direct.contains(ch.cathode()),
                Some(anode) => scan.contains(anode) && !self.direct.contains(ch.cathode()),
            };
            if usable {
                mask |= ch.into();
            }
        }
        mask
    }

    /// `led_mode`: 0 direct, 1-4 TCM, 5-7 mix.
    const fn led_mode(&self) -> u8 {
        match self.topology {
            Topology::Direct => 0,
            Topology::Tcm => self.scans,
            Topology::Mix => 4 + self.scans,
        }
    }

    const fn scan_order_byte(&self) -> u8 {
        let o = &self.order;
        (o[3] as u8) << 6 | (o[2] as u8) << 4 | (o[1] as u8) << 2 | o[0] as u8
    }

    fn decode(dev_config_1: u8, dev_config_2: u8) -> Option<DriveMode> {
        let mode = (dev_config_1 & dev_config_1::LED_MODE_MASK) >> dev_config_1::LED_MODE_SHIFT;
        let slots = [0, 2, 4, 6].map(|shift| Out::from_index((dev_config_2 >> shift) as usize & 3));
        let direct = OutMask(dev_config_1 & dev_config_1::MIX_SEL_LED_MASK);
        match mode {
            0 => Some(DriveMode::direct()),
            1..=4 => DriveMode::tcm(&slots[..mode as usize]).ok(),
            _ => DriveMode::mix(&slots[..mode as usize - 4], direct).ok(),
        }
    }
}

impl Default for DriveMode {
    fn default() -> Self {
        DriveMode::direct()
    }
}

/// Checks a scan order and pads it to four distinct slots with the unused OUTs.
const fn fill_order(scan_order: &[Out], max: usize) -> Result<[Out; 4], DriveModeError> {
    if scan_order.is_empty() || scan_order.len() > max {
        return Err(DriveModeError::ScanLineCount);
    }
    let mut order = Out::ALL;
    let mut used = 0u8;
    let mut i = 0;
    while i < scan_order.len() {
        let bit = 1 << scan_order[i].index();
        if used & bit != 0 {
            return Err(DriveModeError::RepeatedScanLine);
        }
        used |= bit;
        order[i] = scan_order[i];
        i += 1;
    }
    let mut out = 0;
    while out < 4 {
        if used & (1 << out) == 0 {
            order[i] = Out::from_index(out);
            i += 1;
        }
        out += 1;
    }
    Ok(order)
}

/// Boost converter output voltage, 3.0 V to 5.5 V in 0.1 V steps. Power-on default 3.0 V.
///
/// VOUT has to cover the LED forward voltage, the sink headroom (about 0.11 V at 25.5 mA,
/// 0.21 V at 51 mA) and, in TCM, the scan switch drop (0.7-1.4 ohm times the current).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BoostVoltage(u8);

impl BoostVoltage {
    /// 3.0 V, the power-on default.
    pub const MIN: BoostVoltage = BoostVoltage(0);
    /// 5.5 V.
    pub const MAX: BoostVoltage = BoostVoltage(25);

    /// `decivolts` tenths of a volt, if it is within 30 to 55.
    pub const fn from_decivolts(decivolts: u8) -> Option<BoostVoltage> {
        if decivolts >= 30 && decivolts <= 55 { Some(BoostVoltage(decivolts - 30)) } else { None }
    }

    /// `millivolts`, if it is a whole number of 0.1 V steps within 3000 to 5500.
    pub const fn from_millivolts(millivolts: u16) -> Option<BoostVoltage> {
        if millivolts % 100 != 0 || millivolts > 5500 {
            return None;
        }
        BoostVoltage::from_decivolts((millivolts / 100) as u8)
    }

    /// The voltage in millivolts.
    pub const fn millivolts(self) -> u16 {
        3000 + 100 * self.0 as u16
    }

    /// Codes 0x1A to 0x1F also give 5.5 V; they read back as [`BoostVoltage::MAX`].
    const fn from_code(code: u8) -> BoostVoltage {
        BoostVoltage(if code > 25 { 25 } else { code })
    }
}

impl Default for BoostVoltage {
    fn default() -> Self {
        BoostVoltage::MIN
    }
}

/// Full-scale sink current, shared by every channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum MaxCurrent {
    /// 25.5 mA, 0.1 mA per DC step, +-5 % accuracy. The reset state.
    #[default]
    Ma25_5,
    /// 51 mA, 0.2 mA per DC step, +-3 % accuracy.
    Ma51,
}

/// PWM frequency.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PwmFrequency {
    /// 24 kHz. The reset state.
    #[default]
    Khz24,
    /// 12 kHz.
    Khz12,
}

/// Where in the PWM period a channel's pulse sits. Spreading channels over different
/// alignments lowers peak supply current, input ripple and capacitor noise.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PhaseAlign {
    /// Pulse starts at the start of the period. The reset state.
    #[default]
    Forward,
    /// Pulse centred in the period.
    Middle,
    /// Pulse ends at the end of the period.
    Backward,
}

impl PhaseAlign {
    const fn code(self) -> u8 {
        match self {
            PhaseAlign::Forward => 0,
            PhaseAlign::Middle => 2,
            PhaseAlign::Backward => 3,
        }
    }

    /// Codes 0 and 1 are both forward.
    const fn from_code(code: u8) -> PhaseAlign {
        match code & 3 {
            2 => PhaseAlign::Middle,
            3 => PhaseAlign::Backward,
            _ => PhaseAlign::Forward,
        }
    }
}

/// Dead time between scan lines in TCM and mix modes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BlankTime {
    /// 1 us. The reset state.
    #[default]
    Us1_0,
    /// 1.3 us.
    Us1_3,
    /// 1.7 us.
    Us1_7,
    /// 2 us.
    Us2_0,
}

/// Direction of the SYNC pin. Several LP581x running animations should share one 6 MHz
/// clock, or their animations drift apart.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SyncMode {
    /// SYNC takes an external 6 MHz clock. The reset state; tie SYNC to ground if unused.
    #[default]
    Input,
    /// SYNC drives this chip's 6 MHz oscillator out to the others.
    Output,
}

/// When the de-ghosting clamp is applied.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ClampWindow {
    /// Only during the line change (blank) time. The reset state.
    #[default]
    LineChange,
    /// Whenever a current sink turns off: PWM off time as well as blank time.
    SinkOff,
}

/// The voltage the de-ghosting clamp holds the OUTs at, below VOUT. Pick it to suit the
/// LEDs' forward voltage.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ClampVoltage {
    /// VOUT - 1.1 V. The reset state.
    #[default]
    Minus1_1V,
    /// VOUT - 1.3 V.
    Minus1_3V,
    /// VOUT - 1.5 V.
    Minus1_5V,
    /// VOUT - 1.7 V.
    Minus1_7V,
}

/// The de-ghosting clamp, which removes faint emission from LEDs that should be off in
/// multiplexed modes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Deghost {
    /// No clamp.
    Disabled,
    /// Clamp during `window` at `voltage`.
    Enabled {
        /// When the clamp is applied.
        window: ClampWindow,
        /// What it clamps to.
        voltage: ClampVoltage,
    },
}

impl Default for Deghost {
    /// Enabled during line change at VOUT - 1.1 V, the reset state.
    fn default() -> Self {
        Deghost::Enabled { window: ClampWindow::LineChange, voltage: ClampVoltage::Minus1_1V }
    }
}

/// What the chip does about an open LED.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum LodAction {
    /// Flag it only.
    Report,
    /// Flag it and turn its sink off. The reset state.
    #[default]
    DisableLed,
}

/// What the chip does about a shorted LED.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum LsdAction {
    /// Flag it only. The reset state.
    #[default]
    Report,
    /// Flag it and turn every output off ("one fails, all fail") until the short flags are
    /// cleared.
    AllOff,
}

/// Cathode voltage above which an LED counts as shorted, as a fraction of VOUT.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum LsdThreshold {
    /// 0.35 x VOUT. The reset state.
    #[default]
    V0_35,
    /// 0.45 x VOUT.
    V0_45,
    /// 0.55 x VOUT.
    V0_55,
    /// 0.65 x VOUT. TI recommends this one, to avoid false detection.
    V0_65,
}

/// Everything in `DEV_CONFIG_0` to `DEV_CONFIG_12`. None of it takes effect until the
/// update command, which [`crate::Lp5813::configure`] sends.
///
/// [`Default`] is the chip's reset state.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DeviceConfig {
    /// Boost output voltage.
    pub boost: BoostVoltage,
    /// Full-scale sink current.
    pub max_current: MaxCurrent,
    /// PWM frequency.
    pub pwm_frequency: PwmFrequency,
    /// LED wiring.
    pub drive_mode: DriveMode,
    /// Channels driven by their animation engine; the rest follow the manual registers.
    pub autonomous: ChannelMask,
    /// Channels with an exponential (perceptual) dimming curve; the rest are linear. Applies
    /// to manual PWM and animation slopes alike.
    pub exponential: ChannelMask,
    /// Per-channel PWM phase alignment, indexed by [`Channel::index`].
    pub phase: [PhaseAlign; 16],
    /// Dead time between scan lines.
    pub blank_time: BlankTime,
    /// SYNC pin direction.
    pub sync: SyncMode,
    /// De-ghosting clamp.
    pub deghost: Deghost,
    /// Response to an open LED.
    pub lod_action: LodAction,
    /// Response to a shorted LED.
    pub lsd_action: LsdAction,
    /// Short detection threshold.
    pub lsd_threshold: LsdThreshold,
}

impl DeviceConfig {
    /// The register image, `DEV_CONFIG_0` first.
    pub fn to_bytes(&self) -> [u8; DEV_CONFIG_LEN] {
        let mut b = [0u8; DEV_CONFIG_LEN];

        b[0] = self.boost.0 << dev_config_0::BOOST_VOUT_SHIFT
            | match self.max_current {
                MaxCurrent::Ma25_5 => 0,
                MaxCurrent::Ma51 => dev_config_0::MAX_CURRENT,
            };

        b[1] = match self.pwm_frequency {
            PwmFrequency::Khz24 => 0,
            PwmFrequency::Khz12 => dev_config_1::PWM_FRE,
        } | self.drive_mode.led_mode() << dev_config_1::LED_MODE_SHIFT
            | self.drive_mode.direct.bits();
        b[2] = self.drive_mode.scan_order_byte();

        [b[3], b[4]] = self.autonomous.to_le_bytes();
        [b[5], b[6]] = self.exponential.to_le_bytes();

        for ch in Channel::ALL {
            b[7 + ch.index() / 4] |= self.phase[ch.index()].code() << phase_align_shift(ch);
        }

        b[11] = match self.sync {
            SyncMode::Input => 0,
            SyncMode::Output => dev_config_11::VSYNC_OUT_EN,
        } | self.blank_time as u8;

        b[12] = match self.deghost {
            Deghost::Disabled => dev_config_12::CLAMP_DIS,
            Deghost::Enabled { window, voltage } => {
                (voltage as u8) << dev_config_12::VMID_SEL_SHIFT
                    | match window {
                        ClampWindow::LineChange => 0,
                        ClampWindow::SinkOff => dev_config_12::CLAMP_SEL,
                    }
            }
        } | match self.lod_action {
            LodAction::Report => 0,
            LodAction::DisableLed => dev_config_12::LOD_ACTION,
        } | match self.lsd_action {
            LsdAction::Report => 0,
            LsdAction::AllOff => dev_config_12::LSD_ACTION,
        } | self.lsd_threshold as u8;

        b
    }

    /// The configuration a register image describes, or `None` if its drive mode is one the
    /// chip would reject.
    ///
    /// Encodings with more than one spelling read back as the one [`Self::to_bytes`] writes:
    /// boost codes above 0x19 as 5.5 V, phase code 1 as forward, and a disabled clamp
    /// without its voltage and window.
    pub fn from_bytes(b: &[u8; DEV_CONFIG_LEN]) -> Option<DeviceConfig> {
        let mut phase = [PhaseAlign::Forward; 16];
        for ch in Channel::ALL {
            phase[ch.index()] = PhaseAlign::from_code(b[7 + ch.index() / 4] >> phase_align_shift(ch));
        }

        Some(DeviceConfig {
            boost: BoostVoltage::from_code(
                (b[0] & dev_config_0::BOOST_VOUT_MASK) >> dev_config_0::BOOST_VOUT_SHIFT,
            ),
            max_current: if b[0] & dev_config_0::MAX_CURRENT != 0 {
                MaxCurrent::Ma51
            } else {
                MaxCurrent::Ma25_5
            },
            pwm_frequency: if b[1] & dev_config_1::PWM_FRE != 0 {
                PwmFrequency::Khz12
            } else {
                PwmFrequency::Khz24
            },
            drive_mode: DriveMode::decode(b[1], b[2])?,
            autonomous: ChannelMask::from_le_bytes([b[3], b[4]]),
            exponential: ChannelMask::from_le_bytes([b[5], b[6]]),
            phase,
            blank_time: [BlankTime::Us1_0, BlankTime::Us1_3, BlankTime::Us1_7, BlankTime::Us2_0]
                [(b[11] & dev_config_11::BLANK_TIME_MASK) as usize],
            sync: if b[11] & dev_config_11::VSYNC_OUT_EN != 0 {
                SyncMode::Output
            } else {
                SyncMode::Input
            },
            deghost: if b[12] & dev_config_12::CLAMP_DIS != 0 {
                Deghost::Disabled
            } else {
                Deghost::Enabled {
                    window: if b[12] & dev_config_12::CLAMP_SEL != 0 {
                        ClampWindow::SinkOff
                    } else {
                        ClampWindow::LineChange
                    },
                    voltage: [
                        ClampVoltage::Minus1_1V,
                        ClampVoltage::Minus1_3V,
                        ClampVoltage::Minus1_5V,
                        ClampVoltage::Minus1_7V,
                    ][((b[12] & dev_config_12::VMID_SEL_MASK) >> dev_config_12::VMID_SEL_SHIFT)
                        as usize],
                }
            },
            lod_action: if b[12] & dev_config_12::LOD_ACTION != 0 {
                LodAction::DisableLed
            } else {
                LodAction::Report
            },
            lsd_action: if b[12] & dev_config_12::LSD_ACTION != 0 {
                LsdAction::AllOff
            } else {
                LsdAction::Report
            },
            lsd_threshold: [
                LsdThreshold::V0_35,
                LsdThreshold::V0_45,
                LsdThreshold::V0_55,
                LsdThreshold::V0_65,
            ][(b[12] & dev_config_12::LSD_THRESHOLD_MASK) as usize],
        })
    }
}

/// The reset image of the configuration registers, for tests and for anyone checking a
/// freshly reset chip by hand.
pub const DEV_CONFIG_RESET_IMAGE: [u8; DEV_CONFIG_LEN] =
    [0x00, 0x00, DEV_CONFIG_2_RESET, 0, 0, 0, 0, 0, 0, 0, 0, 0x00, DEV_CONFIG_12_RESET];

/// Fault flags, read in one burst from `TSD_CONFIG_STATUS` to `LSD_STATUS_1`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Faults {
    /// A thermal shutdown occurred. The LED driver recovers on its own when it cools; a boost
    /// thermal shutdown resets the whole chip instead.
    pub thermal: bool,
    /// The drive mode and scan order are an invalid combination.
    pub config_error: bool,
    /// LEDs detected open. Only checked in NORMAL state with PWM above 25.
    pub open: ChannelMask,
    /// LEDs detected shorted. Only checked in NORMAL state with PWM above 25.
    pub short: ChannelMask,
}

impl Faults {
    /// Whether no fault is flagged.
    pub fn is_clear(&self) -> bool {
        !self.thermal && !self.config_error && self.open.is_empty() && self.short.is_empty()
    }
}

/// Which fault flags to clear.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FaultClear {
    /// Clear the thermal shutdown flag.
    pub thermal: bool,
    /// Clear the short flags. This also leaves the all-off state [`LsdAction::AllOff`]
    /// enters; the device returns to STANDBY and the LEDs need retriggering.
    pub short: bool,
    /// Clear the open flags.
    pub open: bool,
}

impl FaultClear {
    /// Clear everything.
    pub const ALL: FaultClear = FaultClear { thermal: true, short: true, open: true };
}
