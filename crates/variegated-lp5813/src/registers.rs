//! The LP5813 register map, from TI's register map user guide SNVU859.
//!
//! Register addresses are ten bits wide. The top two bits travel in the I2C address byte
//! rather than the sub-address byte, so one chip answers on four consecutive 7-bit addresses,
//! one per 256-register page; see [`crate::Variant::i2c_addresses`].
//!
//! Every per-LED register set is laid out in [`Channel`] order, so the per-LED items here are
//! functions of a channel rather than sixteen constants each. The bitmask register pairs
//! (autonomous enable, exponential enable, LED enable, LOD and LSD status) hold channel *i* in
//! bit `i % 8` of the low register for `i < 8` and of the high register otherwise, which is
//! exactly the little-endian layout of a [`crate::ChannelMask`].

use crate::Channel;

/// A 10-bit LP5813 register address.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Reg(u16);

impl Reg {
    /// The register's 10-bit address.
    pub const fn addr(self) -> u16 {
        self.0
    }

    /// The register `n` places after this one.
    pub(crate) const fn offset(self, n: usize) -> Self {
        Self(self.0 + n as u16)
    }
}

/// The five-bit chip address of variant A. Variants B, C and D add 1, 2 and 3.
pub const CHIP_ADDRESS_BASE: u8 = 0b10100;
/// The five-bit chip address every LP581x on a bus answers to, for writes only.
pub const CHIP_ADDRESS_BROADCAST: u8 = 0b11011;

/// Chip enable: bit 0 moves the device between INITIAL (0) and STANDBY (1).
pub const CHIP_EN: Reg = Reg(0x000);
/// Boost output voltage and maximum current. See [`dev_config_0`].
pub const DEV_CONFIG_0: Reg = Reg(0x001);
/// PWM frequency, LED drive mode and mix-mode direct outputs. See [`dev_config_1`].
pub const DEV_CONFIG_1: Reg = Reg(0x002);
/// Scan order: four 2-bit fields naming the OUT for scan lines 3..0, lowest in bits 1:0.
pub const DEV_CONFIG_2: Reg = Reg(0x003);
/// Autonomous-mode enable, channels 0-7.
pub const DEV_CONFIG_3: Reg = Reg(0x004);
/// Autonomous-mode enable, channels 8-15.
pub const DEV_CONFIG_4: Reg = Reg(0x005);
/// Exponential dimming curve enable, channels 0-7.
pub const DEV_CONFIG_5: Reg = Reg(0x006);
/// Exponential dimming curve enable, channels 8-15.
pub const DEV_CONFIG_6: Reg = Reg(0x007);
/// PWM phase alignment, channels 0-3: four 2-bit fields, lowest channel in bits 1:0.
pub const DEV_CONFIG_7: Reg = Reg(0x008);
/// PWM phase alignment, channels 4-7.
pub const DEV_CONFIG_8: Reg = Reg(0x009);
/// PWM phase alignment, channels 8-11.
pub const DEV_CONFIG_9: Reg = Reg(0x00A);
/// PWM phase alignment, channels 12-15.
pub const DEV_CONFIG_10: Reg = Reg(0x00B);
/// SYNC pin direction and scan blank time. See [`dev_config_11`].
pub const DEV_CONFIG_11: Reg = Reg(0x00C);
/// De-ghosting clamp and LED fault handling. See [`dev_config_12`].
pub const DEV_CONFIG_12: Reg = Reg(0x00D);

/// Number of configuration registers, `DEV_CONFIG_0` to `DEV_CONFIG_12`.
pub const DEV_CONFIG_LEN: usize = 13;

/// Write [`UPDATE_KEY`] to latch the configuration registers.
pub const CMD_UPDATE: Reg = Reg(0x010);
/// Write [`START_KEY`] to start autonomous animation, or restart it with the latest settings.
pub const CMD_START: Reg = Reg(0x011);
/// Write [`STOP_KEY`] to stop LED output immediately.
pub const CMD_STOP: Reg = Reg(0x012);
/// Write [`PAUSE_KEY`] to freeze the animation engines; scanning continues.
pub const CMD_PAUSE: Reg = Reg(0x013);
/// Write [`CONTINUE_KEY`] to resume paused animation engines.
pub const CMD_CONTINUE: Reg = Reg(0x014);
/// LED enable, channels 0-7.
pub const LED_EN_1: Reg = Reg(0x020);
/// LED enable, channels 8-15.
pub const LED_EN_2: Reg = Reg(0x021);
/// Fault flag clear strobes. See [`fault_clear`].
pub const FAULT_CLEAR: Reg = Reg(0x022);
/// Write [`RESET_KEY`] to return every register to its reset value.
pub const RESET: Reg = Reg(0x023);

/// Thermal shutdown and configuration error flags. See [`tsd_config_status`].
pub const TSD_CONFIG_STATUS: Reg = Reg(0x300);
/// LED open detection flags, channels 0-7.
pub const LOD_STATUS_0: Reg = Reg(0x301);
/// LED open detection flags, channels 8-15.
pub const LOD_STATUS_1: Reg = Reg(0x302);
/// LED short detection flags, channels 0-7.
pub const LSD_STATUS_0: Reg = Reg(0x303);
/// LED short detection flags, channels 8-15.
pub const LSD_STATUS_1: Reg = Reg(0x304);

/// Value for [`CMD_UPDATE`].
pub const UPDATE_KEY: u8 = 0x55;
/// Value for [`CMD_START`].
pub const START_KEY: u8 = 0xFF;
/// Value for [`CMD_STOP`].
pub const STOP_KEY: u8 = 0xAA;
/// Value for [`CMD_PAUSE`].
pub const PAUSE_KEY: u8 = 0x33;
/// Value for [`CMD_CONTINUE`].
pub const CONTINUE_KEY: u8 = 0xCC;
/// Value for [`RESET`].
pub const RESET_KEY: u8 = 0x66;

/// Reset value of [`DEV_CONFIG_2`]: scan lines OUT0, OUT1, OUT2, OUT3.
pub const DEV_CONFIG_2_RESET: u8 = 0xE4;
/// Reset value of [`DEV_CONFIG_12`]: only `lod_action` set.
pub const DEV_CONFIG_12_RESET: u8 = 0x08;
/// Reset value of every animation phase status register: both channels read 7.
pub const AEP_STATUS_RESET: u8 = 0x3F;

/// Manual-mode dot current of `ch`: `I_OUT = I_OUT_MAX * value / 255`.
pub const fn manual_dc(ch: Channel) -> Reg {
    Reg(0x030 + ch.index() as u16)
}

/// Manual-mode PWM duty of `ch`, 0 to 255.
pub const fn manual_pwm(ch: Channel) -> Reg {
    Reg(0x040 + ch.index() as u16)
}

/// Autonomous-mode dot current of `ch`.
pub const fn auto_dc(ch: Channel) -> Reg {
    Reg(0x050 + ch.index() as u16)
}

/// First register of `ch`'s 26-register animation block. See [`animation`] for the layout.
pub const fn animation_block(ch: Channel) -> Reg {
    Reg(0x080 + animation::BLOCK_LEN as u16 * ch.index() as u16)
}

/// The PWM value `ch`'s animation engine is currently producing (read-only).
pub const fn auto_pwm(ch: Channel) -> Reg {
    Reg(0x305 + ch.index() as u16)
}

/// The animation phase register holding `ch`, two channels per register (read-only).
pub const fn aep_status(ch: Channel) -> Reg {
    Reg(0x315 + (ch.index() / 2) as u16)
}

/// Bit position of `ch`'s 3-bit field within [`aep_status`]: even channels in bits 2:0, odd
/// in bits 5:3.
pub const fn aep_status_shift(ch: Channel) -> u8 {
    3 * (ch.index() % 2) as u8
}

/// Number of animation phase status registers.
pub const AEP_STATUS_LEN: usize = 8;

/// Bit position of `ch`'s 2-bit phase alignment field within its register, which is
/// [`DEV_CONFIG_7`] plus `ch.index() / 4`.
pub const fn phase_align_shift(ch: Channel) -> u8 {
    2 * (ch.index() % 4) as u8
}

/// [`CHIP_EN`] bits.
pub mod chip_en {
    /// 1 = device enabled (STANDBY or NORMAL), 0 = INITIAL.
    pub const CHIP_EN: u8 = 1 << 0;
}

/// [`DEV_CONFIG_0`] fields.
pub mod dev_config_0 {
    /// Boost output voltage code: VOUT = 3.0 V + 0.1 V * code, saturating at 5.5 V (0x19).
    pub const BOOST_VOUT_MASK: u8 = 0b0011_1110;
    /// Shift of the boost voltage code.
    pub const BOOST_VOUT_SHIFT: u8 = 1;
    /// 0 = 25.5 mA, 1 = 51 mA maximum sink current.
    pub const MAX_CURRENT: u8 = 1 << 0;
}

/// [`DEV_CONFIG_1`] fields.
pub mod dev_config_1 {
    /// 0 = 24 kHz, 1 = 12 kHz PWM.
    pub const PWM_FRE: u8 = 1 << 7;
    /// LED drive mode: 0 = direct, 1-4 = TCM with 1-4 scans, 5-7 = mix with 1-3 scans.
    pub const LED_MODE_MASK: u8 = 0b0111_0000;
    /// Shift of the LED drive mode.
    pub const LED_MODE_SHIFT: u8 = 4;
    /// Bit n set = OUTn is a direct-drive output. Effective in mix modes only.
    pub const MIX_SEL_LED_MASK: u8 = 0b0000_1111;
}

/// [`DEV_CONFIG_11`] fields.
pub mod dev_config_11 {
    /// 1 = SYNC outputs the internal 6 MHz clock, 0 = SYNC is a clock input.
    pub const VSYNC_OUT_EN: u8 = 1 << 2;
    /// Line change time: 0 = 1 us, 1 = 1.3 us, 2 = 1.7 us, 3 = 2 us.
    pub const BLANK_TIME_MASK: u8 = 0b0000_0011;
}

/// [`DEV_CONFIG_12`] fields.
pub mod dev_config_12 {
    /// Clamp voltage VOUT - 1.1 / 1.3 / 1.5 / 1.7 V.
    pub const VMID_SEL_MASK: u8 = 0b1100_0000;
    /// Shift of the clamp voltage selection.
    pub const VMID_SEL_SHIFT: u8 = 6;
    /// 0 = clamp during line change only, 1 = clamp whenever a sink turns off.
    pub const CLAMP_SEL: u8 = 1 << 5;
    /// 1 = de-ghosting clamp disabled.
    pub const CLAMP_DIS: u8 = 1 << 4;
    /// 1 = an open LED's sink is turned off.
    pub const LOD_ACTION: u8 = 1 << 3;
    /// 1 = a shorted LED turns every output off (OFAF state).
    pub const LSD_ACTION: u8 = 1 << 2;
    /// LED short threshold: 0.35 / 0.45 / 0.55 / 0.65 x VOUT.
    pub const LSD_THRESHOLD_MASK: u8 = 0b0000_0011;
}

/// [`FAULT_CLEAR`] strobes. Write 1 to clear; they read back 0.
pub mod fault_clear {
    /// Clear the thermal shutdown flag.
    pub const TSD_CLEAR: u8 = 1 << 2;
    /// Clear the LED short flags and leave the OFAF state.
    pub const LSD_CLEAR: u8 = 1 << 1;
    /// Clear the LED open flags.
    pub const LOD_CLEAR: u8 = 1 << 0;
}

/// [`TSD_CONFIG_STATUS`] flags.
pub mod tsd_config_status {
    /// A thermal shutdown has occurred.
    pub const TSD_STATUS: u8 = 1 << 1;
    /// The LED drive mode and scan order are an invalid combination.
    pub const CONFIG_ERR_STATUS: u8 = 1 << 0;
}

/// Layout of one animation block, as offsets from
/// [`animation_block`].
pub mod animation {
    /// Registers per block.
    pub const BLOCK_LEN: usize = 26;
    /// Pause times: `tp_ts` (start) in bits 7:4, `tp_te` (end) in bits 3:0.
    pub const AUTO_PAUSE: usize = 0x00;
    /// `aeu_num` in bits 5:4 (active AEUs minus one), pattern repeat `pt` in bits 3:0.
    pub const AUTO_PLAYBACK: usize = 0x01;
    /// Mask of `aeu_num` within [`AUTO_PLAYBACK`].
    pub const AEU_NUM_MASK: u8 = 0b0011_0000;
    /// Shift of `aeu_num` within [`AUTO_PLAYBACK`].
    pub const AEU_NUM_SHIFT: u8 = 4;
    /// Mask of `pt` within [`AUTO_PLAYBACK`]; 0xF repeats forever.
    pub const PT_MASK: u8 = 0b0000_1111;
    /// Offset of AEU1. AEU *n* starts at `AEU_BASE + AEU_STRIDE * (n - 1)`.
    pub const AEU_BASE: usize = 0x02;
    /// Registers per AEU.
    pub const AEU_STRIDE: usize = 8;
    /// Within an AEU: PWM1 to PWM5, five consecutive registers.
    pub const AEU_PWM: usize = 0;
    /// Within an AEU: T2 in bits 7:4, T1 in bits 3:0.
    pub const AEU_T12: usize = 5;
    /// Within an AEU: T4 in bits 7:4, T3 in bits 3:0.
    pub const AEU_T34: usize = 6;
    /// Within an AEU: repeat count in bits 1:0; 3 repeats forever.
    pub const AEU_PLAYBACK: usize = 7;
    /// Mask of the repeat count within [`AEU_PLAYBACK`].
    pub const AEU_PT_MASK: u8 = 0b0000_0011;
}
