//! The autonomous animation engine: one per channel.
//!
//! A pattern is a start pause, one to three animation engine units (AEUs) repeated as a
//! group, and an end pause:
//!
//! ```text
//!  start pause --> [ AEU1 x n1 --> AEU2 x n2 --> AEU3 x n3 ] x n --> end pause
//! ```
//!
//! Each AEU is four linear (or, with the channel's exponential curve, exponential) PWM
//! slopes through five points. Equal adjacent points hold; a zero time skips that slope, so
//! keep its two points equal to avoid a visible step. During the start pause the LED shows
//! the first AEU's first point; during the end pause, the last AEU's last point.

use crate::registers::animation::{
    AEU_BASE, AEU_NUM_MASK, AEU_NUM_SHIFT, AEU_PLAYBACK, AEU_PT_MASK, AEU_PWM, AEU_STRIDE,
    AEU_T12, AEU_T34, AUTO_PAUSE, AUTO_PLAYBACK, BLOCK_LEN, PT_MASK,
};

/// A slope or pause duration. The chip offers these sixteen typical values and no others.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TimeCode {
    /// No time: a skipped slope, or no pause.
    #[default]
    Ms0 = 0x0,
    /// 0.09 s.
    Ms90 = 0x1,
    /// 0.18 s.
    Ms180 = 0x2,
    /// 0.36 s.
    Ms360 = 0x3,
    /// 0.54 s.
    Ms540 = 0x4,
    /// 0.80 s.
    Ms800 = 0x5,
    /// 1.07 s.
    Ms1070 = 0x6,
    /// 1.52 s.
    Ms1520 = 0x7,
    /// 2.06 s.
    Ms2060 = 0x8,
    /// 2.50 s.
    Ms2500 = 0x9,
    /// 3.04 s.
    Ms3040 = 0xA,
    /// 4.02 s.
    Ms4020 = 0xB,
    /// 5.01 s.
    Ms5010 = 0xC,
    /// 5.99 s.
    Ms5990 = 0xD,
    /// 7.06 s.
    Ms7060 = 0xE,
    /// 8.05 s.
    Ms8050 = 0xF,
}

impl TimeCode {
    /// All sixteen, in code order.
    pub const ALL: [TimeCode; 16] = [
        TimeCode::Ms0,
        TimeCode::Ms90,
        TimeCode::Ms180,
        TimeCode::Ms360,
        TimeCode::Ms540,
        TimeCode::Ms800,
        TimeCode::Ms1070,
        TimeCode::Ms1520,
        TimeCode::Ms2060,
        TimeCode::Ms2500,
        TimeCode::Ms3040,
        TimeCode::Ms4020,
        TimeCode::Ms5010,
        TimeCode::Ms5990,
        TimeCode::Ms7060,
        TimeCode::Ms8050,
    ];

    const MILLIS: [u16; 16] =
        [0, 90, 180, 360, 540, 800, 1070, 1520, 2060, 2500, 3040, 4020, 5010, 5990, 7060, 8050];

    /// The 4-bit register code.
    pub const fn code(self) -> u8 {
        self as u8
    }

    /// The time code for the low four bits of `code`.
    pub const fn from_code(code: u8) -> TimeCode {
        TimeCode::ALL[(code & 0xF) as usize]
    }

    /// The typical duration in milliseconds. The chip's oscillator sets the real one.
    pub const fn typical_ms(self) -> u16 {
        TimeCode::MILLIS[self as usize]
    }

    /// The time code closest to `ms`, the shorter one on a tie.
    pub const fn nearest(ms: u16) -> TimeCode {
        let mut best = 0;
        let mut i = 1;
        while i < 16 {
            if TimeCode::MILLIS[i].abs_diff(ms) < TimeCode::MILLIS[best].abs_diff(ms) {
                best = i;
            }
            i += 1;
        }
        TimeCode::ALL[best]
    }

    /// The shortest time code of at least `ms`, or `None` above 8.05 s.
    pub const fn at_least(ms: u16) -> Option<TimeCode> {
        let mut i = 0;
        while i < 16 {
            if TimeCode::MILLIS[i] >= ms {
                return Some(TimeCode::ALL[i]);
            }
            i += 1;
        }
        None
    }
}

/// How many times one AEU plays before the next.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum AeuRepeat {
    /// Code 0. The documentation says "0 repetitions"; whether that skips the AEU or plays
    /// it once is not stated.
    Zero,
    /// Plays once.
    #[default]
    Once,
    /// Plays twice.
    Twice,
    /// Plays forever; later AEUs never run.
    Forever,
}

/// How many times the AEU group plays.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PatternRepeat(u8);

impl PatternRepeat {
    /// Forever.
    pub const FOREVER: PatternRepeat = PatternRepeat(0xF);

    /// `n` times, for `n` up to 14. What 0 does is not documented.
    pub const fn times(n: u8) -> Option<PatternRepeat> {
        if n <= 14 { Some(PatternRepeat(n)) } else { None }
    }

    /// The repeat count, or `None` for forever.
    pub const fn count(self) -> Option<u8> {
        if self.0 == 0xF { None } else { Some(self.0) }
    }
}

impl Default for PatternRepeat {
    fn default() -> Self {
        PatternRepeat::FOREVER
    }
}

/// One animation engine unit: four slopes through five PWM points.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Aeu {
    /// PWM1 to PWM5. Slope *n* runs from `pwm[n - 1]` to `pwm[n]`.
    pub pwm: [u8; 5],
    /// T1 to T4, the duration of each slope.
    pub time: [TimeCode; 4],
    /// How many times this AEU plays per pattern iteration.
    pub repeat: AeuRepeat,
}

impl Aeu {
    fn write(&self, b: &mut [u8]) {
        b[AEU_PWM..AEU_PWM + 5].copy_from_slice(&self.pwm);
        b[AEU_T12] = self.time[1].code() << 4 | self.time[0].code();
        b[AEU_T34] = self.time[3].code() << 4 | self.time[2].code();
        b[AEU_PLAYBACK] = self.repeat as u8;
    }

    fn read(b: &[u8]) -> Aeu {
        let mut pwm = [0; 5];
        pwm.copy_from_slice(&b[AEU_PWM..AEU_PWM + 5]);
        Aeu {
            pwm,
            time: [
                TimeCode::from_code(b[AEU_T12]),
                TimeCode::from_code(b[AEU_T12] >> 4),
                TimeCode::from_code(b[AEU_T34]),
                TimeCode::from_code(b[AEU_T34] >> 4),
            ],
            repeat: [AeuRepeat::Zero, AeuRepeat::Once, AeuRepeat::Twice, AeuRepeat::Forever]
                [(b[AEU_PLAYBACK] & AEU_PT_MASK) as usize],
        }
    }
}

/// The AEUs a pattern uses, in order. The count is the `aeu_num` field, so the two cannot
/// disagree.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum AeuSet {
    /// AEU1 only.
    One(Aeu),
    /// AEU1 then AEU2.
    Two(Aeu, Aeu),
    /// AEU1, AEU2, then AEU3.
    Three(Aeu, Aeu, Aeu),
}

impl Default for AeuSet {
    fn default() -> Self {
        AeuSet::One(Aeu::default())
    }
}

/// One channel's complete animation pattern: its 26-register block.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Animation {
    /// Pause before the first AEU, showing its first PWM point.
    pub start_pause: TimeCode,
    /// Pause after the last AEU, showing its last PWM point.
    pub end_pause: TimeCode,
    /// How many times the AEU group plays.
    pub repeat: PatternRepeat,
    /// The AEUs.
    pub aeus: AeuSet,
}

impl Animation {
    /// A breathing LED forever: fade from off to `peak` over `ramp`, hold for `hold`, fade
    /// back over `ramp`, hold off for `hold`.
    pub const fn breathe(peak: u8, ramp: TimeCode, hold: TimeCode) -> Animation {
        Animation {
            start_pause: TimeCode::Ms0,
            end_pause: TimeCode::Ms0,
            repeat: PatternRepeat::FOREVER,
            aeus: AeuSet::One(Aeu {
                pwm: [0, peak, peak, 0, 0],
                time: [ramp, hold, ramp, hold],
                repeat: AeuRepeat::Once,
            }),
        }
    }

    /// The register block. AEUs the pattern does not use are written as zeros.
    pub fn to_bytes(&self) -> [u8; BLOCK_LEN] {
        let mut b = [0u8; BLOCK_LEN];
        b[AUTO_PAUSE] = self.start_pause.code() << 4 | self.end_pause.code();
        let (count, aeus): (u8, [Option<&Aeu>; 3]) = match &self.aeus {
            AeuSet::One(a) => (1, [Some(a), None, None]),
            AeuSet::Two(a, b) => (2, [Some(a), Some(b), None]),
            AeuSet::Three(a, b, c) => (3, [Some(a), Some(b), Some(c)]),
        };
        b[AUTO_PLAYBACK] = (count - 1) << AEU_NUM_SHIFT | self.repeat.0;
        for (n, aeu) in aeus.into_iter().enumerate() {
            if let Some(aeu) = aeu {
                aeu.write(&mut b[AEU_BASE + AEU_STRIDE * n..]);
            }
        }
        b
    }

    /// The pattern a register block describes. `aeu_num` 3 reads as three AEUs, which is
    /// what the chip does with it; reserved bits are ignored.
    pub fn from_bytes(b: &[u8; BLOCK_LEN]) -> Animation {
        let aeu = |n: usize| Aeu::read(&b[AEU_BASE + AEU_STRIDE * n..]);
        Animation {
            start_pause: TimeCode::from_code(b[AUTO_PAUSE] >> 4),
            end_pause: TimeCode::from_code(b[AUTO_PAUSE]),
            repeat: match b[AUTO_PLAYBACK] & PT_MASK {
                0xF => PatternRepeat::FOREVER,
                n => PatternRepeat(n),
            },
            aeus: match (b[AUTO_PLAYBACK] & AEU_NUM_MASK) >> AEU_NUM_SHIFT {
                0 => AeuSet::One(aeu(0)),
                1 => AeuSet::Two(aeu(0), aeu(1)),
                _ => AeuSet::Three(aeu(0), aeu(1), aeu(2)),
            },
        }
    }
}

/// Where a channel's animation engine is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum AnimationPhase {
    /// In the start pause.
    StartPause,
    /// Playing AEU1.
    Aeu1,
    /// Playing AEU2.
    Aeu2,
    /// Playing AEU3.
    Aeu3,
    /// In the end pause.
    EndPause,
    /// Not running. Codes 5 to 7, documented as "error"; 7 is the reset value.
    Idle(u8),
}

impl AnimationPhase {
    pub(crate) const fn from_code(code: u8) -> AnimationPhase {
        match code & 7 {
            0 => AnimationPhase::StartPause,
            1 => AnimationPhase::Aeu1,
            2 => AnimationPhase::Aeu2,
            3 => AnimationPhase::Aeu3,
            4 => AnimationPhase::EndPause,
            n => AnimationPhase::Idle(n),
        }
    }
}
