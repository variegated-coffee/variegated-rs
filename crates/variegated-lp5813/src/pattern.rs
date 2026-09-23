//! Animations described as keyframes, packed into the chip's AEUs.

use crate::color::{Rgb, RgbAnimation};
use crate::{Aeu, AeuRepeat, AeuSet, Animation, PatternRepeat, TimeCode};

/// Slopes in one AEU.
const SLOPES_PER_AEU: usize = 4;
/// The most segments a pattern holds: three AEUs of four slopes.
const MAX_SEGMENTS: usize = 3 * SLOPES_PER_AEU;

/// Why a pattern could not be built.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PatternError {
    /// No segments. The chip has no notion of an animation that does nothing.
    Empty,
    /// More than twelve segments, which is three AEUs of four slopes each.
    TooManySegments,
}

/// Builds an animation from keyframes: a starting value, then up to twelve segments that
/// fade, hold or jump from wherever the previous one ended.
///
/// Use it as [`AnimationBuilder`] for one channel or [`RgbAnimationBuilder`] for an RGB LED.
/// Both pack the segments the same way:
/// - segments fill AEU1's four slopes, then AEU2's, then AEU3's;
/// - each AEU starts where the previous one ended, so there is no step at the boundary;
/// - unused slopes in the last AEU get zero time, which the chip skips.
///
/// ```
/// use variegated_lp5813::{Animation, AnimationBuilder, TimeCode};
///
/// let breathe = AnimationBuilder::starting_at(0)
///     .fade_to(255, TimeCode::Ms800)
///     .hold(TimeCode::Ms360)
///     .fade_to(0, TimeCode::Ms800)
///     .hold(TimeCode::Ms360)
///     .build()
///     .unwrap();
/// assert_eq!(breathe, Animation::breathe(255, TimeCode::Ms800, TimeCode::Ms360));
/// ```
///
/// Per-AEU repeat counts are not expressible here; build an [`Animation`] by hand for those.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PatternBuilder<V> {
    start: V,
    segments: [(V, TimeCode); MAX_SEGMENTS],
    len: usize,
    overflowed: bool,
    start_pause: TimeCode,
    end_pause: TimeCode,
    repeat: PatternRepeat,
}

/// Builds an [`Animation`] for one channel from keyframes.
pub type AnimationBuilder = PatternBuilder<u8>;
/// Builds an [`RgbAnimation`] from colour keyframes: three animations with identical timing.
pub type RgbAnimationBuilder = PatternBuilder<Rgb>;

impl<V: Copy> PatternBuilder<V> {
    /// A pattern that starts at `value`, repeats forever, and has no pauses.
    pub const fn starting_at(value: V) -> Self {
        PatternBuilder {
            start: value,
            segments: [(value, TimeCode::Ms0); MAX_SEGMENTS],
            len: 0,
            overflowed: false,
            start_pause: TimeCode::Ms0,
            end_pause: TimeCode::Ms0,
            repeat: PatternRepeat::FOREVER,
        }
    }

    /// Fades to `value` over `time`, linearly or along the channel's exponential curve.
    pub const fn fade_to(self, value: V, time: TimeCode) -> Self {
        self.push(value, time)
    }

    /// Stays at the current value for `time`.
    pub const fn hold(self, time: TimeCode) -> Self {
        let value = self.current();
        self.push(value, time)
    }

    /// Steps straight to `value`. This takes a segment: a slope with zero time, which the chip
    /// skips.
    pub const fn jump_to(self, value: V) -> Self {
        self.push(value, TimeCode::Ms0)
    }

    /// Pauses for `time` before the first segment, showing the starting value.
    pub const fn start_pause(mut self, time: TimeCode) -> Self {
        self.start_pause = time;
        self
    }

    /// Pauses for `time` after the last segment, showing the value it ended on.
    pub const fn end_pause(mut self, time: TimeCode) -> Self {
        self.end_pause = time;
        self
    }

    /// How many times the segments play. Forever unless set.
    pub const fn repeat(mut self, repeat: PatternRepeat) -> Self {
        self.repeat = repeat;
        self
    }

    const fn current(&self) -> V {
        if self.len == 0 { self.start } else { self.segments[self.len - 1].0 }
    }

    const fn push(mut self, value: V, time: TimeCode) -> Self {
        if self.len == MAX_SEGMENTS {
            self.overflowed = true;
        } else {
            self.segments[self.len] = (value, time);
            self.len += 1;
        }
        self
    }

    /// The animation of one component of the values.
    fn pack(&self, component: impl Fn(V) -> u8) -> Result<Animation, PatternError> {
        if self.overflowed {
            return Err(PatternError::TooManySegments);
        }
        if self.len == 0 {
            return Err(PatternError::Empty);
        }

        let mut aeus = [Aeu::default(); 3];
        let mut value = component(self.start);
        for (n, aeu) in aeus.iter_mut().enumerate() {
            aeu.pwm[0] = value;
            aeu.repeat = AeuRepeat::Once;
            for slope in 0..SLOPES_PER_AEU {
                if let Some(&(v, time)) = self.segments[..self.len].get(n * SLOPES_PER_AEU + slope) {
                    value = component(v);
                    aeu.time[slope] = time;
                }
                aeu.pwm[slope + 1] = value;
            }
        }

        let [a, b, c] = aeus;
        Ok(Animation {
            start_pause: self.start_pause,
            end_pause: self.end_pause,
            repeat: self.repeat,
            aeus: match self.len.div_ceil(SLOPES_PER_AEU) {
                1 => AeuSet::One(a),
                2 => AeuSet::Two(a, b),
                _ => AeuSet::Three(a, b, c),
            },
        })
    }
}

impl PatternBuilder<u8> {
    /// The animation.
    pub fn build(&self) -> Result<Animation, PatternError> {
        self.pack(|v| v)
    }
}

impl PatternBuilder<Rgb> {
    /// One animation per colour, with identical timing.
    pub fn build(&self) -> Result<RgbAnimation, PatternError> {
        Ok(RgbAnimation {
            red: self.pack(|c| c.r)?,
            green: self.pack(|c| c.g)?,
            blue: self.pack(|c| c.b)?,
        })
    }
}
