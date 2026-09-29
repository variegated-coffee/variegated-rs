//! Long holds, timed from finger-down.
//!
//! The recognizer says a hold has *started*; what a long hold means, and how long it takes,
//! is the caller's. This times it: armed at the recognizer's `PressAndHoldStart`, it fires once
//! the hold has lasted its full duration **from when the finger landed** -- the recognizer
//! reports the start [`HOLD_EVENT_OFFSET_MS`] after that, so the offset is taken off here and
//! the durations the caller passes are the ones a user experiences.
//!
//! One hold at a time. The recognizer emits `Stop` before the next `Start`, and a set that grows
//! mid-gesture is a `Change`, which the caller answers with [`HoldTimer::cancel`]; a new hold
//! therefore always means the old one ended.

use crate::{PRESS_AND_HOLD_THRESHOLD_MS, SETTLING_DELAY_MS};

/// How long after finger-down the recognizer reports a hold, and so how much of any long hold
/// has already gone by when it is armed.
pub const HOLD_EVENT_OFFSET_MS: u64 = SETTLING_DELAY_MS + PRESS_AND_HOLD_THRESHOLD_MS;

/// The long hold under the finger, if any, and when it fires.
///
/// `T` names the hold -- which button, meaning what -- and is the caller's.
#[derive(Debug, Clone, Copy)]
pub struct HoldTimer<T> {
    armed: Option<Armed<T>>,
}

#[derive(Debug, Clone, Copy)]
struct Armed<T> {
    hold: T,
    /// When the recognizer reported it.
    at_ms: u64,
    /// How long it lasts, from finger-down.
    hold_ms: u64,
}

impl<T> Default for HoldTimer<T> {
    fn default() -> Self {
        Self { armed: None }
    }
}

impl<T: Copy> HoldTimer<T> {
    /// Nothing held.
    pub const fn new() -> Self {
        Self { armed: None }
    }

    /// Start timing `hold`, reported by the recognizer at `now_ms`, to fire `hold_ms` after the
    /// finger landed. Replaces any hold in flight.
    pub fn arm(&mut self, hold: T, now_ms: u64, hold_ms: u64) {
        self.armed = Some(Armed { hold, at_ms: now_ms, hold_ms });
    }

    /// Forget the hold in flight: released, or the held set changed.
    pub fn cancel(&mut self) {
        self.armed = None;
    }

    /// The hold in flight.
    pub fn armed(&self) -> Option<T> {
        self.armed.map(|armed| armed.hold)
    }

    /// Drop the hold in flight unless `keep` says it still belongs where the machine now is.
    ///
    /// Dropped rather than deferred: a hold that outlived the screen it was aimed at was aimed
    /// at a machine that no longer exists.
    pub fn retain(&mut self, keep: impl FnOnce(T) -> bool) {
        if self.armed.is_some_and(|armed| !keep(armed.hold)) {
            self.armed = None;
        }
    }

    /// The hold, once, when it has lasted its duration. Disarms as it fires, because the
    /// caller polls on every sample until release.
    pub fn poll(&mut self, now_ms: u64) -> Option<T> {
        let armed = self.armed?;
        let held = now_ms.saturating_sub(armed.at_ms);
        if held >= armed.hold_ms.saturating_sub(HOLD_EVENT_OFFSET_MS) {
            self.armed = None;
            Some(armed.hold)
        } else {
            None
        }
    }

    /// How much of the hold in flight is left after the recognizer reported it: the time a
    /// light fading up to "this will happen" has to fade over.
    pub fn ramp_ms(&self) -> Option<u64> {
        self.armed.map(|armed| armed.hold_ms.saturating_sub(HOLD_EVENT_OFFSET_MS))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum Hold {
        Menu,
        Dose,
    }

    /// The recognizer reports a hold `HOLD_EVENT_OFFSET_MS` after the finger landed, so a
    /// finger down at 0 is armed at that time.
    const DOWN_AT_ZERO: u64 = HOLD_EVENT_OFFSET_MS;

    #[test]
    fn a_hold_fires_its_duration_after_the_finger_landed_not_after_the_event() {
        let mut timer = HoldTimer::new();
        timer.arm(Hold::Menu, DOWN_AT_ZERO, 1500);
        assert_eq!(timer.poll(1499), None);
        assert_eq!(timer.poll(1500), Some(Hold::Menu));
    }

    #[test]
    fn a_hold_fires_once() {
        // Polled every 10 ms until release: without this it would fire on each of them.
        let mut timer = HoldTimer::new();
        timer.arm(Hold::Menu, DOWN_AT_ZERO, 1500);
        assert_eq!(timer.poll(1500), Some(Hold::Menu));
        assert_eq!(timer.poll(1510), None);
        assert_eq!(timer.armed(), None);
    }

    #[test]
    fn a_cancelled_hold_never_fires() {
        let mut timer = HoldTimer::new();
        timer.arm(Hold::Dose, DOWN_AT_ZERO, 3000);
        timer.cancel();
        assert_eq!(timer.poll(5000), None);
    }

    #[test]
    fn arming_replaces_the_hold_in_flight() {
        // Only one hold can be under a finger at a time; a new one means the old one ended.
        let mut timer = HoldTimer::new();
        timer.arm(Hold::Dose, DOWN_AT_ZERO, 3000);
        timer.arm(Hold::Menu, 1000 + HOLD_EVENT_OFFSET_MS, 1500);
        assert_eq!(timer.poll(2499), None);
        assert_eq!(timer.poll(2500), Some(Hold::Menu));
    }

    #[test]
    fn a_hold_whose_place_is_gone_is_dropped_rather_than_deferred() {
        let mut timer = HoldTimer::new();
        timer.arm(Hold::Dose, DOWN_AT_ZERO, 3000);
        timer.retain(|hold| hold != Hold::Dose);
        assert_eq!(timer.armed(), None);
        assert_eq!(timer.poll(5000), None);

        timer.arm(Hold::Menu, DOWN_AT_ZERO, 1500);
        timer.retain(|hold| hold != Hold::Dose);
        assert_eq!(timer.armed(), Some(Hold::Menu));
    }

    #[test]
    fn the_ramp_is_what_is_left_of_the_hold_after_the_event() {
        // What a light fading up over the rest of the hold needs: the part of the hold the
        // user has not already spent before the recognizer said anything.
        let mut timer = HoldTimer::new();
        assert_eq!(timer.ramp_ms(), None);
        timer.arm(Hold::Menu, DOWN_AT_ZERO, 1500);
        assert_eq!(timer.ramp_ms(), Some(1500 - HOLD_EVENT_OFFSET_MS));
    }
}
