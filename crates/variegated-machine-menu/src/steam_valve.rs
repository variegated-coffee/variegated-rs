//! A steam valve driven by one button: each press opens it a step further, and a press at
//! full shuts it.
//!
//! The GS3's carrier has an on-board button that does this under `pwm-steam-valve`. It is
//! here rather than in that firmware because it is behaviour, not wiring: a pure step cycle
//! and the commands each step sends, which any panel with a PWM steam valve and a spare button
//! could use, and which can be tested here where the firmware cannot host a test at all.

use alloc::vec::Vec;
use variegated_controller_types::{MachineCommand, SteamWandIndex};

/// Where the valve is in its cycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SteamValveStep {
    /// Not steaming.
    #[default]
    Off,
    /// 25 % open.
    Low,
    /// 50 % open.
    Medium,
    /// 75 % open.
    High,
    /// Fully open.
    Full,
}

impl SteamValveStep {
    /// The step one press moves to. Full wraps back to off.
    pub const fn next(self) -> Self {
        match self {
            Self::Off => Self::Low,
            Self::Low => Self::Medium,
            Self::Medium => Self::High,
            Self::High => Self::Full,
            Self::Full => Self::Off,
        }
    }

    /// How far open this step is, in percent.
    pub const fn openness(self) -> u8 {
        match self {
            Self::Off => 0,
            Self::Low => 25,
            Self::Medium => 50,
            Self::High => 75,
            Self::Full => 100,
        }
    }

    /// The step the wand's reported state corresponds to.
    ///
    /// Read from status rather than remembered, so a valve opened or shut from somewhere else
    /// -- the web, a routine -- is where the next press starts from. An opening between two
    /// steps counts as the step above it.
    pub const fn from_status(openness: u8, is_steaming: bool) -> Self {
        if !is_steaming || openness == 0 {
            Self::Off
        } else if openness <= 25 {
            Self::Low
        } else if openness <= 50 {
            Self::Medium
        } else if openness <= 75 {
            Self::High
        } else {
            Self::Full
        }
    }

    /// What to send to put `wand` at this step: a stop for off, otherwise a start and the
    /// opening.
    pub fn commands(self, wand: SteamWandIndex) -> Vec<MachineCommand> {
        match self {
            Self::Off => alloc::vec![MachineCommand::StopSteaming(wand)],
            step => alloc::vec![
                MachineCommand::StartSteaming(wand),
                MachineCommand::SetSteamValveOpenness(wand, step.openness()),
            ],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_button_cycles_off_then_up_to_full_and_back_to_off() {
        let mut step = SteamValveStep::Off;
        let mut seen = alloc::vec::Vec::new();
        for _ in 0..5 {
            step = step.next();
            seen.push(step.openness());
        }
        assert_eq!(seen, [25, 50, 75, 100, 0]);
    }

    #[test]
    fn the_step_is_read_back_from_what_the_wand_reports() {
        // A wand that is not steaming is off whatever its valve says, so the next press opens
        // it rather than stepping a valve that is not doing anything.
        assert_eq!(SteamValveStep::from_status(60, false), SteamValveStep::Off);
        assert_eq!(SteamValveStep::from_status(0, true), SteamValveStep::Off);
        assert_eq!(SteamValveStep::from_status(25, true), SteamValveStep::Low);
        // Opened from somewhere else to an in-between value: it counts as the step above it,
        // which is how the GS3's panel has always read it.
        assert_eq!(SteamValveStep::from_status(40, true), SteamValveStep::Medium);
        assert_eq!(SteamValveStep::from_status(75, true), SteamValveStep::High);
        assert_eq!(SteamValveStep::from_status(90, true), SteamValveStep::Full);
    }

    #[test]
    fn off_stops_the_wand_and_any_other_step_starts_it_at_that_opening() {
        let off = SteamValveStep::Off.commands(0);
        assert!(matches!(off.as_slice(), [MachineCommand::StopSteaming(0)]));

        let high = SteamValveStep::High.commands(1);
        assert!(matches!(
            high.as_slice(),
            [MachineCommand::StartSteaming(1), MachineCommand::SetSteamValveOpenness(1, 75)]
        ));
    }
}
