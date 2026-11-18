//! A panel of buttons: what each set means on each screen, and which long holds it has.
//!
//! A value, like [`crate::MenuProfile`], never a cargo feature: the GS3's six buttons are
//! [`PanelLayout::Gs3`], and a machine without a button panel -- the Silvia, with an encoder --
//! has no layout at all and never reaches any of this.
//!
//! **Which pin a button is on is not here.** That is board wiring, and stays in the firmware
//! that reads the expander; by the time a [`ButtonSet`] arrives here, bit *n* is button *n + 1*.
//!
//! # The GS3
//!
//! | Screen | 1 | 2 | 3 | 4 | 5 | 6 | `{5,3}` |
//! |---|---|---|---|---|---|---|---|
//! | **Idle** | Routine 0 | Routine 1 | Routine 2 | Routine 3 | Brew | Water | Power |
//! | **Brewing** | `-` target | `+` target | Select = next mode | Return = stop | stop | -- | -- |
//! | **Routine running** | `-` | `+` | Select = take over | Return = cancel | -- | -- | -- |
//! | **Standby / Off** | `-` | `+` | Select | Return | -- | -- | Power |
//! | **Menu open** | `-` | `+` | Select | Return | -- | -- | -- |
//!
//! The idle screen is the one that gives the buttons **hardware-only** meanings: a dial cannot
//! start a shot by being turned, because it speaks the vocabulary and the vocabulary has no
//! "run routine 0". Every other screen maps buttons 1-4 into that vocabulary and lets
//! [`super::screen::screen_action`] decide. Button 5 stopping a brew is the one hardware-only
//! meaning elsewhere: the button that started it stops it.
//!
//! `{5,3}` is the only power control, and it is inert while a shot runs -- stop it first.
//! Dispatch is on **exact** sets, so a chord is never a superset match.
//!
//! | Hold | Where | Does |
//! |---|---|---|
//! | 5, 1.5 s | menu closed | open the menu (refused while busy) |
//! | 6, 3 s | idle screen only | tag the dose from the group scale |
//! | 3, 1.5 s | menu open | run the selected routine, skipping its parameters |
//! | 4, 1.5 s | the button test | leave it |

use variegated_buttons::ButtonSet;
use variegated_controller_types::InputCommand;

use super::lights::{BREW_BUTTON, WATER_BUTTON};
use super::screen::DisplayMode;
use crate::tree::MenuId;

/// Which panel of buttons a machine has.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PanelLayout {
    /// The GS3's six front-panel buttons, and its carrier's on-board button.
    Gs3,
}

/// What a button set means on a screen, the menu closed.
///
/// Everything but [`Self::Logical`] is a hardware-only meaning. `Logical` is the shared
/// vocabulary, and reaches exactly the code a dial's command does.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PanelMeaning {
    /// Run function routine `n`.
    Routine(u8),
    /// Start the brew, or stop it.
    ToggleBrew,
    /// Start the water tap, or stop it.
    ToggleWater,
    /// Wake the machine, or put it to sleep.
    TogglePower,
    /// The shared vocabulary.
    Logical(InputCommand),
    /// Nothing on this screen.
    Inert,
}

/// A long hold with a meaning.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PanelHold {
    /// Open the menu.
    OpenMenu,
    /// Tag the group scale's reading as the dose for the next shot.
    TagDose,
    /// Run the routine the menu's selection is on, skipping its parameter screen.
    RunSelectedRoutine,
    /// Leave the button test.
    LeaveButtonTest,
}

impl PanelHold {
    /// How long it is held, from finger-down.
    ///
    /// 1.5 s for the three that navigate: long enough that pressing firmly does not reach it,
    /// and one duration to learn for the panel's deliberate gestures. **Not** the
    /// recognizer's 550 ms hold event for the menu, because button 5 is the brew button and a
    /// 0.6 s press is an ordinary press for someone reaching across a machine. 3 s for the dose,
    /// because a wrong dose silently replaces one that may have been set from the app and is
    /// not correctable from the panel.
    pub const fn hold_ms(self) -> u64 {
        match self {
            PanelHold::TagDose => 3000,
            PanelHold::OpenMenu | PanelHold::RunSelectedRoutine | PanelHold::LeaveButtonTest => 1500,
        }
    }
}

// The GS3's buttons, by index. Button *n* is bit *n - 1*.
const ROUTINE_0: ButtonSet = ButtonSet::from_bits(1 << 0);
const ROUTINE_1: ButtonSet = ButtonSet::from_bits(1 << 1);
const ROUTINE_2: ButtonSet = ButtonSet::from_bits(1 << 2);
const ROUTINE_3: ButtonSet = ButtonSet::from_bits(1 << 3);
const BREW: ButtonSet = ButtonSet::from_bits(1 << BREW_BUTTON);
const WATER: ButtonSet = ButtonSet::from_bits(1 << WATER_BUTTON);
/// Buttons 5 and 3 together: the only way to wake or sleep the machine from the panel.
const POWER: ButtonSet = ButtonSet::from_bits((1 << BREW_BUTTON) | (1 << 2));
/// The carrier's on-board button, bit 7.
const ON_BOARD: ButtonSet = ButtonSet::from_bits(1 << 7);

impl PanelLayout {
    /// The four buttons that carry the shared vocabulary.
    ///
    /// **Buttons 1 and 2 are marked `-` and `+` on the panel**, and that is the whole mapping:
    /// 1 is *less* or *previous*, 2 is *more* or *next*. 3 selects and 4 goes back.
    /// `Increment`/`Decrement` carry 1: a button is one step.
    pub fn logical_for(self, buttons: ButtonSet) -> Option<InputCommand> {
        match self {
            PanelLayout::Gs3 => match buttons {
                ROUTINE_0 => Some(InputCommand::Decrement(1)),
                ROUTINE_1 => Some(InputCommand::Increment(1)),
                ROUTINE_2 => Some(InputCommand::Activate),
                ROUTINE_3 => Some(InputCommand::Return),
                _ => None,
            },
        }
    }

    /// The press table, the menu closed. See the module docs.
    pub fn resolve(self, screen: DisplayMode, buttons: ButtonSet) -> PanelMeaning {
        let logical_or_inert = |buttons| match self.logical_for(buttons) {
            Some(command) => PanelMeaning::Logical(command),
            None => PanelMeaning::Inert,
        };

        // The chord first: its two buttons mean different things on the screens where it
        // works, and putting it in each arm would be three copies of one rule.
        if buttons == POWER {
            return match screen {
                DisplayMode::Idle
                | DisplayMode::PostBrew
                | DisplayMode::PowerSaveStandby
                | DisplayMode::Off => PanelMeaning::TogglePower,
                // Stop the shot first. Cutting power out from under a running brew or routine
                // leaves the group under pressure with nothing driving the sequence that would
                // have released it.
                DisplayMode::Brewing | DisplayMode::RoutineExecution => PanelMeaning::Inert,
            };
        }

        match screen {
            // `PostBrew` never reaches input -- see `DisplayMode::for_input` -- but is named so
            // this stays exhaustive and stays right if that changes.
            DisplayMode::Idle | DisplayMode::PostBrew => match buttons {
                ROUTINE_0 => PanelMeaning::Routine(0),
                ROUTINE_1 => PanelMeaning::Routine(1),
                ROUTINE_2 => PanelMeaning::Routine(2),
                ROUTINE_3 => PanelMeaning::Routine(3),
                BREW => PanelMeaning::ToggleBrew,
                WATER => PanelMeaning::ToggleWater,
                _ => PanelMeaning::Inert,
            },
            DisplayMode::Brewing => match buttons {
                BREW => PanelMeaning::ToggleBrew,
                _ => logical_or_inert(buttons),
            },
            // A routine drives the brew itself, so button 5 is not its stop -- Return is.
            DisplayMode::RoutineExecution | DisplayMode::PowerSaveStandby | DisplayMode::Off => {
                logical_or_inert(buttons)
            }
        }
    }

    /// The button that cycles a PWM steam valve, on a panel whose profile has one.
    ///
    /// Not one of the six panel buttons and not part of the vocabulary. It works on every
    /// screen, menus included: the menu can be opened mid-steam, and losing valve control
    /// behind a menu is not acceptable.
    pub fn steam_valve(self) -> ButtonSet {
        match self {
            PanelLayout::Gs3 => ON_BOARD,
        }
    }

    /// The hold `buttons` start, where the machine is now, if they start one.
    ///
    /// Each hold belongs to a place, and a set held anywhere else arms nothing. Exact sets, so
    /// holding {5,6} arms neither. The host checks the place again when the hold fires, because
    /// seconds are long enough for the machine to have moved underneath the finger.
    pub fn hold_for(self, buttons: ButtonSet, menu: Option<MenuId>, screen: DisplayMode) -> Option<PanelHold> {
        match self {
            PanelLayout::Gs3 => match menu {
                Some(MenuId::ButtonTest) if buttons == ROUTINE_3 => Some(PanelHold::LeaveButtonTest),
                // Button 3 is the one that selects: hold what you would have pressed, and skip
                // the parameter screen. A meaning the menu has, not a hole in its capture.
                Some(_) if buttons == ROUTINE_2 => Some(PanelHold::RunSelectedRoutine),
                Some(_) => None,
                None if buttons == BREW => Some(PanelHold::OpenMenu),
                // The dose belongs to the idle screen: a three-second hold that silently
                // replaces a dose does not belong behind a menu or on a machine mid-shot.
                None if buttons == WATER && screen == DisplayMode::Idle => Some(PanelHold::TagDose),
                None => None,
            },
        }
    }

    /// The panel button a hold is on, for its light.
    pub fn hold_button(self, hold: PanelHold) -> usize {
        match (self, hold) {
            (PanelLayout::Gs3, PanelHold::OpenMenu) => BREW_BUTTON,
            (PanelLayout::Gs3, PanelHold::TagDose) => WATER_BUTTON,
            (PanelLayout::Gs3, PanelHold::RunSelectedRoutine) => 2,
            (PanelLayout::Gs3, PanelHold::LeaveButtonTest) => 3,
        }
    }
}
