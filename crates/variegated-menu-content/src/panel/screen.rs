//! Which machine screen is showing, and what the shared input vocabulary means on it.
//!
//! **Every screen reads one vocabulary** -- [`InputCommand`]'s `-`, `+`, Select, Return and
//! Menu -- against whatever it is showing. A Bluetooth dial sends the same commands down the
//! same path as a panel's buttons, so the two are one UI rather than two that drift. The menu is
//! one screen's reading of it; the idle screen, where a panel's buttons can carry meanings of
//! their own, is another (see [`super::layout`]).

use variegated_controller_types::{InputCommand, MachineMode};

use crate::machine::MenuIntent;

/// What the machine screen is showing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DisplayMode {
    /// The machine is off.
    Off,
    /// The machine is in power-save standby.
    PowerSaveStandby,
    /// On, and nothing running.
    Idle,
    /// A brew is running. On the GS3 this is the free brew's control surface.
    Brewing,
    /// The summary shown for a few seconds after a brew. A display's concern only: input reads
    /// it as [`Self::Idle`] -- see [`Self::for_input`].
    PostBrew,
    /// A routine is running.
    RoutineExecution,
}

impl DisplayMode {
    /// The screen input is read against.
    ///
    /// **Never [`Self::PostBrew`].** That summary window is a display concern; for input it
    /// reads as idle, because the shot is over and the buttons that start the next one should
    /// already work. A water pull is idle too: the tap has no screen of its own, and its own
    /// button is what stops it.
    ///
    /// The precedence is a display's: a routine outranks the brew it drives.
    pub const fn for_input(mode: MachineMode, routine_executing: bool, brewing: bool) -> Self {
        match mode {
            MachineMode::Off => Self::Off,
            MachineMode::PowerSaveStandby => Self::PowerSaveStandby,
            MachineMode::On => {
                if routine_executing {
                    Self::RoutineExecution
                } else if brewing {
                    Self::Brewing
                } else {
                    Self::Idle
                }
            }
        }
    }
}

/// What a machine screen does with one command of the shared vocabulary, the menu closed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ScreenAction {
    /// Open the menu, if the machine is not busy.
    OpenMenu,
    /// Step the free brew's target.
    AdjustFreeBrew {
        /// Up rather than down.
        increment: bool,
    },
    /// Move the free brew to its next control mode.
    AdvanceFreeBrewMode,
    /// Stop the brew.
    StopBrew,
    /// Cancel the running routine.
    CancelRoutine,
    /// Take the running routine's brew over as a free brew, at the duty the pump is at.
    TakeOverRoutine,
    /// Nothing on this screen.
    Nothing,
}

/// The machine screens' reading of the shared vocabulary.
///
/// A table of its own, apart from the host that carries it out, so the question "does this
/// button do anything here" -- which a panel's button lights ask of every button -- is answered
/// by the table that decides what a press does, rather than by a second copy of it.
pub fn screen_action(screen: DisplayMode, command: InputCommand) -> ScreenAction {
    match (screen, command) {
        // Refused when the machine is busy -- which covers the two screens below -- so a dial
        // cannot reach a menu the panel would not have opened.
        (_, InputCommand::Menu) => ScreenAction::OpenMenu,
        // The brewing screen drives the pump by hand: `-` and `+` dial the current mode's
        // target, Select advances the mode.
        (DisplayMode::Brewing, InputCommand::Decrement(_)) => {
            ScreenAction::AdjustFreeBrew { increment: false }
        }
        (DisplayMode::Brewing, InputCommand::Increment(_)) => {
            ScreenAction::AdjustFreeBrew { increment: true }
        }
        (DisplayMode::Brewing, InputCommand::Activate) => ScreenAction::AdvanceFreeBrewMode,
        (DisplayMode::Brewing, InputCommand::Return) => ScreenAction::StopBrew,
        // The only way to cancel from the vocabulary: a panel's function buttons do not reach
        // the routine screen.
        (DisplayMode::RoutineExecution, InputCommand::Return) => ScreenAction::CancelRoutine,
        // Select takes a routine over: the brew carries on, on the brewing screen, at the duty
        // the pump is at. The way out of a routine that has gone wrong mid-shot without losing
        // the shot.
        (DisplayMode::RoutineExecution, InputCommand::Activate) => ScreenAction::TakeOverRoutine,
        _ => ScreenAction::Nothing,
    }
}

/// The menu's reading of the shared vocabulary.
///
/// `Menu` is not here: opening is the host's, behind a busy gate the menu knows nothing about,
/// and an open menu is left alone by it.
pub const fn intent_for(command: InputCommand) -> Option<MenuIntent> {
    match command {
        InputCommand::Decrement(_) => Some(MenuIntent::Previous),
        InputCommand::Increment(_) => Some(MenuIntent::Next),
        InputCommand::Activate => Some(MenuIntent::Activate),
        InputCommand::Return => Some(MenuIntent::Back),
        InputCommand::Menu | InputCommand::Custom(_) => None,
    }
}
