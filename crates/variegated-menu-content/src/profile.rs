//! Which machine a panel is, and the chrome that follows from it.
//!
//! One tree, two panels that disagree about how you leave a screen. The GS3 has four
//! buttons and spends the fourth on Back; the Silvia has a rotary encoder with a single
//! falling edge and no hold gesture, so a list that cannot be left by a control has to be
//! leavable by a *row*. That difference is real and permanent, and this module is where it
//! is written down once instead of forked into two menu systems.
//!
//! [`ParameterListChrome`] is the precedent: both firmwares already declare one of those,
//! with exactly these three fields and exactly these two sets of values. [`MenuProfile`]
//! generalises it to the whole tree, and [`MenuProfile::parameter_chrome`] hands the
//! original back so there is one source for both.

use variegated_machine_menu::ParameterListChrome;

/// Which espresso machine's panel this is.
///
/// A **value**, never a cargo feature -- see the crate docs for the resolver-2 hazard that
/// makes the distinction load-bearing rather than stylistic.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Machine {
    /// The La Marzocco GS3 carrier: dual boiler, single group, a 428x168 TFT and
    /// optionally a 2x16 character LCD, driven by four buttons.
    Gs3,
    /// The Rancilio Silvia: single boiler, single group, a 128x64 mono OLED, driven by one
    /// rotary encoder.
    Silvia,
}

/// Every machine, for tests that must cover all of them.
///
/// A slice rather than a count, so adding a third machine is a compile error in every walk
/// that iterates it rather than a silently unvisited case.
pub const MACHINES: &[Machine] = &[Machine::Gs3, Machine::Silvia];

/// What leaving a number editor by the back control does.
///
/// Only meaningful where [`MenuProfile::back_control`] is true. The *time* editor's
/// behaviour is deliberately not here: it commits on Return on both panels, because a time
/// has two fields and button 3 is spent switching between them, which leaves 4 as the only
/// way off the screen -- so a 4 that discarded the edit would make the screen a dead end.
/// That is a property of the editor kind, not of the machine, and it lives with the tree.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum EditorAction {
    /// Discard the edit and return to the list.
    Cancel,
    /// Write the edit and return to the list.
    Commit,
}

/// The narrowest label budget, in ASCII columns, of any panel `machine` can be built with.
///
/// **Not derived from the enabled feature set.** The GS3's binding constraint is its 2x16
/// character LCD, which is behind `character-display` and *not* in that firmware's default
/// features -- so a budget that followed the features would be checked in one of the six
/// build configurations and ignored in the other five. A label that fits the TFT and
/// overflows the LCD is a label that silently loses its last characters on a panel nobody
/// built that day.
pub const fn label_columns(machine: Machine) -> usize {
    match machine {
        // The HD44780's list row is `{:<12.12}{:>4.4}` -- twelve columns of label and four
        // of value. `pad_or_truncate_to_16` cuts from the right, so an over-long label
        // would eat the value rather than itself.
        Machine::Gs3 => 12,
        // 128 px at FONT_6X10 is 21 columns, less the one the `!` marker reserves at the
        // right edge. Nothing is held to this today: with the tree shared, every row also
        // appears on the GS3 and is held to 12.
        Machine::Silvia => 20,
    }
}

/// Whether a machine's panel wraps at the ends of a list.
const fn wraps(machine: Machine) -> bool {
    match machine {
        // One physical button per direction, so "down" at the bottom has nowhere else to
        // mean.
        Machine::Gs3 => true,
        // A knob turns as far as you like; wrapping would make a long list feel like it
        // had no ends, and the scrollbar is the only other thing saying where you are.
        Machine::Silvia => false,
    }
}

/// How a panel is shaped, and what its controls can express.
///
/// Passed to the tree per call rather than stored on the state machine, the same decision
/// [`variegated_menu::ListGeometry`] documents: it is a property of the panel doing the
/// asking, and keeping it out of the state keeps that state a plain `Copy` payload with no
/// `&'static` in it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct MenuProfile {
    /// Which machine this is. With [`Self::button_test`], one of the two fields the tree's row
    /// visibility consults.
    pub machine: Machine,
    /// Rows on screen at once.
    pub visible_rows: usize,
    /// Whether moving past an end comes back at the other.
    pub wrap: bool,
    /// Whether every list draws a `<-` row at index 0.
    pub back_row: bool,
    /// Whether a dedicated back control exists.
    ///
    /// **Not `!back_row`.** A machine can have both, and the Silvia will the moment a
    /// Bluetooth dial is paired to it: `InputCommand::Return` already arrives over the
    /// comms link and is currently *dropped*, for want of anywhere to put it. Keeping the
    /// two fields separate is what makes accepting it a one-line change with a test behind
    /// it rather than a re-reading of every list.
    pub back_control: bool,
    /// Whether the input device can express a press-and-hold.
    ///
    /// False on the Silvia: its encoder button is read as a single falling edge, and there
    /// is no gesture to hang a hold on. The state machine still models holds -- refusing to
    /// would mean a second code path the day a Silvia grows a button -- but the intent
    /// never arrives and the hint never advertises it.
    pub holds: bool,
    /// What the back control does on a number editor. Meaningless without `back_control`.
    pub number_editor_back: EditorAction,
    /// Whether the panel has a row to spare for telling the user what the buttons do.
    ///
    /// The GS3's TFT does. The 2x16 LCD and the 128x64 OLED do not, and a hint they cannot
    /// draw must not be a string they have to decide to ignore.
    pub hints: bool,
    /// Whether the Service menu offers the button test.
    ///
    /// The test takes every short press as a button to show, so it is left only by holding
    /// Return. That needs both [`Self::back_control`] and [`Self::holds`], and a panel of
    /// buttons worth testing -- the GS3's. The Silvia has an encoder and a push.
    pub button_test: bool,
    /// Whether the panel announces refusals: a brew refused on an empty tank, a dose refused
    /// with nothing on the scale. The Silvia's display has no vocabulary for them.
    pub notices: bool,
    /// Whether the panel has settings of its own -- the screen's trim and which data points
    /// the routine screen draws. Both are the GS3's TFT; elsewhere their rows would do nothing,
    /// so they are not offered.
    pub panel_settings: bool,
    /// Whether the panel's buttons are lit, and the host works out what each shows.
    pub button_lights: bool,
    /// Whether a button cycles a PWM steam valve. The GS3's carrier has one on board; whether
    /// the valve is fitted is the firmware's build, whether the panel uses the button is this.
    pub steam_valve_button: bool,
}

impl MenuProfile {
    /// The GS3 carrier's panel.
    pub const GS3: Self = Self::for_machine(Machine::Gs3);

    /// The Silvia's panel.
    pub const SILVIA: Self = Self::for_machine(Machine::Silvia);

    /// The canonical profile for a machine.
    ///
    /// The fields stay public so a future panel can be described by hand, but neither
    /// firmware should build one: a profile whose `machine` disagrees with its chrome is a
    /// machine that navigates like the other one.
    pub const fn for_machine(machine: Machine) -> Self {
        match machine {
            Machine::Gs3 => Self {
                machine,
                visible_rows: 4,
                wrap: wraps(machine),
                // Button 4 is Back on every screen, so a row saying the same thing would
                // spend one of only four.
                back_row: false,
                back_control: true,
                holds: true,
                number_editor_back: EditorAction::Cancel,
                hints: true,
                button_test: true,
                notices: true,
                panel_settings: true,
                button_lights: true,
                steam_valve_button: true,
            },
            Machine::Silvia => Self {
                machine,
                visible_rows: 5,
                wrap: wraps(machine),
                back_row: true,
                back_control: false,
                holds: false,
                // Unreachable while `back_control` is false. `Cancel` rather than `Commit`
                // so that granting the Silvia a back control later is a change to one
                // field and not a change to what that field means.
                number_editor_back: EditorAction::Cancel,
                hints: false,
                button_test: false,
                notices: false,
                panel_settings: false,
                button_lights: false,
                steam_valve_button: false,
            },
        }
    }

    /// The narrowest label budget of any panel this machine can be built with.
    ///
    /// Derived rather than stored, so it cannot be set to something the panel disagrees
    /// with.
    pub const fn label_columns(&self) -> usize {
        label_columns(self.machine)
    }

    /// This panel's routine-parameter screen chrome.
    ///
    /// Both firmwares declare one of these by hand today. Deriving it here is what stops
    /// the parameter screen and the rest of the menu from disagreeing about how you leave
    /// a list on the same machine.
    pub const fn parameter_chrome(&self) -> ParameterListChrome {
        ParameterListChrome {
            back_row: self.back_row,
            visible_rows: self.visible_rows,
            wrap: self.wrap,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The GS3's chrome, pinned against the constants it has in the firmware today:
    /// `MENU_VISIBLE_ROWS = 4` (`gs3-firmware/src/menu.rs:49`) and `PARAMETER_CHROME
    /// { back_row: false, visible_rows: MENU_VISIBLE_ROWS, wrap: true }` (`:65`).
    ///
    /// This crate cannot depend on a firmware, so the values are literals here. That makes
    /// this a regression pin rather than a cross-check -- which is the whole of what it can
    /// be until the firmware's own constant is deleted in favour of this one.
    #[test]
    fn gs3_chrome_matches_the_firmware() {
        let p = MenuProfile::GS3;
        assert_eq!(p.visible_rows, 4);
        assert!(p.wrap);
        assert!(!p.back_row);
        assert_eq!(
            p.parameter_chrome(),
            ParameterListChrome { back_row: false, visible_rows: 4, wrap: true }
        );
    }

    /// The Silvia's, against `VISIBLE_ROWS = 5` (`silvia-firmware/src/list_menu.rs:137`)
    /// and `PARAMETER_CHROME { back_row: true, visible_rows: VISIBLE_ROWS, wrap: false }`
    /// (`silvia-firmware/src/rotary.rs:167`).
    #[test]
    fn silvia_chrome_matches_the_firmware() {
        let p = MenuProfile::SILVIA;
        assert_eq!(p.visible_rows, 5);
        assert!(!p.wrap);
        assert!(p.back_row);
        assert_eq!(
            p.parameter_chrome(),
            ParameterListChrome { back_row: true, visible_rows: 5, wrap: false }
        );
    }

    /// Every machine can be left from every list, one way or the other.
    ///
    /// A panel with neither a back row nor a back control has screens you can enter and
    /// not leave -- which is the failure the `<-` row exists to prevent, so it is worth
    /// asserting rather than assuming.
    #[test]
    fn every_machine_can_leave_a_list() {
        for &machine in MACHINES {
            let p = MenuProfile::for_machine(machine);
            assert!(p.back_row || p.back_control, "{machine:?} cannot leave a list");
        }
    }

    /// A profile always describes the machine it names.
    #[test]
    fn profiles_agree_with_their_machine() {
        for &machine in MACHINES {
            let p = MenuProfile::for_machine(machine);
            assert_eq!(p.machine, machine);
            assert_eq!(p.label_columns(), label_columns(machine));
            assert_eq!(p.wrap, wraps(machine));
        }
    }

    /// A hold that no control can express must not be advertised, and a hint that no panel
    /// can draw must not be one either.
    #[test]
    fn the_silvia_advertises_nothing_it_cannot_do() {
        let p = MenuProfile::SILVIA;
        assert!(!p.holds, "the encoder has one falling edge and no hold gesture");
        assert!(!p.hints, "the 128x64 panel has no row to spare for a hint");
    }

    /// Every label budget leaves room for a value beside it.
    ///
    /// The two narrow panels split a row between a label and a number; a budget equal to
    /// the panel's full width would mean a label that is legal and a value that has
    /// nowhere to go.
    #[test]
    fn label_budgets_leave_room_for_a_value() {
        assert!(label_columns(Machine::Gs3) < 16, "the HD44780 row is 16 columns");
        assert!(label_columns(Machine::Silvia) < 21, "128px at FONT_6X10 is 21 columns");
    }
}
