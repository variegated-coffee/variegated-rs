//! The GS3's front panel.
//!
//! # The pins
//!
//! MCP23017 Port A. Pins 0-5 are the six panel buttons, numbered 1-6 on the machine. Pin 6
//! is the MP paddle switch and is **masked out** -- nothing in this firmware reads it, and
//! an engaged paddle used to land in every `ButtonSet` and silently turn every press into a
//! two-button set. Pin 7 is the on-board button, acted on only under `pwm-steam-valve`,
//! where it cycles the steam valve. See `ACTIVE_BUTTON_MASK`.
//!
//! # One vocabulary, read per screen
//!
//! The panel speaks [`InputCommand`] -- `-`, `+`, Select, Return, Menu -- and **every screen
//! reads that one vocabulary against whatever it is showing**. A Bluetooth dial sends the
//! same five commands down the same path, so the two are one UI rather than two that drift.
//!
//! The **idle screen is the exception**: there the six buttons carry machine-specific
//! meanings of their own, and those are *hardware-only*. A dial cannot start a shot by being
//! turned, which is the whole reason this split exists.
//!
//! | Screen | 1 | 2 | 3 | 4 | 5 | 6 | `{5,3}` |
//! |---|---|---|---|---|---|---|---|
//! | **Idle** | Routine 0 | Routine 1 | Routine 2 | Routine 3 | Brew | Water | Power |
//! | **Brewing** | `-` **target** | `+` **target** | Select **= next mode** | Return **= stop** | **stop** | -- | -- |
//! | **Routine running** | `-` | `+` | Select | Return **= cancel** | -- | -- | -- |
//! | **Standby / Off** | `-` | `+` | Select | Return | -- | -- | Power |
//! | **Menu open** | `-` | `+` | Select | Return | -- | -- | -- |
//!
//! The dashes outside the idle row are that vocabulary having **nothing to act on**, not a
//! hole in the capture. On the routine and resting screens `-`, `+` and Select reach a screen
//! with no rows and no value, so they do nothing; Return is the one those screens give a
//! meaning. That is why the dial's Return also stops a brew and cancels a routine, without a
//! line of code that knows a dial exists.
//!
//! **The brewing screen is a free brew's control surface**, and reads the whole vocabulary:
//! `-` and `+` dial the pump target, Select advances the control mode — duty cycle, pressure,
//! input flow, and round — with bumpless transfer. The model is
//! [`variegated_machine_menu::FreeBrewState`], shared with the Silvia's encoder; the panel's
//! mode chip and `COMMAND` figure are already fed from `brew_control_target`, so the readout
//! follows without any display work here.
//!
//! Button 5 stopping a brew is the one **hardware-only** meaning outside the idle screen: the
//! button that started it stops it. The dial does not need it -- Return does the same thing.
//!
//! | Hold | Screen | Action |
//! |---|---|---|
//! | 5, 1.5 s | any, menu closed | Enter menu mode (refused while busy) |
//! | 6, 3 s | **idle only** | `TagDoseFromScale(GroupScale(SingleGroup))` |
//! | 3, 1.5 s | menu open | Run the selected routine |
//!
//! `{5,3}` is the *only* power control on the panel, and it is unchanged: `On -> Off`,
//! anything else (incl. `PowerSaveStandby`) `-> On`. It is inert while brewing or running a
//! routine -- stop the machine first. Standby itself is reachable only from the Settings
//! menu; there is deliberately no chord for it.
//!
//! The old "any button while Off turns it On" rule is gone -- it made every button a power
//! button, which is exactly what makes a deliberate chord worth having.
//!
//! **Dispatch is on exact button sets**, so a chord is never a superset match: `{5,3}` powers
//! the machine and does not also start a brew, and `{5,6}` does nothing at all rather than
//! doing two things.
//!
//! Long holds are measured **from finger-down**, not from the hold event. The recognizer
//! emits `PressAndHoldStart` at `SETTLING_DELAY_MS + PRESS_AND_HOLD_THRESHOLD_MS` (550 ms)
//! after the button goes down, so that offset is subtracted in `check_long_hold` and the
//! thresholds there are the numbers a user actually experiences.
//!
//! # Menu mode
//!
//! Entered by holding button 5. It captures the **six panel buttons**; the on-board
//! steam-valve button is not one of them and keeps working, because the menu can be opened
//! mid-steam and losing valve control behind a menu is not acceptable.
//!
//! **Buttons 1 and 2 are marked `-` and `+` on the panel**, and that is the whole rule for
//! what they do here: 1 is *less* or *previous*, 2 is *more* or *next*. Every menu screen is
//! that one rule read against whatever it is showing.
//!
//! | Input | In a list | In a value editor |
//! |---|---|---|
//! | Tap 1 (`-`) | Selection **up**, wrapping | **Decrease** |
//! | Tap 2 (`+`) | Selection **down**, wrapping | **Increase** |
//! | Tap 3 | Activate | Confirm |
//! | Tap 4 | Pop; popping the root leaves menu mode | Cancel |
//! | Hold 3, 1.5 s | **Run the selected routine**, skipping its parameter screen | — |
//!
//! A list is not a third direction to learn: `-` moves towards the top of it because the top
//! is the previous item, which is the same thing `-` means to a number. Each screen's hint row
//! names what its own buttons do, so nobody has to derive it.
//!
//! **Button 3's hold is a meaning the menu has, not a hole in its capture.** Tapping a routine
//! deliberately never runs it -- it always opens the parameter screen, so that what a press
//! does is predictable before it is made. A hold is a separate, deliberate gesture, so it can
//! carry the shortcut without weakening that rule; see [`crate::menu::activate_hold`], which
//! also owns the two conditions under which it refuses. Button 5's hold is dropped here --
//! re-opening an open menu is meaningless -- and every other hold and chord stays inert.
//!
//! **Button 6's dose capture is not available here**, and is not available anywhere but the
//! idle screen. It used to fire on every screen, menus included, on the reasoning that
//! capturing a dose is what a user is doing while standing at a parameter screen. That put a
//! three-second hold that silently overwrites a dose behind every screen in the machine; it
//! now belongs to the one screen whose buttons are about the shot in front of you.
//!
//! Entry is refused while brewing, dispensing or running a routine, but is **not** gated on
//! machine mode -- provisioning a machine should not require heating it. The menu's content
//! lives in [`crate::menu`]; this module owns only the input half.
//!
//! # Architecture
//!
//! 1. **Event Recognition** lives in [`variegated_buttons`], not here. It turns samples into
//!    `Press` / `PressAndHoldStart` / `PressAndHoldChange` / `PressAndHoldStop`, groups
//!    near-simultaneous presses over 50 ms, and separates press from hold at 500 ms. It is in
//!    its own crate so it can be host-tested: it takes milliseconds as a `u64`, because a test
//!    binary that links `embassy-time` without a time driver fails at link on
//!    `_embassy_time_now`.
//!
//!    A recognised hold never also emits a `Press`, which is what lets a held button 5 open
//!    the menu without also toggling the brew.
//!
//! 2. **Event Handling** (`ButtonEventHandler`): events to machine commands, and the menu's
//!    position, which this task owns because it owns input
//!
//! 3. **Main Task** (`button_controller_task`): coordinates the two, and publishes the menu
//!    over `MENU_WATCH` for the read-only display tasks

use alloc::vec;
use alloc::vec::Vec;
use defmt;
use embassy_futures::select::{select, Either};
use embassy_sync::channel::Sender;
use variegated_rp235x_atomic_raw_mutex::AtomicRawMutex;
use embassy_time::{Instant, Timer};
use variegated_controller_types::{
    InputCommand, MachineCommand, MachineMode, RoutineIndex, ScaleSelector,
    SingleGroupControllerGroups, Status,
};
use variegated_mcp230xx::{Port, InterruptMode};

/// The expander the six buttons are read through.
///
/// The carrier's MCP23017 at 0x20 on the internal bus, or with `eyespi-hmi` the HMI board's
/// MCP23008 at 0x20 on the Qwiic bus. Buttons are pins 0-5 of port A on both -- in opposite
/// orders, which [`button_set_from_port_a`] undoes -- and every call
/// this task makes is one the driver offers for either chip, so the chip is this alias and
/// nothing else. An alias rather than a generic because an embassy task cannot be generic.
#[cfg(not(feature = "eyespi-hmi"))]
pub type ButtonExpander = variegated_mcp230xx::Mcp23017<
    embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice<
        'static,
        embassy_sync::blocking_mutex::raw::NoopRawMutex,
        embassy_rp::i2c::I2c<'static, embassy_rp::peripherals::I2C1, embassy_rp::i2c::Async>,
    >,
    embassy_time::Delay,
>;
#[cfg(feature = "eyespi-hmi")]
pub type ButtonExpander = variegated_mcp230xx::Mcp23008<crate::QwiicI2CDevice, embassy_time::Delay>;
use variegated_buttons::{
    ButtonEvent, ButtonEventRecognizer, ButtonSet, PRESS_AND_HOLD_THRESHOLD_MS, SETTLING_DELAY_MS,
};
use crate::StatusSubscriber;
use crate::display_state::DisplayMode;
use crate::menu::{
    self, EditorState, MenuContext, MenuData, MenuFetch, MenuId, MenuSender, MenuSnapshot,
    WifiRequest, LIST_FUNCTION_ROUTINES,
};
use variegated_menu_content::machine::{
    MenuEffect, MenuIntent, MenuMachine, PanelSetting,
};
use variegated_menu_content::MenuProfile;
use variegated_menu_content::tree::ExternalScreen;
#[cfg(feature = "eyespi-hmi")]
use variegated_gs3_panel::lights::{self, ButtonLight, Hold, HoldPhase, Power, Scene, BUTTONS, FUNCTION_BUTTONS};

/// Which panel this is, for the shared tree.
///
/// A `const` rather than a feature: both espresso firmwares are in `default-members`, so a
/// bare `cargo build` compiles them in one cargo invocation and resolver 2 would unify a
/// per-machine feature across both binaries. See `variegated-menu-content`'s crate docs.
pub(crate) const PANEL: MenuProfile = MenuProfile::GS3;

/// This panel's reading of the shared input vocabulary.
///
/// One mapping, so the four buttons and a Bluetooth dial cannot mean different things by the
/// time they reach the menu. `Menu` is not here: opening is [`ButtonEventHandler::open_menu`],
/// which has a busy gate the menu itself knows nothing about.
const fn intent_for(command: InputCommand) -> Option<MenuIntent> {
    match command {
        InputCommand::Decrement(_) => Some(MenuIntent::Previous),
        InputCommand::Increment(_) => Some(MenuIntent::Next),
        InputCommand::Activate => Some(MenuIntent::Activate),
        InputCommand::Return => Some(MenuIntent::Back),
        InputCommand::Menu | InputCommand::Custom(_) => None,
    }
}
use variegated_controller_lib::routine::{Routine, RoutineRepository as RoutineRepositoryTrait};
use variegated_controller_lib::schedule::ScheduleStore as ScheduleStoreTrait;
use variegated_controller_types::Configuration;
use variegated_controller_types::panel::{PanelDataPoints, PanelOrigin};
// The panel origin's store is reached through the trait, like every other settings store.
use variegated_controller_lib::settings::SettingsStorage;
use variegated_machine_menu::{
    apply_schedule_change, parameter_adjustable, routine_rows, schedule_rows, FreeBrewMeasurements,
    FreeBrewState, ParameterValues, RoutineRows, ScheduleChange,
};

/// Button indices for routine control (buttons 0-3)
const ROUTINE_BUTTON_0: usize = 0;    // Button 1 (Pin 0) - Triggers routine 0
const ROUTINE_BUTTON_1: usize = 1;    // Button 2 (Pin 1) - Triggers routine 1
const ROUTINE_BUTTON_2: usize = 2;    // Button 3 (Pin 2) - Triggers routine 2
const ROUTINE_BUTTON_3: usize = 3;    // Button 4 (Pin 3) - Triggers routine 3

/// Button indices for specific functions
const BREWING_BUTTON: usize = 4;      // Button 5 (Pin 4)
const WATER_TAP_BUTTON: usize = 5;    // Button 6 (Pin 5)

/// How long a refused gesture is announced for.
///
/// The same five seconds `DISPLAY_POPUP_DURATION_MS` gives a captured dose, and deliberately
/// the same: the two are the two possible outcomes of one gesture, and an operator who has
/// learned how long the confirmation stays up should not find the refusal behaving differently.
const NOTICE_DURATION: embassy_time::Duration = embassy_time::Duration::from_millis(5000);

/// How long button 5 is held to open the menu, from finger-down. See
/// [`ButtonEventHandler::check_long_hold`] for why these durations are what they are.
const MENU_HOLD_MS: u64 = 1500;
/// How long button 6 is held on the idle screen to capture the dose, from finger-down.
const DOSE_TAG_HOLD_MS: u64 = 3000;
/// How long after finger-down the recognizer reports a hold, and so how much of each hold
/// above has already gone by when the handler first hears of it.
const HOLD_EVENT_OFFSET_MS: u64 = SETTLING_DELAY_MS + PRESS_AND_HOLD_THRESHOLD_MS;

/// How long a fired hold's double flash is kept on the lights. It has to outlive the screen
/// change the hold causes -- the menu opening turns button 5 off -- and a little over the
/// flash itself, which is four 90 ms steps.
#[cfg(feature = "eyespi-hmi")]
const HOLD_CONFIRM_MS: u64 = 600;

const MP_PADDLE_SWITCH_BUTTON: usize = 6;

const ON_BOARD_BUTTON: usize = 7;

const SET_ROUTINE_0: ButtonSet = ButtonSet::from_bits(1 << ROUTINE_BUTTON_0);
const SET_ROUTINE_1: ButtonSet = ButtonSet::from_bits(1 << ROUTINE_BUTTON_1);
const SET_ROUTINE_2: ButtonSet = ButtonSet::from_bits(1 << ROUTINE_BUTTON_2);
const SET_ROUTINE_3: ButtonSet = ButtonSet::from_bits(1 << ROUTINE_BUTTON_3);
const SET_BREW: ButtonSet = ButtonSet::from_bits(1 << BREWING_BUTTON);
const SET_WATER_TAP: ButtonSet = ButtonSet::from_bits(1 << WATER_TAP_BUTTON);
/// Buttons 5 and 3 together: the only way to wake or sleep the machine from the panel.
const SET_POWER: ButtonSet =
    ButtonSet::from_bits((1 << BREWING_BUTTON) | (1 << ROUTINE_BUTTON_2));
#[cfg(feature = "pwm-steam-valve")]
const SET_STEAM_VALVE: ButtonSet = ButtonSet::from_bits(1 << ON_BOARD_BUTTON);

/// The pins `handle_press` acts on.
///
/// Pin 6 is the MP paddle switch and pin 7 is the on-board button. Both were landing in
/// every `ButtonSet`, because this masked with `0xFF` while its own comment said six
/// buttons. With `count() == 1` gating every action, an engaged paddle switch turned every
/// button press into a two-button set and dropped it in silence -- and now that chords mean
/// something, `{paddle, 5}` would be one bit away from a real one.
///
/// Nothing else in the firmware reads pin 6; the only other mention of it is its pull-up
/// below, which stays, because a floating input on an interrupt-on-change port is noise.
#[cfg(not(feature = "pwm-steam-valve"))]
const ACTIVE_BUTTON_MASK: u8 = 0b0011_1111;
/// Bit 7 is the on-board button, which cycles the steam valve in this configuration and only
/// in this one.
#[cfg(feature = "pwm-steam-valve")]
const ACTIVE_BUTTON_MASK: u8 = 0b1011_1111;

/// Read a sample from Port A, dropping the pins this build does not act on.
///
/// The EyeSPI HMI board wires its buttons the other way round from the carrier: BTN_1 is on
/// GP5 and BTN_6 on GP0. Its sample is mirrored across the six button pins here, so that
/// everything from here on sees button n as bit n-1 on either board. GP6 and GP7 are not
/// connected there, and read as released.
fn button_set_from_port_a(sample: u8) -> ButtonSet {
    #[cfg(feature = "eyespi-hmi")]
    let sample = (sample.reverse_bits() >> 2) | 0b1100_0000;
    ButtonSet::from_active_low(sample, ACTIVE_BUTTON_MASK)
}

/// What a panel button set means on a given screen.
///
/// Everything but [`Self::Logical`] is a **hardware-only** meaning: it belongs to the panel
/// and cannot be reached by a Bluetooth input device, which is what stops a dial from starting
/// a shot. `Logical` is the shared vocabulary, and reaches exactly the same code an input
/// device's command does.
enum PanelMeaning {
    /// Run function routine `n`. Never a cancel -- see [`ButtonEventHandler::routine_command`].
    Routine(u8),
    ToggleBrew,
    ToggleWater,
    TogglePower,
    Logical(InputCommand),
    /// Nothing on this screen.
    Inert,
}

/// The four panel buttons that carry the shared vocabulary.
///
/// **Buttons 1 and 2 are marked `-` and `+` on the panel**, and that is the whole mapping:
/// 1 is *less* or *previous*, 2 is *more* or *next*. 3 selects and 4 goes back.
///
/// `Increment`/`Decrement` carry 1: a button is one step. The count exists for a dial, which
/// batches a turn into a single message.
fn logical_for(buttons: ButtonSet) -> Option<InputCommand> {
    match buttons {
        SET_ROUTINE_0 => Some(InputCommand::Decrement(1)),
        SET_ROUTINE_1 => Some(InputCommand::Increment(1)),
        SET_ROUTINE_2 => Some(InputCommand::Activate),
        SET_ROUTINE_3 => Some(InputCommand::Return),
        _ => None,
    }
}

fn logical_or_inert(buttons: ButtonSet) -> PanelMeaning {
    match logical_for(buttons) {
        Some(command) => PanelMeaning::Logical(command),
        None => PanelMeaning::Inert,
    }
}

/// The panel's meaning table, with the menu already handled by the caller.
///
/// This is the module doc's matrix in one place. The idle screen is the only one that gives
/// its buttons machine-specific meanings; every other screen maps buttons 1-4 into the shared
/// vocabulary and lets [`ButtonEventHandler::apply_logical`] decide what that screen makes of
/// it -- which for most of them is nothing, because `-`, `+` and Select applied to a machine
/// screen have no rows and no value to act on.
///
/// Dispatch is on **exact** sets, so a chord is never a superset match.
fn resolve(screen: DisplayMode, buttons: ButtonSet) -> PanelMeaning {
    // The chord first. It is an exact set, but the two buttons it is made of mean different
    // things on the screens where it works, and putting it in each arm would be three copies
    // of one rule.
    if buttons == SET_POWER {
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
        // `PostBrew` is here because `ButtonEventHandler::screen` never returns it -- the
        // three-second summary is a display concern and the buttons are already the next
        // shot's. Named anyway so this match stays exhaustive and stays right if that changes.
        DisplayMode::Idle | DisplayMode::PostBrew => match buttons {
            SET_ROUTINE_0 => PanelMeaning::Routine(ROUTINE_BUTTON_0 as u8),
            SET_ROUTINE_1 => PanelMeaning::Routine(ROUTINE_BUTTON_1 as u8),
            SET_ROUTINE_2 => PanelMeaning::Routine(ROUTINE_BUTTON_2 as u8),
            SET_ROUTINE_3 => PanelMeaning::Routine(ROUTINE_BUTTON_3 as u8),
            SET_BREW => PanelMeaning::ToggleBrew,
            SET_WATER_TAP => PanelMeaning::ToggleWater,
            _ => PanelMeaning::Inert,
        },
        // Button 5 is the one hardware-only meaning outside the idle screen: the button that
        // started the shot stops it. Button 4 stops it too, but as `Return` -- so a dial's
        // Return key does, and this arm needs no line about dials.
        DisplayMode::Brewing => match buttons {
            SET_BREW => PanelMeaning::ToggleBrew,
            _ => logical_or_inert(buttons),
        },
        // A routine drives the brew itself, so button 5 is not its stop -- `Return` is, and
        // `CancelRoutine` is what it sends. Standby and Off have no machine meanings at all:
        // the chord above wakes them, and holding 5 opens the menu.
        DisplayMode::RoutineExecution | DisplayMode::PowerSaveStandby | DisplayMode::Off => {
            logical_or_inert(buttons)
        }
    }
}

/// What a machine screen does with one command of the shared vocabulary, the menu closed.
#[derive(Clone, Copy, PartialEq, Eq)]
enum ScreenAction {
    OpenMenu,
    AdjustFreeBrew { increment: bool },
    AdvanceFreeBrewMode,
    StopBrew,
    CancelRoutine,
    Nothing,
}

/// The machine screens' reading of the shared vocabulary.
///
/// A table of its own, apart from [`ButtonEventHandler::apply_logical`] which carries it out,
/// so that the question "does this button do anything here" -- which the EyeSPI HMI board's
/// lights ask of every button on every change -- is answered by the table that decides what
/// a press does, rather than by a second copy of it.
fn screen_action(screen: DisplayMode, command: InputCommand) -> ScreenAction {
    match (screen, command) {
        // Refused when the machine is busy, which covers the two screens below -- so a dial
        // cannot reach a menu the panel would not have opened.
        (_, InputCommand::Menu) => ScreenAction::OpenMenu,
        // The brewing screen drives the pump by hand: `-` and `+` dial the current mode's
        // target, Select advances the mode. The panel's chip and `COMMAND` figure are already
        // fed from `brew_control_target`, so these need no display work -- the readout follows
        // the command round through the controller.
        (DisplayMode::Brewing, InputCommand::Decrement(_)) => {
            ScreenAction::AdjustFreeBrew { increment: false }
        }
        (DisplayMode::Brewing, InputCommand::Increment(_)) => {
            ScreenAction::AdjustFreeBrew { increment: true }
        }
        (DisplayMode::Brewing, InputCommand::Activate) => ScreenAction::AdvanceFreeBrewMode,
        // The brewing screen's reading of Return. Button 5 says the same thing in hardware;
        // see `resolve`.
        (DisplayMode::Brewing, InputCommand::Return) => ScreenAction::StopBrew,
        // The routine screen's reading of it. This is now the *only* way to cancel from the
        // panel: buttons 1-4 used to send `CancelRoutine` whenever one was running, and they no
        // longer reach this screen at all. See `routine_command`.
        (DisplayMode::RoutineExecution, InputCommand::Return) => ScreenAction::CancelRoutine,
        _ => ScreenAction::Nothing,
    }
}

// ============================================================================
// Event Handling
// ============================================================================

#[cfg(feature = "pwm-steam-valve")]
#[derive(Debug, Clone, Copy, PartialEq, defmt::Format)]
enum SteamValveState {
    Off,
    Low,      // 25%
    Medium,   // 50%
    High,     // 75%
    Full,     // 100%
}

#[cfg(feature = "pwm-steam-valve")]
impl SteamValveState {
    fn next(&self) -> Self {
        match self {
            Self::Off => Self::Low,
            Self::Low => Self::Medium,
            Self::Medium => Self::High,
            Self::High => Self::Full,
            Self::Full => Self::Off,
        }
    }

    fn to_valve_openness(&self) -> u8 {
        match self {
            Self::Off => 0,
            Self::Low => 25,
            Self::Medium => 50,
            Self::High => 75,
            Self::Full => 100,
        }
    }

    fn from_valve_openness(openness: u8, is_steaming: bool) -> Self {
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
}

/// Button event handler - translates events to machine commands
/// Maintains machine state for toggle behavior
pub struct ButtonEventHandler {
    /// Current brewing state (from status subscription)
    brewing_active: bool,
    /// Current water dispensing state (from status subscription)
    water_dispensing_active: bool,
    /// Steam valve state
    #[cfg(feature = "pwm-steam-valve")]
    steam_valve_state: SteamValveState,
    /// Current routine execution state (from status subscription)
    routine_executing: bool,
    /// Which pump control mode a free brew is being driven in, and the target dialled into
    /// each. **Held here rather than read out of `Status` per press**, and deliberately:
    /// `Status` lands at ~10 Hz, so two presses inside one period would both read the same
    /// pre-update value and the second would be swallowed.
    ///
    /// Re-seeded from the controller at the start of each brew, so it cannot drift across
    /// shots -- see [`Self::update_status`].
    free_brew: FreeBrewState,
    /// What the group is measuring, for the setpoint sync half of bumpless transfer.
    free_brew_measurements: FreeBrewMeasurements,
    /// Current machine mode (from status subscription)
    machine_mode: MachineMode,
    /// The projection of `Status` the menu reads, refreshed by `update_status`.
    menu_context: MenuContext,
    /// Where the menu is, and what it is half-editing. Owned here rather than by the display
    /// because this task owns input, and a selection that lived on the far side of a channel
    /// would move a frame after the button that moved it.
    ///
    /// The *deciding* is not here: `MenuMachine::handle` is a pure function in
    /// `variegated-menu-content`, which is where it can be walked by a test. This task feeds
    /// it intents and carries out the effects it names -- which is what it was already doing
    /// for commands, since `handle_event` returned them rather than sending them.
    menu: MenuMachine,
    /// A provisioning command that has been sent and not yet confirmed by a `Status`.
    ///
    /// Owned here for the same reason the menu is: this task is the one that sent it.
    wifi_request: Option<WifiRequest>,
    /// The routine list backing `MenuId::Routines`, once fetched.
    ///
    /// Fetched by the task loop when that menu opens and dropped when it closes, rather than
    /// rebuilt per iteration: the repository is RAM-cached after its first load, but the ESP
    /// transceiver holds its lock for the length of a chunked routine read, and stalling the
    /// input loop behind that would make the brew button unresponsive.
    ///
    /// `Option`, not an empty `Vec` standing in for "not yet": a machine with no custom
    /// routines has an empty list and it is a correct answer.
    routines: Option<RoutineRows>,
    /// The routine a parameter screen is open on, and which one it is.
    ///
    /// Cloned out of the repository, because the screen needs its parameter names and units
    /// on every frame and re-locking for them is what the Silvia does and should not.
    ///
    /// Doubly optional: the outer says whether the fetch has happened, the inner is its
    /// result. A routine deleted over HTTP while its screen was open must still count as
    /// fetched, or `pending_fetch` asks for it again on every iteration and takes the
    /// repository lock in the input loop, forever.
    routine: Option<(RoutineIndex, Option<Routine>)>,
    /// The schedule list backing `MenuId::Schedules`, once fetched.
    ///
    /// **This task is the sole builder**, and publishes it to both displays in
    /// [`MenuConfigSnapshot`] rather than letting each side fetch its own. Two sides fetching
    /// a sparse-indexed list independently is two chances to disagree about its length, and
    /// this list changes under the user: toggling `Enabled` rewrites it.
    ///
    /// `Option`, not an empty `Vec` standing in for "not yet": a machine with no schedules has
    /// an empty list and that is a correct answer, drawn as `menu::empty_label`.
    schedules: Option<variegated_machine_menu::ScheduleRows>,
    /// A schedule rewrite the user has asked for and this task has not yet resolved.
    ///
    /// Deferred rather than turned into a command on the spot, because building the command
    /// needs the stored `ScheduleItem` and the press path is deliberately synchronous -- the
    /// store's lock must not be taken in the event handler, for the reason the routine
    /// repository's is not. Resolved in the task loop, at most one iteration later.
    pending_schedule_change: Option<(u32, ScheduleChange)>,
    /// Whether `schedules` has changed since the display tasks were last told.
    ///
    /// A toggle has to reach the panels without waiting for the next `Configuration`, which
    /// the controller republishes only every ten seconds -- and which does not currently
    /// republish on a schedule change at all.
    schedules_dirty: bool,
    /// What the menu reads out of `Configuration`, from that channel.
    ///
    /// A projection, not the `Configuration` it came from: that struct is far too large to
    /// hold on this task. It was a single `Option<f32>` -- the brew boiler's ceiling -- until
    /// the Settings menu grew rows backed by more of it.
    menu_config: crate::menu::MenuConfig,
    /// Where the panel's content sits inside the bezel's aperture.
    ///
    /// **This task owns it**, unlike everything else on this screen: it has a settings key of
    /// its own, no `MachineCommand`, and no reason to reach the controller. Loaded from flash
    /// at startup, written on confirm, and published to the display tasks on the config watch.
    ///
    /// Before flash has been read it is the shipped default, which is what the firmware has
    /// always drawn at -- so a machine that has never been trimmed never moves.
    panel_origin: PanelOrigin,
    /// Whether [`Self::panel_origin`] has changed and has not been written to flash yet.
    ///
    /// The same shape as `schedules_dirty` and for the same reason: the press is handled in a
    /// synchronous function and the store is behind an async mutex.
    panel_origin_dirty: bool,
    /// Which optional data points the routine screen may draw.
    ///
    /// Owned here for [`Self::panel_origin`]'s reasons exactly: its own settings key, no
    /// `MachineCommand`, and nothing the controller needs to know. Before flash has been read
    /// it is the shipped default, which draws everything measurable -- so a machine that has
    /// never been told otherwise shows the same panel it always did.
    panel_data_points: PanelDataPoints,
    /// Whether [`Self::panel_data_points`] has changed and has not been written to flash yet.
    panel_data_points_dirty: bool,
    /// The group scale's live reading, for the dose-capture gate.
    ///
    /// Kept here rather than reached for, like every other projection on this task: a `Status`
    /// is far too large to hold, and this is the one number the button 6 hold needs in order
    /// to know whether the gesture can work at all.
    group_weight: Option<variegated_controller_types::WeightType>,
    /// A refusal waiting to be published to the displays. See [`crate::menu::Notice`].
    notice: Option<crate::menu::Notice>,
    /// The service operation the controller last published as running.
    service_action: Option<variegated_controller_types::ServiceAction>,
    /// A command produced where no caller is waiting to send it: the stop a service screen
    /// sends when the busy guard in [`Self::update_status`] closes the menu over it. The task
    /// loop sends it.
    pending_command: Option<MachineCommand>,
    /// The Bluetooth associations, for the Bluetooth submenu's rows.
    ///
    /// Kept beside the projection rather than in it because it is a list of rows rather than
    /// a scalar, and `MenuConfig` is `Copy` on purpose. At most four short entries.
    bluetooth: Option<variegated_controller_types::bluetooth::BluetoothPeripheralList>,
    /// When the current hold of exactly button 3 started, for run-a-routine-from-the-list.
    ///
    /// **Armed only while the menu is open.** Outside it button 3 taps to run function
    /// routine 2, and a hold there has never meant anything; giving it a meaning in one mode
    /// only is what keeps it from colliding with that.
    button_3_hold_start: Option<Instant>,
    /// When the current hold of exactly button 4 started, for leaving the button test.
    ///
    /// **Armed only while the button test is showing**, which takes every short press as a
    /// button to show and so has no other way out.
    button_4_hold_start: Option<Instant>,
    /// The panel buttons down in the latest sample, raw -- not the recognizer's debounced
    /// reading -- for the button test.
    raw_buttons: ButtonSet,
    /// When the current hold of exactly button 5 started, for the menu long hold.
    button_5_hold_start: Option<Instant>,
    /// When the current hold of exactly button 6 started, for the dose-tag long hold.
    button_6_hold_start: Option<Instant>,
    /// The last dose seen in `Status.pending_shot_annotations`.
    ///
    /// Kept so the re-seed below can be **edge-triggered**. `Status` republishes at ~10 Hz
    /// with the same value in it, and re-seeding on presence rather than on change would
    /// overwrite a hand-dialled parameter ten times a second.
    ///
    /// A projection of the annotation block rather than a copy of it, for the reason
    /// `MenuContext` is a projection of `Status`: this task holds neither.
    pending_dose: Option<f32>,
    /// Which peripherals are answering, for deciding whether a routine can run.
    ///
    /// Kept in full, unlike `pending_dose`, because the question is per-capability and the
    /// answer needs the whole map. It is a bounded `FnvIndexMap` of sixteen small entries,
    /// which is the one part of `Status` cheap enough to hold here.
    peripheral_status: variegated_controller_types::PeripheralStatus,
    /// What this machine declares it can sense.
    ///
    /// `None` until the first menu fetch latches it from `MACHINE_DEFINITION_REF`, which is
    /// behind an async mutex where `menu_data` is sync. It never changes after boot.
    machine_definition: Option<&'static variegated_controller_types::MachineDefinition>,
    /// Each function slot's prerequisites, or `None` for an empty slot, for the function
    /// buttons' lights. Only the prerequisites: the lights ask whether a slot can run, and
    /// four whole routines would be their steps and parameters held for that.
    #[cfg(feature = "eyespi-hmi")]
    function_prerequisites: [Option<Vec<variegated_controller_lib::routine::RoutinePrerequisite>>; FUNCTION_BUTTONS],
    /// The `ROUTINES_GENERATION` the slots above were read at, or `None` before the first
    /// read.
    #[cfg(feature = "eyespi-hmi")]
    routines_generation: Option<u32>,
    /// Heating or ready, from the last `Status`.
    #[cfg(feature = "eyespi-hmi")]
    readiness: variegated_gs3_panel::view::Readiness,
    /// A hold that just fired, and until when its button flashes to say so.
    #[cfg(feature = "eyespi-hmi")]
    hold_confirmed: Option<(usize, Instant)>,
}

impl ButtonEventHandler {
    /// Create a new button event handler
    pub fn new() -> Self {
        Self {
            brewing_active: false,
            water_dispensing_active: false,
            #[cfg(feature = "pwm-steam-valve")]
            steam_valve_state: SteamValveState::Off,
            routine_executing: false,
            free_brew: FreeBrewState::default(),
            free_brew_measurements: FreeBrewMeasurements::default(),
            machine_mode: MachineMode::Off,
            menu_context: MenuContext::default(),
            menu: MenuMachine::closed(),
            wifi_request: None,
            routines: None,
            routine: None,
            schedules: None,
            pending_schedule_change: None,
            schedules_dirty: false,
            menu_config: crate::menu::MenuConfig::default(),
            panel_origin: PanelOrigin::DEFAULT,
            panel_origin_dirty: false,
            panel_data_points: PanelDataPoints::DEFAULT,
            panel_data_points_dirty: false,
            group_weight: None,
            notice: None,
            service_action: None,
            pending_command: None,
            bluetooth: None,
            button_3_hold_start: None,
            button_4_hold_start: None,
            raw_buttons: ButtonSet::EMPTY,
            button_5_hold_start: None,
            button_6_hold_start: None,
            pending_dose: None,
            peripheral_status: Default::default(),
            machine_definition: None,
            #[cfg(feature = "eyespi-hmi")]
            function_prerequisites: Default::default(),
            #[cfg(feature = "eyespi-hmi")]
            routines_generation: None,
            #[cfg(feature = "eyespi-hmi")]
            readiness: variegated_gs3_panel::view::Readiness::Ready,
            #[cfg(feature = "eyespi-hmi")]
            hold_confirmed: None,
        }
    }

    /// What each button's light shows now. See [`variegated_gs3_panel::lights`] for the rule;
    /// this only resolves its inputs.
    #[cfg(feature = "eyespi-hmi")]
    pub fn button_lights(&self, now: Instant) -> [ButtonLight; BUTTONS] {
        let screen = self.screen();
        let scene = Scene {
            power: match self.machine_mode {
                MachineMode::On => Power::On(self.readiness),
                MachineMode::Off | MachineMode::PowerSaveStandby => Power::Sleep,
            },
            idle: !self.menu.is_open() && screen == DisplayMode::Idle,
            brewing: self.brewing_active,
            live: core::array::from_fn(|button| self.button_is_live(button)),
            function_available: core::array::from_fn(|slot| self.function_available(slot)),
            hold: self.hold_light(now),
        };
        lights::button_lights(&scene)
    }

    /// Whether pressing `button` alone does anything on the current screen.
    ///
    /// Asked of the same two tables a press goes through -- [`resolve`], then
    /// [`screen_action`] for what the shared vocabulary means here -- so that a button lit as
    /// doing something is one that does.
    #[cfg(feature = "eyespi-hmi")]
    fn button_is_live(&self, button: usize) -> bool {
        let set = ButtonSet::from_bits(1 << button);
        // The menu reads the whole vocabulary, which is buttons 1-4; 5 and 6 mean nothing there.
        if self.menu.is_open() {
            return logical_for(set).is_some();
        }
        match resolve(self.screen(), set) {
            PanelMeaning::Inert => false,
            PanelMeaning::Logical(command) => {
                screen_action(self.screen(), command) != ScreenAction::Nothing
            }
            PanelMeaning::Routine(_)
            | PanelMeaning::ToggleBrew
            | PanelMeaning::ToggleWater
            | PanelMeaning::TogglePower => true,
        }
    }

    /// Whether function slot `slot` holds a routine that can run now. An empty slot cannot.
    #[cfg(feature = "eyespi-hmi")]
    fn function_available(&self, slot: usize) -> bool {
        self.function_prerequisites[slot].as_ref().is_some_and(|prerequisites| {
            menu::prerequisites_runnable(prerequisites, self.machine_definition, &self.peripheral_status)
        })
    }

    /// The hold to show on the lights: one that just fired, or one under way that will do
    /// something when it does.
    ///
    /// Gated like [`Self::check_long_hold`] gates the firing, so a hold that would be refused
    /// does not fade up to nothing. Button 3's in-menu hold is not shown; only the menu and the
    /// dose have an effect on the lights.
    #[cfg(feature = "eyespi-hmi")]
    fn hold_light(&self, now: Instant) -> Option<Hold> {
        let ramp = |hold_ms: u64| HoldPhase::Rising { ramp_ms: (hold_ms - HOLD_EVENT_OFFSET_MS) as u16 };
        if let Some((button, until)) = self.hold_confirmed
            && now < until
        {
            return Some(Hold { button, phase: HoldPhase::Confirmed });
        }
        if self.button_5_hold_start.is_some() && !self.menu.is_open() && !self.machine_is_busy() {
            return Some(Hold { button: BREWING_BUTTON, phase: ramp(MENU_HOLD_MS) });
        }
        // Armed on the idle screen only, and dropped by `check_long_hold` when it stops being.
        if self.button_6_hold_start.is_some() {
            return Some(Hold { button: WATER_TAP_BUTTON, phase: ramp(DOSE_TAG_HOLD_MS) });
        }
        None
    }

    /// What the open menu is missing, or `None` if it has everything it needs.
    ///
    /// Called every loop iteration; it answers `None` once the fetch has landed, so a settled
    /// menu costs one comparison and no lock.
    pub fn pending_fetch(&self) -> Option<MenuFetch> {
        menu::pending_fetch(
            self.menu.top(),
            self.routines.is_some(),
            self.routine.as_ref().map(|(index, _)| *index),
        )
    }

    /// Hand over a fetched routine list.
    pub fn provide_routines(&mut self, routines: RoutineRows) {
        self.routines = Some(routines);
    }

    /// Hand over a fetched routine, and seed its parameters.
    ///
    /// From their defaults, except that a parameter linked to a numeric shot attribute takes
    /// the pending annotation's value instead. That is what makes "capture a dose, then open
    /// the routine" show the captured dose rather than the routine's default.
    ///
    /// `None` for a routine that has gone -- deleted over HTTP while its screen was open.
    /// The screen then has no rows at all, which is the honest rendering of it.
    pub fn provide_routine(&mut self, index: RoutineIndex, routine: Option<Routine>) {
        self.menu
            .seed_values(routine.as_ref().map(ParameterValues::from_defaults).unwrap_or_default());
        if let Some(routine) = routine.as_ref() {
            self.apply_pending_dose(routine);
        }
        self.routine = Some((index, routine));
    }

    /// Write the pending dose into every parameter linked to it.
    ///
    /// Positional, because `ParameterValues` is: the position in `routine.parameters()`, not
    /// `RoutineParameter::index`. Confusing the two has been a real bug here before.
    fn apply_pending_dose(&mut self, routine: &Routine) {
        let Some(dose) = self.pending_dose else { return };

        for (position, parameter) in routine.parameters().iter().enumerate() {
            if parameter.linked_attribute.as_ref()
                == Some(&variegated_controller_types::ShotAnnotationKey::DoseWeight)
            {
                // An editor open on this very parameter is reset too, and the menu decides
                // whether one is: last change wins, and a capture is the later change, so
                // leaving the editor showing the old number would mean confirming it silently
                // undid the capture.
                self.menu.set_parameter(
                    position,
                    dose,
                    EditorState::Number(parameter_adjustable(parameter, dose)),
                );
            }
        }
    }

    /// Drop everything fetched for a menu that is no longer open.
    ///
    /// A `Routine` clone is not small, and holding one after the menu closed would keep it
    /// for as long as the machine stays up.
    ///
    /// The schedule list goes too, so that one added or deleted from the web while the menu
    /// was shut is picked up on the next entry rather than never.
    fn release_menu_data(&mut self) {
        self.routines = None;
        self.routine = None;
        self.schedules = None;
        self.schedules_dirty = true;
    }

    /// Whether a schedule menu is open and its list has not been fetched.
    fn needs_schedules(&self) -> bool {
        self.schedules.is_none()
            && matches!(
                self.menu.top(),
                Some(MenuId::Schedules)
                    | Some(MenuId::ScheduleItem(_))
                    | Some(MenuId::EditScheduleTime(_))
            )
    }

    /// Hand the fetched schedule list over, and tell the displays.
    fn provide_schedules(&mut self, rows: variegated_machine_menu::ScheduleRows) {
        if self.schedules.as_ref() != Some(&rows) {
            self.schedules_dirty = true;
        }
        self.schedules = Some(rows);
    }

    /// Take the outstanding schedule rewrite, if there is one.
    fn take_pending_schedule_change(&mut self) -> Option<(u32, ScheduleChange)> {
        self.pending_schedule_change.take()
    }

    /// Whether the displays need a fresh `MenuConfigSnapshot` because the schedules moved.
    fn take_schedules_dirty(&mut self) -> bool {
        core::mem::take(&mut self.schedules_dirty)
    }

    /// The panel's trim, if it has changed since it was last written to flash.
    fn take_dirty_panel_origin(&mut self) -> Option<PanelOrigin> {
        core::mem::take(&mut self.panel_origin_dirty).then_some(self.panel_origin)
    }

    /// Seed the trim from flash, at startup.
    fn set_panel_origin(&mut self, origin: PanelOrigin) {
        self.panel_origin = origin;
    }

    /// The data-point switches, if they have changed since they were last written to flash.
    fn take_dirty_panel_data_points(&mut self) -> Option<PanelDataPoints> {
        core::mem::take(&mut self.panel_data_points_dirty).then_some(self.panel_data_points)
    }

    /// Seed the switches from flash, at startup.
    fn set_panel_data_points(&mut self, points: PanelDataPoints) {
        self.panel_data_points = points;
    }

    /// Raise a refusal the *controller* decided, from the task's drain of `REFUSAL_CHANNEL`.
    ///
    /// A setter rather than a direct assignment, unlike the dose refusal further down: that one
    /// is decided inside an `impl` method and can touch the field, where this arrives in the
    /// task function outside it. The two end at the same place, and deliberately so -- a
    /// refusal looks the same on the panel whether the button task worked it out or the machine
    /// did, because to the person standing there it is the same event.
    ///
    /// Overwrites rather than queues, for the reason the drain gives: the panel can only say one
    /// thing at a time, and the newest refusal is the answer to the most recent press.
    fn set_notice(&mut self, notice: crate::menu::Notice) {
        self.notice = Some(notice);
    }

    /// Apply a change to this task's own copy of a schedule row.
    ///
    /// **Applied locally as well as sent**, because the controller takes up to a status period
    /// to act on the command and republishes `Configuration` only every ten seconds -- and, as
    /// it happens, not at all on a schedule change. Without this the row the user just pressed
    /// would keep reading its old value until they left the menu, which reads as a dead button.
    fn apply_schedule_change_locally(&mut self, index: u32, change: ScheduleChange) {
        let Some(rows) = self.schedules.as_mut() else { return };
        let Some(row) = rows.iter_mut().find(|row| row.index == index) else { return };

        match change {
            ScheduleChange::Enabled(enabled) => row.enabled = enabled,
            ScheduleChange::Time { hour, minute } => {
                row.hour = hour;
                row.minute = minute;
            }
        }

        self.schedules_dirty = true;
    }

    /// Take what the menu needs out of a configuration.
    pub fn update_configuration(&mut self, configuration: &Configuration) {
        self.menu_config = crate::menu::MenuConfig::from_configuration(configuration);
        self.bluetooth = Some(configuration.bluetooth_peripherals.clone());
    }

    /// The same projection, for the display tasks. See `menu::MenuConfigSnapshot`.
    pub fn menu_config_snapshot(&self) -> crate::menu::MenuConfigSnapshot {
        crate::menu::MenuConfigSnapshot {
            config: self.menu_config,
            panel_origin: self.panel_origin,
            panel_data_points: self.panel_data_points,
            bluetooth: self.bluetooth.clone().unwrap_or_default(),
            schedules: self.schedules.clone().unwrap_or_default(),
        }
    }

    /// Update status from the status receiver
    pub fn update_status(&mut self, status: &Status) {
        let group_status =
            status.get_group_status(SingleGroupControllerGroups::SingleGroup.as_index());

        // What the free-brew controls read and write. The measurements are refreshed every
        // status; the *state* is re-seeded only on the edge into brewing, because it is what
        // the user is actively dialling and a ten-times-a-second overwrite would fight every
        // press. Edge-triggered for the same reason `apply_pending_dose` below is.
        if let Some(group) = group_status {
            self.free_brew_measurements = FreeBrewMeasurements::from_group_status(group);

            let was_brewing = self.brewing_active;
            if group.is_brewing && !was_brewing {
                // Open on what the controller is actually set to rather than on a local copy
                // left over from the last shot -- the web, a routine or a reboot may all have
                // moved it since.
                self.free_brew = FreeBrewState::from_control_state(&group.control_state);
                defmt::info!("Free brew: opening in {:?}", self.free_brew.mode());
            }
        }

        // Update brewing state from status
        self.brewing_active = group_status
            .map(|group| group.is_brewing)
            .unwrap_or(false);

        // Update water dispensing state from status
        self.water_dispensing_active = status.get_water_tap_status(0)
            .map(|water_tap| water_tap.is_dispensing)
            .unwrap_or(false);

        #[cfg(feature = "pwm-steam-valve")]
        {
            self.steam_valve_state = status.get_steam_wand_status(0)
                .map(|steam| SteamValveState::from_valve_openness(steam.valve_openness, steam.is_steaming))
                .unwrap_or(SteamValveState::Off);
        }

        // Update routine execution state from status
        self.routine_executing = status.routine_execution.is_some();

        // A dose captured while a parameter screen is already open -- by the button-6 hold
        // below, or from the web -- moves the linked parameter under the cursor.
        //
        // **Edge-triggered.** `Status` arrives at ~10 Hz carrying the same dose every time;
        // acting on its presence rather than on its change would overwrite a hand-dialled
        // value ten times a second and make the parameter uneditable.
        let dose = status.pending_shot_annotations.dose_weight();
        if dose != self.pending_dose {
            self.pending_dose = dose;
            if let Some(routine) = self.routine.as_ref().and_then(|(_, r)| r.clone()) {
                self.apply_pending_dose(&routine);
            }
        }

        // Update machine mode from status
        self.machine_mode = status.mode;

        // Cloned rather than projected, because a prerequisite names a capability and only
        // the whole map can answer which peripheral has it. Read when a routine list is
        // rebuilt, and with `eyespi-hmi` for the function buttons' lights -- not per frame.
        self.peripheral_status = status.peripheral_status.clone();

        // Heating or ready, for the button lights. The display's own function, so a READY
        // screen cannot sit over a yellow button.
        #[cfg(feature = "eyespi-hmi")]
        {
            self.readiness = crate::display_state::readiness(status);
        }

        // The live weight, for the dose-capture gate. `None` covers both "no scale paired"
        // and "paired and not answering", which want the same message: there is nothing to
        // weigh, go and look at the scale.
        self.group_weight = status
            .get_group_status(SingleGroupControllerGroups::SingleGroup.as_index())
            .and_then(|group| group.output_weight);

        // Read `improv` first, then let it retire an outstanding request: a change in either
        // direction is the confirmation we were waiting for.
        let improv = MenuContext::from_status(
            status,
            false,
            self.menu_config,
            self.panel_origin,
            crate::menu::PANEL_ORIGIN_MAX,
            self.panel_data_points,
            self.service_action,
        )
        .improv;
        if let Some(request) = self.wifi_request {
            if !request.is_outstanding(improv, Instant::now()) {
                self.wifi_request = None;
            }
        }
        self.menu_context = MenuContext::from_status(
            status,
            self.wifi_request.is_some(),
            self.menu_config,
            self.panel_origin,
            crate::menu::PANEL_ORIGIN_MAX,
            self.panel_data_points,
            self.service_action,
        );

        // The menu is a full-screen takeover, and the machine can become busy underneath it --
        // a schedule can start a routine, and so can the comms processor. The busy condition is
        // not only an entry gate.
        //
        // This also covers a routine started *from* the menu, but it is not what closes it:
        // `activate_selected` closes first and sends second, so the menu is gone before the
        // command leaves rather than up to a status period later.
        if self.menu.is_open() && self.machine_is_busy() {
            defmt::info!("Menu: closing, the machine became busy");
            self.close_menu();
        }
    }

    /// Close the menu and drop everything that was fetched for it.
    fn close_menu(&mut self) {
        let outcome = self.menu.handle_close();
        for effect in outcome.effects.iter() {
            // A plain close carries no handover, so nothing here asks for a command.
            let _ = self.apply_effect(*effect);
        }
        if outcome.command.is_some() {
            self.pending_command = outcome.command;
        }
    }

    /// The command [`Self::close_menu`] left for the task loop to send, if any.
    pub fn take_pending_command(&mut self) -> Option<MachineCommand> {
        self.pending_command.take()
    }

    /// Record the service operation the controller published.
    ///
    /// Into the menu context as well as the field, so the toggle reads the new state on this
    /// iteration rather than on the next `Status`.
    pub fn set_service_action(&mut self, action: Option<variegated_controller_types::ServiceAction>) {
        self.service_action = action;
        self.menu_context.service_action = action;
    }

    /// Brewing, dispensing or running a routine. Not a mode check: the menu is reachable while
    /// the machine is Off, because provisioning it should not require heating it.
    fn machine_is_busy(&self) -> bool {
        self.brewing_active || self.water_dispensing_active || self.routine_executing
    }

    /// Which screen the panel is reading its vocabulary against.
    ///
    /// The same question `display_state::get_display_mode` answers, from the projection this
    /// handler already keeps -- `machine_mode`, `routine_executing` and `brewing_active`, all
    /// refreshed in [`Self::update_status`] -- and in the same order, so the two cannot
    /// disagree about which of two simultaneous conditions wins.
    ///
    /// **Deliberately never returns [`DisplayMode::PostBrew`].** That three-second summary
    /// window is a display concern; for input it reads as `Idle`, because the shot is over and
    /// the buttons that start the next one should already work. This handler holds no
    /// `previous_brew` timestamp and needs none, which is the other reason not to call the
    /// display's version: it is a method on a struct this task does not have, answering a
    /// question with one more state in it.
    ///
    /// Water dispensing is `Idle` too, and that is not an oversight -- the tap has no screen
    /// of its own, only an `ActivityOverlay`, and its own button is what stops it.
    fn screen(&self) -> DisplayMode {
        match self.machine_mode {
            MachineMode::Off => DisplayMode::Off,
            MachineMode::PowerSaveStandby => DisplayMode::PowerSaveStandby,
            MachineMode::On => {
                if self.routine_executing {
                    DisplayMode::RoutineExecution
                } else if self.brewing_active {
                    DisplayMode::Brewing
                } else {
                    DisplayMode::Idle
                }
            }
        }
    }

    fn clear_hold_deadlines(&mut self) {
        self.button_3_hold_start = None;
        self.button_4_hold_start = None;
        self.button_5_hold_start = None;
        self.button_6_hold_start = None;
    }

    /// Retire an outstanding provisioning request that nothing is going to confirm.
    ///
    /// Called every loop iteration rather than only when a `Status` arrives, because the
    /// deadline exists precisely for the case where no `Status` ever reports the change --
    /// `update_status` would be the one place guaranteed not to run.
    pub fn tick(&mut self, now: Instant) {
        if let Some(request) = self.wifi_request {
            // A closed menu draws nothing, so a request outliving it would only surface as a
            // stale "..." on the next entry.
            if !self.menu.is_open() || !request.is_outstanding(self.menu_context.improv, now) {
                self.wifi_request = None;
                self.menu_context.wifi_pending = false;
            }
        }
    }

    /// Where the menu is and what it is waiting for, for publication.
    pub fn menu_snapshot(&self) -> MenuSnapshot {
        MenuSnapshot {
            state: self.menu,
            wifi_pending: self.wifi_request.is_some(),
            notice: self.notice,
            service_action: self.service_action,
            buttons: if self.menu.top() == Some(MenuId::ButtonTest) {
                self.raw_buttons
            } else {
                ButtonSet::EMPTY
            },
        }
    }

    /// Record the latest raw sample, for the button test.
    pub fn set_raw_buttons(&mut self, buttons: ButtonSet) {
        self.raw_buttons = buttons;
    }

    /// Open the menu, if the machine is in a state to have one opened.
    ///
    /// Shared by the button-5 hold and by [`InputCommand::Menu`] from a Bluetooth input
    /// device, so that a dial cannot reach a menu the panel would have refused. The busy
    /// check is deliberately here rather than at either call site: it is checked when the
    /// menu is actually opened, because 1.5 s is long enough for a schedule to have started
    /// a routine since the gesture began.
    ///
    /// An open menu is left exactly as it is. The panel cannot reach this with a menu open --
    /// button 5's deadline is dropped there -- but a dial's `Menu` key can, and it has no hold
    /// to distinguish "open" from "go home" with. Without this guard that key would reset the
    /// stack to the root from any depth, which is a destructive answer to a press whose
    /// agreed meaning is "nothing".
    pub fn open_menu(&mut self) {
        if self.menu.is_open() {
            return;
        }

        if self.machine_is_busy() {
            defmt::info!("Menu: refused, the machine is busy");
        } else {
            defmt::info!("Menu: opened");
            let _ = self.menu.handle_open(MenuId::Root);
        }
    }

    /// Handle a UI command from an input device the comms processor owns.
    ///
    /// Goes straight to [`Self::apply_logical`], which is the *same* function the panel's own
    /// buttons reach once they have been mapped into this vocabulary. The panel maps into
    /// [`InputCommand`]; nothing maps out of it. That direction is the whole design: a dial
    /// and a button that mean the same thing are the same call, so the two cannot drift, and
    /// a screen that gives `Return` a meaning gives it to both at once.
    ///
    /// It used to be the other way round -- each command was turned into a synthetic press of
    /// panel buttons 1-4 and fed to `handle_event`. On the idle screen those buttons run
    /// function routines 0-3, so **turning the dial started a shot**, and its Return key ran
    /// routine 3. The machine-specific meanings the idle screen gives its buttons are
    /// hardware-only, and inverting the mapping is what makes them unreachable from here.
    ///
    /// Nothing in here asks which screen is showing, and nothing should: that is
    /// `apply_logical`'s business, and it is the one place that knows.
    pub fn handle_input_command(&mut self, command: InputCommand) -> Vec<MachineCommand> {
        let repeats = match command {
            InputCommand::Increment(steps) | InputCommand::Decrement(steps) => steps,
            InputCommand::Custom(index) => {
                // Reserved, and carried this far so that giving it a meaning later is not a
                // wire-format change. Logged so a key that does nothing is still visibly
                // arriving rather than looking like a dead device.
                defmt::info!("Input: custom {} is not bound to anything", index);
                return Vec::new();
            }
            _ => 1,
        };

        // One application per step. The far side batches a turn into a count precisely so this
        // link carries one message instead of many -- but the menu moves one row per step, so
        // the count has to be spent here.
        let mut commands = Vec::new();
        for _ in 0..repeats {
            commands.extend(self.apply_logical(command));
        }
        commands
    }

    /// Apply one command of the shared vocabulary against the screen that is showing.
    ///
    /// **The one place that knows about screens.** Reached by a Bluetooth dial through
    /// [`Self::handle_input_command`] and by the panel through [`Self::handle_press`], which
    /// maps its buttons into this vocabulary everywhere except the idle screen.
    ///
    /// A command that a screen has no meaning for does nothing. That is not a gap: `-`, `+`
    /// and Select applied to a machine screen with no rows and no value have nothing to act
    /// on, and inventing something for them to do is how a panel gets a button that means one
    /// thing in one place and something unrelated in another.
    fn apply_logical(&mut self, command: InputCommand) -> Vec<MachineCommand> {
        // The menu is a full-screen takeover and reads the whole vocabulary itself.
        if self.menu.is_open() {
            return self.handle_menu_command(command);
        }

        match screen_action(self.screen(), command) {
            ScreenAction::OpenMenu => {
                self.open_menu();
                vec![]
            }
            ScreenAction::AdjustFreeBrew { increment } => self.adjust_free_brew(increment),
            ScreenAction::AdvanceFreeBrewMode => self.advance_free_brew_mode(),
            ScreenAction::StopBrew => {
                defmt::info!("Return on the brewing screen - stopping the brew");
                vec![MachineCommand::StopBrewing(
                    SingleGroupControllerGroups::SingleGroup.as_index(),
                )]
            }
            ScreenAction::CancelRoutine => {
                defmt::info!("Return on the routine screen - cancelling the routine");
                vec![MachineCommand::CancelRoutine]
            }
            ScreenAction::Nothing => vec![],
        }
    }

    /// Step the free brew's current target, and send it.
    ///
    /// The command carries only the mode's own quantity, so this cannot disturb a target the
    /// operator set from somewhere else.
    fn adjust_free_brew(&mut self, increment: bool) -> Vec<MachineCommand> {
        self.free_brew.adjust(increment);
        defmt::info!(
            "Free brew: {:?} target {}",
            self.free_brew.mode(),
            self.free_brew.value()
        );
        self.free_brew_command()
    }

    /// Advance the free brew's control mode, bumplessly.
    ///
    /// **The sync comes first, and that ordering is the point.** Snapping every target to the
    /// measurement its loop reads means the incoming PID starts with ~0 error, so its
    /// proportional term contributes nothing to the handover -- which is what leaves the
    /// controller's seeded integral holding the output steady. Advancing first would sync the
    /// new mode against a measurement taken under the old one.
    ///
    /// The other half is the controller's, in `pump_transfer`; neither is any use alone.
    fn advance_free_brew_mode(&mut self) -> Vec<MachineCommand> {
        self.free_brew.sync_from(&self.free_brew_measurements);
        self.free_brew.advance_mode();
        defmt::info!(
            "Free brew: mode {:?}, target {}",
            self.free_brew.mode(),
            self.free_brew.value()
        );
        self.free_brew_command()
    }

    fn free_brew_command(&self) -> Vec<MachineCommand> {
        let (mode, values) = self.free_brew.to_command();
        vec![MachineCommand::SetGroupBrewControlTarget(
            SingleGroupControllerGroups::SingleGroup.as_index(),
            mode,
            values,
        )]
    }

    /// Handle a button event and return the appropriate machine command
    pub fn handle_event(&mut self, event: ButtonEvent, now: Instant) -> Vec<MachineCommand> {
        match event {
            ButtonEvent::Press(buttons) => self.handle_press(buttons),
            ButtonEvent::PressAndHoldStart(buttons) => {
                self.arm_hold(buttons, now);
                vec![]
            }
            // The held set changed, so it is no longer a hold of exactly one of them. Cancelled
            // rather than restarted: {6} -> {6,1} -> {6} must not accumulate into a tag.
            ButtonEvent::PressAndHoldChange { .. } => {
                self.clear_hold_deadlines();
                vec![]
            }
            ButtonEvent::PressAndHoldStop(_) => {
                self.clear_hold_deadlines();
                vec![]
            }
        }
    }

    /// Start the clock on a hold, if this set has a hold meaning where we are.
    ///
    /// Three holds exist and each belongs to a different place:
    ///
    /// * **Button 3, menu only.** "Run the selected routine", and only on a row that is one.
    ///   It is the same button that selects, which is the point: hold what you would have
    ///   pressed, and skip the parameter screen. See `menu::activate_hold` for why the
    ///   shortcut is a hold rather than a second row, and for the two gates it still applies.
    /// * **Button 5, menu closed.** Opens the menu. Dropped with the menu open because
    ///   re-opening an open menu is meaningless.
    /// * **Button 6, idle screen only.** Captures the dose. Narrowed from "every screen": a
    ///   three-second hold that silently replaces a dose does not belong behind a menu, or on
    ///   a machine that is mid-shot.
    ///
    /// Exact sets, so holding {5,6} arms neither. The screen is checked again when the
    /// deadline fires -- see [`Self::check_long_hold`] -- because seconds are long enough for
    /// the machine to have moved underneath the finger.
    fn arm_hold(&mut self, buttons: ButtonSet, now: Instant) {
        // A hold beginning means no other one is in flight -- the recognizer emits `Stop`
        // before the next `Start`, and a set that grows mid-gesture is a `Change`. Clearing
        // first keeps that an invariant of this function rather than of its callers.
        self.clear_hold_deadlines();

        if self.menu.is_open() {
            if buttons == SET_ROUTINE_2 {
                self.button_3_hold_start = Some(now);
            } else if buttons == SET_ROUTINE_3 && self.menu.top() == Some(MenuId::ButtonTest) {
                self.button_4_hold_start = Some(now);
            }
            return;
        }

        if buttons == SET_BREW {
            self.button_5_hold_start = Some(now);
        } else if buttons == SET_WATER_TAP && self.screen() == DisplayMode::Idle {
            self.button_6_hold_start = Some(now);
        }
    }

    /// The menu's reading of the shared vocabulary.
    ///
    /// Reached from [`Self::apply_logical`], which both the panel and a dial go through; the
    /// two are indistinguishable by the time they arrive, which is the point. `Menu` is not
    /// one of the commands a menu reads -- [`Self::open_menu`] leaves an open one alone -- and
    /// the panel's buttons 5 and 6 map to nothing here.
    fn handle_menu_command(&mut self, command: InputCommand) -> Vec<MachineCommand> {
        let Some(intent) = intent_for(command) else { return vec![] };
        self.drive_menu(intent)
    }

    /// Hand one intent to the menu and carry out what it asks for.
    ///
    /// The borrow dance is the interesting part. `menu_data` reads half this struct and
    /// `MenuMachine::handle` wants the other half mutably, so the fields are split by hand --
    /// which is also a statement about the seam: everything `data` touches is *fetched*, and
    /// everything the machine touches is *where the user is*.
    fn drive_menu(&mut self, intent: MenuIntent) -> Vec<MachineCommand> {
        let outcome = {
            let Self { menu, routines, routine, .. } = self;
            let routine_ref = routine.as_ref().and_then(|(_, r)| r.as_ref());
            let data = MenuData {
                routines: routines.as_ref(),
                routine: routine_ref,
                values: menu.values(),
                // Live, not latched with the routine: a scale can drop while the parameter
                // screen is open, and the Run row has to grey when it does.
                routine_runnable: routine_ref.is_none_or(|r| {
                    crate::menu::routine_runnable(
                        r,
                        self.machine_definition,
                        &self.peripheral_status,
                    )
                }),
                // Live for the same reason: a scale switched off while the Scale submenu is
                // open has to grey its calibration rows.
                scale_calibration: crate::menu::scale_calibration(
                    self.machine_definition,
                    &self.peripheral_status,
                ),
                scale_present: crate::menu::scale_present(
                    self.machine_definition,
                    &self.peripheral_status,
                ),
                // Not live -- see the note at the display task's matching call.
                scale_timer: crate::menu::scale_timer(self.machine_definition),
                bluetooth: self.bluetooth.as_ref(),
                schedules: self.schedules.as_ref(),
                brew_target_unit: crate::menu::brew_target_unit(&self.menu_config),
                // Not live, like `scale_timer`: a machine does not grow a tank while it runs.
                tank_present: self.machine_definition.is_some_and(crate::menu::tank_present),
                // Not live either, for the same reason.
                service: self
                    .machine_definition
                    .map(crate::menu::service_capabilities)
                    .unwrap_or_default(),
            };
            menu.handle(intent, &data, &self.menu_context, &PANEL)
        };

        let mut commands: Vec<MachineCommand> = outcome.command.into_iter().collect();
        for effect in outcome.effects.iter() {
            commands.extend(self.apply_effect(*effect));
        }
        commands
    }

    /// Do the thing the menu named but cannot do itself.
    ///
    /// Every arm here was already deferred through a dirty flag or a pending field polled by
    /// the task loop; naming them is what let the deciding move into a crate that can be
    /// tested. The two log lines are kept deliberately -- they record a *decision*, and a menu
    /// that refuses silently is a class of field diagnostic that goes quiet.
    ///
    /// Returns the command an effect needs sent, for the one that needs any.
    fn apply_effect(&mut self, effect: MenuEffect) -> Option<MachineCommand> {
        match effect {
            MenuEffect::Closed => self.release_menu_data(),
            MenuEffect::DroppedRoutine => self.routine = None,
            MenuEffect::Persist(PanelSetting::DataPoint(switch)) => {
                switch.toggle(&mut self.panel_data_points);
                self.panel_data_points_dirty = true;
                // The context is rebuilt from `Status`, which arrives at 10 Hz and knows
                // nothing about this setting, so without this the row the user just pressed
                // would keep reading its old value for up to a status period -- exactly the
                // dead-button reading the "announce the refusal before the press" rule exists
                // to avoid.
                self.menu_context.data_points = self.panel_data_points;
            }
            MenuEffect::Persist(setting) => {
                setting.apply(&mut self.panel_origin);
                self.panel_origin_dirty = true;
                self.menu_context.panel_origin = self.panel_origin;
            }
            MenuEffect::UpdateSchedule { index, change } => {
                self.pending_schedule_change = Some((index, change));
            }
            MenuEffect::WifiWindowRequested => {
                self.wifi_request =
                    Some(WifiRequest::new(self.menu_context.improv, Instant::now()));
                self.menu_context.wifi_pending = true;
            }
            // **This panel's free-brew screen is the brewing screen**, and `screen()` shows it
            // only while the group reports brewing. Closing the menu alone therefore revealed
            // the idle screen, and the row looked like it did nothing. So the handover starts
            // the brew, which is exactly what button 5 does from idle: `update_status` then
            // seeds `free_brew` from the controller on the edge into brewing, as it does for
            // every other way a shot starts.
            MenuEffect::OpenExternal(ExternalScreen::FreeBrew) => {
                defmt::info!("Menu: handing over to free brew, starting the brew");
                return Some(MachineCommand::StartBrewing(
                    SingleGroupControllerGroups::SingleGroup.as_index(),
                ));
            }
            MenuEffect::Refused(refusal) => defmt::info!("Menu: refused, {}", refusal),
        }
        None
    }

    /// Run the routine the selection is sitting on, skipping its parameter screen.
    ///
    /// **With no parameters at all**, not with the ones a screen would have shown. The
    /// screen is what collects them, and this gesture is the choice not to open it; sending
    /// `None` lets the controller merge the routine's own defaults and seed any linked
    /// parameter from the pending shot annotations. That is the same path the four hardware
    /// buttons take, so a dose captured with button 6 beforehand still lands on the shot --
    /// which is the case that makes running without the screen useful rather than lossy.
    ///
    /// A refusal is impossible to distinguish from "not a routine row" here, and both
    /// correctly do nothing: the row is not a routine, or it is one that cannot run.
    ///
    /// The timing stays here and the meaning does not. `arm_hold` and `check_long_hold` work
    /// in `embassy_time::Instant`, and a host test binary that linked embassy-time without a
    /// driver would fail on `_embassy_time_now` -- which is the whole reason
    /// `variegated-buttons` takes milliseconds as a plain `u64`. So this measures the hold and
    /// then asks the menu what a held press means, and the two gates behind that answer are
    /// host-tested.
    fn run_selected_routine(&mut self) -> Option<MachineCommand> {
        let commands = self.drive_menu(MenuIntent::ActivateHold);
        if !commands.is_empty() {
            defmt::info!("Menu: held to run a routine, closing");
        }
        commands.into_iter().next()
    }

    /// Handle a button press event
    fn handle_press(&mut self, buttons: ButtonSet) -> Vec<MachineCommand> {
        // The on-board button is not one of the six panel buttons and is not part of the
        // vocabulary. It works on every screen, menus included: the menu can be opened
        // mid-steam, and losing valve control behind a menu is not acceptable.
        #[cfg(feature = "pwm-steam-valve")]
        if buttons == SET_STEAM_VALVE {
            return self.cycle_steam_valve();
        }

        // The menu reads the whole vocabulary and gives nothing else a meaning, so it needs no
        // screen: map and hand it straight over.
        if self.menu.is_open() {
            return match logical_for(buttons) {
                Some(command) => self.apply_logical(command),
                None => vec![],
            };
        }

        match resolve(self.screen(), buttons) {
            PanelMeaning::Routine(index) => self.routine_command(index as usize),
            PanelMeaning::ToggleBrew => {
                let group_index = SingleGroupControllerGroups::SingleGroup.as_index();
                vec![if self.brewing_active {
                    MachineCommand::StopBrewing(group_index)
                } else {
                    MachineCommand::StartBrewing(group_index)
                }]
            }
            PanelMeaning::ToggleWater => vec![if self.water_dispensing_active {
                MachineCommand::StopPumpingToWaterTap(0)
            } else {
                MachineCommand::StartPumpingToWaterTap(0)
            }],
            PanelMeaning::TogglePower => {
                vec![MachineCommand::SetMachineMode(match self.machine_mode {
                    // Anything that is not On becomes On -- `PowerSaveStandby` included, so the
                    // one chord is the one way back from either resting state.
                    MachineMode::On => MachineMode::Off,
                    _ => MachineMode::On,
                })]
            }
            PanelMeaning::Logical(command) => self.apply_logical(command),
            PanelMeaning::Inert => vec![],
        }
    }

    /// **This is the one start surface with no prerequisite check.**
    ///
    /// Every other one greys out a routine the machine cannot run. These four buttons send
    /// unconditionally, and the controller's backstop refuses -- safely, but silently: no
    /// LED, no display, nothing but a `DebugEvent::RoutineRefused` in the log. A dead button
    /// reads as a broken machine, which is exactly what "prevent, don't refuse" exists to
    /// avoid.
    ///
    /// It is not an oversight, it is a gap with a cause. This task holds no `Routine` for a
    /// `Function` index: `LIST_FUNCTION_ROUTINES` is false, so `provide_routines` never
    /// fetches them, and looking one up here would take the routine repository lock *in the
    /// input path* -- which the fetch below is deliberately structured to avoid, because the
    /// ESP transceiver holds that lock for the length of a chunked routine read and the brew
    /// button must not queue behind one.
    ///
    /// Closing it properly means caching the four routines' prerequisites on this handler,
    /// refreshed at the existing lock point rather than per press. **With `eyespi-hmi` that
    /// cache exists** -- `function_prerequisites`, refreshed off `ROUTINES_GENERATION` -- and
    /// a slot that cannot run is lit solid red before anyone presses it. The press itself still
    /// sends unconditionally, and on the carrier's panel the refusal is still invisible here.
    ///
    /// **These buttons no longer cancel.** They used to send `CancelRoutine` whenever a
    /// routine was running, but they are only reachable from the idle screen now, and the
    /// idle screen is by definition the one where none is -- `screen()` returns
    /// `RoutineExecution` off the same `routine_executing` flag the old branch tested, so it
    /// could not be true here. Cancelling is `Return`'s meaning on the routine screen, which
    /// is button 4 and also a dial's Return key. See [`Self::apply_logical`].
    fn routine_command(&self, button_idx: usize) -> Vec<MachineCommand> {
        vec![MachineCommand::RunRoutine(
            RoutineIndex::Function(button_idx as u32),
            None,
        )]
    }

    #[cfg(feature = "pwm-steam-valve")]
    fn cycle_steam_valve(&mut self) -> Vec<MachineCommand> {
        let next_state = self.steam_valve_state.next();
        defmt::info!("Steam button pressed - cycling to: {:?}", next_state);

        self.steam_valve_state = next_state;

        if matches!(next_state, SteamValveState::Off) {
            vec![MachineCommand::StopSteaming(0)]
        } else {
            vec![
                MachineCommand::StartSteaming(0),
                MachineCommand::SetSteamValveOpenness(0, next_state.to_valve_openness())
            ]
        }
    }

    /// Fire the long holds.
    ///
    /// Button 5 held opens the menu; button 6 held, **on the idle screen only**, tags the
    /// group scale's reading as the dose for the next shot; button 3 held, **in the menu
    /// only**, runs the selected routine.
    ///
    /// **All are measured from finger-down, not from the hold event.** The deadlines are armed
    /// at `PressAndHoldStart`, which the recognizer emits `SETTLING_DELAY_MS +
    /// PRESS_AND_HOLD_THRESHOLD_MS` after the button went down, so that offset is subtracted
    /// here and the constants below are the numbers a user experiences. The hold this replaces
    /// had the same off-by-550 and nobody noticed, because nobody was timing five seconds.
    ///
    /// 1.5 s on button 5 rather than the recognizer's own 550 ms hold event, because button 5 is
    /// the *brew* button: `RecognizerState::Holding` never also emits a `Press`, so a 550 ms
    /// menu would mean a 0.6 s press opens the menu instead of starting a shot, and 0.6 s is an
    /// ordinary press for someone reaching across a machine. 3 s on button 6 because a wrong
    /// dose silently replaces one that may have been set from the app and is not correctable
    /// from the panel.
    pub fn check_long_hold(&mut self, now: Instant) -> Option<MachineCommand> {
        /// How long button 3 must be held on a routine row to start it without the parameter
        /// screen.
        ///
        /// The same 1.5 s as the hold that opens the menu, and deliberately so: those are the
        /// panel's two deliberate "I mean this" gestures, and a user who has learned one
        /// should not have to learn a second duration for the other. Long enough that it
        /// cannot be reached by pressing select firmly -- the recognizer already stops calling
        /// it a press at 550 ms, so the two are nowhere near each other.
        const RUN_ROUTINE_HOLD_MS: u64 = 1500;

        // Each hold belongs to a place, and a hold that began in one and outlived it must not
        // fire in another. `arm_hold` gates them on the way in; these are the same gates
        // re-checked on the way out, because seconds are long enough for the menu to have
        // closed or a schedule to have started a routine since the finger went down.
        //
        // With the menu open the six panel buttons belong to the menu -- holds included,
        // except the one the menu gives its own meaning: button 3 runs the selected routine.
        // See `arm_hold` for why that is a meaning the menu has rather than a hole in the
        // capture. Button 5's deadline is dropped: re-opening an open menu is meaningless.
        if self.menu.is_open() {
            self.button_5_hold_start = None;
        } else {
            // And the converse: button 3's meaning is the menu's alone.
            self.button_3_hold_start = None;
        }

        // Button 6's dose capture belongs to the idle screen. Dropped rather than deferred:
        // a brew starting under a three-second hold means the gesture was aimed at a machine
        // that no longer exists, and a dose silently replaced is not correctable from here.
        if self.menu.is_open() || self.screen() != DisplayMode::Idle {
            self.button_6_hold_start = None;
        }

        // Button 4's hold leaves the button test and means nothing anywhere else.
        if self.menu.top() != Some(MenuId::ButtonTest) {
            self.button_4_hold_start = None;
        }

        if let Some(started) = self.button_4_hold_start {
            // The same 1.5 s as the panel's other deliberate holds.
            let held = now.saturating_duration_since(started).as_millis();
            if held >= MENU_HOLD_MS - HOLD_EVENT_OFFSET_MS {
                self.button_4_hold_start = None;
                defmt::info!("Menu: held to leave the button test");
                return self.drive_menu(MenuIntent::BackHold).into_iter().next();
            }
        }

        if let Some(started) = self.button_3_hold_start {
            let held = now.saturating_duration_since(started).as_millis();
            if held >= RUN_ROUTINE_HOLD_MS - HOLD_EVENT_OFFSET_MS {
                // Cleared as it fires, or this re-runs on every 10 ms poll until release --
                // which for this one would be a routine started repeatedly.
                self.button_3_hold_start = None;
                return self.run_selected_routine();
            }
        }

        if let Some(started) = self.button_5_hold_start {
            let held = now.saturating_duration_since(started).as_millis();
            if held >= MENU_HOLD_MS - HOLD_EVENT_OFFSET_MS {
                // Cleared as it fires, or this re-runs on every 10 ms poll until release.
                self.button_5_hold_start = None;
                // Checked here rather than when the deadline was armed: 1.5 s is long enough for
                // a schedule to have started a routine in the meantime.
                self.open_menu();
                // Flashed only if it worked: a refused open leaves the menu closed.
                #[cfg(feature = "eyespi-hmi")]
                if self.menu.is_open() {
                    self.hold_confirmed = Some((BREWING_BUTTON, now + embassy_time::Duration::from_millis(HOLD_CONFIRM_MS)));
                }
                return None;
            }
        }

        if let Some(started) = self.button_6_hold_start {
            let held = now.saturating_duration_since(started).as_millis();
            if held >= DOSE_TAG_HOLD_MS - HOLD_EVENT_OFFSET_MS {
                self.button_6_hold_start = None;

                // Refused here rather than at the controller, which is the only place it can
                // be *said*. The controller applies the same rule -- see
                // `command::shot::dose_refusal` -- but a refusal there stores nothing, and
                // storing nothing produces no `Status` change for a display to notice. A
                // three-second hold that leaves the panel exactly as it was is
                // indistinguishable from a broken button.
                if let Some(refusal) =
                    variegated_controller_lib::command::shot::dose_refusal(self.group_weight)
                {
                    defmt::info!("Button 6 held - dose refused: {}", refusal.reason());
                    self.notice = Some(crate::menu::Notice {
                        refusal,
                        until: now + NOTICE_DURATION,
                    });
                    return None;
                }

                defmt::info!("Button 6 held - tagging the dose from the group scale");
                // Flashed here and not on refusal above, which the screen's notice covers.
                #[cfg(feature = "eyespi-hmi")]
                {
                    self.hold_confirmed = Some((WATER_TAP_BUTTON, now + embassy_time::Duration::from_millis(HOLD_CONFIRM_MS)));
                }
                return Some(MachineCommand::TagDoseFromScale(ScaleSelector::GroupScale(
                    SingleGroupControllerGroups::SingleGroup.as_index(),
                )));
            }
        }

        None
    }
}

/// Embassy task for running the button controller
#[embassy_executor::task]
pub async fn button_controller_task(
    mut expander: ButtonExpander,
    mut button_interrupt: embassy_rp::gpio::Input<'static>,
    command_sender: Sender<'static, AtomicRawMutex, MachineCommand, 10>,
    mut status_receiver: StatusSubscriber,
    mut configuration_receiver: crate::ConfigurationSubscriber,
    routine_repository: &'static crate::RoutineRepositoryMutex,
    // Passed rather than read from `SCHEDULE_STORE_REF`, because this task is spawned from
    // `main_task`, which is where the store is created -- exactly as `routine_repository` is.
    // The global stays for the TFT task, which runs on core 1 and is spawned before that.
    schedule_store: &'static crate::ScheduleStoreMutex,
    // The panel's trim. Owned here rather than by the controller: it has a settings key of
    // its own, no `MachineCommand`, and nothing outside this firmware's own screens has any
    // use for it. Passed like the two stores above, and created in the same place.
    panel_origin_store: &'static crate::PanelOriginStoreMutex,
    // Which data points the routine screen may draw. Owned here for the trim's reasons, and
    // created in the same place.
    panel_data_points_store: &'static crate::PanelDataPointsStoreMutex,
    checkin: variegated_checkin::CheckinHandle,
    menu_sender: MenuSender,
    menu_config_sender: crate::menu::MenuConfigSender,
) {
    let mut recognizer = ButtonEventRecognizer::new();
    let mut handler = ButtonEventHandler::new();
    let mut service_action_receiver = crate::SERVICE_ACTION_WATCH
        .receiver()
        .expect("the service action watch has a receiver slot for the button task");
    #[cfg(feature = "eyespi-hmi")]
    let lights_sender = crate::hmi_leds::BUTTON_LIGHTS.sender();
    #[cfg(feature = "eyespi-hmi")]
    let mut lights_published: Option<[ButtonLight; BUTTONS]> = None;

    defmt::info!("Button controller task started");

    // The panel's trim, and one publish of it before anything else.
    //
    // Published here rather than left to the first `Configuration`, which is up to ten
    // seconds away: without it the panel would come up at the compiled default and then jump
    // to the trimmed position once the controller got around to republishing. A machine that
    // has been trimmed should come up trimmed.
    //
    // A read failure is the store's own "nothing stored yet", which `load_settings` reports
    // as the default -- the value the firmware has always drawn at.
    let origin = panel_origin_store
        .lock()
        .await
        .load_settings()
        .await
        .unwrap_or_default();
    defmt::info!("Panel origin: {}, {}", origin.x, origin.y);
    handler.set_panel_origin(origin);

    // The data-point switches, read the same way and for the same reason: a machine that has
    // been told to stop drawing its weight should not draw it for the first ten seconds after
    // every boot. A read failure is "nothing stored yet", which is the default -- everything
    // on.
    let data_points = panel_data_points_store
        .lock()
        .await
        .load_settings()
        .await
        .unwrap_or_default();
    handler.set_panel_data_points(data_points);

    // The last projection sent to the displays, so an unchanged republish costs nothing. It
    // starts at the trim's publish above rather than at `None`, which is what makes that
    // publish the *first* rather than one that is immediately repeated.
    let mut menu_config_published = {
        let snapshot = handler.menu_config_snapshot();
        menu_config_sender.send(snapshot.clone());
        Some(snapshot)
    };

    expander.set_pin_pullup(ROUTINE_BUTTON_0 as u8, true).await.unwrap();
    expander.set_pin_pullup(ROUTINE_BUTTON_1 as u8, true).await.unwrap();
    expander.set_pin_pullup(ROUTINE_BUTTON_2 as u8, true).await.unwrap();
    expander.set_pin_pullup(ROUTINE_BUTTON_3 as u8, true).await.unwrap();
    expander.set_pin_pullup(BREWING_BUTTON as u8, true).await.unwrap();
    expander.set_pin_pullup(WATER_TAP_BUTTON as u8, true).await.unwrap();
    expander.set_pin_pullup(MP_PADDLE_SWITCH_BUTTON as u8, true).await.unwrap();
    expander.set_pin_pullup(ON_BOARD_BUTTON as u8, true).await.unwrap();


    // Configure all button pins (0-5 on Port A) for interrupt-on-change
    if let Err(e) = expander.set_port_interrupt(Port::A, InterruptMode::OnChange).await {
        defmt::error!("Failed to configure button interrupts: {:?}", e);
    } else {
        defmt::info!("Button interrupts configured successfully");
    }

    // DIAGNOSTIC: the last port A value logged. See the loop.
    #[cfg(feature = "eyespi-hmi")]
    let mut last_raw_state: Option<u8> = None;

    // Main button event-driven loop
    loop {
        // Reports the body ran. This loop shares I2C1 with the LEDs and the LCD, and it is
        // the machine's only front-panel input, so a wedged expander here is the difference
        // between a working machine and one that ignores its buttons.
        checkin.good();

        let menu_before = handler.menu_snapshot();

        // Update status if available
        if let Some(new_status) = status_receiver.try_next_message_pure() {
            // Can close the menu, if the machine became busy underneath it.
            handler.update_status(&new_status);
        }
        if let Some(command) = handler.take_pending_command() {
            if command_sender.try_send(command).is_err() {
                defmt::warn!("Failed to send menu close command - channel full");
            }
        }

        // The running service operation, for the service screen's toggle. After the menu
        // snapshot above, so a change is published this iteration.
        if let Some(action) = service_action_receiver.try_changed() {
            handler.set_service_action(action);
        }

        // What the Settings rows read: both boiler ceilings, the group's brew mode and its
        // targets, and the Bluetooth associations. The controller republishes every ten
        // seconds whether or not anything changed, so this arrives shortly after boot
        // without anything here having to ask.
        //
        // Forwarded to the display tasks as well as kept, because this task is the only
        // consumer of `Configuration` that both display tasks can reach -- one of them runs
        // on core 1 and is spawned before the configuration channel exists. Sent on change
        // only, so a ten-second republish of an unchanged configuration does not wake a
        // render loop. See `menu::MenuConfigSnapshot`.
        if let Some(configuration) = configuration_receiver.try_next_message_pure() {
            handler.update_configuration(&configuration);
            let snapshot = handler.menu_config_snapshot();
            if Some(&snapshot) != menu_config_published.as_ref() {
                menu_config_sender.send(snapshot.clone());
                menu_config_published = Some(snapshot);
            }
        }

        // The machine's own definition, latched onto the handler because `menu_data` needs it
        // every frame and is sync. It never changes after boot, so this is exact rather than
        // a cache, and the lock is taken once.
        //
        // **Outside the fetch match, not inside its `Routines` arm.** It used to sit there,
        // where it was reached only when the routines list needed fetching -- so a user who
        // opened Settings -> Scale without ever visiting Routines still had `None` here, and
        // `scale_calibration` reads that as "this machine cannot calibrate" and offers no
        // rows. The calibration rows would then appear only after an unrelated visit to the
        // routines list.
        //
        // With `eyespi-hmi` it is latched whether or not a menu is open: the function buttons'
        // lights ask whether each slot can run from the idle screen, where no menu ever is.
        #[cfg(not(feature = "eyespi-hmi"))]
        let wants_definition = handler.menu.is_open();
        #[cfg(feature = "eyespi-hmi")]
        let wants_definition = true;
        if wants_definition && handler.machine_definition.is_none() {
            handler.machine_definition = *crate::MACHINE_DEFINITION_REF.lock().await;
        }

        // The four function slots' prerequisites, for their buttons' lights, re-read whenever
        // the routine list has changed since they last were. At the same point as the fetch
        // below and for its reason: the repository lock must not be taken in the event path.
        //
        // The generation is read before the slots, so a change landing mid-read leaves this
        // one behind and is picked up on the next iteration.
        #[cfg(feature = "eyespi-hmi")]
        {
            let generation = variegated_controller_lib::routine::ROUTINES_GENERATION
                .load(core::sync::atomic::Ordering::Relaxed);
            if handler.routines_generation != Some(generation) {
                let mut repository = routine_repository.lock().await;
                for (slot, prerequisites) in handler.function_prerequisites.iter_mut().enumerate() {
                    *prerequisites = repository
                        .get_routine(RoutineIndex::Function(slot as u32))
                        .await
                        .map(|routine| routine.prerequisites.clone());
                }
                handler.routines_generation = Some(generation);
            }
        }

        // Fetch what the open menu needs. Answers `None` for a settled menu, so this is a
        // comparison and no lock on all but the first iteration after a screen opens.
        //
        // Awaiting the repository here rather than inside the event path is deliberate: the
        // ESP transceiver holds this lock for the length of a chunked routine read, and the
        // brew button must not queue behind one.
        match handler.pending_fetch() {
            Some(MenuFetch::Routines) => {
                let definition = handler.machine_definition;
                let peripherals = handler.peripheral_status.clone();
                let mut repository = routine_repository.lock().await;
                let rows = routine_rows(
                    repository.iterate_routines_with_indices().await,
                    LIST_FUNCTION_ROUTINES,
                    |routine| crate::menu::routine_runnable(routine, definition, &peripherals),
                );
                handler.provide_routines(rows);
            }
            Some(MenuFetch::Routine(index)) => {
                let mut repository = routine_repository.lock().await;
                let routine = repository.get_routine(index).await.cloned();
                handler.provide_routine(index, routine);
            }
            None => {}
        }

        // The schedule rows, when a menu that lists them opens. Fetched here rather than in
        // the event path for the routine list's reason: this lock is held across a flash read.
        //
        // **With indices**, because `UpdateScheduleItem` names the storage index and those are
        // sparse -- `add_schedule` fills holes left by `remove_schedule` -- so a row's position
        // in the list is not the index it is stored under.
        if handler.needs_schedules() {
            let mut store = schedule_store.lock().await;
            let rows = schedule_rows(store.iterate_schedules_with_indices().await);
            drop(store);
            handler.provide_schedules(rows);
        }

        // A toggled `Enabled`, or a committed time. Resolved against the store rather than a
        // cached item, so a schedule whose days or actions were changed from the web a moment
        // ago is not silently rewritten back to what this panel last saw.
        if let Some((index, change)) = handler.take_pending_schedule_change() {
            let mut store = schedule_store.lock().await;
            let stored = store
                .iterate_schedules_with_indices()
                .await
                .find(|(stored_index, _)| *stored_index as u32 == index)
                .map(|(_, item)| item.clone());
            drop(store);

            match stored {
                Some(item) => {
                    let updated = apply_schedule_change(&item, change);
                    // Locally too, and in the same breath, so the row the user just pressed
                    // does not keep reading its old value while the controller catches up.
                    handler.apply_schedule_change_locally(index, change);
                    if command_sender
                        .try_send(MachineCommand::UpdateScheduleItem(index, updated))
                        .is_err()
                    {
                        defmt::warn!("Failed to send UpdateScheduleItem - channel full");
                    }
                }
                // Deleted from the web while its screen was open. Refused rather than sent,
                // since the controller would only log "index out of bounds" and the row would
                // appear to have done nothing either way.
                None => defmt::warn!("Menu: schedule {} is gone, not updating", index),
            }
        }

        // A schedule change has to reach the panels without waiting for a `Configuration` --
        // the controller republishes that only every ten seconds, and not at all on a schedule
        // command. Gated on the dirty flag rather than run every iteration, because building
        // the snapshot clones two lists and this loop runs at 100 Hz.
        if handler.take_schedules_dirty() {
            let snapshot = handler.menu_config_snapshot();
            if Some(&snapshot) != menu_config_published.as_ref() {
                menu_config_sender.send(snapshot.clone());
                menu_config_published = Some(snapshot);
            }
        }

        // The panel's trim, on confirm. One write per confirm rather than per press: a press
        // moves the picture, which the display task is already showing live from the editor's
        // value on the menu watch, and only confirming makes it survive a reboot.
        if let Some(origin) = handler.take_dirty_panel_origin() {
            let mut store = panel_origin_store.lock().await;
            if let Err(e) = store.save_settings(&origin).await {
                defmt::error!("Failed to save panel origin: {}", e);
            }
            let snapshot = handler.menu_config_snapshot();
            if Some(&snapshot) != menu_config_published.as_ref() {
                menu_config_sender.send(snapshot.clone());
                menu_config_published = Some(snapshot);
            }
        }

        // The data-point switches, on the press that flipped one. There is no confirm step to
        // wait for -- the row acts in place, like a Bluetooth toggle -- so the press is the
        // commit, and a flash write per press is what a toggle costs.
        if let Some(points) = handler.take_dirty_panel_data_points() {
            let mut store = panel_data_points_store.lock().await;
            if let Err(e) = store.save_settings(&points).await {
                defmt::error!("Failed to save panel data points: {}", e);
            }
            let snapshot = handler.menu_config_snapshot();
            if Some(&snapshot) != menu_config_published.as_ref() {
                menu_config_sender.send(snapshot.clone());
                menu_config_published = Some(snapshot);
            }
        }

        // Every iteration, not only the ones with a button sample: a provisioning command
        // that is refused outright is never confirmed by any `Status`, and its deadline is
        // the only thing that retires it.
        handler.tick(Instant::now());

        // UI commands from a Bluetooth input device, drained rather than selected on.
        //
        // The loop below already wakes at least every 10 ms, so a non-blocking drain here
        // costs a dial at most that much latency -- imperceptible against a gesture -- and
        // keeps this task's single `select` reading as "the panel", which is what it is
        // about. Widening it to a `select3` would mean a third arm that has nothing to do
        // with the MCP23017 either arm is there to read.
        //
        // Drained to empty rather than one per iteration: a fast turn arrives as one
        // message carrying several steps, and `handle_input_command` spends them all, so
        // leaving any queued would show up as the menu still scrolling after the dial has
        // stopped.
        while let Ok(command) = crate::INPUT_COMMAND_CHANNEL.try_receive() {
            defmt::debug!("Input command: {:?}", command);
            for machine_command in handler.handle_input_command(command) {
                if command_sender.try_send(machine_command).is_err() {
                    defmt::warn!("Failed to send command - channel full");
                }
            }
        }

        // Refusals from the controller, drained here for the reason the input commands above
        // are: this loop wakes every 10 ms anyway, so the latency is imperceptible against a
        // gesture, and the task keeps its single `select` reading as "the panel".
        //
        // Drained to empty rather than one per iteration, also for their reason -- but the
        // *last* one wins rather than each in turn. Several refusals queued means several
        // presses were refused, and they can only say one thing at a time; showing the oldest
        // would be showing the staler answer to the same question.
        //
        // Unlike the dose refusal below, this one is *decided* by the controller. That is the
        // whole point of the channel: a brew refused by a routine, or from the web, reaches a
        // panel that never saw the gesture.
        let mut refused = None;
        while let Ok(reason) = crate::REFUSAL_CHANNEL.try_receive() {
            refused = Some(reason);
        }
        if let Some(refusal) = refused {
            defmt::info!("Refused: {}", refusal.reason());
            handler.set_notice(crate::menu::Notice {
                refusal,
                until: Instant::now() + NOTICE_DURATION,
            });
        }

        // Wait for either button interrupt or timeout for state machine updates
        let button_state_opt = match select(
            button_interrupt.wait_for_falling_edge(),
            Timer::after(embassy_time::Duration::from_millis(10))
        ).await {
            Either::First(_) => {
                // Interrupt fired - button state changed
                // Read interrupt capture register (clears interrupt and gives captured GPIO state)
                match expander.read_interrupt_capture().await {
                    Ok(captured) => {
                        // Port A is in lower 8 bits (buttons are on pins 0-5 of Port A)
                        let port_a_state = (captured & 0xFF) as u8;
                        defmt::debug!("Button interrupt: captured state=0x{:02x}", port_a_state);
                        Some(port_a_state)
                    }
                    Err(e) => {
                        defmt::error!("Failed to read interrupt capture: {:?}", e);
                        None
                    }
                }
            }
            Either::Second(_) => {
                // Timeout - periodic check for state machine updates
                match expander.read_port_a().await {
                    Ok(state) => Some(state),
                    Err(e) => {
                        defmt::error!("Failed to read button states: {:?}", e);
                        None
                    }
                }
            }
        };

        // DIAGNOSTIC, for bringing up the EyeSPI HMI board: every change in what the expander
        // reports, at info level. Remove once the board is up.
        #[cfg(feature = "eyespi-hmi")]
        if let Some(raw_state) = button_state_opt
            && last_raw_state != Some(raw_state)
        {
            defmt::info!("Buttons: port A reads 0x{:02x}", raw_state);
            last_raw_state = Some(raw_state);
        }

        // Process button state through recognizer and handler
        if let Some(raw_state) = button_state_opt {
            let button_set = button_set_from_port_a(raw_state);
            let now = Instant::now();
            handler.set_raw_buttons(button_set);

            // Update recognizer and check for events
            // Milliseconds, not an `Instant`: the recognizer is host-testable precisely
            // because it never sees an `embassy_time` type.
            if let Some(event) = recognizer.update(button_set, now.as_millis()) {
                defmt::debug!("Button event: {:?}", event);

                // Handle the event and get commands
                for command in handler.handle_event(event, now) {
                    if let Err(_) = command_sender.try_send(command) {
                        defmt::warn!("Failed to send command - channel full");
                    }
                }
            }

            // Check for long hold conditions: button 5 opens the menu, button 6 tags the dose,
            // and button 3 runs the selected routine from inside it.
            if let Some(command) = handler.check_long_hold(now) {
                if let Err(_) = command_sender.try_send(command) {
                    defmt::warn!("Failed to send long hold command - channel full");
                }
            }
        }

        // Outside the `if let Some(raw_state)` block above, so a menu closed by `update_status`
        // is published even on an iteration with no button sample. Only on change: a redundant
        // send makes every display's `try_changed()` fire for nothing, and `MenuStack: PartialEq`
        // makes the test free.
        let menu_after = handler.menu_snapshot();
        if menu_after != menu_before {
            menu_sender.send(menu_after);
        }

        // The button lights, on the same terms: every iteration, sent only on change. They are
        // a function of state this loop already holds, and of the clock -- a fired hold's
        // flash lapses on its own -- so recomputing them each 10 ms tick is what notices both.
        #[cfg(feature = "eyespi-hmi")]
        {
            let lights = handler.button_lights(Instant::now());
            if Some(lights) != lights_published {
                lights_sender.send(lights);
                lights_published = Some(lights);
            }
        }
    }
}