//! What the menu *is*: which menus exist, what is on them, and what activating a row does.
//!
//! Three layers meet here, and only the third is this file's:
//!
//! - [`variegated_menu`] has the navigation arithmetic -- selection, scrolling, the stack --
//!   and knows nothing about what a row means.
//! - [`variegated_machine_menu`] has the routine and value model -- listing routines in an
//!   agreed order, seeding and editing their parameters, turning a number and a unit into
//!   text.
//! - **This file is the content.**
//!
//! It is deliberately the only copy of that content. A button task resolves an activation
//! into a `MachineCommand` and needs row counts; a renderer needs labels and value text.
//! Neither is the other's, and a copy on each side is a copy that drifts -- a selection index
//! that means row 2 on one side and row 3 on the other is a menu that runs the wrong routine.
//! The GS3 has three such sides, because it draws two panels from one tree.
//!
//! # What is *not* here
//!
//! Anything that needs a clock, a channel or a pixel. `Notice` and `WifiRequest` carry an
//! `embassy_time::Instant`, and the `Watch` payload aliases carry embassy-sync; both stay in
//! the firmware, and a host test binary that linked either would fail on
//! `_embassy_time_now`. The four capability wrappers that answer
//! [`MenuData`]'s `routine_runnable`, `scale_calibration`, `scale_present` and `scale_timer`
//! stay there too: they reach into `variegated-controller-lib`, whose unconditional
//! `embassy-time` would drag three link-time providers into this crate's test binary for the
//! sake of two function calls. `MenuData` receives their answers, which is what it did
//! before.

use variegated_controller_types::bluetooth::BluetoothPeripheralList;
use variegated_controller_types::panel::{PanelDataPoints, PanelOrigin};
use variegated_controller_types::routines::core::Routine;
use variegated_controller_types::routines::parameters::{ParameterUnit, RoutineParameter};
use variegated_controller_types::{
    BoilerIndex, BrewActions, GroupBrewControlMode, ImprovState, MachineCommand, MachineMode,
    RoutineIndex, ServiceAction, Status, TemperatureType, WaterLevelType,
};
use variegated_machine_menu::{
    boiler_temperature_adjustable, format_value, parameter_adjustable, ParameterValues,
    RoutineRows, ScheduleChange, ScheduleRow, ScheduleRows, TimeEdit, UnitStyle, VALUE_TEXT_LEN,
};
use variegated_menu::{Adjustable, ListGeometry, MenuStack};

use crate::profile::MenuProfile;
pub use crate::scale_calibration::ScaleCalibration;
use crate::service::ServiceCapabilities;

/// How deep the menu stack can go.
///
/// Two paths reach the bottom, both **exactly four**:
/// `Root -> Routines -> RoutineParameters -> EditParameter`, and
/// `Root -> Schedules -> ScheduleItem -> EditScheduleTime`.
///
/// `Root -> Service -> ServiceScreen` is three.
///
/// There is no spare level: `MenuStack::push` returns `false` on a full stack and changes
/// nothing, so a fifth would read as a button that does nothing, which is the failure mode
/// `geometry`'s `wrap` exists to avoid. Add a level and raise this -- which is what anything
/// below a schedule's fields, such as a recurrence editor or an action list, would need.
pub const MENU_MAX_DEPTH: usize = 4;

/// Rows on screen at once on the 428x168 TFT. See `render_menu`.
pub const MENU_VISIBLE_ROWS: usize = 4;

/// Whether the routines list includes `RoutineIndex::Function(0..3)`.
///
/// It does not. This machine binds those four to panel buttons 1-4, so they are already
/// reachable with one press and do not belong in a list of things to go and find. Here
/// rather than in either caller, because the button task and both renderers build the list
/// separately and a list that disagreed about its own length would put the selection on a
/// different row on each side.
pub const LIST_FUNCTION_ROUTINES: bool = false;

// The parameter screen's chrome used to be declared here, as a `ParameterListChrome` that
// this file and the Silvia's `rotary.rs` each wrote out by hand. It is now
// `MenuProfile::parameter_chrome`, derived from the panel rather than restated beside it --
// which is what stops the parameter screen and the rest of the menu from disagreeing about
// how you leave a list on the same machine.

/// Which menu a stack frame is showing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum MenuId {
    /// The menu a long press of button 5 opens.
    Root,
    /// Machine settings.
    Settings,
    /// Every routine in the repository, Custom first and Internal last.
    Routines,
    /// One routine's parameters, plus the row that runs it.
    ///
    /// Carries the index rather than leaving it to be recovered from the parent's selected
    /// row. A `RoutineIndex` cannot be recovered from a row number -- it is sparse and
    /// ordered differently -- and carrying it means the button task and the renderers cannot
    /// disagree about which routine is open.
    RoutineParameters(RoutineIndex),
    /// Editing one of that routine's parameters.
    EditParameter {
        /// Which routine's.
        routine: RoutineIndex,
        /// Position in `routine.parameters()`, the way `ParameterValues` is indexed. **Not**
        /// `RoutineParameter::index`; a routine's indices need not be contiguous.
        position: u8,
    },
    /// Editing the brew boiler setpoint.
    EditBrewTemperature,
    /// Editing the steam boiler setpoint.
    EditSteamTemperature,
    /// Editing whichever brew target the group's current mode selects.
    ///
    /// One frame for pressure, flow and duty rather than three, because the mode decides
    /// which quantity exists -- see [`MenuItemKind::BrewTarget`].
    EditBrewTarget,
    /// Trimming where the panel's content sits inside the bezel, horizontally.
    ///
    /// Two frames rather than one two-field editor: the time editor spends button 3 on
    /// switching field and has no cancel as a result, and an alignment is a thing you want to
    /// be able to back out of. Two ordinary number editors keep 3 and 4 meaning confirm and
    /// cancel.
    EditPanelOriginX,
    /// The same, vertically.
    EditPanelOriginY,
    /// Which optional data points the routine screen may draw. One toggle per point.
    Display,
    /// Scale actions: tare, and calibration where the fitted scale supports it.
    Scale,
    /// What the machine does when the supply tank runs dry.
    ///
    /// A submenu rather than two rows inline in `Settings`, which already carries twelve against
    /// a four-row panel. It also means hiding the feature on a tankless machine changes that
    /// list's length by one instead of two -- MENU-STRUCTURE.md's argument for `Brew press`
    /// applies: a list that changes length under the user is the thing to minimise.
    Water,
    /// What the radio is connected to. Read-only.
    WifiInfo,
    /// One row per Bluetooth association.
    Bluetooth,
    /// Every stored schedule, one row each.
    Schedules,
    /// One schedule's three editable facts: time, recurrence, enabled.
    ///
    /// Carries the **storage index**, for [`MenuId::RoutineParameters`]' reason and one
    /// sharper: schedule indices are not merely ordered differently, they are *sparse*.
    /// `ScheduleStore::add_schedule` fills holes left by `remove_schedule`, so the *n*th row
    /// is not index *n* -- and `MachineCommand::UpdateScheduleItem` names the index. Deriving
    /// it from a row position would rewrite a different schedule than the one on screen.
    ScheduleItem(u32),
    /// Editing that schedule's trigger time.
    EditScheduleTime(u32),
    /// Maintenance operations run by hand while the machine is Off.
    Service,
    /// One service operation's screen: a toggle, and the levels it draws on.
    ///
    /// A list of one row rather than a screen kind of its own, so the panels' list handling
    /// applies unchanged -- Select toggles, Back leaves, and a panel without a back control gets
    /// its `<-` row. Leaving it stops the operation; see `MenuMachine::pop`.
    ServiceScreen(ServiceAction),
    /// Which panel buttons are down right now, read raw, for finding a bad contact.
    ///
    /// Its own kind, [`MenuKind::ButtonTest`], because every short press has to show as a
    /// pressed button rather than navigate. Left by holding Return.
    ButtonTest,
}

/// What shape of screen a frame is, which is what decides what buttons 1-4 do.
///
/// An **exhaustive match rather than a `matches!`**, so that a new variant is a compile error
/// here rather than silently answering "list" -- which would put buttons 1 and 2 on a
/// selection, on a screen that has no rows to select. That was [`MenuId::is_editor`]'s reason
/// and it is unchanged; this only widens the answer from two cases to three, in one place
/// rather than two.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum MenuKind {
    /// Rows. 1 and 2 move the selection, 3 activates, 4 pops.
    List,
    /// One number. 1 and 2 move it, 3 confirms, 4 cancels.
    NumberEditor,
    /// One time. 1 and 2 move a field, 3 switches field, **4 commits** -- there is no cancel.
    TimeEditor,
    /// The panel's buttons, drawn as they are. No short press does anything; holding 4 leaves.
    ButtonTest,
}

impl MenuId {
    /// What shape of screen this frame is. See [`MenuKind`].
    pub const fn kind(&self) -> MenuKind {
        match self {
            MenuId::EditParameter { .. }
            | MenuId::EditBrewTemperature
            | MenuId::EditSteamTemperature
            | MenuId::EditBrewTarget
            | MenuId::EditPanelOriginX
            | MenuId::EditPanelOriginY => MenuKind::NumberEditor,
            MenuId::EditScheduleTime(_) => MenuKind::TimeEditor,
            MenuId::Root
            | MenuId::Settings
            | MenuId::Routines
            | MenuId::RoutineParameters(_)
            | MenuId::Display
            | MenuId::Scale
            | MenuId::Water
            | MenuId::WifiInfo
            | MenuId::Bluetooth
            | MenuId::Schedules
            | MenuId::ScheduleItem(_)
            | MenuId::Service
            | MenuId::ServiceScreen(_) => MenuKind::List,
            MenuId::ButtonTest => MenuKind::ButtonTest,
        }
    }

}

/// What activating a fixed row does, and what its value column reads.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum MenuItemKind {
    /// Opens the settings submenu.
    OpenSettings,
    /// Opens the routines submenu.
    OpenRoutines,
    /// Opens or closes the Improv provisioning window.
    WifiProvisioning,
    /// Edits the brew boiler setpoint.
    BrewTemperature,
    /// Edits the steam boiler setpoint.
    SteamTemperature,
    /// Trims where the panel's content sits inside the bezel, horizontally.
    ///
    /// Unlike every other row here it changes nothing about the machine -- only about where
    /// this screen draws. It is in the menu because that is the only place the judgement can
    /// be made: you are looking at the thing you are aligning.
    PanelOriginX,
    /// The same, vertically.
    PanelOriginY,
    /// Cycles the group's brew control mode.
    ///
    /// Through a curated four of [`GroupBrewControlMode`]'s ten, not all of them: the six
    /// curve and full-on variants are not editable from four buttons -- a `ControlCurve` is
    /// five numbers -- and offering a mode whose target this panel cannot then set would be
    /// worse than not offering it. See [`OFFERED_BREW_MODES`].
    BrewMode,
    /// Edits whichever brew target [`Self::BrewMode`] currently selects.
    ///
    /// **One row that renames itself**, rather than three of which two are always
    /// irrelevant. On a four-row panel three fixed rows would be most of the screen spent
    /// on quantities that do not apply.
    BrewTarget,
    /// Puts the machine into power-save standby.
    ///
    /// The one machine state with no other route from this panel: the `{5,3}` chord reaches
    /// `On` and `Off` only.
    Standby,
    /// Opens the data-point submenu.
    OpenDisplay,
    /// Toggles whether the routine screen may draw the weight in the cup.
    ///
    /// These five act in place, like a Bluetooth row. They change nothing about the machine --
    /// only what the panel spends its four slots on -- which is why they are stored panel-side
    /// and carry no `MachineCommand`, exactly as [`Self::PanelOriginX`] does.
    ShowWeight,
    /// Toggles the group pressure.
    ShowPressure,
    /// Toggles the flow through the group.
    ShowFlow,
    /// Toggles the conductivity leaving the group.
    ShowConductivity,
    /// Toggles the temperature leaving the group.
    ShowOutputTemperature,
    /// Opens the scale submenu.
    OpenScale,
    /// Opens the water submenu.
    OpenWater,
    /// Toggles whether an empty supply tank refuses to start a brew, a routine or a tap pull.
    ///
    /// A switch rather than a threshold, and that split is the placement rule: what can change
    /// without rebuilding the machine -- plumbing it to mains, running it from a jug -- belongs
    /// on the panel, and the number describing how the machine works does not. The thresholds
    /// live in the web UI, where MENU-STRUCTURE.md §5 leaves them.
    ///
    /// Acts in place, like a Bluetooth row.
    EmptyTankGuard,
    /// Toggles whether a routine already running may finish once the tank reads empty.
    ///
    /// Named for what a user sees rather than for the field: the panel's word for a routine is
    /// `Run`. It governs routines only -- a service-boiler fill stops on an empty tank whatever
    /// this says, because a fill is not a shot with a wet puck in it.
    ///
    /// Acts in place.
    FinishRunOnEmpty,
    /// Opens the Wi-Fi info submenu.
    OpenWifiInfo,
    /// Opens the Bluetooth submenu.
    OpenBluetooth,
    /// Toggles whether a brew starts by zeroing the scale.
    ///
    /// A *setting*, unlike the three rows below it: it records what should happen at the start
    /// of the next shot rather than doing anything now, which is why it is not gated on the
    /// scale currently answering. Acts in place, like a Bluetooth row.
    AutoTare,
    /// Toggles whether a brew starts by resetting and starting the scale's own timer.
    ///
    /// Greyed where the fitted scale has no timer -- see [`SCALE_ITEMS`] for why greyed
    /// rather than hidden.
    AutoTimer,
    /// Toggles whether a brew starts by telling the scale the dry dose.
    ///
    /// **Never greyed**, unlike the row above it: only BooKoo's Themis Ultra has the command,
    /// and nothing here can tell an Ultra from a Themis Mini, so there is no capability to
    /// consult. A scale that does not understand the frame ignores it in silence.
    AutoDose,
    /// Tares the group scale.
    ScaleTare,
    /// Zero-calibrates the group scale. Only offered where the fitted scale supports it.
    ScaleZeroCalibrate,
    /// Calibrates the group scale against a 100 g reference. Only offered where supported.
    ScaleCalibrate100g,
    /// The network the radio is associated with. Read-only.
    WifiSsid,
    /// Signal strength, in dBm. Read-only.
    WifiRssi,
    /// The DHCP address. Read-only.
    WifiIp,
    /// Opens the schedules submenu.
    OpenSchedules,
    /// Edits a schedule's trigger time.
    ScheduleTime,
    /// When a schedule repeats. Read-only -- a day set is seven independent switches and a
    /// date is a calendar, neither of which four buttons can express.
    ScheduleRecurrence,
    /// Toggles whether a schedule fires. Acts in place, like a Bluetooth row.
    ScheduleEnabled,
    /// Hands off to the free-brew screen, which is not a menu node on either machine.
    ///
    /// The pump under the knob, with a target the panel dials directly. The model behind it --
    /// `variegated_machine_menu::free_brew` -- is already shared between both panels; what was
    /// not shared was the way in. The GS3 had none at all, and the Silvia reached it through a
    /// `Manual Brew` row in its own Settings list.
    ///
    /// In Settings would be the wrong place for it. This is not a setting: it starts the pump.
    StartFreeBrew,
    /// Opens the service submenu.
    OpenService,
    /// Opens one service operation's screen.
    ///
    /// Refused unless the machine is Off, which is the only mode the controller runs one in.
    OpenServiceScreen(ServiceAction),
    /// Opens the button test. Only on a panel whose [`MenuProfile::button_test`] is set, and in
    /// any mode: it runs nothing.
    OpenButtonTest,
    /// Leaves the current menu; at the root that closes it.
    Exit,
}

impl MenuItemKind {
    /// Whether this row reports something rather than doing something.
    ///
    /// Info rows are drawn differently on the character LCD -- they take both of its rows,
    /// because an address does not fit in a four-column value field -- and they refuse
    /// activation rather than doing nothing quietly.
    /// Whether this row is a readout rather than a control.
    ///
    /// `pub(crate)` so the walk can tell a row that refuses because it is *text* from one
    /// that refuses because it is unavailable. The two look the same to `activate` and are
    /// entirely different to a user.
    pub(crate) const fn is_info(self) -> bool {
        matches!(self, Self::WifiSsid | Self::WifiRssi | Self::WifiIp)
    }

    /// Whether this row is one of the two conditional scale calibration actions.
    /// Whether this row is one of the two the scale may not be able to perform.
    ///
    /// `pub(crate)` because `rows` is where a row's existence and its availability are both
    /// decided now, and this is the question behind both.
    pub(crate) const fn is_calibration(self) -> bool {
        matches!(self, Self::ScaleZeroCalibrate | Self::ScaleCalibrate100g)
    }

    /// Whether this row only means anything on a machine fed from a tank.
    ///
    /// `pub(crate)` for [`Self::is_calibration`]'s reason: `rows` is where a row's existence is
    /// decided, and this is the question behind it. The two rows *inside* the submenu are listed
    /// as well as the row that opens it, so that a frame reached directly on a tankless machine
    /// is empty rather than offering controls the machine cannot honour.
    pub(crate) const fn needs_tank(self) -> bool {
        matches!(self, Self::OpenWater | Self::EmptyTankGuard | Self::FinishRunOnEmpty)
    }
}

/// What the brew target row is called, what unit it carries and what it currently reads.
///
/// `None` when the mode has no editable target, which is what greys the row. Delegates to
/// `variegated_machine_menu`, which owns the mode-to-quantity mapping and is host-tested --
/// this crate cannot host a test binary at all.
fn brew_target(config: &MenuConfig) -> Option<(&'static str, ParameterUnit, f32)> {
    let brew = config.brew?;
    variegated_machine_menu::brew_target(brew.mode, &brew.values)
}

/// One fixed row.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct MenuItem {
    /// Drawn on the left.
    ///
    /// **Keep it to twelve characters.** The character LCD splits its sixteen columns
    /// `{:<12}{:>4}`, and `pad_or_truncate_to_16` truncates the row silently -- from the
    /// right, so an over-long label eats the value rather than itself.
    pub label: &'static str,
    /// What it does.
    pub kind: MenuItemKind,
}

/// Routines first: it is what the menu gets opened for. Settings is the thing you visit when
/// something has changed, and on a panel that shows one row at a time on the character LCD,
/// the order *is* the number of presses.
///
/// `Free brew` sits second, beside `Routines`, because the two are the same kind of thing:
/// make coffee now. It is labelled in nine characters rather than fifteen -- the row *is*
/// "start free brew", and `MenuItemKind::StartFreeBrew` says so -- because the twelve-column
/// budget is the character LCD's and it is not negotiable.
const ROOT_ITEMS: &[MenuItem] = &[
    MenuItem { label: "Routines", kind: MenuItemKind::OpenRoutines },
    MenuItem { label: "Free brew", kind: MenuItemKind::StartFreeBrew },
    MenuItem { label: "Schedules", kind: MenuItemKind::OpenSchedules },
    MenuItem { label: "Settings", kind: MenuItemKind::OpenSettings },
    MenuItem { label: "Service", kind: MenuItemKind::OpenService },
    MenuItem { label: "Exit menu", kind: MenuItemKind::Exit },
];

/// Maintenance operations, each opening a screen with one toggle, and the button test.
///
/// The two that need a fill solenoid or a tea solenoid are hidden on a machine without one --
/// see [`crate::service`] -- and the button test on a panel that could not leave it.
pub(crate) const SERVICE_ITEMS: &[MenuItem] = &[
    MenuItem {
        label: crate::service::label(ServiceAction::BrewBoilerFill),
        kind: MenuItemKind::OpenServiceScreen(ServiceAction::BrewBoilerFill),
    },
    MenuItem {
        label: crate::service::label(ServiceAction::ServiceBoilerFill),
        kind: MenuItemKind::OpenServiceScreen(ServiceAction::ServiceBoilerFill),
    },
    MenuItem {
        label: crate::service::label(ServiceAction::OpenBrewSolenoid),
        kind: MenuItemKind::OpenServiceScreen(ServiceAction::OpenBrewSolenoid),
    },
    MenuItem {
        label: crate::service::label(ServiceAction::OpenTeaSolenoid),
        kind: MenuItemKind::OpenServiceScreen(ServiceAction::OpenTeaSolenoid),
    },
    MenuItem { label: "Button test", kind: MenuItemKind::OpenButtonTest },
];

/// One schedule's three rows, and only three.
///
/// **Fixed, not derived from the schedule.** A schedule can carry any number of actions and an
/// arbitrary day set; neither is editable from four buttons, and a row per action would make
/// this list change length between schedules -- which the button task and both renderers each
/// resolve a selection index against independently.
///
/// Time first, because it is the one that gets changed. Recurrence is here read-only so that
/// someone about to move 07:30 can see it is the weekdays one before they do.
pub(crate) const SCHEDULE_ITEM_ITEMS: &[MenuItem] = &[
    MenuItem { label: "Time", kind: MenuItemKind::ScheduleTime },
    MenuItem { label: "Recurrence", kind: MenuItemKind::ScheduleRecurrence },
    MenuItem { label: "Enabled", kind: MenuItemKind::ScheduleEnabled },
];

/// Settings, in the order the tree gives: the numbers you change while tasting first, then
/// the machine state, then the submenus.
///
/// `Brew press` carries no label of its own -- [`MenuItemKind::BrewTarget`] renames it with
/// the mode above it -- but a placeholder is needed for the table, and it is what the row
/// reads when there is no mode to name it.
const SETTINGS_ITEMS: &[MenuItem] = &[
    MenuItem { label: "Brew temp", kind: MenuItemKind::BrewTemperature },
    MenuItem { label: "Steam temp", kind: MenuItemKind::SteamTemperature },
    MenuItem { label: "Brew mode", kind: MenuItemKind::BrewMode },
    MenuItem { label: "Brew press", kind: MenuItemKind::BrewTarget },
    MenuItem { label: "Standby", kind: MenuItemKind::Standby },
    MenuItem { label: "Water", kind: MenuItemKind::OpenWater },
    MenuItem { label: "Scale", kind: MenuItemKind::OpenScale },
    MenuItem { label: "Wi-Fi Setup", kind: MenuItemKind::WifiProvisioning },
    MenuItem { label: "Wi-Fi Info", kind: MenuItemKind::OpenWifiInfo },
    MenuItem { label: "Bluetooth", kind: MenuItemKind::OpenBluetooth },
    MenuItem { label: "Display", kind: MenuItemKind::OpenDisplay },
    // Last, and not because they matter least: this list is ordered "the numbers you change
    // while tasting first", and where the bezel sits is set once and then never again.
    //
    // It is here at all -- rather than being initial configuration, which section 2 of
    // MENU-STRUCTURE.md would exclude -- because it is judged by eye from in front of the
    // machine. The panel is the only place the judgement can be made.
    MenuItem { label: "Screen X", kind: MenuItemKind::PanelOriginX },
    MenuItem { label: "Screen Y", kind: MenuItemKind::PanelOriginY },
];

/// What the machine does when the supply tank runs dry.
///
/// Two switches and no numbers, deliberately. MENU-STRUCTURE.md §5 excludes interlock thresholds
/// from this panel -- "with dry-firing an element at the other end of the mistake" -- and that
/// argument is about the numbers, not about whether the feature can be turned on. The exclusion
/// is narrowed here the way `Schedules` narrowed its own: the switches are offered, the
/// thresholds stay in the browser.
///
/// Both rows are hidden entirely on a machine with no tank rather than greyed, for
/// `SCALE_ITEMS`' permanence reason: a machine does not grow a tank, so a row that could never
/// become available is a control that can only ever disappoint.
pub(crate) const WATER_ITEMS: &[MenuItem] = &[
    MenuItem { label: "Tank guard", kind: MenuItemKind::EmptyTankGuard },
    MenuItem { label: "Finish run", kind: MenuItemKind::FinishRunOnEmpty },
];

/// What happens to the scale at the start of a shot, then the things you do to it by hand.
///
/// **The settings come first and the actions after**, which is the order the panel's other
/// lists already use: the row you change while tasting is above the row you press with a
/// portafilter in your hand.
///
/// # Hidden or greyed, and why this list uses both
///
/// The distinction is **position, not permanence**, which is the thing that took two goes to
/// get right here.
///
/// The two calibration rows are *hidden* where the fitted scale cannot perform them. That
/// used to require them to be a **suffix**, because three sides resolved a selection index
/// against this table independently and a row dropped from the middle renumbered the rest;
/// [`crate::rows::rows`] builds the list once now, so the position no longer decides what is
/// possible.
///
/// `Auto-timer` is still *greyed* rather than hidden -- it reads `n/a` and refuses -- but by
/// choice rather than by constraint. MENU-STRUCTURE.md's argument for `Brew press` holds on
/// its own terms: "Hiding makes the Settings list change length under the user."
///
/// `Auto-dose` is never greyed at all, because nothing can answer the question. Only BooKoo's
/// Themis Ultra takes a dose, and no part of this firmware can tell an Ultra from a Themis
/// Mini -- so the row is offered everywhere and the operator decides.
pub(crate) const SCALE_ITEMS: &[MenuItem] = &[
    MenuItem { label: "Auto-tare", kind: MenuItemKind::AutoTare },
    MenuItem { label: "Auto-timer", kind: MenuItemKind::AutoTimer },
    MenuItem { label: "Auto-dose", kind: MenuItemKind::AutoDose },
    MenuItem { label: "Tare", kind: MenuItemKind::ScaleTare },
    MenuItem { label: "Zero cal", kind: MenuItemKind::ScaleZeroCalibrate },
    MenuItem { label: "Cal 100 g", kind: MenuItemKind::ScaleCalibrate100g },
];

/// Which optional data points the routine screen may draw. `ON` means shown.
///
/// **Ordered by the ranking they gate**, so the list reads in the order the panel will
/// consider them rather than alphabetically or by how interesting they are. Only the five a
/// sensor might display for itself are here: total time and total input are the machine's own
/// arithmetic and nothing else shows them, so there is nothing to switch off.
///
/// Switching one off hides that quantity's *rank*, never its role. A pressure the pump is
/// currently targeting is drawn whether or not `Pressure` is `ON`, because that is what the
/// machine is doing rather than a reading the operator chose to follow.
const DISPLAY_ITEMS: &[MenuItem] = &[
    MenuItem { label: "Weight", kind: MenuItemKind::ShowWeight },
    MenuItem { label: "Pressure", kind: MenuItemKind::ShowPressure },
    MenuItem { label: "Flow", kind: MenuItemKind::ShowFlow },
    MenuItem { label: "Conductivity", kind: MenuItemKind::ShowConductivity },
    MenuItem { label: "Out temp", kind: MenuItemKind::ShowOutputTemperature },
];

/// Read-only. Every value here comes from `comms_status`, which is a latch.
const WIFI_INFO_ITEMS: &[MenuItem] = &[
    MenuItem { label: "SSID", kind: MenuItemKind::WifiSsid },
    MenuItem { label: "RSSI", kind: MenuItemKind::WifiRssi },
    MenuItem { label: "IP", kind: MenuItemKind::WifiIp },
];

/// Every fixed row in this file, for the width assertion below and for the label suite.
///
/// `pub(crate)` rather than private so `tests::labels` can walk it. The `const _` below is
/// still the first line of defence -- it fails at the edit, in every build -- but it cannot
/// say *which* label was too wide, and it cannot check the character set at all.
pub(crate) const ALL_ITEM_TABLES: &[&[MenuItem]] = &[
    ROOT_ITEMS,
    SETTINGS_ITEMS,
    SCALE_ITEMS,
    WATER_ITEMS,
    WIFI_INFO_ITEMS,
    SCHEDULE_ITEM_ITEMS,
    DISPLAY_ITEMS,
    SERVICE_ITEMS,
];

/// Twelve characters, and this is checked at compile time rather than trusted.
///
/// `pad_or_truncate_to_16` cuts the character LCD's row from the right, silently -- so an
/// over-long label does not truncate *itself*, it eats the value column beside it. A row
/// reading `Wi-Fi Provisio` with no `ON` after it looks like a value that failed to load,
/// which is the hardest kind of bug to attribute.
///
/// A `const` block rather than a test because this crate cannot host a test binary at all:
/// it sets `test = false` and depends on `embassy-rp`. The build is the only gate available,
/// and this makes it one.
const _: () = {
    let mut table = 0;
    while table < ALL_ITEM_TABLES.len() {
        let items = ALL_ITEM_TABLES[table];
        let mut item = 0;
        while item < items.len() {
            // `len()` is bytes, not characters. Every label here is ASCII, and that is worth
            // holding to: the HD44780's A00 ROM and the TFT's `_tr` fonts both cover 32..127
            // and nothing else, so a non-ASCII label would not draw either way.
            assert!(items[item].label.len() <= 12, "menu label longer than twelve columns");
            item += 1;
        }
        table += 1;
    }
};

/// The fixed rows of a menu, or an empty slice for one whose rows come from data.
///
/// **The whole table, including rows this machine will not draw.** Filtering is
/// [`crate::rows::rows`]' job now, one row at a time, which is what removed the rule that a
/// hidden row had to be a suffix -- and with it `scale_items` and `SCALE_CALIBRATION_ROWS`.
pub(crate) fn fixed_items(menu: MenuId) -> &'static [MenuItem] {
    match menu {
        MenuId::Root => ROOT_ITEMS,
        MenuId::Settings => SETTINGS_ITEMS,
        MenuId::Scale => SCALE_ITEMS,
        MenuId::Water => WATER_ITEMS,
        MenuId::WifiInfo => WIFI_INFO_ITEMS,
        MenuId::Display => DISPLAY_ITEMS,
        MenuId::Service => SERVICE_ITEMS,
        // `ScheduleItem` deliberately does not route through here. Its rows are
        // `MenuRow::ScheduleField`, not plain `MenuRow::Item`, because two of the three read
        // something out of the schedule and `value`/`info_value` see only a row.
        _ => &[],
    }
}

/// What the data-driven menus need in order to have rows at all.
///
/// Passed in rather than reached for, because the two sides get it from different places: the
/// button task keeps it beside the menu it owns, and each renderer caches its own copy out of
/// the routine repository. Both build it the same way, through
/// `variegated_machine_menu::routine_rows`, so the ordering rule has one implementation.
pub struct MenuData<'a> {
    /// Every routine, in display order. `None` until the list has been fetched.
    pub routines: Option<&'a RoutineRows>,
    /// The routine a `RoutineParameters` or `EditParameter` frame is about.
    ///
    /// `None` while it is still being fetched, which makes the screen briefly empty rather
    /// than wrong.
    pub routine: Option<&'a Routine>,
    /// What has been dialled into that routine's parameters so far.
    pub values: ParameterValues,
    /// Whether `routine`'s prerequisites are currently met.
    ///
    /// Supplied rather than computed here for the same reason `routines` is: answering it
    /// needs a `MachineDefinition` and a live `PeripheralStatus`, and this module sees a
    /// deliberately narrow projection of `Status` and neither of those. Kept live rather
    /// than only evaluated at fetch time -- a scale can drop while the screen is open.
    pub routine_runnable: bool,
    /// Whether the scale submenu offers calibration, and whether it can be used now.
    ///
    /// Supplied for `routine_runnable`'s reason -- it needs the same two inputs. This one
    /// decides how many rows [`MenuId::Scale`] *has*, which is why it must come from one
    /// implementation: two sides disagreeing about a list's length is a selection index
    /// pointing at different rows on each.
    pub scale_calibration: ScaleCalibration,
    /// Whether a fitted scale has a timer, for the `Auto-timer` row.
    ///
    /// Supplied for [`Self::scale_calibration`]'s reason, and it decides a list length the
    /// same way. A `bool` rather than that field's three states because the row is a setting
    /// rather than an action -- see `scale_calibration::scale_timer_supported`.
    pub scale_timer: bool,
    /// Whether any scale is answering, for the `Tare` row.
    ///
    /// A different question from [`Self::scale_calibration`]: every scale in this tree can
    /// tare, so this asks only about liveness. See [`MenuRow::ScaleAction`].
    pub scale_present: bool,
    /// Every Bluetooth association, for [`MenuId::Bluetooth`].
    ///
    /// Borrowed from `Configuration` rather than projected into [`MenuContext`], because it
    /// is a list of *rows* -- which is what this struct is for, and what `routines` already
    /// does. `None` before the first `Configuration` arrives, which makes the screen briefly
    /// empty rather than wrong.
    pub bluetooth: Option<&'a BluetoothPeripheralList>,
    /// Every stored schedule, for [`MenuId::Schedules`] and the menus below it.
    ///
    /// **Published rather than fetched per side**, unlike [`Self::routines`]. Two sides
    /// fetching a sparse-indexed list independently is two chances to disagree about its
    /// length -- and this list changes *under* the user, because toggling `Enabled` rewrites
    /// it. The button task builds it once from the store and publishes it in
    /// [`MenuConfigSnapshot`], which is the route [`Self::bluetooth`] already takes.
    ///
    /// `None` before the first publish, which makes the screen briefly empty rather than
    /// wrong. An *empty* list is a different and legitimate answer.
    pub schedules: Option<&'a ScheduleRows>,
    /// The unit [`MenuId::EditBrewTarget`] is currently editing. See [`editor_unit`].
    pub brew_target_unit: Option<ParameterUnit>,
    /// Whether this machine is fed from a tank, for the `Water` submenu.
    ///
    /// Supplied for [`Self::scale_calibration`]'s reason -- answering it needs a
    /// `MachineDefinition`, which this module does not see -- and it decides a list length the
    /// same way, so it must come from one implementation. See [`crate::water::tank_present`].
    ///
    /// A `bool` rather than that field's three states: a machine does not grow a tank, so there
    /// is no transient case worth greying.
    pub tank_present: bool,
    /// Which service operations this machine has the actuators for.
    ///
    /// Supplied for [`Self::tank_present`]'s reason, and it decides a list length the same way.
    /// See [`crate::service::service_capabilities`].
    pub service: ServiceCapabilities,
}

impl MenuData<'_> {
    /// A parameter screen's row count is its routine's parameter count. Zero without one.
    pub(crate) fn param_count(&self) -> usize {
        self.routine.map_or(0, |r| r.parameters().len())
    }
}

/// The row for a storage index, if the list has arrived and still holds it.
///
/// `None` covers two situations that look the same from here and are both handled the same
/// way: the list has not been published yet, and the schedule was deleted from the web while
/// its screen was open. Both leave a screen with no rows rather than a screen showing another
/// schedule's values under this one's title.
pub(crate) fn schedule_row<'a>(data: &MenuData<'a>, index: u32) -> Option<&'a ScheduleRow> {
    data.schedules?.iter().find(|row| row.index == index)
}

/// Data an open menu needs that only an async fetch can supply.
///
/// Named rather than fetched on the spot because the two consumers are both in the wrong
/// place to `await`: the button handler is deliberately synchronous, so the repository lock
/// stays out of the event path, and a renderer must not block a frame on it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum MenuFetch {
    /// The routine list, for [`MenuId::Routines`].
    Routines,
    /// One routine's definition, for a parameter or editor frame.
    Routine(RoutineIndex),
}

/// What the open menu is missing, given what the caller already holds.
///
/// One implementation for three callers -- the button task and both display tasks -- because
/// a renderer that decided to fetch on different terms from the task that owns the selection
/// is a renderer drawing a different list from the one being navigated.
///
/// `menu` is the top frame's id, or `None` for a closed menu. `held_routines` says whether a
/// list has been fetched (an *empty* list is a legitimate answer, so this cannot be inferred
/// from its length). `held_routine` is which routine is already loaded, if any.
pub fn pending_fetch(
    menu: Option<MenuId>,
    held_routines: bool,
    held_routine: Option<RoutineIndex>,
) -> Option<MenuFetch> {
    match menu? {
        MenuId::Routines if !held_routines => Some(MenuFetch::Routines),
        MenuId::RoutineParameters(index) | MenuId::EditParameter { routine: index, .. }
            if held_routine != Some(index) =>
        {
            Some(MenuFetch::Routine(index))
        }
        _ => None,
    }
}

/// Whether the open menu needs the schedule list, given whether the caller already holds it.
///
/// The three screens that read it, and only while it has not been fetched: the list is held
/// until the menu closes, so a schedule added from the web is picked up on the next entry.
pub fn needs_schedules(menu: Option<MenuId>, held: bool) -> bool {
    !held
        && matches!(
            menu,
            Some(MenuId::Schedules) | Some(MenuId::ScheduleItem(_)) | Some(MenuId::EditScheduleTime(_))
        )
}

/// One row of a menu, resolved.
///
/// Looking a row up once and then asking it for its label, its value and its action is what
/// keeps those three from disagreeing about what row 2 is.
///
/// `Clone` but not `Copy`: one variant owns a `heapless::String` for the Bluetooth name, which
/// is sanitised to drawable ASCII as the row is resolved. That is also why
/// [`crate::view::MenuRowView`] carries the row itself rather than a `&str` taken out of it.
///
/// No `PartialEq`: `RoutineParameter` has none, and it is a serialised, schema-generating type
/// whose derives are a wider decision than a view model. Nothing compares rows -- the GS3
/// compares its `MenuSnapshot` to decide whether to republish, and that is navigation state.
#[derive(Debug, Clone)]
pub enum MenuRow<'a> {
    /// A fixed row.
    Item(&'a MenuItem),
    /// A routine in the routines list.
    Routine {
        /// What running it would run.
        index: RoutineIndex,
        /// Its name, already truncated to a sane length.
        name: &'a str,
        /// Whether the machine can currently satisfy its prerequisites.
        ///
        /// Greyed rather than hidden when it cannot: a routine missing from the machine's
        /// list but present in the browser sends a user hunting, where a greyed row with
        /// "no sensor" beside it says what to fix.
        runnable: bool,
    },
    /// One of the open routine's parameters.
    Parameter {
        /// Whose. Carried so activation can name the editor frame it pushes.
        routine: RoutineIndex,
        /// Position in `routine.parameters()`.
        position: usize,
        /// Its declaration, for the name and the unit.
        param: &'a RoutineParameter,
        /// What is currently dialled in.
        value: f32,
    },
    /// A scale action: tare, or one of the two calibrations.
    ///
    /// Its own variant rather than a plain [`MenuRow::Item`] because it carries liveness,
    /// exactly as [`MenuRow::Routine`] does and for the same reason: `value` and `activate`
    /// see only a row and a [`MenuContext`], and this answer comes from [`MenuData`].
    ///
    /// **All three scale rows need it, not just the calibrations.** `Group::scale_tare`
    /// returns `Ok(())` when there is no controller, and a tare sent to a disconnected
    /// Bluetooth scale is dropped on the far side -- the same silent success that made the
    /// calibration rows need a gate. A screen where `Zero cal` says `sens` and `Tare` sits
    /// there looking live, while both do nothing, is worse than one where neither is gated:
    /// it tells the user the working thing is broken and the broken thing is fine.
    ///
    /// `available: false` never means "not supported" here. A scale that cannot calibrate
    /// has no calibration row at all -- see [`scale_items`].
    ScaleAction {
        /// Its table entry, for the label and for what activating it sends.
        item: &'a MenuItem,
        /// Whether the scale is answering right now.
        available: bool,
    },
    /// One Bluetooth association, as a switch.
    ///
    /// Switching one off keeps the pairing -- that is the whole point of
    /// `SetBluetoothPeripheralEnabled` existing separately from `RemoveBluetoothPeripheral`.
    BluetoothPeripheral {
        /// Which association. The identity, and what the command names.
        id: variegated_controller_types::PeripheralId,
        /// Its user-editable name, already reduced to what these panels can draw.
        ///
        /// Owned rather than borrowed from the association, because it is one of the two
        /// strings on this panel that comes from outside the firmware -- a BLE advertised
        /// name, or something typed into the web UI -- and both panels fail badly on a
        /// character outside 32..=126. See `variegated_machine_menu::push_drawable`.
        name: heapless::String<{ variegated_controller_types::bluetooth::BLUETOOTH_NAME_LEN }>,
        /// Whether it is currently switched on.
        enabled: bool,
    },
    /// One schedule in the schedules list.
    Schedule {
        /// The **storage** index. What activating this names, and what
        /// `MachineCommand::UpdateScheduleItem` takes. Sparse -- see
        /// [`MenuId::ScheduleItem`].
        index: u32,
        /// `HH:MM <action>`, built by `variegated_machine_menu::schedule_label`.
        ///
        /// Owned for [`MenuRow::BluetoothPeripheral`]'s structural reason rather than its
        /// safety one -- there is no externally-chosen text here to sanitise, but [`label`]
        /// returns a borrow and a schedule has no stored name to borrow. A `MenuRow` is built
        /// per lookup and dropped with the frame, so this costs nothing on the `Watch`, which
        /// is why [`ScheduleRow`] itself carries no strings.
        label: heapless::String<{ variegated_machine_menu::SCHEDULE_LABEL_LEN }>,
        /// Whether it currently fires, for the value column.
        enabled: bool,
    },
    /// One of the three rows inside a schedule.
    ///
    /// Carries the schedule as well as the table entry, because two of the three read
    /// something out of it -- and because [`value`] and [`info_value`] see only a row.
    ScheduleField {
        /// Its table entry, for the label and for which of the three this is.
        item: &'a MenuItem,
        /// Which schedule, and what it currently says.
        schedule: &'a ScheduleRow,
    },
    /// The row at the bottom of a parameter screen that runs the routine.
    Run {
        /// Which routine this screen belongs to.
        index: RoutineIndex,
        /// Whether the machine can currently satisfy the open routine's prerequisites.
        ///
        /// Carried here as well as on the list row, because a scale can drop while the user
        /// is already standing on this screen. Without it the row stays live, the press is
        /// refused by the controller, and the menu closes with nothing to show for it.
        runnable: bool,
    },
    /// The one row on a service screen, which starts and stops its operation.
    ///
    /// Takes its subject from the frame, like [`MenuRow::Run`].
    ServiceToggle {
        /// Which operation.
        action: ServiceAction,
    },
}

/// This panel's profile, until each firmware supplies its own.
///
/// The three functions below keep the signatures the GS3's button task and both its renderers
/// already call, so this move edits no call site. They are the GS3's view by construction --
/// which is what they have always been -- and the profile becomes an argument when the Silvia
/// arrives and there is a second answer.
const PANEL: MenuProfile = MenuProfile::GS3;

/// How many rows a menu has, including every piece of chrome.
pub fn row_count(menu: MenuId, data: &MenuData) -> usize {
    crate::rows::rows(menu, data, &PANEL).len()
}

/// The list geometry for a menu, so the button task and the renderers cannot disagree.
pub fn geometry(menu: MenuId, data: &MenuData) -> ListGeometry {
    crate::rows::geometry_for(&crate::rows::rows(menu, data, &PANEL), &PANEL)
}

/// The row at `index`.
///
/// `None` past the end, **except on a parameter screen**, where anything past the last
/// parameter saturates to the run row. That is deliberate and the reason is easy to miss:
/// `ListNav::reconcile` clamps a stale selection, but only on a *move*, so between a routine
/// list being re-fetched and the next press, an activation can read a selection past the end
/// of the new list. Without the saturation that press resolves to nothing and the button is
/// dead; with it, the press runs the routine the user was looking at.
///
/// It is written here rather than inherited from `parameter_row`'s arithmetic, so that it is
/// a decision with a comment rather than a consequence of an inequality.
pub fn row<'a>(menu: MenuId, index: usize, data: &MenuData<'a>) -> Option<MenuRow<'a>> {
    let set = crate::rows::rows(menu, data, &PANEL);
    let index = match menu {
        MenuId::RoutineParameters(_) => index.min(set.len().checked_sub(1)?),
        _ => index,
    };
    crate::rows::resolve(*set.get(index)?, menu, data)
}

/// What a row is drawn as, on the left.
///
/// Borrowed rather than owned: a routine's name lives in the fetched list and a parameter's
/// in the fetched routine, and copying either per frame would allocate on a render loop.
/// `ctx` is here for exactly one row: [`MenuItemKind::BrewTarget`] is named by the mode
/// above it, so its label is not a property of the table. Every label it can return is
/// still `&'static str`, so nothing allocates on a render loop.
/// The returned reference borrows from `row`, not from the data behind it, because one row
/// owns its label: a Bluetooth name is sanitised into the row when it is built. Every caller
/// uses this while the row is still in scope, so the shorter lifetime costs nothing.
pub fn label<'r>(row: &'r MenuRow<'_>, ctx: &MenuContext) -> &'r str {
    match row {
        MenuRow::Item(item) if item.kind == MenuItemKind::BrewTarget => {
            brew_target(&ctx.config).map_or(item.label, |(label, _, _)| label)
        }
        MenuRow::Item(item) => item.label,
        MenuRow::Routine { name, .. } => name,
        MenuRow::Parameter { param, .. } => param.name.as_str(),
        // A device that advertised no name, or whose name was cleared from the web. The row
        // still has a working toggle, so drawing it blank would be a switch with nothing
        // beside it -- worse than a placeholder, because there is no way to tell it from a
        // rendering failure.
        MenuRow::BluetoothPeripheral { name, .. } if name.is_empty() => "(unnamed)",
        MenuRow::BluetoothPeripheral { name, .. } => name,
        MenuRow::ScaleAction { item, .. } => item.label,
        MenuRow::Schedule { label, .. } => label,
        MenuRow::ScheduleField { item, .. } => item.label,
        MenuRow::Run { .. } => "Run routine",
        MenuRow::ServiceToggle { action } => crate::service::label(*action),
    }
}

/// The heading above the rows.
///
/// A routine's own name where there is one, because "Routine" above a parameter list says
/// nothing a user did not just choose.
pub fn title<'a>(menu: MenuId, data: &MenuData<'a>) -> &'a str {
    match menu {
        MenuId::Root => "Menu",
        MenuId::Settings => "Settings",
        MenuId::Routines => "Routines",
        MenuId::RoutineParameters(_) => data.routine.map_or("Routine", |r| r.name()),
        MenuId::EditParameter { position, .. } => data
            .routine
            .and_then(|r| r.parameters().get(position as usize))
            .map_or("Parameter", |p| p.name.as_str()),
        MenuId::EditBrewTemperature => "Brew temp",
        MenuId::EditSteamTemperature => "Steam temp",
        // Named by the mode, like the row it was opened from. `title` has no `MenuContext`,
        // and threading one in for this alone would change three call sites -- the editor is
        // seeded from the row, so if it is open at all the mode had a target when it opened.
        MenuId::EditBrewTarget => "Brew target",
        // The row's own label, unchanged: while this editor is open the panel is drawn at the
        // value being dialled, so the title is one of the things moving. Naming the axis is
        // what says which of the two is moving it.
        MenuId::EditPanelOriginX => "Screen X",
        MenuId::EditPanelOriginY => "Screen Y",
        MenuId::Scale => "Scale",
        MenuId::Water => "Water",
        MenuId::Display => "Display",
        MenuId::WifiInfo => "Wi-Fi Info",
        MenuId::Bluetooth => "Bluetooth",
        MenuId::Schedules => "Schedules",
        // Not the schedule's own label, the way a routine's parameter screen is titled with
        // its name -- a `Routine` owns a `String` this can borrow, and a `ScheduleRow`
        // deliberately owns no strings at all so that sixty-four of them stay cheap on the
        // `Watch`. The schedule was chosen one press ago and its three rows spell out what it
        // is, which is the same trade `EditBrewTarget` makes above.
        MenuId::ScheduleItem(_) => "Schedule",
        MenuId::EditScheduleTime(_) => "Time",
        MenuId::Service => "Service",
        MenuId::ServiceScreen(action) => crate::service::label(action),
        MenuId::ButtonTest => "Button test",
    }
}

/// What a menu with no rows says instead of nothing.
///
/// Both data-driven lists can legitimately be empty, and [`MenuId::Bluetooth`] is empty on
/// every machine that has not paired anything -- which is all of them, out of the box. A
/// screen drawn blank in that state is indistinguishable from a crashed renderer.
///
/// Twelve characters, like any other label: this goes through the same `{:<12.12}` split.
pub fn empty_label(menu: MenuId) -> &'static str {
    match menu {
        MenuId::Bluetooth => "None paired",
        MenuId::Routines => "No routines",
        MenuId::Schedules => "No schedules",
        // Covers both "the list has not arrived" and "deleted from the web while this screen
        // was open", which are indistinguishable from here and want the same answer: better
        // than three rows drawn from a schedule that is no longer there.
        MenuId::ScheduleItem(_) => "No schedule",
        // Both reached only directly, on a machine without the tank or the actuator: the row
        // that opens each is hidden there.
        MenuId::Water => "No tank",
        MenuId::ServiceScreen(_) => "Not fitted",
        // Every other menu has fixed rows and cannot be empty. Reached only if one grows a
        // data-driven list without coming here, so it says nothing rather than guessing.
        _ => "",
    }
}

/// The unit an editor frame's value carries, for the renderers to draw beside it.
pub fn editor_unit(menu: MenuId, data: &MenuData) -> Option<ParameterUnit> {
    match menu {
        MenuId::EditBrewTemperature | MenuId::EditSteamTemperature => {
            Some(ParameterUnit::Celsius)
        }
        // Whatever the mode names right now. In `MenuData` rather than derived here because
        // this function has no `MenuContext`, and both sides build that struct from the same
        // config projection, so they cannot disagree about it.
        MenuId::EditBrewTarget => data.brew_target_unit,
        MenuId::EditParameter { position, .. } => data
            .routine
            .and_then(|r| r.parameters().get(position as usize))
            .and_then(|p| p.unit),
        // Listed rather than left to the wildcard, so that the absence reads as a decision:
        // these are pixels, and `ParameterUnit` is append-only and shared with every stored
        // routine. A display's own measure has no business in it.
        MenuId::EditPanelOriginX | MenuId::EditPanelOriginY => None,
        _ => None,
    }
}

/// The subset of `Configuration` the menu reads.
///
/// Split out of [`MenuContext`] once more than one field came from here, so that the two
/// sources stay distinguishable: everything in `MenuContext` proper is read from a `Status`
/// that arrives ten times a second, and everything here from a `Configuration` republished
/// every ten seconds whether or not it changed.
///
/// **`Copy`, and every field a scalar.** The Bluetooth associations are the one part of
/// `Configuration` the menu needs that is not, and they live in [`MenuData`] instead --
/// they are a list of rows, which is what that struct is for.
///
/// **Every field is an `Option`, and `Default` is "nothing known yet".** The first
/// `Configuration` can be up to ten seconds after boot, and the menu is reachable before it
/// arrives -- so every row backed by this has to be able to say it does not know, the way
/// `Brew temp` already does with `n/a`.
///
/// The alternative was tried and is worse: a `brew_mode` defaulting to
/// `GroupBrewControlMode::Off` makes the row *claim* the group is off. That is not a missing
/// value, it is a wrong one, and on a machine that was mid-shot it would be a wrong one
/// about what the pump is doing.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct MenuConfig {
    /// The brew boiler's configured ceiling. `None` until the first `Configuration`.
    ///
    /// Read from the machine rather than written down here: a setpoint above the interlock
    /// can only produce an element that runs to the limit and shuts off, so a ceiling this
    /// file invented would be a control problem wearing a display problem's clothes.
    pub brew_max: Option<TemperatureType>,
    /// The steam boiler's configured ceiling. `None` until the first `Configuration`.
    pub steam_max: Option<TemperatureType>,
    /// The group's brew control mode and its targets. `None` until the first
    /// `Configuration`.
    ///
    /// The pair rather than the mode alone, because the mode is what says which of the
    /// targets is live -- see `variegated_machine_menu::brew_target` -- and separating them
    /// would allow a state where one is known and the other is not. `GroupBrewControlState`
    /// is `Copy`, so carrying it whole costs nothing.
    pub brew: Option<variegated_controller_types::GroupBrewControlState>,
    /// What the group does to its scale when a brew starts. `None` until the first
    /// `Configuration`, which greys the two rows rather than showing an invented `OFF`.
    pub brew_actions: Option<variegated_controller_types::BrewActions>,
    /// Whether an empty tank refuses to start anything. `None` until the first
    /// `Configuration`.
    ///
    /// `Option` for `brew_actions`' reason and not merely for symmetry: "off" is a claim about
    /// a safety interlock, and showing it before the machine has said so would be a wrong value
    /// rather than a missing one.
    pub empty_tank_guard: Option<bool>,
    /// Whether a routine already running may finish once the tank reads empty. `None` until the
    /// first `Configuration`.
    pub finish_run_on_empty: Option<bool>,
}

impl MenuConfig {
    /// Read the projection out of a published `Configuration`.
    ///
    /// One implementation, because the button task and the display task both need it and a
    /// second would be a second thing to get wrong. Boiler 0 is the brew boiler and 1 the
    /// steam boiler, matching `SetBoilerControlTargetValues`.
    pub fn from_configuration(configuration: &variegated_controller_types::Configuration) -> Self {
        Self {
            brew_max: configuration
                .boiler_configurations
                .get(&BREW_BOILER)
                .and_then(|b| b.max_temperature),
            steam_max: configuration
                .boiler_configurations
                .get(&STEAM_BOILER)
                .and_then(|b| b.max_temperature),
            // The published `Configuration` folds the controller's *ephemeral* brew control
            // state into this field, so it is the live mode rather than the stored default.
            // That is also why editing it does not survive a reboot -- see `activate`.
            brew: configuration
                .group_configurations
                .get(&GROUP)
                .map(|g| g.brew_control_state),
            // Persistent, unlike `brew` above: this one is stored and the controller saves it
            // on every change, so what the rows show is what the next shot will do.
            brew_actions: configuration
                .group_configurations
                .get(&GROUP)
                .map(|g| g.brew_actions),
            // Machine-wide rather than per-group, and not an `Option` on `Configuration` -- so
            // these are `Some` the moment any configuration has arrived, which is exactly what
            // the `None` above means for a row that has not heard from the machine yet.
            empty_tank_guard: Some(configuration.machine_config.prevent_start_on_empty_tank),
            finish_run_on_empty: Some(configuration.machine_config.allow_continue_on_empty_tank),
        }
    }
}

/// The subset of `Status` and `Configuration` the menu reads.
///
/// A projection rather than borrowing either, because the button task deliberately keeps
/// derived values rather than copies -- a `Status` is far too large to clone onto that task
/// for one enum, and a `Configuration` for one float.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct MenuContext {
    /// Where Improv provisioning currently is.
    pub improv: ImprovState,
    /// Whether a provisioning command has been sent and `improv` has not caught up yet.
    ///
    /// Not derivable from `Status`: it says a *request* is outstanding, and only the task
    /// that sent it knows that. See `WIFI_REQUEST_TIMEOUT_MS`.
    pub wifi_pending: bool,
    /// Whether the machine is on.
    ///
    /// The menu is reachable while it is not, deliberately -- provisioning a machine should
    /// not require heating it -- but the controller refuses `RunRoutine` outright unless the
    /// mode is `On`. See `activate`.
    pub mode: MachineMode,
    /// The brew boiler's current setpoint, for the value column and to seed its editor.
    ///
    /// `None` until the first `Status` arrives.
    pub brew_target: Option<TemperatureType>,
    /// The steam boiler's current setpoint. `None` until the first `Status` arrives.
    pub steam_target: Option<TemperatureType>,
    /// What the radio reports, or `None` when nothing recent has arrived.
    ///
    /// **Gated on age, not merely on presence.** `comms_status` is a latch: the controller
    /// republishes the last one it received forever, with the timestamp extrapolated, so an
    /// ungated read shows a network that went away minutes ago as though it were live. The
    /// only thing in `Status` that can say otherwise is `comms_status_age`.
    pub wifi: Option<WifiInfo>,
    /// Everything the menu reads out of `Configuration`.
    pub config: MenuConfig,
    /// Where the panel's content sits inside the bezel's aperture.
    ///
    /// **Not on [`MenuConfig`], and not an `Option`.** It comes from a settings key of its
    /// own rather than from `Configuration`, so `MenuConfig::from_configuration` could not
    /// produce it -- a field that constructor left unset would be a trap. And unlike a boiler
    /// ceiling there is always a defensible value: the shipped default, before flash has been
    /// read at all. A row that read `n/a` for a setting that always exists would be lying.
    pub panel_origin: PanelOrigin,
    /// How far [`Self::panel_origin`] may travel: the panel's size minus its window's.
    ///
    /// Supplied by the firmware rather than read from the crate that owns the geometry,
    /// which is `variegated-gs3-panel` -- a TFT-only crate the Silvia has no business
    /// linking, and one this crate must not depend on for two numbers. It is the same
    /// boundary the four capability answers cross: the firmware asks the crate that knows,
    /// and hands the answer over. The menu still cannot offer a trim the drawing would have
    /// to clamp back, because the number is still that crate's.
    ///
    /// Zero on a machine with no such panel, which makes both editors a single value they
    /// cannot move off -- the rows are gated off that machine anyway.
    pub panel_origin_max: PanelOrigin,
    /// Which optional data points the routine screen may draw.
    ///
    /// Here for [`Self::panel_origin`]'s reasons, all three of them: its own settings key, so
    /// `MenuConfig::from_configuration` cannot build it; always a defensible value, so no row
    /// ever reads `n/a`; and nothing about the machine, so it has no business on
    /// `Configuration`.
    pub data_points: PanelDataPoints,
    /// The service operation the controller is running, as it last published.
    ///
    /// Not from `Status`: the controller publishes it on a watch of its own, so the service
    /// screen shows what is actually running -- a fill that ended itself, or one the tank
    /// interlock stopped -- rather than what was last pressed.
    pub service_action: Option<ServiceAction>,
    /// The supply tank's level, for the service screens. `None` without a tank or a reading.
    pub tank_level: Option<WaterLevelType>,
    /// The service boiler's level, for the service screens. `None` without a reading.
    pub service_boiler_level: Option<WaterLevelType>,
}

/// What the Wi-Fi info screen reports, once staleness has been ruled out.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WifiInfo {
    /// Whether the station is associated.
    pub connected: bool,
    /// Signal strength in dBm, or `None` when the link is down.
    pub rssi: Option<i8>,
    /// The DHCP address, or `None` before the lease is granted.
    pub ip: Option<[u8; 4]>,
}

impl MenuContext {
    /// Read the projection out of a status, plus the things a status does not carry.
    pub fn from_status(
        status: &Status,
        wifi_pending: bool,
        config: MenuConfig,
        panel_origin: PanelOrigin,
        panel_origin_max: PanelOrigin,
        data_points: PanelDataPoints,
        service_action: Option<ServiceAction>,
    ) -> Self {
        // Absent *or* stale reads as "nothing to report" -- see the note on `wifi`. A
        // `comms_status` with no age has never been received at all.
        let fresh = status
            .comms_status_age
            .is_some_and(|age| age < variegated_controller_types::COMMS_STATUS_STALE_AFTER);

        Self {
            improv: status.comms_status.as_ref().map(|c| c.improv).unwrap_or_default(),
            wifi_pending,
            mode: status.mode,
            brew_target: status
                .get_boiler_status(BREW_BOILER)
                .map(|b| b.control_state.values.target_temperature),
            steam_target: status
                .get_boiler_status(STEAM_BOILER)
                .map(|b| b.control_state.values.target_temperature),
            wifi: status.comms_status.as_ref().filter(|_| fresh).map(|c| WifiInfo {
                connected: c.wifi_connected,
                rssi: c.wifi_rssi,
                ip: c.wifi_ip,
            }),
            config,
            panel_origin,
            panel_origin_max,
            data_points,
            service_action,
            tank_level: status.tank_statuses.values().next().and_then(|tank| tank.water_level),
            service_boiler_level: status
                .get_boiler_status(STEAM_BOILER)
                .and_then(|boiler| boiler.water_level),
        }
    }

    /// The SSID to display, borrowed from the status rather than copied into the projection.
    ///
    /// A `heapless::String<32>` in [`MenuContext`] would cost it `Copy`, which it is worth
    /// keeping; and this is read by one row on one screen. Same freshness gate as [`Self::wifi`].
    pub fn wifi_ssid(status: &Status) -> &str {
        let fresh = status
            .comms_status_age
            .is_some_and(|age| age < variegated_controller_types::COMMS_STATUS_STALE_AFTER);
        status
            .comms_status
            .as_ref()
            .filter(|_| fresh)
            .map_or("", |c| c.wifi_ssid.as_str())
    }

    /// Whether the brew setpoint can be edited: both ends of its range have to be known.
    fn brew_editable(&self) -> Option<(TemperatureType, TemperatureType)> {
        Some((self.brew_target?, self.config.brew_max?))
    }

    /// The same, for the steam setpoint.
    fn steam_editable(&self) -> Option<(TemperatureType, TemperatureType)> {
        Some((self.steam_target?, self.config.steam_max?))
    }
}

/// Boiler 0. Named because `SetBoilerControlTargetValues(0, ..)` reads as a magic number.
const BREW_BOILER: BoilerIndex = 0;

/// Boiler 1, the steam boiler. Same reason as [`BREW_BOILER`].
const STEAM_BOILER: BoilerIndex = 1;

/// Group 0. This machine has one.
const GROUP: variegated_controller_types::GroupIndex = 0;

/// The right-hand column of a row.
///
/// Not pre-rendered text, because the two panels cannot share one rendering: every font on
/// the TFT is a u8g2 `_tr` and has no degree sign, and the character LCD has four columns for
/// a value and no room for a unit at all. Each renderer formats this with the `UnitStyle` it
/// can actually draw.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum MenuValue {
    /// A fixed word.
    Text(&'static str),
    /// A quantity.
    Number {
        /// Its value.
        value: f32,
        /// Its unit, if it has one.
        unit: Option<ParameterUnit>,
    },
}

impl MenuValue {
    /// Render for a panel that can draw a unit.
    pub fn text(&self, style: UnitStyle) -> heapless::String<VALUE_TEXT_LEN> {
        match self {
            MenuValue::Text(s) => {
                let mut out = heapless::String::new();
                let _ = out.push_str(s);
                out
            }
            MenuValue::Number { value, unit } => format_value(*value, *unit, style),
        }
    }
}

/// What a row that cannot be acted on right now reads instead of its value.
///
/// Three characters, so it fits the character LCD's four-column value field.
///
/// `pub(crate)` for the test that asserts a refusal is always announced: that property is a
/// statement about these two exact strings, so it has to compare against them rather than
/// against a copy that could drift.
pub(crate) const UNAVAILABLE: &str = "n/a";

/// What a routine reads when the machine cannot sense something it needs.
///
/// Distinct from [`UNAVAILABLE`] because the fix is different: `n/a` means turn the machine
/// on, this means connect the scale. Four characters, which is the value field's width.
///
/// `pub(crate)` for [`UNAVAILABLE`]'s reason.
pub(crate) const NO_SENSOR: &str = "sens";

/// A switch, as the value column says it. The same two words every toggle in this menu uses.
fn on_off(enabled: bool) -> MenuValue {
    MenuValue::Text(if enabled { "ON" } else { "OFF" })
}

/// Flip one brew action and send the whole set back.
///
/// The whole set, not the one bit, because that is the shape of
/// [`MachineCommand::SetGroupBrewActions`] -- a per-flag command would let a client that knew
/// about two actions clear the third it had never heard of.
///
/// Refused until the current set is known, for `BrewMode`'s reason: a toggle needs a "this"
/// before it can mean "not this", and guessing would write a set the operator never saw. The
/// value column already reads `n/a` in that state, so the refusal was announced before the
/// press.
fn toggle_brew_action(ctx: &MenuContext, action: BrewActions) -> MenuActivation {
    match ctx.config.brew_actions {
        Some(actions) => MenuActivation::Command(MachineCommand::SetGroupBrewActions(
            GROUP,
            actions.with(action, !actions.contains(action)),
        )),
        None => MenuActivation::Refuse,
    }
}

/// The value column, or `None` for a row that has no value.
pub fn value(row: &MenuRow, ctx: &MenuContext) -> Option<MenuValue> {
    match row {
        MenuRow::Item(item) => match item.kind {
            MenuItemKind::WifiProvisioning => Some(MenuValue::Text(if ctx.wifi_pending {
                // The window takes about a second to open or close, and until it does
                // `comms_status.improv` still reports the old state. Showing that reads as
                // "nothing happened" and invites a second press.
                "..."
            } else {
                match ctx.improv {
                    ImprovState::Stopped => "OFF",
                    _ => "ON",
                }
            })),
            // Both read `brew_editable`/`steam_editable` rather than the setpoint alone, so
            // the value column and `activate` agree about whether the row will do anything.
            //
            // They disagreed before, and the window was real: the setpoint comes from
            // `Status` at 10 Hz and the ceiling from `Configuration`, which can be ten
            // seconds behind after boot. In between, the row showed a correct `94.0` and
            // button 3 did nothing -- exactly the dead-button reading `n/a` exists to
            // pre-empt, and the reason this file's contract is that a refusal is always
            // pre-announced.
            MenuItemKind::BrewTemperature => Some(match ctx.brew_editable() {
                Some((value, _)) => {
                    MenuValue::Number { value, unit: Some(ParameterUnit::Celsius) }
                }
                None => MenuValue::Text(UNAVAILABLE),
            }),
            MenuItemKind::SteamTemperature => Some(match ctx.steam_editable() {
                Some((value, _)) => {
                    MenuValue::Number { value, unit: Some(ParameterUnit::Celsius) }
                }
                None => MenuValue::Text(UNAVAILABLE),
            }),
            // Never `n/a`: the origin always has a value, because the shipped default is one.
            // No unit either -- these are pixels, and `ParameterUnit` is append-only and
            // shared with every stored routine, so it is not the place for a display's own
            // measure.
            MenuItemKind::PanelOriginX => Some(MenuValue::Number {
                value: ctx.panel_origin.x as f32,
                unit: None,
            }),
            MenuItemKind::PanelOriginY => Some(MenuValue::Number {
                value: ctx.panel_origin.y as f32,
                unit: None,
            }),
            // `n/a` rather than `Off` before the first `Configuration`: this row says what
            // the pump is doing, and "off" is a claim rather than an absence.
            MenuItemKind::BrewMode => Some(match ctx.config.brew {
                Some(brew) => {
                    MenuValue::Text(variegated_machine_menu::brew_mode_label(brew.mode))
                }
                None => MenuValue::Text(UNAVAILABLE),
            }),
            // Greyed rather than hidden when the mode has no target. Hiding it would make
            // the Settings list change length under the user, and both this task and the
            // renderers resolve a selection index against that length independently.
            MenuItemKind::BrewTarget => Some(match brew_target(&ctx.config) {
                Some((_, unit, value)) => MenuValue::Number { value, unit: Some(unit) },
                None => MenuValue::Text(UNAVAILABLE),
            }),
            // Info rows carry their real value through `info_value` -- nothing here can
            // render a 15-character address in a four-column field. All this decides is the
            // no-recent-report case, where `ctx.wifi` is `None` and the row reads `n/a`.
            MenuItemKind::WifiSsid | MenuItemKind::WifiRssi | MenuItemKind::WifiIp => {
                ctx.wifi.is_none().then_some(MenuValue::Text(UNAVAILABLE))
            }
            // Never `n/a`: like the origin rows above, these always have a value, because the
            // shipped default is one. `ON` means the routine screen may draw that quantity on
            // its own rank -- it is drawn regardless while the pump is targeting or capping
            // it, which is a state of the machine rather than a preference.
            MenuItemKind::ShowWeight => Some(on_off(ctx.data_points.weight)),
            MenuItemKind::ShowPressure => Some(on_off(ctx.data_points.pressure)),
            MenuItemKind::ShowFlow => Some(on_off(ctx.data_points.flow)),
            MenuItemKind::ShowConductivity => Some(on_off(ctx.data_points.conductivity)),
            MenuItemKind::ShowOutputTemperature => {
                Some(on_off(ctx.data_points.output_temperature))
            }
            // `n/a` rather than `OFF` before the first `Configuration`, matching `BrewMode` and
            // for a sharper version of its reason: these say what a safety interlock will do,
            // and "off" is a claim about the machine rather than an absence of one. `activate`
            // refuses in the same window, so the row never looks pressable while it is not.
            //
            // Unlike the `Show*` rows above they are not always known: those come from a panel
            // settings key that always has a value, these from a machine that may not have
            // spoken yet.
            MenuItemKind::EmptyTankGuard => Some(match ctx.config.empty_tank_guard {
                Some(enabled) => on_off(enabled),
                None => MenuValue::Text(UNAVAILABLE),
            }),
            MenuItemKind::FinishRunOnEmpty => Some(match ctx.config.finish_run_on_empty {
                Some(enabled) => on_off(enabled),
                None => MenuValue::Text(UNAVAILABLE),
            }),
            // The three schedule field kinds are reached only as `MenuRow::ScheduleField`,
            // below, which is what carries the schedule their values come from. A bare
            // `MenuRow::Item` with one of these kinds is a row this file did not build.
            // The three brew-action toggles are reached only as `MenuRow::ScaleAction`, which
            // is what carries whether the fitted scale can do the thing. A bare
            // `MenuRow::Item` with one of these kinds is a row this file did not build.
            MenuItemKind::AutoTare
            | MenuItemKind::AutoTimer
            | MenuItemKind::AutoDose
            | MenuItemKind::OpenSettings
            | MenuItemKind::OpenRoutines
            | MenuItemKind::OpenDisplay
            | MenuItemKind::OpenScale
            | MenuItemKind::OpenWater
            | MenuItemKind::OpenWifiInfo
            | MenuItemKind::OpenBluetooth
            | MenuItemKind::OpenSchedules
            | MenuItemKind::Standby
            | MenuItemKind::ScaleTare
            | MenuItemKind::ScaleZeroCalibrate
            | MenuItemKind::ScaleCalibrate100g
            | MenuItemKind::ScheduleTime
            | MenuItemKind::ScheduleRecurrence
            | MenuItemKind::ScheduleEnabled
            | MenuItemKind::OpenService
            | MenuItemKind::OpenButtonTest
            | MenuItemKind::Exit => None,
            // `n/a` unless the machine is Off, because opening the screen is refused then --
            // `StartFreeBrew`'s rule, inverted.
            MenuItemKind::OpenServiceScreen(_) => {
                (ctx.mode != MachineMode::Off).then_some(MenuValue::Text(UNAVAILABLE))
            }
            // Nothing to show on a machine that is on -- it is a door, not a setting, and the
            // screen behind it shows the target it dials. On a machine that is *off* it says
            // so, because activating it there is refused: a row that looks pressable and does
            // nothing is the worst thing a panel can offer, and the `Run` row two menus away
            // answers the same question the same way.
            MenuItemKind::StartFreeBrew => {
                (ctx.mode != MachineMode::On).then_some(MenuValue::Text(UNAVAILABLE))
            }
        },
        MenuRow::Parameter { param, value, .. } => {
            Some(MenuValue::Number { value: *value, unit: param.unit })
        }
        MenuRow::BluetoothPeripheral { enabled, .. } => {
            Some(MenuValue::Text(if *enabled { "ON" } else { "OFF" }))
        }
        // The list row's value is the switch, so a user can see at a glance which schedules
        // are live without opening each one. The time is already in the label.
        MenuRow::Schedule { enabled, .. } => {
            Some(MenuValue::Text(if *enabled { "ON" } else { "OFF" }))
        }
        MenuRow::ScheduleField { item, schedule } => match item.kind {
            MenuItemKind::ScheduleEnabled => {
                Some(MenuValue::Text(if schedule.enabled { "ON" } else { "OFF" }))
            }
            // `07:30` is five characters and a recurrence up to thirty-two, against a
            // four-column value field. Both take `info_value` instead, for the reason the
            // Wi-Fi rows do.
            _ => None,
        },
        // Only ever "switched off" -- an unsupporting scale has no calibration row at all.
        // The Scale submenu holds two kinds of row and they read differently. A *setting*
        // shows the state it is in; an *action* has no state and shows only why it cannot be
        // pressed.
        MenuRow::ScaleAction { item, available } => match item.kind {
            MenuItemKind::AutoTare
            | MenuItemKind::AutoTimer
            | MenuItemKind::AutoDose => Some(match (available, ctx.config.brew_actions) {
                // The fitted scale cannot do it -- `n/a`, not `sens`: the fix is a different
                // scale, not switching this one on.
                (false, _) => MenuValue::Text(UNAVAILABLE),
                // `n/a` until the first `Configuration`, matching `BrewMode`: this row says
                // what the machine will do at the start of the next shot, and "off" is a
                // claim rather than an absence.
                (true, None) => MenuValue::Text(UNAVAILABLE),
                (true, Some(actions)) => on_off(match item.kind {
                    MenuItemKind::AutoTimer => actions.reset_and_start_timer(),
                    MenuItemKind::AutoDose => actions.sync_dose(),
                    _ => actions.tare(),
                }),
            }),
            _ if !available => Some(MenuValue::Text(NO_SENSOR)),
            _ => None,
        },
        // Say why the row will not do anything before it is pressed, rather than closing the
        // menu and leaving the machine cold. See `activate`.
        MenuRow::Run { .. } if ctx.mode != MachineMode::On => Some(MenuValue::Text(UNAVAILABLE)),
        // Same rule, different reason: the machine cannot sense something this routine needs.
        // On the list row so a user reading the list knows which routines are available
        // without opening each one, and on the Run row so a sensor that drops while they are
        // already on the parameter screen shows up there too.
        MenuRow::Routine { runnable: false, .. } | MenuRow::Run { runnable: false, .. } => {
            Some(MenuValue::Text(NO_SENSOR))
        }
        MenuRow::Run { .. } | MenuRow::Routine { .. } => None,
        // The machine can be switched on while this screen is open, and the controller stops
        // the operation when it is; `n/a` then says why the toggle stopped doing anything.
        MenuRow::ServiceToggle { .. } if ctx.mode != MachineMode::Off => {
            Some(MenuValue::Text(UNAVAILABLE))
        }
        MenuRow::ServiceToggle { action } => Some(on_off(ctx.service_action == Some(*action))),
    }
}

/// How wide an info row's value can be.
///
/// An IPv4 address in dotted quad is fifteen characters and an SSID is up to
/// [`WIFI_SSID_LEN`](variegated_controller_types::wifi::WIFI_SSID_LEN). Sized for the
/// larger; the character LCD truncates to its own sixteen columns, and the TFT draws what
/// fits beside the label.
pub const INFO_TEXT_LEN: usize = 32;

/// An info row's value, or `None` when nothing recent has been reported.
///
/// Separate from [`value`] because these do not fit a value column: an address is fifteen
/// characters against four. The character LCD gives info rows both of its rows and the TFT
/// draws them right-aligned like any other value, so each renderer decides what to do with
/// the width -- which is the same split [`MenuValue`] exists for.
///
/// `None` means the radio has said nothing recently, and the row falls back to `n/a`
/// through [`value`].
///
/// `ssid` is passed in rather than read from [`MenuContext`], which does not carry it: a
/// `heapless::String<32>` there would cost that struct its `Copy`, for one row on one
/// screen. Both renderers hold the `Status` and get it from [`MenuContext::wifi_ssid`].
pub fn info_value(
    row: &MenuRow,
    ctx: &MenuContext,
    ssid: &str,
) -> Option<heapless::String<INFO_TEXT_LEN>> {
    use core::fmt::Write;

    // A schedule's time and recurrence take this path for the Wi-Fi rows' reason: `07:30` is
    // five characters and a recurrence up to thirty-two, against a four-column value field.
    // In a list row they would not truncate, they would be cut to `07:3` and `Week`.
    if let MenuRow::ScheduleField { item, schedule } = row {
        let mut out = heapless::String::new();
        match item.kind {
            MenuItemKind::ScheduleTime => {
                let _ = write!(out, "{:02}:{:02}", schedule.hour, schedule.minute);
            }
            MenuItemKind::ScheduleRecurrence => {
                let _ = out.push_str(
                    variegated_machine_menu::schedule_recurrence(schedule).as_str(),
                );
            }
            // `Enabled` is `ON`/`OFF`, which fits a value column. See `value`.
            _ => return None,
        }
        return Some(out);
    }

    let MenuRow::Item(item) = row else { return None };
    if !item.kind.is_info() {
        return None;
    }

    let wifi = ctx.wifi?;
    let mut out = heapless::String::new();

    match item.kind {
        MenuItemKind::WifiSsid => {
            // The station reports the network it was configured with, and the comms
            // processor blanks it while the link is down -- so an empty string here is
            // "not on a network", not "no name". Say which, rather than drawing nothing.
            if wifi.connected && !ssid.is_empty() {
                // Through `drawable`, because this is one of exactly two strings on these
                // panels chosen by someone outside this firmware. A non-ASCII SSID is
                // ordinary, and undrawn it would render as an empty row -- which on this
                // screen reads as "not connected", the opposite of the truth.
                for c in variegated_machine_menu::drawable(ssid).chars() {
                    let _ = out.push(c);
                }
            } else {
                let _ = out.push_str("not connected");
            }
        }
        MenuItemKind::WifiRssi => match wifi.rssi {
            Some(rssi) => {
                let _ = write!(out, "{} dBm", rssi);
            }
            None => {
                let _ = out.push_str("--");
            }
        },
        MenuItemKind::WifiIp => match wifi.ip {
            Some([a, b, c, d]) => {
                let _ = write!(out, "{}.{}.{}.{}", a, b, c, d);
            }
            // Before DHCP completes. Not `0.0.0.0`, which is a real-looking address that
            // means "this host on this network" and never an interface's own.
            None => {
                let _ = out.push_str("--");
            }
        },
        _ => return None,
    }

    Some(out)
}

/// What activating a row asks the caller to do.
pub enum MenuActivation {
    /// Send this command. The menu stays where it is and its value column updates from the
    /// next `Status` -- which is the whole reason the `Watch` carries navigation rather than
    /// a rendered view.
    Command(MachineCommand),
    /// Open a submenu.
    Enter(MenuId),
    /// Open an editor frame, seeded with this value.
    ///
    /// The frame is named here rather than inferred by the caller, because the row is what
    /// knows which quantity it edits -- and for a parameter, which routine's.
    Edit {
        /// The editor frame to push.
        menu: MenuId,
        /// What it starts at, already clamped into range.
        value: Adjustable,
    },
    /// Close the menu, then send this command. In that order, for the reason
    /// [`Self::RunRoutine`] gives.
    ///
    /// For a row that changes what the *panel* should be showing. `Standby` is the one so
    /// far: the menu draws over every other display mode, so leaving it up would put the
    /// user on a Settings list belonging to a machine that had just shut its boilers down,
    /// with no sign anything had happened. Every other state transition on this panel --
    /// the `{5,3}` power chord, running a routine -- also leaves the menu behind.
    CommandAndClose(MachineCommand),
    /// Open the time editor, seeded from the stored trigger.
    ///
    /// Separate from [`Self::Edit`] because a time is not an `Adjustable`: it wraps where a
    /// clamped number saturates, it has two fields, and button 3 switches between them where
    /// on a number it confirms.
    EditTime {
        /// The editor frame to push.
        menu: MenuId,
        /// What it starts at.
        value: TimeEdit,
    },
    /// Rewrite one stored schedule.
    ///
    /// Names the *change* rather than carrying a `ScheduleItem`, because applying one needs
    /// the stored item and this function has only a row. The button task resolves it against
    /// the store in its async loop -- reading the item there, rather than from a cache, is
    /// what stops a schedule edited from the web a second ago being silently reverted.
    ///
    /// Not a [`Self::Command`], because building the command is the part that has to await.
    UpdateSchedule {
        /// The storage index. Sparse -- see [`MenuId::ScheduleItem`].
        index: u32,
        /// What to change about it.
        change: ScheduleChange,
    },
    /// Flip one of the routine screen's data-point switches.
    ///
    /// Not a [`Self::Command`]: there is no `MachineCommand` behind it and there should not
    /// be. This changes nothing about the machine -- only what the panel spends its four
    /// slots on -- so it is panel-local state with a settings key of its own, and the button
    /// task owns it exactly as it owns [`PanelOrigin`]. Sending it over the UART would put a
    /// display preference on a wire three other consumers have to decode.
    ToggleDataPoint(DataPointSwitch),
    /// Close the menu, then run this routine. In that order, and the order is the point:
    /// see the note on the variant's only caller.
    RunRoutine(RoutineIndex),
    /// Close the menu and hand the panel to a screen the menu does not own.
    ///
    /// The menu is a full-screen takeover on both machines, so the screen it hands to is not a
    /// deeper level -- it is what the panel shows instead. Which is also why this is not an
    /// [`Self::Enter`]: there is nothing to come back to with Back, and the screen leaves by
    /// its own rules.
    OpenExternal(ExternalScreen),
    /// Leave this menu.
    Pop,
    /// Refused. The menu stays exactly where it is.
    Refuse,
}

/// A screen the menu can reach but does not run.
///
/// Each firmware owns these: they are live machine control rather than navigation, and what
/// they draw has nothing to do with rows. The menu's part is knowing they exist and how to
/// get to one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ExternalScreen {
    /// The pump under the knob, with a target dialled on the panel. `FreeBrewState` is the
    /// model behind it and is already shared between both machines.
    FreeBrew,
}

/// Which of the five data-point switches a row flips.
///
/// A field selector rather than the panel crate's `DataPoint`: what is being named here is a
/// field of the stored [`PanelDataPoints`], and only five of the panel's data points have
/// one. Naming the stored field means [`apply`](DataPointSwitch::apply) is total, where a
/// `DataPoint` would need an arm for a dozen points that have no switch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DataPointSwitch {
    /// Weight in the cup.
    Weight,
    /// Pressure at the group.
    Pressure,
    /// Flow through the group.
    Flow,
    /// Conductivity leaving the group.
    Conductivity,
    /// Temperature leaving the group.
    OutputTemperature,
}

impl DataPointSwitch {
    /// Flip this switch in a stored setting.
    ///
    /// Here rather than at the call site so the button task cannot flip a different field
    /// from the one the row's value column just read.
    pub fn toggle(self, points: &mut PanelDataPoints) {
        let field = match self {
            DataPointSwitch::Weight => &mut points.weight,
            DataPointSwitch::Pressure => &mut points.pressure,
            DataPointSwitch::Flow => &mut points.flow,
            DataPointSwitch::Conductivity => &mut points.conductivity,
            DataPointSwitch::OutputTemperature => &mut points.output_temperature,
        };
        *field = !*field;
    }
}

/// Five minutes -- unchanged from the button-6 hold this replaces. Long enough to fetch a
/// phone and type a password, short enough that a window opened by accident closes itself
/// long before anyone would notice it was open.
const PROVISIONING_WINDOW_MS: u32 = 300_000;

/// The unit the brew target row is currently editing, for [`MenuData::brew_target_unit`].
pub fn brew_target_unit(config: &MenuConfig) -> Option<ParameterUnit> {
    brew_target(config).map(|(_, unit, _)| unit)
}

/// Decide what activating a row does.
///
/// Returns a [`MenuActivation`] rather than sending anything, so the whole of this decision
/// is a pure function of the row and the context -- which is what lets it be tested at all,
/// and what lets the same answer drive a button task and a Bluetooth dial without either
/// re-deriving it.
pub fn activate(row: &MenuRow, ctx: &MenuContext) -> MenuActivation {
    match row {
        MenuRow::Item(item) => match item.kind {
            MenuItemKind::OpenSettings => MenuActivation::Enter(MenuId::Settings),
            MenuItemKind::OpenRoutines => MenuActivation::Enter(MenuId::Routines),
            MenuItemKind::OpenDisplay => MenuActivation::Enter(MenuId::Display),
            // Act in place, like a Bluetooth row: there is nothing to confirm and nothing to
            // dial, and the value column beside the row is the feedback.
            MenuItemKind::ShowWeight => {
                MenuActivation::ToggleDataPoint(DataPointSwitch::Weight)
            }
            MenuItemKind::ShowPressure => {
                MenuActivation::ToggleDataPoint(DataPointSwitch::Pressure)
            }
            MenuItemKind::ShowFlow => MenuActivation::ToggleDataPoint(DataPointSwitch::Flow),
            MenuItemKind::ShowConductivity => {
                MenuActivation::ToggleDataPoint(DataPointSwitch::Conductivity)
            }
            MenuItemKind::ShowOutputTemperature => {
                MenuActivation::ToggleDataPoint(DataPointSwitch::OutputTemperature)
            }
            MenuItemKind::WifiProvisioning => MenuActivation::Command(match ctx.improv {
                ImprovState::Stopped => MachineCommand::OpenWifiProvisioningWindow {
                    duration_ms: PROVISIONING_WINDOW_MS,
                },
                _ => MachineCommand::CloseWifiProvisioningWindow,
            }),
            MenuItemKind::BrewTemperature => match ctx.brew_editable() {
                Some((current, max)) => MenuActivation::Edit {
                    menu: MenuId::EditBrewTemperature,
                    value: boiler_temperature_adjustable(current, max),
                },
                // Neither end of the range is guessable, and an editor seeded from a guess
                // would write that guess to flash on confirm.
                None => MenuActivation::Refuse,
            },
            MenuItemKind::SteamTemperature => match ctx.steam_editable() {
                Some((current, max)) => MenuActivation::Edit {
                    menu: MenuId::EditSteamTemperature,
                    value: boiler_temperature_adjustable(current, max),
                },
                None => MenuActivation::Refuse,
            },
            // Never refused: the origin always has a value. The bounds still come from the
            // crate that owns the geometry -- the travel is the panel minus the window --
            // handed over on `MenuContext::panel_origin_max`, so the menu cannot offer a trim
            // the drawing would have to clamp back.
            MenuItemKind::PanelOriginX => MenuActivation::Edit {
                menu: MenuId::EditPanelOriginX,
                value: panel_origin_adjustable(ctx.panel_origin.x, ctx.panel_origin_max.x),
            },
            MenuItemKind::PanelOriginY => MenuActivation::Edit {
                menu: MenuId::EditPanelOriginY,
                value: panel_origin_adjustable(ctx.panel_origin.y, ctx.panel_origin_max.y),
            },
            // Mode only, with no values update: this row changes *which* target the group
            // uses, and carrying a value would also overwrite the one the row below edits.
            //
            // **This does not survive a reboot.** `SetGroupBrewControlTarget` writes the
            // controller's ephemeral state, and the persistent
            // `default_group_brew_control_state` it is restored from at boot has no command
            // at all -- so this row and `Brew temp` two rows above disagree about
            // permanence. Fixing that is one appended `MachineCommand` and an arm.
            // Refused until the current mode is known. "Next" is meaningless without a
            // "this", and guessing would send the group into a mode chosen from nothing.
            MenuItemKind::BrewMode => match ctx.config.brew {
                Some(brew) => MenuActivation::Command(
                    MachineCommand::SetGroupBrewControlTarget(
                        GROUP,
                        variegated_machine_menu::next_brew_mode(brew.mode),
                        None,
                    ),
                ),
                None => MenuActivation::Refuse,
            },
            MenuItemKind::BrewTarget => match brew_target(&ctx.config) {
                Some((_, unit, current)) => MenuActivation::Edit {
                    menu: MenuId::EditBrewTarget,
                    value: unit_adjustable(unit, current),
                },
                // The mode has no editable target. The value column already reads `n/a`.
                None => MenuActivation::Refuse,
            },
            MenuItemKind::Standby => MenuActivation::CommandAndClose(
                MachineCommand::SetMachineMode(MachineMode::PowerSaveStandby),
            ),
            MenuItemKind::OpenScale => MenuActivation::Enter(MenuId::Scale),
            MenuItemKind::OpenWater => MenuActivation::Enter(MenuId::Water),
            // Both refused until the current value is known, for `BrewMode`'s reason: a toggle
            // needs a "this" before it can mean "not this", and guessing would write a setting
            // the operator never saw. The value column already reads `n/a` when that is so.
            MenuItemKind::EmptyTankGuard => match ctx.config.empty_tank_guard {
                Some(enabled) => {
                    MenuActivation::Command(MachineCommand::SetPreventStartOnEmptyTank(!enabled))
                }
                None => MenuActivation::Refuse,
            },
            MenuItemKind::FinishRunOnEmpty => match ctx.config.finish_run_on_empty {
                Some(enabled) => {
                    MenuActivation::Command(MachineCommand::SetAllowContinueOnEmptyTank(!enabled))
                }
                None => MenuActivation::Refuse,
            },
            MenuItemKind::OpenWifiInfo => MenuActivation::Enter(MenuId::WifiInfo),
            MenuItemKind::OpenBluetooth => MenuActivation::Enter(MenuId::Bluetooth),
            MenuItemKind::ScaleTare => {
                MenuActivation::Command(MachineCommand::TareGroupScale(GROUP))
            }
            // Reached only through `MenuRow::ScaleAction`, which carries the gate each of
            // them needs -- liveness for the calibration pair, the fitted scale's timer for
            // `AutoTimer`. A bare `Item` with one of these kinds would be a row this file did
            // not build, so refusing is the safe reading.
            MenuItemKind::ScaleZeroCalibrate
            | MenuItemKind::ScaleCalibrate100g
            | MenuItemKind::AutoTare
            | MenuItemKind::AutoTimer
            | MenuItemKind::AutoDose => {
                MenuActivation::Refuse
            }
            // Nothing to activate. Refused rather than silently ignored so the press is at
            // least logged, and so a row that grows an action later has to say so here.
            MenuItemKind::WifiSsid | MenuItemKind::WifiRssi | MenuItemKind::WifiIp => {
                MenuActivation::Refuse
            }
            MenuItemKind::OpenSchedules => MenuActivation::Enter(MenuId::Schedules),
            // Reached only through `MenuRow::ScheduleField`, which carries the schedule these
            // act on. A bare `Item` with one of these kinds is a row this file did not build,
            // so refusing is the safe reading -- the same rule as the calibration rows above.
            MenuItemKind::ScheduleTime
            | MenuItemKind::ScheduleRecurrence
            | MenuItemKind::ScheduleEnabled => MenuActivation::Refuse,
            // Refused while the machine is off, for the `Run` row's reason: this starts the
            // pump, and closing the menu to reach a screen that cannot do anything is worse
            // than staying put and saying so.
            MenuItemKind::StartFreeBrew if ctx.mode != MachineMode::On => MenuActivation::Refuse,
            MenuItemKind::StartFreeBrew => MenuActivation::OpenExternal(ExternalScreen::FreeBrew),
            MenuItemKind::OpenService => MenuActivation::Enter(MenuId::Service),
            // Refused unless Off, where the controller would refuse the operation anyway:
            // entering a screen whose only control cannot work is `Run`'s dead end.
            MenuItemKind::OpenServiceScreen(_) if ctx.mode != MachineMode::Off => {
                MenuActivation::Refuse
            }
            MenuItemKind::OpenServiceScreen(action) => {
                MenuActivation::Enter(MenuId::ServiceScreen(action))
            }
            MenuItemKind::OpenButtonTest => MenuActivation::Enter(MenuId::ButtonTest),
            MenuItemKind::Exit => MenuActivation::Pop,
        },

        // Switching an association off keeps the pairing -- which is why
        // `SetBluetoothPeripheralEnabled` exists separately from `RemoveBluetoothPeripheral`,
        // and why this row is a toggle rather than a way to forget a scale.
        MenuRow::BluetoothPeripheral { id, enabled, .. } => MenuActivation::Command(
            MachineCommand::SetBluetoothPeripheralEnabled(*id, !*enabled),
        ),

        // The scale is fitted but not answering. Refused here rather than sent and dropped:
        // every `Group::scale_*` wrapper returns `Ok(())` when there is no controller, and a
        // command sent to a disconnected Bluetooth scale is discarded on the far side -- so
        // the press would report nothing and do nothing.
        MenuRow::ScaleAction { available: false, .. } => MenuActivation::Refuse,
        MenuRow::ScaleAction { item, .. } => match item.kind {
            // The settings. Each flips one bit and writes the whole set back.
            MenuItemKind::AutoTare => toggle_brew_action(ctx, BrewActions::TARE),
            MenuItemKind::AutoTimer => {
                toggle_brew_action(ctx, BrewActions::RESET_AND_START_TIMER)
            }
            MenuItemKind::AutoDose => toggle_brew_action(ctx, BrewActions::SYNC_DOSE),

            // The actions.
            MenuItemKind::ScaleZeroCalibrate => {
                MenuActivation::Command(MachineCommand::ZeroCalibrateGroupScale(GROUP))
            }
            // 100 g is the only reference weight the hardware supports -- see
            // `GravityController::get_capabilities`, whose `supported_reference_weights` is
            // `&[100]` and which refuses anything else.
            MenuItemKind::ScaleCalibrate100g => {
                MenuActivation::Command(MachineCommand::CalibrateGroupScale100g(GROUP))
            }
            MenuItemKind::ScaleTare => {
                MenuActivation::Command(MachineCommand::TareGroupScale(GROUP))
            }

            // **Refused, not tared.** This arm used to be `_ => TareGroupScale`, on the
            // reasoning that anything joining `SCALE_ITEMS` would be an action. Two settings
            // rows then joined it and silently tared the scale when pressed. A row this file
            // did not build refuses, the way an unbuilt `ScheduleField` does.
            _ => MenuActivation::Refuse,
        },

        // Selecting a routine **never runs it** -- it always opens the parameter screen, even
        // for a routine with no parameters, where that screen is a single "Run routine" row.
        //
        // The consistency is the safety property, not a keystroke cost. Running a routine
        // starts pumping hot water through the group, and a user has to be able to predict
        // what a press does *before* making it. A rule of "selecting runs it, unless it has
        // parameters, in which case it does not" is one nobody can hold, and the routine most
        // likely to have no parameters is a cleaning cycle.
        // Refused at the list rather than at the Run row inside it, so a user is not walked
        // into a parameter screen for a routine that cannot be started from it.
        MenuRow::Routine { runnable: false, .. } => MenuActivation::Refuse,
        MenuRow::Routine { index, .. } => MenuActivation::Enter(MenuId::RoutineParameters(*index)),

        MenuRow::Parameter { routine, position, param, value } => MenuActivation::Edit {
            menu: MenuId::EditParameter { routine: *routine, position: *position as u8 },
            value: parameter_adjustable(param, *value),
        },

        // Selecting a schedule opens its fields; it never toggles it. Same rule as a routine
        // above: what a press does has to be predictable before it is made, and this list's
        // rows differ from each other only in a time and a word.
        MenuRow::Schedule { index, .. } => MenuActivation::Enter(MenuId::ScheduleItem(*index)),

        MenuRow::ScheduleField { item, schedule } => match item.kind {
            MenuItemKind::ScheduleTime => MenuActivation::EditTime {
                menu: MenuId::EditScheduleTime(schedule.index),
                value: TimeEdit::new(schedule.hour, schedule.minute),
            },
            // Read-only, and the value column already shows it. Refused rather than silently
            // ignored so the press is at least logged, and so that a recurrence editor added
            // later has to say so here.
            MenuItemKind::ScheduleRecurrence => MenuActivation::Refuse,
            // Toggles in place, like a Bluetooth association: no screen for a switch with two
            // positions, both of which are already visible in the value column.
            MenuItemKind::ScheduleEnabled => MenuActivation::UpdateSchedule {
                index: schedule.index,
                change: ScheduleChange::Enabled(!schedule.enabled),
            },
            // Not a kind `SCHEDULE_ITEM_ITEMS` contains.
            _ => MenuActivation::Refuse,
        },

        // The controller refuses `RunRoutine` outright unless the machine is On, and the menu
        // is deliberately reachable while it is not. Sending anyway would close the menu and
        // do nothing, which is exactly the "reads as a broken machine" failure that the value
        // column's `n/a` is there to pre-empt.
        MenuRow::Run { .. } if ctx.mode != MachineMode::On => MenuActivation::Refuse,
        // A prerequisite lost while this screen was open. Refused here rather than left to
        // the controller, which would close the menu and do nothing visible.
        MenuRow::Run { runnable: false, .. } => MenuActivation::Refuse,
        MenuRow::Run { index, .. } => MenuActivation::RunRoutine(*index),

        MenuRow::ServiceToggle { .. } if ctx.mode != MachineMode::Off => MenuActivation::Refuse,
        // The opposite of what the value column shows. Another operation running is "not this
        // one", so the press starts this one and the controller replaces the other.
        MenuRow::ServiceToggle { action } => {
            MenuActivation::Command(MachineCommand::SetServiceAction(
                if ctx.service_action == Some(*action) { None } else { Some(*action) },
            ))
        }
    }
}

/// What confirming an editor frame does.
///
/// A parameter's value never leaves the button task until the routine runs, so this is only
/// ever a command for the brew setpoint. Returning `None` for a parameter rather than taking
/// two functions keeps the two editors' confirm paths one shape.
/// What *holding* the select button on a row does.
///
/// One thing: a routine in the list runs, with no parameter screen in between. Everything
/// else refuses, so the gesture means exactly one thing wherever it is made.
///
/// **Why a hold rather than another row.** Tapping a routine deliberately never runs it --
/// it always opens the parameter screen, even for a routine with no parameters, because a
/// user has to be able to predict what a press does *before* making it and "selecting runs
/// it, unless it has parameters" is a rule nobody can hold. That argument is about the
/// *tap*. A hold is a distinct, deliberate gesture that cannot be made by accident, so it
/// can carry the shortcut without weakening the rule the tap follows.
///
/// **Both gates, and they are the two `activate` applies at the two ends of the same
/// journey.** Prerequisites are checked on the list row and the machine mode on the `Run`
/// row inside it; a hold skips the screen between them, so it has to apply both itself.
///
/// A refusal here is silent, and that is a considered difference from the rule that a
/// refusal is always pre-announced in the value column. That rule exists because a *row*
/// looks pressable. A hold has no visual affordance on this panel to be inconsistent with,
/// and the alternative -- greying every routine while the machine is off -- would be a
/// worse lie, because tapping one still usefully opens its parameter screen. The unrunnable
/// case is announced anyway: those rows already read `sens`.
pub fn activate_hold(row: &MenuRow, ctx: &MenuContext) -> MenuActivation {
    match row {
        // Refused rather than sent for the controller to drop: the same reason the `Run` row
        // refuses instead of closing the menu and leaving the machine cold.
        MenuRow::Routine { .. } if ctx.mode != MachineMode::On => MenuActivation::Refuse,
        MenuRow::Routine { runnable: false, .. } => MenuActivation::Refuse,
        MenuRow::Routine { index, .. } => MenuActivation::RunRoutine(*index),
        // Every other row, including `Run` -- where a tap already does this and a second
        // gesture for it would be one more thing that has to keep agreeing.
        _ => MenuActivation::Refuse,
    }
}

/// What confirming an editor sends, if anything.
///
/// An exhaustive match on [`MenuId`] rather than a catch-all, so adding an editor is a
/// compile error here rather than a screen that dials a number and quietly discards it.
///
/// `None` is a real answer for four of them: a routine parameter stays in `ParameterValues`
/// until the routine runs, the two panel-origin editors are settings keys the host writes,
/// and a schedule's time is resolved against the store before it can be sent.
pub fn confirm_editor(menu: MenuId, value: f32, config: &MenuConfig) -> Option<MachineCommand> {
    match menu {
        // Values only, not `SetBoilerControlTarget`: changing the setpoint must not also
        // switch the boiler's mode. The controller persists this to flash itself, so there is
        // nothing to store on this side.
        MenuId::EditBrewTemperature => Some(MachineCommand::SetBoilerControlTargetValues(
            BREW_BOILER,
            variegated_controller_types::BoilerControlTargetValuesUpdate {
                temperature: Some(value),
                pressure: None,
            },
        )),
        MenuId::EditSteamTemperature => Some(MachineCommand::SetBoilerControlTargetValues(
            STEAM_BOILER,
            variegated_controller_types::BoilerControlTargetValuesUpdate {
                temperature: Some(value),
                pressure: None,
            },
        )),
        // Values only, like the boilers above and for the same reason: the mode belongs to
        // the row above this one. Which field is set follows the mode, so an editor opened
        // on pressure cannot write a flow rate.
        //
        // **Unlike the boilers, this does not reach flash.** See `activate`'s note on
        // `BrewMode`.
        MenuId::EditBrewTarget => {
            let mut update =
                variegated_controller_types::GroupBrewControlTargetValuesUpdate::default();
            // The editor cannot have been opened without a known mode -- `activate` refuses
            // -- but confirming into a guessed one would write a target the user never saw.
            let brew = config.brew?;
            match brew.mode {
                GroupBrewControlMode::Pressure => update.pressure = Some(value),
                GroupBrewControlMode::GroupFlowRate => update.flow_rate = Some(value),
                // `duty_cycle` is a `u8` and the editor works in `f32`. Rounded, not
                // truncated: the step is 1.0 from a whole number, so truncation would turn
                // a 99.999999 into 99 and make the row appear to skip a value.
                GroupBrewControlMode::FixedDutyCycle => {
                    update.duty_cycle =
                        Some(variegated_machine_menu::duty_cycle_from_editor(value))
                }
                // The mode changed while the editor was open. Writing a value into whatever
                // field the new mode uses would set a quantity the user never looked at.
                _ => return None,
            }
            Some(MachineCommand::SetGroupBrewControlTargetValues(GROUP, update))
        }
        // A routine parameter's value never leaves the button task until the routine runs.
        MenuId::EditParameter { .. } => None,
        // **Committed by the button task, not here.** The panel's trim is one machine's
        // physical alignment: it has a settings key of its own, no `MachineCommand`, and no
        // reason to reach the controller at all. `handle_editor_command` writes it and
        // republishes, the way it already writes a routine parameter into `values`.
        MenuId::EditPanelOriginX | MenuId::EditPanelOriginY => None,
        // **Committed by `handle_time_editor_command`, not here.** This function's input is an
        // `f32` and a time is two `u8`s, so it could not be reached without a wider parameter
        // anyway -- and widening it would still not be enough. `MenuData::schedules` holds
        // *rows*, not `ScheduleItem`s, and `UpdateScheduleItem` replaces the item wholesale:
        // building one needs the stored `on_days`, `on_date`, `once` and `commands`, which
        // only the store has. Reading those from the store at commit time rather than from a
        // cache is what stops a schedule edited from the web a second ago being reverted.
        MenuId::EditScheduleTime(_) => None,
        // Not an editor. Listed rather than wildcarded so that a new editor frame is a
        // compile error here -- this was the one non-exhaustive match in the file, and a
        // missing arm is a confirm that silently does nothing.
        MenuId::Root
        | MenuId::Settings
        | MenuId::Routines
        | MenuId::RoutineParameters(_)
        | MenuId::Scale
        | MenuId::Water
        | MenuId::Display
        | MenuId::WifiInfo
        | MenuId::Bluetooth
        | MenuId::Schedules
        | MenuId::ScheduleItem(_)
        | MenuId::Service
        | MenuId::ServiceScreen(_)
        | MenuId::ButtonTest => None,
    }
}

/// An editor for one axis of the panel's trim.
///
/// One pixel per press, and a pixel is the finest the panel can be moved -- so unlike every
/// other editor here the step is not a judgement about how fast a user wants to travel, it is
/// the only step there is. Thirty-eight presses cross the whole range.
///
/// `max` is passed rather than assumed, because the two axes have different travel and the
/// crate that owns the geometry is what knows them -- it reaches here on
/// [`MenuContext::panel_origin_max`].
fn panel_origin_adjustable(current: u8, max: u8) -> Adjustable {
    Adjustable::new(current as f32, 0.0, max as f32, 1.0)
}

/// An editor for a quantity identified by its unit.
///
/// Reuses `parameter_bounds`, which is keyed on [`ParameterUnit`] rather than on any
/// particular setting -- so the brew targets get the same ranges and steps a routine
/// parameter of the same unit would, and there is one table rather than two.
fn unit_adjustable(unit: ParameterUnit, current: f32) -> Adjustable {
    let (min, max, step) = variegated_machine_menu::parameter_bounds(Some(unit));
    Adjustable::new(current, min, max, step)
}

/// A menu stack over this tree, as published and as drawn.
pub type Menu = MenuStack<MenuId, MENU_MAX_DEPTH>;

/// What an open editor frame is editing.
///
/// **An enum rather than a second `Option` field on [`MenuSnapshot`].** Two options admit four
/// states, of which two are nonsense -- both set, and neither set on a screen that *is* an
/// editor -- and every reader would then have to re-derive from the [`MenuId`] which of the
/// two applies. That is three independent derivations (the button task and both renderers) of
/// a fact the payload can simply carry, and this file's whole contract is that the two sides
/// never decide the same thing separately. It also leaves `pop_menu` one field to clear
/// rather than two, and the one that gets missed is always the second.
///
/// `Copy`, because [`MenuSnapshot`] is a `Watch` payload and must stay so.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum EditorState {
    /// A quantity with a range and a step.
    Number(Adjustable),
    /// A schedule's trigger time.
    Time(TimeEdit),
}

impl EditorState {
    /// The `Adjustable`, for the paths that only ever see a number.
    pub const fn number(self) -> Option<Adjustable> {
        match self {
            Self::Number(adjustable) => Some(adjustable),
            Self::Time(_) => None,
        }
    }

    /// The `TimeEdit`, for the paths that only ever see a time.
    pub const fn time(self) -> Option<TimeEdit> {
        match self {
            Self::Time(time) => Some(time),
            Self::Number(_) => None,
        }
    }
}
