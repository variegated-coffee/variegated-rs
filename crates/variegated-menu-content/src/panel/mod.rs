//! The panel host: everything between a machine's `Status` and its input, and the commands,
//! fetches and publications that come out.
//!
//! This was the GS3's `ButtonEventHandler`, and the Silvia's input task repeated part of it.
//! It moved here because it was **synchronous already** -- every store access sat in the
//! firmware's task loop, behind a fetch request or a dirty flag -- and once time became
//! milliseconds and the capability answers moved out of `variegated-controller-lib`, nothing
//! was left tying it to a firmware. So it is tested here, where the firmwares cannot test
//! anything at all.
//!
//! # What stays in a firmware
//!
//! Hardware and I/O: reading the buttons or the encoder, the async loop that answers the
//! host's fetch requests and writes its dirty settings, the channels its commands go out on,
//! and the renderers. The host names what it needs; the firmware does it.
//!
//! # One host, several panels
//!
//! Per-machine differences are values: the [`MenuProfile`] the host is made with, and a
//! [`PanelLayout`] for a machine with a button panel. The GS3 turns every feature on. The
//! Silvia has no layout, no button lights, no notices and no panel settings, and so uses the
//! host for its menu, its lists, its status and its free brew -- the part the two machines
//! share -- and nothing else.

use alloc::vec;
use alloc::vec::Vec;

use variegated_buttons::{ButtonEvent, ButtonSet, HoldTimer};
use variegated_controller_types::bluetooth::BluetoothPeripheralList;
use variegated_controller_types::panel::{PanelDataPoints, PanelOrigin};
use variegated_controller_types::routines::core::Routine;
use variegated_controller_types::{
    Configuration, InputCommand, MachineCommand, MachineDefinition, MachineMode,
    PeripheralStatus, RefusalReason, RoutineIndex, RoutinePrerequisite, ScaleSelector,
    ServiceAction, SingleGroupControllerGroups, Status,
};
use variegated_machine_menu::{
    FreeBrewMeasurements, FreeBrewState, RoutineRows, ScheduleChange, ScheduleRows,
    SteamValveStep,
};

use crate::capabilities::{MachineCapabilities, MenuLists};
use crate::machine::{MenuEffect, MenuIntent, MenuMachine, PanelSetting, Refusal};
use crate::profile::MenuProfile;
use crate::tree::{
    needs_schedules, pending_fetch, ExternalScreen, MenuConfig, MenuContext, MenuData, MenuFetch,
    MenuId,
};
use crate::view::MenuScreen;

pub mod layout;
pub mod lights;
pub mod notice;
pub mod screen;

#[cfg(test)]
mod tests;

pub use layout::{PanelHold, PanelLayout, PanelMeaning};
pub use lights::{ButtonLight, Readiness, BUTTONS, FUNCTION_BUTTONS};
pub use notice::{Notice, WifiRequest, NOTICE_DURATION_MS, WIFI_REQUEST_TIMEOUT_MS};
pub use screen::{intent_for, screen_action, DisplayMode, ScreenAction};

use lights::{Hold, HoldPhase, Power, Scene};

/// How long a fired hold's double flash is kept on the lights. It has to outlive the screen
/// change the hold causes -- the menu opening turns button 5 off -- and a little over the flash
/// itself, which is four 90 ms steps.
const HOLD_CONFIRM_MS: u64 = 600;

/// The group every panel here drives: both machines have one.
fn group() -> variegated_controller_types::GroupIndex {
    SingleGroupControllerGroups::SingleGroup.as_index()
}

/// What a panel publishes for its displays: navigation, and the state a renderer cannot derive.
///
/// `Copy`, and free of clocks and channels, because it is the payload the GS3 sends to two
/// display tasks. Deliberately *not* a rendered view: the value column is computed per frame
/// from live `Status`, which is what lets `OFF` become `ON` a second after activation with no
/// press in between.
///
/// `PartialEq` rather than `Eq` because an in-progress edit is an `f32`; the publish-on-change
/// test is `!=`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PanelSnapshot {
    /// Where the user is, what is half-edited, and what has been dialled in.
    pub state: MenuMachine,
    /// Whether a provisioning command is still unconfirmed. See [`MenuContext::wifi_pending`].
    pub wifi_pending: bool,
    /// A refusal to show, and until when.
    ///
    /// Not menu state, and here anyway because a refused gesture produces no `Status` change --
    /// that is the point, nothing happened -- so the displays have no other way to learn a
    /// button was pressed.
    pub notice: Option<Notice>,
    /// The service operation the controller is running, as it last published.
    pub service_action: Option<ServiceAction>,
    /// Which panel buttons read down, raw, while the button test is showing; empty otherwise,
    /// so ordinary button use does not republish the menu on every edge.
    pub buttons: ButtonSet,
}

/// See the module docs.
pub struct PanelHost {
    profile: MenuProfile,
    layout: Option<PanelLayout>,
    /// How far the trim may travel, from the crate that owns the panel's geometry.
    panel_origin_max: PanelOrigin,

    // ---- the projection of `Status` ------------------------------------------------------
    brewing: bool,
    dispensing: bool,
    routine_executing: bool,
    mode: MachineMode,
    /// Which pump control mode a free brew is driven in, and each mode's target. **Held here
    /// rather than read per press**: `Status` lands at ~10 Hz, so two presses inside one period
    /// would both read the same pre-update value and the second would be swallowed. Re-seeded
    /// from the controller on the edge into brewing, so it cannot drift across shots.
    free_brew: FreeBrewState,
    /// What the group is measuring, for the setpoint sync half of bumpless transfer.
    free_brew_measurements: FreeBrewMeasurements,
    /// Where the steam valve's one-button cycle is, read back from the wand.
    steam_valve: SteamValveStep,
    /// The last dose seen in the pending annotations, so seeding is **edge-triggered**: a
    /// `Status` carries the same dose ten times a second, and re-seeding on presence would
    /// overwrite a hand-dialled value ten times a second.
    pending_dose: Option<f32>,
    /// Which peripherals are answering. The whole map, because a prerequisite names a
    /// capability and only the map can say which peripheral has it; sixteen small entries.
    peripheral_status: PeripheralStatus,
    readiness: Readiness,
    /// What this machine declares. `None` until the firmware latches it -- see
    /// [`Self::wants_definition`]. It never changes after boot.
    machine_definition: Option<&'static MachineDefinition>,

    // ---- the menu ------------------------------------------------------------------------
    /// Where the user is, and what is half-edited. Owned here because this is where input
    /// lands; a selection on the far side of a channel would move a frame after the press.
    menu: MenuMachine,
    /// The projection of `Status` the menu reads.
    menu_context: MenuContext,
    /// What the menu reads out of `Configuration`.
    menu_config: MenuConfig,
    bluetooth: Option<BluetoothPeripheralList>,
    wifi_request: Option<WifiRequest>,
    /// The routine list, fetched when its menu opens and dropped when the menu closes.
    /// `Option`, not an empty list standing in for "not yet": an empty list is an answer.
    routines: Option<RoutineRows>,
    /// The routine a parameter screen is open on. Doubly optional: the outer says the fetch
    /// happened, so a routine deleted while its screen was open is not fetched again forever.
    routine: Option<(RoutineIndex, Option<Routine>)>,
    /// The schedule list, fetched for the schedule screens. **The host is its sole builder**,
    /// and a GS3 publishes it to both displays rather than letting each fetch a sparse-indexed
    /// list of its own.
    schedules: Option<ScheduleRows>,
    /// A schedule rewrite asked for and not yet resolved: building the command needs the stored
    /// item, which is behind an async lock the firmware's loop takes.
    pending_schedule_change: Option<(u32, ScheduleChange)>,
    /// Whether `schedules` changed since the displays were last told.
    schedules_dirty: bool,
    /// Where the panel's content sits in the bezel. The host owns it: it has a settings key of
    /// its own, no `MachineCommand`, and no reason to reach the controller.
    panel_origin: PanelOrigin,
    panel_origin_dirty: bool,
    /// Which optional data points the routine screen may draw, owned for the trim's reasons.
    panel_data_points: PanelDataPoints,
    panel_data_points_dirty: bool,
    notice: Option<Notice>,
    service_action: Option<ServiceAction>,
    /// A command produced where no caller waits to send it: the stop a service screen sends
    /// when the busy guard closes the menu over it.
    pending_command: Option<MachineCommand>,
    /// A screen the menu handed over to, for the firmware to show.
    handover: Option<ExternalScreen>,
    /// A refusal the menu reported, for the firmware to log. A menu that refuses silently is a
    /// class of field diagnostic that goes quiet.
    refusal: Option<Refusal>,

    // ---- the button panel ----------------------------------------------------------------
    holds: HoldTimer<PanelHold>,
    /// A hold that just fired, and until when its button flashes to say so.
    hold_confirmed: Option<(usize, u64)>,
    /// The panel buttons down in the latest sample, raw, for the button test.
    raw_buttons: ButtonSet,
    /// Each function slot's prerequisites, or `None` for an empty slot, for the lights.
    function_prerequisites: [Option<Vec<RoutinePrerequisite>>; FUNCTION_BUTTONS],
    /// The routine-store generation those were read at.
    routines_generation: Option<u32>,
}

impl PanelHost {
    /// A host for this panel. `panel_origin_max` is only read on a panel whose profile has
    /// panel settings.
    pub fn new(profile: MenuProfile, layout: Option<PanelLayout>, panel_origin_max: PanelOrigin) -> Self {
        Self {
            profile,
            layout,
            panel_origin_max,
            brewing: false,
            dispensing: false,
            routine_executing: false,
            mode: MachineMode::Off,
            free_brew: FreeBrewState::default(),
            free_brew_measurements: FreeBrewMeasurements::default(),
            steam_valve: SteamValveStep::Off,
            pending_dose: None,
            peripheral_status: PeripheralStatus::default(),
            readiness: Readiness::Ready,
            machine_definition: None,
            menu: MenuMachine::closed(),
            menu_context: MenuContext::default(),
            menu_config: MenuConfig::default(),
            bluetooth: None,
            wifi_request: None,
            routines: None,
            routine: None,
            schedules: None,
            pending_schedule_change: None,
            schedules_dirty: false,
            panel_origin: PanelOrigin::DEFAULT,
            panel_origin_dirty: false,
            panel_data_points: PanelDataPoints::DEFAULT,
            panel_data_points_dirty: false,
            notice: None,
            service_action: None,
            pending_command: None,
            handover: None,
            refusal: None,
            holds: HoldTimer::new(),
            hold_confirmed: None,
            raw_buttons: ButtonSet::EMPTY,
            function_prerequisites: Default::default(),
            routines_generation: None,
        }
    }

    // ---- status and configuration ----------------------------------------------------------

    /// Take what the panel needs out of a `Status`.
    pub fn update_status(&mut self, status: &Status, now_ms: u64) {
        let group = status.get_group_status(group());

        // The measurements every status; the free-brew *state* only on the edge into brewing,
        // because it is what the user is dialling and a ten-times-a-second overwrite would fight
        // every press. It opens on what the controller is actually set to rather than on what
        // was left from the last shot -- the web, a routine or a reboot may have moved it since.
        if let Some(group) = group {
            self.free_brew_measurements = FreeBrewMeasurements::from_group_status(group);
            if group.is_brewing && !self.brewing {
                self.free_brew = FreeBrewState::from_control_state(&group.control_state);
            }
        }
        self.brewing = group.is_some_and(|group| group.is_brewing);
        self.dispensing = status.get_water_tap_status(0).is_some_and(|tap| tap.is_dispensing);
        self.routine_executing = status.routine_execution.is_some();
        self.mode = status.mode;
        self.steam_valve = status
            .get_steam_wand_status(0)
            .map(|wand| SteamValveStep::from_status(wand.valve_openness, wand.is_steaming))
            .unwrap_or_default();

        // A dose captured while a parameter screen is open moves the linked parameter under the
        // cursor. On its change, not its presence -- see the field.
        let dose = status.pending_shot_annotations.dose_weight();
        if dose != self.pending_dose {
            self.pending_dose = dose;
            if let (Some(dose), Some((_, Some(routine)))) = (dose, self.routine.as_ref()) {
                self.menu.apply_dose(routine, dose);
            }
        }

        self.peripheral_status = status.peripheral_status.clone();
        self.readiness = lights::readiness(status);

        // Read `improv` before the context is rebuilt, and let it retire an outstanding request:
        // a change in either direction is the confirmation that was being waited for.
        let improv = status.comms_status.as_ref().map(|comms| comms.improv).unwrap_or_default();
        if self.wifi_request.is_some_and(|request| !request.is_outstanding(improv, now_ms)) {
            self.wifi_request = None;
        }
        self.menu_context = MenuContext::from_status(
            status,
            self.wifi_request.is_some(),
            self.menu_config,
            self.panel_origin,
            self.panel_origin_max,
            self.panel_data_points,
            self.service_action,
        );

        // The menu is a full-screen takeover, and the machine can become busy underneath it --
        // a schedule can start a routine, and so can the comms processor.
        if self.menu.is_open() && self.machine_is_busy() {
            self.close_menu();
        }
    }

    /// Take what the menu needs out of a `Configuration`.
    pub fn update_configuration(&mut self, configuration: &Configuration) {
        self.menu_config = MenuConfig::from_configuration(configuration);
        self.bluetooth = Some(configuration.bluetooth_peripherals.clone());
    }

    /// The service operation the controller published. Into the context too, so the toggle
    /// reads the new state now rather than on the next `Status`.
    pub fn set_service_action(&mut self, action: Option<ServiceAction>) {
        self.service_action = action;
        self.menu_context.service_action = action;
    }

    /// Whether the firmware should latch the machine definition now: while a menu is open, and
    /// always on a panel whose lights ask whether each function slot can run.
    pub fn wants_definition(&self) -> bool {
        self.machine_definition.is_none() && (self.menu.is_open() || self.profile.button_lights)
    }

    /// Hand over the machine's definition, once published.
    pub fn set_machine_definition(&mut self, definition: Option<&'static MachineDefinition>) {
        self.machine_definition = definition;
    }

    // ---- reading ---------------------------------------------------------------------------

    /// The screen input is read against. See [`DisplayMode::for_input`].
    pub fn screen(&self) -> DisplayMode {
        DisplayMode::for_input(self.mode, self.routine_executing, self.brewing)
    }

    /// Where the user is in the menu.
    pub fn menu(&self) -> &MenuMachine {
        &self.menu
    }

    /// The projection of `Status` the menu reads.
    pub fn menu_context(&self) -> &MenuContext {
        &self.menu_context
    }

    /// The free brew's mode and targets.
    pub fn free_brew(&self) -> &FreeBrewState {
        &self.free_brew
    }

    /// What this machine can do right now.
    pub fn capabilities(&self) -> MachineCapabilities<'_> {
        MachineCapabilities::new(self.machine_definition, &self.peripheral_status)
    }

    /// Everything the menu needs to have rows, from what the host holds.
    pub fn menu_data(&self) -> MenuData<'_> {
        let lists = MenuLists {
            routines: self.routines.as_ref(),
            routine: self.routine.as_ref().and_then(|(_, routine)| routine.as_ref()),
            schedules: self.schedules.as_ref(),
            bluetooth: self.bluetooth.as_ref(),
        };
        MenuData::assemble(lists, self.menu.values(), &self.capabilities(), &self.menu_config)
    }

    /// The open menu, resolved for drawing on this panel.
    pub fn menu_screen(&self) -> Option<MenuScreen<'_>> {
        self.menu.screen(&self.menu_data(), &self.profile)
    }

    /// What the panel publishes for its displays.
    pub fn snapshot(&self) -> PanelSnapshot {
        PanelSnapshot {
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

    /// What the menu reads out of `Configuration`, for a display that resolves its own rows.
    pub fn menu_config(&self) -> MenuConfig {
        self.menu_config
    }

    /// The Bluetooth associations, once a `Configuration` has arrived.
    pub fn bluetooth(&self) -> Option<&BluetoothPeripheralList> {
        self.bluetooth.as_ref()
    }

    /// The schedule list, once fetched.
    pub fn schedules(&self) -> Option<&ScheduleRows> {
        self.schedules.as_ref()
    }

    /// The panel's trim.
    pub fn panel_origin(&self) -> PanelOrigin {
        self.panel_origin
    }

    /// The data-point switches.
    pub fn panel_data_points(&self) -> PanelDataPoints {
        self.panel_data_points
    }

    /// The hold under the finger, if any.
    pub fn armed_hold(&self) -> Option<PanelHold> {
        self.holds.armed()
    }

    // ---- input -----------------------------------------------------------------------------

    /// Open the menu at `root`, if the machine is in a state to have one opened.
    ///
    /// **An open menu is left exactly as it is.** A panel cannot reach this with a menu open,
    /// but a dial's Menu key can, and it has no hold to tell "open" from "go home": resetting
    /// the stack to the root from any depth would be a destructive answer to a press whose
    /// agreed meaning is "nothing". Refused while brewing, dispensing or running a routine, and
    /// checked when the menu actually opens -- seconds of hold are long enough for a schedule to
    /// have started a routine. Not gated on the machine's mode: provisioning should not require
    /// heating. Answers whether it opened.
    pub fn open_menu(&mut self, root: MenuId) -> bool {
        if self.menu.is_open() || self.machine_is_busy() {
            return false;
        }
        let _ = self.menu.handle_open(root);
        true
    }

    /// Hand one intent to the menu and carry out what it asks for. Returns the commands to send.
    pub fn drive_menu(&mut self, intent: MenuIntent, now_ms: u64) -> Vec<MachineCommand> {
        let outcome = {
            let data = self.menu_data();
            // `menu` is copied out and back so `data`, which borrows the lists, and the machine,
            // which the press mutates, are not borrowed from `self` at once.
            let mut menu = self.menu;
            let outcome = menu.handle(intent, &data, &self.menu_context, &self.profile);
            drop(data);
            self.menu = menu;
            outcome
        };
        for effect in outcome.effects.iter() {
            self.apply_menu_effect(*effect, now_ms);
        }
        outcome.command.into_iter().collect()
    }

    /// Do what the menu named but cannot do itself.
    pub fn apply_menu_effect(&mut self, effect: MenuEffect, now_ms: u64) {
        match effect {
            MenuEffect::Closed => self.release_menu_data(),
            MenuEffect::DroppedRoutine => self.routine = None,
            MenuEffect::Persist(PanelSetting::DataPoint(switch)) => {
                switch.toggle(&mut self.panel_data_points);
                self.panel_data_points_dirty = true;
                // The context is rebuilt from `Status`, which knows nothing about this setting,
                // so without this the row just pressed would read its old value for up to a
                // status period.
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
                self.wifi_request = Some(WifiRequest::new(self.menu_context.improv, now_ms));
                self.menu_context.wifi_pending = true;
            }
            MenuEffect::OpenExternal(screen) => self.handover = Some(screen),
            MenuEffect::Refused(refusal) => self.refusal = Some(refusal),
        }
    }

    /// Handle a UI command from an input device: a dial, reaching the same code the panel's own
    /// buttons do once they are mapped into the vocabulary.
    ///
    /// One application per step. The far side batches a turn into a count so the link carries
    /// one message instead of many; the menu moves one row per step, so it is spent here.
    pub fn handle_input_command(&mut self, command: InputCommand, now_ms: u64) -> Vec<MachineCommand> {
        let repeats = match command {
            InputCommand::Increment(steps) | InputCommand::Decrement(steps) => steps,
            // Reserved, and carried this far so giving it a meaning later is not a wire-format
            // change.
            InputCommand::Custom(_) => 0,
            _ => 1,
        };
        let mut commands = Vec::new();
        for _ in 0..repeats {
            commands.extend(self.apply_logical(command, now_ms));
        }
        commands
    }

    /// One command of the shared vocabulary, against the screen that is showing. **The one
    /// place that knows about screens**; a command a screen has no meaning for does nothing.
    fn apply_logical(&mut self, command: InputCommand, now_ms: u64) -> Vec<MachineCommand> {
        if self.menu.is_open() {
            return match intent_for(command) {
                Some(intent) => self.drive_menu(intent, now_ms),
                None => vec![],
            };
        }
        match screen_action(self.screen(), command) {
            ScreenAction::OpenMenu => {
                self.open_menu(MenuId::Root);
                vec![]
            }
            ScreenAction::AdjustFreeBrew { increment } => vec![self.adjust_free_brew(increment)],
            ScreenAction::AdvanceFreeBrewMode => vec![self.advance_free_brew_mode()],
            ScreenAction::StopBrew => vec![MachineCommand::StopBrewing(group())],
            ScreenAction::CancelRoutine => vec![MachineCommand::CancelRoutine],
            ScreenAction::TakeOverRoutine => vec![self.take_over_routine()],
            ScreenAction::Nothing => vec![],
        }
    }

    /// Take the running routine's brew over as a free brew, and the command that does it.
    ///
    /// The free brew is seeded here, because [`Self::update_status`] seeds it only on the edge
    /// into brewing and a takeover has none -- the group was brewing throughout. It opens at the
    /// duty the pump was last given, off the 5% grid; see `FreeBrewState::for_takeover`. The
    /// screen itself follows the next status, once the controller has dropped the routine.
    pub fn take_over_routine(&mut self) -> MachineCommand {
        self.free_brew = FreeBrewState::for_takeover(&self.free_brew_measurements);
        MachineCommand::TakeOverRoutine
    }

    /// Step the free brew's target, and the command that sends it. Carries only the mode's own
    /// quantity, so it cannot disturb a target set from somewhere else.
    pub fn adjust_free_brew(&mut self, increment: bool) -> MachineCommand {
        self.free_brew.adjust(increment);
        self.free_brew.group_command(group())
    }

    /// Advance the free brew's control mode, bumplessly, and the command that sends it.
    ///
    /// **The sync comes first, and that ordering is the point.** Snapping every target to the
    /// measurement its loop reads means the incoming PID starts with ~0 error, which leaves the
    /// controller's seeded integral holding the output steady. The other half is the
    /// controller's, in `pump_transfer`; neither is any use alone.
    pub fn advance_free_brew_mode(&mut self) -> MachineCommand {
        self.free_brew.sync_from(&self.free_brew_measurements);
        self.free_brew.advance_mode();
        self.free_brew.group_command(group())
    }

    /// Handle a recognizer event from the button panel. Nothing without a layout.
    pub fn handle_panel_event(&mut self, event: ButtonEvent, now_ms: u64) -> Vec<MachineCommand> {
        let Some(layout) = self.layout else { return vec![] };
        match event {
            ButtonEvent::Press(buttons) => self.handle_press(layout, buttons, now_ms),
            ButtonEvent::PressAndHoldStart(buttons) => {
                self.holds.cancel();
                if self.profile.holds {
                    let menu = self.menu.top();
                    if let Some(hold) = layout.hold_for(buttons, menu, self.screen()) {
                        self.holds.arm(hold, now_ms, hold.hold_ms());
                    }
                }
                vec![]
            }
            // The held set changed, so it is no longer a hold of exactly one of them. Cancelled
            // rather than restarted: {6} -> {6,1} -> {6} must not accumulate into a tag.
            ButtonEvent::PressAndHoldChange { .. } | ButtonEvent::PressAndHoldStop(_) => {
                self.holds.cancel();
                vec![]
            }
        }
    }

    fn handle_press(&mut self, layout: PanelLayout, buttons: ButtonSet, now_ms: u64) -> Vec<MachineCommand> {
        if self.profile.steam_valve_button && buttons == layout.steam_valve() {
            self.steam_valve = self.steam_valve.next();
            return self.steam_valve.commands(0);
        }

        // The menu reads the whole vocabulary and gives nothing else a meaning.
        if self.menu.is_open() {
            return match layout.logical_for(buttons) {
                Some(command) => self.apply_logical(command, now_ms),
                None => vec![],
            };
        }

        match layout.resolve(self.screen(), buttons) {
            // No prerequisite check: the controller's backstop refuses what cannot run, and a
            // panel with lights has already lit an unrunnable slot as unavailable.
            PanelMeaning::Routine(slot) => {
                vec![MachineCommand::RunRoutine(RoutineIndex::Function(slot as u32), None)]
            }
            PanelMeaning::ToggleBrew => vec![if self.brewing {
                MachineCommand::StopBrewing(group())
            } else {
                MachineCommand::StartBrewing(group())
            }],
            PanelMeaning::ToggleWater => vec![if self.dispensing {
                MachineCommand::StopPumpingToWaterTap(0)
            } else {
                MachineCommand::StartPumpingToWaterTap(0)
            }],
            // Anything that is not On becomes On -- standby included, so one chord is the way
            // back from either resting state.
            PanelMeaning::TogglePower => vec![MachineCommand::SetMachineMode(match self.mode {
                MachineMode::On => MachineMode::Off,
                _ => MachineMode::On,
            })],
            PanelMeaning::Logical(command) => self.apply_logical(command, now_ms),
            PanelMeaning::Inert => vec![],
        }
    }

    /// Record the latest raw sample, for the button test.
    pub fn set_raw_buttons(&mut self, buttons: ButtonSet) {
        self.raw_buttons = buttons;
    }

    /// Everything that happens with time rather than a press: a provisioning request that
    /// nothing confirmed, and a long hold reaching its duration. Called every loop iteration --
    /// the deadline exists precisely for when no `Status` ever reports the change.
    pub fn tick(&mut self, now_ms: u64) -> Vec<MachineCommand> {
        if let Some(request) = self.wifi_request {
            // A closed menu draws nothing, so a request outliving it would only surface as a
            // stale "..." on the next entry.
            if !self.menu.is_open() || !request.is_outstanding(self.menu_context.improv, now_ms) {
                self.wifi_request = None;
                self.menu_context.wifi_pending = false;
            }
        }

        // Each hold belongs to a place, re-checked on the way out: seconds are long enough for
        // the menu to have closed or a schedule to have started a routine since the finger went
        // down. Dropped rather than deferred.
        if let Some(hold) = self.holds.armed()
            && !self.hold_applies(hold)
        {
            self.holds.cancel();
        }
        match self.holds.poll(now_ms) {
            Some(hold) => self.fire(hold, now_ms),
            None => vec![],
        }
    }

    /// Whether `hold` still belongs where the machine now is.
    fn hold_applies(&self, hold: PanelHold) -> bool {
        match hold {
            PanelHold::OpenMenu => !self.menu.is_open(),
            PanelHold::RunSelectedRoutine => self.menu.is_open(),
            PanelHold::TagDose => !self.menu.is_open() && self.screen() == DisplayMode::Idle,
            PanelHold::LeaveButtonTest => self.menu.top() == Some(MenuId::ButtonTest),
        }
    }

    fn fire(&mut self, hold: PanelHold, now_ms: u64) -> Vec<MachineCommand> {
        match hold {
            PanelHold::LeaveButtonTest => self.drive_menu(MenuIntent::BackHold, now_ms),
            // With no parameters at all: the screen is what collects them, and this gesture is
            // the choice not to open it. A refusal -- not a routine row, or one that cannot run
            // -- correctly does nothing.
            PanelHold::RunSelectedRoutine => self.drive_menu(MenuIntent::ActivateHold, now_ms),
            PanelHold::OpenMenu => {
                // Flashed only if it worked: a refused open leaves the menu closed.
                if self.open_menu(MenuId::Root) {
                    self.confirm_hold(hold, now_ms);
                }
                vec![]
            }
            // Sent whatever the scale reads: the controller applies the dose rule and announces
            // a refusal, which arrives as a notice. The flash cannot wait for that verdict.
            PanelHold::TagDose => {
                self.confirm_hold(hold, now_ms);
                vec![MachineCommand::TagDoseFromScale(ScaleSelector::GroupScale(group()))]
            }
        }
    }

    fn confirm_hold(&mut self, hold: PanelHold, now_ms: u64) {
        if let Some(layout) = self.layout {
            self.hold_confirmed = Some((layout.hold_button(hold), now_ms + HOLD_CONFIRM_MS));
        }
    }

    /// Show a refusal the controller decided. Overwrites rather than queues: the panel can only
    /// say one thing at a time, and the newest refusal answers the most recent press. Nothing
    /// on a panel whose profile has no notices.
    pub fn set_notice(&mut self, refusal: RefusalReason, now_ms: u64) {
        if self.profile.notices {
            self.notice = Some(Notice::new(refusal, now_ms));
        }
    }

    /// The command the busy guard left to send, if any.
    pub fn take_pending_command(&mut self) -> Option<MachineCommand> {
        self.pending_command.take()
    }

    /// The screen the menu handed over to, for the firmware to show.
    pub fn take_handover(&mut self) -> Option<ExternalScreen> {
        self.handover.take()
    }

    /// The last refusal the menu reported, for the firmware to log.
    pub fn take_refusal(&mut self) -> Option<Refusal> {
        self.refusal.take()
    }

    // ---- fetching --------------------------------------------------------------------------

    /// What the open menu is missing. `None` once the fetch has landed, so a settled menu
    /// costs one comparison and no lock.
    pub fn pending_fetch(&self) -> Option<MenuFetch> {
        pending_fetch(
            self.menu.top(),
            self.routines.is_some(),
            self.routine.as_ref().map(|(index, _)| *index),
        )
    }

    /// Hand over a fetched routine list.
    pub fn provide_routines(&mut self, routines: RoutineRows) {
        self.routines = Some(routines);
    }

    /// Hand over a fetched routine, and seed its parameters -- with the pending dose in any
    /// parameter linked to it. `None` for a routine that has gone.
    pub fn provide_routine(&mut self, index: RoutineIndex, routine: Option<Routine>) {
        self.menu.seed_routine(routine.as_ref(), self.pending_dose);
        self.routine = Some((index, routine));
    }

    /// Whether a schedule screen is open and its list has not been fetched.
    pub fn needs_schedules(&self) -> bool {
        needs_schedules(self.menu.top(), self.schedules.is_some())
    }

    /// Hand the fetched schedule list over.
    pub fn provide_schedules(&mut self, rows: ScheduleRows) {
        if self.schedules.as_ref() != Some(&rows) {
            self.schedules_dirty = true;
        }
        self.schedules = Some(rows);
    }

    /// The outstanding schedule rewrite, if there is one.
    pub fn take_pending_schedule_change(&mut self) -> Option<(u32, ScheduleChange)> {
        self.pending_schedule_change.take()
    }

    /// Apply a sent schedule change to the host's own copy of the row.
    ///
    /// The controller takes up to a status period to act, and republishes nothing a panel reads
    /// on a schedule change, so without this the row just pressed would keep reading its old
    /// value until the menu was left -- which reads as a dead button.
    pub fn apply_schedule_change_locally(&mut self, index: u32, change: ScheduleChange) {
        let Some(row) = self.schedules.as_mut().and_then(|rows| rows.iter_mut().find(|row| row.index == index)) else {
            return;
        };
        match change {
            ScheduleChange::Enabled(enabled) => row.enabled = enabled,
            ScheduleChange::Time { hour, minute } => {
                row.hour = hour;
                row.minute = minute;
            }
        }
        self.schedules_dirty = true;
    }

    /// Whether the schedule list changed since the displays were last told.
    pub fn take_schedules_dirty(&mut self) -> bool {
        core::mem::take(&mut self.schedules_dirty)
    }

    /// Seed the trim from flash, at startup.
    pub fn set_panel_origin(&mut self, origin: PanelOrigin) {
        self.panel_origin = origin;
    }

    /// The trim, if it changed since it was last written.
    pub fn take_dirty_panel_origin(&mut self) -> Option<PanelOrigin> {
        core::mem::take(&mut self.panel_origin_dirty).then_some(self.panel_origin)
    }

    /// Seed the data-point switches from flash, at startup.
    pub fn set_panel_data_points(&mut self, points: PanelDataPoints) {
        self.panel_data_points = points;
    }

    /// The data-point switches, if they changed since they were last written.
    pub fn take_dirty_panel_data_points(&mut self) -> Option<PanelDataPoints> {
        core::mem::take(&mut self.panel_data_points_dirty).then_some(self.panel_data_points)
    }

    /// Whether the function slots' prerequisites need reading again, given the routine store's
    /// generation. Always false on a panel without button lights, which never asks.
    pub fn function_slots_stale(&self, generation: u32) -> bool {
        self.profile.button_lights && self.routines_generation != Some(generation)
    }

    /// The function slots' prerequisites, read at `generation`. `None` for an empty slot.
    pub fn set_function_prerequisites(
        &mut self,
        generation: u32,
        slots: [Option<Vec<RoutinePrerequisite>>; FUNCTION_BUTTONS],
    ) {
        self.function_prerequisites = slots;
        self.routines_generation = Some(generation);
    }

    // ---- the lights ------------------------------------------------------------------------

    /// What each button's light shows at `now_ms`, on a panel with button lights. See
    /// [`lights`] for the rule; this resolves its inputs.
    pub fn button_lights(&self, now_ms: u64) -> Option<[ButtonLight; BUTTONS]> {
        let layout = self.layout.filter(|_| self.profile.button_lights)?;
        let screen = self.screen();
        let scene = Scene {
            power: match self.mode {
                MachineMode::On => Power::On(self.readiness),
                MachineMode::Off | MachineMode::PowerSaveStandby => Power::Sleep,
            },
            idle: !self.menu.is_open() && screen == DisplayMode::Idle,
            brewing: self.brewing,
            live: core::array::from_fn(|button| self.button_is_live(layout, button)),
            function_available: core::array::from_fn(|slot| {
                self.function_prerequisites[slot]
                    .as_ref()
                    .is_some_and(|prerequisites| self.capabilities().prerequisites_met(prerequisites))
            }),
            hold: self.hold_light(layout, now_ms),
        };
        Some(lights::button_lights(&scene))
    }

    /// Whether pressing `button` alone does anything here, asked of the same tables a press goes
    /// through, so a button lit as doing something is one that does.
    fn button_is_live(&self, layout: PanelLayout, button: usize) -> bool {
        let set = ButtonSet::from_bits(1 << button);
        if self.menu.is_open() {
            return layout.logical_for(set).is_some();
        }
        match layout.resolve(self.screen(), set) {
            PanelMeaning::Inert => false,
            PanelMeaning::Logical(command) => screen_action(self.screen(), command) != ScreenAction::Nothing,
            PanelMeaning::Routine(_)
            | PanelMeaning::ToggleBrew
            | PanelMeaning::ToggleWater
            | PanelMeaning::TogglePower => true,
        }
    }

    /// The hold to show: one that just fired, or one under way that will do something when it
    /// does. The menu's own holds are not shown; only the menu and the dose light up.
    fn hold_light(&self, layout: PanelLayout, now_ms: u64) -> Option<Hold> {
        if let Some((button, until)) = self.hold_confirmed
            && now_ms < until
        {
            return Some(Hold { button, phase: HoldPhase::Confirmed });
        }
        let ramp_ms = self.holds.ramp_ms().unwrap_or(0) as u16;
        match self.holds.armed()? {
            PanelHold::OpenMenu if !self.menu.is_open() && !self.machine_is_busy() => Some(Hold {
                button: layout.hold_button(PanelHold::OpenMenu),
                phase: HoldPhase::Rising { ramp_ms },
            }),
            PanelHold::TagDose => Some(Hold {
                button: layout.hold_button(PanelHold::TagDose),
                phase: HoldPhase::Rising { ramp_ms },
            }),
            _ => None,
        }
    }

    // ---- internals -------------------------------------------------------------------------

    /// Brewing, dispensing or running a routine. Not a mode check: the menu is reachable while
    /// the machine is Off, because provisioning it should not require heating it.
    fn machine_is_busy(&self) -> bool {
        self.brewing || self.dispensing || self.routine_executing
    }

    /// Close the menu and drop what was fetched for it. A service screen closed this way leaves
    /// its stop for the firmware to send.
    fn close_menu(&mut self) {
        let outcome = self.menu.handle_close();
        for effect in outcome.effects.iter() {
            self.apply_menu_effect(*effect, 0);
        }
        if outcome.command.is_some() {
            self.pending_command = outcome.command;
        }
    }

    /// Drop everything fetched for a menu that is no longer open. A `Routine` clone is not
    /// small, and the schedule list goes too, so one changed from the web while the menu was
    /// shut is read again on the next entry.
    fn release_menu_data(&mut self) {
        self.routines = None;
        self.routine = None;
        self.schedules = None;
        self.schedules_dirty = true;
    }
}
