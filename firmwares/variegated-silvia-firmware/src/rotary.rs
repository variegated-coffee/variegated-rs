use defmt::{info, warn, Format};
use embassy_futures::select::{select, select4, Either, Either4};
use embassy_rp::peripherals::PIO0;
use embassy_rp::pio_programs::rotary_encoder::{Direction, PioEncoder};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
// The controller's channel family; see the note on `COMMAND_CHANNEL` in `main.rs`.
use variegated_hal::SyncSendRawMutex;
use embassy_sync::channel::Sender;
use embassy_time::Timer;
use embedded_hal::digital::InputPin;
use embedded_hal_async::digital::Wait;
use variegated_controller_types::{
    Configuration, InputCommand, MachineCommand, MachineDefinition, MachineMode, RoutineIndex,
    ServiceAction, Status,
};
use crate::{RoutineRepository, StatusSubscriber, ConfigurationSubscriber};
use variegated_machine_menu::{
    apply_schedule_change, parameter_adjustable, routine_rows, schedule_rows,
    FreeBrewMeasurements, FreeBrewState, ParameterValues, RoutineRows, ScheduleChange,
    ScheduleRows,
};
use variegated_menu_content::machine::{MenuEffect, MenuIntent, MenuMachine};
use variegated_menu_content::scale_calibration::{scale_calibration, scale_timer_supported};
use variegated_menu_content::tree::{
    EditorState, ExternalScreen, MenuConfig, MenuContext, MenuData, MenuFetch, MenuId,
    ScaleCalibration,
};
use variegated_menu_content::{MenuProfile, OwnedMenuScreen};
use variegated_controller_types::SingleGroupControllerGroups::SingleGroup;
use variegated_controller_lib::routine::{Routine, RoutineRepository as RoutineRepositoryTrait};
use variegated_controller_lib::schedule::ScheduleStore as ScheduleStoreTrait;

// `ConfigEditType` was here: a second enumeration of the two editable temperatures, beside the
// one in the tree. `MenuId::EditBrewTemperature` and `EditSteamTemperature` are the whole of
// it now, and `confirm_editor` is what turns either into a command.
//
// That command is now `SetBoilerControlTargetValues` rather than `SetBoilerControlTarget` with
// a mode alongside. The mode was sent to clear a stored `Off` on the virtual steam boiler, and
// `single_boiler_state::steam_boiler_state_or_default` already repairs exactly that at load --
// so the only machine the difference reaches is one with legacy flash that has not rebooted
// since the repair landed, and the GS3's rule holds instead: a temperature editor must not
// also switch a boiler on.

#[derive(Debug, Format, Default, Copy, Clone, PartialEq)]
pub(crate) enum IdleSubState {
    #[default]
    NoMenuItemSelected,
    RoutineMenuSelected,
    SettingsMenuSelected,
}

impl IdleSubState {
    pub fn rotate_clockwise(&self) -> IdleSubState {
        match self {
            IdleSubState::NoMenuItemSelected => IdleSubState::SettingsMenuSelected,
            IdleSubState::RoutineMenuSelected => IdleSubState::NoMenuItemSelected,
            IdleSubState::SettingsMenuSelected => IdleSubState::SettingsMenuSelected,
        }
    }

    pub fn rotate_counterclockwise(&self) -> IdleSubState {
        match self {
            IdleSubState::NoMenuItemSelected => IdleSubState::RoutineMenuSelected,
            IdleSubState::RoutineMenuSelected => IdleSubState::RoutineMenuSelected,
            IdleSubState::SettingsMenuSelected => IdleSubState::NoMenuItemSelected,
        }
    }
}

// `ScaleSettingsSubState` was here: five states and two hand-written rotate functions, for a
// list of four rows. It is `MenuId::Scale` now -- an ordinary submenu, navigated by the same
// `ListNav` as every other list, and carrying the three auto-scale toggles the GS3 has as well
// as the three actions this panel had.
//
// It was the last of the "three implementations that agree nowhere" family: a per-type back
// constructor, a one-deep boxed parent, and this.

/// What the panel is showing.
///
/// **Six of these used to be menus.** `ListMenu`, `RoutineParameters`,
/// `ParameterManipulation`, `ConfigValueEdit`, `ScaleSettings` and the two settings readouts
/// were each their own state, with their own navigation, their own idea of what "back" meant
/// and their own renderer. They are now one [`MenuMachine`], which is the same one the GS3
/// drives and is host-tested in `variegated-menu-content`.
///
/// What is left here is what genuinely is not a menu: the idle screen, the pump under the
/// knob, and a routine running.
#[derive(Debug, Clone)]
pub(crate) enum UIState {
    Idle(IdleSubState),
    /// Never constructed: steaming and hot-water dispensing are shown through
    /// `Idle(IdleSubState)` and the machine's own mode rather than by entering a
    /// dedicated UI state. Kept because they name real machine activities and the screens
    /// may yet want their own state; nothing transitions into them today.
    #[allow(dead_code)]
    Steaming,
    /// A free brew, with the pump driven by hand. The mode and its targets live on
    /// [`UIStatus::free_brew`] rather than in this variant: they outlive the screen, so that
    /// leaving and re-entering returns to the numbers you left rather than to defaults.
    ManualBrew,
    #[allow(dead_code)]
    DispensingWater,
    RoutineExecution,
    /// The menu, **already resolved for drawing**.
    ///
    /// Not the [`MenuMachine`]: that stays on the input task, which is the only thing that
    /// may decide what a row index means. The renderer runs in a different task and would
    /// otherwise need the fetched lists to resolve its own screen -- two builders for one
    /// list, and two chances to disagree about its length. Handing over the finished window
    /// means it has nothing to compute from, so it cannot compute a different answer.
    ///
    /// Values are still [`variegated_menu_content::tree::MenuValue`]s rather than text: the
    /// copy is about crossing a channel, not about rendering, and the panel still picks its
    /// own `UnitStyle`.
    Menu(OwnedMenuScreen),
}

impl Default for UIState {
    fn default() -> Self {
        UIState::Idle(IdleSubState::NoMenuItemSelected)
    }
}

// `PARAMETER_CHROME` and `RoutineParameterEditState` were here. The chrome is now
// `MenuProfile::SILVIA` -- derived from the panel rather than restated beside it, which is
// what stops the parameter screen and the rest of the menu from disagreeing about how you
// leave a list on the same machine. The edit state is the `MenuMachine`'s: its stack knows
// which routine is open, and its `ParameterValues` is the same one it always was.
//
// Dose seeding moved to `apply_pending_dose` below, which also resets an editor already open
// on that parameter -- last change wins, and a capture is the later change.

#[derive(Debug, Default, Clone)]
pub(crate) struct UIStatus {
    pub(crate) state: UIState,
    /// The free brew's control mode and its targets. Shared with the GS3's panel and
    /// host-tested there -- see [`variegated_machine_menu::FreeBrewState`].
    pub(crate) free_brew: FreeBrewState,
}

// `enter_list_menu` and `handle_menu_item_activation` used to live here: one built a screen
// with its items pre-fetched, the other turned a `MenuItemId` into the next `UIState`. Both
// are `variegated-menu-content`'s now -- `MenuMachine::handle` decides, and `pump_menu_fetches`
// below is what fetches, once per screen rather than per frame.
//
// The routine-selection brick went with them. `get_menu_item_id` returned `None`
// unconditionally for `Routines`, because a `RoutineIndex` cannot be recovered from a row
// number, and the `else` beside it exited `task`'s loop -- which `main.rs` joins, so the
// encoder stayed dead until the next power cycle. In the shared tree a routine row carries its
// index, `resolve` hands it over, and there is no positional table to fall through.

/// One thing for the controller to act on.
///
/// This exists so that an event the encoder produced and an identical one injected from a
/// Bluetooth input device reach the same code. Before it, the four sources were `Either4`
/// variants matched inline; naming them means a fifth source can *become* one of the first
/// two rather than needing its own copy of what they do -- which for the press would have
/// meant duplicating some four hundred lines of UI state machine.
enum RotaryEvent {
    /// The encoder moved, or a dial reported that it did.
    Rotation(Direction),
    /// The encoder was pressed, or a dial's Activate arrived.
    Press,
    Status(Status),
    Configuration(Configuration),
}

pub(crate) struct RotaryController<'a, C, const N: usize> where
    C: InputPin + Wait,
{
    rotary: PioEncoder<'a, PIO0, 0>,
    button: C,
    /// UI commands from a Bluetooth input device the comms processor owns.
    input_receiver: embassy_sync::channel::Receiver<'a, SyncSendRawMutex, InputCommand, 4>,
    /// Injected rotation not yet acted on, signed; positive is clockwise.
    ///
    /// A count rather than a queue of events because one `Increment` can carry up to 255
    /// steps, and they are spent one per loop iteration so that each moves the UI exactly
    /// as one encoder detent would. Anything else would need the state machine below to
    /// understand a step count, which is precisely what synthesizing events avoids.
    pending_rotation: i32,
    /// Injected presses not yet acted on.
    pending_presses: u8,
    command_sender: Sender<'a, SyncSendRawMutex, MachineCommand, N>,
    ui_status_sender: Sender<'a, NoopRawMutex, UIStatus, N>,
    status: UIStatus,
    routine_repository: &'static RoutineRepository,
    status_receiver: StatusSubscriber,
    configuration_receiver: ConfigurationSubscriber,
    previous_brewing_state: bool,
    current_status: Status,
    current_configuration: Option<Configuration>,
    /// Where the user is in the menu.
    ///
    /// **The only copy**, and it never leaves this task. What the renderer gets is the
    /// resolved screen on [`UIState::Menu`]; see the note there.
    menu: MenuMachine,
    /// Where the schedule rows come from, and where a time or an enable goes back to.
    ///
    /// `UpdateScheduleItem` replaces the stored item wholesale, so committing an edit needs
    /// the schedule's day set, date, `once` flag and actions -- which only the store has.
    schedule_store: &'static crate::ScheduleStoreMutex,
    /// This machine's shape, for the capability answers the menu cannot work out itself.
    ///
    /// Latched from the same static the display task reads, and only while a menu is open:
    /// taking that lock on every loop iteration would put it in the input path for nothing.
    machine_definition: Option<&'static MachineDefinition>,
    /// The routine list backing `MenuId::Routines`, once fetched.
    ///
    /// Fetched when that menu opens and dropped when it closes, rather than rebuilt per
    /// iteration: the repository is RAM-cached after its first load, but the ESP transceiver
    /// holds its lock for the length of a chunked routine read, and stalling the input loop
    /// behind that would make the knob unresponsive.
    menu_routines: Option<RoutineRows>,
    /// The routine a parameter screen is open on, and which one it is.
    ///
    /// Doubly optional for the GS3's reason: the outer says whether the fetch happened, the
    /// inner is its result. A routine deleted over HTTP while its screen was open must still
    /// count as fetched, or the fetch is asked for again on every iteration forever.
    menu_routine: Option<(RoutineIndex, Option<Routine>)>,
    /// Every stored schedule, for `MenuId::Schedules` and the menus below it.
    ///
    /// `None` before the first fetch; an *empty* list is a different and legitimate answer.
    menu_schedules: Option<ScheduleRows>,
    /// A schedule rewrite asked for and not yet resolved.
    ///
    /// Deferred rather than sent on the spot, because building the command needs the stored
    /// item and the press path is synchronous -- the store's lock must not be taken in the
    /// event handler, for the reason the routine repository's is not.
    pending_schedule_change: Option<(u32, ScheduleChange)>,
    /// The service operation the controller publishes as running.
    service_action_receiver: embassy_sync::watch::Receiver<
        'a,
        SyncSendRawMutex,
        Option<ServiceAction>,
        { variegated_controller_lib::command::service::SERVICE_ACTION_WATCH_RECEIVERS },
    >,
    /// Its last value, for the service screen's toggle.
    service_action: Option<ServiceAction>,
}

impl<'a, C, const N: usize> RotaryController<'a, C, N>
where
    C: InputPin + Wait,
{
    pub fn new(
        rotary: PioEncoder<'a, PIO0, 0>,
        button: C,
        command_sender: Sender<'a, SyncSendRawMutex, MachineCommand, N>,
        ui_status_sender: Sender<'a, NoopRawMutex, UIStatus, N>,
        routine_repository: &'static RoutineRepository,
        status_receiver: StatusSubscriber,
        configuration_receiver: ConfigurationSubscriber,
        input_receiver: embassy_sync::channel::Receiver<'a, SyncSendRawMutex, InputCommand, 4>,
        schedule_store: &'static crate::ScheduleStoreMutex,
        service_action_receiver: embassy_sync::watch::Receiver<
            'a,
            SyncSendRawMutex,
            Option<ServiceAction>,
            { variegated_controller_lib::command::service::SERVICE_ACTION_WATCH_RECEIVERS },
        >,
    ) -> Self {
        let status = UIStatus::default();

        Self {
            rotary,
            button,
            input_receiver,
            pending_rotation: 0,
            pending_presses: 0,
            command_sender,
            ui_status_sender,
            status,
            routine_repository,
            status_receiver,
            configuration_receiver,
            previous_brewing_state: false,
            current_status: Status::default(),
            current_configuration: None,
            menu: MenuMachine::closed(),
            schedule_store,
            machine_definition: None,
            menu_routines: None,
            menu_routine: None,
            menu_schedules: None,
            pending_schedule_change: None,
            service_action_receiver,
            service_action: None,
        }
    }

    /// This panel, for the shared tree.
    ///
    /// A `const` rather than a feature: both espresso firmwares are in `default-members`, so a
    /// bare `cargo build` compiles them in one cargo invocation and resolver 2 would unify a
    /// per-machine feature across both binaries.
    const PANEL: MenuProfile = MenuProfile::SILVIA;

    /// Whether a menu is open.
    fn menu_open(&self) -> bool {
        self.menu.is_open()
    }

    /// Open the menu at `root`, fetch what it needs, and show it.
    async fn open_menu(&mut self, root: MenuId) {
        self.menu.handle_open(root);
        self.refresh_menu().await;
    }

    /// Fetch whatever the open menu is missing, then resolve it for the renderer.
    ///
    /// Called after every change to where the user is, rather than on a timer: a fetch is only
    /// ever owed immediately after a screen opens, and asking on every loop iteration would
    /// take the repository lock in the input path forever.
    async fn refresh_menu(&mut self) {
        self.pump_menu_fetches().await;
        self.publish_menu_screen();
    }

    /// Resolve the open screen and put it where the renderer will find it.
    ///
    /// This is the one place the tree is read for drawing. Resolving here rather than in the
    /// display task is what makes the single-builder rule structural: that task holds no
    /// fetched list, so it cannot compute a row count at all, let alone a different one.
    fn publish_menu_screen(&mut self) {
        if !self.menu.is_open() {
            return;
        }

        let Self { menu, menu_routines, menu_routine, menu_schedules, .. } = self;
        let routine_ref = menu_routine.as_ref().and_then(|(_, r)| r.as_ref());
        let data = Self::menu_data(
            menu.values(),
            menu_routines.as_ref(),
            routine_ref,
            menu_schedules.as_ref(),
            self.current_configuration.as_ref(),
            &self.current_status,
            self.machine_definition,
        );
        let ctx = Self::menu_context(
            &self.current_status,
            self.current_configuration.as_ref(),
            self.service_action,
        );
        let ssid = MenuContext::wifi_ssid(&self.current_status);

        if let Some(screen) = menu.screen(&data, &Self::PANEL) {
            self.status.state = UIState::Menu(screen.to_owned(&ctx, ssid));
        }
    }

    /// Fetch whatever the open menu is missing.
    async fn pump_menu_fetches(&mut self) {
        if !self.menu.is_open() {
            // Nothing open: drop what was fetched for it. A `Routine` clone is not small, and
            // the schedule list goes too, so one added from the web while the menu was shut is
            // picked up on the next entry rather than never.
            self.menu_routines = None;
            self.menu_routine = None;
            self.menu_schedules = None;
            return;
        }

        if self.machine_definition.is_none() {
            self.machine_definition = *crate::MACHINE_DEFINITION_REF.lock().await;
        }

        if let Some(fetch) = variegated_menu_content::tree::pending_fetch(
            self.menu.top(),
            self.menu_routines.is_some(),
            self.menu_routine.as_ref().map(|(index, _)| *index),
        ) {
            match fetch {
                MenuFetch::Routines => {
                    let mut repo = self.routine_repository.lock().await;
                    let status = &self.current_status;
                    let definition = self.machine_definition;
                    self.menu_routines = Some(routine_rows(
                        repo.iterate_routines_with_indices().await,
                        variegated_menu_content::tree::LIST_FUNCTION_ROUTINES,
                        |routine| {
                            definition.is_none_or(|definition| {
                                variegated_controller_lib::routine_prerequisites::prerequisites_satisfied(
                                    &routine.prerequisites,
                                    definition,
                                    &status.peripheral_status,
                                )
                            })
                        },
                    ));
                }
                MenuFetch::Routine(index) => {
                    let mut repo = self.routine_repository.lock().await;
                    let routine = repo.get_routine(index).await.cloned();
                    drop(repo);
                    if let Some(routine) = routine.as_ref() {
                        self.menu.seed_values(ParameterValues::from_defaults(routine));
                        self.apply_pending_dose(routine);
                    }
                    self.menu_routine = Some((index, routine));
                }
            }
        }

        // The schedule list is published rather than fetched per side on the GS3, because two
        // sides fetching a sparse-indexed list is two chances to disagree about its length.
        // Here there is only one side, so it is simply fetched -- but for the same reason it
        // is fetched *once* and held, rather than rebuilt per frame.
        let wants_schedules = matches!(
            self.menu.top(),
            Some(MenuId::Schedules) | Some(MenuId::ScheduleItem(_)) | Some(MenuId::EditScheduleTime(_))
        );
        if wants_schedules && self.menu_schedules.is_none() {
            let mut store = self.schedule_store.lock().await;
            // With indices: the storage index is what `UpdateScheduleItem` names, and it is
            // sparse -- `add_schedule` fills holes left by `remove_schedule` -- so a row's
            // position in the list is not the index it is stored under.
            self.menu_schedules =
                Some(schedule_rows(store.iterate_schedules_with_indices().await));
        }
    }

    /// Write the pending dose into every parameter linked to it.
    ///
    /// Positional, because `ParameterValues` is: the position in `routine.parameters()`, not
    /// `RoutineParameter::index`.
    fn apply_pending_dose(&mut self, routine: &Routine) {
        let Some(dose) = self.current_status.pending_shot_annotations.dose_weight() else {
            return;
        };

        for (position, parameter) in routine.parameters().iter().enumerate() {
            if parameter.linked_attribute.as_ref()
                == Some(&variegated_controller_types::ShotAnnotationKey::DoseWeight)
            {
                self.menu.set_parameter(
                    position,
                    dose,
                    EditorState::Number(parameter_adjustable(parameter, dose)),
                );
            }
        }
    }

    /// What the menu knows, out of what has been fetched.
    ///
    /// An associated function taking its inputs rather than a method, because both callers
    /// need it while holding `&mut self.menu` -- and splitting the struct's fields by hand at
    /// each call is also a statement about the seam: everything here is *fetched*, and what
    /// the machine holds is *where the user is*.
    #[allow(clippy::too_many_arguments)]
    fn menu_data<'d>(
        values: ParameterValues,
        routines: Option<&'d RoutineRows>,
        routine: Option<&'d Routine>,
        schedules: Option<&'d ScheduleRows>,
        configuration: Option<&'d Configuration>,
        status: &'d Status,
        definition: Option<&'static MachineDefinition>,
    ) -> MenuData<'d> {
        let peripherals = &status.peripheral_status;
        MenuData {
            routines,
            routine,
            values,
            // Live, not latched with the routine: a scale can drop while the parameter screen
            // is open, and the Run row has to grey when it does.
            routine_runnable: routine.is_none_or(|r| {
                definition.is_none_or(|definition| {
                    variegated_controller_lib::routine_prerequisites::prerequisites_satisfied(
                        &r.prerequisites,
                        definition,
                        peripherals,
                    )
                })
            }),
            // `None` definition reads as `Unsupported`, which hides the two calibration rows
            // rather than offering them and taking them away -- the GS3 makes the same choice
            // for the same reason, and it is the answer that cannot move a cursor.
            scale_calibration: definition.map_or(ScaleCalibration::Unsupported, |definition| {
                scale_calibration(definition, peripherals)
            }),
            scale_present: definition.is_some_and(|definition| {
                variegated_controller_lib::routine_prerequisites::capability_available(
                    variegated_controller_types::SensorCapability::Weight,
                    definition,
                    peripherals,
                )
            }),
            scale_timer: definition.is_some_and(scale_timer_supported),
            bluetooth: configuration.map(|c| &c.bluetooth_peripherals),
            schedules,
            brew_target_unit: variegated_menu_content::tree::brew_target_unit(
                &Self::menu_config(configuration),
            ),
            // A `None` definition reads as *no tank*, for the reason `scale_calibration` above
            // gives: hiding the rows is the answer that cannot offer something and then take it
            // away under the cursor. This machine has no tank in any case, so the `Water`
            // submenu never appears on it.
            tank_present: definition.is_some_and(variegated_menu_content::tank_present),
            // `None` reads as nothing fitted, for the same reason. This machine has neither a
            // fill solenoid nor a tea solenoid, so only brew fill and brew valve appear.
            service: definition
                .map(variegated_menu_content::service_capabilities)
                .unwrap_or_default(),
        }
    }

    /// What the menu reads out of `Configuration`.
    fn menu_config(configuration: Option<&Configuration>) -> MenuConfig {
        configuration.map(MenuConfig::from_configuration).unwrap_or_default()
    }

    /// The projection of `Status` the menu reads.
    ///
    /// The two panel-local settings are `Default`: the trim and the data-point ranking are the
    /// GS3's TFT, and their rows do nothing on this panel.
    fn menu_context(
        status: &Status,
        configuration: Option<&Configuration>,
        service_action: Option<ServiceAction>,
    ) -> MenuContext {
        MenuContext::from_status(
            status,
            false,
            Self::menu_config(configuration),
            Default::default(),
            Default::default(),
            Default::default(),
            service_action,
        )
    }

    /// Hand one intent to the menu and carry out what it asks for.
    async fn drive_menu(&mut self, intent: MenuIntent) {
        let outcome = {
            let Self { menu, menu_routines, menu_routine, menu_schedules, .. } = self;
            let routine_ref = menu_routine.as_ref().and_then(|(_, r)| r.as_ref());
            let data = Self::menu_data(
                menu.values(),
                menu_routines.as_ref(),
                routine_ref,
                menu_schedules.as_ref(),
                self.current_configuration.as_ref(),
                &self.current_status,
                self.machine_definition,
            );
            let ctx = Self::menu_context(
                &self.current_status,
                self.current_configuration.as_ref(),
                self.service_action,
            );
            menu.handle(intent, &data, &ctx, &Self::PANEL)
        };

        for effect in outcome.effects.iter() {
            self.apply_menu_effect(*effect).await;
        }
        if let Some(command) = outcome.command {
            // A routine started from the menu gets the screen that shows it running, rather
            // than dropping the user back on idle with a machine that has started pumping.
            // The effects above have already closed the menu, which is what makes this the
            // state it lands on.
            if matches!(command, MachineCommand::RunRoutine(..)) {
                self.status.state = UIState::RoutineExecution;
            }
            self.command_sender.send(command).await;
        }
        self.resolve_pending_schedule_change().await;
        self.refresh_menu().await;
    }

    /// Do the thing the menu named but cannot do itself.
    async fn apply_menu_effect(&mut self, effect: MenuEffect) {
        match effect {
            MenuEffect::Closed => {
                self.status.state = UIState::Idle(IdleSubState::NoMenuItemSelected);
                self.menu_routines = None;
                self.menu_routine = None;
                self.menu_schedules = None;
            }
            MenuEffect::DroppedRoutine => self.menu_routine = None,
            MenuEffect::UpdateSchedule { index, change } => {
                self.pending_schedule_change = Some((index, change));
            }
            // The pump under the knob. `Closed` has already put the state back to idle, so
            // this is what actually selects the screen.
            MenuEffect::OpenExternal(ExternalScreen::FreeBrew) => {
                self.status.state = UIState::ManualBrew;
            }
            // This panel has no trim to persist and no data-point ranking to apply -- both are
            // the GS3's TFT, so those rows have nothing to write here.
            MenuEffect::Persist(setting) => {
                warn!("Menu: this panel has no setting to persist ({:?})", setting)
            }
            // Nothing to arm: the row's own value column reads the radio, which the comms
            // processor reports once a second.
            MenuEffect::WifiWindowRequested => info!("Menu: provisioning window requested"),
            MenuEffect::Refused(refusal) => info!("Menu: refused, {:?}", refusal),
        }
    }

    /// Turn a deferred schedule edit into the command that rewrites the stored item.
    ///
    /// Resolved here rather than where it was asked for, because `UpdateScheduleItem` replaces
    /// the item wholesale and building it needs the stored one -- behind an async lock the
    /// press path must not take.
    async fn resolve_pending_schedule_change(&mut self) {
        let Some((index, change)) = self.pending_schedule_change.take() else { return };

        let stored = {
            let mut store = self.schedule_store.lock().await;
            // Against the store rather than a cached row, so a schedule whose days or actions
            // were changed from the web a moment ago is not silently rewritten back to what
            // this panel last saw.
            store
                .iterate_schedules_with_indices()
                .await
                .find(|(stored_index, _)| *stored_index as u32 == index)
                .map(|(_, item)| item.clone())
        };
        let Some(stored) = stored else {
            warn!("Menu: schedule {} is gone; the edit is dropped", index);
            return;
        };

        self.command_sender
            .send(MachineCommand::UpdateScheduleItem(index, apply_schedule_change(&stored, change)))
            .await;
        // Re-read on the next entry: the command goes to the controller, which owns the store.
        self.menu_schedules = None;
    }


    pub async fn task(&mut self) {
        self.ui_status_sender.send(self.status.clone()).await;

        loop {
            // An injected event, if one is owed, before waiting for a physical one.
            //
            // Rotation is spent before presses so that an Activate sent during a turn acts
            // on the row the turn arrived at, rather than on the one it started from.
            let event = if self.pending_rotation != 0 {
                let direction = if self.pending_rotation > 0 {
                    Direction::Clockwise
                } else {
                    Direction::CounterClockwise
                };
                self.pending_rotation -= self.pending_rotation.signum();
                RotaryEvent::Rotation(direction)
            } else if self.pending_presses > 0 {
                self.pending_presses -= 1;
                RotaryEvent::Press
            } else {
                // Nested rather than a `select5`, which embassy does not have. The four
                // original sources keep their shape so that this reads as "the encoder, or
                // an injected command" rather than as five equals.
                match select(
                    select4(
                        self.rotary.read(),
                        self.button.wait_for_falling_edge(),
                        self.status_receiver.next_message_pure(),
                        self.configuration_receiver.next_message_pure(),
                    ),
                    self.input_receiver.receive(),
                )
                .await
                {
                    Either::First(Either4::First(direction)) => RotaryEvent::Rotation(direction),
                    Either::First(Either4::Second(_)) => RotaryEvent::Press,
                    Either::First(Either4::Third(status)) => RotaryEvent::Status(status),
                    Either::First(Either4::Fourth(configuration)) => {
                        RotaryEvent::Configuration(configuration)
                    }
                    Either::Second(command) => {
                        info!("Input command: {:?}", command);
                        match command {
                            // Physical, not semantic: `Increment` is a clockwise detent
                            // because that is the gesture it stands for, and what clockwise
                            // then *means* is each screen's business -- the same question
                            // the encoder itself asks. Note this firmware's polarity is not
                            // uniform across screens; that is pre-existing, and a dial
                            // inherits it exactly as a hand on the knob does.
                            InputCommand::Increment(steps) => {
                                self.pending_rotation += steps as i32
                            }
                            InputCommand::Decrement(steps) => {
                                self.pending_rotation -= steps as i32
                            }
                            InputCommand::Activate => {
                                self.pending_presses = self.pending_presses.saturating_add(1)
                            }
                            // The encoder has one falling edge and no hold gesture, so this
                            // machine has no "back" and no separate "open the menu" -- a
                            // press already enters the menu from idle. Ignored rather than
                            // approximated: inventing a gesture the physical control does
                            // not have would give the dial a UI the knob cannot reach.
                            InputCommand::Return | InputCommand::Menu => {
                                info!("Input: ignored, this machine has no such gesture")
                            }
                            InputCommand::Custom(index) => {
                                info!("Input: custom {} is not bound to anything", index)
                            }
                        }
                        continue;
                    }
                }
            };

            match event {
                RotaryEvent::Rotation(direction) => {
                    // Rotary encoder was turned
                // One mapping for the whole menu, at the top, rather than a `match direction`
                // inside every screen. That is what takes the RP2350 HAL out of the UI logic
                // -- `Direction` is `embassy_rp`'s. What this encoder reports as `Clockwise` is
                // "previous": row up, value down. That is what the per-screen code did before
                // it, lists and editors alike.
                if self.menu_open() {
                    let intent = match direction {
                        Direction::Clockwise => MenuIntent::Previous,
                        Direction::CounterClockwise => MenuIntent::Next,
                    };
                    self.drive_menu(intent).await;
                    self.ui_status_sender.send(self.status.clone()).await;
                    continue;
                }

                match &mut self.status.state {
                    UIState::Idle(substate) => {
                        *substate = match direction {
                            Direction::Clockwise => substate.rotate_counterclockwise(),
                            Direction::CounterClockwise => substate.rotate_clockwise(),
                        };
                    }
                    UIState::ManualBrew => {
                        // Adjust the target for the current control mode
                        let increment = match direction {
                            Direction::CounterClockwise => true,  // CounterClockwise increments
                            Direction::Clockwise => false,        // Clockwise decrements
                        };

                        self.status.free_brew.adjust(increment);

                        // Send command to update the group brew control target
                        let (mode, values) = self.status.free_brew.to_command();
                        self.command_sender.send(
                            MachineCommand::SetGroupBrewControlTarget(SingleGroup.as_index(), mode, values)
                        ).await;
                    }
                    _ => {}
                }

                self.ui_status_sender.send(self.status.clone()).await;
                }
                RotaryEvent::Press => {
                    // Button was pressed
                //
                // The menu is one state now, and one press means one thing in it. Everything
                // below is the screens that are not menus.
                if self.menu_open() {
                    self.drive_menu(MenuIntent::Activate).await;
                    self.ui_status_sender.send(self.status.clone()).await;
                    // The button's debounce, the same lockout as at the end of this arm:
                    // the next falling edge is not waited for until it has passed.
                    Timer::after_millis(300).await;
                    continue;
                }

                match &self.status.state {
                    UIState::Idle(substate) => {
                        match substate {
                            // The two soft buttons are this panel's way in. `Routines` lands
                            // one press deep, keeping its old reach; the other used to say
                            // `Settings` and now says `Menu`, because behind it is the whole
                            // shared tree rather than one list.
                            IdleSubState::RoutineMenuSelected => {
                                self.open_menu(MenuId::Routines).await;
                            }
                            IdleSubState::SettingsMenuSelected => {
                                self.open_menu(MenuId::Root).await;
                            }
                            // Nothing selected, and the machine is not on: the press turns
                            // it on.
                            //
                            // This is the only way out of "Machine Off" from the front of
                            // the machine. Without it the mode could be left but never
                            // returned to without a browser or a debug link, on a screen
                            // whose entire content is the word "Off" -- and the press was
                            // doing nothing at all, so there was nothing to discover.
                            //
                            // `PowerSaveStandby` is included for the same reason: it renders
                            // the same kind of dead-end screen, and the same press is the
                            // obvious way out of it.
                            IdleSubState::NoMenuItemSelected
                                if self.current_status.mode != MachineMode::On =>
                            {
                                let _ = self
                                    .command_sender
                                    .try_send(MachineCommand::SetMachineMode(MachineMode::On));
                            }
                            // Nothing selected on a machine that is already on. Left alone
                            // deliberately: the symmetric "press to turn off" would fire on
                            // the same press a user makes to dismiss the idle screen, and
                            // switching a machine off mid-session is not something to do by
                            // accident. Turning off stays in the settings menu.
                            _ => {}
                        }
                    }
                    UIState::ManualBrew => {
                        // Sync the targets to the measurements before switching, so the
                        // incoming PID starts with ~0 error. Half of bumpless transfer; the
                        // other half seeds the integral in the controller. See
                        // `variegated_controller_lib::pump_transfer`.
                        if let Some(group_status) = self.current_status.get_group_status(SingleGroup.as_index()) {
                            self.status
                                .free_brew
                                .sync_from(&FreeBrewMeasurements::from_group_status(group_status));
                        }

                        self.status.free_brew.advance_mode();

                        // Send command to update the group brew control target with new mode
                        let (mode, values) = self.status.free_brew.to_command();
                        self.command_sender.send(
                            MachineCommand::SetGroupBrewControlTarget(SingleGroup.as_index(), mode, values)
                        ).await;
                    }
                    UIState::RoutineExecution => {
                        // Take the routine over rather than cancel it: the brew carries on
                        // under the knob, at the duty the pump is at. The way out of a
                        // routine that has gone wrong mid-shot without losing the shot; the
                        // knob down to zero, or the brew switch, still ends it.
                        //
                        // Seeded here rather than by the auto-entry below, which needs an edge
                        // into brewing that a takeover does not have -- and which would open
                        // at zero duty if it fired.
                        let measured = self
                            .current_status
                            .get_group_status(SingleGroup.as_index())
                            .map(FreeBrewMeasurements::from_group_status)
                            .unwrap_or_default();
                        self.status.free_brew = FreeBrewState::for_takeover(&measured);
                        self.command_sender.send(MachineCommand::TakeOverRoutine).await;
                        self.status.state = UIState::ManualBrew;
                    }
                    _ => {
                        self.status.state = UIState::Idle(IdleSubState::NoMenuItemSelected);
                    }
                }
                self.ui_status_sender.send(self.status.clone()).await;

                Timer::after_millis(300).await;
                }
                RotaryEvent::Status(status_update) => {
                    // Status update received - handle automatic UI switching
                    self.current_status = status_update;
                    
                    // Get current brewing state
                    let current_brewing = self.current_status
                        .get_group_status(SingleGroup.as_index())
                        .map_or(false, |s| s.is_brewing);

                    let routine_running = self.current_status.routine_execution.is_some();

                    // Handle automatic UI switching for Manual Brew entry
                    if !self.previous_brewing_state && current_brewing && 
                       !routine_running &&
                       !matches!(self.status.state, UIState::ManualBrew | UIState::RoutineExecution) {
                        warn!("Switching to Manual Brew mode due to brewing start");
                        // Brewing just started, no routine running, switch to Manual Brew
                        self.status.state = UIState::ManualBrew;
                        self.status.free_brew = FreeBrewState::default();

                        // Set group control target to safe default (duty cycle 0 = Off)
                        let (mode, values) = self.status.free_brew.to_command();
                        self.command_sender.send(
                            MachineCommand::SetGroupBrewControlTarget(SingleGroup.as_index(), mode, values)
                        ).await;
                        
                        self.ui_status_sender.send(self.status.clone()).await;
                    }
                    
                    // Handle automatic UI switching for Manual Brew exit
                    else if self.previous_brewing_state && !current_brewing &&
                            matches!(self.status.state, UIState::ManualBrew) &&
                            !routine_running {
                        warn!("Switching from Manual Brew mode due to brewing stop");

                        // Brewing just stopped, currently in Manual Brew, no routine running, return to idle
                        self.status.state = UIState::Idle(IdleSubState::NoMenuItemSelected);
                        self.ui_status_sender.send(self.status.clone()).await;
                    }

                    // Update previous brewing state for next iteration
                    self.previous_brewing_state = current_brewing;

                    // A service screen's toggle and levels change without a press -- a fill
                    // stopped by the controller, the machine switched on, the tank running
                    // dry -- and the renderer only sees what is published. Re-resolve while a
                    // menu is open, and send only when the screen actually changed, so the ten
                    // statuses a second do not each wake the display.
                    if let Some(action) = self.service_action_receiver.try_changed() {
                        self.service_action = action;
                    }
                    if self.menu_open() && matches!(self.menu.top(), Some(MenuId::ServiceScreen(_))) {
                        let before = match &self.status.state {
                            UIState::Menu(screen) => Some(screen.clone()),
                            _ => None,
                        };
                        self.publish_menu_screen();
                        let changed = matches!(
                            &self.status.state,
                            UIState::Menu(screen) if before.as_ref() != Some(screen)
                        );
                        if changed {
                            self.ui_status_sender.send(self.status.clone()).await;
                        }
                    }
                }
                RotaryEvent::Configuration(configuration_update) => {
                    // Configuration update received - store the latest configuration
                    self.current_configuration = Some(configuration_update);
                    info!("Configuration updated");
                }
            }
        }
    }
}