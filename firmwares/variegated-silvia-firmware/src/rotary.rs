use defmt::{info, warn, Format};
use embassy_futures::select::{select, select4, Either, Either4};
use embassy_rp::peripherals::PIO0;
use embassy_rp::pio_programs::rotary_encoder::{Direction, PioEncoder};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
// The controller's channel family; see the note on `COMMAND_CHANNEL` in `main.rs`.
use variegated_hal::SyncSendRawMutex;
use embassy_sync::channel::Sender;
use embassy_time::{Instant, Timer};
use embedded_hal::digital::InputPin;
use embedded_hal_async::digital::Wait;
use variegated_controller_types::panel::PanelOrigin;
use variegated_controller_types::{
    Configuration, InputCommand, MachineCommand, MachineMode, ServiceAction, Status,
};
use crate::{RoutineRepository, StatusSubscriber, ConfigurationSubscriber};
use variegated_machine_menu::{apply_schedule_change, routine_rows, schedule_rows, FreeBrewState};
use variegated_menu_content::machine::MenuIntent;
use variegated_menu_content::panel::PanelHost;
use variegated_menu_content::tree::{ExternalScreen, MenuContext, MenuFetch, MenuId};
use variegated_menu_content::{MenuProfile, OwnedMenuScreen};
use variegated_controller_types::SingleGroupControllerGroups::SingleGroup;
use variegated_controller_lib::routine::RoutineRepository as RoutineRepositoryTrait;
use variegated_controller_lib::schedule::{schedule_at, ScheduleStore as ScheduleStoreTrait};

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
/// and their own renderer. They are now one [`PanelHost`], which is the same one the GS3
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
    /// Not the [`PanelHost`]: that stays on the input task, which is the only thing that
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
    /// The free brew's control mode and its targets, for drawing: a copy of the
    /// [`PanelHost`]'s, which owns them and seeds them from the controller when a brew starts.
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
    /// The latest `Status`, for what the idle screen's press and the menu's Wi-Fi row read.
    current_status: Status,
    /// The menu, its fetched lists, the free brew and the busy guard: the same host the GS3
    /// drives, host-tested in `variegated-menu-content`.
    ///
    /// **The only copy of where the user is**, and it never leaves this task. What the
    /// renderer gets is the resolved screen on [`UIState::Menu`]; see the note there. This
    /// task's part is the async half the host cannot do: the store and repository locks.
    host: PanelHost,
    /// Where the schedule rows come from, and where a time or an enable goes back to.
    ///
    /// `UpdateScheduleItem` replaces the stored item wholesale, so committing an edit needs
    /// the schedule's day set, date, `once` flag and actions -- which only the store has.
    schedule_store: &'static crate::ScheduleStoreMutex,
    /// The service operation the controller publishes as running.
    service_action_receiver: embassy_sync::watch::Receiver<
        'a,
        SyncSendRawMutex,
        Option<ServiceAction>,
        { variegated_controller_lib::command::service::SERVICE_ACTION_WATCH_RECEIVERS },
    >,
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
            // No layout: the encoder is not a button panel, and turns and presses are mapped
            // to intents here. The origin bound is never read -- this profile offers no trim.
            host: PanelHost::new(Self::PANEL, None, PanelOrigin::default()),
            schedule_store,
            service_action_receiver,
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
        self.host.menu().is_open()
    }

    /// The time the host is clocked in.
    fn now_ms() -> u64 {
        Instant::now().as_millis()
    }

    /// Open the menu at `root`, fetch what it needs, and show it. Refused while the machine
    /// is brewing, dispensing or running a routine -- see [`PanelHost::open_menu`].
    async fn open_menu(&mut self, root: MenuId) {
        if !self.host.open_menu(root) {
            info!("Menu: not opened, the machine is busy");
            return;
        }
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
        let ssid = MenuContext::wifi_ssid(&self.current_status);
        if let Some(screen) = self.host.menu_screen() {
            self.status.state = UIState::Menu(screen.to_owned(self.host.menu_context(), ssid));
        }
    }

    /// Re-resolve the open menu, and publish it only if it changed.
    ///
    /// For what changes a screen without a press -- a fill stopped by the controller, the
    /// machine switched on, the tank running dry, the Wi-Fi row's "..." settling -- because the
    /// renderer only sees what is published. Compared so that ten statuses a second do not
    /// each wake the display.
    async fn republish_menu_screen(&mut self) {
        if !self.menu_open() {
            return;
        }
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
            self.send_ui_status().await;
        }
    }

    /// Publish what the renderer draws, with the host's free-brew targets copied in.
    async fn send_ui_status(&mut self) {
        self.status.free_brew = *self.host.free_brew();
        self.ui_status_sender.send(self.status.clone()).await;
    }

    /// Send what the host asked for, in order.
    async fn send_all(&mut self, commands: impl IntoIterator<Item = MachineCommand>) {
        for command in commands {
            self.command_sender.send(command).await;
        }
    }

    /// Fetch whatever the open menu is missing. Nothing is asked for while the menu is shut,
    /// and the host has dropped what was fetched for it when it closed.
    async fn pump_menu_fetches(&mut self) {
        // Latched from the same static the display task reads, and only while a menu is open:
        // taking that lock on every loop iteration would put it in the input path for nothing.
        if self.host.wants_definition() {
            self.host.set_machine_definition(*crate::MACHINE_DEFINITION_REF.lock().await);
        }

        // Fetched when the menu asks and held until it closes, rather than rebuilt per
        // iteration: the repository is RAM-cached after its first load, but the ESP transceiver
        // holds its lock for the length of a chunked routine read, and stalling the input loop
        // behind that would make the knob unresponsive.
        match self.host.pending_fetch() {
            Some(MenuFetch::Routines) => {
                let mut repo = self.routine_repository.lock().await;
                let rows = {
                    let capabilities = self.host.capabilities();
                    routine_rows(
                        repo.iterate_routines_with_indices().await,
                        variegated_menu_content::tree::LIST_FUNCTION_ROUTINES,
                        |routine| capabilities.routine_runnable(routine),
                    )
                };
                drop(repo);
                self.host.provide_routines(rows);
            }
            Some(MenuFetch::Routine(index)) => {
                let mut repo = self.routine_repository.lock().await;
                let routine = repo.get_routine(index).await.cloned();
                drop(repo);
                self.host.provide_routine(index, routine);
            }
            None => {}
        }

        if self.host.needs_schedules() {
            let mut store = self.schedule_store.lock().await;
            // With indices: the storage index is what `UpdateScheduleItem` names, and it is
            // sparse -- `add_schedule` fills holes left by `remove_schedule` -- so a row's
            // position in the list is not the index it is stored under.
            let rows = schedule_rows(store.iterate_schedules_with_indices().await);
            drop(store);
            self.host.provide_schedules(rows);
        }
    }

    /// Hand one intent to the menu and carry out what it asks for.
    async fn drive_menu(&mut self, intent: MenuIntent) {
        let commands = self.host.drive_menu(intent, Self::now_ms());

        if !self.menu_open() {
            self.status.state = UIState::Idle(IdleSubState::NoMenuItemSelected);
        }
        // The pump under the knob. The menu has closed over it, so this is what actually
        // selects the screen.
        if let Some(ExternalScreen::FreeBrew) = self.host.take_handover() {
            self.status.state = UIState::ManualBrew;
        }
        // A routine started from the menu gets the screen that shows it running, rather than
        // dropping the user back on idle with a machine that has started pumping.
        if commands.iter().any(|command| matches!(command, MachineCommand::RunRoutine(..))) {
            self.status.state = UIState::RoutineExecution;
        }
        self.send_all(commands).await;
        if let Some(refusal) = self.host.take_refusal() {
            info!("Menu: refused, {:?}", refusal);
        }

        self.resolve_pending_schedule_change().await;
        self.refresh_menu().await;
    }

    /// Turn a deferred schedule edit into the command that rewrites the stored item.
    ///
    /// Resolved here rather than where it was asked for, because `UpdateScheduleItem` replaces
    /// the item wholesale and building it needs the stored one -- behind an async lock the
    /// press path must not take.
    async fn resolve_pending_schedule_change(&mut self) {
        let Some((index, change)) = self.host.take_pending_schedule_change() else { return };

        // Against the store rather than a cached row -- see `schedule_at`.
        let stored = schedule_at(&mut *self.schedule_store.lock().await, index).await;
        let Some(stored) = stored else {
            warn!("Menu: schedule {} is gone; the edit is dropped", index);
            return;
        };

        self.command_sender
            .send(MachineCommand::UpdateScheduleItem(index, apply_schedule_change(&stored, change)))
            .await;
        // The row reads the new value now rather than when the menu is next entered: the
        // controller owns the store and republishes nothing this panel reads.
        self.host.apply_schedule_change_locally(index, change);
    }


    pub async fn task(&mut self) {
        self.send_ui_status().await;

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
                    self.send_ui_status().await;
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

                        let command = self.host.adjust_free_brew(increment);
                        self.command_sender.send(command).await;
                    }
                    _ => {}
                }

                self.send_ui_status().await;
                }
                RotaryEvent::Press => {
                    // Button was pressed
                //
                // The menu is one state now, and one press means one thing in it. Everything
                // below is the screens that are not menus.
                if self.menu_open() {
                    self.drive_menu(MenuIntent::Activate).await;
                    self.send_ui_status().await;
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
                        // Bumpless: the host syncs the targets to the measurements before
                        // switching. See `PanelHost::advance_free_brew_mode`.
                        let command = self.host.advance_free_brew_mode();
                        self.command_sender.send(command).await;
                    }
                    UIState::RoutineExecution => {
                        // Take the routine over rather than cancel it: the brew carries on
                        // under the knob, at the duty the pump is at. The way out of a
                        // routine that has gone wrong mid-shot without losing the shot; the
                        // knob down to zero, or the brew switch, still ends it.
                        //
                        // The host seeds the free brew, rather than the auto-entry below, which
                        // needs an edge into brewing that a takeover does not have -- and which
                        // would open at zero duty if it fired.
                        let command = self.host.take_over_routine();
                        self.command_sender.send(command).await;
                        self.status.state = UIState::ManualBrew;
                    }
                    _ => {
                        self.status.state = UIState::Idle(IdleSubState::NoMenuItemSelected);
                    }
                }
                self.send_ui_status().await;

                Timer::after_millis(300).await;
                }
                RotaryEvent::Status(status_update) => {
                    // Status update received - handle automatic UI switching
                    let now_ms = Self::now_ms();
                    self.host.update_status(&status_update, now_ms);
                    self.current_status = status_update;

                    // The host closes the menu when the machine becomes busy underneath it --
                    // a schedule or the web starting a routine, the brew switch thrown. A
                    // service screen closed that way leaves its stop to send.
                    if let Some(command) = self.host.take_pending_command() {
                        self.command_sender.send(command).await;
                    }
                    if matches!(self.status.state, UIState::Menu(_)) && !self.menu_open() {
                        self.status.state = UIState::Idle(IdleSubState::NoMenuItemSelected);
                        self.send_ui_status().await;
                    }

                    // Get current brewing state
                    let current_brewing = self.current_status
                        .get_group_status(SingleGroup.as_index())
                        .map_or(false, |s| s.is_brewing);

                    let routine_running = self.current_status.routine_execution.is_some();

                    // Handle automatic UI switching for Manual Brew entry. Nothing is sent:
                    // the host has seeded the free brew from what the controller is set to.
                    if !self.previous_brewing_state && current_brewing &&
                       !routine_running &&
                       !matches!(self.status.state, UIState::ManualBrew | UIState::RoutineExecution) {
                        warn!("Switching to Manual Brew mode due to brewing start");
                        self.status.state = UIState::ManualBrew;
                        self.send_ui_status().await;
                    }

                    // Handle automatic UI switching for Manual Brew exit
                    else if self.previous_brewing_state && !current_brewing &&
                            matches!(self.status.state, UIState::ManualBrew) &&
                            !routine_running {
                        warn!("Switching from Manual Brew mode due to brewing stop");

                        // Brewing just stopped, currently in Manual Brew, no routine running, return to idle
                        self.status.state = UIState::Idle(IdleSubState::NoMenuItemSelected);
                        self.send_ui_status().await;
                    }

                    // Update previous brewing state for next iteration
                    self.previous_brewing_state = current_brewing;

                    // The host re-seeds the free brew from the controller on every edge into
                    // brewing, including one under a ManualBrew screen the menu already opened
                    // -- where neither branch above publishes. Without this the screen would
                    // show the old targets until the knob moved.
                    if matches!(self.status.state, UIState::ManualBrew)
                        && *self.host.free_brew() != self.status.free_brew
                    {
                        self.send_ui_status().await;
                    }

                    if let Some(action) = self.service_action_receiver.try_changed() {
                        self.host.set_service_action(action);
                    }
                    // Time-driven, at the status rate: the provisioning request's deadline,
                    // for when no `Status` ever reports the radio changing. This panel has no
                    // holds, so that is all it can return.
                    let commands = self.host.tick(now_ms);
                    self.send_all(commands).await;
                    self.republish_menu_screen().await;
                }
                RotaryEvent::Configuration(configuration_update) => {
                    // Configuration update received - hand it to the menu
                    self.host.update_configuration(&configuration_update);
                    info!("Configuration updated");
                }
            }
        }
    }
}