//! Where the user is in the menu, and what a press does about it.
//!
//! # Why this is a separate thing from the task that drives it
//!
//! All of this lived in the GS3's `buttons.rs`, interleaved with the power chord, the dose
//! popup, the busy guard and an MCP23017. None of it could be tested, because that crate sets
//! `test = false` and depends on `embassy-rp` -- so "does Back always get you out" was a
//! question answered by pressing Back on a machine.
//!
//! [`MenuMachine::handle`] is **pure**: no clock, no channel, no lock, no `await`. It takes an
//! intent and the data, mutates its own three fields, and *names* everything else it wants
//! done. The host does those things, which is what it was already doing -- `handle_event`
//! already returned commands rather than sending them. What changes is that the deciding
//! moved somewhere it can be walked.
//!
//! # Why effects, rather than doing it here
//!
//! Four things a press can cause cannot happen in a synchronous function that owns no
//! hardware: a flash write (behind an async mutex), a schedule rewrite (needs the stored item,
//! behind the same mutex), arming a timeout (needs a clock), and dropping a cached `Routine`
//! (the host fetched it). Each was already deferred through a dirty flag or a pending field
//! polled by the task loop. [`MenuEffect`] is the same deferral, said out loud -- which turns
//! "confirming the trim writes flash exactly once" from a thing you check by reading the loop
//! into a thing a test asserts.

use variegated_controller_types::panel::PanelOrigin;
use variegated_controller_types::routines::core::Routine;
use variegated_controller_types::{MachineCommand, RoutineIndex, ShotAnnotationKey};
use variegated_machine_menu::{parameter_adjustable, ParameterValues, ScheduleChange};

use crate::profile::{EditorAction, MenuProfile};
use crate::rows::{geometry_for, resolve, rows, RowRef};
use crate::tree::{
    activate, activate_hold, confirm_editor, DataPointSwitch, EditorState, ExternalScreen, Menu,
    MenuActivation, MenuContext, MenuData, MenuId, MenuItemKind, MenuKind, MenuRow,
};

/// What a control meant, in the menu's own vocabulary.
///
/// Its own enum rather than `InputCommand`, which is a **wire format**: append-only by its own
/// doc comment, crossing the UART between two separately-flashed binaries and read by the
/// schema exporter and `variegated-cli`. Adding a menu gesture must not be a wire-format
/// change, and a wire-format change must not silently mean something new in a menu.
///
/// It is also a different vocabulary in two places. `Increment(u8)` carries a step count the
/// menu never wants -- one detent is one row -- and the link's batching is spent before it
/// gets here. And a **hold** is not in `InputCommand` at all, because the Silvia's encoder has
/// a single falling edge and no gesture to hang one on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum MenuIntent {
    /// Row above, value down, earlier clock field value.
    Previous,
    /// Row below, value up.
    Next,
    /// Select, confirm, enter.
    Activate,
    /// Select, held. Never arrives on a panel whose [`MenuProfile::holds`] is false.
    ActivateHold,
    /// Back one level. On a panel with no back control this never arrives: leaving is a
    /// [`RowRef::Back`] row, and pressing it is an ordinary [`Self::Activate`].
    Back,
    /// Back, held. The only way out of [`MenuId::ButtonTest`], which takes every short press as
    /// a button to show; nothing anywhere else. Never arrives on a panel whose
    /// [`MenuProfile::holds`] is false.
    BackHold,
    /// Open the menu at this screen. Refused if one is already open.
    Open(MenuId),
    /// Leave entirely, from any depth.
    Close,
}

/// Why a press did nothing.
///
/// Carried rather than logged here, so the log line stays in the firmware where `defmt` is.
/// Two `defmt::info!` calls in the old code recorded exactly this, and a menu that refuses
/// silently is a class of field diagnostic that goes quiet.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Refusal {
    /// The row said `n/a` or `sens` before it was pressed.
    RowUnavailable,
    /// The stack is full. Only reachable if `MENU_MAX_DEPTH` stops matching the deepest path,
    /// and it reads on the panel as a button that does nothing -- so it is named rather than
    /// dropped.
    StackFull,
    /// A menu was already open.
    AlreadyOpen,
}

/// A panel-local setting the host owns and must write to its own flash key.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PanelSetting {
    /// The trim's horizontal axis, in pixels.
    OriginX(u8),
    /// The trim's vertical axis, in pixels.
    OriginY(u8),
    /// One of the optional data points, flipped.
    DataPoint(DataPointSwitch),
}

/// Something only the host can do, named rather than done.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum MenuEffect {
    /// The menu closed. The host drops what it fetched for it.
    Closed,
    /// A parameter context was left. The host drops the `Routine` it cached for it.
    ///
    /// Separate from [`Self::Closed`] because the menu is still open: the user went back to
    /// the routine list, and re-entering must start from the routine's own defaults rather
    /// than from a screen that looks identical on two visits and runs different numbers.
    DroppedRoutine,
    /// Apply and persist a panel-local setting.
    ///
    /// An **edge**, replacing a dirty flag the task loop polled. That is what makes "confirming
    /// the trim writes it exactly once" a thing a test can assert.
    Persist(PanelSetting),
    /// Rewrite one stored schedule.
    ///
    /// The host reads the item under its async lock and applies
    /// `variegated_machine_menu::apply_schedule_change`. `index` is the **storage** index and
    /// is sparse -- never a row position. `UpdateScheduleItem` replaces the item whole, so a
    /// wrong index destroys another schedule's day set and actions.
    UpdateSchedule {
        /// The storage index.
        index: u32,
        /// What to change about it.
        change: ScheduleChange,
    },
    /// A provisioning command went out. The host arms its own timeout, because the value
    /// column reads "..." until `Status` catches up and that needs a clock.
    WifiWindowRequested,
    /// Show a screen the menu does not own. Arrives after [`Self::Closed`].
    OpenExternal(ExternalScreen),
    /// Nothing happened, and why.
    Refused(Refusal),
}

/// The most effects one intent can produce.
///
/// Two in practice -- closing plus a command, or persisting plus leaving a context -- and
/// three for headroom. A test pins it, so a fourth is a compile-time decision rather than a
/// silent drop.
pub const MAX_EFFECTS: usize = 3;

/// What a press did.
///
/// `command` is outside the effect list on purpose. `MachineCommand` is `Clone`, not `Copy`,
/// and its widest variant carries an `FnvIndexMap` plus a `String<32>`; in a
/// `heapless::Vec<_, 3>` that cost would triple for a slot never used twice. Returning it by
/// value is what `check_long_hold` already did.
///
/// At most one, and that is not an accident of this type: every menu path in the GS3's button
/// handler returned either nothing or a single command.
///
/// No `Debug`: `MachineCommand` has none, and giving it one would put a `core::fmt` formatter
/// impl for a hundred-variant enum into both firmwares to make a test message prettier. The
/// tests match on the command instead, which is what they should be doing anyway.
#[derive(Default)]
pub struct MenuOutcome {
    /// What to send, if anything.
    pub command: Option<MachineCommand>,
    /// What the host must do, in order. [`MenuEffect::Closed`] precedes a command, which is
    /// what preserves close-then-send.
    pub effects: heapless::Vec<MenuEffect, MAX_EFFECTS>,
}

impl MenuOutcome {
    /// Nothing happened and nothing needs doing.
    fn nothing() -> Self {
        Self::default()
    }

    /// Nothing happened, and here is why.
    fn refused(refusal: Refusal) -> Self {
        let mut out = Self::default();
        let _ = out.effects.push(MenuEffect::Refused(refusal));
        out
    }

    fn with(mut self, effect: MenuEffect) -> Self {
        let _ = self.effects.push(effect);
        self
    }

    fn sending(mut self, command: MachineCommand) -> Self {
        // One command per outcome. Leaving a service screen already carries the stop, so a path
        // that closed from one *and* sent something would drop it silently.
        debug_assert!(self.command.is_none(), "an outcome carries at most one command");
        self.command = Some(command);
        self
    }

    /// The stop a service screen sends when it is left, if `left` is one.
    fn leaving(mut self, left: Option<MenuId>) -> Self {
        if let Some(MenuId::ServiceScreen(_)) = left {
            self.command = Some(MachineCommand::SetServiceAction(None));
        }
        self
    }
}

/// Where the user is in the menu, and what is half-edited.
///
/// `Copy` and free of clocks, channels and pixels, because it *is* the payload the GS3
/// publishes to its two display tasks.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct MenuMachine {
    stack: Menu,
    editor: Option<EditorState>,
    values: ParameterValues,
}

impl MenuMachine {
    /// Nothing open.
    pub fn closed() -> Self {
        Self::default()
    }

    /// Whether any menu is open.
    pub fn is_open(&self) -> bool {
        self.stack.is_open()
    }

    /// Where the user is, for a renderer and for the published snapshot.
    pub fn stack(&self) -> Menu {
        self.stack
    }

    /// What is being edited, when the top frame is an editor.
    pub const fn editor(&self) -> Option<EditorState> {
        self.editor
    }

    /// What has been dialled into the open routine's parameters.
    pub const fn values(&self) -> ParameterValues {
        self.values
    }

    /// Which screen is showing.
    pub fn top(&self) -> Option<MenuId> {
        self.stack.top().map(|frame| frame.id)
    }

    /// Where the selection sits on the screen that is showing.
    pub fn selected(&self) -> usize {
        self.stack.top().map_or(0, |frame| frame.nav.selected())
    }

    /// Replace the dialled parameters wholesale, when a routine has just been fetched.
    ///
    /// Seeding is the host's, because it comes from the routine's own defaults and from the
    /// pending shot annotations, neither of which the menu sees.
    pub fn seed_values(&mut self, values: ParameterValues) {
        self.values = values;
    }

    /// Set a parameter that was captured from outside the menu.
    ///
    /// The dose the panel's hold gesture reads goes through here. An editor already open on
    /// that very parameter is reset too: last change wins, and a capture is the later change,
    /// so leaving the editor showing the old number would mean confirming it silently undid
    /// the capture.
    pub fn set_parameter(&mut self, position: usize, value: f32, editor: EditorState) {
        self.values.set(position, value);
        if let Some(MenuId::EditParameter { position: editing, .. }) = self.top() {
            if editing as usize == position {
                self.editor = Some(editor);
            }
        }
    }

    /// Seed the parameters of a routine the host has just fetched: its defaults, and the
    /// pending dose in any parameter linked to it.
    ///
    /// That is what makes "capture a dose, then open the routine" show the captured dose rather
    /// than the default. `None` for a routine that has gone -- deleted over HTTP while its
    /// screen was open -- leaves nothing seeded, which is the honest rendering of it.
    pub fn seed_routine(&mut self, routine: Option<&Routine>, dose: Option<f32>) {
        self.values = routine.map(ParameterValues::from_defaults).unwrap_or_default();
        if let (Some(routine), Some(dose)) = (routine, dose) {
            self.apply_dose(routine, dose);
        }
    }

    /// Write a dose into every parameter of `routine` linked to it.
    ///
    /// For a dose captured while the screen is already open, as well as at seeding. The host
    /// calls this on a *change* of dose, not on its presence: a `Status` carries the same dose
    /// ten times a second, and re-applying it would make a hand-dialled value uneditable.
    ///
    /// Positional, because `ParameterValues` is: the position in `routine.parameters()`, not
    /// `RoutineParameter::index`. Confusing the two has been a real bug before.
    pub fn apply_dose(&mut self, routine: &Routine, dose: f32) {
        for (position, parameter) in routine.parameters().iter().enumerate() {
            if parameter.linked_attribute.as_ref() == Some(&ShotAnnotationKey::DoseWeight) {
                self.set_parameter(
                    position,
                    dose,
                    EditorState::Number(parameter_adjustable(parameter, dose)),
                );
            }
        }
    }

    /// Open the menu at `root`, refusing if one is already open.
    ///
    /// Separate from [`Self::handle`] because opening and closing are the two intents that
    /// need no data -- and the host reaches for them from places that have none, such as a
    /// busy guard noticing the machine started brewing underneath an open menu.
    ///
    /// The busy gate itself stays with the host: it is a fact about the machine rather than
    /// about the menu, and the menu has no way to learn it.
    pub fn handle_open(&mut self, root: MenuId) -> MenuOutcome {
        if self.stack.is_open() {
            return MenuOutcome::refused(Refusal::AlreadyOpen);
        }
        self.stack = Menu::open(root);
        MenuOutcome::nothing()
    }

    /// Leave entirely, from any depth. Nothing to do if nothing is open.
    pub fn handle_close(&mut self) -> MenuOutcome {
        if !self.stack.is_open() {
            return MenuOutcome::nothing();
        }
        self.close()
    }

    /// Handle one press. Pure: nothing here waits, locks or writes.
    pub fn handle(
        &mut self,
        intent: MenuIntent,
        data: &MenuData<'_>,
        ctx: &MenuContext,
        profile: &MenuProfile,
    ) -> MenuOutcome {
        match intent {
            MenuIntent::Open(root) => self.handle_open(root),
            MenuIntent::Close => self.handle_close(),
            _ => {
                let Some(id) = self.top() else { return MenuOutcome::nothing() };
                match id.kind() {
                    MenuKind::List => self.handle_list(intent, id, data, ctx, profile),
                    MenuKind::NumberEditor => self.handle_number(intent, id, ctx, profile),
                    MenuKind::TimeEditor => self.handle_time(intent, id, profile),
                    MenuKind::ButtonTest => match intent {
                        MenuIntent::BackHold => self.pop(),
                        _ => MenuOutcome::nothing(),
                    },
                }
            }
        }
    }

    /// A list frame: previous and next move the selection.
    fn handle_list(
        &mut self,
        intent: MenuIntent,
        id: MenuId,
        data: &MenuData<'_>,
        ctx: &MenuContext,
        profile: &MenuProfile,
    ) -> MenuOutcome {
        let set = rows(id, data, profile);
        let geo = geometry_for(&set, profile);

        match intent {
            MenuIntent::Previous => {
                if let Some(frame) = self.stack.top_mut() {
                    frame.nav.up(geo);
                }
                MenuOutcome::nothing()
            }
            MenuIntent::Next => {
                if let Some(frame) = self.stack.top_mut() {
                    frame.nav.down(geo);
                }
                MenuOutcome::nothing()
            }
            MenuIntent::Back => self.pop(),
            MenuIntent::Activate | MenuIntent::ActivateHold => {
                let selected = self.selected();
                // The parameter screen saturates on purpose -- see `tree::row`. Everywhere
                // else a selection past the end is a list that changed underneath, and doing
                // nothing is the right answer.
                let index = match id {
                    MenuId::RoutineParameters(_) => selected.min(set.len().saturating_sub(1)),
                    _ => selected,
                };
                let Some(&reference) = set.get(index) else { return MenuOutcome::nothing() };

                // The back row is a row on panels that have one, and pressing it pops. It
                // resolves to no `MenuRow`, because what it draws is the panel's glyph.
                if reference == RowRef::Back {
                    return self.pop();
                }

                let Some(row) = resolve(reference, id, data) else {
                    return MenuOutcome::nothing();
                };
                let is_wifi = matches!(
                    &row,
                    MenuRow::Item(item) if item.kind == MenuItemKind::WifiProvisioning
                );
                let held = intent == MenuIntent::ActivateHold;
                let activation =
                    if held { activate_hold(&row, ctx) } else { activate(&row, ctx) };
                self.apply(activation, data, is_wifi, held)
            }
            MenuIntent::BackHold | MenuIntent::Open(_) | MenuIntent::Close => MenuOutcome::nothing(),
        }
    }

    /// Carry out what activating a row decided.
    fn apply(
        &mut self,
        activation: MenuActivation,
        data: &MenuData<'_>,
        is_wifi: bool,
        held: bool,
    ) -> MenuOutcome {
        match activation {
            MenuActivation::Command(command) => {
                let out = MenuOutcome::nothing().sending(command);
                // The window takes about a second to open or close. Until it does, the value
                // column must read "..." rather than the state we just asked to leave -- and
                // only the host can time that.
                if is_wifi { out.with(MenuEffect::WifiWindowRequested) } else { out }
            }
            // Close first, send second. The busy gate would also close the menu once the new
            // mode showed up in a `Status`, but that is up to a status period later, and this
            // menu is a full-screen takeover sitting over a machine about to heat or pump.
            MenuActivation::CommandAndClose(command) => self.close().sending(command),
            MenuActivation::Enter(submenu) => {
                if self.stack.push(submenu) {
                    MenuOutcome::nothing()
                } else {
                    MenuOutcome::refused(Refusal::StackFull)
                }
            }
            MenuActivation::Edit { menu, value } => {
                if self.stack.push(menu) {
                    self.editor = Some(EditorState::Number(value));
                    MenuOutcome::nothing()
                } else {
                    MenuOutcome::refused(Refusal::StackFull)
                }
            }
            MenuActivation::EditTime { menu, value } => {
                if self.stack.push(menu) {
                    self.editor = Some(EditorState::Time(value));
                    MenuOutcome::nothing()
                } else {
                    MenuOutcome::refused(Refusal::StackFull)
                }
            }
            MenuActivation::ToggleDataPoint(switch) => {
                MenuOutcome::nothing().with(MenuEffect::Persist(PanelSetting::DataPoint(switch)))
            }
            MenuActivation::UpdateSchedule { index, change } => {
                MenuOutcome::nothing().with(MenuEffect::UpdateSchedule { index, change })
            }
            MenuActivation::RunRoutine(index) => {
                // A hold sends **no parameters at all**, not the ones a screen would have
                // shown. The parameter screen is what collects them, and the hold is the
                // choice not to open it; `None` lets the controller merge the routine's own
                // defaults and seed any linked parameter from the pending shot annotations.
                // That is the same path the four hardware buttons take, so a dose captured
                // beforehand still lands on the shot -- which is what makes running without
                // the screen useful rather than lossy.
                //
                // Written out rather than left to fall out of `data.routine` being `None` on
                // a routine list. It is, today, and only because leaving a parameter screen
                // drops the routine -- which is a fact about a different function.
                let parameters = if held {
                    None
                } else {
                    // Built *before* closing, because closing drops the routine the positions
                    // are resolved against.
                    data.routine.and_then(|routine| self.values.to_runtime(routine))
                };
                self.close().sending(MachineCommand::RunRoutine(index, parameters))
            }
            // Closes first, for `RunRoutine`'s reason: the menu is a full-screen takeover, and
            // what it hands to is what the panel shows instead rather than a deeper level.
            MenuActivation::OpenExternal(screen) => {
                self.close().with(MenuEffect::OpenExternal(screen))
            }
            MenuActivation::Pop => self.pop(),
            MenuActivation::Refuse => MenuOutcome::refused(Refusal::RowUnavailable),
        }
    }

    /// A number editor: previous decreases, next increases, Activate confirms.
    ///
    /// What Back does is the panel's, through [`MenuProfile::number_editor_back`]. On the GS3
    /// it cancels, because leaving without committing is a real choice there rather than the
    /// only one.
    fn handle_number(
        &mut self,
        intent: MenuIntent,
        id: MenuId,
        ctx: &MenuContext,
        profile: &MenuProfile,
    ) -> MenuOutcome {
        match intent {
            MenuIntent::Previous => {
                if let Some(EditorState::Number(editor)) = self.editor.as_mut() {
                    editor.decrease();
                }
                MenuOutcome::nothing()
            }
            MenuIntent::Next => {
                if let Some(EditorState::Number(editor)) = self.editor.as_mut() {
                    editor.increase();
                }
                MenuOutcome::nothing()
            }
            MenuIntent::Activate | MenuIntent::ActivateHold => self.confirm_number(id, ctx),
            MenuIntent::Back => match profile.number_editor_back {
                EditorAction::Commit => self.confirm_number(id, ctx),
                EditorAction::Cancel => self.pop(),
            },
            MenuIntent::BackHold | MenuIntent::Open(_) | MenuIntent::Close => MenuOutcome::nothing(),
        }
    }

    /// Write what the editor holds, and leave.
    fn confirm_number(&mut self, id: MenuId, ctx: &MenuContext) -> MenuOutcome {
        let Some(value) = self.editor.and_then(EditorState::number).map(|e| e.value()) else {
            return MenuOutcome::nothing();
        };

        // A parameter's value never leaves the machine until the routine runs; only a setpoint
        // produces a command, and the controller persists that itself.
        let command = confirm_editor(id, value, &ctx.config);
        if let MenuId::EditParameter { position, .. } = id {
            self.values.set(position as usize, value);
        }

        let mut out = self.pop();
        out.command = command;
        match id {
            MenuId::EditPanelOriginX => {
                out.with(MenuEffect::Persist(PanelSetting::OriginX(value as u8)))
            }
            MenuId::EditPanelOriginY => {
                out.with(MenuEffect::Persist(PanelSetting::OriginY(value as u8)))
            }
            _ => out,
        }
    }

    /// The time editor: previous less, next more, Activate switches field, **Back commits**.
    ///
    /// There is no cancel, and that is the deliberate difference from every other editor. A
    /// time has two fields and this vocabulary has four commands to spend on them, so Activate
    /// is spent on switching between them -- which leaves Back as the only one that can leave
    /// the screen. A Back that discarded the edit would make the screen a dead end with no way
    /// to keep a change, so it commits. It is the one screen in the menu where Back does not
    /// mean "back", and the hint row says so before the press.
    ///
    /// The command is not built here. `UpdateScheduleItem` replaces the stored item wholesale,
    /// so it needs the schedule's `on_days`, `on_date`, `once` and `commands` -- which only
    /// the store has.
    fn handle_time(
        &mut self,
        intent: MenuIntent,
        id: MenuId,
        profile: &MenuProfile,
    ) -> MenuOutcome {
        let MenuId::EditScheduleTime(index) = id else { return MenuOutcome::nothing() };

        match intent {
            MenuIntent::Previous => {
                if let Some(EditorState::Time(time)) = self.editor.as_mut() {
                    time.decrease();
                }
                MenuOutcome::nothing()
            }
            MenuIntent::Next => {
                if let Some(EditorState::Time(time)) = self.editor.as_mut() {
                    time.increase();
                }
                MenuOutcome::nothing()
            }
            // Activate switches field on a panel with a back control, because Back is what
            // leaves. On a panel without one there is nothing else to leave by, so Activate
            // has to commit -- and the field is switched by the row order instead.
            MenuIntent::Activate | MenuIntent::ActivateHold => {
                if profile.back_control {
                    if let Some(EditorState::Time(time)) = self.editor.as_mut() {
                        time.next_field();
                    }
                    MenuOutcome::nothing()
                } else {
                    self.commit_time(index)
                }
            }
            MenuIntent::Back => self.commit_time(index),
            MenuIntent::BackHold | MenuIntent::Open(_) | MenuIntent::Close => MenuOutcome::nothing(),
        }
    }

    fn commit_time(&mut self, index: u32) -> MenuOutcome {
        let change = self.editor.and_then(EditorState::time).map(|time| ScheduleChange::Time {
            hour: time.hour(),
            minute: time.minute(),
        });
        let out = self.pop();
        match change {
            Some(change) => out.with(MenuEffect::UpdateSchedule { index, change }),
            None => out,
        }
    }

    /// Leave the current screen, clearing anything that belonged only to it.
    ///
    /// Leaving a routine's parameter screen drops the routine *and the values dialled into
    /// it*, so re-entering starts from the routine's own defaults. Keeping them would mean a
    /// screen that looks identical on two visits and runs different numbers, with nothing on
    /// it saying which visit you are on.
    ///
    /// Leaving a service screen stops its operation, so nothing keeps pumping once you are back
    /// in the menu. Here and in [`Self::close`] rather than at the call sites, because Back, a
    /// `<-` row and a busy guard closing the menu all arrive through one of the two.
    fn pop(&mut self) -> MenuOutcome {
        let left = self.top();
        self.stack.pop();
        self.editor = None;

        if !self.stack.is_open() {
            self.values = ParameterValues::default();
            return MenuOutcome::nothing().with(MenuEffect::Closed).leaving(left);
        }

        if !matches!(
            self.top(),
            Some(MenuId::RoutineParameters(_)) | Some(MenuId::EditParameter { .. })
        ) {
            self.values = ParameterValues::default();
            return MenuOutcome::nothing().with(MenuEffect::DroppedRoutine).leaving(left);
        }

        MenuOutcome::nothing().leaving(left)
    }

    /// Close every level. Stops a service operation if its screen was showing; see [`Self::pop`].
    fn close(&mut self) -> MenuOutcome {
        let left = self.top();
        self.stack.close();
        self.editor = None;
        self.values = ParameterValues::default();
        MenuOutcome::nothing().with(MenuEffect::Closed).leaving(left)
    }
}

/// A panel setting, applied to the origin it belongs to.
///
/// Here rather than in the firmware so that the axis and the field cannot be paired up wrongly
/// -- which is the kind of mistake that swaps a machine's trim and looks like a drawing bug.
impl PanelSetting {
    /// Apply this to an origin, if it is an origin setting.
    pub const fn apply(self, origin: &mut PanelOrigin) {
        match self {
            Self::OriginX(x) => origin.x = x,
            Self::OriginY(y) => origin.y = y,
            Self::DataPoint(_) => {}
        }
    }
}

/// Which routine a `RunRoutine` command names, for a host that wants to log it.
pub const fn routine_of(command: &MachineCommand) -> Option<RoutineIndex> {
    match command {
        MachineCommand::RunRoutine(index, _) => Some(*index),
        _ => None,
    }
}
