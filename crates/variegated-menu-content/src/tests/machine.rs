//! What a sequence of presses does.
//!
//! [`super::walk`] checks the tree one row at a time. This checks the *state machine* -- what
//! happens across presses, which is where the failures live that a single-row check cannot
//! see: a stack that grows and never shrinks, a value that survives a screen it should not, a
//! flash write that happens twice or not at all.
//!
//! None of it was reachable before the machine came out of `buttons.rs`, which is a crate that
//! sets `test = false` and owns an MCP23017.

use alloc::vec::Vec as AllocVec;

use variegated_controller_types::{MachineCommand, ServiceAction};
use variegated_machine_menu::ScheduleChange;

use crate::machine::{MenuEffect, MenuIntent, MenuMachine, PanelSetting, Refusal, MAX_EFFECTS};
use crate::profile::{Machine, MenuProfile};
use crate::rows::{resolve, rows, RowRef};
use crate::tree::{MenuId, MenuItemKind, MenuRow, MENU_MAX_DEPTH};

use super::fixtures::{shapes, Shape};

/// Drive a machine through a sequence of intents, collecting everything it asked for.
fn drive(
    machine: &mut MenuMachine,
    shape: &Shape,
    profile: &MenuProfile,
    intents: &[MenuIntent],
) -> (AllocVec<MenuEffect>, AllocVec<MachineCommand>) {
    let mut effects = AllocVec::new();
    let mut commands = AllocVec::new();
    for &intent in intents {
        let data = shape.data();
        let outcome = machine.handle(intent, &data, &shape.ctx, profile);
        effects.extend(outcome.effects.iter().copied());
        commands.extend(outcome.command);
    }
    (effects, commands)
}

/// Both panels, for every property that is not about one of them.
fn profiles() -> [MenuProfile; 2] {
    [MenuProfile::GS3, MenuProfile::for_machine(Machine::Silvia)]
}

/// Stand on the row of the open screen whose item is `kind`, then activate it.
///
/// By finding the row rather than pressing Next a guessed number of times: a blind walk
/// passes for the wrong reason the moment a row is added above the one it meant, which is
/// exactly the kind of drift the rest of this suite exists to catch.
fn activate_row(
    machine: &mut MenuMachine,
    shape: &Shape,
    profile: &MenuProfile,
    kind: MenuItemKind,
) -> Option<(AllocVec<MenuEffect>, AllocVec<MachineCommand>)> {
    let menu = machine.top()?;
    let data = shape.data();
    let set = rows(menu, &data, profile);
    let target = set.iter().position(|reference| {
        matches!(resolve(*reference, menu, &data),
            Some(MenuRow::Item(item)) | Some(MenuRow::ScaleAction { item, .. })
                if item.kind == kind)
    })?;

    let mut intents: AllocVec<MenuIntent> =
        (0..target).map(|_| MenuIntent::Next).collect();
    intents.push(MenuIntent::Activate);
    Some(drive(machine, shape, profile, &intents))
}

/// The shape with this name, or a panic naming the one that was missing.
///
/// By name rather than by index into `shapes()`: an index silently selects a different world
/// the moment that list is reordered or grown, and a test that passes against the wrong fixture
/// is worse than one that fails.
fn shape_named(name: &str) -> Shape {
    shapes()
        .into_iter()
        .find(|shape| shape.name == name)
        .unwrap_or_else(|| panic!("no fixture shape named {name}"))
}

/// The tank guard sends the opposite of what its value column shows.
///
/// The whole contract of an in-place toggle: what is on screen is the current state, and
/// pressing it asks for the other one. Getting this backwards is invisible until someone
/// switches a safety interlock off by trying to switch it on.
#[test]
fn the_tank_guard_sends_the_opposite_of_what_it_shows() {
    for profile in profiles() {
        // `full_context` has the guard on, so the press must ask for off.
        let shape = shape_named("populated");
        let mut machine = MenuMachine::closed();
        machine.handle_open(MenuId::Water);

        let (_, commands) =
            activate_row(&mut machine, &shape, &profile, MenuItemKind::EmptyTankGuard)
                .expect("the tank guard row is offered on a machine with a tank");

        // `matches!` rather than `assert_eq!`: `MachineCommand` implements neither `PartialEq`
        // nor `Debug`, and it should not -- several variants carry a whole `Routine`, and one
        // carries an upload token whose `Format` impl deliberately elides it.
        assert_eq!(commands.len(), 1, "a toggle sends exactly one command");
        assert!(
            matches!(commands[0], MachineCommand::SetPreventStartOnEmptyTank(false)),
            "the guard is on, so pressing it must ask for off"
        );
    }
}

/// The tank guard refuses until the machine has said what it is set to.
///
/// A toggle needs a "this" before it can mean "not this". `Configuration` arrives every ten
/// seconds and `Status` at 10 Hz, so there is a real window after boot in which the menu can be
/// opened and this row does not yet know its own state -- and guessing would write a setting
/// the operator never saw, to a safety interlock.
///
/// The row still *exists* here, because the machine has a tank; it is the value that is
/// unknown. `walk::a_refusal_is_always_announced` is what holds down that it reads `n/a` first.
#[test]
fn the_tank_guard_refuses_until_the_configuration_arrives() {
    for profile in profiles() {
        let shape = shape_named("nothing fetched");
        let mut machine = MenuMachine::closed();
        machine.handle_open(MenuId::Water);

        let (_, commands) =
            activate_row(&mut machine, &shape, &profile, MenuItemKind::EmptyTankGuard)
                .expect("the row is offered; it is the value that is unknown");

        assert!(
            commands.is_empty(),
            "a toggle with no known state must not write one it invented"
        );
    }
}

/// The finish-run toggle writes its own field and leaves the guard alone.
///
/// The two rows sit next to each other and write adjacent fields of one struct, which is
/// exactly the shape in which a transposition ships and is never noticed: both are booleans,
/// both default to a value that looks plausible, and the wrong one being written only shows up
/// on a machine that has run out of water mid-routine.
#[test]
fn the_finish_run_toggle_writes_only_its_own_field() {
    for profile in profiles() {
        let shape = shape_named("populated");
        let mut machine = MenuMachine::closed();
        machine.handle_open(MenuId::Water);

        let (_, commands) =
            activate_row(&mut machine, &shape, &profile, MenuItemKind::FinishRunOnEmpty)
                .expect("the finish-run row is offered on a machine with a tank");

        assert_eq!(commands.len(), 1, "a toggle sends exactly one command");
        assert!(
            matches!(commands[0], MachineCommand::SetAllowContinueOnEmptyTank(false)),
            "the row must write its own field, with the opposite of what it shows"
        );
    }
}

/// Pressing Next forever never leaves the screen, and never wedges.
///
/// A knob is turned further than a list is long as a matter of course. On the GS3 that wraps
/// and on the Silvia it clamps, and neither may end up selecting a row that is not there.
#[test]
fn turning_forever_stays_on_the_screen() {
    for profile in profiles() {
        for shape in shapes() {
            let mut machine = MenuMachine::closed();
            machine.handle_open(MenuId::Settings);

            let intents: AllocVec<MenuIntent> = (0..200).map(|_| MenuIntent::Next).collect();
            let (effects, commands) = drive(&mut machine, &shape, &profile, &intents);

            assert!(machine.is_open(), "{}: the menu closed by itself", shape.name);
            assert_eq!(machine.top(), Some(MenuId::Settings), "{}: the screen changed", shape.name);
            assert!(commands.is_empty(), "{}: turning a knob sent a command", shape.name);
            assert!(effects.is_empty(), "{}: turning a knob asked for something", shape.name);
        }
    }
}

/// Back, pressed enough times, always closes the menu -- and says so exactly once.
///
/// The Silvia has three separate back mechanisms today and can state this property with none
/// of them. It is the single clearest thing replacing them with one stack buys.
#[test]
fn back_always_reaches_the_way_out() {
    for shape in shapes() {
        let mut machine = MenuMachine::closed();
        machine.handle_open(MenuId::Root);

        // Descend as far as the tree allows, then press Back more times than that.
        let mut intents = AllocVec::new();
        for _ in 0..MENU_MAX_DEPTH {
            intents.push(MenuIntent::Activate);
        }
        for _ in 0..MENU_MAX_DEPTH + 2 {
            intents.push(MenuIntent::Back);
        }

        let (effects, _) = drive(&mut machine, &shape, &MenuProfile::GS3, &intents);

        assert!(!machine.is_open(), "{}: Back never got out", shape.name);
        assert_eq!(
            effects.iter().filter(|e| matches!(e, MenuEffect::Closed)).count(),
            1,
            "{}: closing was announced more than once, so the host would release twice",
            shape.name
        );
    }
}

/// Going into a submenu and back out leaves the selection where it was.
///
/// The property `ListMenuType::get_back_state` breaks by construction: it returns a fresh
/// `ListNav`, so every return to a parent lands on its first row.
#[test]
fn coming_back_lands_where_you_left() {
    let shape = shapes().swap_remove(0);
    let profile = MenuProfile::GS3;

    let mut machine = MenuMachine::closed();
    machine.handle_open(MenuId::Root);

    // Move down to a row that opens a submenu, remembering where we stood.
    drive(&mut machine, &shape, &profile, &[MenuIntent::Next, MenuIntent::Next]);
    let (parent, standing_on) = (machine.top(), machine.selected());
    assert!(standing_on > 0, "the test needs to leave the first row to mean anything");

    drive(&mut machine, &shape, &profile, &[MenuIntent::Activate]);
    assert_ne!(machine.top(), parent, "Activate did not enter anything");

    drive(&mut machine, &shape, &profile, &[MenuIntent::Back]);
    assert_eq!(machine.top(), parent, "Back did not return to the parent");
    assert_eq!(
        machine.selected(),
        standing_on,
        "Back returned to the parent's first row rather than the row it was left on"
    );
}

/// Confirming the trim asks for exactly one flash write, carrying the value that was dialled.
///
/// Two would wear flash for nothing; none would lose the setting on the next boot with the
/// panel still showing it, which is the worse of the two. It was a dirty flag polled by the
/// task loop before, so "exactly once" was a property of the loop rather than of the press.
#[test]
fn confirming_the_trim_writes_once() {
    let shape = shapes().swap_remove(0);
    let profile = MenuProfile::GS3;

    let mut machine = MenuMachine::closed();
    machine.handle_open(MenuId::Settings);
    activate_row(&mut machine, &shape, &profile, MenuItemKind::PanelOriginX)
        .expect("Settings has an X-trim row");
    assert_eq!(
        machine.top(),
        Some(MenuId::EditPanelOriginX),
        "the X-trim row did not open its editor"
    );

    // Dial it up one pixel, then confirm.
    let (effects, _) =
        drive(&mut machine, &shape, &profile, &[MenuIntent::Next, MenuIntent::Activate]);

    let writes: AllocVec<PanelSetting> = effects
        .iter()
        .filter_map(|e| match e {
            MenuEffect::Persist(setting) => Some(*setting),
            _ => None,
        })
        .collect();

    assert_eq!(writes.len(), 1, "confirming the trim asked for {} writes", writes.len());
    let PanelSetting::OriginX(x) = writes[0] else {
        panic!("confirming the X trim wrote {:?}", writes[0])
    };
    // One press is one pixel, from wherever the panel was already trimmed to -- the editor
    // opens at the current value, not at zero.
    assert_eq!(
        x,
        shape.ctx.panel_origin.x + 1,
        "one press up moved the trim from {} to {x}",
        shape.ctx.panel_origin.x
    );
    assert_eq!(machine.top(), Some(MenuId::Settings), "confirming did not leave the editor");
}

/// Cancelling an editor writes nothing.
///
/// The other half of the pair, and the one whose failure is invisible: a cancel that still
/// wrote would put a number in flash the user had just declined, with the row showing the old
/// one until the next boot.
#[test]
fn cancelling_the_trim_writes_nothing() {
    let shape = shapes().swap_remove(0);
    let profile = MenuProfile::GS3;
    assert_eq!(
        profile.number_editor_back,
        crate::profile::EditorAction::Cancel,
        "this test is about a panel whose back control cancels"
    );

    let mut machine = MenuMachine::closed();
    machine.handle_open(MenuId::Settings);
    activate_row(&mut machine, &shape, &profile, MenuItemKind::PanelOriginX)
        .expect("Settings has an X-trim row");

    let (effects, commands) =
        drive(&mut machine, &shape, &profile, &[MenuIntent::Next, MenuIntent::Back]);

    assert!(
        !effects.iter().any(|e| matches!(e, MenuEffect::Persist(_))),
        "cancelling the trim still asked for a write"
    );
    assert!(commands.is_empty(), "cancelling an editor sent a command");
    assert_eq!(machine.top(), Some(MenuId::Settings), "cancelling did not leave the editor");
}

/// A schedule change names the storage index the row carried, never a row position.
///
/// `UpdateScheduleItem` replaces the item whole, so a wrong index does not write the wrong
/// time -- it destroys another schedule's day set and its actions, silently. The fixtures make
/// storage indices differ from positions precisely so this cannot pass by luck.
#[test]
fn a_schedule_change_names_a_stored_index() {
    for shape in shapes() {
        let data = shape.data();
        let Some(schedules) = data.schedules else { continue };
        if schedules.is_empty() {
            continue;
        }

        let profile = MenuProfile::GS3;
        let mut machine = MenuMachine::closed();
        machine.handle_open(MenuId::Schedules);

        // Into the second schedule where there is one, so a position-for-index bug shows.
        let steps = if schedules.len() > 1 { 1 } else { 0 };
        let mut intents = AllocVec::new();
        for _ in 0..steps {
            intents.push(MenuIntent::Next);
        }
        intents.push(MenuIntent::Activate);
        drive(&mut machine, &shape, &profile, &intents);

        let Some(MenuId::ScheduleItem(opened)) = machine.top() else {
            panic!("{}: activating a schedule row did not open one", shape.name)
        };
        assert!(
            schedules.iter().any(|row| row.index == opened),
            "{}: opened schedule {opened}, which is not a stored index",
            shape.name
        );

        // The Enabled row acts in place and must name the same index.
        let (effects, _) = drive(
            &mut machine,
            &shape,
            &profile,
            &[MenuIntent::Next, MenuIntent::Next, MenuIntent::Activate],
        );
        for effect in effects.iter() {
            if let MenuEffect::UpdateSchedule { index, .. } = effect {
                assert_eq!(
                    *index, opened,
                    "{}: the change named {index} while the screen was on {opened}",
                    shape.name
                );
            }
        }
    }
}

/// A held press runs a routine with no parameters at all.
///
/// The parameter screen is what collects them, and the hold is the choice not to open it.
/// Sending the dialled values instead would send whatever the *last* routine's screen was
/// left holding.
#[test]
fn a_hold_runs_a_routine_bare() {
    for shape in shapes() {
        let data = shape.data();
        let Some(routines) = data.routines else { continue };
        if routines.is_empty() || !routines[0].runnable {
            continue;
        }

        let mut machine = MenuMachine::closed();
        machine.handle_open(MenuId::Routines);
        let (effects, commands) =
            drive(&mut machine, &shape, &MenuProfile::GS3, &[MenuIntent::ActivateHold]);

        // A machine that is off refuses, which is its own property; skip to the ones that run.
        let Some(command) = commands.first() else {
            assert!(
                effects.iter().any(|e| matches!(e, MenuEffect::Refused(_))),
                "{}: a hold neither ran nor refused",
                shape.name
            );
            continue;
        };

        match command {
            MachineCommand::RunRoutine(_, parameters) => assert!(
                parameters.is_none(),
                "{}: a held press sent dialled parameters",
                shape.name
            ),
            _ => panic!("{}: a hold sent something other than RunRoutine", shape.name),
        }
        assert!(!machine.is_open(), "{}: the menu stayed open over a running routine", shape.name);
    }
}

/// Running a routine closes the menu *before* the command goes out.
///
/// The menu is a full-screen takeover sitting over a machine about to pump hot water. The
/// busy gate would also close it once the routine appeared in a `Status`, but that is up to a
/// status period after the user asked for it.
#[test]
fn the_menu_closes_before_a_routine_starts() {
    for shape in shapes() {
        let data = shape.data();
        let Some(routines) = data.routines else { continue };
        if routines.is_empty() {
            continue;
        }

        let mut machine = MenuMachine::closed();
        machine.handle_open(MenuId::Routines);
        let outcome = {
            let data = shape.data();
            machine.handle(MenuIntent::ActivateHold, &data, &shape.ctx, &MenuProfile::GS3)
        };

        if outcome.command.is_some() {
            assert!(
                outcome.effects.iter().any(|e| matches!(e, MenuEffect::Closed)),
                "{}: a routine started without the menu closing",
                shape.name
            );
        }
    }
}

/// Leaving a parameter screen forgets what was dialled into it.
///
/// A screen that looks identical on two visits and runs different numbers, with nothing on it
/// saying which visit you are on, is worse than one that always starts from the routine's own
/// defaults.
#[test]
fn leaving_a_parameter_screen_forgets_its_values() {
    let shape = shapes().swap_remove(0);
    let Some(index) = shape.a_routine_index() else { return };
    let profile = MenuProfile::GS3;

    let mut machine = MenuMachine::closed();
    machine.handle_open(MenuId::RoutineParameters(index));

    // Seeded the way `provide_routine` seeds it. `ParameterValues::default()` is empty and
    // `set` past its length does nothing, so a screen opened without this would silently
    // discard every edit -- which is worth knowing and is why the seeding is the host's.
    let routine = shape.data().routine.expect("the fixture has an open routine");
    machine.seed_values(variegated_machine_menu::ParameterValues::from_defaults(routine));

    // Open the first parameter's editor, dial it up, and confirm.
    drive(&mut machine, &shape, &profile, &[MenuIntent::Activate]);
    if !matches!(machine.top(), Some(MenuId::EditParameter { .. })) {
        // This routine has no parameters -- the screen is one Run row. Nothing to check.
        return;
    }
    drive(&mut machine, &shape, &profile, &[MenuIntent::Next, MenuIntent::Activate]);
    assert!(machine.values().get(0).is_some(), "confirming did not record the value");

    let (effects, _) = drive(&mut machine, &shape, &profile, &[MenuIntent::Back]);
    assert!(
        effects.iter().any(|e| matches!(e, MenuEffect::Closed | MenuEffect::DroppedRoutine)),
        "leaving a parameter screen did not tell the host to drop the routine"
    );
    assert!(
        machine.values().get(0).is_none(),
        "the dialled value survived leaving the screen, so a second visit would run it"
    );
}

/// Opening a menu that is already open changes nothing, and says why.
///
/// A Bluetooth dial's `Menu` key reaching an open menu must not collapse the stack back to
/// the root -- which is what re-opening would do.
#[test]
fn opening_an_open_menu_is_refused() {
    let shape = shapes().swap_remove(0);
    let mut machine = MenuMachine::closed();

    machine.handle_open(MenuId::Root);
    drive(&mut machine, &shape, &MenuProfile::GS3, &[MenuIntent::Activate]);
    let deep = machine.top();

    let outcome = machine.handle_open(MenuId::Root);
    assert_eq!(machine.top(), deep, "re-opening collapsed the stack");
    assert!(
        outcome.effects.iter().any(|e| matches!(e, MenuEffect::Refused(Refusal::AlreadyOpen))),
        "re-opening was refused silently"
    );
}

/// No press produces more effects than the outcome can hold.
///
/// `heapless::Vec::push` drops on overflow rather than panicking, so an under-sized
/// `MAX_EFFECTS` would silently skip a flash write or a schedule rewrite.
#[test]
fn no_press_overflows_the_effect_list() {
    for profile in profiles() {
        for shape in shapes() {
            let mut machine = MenuMachine::closed();
            machine.handle_open(MenuId::Root);

            for _ in 0..64 {
                for intent in [
                    MenuIntent::Next,
                    MenuIntent::Activate,
                    MenuIntent::ActivateHold,
                    MenuIntent::Previous,
                    MenuIntent::Back,
                ] {
                    let data = shape.data();
                    let outcome = machine.handle(intent, &data, &shape.ctx, &profile);
                    assert!(
                        outcome.effects.len() < MAX_EFFECTS,
                        "{}: {intent:?} filled the effect list, so one may have been dropped",
                        shape.name
                    );
                    if !machine.is_open() {
                        machine.handle_open(MenuId::Root);
                    }
                }
            }
        }
    }
}

/// The time editor commits rather than cancelling, on both panels.
///
/// The one screen in the menu where Back does not mean "back". A time has two fields and this
/// vocabulary has four commands to spend on them, so the field switch takes one and leaves
/// Back as the only way off the screen -- and a Back that discarded the edit would make it a
/// dead end.
#[test]
fn the_time_editor_has_no_cancel() {
    for profile in profiles() {
        for shape in shapes() {
            let Some(index) = shape.a_schedule_index() else { continue };

            let mut machine = MenuMachine::closed();
            machine.handle_open(MenuId::ScheduleItem(index));
            // The Time row is first on a panel with no back row, second on one with.
            let mut intents = AllocVec::new();
            if profile.back_row {
                intents.push(MenuIntent::Next);
            }
            intents.push(MenuIntent::Activate);
            drive(&mut machine, &shape, &profile, &intents);

            if machine.top() != Some(MenuId::EditScheduleTime(index)) {
                continue;
            }

            let leaving = if profile.back_control { MenuIntent::Back } else { MenuIntent::Activate };
            let (effects, _) = drive(&mut machine, &shape, &profile, &[leaving]);

            assert!(
                effects.iter().any(|e| matches!(
                    e,
                    MenuEffect::UpdateSchedule { change: ScheduleChange::Time { .. }, .. }
                )),
                "{}: leaving the time editor on {:?} discarded the edit",
                shape.name,
                profile.machine
            );
        }
    }
}

/// Stand on a service screen's toggle and press it.
fn press_service_toggle(
    machine: &mut MenuMachine,
    shape: &Shape,
    profile: &MenuProfile,
) -> (AllocVec<MenuEffect>, AllocVec<MachineCommand>) {
    let menu = machine.top().expect("a service screen is open");
    let target = rows(menu, &shape.data(), profile)
        .iter()
        .position(|reference| *reference == RowRef::Service)
        .expect("the service screen offers its toggle");
    let mut intents: AllocVec<MenuIntent> = (0..target).map(|_| MenuIntent::Next).collect();
    intents.push(MenuIntent::Activate);
    drive(machine, shape, profile, &intents)
}

/// A service toggle asks for the opposite of what it shows -- including when a *different*
/// operation is running, which reads `OFF` here and so starts this one.
#[test]
fn the_service_toggle_sends_the_opposite_of_what_it_shows() {
    for profile in profiles() {
        // "service running" has the service boiler fill running with the machine off.
        let shape = shape_named("service running");

        let mut machine = MenuMachine::closed();
        machine.handle_open(MenuId::Service);
        let _ = activate_row(
            &mut machine,
            &shape,
            &profile,
            MenuItemKind::OpenServiceScreen(ServiceAction::ServiceBoilerFill),
        )
        .expect("steam fill is offered on this machine");
        assert_eq!(machine.top(), Some(MenuId::ServiceScreen(ServiceAction::ServiceBoilerFill)));

        let (_, commands) = press_service_toggle(&mut machine, &shape, &profile);
        assert_eq!(commands.len(), 1);
        assert!(
            matches!(commands[0], MachineCommand::SetServiceAction(None)),
            "{:?}: the running fill reads ON, so pressing it must stop it",
            profile.machine
        );

        let mut machine = MenuMachine::closed();
        machine.handle_open(MenuId::ServiceScreen(ServiceAction::BrewBoilerFill));
        let (_, commands) = press_service_toggle(&mut machine, &shape, &profile);
        assert_eq!(commands.len(), 1);
        assert!(
            matches!(
                commands[0],
                MachineCommand::SetServiceAction(Some(ServiceAction::BrewBoilerFill))
            ),
            "{:?}: brew fill reads OFF while another operation runs, so pressing it starts it",
            profile.machine
        );
    }
}

/// Nothing on the Service menu does anything unless the machine is Off.
#[test]
fn service_rows_refuse_unless_the_machine_is_off() {
    for profile in profiles() {
        // "populated" is a machine that is on.
        let shape = shape_named("populated");

        let mut machine = MenuMachine::closed();
        machine.handle_open(MenuId::Service);
        let (effects, commands) = activate_row(
            &mut machine,
            &shape,
            &profile,
            MenuItemKind::OpenServiceScreen(ServiceAction::BrewBoilerFill),
        )
        .expect("brew fill is offered everywhere");
        assert!(commands.is_empty());
        assert!(effects.iter().any(|e| matches!(e, MenuEffect::Refused(Refusal::RowUnavailable))));
        assert_eq!(machine.top(), Some(MenuId::Service), "a refused row must not open the screen");

        // Switched on while the screen was already open.
        let mut machine = MenuMachine::closed();
        machine.handle_open(MenuId::ServiceScreen(ServiceAction::BrewBoilerFill));
        let (effects, commands) = press_service_toggle(&mut machine, &shape, &profile);
        assert!(commands.is_empty());
        assert!(effects.iter().any(|e| matches!(e, MenuEffect::Refused(Refusal::RowUnavailable))));
    }
}

/// Leaving a service screen stops the operation, however it is left: Back on the GS3, the `<-`
/// row on the Silvia, or the menu being closed from under it. Leaving the Service *list* sends
/// nothing, because nothing there runs.
#[test]
fn leaving_a_service_screen_stops_the_operation() {
    let shape = shape_named("service running");
    for profile in profiles() {
        let mut machine = MenuMachine::closed();
        machine.handle_open(MenuId::Service);
        let _ = activate_row(
            &mut machine,
            &shape,
            &profile,
            MenuItemKind::OpenServiceScreen(ServiceAction::ServiceBoilerFill),
        );

        let leave = if profile.back_control {
            AllocVec::from([MenuIntent::Back])
        } else {
            // The `<-` row is first, and the selection starts on it.
            AllocVec::from([MenuIntent::Activate])
        };
        let (_, commands) = drive(&mut machine, &shape, &profile, &leave);
        assert_eq!(commands.len(), 1, "{:?}: leaving sends exactly the stop", profile.machine);
        assert!(matches!(commands[0], MachineCommand::SetServiceAction(None)));
        assert_eq!(machine.top(), Some(MenuId::Service));

        let (_, commands) = drive(&mut machine, &shape, &profile, &leave);
        assert!(commands.is_empty(), "{:?}: leaving the list is not a stop", profile.machine);

        let mut machine = MenuMachine::closed();
        machine.handle_open(MenuId::Service);
        let _ = activate_row(
            &mut machine,
            &shape,
            &profile,
            MenuItemKind::OpenServiceScreen(ServiceAction::OpenBrewSolenoid),
        );
        let outcome = machine.handle_close();
        assert!(
            matches!(outcome.command, Some(MachineCommand::SetServiceAction(None))),
            "{:?}: closing the menu over a service screen must stop the operation",
            profile.machine
        );
    }
}

/// Open the Service list and activate its Button test row. `None` if the row is not offered.
fn open_button_test(
    machine: &mut MenuMachine,
    shape: &Shape,
    profile: &MenuProfile,
) -> Option<(AllocVec<MenuEffect>, AllocVec<MachineCommand>)> {
    machine.handle_open(MenuId::Service);
    activate_row(machine, shape, profile, MenuItemKind::OpenButtonTest)
}

/// The button test swallows every short press and is left by holding Return. The Silvia has no
/// Return and no hold, so it could never leave; it is not offered there.
#[test]
fn the_button_test_is_offered_only_on_a_panel_that_can_leave_it() {
    let shape = shape_named("populated");

    let mut machine = MenuMachine::closed();
    assert!(open_button_test(&mut machine, &shape, &MenuProfile::GS3).is_some());

    let silvia = MenuProfile::for_machine(Machine::Silvia);
    let mut machine = MenuMachine::closed();
    assert!(open_button_test(&mut machine, &shape, &silvia).is_none());
}

/// It runs nothing, so unlike the service operations it opens whatever the machine is doing.
#[test]
fn the_button_test_opens_with_the_machine_on() {
    // "populated" is a machine that is on.
    let shape = shape_named("populated");
    let mut machine = MenuMachine::closed();
    let (effects, commands) = open_button_test(&mut machine, &shape, &MenuProfile::GS3).unwrap();
    assert!(commands.is_empty());
    assert!(effects.is_empty(), "{effects:?}");
    assert_eq!(machine.top(), Some(MenuId::ButtonTest));
}

/// Every short press shows on the screen as a pressed button, so none of them may navigate --
/// Return included, and button 3's hold, which the firmware still reports.
#[test]
fn the_button_test_ignores_every_short_press() {
    let shape = shape_named("populated");
    let mut machine = MenuMachine::closed();
    open_button_test(&mut machine, &shape, &MenuProfile::GS3).unwrap();

    let presses = [
        MenuIntent::Previous,
        MenuIntent::Next,
        MenuIntent::Activate,
        MenuIntent::ActivateHold,
        MenuIntent::Back,
    ];
    let (effects, commands) = drive(&mut machine, &shape, &MenuProfile::GS3, &presses);
    assert!(effects.is_empty(), "{effects:?}");
    assert!(commands.is_empty());
    assert_eq!(machine.top(), Some(MenuId::ButtonTest));
}

/// Holding Return leaves it, back to the Service list, and sends nothing: there is no
/// operation to stop.
#[test]
fn holding_return_leaves_the_button_test() {
    let shape = shape_named("populated");
    let mut machine = MenuMachine::closed();
    open_button_test(&mut machine, &shape, &MenuProfile::GS3).unwrap();

    let (_, commands) = drive(&mut machine, &shape, &MenuProfile::GS3, &[MenuIntent::BackHold]);
    assert!(commands.is_empty());
    assert_eq!(machine.top(), Some(MenuId::Service));
}

/// Anywhere else, holding Return does nothing. The firmware only sends it on the button test,
/// but a screen must not act on a gesture it never advertised.
#[test]
fn holding_return_elsewhere_does_nothing() {
    let shape = shape_named("populated");
    for menu in [MenuId::Service, MenuId::EditBrewTemperature, MenuId::EditScheduleTime(0)] {
        let mut machine = MenuMachine::closed();
        machine.handle_open(menu);
        let (effects, commands) =
            drive(&mut machine, &shape, &MenuProfile::GS3, &[MenuIntent::BackHold]);
        assert!(effects.is_empty() && commands.is_empty(), "{menu:?}");
        assert_eq!(machine.top(), Some(menu));
    }
}

/// A routine whose second parameter is the dose: `[time, dose]`.
fn dosed_routine() -> variegated_controller_types::routines::core::Routine {
    use alloc::string::ToString;
    use variegated_controller_types::routines::core::{Routine, RoutineType};
    use variegated_controller_types::routines::parameters::{ParameterUnit, RoutineParameter};
    use variegated_controller_types::ShotAnnotationKey;

    let parameter = |index: u8, unit, linked| RoutineParameter {
        index,
        name: "p".to_string(),
        default: 1.0,
        unit: Some(unit),
        linked_attribute: linked,
    };
    Routine::new(
        RoutineType::UserDefined,
        "Dosed".to_string(),
        alloc::vec![
            parameter(0, ParameterUnit::Seconds, None),
            parameter(1, ParameterUnit::Grams, Some(ShotAnnotationKey::DoseWeight)),
        ],
        alloc::vec![],
        alloc::vec![],
    )
}

/// "Capture a dose, then open the routine" shows the captured dose, not the default -- and only
/// in the parameter linked to it.
#[test]
fn a_fetched_routine_is_seeded_from_its_defaults_and_the_pending_dose() {
    let routine = dosed_routine();

    let mut machine = MenuMachine::closed();
    machine.seed_routine(Some(&routine), Some(18.5));
    assert_eq!(machine.values().get(0), Some(1.0));
    assert_eq!(machine.values().get(1), Some(18.5));

    let mut machine = MenuMachine::closed();
    machine.seed_routine(Some(&routine), None);
    assert_eq!(machine.values().get(1), Some(1.0), "no dose captured: the default stands");

    // A routine that has gone: nothing to seed, and nothing left from the last one.
    machine.seed_routine(None, Some(18.5));
    assert!(machine.values().is_empty());
}

/// A dose captured while the dose's own editor is open moves the editor too: last change wins,
/// and confirming the old number would silently undo the capture.
#[test]
fn a_dose_captured_under_an_open_editor_resets_it() {
    let routine = dosed_routine();
    let index = variegated_controller_types::routines::parameters::RoutineIndex::Custom(0);

    let mut machine = MenuMachine::closed();
    machine.handle_open(MenuId::EditParameter { routine: index, position: 1 });
    machine.seed_routine(Some(&routine), None);
    machine.apply_dose(&routine, 20.0);

    assert_eq!(machine.values().get(1), Some(20.0));
    let editor = machine.editor().and_then(crate::tree::EditorState::number);
    assert_eq!(editor.map(|editor| editor.value()), Some(20.0));
}

/// The three schedule screens read the list; nothing else asks for it, and it is fetched once.
#[test]
fn only_the_schedule_screens_need_the_schedule_list() {
    use crate::tree::needs_schedules;

    for menu in [MenuId::Schedules, MenuId::ScheduleItem(3), MenuId::EditScheduleTime(3)] {
        assert!(needs_schedules(Some(menu), false), "{menu:?}");
        assert!(!needs_schedules(Some(menu), true), "{menu:?}: already held");
    }
    assert!(!needs_schedules(Some(MenuId::Settings), false));
    assert!(!needs_schedules(None, false));
}
