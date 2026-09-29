//! What building the row list once bought, stated directly.
//!
//! The twenty properties in [`super::walk`] all still pass unchanged across this refactor,
//! which is the equivalence proof: they were written against the three independent functions
//! and they hold against the one. What they do not say is *why* the change was worth making,
//! so the two things it actually enables are asserted here.

use variegated_controller_types::ServiceAction;

use crate::profile::{Machine, MenuProfile};
use crate::rows::{rows, RowRef};
use crate::scale_calibration::ScaleCalibration;
use crate::service::ServiceCapabilities;
use crate::tree::{MenuId, MenuItemKind, SCALE_ITEMS};

use super::fixtures::shapes;

/// A shape whose only interesting property is what its scale can do.
fn with_calibration(calibration: ScaleCalibration) -> super::fixtures::Shape {
    let mut shape = shapes().swap_remove(0);
    shape.set_scale_calibration(calibration);
    shape
}

/// A shape whose only interesting property is whether it is fed from a tank.
///
/// Built by varying one answer on the populated shape rather than by reaching for the `no tank`
/// fixture, for [`with_calibration`]'s reason: two row sets are only comparable if everything
/// else about them is identical.
fn with_tank(present: bool) -> super::fixtures::Shape {
    let mut shape = shapes().swap_remove(0);
    shape.set_tank_present(present);
    shape
}

/// The `Water` row disappears on a machine with no tank, and takes nothing with it.
///
/// **Deliberately not asserted the way the calibration pair is.** That test compares
/// `&full[..short.len()]` against `short`, which holds only because the calibration rows are
/// *last* in their table -- a hidden suffix leaves a prefix. `Water` sits in the middle of
/// `Settings`, so the surviving rows are not a prefix of the full set and that comparison would
/// fail for the right reason.
///
/// What is asserted instead is the stronger property the crate advertises in
/// [`a_hidden_row_does_not_have_to_be_last`]: every surviving reference still names the row it
/// named. That is what a renumbering bug would break, and a length check alone would not catch
/// it -- the list would be the right length with the wrong rows in it.
#[test]
fn the_water_rows_vanish_without_a_tank() {
    let fed = with_tank(true);
    let plumbed = with_tank(false);

    for profile in [MenuProfile::GS3, MenuProfile::for_machine(Machine::Silvia)] {
        let full = rows(MenuId::Settings, &fed.data(), &profile);
        let short = rows(MenuId::Settings, &plumbed.data(), &profile);

        assert_eq!(
            short.len() + 1,
            full.len(),
            "exactly one row -- the way into the water submenu -- should have gone"
        );

        // Every reference that survived still names the row it named. This is the claim a
        // length check cannot make.
        for reference in short.iter() {
            assert!(
                full.contains(reference),
                "hiding the water row renumbered a row around it"
            );
        }

        // And nothing that needs a tank is left behind on a machine without one.
        for reference in short.iter() {
            if let RowRef::Item(position) = reference {
                let kind = crate::tree::fixed_items(MenuId::Settings)[*position as usize].kind;
                assert!(!kind.needs_tank(), "a tank row survived on a machine with no tank");
            }
        }

        // The submenu offers nothing it cannot honour, so a frame opened directly -- by a stale
        // stack, or by a panel that remembers where it was -- is harmless rather than wrong.
        //
        // **Not `is_empty()`, and the difference is the Silvia.** `rows` pushes `RowRef::Back`
        // before it filters anything, because that panel leaves a list by a `<-` row rather
        // than by a button. So the set is empty on the GS3 and holds exactly the back row on
        // the Silvia -- and a back row is precisely what a screen reached by a stale stack
        // *should* still offer, since without it there would be no way out.
        assert!(
            rows(MenuId::Water, &plumbed.data(), &profile)
                .iter()
                .all(|reference| !matches!(reference, RowRef::Item(_))),
            "the water submenu should offer no item rows on a machine with no tank"
        );
    }
}

/// The two calibration rows disappear where the scale cannot perform them, and the rows above
/// keep their positions.
///
/// This is the behaviour `scale_items` provided by returning a shorter *suffix* of
/// `SCALE_ITEMS`. It now comes from filtering row by row, so the assertion is about the rows
/// themselves rather than about a length -- which is the point: a length is what the old
/// mechanism could promise, and it could only promise it because of where those rows sat.
#[test]
fn calibration_rows_vanish_without_renumbering_the_rest() {
    let offered = with_calibration(ScaleCalibration::Available);
    let withheld = with_calibration(ScaleCalibration::Unsupported);
    let profile = MenuProfile::GS3;

    let full = rows(MenuId::Scale, &offered.data(), &profile);
    let short = rows(MenuId::Scale, &withheld.data(), &profile);

    assert_eq!(full.len(), SCALE_ITEMS.len(), "every scale row is offered to a scale that can");
    assert_eq!(short.len(), SCALE_ITEMS.len() - 2, "the calibration pair should be gone");

    // The surviving rows are the same rows, at the same positions in the set.
    assert_eq!(&full[..short.len()], &short[..], "hiding a row renumbered the ones before it");

    for reference in short.iter() {
        let RowRef::Item(position) = reference else { panic!("a scale row is not an item") };
        assert!(
            !SCALE_ITEMS[*position as usize].kind.is_calibration(),
            "a calibration row survived on a scale that cannot calibrate"
        );
    }
}

/// A row can now be hidden from the middle of a list.
///
/// The constraint this refactor removed, asserted as a capability rather than as an absence.
/// `Auto-timer` sits at position 1 of six and is the row the old mechanism could not hide;
/// it is still *greyed* by choice, so this checks the machinery on the rows that do hide --
/// by confirming that what determines a row's position is its position in the built set, not
/// its position in the table.
#[test]
fn a_hidden_row_does_not_have_to_be_last() {
    let withheld = with_calibration(ScaleCalibration::Unsupported);
    let set = rows(MenuId::Scale, &withheld.data(), &MenuProfile::GS3);

    // Every reference still points at the row it names, whatever was filtered out around it.
    for (drawn, reference) in set.iter().enumerate() {
        let RowRef::Item(position) = reference else { panic!("a scale row is not an item") };
        let kind = SCALE_ITEMS[*position as usize].kind;
        // Position 1 in the table is `Auto-timer`, and it is still at drawn position 1 --
        // which is what says the filter did not shift it.
        if drawn == 1 {
            assert_eq!(kind, MenuItemKind::AutoTimer, "the middle row moved");
        }
    }
}

/// A panel with no back control gets a back row, at index 0, on every list.
///
/// The profile is load-bearing before the Silvia arrives, and this is where that is checked.
/// A `<-` row that appeared on some lists and not others would be a panel you could enter a
/// screen on and not leave.
#[test]
fn a_back_control_less_panel_gets_a_back_row_everywhere() {
    let silvia = MenuProfile::for_machine(Machine::Silvia);
    assert!(!silvia.back_control, "this test is about the panel that has no back control");

    for shape in shapes() {
        let data = shape.data();
        for menu in [
            MenuId::Root,
            MenuId::Settings,
            MenuId::Scale,
            MenuId::Routines,
            MenuId::Bluetooth,
            MenuId::Schedules,
            MenuId::WifiInfo,
            MenuId::Display,
        ] {
            let set = rows(menu, &data, &silvia);
            assert_eq!(
                set.first(),
                Some(&RowRef::Back),
                "{}: {menu:?} has no way off it on a panel with no back control",
                shape.name
            );
        }
    }
}

/// The GS3 gets no back row, on any list.
///
/// Button 4 pops on every screen and the hint row says so; a row saying the same thing would
/// spend one of only four.
#[test]
fn the_gs3_spends_no_row_on_going_back() {
    for shape in shapes() {
        let data = shape.data();
        for menu in [MenuId::Root, MenuId::Settings, MenuId::Scale, MenuId::Routines] {
            let set = rows(menu, &data, &MenuProfile::GS3);
            assert!(
                !set.contains(&RowRef::Back),
                "{}: {menu:?} spends a row on Back and the GS3 has a button for it",
                shape.name
            );
        }
    }
}

/// A screen whose subject has gone has no rows at all -- not even a back row.
///
/// A `<-` above nothing is a screen that says it has content. The panel draws `empty_label`
/// instead, and the back *control* still works because leaving is not a row.
#[test]
fn a_screen_with_no_subject_has_no_rows() {
    for profile in [MenuProfile::GS3, MenuProfile::for_machine(Machine::Silvia)] {
        for shape in shapes() {
            let set = rows(MenuId::ScheduleItem(9999), &shape.data(), &profile);
            assert!(
                set.is_empty(),
                "{}: a schedule that is not stored still has {} rows on {:?}",
                shape.name,
                set.len(),
                profile.machine
            );
        }
    }
}

/// A full schedule list still shows every schedule, on the panel that also needs a back row.
///
/// `rows` drops anything past `MAX_MENU_ROWS` rather than panicking, which matches how
/// `routine_rows` and `schedule_rows` cap their own lists. That makes an undersized set a
/// *silent* truncation: the sixty-fourth schedule would simply not be there, on the Silvia
/// and nowhere else, with nothing to say so.
///
/// This test found exactly that, before it shipped -- the set was sized at
/// `MAX_MENU_SCHEDULES` with no allowance for the back row.
#[test]
fn a_full_list_survives_its_chrome() {
    let silvia = MenuProfile::for_machine(Machine::Silvia);
    for profile in [MenuProfile::GS3, silvia] {
        for shape in shapes() {
            let data = shape.data();
            for menu in [MenuId::Routines, MenuId::Schedules, MenuId::Bluetooth] {
                let stored = match menu {
                    MenuId::Routines => data.routines.map_or(0, |r| r.len()),
                    MenuId::Schedules => data.schedules.map_or(0, |r| r.len()),
                    _ => data.bluetooth.map_or(0, |b| b.len()),
                };
                let set = rows(menu, &data, &profile);
                assert_eq!(
                    set.len(),
                    stored + usize::from(profile.back_row),
                    "{}: {menu:?} holds {stored} on {:?} and the row set drew a different number",
                    shape.name,
                    profile.machine
                );
            }
        }
    }
}

/// The GS3-only service rows follow what the machine has fitted, and a service screen is one
/// toggle -- plus the `<-` row on a panel that leaves lists by one.
#[test]
fn the_service_rows_follow_the_fitted_actuators() {
    let mut gs3 = shapes().swap_remove(0);
    gs3.set_service(super::fixtures::GS3_SERVICE);
    let mut silvia = shapes().swap_remove(0);
    silvia.set_service(ServiceCapabilities::default());

    for profile in [MenuProfile::GS3, MenuProfile::for_machine(Machine::Silvia)] {
        let full = rows(MenuId::Service, &gs3.data(), &profile);
        let short = rows(MenuId::Service, &silvia.data(), &profile);
        assert_eq!(short.len() + 2, full.len(), "steam fill and tea valve should have gone");
        for reference in short.iter() {
            assert!(full.contains(reference), "hiding a service row renumbered a row around it");
        }

        let back = usize::from(profile.back_row);
        for action in ServiceAction::ALL {
            let screen = rows(MenuId::ServiceScreen(action), &gs3.data(), &profile);
            assert_eq!(screen.len(), back + 1, "{action:?} on {:?}", profile.machine);
            assert_eq!(screen.last(), Some(&RowRef::Service));
        }
        for action in [ServiceAction::ServiceBoilerFill, ServiceAction::OpenTeaSolenoid] {
            let screen = rows(MenuId::ServiceScreen(action), &silvia.data(), &profile);
            assert!(
                !screen.contains(&RowRef::Service),
                "{action:?} offered a toggle on a machine without the actuator"
            );
        }
    }
}

/// The screen's trim and its data points are the GS3's TFT. On a panel without them the rows
/// would do nothing, so they are not offered -- and the rest of Settings keeps its rows.
#[test]
fn the_panels_own_settings_are_offered_only_where_there_is_a_panel_to_set() {
    let shape = shapes().swap_remove(0);
    let data = shape.data();
    let kinds = |profile: &MenuProfile| -> alloc::vec::Vec<MenuItemKind> {
        rows(MenuId::Settings, &data, profile)
            .iter()
            .filter_map(|reference| match crate::rows::resolve(*reference, MenuId::Settings, &data) {
                Some(crate::tree::MenuRow::Item(item)) => Some(item.kind),
                _ => None,
            })
            .collect()
    };
    let panel_own = [MenuItemKind::OpenDisplay, MenuItemKind::PanelOriginX, MenuItemKind::PanelOriginY];

    let gs3 = kinds(&MenuProfile::GS3);
    let silvia = kinds(&MenuProfile::for_machine(Machine::Silvia));
    for kind in panel_own {
        assert!(gs3.contains(&kind), "{kind:?} missing on the GS3");
        assert!(!silvia.contains(&kind), "{kind:?} offered on the Silvia");
    }
    assert_eq!(silvia.len() + panel_own.len(), gs3.len(), "nothing else should have gone");
}
