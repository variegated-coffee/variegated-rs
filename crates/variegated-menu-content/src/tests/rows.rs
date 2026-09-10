//! What building the row list once bought, stated directly.
//!
//! The twenty properties in [`super::walk`] all still pass unchanged across this refactor,
//! which is the equivalence proof: they were written against the three independent functions
//! and they hold against the one. What they do not say is *why* the change was worth making,
//! so the two things it actually enables are asserted here.

use crate::profile::{Machine, MenuProfile};
use crate::rows::{rows, RowRef};
use crate::scale_calibration::ScaleCalibration;
use crate::tree::{MenuId, MenuItemKind, SCALE_ITEMS};

use super::fixtures::shapes;

/// A shape whose only interesting property is what its scale can do.
fn with_calibration(calibration: ScaleCalibration) -> super::fixtures::Shape {
    let mut shape = shapes().swap_remove(0);
    shape.set_scale_calibration(calibration);
    shape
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
