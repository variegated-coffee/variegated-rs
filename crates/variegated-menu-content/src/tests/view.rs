//! What a renderer is handed, checked without drawing anything.
//!
//! This is the half of the display that *can* be tested. Nothing here draws a pixel, and
//! nothing here can: what it asserts is that the window a panel is given is the window it
//! should draw -- the right rows, the right one marked, and a scrollbar that agrees with both.
//!
//! Worth having precisely because the other half cannot be tested at all. Neither firmware can
//! host a test binary, so a renderer regression is invisible to every check in the repository
//! and to all six build configurations. Narrowing what a renderer decides for itself is the
//! only lever there is.

use variegated_controller_types::ServiceAction;

use crate::machine::{MenuIntent, MenuMachine};
use crate::profile::{Machine, MenuProfile};
use crate::rows::rows;
use crate::tree::MenuId;

use super::fixtures::shapes;

/// Every menu the fixtures can address, as a list screen.
fn list_menus() -> [MenuId; 11] {
    [
        MenuId::Root,
        MenuId::Settings,
        MenuId::Scale,
        MenuId::Routines,
        MenuId::Bluetooth,
        MenuId::Schedules,
        MenuId::WifiInfo,
        MenuId::Display,
        MenuId::Service,
        MenuId::ServiceScreen(ServiceAction::BrewBoilerFill),
        MenuId::ServiceScreen(ServiceAction::ServiceBoilerFill),
    ]
}

/// A screen never offers more rows than the panel has room for.
///
/// `heapless::Vec::push` drops on overflow rather than panicking, so a window wider than the
/// panel would be silently short rather than obviously wrong.
#[test]
fn a_screen_fits_the_panel_it_is_for() {
    for profile in [MenuProfile::GS3, MenuProfile::for_machine(Machine::Silvia)] {
        for shape in shapes() {
            for menu in list_menus() {
                let mut machine = MenuMachine::closed();
                machine.handle_open(menu);
                let data = shape.data();
                let Some(screen) = machine.screen(&data, &profile) else { continue };
                assert!(
                    screen.rows.len() <= profile.visible_rows,
                    "{}: {menu:?} handed {:?} {} rows for a {}-row panel",
                    shape.name,
                    profile.machine,
                    screen.rows.len(),
                    profile.visible_rows
                );
            }
        }
    }
}

/// Exactly one row of a non-empty screen is marked selected, and the index agrees with it.
///
/// The character LCD draws only the selected row, so a screen with none is a blank display
/// and a screen with two is a coin flip about which one Select acts on.
#[test]
fn exactly_one_row_is_selected() {
    for profile in [MenuProfile::GS3, MenuProfile::for_machine(Machine::Silvia)] {
        for shape in shapes() {
            for menu in list_menus() {
                let mut machine = MenuMachine::closed();
                machine.handle_open(menu);

                // Walk the whole list, checking at every stop.
                let data = shape.data();
                let length = rows(menu, &data, &profile).len();
                for _ in 0..length.max(1) {
                    let data = shape.data();
                    let Some(screen) = machine.screen(&data, &profile) else { continue };

                    let marked = screen.rows.iter().filter(|row| row.selected).count();
                    if screen.empty.is_some() {
                        assert_eq!(marked, 0, "{}: an empty {menu:?} marked a row", shape.name);
                        continue;
                    }

                    assert_eq!(
                        marked, 1,
                        "{}: {menu:?} marked {marked} rows on {:?}",
                        shape.name, profile.machine
                    );
                    let index = screen.selected.expect("a marked row has an index");
                    assert!(
                        screen.rows[index].selected,
                        "{}: {menu:?} says row {index} is selected and the row disagrees",
                        shape.name
                    );
                    assert!(
                        core::ptr::eq(
                            screen.selected_row().unwrap(),
                            &screen.rows[index]
                        ),
                        "{}: {menu:?} hands back a different row than it marked",
                        shape.name
                    );

                    machine.handle(MenuIntent::Next, &data, &shape.ctx, &profile);
                }
            }
        }
    }
}

/// The position a panel prints is one-based and inside the list.
///
/// `1/8`, never `0/8` and never `9/8`. The character LCD spends six of its sixteen columns on
/// this, and a machine that had 32 schedules and printed `33/32` would be saying the list is
/// longer than it can reach.
#[test]
fn the_position_is_one_based_and_in_range() {
    for profile in [MenuProfile::GS3, MenuProfile::for_machine(Machine::Silvia)] {
        for shape in shapes() {
            for menu in list_menus() {
                let mut machine = MenuMachine::closed();
                machine.handle_open(menu);

                let data = shape.data();
                let length = rows(menu, &data, &profile).len();
                for _ in 0..length.max(1) {
                    let data = shape.data();
                    let Some(screen) = machine.screen(&data, &profile) else { continue };
                    match screen.position {
                        None => assert!(
                            screen.empty.is_some(),
                            "{}: {menu:?} has rows and no position",
                            shape.name
                        ),
                        Some((position, total)) => {
                            assert!(
                                position >= 1 && position <= total,
                                "{}: {menu:?} printed {position}/{total}",
                                shape.name
                            );
                            assert_eq!(
                                total, length,
                                "{}: {menu:?} printed a total of {total} against {length} rows",
                                shape.name
                            );
                        }
                    }
                    machine.handle(MenuIntent::Next, &data, &shape.ctx, &profile);
                }
            }
        }
    }
}

/// An empty screen offers no rows, and says what to show instead.
///
/// Two blank rows on the character LCD read as a crashed display: no title, no hint, and one
/// button out of it. A machine with nothing paired opening Bluetooth is the *default* state,
/// not an edge case.
#[test]
fn an_empty_screen_says_so() {
    for profile in [MenuProfile::GS3, MenuProfile::for_machine(Machine::Silvia)] {
        for shape in shapes() {
            for menu in list_menus() {
                let mut machine = MenuMachine::closed();
                machine.handle_open(menu);
                let data = shape.data();
                let Some(screen) = machine.screen(&data, &profile) else { continue };

                if screen.empty.is_none() {
                    continue;
                }
                assert!(screen.rows.is_empty(), "{}: an empty {menu:?} had rows", shape.name);
                assert!(screen.selected.is_none(), "{}: an empty {menu:?} selected", shape.name);
                assert!(
                    !screen.empty.unwrap().is_empty(),
                    "{}: an empty {menu:?} had nothing to say",
                    shape.name
                );
                assert!(!screen.title.is_empty(), "{}: an empty {menu:?} had no title", shape.name);
            }
        }
    }
}

/// The thumb the screen hands back never leaves the track, on either panel's track height.
///
/// A panel computing its own is how one got drawn to y=68 on a 64-pixel display. The screen
/// delegates to the shared arithmetic; this checks it delegates the *geometry* the rows were
/// actually built from.
#[test]
fn the_thumb_agrees_with_the_rows() {
    for (profile, track) in [
        (MenuProfile::GS3, 18 * 4u32),
        (MenuProfile::for_machine(Machine::Silvia), 52),
    ] {
        for shape in shapes() {
            for menu in list_menus() {
                let mut machine = MenuMachine::closed();
                machine.handle_open(menu);

                let data = shape.data();
                let length = rows(menu, &data, &profile).len();
                for _ in 0..length.max(1) {
                    let data = shape.data();
                    let Some(screen) = machine.screen(&data, &profile) else { continue };
                    if let Some((y, height)) = screen.thumb(track) {
                        assert!(
                            y + height <= track,
                            "{}: {menu:?} thumb runs to {} on a {track}px track",
                            shape.name,
                            y + height
                        );
                        assert!(
                            length > profile.visible_rows,
                            "{}: {menu:?} drew a thumb for a list that fits",
                            shape.name
                        );
                    }
                    machine.handle(MenuIntent::Next, &data, &shape.ctx, &profile);
                }
            }
        }
    }
}

/// An editor screen has an editor and no rows; a list has rows and no editor.
///
/// Both panels branch on this before drawing anything, and a screen that was both would draw
/// a value over a list.
#[test]
fn a_screen_is_a_list_or_an_editor_and_not_both() {
    let shape = shapes().swap_remove(0);
    let profile = MenuProfile::GS3;

    for menu in [
        MenuId::Settings,
        MenuId::EditBrewTemperature,
        MenuId::EditPanelOriginX,
        MenuId::EditScheduleTime(1),
    ] {
        let mut machine = MenuMachine::closed();
        machine.handle_open(menu);
        let data = shape.data();
        let Some(screen) = machine.screen(&data, &profile) else { continue };

        if screen.kind == crate::tree::MenuKind::List {
            assert!(screen.editor.is_none(), "{menu:?} is a list and carries an editor");
        } else {
            assert!(screen.rows.is_empty(), "{menu:?} is an editor and carries rows");
            assert!(screen.position.is_none(), "{menu:?} is an editor and printed a position");
        }
    }
}

/// Copying a screen out of its data changes nothing about it.
///
/// The copy exists so a renderer in another task can draw without holding the fetched lists.
/// If it lost or altered anything on the way, that renderer would be drawing a screen the
/// input task never resolved -- which is the disagreement the copy exists to prevent.
#[test]
fn an_owned_screen_says_the_same_thing() {
    for profile in [MenuProfile::GS3, MenuProfile::for_machine(Machine::Silvia)] {
        for shape in shapes() {
            for menu in list_menus() {
                let mut machine = MenuMachine::closed();
                machine.handle_open(menu);

                let data = shape.data();
                let length = rows(menu, &data, &profile).len();
                for _ in 0..length.max(1) {
                    let data = shape.data();
                    let Some(screen) = machine.screen(&data, &profile) else { continue };
                    let owned = screen.to_owned(&shape.ctx, "an-ssid");

                    assert_eq!(owned.id, screen.id, "{}: {menu:?} changed screen", shape.name);
                    assert_eq!(owned.rows.len(), screen.rows.len(), "{}: rows lost", shape.name);
                    assert_eq!(owned.selected, screen.selected, "{}: selection moved", shape.name);
                    assert_eq!(owned.position, screen.position, "{}: position moved", shape.name);
                    assert_eq!(owned.empty, screen.empty, "{}: emptiness changed", shape.name);
                    assert_eq!(owned.title.as_str(), screen.title, "{}: title cut", shape.name);

                    for (copied, original) in owned.rows.iter().zip(screen.rows.iter()) {
                        assert_eq!(
                            copied.label.as_str(),
                            original.label(&shape.ctx),
                            "{}: {menu:?} label cut by the copy",
                            shape.name
                        );
                        assert_eq!(copied.value, original.value(&shape.ctx), "{}: value", shape.name);
                        assert_eq!(copied.selected, original.selected, "{}: mark", shape.name);
                        assert_eq!(copied.is_back, original.is_back(), "{}: back row", shape.name);
                    }

                    // The thumb is arithmetic over `nav` and `geometry`, both copied; if either
                    // drifted the scrollbar would disagree with the rows beside it.
                    assert_eq!(owned.thumb(52), screen.thumb(52), "{}: thumb", shape.name);

                    machine.handle(MenuIntent::Next, &data, &shape.ctx, &profile);
                }
            }
        }
    }
}

/// Every label a copy has to hold fits the buffer it is copied into.
///
/// `heapless::String::push_str` truncates rather than failing, so an undersized
/// `ROW_LABEL_LEN` would silently shorten a routine name -- and the row would still be
/// pressable, still run the right routine, and read wrong.
#[test]
fn no_label_is_truncated_by_the_copy() {
    for profile in [MenuProfile::GS3, MenuProfile::for_machine(Machine::Silvia)] {
        for shape in shapes() {
            for menu in list_menus() {
                let mut machine = MenuMachine::closed();
                machine.handle_open(menu);
                let data = shape.data();
                let Some(screen) = machine.screen(&data, &profile) else { continue };

                for row in screen.rows.iter() {
                    assert!(
                        row.label(&shape.ctx).len() <= crate::view::ROW_LABEL_LEN,
                        "{}: {menu:?} has a {}-byte label against a {}-byte buffer",
                        shape.name,
                        row.label(&shape.ctx).len(),
                        crate::view::ROW_LABEL_LEN
                    );
                }
                assert!(
                    screen.title.len() <= crate::view::TITLE_LEN,
                    "{}: {menu:?} has a {}-byte title against a {}-byte buffer",
                    shape.name,
                    screen.title.len(),
                    crate::view::TITLE_LEN
                );
            }
        }
    }
}

/// The back row is the first row, and draws no content of its own.
///
/// Each panel draws its own glyph for it -- `<-` in sixteen columns and an arrow on 128x64 are
/// not the same string -- so handing one a label would mean two panels wording the same row
/// differently.
#[test]
fn the_back_row_carries_no_content() {
    let silvia = MenuProfile::for_machine(Machine::Silvia);
    for shape in shapes() {
        for menu in list_menus() {
            let mut machine = MenuMachine::closed();
            machine.handle_open(menu);
            let data = shape.data();
            let Some(screen) = machine.screen(&data, &silvia) else { continue };
            let Some(first) = screen.rows.first() else { continue };

            assert!(first.is_back(), "{}: {menu:?} does not start with a back row", shape.name);
            assert_eq!(first.label(&shape.ctx), "", "{}: the back row has a label", shape.name);
            assert!(first.value(&shape.ctx).is_none(), "{}: the back row has a value", shape.name);
        }
    }
}
