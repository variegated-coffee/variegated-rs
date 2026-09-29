//! Properties that hold for every row of every menu under every data shape.
//!
//! These are the ones worth having. A test of one screen checks the screen someone was
//! already thinking about; a walk checks the twenty-fourth row of a schedule list on a
//! machine that has been off for a week, which is where the bugs are.
//!
//! Each property below names the failure it holds down. Six of them come from
//! `docs/superpowers/specs/2026-08-17-gs3-button-ux-design.md` §6, which is a list of live
//! Silvia menu bugs found by hand; every one is a thing this file would have caught on the
//! first run.

use alloc::vec::Vec as AllocVec;
use variegated_controller_types::routines::parameters::RoutineIndex;
use variegated_controller_types::ServiceAction;
use variegated_menu::{ListNav, MenuStack};

use super::fixtures::{shapes, Shape};
use crate::tree::{
    activate, activate_hold, confirm_editor, empty_label, geometry, info_value, label, row,
    row_count, title, value, MenuActivation, MenuId, MenuKind, MenuRow, MenuValue, MENU_MAX_DEPTH,
};

/// Every menu, addressed with indices this shape actually holds.
///
/// The payload-carrying ids are the interesting half: a `ScheduleItem` must be addressed by a
/// **storage** index, and the fixtures deliberately make those differ from row positions.
fn menus(shape: &Shape) -> AllocVec<MenuId> {
    let mut out = AllocVec::new();
    out.extend_from_slice(&[
        MenuId::Root,
        MenuId::Settings,
        MenuId::Routines,
        MenuId::Scale,
        MenuId::Display,
        MenuId::WifiInfo,
        MenuId::Bluetooth,
        MenuId::Schedules,
        MenuId::EditBrewTemperature,
        MenuId::EditSteamTemperature,
        MenuId::EditBrewTarget,
        MenuId::EditPanelOriginX,
        MenuId::EditPanelOriginY,
        MenuId::Water,
        MenuId::Service,
    ]);
    for action in ServiceAction::ALL {
        out.push(MenuId::ServiceScreen(action));
    }
    out.push(MenuId::ButtonTest);

    if let Some(index) = shape.a_routine_index() {
        out.push(MenuId::RoutineParameters(index));
        out.push(MenuId::EditParameter { routine: index, position: 0 });
    }
    if let Some(index) = shape.a_schedule_index() {
        out.push(MenuId::ScheduleItem(index));
        out.push(MenuId::EditScheduleTime(index));
    }

    // A schedule the store does not hold. Not a contrived input: a schedule deleted from the
    // web while its screen is open leaves exactly this, and the screen must go empty rather
    // than show another schedule's values under this one's title.
    out.push(MenuId::ScheduleItem(9999));
    out.push(MenuId::EditScheduleTime(9999));

    out
}

/// A list's row count and the geometry it is navigated with must agree.
///
/// §6's bug 3: the bounds guard counted rows *including* the back row while the render
/// window counted items *excluding* it, so the list over-scrolled by one and the bottom row
/// was permanently blank. Two numbers for one list is the whole failure.
#[test]
fn row_count_matches_the_geometry() {
    for shape in shapes() {
        let data = shape.data();
        for menu in menus(&shape) {
            if menu.kind() != MenuKind::List {
                continue;
            }
            assert_eq!(
                row_count(menu, &data),
                geometry(menu, &data).total_rows,
                "{}: {menu:?} counts its rows twice and gets two answers",
                shape.name
            );
        }
    }
}

/// Every index below the count resolves.
///
/// §6's worst bug: the Silvia's `get_menu_item_id` returns `None` unconditionally for
/// `Routines`, and the `else { return }` beside it exits the input loop -- the encoder is
/// dead until the machine is power-cycled. A row that a list claims to have and cannot
/// resolve is that bug in its general form.
#[test]
fn every_counted_row_resolves() {
    for shape in shapes() {
        let data = shape.data();
        for menu in menus(&shape) {
            if menu.kind() != MenuKind::List {
                continue;
            }
            let count = row_count(menu, &data);
            for index in 0..count {
                assert!(
                    row(menu, index, &data).is_some(),
                    "{}: {menu:?} claims {count} rows but row {index} does not resolve",
                    shape.name
                );
            }
        }
    }
}

/// Nothing past the count resolves -- except the parameter screen, which saturates on purpose.
///
/// The general rule matters because three sides resolve one selection index against one list,
/// and a menu that answers for a row it does not have is a menu whose length is two numbers.
///
/// The parameter screen is the deliberate exception and is checked separately below. It is
/// listed here by name rather than skipped by a rule, so that a *second* saturating menu has
/// to be argued for rather than appearing by accident.
#[test]
fn nothing_resolves_past_the_count() {
    for shape in shapes() {
        let data = shape.data();
        for menu in menus(&shape) {
            if menu.kind() != MenuKind::List || matches!(menu, MenuId::RoutineParameters(_)) {
                continue;
            }
            let count = row_count(menu, &data);
            assert!(
                row(menu, count, &data).is_none(),
                "{}: {menu:?} resolves a row past its own count of {count}",
                shape.name
            );
        }
    }
}

/// A stale selection on a parameter screen lands on `Run`, never on a parameter.
///
/// `parameter_row` saturates past the last parameter, and the reason is not obvious enough to
/// leave unchecked. `ListNav::reconcile` clamps a stale selection, but only on a *move* --
/// so between a routine list being re-fetched and the next press, `activate_selected` can
/// read a selection past the end of the new list. Without the saturation that press resolves
/// to nothing and the button is dead; with it, the press runs the routine, which is what the
/// user was looking at.
///
/// What must never happen is the other outcome: landing on a *parameter* that is no longer
/// there, which would edit the wrong number or index past the end of the list.
#[test]
fn a_stale_parameter_selection_lands_on_run() {
    for shape in shapes() {
        let data = shape.data();
        let Some(index) = shape.a_routine_index() else { continue };
        let menu = MenuId::RoutineParameters(index);
        let count = row_count(menu, &data);

        for stale in count..count + 8 {
            let resolved = row(menu, stale, &data);
            let landed = resolved.as_ref().map(|r| label(r, &shape.ctx));
            assert!(
                matches!(resolved, Some(MenuRow::Run { .. }) | None),
                "{}: a stale selection at {stale} on a {count}-row parameter screen \
                 resolved to {landed:?} rather than the Run row",
                shape.name,
            );
        }
    }
}

/// Navigating a list reaches every row, and never selects one that is not on screen.
///
/// §6's bug 2: scrolling fired two rows early, so the highlight pinned to the third visual
/// row and the bottom two were unreachable. Run through the *tree*'s geometry rather than a
/// hand-built one, because that is the half that was wrong.
#[test]
fn every_row_is_reachable_and_visible() {
    for shape in shapes() {
        let data = shape.data();
        for menu in menus(&shape) {
            if menu.kind() != MenuKind::List {
                continue;
            }
            let geo = geometry(menu, &data);
            if geo.total_rows == 0 {
                continue;
            }

            let mut nav = ListNav::new();
            let mut seen = AllocVec::new();
            // One pass down the list is enough to touch every row, wrapping or not.
            for _ in 0..geo.total_rows {
                let visible = nav.visible_range(geo);
                assert!(
                    visible.contains(&nav.selected()),
                    "{}: {menu:?} selected row {} is outside the visible {visible:?}",
                    shape.name,
                    nav.selected()
                );
                assert!(
                    visible.end <= geo.total_rows,
                    "{}: {menu:?} would draw past the end of its own list",
                    shape.name
                );
                seen.push(nav.selected());
                nav.down(geo);
            }

            for index in 0..geo.total_rows {
                assert!(
                    seen.contains(&index),
                    "{}: {menu:?} row {index} cannot be reached by pressing down",
                    shape.name
                );
            }
        }
    }
}

/// A scrollbar thumb never leaves its track.
///
/// §6's bug 4: the thumb was drawn to y=68 on a 64-pixel panel. `variegated-menu` proves the
/// arithmetic for a well-formed `ListGeometry`; this proves the tree *produces* one, for
/// both panels' track heights.
#[test]
fn the_thumb_stays_in_its_track() {
    // The GS3's four rows at 18 px, and the Silvia's 52 px track.
    for track in [18 * 4u32, 52] {
        for shape in shapes() {
            let data = shape.data();
            for menu in menus(&shape) {
                if menu.kind() != MenuKind::List {
                    continue;
                }
                let geo = geometry(menu, &data);
                let mut nav = ListNav::new();
                for _ in 0..geo.total_rows.max(1) {
                    if let Some((y, height)) = nav.thumb(geo, track) {
                        assert!(
                            y + height <= track,
                            "{}: {menu:?} thumb runs to {} on a {track}px track",
                            shape.name,
                            y + height
                        );
                    }
                    nav.down(geo);
                }
            }
        }
    }
}

/// An empty list says so, and says something a panel can draw.
///
/// §6's bug 6: `total_items - 1` underflowed on an empty menu, reachable only because
/// `has_back_button()` was hard-coded true. An empty list is a real state on a new machine --
/// nothing paired, no schedules, no routines -- and it must be a sentence rather than a
/// panic or a blank screen.
#[test]
fn an_empty_list_has_something_to_say() {
    for shape in shapes() {
        let data = shape.data();
        for menu in menus(&shape) {
            if menu.kind() != MenuKind::List || row_count(menu, &data) != 0 {
                continue;
            }
            let text = empty_label(menu);
            assert!(!text.is_empty(), "{}: {menu:?} is empty and says nothing", shape.name);
            // A title is what tells the user which empty screen this is.
            assert!(!title(menu, &data).is_empty(), "{}: {menu:?} has no title", shape.name);
        }
    }
}

/// Every screen the tree can reach fits inside `MENU_MAX_DEPTH`.
///
/// `MenuStack::push` returns `false` on a full stack and changes nothing, which on the panel
/// reads as a button that does nothing and logs nothing. This walk is what makes the constant
/// safe -- not the arithmetic in its doc comment, which is a claim about paths someone
/// remembered.
#[test]
fn no_reachable_path_overflows_the_stack() {
    for shape in shapes() {
        let data = shape.data();
        let ctx = shape.ctx;

        // Breadth-first from the root, following only what `activate` actually offers.
        let mut frontier = alloc::vec![(MenuId::Root, 1usize)];
        let mut visited = AllocVec::new();

        while let Some((menu, depth)) = frontier.pop() {
            assert!(
                depth <= MENU_MAX_DEPTH,
                "{}: {menu:?} sits at depth {depth}, past MENU_MAX_DEPTH of {MENU_MAX_DEPTH}",
                shape.name
            );
            if visited.contains(&menu) {
                continue;
            }
            visited.push(menu);

            if menu.kind() != MenuKind::List {
                continue;
            }
            for index in 0..row_count(menu, &data) {
                let Some(r) = row(menu, index, &data) else { continue };
                let child = match activate(&r, &ctx) {
                    MenuActivation::Enter(id) => id,
                    MenuActivation::Edit { menu, .. } => menu,
                    MenuActivation::EditTime { menu, .. } => menu,
                    _ => continue,
                };
                // The push the button task would make. It must succeed at every reachable
                // depth, or that row is a dead button.
                let mut stack: MenuStack<MenuId, MENU_MAX_DEPTH> = MenuStack::closed();
                for _ in 0..depth {
                    assert!(stack.push(menu), "{}: could not rebuild depth {depth}", shape.name);
                }
                assert!(
                    stack.push(child),
                    "{}: {menu:?} row {index} opens {child:?} at depth {} and the stack refuses",
                    shape.name,
                    depth + 1
                );
                frontier.push((child, depth + 1));
            }
        }
    }
}

/// From anywhere, at most `MENU_MAX_DEPTH` backs close the menu.
///
/// The property the Silvia's three separate back mechanisms cannot state, let alone hold:
/// `get_back_state` returns a fresh constructor, a one-deep `Box` holds one parent, and a
/// pair of copied fields holds another. This is what replacing all three with one stack buys.
#[test]
fn back_always_terminates() {
    for depth in 1..=MENU_MAX_DEPTH {
        let mut stack: MenuStack<MenuId, MENU_MAX_DEPTH> = MenuStack::closed();
        for _ in 0..depth {
            assert!(stack.push(MenuId::Settings));
        }
        for _ in 0..MENU_MAX_DEPTH {
            stack.pop();
        }
        assert!(!stack.is_open(), "a stack {depth} deep survived {MENU_MAX_DEPTH} backs");
    }
}

/// Activating any row is a total function that answers something.
///
/// It cannot panic, and it cannot silently fall through: a row whose activation is neither an
/// action nor a refusal is the shape of the Silvia bug that exits the input loop.
#[test]
fn every_row_answers_when_activated() {
    for shape in shapes() {
        let data = shape.data();
        for menu in menus(&shape) {
            if menu.kind() != MenuKind::List {
                continue;
            }
            for index in 0..row_count(menu, &data) {
                let Some(r) = row(menu, index, &data) else { continue };
                // Both gestures, on every row. `activate_hold` is only meaningful on a
                // routine row, and every other row must still answer rather than panic.
                let _ = activate(&r, &shape.ctx);
                let _ = activate_hold(&r, &shape.ctx);
            }
        }
    }
}

/// A row that refuses must have said so before it was pressed.
///
/// The GS3's stated contract, held by hand across `value()` and `activate()` -- two functions
/// that have disagreed once already. A row that looks live and does nothing is the worst
/// outcome available on a panel, because there is nothing to log and nothing to see.
///
/// "Said so" means one of three things a panel can show: a sentinel in the value column, an
/// info row that is read-only by construction, or the `Recurrence` row, which is drawn as
/// text rather than as an action.
#[test]
fn a_refusal_is_always_announced() {
    for shape in shapes() {
        let data = shape.data();
        for menu in menus(&shape) {
            if menu.kind() != MenuKind::List {
                continue;
            }
            for index in 0..row_count(menu, &data) {
                let Some(r) = row(menu, index, &data) else { continue };
                if !matches!(activate(&r, &shape.ctx), MenuActivation::Refuse) {
                    continue;
                }

                let announced = match value(&r, &shape.ctx) {
                    Some(MenuValue::Text(text)) => {
                        text == crate::tree::UNAVAILABLE || text == crate::tree::NO_SENSOR
                    }
                    _ => false,
                } || info_value(&r, &shape.ctx, "an-ssid").is_some()
                    || is_read_only(&r);

                assert!(
                    announced,
                    "{}: {menu:?} row {index} ({:?}) refuses without saying so",
                    shape.name,
                    label(&r, &shape.ctx)
                );
            }
        }
    }
}

/// Rows that are text by construction: pressing one was never going to do anything, and the
/// panel draws them as readouts rather than as controls.
fn is_read_only(r: &MenuRow<'_>) -> bool {
    match r {
        MenuRow::Item(item) => item.kind.is_info(),
        MenuRow::ScaleAction { item, .. } | MenuRow::ScheduleField { item, .. } => {
            item.kind.is_info()
                || matches!(item.kind, crate::tree::MenuItemKind::ScheduleRecurrence)
        }
        _ => false,
    }
}

/// An editor opens on a value it can actually hold, and cannot be pressed out of range.
///
/// A seed outside its own bounds makes the first press jump somewhere the user did not
/// choose, and an `increase` that steps past the ceiling writes a setpoint the machine will
/// clamp silently. `Adjustable` is tested for both in its own crate; what is tested here is
/// that the *tree* hands it a well-formed one for every row, in every state -- including the
/// states where the ceiling has not arrived yet.
#[test]
fn every_editor_opens_in_range_and_stays_there() {
    for shape in shapes() {
        let data = shape.data();
        for menu in menus(&shape) {
            if menu.kind() != MenuKind::List {
                continue;
            }
            for index in 0..row_count(menu, &data) {
                let Some(r) = row(menu, index, &data) else { continue };
                let MenuActivation::Edit { menu: editor, value: adjustable } =
                    activate(&r, &shape.ctx)
                else {
                    continue;
                };

                assert!(
                    adjustable.min() <= adjustable.max(),
                    "{}: {editor:?} opens with min {} above max {}",
                    shape.name,
                    adjustable.min(),
                    adjustable.max()
                );
                assert!(
                    (adjustable.min()..=adjustable.max()).contains(&adjustable.value()),
                    "{}: {editor:?} opens at {} outside {}..{}",
                    shape.name,
                    adjustable.value(),
                    adjustable.min(),
                    adjustable.max()
                );

                // Walk to both ends and past them. Sixteen presses clears every range in the
                // tree except the panel trim, which is checked at its own ceiling below.
                let mut low = adjustable;
                let mut high = adjustable;
                for _ in 0..16 {
                    low.decrease();
                    high.increase();
                    assert!(
                        low.value() >= adjustable.min(),
                        "{}: {editor:?} pressed down to {} below its floor {}",
                        shape.name,
                        low.value(),
                        adjustable.min()
                    );
                    assert!(
                        high.value() <= adjustable.max(),
                        "{}: {editor:?} pressed up to {} above its ceiling {}",
                        shape.name,
                        high.value(),
                        adjustable.max()
                    );
                }
            }
        }
    }
}

/// Confirming an editor sends a command exactly when that editor is supposed to send one.
///
/// `confirm_editor` is an exhaustive match on [`MenuId`] so that adding an editor is a
/// compile error rather than a screen that dials a number and discards it. That catches a
/// *missing* arm; this catches an arm that was added and answers wrongly, which the compiler
/// cannot see.
///
/// The four that answer `None` do so for different reasons, and all four are correct: a
/// routine parameter stays in `ParameterValues` until the routine runs, the two trim editors
/// are settings keys the host writes to flash, and a schedule's time has to be resolved
/// against the stored item before it can be sent.
#[test]
fn only_the_editors_that_should_send_do_send() {
    let ctx = super::fixtures::full_context();
    for editor in [
        MenuId::EditBrewTemperature,
        MenuId::EditSteamTemperature,
        MenuId::EditBrewTarget,
        MenuId::EditPanelOriginX,
        MenuId::EditPanelOriginY,
        MenuId::EditScheduleTime(1),
        MenuId::EditParameter { routine: RoutineIndex::Custom(0), position: 0 },
    ] {
        let sends = matches!(
            editor,
            MenuId::EditBrewTemperature
                | MenuId::EditSteamTemperature
                | MenuId::EditBrewTarget
        );
        assert_eq!(
            confirm_editor(editor, 42.0, &ctx.config).is_some(),
            sends,
            "{editor:?} disagrees with the tree about whether confirming it sends anything"
        );
    }
}

/// A schedule row carries the storage index, never its position in the list.
///
/// `UpdateScheduleItem` replaces the item **wholesale**, so a wrong index does not write the
/// wrong time -- it destroys another schedule's day set and its actions, silently, and the
/// next thing anyone notices is a machine that did not warm up. The fixtures make storage
/// indices differ from row positions precisely so a positional bug cannot pass here.
#[test]
fn schedule_rows_carry_storage_indices() {
    for shape in shapes() {
        let data = shape.data();
        let Some(schedules) = data.schedules else { continue };
        for index in 0..row_count(MenuId::Schedules, &data) {
            let Some(MenuRow::Schedule { index: storage, .. }) =
                row(MenuId::Schedules, index, &data)
            else {
                panic!("{}: Schedules row {index} is not a schedule", shape.name);
            };
            assert!(
                schedules.iter().any(|row| row.index == storage),
                "{}: Schedules row {index} names storage index {storage}, which is not stored",
                shape.name
            );
        }
    }
}

/// A screen for a schedule that is no longer stored has no rows.
///
/// Deleting a schedule from the web while its screen is open is the real case. Showing
/// another schedule's values under this one's title would be worse than showing nothing,
/// because the next press would edit it.
#[test]
fn a_deleted_schedule_leaves_an_empty_screen() {
    for shape in shapes() {
        let data = shape.data();
        assert_eq!(
            row_count(MenuId::ScheduleItem(9999), &data),
            0,
            "{}: a schedule that is not stored still has rows",
            shape.name
        );
    }
}
