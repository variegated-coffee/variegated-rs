//! What rows a menu has, resolved once.
//!
//! # The problem this replaces
//!
//! Until now `row_count`, `geometry` and `row` each answered independently, and three sides
//! called them independently: the button task resolving an activation, and both renderers
//! drawing. Nothing made them agree; they agreed by being written carefully, and the whole
//! design of the tree bent around keeping it that way.
//!
//! The clearest instance was the scale-calibration pair. Those two rows are *hidden* on a
//! machine whose scale cannot calibrate, and that worked only because they sit at the **end**
//! of the table: `scale_items` returned a shorter subslice and every row above kept its index.
//! A row dropped from the middle would have renumbered everything after it, so `Auto-timer`
//! -- which is in the middle -- had to be greyed instead, whatever the better answer was.
//!
//! # What replaces it
//!
//! [`rows`] builds the list once, as a [`RowSet`] of [`RowRef`]. [`row_count`] is its length
//! and [`row`] is an index into it. The three sides stop agreeing by convention and start
//! agreeing by construction: they cannot each answer the question, because only one function
//! answers it.
//!
//! A row missing from the middle is then simply absent from the `RowSet`, and every index
//! after it is correct because nothing computed it separately.
//!
//! **This removes the *safety* reason for greying, not the *UX* one.** `Brew press` and
//! `Auto-timer` still grey rather than hide, because MENU-STRUCTURE.md's conclusion holds on
//! its own terms: "Hiding makes the Settings list change length under the user." Greying is
//! now an editorial choice about what the user should see, rather than a constraint imposed
//! by how the list is indexed.
//!
//! # Cost
//!
//! A [`RowSet`] is 132 bytes of stack, built **once per event and once per frame** -- not once
//! per row. Everything below [`rows`] takes `&RowSet` so that hoisting it out of a draw loop
//! is the natural shape rather than an optimisation someone has to remember.
//!
//! It is deliberately **not** stored on any state and **not** published on a `Watch`. It is
//! derived from `(menu, data, profile)`, all of which every side already holds; a stored copy
//! would be a fourth thing to keep in step, which is the problem rather than the fix.

use variegated_machine_menu::ScheduleRow;
use variegated_menu::ListGeometry;

use crate::profile::MenuProfile;
use crate::tree::{
    fixed_items, schedule_row, MenuData, MenuId, MenuKind, MenuItemKind, MenuRow,
    SCHEDULE_ITEM_ITEMS,
};

/// The longest list any menu can hold, **plus its chrome**.
///
/// `MAX_MENU_SCHEDULES` is the largest of the three data-driven lists -- routines cap at 32
/// and Bluetooth associations at 4 -- and the `+ 1` is the back row.
///
/// The `+ 1` is not defensive. A panel with no back control draws one on every list, so a
/// machine holding the maximum number of schedules needs sixty-five rows to show all of them.
/// Sized at sixty-four, `rows` would drop the last schedule on the Silvia and nowhere else,
/// silently, on the one machine that cannot be told to scroll past it.
///
/// One `RowRef` per row plus a length is 134 bytes of stack, built once per event and once
/// per frame.
pub const MAX_MENU_ROWS: usize = variegated_machine_menu::MAX_MENU_SCHEDULES + 1;

/// One row, as a reference into whatever supplies it.
///
/// Two bytes, and deliberately an *index* rather than a resolved row: a `MenuRow` borrows from
/// `MenuData`, so a list of them would tie the `RowSet` to one borrow and make it useless as
/// the shared answer. [`resolve`] turns one into a row when a caller actually needs one.
///
/// The payloads are positions **in their source list**, never storage indices. A schedule's
/// storage index comes out of [`resolve`], where it is read off the row itself -- see
/// [`RowRef::Schedule`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum RowRef {
    /// The `<-` row a panel with no back control draws at index 0.
    Back,
    /// Position in this menu's fixed item table.
    Item(u8),
    /// Position in `MenuData::routines`.
    Routine(u8),
    /// Position in the open routine's `parameters()`.
    Parameter(u8),
    /// The row at the bottom of a parameter screen that runs the routine.
    Run,
    /// Position in `MenuData::bluetooth`.
    Bluetooth(u8),
    /// **Position in `MenuData::schedules`, not a storage index.** The storage index is read
    /// off the row in [`resolve`]; the two differ, because `ScheduleStore::add_schedule` fills
    /// holes, and `UpdateScheduleItem` replaces an item whole -- so a position used where a
    /// storage index belongs destroys another schedule's day set and actions rather than
    /// writing the wrong time.
    Schedule(u8),
    /// Position in `SCHEDULE_ITEM_ITEMS`.
    ScheduleField(u8),
    /// The toggle on a service screen. Its operation is the frame's.
    Service,
}

/// Every row a menu has, in order, given this data and this panel.
pub type RowSet = heapless::Vec<RowRef, MAX_MENU_ROWS>;

/// Build the list. **The only place that decides what a row index means.**
///
/// Anything past [`MAX_MENU_ROWS`] is dropped rather than panicking, which matches how
/// `routine_rows` and `schedule_rows` already cap their own lists.
pub fn rows(menu: MenuId, data: &MenuData, profile: &MenuProfile) -> RowSet {
    let mut out = RowSet::new();

    // An editor has no rows on any panel, and must not gain a back row: it is left by
    // confirming or cancelling, which is what its own chrome says.
    if menu.kind() != MenuKind::List {
        return out;
    }

    // A screen whose subject has gone -- a schedule deleted from the web while its page is
    // open -- has no rows at all, not even a back row. The panel draws `empty_label` and the
    // back control still works, because leaving is not a row on the GS3 and is index 0 here.
    let subject_missing = matches!(menu, MenuId::ScheduleItem(index) if schedule_row(data, index).is_none());

    if profile.back_row && !subject_missing {
        let _ = out.push(RowRef::Back);
    }
    if subject_missing {
        return out;
    }

    match menu {
        MenuId::Root
        | MenuId::Settings
        | MenuId::WifiInfo
        | MenuId::Display
        | MenuId::Scale
        | MenuId::Water
        | MenuId::Service => {
            for (position, item) in fixed_items(menu).iter().enumerate() {
                if !offered(item.kind, data, profile) {
                    continue;
                }
                let _ = out.push(RowRef::Item(position as u8));
            }
        }
        MenuId::Routines => {
            for position in 0..data.routines.map_or(0, |rows| rows.len()) {
                let _ = out.push(RowRef::Routine(position as u8));
            }
        }
        MenuId::Bluetooth => {
            for position in 0..data.bluetooth.map_or(0, |list| list.len()) {
                let _ = out.push(RowRef::Bluetooth(position as u8));
            }
        }
        MenuId::Schedules => {
            for position in 0..data.schedules.map_or(0, |rows| rows.len()) {
                let _ = out.push(RowRef::Schedule(position as u8));
            }
        }
        MenuId::ScheduleItem(_) => {
            for position in 0..SCHEDULE_ITEM_ITEMS.len() {
                let _ = out.push(RowRef::ScheduleField(position as u8));
            }
        }
        MenuId::RoutineParameters(_) => {
            // The parameters, then Run. A routine with no parameters still gets the screen and
            // it is one row long -- the run row is the point of the screen.
            for position in 0..data.param_count() {
                let _ = out.push(RowRef::Parameter(position as u8));
            }
            let _ = out.push(RowRef::Run);
        }
        // Hidden on a machine without the actuator, like the row that opens it.
        MenuId::ServiceScreen(action) => {
            if data.service.offers(action) {
                let _ = out.push(RowRef::Service);
            }
        }
        MenuId::EditParameter { .. }
        | MenuId::EditBrewTemperature
        | MenuId::EditSteamTemperature
        | MenuId::EditBrewTarget
        | MenuId::EditPanelOriginX
        | MenuId::EditPanelOriginY
        | MenuId::EditScheduleTime(_)
        | MenuId::ButtonTest => {}
    }

    out
}

/// Whether a fixed row exists at all right now.
///
/// The one runtime answer that removes a row rather than greying it, and the reasoning has
/// not changed -- only the mechanism it needed. A scale that cannot zero-calibrate never will,
/// so a permanently disabled row is a control that can only ever disappoint. Contrast the
/// scale merely being switched off, which *is* greyed: that has a fix, and the row is where
/// it gets said.
///
/// It no longer matters that the two calibration rows are last. `SCALE_CALIBRATION_ROWS` and
/// the `scale_items` subslice are gone with the constraint that produced them.
fn offered(kind: MenuItemKind, data: &MenuData, profile: &MenuProfile) -> bool {
    // Not a fact about the machine but about the panel: one without a Return to hold could
    // open the button test and never leave it.
    if kind == MenuItemKind::OpenButtonTest {
        return profile.button_test;
    }
    // Also the panel's: the trim and the data points are one display's, and on a panel without
    // them the rows would do nothing.
    if matches!(
        kind,
        MenuItemKind::OpenDisplay | MenuItemKind::PanelOriginX | MenuItemKind::PanelOriginY
    ) {
        return profile.panel_settings;
    }
    if kind.is_calibration() {
        return data.scale_calibration.is_offered();
    }
    // Same permanence argument, one step stronger: a scale that cannot calibrate might be
    // swapped for one that can, but a machine does not grow a tank.
    if kind.needs_tank() {
        return data.tank_present;
    }
    // A machine does not grow a fill solenoid either.
    if let MenuItemKind::OpenServiceScreen(action) = kind {
        return data.service.offers(action);
    }
    true
}

/// The geometry a list is navigated with, derived from the list itself.
///
/// Takes the `RowSet` rather than rebuilding it, so the count that feeds `ListNav` is
/// literally the same value the renderer drew and the button task indexed.
pub fn geometry_for(set: &RowSet, profile: &MenuProfile) -> ListGeometry {
    ListGeometry {
        total_rows: set.len(),
        visible_rows: profile.visible_rows,
        wrap: profile.wrap,
    }
}

/// Turn a row reference into a row.
///
/// `None` where the reference cannot be honoured, which after [`rows`] has built the set
/// should mean only that the data changed underneath -- a list re-fetched between the build
/// and the resolve.
pub fn resolve<'a>(reference: RowRef, menu: MenuId, data: &MenuData<'a>) -> Option<MenuRow<'a>> {
    match reference {
        // Not a row this tree draws content for: a panel that has one draws its own glyph,
        // because `<-` on a 16-column LCD and an arrow on a 128x64 OLED are not the same
        // string. Activating it is a `Pop`, decided in `activate`.
        RowRef::Back => None,
        RowRef::Item(position) => {
            let item = fixed_items(menu).get(position as usize)?;
            Some(match menu {
                MenuId::Scale => {
                    MenuRow::ScaleAction { item, available: available(item.kind, data) }
                }
                _ => MenuRow::Item(item),
            })
        }
        RowRef::Routine(position) => {
            let row = data.routines?.get(position as usize)?;
            Some(MenuRow::Routine { index: row.index, name: row.name.as_str(), runnable: row.runnable })
        }
        RowRef::Bluetooth(position) => {
            let association = data.bluetooth?.get(position as usize)?;
            let mut name = heapless::String::new();
            variegated_machine_menu::push_drawable(&mut name, association.name.as_str());
            Some(MenuRow::BluetoothPeripheral {
                id: association.id,
                name,
                enabled: association.enabled,
            })
        }
        RowRef::Schedule(position) => {
            let schedule: &ScheduleRow = data.schedules?.get(position as usize)?;
            Some(MenuRow::Schedule {
                // The storage index, read off the row rather than taken from the position.
                index: schedule.index,
                label: variegated_machine_menu::schedule_label(schedule),
                enabled: schedule.enabled,
            })
        }
        RowRef::ScheduleField(position) => {
            let MenuId::ScheduleItem(index) = menu else { return None };
            let schedule = schedule_row(data, index)?;
            let item = SCHEDULE_ITEM_ITEMS.get(position as usize)?;
            Some(MenuRow::ScheduleField { item, schedule })
        }
        RowRef::Parameter(position) => {
            let MenuId::RoutineParameters(routine) = menu else { return None };
            let definition = data.routine?;
            let param = definition.parameters().get(position as usize)?;
            Some(MenuRow::Parameter {
                routine,
                position: position as usize,
                param,
                value: data.values.get(position as usize).unwrap_or(param.default),
            })
        }
        RowRef::Run => {
            let MenuId::RoutineParameters(index) = menu else { return None };
            Some(MenuRow::Run { index, runnable: data.routine_runnable })
        }
        RowRef::Service => {
            let MenuId::ServiceScreen(action) = menu else { return None };
            Some(MenuRow::ServiceToggle { action })
        }
    }
}

/// Whether pressing a scale row would do anything.
///
/// Four different questions, and conflating any two would be wrong in both directions.
///
/// Calibration asks whether *this* scale can calibrate and is live. Tare-the-action asks only
/// whether a scale is answering, because every scale in this tree can tare -- gating it on the
/// calibration answer would grey it on the GS3's default Bluetooth scale, which tares
/// perfectly well.
///
/// The brew-action settings ask neither. They record what the *next* shot should do, which an
/// operator can decide with the scale switched off or before pairing one, so liveness is
/// irrelevant to them: `Auto-tare` is always available, and `Auto-timer` consults only whether
/// the fitted scale has a timer at all. `Auto-dose` has no question to ask -- nothing in this
/// firmware can tell a BooKoo Themis Ultra from a Mini.
fn available(kind: MenuItemKind, data: &MenuData) -> bool {
    match kind {
        MenuItemKind::AutoTare | MenuItemKind::AutoDose => true,
        MenuItemKind::AutoTimer => data.scale_timer,
        kind if kind.is_calibration() => data.scale_calibration.is_available(),
        _ => data.scale_present,
    }
}
