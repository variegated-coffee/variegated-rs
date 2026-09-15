//! The inputs a walk of the tree needs, in the shapes that have historically gone wrong.
//!
//! Deliberately several, not one. Most menu bugs are about a list whose length is unusual --
//! empty, full, or one shorter than the caller believes -- so a suite built on a single
//! well-populated `MenuData` would exercise none of the cases that actually break. [`shapes`]
//! is the list every property in [`super::walk`] runs against.

use alloc::string::ToString;
use alloc::vec;
use alloc::vec::Vec as AllocVec;

use variegated_controller_types::bluetooth::{
    BluetoothDriverKind, BluetoothName, BluetoothPeripheralAssociation, BluetoothPeripheralList,
};
use variegated_controller_types::routines::core::{Routine, RoutineType};
use variegated_controller_types::routines::parameters::{
    ParameterUnit, RoutineIndex, RoutineParameter,
};
use variegated_controller_types::schedule::{ScheduleItem, ScheduleTrigger};
use variegated_controller_types::{
    BrewActions, GroupBrewControlMode, GroupBrewControlState, ImprovState, MachineMode,
    ServiceAction,
};
use variegated_machine_menu::{routine_rows, schedule_rows, RoutineRows, ScheduleRows};

use crate::scale_calibration::ScaleCalibration;
use crate::service::ServiceCapabilities;
use crate::tree::{MenuConfig, MenuContext, MenuData, WifiInfo, LIST_FUNCTION_ROUTINES};

/// A routine with `count` parameters, cycling through the units that have different bounds.
///
/// The units matter: `parameter_bounds` is a table keyed on [`ParameterUnit`], and an editor
/// seeded outside its own bounds is one of the things [`super::walk`] checks.
pub fn routine(name: &str, count: usize) -> Routine {
    let units = [
        Some(ParameterUnit::Seconds),
        Some(ParameterUnit::Celsius),
        Some(ParameterUnit::Bar),
        Some(ParameterUnit::Grams),
        None,
    ];
    let parameters: AllocVec<RoutineParameter> = (0..count)
        .map(|i| RoutineParameter {
            index: i as u8,
            name: "p".to_string(),
            default: 1.0,
            unit: units[i % units.len()],
            linked_attribute: None,
        })
        .collect();

    Routine::new(RoutineType::UserDefined, name.to_string(), parameters, vec![], vec![])
}

/// A routine list of `count` entries, built the way both firmwares build it.
///
/// Through `routine_rows` rather than by hand, so the ordering rule under test is the one
/// that ships. `LIST_FUNCTION_ROUTINES` is passed rather than hard-coded for the same reason.
pub fn routines(count: usize, runnable: bool) -> (AllocVec<Routine>, RoutineRows) {
    let defs: AllocVec<Routine> = (0..count).map(|i| routine("r", i % 3)).collect();
    let rows = routine_rows(
        defs.iter().enumerate().map(|(i, r)| (RoutineIndex::Custom(i as u32), r)),
        LIST_FUNCTION_ROUTINES,
        |_| runnable,
    );
    (defs, rows)
}

/// `count` stored schedules, at distinct times, built through `schedule_rows`.
///
/// The storage indices are **not** contiguous with the row positions: index 0 is skipped, so
/// a row position used where a storage index belongs rewrites the wrong schedule rather than
/// happening to work. `ScheduleStore::add_schedule` fills holes, so sparse is the real shape.
pub fn schedules(count: usize) -> ScheduleRows {
    let items: AllocVec<ScheduleItem> = (0..count)
        .map(|i| ScheduleItem {
            trigger_at: ScheduleTrigger {
                on_minute: ((i * 5) % 60) as u8,
                on_hour: (i % 24) as u8,
                on_days: None,
                on_date: None,
                enabled: i % 2 == 0,
                once: false,
            },
            commands: vec![],
        })
        .collect();
    schedule_rows(items.iter().enumerate().map(|(i, item)| (i + 1, item)))
}

/// `count` Bluetooth associations. Names are ASCII; the un-drawable case is [`labels`]'.
///
/// [`labels`]: super::labels
pub fn bluetooth(count: usize) -> BluetoothPeripheralList {
    let mut list = BluetoothPeripheralList::new();
    for i in 0..count {
        let _ = list.push(BluetoothPeripheralAssociation {
            id: i as u16,
            address: [i as u8; 6],
            address_random: false,
            driver: BluetoothDriverKind::AcaiaOld,
            enabled: i % 2 == 0,
            name: BluetoothName::try_from("scale").unwrap(),
        });
    }
    list
}

/// A context with everything known: the state in which the fewest rows are greyed.
///
/// Worth being explicit about, because a walk over a context where *everything* is refused
/// would satisfy most of these properties vacuously.
pub fn full_context() -> MenuContext {
    MenuContext {
        improv: ImprovState::Provisioned,
        wifi_pending: false,
        mode: MachineMode::On,
        brew_target: Some(94.0),
        steam_target: Some(124.0),
        wifi: Some(WifiInfo { connected: true, rssi: Some(-55), ip: Some([192, 168, 13, 37]) }),
        config: MenuConfig {
            brew_max: Some(105.0),
            steam_max: Some(140.0),
            brew: Some(GroupBrewControlState {
                mode: GroupBrewControlMode::Pressure,
                ..Default::default()
            }),
            brew_actions: Some(BrewActions::default()),
            empty_tank_guard: Some(true),
            finish_run_on_empty: Some(true),
        },
        panel_origin: Default::default(),
        panel_origin_max: variegated_controller_types::panel::PanelOrigin { x: 38, y: 53 },
        data_points: Default::default(),
        service_action: None,
        tank_level: Some(100),
        service_boiler_level: Some(100),
    }
}

/// A context with nothing known yet: the first instant after boot, before any
/// `Configuration` has arrived.
///
/// This is a real state and not a contrived one -- `Status` arrives at 10 Hz and
/// `Configuration` every 10 s, so there is a window of up to ten seconds in which the menu
/// can be opened and every config-backed row must read `n/a` rather than a guess.
pub fn empty_context() -> MenuContext {
    MenuContext { mode: MachineMode::Off, ..Default::default() }
}

/// Everything a walk needs, owned, so the borrowed `MenuData` can point into it.
pub struct Shape {
    /// What this combination is, for an assertion message that names it.
    pub name: &'static str,
    routines_defs: AllocVec<Routine>,
    routine_rows: Option<RoutineRows>,
    routine: Option<Routine>,
    schedules: Option<ScheduleRows>,
    bluetooth: Option<BluetoothPeripheralList>,
    /// The context to walk this shape with.
    pub ctx: MenuContext,
    scale_calibration: ScaleCalibration,
    scale_timer: bool,
    scale_present: bool,
    routine_runnable: bool,
    tank_present: bool,
    service: ServiceCapabilities,
}

impl Shape {
    /// The borrowed view the tree functions take.
    pub fn data(&self) -> MenuData<'_> {
        MenuData {
            routines: self.routine_rows.as_ref(),
            routine: self.routine.as_ref(),
            values: Default::default(),
            routine_runnable: self.routine_runnable,
            scale_calibration: self.scale_calibration,
            scale_timer: self.scale_timer,
            scale_present: self.scale_present,
            bluetooth: self.bluetooth.as_ref(),
            schedules: self.schedules.as_ref(),
            brew_target_unit: crate::tree::brew_target_unit(&self.ctx.config),
            tank_present: self.tank_present,
            service: self.service,
        }
    }

    /// Change which service operations this machine has fitted, holding everything else still.
    pub fn set_service(&mut self, service: ServiceCapabilities) {
        self.service = service;
    }

    /// Change whether this machine is fed from a tank, holding everything else still.
    ///
    /// For the tests that are about a list getting shorter: varying one answer is what makes
    /// the two row sets comparable, exactly as `set_scale_calibration` does.
    pub fn set_tank_present(&mut self, present: bool) {
        self.tank_present = present;
    }

    /// Change what the fitted scale can do, holding everything else still.
    ///
    /// For the tests that are about a list getting shorter: varying one answer is what makes
    /// the two row sets comparable.
    pub fn set_scale_calibration(&mut self, calibration: ScaleCalibration) {
        self.scale_calibration = calibration;
    }

    /// A storage index this shape's schedule list actually holds, if it holds any.
    pub fn a_schedule_index(&self) -> Option<u32> {
        self.schedules.as_ref()?.first().map(|row| row.index)
    }

    /// A routine index this shape's list actually holds, if it holds any.
    pub fn a_routine_index(&self) -> Option<RoutineIndex> {
        self.routine_rows.as_ref()?.first().map(|row| row.index)
    }
}

/// Every data shape the walk runs against.
///
/// The first is what a working machine looks like; the rest are the edges. Each name is what
/// an assertion failure will print, so they say the shape rather than a number.
pub fn shapes() -> AllocVec<Shape> {
    let mut out = AllocVec::new();

    // A machine mid-life: routines, schedules, a paired scale that can calibrate.
    let (defs, rows) = routines(6, true);
    out.push(Shape {
        name: "populated",
        tank_present: true,
        service: GS3_SERVICE,
        routines_defs: defs,
        routine_rows: Some(rows),
        routine: Some(routine("open", 3)),
        schedules: Some(schedules(3)),
        bluetooth: Some(bluetooth(2)),
        ctx: full_context(),
        scale_calibration: ScaleCalibration::Available,
        scale_timer: true,
        scale_present: true,
        routine_runnable: true,
    });

    // Nothing fetched and nothing configured. Every list is `None`, which is what the first
    // frame after opening a menu actually holds, and is not the same as an empty list.
    out.push(Shape {
        name: "nothing fetched",
        tank_present: true,
        service: GS3_SERVICE,
        routines_defs: AllocVec::new(),
        routine_rows: None,
        routine: None,
        schedules: None,
        bluetooth: None,
        ctx: empty_context(),
        scale_calibration: ScaleCalibration::Unsupported,
        scale_timer: false,
        scale_present: false,
        routine_runnable: false,
    });

    // Fetched, and genuinely empty. A different answer from the one above and drawn
    // differently: this is where `empty_label` has to say something.
    let (defs, rows) = routines(0, true);
    out.push(Shape {
        name: "fetched but empty",
        tank_present: true,
        service: GS3_SERVICE,
        routines_defs: defs,
        routine_rows: Some(rows),
        routine: Some(routine("no params", 0)),
        schedules: Some(ScheduleRows::new()),
        bluetooth: Some(BluetoothPeripheralList::new()),
        ctx: full_context(),
        scale_calibration: ScaleCalibration::Offline,
        scale_timer: false,
        scale_present: false,
        routine_runnable: true,
    });

    // Both lists at their storage ceilings, and a routine at the parameter limit. The
    // position counter has five columns for `32/32`, and `MAX_MENU_SCHEDULES` is 64.
    let (defs, rows) = routines(variegated_machine_menu::MAX_MENU_ROUTINES, true);
    out.push(Shape {
        name: "full lists",
        tank_present: true,
        service: GS3_SERVICE,
        routines_defs: defs,
        routine_rows: Some(rows),
        routine: Some(routine("max params", variegated_machine_menu::MAX_ROUTINE_PARAMETERS)),
        schedules: Some(schedules(variegated_machine_menu::MAX_MENU_SCHEDULES)),
        bluetooth: Some(bluetooth(4)),
        ctx: full_context(),
        scale_calibration: ScaleCalibration::Available,
        scale_timer: true,
        scale_present: true,
        routine_runnable: true,
    });

    // A scale that cannot calibrate, which is the GS3's own default: its Bluetooth scale is
    // calibrated by its vendor app. This is the shape in which `MenuId::Scale` is *shorter*,
    // and a stale selection index is how a shorter list goes wrong.
    let (defs, rows) = routines(3, false);
    out.push(Shape {
        name: "scale cannot calibrate",
        tank_present: true,
        service: GS3_SERVICE,
        routines_defs: defs,
        routine_rows: Some(rows),
        routine: Some(routine("unrunnable", 2)),
        schedules: Some(schedules(1)),
        bluetooth: Some(bluetooth(1)),
        ctx: full_context(),
        scale_calibration: ScaleCalibration::Unsupported,
        scale_timer: false,
        scale_present: false,
        routine_runnable: false,
    });

    // The machine off, everything else present. `Run` refuses here and the routine rows do
    // not, which is the one place those two answers are allowed to differ.
    let (defs, rows) = routines(4, true);
    out.push(Shape {
        name: "machine off",
        tank_present: true,
        service: GS3_SERVICE,
        routines_defs: defs,
        routine_rows: Some(rows),
        routine: Some(routine("open", 2)),
        schedules: Some(schedules(2)),
        bluetooth: Some(bluetooth(2)),
        ctx: MenuContext { mode: MachineMode::Off, ..full_context() },
        scale_calibration: ScaleCalibration::Available,
        scale_timer: true,
        scale_present: true,
        routine_runnable: true,
    });

    // The brew group off, so the target row has no quantity to edit. The row above renames
    // this one, and it is the only pair in the tree where one row decides another's meaning.
    let (defs, rows) = routines(2, true);
    out.push(Shape {
        name: "brew mode off",
        tank_present: true,
        service: GS3_SERVICE,
        routines_defs: defs,
        routine_rows: Some(rows),
        routine: Some(routine("open", 1)),
        schedules: Some(schedules(2)),
        bluetooth: Some(bluetooth(0)),
        ctx: MenuContext {
            config: MenuConfig {
                brew: Some(GroupBrewControlState {
                    mode: GroupBrewControlMode::Off,
                    ..Default::default()
                }),
                ..full_context().config
            },
            ..full_context()
        },
        scale_calibration: ScaleCalibration::Available,
        scale_timer: true,
        scale_present: true,
        routine_runnable: true,
    });

    // A machine with no tank at all -- the single-boiler machine's real shape, where the
    // firmware passes `None` for the tank and its `MachineDefinition` declares none.
    //
    // Here for the reason "scale cannot calibrate" is here: this is the shape in which
    // `MenuId::Settings` is *shorter*, and a stale selection index is how a shorter list goes
    // wrong. Without it the hidden-row branch would ship having never been walked, which is
    // exactly what `tank_present` exists to prevent -- and everything else about this machine is
    // healthy, so a failure here can only be about the tank.
    let (defs, rows) = routines(2, true);
    out.push(Shape {
        name: "no tank",
        tank_present: false,
        // The single-boiler machine has neither a fill solenoid nor a tea solenoid either.
        service: ServiceCapabilities { service_boiler_fill: false, tea_valve: false },
        routines_defs: defs,
        routine_rows: Some(rows),
        routine: Some(routine("open", 1)),
        schedules: Some(schedules(1)),
        bluetooth: Some(bluetooth(1)),
        ctx: full_context(),
        scale_calibration: ScaleCalibration::Available,
        scale_timer: true,
        scale_present: true,
        routine_runnable: true,
    });

    // The machine off with a service boiler fill running from an empty tank into a full boiler:
    // the one state in which the service toggles are live and one of them reads `ON`.
    let (defs, rows) = routines(2, true);
    out.push(Shape {
        name: "service running",
        tank_present: true,
        service: GS3_SERVICE,
        routines_defs: defs,
        routine_rows: Some(rows),
        routine: Some(routine("open", 1)),
        schedules: Some(schedules(1)),
        bluetooth: Some(bluetooth(1)),
        ctx: MenuContext {
            mode: MachineMode::Off,
            service_action: Some(ServiceAction::ServiceBoilerFill),
            tank_level: Some(0),
            service_boiler_level: Some(100),
            ..full_context()
        },
        scale_calibration: ScaleCalibration::Available,
        scale_timer: true,
        scale_present: true,
        routine_runnable: true,
    });

    out
}

/// What the dual-boiler machine has fitted: every service operation.
pub const GS3_SERVICE: ServiceCapabilities =
    ServiceCapabilities { service_boiler_fill: true, tea_valve: true };

/// `routines_defs` exists to own what `routine_rows` borrowed names from; nothing reads it
/// back. Named rather than `_`-prefixed so the fixture stays readable, and touched here so
/// the compiler agrees it is doing a job.
#[test]
fn every_shape_owns_its_routines() {
    for shape in shapes() {
        let listed = shape.routine_rows.as_ref().map_or(0, |r| r.len());
        assert!(
            shape.routines_defs.len() >= listed,
            "{}: {listed} rows built from {} definitions",
            shape.name,
            shape.routines_defs.len()
        );
    }
}
