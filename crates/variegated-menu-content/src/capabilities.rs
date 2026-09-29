//! What this machine can do right now, for the rows that depend on it.
//!
//! Several rows exist, or grey, according to the fitted hardware and whether it is answering:
//! a routine's Run row, the scale's calibration and tare rows, the Water submenu, the service
//! operations. Every side that builds [`MenuData`] asked those questions itself -- the GS3's
//! button task and its display task, and the Silvia's input task -- three copies of the same
//! answers and of the rules for a definition that has not arrived yet. This is the one copy.
//!
//! # Before the definition arrives
//!
//! The machine definition lands within a second or two of boot, and the answers differ in which
//! way they lean until it does:
//!
//! - **A routine is runnable.** Greying every routine on a machine that is merely still starting
//!   would be a worse lie than the momentary opposite, and the controller's own backstop still
//!   refuses anything that really cannot run.
//! - **Everything else is absent.** Each of those decides whether a row *exists*, and a row that
//!   appears once the definition lands is a cursor moving under the user's finger. Guessing
//!   "absent" only delays the rows' appearance.

use variegated_controller_types::bluetooth::BluetoothPeripheralList;
use variegated_controller_types::routines::core::Routine;
use variegated_controller_types::{
    MachineDefinition, PeripheralStatus, RoutinePrerequisite, SensorCapability,
};
use variegated_machine_menu::{ParameterValues, RoutineRows, ScheduleRows};

use crate::scale_calibration::{scale_calibration, scale_timer_supported, ScaleCalibration};
use crate::service::{service_capabilities, ServiceCapabilities};
use crate::tree::{brew_target_unit, MenuConfig, MenuData};

/// The capability questions, asked of one machine's definition and its live peripherals.
#[derive(Debug, Clone, Copy)]
pub struct MachineCapabilities<'a> {
    definition: Option<&'a MachineDefinition>,
    peripherals: &'a PeripheralStatus,
}

impl<'a> MachineCapabilities<'a> {
    /// `definition` is `None` until boot has published it; see the module docs for what that
    /// means for each answer.
    pub const fn new(
        definition: Option<&'a MachineDefinition>,
        peripherals: &'a PeripheralStatus,
    ) -> Self {
        Self { definition, peripherals }
    }

    /// Whether a routine with these prerequisites can run now.
    pub fn prerequisites_met(&self, prerequisites: &[RoutinePrerequisite]) -> bool {
        self.definition.is_none_or(|definition| {
            variegated_routine_prerequisites::prerequisites_satisfied(
                prerequisites,
                definition,
                self.peripherals,
            )
        })
    }

    /// Whether this routine can run now.
    pub fn routine_runnable(&self, routine: &Routine) -> bool {
        self.prerequisites_met(&routine.prerequisites)
    }

    /// Whether the scale can be calibrated, and whether it can be right now.
    pub fn scale_calibration(&self) -> ScaleCalibration {
        self.definition
            .map_or(ScaleCalibration::Unsupported, |definition| {
                scale_calibration(definition, self.peripherals)
            })
    }

    /// Whether any scale is answering, for the `Tare` row. The same question a routine that
    /// needs a weight asks, asked the same way, so the two cannot disagree.
    pub fn scale_present(&self) -> bool {
        self.definition.is_some_and(|definition| {
            variegated_routine_prerequisites::capability_available(
                SensorCapability::Weight,
                definition,
                self.peripherals,
            )
        })
    }

    /// Whether the fitted scale has a timer. A fact about the hardware, not its liveness.
    pub fn scale_timer(&self) -> bool {
        self.definition.is_some_and(scale_timer_supported)
    }

    /// Whether this machine is fed from a tank.
    pub fn tank_present(&self) -> bool {
        self.definition.is_some_and(crate::water::tank_present)
    }

    /// Which service operations this machine has the actuators for.
    pub fn service(&self) -> ServiceCapabilities {
        self.definition.map(service_capabilities).unwrap_or_default()
    }
}

/// The lists a menu reads its rows from, as the caller holds them. Each is `None` until it has
/// been fetched or published.
#[derive(Debug, Clone, Copy, Default)]
pub struct MenuLists<'a> {
    /// Every routine, for `MenuId::Routines`.
    pub routines: Option<&'a RoutineRows>,
    /// The routine a parameter screen is open on.
    pub routine: Option<&'a Routine>,
    /// Every stored schedule.
    pub schedules: Option<&'a ScheduleRows>,
    /// Every Bluetooth association.
    pub bluetooth: Option<&'a BluetoothPeripheralList>,
}

impl<'a> MenuData<'a> {
    /// Everything a menu needs to have rows: the caller's lists, what has been dialled into the
    /// open routine, and this machine's answers.
    ///
    /// The one way to build a `MenuData`, so the input side and every renderer answer the
    /// capability questions identically -- several of them decide a list's length, and two
    /// sides disagreeing about a length is a selection pointing at different rows on each.
    pub fn assemble(
        lists: MenuLists<'a>,
        values: ParameterValues,
        capabilities: &MachineCapabilities<'_>,
        config: &MenuConfig,
    ) -> Self {
        MenuData {
            routines: lists.routines,
            routine: lists.routine,
            values,
            // Live, not latched with the routine: a scale can drop while the parameter screen
            // is open, and the Run row has to grey when it does.
            routine_runnable: lists.routine.is_none_or(|routine| capabilities.routine_runnable(routine)),
            scale_calibration: capabilities.scale_calibration(),
            scale_timer: capabilities.scale_timer(),
            scale_present: capabilities.scale_present(),
            bluetooth: lists.bluetooth,
            schedules: lists.schedules,
            brew_target_unit: brew_target_unit(config),
            tank_present: capabilities.tank_present(),
            service: capabilities.service(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use variegated_controller_types::{PeripheralDefinition, PeripheralInfo, PeripheralType};

    const SCALE: u16 = 0xB5C0;

    fn with_scale() -> MachineDefinition {
        let mut definition = MachineDefinition::default();
        let mut capabilities = heapless::Vec::new();
        let _ = capabilities.push(SensorCapability::Weight);
        let _ = definition.add_peripheral(
            SCALE,
            PeripheralDefinition {
                peripheral_type: PeripheralType::Scale,
                location: heapless::String::try_from("Group 1").expect("fits"),
                capabilities,
                support_calibration: false,
                via_comms_mcu: true,
                support_timer: true,
            },
        );
        definition
    }

    fn scale_answering(answering: bool) -> PeripheralStatus {
        let mut status = PeripheralStatus::default();
        let _ = status.peripherals.insert(
            SCALE,
            PeripheralInfo { peripheral_type: PeripheralType::Scale, is_available: answering },
        );
        status
    }

    fn needs_weight() -> [RoutinePrerequisite; 1] {
        [RoutinePrerequisite { capability: SensorCapability::Weight }]
    }

    #[test]
    fn before_the_definition_arrives_routines_run_and_nothing_else_is_offered() {
        // Optimistic only for routines, whose refusal the controller backs up. Everything else
        // decides whether a row exists, and a row that appears a second after boot is a cursor
        // moving under the user's finger.
        let peripherals = PeripheralStatus::default();
        let caps = MachineCapabilities::new(None, &peripherals);
        assert!(caps.prerequisites_met(&needs_weight()));
        assert_eq!(caps.scale_calibration(), ScaleCalibration::Unsupported);
        assert!(!caps.scale_present());
        assert!(!caps.scale_timer());
        assert!(!caps.tank_present());
        assert_eq!(caps.service(), ServiceCapabilities::default());
    }

    #[test]
    fn a_routine_that_needs_a_scale_runs_only_while_one_answers() {
        let definition = with_scale();
        let up = scale_answering(true);
        let down = scale_answering(false);

        let answering = MachineCapabilities::new(Some(&definition), &up);
        assert!(answering.prerequisites_met(&needs_weight()));
        assert!(answering.scale_present());
        // A fact about the fitted scale, not about whether it is answering.
        assert!(answering.scale_timer());

        let gone = MachineCapabilities::new(Some(&definition), &down);
        assert!(!gone.prerequisites_met(&needs_weight()));
        assert!(!gone.scale_present());
        assert!(gone.scale_timer());
    }

    #[test]
    fn assembled_data_asks_about_the_routine_on_screen() {
        let definition = with_scale();
        let down = scale_answering(false);
        let caps = MachineCapabilities::new(Some(&definition), &down);
        let config = MenuConfig::default();

        // No routine open: there is nothing to refuse.
        let data = MenuData::assemble(MenuLists::default(), ParameterValues::default(), &caps, &config);
        assert!(data.routine_runnable);

        let mut routine = crate::tests::fixtures::routine("By weight", 0);
        routine.prerequisites = needs_weight().to_vec();
        let lists = MenuLists { routine: Some(&routine), ..MenuLists::default() };
        let data = MenuData::assemble(lists, ParameterValues::default(), &caps, &config);
        assert!(!data.routine_runnable, "the scale is down, so the Run row greys");
    }
}
