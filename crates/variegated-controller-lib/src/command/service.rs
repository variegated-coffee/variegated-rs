//! When a service operation may run.
//!
//! The policy half of `SetServiceAction`. What an operation *does* -- which solenoids, what pump
//! duty -- belongs to the machine mechanism (`variegated_hal::ServiceMechanism`) and is not
//! decided here. What is decided here is whether one may start, and whether a running one must
//! stop. It is the same question, asked when the command arrives and again on every tick, which
//! is why it is one function.

use variegated_controller_types::{MachineMode, ServiceAction};

/// How many panels may watch the running operation.
///
/// One per machine today: the GS3's button task, which forwards it to both displays in its menu
/// snapshot, and the Silvia's input task.
pub const SERVICE_ACTION_WATCH_RECEIVERS: usize = 1;

/// Why a service operation may not run, or must stop.
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ServiceRefusal {
    /// The machine is not Off.
    NotOff,
    /// A brew, tap, routine or steaming holds the machine.
    Busy,
    /// The machine has no actuator the operation needs.
    NotFitted,
    /// The operation pumps, and the tank interlock blocks water operations.
    TankEmpty,
}

impl ServiceRefusal {
    /// The name the refusal is logged and emitted under.
    pub const fn interlock(self) -> &'static str {
        match self {
            ServiceRefusal::NotOff => "service_not_off",
            ServiceRefusal::Busy => "service_busy",
            ServiceRefusal::NotFitted => "service_not_fitted",
            ServiceRefusal::TankEmpty => "service_water_tank_low",
        }
    }
}

/// The machine's state as far as a service operation is concerned.
#[derive(Debug, Clone, Copy)]
pub struct ServiceGate {
    pub mode: MachineMode,
    pub busy: bool,
    /// `interlocks::should_block_water_operation`'s answer, with no routine running.
    pub tank_blocks: bool,
}

/// Why `action` may not run in `gate`, or `None` if it may.
///
/// Asked when the command arrives and again on every tick while it runs, so switching the machine
/// On, starting a brew, or the tank emptying mid-fill all stop it.
pub fn refusal(action: ServiceAction, gate: ServiceGate) -> Option<ServiceRefusal> {
    if gate.mode != MachineMode::Off {
        return Some(ServiceRefusal::NotOff);
    }
    if gate.busy {
        return Some(ServiceRefusal::Busy);
    }
    if action.pumps() && gate.tank_blocks {
        return Some(ServiceRefusal::TankEmpty);
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    const OFF: ServiceGate = ServiceGate { mode: MachineMode::Off, busy: false, tank_blocks: false };

    #[test]
    fn every_action_runs_on_an_idle_machine_that_is_off() {
        for action in ServiceAction::ALL {
            assert_eq!(refusal(action, OFF), None);
        }
    }

    #[test]
    fn nothing_runs_unless_the_machine_is_off() {
        for mode in [MachineMode::On, MachineMode::PowerSaveStandby] {
            for action in ServiceAction::ALL {
                assert_eq!(refusal(action, ServiceGate { mode, ..OFF }), Some(ServiceRefusal::NotOff));
            }
        }
    }

    #[test]
    fn nothing_runs_on_a_busy_machine() {
        for action in ServiceAction::ALL {
            assert_eq!(refusal(action, ServiceGate { busy: true, ..OFF }), Some(ServiceRefusal::Busy));
        }
    }

    /// Opening a solenoid with the pump off draws nothing from the tank, so the interlock has
    /// nothing to protect there.
    #[test]
    fn the_tank_interlock_stops_only_the_pumping_actions() {
        let gate = ServiceGate { tank_blocks: true, ..OFF };
        assert_eq!(refusal(ServiceAction::BrewBoilerFill, gate), Some(ServiceRefusal::TankEmpty));
        assert_eq!(refusal(ServiceAction::ServiceBoilerFill, gate), Some(ServiceRefusal::TankEmpty));
        assert_eq!(refusal(ServiceAction::OpenBrewSolenoid, gate), None);
        assert_eq!(refusal(ServiceAction::OpenTeaSolenoid, gate), None);
    }
}
