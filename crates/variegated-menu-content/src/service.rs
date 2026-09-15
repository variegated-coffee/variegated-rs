//! The Service menu: which operations this machine offers, and what their screens read out.
//!
//! # What an operation is here
//!
//! A row naming a [`ServiceAction`] and a screen with one toggle. Pressing the toggle sends
//! `SetServiceAction`, and leaving the screen sends `SetServiceAction(None)` -- see
//! `MenuMachine::pop`. What the operation *does* in solenoids and pump duty is the machine
//! mechanism's, and when it may run is the controller's; neither is decided here.
//!
//! # Why the rows are gated on the machine definition
//!
//! For [`crate::water`]'s reasons, both of them. A machine without a fill solenoid or a tea
//! solenoid never grows one, so a row for it is a control that can only disappoint; and a gate on
//! [`crate::profile::Machine`] would be invisible to the walk suite, whose wrappers hard-code the
//! GS3 profile.

use variegated_controller_types::{ActuatorCapability, MachineDefinition, ServiceAction, WaterLevelType};

use crate::tree::{MenuContext, MenuData, MenuId};

/// Which service operations this machine has the actuators for.
///
/// Only the two that are not universal. Every machine here has a pump and a group solenoid, so
/// brew boiler fill and opening the brew solenoid are always offered.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ServiceCapabilities {
    /// A fill solenoid into the service boiler.
    pub service_boiler_fill: bool,
    /// A hot-water (tea) solenoid.
    pub tea_valve: bool,
}

impl ServiceCapabilities {
    /// Whether `action` is offered on this machine.
    pub const fn offers(self, action: ServiceAction) -> bool {
        match action {
            ServiceAction::BrewBoilerFill | ServiceAction::OpenBrewSolenoid => true,
            ServiceAction::ServiceBoilerFill => self.service_boiler_fill,
            ServiceAction::OpenTeaSolenoid => self.tea_valve,
        }
    }
}

/// Read the capabilities off a machine definition.
///
/// The service boiler is boiler 1, as it is everywhere on these panels.
pub fn service_capabilities(definition: &MachineDefinition) -> ServiceCapabilities {
    ServiceCapabilities {
        service_boiler_fill: definition.boilers.get(&1).is_some_and(|boiler| boiler.has_fill_mechanism),
        tea_valve: definition
            .water_taps
            .values()
            .any(|tap| tap.actuators.contains(&ActuatorCapability::SolenoidValve)),
    }
}

/// An operation's row label, and its screen's title. Twelve columns, like every label here.
pub const fn label(action: ServiceAction) -> &'static str {
    match action {
        ServiceAction::BrewBoilerFill => "Brew fill",
        ServiceAction::ServiceBoilerFill => "Steam fill",
        ServiceAction::OpenBrewSolenoid => "Brew valve",
        ServiceAction::OpenTeaSolenoid => "Tea valve",
    }
}

/// What a level readout is of.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ReadoutSubject {
    /// The supply tank.
    Tank,
    /// The service (steam) boiler.
    ServiceBoiler,
}

/// One level shown on a service screen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ServiceReadout {
    /// What it is a level of.
    pub subject: ReadoutSubject,
    /// The reading, or `None` when the sensor is not reporting.
    pub level: Option<WaterLevelType>,
}

/// How a level reads, which is also how a renderer colours it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum LevelState {
    /// Water present.
    Ok,
    /// Empty: the tank has run dry, or the boiler wants water.
    Low,
    /// No reading.
    Unknown,
}

impl ServiceReadout {
    /// The label drawn beside the level.
    pub const fn label(self) -> &'static str {
        match self.subject {
            ReadoutSubject::Tank => "Tank",
            ReadoutSubject::ServiceBoiler => "Steam boiler",
        }
    }

    /// Whether there is water, by the rule the status-strip marks already use: any reading
    /// above zero is water present. The level probes on these machines read 0 or 100.
    pub const fn state(self) -> LevelState {
        match self.level {
            Some(0) => LevelState::Low,
            Some(_) => LevelState::Ok,
            None => LevelState::Unknown,
        }
    }

    /// The level in words.
    pub const fn word(self) -> &'static str {
        match (self.subject, self.state()) {
            (_, LevelState::Unknown) => "--",
            (ReadoutSubject::Tank, LevelState::Ok) => "OK",
            (ReadoutSubject::Tank, LevelState::Low) => "EMPTY",
            (ReadoutSubject::ServiceBoiler, LevelState::Ok) => "FULL",
            (ReadoutSubject::ServiceBoiler, LevelState::Low) => "LOW",
        }
    }
}

/// The levels a service screen shows, in the order to draw them.
///
/// Only the pumping operations have any: brew boiler fill draws from the tank, and service boiler
/// fill draws from the tank into the boiler. The tank is omitted on a machine without one.
pub fn service_readouts(
    menu: MenuId,
    data: &MenuData,
    ctx: &MenuContext,
) -> heapless::Vec<ServiceReadout, 2> {
    let mut out = heapless::Vec::new();
    let MenuId::ServiceScreen(action) = menu else { return out };
    let tank = ServiceReadout { subject: ReadoutSubject::Tank, level: ctx.tank_level };
    match action {
        ServiceAction::BrewBoilerFill => {
            if data.tank_present {
                let _ = out.push(tank);
            }
        }
        ServiceAction::ServiceBoilerFill => {
            if data.tank_present {
                let _ = out.push(tank);
            }
            let _ = out.push(ServiceReadout {
                subject: ReadoutSubject::ServiceBoiler,
                level: ctx.service_boiler_level,
            });
        }
        ServiceAction::OpenBrewSolenoid | ServiceAction::OpenTeaSolenoid => {}
    }
    out
}

/// The readouts as one sixteen-column row, for the character LCD.
///
/// `Tank EMPTY` for one, `T:OK B:LOW` for two -- the longest of each is eleven columns.
pub fn lcd_readout_row(readouts: &[ServiceReadout]) -> heapless::String<16> {
    let mut out = heapless::String::new();
    match readouts {
        [one] => {
            let _ = out.push_str(match one.subject {
                ReadoutSubject::Tank => "Tank",
                ReadoutSubject::ServiceBoiler => "Boiler",
            });
            let _ = out.push(' ');
            let _ = out.push_str(one.word());
        }
        _ => {
            for (i, readout) in readouts.iter().enumerate() {
                if i > 0 {
                    let _ = out.push(' ');
                }
                let _ = out.push_str(match readout.subject {
                    ReadoutSubject::Tank => "T:",
                    ReadoutSubject::ServiceBoiler => "B:",
                });
                let _ = out.push_str(readout.word());
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use variegated_controller_types::{BoilerDefinition, BoilerType, WaterTapDefinition};

    fn water_tap() -> WaterTapDefinition {
        WaterTapDefinition {
            name: heapless::String::new(),
            sensors: heapless::Vec::new(),
            actuators: heapless::Vec::new(),
            control_modes: heapless::Vec::new(),
        }
    }

    #[test]
    fn a_bare_definition_offers_only_the_universal_operations() {
        let capabilities = service_capabilities(&MachineDefinition::default());
        assert_eq!(capabilities, ServiceCapabilities::default());
        assert!(capabilities.offers(ServiceAction::BrewBoilerFill));
        assert!(capabilities.offers(ServiceAction::OpenBrewSolenoid));
        assert!(!capabilities.offers(ServiceAction::ServiceBoilerFill));
        assert!(!capabilities.offers(ServiceAction::OpenTeaSolenoid));
    }

    #[test]
    fn the_fill_and_tea_rows_follow_the_fitted_actuators() {
        let mut definition = MachineDefinition::default();
        let _ = definition.boilers.insert(
            1,
            BoilerDefinition {
                name: heapless::String::new(),
                boiler_type: BoilerType::SteamBoiler,
                sensors: heapless::Vec::new(),
                actuators: heapless::Vec::new(),
                control_modes: heapless::Vec::new(),
                has_fill_mechanism: true,
            },
        );
        let mut tap = water_tap();
        let _ = tap.actuators.push(ActuatorCapability::SolenoidValve);
        let _ = definition.water_taps.insert(0, tap);

        let capabilities = service_capabilities(&definition);
        assert!(capabilities.service_boiler_fill);
        assert!(capabilities.tea_valve);
    }

    #[test]
    fn a_tap_without_a_solenoid_offers_no_tea_valve() {
        let mut definition = MachineDefinition::default();
        let _ = definition.water_taps.insert(0, water_tap());
        assert!(!service_capabilities(&definition).tea_valve);
    }

    #[test]
    fn every_lcd_readout_row_fits_sixteen_columns() {
        let levels = [Some(0), Some(100), None];
        for tank in levels {
            for boiler in levels {
                let both = [
                    ServiceReadout { subject: ReadoutSubject::Tank, level: tank },
                    ServiceReadout { subject: ReadoutSubject::ServiceBoiler, level: boiler },
                ];
                for readouts in [&both[..1], &both[1..], &both[..]] {
                    let row = lcd_readout_row(readouts);
                    assert!(row.len() <= 16, "{row:?} is wider than the LCD");
                    assert!(row.is_ascii());
                }
            }
        }
    }
}
