/// A maintenance operation run by hand from a panel's Service menu while the machine is Off.
///
/// **Append-only**: this is on the wire inside [`crate::MachineCommand::SetServiceAction`], and
/// postcard encodes the variant by position.
///
/// Each names an operation, not a set of actuators. Which solenoids open and what the pump runs
/// at is the machine mechanism's business (`variegated_hal::ServiceMechanism`), so the command
/// and the panel say *what* is wanted and never *how*.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(variegated_postcard_schema::PostcardSchema))]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ServiceAction {
    /// Pump water through the group into the brew boiler, as a brew would, with the heater off.
    BrewBoilerFill,
    /// Pump water into the service (steam) boiler through its fill solenoid.
    ServiceBoilerFill,
    /// Open the group's three-way solenoid, pump off.
    OpenBrewSolenoid,
    /// Open the hot-water (tea) solenoid, pump off.
    OpenTeaSolenoid,
}

impl ServiceAction {
    /// Every action, in declaration order.
    pub const ALL: [ServiceAction; 4] = [
        ServiceAction::BrewBoilerFill,
        ServiceAction::ServiceBoilerFill,
        ServiceAction::OpenBrewSolenoid,
        ServiceAction::OpenTeaSolenoid,
    ];

    /// Whether the action runs the pump, and so draws from the tank.
    ///
    /// The tank interlock applies to exactly these: opening a solenoid with the pump off moves no
    /// water out of the tank.
    pub const fn pumps(self) -> bool {
        matches!(self, ServiceAction::BrewBoilerFill | ServiceAction::ServiceBoilerFill)
    }
}
