pub mod single_boiler_mechanism;
pub mod dual_boiler_mechanism;

use crate::DutyCycleType;

/// The pump duty for [`crate::ServiceAction::BrewBoilerFill`], on either machine.
///
/// A constant rather than a setting: it describes how the machine fills, not something an
/// operator tunes.
pub const BREW_BOILER_FILL_DUTY: DutyCycleType = DutyCycleType::new(80);
