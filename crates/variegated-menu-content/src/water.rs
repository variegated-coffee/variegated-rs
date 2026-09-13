//! Whether a machine has a water tank, and so whether the `Water` rows exist at all.
//!
//! # Why this is a question and not an assumption
//!
//! The empty-tank interlock is a property of a machine *fed from a tank*. A plumbed machine has
//! nothing to run out of, and the single-boiler machine in this tree has no tank object at all --
//! its firmware passes `None` where the dual-boiler passes a sensor. Rows offering to configure a
//! guard against an event that cannot happen are worse than absent ones: they are a control that
//! can only ever disappoint, which is [`crate::scale_calibration`]'s argument for hiding the
//! calibration pair rather than greying it.
//!
//! # Why it is keyed on the tank and not on the machine
//!
//! [`crate::profile::Machine`] is available here and would answer the question for the two
//! machines that exist today. It is the wrong question twice over.
//!
//! The honest one is whether a tank is fitted: a GS3 built without its FDC1004 gets the right
//! answer for free, and so would any future machine, without this file learning its name.
//!
//! The practical one is testability. `tree::row_count`, `tree::geometry` and `tree::row` each
//! hard-code `MenuProfile::GS3`, and the entire walk suite is built on them -- so a gate keyed on
//! the profile would be invisible to every property test in the crate, and the tankless branch
//! would ship having never been walked. A field on [`crate::tree::MenuData`] flows through those
//! wrappers untouched, so both answers are exercised.
//!
//! # Why the firmware supplies it
//!
//! Answering needs a [`MachineDefinition`], which this module deliberately does not otherwise
//! see -- the same boundary `scale_calibration` and `routine_runnable` cross. The firmware asks
//! the crate that knows and hands the answer over, and because this decides how many rows
//! `Settings` *has*, it must come from one implementation: two sides disagreeing about a list's
//! length is a selection index pointing at different rows on each.

use variegated_controller_types::MachineDefinition;

/// Whether this machine is fed from a tank, and so whether the `Water` submenu is offered.
///
/// Pure, and a plain `bool` rather than [`crate::ScaleCalibration`]'s tri-state: a tank is either
/// fitted or it is not. There is no transient "fitted but not answering" case worth drawing,
/// because the rows configure a *policy* rather than read a sensor -- the threshold is still worth
/// setting while the probe is unplugged, and the guard still applies once it is back.
pub fn tank_present(definition: &MachineDefinition) -> bool {
    !definition.tanks.is_empty()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A machine that declares no tank is not fed from one.
    ///
    /// The single-boiler machine's real shape: its firmware builds a `MachineDefinition` whose
    /// `tanks` map is empty, and passes `None` for the tank itself.
    #[test]
    fn a_machine_with_no_tank_is_not_offered_the_rows() {
        let definition = MachineDefinition::default();

        assert!(!tank_present(&definition), "an empty tank map means no tank");
    }
}
