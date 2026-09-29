/// Why the machine refused something the operator asked it for.
///
/// # Why it widened rather than gaining a neighbour
///
/// This was `DoseRefusal`, and answered one question: why a dose could not be taken from a
/// reading. The empty-tank interlock needed the same thing -- a way to *say* it had refused --
/// and the panel that draws these had already argued the point in `Notice`'s own doc comment:
/// the decision and the wording are genuinely different concerns, but they are not two
/// *vocabularies*, and a parallel enum would be one more mapping to keep in step for nothing.
///
/// # Why it is here
///
/// It lived in `variegated-controller-lib`'s `command::shot`, which decides refusals. The
/// panels that *say* them are host-tested crates that must not link that crate's
/// `embassy-time`, and a plain enum is a type -- so it moved to where the types are. It never
/// crosses the UART: controllers hand it to their own panel over a channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum RefusalReason {
    /// Nothing is reporting a weight: no scale paired, or one that has stopped answering.
    NoReading,
    /// A scale is reporting, and reporting nothing on it.
    NothingOnScale,
    /// The supply tank read empty, so a brew, a routine or a tap pull was refused.
    ///
    /// **One variant for all three, not one each.** The operator knows which button they just
    /// pressed; what they do not know is why nothing happened, and that answer is the same
    /// whichever it was. The debug bus still tells the three apart -- `start_brewing_`,
    /// `water_tap_` and `run_routine_water_tank_low` -- which is where the distinction is
    /// actually worth having.
    TankEmpty,
}

impl RefusalReason {
    /// A phrase for a log line. Panels word this themselves; they have a width budget and a
    /// house style, and neither is this crate's business.
    pub const fn reason(self) -> &'static str {
        match self {
            RefusalReason::NoReading => "no scale reading to take",
            RefusalReason::NothingOnScale => "the scale reads nothing on it",
            RefusalReason::TankEmpty => "the supply tank is empty",
        }
    }
}
