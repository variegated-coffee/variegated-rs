//! Whether a machine can run a routine at all.
//!
//! The predicates live in `variegated-routine-prerequisites` and are re-exported here, so the
//! controllers keep calling `crate::routine_prerequisites::*`. They moved out because the menus
//! need them too and must not link this crate's `embassy-time`; see that crate's docs.
//!
//! What stayed is the one thing only the controllers use: how long a running routine may go on
//! without what it needs.

use embassy_time::Duration;

pub use variegated_routine_prerequisites::*;

/// How long a running routine's prerequisites may be unmet before it is abandoned.
///
/// **Failsafe, not operational.** `is_available` is edge-driven from a `Signal` latched into
/// a `Cell` (`variegated-hal`'s `BluetoothScaleStatusProvider`), and BLE re-association is
/// owned entirely by the comms processor, so a link that merely blips must not cost the user
/// a shot. Long enough to outlast that; short enough that a shot does not run blind to
/// completion on a scale that is really gone.
///
/// Not a timeout on anything the machine does -- nothing here waits for it. It only bounds
/// how long a routine may keep running after the thing it depends on has stopped answering.
pub const PREREQUISITE_LOSS_GRACE: Duration = Duration::from_secs(3);
