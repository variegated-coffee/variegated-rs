//! Two things a panel shows until a deadline: a refusal, and a provisioning request.
//!
//! In milliseconds, like the button recognizer, rather than as an `embassy_time::Instant`:
//! a host test binary linking `embassy-time` without a driver fails on `_embassy_time_now`.
//! Firmwares pass `Instant::now().as_millis()`, the same clock everywhere they compare.

use variegated_controller_types::{ImprovState, RefusalReason};

/// How long a refusal is announced for.
///
/// The same five seconds the GS3 gives a captured dose, and deliberately so: the two are the
/// two outcomes of one gesture, and an operator who has learned how long the confirmation stays
/// up should not find the refusal behaving differently.
pub const NOTICE_DURATION_MS: u64 = 5_000;

/// How long the value column waits for `Status` to confirm a provisioning command.
///
/// The confirmation normally arrives in about a second, on the next `CommsStatus`. This is the
/// escape hatch for when it never does: the controller refuses `OpenWifiProvisioningWindow`
/// outright while the machine is busy -- steaming counts, and the menu is *not* gated on
/// steaming -- and can also drop it when the channel is full or when the machine has no
/// provisioning path. None of those reply, so without a deadline the row would read "..." until
/// the user left the menu.
///
/// Falling back to the real state is the correct reading of a refused command, so the cost of
/// this firing is nil. Five seconds rather than the ten a pure failsafe would use, at Magnus's
/// call: the recovery is worth more here than the margin.
pub const WIFI_REQUEST_TIMEOUT_MS: u64 = 5_000;

/// Something the machine refused to do, for the panel to say so.
///
/// Carries [`RefusalReason`] rather than a second enum of its own. The decision and the wording
/// are different concerns -- one is arithmetic on a reading, the other two strings with a width
/// budget, which each panel owns -- but they are not two *vocabularies*.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Notice {
    /// Why the machine refused.
    pub refusal: RefusalReason,
    /// When the displays should stop drawing it, in the panel's millisecond clock.
    pub until_ms: u64,
}

impl Notice {
    /// A refusal announced at `now_ms`, for [`NOTICE_DURATION_MS`].
    pub const fn new(refusal: RefusalReason, now_ms: u64) -> Self {
        Self { refusal, until_ms: now_ms + NOTICE_DURATION_MS }
    }

    /// Whether it is still to be drawn at `now_ms`.
    ///
    /// Each display compares the deadline itself, so taking a notice down costs no second
    /// publish.
    pub const fn is_showing(&self, now_ms: u64) -> bool {
        now_ms < self.until_ms
    }
}

/// A provisioning command that has been sent and not yet confirmed by a `Status`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WifiRequest {
    /// What `improv` read when the command went out. Any change to it is the confirmation --
    /// which direction does not matter, and reading it this way means an unexpected state
    /// clears the row rather than pinning it.
    improv_at_request: ImprovState,
    /// When to give up waiting.
    deadline_ms: u64,
}

impl WifiRequest {
    /// Start waiting, from the state the machine was in when the command was sent.
    pub const fn new(improv_at_request: ImprovState, now_ms: u64) -> Self {
        Self { improv_at_request, deadline_ms: now_ms + WIFI_REQUEST_TIMEOUT_MS }
    }

    /// Whether this request is still waiting, given the latest `improv` and the time.
    pub fn is_outstanding(&self, improv: ImprovState, now_ms: u64) -> bool {
        improv == self.improv_at_request && now_ms < self.deadline_ms
    }
}
