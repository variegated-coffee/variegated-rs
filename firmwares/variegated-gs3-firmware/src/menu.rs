//! What this firmware adds to the shared menu tree: a clock and two channels.
//!
//! The tree itself — which menus exist, what is on them, and what activating a row does —
//! moved to [`variegated_menu_content`], because neither firmware crate can host a test
//! binary: both set `test = false` and depend on `embassy-rp`, so a menu written here is
//! verified by pressing buttons on a machine. So did the capability answers the menu needs --
//! whether a routine can run, whether the scale calibrates -- which are
//! [`variegated_menu_content::capabilities`] now. Everything below is what could not go with
//! them, and each of the two groups is here for a different reason.
//!
//! - **[`Notice`] and [`WifiRequest`] carry an `embassy_time::Instant`.** A host test binary
//!   linking `embassy-time` without a driver fails on `_embassy_time_now`, which is the same
//!   trap `variegated-buttons` avoids by taking milliseconds as a plain `u64`. These two are
//!   deadlines rather than arithmetic, so there is nothing to gain by making them portable.
//! - **The `Watch` aliases and [`MenuConfigSnapshot`] carry embassy-sync**, and name this
//!   firmware's own mutex and receiver count.
//!
//! The re-exports below exist so `buttons.rs` and both renderers keep saying `crate::menu::`.

// Named rather than a glob. A `pub use ...::tree::*` leaves the crate's whole surface reachable
// as `crate::menu::`, where a firmware-local item of the same name would shadow it silently.
// Naming them means that collision is a compile error, and it says which half of
// `crate::menu::` is this machine's and which is borrowed.
pub use variegated_menu_content::service::{service_readouts, LevelState};
#[cfg(feature = "character-display")]
pub use variegated_menu_content::service::lcd_readout_row;
pub use variegated_menu_content::tree::{
    pending_fetch, EditorState, MenuConfig, MenuContext, MenuData, MenuFetch, MenuId, MenuKind,
    MenuValue, LIST_FUNCTION_ROUTINES, MENU_VISIBLE_ROWS,
};

use embassy_time::{Duration, Instant};
use variegated_controller_lib::command::shot::RefusalReason;
use variegated_controller_types::bluetooth::BluetoothPeripheralList;
use variegated_controller_types::panel::{PanelDataPoints, PanelOrigin};
use variegated_controller_types::ImprovState;
use variegated_machine_menu::ScheduleRows;

/// How long the value column waits for `Status` to confirm a provisioning command.
///
/// The confirmation normally arrives in about a second, on the next `CommsStatus`. This is
/// the escape hatch for the case where it never arrives at all: the controller refuses
/// `OpenWifiProvisioningWindow` outright while the machine is busy -- steaming counts, and
/// the menu is *not* gated on steaming -- and can also drop it when the channel is full or
/// when the machine has no provisioning path. None of those reply, so without a deadline the
/// row would read "..." until the user left the menu.
///
/// Falling back to the real state is the correct reading of a refused command, so the cost
/// of this firing is nil. Five seconds rather than the ten a pure failsafe would use, at
/// Magnus's call: the recovery is worth more here than the margin.
const WIFI_REQUEST_TIMEOUT_MS: u64 = 5_000;

/// How far the panel's trim may travel: the panel's size minus its window's.
///
/// [`MenuContext`] takes this rather than reading it, because the crate that owns the
/// geometry is `variegated-gs3-panel` -- a TFT-only crate the shared menu must not depend on,
/// since the Silvia would then link a 428x168 design it has no panel for. Naming it here is
/// the same boundary the four capability wrappers above cross: this firmware asks the crate
/// that knows, and hands the answer over.
///
/// Unconditional rather than `#[cfg(feature = "tft-display")]`, because `tft-display` is in
/// this crate's default set and every gate configuration adds to those rather than replacing
/// them. A fallback would be a number no build uses, and the editor it produced -- pinned at
/// zero, with nothing saying why -- would be worse than the link error.
pub const PANEL_ORIGIN_MAX: PanelOrigin = PanelOrigin {
    x: variegated_gs3_panel::Window::MAX_ORIGIN.x as u8,
    y: variegated_gs3_panel::Window::MAX_ORIGIN.y as u8,
};

/// `PanelOrigin` stores its axes in a `u8` and `MAX_ORIGIN` is an `i32`, so the conversion
/// above is a truncation the compiler will not warn about. Today it is 38 and 53. A panel
/// whose window left more than 255 px of travel would silently wrap to a small number and
/// pin the editor near zero, which is exactly the kind of failure this panel cannot report.
const _: () = {
    assert!(variegated_gs3_panel::Window::MAX_ORIGIN.x <= u8::MAX as i32);
    assert!(variegated_gs3_panel::Window::MAX_ORIGIN.y <= u8::MAX as i32);
};

// `GsMenu` was this firmware's alias for the shared `MenuStack`. Nothing names it any more:
// `MenuSnapshot` carries the whole `MenuMachine`, which owns the stack along with the editor
// and the dialled values, so the three are published together rather than copied out
// separately and reassembled by each reader.

/// What the button task publishes for the displays to draw.
///
/// Navigation plus the state the renderers cannot derive. It is deliberately *not* a rendered
/// view: the value column is still computed per frame from live `Status`, which is what lets
/// `OFF` become `ON` about a second after activation with no button pressed in between.
///
/// **`Eq` is gone and `PartialEq` stays**, because an in-progress edit is an `f32`. The
/// publish-on-change test in `button_controller_task` is `!=`, so `PartialEq` is all it ever
/// needed; and `Adjustable` maps NaN to its minimum, so a value here can never fail to
/// compare equal to itself and pin the watch into republishing every iteration.
#[derive(Debug, Clone, Copy, PartialEq, Default, defmt::Format)]
pub struct MenuSnapshot {
    /// Where the user is, what is half-edited, and what has been dialled in.
    ///
    /// The whole machine rather than its three fields copied out separately. It is `Copy` and
    /// free of clocks and channels precisely so that it can ride this watch, and carrying it
    /// whole is what lets a display task ask it for a [`variegated_menu_content::MenuScreen`]
    /// -- which is the same question the button task asks, answered by the same code.
    pub state: variegated_menu_content::MenuMachine,
    /// Whether a provisioning command is still unconfirmed. See [`MenuContext::wifi_pending`].
    pub wifi_pending: bool,
    /// A refusal the operator should see, and when to stop showing it.
    ///
    /// **Not menu state**, and it is here anyway because this is the only thing the button
    /// task publishes to both displays. A gesture that is refused produces no `Status` change
    /// -- that is the whole point, nothing happened -- so the displays have no other way to
    /// learn a button was pressed. A watch of its own is the documented alternative
    /// (`main.rs`, beside `MENU_CONFIG_WATCH`), and the reason given there is a `heapless::Vec`
    /// payload waking a render loop for nothing; this is four bytes that *should* wake it.
    ///
    /// The button task sets it and does not clear it. Each display compares the deadline
    /// itself, exactly as `DisplayState::dose_popup_active` already does, so taking it down
    /// costs no second publish.
    pub notice: Option<Notice>,
    /// The service operation the controller is running, as it last published.
    ///
    /// Here for [`Self::notice`]'s reason: this is the one thing the button task publishes to
    /// both displays, and the service screen's toggle has to read the same answer on all three
    /// sides. The button task holds the controller's watch receiver; the displays do not.
    pub service_action: Option<variegated_controller_types::ServiceAction>,
    /// Which panel buttons are down, read raw -- before the recognizer's debounce -- while the
    /// button test is showing, and empty otherwise.
    ///
    /// Here for [`Self::notice`]'s reason too. Empty outside the test so that ordinary button
    /// use does not republish the menu to both displays on every edge.
    pub buttons: variegated_buttons::ButtonSet,
}

/// Something the machine refused to do, for the panel to say so.
///
/// Carries [`RefusalReason`] rather than a second enum of its own. The decision and the wording
/// are genuinely different concerns -- one is arithmetic on a reading, tested in
/// `variegated-controller-lib` where a test binary can run, and the other is two strings with a
/// width budget -- but they are not two *vocabularies*, and a parallel enum here would be one
/// more mapping to keep in step for nothing.
///
/// That argument is why the enum *widened* when the empty-tank interlock needed to say it had
/// refused, rather than gaining a neighbour: this type did not have to change at all.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct Notice {
    /// Why the machine refused.
    pub refusal: RefusalReason,
    /// When the displays should stop drawing it.
    pub until: Instant,
}

/// The line the graphical panel draws. Uppercase, like every word on that panel.
///
/// Here rather than on [`DoseRefusal`] because it is this panel's wording: the character LCD
/// below needs different strings for the same refusal, and a shared crate should not be
/// choosing between them.
pub const fn notice_panel_line(refusal: RefusalReason) -> &'static str {
    match refusal {
        RefusalReason::NoReading => "NO SCALE",
        RefusalReason::NothingOnScale => "NOTHING ON THE SCALE",
        // One line for brew, routine and tap alike. The operator knows which button they
        // pressed; what they need is why nothing happened.
        RefusalReason::TankEmpty => "TANK EMPTY",
    }
}

/// The two rows the character LCD takes over with. Sixteen columns each, exactly.
///
/// Gated on the feature that builds the only renderer which draws it, rather than carrying an
/// `allow(dead_code)`: the narrower gate is what keeps a genuine regression reportable in the
/// builds that *do* compile it. The same reason `display::mod` gates the renderer itself.
#[cfg(feature = "character-display")]
pub const fn notice_lcd_rows(refusal: RefusalReason) -> (&'static str, &'static str) {
    match refusal {
        RefusalReason::NoReading => ("  Dose refused  ", "    No scale    "),
        RefusalReason::NothingOnScale => ("  Dose refused  ", "Nothing on scale"),
        // "Water" rather than "Brew": one string covers a brew, a routine and a tap pull, and
        // naming the wrong one of the three would be worse than naming none. Sixteen columns
        // each, hand-counted like their neighbours -- the padding is the contract, because
        // `pad_or_truncate_to_16` cuts from the right and would eat the row rather than fail.
        RefusalReason::TankEmpty => (" Water refused  ", "   Tank empty   "),
    }
}

impl MenuSnapshot {
    /// Nothing open, nothing outstanding.
    pub fn closed() -> Self {
        Self {
            state: variegated_menu_content::MenuMachine::closed(),
            wifi_pending: false,
            notice: None,
            service_action: None,
            buttons: variegated_buttons::ButtonSet::EMPTY,
        }
    }
}

/// A provisioning command that has been sent and not yet confirmed by a `Status`.
#[derive(Debug, Clone, Copy)]
pub struct WifiRequest {
    /// What `improv` read when the command went out. Any change to it is the confirmation --
    /// which direction does not matter, and reading it this way means an unexpected state
    /// clears the row rather than pinning it.
    improv_at_request: ImprovState,
    /// When to give up waiting.
    deadline: Instant,
}

impl WifiRequest {
    /// Start waiting, from the state the machine was in when the command was sent.
    pub fn new(improv_at_request: ImprovState, now: Instant) -> Self {
        Self {
            improv_at_request,
            deadline: now + Duration::from_millis(WIFI_REQUEST_TIMEOUT_MS),
        }
    }

    /// Whether this request is still waiting, given the latest `improv` and the time.
    pub fn is_outstanding(&self, improv: ImprovState, now: Instant) -> bool {
        improv == self.improv_at_request && now < self.deadline
    }
}

/// Two: the TFT task on core 1 and the character LCD task on core 0.
///
/// `character-display` is off by default, so in three of the four gate configurations one
/// slot goes untaken -- exactly as `IDENTIFY_WATCH` already does, since its LCD receiver is
/// taken inside a `#[cfg]`. An untaken slot costs one `WakerRegistration` and cannot cause a
/// missed wake. Making the count feature-dependent would save eight bytes and cost a
/// `#[cfg]`'d constant that has to track which receiver takes are `#[cfg]`'d.
pub const MENU_WATCH_RECEIVERS: usize = 2;

/// Named because it is written out in a task signature and is unreadable inline.
pub type MenuSender = embassy_sync::watch::Sender<
    'static,
    variegated_hal::SyncSendRawMutex,
    MenuSnapshot,
    MENU_WATCH_RECEIVERS,
>;

/// Everything the menu needs from `Configuration`, as published to the display tasks.
///
/// **Not part of [`MenuSnapshot`]**, which is `Copy` and must stay so -- it is a `Watch`
/// payload read on a render loop, and the associations are a `heapless::Vec` of names.
/// Separate watches also mean a configuration republished every ten seconds does not wake
/// the displays for a menu position that has not moved.
///
/// A `Watch` rather than a fourth `Configuration` subscriber because of *where* the two
/// display tasks are spawned: the character LCD's is created in `main_task`, which owns the
/// configuration channel, but the TFT's runs on core 1 and is spawned from `main` before
/// that channel exists. `MENU_WATCH` already crosses that boundary for the same pair of
/// tasks, and this mirrors it.
///
/// **The displays are one hop behind the button task**, which applies a `Configuration` to
/// itself and then publishes this. That is deliberate and bounded, but *not* because row
/// counts stay off this path -- an earlier version of this comment claimed they did, and it
/// was wrong even then: `row_count(MenuId::Bluetooth)` reads `data.bluetooth`, which on the
/// display side comes from this very watch, and `MenuId::Schedules` now does the same.
///
/// What actually makes it safe is that the button task is the **sole builder** of both lists
/// and the sole owner of the selection. The displays cannot compute a different length,
/// because they do not compute one at all; they redraw a list and a selection that were
/// consistent when they were published together. A display can hold a new `MenuSnapshot`
/// against an older `MenuConfigSnapshot` for one frame, since the two watches deliver
/// independently -- that is cosmetic and self-correcting, and it predates schedules.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct MenuConfigSnapshot {
    /// The scalars. See [`MenuConfig`].
    pub config: MenuConfig,
    /// Where the panel's content sits inside the bezel's aperture.
    ///
    /// Here rather than on [`MenuConfig`], whose contract is that
    /// `MenuConfig::from_configuration` builds all of it: this comes from a settings key of
    /// its own, so a field that constructor did not set would be a trap for the next person
    /// to add one.
    ///
    /// It rides this watch rather than getting one of its own because it changes about as
    /// often as a machine is installed, and the display tasks already take this one.
    pub panel_origin: PanelOrigin,
    /// Which optional data points the routine screen may draw.
    ///
    /// Here for [`Self::panel_origin`]'s reasons exactly: its own settings key, so
    /// `MenuConfig::from_configuration` cannot build it, and it changes rarely enough that a
    /// watch of its own would be one more thing to keep in step for no gain.
    pub panel_data_points: PanelDataPoints,
    /// The Bluetooth associations, for that submenu's rows. At most four.
    pub bluetooth: BluetoothPeripheralList,
    /// Every stored schedule, for [`MenuId::Schedules`] and the menus below it.
    ///
    /// Here rather than in [`MenuSnapshot`] for the Bluetooth list's reason -- that payload is
    /// `Copy` and this is a `heapless::Vec`. Built by the button task rather than fetched by
    /// each side; see [`MenuData::schedules`].
    pub schedules: ScheduleRows,
}

/// Named for [`MenuSender`]'s reason.
pub type MenuConfigSender = embassy_sync::watch::Sender<
    'static,
    variegated_hal::SyncSendRawMutex,
    MenuConfigSnapshot,
    MENU_WATCH_RECEIVERS,
>;

/// Named for [`MenuSender`]'s reason.
pub type MenuConfigReceiver = embassy_sync::watch::Receiver<
    'static,
    variegated_hal::SyncSendRawMutex,
    MenuConfigSnapshot,
    MENU_WATCH_RECEIVERS,
>;
