//! What this firmware adds to the shared menu: its panel, its channels, and its wording.
//!
//! The tree itself — which menus exist, what is on them, and what activating a row does — is
//! [`variegated_menu_content`], and so is the panel host behind it
//! ([`variegated_menu_content::panel`]): status, holds, notices, the provisioning request,
//! the lights. Neither firmware crate can host a test binary -- both set `test = false` and
//! depend on `embassy-rp` -- so what lives there is tested and what lives here is verified by
//! pressing buttons. What is left here:
//!
//! - **The `Watch` aliases and [`MenuConfigSnapshot`]**, which carry embassy-sync and name this
//!   firmware's own mutex and receiver count.
//! - **This panel's wording** for a refusal: the TFT's line and the LCD's two rows.
//! - **[`PANEL_ORIGIN_MAX`]**, from the crate that owns this panel's geometry.
//!
//! The re-exports below exist so the button task and both renderers keep saying `crate::menu::`.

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

use variegated_controller_types::bluetooth::BluetoothPeripheralList;
use variegated_controller_types::panel::{PanelDataPoints, PanelOrigin};
use variegated_controller_types::RefusalReason;
use variegated_machine_menu::ScheduleRows;

/// How far the panel's trim may travel: the panel's size minus its window's.
///
/// [`MenuContext`] takes this rather than reading it, because the crate that owns the
/// geometry is `variegated-gs3-panel` -- a TFT-only crate the shared menu must not depend on,
/// since the Silvia would then link a 428x168 design it has no panel for. So this firmware
/// asks the crate that knows, and hands the answer over.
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

/// Which panel this is, for the shared tree and the panel host.
///
/// A `const` rather than a feature on the shared crate: both espresso firmwares are in
/// `default-members`, so a bare `cargo build` compiles them in one cargo invocation and
/// resolver 2 would unify a per-machine feature across both binaries. See
/// `variegated-menu-content`'s crate docs.
///
/// The GS3's profile, with the two fields that depend on what this build has fitted: the
/// EyeSPI HMI board's button lights, and the carrier's on-board button driving a PWM steam
/// valve. The features are this firmware's, so reading them here unifies nothing.
///
/// The on-board button is bit 7 of the carrier's button expander, which an `eyespi-hmi` build
/// never reads. So a PWM valve under the HMI board has no button, and is driven by commands
/// alone; the valve itself does not depend on the panel.
pub(crate) const PANEL: variegated_menu_content::MenuProfile = variegated_menu_content::MenuProfile {
    button_lights: cfg!(feature = "eyespi-hmi"),
    steam_valve_button: cfg!(all(feature = "pwm-steam-valve", not(feature = "eyespi-hmi"))),
    ..variegated_menu_content::MenuProfile::GS3
};

/// What the button task publishes for the displays to draw: the panel host's snapshot.
///
/// Navigation plus the state the renderers cannot derive -- a refusal to show, the running
/// service operation, the button test's raw buttons. See
/// [`variegated_menu_content::panel::PanelSnapshot`].
pub type MenuSnapshot = variegated_menu_content::panel::PanelSnapshot;

/// A refusal to show, and until when, in `Instant::now().as_millis()`.
pub use variegated_menu_content::panel::Notice;

/// The line the graphical panel draws. Uppercase, like every word on that panel.
///
/// Here rather than on [`RefusalReason`] because it is this panel's wording: the character LCD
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
