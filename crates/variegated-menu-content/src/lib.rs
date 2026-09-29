//! The menu tree and state machine both espresso panels drive.
//!
//! Three crates now sit between a button press and a pixel, and the split is worth stating
//! because the previous two boundaries were drawn on the same principle:
//!
//! | layer | crate | knows about |
//! |---|---|---|
//! | navigation arithmetic | [`variegated_menu`] | rows, nothing else |
//! | routine and value model | [`variegated_machine_menu`] | `Routine`, `ParameterUnit`, `ScheduleItem` |
//! | **the tree, and what a row does** | **this crate** | which menus exist and what pressing a row means |
//! | pixels | each firmware | that panel's fonts, colours and geometry |
//!
//! What lives here is everything both panels have to agree about and neither can test:
//! neither firmware crate can host a test binary -- both set `test = false` and depend on
//! `embassy-rp` -- so a menu tree written inside one of them is verified by pressing
//! buttons on a machine. That is how the Silvia acquired a `Routines` row that exits its
//! whole input loop, leaving the encoder dead until the machine is power-cycled.
//!
//! # Per-machine differences are a value, never a cargo feature
//!
//! Both espresso firmwares are in the workspace's `default-members`, so a bare `cargo
//! build` compiles both in **one** cargo invocation -- and resolver 2 unifies features
//! across an invocation's graph. A `gs3` / `silvia` feature pair on this crate would
//! therefore compile one copy with both enabled and link it into both binaries, each
//! machine getting the other's rows. `scripts/build-firmware.sh` passes `-p` per
//! configuration and would not see it; only a plain `cargo build` would produce the broken
//! artifact, and it would produce it silently.
//!
//! So the machine is a [`profile::Machine`] value the firmware passes in, with no `cfg!`
//! anywhere -- because that is the kind of thing that gets "optimised" back into a `#[cfg]` by
//! someone who has not read this paragraph. Rows that exist on one machine and not the other are
//! gated on what the machine has fitted, supplied through [`tree::MenuData`]: see
//! [`water::tank_present`] and [`service::service_capabilities`].

#![no_std]
#![warn(missing_docs)]

// The library needs neither, but `Routine` is built from a `String` and a `Vec`, so any test
// that walks a routine screen needs an allocator. Only under `cfg(test)`, so the crate stays
// allocator-free in both firmwares.
#[cfg(test)]
extern crate alloc;
#[cfg(test)]
extern crate std;

#[cfg(test)]
mod tests;

pub mod capabilities;
pub mod machine;
pub mod profile;
pub mod rows;
pub mod scale_calibration;
pub mod service;
pub mod tree;
pub mod view;
pub mod water;

pub use machine::{
    MenuEffect, MenuIntent, MenuMachine, MenuOutcome, PanelSetting, Refusal, MAX_EFFECTS,
};
pub use profile::{EditorAction, Machine, MenuProfile};
pub use rows::{geometry_for, resolve, RowRef, RowSet, MAX_MENU_ROWS};
pub use scale_calibration::ScaleCalibration;
pub use service::{
    lcd_readout_row, service_capabilities, service_readouts, LevelState, ReadoutSubject,
    ServiceCapabilities, ServiceReadout,
};
pub use water::tank_present;
pub use view::{
    EditorView, MenuRowView, MenuScreen, OwnedMenuRowView, OwnedMenuScreen, MAX_VISIBLE_ROWS,
};
pub use tree::{
    EditorState, Menu, MenuActivation, MenuConfig, MenuContext, MenuData, MenuFetch, MenuId,
    MenuItem, MenuItemKind, MenuKind, MenuRow, MenuValue, WifiInfo, MENU_MAX_DEPTH,
};
