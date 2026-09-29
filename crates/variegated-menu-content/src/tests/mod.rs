//! What the menu is checked for, now that it can be checked at all.
//!
//! Every property here was previously verified by pressing buttons on a machine, because the
//! tree lived in a crate that sets `test = false`. The six live Silvia menu bugs in
//! `docs/superpowers/specs/2026-08-17-gs3-button-ux-design.md` §6 are the argument for the
//! list: each is a thing a walk of the tree would have caught on the first run, and one of
//! them leaves the encoder dead until the machine is power-cycled.
//!
//! The suite is organised around the shape of the failures rather than the shape of the code:
//!
//! - [`walk`] -- the properties that hold for *every* row of *every* menu under *every* data
//!   shape. These are the ones that catch a row nobody thought to try.
//! - [`labels`] -- what the two panels can physically draw.
//!
//! [`fixtures`] builds the inputs. It is deliberately more than one fixture: most of these
//! bugs are about a list whose length is unusual -- empty, full, or one shorter than the
//! caller thinks -- so a suite with a single well-populated `MenuData` would pass while
//! testing none of them.

pub(crate) mod fixtures;
mod labels;
mod machine;
mod rows;
mod view;
mod walk;
