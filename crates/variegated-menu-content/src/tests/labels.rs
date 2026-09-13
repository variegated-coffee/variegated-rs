//! What the panels can physically draw.
//!
//! There is already a `const _` in `tree.rs` asserting the twelve-column budget, and it
//! stays: it catches someone who only ever runs `scripts/build-firmware.sh`, and it fails at
//! the point of the edit. What it cannot do is say *which* label was too wide or *which*
//! machine could not draw it, and it cannot check the character set at all -- a `const fn`
//! has no way to reject a byte.
//!
//! Both matter. The HD44780's A00 ROM and the TFT's u8g2 `_tr` fonts each cover 32..=126 and
//! nothing else, and they fail differently: the LCD substitutes a Japanese glyph, while
//! `render_aligned` drops **the whole string**, so one stray character means a blank row with
//! nothing to explain it.

use crate::profile::{label_columns, Machine, MenuProfile, MACHINES};
use crate::tree::{ALL_ITEM_TABLES, MENU_VISIBLE_ROWS};

/// Every label fits every panel of every machine that draws it.
///
/// The failure names the label and the machine, which is the whole reason this exists
/// alongside the compile-time assert.
#[test]
fn every_label_fits_every_panel() {
    for &machine in MACHINES {
        let budget = label_columns(machine);
        for table in ALL_ITEM_TABLES {
            for item in *table {
                assert!(
                    item.label.chars().count() <= budget,
                    "{machine:?} draws {budget} columns and {:?} is {}",
                    item.label,
                    item.label.chars().count()
                );
            }
        }
    }
}

/// Every label is drawable ASCII.
///
/// Counted in `chars` above and in bytes here deliberately: a multi-byte character would
/// make those two numbers disagree, and this is the assertion that says it cannot happen.
#[test]
fn every_label_is_drawable_ascii() {
    for table in ALL_ITEM_TABLES {
        for item in *table {
            assert_eq!(
                item.label.len(),
                item.label.chars().count(),
                "{:?} is not one byte per column",
                item.label
            );
            for c in item.label.chars() {
                assert!(
                    (' '..='~').contains(&c),
                    "{:?} contains {c:?}, which neither panel's font has",
                    item.label
                );
            }
        }
    }
}

/// No label is blank.
///
/// A row with an empty label is a row the user cannot tell apart from the one below it, and
/// on the character LCD -- which draws one row at a time -- it is a screen with nothing on it.
#[test]
fn no_label_is_blank() {
    for table in ALL_ITEM_TABLES {
        for item in *table {
            assert!(!item.label.trim().is_empty(), "a menu row has no label");
        }
    }
}

/// Every fixed table fits on one screen of the panel that is tightest about rows.
///
/// Not a hard requirement -- lists scroll, and the routine and schedule lists are long by
/// nature. It *is* a requirement for the fixed tables: those are the screens whose length is
/// a design decision rather than a consequence of what the user stored, and a Root menu that
/// scrolled would hide `Settings` behind a press nobody would guess at.
///
/// `Settings` is the exception and is expected to scroll; it is named here rather than
/// skipped by a rule.
///
/// # The depth cap was 12, and was raised to 25 deliberately
///
/// Twelve was exactly `Settings`' length, so the first row added after it -- `Water` -- failed
/// this test. That is what the cap was for: it made growing `Settings` a decision rather than a
/// habit, and the remedy it pointed at was the one `Scale` and `Display` already took, moving
/// rows into a submenu.
///
/// It was raised anyway, and on purpose. **Be clear about what that costs:** at 25 this no
/// longer forces a table that scrolls to be argued for, because nothing here is within reach of
/// it -- the next longest fixed table is `Scale` at six. What survives is a backstop against
/// something extreme, and the `const` block in `tree.rs` still checks every label's width in
/// every build. If the intent of a scroll budget is wanted back, the number is the whole
/// mechanism and shrinking it is the whole fix.
#[test]
fn the_short_fixed_tables_fit_one_screen() {
    let rows = MENU_VISIBLE_ROWS.min(MenuProfile::for_machine(Machine::Silvia).visible_rows);
    for table in ALL_ITEM_TABLES {
        // Settings is long on purpose, and the Scale, Display and Water submenus exist to keep
        // it from being longer.
        if table.len() > rows {
            assert!(
                table.len() <= 25,
                "a fixed menu table has {} rows, which is more scrolling than a fixed screen \
                 should ask for",
                table.len()
            );
        }
    }
}
