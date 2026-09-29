//! What a renderer is handed.
//!
//! Three panels draw this menu -- a 428x168 TFT, a 2x16 character LCD and a 128x64 mono OLED
//! -- and until now each resolved the window itself: build the row set, take the geometry,
//! work out which rows are visible and which one is selected, then resolve each. That is three
//! copies of one sequence, and the GS3 runs two of them from a single tree.
//!
//! [`MenuMachine::screen`] does it once. What a panel still does for itself is the part that
//! genuinely differs: which unit style it can draw, how it marks a selection, and what glyph
//! it uses for "back".
//!
//! # What is deliberately *not* resolved here
//!
//! The rule the GS3's panel already states: **words are resolved here, numbers are not.**
//!
//! - **A value stays a [`MenuValue`]**, carrying an `f32` and a unit. The three panels
//!   disagree about the suffix -- `°C`, `C`, nothing -- *and* about the precision, because
//!   `format_value`'s `wants_decimal` exists for a value field four columns wide. Rendering
//!   it here would force `Compact` on the TFT or overflow the LCD.
//! - **Labels are not truncated.** They already fit the machine's ASCII column budget, and
//!   what happens at the edge is the panel's: the TFT right-aligns a long SSID without
//!   clipping, the LCD relies on `{:<12.12}` cutting from the right.
//! - **Colour, weight, and the highlight rectangle.** `selected` is data; that the GS3 draws
//!   it as a bold face on a filled bar stopping short of a 3px scrollbar track is not.
//! - **The thumb.** A screen carries the `ListNav` and `ListGeometry` rather than a pixel
//!   range, so each panel calls the *shared* arithmetic with its own track height. A panel
//!   computing its own is how a thumb once got drawn to y=68 on a 64-pixel display.
//!
//! A row is carried as the resolved [`MenuRow`] rather than as pre-extracted text, because one
//! of them -- a Bluetooth association -- **owns** its name: it is sanitised into a
//! `heapless::String` as it is resolved. Handing out a `&str` would mean either borrowing from
//! a temporary or copying every label on every frame.

use variegated_menu::{ListGeometry, ListNav};

use crate::machine::MenuMachine;
use crate::profile::MenuProfile;
use crate::rows::{geometry_for, resolve, rows, RowRef};
use crate::tree::{
    editor_unit, empty_label, info_value, label, title, value, EditorState, MenuContext, MenuData,
    MenuId, MenuKind, MenuRow, MenuValue, INFO_TEXT_LEN,
};

/// The most rows any panel shows at once. The Silvia's five; the GS3 shows four.
pub const MAX_VISIBLE_ROWS: usize = 5;

/// One row of the window, resolved.
#[derive(Debug, Clone)]
pub struct MenuRowView<'a> {
    /// What the row is, or `None` for the back row -- which has no content of its own.
    ///
    /// Each panel draws its own glyph for that one: `<-` in sixteen columns and an arrow on
    /// 128x64 are not the same string, and the panel that has neither never sees one.
    pub row: Option<MenuRow<'a>>,
    /// Whether the selection is on this row.
    pub selected: bool,
}

impl<'a> MenuRowView<'a> {
    /// Whether this is the back row.
    pub const fn is_back(&self) -> bool {
        self.row.is_none()
    }

    /// The left column.
    pub fn label(&self, ctx: &MenuContext) -> &str {
        self.row.as_ref().map_or("", |row| label(row, ctx))
    }

    /// The right column: a number and a unit, or a fixed word. Never pre-rendered text.
    pub fn value(&self, ctx: &MenuContext) -> Option<MenuValue> {
        value(self.row.as_ref()?, ctx)
    }

    /// A value too wide for a value column -- an SSID, an address, `07:30`, a recurrence.
    ///
    /// Separate from [`Self::value`] because the two are *drawn* differently rather than
    /// formatted differently: the character LCD gives an info value both of its rows, since an
    /// address is fifteen characters against a four-column field.
    pub fn info(
        &self,
        ctx: &MenuContext,
        ssid: &str,
    ) -> Option<heapless::String<INFO_TEXT_LEN>> {
        info_value(self.row.as_ref()?, ctx, ssid)
    }
}

/// What an open editor is showing.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum EditorView {
    /// A number being dialled, and what it is measured in.
    Number {
        /// The dialled value.
        value: f32,
        /// Its unit, where it has one.
        unit: Option<variegated_controller_types::routines::parameters::ParameterUnit>,
    },
    /// A time being set. Which field is selected is the editor's own.
    Time(variegated_machine_menu::TimeEdit),
}

/// Everything a panel needs to draw the menu as it stands.
#[derive(Debug, Clone)]
pub struct MenuScreen<'a> {
    /// Which screen this is.
    pub id: MenuId,
    /// Whether it is a list or one of the two editors.
    pub kind: MenuKind,
    /// Its heading.
    pub title: &'a str,
    /// The rows on screen, in draw order. Empty for an editor and for an empty list.
    pub rows: heapless::Vec<MenuRowView<'a>, MAX_VISIBLE_ROWS>,
    /// Which entry of [`Self::rows`] is selected, where any is.
    ///
    /// An index into the *window*, not into the list: a panel that draws one row at a time
    /// wants exactly this, and one that draws four wants to know which to invert.
    pub selected: Option<usize>,
    /// What an empty list should say instead of nothing.
    ///
    /// `Some` only when the list is genuinely empty. Two blank rows on the character LCD read
    /// as a crashed display -- no title, no hint, and only one button out of it.
    pub empty: Option<&'static str>,
    /// One-based position and total, for a panel with a column to spare for it.
    ///
    /// `None` on an empty list: a menu claiming a first row would be lying about what Select
    /// does.
    pub position: Option<(usize, usize)>,
    /// Where the selection sits, for the shared scrollbar arithmetic.
    pub nav: ListNav,
    /// The list it sits in, for the same.
    pub geometry: ListGeometry,
    /// The editor, when [`Self::kind`] is not a list.
    pub editor: Option<EditorView>,
}

impl MenuMachine {
    /// Resolve the open screen for drawing.
    ///
    /// `ssid` is passed rather than read out of the context because it is borrowed from
    /// `Status` rather than copied into the projection -- a network name is thirty-two bytes
    /// and the projection is `Copy`.
    ///
    /// `None` when no menu is open, which is a panel's cue to draw the machine instead.
    pub fn screen<'a>(
        &self,
        data: &MenuData<'a>,
        profile: &MenuProfile,
    ) -> Option<MenuScreen<'a>> {
        let id = self.top()?;
        let set = rows(id, data, profile);
        let geometry = geometry_for(&set, profile);
        let nav = self.stack().top()?.nav;

        let editor = match id.kind() {
            MenuKind::NumberEditor => self.editor().and_then(EditorState::number).map(|editor| {
                EditorView::Number { value: editor.value(), unit: editor_unit(id, data) }
            }),
            MenuKind::TimeEditor => self.editor().and_then(EditorState::time).map(EditorView::Time),
            MenuKind::List | MenuKind::ButtonTest => None,
        };

        let mut drawn: heapless::Vec<MenuRowView<'a>, MAX_VISIBLE_ROWS> = heapless::Vec::new();
        let mut selected = None;

        for index in nav.visible_range(geometry) {
            let Some(&reference) = set.get(index) else { continue };
            let is_selected = index == nav.selected();
            if is_selected {
                selected = Some(drawn.len());
            }
            // The back row resolves to nothing by design, and is the only row that does once
            // the set has been built -- so `None` here is not a failure to look up.
            debug_assert!(reference == RowRef::Back || resolve(reference, id, data).is_some());
            let view = MenuRowView { row: resolve(reference, id, data), selected: is_selected };
            if drawn.push(view).is_err() {
                break;
            }
        }

        Some(MenuScreen {
            id,
            kind: id.kind(),
            title: title(id, data),
            rows: drawn,
            selected,
            empty: (id.kind() == MenuKind::List && set.is_empty()).then(|| empty_label(id)),
            position: (!set.is_empty()).then(|| (nav.selected() + 1, set.len())),
            nav,
            geometry,
            editor,
        })
    }
}

impl<'a> MenuScreen<'a> {
    /// The selected row, for a panel that draws only one.
    pub fn selected_row(&self) -> Option<&MenuRowView<'a>> {
        self.rows.get(self.selected?)
    }

    /// The scrollbar thumb for a track this many pixels tall.
    ///
    /// Delegates rather than precomputing, so all three panels feed the same arithmetic the
    /// same geometry and only the track height differs.
    pub fn thumb(&self, track_px: u32) -> Option<(u32, u32)> {
        self.nav.thumb(self.geometry, track_px)
    }

    /// Copy the screen out of the data it borrows, so it can cross a channel.
    ///
    /// For a machine whose renderer runs in a *different task* from the one that owns the
    /// menu. The alternative is to hand the renderer the fetched lists and let it resolve its
    /// own screen -- which is two builders for one list, and two chances to disagree about its
    /// length. This way the renderer has nothing to compute from, so it cannot.
    ///
    /// `ssid` is passed for [`MenuMachine::screen`]'s reason: it is borrowed from `Status`
    /// rather than copied into the projection.
    pub fn to_owned(&self, ctx: &MenuContext, ssid: &str) -> OwnedMenuScreen {
        let mut rows = heapless::Vec::new();
        for row in self.rows.iter() {
            let mut label = heapless::String::new();
            // Truncates rather than failing: a label too long for the buffer is a drawing
            // problem, and the width assert already holds every *fixed* label to twelve.
            // What reaches here longer is a routine name or a Bluetooth name, both of which
            // the panel would truncate anyway.
            let _ = label.push_str(row.label(ctx));
            let _ = rows.push(OwnedMenuRowView {
                label,
                value: row.value(ctx),
                info: row.info(ctx, ssid),
                selected: row.selected,
                is_back: row.is_back(),
            });
        }

        let mut title = heapless::String::new();
        let _ = title.push_str(self.title);

        OwnedMenuScreen {
            id: self.id,
            kind: self.kind,
            title,
            rows,
            selected: self.selected,
            empty: self.empty,
            position: self.position,
            nav: self.nav,
            geometry: self.geometry,
            editor: self.editor,
        }
    }
}

/// The longest label any row can carry.
///
/// A routine name and a Bluetooth name are both 24; a fixed menu label is held to 12 by the
/// compile-time assert in `tree`. Thirty-two leaves room without being a second budget anyone
/// has to remember.
pub const ROW_LABEL_LEN: usize = 32;

/// The longest title, which is a routine's own name on a parameter screen.
pub const TITLE_LEN: usize = ROW_LABEL_LEN;

/// [`MenuRowView`], owning its text.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct OwnedMenuRowView {
    /// The left column, already resolved.
    pub label: heapless::String<ROW_LABEL_LEN>,
    /// The right column. **Still a number and a unit** -- copying the screen does not mean
    /// rendering it, and the panel that receives this still picks its own `UnitStyle`.
    pub value: Option<MenuValue>,
    /// A value too wide for a value column.
    pub info: Option<heapless::String<INFO_TEXT_LEN>>,
    /// Whether the selection is on this row.
    pub selected: bool,
    /// The back row, whose glyph is the receiving panel's own.
    pub is_back: bool,
}

/// [`MenuScreen`], owning its text, for a renderer on the far side of a channel.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct OwnedMenuScreen {
    /// Which screen this is.
    pub id: MenuId,
    /// Whether it is a list or one of the two editors.
    pub kind: MenuKind,
    /// Its heading.
    pub title: heapless::String<TITLE_LEN>,
    /// The rows on screen, in draw order.
    pub rows: heapless::Vec<OwnedMenuRowView, MAX_VISIBLE_ROWS>,
    /// Which entry of [`Self::rows`] is selected.
    pub selected: Option<usize>,
    /// What an empty list should say instead of nothing.
    pub empty: Option<&'static str>,
    /// One-based position and total.
    pub position: Option<(usize, usize)>,
    /// Where the selection sits, for the shared scrollbar arithmetic.
    pub nav: ListNav,
    /// The list it sits in, for the same.
    pub geometry: ListGeometry,
    /// The editor, when [`Self::kind`] is not a list.
    pub editor: Option<EditorView>,
}

impl OwnedMenuScreen {
    /// The selected row, for a panel that draws only one.
    pub fn selected_row(&self) -> Option<&OwnedMenuRowView> {
        self.rows.get(self.selected?)
    }

    /// The scrollbar thumb for a track this many pixels tall.
    pub fn thumb(&self, track_px: u32) -> Option<(u32, u32)> {
        self.nav.thumb(self.geometry, track_px)
    }
}
