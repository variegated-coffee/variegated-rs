//! LCD renderer backend for 2x16 character HD44780 displays
//!
//! This module provides rendering functionality for the 2x16 character LCD display.
//! It takes the shared DisplayState and renders appropriate content to the LCD.

use alloc::string::{String, ToString};
use alloc::format;
use embassy_time::Instant;
use hd44780_controller::controller::{Controller, state::Init};
use variegated_controller_types::{DualBoilerSingleGroupControllerBoilers, DutyCycleType, Routine, RoutineExitCondition, SingleGroupControllerGroups, StateCondition, COMMS_STATUS_STALE_AFTER};
use variegated_controller_types::wifi::ImprovState;
use variegated_timekeeping::TimeKeeper;
use variegated_controller_lib::routine::RoutineRepository;

use crate::display_state::{DisplayState, DisplayMode};
use crate::menu::{self, MenuContext, MenuValue};
use variegated_menu_content::view::EditorView;
use variegated_machine_menu::UnitStyle;
use crate::RoutineRepositoryMutex;

/// What one frame of the character LCD is: both rows, and where the cursor goes.
///
/// A struct rather than a second `cursor()` method beside [`LcdDisplayState::get_display_text`],
/// because the cursor position is a property of *the frame that was chosen*: that function
/// picks between an identify flash, a dose popup, the menu, an activity line, the provisioning
/// rows and six machine screens, and a second method would have to make the same choice again
/// from the same state. Two derivations of one decision is what the menu module's own docs are
/// about.
pub struct LcdFrame {
    /// The context row.
    pub row1: String,
    /// The item row.
    pub row2: String,
    /// Where the HD44780's blinking block goes, as `(row, column)`, or `None` on every screen
    /// that marks no character.
    ///
    /// **The `None` is not a default to be skipped.** The cursor is device state, not a drawn
    /// glyph, so a screen that fails to turn it off inherits the previous screen's blinking
    /// block in the middle of a temperature.
    pub cursor: Option<(u8, u8)>,
}

impl From<(String, String)> for LcdFrame {
    /// The nine screens that mark no character, unchanged.
    fn from((row1, row2): (String, String)) -> Self {
        Self { row1, row2, cursor: None }
    }
}

/// LCD-specific display state with buffer tracking
pub struct LcdDisplayState {
    /// Shared display state
    pub shared_state: DisplayState,
    /// Buffer tracking current display content (2 rows x 16 columns)
    display_buffer: [[char; 16]; 2],
    /// Track whether display has been initialized with content
    display_initialized: bool,
    /// Routine repository for looking up routine details
    routine_repository: &'static RoutineRepositoryMutex,
    /// Cached current routine being executed (fetched once per execution)
    pub current_routine: Option<Routine>,
    /// When the Improv identify flash ends, if one is running. Set by the display task.
    pub identify_until: Option<Instant>,
}

impl LcdDisplayState {
    /// Create a new LCD display state tracker
    pub fn new(routine_repository: &'static RoutineRepositoryMutex) -> Self {
        Self {
            shared_state: DisplayState::new(),
            display_buffer: [[' '; 16]; 2],
            display_initialized: false,
            routine_repository,
            current_routine: None,
            identify_until: None,
        }
    }

    /// Both rows, while the Improv provisioning window is open.
    ///
    /// The whole display, not the spare character at the end of
    /// [`Self::format_standby_row1`]. A 2x16 is full at all times, and one glyph tucked into
    /// the padding would be indistinguishable from a rendering fault. The window is a mode the
    /// user deliberately entered and which expires on its own, so taking the panel for its
    /// duration is proportionate.
    ///
    /// `None` means "not in a window, or no longer sure". The staleness check is the `W`
    /// icon's, for the reason documented on the graphical renderer: `comms_status` is a latch,
    /// and a dead comms processor must not leave a standing invitation to pair on screen.
    ///
    /// Every string here is at most 16 characters -- `pad_or_truncate_to_16` would cut a
    /// longer one silently, mid-word.
    pub fn provisioning_rows(&self) -> Option<(String, String)> {
        // Not while the screen is being used for something that cannot wait. This takes the
        // whole panel, and on 2x16 that means the shot timer and weight go with it. The window
        // cannot be *opened* while brewing, but it can already be open when brewing starts.
        match self.shared_state.get_display_mode() {
            DisplayMode::Brewing | DisplayMode::RoutineExecution => return None,
            _ => {}
        }

        let comms_stale = self.shared_state.status.comms_status_age
            .map(|age| age >= COMMS_STATUS_STALE_AFTER)
            .unwrap_or(true);
        if comms_stale {
            return None;
        }

        let improv = self.shared_state.status.comms_status.as_ref()?.improv;

        let second = match improv {
            ImprovState::Stopped => return None,
            ImprovState::AwaitingAuthorization | ImprovState::Authorized => "Ready to pair",
            ImprovState::Provisioning => "Connecting...",
            ImprovState::Provisioned => "Connected",
        };

        Some(("WiFi Setup".to_string(), second.to_string()))
    }

    /// Get the formatted text for the current display state, and where the cursor belongs.
    pub async fn get_display_text(&self) -> LcdFrame {
        // Ahead of the provisioning rows below: Identify is only ever sent from inside a
        // provisioning window, so anything checked after them would never be reached.
        //
        // Both rows filled and both rows blank, alternating at 4 Hz. The 2x16 has no other way
        // to be seen from across a room, which is the whole point of Improv Identify. The blank
        // phase relies on `pad_or_truncate_to_16` padding the empty string out with spaces --
        // a short write would leave the previous frame's characters on the panel.
        if let Some(until) = self.identify_until {
            let now = Instant::now();
            if now < until {
                let lit = (now.as_millis() / 250) % 2 == 0;
                let row = if lit { "*".repeat(16) } else { String::new() };
                return (row.clone(), row).into();
            }
        }

        // A dose the user just captured, for five seconds. Ahead of the provisioning rows
        // because it is direct feedback for an action taken a second ago -- and **ahead of the
        // menu** for the same reason. Capturing a dose is reachable from inside the menu:
        // button 6's hold means the same thing there as outside it, and the web can send one
        // at any time. Leaving the menu drawn would make the gesture silent on exactly the
        // screen a user is most likely to be standing at.
        //
        // On the TFT this is an overlay drawn on top of the menu; here it is a takeover,
        // because 2x16 has no room to be both. Five seconds, then the menu is back where it
        // was -- the stack is untouched by this.
        // A refused capture, in the same place and for the same five seconds as the
        // confirmation below -- the two are the two outcomes of one gesture, and a user who
        // has learned where one appears should find the other there too. Ahead of it because
        // a refusal means nothing was stored, so there is no dose for the row below to show.
        //
        // Both rows are written to sixteen columns exactly, so `pad_or_truncate_to_16` has
        // nothing to do and cannot eat a word from the right.
        if let Some(notice) = self.shared_state.active_notice() {
            let (top, bottom) = crate::menu::notice_lcd_rows(notice.refusal);
            return (top.to_string(), bottom.to_string()).into();
        }

        if self.shared_state.dose_popup_active() {
            if let Some(grams) = self.shared_state.dose_popup_weight() {
                return ("  Dose captured ".to_string(), format!("     {:.1} g", grams)).into();
            }
        }

        // After the identify flash and ahead of the provisioning rows and the mode match, for the
        // reasons in `graphical_renderer::render`. Ahead of the provisioning rows specifically
        // because the menu's own value column says whether the window is open, and replacing a menu
        // the user is navigating with "Ready to pair" strands them.
        if self.shared_state.menu.state.is_open() {
            return self.menu_rows();
        }

        // What the machine is doing, for as long as it is doing it. Behind the dose popup,
        // which is five seconds of news, and ahead of the provisioning rows, which are an
        // invitation that will still be there afterwards.
        //
        // A takeover here where the TFT gets an overlay, because 2x16 has no third row to put
        // this on -- but `activity_overlay` already declines during a brew or a routine, which
        // is where taking the panel over would cost the most.
        if let Some(activity) = self.shared_state.activity_overlay() {
            return (Self::center_16(activity.label()), String::new()).into();
        }

        // Ahead of the mode match rather than inside it: the window can be open in any mode,
        // and a copy of this check in each arm is a copy that will be missed when an arm is
        // added.
        if let Some(rows) = self.provisioning_rows() {
            return rows.into();
        }

        match self.shared_state.get_display_mode() {
            DisplayMode::Off => {
                (self.format_off_row1(), self.format_off_row2())
            }
            DisplayMode::PowerSaveStandby => {
                (self.format_power_save_standby_row1(), self.format_power_save_standby_row2())
            }
            DisplayMode::RoutineExecution => {
                (self.format_routine_row1().await, self.format_routine_row2().await)
            }
            DisplayMode::PostBrew => {
                (self.format_post_brew_row1(), self.format_post_brew_row2())
            }
            DisplayMode::Brewing => {
                (self.format_brewing_row1(), self.format_brewing_row2())
            }
            DisplayMode::Idle => {
                (self.format_standby_row1(), self.format_standby_row2())
            }
        }
        .into()
    }

    /// Efficiently update the LCD display by only writing changed characters
    pub async fn update_display_efficient<D>(
        &mut self,
        lcd: &mut Controller<D, Init>
    ) -> Result<(), hd44780_controller::controller::Error>
    where
        D: hd44780_controller::device::AsyncDevice,
    {
        let frame = self.get_display_text().await;

        // Ensure text is exactly 16 characters, padding or truncating as needed
        let row1_chars: [char; 16] = Self::pad_or_truncate_to_16(&frame.row1);
        let row2_chars: [char; 16] = Self::pad_or_truncate_to_16(&frame.row2);

        let new_content = [row1_chars, row2_chars];

        // If display hasn't been initialized, do a full write
        if !self.display_initialized {
            // Clear display and write everything
            lcd.clear().await?;

            // Write row 1
            lcd.set_cursor_position(0, 0).await?;
            for &c in &new_content[0] {
                lcd.write_char(c).await?;
            }

            // Write row 2
            lcd.set_cursor_position(1, 0).await?;
            for &c in &new_content[1] {
                lcd.write_char(c).await?;
            }

            self.display_buffer = new_content;
            self.display_initialized = true;

            return Self::apply_cursor(lcd, frame.cursor).await;
        }

        // Character-level diff update
        for row in 0..2 {
            let mut col = 0;
            while col < 16 {
                if self.display_buffer[row][col] != new_content[row][col] {
                    // Found a difference, set cursor position
                    lcd.set_cursor_position(row as u8, col as u8).await?;

                    // Write consecutive changed characters to minimize cursor movements
                    let _start_col = col;
                    while col < 16 && self.display_buffer[row][col] != new_content[row][col] {
                        lcd.write_char(new_content[row][col]).await?;
                        self.display_buffer[row][col] = new_content[row][col];
                        col += 1;
                    }
                } else {
                    col += 1;
                }
            }
        }

        Self::apply_cursor(lcd, frame.cursor).await
    }

    /// Put the HD44780's blinking block where the frame asked, or take it away.
    ///
    /// **After the character diff, never before.** Every `write_char` advances the DDRAM
    /// address and the diff loop moves it explicitly, so a position set first would end up
    /// wherever the last written character left it -- which on this panel is a block blinking
    /// in the middle of a number.
    ///
    /// Both states are checked against the controller's own before being written, because this
    /// runs at 10 Hz on the I2C bus the buttons and the LEDs share, and every screen but one
    /// wants the cursor off. Unconditional writes would be two transactions per frame, forever,
    /// for nothing. `RuntimeConfig::default()` has both off, so a machine that never opens the
    /// time editor never issues one.
    async fn apply_cursor<D>(
        lcd: &mut Controller<D, Init>,
        cursor: Option<(u8, u8)>,
    ) -> Result<(), hd44780_controller::controller::Error>
    where
        D: hd44780_controller::device::AsyncDevice,
    {
        match cursor {
            Some((row, col)) => {
                lcd.set_cursor_position(row, col).await?;
                if !lcd.cursor_visible() {
                    lcd.set_cursor_visible(true).await?;
                }
                if !lcd.cursor_blinking() {
                    lcd.set_cursor_blinking(true).await?;
                }
            }
            None => {
                if lcd.cursor_blinking() {
                    lcd.set_cursor_blinking(false).await?;
                }
                if lcd.cursor_visible() {
                    lcd.set_cursor_visible(false).await?;
                }
            }
        }

        Ok(())
    }

    /// Leading spaces enough to centre `text` in the 16 columns.
    ///
    /// No trailing padding: `pad_or_truncate_to_16` supplies that, and adding it here would
    /// push a 16-character string past the row and lose its last character to the truncation.
    fn center_16(text: &str) -> String {
        let width = text.chars().count();
        let leading = (16usize.saturating_sub(width)) / 2;
        let mut out = String::new();
        for _ in 0..leading {
            out.push(' ');
        }
        out.push_str(text);
        out
    }

    /// Helper function to pad or truncate text to exactly 16 characters
    fn pad_or_truncate_to_16(text: &str) -> [char; 16] {
        let mut result = [' '; 16];
        let mut chars_iter = text.chars();

        for i in 0..16 {
            if let Some(c) = chars_iter.next() {
                result[i] = c;
            } else {
                break;
            }
        }

        result
    }

    /// Reset display state for clean takeover by efficient update method
    pub fn reset_display_state(&mut self) {
        self.display_initialized = false;
        self.display_buffer = [[' '; 16]; 2];
    }

    // ===== Text Formatting Helper Functions =====

    /// Format time as "HH:MM" (5 chars) from Unix timestamp
    fn format_current_time(&self) -> String {
        if let Some(now) = TimeKeeper::now_local() {
            format!("{:02}:{:02}", now.hour(), now.minute())
        } else {
            "--:--".to_string()
        }
    }

    /// Get heating indicator for a boiler ('X' = heating, 'O' = not heating)
    fn get_heating_indicator(&self, boiler_index: u8) -> char {
        self.shared_state.status.get_boiler_status(boiler_index)
            .map(|status| {
                if status.output.duty_cycle() > DutyCycleType::OFF {
                    'X'
                } else {
                    'O'
                }
            })
            .unwrap_or('?')
    }

    // ===== Display Layout Formatters =====

    /// Format off mode row 1: "Off" centered
    pub fn format_off_row1(&self) -> String {
        "      Off       ".to_string()
    }

    /// Format off mode row 2: Empty
    pub fn format_off_row2(&self) -> String {
        // The 2x16 equivalent of the TFT's Off-screen hint: with the any-button-wakes rule gone,
        // this is the one place that can say how to power the machine on. Exactly 16 characters.
        "Press 3+5 for on".to_string()
    }

    /// The button menu's two rows.
    ///
    /// **Row 1 is context, row 2 is the item.** The second row used to carry a static button
    /// hint (`1^ 2v 3sel 4bck`), which is the same four buttons on every screen, never
    /// changes, and is learned in one use -- a poor trade for half of a two-row display. It
    /// could not answer the two questions a user of a sixteen-column menu actually has:
    ///
    /// - **Where am I?** This panel drew no title at all, so pressing into Settings changed
    ///   only which item was showing. With submenus and a routine list that is the
    ///   significant gap.
    /// - **How much more is there?** Only one item row fits, so a four-item menu and a
    ///   twenty-four-item routine list looked identical from any single row of either.
    ///
    /// | screen | row 1 | row 2 |
    /// |---|---|---|
    /// | list | title + position, `{:<10.10}{:>6}` | the item, `{:<12.12}{:>4.4}` -- unchanged |
    /// | editor | the quantity's name, all 16 | its value, right-aligned |
    /// | info | the field's name, all 16 | its value, all 16 |
    ///
    /// Two things fall out of this, both wanted. **Labels stay at twelve characters**, since
    /// only one item is ever drawn and no selection marker is needed. And **an editor's value
    /// is no longer capped at four**, so it takes `UnitStyle::Ascii` and the unit comes back:
    /// `94.0C`, not `94`. `Compact` survives only on the list row, whose value column really
    /// is four wide.
    ///
    /// Both rows must stay <= 16: `pad_or_truncate_to_16` truncates silently, mid-word, and
    /// from the *right* -- so on the list row an over-long label eats the value rather than
    /// itself. The `.12` and `.4` precisions are what hold that split now that labels are
    /// data-driven: a routine name is up to `ROUTINE_NAME_LEN` characters and a parameter
    /// name is unbounded, and a bare `{:<12}` pads to *at least* twelve without ever cutting.
    /// A precision on a `str` counts characters rather than bytes, so it cannot split one.
    ///
    /// Everything here is ASCII, for the same reason as the TFT: the HD44780's A00 ROM has no
    /// `°` and no up/down triangles, and `pad_or_truncate_to_16` would push a multi-byte char
    /// through `write_char` unmodified.
    fn menu_rows(&self) -> LcdFrame {
        const BLANK: &str = "                ";

        let data = self.shared_state.menu_data();
        let ctx = MenuContext::from_status(
            &self.shared_state.status,
            self.shared_state.menu.wifi_pending,
            self.shared_state.menu_config(),
            // The two trim rows appear in this panel's Settings list too, showing their
            // numbers. It cannot draw the outline the TFT does -- it has no pixels -- but a
            // row that vanished on one of the two panels would be worse than one that can
            // only be read there.
            self.shared_state.panel_origin(),
            // The travel, from the crate that owns the TFT's geometry. It reaches the shared
            // menu as a value for the reason `menu::PANEL_ORIGIN_MAX` gives, and this panel
            // supplies the same one: the editors' range is a fact about the machine's other
            // display, not about whichever one is drawing the row.
            crate::menu::PANEL_ORIGIN_MAX,
            // The Display submenu appears here too, for the same reason: the menu's content
            // is shared, and a row that existed on one panel and not the other would be a
            // second tree to keep in step. What it gates is the TFT's routine screen -- this
            // panel has two rows of sixteen characters and no ranking to apply it to -- but
            // the switches are still the machine's, and this is where some owners will set
            // them.
            self.shared_state.panel_data_points(),
            self.shared_state.menu.service_action,
        );

        let Some(screen) = self.shared_state.menu.state.screen(&data, &crate::buttons::PANEL)
        else {
            return (BLANK.to_string(), BLANK.to_string()).into();
        };

        // An editor frame has no rows: its title names the quantity and the value is the
        // whole of the screen.
        match screen.editor {
            Some(EditorView::Number { value, unit }) => {
                let text = MenuValue::Number { value, unit }.text(UnitStyle::Ascii);
                return variegated_machine_menu::editor_rows(screen.title, &text).into();
            }
            // The time editor marks its selected field with the HD44780's blinking block,
            // which is the only thing this panel has that can highlight *inside* a value:
            // there is no inverse video and no second colour. The column comes from
            // `time_editor_rows`, which derives it from the same `field_span` the TFT colours
            // by, so the two panels cannot mark different halves of the clock.
            Some(EditorView::Time(time)) => {
                let (row1, row2, column) =
                    variegated_machine_menu::time_editor_rows(screen.title, &time);
                return LcdFrame { row1, row2, cursor: Some((1, column)) };
            }
            // The button test spends its top row on the way out, like a service screen spends
            // it on levels: the row that opened it already named it. Each button keeps its
            // column and reads `#` while down -- ASCII, for the reason above, and no inverse
            // video to highlight with.
            None if screen.kind == menu::MenuKind::ButtonTest => {
                let pressed = self.shared_state.menu.buttons.bits();
                let mut row2 = String::from("  ");
                for button in 0..6u8 {
                    row2.push(if pressed & (1 << button) != 0 { '#' } else { char::from(b'1' + button) });
                    row2.push(' ');
                }
                return (format!("{:<16}", "Hold 4 to exit"), format!("{:<16}", row2)).into();
            }
            // An editor frame whose value never arrived, which the button task does not
            // produce. Blank is the honest rendering of a screen with nothing on it.
            None if screen.kind != menu::MenuKind::List => {
                return (BLANK.to_string(), BLANK.to_string()).into();
            }
            None => {}
        }

        // A menu with no rows at all -- a machine with nothing paired opening Bluetooth, which
        // is the *default* state of every machine. Two blank rows here read as a crashed
        // display: no title, no hint, and only button 4 out of it.
        //
        // The title plus the empty label says which screen this is and why it is empty.
        // `list_rows` already handles a total of zero by drawing no position, and is tested
        // for it -- that branch was unreachable while this returned early.
        if let Some(empty) = screen.empty {
            return variegated_machine_menu::list_rows(screen.title, 0, 0, empty, "").into();
        }

        let Some(row) = screen.selected_row() else {
            return (BLANK.to_string(), BLANK.to_string()).into();
        };

        // An info row's value is a network name or an address -- fifteen characters or more,
        // against a four-column value field. It gets both rows: the field name where the
        // title would be, the value across the whole of the second. Nothing is lost, because
        // the parent menu's own row already said which screen this is.
        let ssid = MenuContext::wifi_ssid(&self.shared_state.status);
        if let Some(value) = row.info(&ctx, ssid) {
            return variegated_machine_menu::info_rows(row.label(&ctx), &value).into();
        }

        let value =
            row.value(&ctx).map(|value| value.text(UnitStyle::Compact)).unwrap_or_default();
        let (position, total) = screen.position.unwrap_or((1, 0));

        let mut frame: LcdFrame = variegated_machine_menu::list_rows(
            screen.title,
            // `list_rows` takes a zero-based selection and prints it one-based; `position`
            // is already one-based, for the panels that draw it directly.
            position - 1,
            total,
            row.label(&ctx),
            &value,
        )
        .into();

        // A service screen spends its top row on the levels rather than on its title. The
        // toggle's own label below already names the operation, and a position counter over a
        // one-row list says nothing.
        let readouts = menu::service_readouts(screen.id, &data, &ctx);
        if !readouts.is_empty() {
            frame.row1 = format!("{:<16}", menu::lcd_readout_row(&readouts));
        }
        frame
    }

    /// Format power save standby mode row 1: "Standby" centered
    pub fn format_power_save_standby_row1(&self) -> String {
        "    Standby     ".to_string()
    }

    /// Format power save standby mode row 2: Empty
    pub fn format_power_save_standby_row2(&self) -> String {
        "                ".to_string()
    }

    /// Format brewing mode row 1: "123.4C 8.5b XO  "
    pub fn format_brewing_row1(&self) -> String {
        let brew_temp = self.shared_state.status.get_boiler_status(DualBoilerSingleGroupControllerBoilers::BrewBoiler.as_index())
            .and_then(|status| status.temperature);
        let brew_pressure = self.shared_state.status.get_boiler_status(DualBoilerSingleGroupControllerBoilers::BrewBoiler.as_index())
            .and_then(|status| status.pressure);

        let brew_heating = self.get_heating_indicator(DualBoilerSingleGroupControllerBoilers::BrewBoiler.as_index());
        let steam_heating = self.get_heating_indicator(DualBoilerSingleGroupControllerBoilers::SteamBoiler.as_index());

        let temp_str = self.shared_state.format_temperature(brew_temp);
        let pressure_str = self.shared_state.format_pressure(brew_pressure);

        format!("{} {} {}{} ", temp_str, pressure_str, brew_heating, steam_heating)
    }

    /// Format brewing mode row 2: "1.2ml/s 45.6g 32"
    pub fn format_brewing_row2(&self) -> String {
        let group_status = self.shared_state.status.get_group_status(SingleGroupControllerGroups::SingleGroup.as_index());

        let flow_rate = group_status
            .and_then(|status| status.fused_input_flow_rate.or(status.input_flow_rate));
        let weight = group_status.and_then(|status| status.output_weight);
        let brew_time = group_status.and_then(|status| status.current_brew.as_ref().map(|b| b.brew_time));

        let flow_str = self.shared_state.format_flow_rate(flow_rate);
        let weight_str = self.shared_state.format_weight(weight);
        let time_str = self.shared_state.format_brew_time(brew_time);

        format!("{} {} {}", flow_str, weight_str, time_str)
    }

    /// Format standby mode row 1: "123.4C XO 12:34 "
    pub fn format_standby_row1(&self) -> String {
        let brew_temp = self.shared_state.status.get_boiler_status(DualBoilerSingleGroupControllerBoilers::BrewBoiler.as_index())
            .and_then(|status| status.temperature);

        let brew_heating = self.get_heating_indicator(DualBoilerSingleGroupControllerBoilers::BrewBoiler.as_index());
        let steam_heating = self.get_heating_indicator(DualBoilerSingleGroupControllerBoilers::SteamBoiler.as_index());

        let temp_str = self.shared_state.format_temperature(brew_temp);
        let time_str = self.format_current_time();

        format!("{} {}{} {} ", temp_str, brew_heating, steam_heating, time_str)
    }

    /// Format standby mode row 2: "2.1b 123.4C T1"
    pub fn format_standby_row2(&self) -> String {
        let steam_pressure = self.shared_state.status.get_boiler_status(DualBoilerSingleGroupControllerBoilers::SteamBoiler.as_index())
            .and_then(|status| status.pressure);

        let steam_temp = self.shared_state.status.get_boiler_status(DualBoilerSingleGroupControllerBoilers::SteamBoiler.as_index())
            .and_then(|status| status.temperature);

        let pressure_str = self.shared_state.format_pressure(steam_pressure);
        let steam_temp_str = self.shared_state.format_temperature(steam_temp);
        let tank_str = self.shared_state.format_tank_level();

        format!("{} {} {}", pressure_str, steam_temp_str, tank_str)
    }

    /// Format post-brew mode row 1: "Time: X.X s"
    pub fn format_post_brew_row1(&self) -> String {
        if let Some(group_status) = self.shared_state.status.get_group_status(SingleGroupControllerGroups::SingleGroup.as_index()) {
            if let Some(previous_brew) = &group_status.previous_brew {
                let secs = previous_brew.brew_time.as_secs();
                let subsec = previous_brew.brew_time.subsec_millis() / 100; // tenths of a second
                return format!("Time: {}.{}s", secs, subsec);
            }
        }
        "Time: --.-s".to_string()
    }

    /// Format post-brew mode row 2: "Vol:XXml Wgt:XXg"
    pub fn format_post_brew_row2(&self) -> String {
        if let Some(group_status) = self.shared_state.status.get_group_status(SingleGroupControllerGroups::SingleGroup.as_index()) {
            if let Some(previous_brew) = &group_status.previous_brew {
                let volume_str = previous_brew.brew_input_volume
                    .map(|v| format!("{:.0}ml", v))
                    .unwrap_or_else(|| "---ml".to_string());

                let weight_str = previous_brew.output_weight
                    .map(|w| format!("{:.0}g", w))
                    .unwrap_or_else(|| "---g".to_string());

                return format!("Vol:{} Wgt:{}", volume_str, weight_str);
            }
        }
        "Vol:---ml Wgt:---g".to_string()
    }

    /// Format routine execution mode row 1: "X/Y StepDesc"
    pub async fn format_routine_row1(&self) -> String {
        if let Some(routine_execution) = &self.shared_state.status.routine_execution {
            // Use cached routine if available
            if let Some(routine) = &self.current_routine {
                if let Some(current_step_idx) = routine_execution.current_step {
                    let total_steps = routine.steps().len();
                    let step_num = current_step_idx + 1;

                    // Get step description if available
                    if let Some(step) = routine.steps().get(current_step_idx as usize) {
                        if let Some(description) = step.description() {
                            // Format: "X/Y Description"
                            let prefix = format!("{}/{} ", step_num, total_steps);
                            let remaining = 16 - prefix.len();

                            if description.len() <= remaining {
                                format!("{}{}", prefix, description)
                            } else {
                                // Truncate with ".."
                                let truncate_len = remaining.saturating_sub(2);
                                format!("{}{}...", prefix, &description[..truncate_len.min(description.len())])
                            }
                        } else {
                            format!("{}/{} Step {}", step_num, total_steps, step_num)
                        }
                    } else {
                        format!("{}/{}", step_num, total_steps)
                    }
                } else {
                    "Routine starting".to_string()
                }
            } else {
                // Fallback: query repository if cache is empty (shouldn't normally happen)
                let mut routine_repo = self.routine_repository.lock().await;
                if let Some(routine) = routine_repo.get_routine(routine_execution.routine_index).await {
                    if let Some(current_step_idx) = routine_execution.current_step {
                        let step_num = current_step_idx + 1;
                        let total_steps = routine.steps().len();
                        format!("{}/{}", step_num, total_steps)
                    } else {
                        "Routine starting".to_string()
                    }
                } else {
                    "Unknown routine".to_string()
                }
            }
        } else {
            "No routine".to_string()
        }
    }

    /// Format routine execution mode row 2: Shows first exit condition with current value
    pub async fn format_routine_row2(&self) -> String {
        if let Some(routine_execution) = &self.shared_state.status.routine_execution {
            // Use cached routine if available
            if let Some(routine) = &self.current_routine {
                if let Some(current_step_idx) = routine_execution.current_step {
                    if let Some(step) = routine.steps().get(current_step_idx as usize) {
                        // Get first exit condition
                        if let Some(exit) = step.exits().first() {
                            return self.format_exit_condition_with_value(&exit.condition, Some(routine));
                        }
                    }
                }
            } else {
                // Fallback: query repository if cache is empty (shouldn't normally happen)
                let mut routine_repo = self.routine_repository.lock().await;
                if let Some(routine) = routine_repo.get_routine(routine_execution.routine_index).await {
                    if let Some(current_step_idx) = routine_execution.current_step {
                        if let Some(step) = routine.steps().get(current_step_idx as usize) {
                            // Get first exit condition
                            if let Some(exit) = step.exits().first() {
                                return self.format_exit_condition_with_value(&exit.condition, Some(routine));
                            }
                        }
                    }
                }
            }
        }
        "".to_string()
    }

    /// Format exit condition with current process value (compact for 16 chars)
    ///
    /// The lookups are `variegated_controller_lib::routine_progress`; the abbreviations are
    /// this screen's, and it has sixteen columns to say it in. `routine` supplies the
    /// derived-parameter formulas, which `Status` does not carry -- without it a derived
    /// target reads as zero, which is what this renderer did for every one of them.
    fn format_exit_condition_with_value(
        &self,
        condition: &RoutineExitCondition,
        routine: Option<&Routine>,
    ) -> String {
        use variegated_controller_types::ParameterUnit;

        // The three conditions with no numeric progress get words rather than a reading.
        let progress = match variegated_controller_lib::routine_progress::exit_condition_progress(
            condition,
            &self.shared_state.status,
            routine,
        ) {
            Some(progress) => progress,
            None => {
                return match condition {
                    RoutineExitCondition::Always => "Ready".to_string(),
                    RoutineExitCondition::Never => "Manual".to_string(),
                    RoutineExitCondition::UserAction(_) => "Press button".to_string(),
                    RoutineExitCondition::StateConditionMet(StateCondition::Brewing(_)) => {
                        "Start brewing".to_string()
                    }
                    RoutineExitCondition::StateConditionMet(StateCondition::NotBrewing(_)) => {
                        "Stop brewing".to_string()
                    }
                    _ => "Waiting...".to_string(),
                };
            }
        };

        // Sixteen columns, so temperatures and seconds lose their decimal and the rest keep
        // one. Bar is "b" rather than "bar" for the same reason.
        let (unit, decimals) = match progress.unit {
            ParameterUnit::Seconds => ("", 0),
            ParameterUnit::Celsius => ("C", 0),
            ParameterUnit::Bar => ("b", 1),
            ParameterUnit::MillilitersPerSecond => ("ml/s", 1),
            ParameterUnit::Grams => ("g", 1),
            ParameterUnit::Percent => ("%", 0),
            ParameterUnit::Milliliters => ("ml", 1),
            // Sixteen columns is not enough for "mS.ml/cm.s", and "3.2>4.0" with no unit at
            // all is worse than an abbreviation -- the row already names the step. So the
            // two composites are abbreviated to what distinguishes them from each other,
            // and only conductivity keeps a unit a reader would recognise.
            ParameterUnit::MillisiemensPerCentimeter => ("mS", 1),
            ParameterUnit::ExtractionRate => ("ex", 1),
            ParameterUnit::ExtractedSolids => ("sol", 1),
        };

        match (progress.current, decimals) {
            (Some(current), 0) => format!("{:.0}>{:.0}{}", current, progress.target, unit),
            (Some(current), _) => format!("{:.1}>{:.1}{}", current, progress.target, unit),
            (None, 0) => format!("?>{:.0}{}", progress.target, unit),
            (None, _) => format!("?>{:.1}{}", progress.target, unit),
        }
    }
}
