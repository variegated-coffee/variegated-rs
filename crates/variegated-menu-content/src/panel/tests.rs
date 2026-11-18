//! What the panel host does across status, presses, holds and time.
//!
//! None of this could be tested before it moved here: it was the GS3's `ButtonEventHandler`, in
//! a crate that sets `test = false`. The holds, the busy guard and the provisioning deadline
//! were each verified by standing at a machine.

use alloc::vec::Vec;

use variegated_buttons::{ButtonEvent, ButtonSet, HOLD_EVENT_OFFSET_MS};
use variegated_controller_types::panel::{PanelDataPoints, PanelOrigin};
use variegated_controller_types::{
    CommsStatus, DutyCycle, GroupBrewControlMode, GroupStatus, HexadecimalDutyCycle, ImprovState,
    InputCommand, MachineCommand, PumpOutput,
    MachineMode, RefusalReason, RoutineExecutionStatus, RoutineIndex, ScaleSelector, Status,
    WaterTapStatus,
};

use super::layout::{PanelHold, PanelLayout, PanelMeaning};
use super::lights::{Effect, Tone, BREW_BUTTON, WATER_BUTTON};
use super::screen::DisplayMode;
use super::{PanelHost, NOTICE_DURATION_MS, WIFI_REQUEST_TIMEOUT_MS};
use crate::machine::{MenuEffect, MenuIntent, PanelSetting};
use crate::profile::{Machine, MenuProfile};
use crate::tree::{DataPointSwitch, MenuId};

const MAX: PanelOrigin = PanelOrigin { x: 38, y: 53 };

fn gs3() -> PanelHost {
    PanelHost::new(MenuProfile::GS3, Some(PanelLayout::Gs3), MAX)
}

fn silvia() -> PanelHost {
    PanelHost::new(MenuProfile::for_machine(Machine::Silvia), None, PanelOrigin::default())
}

fn button(n: usize) -> ButtonSet {
    ButtonSet::from_bits(1 << n)
}

fn on() -> Status {
    Status { mode: MachineMode::On, ..Status::default() }
}

fn brewing() -> Status {
    let mut status = on();
    let _ = status.group_statuses.insert(0, GroupStatus { is_brewing: true, ..GroupStatus::default() });
    status
}

fn running_a_routine() -> Status {
    let mut status = on();
    status.routine_execution = Some(RoutineExecutionStatus {
        routine_index: RoutineIndex::Custom(0),
        current_step: None,
        step_elapsed_time: None,
        total_elapsed_time: None,
        resolved_parameters: Default::default(),
        routine_crc: 0,
    });
    status
}

fn with_improv(mut status: Status, improv: ImprovState) -> Status {
    status.comms_status = Some(CommsStatus {
        timestamp: None,
        wifi_connected: false,
        wifi_rssi: None,
        peripheral_connection_status: Default::default(),
        improv,
        sntp_sync_seq: 0,
        wifi_ssid: Default::default(),
        wifi_ip: None,
    });
    status
}

/// A hold of `set`, finger down at `down_ms`: the recognizer reports it `HOLD_EVENT_OFFSET_MS`
/// later.
fn hold(host: &mut PanelHost, set: ButtonSet, down_ms: u64) -> Vec<MachineCommand> {
    host.handle_panel_event(ButtonEvent::PressAndHoldStart(set), down_ms + HOLD_EVENT_OFFSET_MS)
}

// ---- the press table ----------------------------------------------------------------------

#[test]
fn on_the_idle_screen_the_six_buttons_are_the_machines_own() {
    let layout = PanelLayout::Gs3;
    for slot in 0..4 {
        assert_eq!(layout.resolve(DisplayMode::Idle, button(slot)), PanelMeaning::Routine(slot as u8));
    }
    assert_eq!(layout.resolve(DisplayMode::Idle, button(BREW_BUTTON)), PanelMeaning::ToggleBrew);
    assert_eq!(layout.resolve(DisplayMode::Idle, button(WATER_BUTTON)), PanelMeaning::ToggleWater);
    let chord = ButtonSet::from_bits((1 << BREW_BUTTON) | (1 << 2));
    assert_eq!(layout.resolve(DisplayMode::Idle, chord), PanelMeaning::TogglePower);
}

#[test]
fn a_running_shot_is_stopped_first_and_never_powered_off_under() {
    let layout = PanelLayout::Gs3;
    let chord = ButtonSet::from_bits((1 << BREW_BUTTON) | (1 << 2));
    assert_eq!(layout.resolve(DisplayMode::Brewing, chord), PanelMeaning::Inert);
    assert_eq!(layout.resolve(DisplayMode::RoutineExecution, chord), PanelMeaning::Inert);
    // The button that started the shot stops it; 1-4 read the shared vocabulary.
    assert_eq!(layout.resolve(DisplayMode::Brewing, button(BREW_BUTTON)), PanelMeaning::ToggleBrew);
    assert_eq!(
        layout.resolve(DisplayMode::Brewing, button(3)),
        PanelMeaning::Logical(InputCommand::Return)
    );
}

#[test]
fn the_screen_follows_the_machine_and_never_waits_on_a_summary() {
    let mut host = gs3();
    assert_eq!(host.screen(), DisplayMode::Off);
    host.update_status(&on(), 0);
    assert_eq!(host.screen(), DisplayMode::Idle);
    host.update_status(&brewing(), 0);
    assert_eq!(host.screen(), DisplayMode::Brewing);
    host.update_status(&running_a_routine(), 0);
    assert_eq!(host.screen(), DisplayMode::RoutineExecution);
    // Straight back to idle: the next shot's buttons work at once.
    host.update_status(&on(), 0);
    assert_eq!(host.screen(), DisplayMode::Idle);
}

// ---- holds --------------------------------------------------------------------------------

#[test]
fn holding_the_brew_button_opens_the_menu_a_second_and_a_half_after_the_finger_lands() {
    let mut host = gs3();
    host.update_status(&on(), 0);
    hold(&mut host, button(BREW_BUTTON), 0);
    host.tick(1499);
    assert!(!host.menu().is_open());
    host.tick(1500);
    assert_eq!(host.menu().top(), Some(MenuId::Root));
}

#[test]
fn the_menu_hold_is_refused_while_the_machine_is_busy() {
    let mut host = gs3();
    host.update_status(&brewing(), 0);
    hold(&mut host, button(BREW_BUTTON), 0);
    host.tick(2000);
    assert!(!host.menu().is_open());
}

#[test]
fn the_dose_hold_works_on_the_idle_screen_only() {
    let mut host = gs3();
    host.update_status(&on(), 0);
    hold(&mut host, button(WATER_BUTTON), 0);
    assert!(host.tick(2999).is_empty());
    let commands = host.tick(3000);
    assert!(matches!(
        commands.as_slice(),
        [MachineCommand::TagDoseFromScale(ScaleSelector::GroupScale(0))]
    ));

    // A brew starting under the finger drops it rather than deferring it.
    let mut host = gs3();
    host.update_status(&on(), 0);
    hold(&mut host, button(WATER_BUTTON), 0);
    host.update_status(&brewing(), 1000);
    assert!(host.tick(5000).is_empty());
}

#[test]
fn inside_the_menu_only_the_menus_own_holds_arm() {
    let mut host = gs3();
    host.update_status(&on(), 0);
    host.open_menu(MenuId::Root);
    hold(&mut host, button(WATER_BUTTON), 0);
    assert_eq!(host.armed_hold(), None, "the dose hold belongs to the idle screen");
    hold(&mut host, button(BREW_BUTTON), 0);
    assert_eq!(host.armed_hold(), None, "re-opening an open menu means nothing");
    hold(&mut host, button(2), 0);
    assert_eq!(host.armed_hold(), Some(PanelHold::RunSelectedRoutine));
}

#[test]
fn holding_return_leaves_the_button_test() {
    let mut host = gs3();
    host.update_status(&on(), 0);
    host.open_menu(MenuId::ButtonTest);
    hold(&mut host, button(3), 0);
    host.tick(1500);
    assert!(!host.menu().is_open(), "the test was the root, so leaving it closes the menu");
}

#[test]
fn a_hold_whose_set_changes_is_cancelled_not_restarted() {
    // {6} -> {6,1} -> {6} must not accumulate into a dose.
    let mut host = gs3();
    host.update_status(&on(), 0);
    hold(&mut host, button(WATER_BUTTON), 0);
    host.handle_panel_event(
        ButtonEvent::PressAndHoldChange {
            old: button(WATER_BUTTON),
            new: ButtonSet::from_bits((1 << WATER_BUTTON) | 1),
        },
        1000,
    );
    assert!(host.tick(5000).is_empty());
}

// ---- the busy guard -----------------------------------------------------------------------

#[test]
fn the_menu_closes_when_the_machine_becomes_busy_underneath_it() {
    let mut host = gs3();
    host.update_status(&on(), 0);
    host.open_menu(MenuId::Root);
    host.update_status(&brewing(), 100);
    assert!(!host.menu().is_open());
}

#[test]
fn a_service_screen_closed_by_the_busy_guard_leaves_its_stop_to_send() {
    let mut host = gs3();
    let off = Status { mode: MachineMode::Off, ..Status::default() };
    host.update_status(&off, 0);
    host.open_menu(MenuId::ServiceScreen(variegated_controller_types::ServiceAction::BrewBoilerFill));
    let mut busy = off.clone();
    let _ = busy.water_tap_statuses.insert(0, WaterTapStatus { is_dispensing: true });
    host.update_status(&busy, 100);
    assert!(matches!(host.take_pending_command(), Some(MachineCommand::SetServiceAction(None))));
}

// ---- the provisioning request -------------------------------------------------------------

#[test]
fn a_provisioning_request_waits_for_the_radio_then_for_its_deadline() {
    let mut host = gs3();
    host.update_status(&with_improv(on(), ImprovState::Provisioned), 0);
    host.open_menu(MenuId::Root);
    host.apply_menu_effect(MenuEffect::WifiWindowRequested, 1000);
    assert!(host.snapshot().wifi_pending);

    // Unchanged radio: still waiting until the deadline, then given up on.
    host.tick(1000 + WIFI_REQUEST_TIMEOUT_MS - 1);
    assert!(host.snapshot().wifi_pending);
    host.tick(1000 + WIFI_REQUEST_TIMEOUT_MS);
    assert!(!host.snapshot().wifi_pending);
}

#[test]
fn a_change_of_radio_state_confirms_a_provisioning_request() {
    let mut host = gs3();
    host.update_status(&with_improv(on(), ImprovState::Provisioned), 0);
    host.open_menu(MenuId::Root);
    host.apply_menu_effect(MenuEffect::WifiWindowRequested, 1000);
    host.update_status(&with_improv(on(), ImprovState::AwaitingAuthorization), 1500);
    assert!(!host.snapshot().wifi_pending);
}

// ---- notices ------------------------------------------------------------------------------

#[test]
fn a_refusal_is_shown_for_its_duration() {
    let mut host = gs3();
    host.set_notice(RefusalReason::TankEmpty, 1000);
    let notice = host.snapshot().notice.expect("the GS3 shows refusals");
    assert_eq!(notice.refusal, RefusalReason::TankEmpty);
    assert!(notice.is_showing(1000 + NOTICE_DURATION_MS - 1));
    assert!(!notice.is_showing(1000 + NOTICE_DURATION_MS));
}

#[test]
fn a_panel_without_notices_does_not_carry_one() {
    let mut host = silvia();
    host.set_notice(RefusalReason::TankEmpty, 1000);
    assert!(host.snapshot().notice.is_none());
}

// ---- panel settings -----------------------------------------------------------------------

#[test]
fn a_toggled_data_point_is_written_once_and_shows_at_once() {
    let mut host = gs3();
    host.set_panel_data_points(PanelDataPoints::DEFAULT);
    let switch = DataPointSwitch::Weight;
    host.apply_menu_effect(MenuEffect::Persist(PanelSetting::DataPoint(switch)), 0);

    let written = host.take_dirty_panel_data_points().expect("the toggle is written");
    assert_ne!(written, PanelDataPoints::DEFAULT);
    assert_eq!(host.menu_context().data_points, written, "the row reads the new value at once");
    assert_eq!(host.take_dirty_panel_data_points(), None, "and only once");
}

#[test]
fn a_confirmed_trim_is_written_once() {
    let mut host = gs3();
    host.apply_menu_effect(MenuEffect::Persist(PanelSetting::OriginX(12)), 0);
    assert_eq!(host.take_dirty_panel_origin().map(|origin| origin.x), Some(12));
    assert_eq!(host.take_dirty_panel_origin(), None);
}

// ---- the button test ----------------------------------------------------------------------

#[test]
fn the_raw_buttons_are_published_only_while_the_button_test_shows() {
    let mut host = gs3();
    host.update_status(&on(), 0);
    host.set_raw_buttons(button(1));
    assert_eq!(host.snapshot().buttons, ButtonSet::EMPTY);
    host.open_menu(MenuId::ButtonTest);
    assert_eq!(host.snapshot().buttons, button(1));
}

// ---- the lights ---------------------------------------------------------------------------

#[test]
fn a_rising_hold_shows_on_its_button_and_the_menu_opening_flashes_it() {
    let mut host = gs3();
    host.update_status(&on(), 0);
    hold(&mut host, button(BREW_BUTTON), 0);
    let lights = host.button_lights(HOLD_EVENT_OFFSET_MS).expect("the GS3 has button lights");
    assert_eq!(
        lights[BREW_BUTTON].effect,
        Effect::HoldRising { ramp_ms: (1500 - HOLD_EVENT_OFFSET_MS) as u16 }
    );

    host.tick(1500);
    let lights = host.button_lights(1600).unwrap();
    assert_eq!(lights[BREW_BUTTON].effect, Effect::HoldConfirmed);
    let lights = host.button_lights(1500 + 600).unwrap();
    assert_ne!(lights[BREW_BUTTON].effect, Effect::HoldConfirmed, "the flash lapses on its own");
}

#[test]
fn an_empty_function_slot_is_lit_as_unavailable_on_idle() {
    let mut host = gs3();
    host.update_status(&on(), 0);
    host.set_function_prerequisites(1, [Some(Vec::new()), None, Some(Vec::new()), Some(Vec::new())]);
    let lights = host.button_lights(0).unwrap();
    assert_eq!(lights[1].tone, Tone::Unavailable);
    assert_eq!(lights[0].effect, Effect::Breathing);
}

#[test]
fn a_panel_without_button_lights_has_none() {
    assert!(silvia().button_lights(0).is_none());
}

// ---- the shared vocabulary ----------------------------------------------------------------

#[test]
fn return_stops_a_brew_and_cancels_a_routine() {
    let mut host = gs3();
    host.update_status(&brewing(), 0);
    let commands = host.handle_input_command(InputCommand::Return, 0);
    assert!(matches!(commands.as_slice(), [MachineCommand::StopBrewing(0)]));

    host.update_status(&running_a_routine(), 0);
    let commands = host.handle_input_command(InputCommand::Return, 0);
    assert!(matches!(commands.as_slice(), [MachineCommand::CancelRoutine]));
}

/// Select on the routine screen takes the brew over, and the free brew opens at the duty the
/// pump was given -- off the 5% grid, not snapped to it.
#[test]
fn select_takes_a_routine_over_at_the_pumps_duty() {
    let mut host = gs3();
    let mut status = running_a_routine();
    let _ = status.group_statuses.insert(
        0,
        GroupStatus {
            is_brewing: true,
            pump_output: PumpOutput::FixedDutyCycle(HexadecimalDutyCycle::from(DutyCycle::new(37))),
            ..GroupStatus::default()
        },
    );
    host.update_status(&status, 0);

    let commands = host.handle_input_command(InputCommand::Activate, 0);
    assert!(matches!(commands.as_slice(), [MachineCommand::TakeOverRoutine]));
    assert_eq!(host.free_brew().mode(), GroupBrewControlMode::FixedDutyCycle);
    assert_eq!(host.free_brew().value(), 37.0);
}

#[test]
fn a_dial_turned_on_the_brewing_screen_steps_the_pump_once_per_detent() {
    let mut host = gs3();
    host.update_status(&brewing(), 0);
    let commands = host.handle_input_command(InputCommand::Increment(3), 0);
    assert_eq!(commands.len(), 3);
    assert!(commands.iter().all(|c| matches!(c, MachineCommand::SetGroupBrewControlTarget(0, ..))));
}

#[test]
fn the_dials_menu_key_is_refused_while_busy_and_leaves_an_open_menu_alone() {
    let mut host = gs3();
    host.update_status(&brewing(), 0);
    host.handle_input_command(InputCommand::Menu, 0);
    assert!(!host.menu().is_open());

    host.update_status(&on(), 0);
    host.handle_input_command(InputCommand::Menu, 0);
    host.drive_menu(MenuIntent::Next, 0);
    let selected = host.menu().selected();
    host.handle_input_command(InputCommand::Menu, 0);
    assert_eq!(host.menu().selected(), selected, "not reset to the root");
}

// ---- seeding ------------------------------------------------------------------------------

#[test]
fn a_brew_opens_free_brew_on_the_controllers_own_mode() {
    let mut host = gs3();
    host.update_status(&on(), 0);
    let mut status = brewing();
    let group = status.group_statuses.get_mut(&0).unwrap();
    group.control_state.mode = GroupBrewControlMode::Pressure;
    host.update_status(&status, 100);
    assert_eq!(host.free_brew().mode(), GroupBrewControlMode::Pressure);
}
