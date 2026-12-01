//! The GS3's front panel: the expander its buttons are read through, and the task that feeds
//! them -- with status, configuration, a dial's commands and the controller's refusals -- to the
//! shared panel host.
//!
//! **What a press means is not here.** The press table, the long holds, the menu, the busy
//! guard, the provisioning request, notices and the button lights are
//! [`variegated_menu_content::panel`], where they are tested; `PanelLayout::Gs3` is this
//! panel's table, and its module docs are the reference for what each button does where. This
//! module is the GS3's wiring and its I/O: it reads the expander, answers the host's fetches
//! from the stores, writes the settings the host marks dirty, sends the commands the host
//! returns, and publishes what the displays draw.
//!
//! # The pins
//!
//! Port A of the button expander. Pins 0-5 are the six panel buttons. On the carrier's
//! MCP23017 button *n* is pin *n - 1*; the EyeSPI HMI board's MCP23008 wires them the other way
//! round, and [`button_set_from_port_a`] mirrors its sample so everything after it sees button
//! *n* as bit *n - 1* on either board.
//!
//! Pin 6 is the MP paddle switch and is **masked out** -- nothing reads it, and an engaged
//! paddle used to land in every `ButtonSet` and silently turn every press into a two-button set.
//! Pin 7 is the carrier's on-board button, read only under `pwm-steam-valve` without
//! `eyespi-hmi`, where it cycles the steam valve. See `ACTIVE_BUTTON_MASK`.
//!
//! # Time
//!
//! The host and the recognizer take milliseconds as a `u64`, so they can be host-tested; this
//! task converts with `Instant::now().as_millis()` at the boundary. The displays compare a
//! notice's deadline against the same clock.

use alloc::vec::Vec;
use defmt;
use embassy_futures::select::{select, Either};
use embassy_sync::channel::Sender;
use embassy_time::{Instant, Timer};
use variegated_buttons::{ButtonEventRecognizer, ButtonSet};
use variegated_controller_lib::routine::RoutineRepository as RoutineRepositoryTrait;
use variegated_controller_lib::schedule::{schedule_at, ScheduleStore as ScheduleStoreTrait};
use variegated_controller_lib::settings::SettingsStorage;
use variegated_controller_types::{MachineCommand, SingleGroupControllerGroups};
use variegated_machine_menu::{apply_schedule_change, routine_rows, schedule_rows};
use variegated_mcp230xx::{InterruptMode, Port};
use variegated_menu_content::panel::{PanelHost, PanelLayout};
use variegated_menu_content::tree::ExternalScreen;
use variegated_rp235x_atomic_raw_mutex::AtomicRawMutex;

use crate::menu::{MenuConfigSnapshot, MenuFetch, MenuSender, LIST_FUNCTION_ROUTINES};
use crate::StatusSubscriber;

/// The expander the six buttons are read through.
///
/// The carrier's MCP23017 at 0x20 on the internal bus, or with `eyespi-hmi` the HMI board's
/// MCP23008 at 0x20 on the Qwiic bus. Buttons are pins 0-5 of port A on both -- in opposite
/// orders, which [`button_set_from_port_a`] undoes -- and every call this task makes is one the
/// driver offers for either chip, so the chip is this alias and nothing else. An alias rather
/// than a generic because an embassy task cannot be generic.
#[cfg(not(feature = "eyespi-hmi"))]
pub type ButtonExpander = variegated_mcp230xx::Mcp23017<
    embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice<
        'static,
        embassy_sync::blocking_mutex::raw::NoopRawMutex,
        embassy_rp::i2c::I2c<'static, embassy_rp::peripherals::I2C1, embassy_rp::i2c::Async>,
    >,
    embassy_time::Delay,
>;
#[cfg(feature = "eyespi-hmi")]
pub type ButtonExpander = variegated_mcp230xx::Mcp23008<crate::QwiicI2CDevice, embassy_time::Delay>;

/// Every pin of port A, pulled up: the six buttons, the paddle switch and the on-board button.
/// A floating input on an interrupt-on-change port is noise, so the two unread pins keep theirs.
const PORT_A_PINS: u8 = 8;

/// The pins a press is read from.
///
/// Pin 6 is the MP paddle switch and pin 7 is the on-board button. Both were landing in every
/// `ButtonSet`, because this masked with `0xFF` while its own comment said six buttons -- and
/// with chords meaning something, `{paddle, 5}` would be one bit away from a real one.
#[cfg(not(all(feature = "pwm-steam-valve", not(feature = "eyespi-hmi"))))]
const ACTIVE_BUTTON_MASK: u8 = 0b0011_1111;
/// Bit 7 is the on-board button, which cycles the steam valve in this configuration and only in
/// this one. Under `eyespi-hmi` the carrier's expander is not read, so a PWM valve there has no
/// button; see `menu::PANEL`.
#[cfg(all(feature = "pwm-steam-valve", not(feature = "eyespi-hmi")))]
const ACTIVE_BUTTON_MASK: u8 = 0b1011_1111;

/// Read a sample from Port A, dropping the pins this build does not act on.
///
/// The EyeSPI HMI board wires its buttons the other way round from the carrier: BTN_1 is on
/// GP5 and BTN_6 on GP0. Its sample is mirrored across the six button pins here, so that
/// everything from here on sees button n as bit n-1 on either board. GP6 and GP7 are not
/// connected there, and read as released.
fn button_set_from_port_a(sample: u8) -> ButtonSet {
    #[cfg(feature = "eyespi-hmi")]
    let sample = (sample.reverse_bits() >> 2) | 0b1100_0000;
    ButtonSet::from_active_low(sample, ACTIVE_BUTTON_MASK)
}

/// Send what the host returned. `try_send`: this loop is the panel, and it must not park behind
/// a full channel.
fn send_all(sender: &Sender<'static, AtomicRawMutex, MachineCommand, 10>, commands: Vec<MachineCommand>) {
    for command in commands {
        if sender.try_send(command).is_err() {
            defmt::warn!("Failed to send command - channel full");
        }
    }
}

/// What the display tasks need from `Configuration` and the host's own settings.
///
/// The host is the **sole builder** of the schedule list, and publishes it here rather than
/// letting each display fetch a sparse-indexed list of its own: two sides fetching it
/// independently is two chances to disagree about its length.
fn menu_config_snapshot(host: &PanelHost) -> MenuConfigSnapshot {
    MenuConfigSnapshot {
        config: host.menu_config(),
        panel_origin: host.panel_origin(),
        panel_data_points: host.panel_data_points(),
        bluetooth: host.bluetooth().cloned().unwrap_or_default(),
        schedules: host.schedules().cloned().unwrap_or_default(),
    }
}

/// Publish the configuration projection, if it changed since it was last sent. An unchanged
/// republish would wake both render loops for nothing.
fn publish_menu_config(
    host: &PanelHost,
    sender: &crate::menu::MenuConfigSender,
    published: &mut Option<MenuConfigSnapshot>,
) {
    let snapshot = menu_config_snapshot(host);
    if published.as_ref() != Some(&snapshot) {
        sender.send(snapshot.clone());
        *published = Some(snapshot);
    }
}

/// Embassy task for the GS3's front panel.
#[embassy_executor::task]
pub async fn button_controller_task(
    mut expander: ButtonExpander,
    mut button_interrupt: embassy_rp::gpio::Input<'static>,
    command_sender: Sender<'static, AtomicRawMutex, MachineCommand, 10>,
    mut status_receiver: StatusSubscriber,
    mut configuration_receiver: crate::ConfigurationSubscriber,
    routine_repository: &'static crate::RoutineRepositoryMutex,
    // Passed rather than read from `SCHEDULE_STORE_REF`, because this task is spawned from
    // `main_task`, which is where the store is created -- exactly as `routine_repository` is.
    // The global stays for the TFT task, which runs on core 1 and is spawned before that.
    schedule_store: &'static crate::ScheduleStoreMutex,
    // The panel's trim. Owned by the panel rather than the controller: it has a settings key of
    // its own, no `MachineCommand`, and nothing outside this firmware's screens has any use for
    // it. Passed like the two stores above, and created in the same place.
    panel_origin_store: &'static crate::PanelOriginStoreMutex,
    // Which data points the routine screen may draw. Owned for the trim's reasons.
    panel_data_points_store: &'static crate::PanelDataPointsStoreMutex,
    checkin: variegated_checkin::CheckinHandle,
    menu_sender: MenuSender,
    menu_config_sender: crate::menu::MenuConfigSender,
) {
    let mut recognizer = ButtonEventRecognizer::new();
    let mut host = PanelHost::new(crate::menu::PANEL, Some(PanelLayout::Gs3), crate::menu::PANEL_ORIGIN_MAX);
    let mut service_action_receiver = crate::SERVICE_ACTION_WATCH
        .receiver()
        .expect("the service action watch has a receiver slot for the button task");
    #[cfg(feature = "eyespi-hmi")]
    let lights_sender = crate::hmi_leds::BUTTON_LIGHTS.sender();
    #[cfg(feature = "eyespi-hmi")]
    let mut lights_published = None;

    defmt::info!("Button controller task started");

    // The panel's trim and data-point switches, and one publish of them before anything else.
    //
    // Published here rather than left to the first `Configuration`, which is up to ten seconds
    // away: a machine that has been trimmed should come up trimmed, not jump there. A read
    // failure is the store's "nothing stored yet", which is the default -- what the firmware
    // has always drawn at, and everything on.
    let origin = panel_origin_store.lock().await.load_settings().await.unwrap_or_default();
    defmt::info!("Panel origin: {}, {}", origin.x, origin.y);
    host.set_panel_origin(origin);
    let data_points = panel_data_points_store.lock().await.load_settings().await.unwrap_or_default();
    host.set_panel_data_points(data_points);
    let mut menu_config_published = None;
    publish_menu_config(&host, &menu_config_sender, &mut menu_config_published);

    for pin in 0..PORT_A_PINS {
        expander.set_pin_pullup(pin, true).await.unwrap();
    }
    if let Err(e) = expander.set_port_interrupt(Port::A, InterruptMode::OnChange).await {
        defmt::error!("Failed to configure button interrupts: {:?}", e);
    } else {
        defmt::info!("Button interrupts configured successfully");
    }

    // DIAGNOSTIC: the last port A value logged. See the loop.
    #[cfg(feature = "eyespi-hmi")]
    let mut last_raw_state: Option<u8> = None;

    loop {
        // Reports the body ran. This loop is the machine's only front-panel input, so a wedged
        // expander here is the difference between a working machine and one that ignores its
        // buttons.
        checkin.good();

        let menu_before = host.snapshot();

        // Can close the menu, if the machine became busy underneath it.
        if let Some(status) = status_receiver.try_next_message_pure() {
            host.update_status(&status, Instant::now().as_millis());
        }
        if let Some(command) = host.take_pending_command() {
            send_all(&command_sender, alloc::vec![command]);
        }

        // The running service operation, for the service screen's toggle.
        if let Some(action) = service_action_receiver.try_changed() {
            host.set_service_action(action);
        }

        // What the Settings rows read. The controller republishes every ten seconds whether or
        // not anything changed; forwarded to the displays on change only, because this task is
        // the only consumer of `Configuration` both display tasks can reach.
        if let Some(configuration) = configuration_receiver.try_next_message_pure() {
            host.update_configuration(&configuration);
            publish_menu_config(&host, &menu_config_sender, &mut menu_config_published);
        }

        // The machine's definition, latched once: it never changes after boot. The host says
        // when it wants it -- while a menu is open, or always with button lights, which ask
        // whether each function slot can run from the idle screen.
        if host.wants_definition() {
            host.set_machine_definition(*crate::MACHINE_DEFINITION_REF.lock().await);
        }

        // The four function slots' prerequisites, for their lights, re-read whenever the
        // routine list changed. The generation is read before the slots, so a change landing
        // mid-read is picked up on the next iteration.
        let generation = variegated_controller_lib::routine::ROUTINES_GENERATION
            .load(core::sync::atomic::Ordering::Relaxed);
        if host.function_slots_stale(generation) {
            let mut repository = routine_repository.lock().await;
            let mut slots: [Option<Vec<_>>; variegated_menu_content::panel::FUNCTION_BUTTONS] = Default::default();
            for (slot, prerequisites) in slots.iter_mut().enumerate() {
                *prerequisites = repository
                    .get_routine(variegated_controller_types::RoutineIndex::Function(slot as u32))
                    .await
                    .map(|routine| routine.prerequisites.clone());
            }
            host.set_function_prerequisites(generation, slots);
        }

        // Fetch what the open menu needs, here rather than in the event path: the ESP
        // transceiver holds the repository lock for the length of a chunked routine read, and
        // the brew button must not queue behind one.
        match host.pending_fetch() {
            Some(MenuFetch::Routines) => {
                let mut repository = routine_repository.lock().await;
                let rows = {
                    let capabilities = host.capabilities();
                    routine_rows(
                        repository.iterate_routines_with_indices().await,
                        LIST_FUNCTION_ROUTINES,
                        |routine| capabilities.routine_runnable(routine),
                    )
                };
                host.provide_routines(rows);
            }
            Some(MenuFetch::Routine(index)) => {
                let routine = routine_repository.lock().await.get_routine(index).await.cloned();
                host.provide_routine(index, routine);
            }
            None => {}
        }

        // The schedule rows, **with indices**: `UpdateScheduleItem` names the storage index and
        // those are sparse, so a row's position is not the index it is stored under.
        if host.needs_schedules() {
            let mut store = schedule_store.lock().await;
            let rows = schedule_rows(store.iterate_schedules_with_indices().await);
            drop(store);
            host.provide_schedules(rows);
        }

        // A toggled `Enabled`, or a committed time, resolved against the store rather than a
        // cached item -- see `schedule_at`.
        if let Some((index, change)) = host.take_pending_schedule_change() {
            match schedule_at(&mut *schedule_store.lock().await, index).await {
                Some(item) => {
                    host.apply_schedule_change_locally(index, change);
                    send_all(
                        &command_sender,
                        alloc::vec![MachineCommand::UpdateScheduleItem(index, apply_schedule_change(&item, change))],
                    );
                }
                // Deleted from the web while its screen was open. Refused rather than sent: the
                // controller would only log "index out of bounds".
                None => defmt::warn!("Menu: schedule {} is gone, not updating", index),
            }
        }
        if host.take_schedules_dirty() {
            publish_menu_config(&host, &menu_config_sender, &mut menu_config_published);
        }

        // The trim, on confirm, and the data-point switches, on the press that flipped one.
        if let Some(origin) = host.take_dirty_panel_origin() {
            if let Err(e) = panel_origin_store.lock().await.save_settings(&origin).await {
                defmt::error!("Failed to save panel origin: {}", e);
            }
            publish_menu_config(&host, &menu_config_sender, &mut menu_config_published);
        }
        if let Some(points) = host.take_dirty_panel_data_points() {
            if let Err(e) = panel_data_points_store.lock().await.save_settings(&points).await {
                defmt::error!("Failed to save panel data points: {}", e);
            }
            publish_menu_config(&host, &menu_config_sender, &mut menu_config_published);
        }

        // UI commands from a Bluetooth input device, drained rather than selected on: this loop
        // wakes at least every 10 ms anyway, and draining to empty means a fast turn does not
        // leave the menu still scrolling after the dial has stopped.
        while let Ok(command) = crate::INPUT_COMMAND_CHANNEL.try_receive() {
            defmt::debug!("Input command: {:?}", command);
            let commands = host.handle_input_command(command, Instant::now().as_millis());
            send_all(&command_sender, commands);
        }

        // Refusals from the controller: a brew refused on an empty tank, a dose refused with
        // nothing on the scale. The last one wins -- the panel can say one thing at a time, and
        // the newest refusal answers the most recent press.
        let mut refused = None;
        while let Ok(reason) = crate::REFUSAL_CHANNEL.try_receive() {
            refused = Some(reason);
        }
        if let Some(refusal) = refused {
            defmt::info!("Refused: {}", refusal.reason());
            host.set_notice(refusal, Instant::now().as_millis());
        }

        // A button edge, or the 10 ms poll that keeps holds and deadlines moving.
        let sample = match select(
            button_interrupt.wait_for_falling_edge(),
            Timer::after(embassy_time::Duration::from_millis(10)),
        )
        .await
        {
            // The interrupt capture register clears the interrupt and gives the port as it was
            // at the edge.
            Either::First(_) => match expander.read_interrupt_capture().await {
                Ok(captured) => Some((captured & 0xFF) as u8),
                Err(e) => {
                    defmt::error!("Failed to read interrupt capture: {:?}", e);
                    None
                }
            },
            Either::Second(_) => match expander.read_port_a().await {
                Ok(state) => Some(state),
                Err(e) => {
                    defmt::error!("Failed to read button states: {:?}", e);
                    None
                }
            },
        };

        // DIAGNOSTIC, for bringing up the EyeSPI HMI board: every change in what the expander
        // reports, at info level. Remove once the board is up.
        #[cfg(feature = "eyespi-hmi")]
        if let Some(raw_state) = sample
            && last_raw_state != Some(raw_state)
        {
            defmt::info!("Buttons: port A reads 0x{:02x}", raw_state);
            last_raw_state = Some(raw_state);
        }

        let now = Instant::now().as_millis();
        if let Some(raw_state) = sample {
            let buttons = button_set_from_port_a(raw_state);
            host.set_raw_buttons(buttons);
            if let Some(event) = recognizer.update(buttons, now) {
                defmt::debug!("Button event: {:?}", event);
                let commands = host.handle_panel_event(event, now);
                send_all(&command_sender, commands);
            }
        }

        // Every iteration: a long hold reaching its duration, and a provisioning request nothing
        // confirmed, happen with time rather than with a press.
        let commands = host.tick(now);
        send_all(&command_sender, commands);

        // **This panel's free-brew screen is the brewing screen**, shown only while the group
        // reports brewing. So the menu's handover starts the brew, which is exactly what button 5
        // does from idle; the host then seeds free brew from the controller on the edge into
        // brewing, as it does for every other way a shot starts.
        if let Some(ExternalScreen::FreeBrew) = host.take_handover() {
            defmt::info!("Menu: handing over to free brew, starting the brew");
            send_all(
                &command_sender,
                alloc::vec![MachineCommand::StartBrewing(SingleGroupControllerGroups::SingleGroup.as_index())],
            );
        }
        // Kept deliberately: a refusal records a decision, and a menu that refuses silently is a
        // class of field diagnostic that goes quiet.
        if let Some(refusal) = host.take_refusal() {
            defmt::info!("Menu: refused, {}", refusal);
        }

        // Published on change only: a redundant send makes every display's `try_changed()` fire
        // for nothing. Outside the sample block, so a menu closed by the busy guard is published
        // on an iteration with no button sample.
        let menu_after = host.snapshot();
        if menu_after != menu_before {
            if menu_after.state.is_open() != menu_before.state.is_open() {
                defmt::info!("Menu: {}", if menu_after.state.is_open() { "opened" } else { "closed" });
            }
            menu_sender.send(menu_after);
        }

        // The button lights, on the same terms: every iteration, sent only on change. They are a
        // function of the host's state and of the clock -- a fired hold's flash lapses on its own.
        #[cfg(feature = "eyespi-hmi")]
        if let Some(lights) = host.button_lights(Instant::now().as_millis())
            && Some(lights) != lights_published
        {
            lights_sender.send(lights);
            lights_published = Some(lights);
        }
    }
}
