
extern crate alloc;

use alloc::vec::Vec;
use variegated_log::{log_error, log_info, log_warn};
use variegated_controller_types::debug::{name, CheckinDetail, CheckinStatus, DebugEvent};
use embassy_rp::watchdog::Watchdog;
use embassy_sync::blocking_mutex::raw::RawMutex;
use embassy_sync::channel::{Receiver, Sender};
use embassy_sync::mutex::Mutex;
use embassy_sync::pubsub::Publisher;
use embassy_sync::watch;
use embassy_time::{Duration, Instant, Timer, with_timeout};
use heapless::index_map::FnvIndexMap;
use movavg::MovAvg;
use variegated_control_algorithm::pid::{PidCtrl, PidIn, PidOut};
use crate::pump_limit::{self, LimitEngagement};
use crate::pump_transfer::{PumpPidEngagement, PumpPidTransfer};
use variegated_hal::{Boiler, Group, WaterTap, Tank, PeripheralRegistry};
#[cfg(feature = "pwm-steam-valve")]
use variegated_hal::SteamWand;
use variegated_hal::machine_mechanism::dual_boiler_mechanism::{DualBoilerFillMechanism, LevelHold};
use variegated_hal::{ServiceMechanism, ServiceMechanismError};
use variegated_controller_types::ServiceAction;
use variegated_controller_types::{BoilerControlMode, BoilerIndex, BoilerStatus, SteamWandIndex, ValveOpenType, WaterTapIndex, BrewStatus, CommsStatus, Configuration, DutyCycleType, FillConfiguration, FlowRateType, HexadecimalDutyCycleType, InputVolumeType, GroupBrewControlMode, PidParameters, GroupIndex, BrewLimitStatus, GroupStatus, MachineCommand, MachineConfiguration, Output, PumpOutput, RoutineIndex, Status, StorageCommand, WaterLevelType, WaterDispersalPumpStrategy, WaterTapStatus, TankStatus, RoutineParameters, MachineMode, OutputVolumeType};
use variegated_controller_types::MachineDefinition;
use variegated_controller_types::PumpFlowModel;
// `ValveOpenType` is imported unconditionally above: the shared dispatcher names it in
// `set_steam_valve_openness`, which exists in every build even on a machine whose steam
// commands are a refusal.
#[cfg(feature = "pwm-steam-valve")]
use variegated_controller_types::SteamWandStatus;
use crate::command;
use crate::command::pump::{PumpLoopContext, PumpQuantity};
use crate::command::MachineCommandContext;
use crate::command::ConfigurationAccess;
use crate::routine::{RoutineExecutionContext, RoutineRepository};
use variegated_controller_types::DualBoilerSingleGroupControllerBoilers::{BrewBoiler, SteamBoiler};
use variegated_controller_types::SingleGroupControllerGroups::SingleGroup;
use variegated_hal::scale::ScaleConfiguration;
use variegated_timekeeping::TimeKeeper;
use crate::schedule::ScheduleStore;
use crate::settings::SettingsStorage;
use variegated_controller_types::bluetooth::{
    BluetoothAssociations, BluetoothScanStatus,
};
use variegated_controller_types::shot_upload::ShotUploadConfig;
use variegated_controller_types::timezone::TimezoneSetting;
use variegated_controller_types::wifi::StoredWifiCredentials;

// The configuration types, their stored representation, the `effective_*` mode helpers and
// the projection onto `Configuration` live in `crate::dual_boiler_config`, which is ungated
// where this module is not. Re-exported rather than moved-and-repointed so that every
// caller -- the firmware, the menu, the button controller -- keeps naming them here. See
// that module's docs for why the split exists.
pub use crate::dual_boiler_config::{
    DualBoilerSingleGroupConfiguration, DualBoilerSingleGroupEphemeralConfiguration,
    DualBoilerSingleGroupPersistentConfiguration,
};

pub struct DualBoilerSingleGroupController<
    'a,
    ChannelM: RawMutex,
    BoilerM: RawMutex,
    GroupM: RawMutex,
    WaterTapM: RawMutex,
    TankM: RawMutex,
    FillM: RawMutex,
    StorageM: RawMutex + 'static,
    SettingsStoreT: SettingsStorage<DualBoilerSingleGroupPersistentConfiguration> + 'static,
    RoutineRepoT: RoutineRepository + 'static,
    ScheduleStoreT: ScheduleStore + 'static,
    BluetoothStoreT: SettingsStorage<BluetoothAssociations> + 'static,
    WifiStoreT: SettingsStorage<StoredWifiCredentials> + 'static,
    UploadStoreT: SettingsStorage<ShotUploadConfig> + 'static,
    TimezoneStoreT: SettingsStorage<TimezoneSetting> + 'static,
    const N_CHANNEL: usize,
    const N_WATCH: usize,
    const N_SUBS: usize,
    const N_CONFIG_SUBS: usize
> {
    command_channel_receiver: Receiver<'a, ChannelM, MachineCommand, N_CHANNEL>,
    status_channel_sender: Publisher<'a, ChannelM, Status, 1, N_SUBS, 1>,
    configuration_channel_sender: Publisher<'a, ChannelM, Configuration, 1, N_CONFIG_SUBS, 1>,
    storage_command_sender: Sender<'a, ChannelM, StorageCommand, 4>,

    // Hardware components
    brew_boiler: Boiler<'a, BoilerM, N_WATCH>,
    steam_boiler: Boiler<'a, BoilerM, N_WATCH>,
    group: Group<'a, GroupM, N_WATCH>,
    water_tap: WaterTap<'a, WaterTapM, N_WATCH>,
    #[cfg(feature = "pwm-steam-valve")]
    steam_wand: SteamWand,
    tank: Option<Tank<'a, TankM, N_WATCH>>,
    fill_mechanism: Option<DualBoilerFillMechanism<'a, FillM>>,
    service_mechanism: Option<alloc::boxed::Box<dyn ServiceMechanism + 'a>>,
    // The service operation this controller started, if any. The mechanism holds the actuators;
    // this is what the policy and the panel read.
    service_action: Option<ServiceAction>,
    // When a service boiler fill started from the panel counts as full.
    service_level_hold: LevelHold,

    // Control systems
    brew_boiler_pid: PidCtrl<f32>,
    steam_boiler_pid: PidCtrl<f32>,
    pump_pid: PidCtrl<f32>,
    /// Whether `pump_pid` currently owns the pump, and what the pump is running at — see
    /// [`crate::pump_transfer`].
    pump_pid_engagement: PumpPidEngagement,
    /// The limit loop, when one is armed. A second controller against the same actuator,
    /// selected against `pump_pid` by taking the lower output — see [`crate::pump_limit`].
    limit_pid: PidCtrl<f32>,
    limit_engagement: LimitEngagement,
    /// What the last `update_pump` decided about the limit, for the status publisher — which
    /// runs on its own cadence and cannot recompute it. See [`GroupStatus::brew_limit`].
    last_brew_limit: Option<BrewLimitStatus>,
    /// The **resolved** brew target the last `update_group_pump` acted on, for the status
    /// publisher — same reason as `last_brew_limit`, and the same cadence problem.
    ///
    /// This used to be recomputed at publication time as `pump_pid.setpoint`, which is only
    /// written in the closed-loop arms. In `FixedDutyCycle` — this machine's *default*
    /// free-brew mode — that published whatever a previous PID mode had left behind, or
    /// `0.0` since boot, under a `FixedDutyCycle` label. Only `update_group_pump` knows both
    /// the mode and its resolved value, curve evaluation included.
    last_brew_target: Option<variegated_controller_types::BrewControlTarget>,
    last_brew_boiler_output: f32,
    last_steam_boiler_output: f32,

    // Configuration and storage
    configuration_store: &'static Mutex<StorageM, SettingsStoreT>,
    configuration: DualBoilerSingleGroupConfiguration,
    // No `machine_config`, `tank_config`, `brew_boiler_config`, `steam_boiler_config`,
    // `group_config` or `water_tap_config` field. The live values are in `self.configuration`,
    // which the control loop refreshes from flash every pass, and every reader reaches them
    // through `crate::command::ConfigurationAccess`. A copy cloned out at construction would be
    // a snapshot frozen at boot, and a stale copy of a configuration is worse than no copy --
    // it reads like the real thing.
    //
    // The first two of those went years ago for this reason. The other four outlasted them and
    // were worse: they fed the empty-tank interlock, the over-temperature and over-pressure
    // clamps and the dry-fire check, so three independent safety systems were reading boot
    // defaults while a comment two lines above claimed flash would override them.

    // Component-based state tracking
    brew_boiler_enabled: bool,
    steam_boiler_enabled: bool,
    group_brewing: bool,
    water_tap_dispensing: bool,

    // Routine execution
    routine_repository: &'static Mutex<StorageM, RoutineRepoT>,
    current_routine: Option<RoutineExecutionContext<u8, DualBoilerSingleGroupConfiguration>>,

    // Shot logging
    shot_logger: crate::shot_log::ShotLogger,
    previous_routine_step: Option<usize>,
    shot_log_sender: Option<Sender<'a, ChannelM, variegated_controller_types::ShotLog, 2>>,
    /// Annotations waiting to be stamped onto the next shot.
    ///
    /// RAM only, and cleared in full when a shot ends. Beans and grind carry over to the
    /// next shot no more than the dose does: leaving any of them set would silently label
    /// tomorrow's shots with today's coffee, and a wrong label is worse than none.
    pending_annotations: variegated_controller_types::ShotAnnotations,
    /// Where a request that has to touch the card goes.
    ///
    /// `None` on a machine without shot-log storage, in which case such commands are
    /// refused rather than dropped. The storage layer lives on core 1 behind a task --
    /// the card shares the display's SPI bus -- so the controller cannot service these
    /// itself and must hand them across.
    ///
    /// Routed through the controller rather than intercepted in the comms transceiver so
    /// that a `MachineCommand` has exactly one interpreter. Intercepting at the
    /// transceiver would give the same command two different paths depending on whether
    /// it arrived over HTTP or over the debug channel, and the debug one would go on
    /// being refused.
    shot_log_query_sender:
        Option<Sender<'a, ChannelM, crate::shot_log_query::ShotLogQuery, 1>>,
    /// Whether an SD card is inserted, or `None` when this build has no SD storage.
    ///
    /// An atomic rather than a channel: presence is known by the storage task on core 1,
    /// `Status` is built here on core 0, and this is read on the publish path, which
    /// cannot await. One writer, one reader, one bool -- and a lost update corrects
    /// itself on the next publish a few milliseconds later, so `Relaxed` is enough;
    /// nothing else is ordered against it.
    ///
    /// The `Option` is the same `Option` that reaches `Status`, mapped straight through
    /// rather than translated, so there is only one place that decides what "no SD
    /// storage" means.
    sd_card_present: Option<&'a core::sync::atomic::AtomicBool>,

    // Schedule store
    schedule_store: &'static Mutex<StorageM, ScheduleStoreT>,

    // Bluetooth peripheral associations.
    //
    // Its own store, at its own flash range, rather than a field on the persistent
    // configuration. These blobs are postcard with a CRC and no version, so appending a
    // field to the configuration would make every previously stored copy fail to
    // deserialize and silently fall back to `Default` -- a factory reset of every boiler
    // and PID setting on the first boot after the upgrade.
    bluetooth_store: crate::settings::LockedStore<'static, StorageM, BluetoothStoreT>,
    // Kept in RAM because it is read on every configuration assembly and written only
    // when the user changes something. The store's own cache would serve, but taking its
    // lock on the publish path would make a configuration publish contend with a flash
    // write.
    bluetooth_associations: BluetoothAssociations,
    bluetooth_scan_sender: Option<Sender<'a, ChannelM, u16, 2>>,
    /// Where a refusal goes for a panel to announce. See `MachineCommandContext::note_refusal`.
    refusal_sender: Option<Sender<'a, ChannelM, crate::command::shot::RefusalReason, 2>>,
    bluetooth_status: BluetoothScanStatus,
    /// Set when something folded into `Configuration` *after* the comparison in
    /// [`Self::publish_configuration_if_changed`] has changed.
    ///
    /// That comparison is on `DualBoilerSingleGroupConfiguration`, which holds the persistent
    /// and ephemeral machine configuration and nothing else.
    /// [`Self::create_general_configuration`] then folds in three more things that live in
    /// stores of their own -- the schedules, the Bluetooth associations and the shot-upload
    /// view -- and a change to any of them is therefore invisible to that comparison. Without
    /// this flag such a change reached the browser only when the ten-second periodic publish
    /// came round.
    ///
    /// **One flag for all of them rather than one each.** The condition they share is "the
    /// published configuration is stale for a reason the comparison cannot see", and a flag
    /// per field is one more chance to add a fourth field and forget. It was
    /// `bluetooth_publish_pending` when the associations were the only such field.
    configuration_publish_pending: bool,
    // When the current scan should be considered over even if the comms processor never
    // says so. Without it a comms reset mid-scan would leave `scanning` latched true and
    // the UI's scan button disabled until the next reboot.
    bluetooth_scan_deadline: Option<Instant>,

    // Wi-Fi credentials, at their own key in the settings flash range.
    //
    // A key rather than a field on the persistent configuration, for the reason given on
    // `bluetooth_store` above -- appending to that blob is a factory reset.
    wifi_store: crate::settings::LockedStore<'static, StorageM, WifiStoreT>,
    // Kept in RAM for the same reason the association list is: this is the only reader and
    // writer, so re-reading the store could only ever return what is already in hand.
    wifi_credentials: StoredWifiCredentials,
    // Unlike the association list, credentials do *not* ride on the `Configuration`
    // publish -- `Configuration` is what the browser receives and a password has no
    // business on that path -- so a change here has to announce itself.
    wifi_publish_pending: bool,
    // Where an accepted provisioning-window request goes, carrying the duration in
    // milliseconds; zero means close. `None` on a machine whose comms processor is not
    // wired for it, in which case requests are refused rather than silently dropped.
    wifi_provisioning_sender: Option<Sender<'a, ChannelM, u32, 2>>,
    // Where `IdentifyMachine` goes, carrying the instant it was handled.
    //
    // A `Watch` rather than a channel, unlike `wifi_provisioning_sender` directly above: this
    // machine can have both display tasks built, only the latest request matters, and a second
    // Identify arriving mid-flash should extend it rather than queue behind it.
    //
    // An `Instant` rather than a unit so the flash is anchored to when the command was
    // *handled*, not to when a display noticed -- and so the value genuinely changes, which is
    // what `Receiver::try_changed` keys off.
    //
    // `None` on a machine with no display wired for it, in which case Identify does nothing,
    // which the Improv spec explicitly allows.
    identify_publisher: Option<watch::Sender<'a, ChannelM, Instant, 2>>,
    // Where the running service operation goes, for the panel's service screen. A `Watch` for
    // the reason `identify_publisher` is one. `None` on a machine with no panel wired for it.
    service_action_publisher: Option<
        watch::Sender<'a, ChannelM, Option<ServiceAction>, { command::service::SERVICE_ACTION_WATCH_RECEIVERS }>,
    >,
    // Raised by `AppDebugOp::ClearWifiCredentials`, which reaches this processor's debug task
    // rather than the command channel -- it is not a machine command, so it has no route into
    // `handle_command` and is polled in the task loop instead.
    //
    // A `Signal` rather than a channel because the request carries no payload and has no
    // ordering to preserve: two clears in a row are one clear. Mirrors
    // `interlock_enabled_signal`'s shape, which is the other `&'static Signal` here.
    clear_wifi_credentials_signal: &'static embassy_sync::signal::Signal<
        embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex,
        (),
    >,
    // Where credentials go for the transceiver to put on the link. A `Watch` rather than a
    // channel because only the latest value matters and a receiver that missed an
    // intermediate one has missed nothing.
    wifi_credentials_publisher: Option<embassy_sync::watch::Sender<'a, ChannelM, StoredWifiCredentials, 2>>,

    // Where finished shot logs are uploaded, at its own key in the settings flash range.
    //
    // Same shape as the Wi-Fi trio directly above and for the same three reasons: a key
    // rather than a field on the persistent configuration (appending to that blob is a
    // factory reset); held in RAM because this is its only reader and writer; and published
    // on its own rather than riding the `Configuration` push, because the token is a secret
    // and `Configuration` is what the browser receives.
    //
    // The comms processor has no flash, so this is the only copy on the machine.
    shot_upload_store: crate::settings::LockedStore<'static, StorageM, UploadStoreT>,
    shot_upload_config: ShotUploadConfig,
    timezone_store: crate::settings::LockedStore<'static, StorageM, TimezoneStoreT>,
    /// The machine's timezone, as stored. Applied to the `TimeKeeper` at boot and on change.
    ///
    /// Kept in RAM beside the store for `bluetooth_associations`' reason: it is read on every
    /// configuration assembly and written only when the user changes it, and taking the
    /// store's lock on the publish path would put a configuration publish behind a flash write.
    timezone: TimezoneSetting,
    shot_upload_publish_pending: bool,
    // Where the config goes for the transceiver to put on the link. A `Watch` for the same
    // reason as `wifi_credentials_publisher`: only the latest value matters.
    shot_upload_config_publisher: Option<embassy_sync::watch::Sender<'a, ChannelM, ShotUploadConfig, 2>>,

    // Status tracking
    previous_status: Option<Status>,
    brew_temperature_movavg: MovAvg<f32, f32, 10>,
    steam_temperature_movavg: MovAvg<f32, f32, 10>,
    brew_start_time: Option<Instant>,
    brew_start_input_volume: Option<InputVolumeType>,
    accumulated_extracted_solids: Option<f32>,
    last_extraction_time: Option<Instant>,
    previous_brew: Option<crate::PreviousBrewInfo>,
    curve_start_time: Option<Instant>,
    comms_status: Option<CommsStatus>,
    comms_status_received_instant: Option<Instant>,
    peripheral_registry: &'a PeripheralRegistry<'a>,
    /// What this machine declares it can sense.
    ///
    /// Needed here, and not only by the transceiver that ships it to clients, because a
    /// routine's prerequisites are capabilities and this is the only place that says which
    /// peripheral provides which. `peripheral_registry` answers *is it connected*;
    /// this answers *what is it for*, and a prerequisite check needs both.
    machine_definition: &'a MachineDefinition,
    /// Since when a running routine's prerequisites have been unmet, if they are.
    ///
    /// `None` while everything the routine needs is present. See
    /// [`PREREQUISITE_LOSS_GRACE`] for why a running routine is not abandoned the instant
    /// this becomes `Some`.
    prerequisite_lost_since: Option<Instant>,
    watchdog: Option<Watchdog>,

    // Heating element coordination signals
    interlock_enabled_signal: &'static embassy_sync::signal::Signal<embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex, bool>,
    contention_strategy_signal: &'static embassy_sync::signal::Signal<embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex, variegated_controller_types::HeatingElementContentionStrategy>,

    // Shot state tracking. The detection itself lives in `variegated-controller-types`
    // rather than here, because this crate cannot be built for the host and the thresholds
    // it uses are only defensible when they can be replayed against recorded shots.
    shot_state: crate::ShotStateTracker,
    input_volume_at_first_drop: Option<InputVolumeType>,

    /// Input flow estimated from the pump model and corrected against the flowmeter's exact
    /// cumulative count, rather than differenced out of it.
    ///
    /// Out here for the same reason `shot_state` is, and it is the same reason twice: its
    /// constants are only defensible if they can be replayed against recorded shots, and this
    /// crate cannot be built for a host.
    input_flow_estimator: crate::FlowEstimator,
    /// What the estimator said on the last pass, for `send_status` to publish.
    ///
    /// Remembered rather than recomputed there, so the value on the wire is the one the loop
    /// actually saw this tick. `None` is "no estimate", never "no flow".
    last_fused_input_flow_rate: Option<FlowRateType>,

    /// Whether the currently open shot log was opened by `start_brewing` rather than by a
    /// routine. Only that kind is closed by `stop_brewing`; see `finish_manual_shot_log`.
    manual_shot_active: bool,

    /// When the finished shot's yield may be read, if one is waiting.
    ///
    /// Armed at brew stop and checked on every pass of the loop. See
    /// [`crate::shot_log::SETTLE_MILLIS`] for why the wait exists and
    /// `MachineCommandContext::complete_pending_settle` for why it is polled rather than
    /// awaited.
    pending_settle: Option<Instant>,

    /// `input_volume_at_first_drop` as it stood when brewing stopped.
    ///
    /// The live field is cleared at brew stop, but the settle read happens two seconds later
    /// and needs it: on a machine with no scale, output volume is the input volume accrued
    /// since first drop, and that is the only thing left to compute it from.
    settle_input_volume_at_first_drop: Option<InputVolumeType>,

    /// Where this loop reports its own health. See [`Self::with_checkin`].
    checkin: variegated_checkin::CheckinHandle,
}

impl<
    'a,
    ChannelM: RawMutex,
    BoilerM: RawMutex,
    GroupM: RawMutex,
    WaterTapM: RawMutex,
    TankM: RawMutex,
    FillM: RawMutex,
    StorageM: RawMutex + 'static,
    SettingsStoreT: SettingsStorage<DualBoilerSingleGroupPersistentConfiguration>,
    RoutineRepoT: RoutineRepository,
    ScheduleStoreT: ScheduleStore,
    BluetoothStoreT: SettingsStorage<BluetoothAssociations>,
    WifiStoreT: SettingsStorage<StoredWifiCredentials>,
    UploadStoreT: SettingsStorage<ShotUploadConfig>,
    TimezoneStoreT: SettingsStorage<TimezoneSetting>,
    const N_CHANNEL: usize,
    const N_WATCH: usize,
    const N_SUBS: usize,
    const N_CONFIG_SUBS: usize
> DualBoilerSingleGroupController<'a, ChannelM, BoilerM, GroupM, WaterTapM, TankM, FillM, StorageM, SettingsStoreT, RoutineRepoT, ScheduleStoreT, BluetoothStoreT, WifiStoreT, UploadStoreT, TimezoneStoreT, N_CHANNEL, N_WATCH, N_SUBS, N_CONFIG_SUBS> {
/*    fn current_configuration(&self) -> DualBoilerSingleGroupConfiguration {
        DualBoilerSingleGroupConfiguration {
            persistent: self.persistent_configuration.clone(),
            ephemeral: self.ephemeral_configuration.clone(),
        }
    }*/

    pub fn new(
        command_channel_receiver: Receiver<'a, ChannelM, MachineCommand, N_CHANNEL>,
        status_channel_sender: Publisher<'a, ChannelM, Status, 1, N_SUBS, 1>,
        configuration_channel_sender: Publisher<'a, ChannelM, Configuration, 1, N_CONFIG_SUBS, 1>,
        storage_command_sender: Sender<'a, ChannelM, StorageCommand, 4>,
        brew_boiler: Boiler<'a, BoilerM, N_WATCH>,
        steam_boiler: Boiler<'a, BoilerM, N_WATCH>,
        group: Group<'a, GroupM, N_WATCH>,
        water_tap: WaterTap<'a, WaterTapM, N_WATCH>,
        #[cfg(feature = "pwm-steam-valve")]
        mut steam_wand: SteamWand,
        tank: Option<Tank<'a, TankM, N_WATCH>>,
        fill_mechanism: Option<DualBoilerFillMechanism<'a, FillM>>,
        settings_store: &'static Mutex<StorageM, SettingsStoreT>,
        routine_repository: &'static Mutex<StorageM, RoutineRepoT>,
        schedule_store: &'static Mutex<StorageM, ScheduleStoreT>,
        bluetooth_store: &'static Mutex<StorageM, BluetoothStoreT>,
        // Where an accepted `ScanForBluetoothPeripherals` goes, carrying the duration in
        // milliseconds. `None` on a machine whose comms processor is not wired for it, in
        // which case scan requests are refused rather than silently dropped.
        bluetooth_scan_sender: Option<Sender<'a, ChannelM, u16, 2>>,
        // Where a refused water operation goes, for a panel to say so. `None` on a machine
        // with no display, which is then exactly as silent as every machine was before this.
        refusal_sender: Option<Sender<'a, ChannelM, crate::command::shot::RefusalReason, 2>>,
        wifi_store: &'static Mutex<StorageM, WifiStoreT>,
        // Where an accepted `OpenWifiProvisioningWindow` goes, carrying the duration in
        // milliseconds; zero means close. `None` on a machine whose comms processor is not
        // wired for it, in which case requests are refused rather than silently dropped.
        wifi_provisioning_sender: Option<Sender<'a, ChannelM, u32, 2>>,
        // Where credentials go for the transceiver to put on the link. `None` on a machine
        // with no comms processor.
        wifi_credentials_publisher: Option<embassy_sync::watch::Sender<'a, ChannelM, StoredWifiCredentials, 2>>,
        shot_upload_store: &'static Mutex<StorageM, UploadStoreT>,
        timezone_store: &'static Mutex<StorageM, TimezoneStoreT>,
        // Where the shot-log upload config goes for the transceiver to put on the link.
        // `None` on a machine with no comms processor -- which is also a machine that
        // cannot upload anything, so the config is stored and simply never acted on.
        shot_upload_config_publisher: Option<embassy_sync::watch::Sender<'a, ChannelM, ShotUploadConfig, 2>>,
        peripheral_registry: &'a PeripheralRegistry<'a>,
        machine_definition: &'a MachineDefinition,
        // This machine's fitted pump constants. Per machine rather than per pump: see
        // `PumpFlowModel`.
        pump_flow_model: PumpFlowModel,
        watchdog: Option<Watchdog>,
        interlock_enabled_signal: &'static embassy_sync::signal::Signal<embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex, bool>,
        contention_strategy_signal: &'static embassy_sync::signal::Signal<embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex, variegated_controller_types::HeatingElementContentionStrategy>,
        shot_log_sender: Option<Sender<'a, ChannelM, variegated_controller_types::ShotLog, 2>>,
        // `None` on any build without SD storage, which is what makes
        // `Status::sd_card_present` report "not supported" rather than "no card". The
        // controller itself stays feature-agnostic: `variegated-controller-lib` has no
        // `sd-card-storage` feature on the status-building path, and giving it one would
        // put a `cfg` in the middle of `Status` assembly for a fact the example already
        // knows.
        sd_card_present: Option<&'a core::sync::atomic::AtomicBool>,
        // Where `SetShotAnnotations` goes. `None` on a machine without shot-log storage,
        // which refuses the command rather than accepting it into a void.
        shot_log_query_sender: Option<
            Sender<'a, ChannelM, crate::shot_log_query::ShotLogQuery, 1>,
        >,
        // Where `IdentifyMachine` goes. `None` on a machine with no display to flash.
        identify_publisher: Option<watch::Sender<'a, ChannelM, Instant, 2>>,
        // What carries out `SetServiceAction`. `None` refuses every service operation.
        service_mechanism: Option<alloc::boxed::Box<dyn ServiceMechanism + 'a>>,
        // Where the running service operation goes. `None` on a machine with no panel for it.
        service_action_publisher: Option<
            watch::Sender<'a, ChannelM, Option<ServiceAction>, { command::service::SERVICE_ACTION_WATCH_RECEIVERS }>,
        >,
        // Raised by the debug op that forgets the stored network. Not an `Option`, unlike its
        // neighbours: every machine has a credential store, so there is no machine for which
        // this does not apply.
        clear_wifi_credentials_signal: &'static embassy_sync::signal::Signal<
            embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex,
            (),
        >,
    ) -> Self {
        // No configuration is cloned out here any more. The comment that used to sit on those
        // clones said they "will be overridden when the persistent config is loaded from
        // flash", and that was simply false: the flash load writes `self.configuration`, which
        // these copies were never refreshed from. Everything reads the live value now.

        // Initialize steam wand from ephemeral configuration
        #[cfg(feature = "pwm-steam-valve")]
        {
            let default_config = DualBoilerSingleGroupEphemeralConfiguration::default();
            let initial_valve_openness = default_config.steam_wand_control_state.valve_openness;
            let _ = steam_wand.set_steam_valve_openness(initial_valve_openness);
        }

        Self {
            command_channel_receiver,
            status_channel_sender,
            configuration_channel_sender,
            storage_command_sender,
            brew_boiler,
            steam_boiler,
            group,
            water_tap,
            #[cfg(feature = "pwm-steam-valve")]
            steam_wand,
            tank,
            fill_mechanism,
            brew_boiler_pid: super::limited_pid(),
            steam_boiler_pid: super::limited_pid(),
            // 0-255, not 0-100: the pump PID computes on the pump's own scale.
            pump_pid: super::hexadecimal_limited_pid(),
            // Same clamps as the main loop: it drives the same actuator on the same scale,
            // and is only ever holding a different quantity.
            limit_pid: super::hexadecimal_limited_pid(),
            pump_pid_engagement: PumpPidEngagement::new(),
            limit_engagement: LimitEngagement::new(),
            last_brew_limit: None,
            last_brew_target: None,
            last_brew_boiler_output: 0.0,
            last_steam_boiler_output: 0.0,
            configuration_store: settings_store,
            configuration: DualBoilerSingleGroupConfiguration::default(),
//            persistent_configuration: DualBoilerSingleGroupPersistentConfiguration::default(),
//            ephemeral_configuration: DualBoilerSingleGroupEphemeralConfiguration::default(),
            brew_boiler_enabled: true,
            steam_boiler_enabled: true,
            group_brewing: false,
            water_tap_dispensing: false,
            routine_repository,
            schedule_store,
            // Wrapped in `LockedStore` because this machine reaches its stores through a
            // mutex, where the single-boiler owns them. That wrapper is the whole of the
            // difference between the two machines' `save_*` methods, which are now one set on
            // `crate::command::MachineCommandContext`.
            bluetooth_store: crate::settings::LockedStore(bluetooth_store),
            bluetooth_associations: BluetoothAssociations::default(),
            bluetooth_scan_sender,
            refusal_sender,
            bluetooth_status: BluetoothScanStatus::default(),
            configuration_publish_pending: false,
            bluetooth_scan_deadline: None,
            wifi_store: crate::settings::LockedStore(wifi_store),
            wifi_credentials: StoredWifiCredentials::default(),
            wifi_publish_pending: false,
            wifi_provisioning_sender,
            identify_publisher,
            service_mechanism,
            service_action: None,
            service_level_hold: LevelHold::new(),
            service_action_publisher,
            clear_wifi_credentials_signal,
            wifi_credentials_publisher,
            shot_upload_store: crate::settings::LockedStore(shot_upload_store),
            shot_upload_config: ShotUploadConfig::default(),
            shot_upload_publish_pending: false,
            timezone_store: crate::settings::LockedStore(timezone_store),
            timezone: TimezoneSetting::default(),
            shot_upload_config_publisher,
            current_routine: None,
            shot_logger: crate::shot_log::ShotLogger::new(),
            previous_routine_step: None,
            shot_log_sender,
            pending_annotations: variegated_controller_types::ShotAnnotations::new(),
            shot_log_query_sender,
            sd_card_present,
            previous_status: None,
            brew_temperature_movavg: MovAvg::default(),
            steam_temperature_movavg: MovAvg::default(),
            brew_start_time: None,
            brew_start_input_volume: None,
            accumulated_extracted_solids: None,
            last_extraction_time: None,
            previous_brew: None,
            curve_start_time: None,
            comms_status: None,
            comms_status_received_instant: None,
            peripheral_registry,
            machine_definition,
            prerequisite_lost_since: None,
            watchdog,
            interlock_enabled_signal,
            contention_strategy_signal,

            // Shot state tracking initialization
            shot_state: crate::ShotStateTracker::new(),
            input_volume_at_first_drop: None,
            input_flow_estimator: crate::FlowEstimator::new(pump_flow_model),
            last_fused_input_flow_rate: None,
            manual_shot_active: false,
            pending_settle: None,
            settle_input_volume_at_first_drop: None,
            checkin: variegated_checkin::CheckinHandle::none(),
        }
    }

    /// Report this loop's health into a check-in slot.
    ///
    /// Not an `Option`: [`variegated_checkin::CheckinHandle::none`] points at a slot nothing
    /// reads, so an unwired controller runs the same code with no branch. A caller that sets
    /// this must **not** also wrap `task()` in `variegated_checkin::watch` -- one writer per
    /// slot, and this reports strictly more than the wrapper would.
    pub fn with_checkin(mut self, checkin: variegated_checkin::CheckinHandle) -> Self {
        self.checkin = checkin;
        self
    }

    /// Record what a scale currently reads as the dose for the next shot.
    ///
    /// Refuses rather than guesses when the named scale has nothing to say. A scale that
    /// has never reported and a scale that is disconnected both come back `None` here,
    /// and both mean the same thing to the user: press the button again once the scale
    /// is talking. Writing a `0.0` dose instead would be indistinguishable, in the stored
    /// record, from a shot genuinely pulled with an empty basket.
    ///
    /// Not async, and it does not tare. The weight is whatever the scale reads at the
    /// moment the button is pressed, which is what "put the basket on and tag it" means;
    /// a tare here would zero the scale the user just balanced.

    async fn create_general_configuration(&mut self) -> Configuration {
        // Use the From trait to convert persistent config to Configuration
        // This eliminates ~80 lines of manual field mapping!
        let mut configuration: Configuration = (&self.configuration.persistent).into();

        // Override with runtime ephemeral state where needed
        // Group brew control state comes from ephemeral (current state)
        if let Some(group_config) = configuration.group_configurations.get_mut(&SingleGroup.as_index()) {
            group_config.brew_control_state = self.configuration.ephemeral.group_brew_control_state;
        }

        // Steam wand valve openness comes from ephemeral (current state)
        #[cfg(feature = "pwm-steam-valve")]
        {
            if let Some(steam_wand_config) = configuration.steam_wand_configurations.get_mut(&0) {
                steam_wand_config.openness = Some(self.configuration.ephemeral.steam_wand_control_state.valve_openness);
            }
        }

        // Load schedules with timeout to avoid blocking if optimization is running
        configuration.schedules = match with_timeout(Duration::from_millis(100), self.schedule_store.lock()).await {
            Ok(mut store) => store.get_schedules().await.cloned().collect(),
            Err(_) => {
                log_warn!("Failed to acquire schedule_store lock for configuration (timeout)");
                Vec::new()
            }
        };

        // From the RAM copy, not the store: this runs on the publish path, and taking the
        // store's lock here would put a configuration publish behind a flash write.
        configuration.bluetooth_peripherals = self.bluetooth_associations.0.clone();
        // Same, and note the type conversion is where the token gets dropped -- `From`
        // reduces it to `token_set: bool`, so there is no path from here to the browser
        // carrying the secret even if someone later assigns the whole config by mistake.
        configuration.shot_upload = (&self.shot_upload_config).into();
        // From the RAM copy for the same reason as the two above.
        configuration.timezone = self.timezone.clone();

        configuration
    }

    // The four `save_*` methods and `clear_wifi_credentials` were here, and were identical to
    // the single-boiler's down to the comments -- the only difference was that this machine
    // locks its stores where that one owns them. They are now provided methods on
    // `crate::command::MachineCommandContext`, over the `LockedStore`/`OwnedStore` sinks that
    // name exactly that difference.

    pub async fn task(&mut self) {
        let mut last_pid_update = Instant::now();
        let mut last_published_configuration = self.configuration.clone();
        let mut last_configuration_publish = Instant::now();

        // Once, before the loop. Unlike the machine configuration, which is re-read every
        // tick because it is cheap and the store owns the cache, this is the only reader
        // and writer of the association list -- so loading it repeatedly would be work
        // that could only ever return what is already in hand.
        self.bluetooth_associations = match self.bluetooth_store.0.lock().await.load_settings().await {
            Ok(associations) => associations,
            Err(_) => {
                log_warn!("Failed to load Bluetooth associations; starting with none");
                BluetoothAssociations::default()
            }
        };
        log_info!("Loaded {} Bluetooth associations", self.bluetooth_associations.0.len());
        // The comms processor asks for these itself at boot, but it has no way to know
        // whether this processor was simply slow to answer, so publish once regardless.
        self.configuration_publish_pending = true;

        // Once, before the loop, for the same reason as the association list above.
        self.wifi_credentials = match self.wifi_store.0.lock().await.load_settings().await {
            Ok(credentials) => credentials,
            Err(_) => {
                log_warn!("Failed to load Wi-Fi credentials; starting with none");
                StoredWifiCredentials::default()
            }
        };
        // Logged as configured-or-not, never as a value. The SSID alone would be harmless,
        // but a log line that prints half a credential is one edit away from printing all
        // of it.
        log_info!(
            "Wi-Fi credentials: {}",
            if self.wifi_credentials.0.is_some() { "configured" } else { "none stored" }
        );
        self.wifi_publish_pending = true;

        // Once, before the loop, for the same reason as the two stores above.
        self.shot_upload_config = match self.shot_upload_store.0.lock().await.load_settings().await {
            Ok(config) => config,
            Err(_) => {
                log_warn!("Failed to load shot upload config; uploads disabled");
                ShotUploadConfig::default()
            }
        };
        // The endpoint is safe to log and is the field you need when uploads go somewhere
        // unexpected; the token is reported only as present-or-not. `ShotUploadConfig`'s
        // own `Debug` elides it, but this path formats the fields itself, so it has to
        // make the same choice explicitly.
        log_info!(
            "Shot upload: endpoint {}, token {}",
            if self.shot_upload_config.endpoint.is_some() { "configured" } else { "none stored" },
            if self.shot_upload_config.token.is_some() { "configured" } else { "none stored" }
        );
        self.shot_upload_publish_pending = true;
        // Explicitly, rather than relying on the association load above having already set it.
        // That is true today -- this whole prologue is straight-line before the loop -- but it
        // is not a property either block states, and the failure it would produce is a stored
        // endpoint the settings panel never shows.
        self.configuration_publish_pending = true;

        // The stored zone, into RAM only. The `TimeKeeper` was already told in `main`, before
        // any task was spawned, because the scheduler and this controller start together and a
        // scheduler tick taken before this point would be a tick in the wrong zone.
        self.timezone = match self.timezone_store.0.lock().await.load_settings().await {
            Ok(setting) => setting,
            Err(_) => {
                log_warn!("Failed to load timezone; assuming UTC");
                TimezoneSetting::default()
            }
        };

        loop {
            // A scan the comms processor never reported the end of -- because it reset,
            // or the link dropped mid-scan. Latching `scanning` true would disable the
            // UI's scan button until the next reboot, so time it out here rather than
            // trusting a message that may not arrive.
            if let Some(deadline) = self.bluetooth_scan_deadline {
                if Instant::now() >= deadline {
                    log_warn!("Bluetooth scan timed out without a result from the comms processor");
                    self.bluetooth_scan_deadline = None;
                    self.bluetooth_status.scanning = false;
                }
            }

            // What this pass will report, downgraded as it goes. Starts clean and only ever
            // gets worse within a pass, so the order of the checks below does not matter --
            // and it is recomputed from scratch each pass, so a condition that clears is
            // reported as cleared on the next tick rather than latching.
            let mut health = CheckinStatus::Good;

            // Try to load settings with timeout to avoid blocking if optimization is running
            self.configuration.persistent = match with_timeout(Duration::from_millis(100), self.configuration_store.lock()).await {
                Ok(mut store) => match store.load_settings().await {
                    Ok(settings) => settings,
                    Err(_) => {
                        // Substituting a `Default` is this loop continuing to run on a
                        // configuration the operator did not choose. It is survivable --
                        // which is why it is a warning and not an error -- but it is the
                        // difference between a machine that is set up and one that looks
                        // set up, and until now it said so only in a log line.
                        health = CheckinStatus::Warning(CheckinDetail::Degraded);
                        Default::default()
                    }
                },
                Err(_) => {
                    // The store is busy -- `optimize_storage` holds this lock across a
                    // flash erase. Reported rather than silently kept, because the machine
                    // is now running on a snapshot rather than on what is stored, and if
                    // the lock is *never* released this is the only place that would say so.
                    health = CheckinStatus::Warning(CheckinDetail::ResourceUnavailable);
                    // If we can't acquire the lock, keep current configuration
                    self.configuration.persistent.clone()
                }
            };

            // Initialize hardware signals with current configuration (only on first iteration)
            if last_pid_update == Instant::now() {
                self.interlock_enabled_signal.signal(self.configuration.persistent.machine.heating_element_interlock);
                self.contention_strategy_signal.signal(self.configuration.persistent.heating_element_contention_strategy);
            }

            last_published_configuration = self.publish_configuration_if_changed(last_published_configuration).await;

            // The debug op that forgets the stored network.
            //
            // Polled here rather than handled in `handle_command`, because it is deliberately
            // not a `MachineCommand`: forgetting a network is something a developer does to a
            // bench, not something a user does to a machine, so it has no business in the
            // palette every client shares.
            //
            // `try_take` rather than `wait`: this loop must keep running the boilers.
            if self.clear_wifi_credentials_signal.try_take().is_some() {
                self.clear_wifi_credentials().await;
            }

            // Handle incoming commands
            while !self.command_channel_receiver.is_empty() {
                let command = self.command_channel_receiver.try_receive();
                if let Ok(command) = command {
                    self.handle_command(command).await;
                    last_published_configuration = self.publish_configuration_if_changed(last_published_configuration).await;
                }
            }

            // Record a shot log sample.
            //
            // Outside the routine block below, and that placement is the whole of what made
            // manual brews unlogged: `record_sample` needs nothing but a `Status`, and
            // no-ops when no log is open, but sitting inside `if let Some(routine)` it could
            // only ever run for a routine. Routine *events* stay inside, because those
            // genuinely need the routine.
            if let Some(status) = self.previous_status.as_ref() {
                self.shot_logger.record_sample(status);
            }

            // The second half of finishing a shot: read the yield once the drips have
            // landed, stamp it on the log and send it.
            //
            // Here rather than in `stop_brewing` because this loop is the only thing feeding
            // the watchdog, and a two-second await inside brew-stop would freeze the PID for
            // twenty passes. A no-op on every tick but the one where a settle comes due.
            self.complete_pending_settle(false).await;

            // A running routine whose prerequisites have gone away.
            //
            // Debounced rather than immediate: BLE re-association is owned by the comms
            // processor and a link that merely blips must not cost a shot. See
            // `PREREQUISITE_LOSS_GRACE`. Checked before the step below, so a routine that has
            // lost what it needs does not take one more step on stale readings.
            if self.current_routine.is_some() {
                let peripherals = self.peripheral_registry.get_peripheral_status();
                let missing = self
                    .current_routine
                    .as_ref()
                    .and_then(|routine| {
                        crate::routine_prerequisites::unmet_prerequisites(
                            &routine.routine.prerequisites,
                            self.machine_definition,
                            &peripherals,
                        )
                        .next()
                        .copied()
                    });

                match (missing, self.prerequisite_lost_since) {
                    (None, _) => self.prerequisite_lost_since = None,
                    (Some(_), None) => self.prerequisite_lost_since = Some(Instant::now()),
                    (Some(missing), Some(since)) => {
                        if since.elapsed() >= crate::routine_prerequisites::PREREQUISITE_LOSS_GRACE
                        {
                            log_warn!(
                                "Abandoning routine: {:?} has been unavailable for {} ms",
                                missing.capability,
                                since.elapsed().as_millis()
                            );
                            // The cancel path, not the finished one: it runs `finally`, stops
                            // brewing and the tap, and restores the saved configuration.
                            self.handle_routine_exit(true).await;
                            self.prerequisite_lost_since = None;
                        }
                    }
                }
            }

            // Handle routine execution
            if let Some(routine) = &mut self.current_routine {
                if routine.finished_executing {
                    self.handle_routine_exit(false).await;
                } else if let Some(status) = self.previous_status.as_ref() {
                    // Detect and record step transitions
                    if routine.current_step != self.previous_routine_step {
                        if let Some(current_step) = routine.current_step {
                            use variegated_controller_types::RoutineEvent;
                            let event = RoutineEvent {
                                timestamp_millis: self.shot_logger.current_log()
                                    .and_then(|log| log.samples.last())
                                    .map(|s| s.timestamp_millis)
                                    .unwrap_or(0),
                                // Narrowed at the wire boundary. `current_step` stays a
                                // `usize` because it indexes `steps` below; the log
                                // carries a `u32` because `usize` cannot be described to
                                // the schema exporter unambiguously.
                                from_step: self.previous_routine_step.map(|step| step as u32),
                                to_step: current_step as u32,
                                exit_condition_description: None,
                                step_description: routine.routine.steps.get(current_step)
                                    .and_then(|s| s.description.clone()),
                            };
                            self.shot_logger.record_routine_event(event);
                            self.previous_routine_step = Some(current_step);
                        }
                    }

                    // Execute routine step commands
                    for command in routine.step(status, None) {
                        self.handle_command(command).await;
                    }
                }
            }

            // Service operations, before the control loops: a machine switched On this pass must
            // not heat or brew with an operation still holding the actuators.
            self.supervise_service_action().await;
            self.update_service_boiler_fill_operation().await;

            let next_pid_update = Instant::now();
            let delta_t = (next_pid_update - last_pid_update).as_millis() as f32;
            last_pid_update = next_pid_update;

            // Update control loops
            let brew_boiler_output = self.update_brew_boiler(delta_t).await;
            let steam_boiler_output = self.update_steam_boiler(delta_t).await;
            let pump_output = self.update_group_pump(delta_t).await;
            let _water_tap_output = self.update_water_tap(delta_t).await;

            // Update filling logic
            self.update_service_boiler_filling().await;

            // Estimate input flow before the shot state is updated, so both look at one tick's
            // readings. The counter's cumulative total is read here rather than its rate: the
            // total is exact and lag-free, and the rate is the 900 ms boxcar this exists to
            // get ahead of.
            let volume_reading = self.group.get_input_volume_reading();
            self.last_fused_input_flow_rate = self.input_flow_estimator.update(
                next_pid_update.as_millis(),
                crate::FlowEstimatorInputs {
                    pump_rpm: self.group.get_pump_rpm(),
                    pressure: self.group.get_pressure(),
                    input_pulses: volume_reading.as_ref().map(|reading| reading.raw),
                    input_volume: volume_reading.map(|reading| reading.transformed),
                    brewing: self.group_brewing,
                },
            );

            // Update shot state tracking
            self.update_shot_state();

            self.send_status(brew_boiler_output, steam_boiler_output, pump_output).await;

            // No text dump of the status here: it travels verbatim as
            // `DebugPayload::Status` at 1 Hz, and a formatted copy would only truncate
            // to 96 characters on the bus.
            let now = Instant::now();

            // Publish configuration every 10 seconds regardless of changes
            if now.saturating_duration_since(last_configuration_publish).as_secs() >= 10 {
                let current_config = self.configuration.clone();
                self.publish_general_configuration().await;
                //log_info!("Periodic configuration published");
                last_configuration_publish = now;
                last_published_configuration = current_config;
            }

            // Feed the watchdog to prevent system reset
            if let Some(ref mut watchdog) = self.watchdog {
                watchdog.feed(crate::WATCHDOG_TIMEOUT);
            }

            // Recorded beside the watchdog feed, and that adjacency is the point: these are
            // the two things this loop says about its own liveness, and the check-in is the
            // one that can distinguish *this* loop running from the executor running. It
            // goes after the feed so a pass that reached the feed is a pass that reported.
            self.checkin.record(health);

            Timer::after_millis(100).await;
        }
    }

    async fn publish_configuration_if_changed(&mut self, previous_configuration: DualBoilerSingleGroupConfiguration) -> DualBoilerSingleGroupConfiguration {
        // Credentials go out on their own channel, not inside `Configuration`, so this is
        // checked separately from the comparison below rather than folded into it. The
        // whole point is that this value never touches the path the browser reads.
        if self.wifi_publish_pending {
            self.wifi_publish_pending = false;
            if let Some(publisher) = self.wifi_credentials_publisher.as_ref() {
                publisher.send(self.wifi_credentials.clone());
            }
        }

        // Separately again, and for the same reason: the upload token is a secret, so it
        // rides its own channel rather than `Configuration`.
        if self.shot_upload_publish_pending {
            self.shot_upload_publish_pending = false;
            if let Some(publisher) = self.shot_upload_config_publisher.as_ref() {
                publisher.send(self.shot_upload_config.clone());
            }
        }

        if self.configuration != previous_configuration || self.configuration_publish_pending {
            self.configuration_publish_pending = false;
            self.publish_general_configuration().await;

            return self.configuration.clone();
        }

        previous_configuration
    }

    async fn publish_general_configuration(&mut self) {
        let config: Configuration = self.create_general_configuration().await;
        self.configuration_channel_sender.publish_immediate(config);
    }

    // Safety interlock logic
    async fn update_brew_boiler(&mut self, delta_t: f32) -> Output {
        if !self.brew_boiler_enabled {
            self.brew_boiler.set_heating_element_duty_cycle(DutyCycleType::OFF).await;
            return Output::Off;
        }

        let control_state = self.configuration.persistent.brew_boiler.control_state;
        let brew_pv = match self.configuration.effective_brew_boiler_control_mode() {
            BoilerControlMode::Temperature => {
                self.brew_boiler_pid.setpoint = control_state.values.target_temperature as f32;
                self.brew_boiler_pid.set_parameters(self.configuration.persistent.brew_boiler.temperature_pid_parameters);
                self.brew_boiler.get_temperature()
            }
            BoilerControlMode::Pressure => {
                self.brew_boiler_pid.setpoint = control_state.values.target_pressure as f32;
                self.brew_boiler_pid.set_parameters(self.configuration.persistent.brew_boiler.pressure_pid_parameters);
                self.brew_boiler.get_pressure()
            }
            BoilerControlMode::Off => {
                self.brew_boiler.set_heating_element_duty_cycle(DutyCycleType::OFF).await;
                return Output::Off;
            }
        };

        // **No reading, no heat.** This used to be `.unwrap_or(0.0)`, which told the PID the
        // boiler was at 0 °C (or 0 bar) -- the coldest it could possibly be -- so a sensor that
        // stopped answering drove the element flat out. Neither the PID nor the moving average
        // is fed: a made-up sample would wind the integral up, and drag the average down for
        // the ten samples after the reading came back.
        let Some(mut brew_pv) = brew_pv else {
            self.last_brew_boiler_output = 0.0;
            self.brew_boiler.set_heating_element_duty_cycle(DutyCycleType::OFF).await;
            return Output::Off;
        };

        if let Ok(pv) = self.brew_temperature_movavg.try_feed(brew_pv) {
            brew_pv = pv;
        }

        let brew_pid_out = self.brew_boiler_pid.step(PidIn::new(brew_pv, delta_t));
        let mut brew_demand = brew_pid_out.out.max(0.0);
        self.last_brew_boiler_output = brew_demand;

        // The boiler's limits, from the live configuration rather than a copy of it. Taken as
        // values up front because the sensor reads below need `&mut self.brew_boiler`, which
        // cannot coexist with a borrow of `self.configuration`.
        let (configured_max_temperature, configured_max_pressure) = self
            .configuration
            .boiler_config(BrewBoiler.as_index())
            .map(|cfg| (cfg.max_temperature, cfg.max_pressure))
            .unwrap_or((None, None));

        // Safety check: disable heating if temperature reaches its maximum, or cannot be read
        // while a maximum is configured -- see `is_below_maximum`. The check above only covers
        // the quantity being controlled; this one holds in pressure mode too.
        if !command::interlocks::is_below_maximum(self.brew_boiler.get_temperature(), configured_max_temperature) {
            // No interpolated reading: this fires on every iteration of a
            // 10 Hz control loop for as long as the interlock holds, and an
            // `f32` at full `Display` precision changes with ADC noise on
            // essentially every one -- which would defeat the bus sink's
            // duplicate suppression entirely. The temperature and the
            // configured maximum both reach the host in `Status` and
            // `Configuration`; what only this line can say is *which*
            // interlock tripped.
            //log_warn!("Brew boiler heating disabled: temperature at or above configured maximum");
            brew_demand = 0.0;
        }

        // Safety check: disable heating if pressure reaches its maximum, or cannot be read
        // while a maximum is configured.
        if !command::interlocks::is_below_maximum(self.brew_boiler.get_pressure(), configured_max_pressure) {
            // Constant text, for the reason given on the temperature
            // interlock above.
            //log_warn!("Brew boiler heating disabled: pressure at or above configured maximum");
            brew_demand = 0.0;
        }

        // Dry-run protection: disable heating if water level too low
        let brew_boiler_level = self.brew_boiler.get_water_level();
        let brew_level_safe = match self.configuration.boiler_config(BrewBoiler.as_index()) {
            Some(cfg) => command::interlocks::is_boiler_level_safe(brew_boiler_level, cfg),
            // A boiler this machine does not have cannot be dry-fired.
            None => true,
        };
        if !brew_level_safe {
            //log_warn!("Brew boiler heating disabled: water level below minimum safe level");
            brew_demand = 0.0;
        }

        // Set duty cycle directly - coordination handled by hardware device
        self.brew_boiler.set_heating_element_duty_cycle(DutyCycleType::from_f32(brew_demand)).await;

        Output::PidOutput(brew_pid_out)
    }

    async fn update_steam_boiler(&mut self, delta_t: f32) -> Output {
        if !self.steam_boiler_enabled {
            self.steam_boiler.set_heating_element_duty_cycle(DutyCycleType::OFF).await;
            return Output::Off;
        }

        let control_state = self.configuration.persistent.steam_boiler.control_state;
        let steam_pv = match self.configuration.effective_steam_boiler_control_mode() {
            BoilerControlMode::Temperature => {
                self.steam_boiler_pid.setpoint = control_state.values.target_temperature as f32;
                self.steam_boiler_pid.set_parameters(self.configuration.persistent.steam_boiler.temperature_pid_parameters);
                self.steam_boiler.get_temperature()
            }
            BoilerControlMode::Pressure => {
                self.steam_boiler_pid.setpoint = control_state.values.target_pressure as f32;
                self.steam_boiler_pid.set_parameters(self.configuration.persistent.steam_boiler.pressure_pid_parameters);
                self.steam_boiler.get_pressure()
            }
            BoilerControlMode::Off => {
                self.steam_boiler.set_heating_element_duty_cycle(DutyCycleType::OFF).await;
                return Output::Off;
            }
        };

        // No reading, no heat -- see the brew boiler.
        let Some(mut steam_pv) = steam_pv else {
            self.last_steam_boiler_output = 0.0;
            self.steam_boiler.set_heating_element_duty_cycle(DutyCycleType::OFF).await;
            return Output::Off;
        };

        if let Ok(pv) = self.steam_temperature_movavg.try_feed(steam_pv) {
            steam_pv = pv;
        }

        let steam_pid_out = self.steam_boiler_pid.step(PidIn::new(steam_pv, delta_t));
        let mut steam_demand = steam_pid_out.out.max(0.0);
        self.last_steam_boiler_output = steam_demand;

        // As on the brew boiler: values up front, so the sensor reads can borrow mutably.
        let (configured_max_temperature, configured_max_pressure) = self
            .configuration
            .boiler_config(SteamBoiler.as_index())
            .map(|cfg| (cfg.max_temperature, cfg.max_pressure))
            .unwrap_or((None, None));

        // Safety check: disable heating if temperature reaches its maximum, or cannot be read
        // while a maximum is configured -- as on the brew boiler.
        if !command::interlocks::is_below_maximum(self.steam_boiler.get_temperature(), configured_max_temperature) {
            // Constant text, for the reason given on the brew boiler's
            // temperature interlock.
            //log_warn!("Steam boiler heating disabled: temperature at or above configured maximum");
            steam_demand = 0.0;
        }

        // Safety check: disable heating if pressure reaches its maximum, or cannot be read
        // while a maximum is configured.
        if !command::interlocks::is_below_maximum(self.steam_boiler.get_pressure(), configured_max_pressure) {
            // Constant text, for the reason given on the brew boiler's
            // temperature interlock.
            //log_warn!("Steam boiler heating disabled: pressure at or above configured maximum");
            steam_demand = 0.0;
        }

        // Dry-run protection: disable heating if water level too low
        let steam_boiler_level = self.steam_boiler.get_water_level();
        let steam_level_safe = match self.configuration.boiler_config(SteamBoiler.as_index()) {
            Some(cfg) => command::interlocks::is_boiler_level_safe(steam_boiler_level, cfg),
            None => true,
        };
        if !steam_level_safe {
            //log_warn!("Steam boiler heating disabled: water level below minimum safe level");
            steam_demand = 0.0;
        }

        // Set duty cycle directly - coordination handled by hardware device
        self.steam_boiler.set_heating_element_duty_cycle(DutyCycleType::from_f32(steam_demand)).await;

        Output::PidOutput(steam_pid_out)
    }

    /// Clamp a commanded duty cycle to the operator's configured pump limits.
    ///
    /// The limits are stored as percentages -- they are an operator setting, and they stay
    /// on the scale the editor shows -- so they are converted to the pump's scale here
    /// rather than compared against it directly.
    fn apply_pump_configuration_limits(&self, duty_cycle: HexadecimalDutyCycleType, is_off: bool) -> HexadecimalDutyCycleType {
        command::pump::apply_pump_limits(
            duty_cycle,
            is_off,
            self.configuration.persistent.group.pump_configuration.as_ref(),
        )
    }

    /// The flow the pump loops regulate: the fused estimate, falling back to the meter.
    ///
    /// `fused_input_flow_rate` leads `input_flow_rate` by the ~450 ms of group delay a 900 ms
    /// trailing boxcar costs -- four and a half iterations of a 100 ms loop, spent entirely on
    /// dead time. Measured on the first flashed shot, the fused estimate sits at zero lag
    /// against the counter where the meter trails it by 0.51 s.
    ///
    /// **Both loops read this, and they must read the same one.** The main loop regulates a
    /// setpoint and the limit loop holds a cap that can override it; a cap measuring a
    /// different quantity from the setpoint it overrides is a defect that looks correct in
    /// each loop examined alone, which is why `pump_limit.rs` carries the test it does. That
    /// is also why this is an inherent method rather than one on `PumpLoopContext`: the main
    /// arms are not trait code, and both need it.
    ///
    /// The fallback is the meter, and the meter first. Each of these sites used to read
    /// `get_input_flow_rate().unwrap_or(0.0)`, and going straight to zero tells a PID there is
    /// no flow -- a measurement, rather than the absence of one. The terminal zero here is
    /// reached only when neither source exists at all, which the `f32` this returns leaves no
    /// way to express otherwise; a machine with no tacho and no meter has nothing to control on.
    fn input_flow_for_control(&mut self) -> f32 {
        self.last_fused_input_flow_rate
            .or_else(|| self.group.get_input_flow_rate())
            .unwrap_or(0.0) as f32
    }

    async fn update_group_pump(&mut self, delta_t: f32) -> PumpOutput {
        // Calculate elapsed time for curve evaluation if needed
        let elapsed_seconds = self.curve_start_time
            .map(|start| {
                let duration = Instant::now().saturating_duration_since(start);
                duration.as_secs() as f32 + (duration.as_millis() % 1000) as f32 / 1000.0
            })
            .unwrap_or(0.0);

        let control_state = if self.group_brewing {
            self.configuration.ephemeral.group_brew_control_state
        } else {
            let mut off_state = self.configuration.ephemeral.group_brew_control_state;
            off_state.mode = GroupBrewControlMode::Off;
            off_state
        };

        let pump_pv = match control_state.mode {
            GroupBrewControlMode::GroupFlowRate => {
                self.pump_pid.setpoint = control_state.values.flow_rate as f32;
                self.pump_pid.set_parameters(self.configuration.persistent.group.flow_rate_pid_parameters);
                self.input_flow_for_control()
            },
            GroupBrewControlMode::GroupFlowRateCurve => {
                let target = control_state.values.flow_rate_curve.evaluate(elapsed_seconds);
                self.pump_pid.setpoint = target;
                self.pump_pid.set_parameters(self.configuration.persistent.group.flow_rate_pid_parameters);
                self.input_flow_for_control()
            },
            GroupBrewControlMode::Pressure => {
                self.pump_pid.setpoint = control_state.values.pressure as f32;
                self.pump_pid.set_parameters(self.configuration.persistent.group.pressure_pid_parameters);
                self.group.get_pressure().unwrap_or(0.0) as f32
            },
            GroupBrewControlMode::PressureCurve => {
                let target = control_state.values.pressure_curve.evaluate(elapsed_seconds);
                self.pump_pid.setpoint = target;
                self.pump_pid.set_parameters(self.configuration.persistent.group.pressure_pid_parameters);
                self.group.get_pressure().unwrap_or(0.0) as f32
            },
            GroupBrewControlMode::OutputFlowRate => {
                self.pump_pid.setpoint = control_state.values.output_flow_rate as f32;
                self.pump_pid.set_parameters(self.configuration.persistent.group.output_flow_rate_pid_parameters);
                self.group.get_output_flow_rate().unwrap_or(0.0) as f32
            },
            GroupBrewControlMode::OutputFlowRateCurve => {
                let target = control_state.values.output_flow_rate_curve.evaluate(elapsed_seconds);
                self.pump_pid.setpoint = target;
                self.pump_pid.set_parameters(self.configuration.persistent.group.output_flow_rate_pid_parameters);
                self.group.get_output_flow_rate().unwrap_or(0.0) as f32
            },
            _ => 0.0,
        };

        // The PID steps only while it owns the output, and inherits the duty cycle already
        // being commanded on the way in. Stepping it unconditionally -- which is what this
        // did -- wound the integral up against the hardcoded `0.0` process value of the arm
        // above every time the pump was under open-loop control, and left it at zero for a
        // PID taking over a running pump. See `crate::pump_transfer`.
        let pump_pid_out = match self.pump_pid_engagement.transfer_for(control_state.mode) {
            PumpPidTransfer::Hold => None,
            PumpPidTransfer::Engage { seed_from_duty } => {
                // Setpoint and gains are already set for this mode by the match above, and
                // both matter: the seed is `target_output - kp * error`.
                self.pump_pid.infer_and_set_integral(seed_from_duty.value() as f32, pump_pv);
                Some(self.pump_pid.step(PidIn::new(pump_pv, delta_t)))
            }
            PumpPidTransfer::Continue => Some(self.pump_pid.step(PidIn::new(pump_pv, delta_t))),
        };

        // What the mode alone asks for, before any limit. `pump_pid_out` is `Some` exactly
        // when the mode is closed-loop, so it -- rather than a second list of modes that
        // could drift from `is_closed_loop` -- picks the branch.
        //
        // Everything below the controller is on the pump's 0-255 scale; the operator's
        // percentages are converted here, once, on the way in. `None` is `Off`: the pump is
        // not driven, and a limit cannot change that.
        let (brewing, main_output) = if let Some(pump_pid_out) = pump_pid_out {
            // The PID computes natively in 0-255, so this narrows but does not rescale.
            (true, Some(pump_pid_out.out))
        } else {
            match control_state.mode {
                GroupBrewControlMode::FullOn => {
                    (true, Some(HexadecimalDutyCycleType::FULL.value() as f32))
                },
                GroupBrewControlMode::FixedDutyCycle => {
                    let duty_cycle: HexadecimalDutyCycleType = control_state.values.duty_cycle.into();
                    (true, Some(duty_cycle.value() as f32))
                }
                GroupBrewControlMode::FixedDutyCycleCurve => {
                    // The curve is authored in percent and evaluates to an `f32`, so going
                    // through `DutyCycle` costs no resolution -- the narrowing to a byte happens
                    // once, on the far side of the conversion.
                    let target_percent = DutyCycleType::from_f32(
                        control_state.values.duty_cycle_curve.evaluate(elapsed_seconds),
                    );
                    let duty_cycle: HexadecimalDutyCycleType = target_percent.into();
                    (true, Some(duty_cycle.value() as f32))
                }
                // `Off`, and anything else `is_closed_loop` declines.
                _ => (false, None),
            }
        };

        // The limit loop, and the selector. See `crate::pump_limit`.
        let commanded = main_output.unwrap_or(0.0);
        let limit_pid_out = self.step_limit_loop_for(&control_state, commanded, delta_t);
        let selection = pump_limit::select(commanded, limit_pid_out.map(|out| out.out));

        // Remembered rather than recomputed: the status publisher runs on its own cadence and
        // has no way to know whether the limit was the loop that won.
        self.last_brew_limit = pump_limit::limit_setpoint(control_state.limit, &control_state.values)
            // `None` while the loop is not running, which is what `Off` and unarmed both mean.
            .filter(|_| limit_pid_out.is_some())
            .map(|value| BrewLimitStatus {
                mode: control_state.limit,
                value,
                binding: selection.binding,
            });

        // External reset feedback: whichever loop did not get the output is held at the one
        // that did, or it winds up and takes over with a step. An open-loop main mode has no
        // integral to hold, so only the limit is tracked there.
        if let Some(limit_out) = limit_pid_out {
            if selection.binding {
                if let Some(main_out) = pump_pid_out {
                    self.pump_pid.track_to(selection.output, &main_out, delta_t);
                }
            } else {
                self.limit_pid.track_to(selection.output, &limit_out, delta_t);
            }
        }

        // The **resolved** target, remembered for the status publisher. Taken from the PID
        // only where the PID has one: under a curve `pump_pid.setpoint` is where the ramp has
        // actually got to, which `control_state.values` cannot say, while in the open-loop
        // modes the PID's setpoint is a leftover from whenever it last ran and the target is
        // the duty being commanded. Gated the same way the dispatch above is, so a machine
        // that is not brewing reports no target rather than a stale one.
        self.last_brew_target = if self.group_brewing && control_state.mode != GroupBrewControlMode::Off {
            let value = match control_state.mode {
                GroupBrewControlMode::FullOn => DutyCycleType::FULL.value() as f32,
                GroupBrewControlMode::FixedDutyCycle => {
                    control_state.values.duty_cycle.value() as f32
                }
                // Reported in percent, the scale it was authored on, matching the plain
                // `FixedDutyCycle` arm above rather than the pump's 0-255.
                GroupBrewControlMode::FixedDutyCycleCurve => {
                    control_state.values.duty_cycle_curve.evaluate(elapsed_seconds)
                }
                _ => self.pump_pid.setpoint,
            };
            Some(variegated_controller_types::BrewControlTarget {
                mode: control_state.mode,
                value,
            })
        } else {
            None
        };

        let duty_cycle = self.apply_pump_configuration_limits(
            HexadecimalDutyCycleType::from_f32(selection.output),
            !brewing,
        );
        self.group.set_brewing_state(brewing, duty_cycle).await;

        // What the next `Engage` inherits, which is why it is recorded in every mode -- and
        // the *limited* duty rather than the commanded one, because inheriting a value the
        // pump never actually ran at is what bumpless transfer exists to avoid.
        self.pump_pid_engagement.record_commanded_duty(duty_cycle);

        // `out` is republished as the *limited* duty so the status reports what the pump was
        // actually given rather than what the controller asked for.
        if !brewing {
            PumpOutput::Off
        } else if selection.binding {
            // The limit loop is driving, so report its terms rather than the main loop's.
            let limit_out = limit_pid_out.expect("binding implies a limit output");
            PumpOutput::PidOutput(PidOut { out: duty_cycle.value() as f32, ..limit_out })
        } else if let Some(pump_pid_out) = pump_pid_out {
            PumpOutput::PidOutput(PidOut { out: duty_cycle.value() as f32, ..pump_pid_out })
        } else {
            // The open-loop modes, which is exactly where the PID did not run. Listing them
            // again here is what the `Option` replaces.
            PumpOutput::FixedDutyCycle(duty_cycle)
        }
    }

    /// Step the limit loop, or `None` if no limit is running this iteration.
    ///
    /// The single-boiler controller's twin, differing only in where the PID parameters live.
    /// See its copy, and [`crate::pump_limit::LimitTransfer`] for why an engaging loop has to
    /// inherit the commanded output.
    /// The water tap's counterpart to [`Self::apply_pump_configuration_limits`], reading the
    /// tap's own `pump_configuration`. The clamp itself is shared; only the config differs.
    fn apply_water_tap_pump_configuration_limits(&self, duty_cycle: HexadecimalDutyCycleType, is_off: bool) -> HexadecimalDutyCycleType {
        command::pump::apply_pump_limits(
            duty_cycle,
            is_off,
            self.configuration.persistent.water_tap.pump_configuration.as_ref(),
        )
    }

    async fn update_water_tap(&mut self, _delta_t: f32) -> PumpOutput {
        if self.water_tap_dispensing {
            // Apply water dispersal pump strategy. The strategy is an operator setting and
            // so is in percent; the pump is not.
            let base_duty_cycle: HexadecimalDutyCycleType = match self.configuration.persistent.water_tap.pump_strategy {
                WaterDispersalPumpStrategy::NoPump => HexadecimalDutyCycleType::OFF, // Valve opens but no pump
                WaterDispersalPumpStrategy::AlwaysPump(duty_cycle) => duty_cycle.into(), // Pump at specified duty cycle
            };
            let duty_cycle = self.apply_water_tap_pump_configuration_limits(base_duty_cycle, false);
            self.water_tap.set_water_dispensing_state(true, duty_cycle).await;
            PumpOutput::FixedDutyCycle(duty_cycle)
        } else {
            let duty_cycle = self.apply_water_tap_pump_configuration_limits(HexadecimalDutyCycleType::OFF, true);
            self.water_tap.set_water_dispensing_state(false, duty_cycle).await;
            PumpOutput::Off
        }
    }

    async fn update_service_boiler_filling(&mut self) {
        if self.configuration.ephemeral.mode != MachineMode::On {
            // Release the fill rather than only skipping it. A fill running when the machine was
            // switched off otherwise stayed requested -- nothing else clears `fill_request` --
            // and the arbitration kept the fill solenoid open and the pump at full, unattended,
            // with the tank check below no longer running.
            if let Some(fill_mechanism) = &mut self.fill_mechanism {
                fill_mechanism.set_fill_state(false, HexadecimalDutyCycleType::OFF).await;
            }
            return;
        }

        // Check tank status before trying to fill. `is_tank_empty` borrows mutably, so it goes
        // first; the policy flags are read from the live configuration after it.
        let tank_empty = self.is_tank_empty();
        let prevent_on_empty = self.configuration.machine_config().prevent_start_on_empty_tank;
        // `false`, not the stored flag. `allow_continue_on_empty_tank` is a *routine* policy --
        // a shot whose puck is already wet is better finished than abandoned, which is the
        // argument `command::interlocks::should_block_water_operation` makes in full -- and a
        // fill is not a shot. Pumping from a tank that has just read empty is precisely how the
        // fill pump runs dry, so an in-progress fill stops on the next pass rather than being
        // allowed to finish. The mechanism already does the right thing when handed `false`;
        // the policy is decided here, where the word "routine" still means something.
        let allow_continue = false;
        let fill_threshold = self.configuration.persistent.steam_boiler.fill_config
            .as_ref()
            .and_then(|cfg| cfg.fill_threshold);

        if let Some(fill_mechanism) = &mut self.fill_mechanism {
            if let Some(current_level) = self.steam_boiler.get_water_level() {
                fill_mechanism.check_and_fill_if_needed(
                    current_level,
                    fill_threshold,
                    tank_empty,
                    prevent_on_empty,
                    allow_continue,
                ).await;
            }
        }
    }

    /// End a service boiler fill once the boiler reads full.
    ///
    /// By the same rule as the automatic fill -- the level held at or above `fill_threshold` for
    /// `LevelHold`'s interval -- so a hand-started fill stops where an automatic one would.
    /// Ends at once with no level reading or no threshold, rather than pumping blind.
    async fn update_service_boiler_fill_operation(&mut self) {
        if self.service_action != Some(ServiceAction::ServiceBoilerFill) {
            self.service_level_hold.reset();
            return;
        }
        let fill_threshold = self.configuration.persistent.steam_boiler.fill_config
            .as_ref()
            .and_then(|cfg| cfg.fill_threshold);
        let full = match (self.steam_boiler.get_water_level(), fill_threshold) {
            (Some(level), Some(threshold)) => {
                self.service_level_hold.observe(level, threshold, Instant::now())
            }
            (None, _) => {
                log_warn!("Service boiler fill stopped: no level reading");
                true
            }
            (_, None) => {
                log_warn!("Service boiler fill stopped: no fill threshold configured");
                true
            }
        };
        if full {
            self.service_level_hold.reset();
            self.end_service_action().await;
        }
    }

    async fn send_status(&mut self, brew_boiler_output: Output, steam_boiler_output: Output, pump_output: PumpOutput) {
        let brew_boiler_status = BoilerStatus {
            temperature: self.brew_boiler.get_temperature(),
            pressure: self.brew_boiler.get_pressure(),
            water_level: self.brew_boiler.get_water_level(),
            output: brew_boiler_output,
            control_state: self.configuration.persistent.brew_boiler.control_state,
        };

        let steam_boiler_status = BoilerStatus {
            temperature: self.steam_boiler.get_temperature(),
            pressure: self.steam_boiler.get_pressure(),
            water_level: self.steam_boiler.get_water_level(),
            output: steam_boiler_output,
            control_state: self.configuration.persistent.steam_boiler.control_state,
        };

        // Calculate extraction_rate first (needed for both GroupStatus and extracted_solids accumulation)
        let extraction_rate = command::status::extraction_rate(
            self.group.get_output_electrical_conductivity(),
            self.group.get_output_flow_rate(),
            self.group.get_input_flow_rate(),
        );

        // Accumulate extracted_solids during brew
        if let (Some(accumulated), Some(last_time), Some(rate)) =
            (self.accumulated_extracted_solids, self.last_extraction_time, extraction_rate) {
            let now = Instant::now();
            let delta_millis = now.saturating_duration_since(last_time).as_millis();
            let delta_secs = delta_millis as f32 / 1000.0;
            self.accumulated_extracted_solids = Some(accumulated + rate * delta_secs);
            self.last_extraction_time = Some(now);
        }

        let current_brew = self.brew_start_time.map(|start| {
            let brew_input_volume = match (self.brew_start_input_volume, self.group.get_input_volume()) {
                (Some(start_volume), Some(current_volume)) => Some(current_volume - start_volume),
                _ => None,
            };
            // Calculate output_volume:
            // 1. If output_weight exists, use it (assuming density ~1 g/ml)
            // 2. Else if input_volume_at_first_drop exists, use current_input_volume - first_drop_volume
            let output_volume = if let Some(weight) = self.group.get_output_weight() {
                Some(weight as OutputVolumeType)
            } else if let (Some(first_drop_vol), Some(current_vol)) = (self.input_volume_at_first_drop, self.group.get_input_volume()) {
                Some(current_vol - first_drop_vol)
            } else {
                None
            };
            BrewStatus {
                brew_time: start.elapsed().into(),
                brew_input_volume,
                shot_state: self.shot_state.state(),
                extracted_solids: self.accumulated_extracted_solids,
                output_volume,
            }
        });

        let group_status = GroupStatus {
            is_brewing: self.group_brewing,
            three_way_valve_open: self.group.get_three_way_valve_open(),
            current_brew,
            input_flow_rate: self.group.get_input_flow_rate(),
            input_volume: self.group.get_input_volume(),
            output_flow_rate: self.group.get_output_flow_rate(),
            output_weight: self.group.get_output_weight(),
            pressure: self.group.get_pressure(),
            temperature: self.group.get_temperature(),
            output_temperature: self.group.get_output_temperature(),
            output_electrical_conductivity: self.group.get_output_electrical_conductivity(),
            extraction_rate,
            pump_output: pump_output.clone(),
            control_state: self.configuration.ephemeral.group_brew_control_state,
            previous_brew: self.previous_brew.map(|info| info.into()),
            pump_rpm: self.group.get_pump_rpm(),
            // The **resolved** setpoint, not `control_state.values` above. Under a curve
            // those two disagree completely: the stored value is whatever was last written
            // by a non-curve command -- a shot spent entirely in `PressureCurve` leaves it
            // at whatever preinfusion set, for the whole shot -- while this is where the
            // ramp has actually got to.
            //
            // Set by `update_group_pump`, which is the only place that knows the mode *and*
            // its resolved value. Recomputing it here as `pump_pid.setpoint` was wrong in
            // every open-loop mode; see the field.
            brew_control_target: self.last_brew_target,
            // Set by `update_pump`, which is the only place that knows whether the limit won.
            brew_limit: self.last_brew_limit,
            // The GS3 wires a tacho, so this is the machine where the model actually reports.
            // Worth reading against `input_flow_rate` above: they agree at steady state and
            // part company during a pressure ramp.
            pump_flow_rate: command::status::pump_flow_rate(
                self.input_flow_estimator.pump_flow_model(),
                self.group.get_pump_rpm(),
                self.group.get_pressure(),
            ),
            // The model and the flowmeter fused: the model carries it between pulses, the
            // meter's exact count corrects it. Leads `input_flow_rate` by the ~450 ms a 900 ms
            // trailing boxcar costs. `None` here is "no estimate" and not "no flow" -- see
            // `flow_estimator` for why that distinction is the point.
            //
            // Nothing reads it yet. The pump PID and the limit loop still take
            // `input_flow_rate`, deliberately: moving them is a behaviour change that wants the
            // flow gains revisited, since they were tuned against the delayed signal.
            fused_input_flow_rate: self.last_fused_input_flow_rate,
            // Still a placeholder, and now the only one of the pair that is -- so the two are no
            // longer symmetrical. `Some(0.0)` rather than `None` so a build that computes
            // fusion and currently says zero stays distinguishable from one that predates the
            // field. See the version 11 entry in `shot_log.rs`.
            fused_universal_flow_rate: Some(0.0),
        };

        // Calculate current timestamp if we have comms_status
        // The reported peripheral map is carried through here, where the single-boiler
        // publishes an empty one. See the note on the shared function.
        let peripherals = self
            .comms_status
            .as_ref()
            .map(|status| status.peripheral_connection_status.clone())
            .unwrap_or_default();
        let (comms_status, comms_status_age) = command::status::extrapolate_comms_status(
            self.comms_status.as_ref(),
            self.comms_status_received_instant,
            peripherals,
        );

        let routine_execution =
            command::status::routine_execution_status(self.current_routine.as_ref());

        let water_tap_status = WaterTapStatus {
            is_dispensing: self.water_tap_dispensing,
        };

        #[cfg(feature = "pwm-steam-valve")]
        let steam_wand_status = SteamWandStatus {
            is_steaming: self.steam_wand.get_steaming_state(),
            valve_openness: self.steam_wand.get_steam_valve_openness(),
        };

        // Create tank statuses map - only include tank if it exists
        let tank_statuses = if let Some(ref mut tank) = self.tank {
            FnvIndexMap::from_iter([(0, TankStatus {
                water_level: tank.get_water_level(),
            })])
        } else {
            FnvIndexMap::new()
        };

        let status = Status {
            boiler_statuses: FnvIndexMap::from_iter([(BrewBoiler.as_index(), brew_boiler_status), (SteamBoiler.as_index(), steam_boiler_status)]),
            group_statuses: FnvIndexMap::from_iter([(SingleGroup.as_index(), group_status)]),
            water_tap_statuses: FnvIndexMap::from_iter([(0, water_tap_status)]),
            #[cfg(feature = "pwm-steam-valve")]
            steam_wand_statuses: FnvIndexMap::from_iter([(0, steam_wand_status)]),
            #[cfg(not(feature = "pwm-steam-valve"))]
            steam_wand_statuses: FnvIndexMap::new(),
            tank_statuses,
            mode: self.configuration.ephemeral.mode,
            routine_execution,
            comms_status,
            comms_status_age,
            peripheral_status: self.peripheral_registry.get_peripheral_status(),
            current_local_time: TimeKeeper::now_local().map(|t| t.naive_local()),
            bluetooth: self.bluetooth_status.clone(),
            pending_shot_annotations: self.pending_annotations.clone(),
            sd_card_present: self
                .sd_card_present
                .map(|flag| flag.load(core::sync::atomic::Ordering::Relaxed)),
        };

        self.status_channel_sender.publish_immediate(status.clone());

        self.previous_status = Some(status);
    }

    /// Determines if tank is empty based on configuration.
    /// Returns false (not empty) if no tank, no sensor, no threshold, or level is above threshold.


    async fn handle_command(&mut self, command: MachineCommand) {
        defmt::info!("Received command: {:?}", command);

        match command {
            MachineCommand::RunRoutine(index, params) => {
                if self.configuration.ephemeral.mode != MachineMode::On {
                    log_warn!("Cannot start routine while not in On mode");
                    return;
                }

                log_info!("Running routine {} with {} parameters", index, params.as_ref().map(|p| p.len()).unwrap_or(0));
                self.handle_routine_start(index, params).await;
            }
            MachineCommand::CancelRoutine => {
                self.handle_routine_exit(true).await;
            }
            MachineCommand::TakeOverRoutine => {
                self.handle_routine_takeover().await;
            }
            _ => {
                // All other commands delegate to the finally handler
                self.handle_machine_command(command).await;
            }
        }
    }

    /// Handles commands eligible for routine "finally" blocks (cleanup commands).
    /// This is the main command executor for all non-routine-lifecycle commands,
    /// whether from external sources or routine steps.
    /// Tare or calibrate the group scale.
    ///
    /// The single-boiler controller's twin. One method for the three commands, which differed
    /// only in which scale method they called.

    /// Write the persistent half of the configuration to its store.
    ///
    /// One method, because it was this same eight-line block copied at eleven call sites.
    /// The single-boiler controller's twin owns its store outright where this one reaches it
    /// through a mutex under a timeout, which is the whole reason persistence stayed on the
    /// controllers when the commands themselves were shared.
    async fn save_persistent_configuration(&mut self) {
        match with_timeout(Duration::from_millis(100), self.configuration_store.lock()).await {
            Ok(mut store) => { store.save_settings(&self.configuration.persistent).await.ok(); }
            Err(_) => log_warn!("Failed to acquire configuration_store lock for save (timeout)"),
        }
    }

    /// Carry out what a shared target command decided.
    ///
    /// The decision is `crate::command::targets`, which is pure and host-tested; this is the
    /// half that needs a clock and a store. `CurveAction::Leave` is deliberately not
    /// `Clear` — see [`crate::command::CurveAction`].

    async fn start_brewing(&mut self) {
        if !self.group_brewing {
            let current_volume = self.group.get_input_volume();
            variegated_log::emit_event(DebugEvent::BrewStarted { group: SingleGroup.as_index() });
            self.group_brewing = true;
            self.brew_start_time = Some(Instant::now());
            self.brew_start_input_volume = current_volume;
            self.accumulated_extracted_solids = Some(0.0);
            self.last_extraction_time = Some(Instant::now());

            // Initialize shot state tracking
            self.shot_state.start();
            self.input_volume_at_first_drop = None; // Will be set when transitioning to PostFirstDrop

            self.start_manual_shot_log().await;

            self.group.set_brewing_state(true, HexadecimalDutyCycleType::OFF).await;

            // Give initial PID boost for temperature drop compensation
            self.brew_boiler_pid.ki.accumulate += 50.0;

            // Not a brew action: zero-tracking and smoothing are about how the scale behaves
            // *during* the shot, so they are settings of the measurement rather than
            // something the operator chose to have happen at the start of it.
            let _ = self.group.scale_set_configuration(ScaleConfiguration {
                zero_tracking: Some(false),
                smoothing: Some(true)
            }).await;
            let actions = self.configuration.persistent.group.brew_actions;
            // Read before the call rather than inside it: `pending_annotations` and `group`
            // are both fields of `self`, and the borrow checker will not have one held across
            // a `&mut self.group` method.
            //
            // Whatever is here is what the shot will be logged with, so the scale and the log
            // cannot disagree -- including when it is stale, which it can be if a dose was
            // tagged and no brew followed.
            let dose = self.pending_annotations.dose_weight();
            self.group.apply_brew_start_actions(actions, dose).await;

            // Unconditional, unlike the actions above: a brew sensor that can show a graph
            // should show it while there is something to graph, and there is no setting for
            // it. A machine with no such sensor drops this.
            self.group.set_brew_sensor_graph(true);
        } else {
            log_info!("start_brewing() called but group_brewing already true - skipping baseline capture");
        }
    }

    async fn stop_brewing(&mut self) {
        if self.group_brewing {
            // `current_volume` was read only to log it; the promoted event carries
            // the group instead, and the volume is already in `Status`.
            variegated_log::emit_event(DebugEvent::BrewStopped { group: SingleGroup.as_index() });

            // Capture previous brew data before clearing
            if let Some(started_at) = self.brew_start_time {
                let stopped_at = Instant::now();
                let brew_time = started_at.elapsed().into();
                let brew_input_volume = self.brew_start_input_volume.and_then(|start_volume|
                    self.group.get_input_volume().map(|current| current - start_volume)
                );
                let output_weight = self.group.get_output_weight();

                self.previous_brew = Some(crate::PreviousBrewInfo {
                    brew_time,
                    brew_input_volume,
                    output_weight,
                    started_at,
                    stopped_at,
                });
            }

            self.group_brewing = false;
            self.brew_start_time = None;
            self.brew_start_input_volume = None;
            self.accumulated_extracted_solids = None;
            self.last_extraction_time = None;
            self.curve_start_time = None;

            // Kept for the settle read, which happens two seconds from now and after the
            // line below has cleared the live value. Without it a machine with no scale --
            // where output volume is the input volume since first drop -- would have no
            // volume to record, which is the one case that field exists for.
            self.settle_input_volume_at_first_drop = self.input_volume_at_first_drop;

            // Clear shot state tracking
            self.shot_state.stop();
            self.input_volume_at_first_drop = None;

            self.finish_manual_shot_log();

            self.group.set_brewing_state(false, HexadecimalDutyCycleType::OFF).await;

            // Stop the timer this firmware started. Here rather than after the settle read
            // two seconds out: the number the timer is showing is the shot, and a shot that
            // has visibly stopped pouring should not still be counting.
            let actions = self.configuration.persistent.group.brew_actions;
            self.group.apply_brew_stop_actions(actions).await;

            // The other half. This is also the abort path, so a shot stopped early takes the
            // graph down with it rather than leaving the Portal on a screen about a shot that
            // is no longer happening.
            self.group.set_brew_sensor_graph(false);

            // The scale's zero tracking is deliberately *not* re-enabled here. It used to
            // be, and with a settle read two seconds out that is actively wrong: a scale
            // auto-zeroing under a full cup walks the reading toward nothing, so the yield
            // this shot is about would be read as roughly zero. `take_settled_output`
            // restores it, after the read.
        }
    }

    /// Feed the shot-state tracker this tick's sensor readings.
    ///
    /// The decision itself is [`crate::ShotStateTracker`]; everything
    /// here is gathering inputs and reacting to a transition. `update` does its own rate
    /// limiting, so this can be called on every 100 ms tick.
    fn update_shot_state(&mut self) {
        if !self.group_brewing {
            // Not brewing, no shot state. `stop_brewing` is what clears the tracker.
            return;
        }

        if self.shot_state.state().is_none() {
            // Should not happen during brewing, but handle gracefully.
            log_warn!("Shot state is None while brewing - restarting shot state tracking");
            self.shot_state.start();
        }

        let inputs = crate::ShotStateInputs {
            input_flow_rate: self.group.get_input_flow_rate(),
            pressure: self.group.get_pressure(),
            output_weight: self.group.get_output_weight(),
            output_electrical_conductivity: self.group.get_output_electrical_conductivity(),
        };

        let Some(new_state) = self.shot_state.update(Instant::now().as_millis(), inputs) else {
            return;
        };

        if new_state == variegated_controller_types::ShotState::PostFirstDrop {
            // Captured here rather than inside the tracker: it is the *input* volume, which
            // is the group's to report, and it is only wanted as the baseline for the
            // output-volume derivation below.
            self.input_volume_at_first_drop = self.group.get_input_volume();
        }

        log_info!(
            "Shot state transition: -> {:?} (flow: {:?}, pressure: {:?}, weight: {:?}, ec: {:?}, input_vol: {:?})",
            new_state,
            inputs.input_flow_rate,
            inputs.pressure,
            inputs.output_weight,
            inputs.output_electrical_conductivity,
            self.input_volume_at_first_drop
        );
    }

    /// Open a shot log for a brew nobody scripted.
    ///
    /// A brew started from the panel -- the brew button, or a bare `StartBrewing` -- is as
    /// much a shot as one a routine pulled, and until now only the routine path logged
    /// anything at all. The logger never needed a routine to work: `record_sample` takes
    /// only a `Status`, and `routine_metadata` has always been an `Option`. The three calls
    /// simply lived on the routine path and nowhere else.
    ///
    /// No-ops if a routine is running, or if some other log is already open. Between them
    /// those cover both orders: a routine that issues `StartBrewing` as a step must not
    /// open a second log over its own, and a manual brew that a routine then interrupts is
    /// handed over by `handle_routine_start` rather than closed twice.
    async fn start_water_tap_dispensing(&mut self) {
        if !self.water_tap_dispensing {
            log_info!("Starting water tap dispensing");
            self.water_tap_dispensing = true;
            // Apply water dispersal pump strategy
            let base_duty_cycle: HexadecimalDutyCycleType = match self.configuration.persistent.water_tap.pump_strategy {
                WaterDispersalPumpStrategy::NoPump => HexadecimalDutyCycleType::OFF, // Valve opens but no pump
                WaterDispersalPumpStrategy::AlwaysPump(duty_cycle) => duty_cycle.into(), // Pump at specified duty cycle
            };
            let duty_cycle = self.apply_water_tap_pump_configuration_limits(base_duty_cycle, false);
            self.water_tap.set_water_dispensing_state(true, duty_cycle).await;
        }
    }

    async fn stop_water_tap_dispensing(&mut self) {
        if self.water_tap_dispensing {
            log_info!("Stopping water tap dispensing");
            self.water_tap_dispensing = false;
            self.water_tap.set_water_dispensing_state(false, HexadecimalDutyCycleType::OFF).await;
        }
    }

    #[cfg(feature = "pwm-steam-valve")]
    async fn start_steaming(&mut self) {
        variegated_log::emit_event(DebugEvent::SteamStarted);
        if let Err(e) = self.steam_wand.set_steaming_state(true) {
            log_error!("Failed to start steaming: {:?}", e);
        }
    }

    #[cfg(feature = "pwm-steam-valve")]
    async fn stop_steaming(&mut self) {
        variegated_log::emit_event(DebugEvent::SteamStopped);
        if let Err(e) = self.steam_wand.set_steaming_state(false) {
            log_error!("Failed to stop steaming: {:?}", e);
        }
    }

    #[cfg(feature = "pwm-steam-valve")]
    async fn set_steam_valve_openness(&mut self, openness: ValveOpenType) {
        log_info!("Setting steam valve openness to {}%", openness);

        // Update configuration (ephemeral)
        self.configuration.ephemeral.steam_wand_control_state.valve_openness = openness;

        // Update HAL
        if let Err(e) = self.steam_wand.set_steam_valve_openness(openness) {
            log_error!("Failed to set steam valve openness: {:?}", e);
        }
    }

    async fn handle_routine_start(&mut self, routine_index: RoutineIndex, runtime_params: Option<RoutineParameters>) {
        if self.current_routine.is_some() {
            return;
        }

        // Validate tank status before starting routine
        if self.should_block_water_operation() {
            self.note_refusal(
                "run_routine_water_tank_low",
                crate::command::shot::RefusalReason::TankEmpty,
            );
            return;
        }
        let mut repo = self.routine_repository.lock().await;
        // Cloned rather than borrowed so the CRC lookup below can take `repo` again; see the
        // twin in `single_boiler_single_group` for why that costs nothing net.
        let routine = repo.get_routine(routine_index).await.cloned();
        // Zero means the repository had no CRC -- see the twin for when that can happen.
        let routine_crc = repo.get_routine_crc(routine_index).await.unwrap_or(0);

        if let Some(routine) = routine {
            // The backstop, not the gate. Every surface that can start a routine greys out
            // the ones it cannot run, so in normal use this never fires; it catches the
            // debug channel, a scheduled run, and the race where the scale drops between a
            // menu being drawn and the button being pressed.
            let peripherals = self.peripheral_registry.get_peripheral_status();
            if let Some(missing) = crate::routine_prerequisites::unmet_prerequisites(
                &routine.prerequisites,
                self.machine_definition,
                &peripherals,
            )
            .next()
            {
                log_warn!(
                    "Cannot start routine {}: needs {:?}",
                    routine_index,
                    missing.capability
                );
                variegated_log::emit_event(DebugEvent::RoutineRefused {
                    index: routine_index.to_storage_index(),
                    capability: missing.capability,
                });
                return;
            }

            log_info!("Running routine");

            // Shot attributes and linked parameters, in the order `routine_annotations`
            // documents: the routine's standing attributes fill blanks only, then any linked
            // parameter the caller did not supply is seeded from the pending annotations,
            // then the values actually being run with are written back. All of it before the
            // metadata below clones `pending_annotations` into the shot log.
            crate::routine_annotations::apply_static_shot_annotations(
                &routine,
                &mut self.pending_annotations,
            );
            let runtime_params = crate::routine_annotations::seed_linked_parameters(
                &routine,
                runtime_params.clone(),
                &self.pending_annotations,
            );

            // Recorded from `runtime_params`, before the context merges the routine's
            // defaults in -- see `record_linked_parameters` for why the merged map is the
            // wrong input.
            crate::routine_annotations::record_linked_parameters(
                &routine,
                runtime_params.as_ref(),
                &mut self.pending_annotations,
            );

            // Create routine execution context
            let routine_execution_context = RoutineExecutionContext::new(
                routine_index,
                routine_crc,
                routine.clone(),
                0u8,
                self.configuration.clone(),
                runtime_params
            );

            // Start shot logging
            use variegated_controller_types::{ShotLogMetadata, ShotType, ShotStatus, RoutineExecutionMetadata};

            let metadata = ShotLogMetadata {
                // Copied, not moved: the pending block is only cleared when the shot
                // ends, so that a shot aborted before it produces a log does not silently
                // lose the beans and grind the user had already entered.
                //
                // Only the user's own annotations. The routine is recorded by
                // `routine_metadata` just below, in the same block -- duplicating it here
                // would put a machine-derived fact somewhere a `SetShotAnnotations` could
                // delete it.
                annotations: self.pending_annotations.clone(),
                shot_type: ShotType::Routine,
                group_index: SingleGroup.as_index(),
                routine_metadata: Some(RoutineExecutionMetadata {
                    routine_index,
                    routine_name: routine.name.clone(),
                    routine_type: routine.routine_type,
                    resolved_parameters: routine_execution_context.parameters.clone(),
                    routine_crc,
                }),
                start_time_millis: embassy_time::Instant::now().as_millis(),
                end_time_millis: None,
                final_status: ShotStatus::Running,
                // Filled in by `finish_shot`, from this shot's start `Instant` -- so a
                // shot that begins before the clock syncs still gets a real start time if
                // the clock arrives before the shot ends.
                recorded_at_unix_millis: None,
                // Filled in by the settle read, `SETTLE_MILLIS` after the pump stops. See
                // `complete_pending_settle`.
                final_weight_grams: None,
                final_volume_ml: None,
            };
            // Any shot still waiting for its drips is resolved before this one takes the
            // slot at the back of the history that the settle read writes to. This path
            // calls `start_shot` directly rather than through `start_manual_shot_log`, so
            // it does not inherit that method's flush and has to do it here.
            self.complete_pending_settle(true).await;

            // A manual brew already in progress hands its log over here rather than
            // keeping it: `start_shot` closes the open one as `Aborted`, and clearing the
            // flag is what stops the eventual `stop_brewing` from closing *this* log in its
            // place. The routine owns the shot from now on.
            self.manual_shot_active = false;
            self.shot_logger.start_shot(metadata);
            self.previous_routine_step = None;

            // Cleared here rather than only where a routine ends, so a routine started while
            // a previous one's loss timer was still armed does not inherit it.
            self.prerequisite_lost_since = None;
            self.current_routine = Some(routine_execution_context);
            variegated_log::emit_event(DebugEvent::RoutineStarted { index: routine_index.to_storage_index() });
        } else {
            log_error!("Routine not found: {}", routine_index);
        }
    }

    /// `cancelled` distinguishes the two ways a routine can end. The event is
    /// emitted here rather than at the call sites so the two stay mutually
    /// exclusive: a cancel is not a completion, and a host counting completions
    /// must not see both for one routine.
    async fn handle_routine_exit(&mut self, cancelled: bool) {
        if let Some(routine) = self.current_routine.take() {
            variegated_log::emit_event(if cancelled {
                DebugEvent::RoutineCancelled
            } else {
                DebugEvent::RoutineCompleted
            });

            // Get finally commands
            let default_status = Status::default();
            let status = self.previous_status.as_ref().unwrap_or(&default_status);
            let finally_commands = routine.finally(status);

            // In a single group setting, it always makes sense to stop brewing and water tap dispensing
            if self.group_brewing {
                self.stop_brewing().await;
            }
            if self.water_tap_dispensing {
                self.stop_water_tap_dispensing().await;
            }

            // `finally` runs *before* the restore, so that nothing a routine sets outlives
            // it. These commands are for actions -- stopping a brew, taring a scale -- and
            // any configuration one of them touches is undone by the restore below. That is
            // the intended reading rather than a side effect: a routine's effects end with
            // the routine.
            //
            // It used to run last, which made `finally` the one hole in that rule: a
            // `SetGroupPressure` there survived the routine and nothing said so.
            //
            // Unlike the single-boiler controller this needs no guard against resuming an
            // active state, because it never restored one: `saved_state` here is the `0u8`
            // stub passed at `RoutineExecutionContext::new`, and the explicit stops above are
            // what leave the machine idle.
            for cmd in finally_commands {
                self.handle_machine_command(cmd).await;
            }

            self.configuration = routine.saved_configuration.clone();

            // Save the restored persistent configuration
            self.save_persistent_configuration().await;
            self.curve_start_time = None;

            MachineCommandContext::finish_routine_shot_log(self);

            self.previous_routine_step = None;
        } else {
            log_warn!("No routine to exit");
        }
    }

    /// `TakeOverRoutine`: drop the routine and leave its brew running under manual control.
    ///
    /// [`Self::handle_routine_exit`] less the three things that end a shot: no `finally`, which
    /// is there to stop the brew; no `stop_brewing`; and no closing of the shot log, which is
    /// handed over instead. The configuration is restored exactly as on a cancel, and only
    /// then retargeted -- the restore would otherwise overwrite the retarget.
    async fn handle_routine_takeover(&mut self) {
        let Some(routine) = self.current_routine.take() else {
            // A press that raced the routine's own end, most likely.
            log_warn!("No routine to take over");
            return;
        };
        log_info!("Taking over routine {}; the brew continues", routine.routine_index);

        self.configuration = routine.saved_configuration.clone();
        self.save_persistent_configuration().await;
        self.hand_routine_brew_to_manual().await;

        self.previous_routine_step = None;
        self.prerequisite_lost_since = None;
    }
}

/// This machine's half of the shared pump loops.
///
/// Four accessors, and the limit loop and integral seeding come with them. See
/// [`crate::command::pump::PumpLoopContext`].
impl<
    'a,
    ChannelM: RawMutex,
    BoilerM: RawMutex,
    GroupM: RawMutex,
    WaterTapM: RawMutex,
    TankM: RawMutex,
    FillM: RawMutex,
    StorageM: RawMutex + 'static,
    SettingsStoreT: SettingsStorage<DualBoilerSingleGroupPersistentConfiguration>,
    RoutineRepoT: RoutineRepository,
    ScheduleStoreT: ScheduleStore,
    BluetoothStoreT: SettingsStorage<BluetoothAssociations>,
    WifiStoreT: SettingsStorage<StoredWifiCredentials>,
    UploadStoreT: SettingsStorage<ShotUploadConfig>,
    TimezoneStoreT: SettingsStorage<TimezoneSetting>,
    const N_CHANNEL: usize,
    const N_WATCH: usize,
    const N_SUBS: usize,
    const N_CONFIG_SUBS: usize
> command::pump::PumpLoopContext
    for DualBoilerSingleGroupController<'a, ChannelM, BoilerM, GroupM, WaterTapM, TankM, FillM, StorageM, SettingsStoreT, RoutineRepoT, ScheduleStoreT, BluetoothStoreT, WifiStoreT, UploadStoreT, TimezoneStoreT, N_CHANNEL, N_WATCH, N_SUBS, N_CONFIG_SUBS>
{
    /// The group's tunings, which on this machine live inside its `GroupConfiguration`.
    fn pump_loop_inputs(&mut self, quantity: PumpQuantity) -> (PidParameters, f32) {
        let pressure_params = self.configuration.persistent.group.pressure_pid_parameters;
        let flow_params = self.configuration.persistent.group.flow_rate_pid_parameters;
        let output_flow_params = self.configuration.persistent.group.output_flow_rate_pid_parameters;
        match quantity {
            PumpQuantity::Pressure => (
                pressure_params,
                self.group.get_pressure().unwrap_or(0.0) as f32,
            ),
            PumpQuantity::GroupFlowRate => (flow_params, self.input_flow_for_control()),
            PumpQuantity::OutputFlowRate => (
                output_flow_params,
                self.group.get_output_flow_rate().unwrap_or(0.0) as f32,
            ),
        }
    }

    /// What the pump is actually running at, already on its own 0-255 scale.
    ///
    /// This used to read the `FixedDutyCycle` **target** out of the ephemeral configuration,
    /// which is right only when the transfer comes from duty-cycle mode and is stale in every
    /// other case -- including closed-loop to closed-loop, where it holds whatever was last
    /// dialled into the duty-cycle screen. See
    /// [`PumpPidEngagement::last_commanded_duty`], which records the *limited* duty the pump
    /// was actually given.
    fn seeding_duty_cycle(&self) -> HexadecimalDutyCycleType {
        self.pump_pid_engagement.last_commanded_duty()
    }

    fn limit_pid(&mut self) -> &mut PidCtrl<f32> {
        &mut self.limit_pid
    }

    fn pump_pid(&mut self) -> &mut PidCtrl<f32> {
        &mut self.pump_pid
    }

    fn limit_engagement(&mut self) -> &mut LimitEngagement {
        &mut self.limit_engagement
    }
}

/// This machine's half of the shared command dispatcher.
///
/// The accessors hand the shared handlers a field; the behaviours below are the ones two
/// boilers, a steam wand and a plumbed tap genuinely do differently. See
/// [`crate::command::context`] for why the dispatch itself is not here.
impl<
    'a,
    ChannelM: RawMutex,
    BoilerM: RawMutex,
    GroupM: RawMutex,
    WaterTapM: RawMutex,
    TankM: RawMutex,
    FillM: RawMutex,
    StorageM: RawMutex + 'static,
    SettingsStoreT: SettingsStorage<DualBoilerSingleGroupPersistentConfiguration> + 'a,
    RoutineRepoT: RoutineRepository + 'a,
    ScheduleStoreT: ScheduleStore + 'a,
    BluetoothStoreT: SettingsStorage<BluetoothAssociations> + 'a,
    WifiStoreT: SettingsStorage<StoredWifiCredentials> + 'a,
    UploadStoreT: SettingsStorage<ShotUploadConfig> + 'a,
    TimezoneStoreT: SettingsStorage<TimezoneSetting> + 'a,
    const N_CHANNEL: usize,
    const N_WATCH: usize,
    const N_SUBS: usize,
    const N_CONFIG_SUBS: usize
> command::MachineCommandContext<'a>
    for DualBoilerSingleGroupController<'a, ChannelM, BoilerM, GroupM, WaterTapM, TankM, FillM, StorageM, SettingsStoreT, RoutineRepoT, ScheduleStoreT, BluetoothStoreT, WifiStoreT, UploadStoreT, TimezoneStoreT, N_CHANNEL, N_WATCH, N_SUBS, N_CONFIG_SUBS>
{
    type Configuration = DualBoilerSingleGroupConfiguration;
    type StorageM = StorageM;
    type ChannelM = ChannelM;
    type RoutineRepo = RoutineRepoT;
    type ScheduleStoreT = ScheduleStoreT;
    type Group = Group<'a, GroupM, N_WATCH>;

    fn group(&mut self) -> &mut Self::Group {
        &mut self.group
    }

    fn tank_water_level(&mut self) -> Option<WaterLevelType> {
        self.tank.as_mut().and_then(|tank| tank.get_water_level())
    }

    fn tank_empty_threshold(&self) -> Option<WaterLevelType> {
        // Through the live configuration rather than a copy of it. The copy this used to read
        // was cloned from `Default` at construction and never refreshed, so an operator's
        // stored threshold could not reach the guard that compares against it.
        self.configuration.tank_config(0).and_then(|tank| tank.empty_threshold)
    }

    fn curve_start_time_mut(&mut self) -> &mut Option<Instant> {
        &mut self.curve_start_time
    }

    async fn save_persistent_configuration(&mut self) {
        DualBoilerSingleGroupController::save_persistent_configuration(self).await
    }

    fn identify_publisher(
        &self,
    ) -> Option<&embassy_sync::watch::Sender<'a, Self::ChannelM, Instant, 2>> {
        self.identify_publisher.as_ref()
    }

    fn machine_config(&self) -> &MachineConfiguration {
        self.configuration.machine_config()
    }

    fn routine_running(&self) -> bool {
        self.current_routine.is_some()
    }

    fn shot_logging(&mut self) -> (&mut crate::ShotLogger, &mut variegated_controller_types::ShotAnnotations, &mut bool) {
        (&mut self.shot_logger, &mut self.pending_annotations, &mut self.manual_shot_active)
    }

    fn shot_log_sender(
        &self,
    ) -> Option<Sender<'a, Self::ChannelM, variegated_controller_types::ShotLog, 2>> {
        self.shot_log_sender
    }

    fn pending_settle(&mut self) -> &mut Option<Instant> {
        &mut self.pending_settle
    }

    /// Read the yield, then give the scale its idle configuration back.
    ///
    /// The volume derivation mirrors the live one in `send_status`, and deliberately so: a
    /// settled volume computed by a different rule from the series it terminates would make
    /// the last sample and the final figure disagree for reasons no reader could see. Weight
    /// at ~1 g/mL first, the input volume since first drop second — the difference being that
    /// both inputs here are the ones captured at brew stop, because the live ones are gone.
    ///
    /// **The reconfiguration goes after the read, and that ordering is the whole point.**
    /// `stop_brewing` used to re-enable zero tracking immediately; two seconds of a scale
    /// auto-zeroing under a full cup is exactly how a 36 g shot comes to be recorded as 0.
    async fn take_settled_output(
        &mut self,
    ) -> (
        Option<variegated_controller_types::WeightType>,
        Option<OutputVolumeType>,
    ) {
        let weight = self.group.get_output_weight();
        let volume = if let Some(weight) = weight {
            Some(weight as OutputVolumeType)
        } else if let (Some(first_drop_vol), Some(current_vol)) = (
            self.settle_input_volume_at_first_drop,
            self.group.get_input_volume(),
        ) {
            Some(current_vol - first_drop_vol)
        } else {
            None
        };
        self.settle_input_volume_at_first_drop = None;

        let _ = self
            .group
            .scale_set_configuration(ScaleConfiguration {
                zero_tracking: Some(true),
                smoothing: Some(false),
            })
            .await;

        (weight, volume)
    }

    // ---- Shared state ----------------------------------------------------------------

    fn configuration_mut(&mut self) -> &mut Self::Configuration {
        &mut self.configuration
    }

    fn routine_repository(&self) -> &'static Mutex<Self::StorageM, Self::RoutineRepo> {
        self.routine_repository
    }

    fn schedule_store(&self) -> &'static Mutex<Self::StorageM, Self::ScheduleStoreT> {
        self.schedule_store
    }

    fn note_configuration_publish(&mut self, publish: command::Publish) {
        self.configuration_publish_pending |= publish.wanted();
    }

    fn storage_command_sender(&self) -> Sender<'a, Self::ChannelM, StorageCommand, 4> {
        self.storage_command_sender
    }

    fn bluetooth(
        &mut self,
    ) -> (&mut BluetoothAssociations, &mut BluetoothScanStatus, &mut Option<Instant>) {
        (
            &mut self.bluetooth_associations,
            &mut self.bluetooth_status,
            &mut self.bluetooth_scan_deadline,
        )
    }

    fn bluetooth_scan_sender(&self) -> Option<Sender<'a, Self::ChannelM, u16, 2>> {
        self.bluetooth_scan_sender
    }

    fn refusal_sender(
        &self,
    ) -> Option<Sender<'a, Self::ChannelM, crate::command::shot::RefusalReason, 2>> {
        self.refusal_sender
    }

    fn machine_mode(&self) -> MachineMode {
        self.configuration.ephemeral.mode
    }

    fn service_action_mut(&mut self) -> &mut Option<ServiceAction> {
        &mut self.service_action
    }

    fn service_action_publisher(
        &self,
    ) -> Option<
        &embassy_sync::watch::Sender<
            'a,
            Self::ChannelM,
            Option<ServiceAction>,
            { command::service::SERVICE_ACTION_WATCH_RECEIVERS },
        >,
    > {
        self.service_action_publisher.as_ref()
    }

    async fn actuate_service_action(
        &mut self,
        action: Option<ServiceAction>,
    ) -> Result<(), command::service::ServiceRefusal> {
        let Some(mechanism) = &mut self.service_mechanism else {
            return if action.is_some() { Err(command::service::ServiceRefusal::NotFitted) } else { Ok(()) };
        };
        mechanism.set_operation(action).await.map_err(|error| match error {
            ServiceMechanismError::Busy => command::service::ServiceRefusal::Busy,
            ServiceMechanismError::NotFitted => command::service::ServiceRefusal::NotFitted,
        })
    }

    type BluetoothSink = crate::settings::LockedStore<'static, StorageM, BluetoothStoreT>;
    type WifiSink = crate::settings::LockedStore<'static, StorageM, WifiStoreT>;
    type UploadSink = crate::settings::LockedStore<'static, StorageM, UploadStoreT>;
    type TimezoneSink = crate::settings::LockedStore<'static, StorageM, TimezoneStoreT>;

    fn bluetooth_store(&mut self) -> (&mut Self::BluetoothSink, &BluetoothAssociations) {
        (&mut self.bluetooth_store, &self.bluetooth_associations)
    }

    fn wifi_store(&mut self) -> (&mut Self::WifiSink, &StoredWifiCredentials) {
        (&mut self.wifi_store, &self.wifi_credentials)
    }

    fn upload_store(&mut self) -> (&mut Self::UploadSink, &ShotUploadConfig) {
        (&mut self.shot_upload_store, &self.shot_upload_config)
    }

    fn timezone_store(&mut self) -> (&mut Self::TimezoneSink, &TimezoneSetting) {
        (&mut self.timezone_store, &self.timezone)
    }

    fn mark_configuration_publish(&mut self) {
        self.configuration_publish_pending = true;
    }

    fn mark_wifi_publish(&mut self) {
        self.wifi_publish_pending = true;
    }

    fn mark_shot_upload_publish(&mut self) {
        self.shot_upload_publish_pending = true;
    }

    fn wifi_credentials_mut(&mut self) -> &mut StoredWifiCredentials {
        &mut self.wifi_credentials
    }

    fn wifi_provisioning_sender(&self) -> Option<Sender<'a, Self::ChannelM, u32, 2>> {
        self.wifi_provisioning_sender
    }

    fn shot_upload_config_mut(&mut self) -> &mut ShotUploadConfig {
        &mut self.shot_upload_config
    }

    fn timezone_mut(&mut self) -> &mut TimezoneSetting {
        &mut self.timezone
    }

    fn pending_annotations_mut(&mut self) -> &mut variegated_controller_types::ShotAnnotations {
        &mut self.pending_annotations
    }

    fn shot_log_query_sender(
        &self,
    ) -> Option<Sender<'a, Self::ChannelM, crate::shot_log_query::ShotLogQuery, 1>> {
        self.shot_log_query_sender
    }

    fn set_comms_status(&mut self, status: CommsStatus) {
        self.comms_status = Some(status);
        self.comms_status_received_instant = Some(Instant::now());
    }

    /// This machine has more ways to be occupied than the single-boiler one, including a steam
    /// wand when it has one.
    fn is_busy(&self) -> bool {
        let busy =
            self.group_brewing || self.water_tap_dispensing || self.current_routine.is_some();
        #[cfg(feature = "pwm-steam-valve")]
        let busy = busy || self.steam_wand.get_steaming_state();
        busy
    }

    // ---- Machine-specific behaviour --------------------------------------------------

    async fn start_brewing(&mut self) {
        if self.configuration.ephemeral.mode != MachineMode::On {
            log_warn!("Cannot start brewing while not in On mode");
            return;
        }

        if self.should_block_water_operation() {
            self.note_refusal(
                "start_brewing_water_tank_low",
                crate::command::shot::RefusalReason::TankEmpty,
            );
            return;
        }

        // Unconditional, unlike the steam exclusion below. `allow_simultaneous_operations` is
        // about running the two boilers at once -- brewing while steaming -- and the tap is not
        // a boiler: it shares the pump and the same body of brew water with the group. There is
        // no configuration under which starting a shot into a running tap is what the user
        // meant.
        if self.water_tap_dispensing {
            log_warn!("Cannot start brewing while dispensing water");
            variegated_log::emit_event(DebugEvent::InterlockTripped {
                interlock: name("start_brewing_water_tap_active"),
            });
            return;
        }

        DualBoilerSingleGroupController::start_brewing(self).await;
    }

    async fn stop_brewing(&mut self) {
        DualBoilerSingleGroupController::stop_brewing(self).await;
    }

    async fn start_water_tap(&mut self) {
        if self.configuration.ephemeral.mode != MachineMode::On {
            log_warn!("Cannot start pumping while not in On mode");
            return;
        }

        if self.should_block_water_operation() {
            self.note_refusal(
                "water_tap_water_tank_low",
                crate::command::shot::RefusalReason::TankEmpty,
            );
            return;
        }

        // The other half of the brew/tap exclusion above, and unconditional for the same reason.
        if self.group_brewing {
            log_warn!("Cannot start water tap while brewing");
            variegated_log::emit_event(DebugEvent::InterlockTripped {
                interlock: name("water_tap_brewing_active"),
            });
            return;
        }

        // Steam blocks the tap but the tap does not block steam, and the asymmetry is
        // deliberate. Steam is a valve the user is holding a jug under; refusing to open it
        // leaves the panel button doing nothing, and the GS3's steam button steps a
        // three-position cycle (`SteamValveStep`, in variegated-machine-menu) whose next press
        // would then skip a position until `Status` caught up. Refusing the tap has neither
        // problem: its button reads `is_dispensing` back out of `Status` and is a plain toggle.
        #[cfg(feature = "pwm-steam-valve")]
        if self.steam_wand.get_steaming_state() {
            log_warn!("Cannot start water tap while steaming");
            variegated_log::emit_event(DebugEvent::InterlockTripped {
                interlock: name("water_tap_steaming_active"),
            });
            return;
        }

        self.start_water_tap_dispensing().await;
    }

    async fn stop_water_tap(&mut self) {
        self.stop_water_tap_dispensing().await;
    }

    async fn start_steaming(&mut self, _index: SteamWandIndex) {
        #[cfg(not(feature = "pwm-steam-valve"))]
        {
            log_warn!("Steam wand commands are not supported without the pwm-steam-valve feature");
        }
        #[cfg(feature = "pwm-steam-valve")]
        {
            if self.configuration.ephemeral.mode != MachineMode::On {
                log_warn!("Cannot start steaming while not in On mode");
                return;
            }

            // The one thing `allow_simultaneous_operations` actually names: both boilers working
            // at once. Inert at the default, which is `true` on every configuration in this tree
            // -- brewing and steaming together is the point of a dual boiler.
            if !self.configuration.persistent.allow_simultaneous_operations && self.group_brewing {
                log_warn!("Cannot start steaming while brewing (simultaneous operations disabled)");
                variegated_log::emit_event(DebugEvent::InterlockTripped {
                    interlock: name("steam_brewing_active"),
                });
                return;
            }

            DualBoilerSingleGroupController::start_steaming(self).await;
        }
    }

    async fn stop_steaming(&mut self, _index: SteamWandIndex) {
        #[cfg(not(feature = "pwm-steam-valve"))]
        {
            log_warn!("Steam wand commands are not supported without the pwm-steam-valve feature");
        }
        #[cfg(feature = "pwm-steam-valve")]
        {
            DualBoilerSingleGroupController::stop_steaming(self).await;
        }
    }

    async fn set_steam_valve_openness(&mut self, _index: SteamWandIndex, openness: ValveOpenType) {
        #[cfg(not(feature = "pwm-steam-valve"))]
        {
            let _ = openness;
            log_warn!("Steam wand commands are not supported without the pwm-steam-valve feature");
        }
        #[cfg(feature = "pwm-steam-valve")]
        {
            DualBoilerSingleGroupController::set_steam_valve_openness(self, openness).await;
        }
    }

    /// Two flags, where the single-boiler machine runs a mode table: this one has two elements
    /// and enabling one says nothing about the other.
    async fn set_boiler_enabled(&mut self, enable: bool, index: BoilerIndex) {
        let verb = if enable { "Enabling" } else { "Disabling" };
        match index {
            0 => {
                log_info!("{} brew boiler", verb);
                self.brew_boiler_enabled = enable;
            }
            1 => {
                log_info!("{} steam boiler", verb);
                self.steam_boiler_enabled = enable;
            }
            _ => log_warn!("Invalid boiler index: {}", index),
        }
    }

    async fn set_machine_mode(&mut self, mode: MachineMode) {
        log_info!("Setting machine mode to {:?}", mode);
        self.configuration.ephemeral.mode = mode;
        if mode != MachineMode::On {
            // Stop brewing and water tap dispensing if not in On mode
            if self.group_brewing {
                DualBoilerSingleGroupController::stop_brewing(self).await;
            }
            if self.water_tap_dispensing {
                self.stop_water_tap_dispensing().await;
            }
        }
    }

    /// Queued, unlike the single-boiler machine's, which runs it inline: this controller
    /// reaches its configuration store through a mutex the storage task also holds.
    async fn optimize_configuration_storage(&mut self) {
        log_info!("Sending OptimizeConfiguration to storage task");
        if self
            .storage_command_sender
            .try_send(StorageCommand::OptimizeConfiguration)
            .is_err()
        {
            log_warn!("Failed to send OptimizeConfiguration command: channel full");
        }
    }

    /// This board already republishes every 10 seconds, so the command is not load-bearing here
    /// the way it is on a single-boiler machine -- but it is implemented all the same, because
    /// a consumer that has just come up should not have to wait out someone else's timer.
    async fn request_configuration(&mut self) {
        log_info!("Configuration republish requested");
        self.publish_general_configuration().await;
    }

    async fn set_group_pump_configuration(
        &mut self,
        index: GroupIndex,
        config: variegated_controller_types::PumpConfiguration,
    ) {
        if index != 0 {
            log_error!("Invalid group index for pump configuration: {}", index);
            return;
        }
        log_info!("Setting group pump configuration: {:?}", config);
        self.configuration.persistent.group.pump_configuration = Some(config);
        self.save_persistent_configuration().await;
    }

    async fn set_water_tap_pump_configuration(
        &mut self,
        index: WaterTapIndex,
        config: variegated_controller_types::PumpConfiguration,
    ) {
        if index != 0 {
            log_error!("Invalid water tap index for pump configuration: {}", index);
            return;
        }
        log_info!("Setting water tap pump configuration: {:?}", config);
        self.configuration.persistent.water_tap.pump_configuration = Some(config);
        self.save_persistent_configuration().await;
    }

    /// Only the steam/service boiler fills, so only index 1 is meaningful here.
    async fn set_fill_pump_configuration(
        &mut self,
        index: BoilerIndex,
        config: variegated_controller_types::PumpConfiguration,
    ) {
        if index != 1 {
            log_error!(
                "Invalid boiler index for fill pump configuration: {} (only boiler 1 supports filling)",
                index
            );
            return;
        }
        log_info!("Setting fill pump configuration: {:?}", config);
        match self.configuration.persistent.steam_boiler.fill_config {
            Some(ref mut fill_config) => fill_config.pump_configuration = Some(config),
            None => {
                self.configuration.persistent.steam_boiler.fill_config = Some(FillConfiguration {
                    fill_threshold: None,
                    pump_configuration: Some(config),
                })
            }
        }
        self.save_persistent_configuration().await;
    }

    async fn set_heating_element_interlock(&mut self, enabled: bool) {
        log_info!("Setting heating element interlock: {}", enabled);
        self.configuration.persistent.machine.heating_element_interlock = enabled;
        self.interlock_enabled_signal.signal(enabled);
        self.save_persistent_configuration().await;
    }

    async fn set_prevent_start_on_empty_tank(&mut self, enabled: bool) {
        log_info!("Setting prevent start on empty tank: {}", enabled);
        self.configuration.machine_config_mut().prevent_start_on_empty_tank = enabled;
        self.save_persistent_configuration().await;
    }

    async fn set_allow_continue_on_empty_tank(&mut self, enabled: bool) {
        log_info!("Setting allow continue on empty tank: {}", enabled);
        self.configuration.machine_config_mut().allow_continue_on_empty_tank = enabled;
        self.save_persistent_configuration().await;
    }

    async fn set_tank_configuration(
        &mut self,
        index: variegated_controller_types::TankIndex,
        config: variegated_controller_types::TankConfiguration,
    ) {
        // The resolver *is* the index guard: a tank this machine does not have resolves to
        // nothing, which is the same refusal every other indexed command makes. Writing it to
        // tank 0 instead would silently accept a setting meant for something else.
        let Some(slot) = self.configuration.tank_config_mut(index) else {
            command::refuse("SetTankConfiguration", "this machine has one tank");
            return;
        };
        // Unchanged means nothing to save, as `SetGroupBrewActions` does. The store skips an
        // identical write anyway, but returning here also skips the lock and the log line.
        if *slot == config {
            return;
        }
        log_info!("Setting tank configuration: {:?}", config);
        *slot = config;
        self.save_persistent_configuration().await;
    }

    async fn set_heating_element_contention_strategy(
        &mut self,
        strategy: variegated_controller_types::HeatingElementContentionStrategy,
    ) {
        log_info!("Setting heating element contention strategy: {:?}", strategy);
        self.configuration.persistent.heating_element_contention_strategy = strategy;
        self.contention_strategy_signal.signal(strategy);
        self.save_persistent_configuration().await;
    }

    async fn set_water_dispersal_pump_strategy(
        &mut self,
        index: WaterTapIndex,
        strategy: WaterDispersalPumpStrategy,
    ) {
        log_info!("Setting water dispersal pump strategy for water tap {}: {:?}", index, strategy);
        self.configuration.persistent.water_tap.pump_strategy = strategy;
        self.save_persistent_configuration().await;
    }
}