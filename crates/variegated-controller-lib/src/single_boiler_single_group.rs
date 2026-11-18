extern crate alloc;

use variegated_log::{log_error, log_info, log_warn};
use variegated_controller_types::debug::{name, CheckinDetail, CheckinStatus, DebugEvent};
use embassy_sync::blocking_mutex::raw::RawMutex;
use embassy_sync::channel::{Receiver, Sender};
use embassy_sync::mutex::Mutex;
use embassy_sync::pubsub::Publisher;
use embassy_rp::watchdog::Watchdog;
// The only `with_timeout` left here guards the schedule read on the configuration publish
// path; every timed store access a *command* makes now lives in `crate::command::stores`,
// which owns the lock and the timeout together.
use embassy_time::{Instant, Timer, with_timeout};
use heapless::index_map::FnvIndexMap;
use movavg::MovAvg;
use variegated_control_algorithm::pid::{PidCtrl, PidIn, PidOut};
use variegated_hal::{Boiler, Group, Tank, PeripheralRegistry, ServiceMechanism, ServiceMechanismError};
use variegated_controller_types::ServiceAction;
use variegated_controller_types::{BoilerControlMode, BoilerControlState, BoilerIndex, BoilerStatus, BrewStatus, CommsStatus, Configuration, DutyCycleType, FlowRateType, GroupIndex, HexadecimalDutyCycleType, InputVolumeType, GroupBrewControlMode, GroupBrewControlState, PidParameters, BrewLimitStatus, GroupStatus, MachineCommand, MachineConfiguration, MachineMode, Output, PumpOutput, SteamWandIndex, ValveOpenType, WaterTapIndex, WaterDispersalPumpStrategy, RoutineIndex, SingleBoilerSingleGroupControllerState, Status, MachineDefinition, PumpFlowModel, TankStatus, WaterLevelType, RoutineParameters, OutputVolumeType, StorageCommand};
use crate::command;
use crate::command::pump::{PumpLoopContext, PumpQuantity};
use crate::command::MachineCommandContext;
use crate::command::ConfigurationAccess;
use crate::routine::{RoutineExecutionContext, RoutineRepository};
use crate::schedule::ScheduleStore;
use variegated_controller_types::SingleBoilerSingleGroupControllerBoilers::{BrewBoiler, VirtualSteamBoiler};
use variegated_controller_types::SingleGroupControllerGroups::SingleGroup;
use variegated_hal::scale::ScaleConfiguration;
use variegated_timekeeping::TimeKeeper;
use crate::settings::SettingsStorage;
use crate::pump_transfer::{PumpPidEngagement, PumpPidTransfer};
use crate::pump_limit::{self, LimitEngagement};
use variegated_controller_types::bluetooth::{
    BluetoothAssociations, BluetoothScanStatus,
};
use variegated_controller_types::shot_upload::ShotUploadConfig;
use variegated_controller_types::timezone::TimezoneSetting;
use variegated_controller_types::wifi::StoredWifiCredentials;

// The configuration types, their stored representation and their projection onto
// `Configuration` live in `crate::single_boiler_config`, which is ungated where this module
// is not. Re-exported rather than moved-and-repointed so that every caller -- the firmware,
// the menu, the debug bridge -- keeps naming them here. See that module's docs for why the
// split exists.
pub use crate::single_boiler_config::{
    SingleBoilerSingleGroupConfiguration, SingleBoilerSingleGroupEphemeralConfiguration,
    SingleBoilerSingleGroupPersistentConfiguration, SingleBoilerSingleGroupPidParameters,
};

pub struct SingleBoilerSingleGroupController<
    'a,
    ChannelM: RawMutex,
    M: RawMutex,
    StorageM: RawMutex + 'static,
    SettingsStoreT: SettingsStorage<SingleBoilerSingleGroupPersistentConfiguration>,
    RoutineRepoT: RoutineRepository + 'static,
    ScheduleStoreT: ScheduleStore + 'static,
    BluetoothStoreT: SettingsStorage<BluetoothAssociations>,
    WifiStoreT: SettingsStorage<StoredWifiCredentials>,
    UploadStoreT: SettingsStorage<ShotUploadConfig>,
    TimezoneStoreT: SettingsStorage<TimezoneSetting>,
    const N_CHANNEL: usize,
    const N_WATCH: usize,
    const N_SUBS: usize,
    const N_CONFIG_SUBS: usize
> {
    command_channel_receiver: Receiver<'a, ChannelM, MachineCommand, N_CHANNEL>,
    status_channel_sender: Publisher<'a, ChannelM, Status, 1, N_SUBS, 1>,
    configuration_channel_sender: Publisher<'a, ChannelM, Configuration, 1, N_CONFIG_SUBS, 1>,
    boiler: Boiler<'a, M, N_WATCH>,
    group: Group<'a, M, N_WATCH>,
    tank: Option<Tank<'a, M, N_WATCH>>,
    state: SingleBoilerSingleGroupControllerState,
    boiler_pid: PidCtrl<f32>,
    pump_pid: PidCtrl<f32>,
    /// Whether `pump_pid` currently owns the pump, and what the pump is running at. See
    /// [`crate::pump_transfer`] — without it the PID wound up while open-loop control held
    /// the output, and took over from a standing start when it got it back.
    pump_pid_engagement: PumpPidEngagement,
    /// The limit loop, when one is armed. A second controller against the same actuator,
    /// selected against `pump_pid` by taking the lower output — see [`crate::pump_limit`].
    limit_pid: PidCtrl<f32>,
    limit_engagement: LimitEngagement,
    /// What the last `update_pump` decided about the limit, for the status publisher — which
    /// runs on its own cadence and cannot recompute it. See [`GroupStatus::brew_limit`].
    last_brew_limit: Option<BrewLimitStatus>,
    /// The **resolved** brew target the last `update_pump` acted on, for the status publisher
    /// — same reason as `last_brew_limit`. See the dual-boiler controller's copy for why this
    /// is remembered rather than recomputed as `pump_pid.setpoint`, which is only ever written
    /// in the closed-loop arms.
    last_brew_target: Option<variegated_controller_types::BrewControlTarget>,
    configuration_store: SettingsStoreT,
    /// The machine's configuration, persistent and ephemeral halves together.
    ///
    /// One field rather than two, matching the dual-boiler. They were split here, and
    /// `current_configuration` rebuilt the pair into a `SingleBoilerSingleGroupConfiguration`
    /// -- cloning both halves -- every time the publish path wanted to compare against the
    /// last one. Keeping the whole value means the command handlers in [`crate::command`]
    /// can take it through one [`crate::command::ConfigurationAccess`] impl, which is what
    /// lets the two machines share those handlers at all.
    configuration: SingleBoilerSingleGroupConfiguration,
    // No `machine_config`, `tank_config` or `boiler_config` either, and for a sharper version
    // of `group_config`'s reason below. Those three were not merely unread -- they *were* read,
    // by the empty-tank guard and the dry-fire check, out of copies the firmware built from
    // `::default()` and nothing ever refreshed. Both now resolve through
    // `crate::command::ConfigurationAccess`, which on this machine answers with a constant for
    // the machine-wide settings and `None` for the tank and the boiler, because it stores
    // neither.
    //
    // No `group_config`. It was accepted as a constructor argument, stored, and never read:
    // the group configuration this controller publishes is built from
    // `config.persistent.pid_parameters` and `config.ephemeral` further down. So the
    // argument was ignored, and the field was a copy of something that never applied. The
    // parameter is gone too -- the Silvia firmware passed `GroupConfiguration::default()`,
    // so nothing observable changes.
    routine_repository: &'static Mutex<StorageM, RoutineRepoT>,
    /// Where this machine's schedules live.
    ///
    /// Behind a `&'static Mutex` rather than owned, matching the routine repository and the
    /// dual-boiler's twin: the scheduler task holds the same store and needs it for the whole
    /// life of the program. See `crate::schedule::run_schedule`, which is the other holder.
    schedule_store: &'static Mutex<StorageM, ScheduleStoreT>,
    /// Where an optimization request goes, rather than being run here.
    ///
    /// See the `OptimizeRoutineStorage` arm: on a flash-backed repository that call erases
    /// and rewrites the whole range, and this loop is the one holding the boiler.
    storage_command_sender: Sender<'a, ChannelM, StorageCommand, 4>,
    current_routine: Option<RoutineExecutionContext<SingleBoilerSingleGroupControllerState, SingleBoilerSingleGroupConfiguration>>,
    shot_logger: crate::shot_log::ShotLogger,
    previous_routine_step: Option<usize>,
    shot_log_sender: Option<Sender<'a, ChannelM, variegated_controller_types::ShotLog, 2>>,
    /// Whether the currently open shot log was opened by `started_brewing` rather than by a
    /// routine. Only that kind is closed by `stopped_brewing`; see `finish_manual_shot_log`.
    manual_shot_active: bool,
    /// When the finished shot's yield may be read, if one is waiting. See the equivalent
    /// field in `dual_boiler_single_group` and [`crate::shot_log::SETTLE_MILLIS`].
    pending_settle: Option<Instant>,
    /// Annotations waiting to be stamped onto the next shot. See the equivalent field in
    /// `dual_boiler_single_group` for why this is RAM-only and cleared in full.
    pending_annotations: variegated_controller_types::ShotAnnotations,
    /// Where a request that has to touch the card goes -- `None` on every single-boiler
    /// build today, since none has shot-log storage. Carried anyway so the two
    /// controllers interpret a `MachineCommand` the same way; see the equivalent field in
    /// `dual_boiler_single_group`.
    shot_log_query_sender:
        Option<Sender<'a, ChannelM, crate::shot_log_query::ShotLogQuery, 1>>,
    /// Whether an SD card is inserted, or `None` when this build has no SD storage --
    /// which is every single-boiler build today. See the equivalent field in
    /// `dual_boiler_single_group` for why this is an atomic.
    ///
    /// Carried even though no caller supplies it, so the two controllers assemble
    /// `Status` the same way. A field present in one and absent from the other is how
    /// they drift into needing separate handling for the same wire type.
    sd_card_present: Option<&'a core::sync::atomic::AtomicBool>,
    previous_status: Option<Status>,
    temperature_movavg: MovAvg<f32, f32, 10>,
    brew_start_time: Option<Instant>,
    brew_start_input_volume: Option<InputVolumeType>,
    accumulated_extracted_solids: Option<f32>,
    last_extraction_time: Option<Instant>,
    previous_brew: Option<crate::PreviousBrewInfo>,
    curve_start_time: Option<Instant>,
    /// Which phase of the shot the machine is in. Driven by `update_shot_state` below.
    ///
    /// This machine has no conductivity probe, so the first drop can only be seen by weight
    /// and only once the puck has saturated; without a scale paired the state legitimately
    /// stops at `Saturation`. See `crate::shot_state` for why a missing signal removes a
    /// transition rather than defaulting to a number.
    shot_state: crate::ShotStateTracker,

    /// Input flow estimated from the pump model and corrected against the flowmeter's exact
    /// cumulative count, rather than differenced out of it. See the dual-boiler twin.
    ///
    /// Holds this machine's pump model, which `send_status` also reads for `pump_flow_rate`.
    input_flow_estimator: crate::FlowEstimator,
    /// What the estimator said on the last pass, for `send_status` to publish. `None` is "no
    /// estimate", never "no flow".
    last_fused_input_flow_rate: Option<FlowRateType>,

    comms_status: Option<CommsStatus>,
    comms_status_received_instant: Option<Instant>,
    peripheral_registry: &'a PeripheralRegistry<'a>,
    /// What this machine declares it can sense -- the capability half of a prerequisite
    /// check, which `peripheral_registry` cannot answer. See the dual-boiler twin.
    machine_definition: &'a MachineDefinition,
    /// Since when a running routine's prerequisites have been unmet, if they are.
    prerequisite_lost_since: Option<Instant>,
    /// `Option` because the caller decides whether this board's WATCHDOG peripheral is
    /// available to claim, not this controller -- same shape as the dual-boiler one.
    watchdog: Option<Watchdog>,

    // Bluetooth peripheral associations. See the equivalent block in
    // `dual_boiler_single_group` for why these get a store of their own rather than a
    // field on the persistent configuration.
    //
    // A single-boiler machine has a comms processor like any other, so it can carry a
    // Bluetooth scale or a water sensor; nothing about this is dual-boiler-specific.
    // Wrapped in `OwnedStore` because this machine owns its stores outright, where the
    // dual-boiler reaches the same ones through a mutex. That wrapper is the whole of the
    // difference between the two machines' `save_*` methods, which are now one set on
    // `crate::command::MachineCommandContext`.
    bluetooth_store: crate::settings::OwnedStore<BluetoothStoreT>,
    bluetooth_associations: BluetoothAssociations,
    bluetooth_associations_loaded: bool,
    bluetooth_scan_sender: Option<Sender<'a, ChannelM, u16, 2>>,
    /// Where a refusal goes for a panel to announce. See `MachineCommandContext::note_refusal`.
    ///
    /// `None` on this machine today: its display has no notice vocabulary, so a refusal here is
    /// logged and not drawn. The parameter exists anyway because the refusal is decided in
    /// shared code, and a machine that grows a panel should not also have to grow a seam.
    refusal_sender: Option<Sender<'a, ChannelM, crate::command::shot::RefusalReason, 2>>,
    bluetooth_status: BluetoothScanStatus,
    configuration_publish_pending: bool,
    bluetooth_scan_deadline: Option<Instant>,

    // Wi-Fi credentials, at their own key in the settings flash range. Same reasoning as
    // the Bluetooth store above; only the payload type and the key differ.
    wifi_store: crate::settings::OwnedStore<WifiStoreT>,
    wifi_credentials: StoredWifiCredentials,
    wifi_credentials_loaded: bool,
    // Credentials do *not* ride on the `Configuration` publish -- that path ends at the
    // browser and a password has no business on it -- so a change announces itself.
    wifi_publish_pending: bool,
    wifi_provisioning_sender: Option<Sender<'a, ChannelM, u32, 2>>,
    // Where `IdentifyMachine` goes, carrying the instant it was handled. A `Watch` rather than
    // a channel: only the latest request matters, and a second Identify arriving mid-flash
    // should extend it rather than queue behind it. `None` on a machine with no display to
    // flash, in which case Identify does nothing, which the Improv spec explicitly allows.
    identify_publisher: Option<embassy_sync::watch::Sender<'a, ChannelM, Instant, 2>>,
    // What carries out `SetServiceAction`. `None` refuses every service operation.
    service_mechanism: Option<alloc::boxed::Box<dyn ServiceMechanism + 'a>>,
    // The service operation this controller started, if any.
    service_action: Option<ServiceAction>,
    // Where the running service operation goes, for the panel's service screen.
    service_action_publisher: Option<
        embassy_sync::watch::Sender<'a, ChannelM, Option<ServiceAction>, { command::service::SERVICE_ACTION_WATCH_RECEIVERS }>,
    >,
    // Raised by `AppDebugOp::ClearWifiCredentials`. Not a `MachineCommand`, so it has no route
    // into `handle_command` and is polled in the task loop instead. A `Signal` because the
    // request carries no payload and two clears in a row are one clear.
    clear_wifi_credentials_signal: &'static embassy_sync::signal::Signal<
        embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex,
        (),
    >,
    // Where credentials go for the transceiver to put on the link. A `Watch` rather than a
    // channel because only the latest value matters.
    wifi_credentials_publisher: Option<embassy_sync::watch::Sender<'a, ChannelM, StoredWifiCredentials, 2>>,

    // Where finished shot logs are uploaded, at its own key in the settings flash range.
    // Same shape and same reasoning as the Wi-Fi trio above: its own key rather than a
    // field on the persistent configuration, and its own publish rather than riding
    // `Configuration`, because the token is a secret and that path ends at the browser.
    shot_upload_store: crate::settings::OwnedStore<UploadStoreT>,
    shot_upload_config: ShotUploadConfig,
    timezone_store: crate::settings::OwnedStore<TimezoneStoreT>,
    /// The machine's timezone, as stored. Applied to the `TimeKeeper` at boot and on change.
    ///
    /// This board has no scheduler, so the zone reaches only `Status::current_local_time` and
    /// the browser -- but it is the same setting on the same key, and a machine whose clock
    /// reads UTC while the dual-boiler's reads local would be a difference with no reason
    /// behind it.
    timezone: TimezoneSetting,
    /// Whether the lazy load below has run. An *empty* zone is a legitimate answer (UTC), so
    /// this cannot be inferred from the value.
    timezone_loaded: bool,
    shot_upload_config_loaded: bool,
    shot_upload_publish_pending: bool,
    shot_upload_config_publisher: Option<embassy_sync::watch::Sender<'a, ChannelM, ShotUploadConfig, 2>>,

    /// Where this loop reports its own health. See `with_checkin`.
    checkin: variegated_checkin::CheckinHandle,
}

impl<
    'a,
    ChannelM: RawMutex,
    M: RawMutex,
    StorageM: RawMutex + 'static,
    SettingsStoreT: SettingsStorage<SingleBoilerSingleGroupPersistentConfiguration> + 'a,
    RoutineRepoT: RoutineRepository + 'static,
    ScheduleStoreT: ScheduleStore + 'static,
    BluetoothStoreT: SettingsStorage<BluetoothAssociations> + 'a,
    WifiStoreT: SettingsStorage<StoredWifiCredentials> + 'a,
    UploadStoreT: SettingsStorage<ShotUploadConfig> + 'a,
    TimezoneStoreT: SettingsStorage<TimezoneSetting> + 'a,
    const N_CHANNEL: usize,
    const N_WATCH: usize,
    const N_SUBS: usize,
    const N_CONFIG_SUBS: usize
> SingleBoilerSingleGroupController<'a, ChannelM, M, StorageM, SettingsStoreT, RoutineRepoT, ScheduleStoreT, BluetoothStoreT, WifiStoreT, UploadStoreT, TimezoneStoreT, N_CHANNEL, N_WATCH, N_SUBS, N_CONFIG_SUBS> {
    fn current_configuration(&self) -> SingleBoilerSingleGroupConfiguration {
        self.configuration.clone()
    }
    pub fn new(
        command_channel_receiver: Receiver<'a, ChannelM, MachineCommand, N_CHANNEL>,
        status_channel_sender: Publisher<'a, ChannelM, Status, 1, N_SUBS, 1>,
        configuration_channel_sender: Publisher<'a, ChannelM, Configuration, 1, N_CONFIG_SUBS, 1>,
        boiler: Boiler<'a, M, N_WATCH>,
        group: Group<'a, M, N_WATCH>,
        tank: Option<Tank<'a, M, N_WATCH>>,
        settings_store: SettingsStoreT,
        routine_repository: &'static Mutex<StorageM, RoutineRepoT>,
        schedule_store: &'static Mutex<StorageM, ScheduleStoreT>,
        storage_command_sender: Sender<'a, ChannelM, StorageCommand, 4>,
        peripheral_registry: &'a PeripheralRegistry<'a>,
        machine_definition: &'a MachineDefinition,
        // This machine's fitted pump constants. Per machine rather than per pump: see
        // `PumpFlowModel`.
        pump_flow_model: PumpFlowModel,
        bluetooth_store: BluetoothStoreT,
        // Where an accepted `ScanForBluetoothPeripherals` goes, carrying the duration in
        // milliseconds. `None` on a machine whose comms processor is not wired for it, in
        // which case scan requests are refused rather than silently dropped.
        bluetooth_scan_sender: Option<Sender<'a, ChannelM, u16, 2>>,
        // Where a refused water operation goes, for a panel to say so. `None` on this machine:
        // its display has no notice to draw one with.
        refusal_sender: Option<Sender<'a, ChannelM, crate::command::shot::RefusalReason, 2>>,
        wifi_store: WifiStoreT,
        // Where an accepted `OpenWifiProvisioningWindow` goes, carrying the duration in
        // milliseconds; zero means close. `None` on a machine whose comms processor is not
        // wired for it, in which case requests are refused rather than silently dropped.
        wifi_provisioning_sender: Option<Sender<'a, ChannelM, u32, 2>>,
        // Where credentials go for the transceiver to put on the link. `None` on a machine
        // with no comms processor.
        wifi_credentials_publisher: Option<embassy_sync::watch::Sender<'a, ChannelM, StoredWifiCredentials, 2>>,
        shot_upload_store: UploadStoreT,
        timezone_store: TimezoneStoreT,
        // Where the shot-log upload config goes for the transceiver to put on the link.
        // `None` on a machine with no comms processor -- which is also a machine that
        // cannot upload anything, so the config is stored and simply never acted on.
        shot_upload_config_publisher: Option<embassy_sync::watch::Sender<'a, ChannelM, ShotUploadConfig, 2>>,
        // Already `start`ed by the caller, with `crate::WATCHDOG_TIMEOUT` -- the same
        // constant `task()` feeds it with. embassy-rp 0.10's `feed` sets the new timeout
        // rather than merely refreshing the old one, so the two values have to agree --
        // and a mismatch would compile cleanly while silently changing the window.
        watchdog: Option<Watchdog>,
        shot_log_sender: Option<Sender<'a, ChannelM, variegated_controller_types::ShotLog, 2>>,
        // `None` on any build without SD storage, which is what makes
        // `Status::sd_card_present` report "not supported" rather than "no card".
        sd_card_present: Option<&'a core::sync::atomic::AtomicBool>,
        // `None` on every build today -- no single-boiler machine has shot-log storage.
        shot_log_query_sender: Option<
            Sender<'a, ChannelM, crate::shot_log_query::ShotLogQuery, 1>,
        >,
        // Where `IdentifyMachine` goes. `None` on a machine with no display to flash.
        identify_publisher: Option<embassy_sync::watch::Sender<'a, ChannelM, Instant, 2>>,
        // What carries out `SetServiceAction`. `None` refuses every service operation.
        service_mechanism: Option<alloc::boxed::Box<dyn ServiceMechanism + 'a>>,
        // Where the running service operation goes. `None` on a machine with no panel for it.
        service_action_publisher: Option<
            embassy_sync::watch::Sender<'a, ChannelM, Option<ServiceAction>, { command::service::SERVICE_ACTION_WATCH_RECEIVERS }>,
        >,
        // Raised by the debug op that forgets the stored network. Not an `Option`: every
        // machine has a credential store.
        clear_wifi_credentials_signal: &'static embassy_sync::signal::Signal<
            embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex,
            (),
        >,
    ) -> Self {
        Self {
            command_channel_receiver,
            status_channel_sender,
            configuration_channel_sender,
            boiler,
            group,
            tank,
            state: SingleBoilerSingleGroupControllerState::default(),
            boiler_pid: super::limited_pid(),
            // 0-255, not 0-100: the pump PID computes on the pump's own scale.
            pump_pid: super::hexadecimal_limited_pid(),
            pump_pid_engagement: PumpPidEngagement::new(),
            // Same clamps as the main loop: it drives the same actuator on the same scale,
            // and is only ever holding a different quantity.
            limit_pid: super::hexadecimal_limited_pid(),
            limit_engagement: LimitEngagement::new(),
            last_brew_limit: None,
            last_brew_target: None,
            configuration_store: settings_store,
            configuration: SingleBoilerSingleGroupConfiguration::default(),
            routine_repository,
            schedule_store,
            storage_command_sender,
            current_routine: None,
            shot_logger: crate::shot_log::ShotLogger::new(),
            previous_routine_step: None,
            shot_log_sender,
            manual_shot_active: false,
            pending_settle: None,
            pending_annotations: variegated_controller_types::ShotAnnotations::new(),
            shot_log_query_sender,
            sd_card_present,
            previous_status: None,
            temperature_movavg: MovAvg::default(),
            brew_start_time: None,
            brew_start_input_volume: None,
            accumulated_extracted_solids: None,
            last_extraction_time: None,
            previous_brew: None,
            curve_start_time: None,
            shot_state: crate::ShotStateTracker::new(),
            input_flow_estimator: crate::FlowEstimator::new(pump_flow_model),
            last_fused_input_flow_rate: None,
            comms_status: None,
            comms_status_received_instant: None,
            peripheral_registry,
            machine_definition,
            prerequisite_lost_since: None,
            watchdog,
            bluetooth_store: crate::settings::OwnedStore(bluetooth_store),
            bluetooth_associations: BluetoothAssociations::default(),
            bluetooth_associations_loaded: false,
            bluetooth_scan_sender,
            refusal_sender,
            bluetooth_status: BluetoothScanStatus::default(),
            configuration_publish_pending: false,
            bluetooth_scan_deadline: None,
            wifi_store: crate::settings::OwnedStore(wifi_store),
            wifi_credentials: StoredWifiCredentials::default(),
            wifi_credentials_loaded: false,
            wifi_publish_pending: false,
            wifi_provisioning_sender,
            identify_publisher,
            service_mechanism,
            service_action: None,
            service_action_publisher,
            clear_wifi_credentials_signal,
            wifi_credentials_publisher,
            shot_upload_store: crate::settings::OwnedStore(shot_upload_store),
            timezone_store: crate::settings::OwnedStore(timezone_store),
            timezone: TimezoneSetting::default(),
            timezone_loaded: false,
            shot_upload_config: ShotUploadConfig::default(),
            shot_upload_config_loaded: false,
            shot_upload_publish_pending: false,
            shot_upload_config_publisher,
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

    /// The published view of the configuration.
    ///
    /// Exists so the association list is folded in at every publish site rather than at
    /// the two that happened to be written first -- the browser reads its list out of
    /// `Configuration`, and a publish that omitted it would blank the Bluetooth page. The
    /// schedule list is folded in here for exactly the same reason.
    ///
    /// `async` because of that schedule read, which takes the store's lock. The timeout, and
    /// the empty list it falls back to, are the dual-boiler's: on a timeout the browser is
    /// told this machine has no schedules, which is wrong but self-correcting on the next
    /// publish, where blocking the control loop on a flash erase would not be. See
    /// `run_schedule`, which drops this lock before sending for the same reason.
    async fn general_configuration(&self, current: SingleBoilerSingleGroupConfiguration) -> Configuration {
        let mut configuration: Configuration = current.into();
        configuration.bluetooth_peripherals = self.bluetooth_associations.0.clone();
        // The `From` is where the token gets dropped -- it reduces to `token_set: bool`, so
        // no path from here to the browser carries the secret.
        configuration.shot_upload = (&self.shot_upload_config).into();
        configuration.timezone = self.timezone.clone();
        configuration.schedules = match with_timeout(
            embassy_time::Duration::from_millis(100),
            self.schedule_store.lock(),
        ).await {
            Ok(mut store) => store.get_schedules().await.cloned().collect(),
            Err(_) => {
                log_warn!("Failed to acquire schedule_store lock for configuration (timeout)");
                alloc::vec::Vec::new()
            }
        };
        configuration
    }

    // The four `save_*` methods and `clear_wifi_credentials` were here, and were identical to
    // the dual-boiler's down to the comments -- the only difference was that this machine owns
    // its stores where that one locks them. They are now provided methods on
    // `crate::command::MachineCommandContext`, over the `OwnedStore`/`LockedStore` sinks that
    // name exactly that difference.

    pub async fn task(&mut self) {
        let mut last_pid_update = Instant::now();
        let mut last_configuration = self.current_configuration();
        // `Instant::MIN` is tick zero, so this reads as "last published at boot" and the
        // first republish falls due ten seconds after boot rather than ten seconds after
        // this loop starts. The two are not the same on this board: `task()` runs after
        // the settings flash load, the ADC bring-up and the display reset, so if that
        // preamble ever takes more than ten seconds the republish is due on the first
        // tick instead of a further ten seconds later. Using `Instant::now()` here would
        // silently push the first retry out by however long boot happened to take.
        let mut last_configuration_publish = Instant::MIN;

        loop {
            // Recomputed from scratch each pass, so a condition that clears is reported as
            // cleared on the next tick rather than latching.
            let mut health = CheckinStatus::Good;

            self.configuration.persistent = match self.configuration_store.load_settings().await {
                Ok(settings) => settings,
                Err(_) => {
                    // Substituting a `Default` is this loop continuing to run on a
                    // configuration the operator did not choose. Survivable -- hence a
                    // warning -- but it is the difference between a machine that is set up
                    // and one that looks set up, and until now it said so nowhere at all:
                    // the `unwrap_or_default` this replaces discarded the error silently.
                    health = CheckinStatus::Warning(CheckinDetail::Degraded);
                    Default::default()
                }
            };

            // Repairs the stored `Off` that made the steam switch change the mode and then
            // stop the heating. Applied to the loaded value rather than written back: it is
            // idempotent, and a machine whose owner sets a steam temperature stores
            // `Temperature` and stops needing it.
            self.configuration.persistent.steam_boiler_control_state =
                crate::single_boiler_state::steam_boiler_state_or_default(
                    self.configuration.persistent.steam_boiler_control_state,
                );

            // Loaded on the first pass rather than in `new`, which is not async. Guarded
            // by a flag rather than reloaded each tick: this is the only reader and
            // writer of the list, so a second load could only return what is in hand.
            if !self.bluetooth_associations_loaded {
                self.bluetooth_associations_loaded = true;
                self.bluetooth_associations = self.bluetooth_store.load().await;
                log_info!("Loaded {} Bluetooth associations", self.bluetooth_associations.0.len());
                // The comms processor asks at boot, but cannot tell a slow answer from no
                // answer, so publish once regardless.
                self.configuration_publish_pending = true;
            }

            // Same lazy load, same reasoning, for the credentials.
            if !self.wifi_credentials_loaded {
                self.wifi_credentials_loaded = true;
                self.wifi_credentials = self.wifi_store.load().await;
                // Logged as configured-or-not, never as a value. The SSID alone would be
                // harmless, but a log line that prints half a credential is one edit away
                // from printing all of it.
                log_info!(
                    "Wi-Fi credentials: {}",
                    if self.wifi_credentials.0.is_some() { "configured" } else { "none stored" }
                );
                self.wifi_publish_pending = true;
            }

            // Same lazy load again, for the upload config.
            if !self.shot_upload_config_loaded {
                self.shot_upload_config_loaded = true;
                self.shot_upload_config = self.shot_upload_store.load().await;
                // The endpoint is not a secret and is the field you need when uploads go
                // somewhere unexpected; the token is reported only as present-or-not.
                log_info!(
                    "Shot upload: endpoint {}, token {}",
                    if self.shot_upload_config.endpoint.is_some() { "configured" } else { "none stored" },
                    if self.shot_upload_config.token.is_some() { "configured" } else { "none stored" }
                );
                self.shot_upload_publish_pending = true;
                // Explicitly, rather than relying on the Bluetooth block above having already
                // set it this iteration. That happens to be true today and is not a property
                // either block states; reordering or removing that one would leave the stored
                // upload settings unpublished until something else dirtied the configuration.
                self.configuration_publish_pending = true;
            }

            // Same lazy load, same reasoning, for the timezone. Into RAM only: the
            // `TimeKeeper` was already told in `main`, before any task was spawned.
            if !self.timezone_loaded {
                self.timezone_loaded = true;
                self.timezone = self.timezone_store.load().await;
                self.configuration_publish_pending = true;
            }

            // Credentials go out on their own channel, never inside `Configuration` --
            // that path ends at the browser. Checked here rather than folded into the
            // configuration comparison below for the same reason.
            if self.wifi_publish_pending {
                self.wifi_publish_pending = false;
                if let Some(publisher) = self.wifi_credentials_publisher.as_ref() {
                    publisher.send(self.wifi_credentials.clone());
                }
            }

            // Separately again, and for the same reason: the upload token is a secret.
            if self.shot_upload_publish_pending {
                self.shot_upload_publish_pending = false;
                if let Some(publisher) = self.shot_upload_config_publisher.as_ref() {
                    publisher.send(self.shot_upload_config.clone());
                }
            }

            // A scan whose end was never reported -- a comms reset, or a link that dropped
            // mid-scan. Left alone it would latch `scanning` true and keep the UI's scan
            // button disabled until the next reboot.
            if let Some(deadline) = self.bluetooth_scan_deadline {
                if Instant::now() >= deadline {
                    log_warn!("Bluetooth scan timed out without a result from the comms processor");
                    self.bluetooth_scan_deadline = None;
                    self.bluetooth_status.scanning = false;
                }
            }

            // Check if configuration changed and publish if it did
            let current_config = self.current_configuration();
            if current_config != last_configuration || self.configuration_publish_pending {
                self.configuration_publish_pending = false;
                let config = self.general_configuration(current_config.clone()).await;
                self.configuration_channel_sender.publish_immediate(config);
                last_configuration = current_config;
            }

            // The debug op that forgets the stored network. Polled here rather than handled in
            // `handle_command`, because it is deliberately not a `MachineCommand` -- see the
            // note on the field. `try_take` so this loop keeps running the boiler.
            if self.clear_wifi_credentials_signal.try_take().is_some() {
                self.clear_wifi_credentials().await;
            }

            while !self.command_channel_receiver.is_empty() {
                let command = self.command_channel_receiver.try_receive();
                if let Ok(command) = command {
                    self.handle_command(command).await;

                    // Check if configuration changed after handling command
                    let current_config = self.current_configuration();
                    if current_config != last_configuration || self.configuration_publish_pending {
                        self.configuration_publish_pending = false;
                        let config = self.general_configuration(current_config.clone()).await;
                        self.configuration_channel_sender.publish_immediate(config);
                        last_configuration = current_config;
                    }
                }
            }

            // Record a shot log sample. Outside the routine block, so a manual brew is
            // logged too -- see the equivalent note in `dual_boiler_single_group`.
            if let Some(status) = self.previous_status.as_ref() {
                self.shot_logger.record_sample(status);
            }

            // Read a finished shot's yield once the drips have landed, then send the log.
            // Polled here rather than awaited in `stopped_brewing` -- see the equivalent
            // note in `dual_boiler_single_group`.
            self.complete_pending_settle(false).await;

            // A running routine whose prerequisites have gone away; debounced, and checked
            // before the step so it does not advance on stale readings. See the equivalent
            // block in `dual_boiler_single_group`.
            if self.current_routine.is_some() {
                let peripherals = self.peripheral_registry.get_peripheral_status();
                let missing = self.current_routine.as_ref().and_then(|routine| {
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
                            self.handle_routine_exit(true).await;
                            self.prerequisite_lost_since = None;
                        }
                    }
                }
            }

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

            // Service operations, before the control targets: a machine switched On this pass
            // must not heat or brew with an operation still holding the actuators.
            self.supervise_service_action().await;

            let (actual_boiler_control_target, actual_pump_control_target) = self.get_control_targets();

            let next_pid_update = Instant::now();
            let delta_t = (next_pid_update - last_pid_update).as_millis() as f32;
            last_pid_update = next_pid_update;

            let boiler_pid_out = self.update_boiler(actual_boiler_control_target, delta_t).await;
            let pump_pid_out = self.update_pump(actual_pump_control_target, delta_t).await;

            // Estimate input flow before the shot state is updated, so both look at one tick's
            // readings. The counter's cumulative total is read here rather than its rate: the
            // total is exact and lag-free, and the rate is the boxcar this exists to get ahead
            // of.
            let volume_reading = self.group.get_input_volume_reading();
            self.last_fused_input_flow_rate = self.input_flow_estimator.update(
                next_pid_update.as_millis(),
                crate::FlowEstimatorInputs {
                    pump_rpm: self.group.get_pump_rpm(),
                    pressure: self.group.get_pressure(),
                    input_pulses: volume_reading.as_ref().map(|reading| reading.raw),
                    input_volume: volume_reading.map(|reading| reading.transformed),
                    brewing: self.state == SingleBoilerSingleGroupControllerState::Brewing,
                },
            );

            self.update_shot_state();

            self.send_status(boiler_pid_out, pump_pid_out).await;

            // Republish the configuration every 10 seconds whether or not it changed,
            // matching `dual_boiler_single_group`.
            //
            // This is what makes the payload survivable, and it is worth being explicit
            // about why it is needed at all. `Configuration` is published through an
            // embassy-sync pub-sub channel, which retains nothing: `try_publish` succeeds
            // with no subscribers and simply drops the value, and `subscriber()` starts a
            // reader at the *current* message id, so a consumer created afterwards never
            // sees what came before it. On this board the one guaranteed publish is the
            // boot one -- forced by the Bluetooth lazy load a few milliseconds in -- and
            // the comms processor's HTTP cache does not subscribe until Wi-Fi association
            // and DHCP have finished, tens of seconds later. Publish-on-change alone
            // therefore left `/configuration` answering 503 for the entire life of a boot,
            // until the first setting was edited.
            //
            // Every other payload on the link already survives this: `MachineDefinition`
            // and `RoutineSummaries` are written into caches directly by their reader
            // arms, and `Status` is republished at 1 Hz. This closes the gap for the one
            // that was neither.
            //
            // `last_configuration` is advanced with it so the change comparison at the top
            // of the loop does not immediately publish a second copy.
            let now = Instant::now();
            if now.saturating_duration_since(last_configuration_publish).as_secs() >= 10 {
                let current_config = self.current_configuration();
                let config = self.general_configuration(current_config.clone()).await;
                self.configuration_channel_sender.publish_immediate(config);
                last_configuration_publish = now;
                last_configuration = current_config;
            }

            // Feed the watchdog to prevent system reset
            if let Some(ref mut watchdog) = self.watchdog {
                watchdog.feed(crate::WATCHDOG_TIMEOUT);
            }

            // Beside the watchdog feed, and after it, so a pass that reached the feed is a
            // pass that reported. The check-in is the one of the two that can distinguish
            // *this* loop running from the executor running.
            self.checkin.record(health);

            Timer::after_millis(100).await;
        }
    }

    /// The flow the pump loops regulate: the fused estimate, falling back to the meter.
    ///
    /// See the dual-boiler twin for why both loops must read the same one, why the fallback is
    /// the meter rather than zero, and why this is inherent rather than on `PumpLoopContext`.
    ///
    /// **Provisional on this machine.** The model underneath the estimate is fitted to the
    /// GS3, and this pump leaks materially more at the same pressure; the estimator's adaptive
    /// gain absorbs part of that against this machine's own meter, but the correction is
    /// bounded. Watch the flow-controlled modes here before trusting them the way the GS3's
    /// can be trusted.
    fn input_flow_for_control(&mut self) -> f32 {
        self.last_fused_input_flow_rate
            .or_else(|| self.group.get_input_flow_rate())
            .unwrap_or(0.0) as f32
    }

    /// Step the limit loop, or `None` if no limit is running this iteration.
    ///
    /// `commanded` is what the pump is being driven at right now; an engaging loop inherits
    /// it, without which its first output is `kp * error` and wins the selector by accident.
    /// See [`crate::pump_limit::LimitTransfer`].
    ///
    /// The gains are the ones already tuned for controlling that quantity, because that is
    /// what this is: the same physical loop, holding a cap instead of a setpoint.
    async fn update_pump(&mut self, actual_pump_control_state: GroupBrewControlState, delta_t: f32) -> PumpOutput {
        // Calculate elapsed time for curve evaluation if needed
        let elapsed_seconds = self.curve_start_time
            .map(|start| {
                let duration = Instant::now().saturating_duration_since(start);
                duration.as_secs() as f32 + (duration.as_millis() % 1000) as f32 / 1000.0
            })
            .unwrap_or(0.0);

        let pump_pv = match actual_pump_control_state.mode {
            GroupBrewControlMode::GroupFlowRate => {
                self.pump_pid.setpoint = actual_pump_control_state.values.flow_rate as f32;
                self.pump_pid.set_parameters(self.configuration.persistent.pid_parameters.pump_flow_rate_params);

                self.input_flow_for_control()
            },
            GroupBrewControlMode::GroupFlowRateCurve => {
                let target = actual_pump_control_state.values.flow_rate_curve.evaluate(elapsed_seconds);
                self.pump_pid.setpoint = target;
                self.pump_pid.set_parameters(self.configuration.persistent.pid_parameters.pump_flow_rate_params);

                self.input_flow_for_control()
            },
            GroupBrewControlMode::Pressure => {
                self.pump_pid.setpoint = actual_pump_control_state.values.pressure as f32;
                self.pump_pid.set_parameters(self.configuration.persistent.pid_parameters.pump_pressure_params);

                self.group.get_pressure().unwrap_or(0.0) as f32
            },
            GroupBrewControlMode::PressureCurve => {
                let target = actual_pump_control_state.values.pressure_curve.evaluate(elapsed_seconds);
                self.pump_pid.setpoint = target;
                self.pump_pid.set_parameters(self.configuration.persistent.pid_parameters.pump_pressure_params);

                self.group.get_pressure().unwrap_or(0.0) as f32
            },
            GroupBrewControlMode::OutputFlowRate => {
                self.pump_pid.setpoint = actual_pump_control_state.values.output_flow_rate as f32;
                self.pump_pid.set_parameters(self.configuration.persistent.pid_parameters.pump_output_flow_rate_params);

                self.group.get_output_flow_rate().unwrap_or(0.0) as f32
            },
            GroupBrewControlMode::OutputFlowRateCurve => {
                let target = actual_pump_control_state.values.output_flow_rate_curve.evaluate(elapsed_seconds);
                self.pump_pid.setpoint = target;
                self.pump_pid.set_parameters(self.configuration.persistent.pid_parameters.pump_output_flow_rate_params);

                self.group.get_output_flow_rate().unwrap_or(0.0) as f32
            },
            _ => 0.0,
        };

        // The PID steps only while it owns the output, and inherits the duty cycle already
        // being commanded on the way in. Stepping it unconditionally -- which is what this
        // did -- wound the integral up against the hardcoded `0.0` process value of the
        // arm above every time the pump was under open-loop control, and left it at zero
        // for a PID taking over a running pump. See `crate::pump_transfer`.
        let pump_pid_out = match self.pump_pid_engagement.transfer_for(actual_pump_control_state.mode) {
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
        // not driven at all, and a limit must not change that.
        let (brewing, main_output) = if let Some(pump_pid_out) = pump_pid_out {
            // The PID computes natively in 0-255, so its output needs narrowing but not
            // rescaling.
            (true, Some(pump_pid_out.out))
        } else {
            match actual_pump_control_state.mode {
                GroupBrewControlMode::FullOn => {
                    (true, Some(HexadecimalDutyCycleType::FULL.value() as f32))
                },
                GroupBrewControlMode::FixedDutyCycle => {
                    let duty_cycle: HexadecimalDutyCycleType =
                        actual_pump_control_state.values.duty_cycle.into();
                    (true, Some(duty_cycle.value() as f32))
                }
                GroupBrewControlMode::FixedDutyCycleCurve => {
                    // The curve is authored in percent and evaluates to an `f32`, so going
                    // through `DutyCycle` costs no resolution -- the narrowing to a byte
                    // happens once, on the far side of the conversion.
                    let target_percent = DutyCycleType::from_f32(
                        actual_pump_control_state.values.duty_cycle_curve.evaluate(elapsed_seconds),
                    );
                    let target_duty_cycle: HexadecimalDutyCycleType = target_percent.into();
                    (true, Some(target_duty_cycle.value() as f32))
                }
                // `Off`, and anything else `is_closed_loop` declines.
                _ => (false, None),
            }
        };

        // The limit loop, and the selector. See `crate::pump_limit` for why this is a
        // min-select rather than a switch, and for what the two loops owe each other.
        let commanded = main_output.unwrap_or(0.0);
        let limit_pid_out =
            self.step_limit_loop_for(&actual_pump_control_state, commanded, delta_t);
        let selection = pump_limit::select(commanded, limit_pid_out.map(|out| out.out));

        // Remembered rather than recomputed: the status publisher runs on its own cadence and
        // has no way to know whether the limit was the loop that won.
        self.last_brew_limit = pump_limit::limit_setpoint(
            actual_pump_control_state.limit,
            &actual_pump_control_state.values,
        )
        // `None` while the loop is not running, which is what `Off` and unarmed both mean.
        .filter(|_| limit_pid_out.is_some())
        .map(|value| BrewLimitStatus {
            mode: actual_pump_control_state.limit,
            value,
            binding: selection.binding,
        });

        // The **resolved** target, remembered for the status publisher. Taken from the PID
        // only where the PID has one: under a curve `pump_pid.setpoint` is where the ramp has
        // actually got to, which `values` cannot say, while in the open-loop modes the PID's
        // setpoint is a leftover from whenever it last ran and the target is the duty being
        // commanded. `mode` is already forced to `Off` by the caller when not brewing.
        self.last_brew_target = if actual_pump_control_state.mode != GroupBrewControlMode::Off {
            let value = match actual_pump_control_state.mode {
                GroupBrewControlMode::FullOn => DutyCycleType::FULL.value() as f32,
                GroupBrewControlMode::FixedDutyCycle => {
                    actual_pump_control_state.values.duty_cycle.value() as f32
                }
                // Reported in percent, the scale it was authored on, matching the plain
                // `FixedDutyCycle` arm above rather than the pump's 0-255.
                GroupBrewControlMode::FixedDutyCycleCurve => actual_pump_control_state
                    .values
                    .duty_cycle_curve
                    .evaluate(elapsed_seconds),
                _ => self.pump_pid.setpoint,
            };
            Some(variegated_controller_types::BrewControlTarget {
                mode: actual_pump_control_state.mode,
                value,
            })
        } else {
            None
        };

        // External reset feedback. Whichever loop did *not* get the output is forced to the
        // one that did, or it integrates against an error it is not driving, winds up, and
        // takes over with a step the next time it wins. An open-loop main mode has no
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

        // The configured range, applied to whatever the loops asked for. Unconfigured is
        // unclamped, which is every machine that has never had one set. `!brewing` is what
        // makes a configured *minimum* still stop the pump -- see `apply_pump_limits`.
        let duty_cycle = command::pump::apply_pump_limits(
            HexadecimalDutyCycleType::from_f32(selection.output),
            !brewing,
            self.configuration.persistent.pump_configuration.as_ref(),
        );

        // Reported as the *limited* duty, matching the dual-boiler: the status and the shot
        // log should say what the pump was given, not what the controller asked for.
        let output = if !brewing {
            PumpOutput::Off
        } else if selection.binding {
            // The limit loop is what is actually driving the pump, so report its terms
            // rather than the main loop's. `brew_limit.binding` in the status and the shot
            // log is what says which quantity they belong to.
            let limit_out = limit_pid_out.expect("binding implies a limit output");
            PumpOutput::PidOutput(PidOut { out: duty_cycle.value() as f32, ..limit_out })
        } else if let Some(pump_pid_out) = pump_pid_out {
            PumpOutput::PidOutput(PidOut { out: duty_cycle.value() as f32, ..pump_pid_out })
        } else {
            PumpOutput::FixedDutyCycle(duty_cycle)
        };

        // One place drives the pump, from one number, whichever loop produced it.
        self.group.set_brewing_state(brewing, duty_cycle).await;

        // What the next `Engage` inherits, which is why it is recorded in every mode -- and
        // the *limited* duty rather than the commanded one, because inheriting a value the
        // pump never actually ran at is what bumpless transfer exists to avoid.
        self.pump_pid_engagement.record_commanded_duty(duty_cycle);
        output
    }

    async fn update_boiler(&mut self, actual_boiler_control_state: BoilerControlState, delta_t: f32) -> Output {
        let boiler_pv = match actual_boiler_control_state.mode {
            BoilerControlMode::Temperature => {
                self.boiler_pid.setpoint = actual_boiler_control_state.values.target_temperature as f32;
                self.boiler_pid.set_parameters(self.configuration.persistent.pid_parameters.boiler_temperature_params);

                self.boiler.get_temperature()
            }
            BoilerControlMode::Pressure => {
                self.boiler_pid.setpoint = actual_boiler_control_state.values.target_pressure as f32;
                self.boiler_pid.set_parameters(self.configuration.persistent.pid_parameters.boiler_pressure_params);

                self.boiler.get_pressure()
            }
            // Off is not a reading, so it is not what the `else` below is about: it still steps
            // the PID on a zero and the element is forced off further down, as it always was.
            BoilerControlMode::Off => Some(0.0),
        };

        // **No reading, no heat.** This used to be `.unwrap_or(0.0)`, which told the PID the
        // boiler was at 0 °C (or 0 bar) -- the coldest it could possibly be -- so a sensor that
        // stopped answering drove the element flat out. Neither the PID nor the moving average
        // is fed: a made-up sample would wind the integral up, and drag the average down for
        // the ten samples after the reading came back. Constant text, for the reason given on
        // the over-temperature interlock below.
        let Some(mut boiler_pv) = boiler_pv else {
            log_warn!("Boiler heating disabled: no reading for the controlled quantity");
            self.boiler.set_heating_element_duty_cycle(DutyCycleType::OFF).await;
            return Output::Off;
        };

        if let Ok(pv) = self.temperature_movavg.try_feed(boiler_pv) {
            boiler_pv = pv;
        }

        let boiler_pid_out = self.boiler_pid.step(PidIn::new(boiler_pv, delta_t));

        match actual_boiler_control_state.mode {
            BoilerControlMode::Off => {
                self.boiler.set_heating_element_duty_cycle(DutyCycleType::OFF).await;
                Output::Off
            },
            _ => {
                // Over-temperature interlock. The dual-boiler has had one on each boiler
                // (`dual_boiler_single_group.rs:1184`, `:1259`); this controller published a
                // `max_temperature` for both of its virtual boilers and enforced neither, so
                // the only thing bounding the element was the setpoint itself. One element
                // serves both roles, so the ceiling comes from the controller state rather
                // than from a single configured maximum.
                //
                // A missing temperature counts as too hot -- see `is_below_maximum`. In
                // temperature mode the return above has already caught it; this is what holds
                // the ceiling in pressure mode.
                let max_temperature = crate::single_boiler_state::max_temperature_for(self.state);
                let temperature = self.boiler.get_temperature();
                let too_hot = !command::interlocks::is_below_maximum(temperature, Some(max_temperature));

                // Dry-run protection: disable heating if water level too low
                let boiler_level = self.boiler.get_water_level();
                // Resolved from the live configuration. This machine stores no
                // `BoilerConfiguration`, so the resolver answers `None` and there is no minimum
                // to enforce -- which is exactly what the `Default` copy this used to read
                // silently meant, only now it says so.
                let level_safe = match self.configuration.boiler_config(BrewBoiler.as_index()) {
                    Some(cfg) => command::interlocks::is_boiler_level_safe(boiler_level, cfg),
                    None => true,
                };
                let duty_cycle = if too_hot {
                    // Constant text, for the reason the dual-boiler gives at the same spot:
                    // an interpolated reading would change with ADC noise on every iteration
                    // of a 10 Hz loop and defeat the bus sink's duplicate suppression. The
                    // temperature and the maximum both reach the host in `Status` and
                    // `Configuration` already.
                    if temperature.is_some() {
                        log_warn!("Boiler heating disabled: temperature at or above configured maximum");
                    } else {
                        log_warn!("Boiler heating disabled: no temperature reading to check against the maximum");
                    }
                    DutyCycleType::OFF
                } else if !level_safe {
                    log_warn!("Boiler heating disabled: water level below minimum safe level");
                    DutyCycleType::OFF
                } else {
                    // The boiler PID is clamped to 0-100 by `limited_pid`, so this stays a
                    // percentage -- unlike the pump's, which moved to 0-255.
                    DutyCycleType::from_f32(boiler_pid_out.out)
                };

                self.boiler.set_heating_element_duty_cycle(duty_cycle).await;

                if duty_cycle == DutyCycleType::OFF && boiler_pid_out.out > 0.0 {
                    // Level check blocked heating
                    Output::PidOutput(PidOut { out: 0.0, ..boiler_pid_out })
                } else {
                    Output::PidOutput(boiler_pid_out)
                }
            },
        }
    }

    fn get_control_targets(&mut self) -> (BoilerControlState, GroupBrewControlState) {
        let (actual_boiler_control_state, actual_pump_control_state) = match self.state {
            SingleBoilerSingleGroupControllerState::Brewing => {
                (self.configuration.persistent.brew_boiler_control_state, self.configuration.ephemeral.group_brew_control_state)
            }
            SingleBoilerSingleGroupControllerState::PumpingToWaterTap => {
                let mut pump_state = self.configuration.ephemeral.group_brew_control_state;
                pump_state.mode = GroupBrewControlMode::FullOn;
                (self.configuration.persistent.brew_boiler_control_state, pump_state)
            },
            SingleBoilerSingleGroupControllerState::BrewModeIdle => {
                let mut pump_state = self.configuration.ephemeral.group_brew_control_state;
                pump_state.mode = GroupBrewControlMode::Off;
                (self.configuration.persistent.brew_boiler_control_state, pump_state)
            }
            SingleBoilerSingleGroupControllerState::SteamModeIdle => {
                let mut pump_state = self.configuration.ephemeral.group_brew_control_state;
                pump_state.mode = GroupBrewControlMode::Off;
                (self.configuration.persistent.steam_boiler_control_state, pump_state)
            }
            SingleBoilerSingleGroupControllerState::PowerSave => {
                let mut boiler_state = BoilerControlState::default();
                boiler_state.mode = BoilerControlMode::Off;
                let mut pump_state = GroupBrewControlState::default();
                pump_state.mode = GroupBrewControlMode::Off;
                (boiler_state, pump_state)
            }
        };

        // The mode gates everything above, applied last so there is one place it can be
        // forgotten rather than five. A machine that is off heats nothing and pumps nothing,
        // whatever state the controller happens to be in.
        //
        // The dual-boiler spells this as three `effective_*_control_mode` helpers on its
        // configuration, because there the caller has to choose between two real boilers.
        // Here the match above has already chosen, so the same rule is one branch rather
        // than three methods.
        //
        // Only the *modes* are forced to `Off`; the values are left alone. The targets a
        // user configured are what the machine returns to when it is switched back on, and
        // what the interface goes on showing as the setpoint in the meantime.
        let (mut actual_boiler_control_state, mut actual_pump_control_state) =
            (actual_boiler_control_state, actual_pump_control_state);

        if self.configuration.ephemeral.mode != MachineMode::On {
            actual_boiler_control_state.mode = BoilerControlMode::Off;
            actual_pump_control_state.mode = GroupBrewControlMode::Off;
        }

        (actual_boiler_control_state, actual_pump_control_state)
    }

    async fn send_status(&mut self, boiler_output: Output, pump_output: PumpOutput) {
        // One element, two published slots: the inactive one reports `Off` so that an
        // interface can tell which of them the element is actually under. The split lives in
        // `single_boiler_state` beside its inverse, `active_boiler_index`, because the two
        // are one convention and a test there holds them together.
        let (brew_boiler_output, steam_boiler_output) =
            crate::single_boiler_state::element_outputs_for(self.state, boiler_output);

        let brew_boiler_status = BoilerStatus {
            temperature: self.boiler.get_temperature(),
            pressure: self.boiler.get_pressure(),
            water_level: self.boiler.get_water_level(),
            output: brew_boiler_output,
            control_state: self.configuration.persistent.brew_boiler_control_state,
        };

        let virtual_steam_boiler_status = BoilerStatus {
            temperature: self.boiler.get_temperature(),
            pressure: self.boiler.get_pressure(),
            water_level: self.boiler.get_water_level(),
            output: steam_boiler_output,
            control_state: self.configuration.persistent.steam_boiler_control_state,
        };

        // Needed for both `GroupStatus` and the `extracted_solids` accumulation below.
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
            // Calculate output_volume from output_weight (assuming density ~1 g/ml).
            //
            // Deliberately scale-weight only, so this stays a *measured* quantity and is
            // `None` without a scale. `dual_boiler_single_group` falls back to the input
            // volume accumulated since the first drop; that is an estimate, and this machine
            // does not make it.
            let output_volume = self.group.get_output_weight().map(|w| w as OutputVolumeType);
            BrewStatus {
                brew_time: start.elapsed().into(),
                brew_input_volume,
                shot_state: self.shot_state.state(),
                extracted_solids: self.accumulated_extracted_solids,
                output_volume,
            }
        });

        let group_status = GroupStatus {
            is_brewing: self.state == SingleBoilerSingleGroupControllerState::Brewing,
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
            // Real on the Silvia since `04ece3f`, which passed its tacho receiver in. This
            // comment used to say no single-boiler firmware passed one, and stayed that way
            // for a while after one did -- routing it through the getter is what let the
            // firmware change land without touching this file, and also what let the comment
            // go stale unnoticed.
            pump_rpm: self.group.get_pump_rpm(),
            // The resolved setpoint -- see the dual-boiler controller's copy for why this is
            // remembered by `update_pump` rather than recomputed here as `pump_pid.setpoint`.
            // The brewing gate comes with it: the caller forces `mode` to `Off` when this
            // controller is not in its `Brewing` state, so a non-`None` target implies one.
            brew_control_target: self.last_brew_target,
            // Set by `update_pump`, which is the only place that knows whether the limit won.
            brew_limit: self.last_brew_limit,
            // The model with whatever constants the firmware passed. Until those were per
            // machine this published the GS3's for the Silvia, which read about 2 mL/s high at
            // every pressure and pinned the estimator's gain on its lower rail.
            pump_flow_rate: command::status::pump_flow_rate(
                self.input_flow_estimator.pump_flow_model(),
                self.group.get_pump_rpm(),
                self.group.get_pressure(),
            ),
            // The model and the flowmeter fused -- see `flow_estimator`. Leads
            // `input_flow_rate` by the group delay of its trailing boxcar, and `None` here is
            // "no estimate" rather than "no flow".
            fused_input_flow_rate: self.last_fused_input_flow_rate,
            // Still a placeholder, and now the only one of the pair that is -- the two are no
            // longer symmetrical, and anything reading them together will take this live zero
            // for a measurement. `Some(0.0)` rather than `None` so a build that computes fusion
            // and currently says zero stays distinguishable from one that predates the field.
            fused_universal_flow_rate: Some(0.0),
        };

        // **Publishes an empty peripheral map, where the dual-boiler carries the reported one
        // through.** That looks like an oversight rather than a decision -- this machine has a
        // comms processor and can carry a Bluetooth scale like any other -- but it is a
        // behaviour change to fix, so it is named at the shared function and left as it was.
        let (comms_status, comms_status_age) = command::status::extrapolate_comms_status(
            self.comms_status.as_ref(),
            self.comms_status_received_instant,
            FnvIndexMap::default(),
        );

        let routine_execution =
            command::status::routine_execution_status(self.current_routine.as_ref());

        // Create tank statuses map - only include tank if it exists
        let tank_statuses = if let Some(ref mut tank) = self.tank {
            FnvIndexMap::from_iter([(0, TankStatus {
                water_level: tank.get_water_level(),
            })])
        } else {
            FnvIndexMap::new()
        };

        let status = Status {
            boiler_statuses: FnvIndexMap::from_iter([(BrewBoiler.as_index(), brew_boiler_status), (VirtualSteamBoiler.as_index(), virtual_steam_boiler_status)]),
            group_statuses: FnvIndexMap::from_iter([(SingleGroup.as_index(), group_status)]),
            water_tap_statuses: FnvIndexMap::new(),
            steam_wand_statuses: FnvIndexMap::new(),
            tank_statuses,
            // The machine's own mode, not a placeholder. This was `Default::default()` --
            // which is `MachineMode::Off` -- so the machine reported itself off no matter
            // what, and there was no field to report from anyway.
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


    /// Tare or calibrate the group scale.
    ///
    /// One method for the three commands, which differed only in which scale method they
    /// called. The `Result` is discarded as it always was: a scale that is not attached, or
    /// that refuses, is a condition the user can see on the display rather than something
    /// this loop can act on.

    /// Write the persistent half of the configuration to its store.
    ///
    /// One method, because six commands end in it. The dual-boiler's twin takes a mutex
    /// under a timeout where this one owns its store outright, which is the whole reason
    /// persistence stayed on the controllers when the commands themselves were shared.
    async fn save_persistent_configuration(&mut self) {
        self.configuration_store.save_settings(&self.configuration.persistent).await.ok();
    }

    /// Carry out what a shared target command decided.
    ///
    /// The decision is `crate::command::targets`, which is pure and host-tested; this is the
    /// half that needs a clock and a store. `CurveAction::Leave` is deliberately not
    /// `Clear` — see [`crate::command::CurveAction`].
    async fn handle_command(&mut self, command: MachineCommand) {
        match command {
            MachineCommand::RunRoutine(index, params) => {
                // Refused unless the machine is on, matching the dual-boiler.
                //
                // **A behaviour change on this machine, and a deliberate one.** A routine
                // drives the boiler and the pump; starting one on a machine the user believes
                // is off means it heats and pumps without having been switched on. The
                // dual-boiler has always refused this and the single-boiler always allowed
                // it, which is precisely the kind of divergence this module exists to remove.
                //
                // Note the asymmetry with `CancelRoutine` below, which is *not* gated: being
                // unable to stop something already running is never the safer answer.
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

    /// Apply an `EnableBoiler`/`DisableBoiler` against the mode table.
    ///
    /// The decision is `single_boiler_state::boiler_mode_transition`, which is pure and
    /// host-tested; this only carries it out and says what happened. A `None` is a refusal
    /// rather than an error -- the machine declining to change mode mid-brew is the wanted
    /// behaviour -- but it is logged, because it is also what a caller sees when it names a
    /// boiler that does not exist.
    async fn apply_boiler_mode_command(&mut self, enable: bool, boiler_index: BoilerIndex) {
        match crate::single_boiler_state::boiler_mode_transition(self.state, enable, boiler_index) {
            Some(next) => {
                log_info!("Boiler mode: {:?} -> {:?}", self.state, next);
                self.transition_to_state(next).await;
            }
            None => log_warn!(
                "Refusing to {} boiler {} in state {:?}",
                if enable { "enable" } else { "disable" },
                boiler_index,
                self.state
            ),
        }
    }

    async fn transition_to_state(&mut self, new_state: SingleBoilerSingleGroupControllerState) {
        if self.state != new_state {
            log_info!("Transitioning from {:?} to {:?}", self.state, new_state);
            let old_state = self.state;
            self.state = new_state;

            match (old_state, new_state) {
                (SingleBoilerSingleGroupControllerState::BrewModeIdle, SingleBoilerSingleGroupControllerState::Brewing) => {
                    variegated_log::emit_event(DebugEvent::BrewStarted { group: SingleGroup.as_index() });
                    self.group.set_brewing_state(true, HexadecimalDutyCycleType::OFF).await;
                    self.started_brewing().await;
                }
                (SingleBoilerSingleGroupControllerState::Brewing, SingleBoilerSingleGroupControllerState::BrewModeIdle) => {
                    variegated_log::emit_event(DebugEvent::BrewStopped { group: SingleGroup.as_index() });
                    self.group.set_brewing_state(false, HexadecimalDutyCycleType::OFF).await;
                    self.stopped_brewing().await;
                }
                _ => {}
            }
        }
    }

    /// Advance the shot-phase state machine from the current sensor readings.
    ///
    /// Called every control-loop tick; the tracker rate-limits itself to its own sample
    /// interval, so calling it more often than that costs nothing.
    fn update_shot_state(&mut self) {
        if self.state != SingleBoilerSingleGroupControllerState::Brewing {
            return;
        }

        if self.shot_state.state().is_none() {
            log_warn!("Shot state is None while brewing - restarting shot state tracking");
            self.shot_state.start();
        }

        let inputs = crate::ShotStateInputs {
            input_flow_rate: self.group.get_input_flow_rate(),
            pressure: self.group.get_pressure(),
            output_weight: self.group.get_output_weight(),
            // Always `None` on this machine -- there is no conductivity probe -- which
            // leaves the weight path, and that one only counts once the puck has saturated.
            output_electrical_conductivity: self.group.get_output_electrical_conductivity(),
        };

        let Some(new_state) = self.shot_state.update(Instant::now().as_millis(), inputs) else {
            return;
        };

        // The only externally visible sign that detection fired: this machine's display
        // carries no shot-phase readout, so a tuning pass would start from these lines.
        log_info!(
            "Shot state transition: -> {:?} (flow: {:?}, pressure: {:?}, weight: {:?})",
            new_state,
            inputs.input_flow_rate,
            inputs.pressure,
            inputs.output_weight
        );
    }

    async fn started_brewing(&mut self) {
        self.start_manual_shot_log().await;
        self.brew_start_time = Some(Instant::now());
        self.brew_start_input_volume = self.group.get_input_volume();
        self.accumulated_extracted_solids = Some(0.0);
        self.last_extraction_time = Some(Instant::now());
        // Belongs with the resets rather than beside the tare below: `start` discards
        // everything from the previous shot, including its peak flow and pressure trough.
        self.shot_state.start();
        self.boiler_pid.ki.accumulate += 50.0; // Initial accumulation to compensate for initial temperature drop
        // Not a brew action -- see the note at the dual-boiler's matching call site.
        let _ = self.group.scale_set_configuration(ScaleConfiguration {
            zero_tracking: Some(false),
            smoothing: Some(true)
        }).await;
        let actions = self.configuration.persistent.brew_actions;
        // See the note at the dual-boiler's matching call for why this is read first.
        let dose = self.pending_annotations.dose_weight();
        self.group.apply_brew_start_actions(actions, dose).await;
        // See the dual-boiler's matching call. No machine running this firmware has a brew
        // sensor today, so this drops -- it is here so the two controllers do not drift, and
        // so that fitting one would simply work.
        self.group.set_brew_sensor_graph(true);
    }

    async fn stopped_brewing(&mut self) {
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

        self.brew_start_time = None;
        self.brew_start_input_volume = None;
        self.accumulated_extracted_solids = None;
        self.last_extraction_time = None;
        self.curve_start_time = None;  // Reset curve start time when brewing stops
        self.shot_state.stop();

        self.finish_manual_shot_log();

        // Stop the timer this firmware started -- see the equivalent note in
        // `dual_boiler_single_group::stop_brewing` for why it is here rather than after the
        // settle read. Inert on this machine's load cell, which has no timer, and gated on
        // the same flag either way.
        let actions = self.configuration.persistent.brew_actions;
        self.group.apply_brew_stop_actions(actions).await;
        self.group.set_brew_sensor_graph(false);

        // The scale's idle configuration is restored by `take_settled_output`, after the
        // settle read, rather than here -- see the equivalent note in
        // `dual_boiler_single_group::stop_brewing`. Re-enabling zero tracking now would give
        // the scale two seconds to walk a full cup back toward zero, which is precisely the
        // reading the settle exists to capture.
    }

    /// Open a shot log for a brew nobody scripted.
    ///
    /// See the equivalent pair in `dual_boiler_single_group` for why the logger needs
    /// nothing a manual brew lacks, and why both guards are here.

    async fn handle_routine_start(&mut self, routine_index: RoutineIndex, runtime_params: Option<RoutineParameters>) {
        if self.current_routine.is_some() {
            return;
        }

        // Validate tank status before starting routine
        if self.should_block_water_operation() {
            variegated_log::emit_event(DebugEvent::InterlockTripped { interlock: name("run_routine_water_tank_low") });
            return;
        }
        let mut repo = self.routine_repository.lock().await;
        // Cloned rather than borrowed so the CRC lookup below can take `repo` again. The
        // routine is cloned into the execution context a few lines down regardless, so this
        // moves an allocation rather than adding one.
        let routine = repo.get_routine(routine_index).await.cloned();
        // Zero means the repository had no CRC for this index, which can only happen for a
        // routine it could not encode -- the same condition that makes one unstorable. A
        // reader matching zero against a library finds nothing, which is the right answer.
        let routine_crc = repo.get_routine_crc(routine_index).await.unwrap_or(0);

        if let Some(routine) = routine {
            // The backstop; see the equivalent block in `dual_boiler_single_group`.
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
            // documents, and all of it before the metadata below clones the pending block.
            crate::routine_annotations::apply_static_shot_annotations(
                &routine,
                &mut self.pending_annotations,
            );
            let runtime_params = crate::routine_annotations::seed_linked_parameters(
                &routine,
                runtime_params.clone(),
                &self.pending_annotations,
            );

            // Before the context merges defaults in; see the dual-boiler twin.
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
                self.state,
                self.current_configuration(),
                runtime_params
            );

            // Start shot logging
            use variegated_controller_types::{ShotLogMetadata, ShotType, ShotStatus, RoutineExecutionMetadata};
            let metadata = ShotLogMetadata {
                // Copied, not moved, and the user's annotations only -- see the
                // equivalent block in `dual_boiler_single_group`.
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
                // Filled in by `finish_shot` -- see the equivalent block in
                // `dual_boiler_single_group`.
                recorded_at_unix_millis: None,
                // Filled in by the settle read -- likewise.
                final_weight_grams: None,
                final_volume_ml: None,
            };
            // Any shot still waiting for its drips is resolved before this one takes the
            // slot the settle read writes to -- see the equivalent line in
            // `dual_boiler_single_group`.
            self.complete_pending_settle(true).await;

            // A manual brew already in progress hands its log over here -- see the note on
            // the equivalent line in `dual_boiler_single_group`.
            self.manual_shot_active = false;
            self.shot_logger.start_shot(metadata);
            self.previous_routine_step = None;

            // Cleared here so a new routine does not inherit the previous one's loss timer.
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

            // `finally` runs *before* the restore, so that nothing a routine sets outlives
            // it. These commands are for actions -- stopping a brew, taring a scale -- and
            // any configuration one of them touches is undone by the restore below. That is
            // the intended reading rather than a side effect: a routine's effects end with
            // the routine.
            //
            // It used to run last, which made `finally` the one hole in that rule: a
            // `SetGroupPressure` there survived the routine and nothing said so.
            for cmd in finally_commands {
                self.handle_machine_command(cmd).await;
            }

            // Restore saved configuration by splitting into persistent and ephemeral parts
            let saved_config = &routine.saved_configuration;
            self.configuration.persistent = saved_config.persistent;
            self.configuration.ephemeral = saved_config.ephemeral;
            // Save the restored persistent configuration
            self.save_persistent_configuration().await;
            self.curve_start_time = None;  // Reset curve start time when routine exits

            // **Never resume an active state.** The old ordering prevented this by accident:
            // `finally`'s `StopBrewing` ran last and won. With `finally` moved ahead of the
            // restore, handing `saved_state` straight back would resume a brew the routine
            // had just stopped -- so an active state falls back to idle, and only an idle
            // one is restored as-is.
            let resume_state = match routine.saved_state {
                SingleBoilerSingleGroupControllerState::Brewing
                | SingleBoilerSingleGroupControllerState::PumpingToWaterTap => {
                    SingleBoilerSingleGroupControllerState::BrewModeIdle
                }
                other => other,
            };
            self.transition_to_state(resume_state).await;

            MachineCommandContext::finish_routine_shot_log(self);

            self.previous_routine_step = None;
        } else {
            log_warn!("No routine to exit");
        }
    }

    /// `TakeOverRoutine`: drop the routine and leave its brew running under manual control.
    ///
    /// [`Self::handle_routine_exit`] less the things that end a shot: no `finally`, which is
    /// there to stop the brew; no state transition, so a `Brewing` machine stays `Brewing`; and
    /// no closing of the shot log, which is handed over instead. The configuration is restored
    /// exactly as on a cancel, and only then retargeted -- the restore would otherwise overwrite
    /// the retarget.
    async fn handle_routine_takeover(&mut self) {
        let Some(routine) = self.current_routine.take() else {
            // A press that raced the routine's own end, most likely.
            log_warn!("No routine to take over");
            return;
        };
        log_info!("Taking over routine {}; the brew continues", routine.routine_index);

        let saved_config = &routine.saved_configuration;
        self.configuration.persistent = saved_config.persistent;
        self.configuration.ephemeral = saved_config.ephemeral;
        self.save_persistent_configuration().await;
        self.hand_routine_brew_to_manual().await;

        self.previous_routine_step = None;
        self.prerequisite_lost_since = None;
    }

}

// `impl From<SingleBoilerSingleGroupConfiguration> for Configuration` now lives beside the
// type it converts, in `crate::single_boiler_config`.

/// This machine's half of the shared pump loops.
///
/// Four accessors, and the limit loop and integral seeding come with them. See
/// [`crate::command::pump::PumpLoopContext`].
impl<
    'a,
    ChannelM: RawMutex,
    M: RawMutex,
    StorageM: RawMutex + 'static,
    // `+ 'a` on the stores, matching the inherent impl above. The pump loop's process
    // variable now comes from `input_flow_for_control`, an inherent method, and calling it
    // from here is what makes these bounds necessary: the inherent impl declares them, so an
    // impl that borrows `&mut self` to reach it has to promise the same thing. The sibling
    // `MachineCommandContext` impl below has carried them all along.
    SettingsStoreT: SettingsStorage<SingleBoilerSingleGroupPersistentConfiguration> + 'a,
    RoutineRepoT: RoutineRepository + 'static,
    ScheduleStoreT: ScheduleStore + 'static,
    BluetoothStoreT: SettingsStorage<BluetoothAssociations> + 'a,
    WifiStoreT: SettingsStorage<StoredWifiCredentials> + 'a,
    UploadStoreT: SettingsStorage<ShotUploadConfig> + 'a,
    TimezoneStoreT: SettingsStorage<TimezoneSetting> + 'a,
    const N_CHANNEL: usize,
    const N_WATCH: usize,
    const N_SUBS: usize,
    const N_CONFIG_SUBS: usize
> command::pump::PumpLoopContext
    for SingleBoilerSingleGroupController<'a, ChannelM, M, StorageM, SettingsStoreT, RoutineRepoT, ScheduleStoreT, BluetoothStoreT, WifiStoreT, UploadStoreT, TimezoneStoreT, N_CHANNEL, N_WATCH, N_SUBS, N_CONFIG_SUBS>
{
    /// One heating element and one pump, so all three tunings live in one flat struct.
    fn pump_loop_inputs(&mut self, quantity: PumpQuantity) -> (PidParameters, f32) {
        let pressure_params = self.configuration.persistent.pid_parameters.pump_pressure_params;
        let flow_params = self.configuration.persistent.pid_parameters.pump_flow_rate_params;
        let output_flow_params =
            self.configuration.persistent.pid_parameters.pump_output_flow_rate_params;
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

    /// The duty the pump is **actually running at**, not the `FixedDutyCycle` target -- see
    /// [`crate::pump_transfer::PumpPidEngagement::last_commanded_duty`]. The dual-boiler still
    /// reads the target; that difference is pre-existing and deliberately left alone.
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
/// The accessors hand the shared handlers a field; the behaviours below are the ones a
/// one-boiler, one-element machine genuinely does differently -- or, in nine cases, does not do
/// at all. See [`crate::command::context`] for why the dispatch itself is not here.
impl<
    'a,
    ChannelM: RawMutex,
    M: RawMutex,
    StorageM: RawMutex + 'static,
    SettingsStoreT: SettingsStorage<SingleBoilerSingleGroupPersistentConfiguration> + 'a,
    RoutineRepoT: RoutineRepository + 'static,
    ScheduleStoreT: ScheduleStore + 'static,
    BluetoothStoreT: SettingsStorage<BluetoothAssociations> + 'a,
    WifiStoreT: SettingsStorage<StoredWifiCredentials> + 'a,
    UploadStoreT: SettingsStorage<ShotUploadConfig> + 'a,
    TimezoneStoreT: SettingsStorage<TimezoneSetting> + 'a,
    const N_CHANNEL: usize,
    const N_WATCH: usize,
    const N_SUBS: usize,
    const N_CONFIG_SUBS: usize
> command::MachineCommandContext<'a>
    for SingleBoilerSingleGroupController<'a, ChannelM, M, StorageM, SettingsStoreT, RoutineRepoT, ScheduleStoreT, BluetoothStoreT, WifiStoreT, UploadStoreT, TimezoneStoreT, N_CHANNEL, N_WATCH, N_SUBS, N_CONFIG_SUBS>
{
    type Configuration = SingleBoilerSingleGroupConfiguration;
    type StorageM = StorageM;
    type ChannelM = ChannelM;
    type RoutineRepo = RoutineRepoT;
    type ScheduleStoreT = ScheduleStoreT;
    type Group = Group<'a, M, N_WATCH>;

    fn group(&mut self) -> &mut Self::Group {
        &mut self.group
    }

    fn tank_water_level(&mut self) -> Option<WaterLevelType> {
        self.tank.as_mut().and_then(|tank| tank.get_water_level())
    }

    fn tank_empty_threshold(&self) -> Option<WaterLevelType> {
        // Always `None` here: this machine has no tank, so the resolver answers with nothing
        // rather than with a threshold nothing could measure against.
        self.configuration.tank_config(0).and_then(|tank| tank.empty_threshold)
    }

    fn curve_start_time_mut(&mut self) -> &mut Option<Instant> {
        &mut self.curve_start_time
    }

    async fn save_persistent_configuration(&mut self) {
        SingleBoilerSingleGroupController::save_persistent_configuration(self).await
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
    /// **Scale weight only, and volume derived from it at ~1 g/mL** — the same rule the live
    /// `output_volume` follows on this machine, and for the same reason: the GS3 falls back to
    /// the input volume accrued since first drop, which is an estimate, and this machine does
    /// not make it. So a Silvia with no scale records `(None, None)`, which is an accurate
    /// account of what it measured.
    ///
    /// The reconfiguration comes after the read. See the GS3's equivalent for what happens if
    /// it comes before.
    async fn take_settled_output(
        &mut self,
    ) -> (
        Option<variegated_controller_types::WeightType>,
        Option<OutputVolumeType>,
    ) {
        let weight = self.group.get_output_weight();
        let volume = weight.map(|w| w as OutputVolumeType);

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

    type BluetoothSink = crate::settings::OwnedStore<BluetoothStoreT>;
    type WifiSink = crate::settings::OwnedStore<WifiStoreT>;
    type UploadSink = crate::settings::OwnedStore<UploadStoreT>;
    type TimezoneSink = crate::settings::OwnedStore<TimezoneStoreT>;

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

    /// `SteamModeIdle` is not busy -- despite the boiler being hot, nothing is flowing and no
    /// shot is at stake.
    fn is_busy(&self) -> bool {
        self.current_routine.is_some()
            || matches!(
                self.state,
                SingleBoilerSingleGroupControllerState::Brewing
                    | SingleBoilerSingleGroupControllerState::PumpingToWaterTap
            )
    }

    // ---- Machine-specific behaviour --------------------------------------------------

    async fn start_brewing(&mut self) {
        if self.should_block_water_operation() {
            self.note_refusal(
                "start_brewing_water_tank_low",
                crate::command::shot::RefusalReason::TankEmpty,
            );
            return;
        }
        self.transition_to_state(SingleBoilerSingleGroupControllerState::Brewing).await;
    }

    async fn stop_brewing(&mut self) {
        self.transition_to_state(SingleBoilerSingleGroupControllerState::BrewModeIdle).await;
    }

    async fn start_water_tap(&mut self) {
        if self.should_block_water_operation() {
            self.note_refusal(
                "water_tap_water_tank_low",
                crate::command::shot::RefusalReason::TankEmpty,
            );
            return;
        }
        self.transition_to_state(SingleBoilerSingleGroupControllerState::PumpingToWaterTap).await;
    }

    async fn stop_water_tap(&mut self) {
        self.transition_to_state(SingleBoilerSingleGroupControllerState::BrewModeIdle).await;
    }

    // Permanent refusals: one heating element and no steam valve. Steam is a *mode* of the
    // single boiler here -- `EnableBoiler(1)` against the mode table in
    // `crate::single_boiler_state` -- not a wand with a valve to open.
    async fn start_steaming(&mut self, _index: SteamWandIndex) {
        command::refuse("StartSteaming", "steam is a boiler mode here, not a wand")
    }

    async fn stop_steaming(&mut self, _index: SteamWandIndex) {
        command::refuse("StopSteaming", "steam is a boiler mode here, not a wand")
    }

    async fn set_steam_valve_openness(&mut self, _index: SteamWandIndex, _openness: ValveOpenType) {
        command::refuse("SetSteamValveOpenness", "this machine has no steam valve")
    }

    /// The mode table is `crate::single_boiler_state`, which is pure and host-tested.
    ///
    /// It used to be two chains of `if`/`else if`, and `PowerSave` had no arm returning from
    /// it -- a machine that entered power save stayed there until reboot, and the steam
    /// switch, which requires `BrewModeIdle`, could never work again. Refusals are deliberate
    /// and stay refusals: the machine will not change mode while it is brewing.
    async fn set_boiler_enabled(&mut self, enable: bool, index: BoilerIndex) {
        self.apply_boiler_mode_command(enable, index).await;
    }

    async fn set_machine_mode(&mut self, mode: MachineMode) {
        log_info!("Setting machine mode to {:?}", mode);
        self.configuration.ephemeral.mode = mode;

        // Anything in flight stops with it. Leaving a brew running on a machine the user has
        // just switched off would be the surprising reading of "off", and the gate in
        // `get_control_targets` would cut the pump underneath it anyway -- this way the state
        // machine agrees, and the shot log is closed.
        if mode != MachineMode::On {
            match self.state {
                SingleBoilerSingleGroupControllerState::Brewing
                | SingleBoilerSingleGroupControllerState::PumpingToWaterTap => {
                    self.transition_to_state(
                        SingleBoilerSingleGroupControllerState::BrewModeIdle,
                    )
                    .await;
                }
                _ => {}
            }
        }
    }

    /// Run inline, unlike the range optimizations: this controller owns its configuration
    /// store by value, and this rewrites a single key rather than a whole range.
    async fn optimize_configuration_storage(&mut self) {
        log_info!("Optimizing configuration storage");
        if let Err(e) = self.configuration_store.optimize_storage().await {
            log_warn!("Failed to optimize configuration storage: {}", e);
        }
    }

    /// Published here rather than by setting a pending flag, so the answer is on the channel
    /// before this returns. The caller is a consumer that has just discovered it has no
    /// configuration at all; making it wait for the next comparison tick would be an odd way
    /// to answer "send it now".
    ///
    /// Deliberately does not touch `task`'s `last_configuration`. Publishing a value equal to
    /// it is harmless -- the change comparison sees no change and does not publish again --
    /// whereas resetting it would make the *next* genuine change invisible.
    async fn request_configuration(&mut self) {
        log_info!("Configuration republish requested");
        let config = self.general_configuration(self.current_configuration()).await;
        self.configuration_channel_sender.publish_immediate(config);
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
        self.configuration.persistent.pump_configuration = Some(config);
        self.save_persistent_configuration().await;
    }

    // Permanent refusal: the tap is the group pump into a different path rather than a tap
    // with hardware of its own, so there is no `WaterTapConfiguration` to write.
    // `StartPumpingToWaterTap` *is* handled -- it is the dispensing that exists here, not the
    // configuration.
    async fn set_water_tap_pump_configuration(
        &mut self,
        _index: WaterTapIndex,
        _config: variegated_controller_types::PumpConfiguration,
    ) {
        command::refuse(
            "SetWaterTapPumpConfiguration",
            "this machine has no separately configured water tap",
        )
    }

    /// Permanent refusal: no autofill. The boiler is filled from the tank by the group pump.
    async fn set_fill_pump_configuration(
        &mut self,
        _index: BoilerIndex,
        _config: variegated_controller_types::PumpConfiguration,
    ) {
        command::refuse("SetFillPumpConfiguration", "this machine has no fill mechanism")
    }

    // Permanent refusals: one element cannot contend with itself. Both of these exist to keep
    // two heating elements from drawing at once.
    async fn set_heating_element_interlock(&mut self, _enabled: bool) {
        command::refuse("SetHeatingElementInterlock", "this machine has one heating element")
    }

    // The empty-tank interlock. This machine has no tank at all -- its `Configuration` synthesizes
    // one so the published shape matches, but nothing fills it and nothing senses it -- so there
    // is nothing here to guard and nothing to configure.
    async fn set_prevent_start_on_empty_tank(&mut self, _enabled: bool) {
        command::refuse("SetPreventStartOnEmptyTank", "this machine has no water tank")
    }

    async fn set_allow_continue_on_empty_tank(&mut self, _enabled: bool) {
        command::refuse("SetAllowContinueOnEmptyTank", "this machine has no water tank")
    }

    async fn set_tank_configuration(
        &mut self,
        _index: variegated_controller_types::TankIndex,
        _config: variegated_controller_types::TankConfiguration,
    ) {
        command::refuse("SetTankConfiguration", "this machine has no water tank")
    }

    async fn set_heating_element_contention_strategy(
        &mut self,
        _strategy: variegated_controller_types::HeatingElementContentionStrategy,
    ) {
        command::refuse(
            "SetHeatingElementContentionStrategy",
            "this machine has one heating element",
        )
    }

    async fn set_water_dispersal_pump_strategy(
        &mut self,
        _index: WaterTapIndex,
        _strategy: WaterDispersalPumpStrategy,
    ) {
        command::refuse(
            "SetWaterDispersalPumpStrategy",
            "this machine has no separately configured water tap",
        )
    }
}