use async_trait::async_trait;
use embassy_sync::blocking_mutex::raw::RawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::{Duration, Instant};
use crate::{BrewMechanism, BrewMechanismError, WaterTapMechanism, WaterTapMechanismError, HexadecimalDutyCycleType, WaterLevelType, Pump, ServiceAction, ServiceMechanism, ServiceMechanismError, ValveMechanism};
use super::BREW_BOILER_FILL_DUTY;
use alloc::boxed::Box;
use defmt::Format;
use variegated_log::log_info;

#[derive(Debug, Clone, Format)]
pub struct DualBoilerConfig {
    pub heating_element_interlock: bool,
    pub allow_simultaneous_operations: bool,
}

impl Default for DualBoilerConfig {
    fn default() -> Self {
        DualBoilerConfig {
            heating_element_interlock: true,
            allow_simultaneous_operations: true,
        }
    }
}

/// The states this mechanism reports it is in.
///
/// `FillingTank` and `SteamingAndDispensingWater` are never constructed, and that is a gap
/// in the bookkeeping rather than a missing feature: what actually drives the hardware is
/// the arbitration in `update`, which works off `brew_request` / `water_dispersal_request` /
/// `fill_request` / `steam_dispersal_request` and never consults this enum. Tank filling
/// does happen -- the `fill_request` branch drives the fill solenoid -- it just is not
/// reflected here, and the same goes for steaming while dispensing water.
///
/// Kept with an `#[allow]` rather than deleted, because deleting them would erase the
/// record that this enum is meant to cover those two cases. Wiring the assignments up is a
/// change to state tracking, not a warnings fix.
///
/// `BrewingAndDispensingWater` is unconstructed too, but for the opposite reason: brewing
/// and dispensing share the one pump and are now mutually exclusive, so it is a state the
/// machine is not allowed to reach rather than one the bookkeeping forgot to record. It
/// stays because `get_dispensing_state` reads it, and because a variant that names a
/// forbidden state is a cheaper record of the rule than a comment alone.
#[allow(dead_code)]
#[derive(Debug, Clone, Copy, Format)]
enum DualBoilerMechanismState {
    Idle,
    BrewingOnly,
    SteamingOnly,
    BrewingAndSteaming,
    FillingTank,
    DispensingWater,
    DispensingSteam,
    BrewingAndDispensingWater,
    SteamingAndDispensingWater,
}

pub struct DualBoilerMechanism<'a> {
    pump: Option<Box<dyn Pump + Send + 'a>>,
    group_solenoid: Option<Box<dyn ValveMechanism + Send + 'a>>,
    fill_solenoid: Option<Box<dyn ValveMechanism + Send + 'a>>,
    water_dispersal_solenoid: Option<Box<dyn ValveMechanism + Send + 'a>>,
    steam_dispersal_solenoid: Option<Box<dyn ValveMechanism + Send + 'a>>,
    state: DualBoilerMechanismState,
    config: DualBoilerConfig,
    // Unified resource requests
    brew_request: Option<HexadecimalDutyCycleType>,
    water_dispersal_request: Option<HexadecimalDutyCycleType>,
    fill_request: Option<HexadecimalDutyCycleType>,
    steam_dispersal_request: bool,
    service_request: Option<ServiceAction>,
}

impl<'a> DualBoilerMechanism<'a> {
    pub fn new(
        pump: Option<Box<dyn Pump + Send + 'a>>,
        group_solenoid: Option<Box<dyn ValveMechanism + Send + 'a>>,
        fill_solenoid: Option<Box<dyn ValveMechanism + Send + 'a>>,
        water_dispersal_solenoid: Option<Box<dyn ValveMechanism + Send + 'a>>,
        steam_dispersal_solenoid: Option<Box<dyn ValveMechanism + Send + 'a>>,
        config: DualBoilerConfig,
    ) -> Self {
        DualBoilerMechanism {
            pump,
            group_solenoid,
            fill_solenoid,
            water_dispersal_solenoid,
            steam_dispersal_solenoid,
            state: DualBoilerMechanismState::Idle,
            config,
            brew_request: None,
            water_dispersal_request: None,
            fill_request: None,
            steam_dispersal_request: false,
            service_request: None,
        }
    }

    pub fn start_brewing(&mut self) {
        match self.state {
            DualBoilerMechanismState::Idle => {
                self.state = DualBoilerMechanismState::BrewingOnly;
            }
            DualBoilerMechanismState::SteamingOnly if self.config.allow_simultaneous_operations => {
                self.state = DualBoilerMechanismState::BrewingAndSteaming;
            }
            // No `DispensingWater` arm: brewing and dispensing share the pump, so a shot started
            // into a running tap gets half the flow it asked for. `allow_simultaneous_operations`
            // does not reach this -- it is about the two boilers, not the one pump.
            _ => return, // Cannot start brewing in current state
        }

        if let Some(ref mut solenoid) = self.group_solenoid {
            log_info!("Opening group solenoid");
            let _ = solenoid.set_valve_state(100);
        }
    }

    pub fn stop_brewing(&mut self) {
        match self.state {
            DualBoilerMechanismState::BrewingOnly => {
                self.state = DualBoilerMechanismState::Idle;
            }
            DualBoilerMechanismState::BrewingAndSteaming => {
                self.state = DualBoilerMechanismState::SteamingOnly;
            }
            DualBoilerMechanismState::BrewingAndDispensingWater => {
                self.state = DualBoilerMechanismState::DispensingWater;
            }
            _ => return, // Not currently brewing
        }

        if let Some(ref mut solenoid) = self.group_solenoid {
            log_info!("Closing group solenoid");
            let _ = solenoid.set_valve_state(0);
        }

        // Clear brew request and re-arbitrate
        self.brew_request = None;
        self.arbitrate_all_resources();
    }


    pub fn start_steam_dispersal(&mut self) {
        match self.state {
            DualBoilerMechanismState::Idle => {
                self.state = DualBoilerMechanismState::DispensingSteam;
            }
            _ => return, // Steam dispersal typically exclusive
        }

        if let Some(ref mut solenoid) = self.steam_dispersal_solenoid {
            log_info!("Opening steam dispersal solenoid");
            let _ = solenoid.set_valve_state(100);
        }
    }

    pub fn stop_steam_dispersal(&mut self) {
        match self.state {
            DualBoilerMechanismState::DispensingSteam => {
                self.state = DualBoilerMechanismState::Idle;
            }
            _ => return, // Not currently dispensing steam
        }

        if let Some(ref mut solenoid) = self.steam_dispersal_solenoid {
            log_info!("Closing steam dispersal solenoid");
            let _ = solenoid.set_valve_state(0);
        }
    }

    pub fn is_brewing(&self) -> bool {
        matches!(
            self.state,
            DualBoilerMechanismState::BrewingOnly
                | DualBoilerMechanismState::BrewingAndSteaming
                | DualBoilerMechanismState::BrewingAndDispensingWater
        )
    }

    pub fn get_pump_duty_cycle(&self) -> Option<HexadecimalDutyCycleType> {
        self.pump.as_ref().map(|pump| pump.get_duty_cycle())
    }

    pub fn get_group_solenoid_state(&self) -> Option<bool> {
        self.group_solenoid.as_ref().map(|solenoid| solenoid.get_binary_state())
    }

    fn arbitrate_all_resources(&mut self) {
        // Comprehensive resource arbitration based on priority:
        // 0. A service operation (exclusive: everything else waits, steam included)
        // 1. Brewing (highest priority)
        // 2. Water dispersal (medium priority)
        // 3. Filling (lowest priority)
        // 4. Steam (independent, can run with others if configured)
        //
        // A service operation outranks brewing because nothing may start one over a brew or a
        // tap (`DualBoilerServiceMechanism::set_operation` refuses), while the controller keeps
        // re-sending "not brewing" and "fill off" every tick. Those requests are recorded and
        // simply not actuated until the operation is released.

        let (pump_duty, group_solenoid, water_solenoid, fill_solenoid, steam_solenoid) =
            if let Some(operation) = self.service_request {
                match operation {
                    ServiceAction::BrewBoilerFill => (BREW_BOILER_FILL_DUTY.into(), true, false, false, false),
                    ServiceAction::ServiceBoilerFill => (HexadecimalDutyCycleType::FULL, false, false, true, false),
                    ServiceAction::OpenBrewSolenoid => (HexadecimalDutyCycleType::OFF, true, false, false, false),
                    ServiceAction::OpenTeaSolenoid => (HexadecimalDutyCycleType::OFF, false, true, false, false),
                }
            } else if let Some(brew_duty) = self.brew_request {
                // Brewing gets pump + group solenoid
                // BLOCKS fill solenoid (safety - can't fill service boiler while brewing)
                // BLOCKS water dispersal (resource conflict - one pump, two destinations)
                // Allows steam if configured
                (
                    brew_duty,
                    true,
                    false, // Always block water dispersal during brew
                    false, // Always block fill during brew
                    self.steam_dispersal_request && self.config.allow_simultaneous_operations
                )
            } else if let Some(water_duty) = self.water_dispersal_request {
                // Water dispersal gets pump + water solenoid
                // Blocks fill solenoid (resource conflict - can't use pump for both)
                (
                    water_duty,
                    false,
                    true,
                    false, // Block fill during water dispersal
                    self.steam_dispersal_request
                )
            } else if let Some(fill_duty) = self.fill_request {
                // Fill gets pump + fill solenoid
                // Blocks everything else (pump busy)
                (fill_duty, false, false, true, false)
            } else if self.steam_dispersal_request {
                // Steam only (no pump needed)
                (HexadecimalDutyCycleType::OFF, false, false, false, true)
            } else {
                // All off
                (HexadecimalDutyCycleType::OFF, false, false, false, false)
            };

        // Apply arbitrated states to hardware
        if let Some(pump) = &mut self.pump {
            let _ = pump.set_duty_cycle(pump_duty);
        }
        if let Some(solenoid) = &mut self.group_solenoid {
            let _ = solenoid.set_valve_state(if group_solenoid { 100 } else { 0 });
        }
        if let Some(solenoid) = &mut self.water_dispersal_solenoid {
            let _ = solenoid.set_valve_state(if water_solenoid { 100 } else { 0 });
        }
        if let Some(solenoid) = &mut self.fill_solenoid {
            let _ = solenoid.set_valve_state(if fill_solenoid { 100 } else { 0 });
        }
        if let Some(solenoid) = &mut self.steam_dispersal_solenoid {
            let _ = solenoid.set_valve_state(if steam_solenoid { 100 } else { 0 });
        }
    }

    // Unified resource request methods
    pub fn request_brew_state(&mut self, brewing: bool, duty_cycle: HexadecimalDutyCycleType) {
        self.brew_request = if brewing {
            Some(duty_cycle)
        } else {
            None
        };
        self.arbitrate_all_resources();
    }

    pub fn request_water_dispersal_state(&mut self, dispensing: bool, duty_cycle: HexadecimalDutyCycleType) {
        self.water_dispersal_request = if dispensing {
            Some(duty_cycle)
        } else {
            None
        };
        self.arbitrate_all_resources();
    }

    pub fn request_fill_state(&mut self, filling: bool, duty_cycle: HexadecimalDutyCycleType) {
        self.fill_request = if filling {
            Some(duty_cycle)
        } else {
            None
        };
        self.arbitrate_all_resources();
    }

    pub fn request_steam_dispersal_state(&mut self, steaming: bool) {
        self.steam_dispersal_request = steaming;
        self.arbitrate_all_resources();
    }

    /// Hold the actuators for a service operation, or release them with `None`.
    ///
    /// Refuses to start one over a brew or a water tap, which would otherwise be cut off mid-pour
    /// by the arbitration above. A pending fill is not a reason to refuse: filling is the lowest
    /// priority already, and resumes when the operation is released.
    pub fn request_service(&mut self, operation: Option<ServiceAction>) -> Result<(), ServiceMechanismError> {
        if let Some(operation) = operation {
            if !self.supports_service(operation) {
                return Err(ServiceMechanismError::NotFitted);
            }
            if self.brew_request.is_some() || self.water_dispersal_request.is_some() {
                return Err(ServiceMechanismError::Busy);
            }
        }
        self.service_request = operation;
        self.arbitrate_all_resources();
        Ok(())
    }

    pub fn service_operation(&self) -> Option<ServiceAction> {
        self.service_request
    }

    pub fn supports_service(&self, operation: ServiceAction) -> bool {
        match operation {
            ServiceAction::BrewBoilerFill => self.pump.is_some() && self.group_solenoid.is_some(),
            ServiceAction::ServiceBoilerFill => self.pump.is_some() && self.fill_solenoid.is_some(),
            ServiceAction::OpenBrewSolenoid => self.group_solenoid.is_some(),
            ServiceAction::OpenTeaSolenoid => self.water_dispersal_solenoid.is_some(),
        }
    }
}

/// How long a boiler's level must read at or above its fill threshold before a fill counts as
/// done.
const FILL_LEVEL_HOLD: Duration = Duration::from_secs(2);

/// Whether a filling boiler's level has held at or above its threshold for [`FILL_LEVEL_HOLD`].
///
/// One rule for "full", shared by the automatic fill below and a service boiler fill started from
/// the panel, so the two cannot come to disagree about when to stop.
#[derive(Debug, Clone, Copy, Default)]
pub struct LevelHold {
    reached_at: Option<Instant>,
}

impl LevelHold {
    pub const fn new() -> Self {
        LevelHold { reached_at: None }
    }

    /// Record a reading, and answer whether the level has now held long enough.
    ///
    /// A reading below the threshold restarts the hold.
    pub fn observe(&mut self, level: WaterLevelType, threshold: WaterLevelType, now: Instant) -> bool {
        if level < threshold {
            self.reached_at = None;
            return false;
        }
        let reached_at = *self.reached_at.get_or_insert(now);
        now.saturating_duration_since(reached_at) >= FILL_LEVEL_HOLD
    }

    pub fn reset(&mut self) {
        self.reached_at = None;
    }
}

pub struct DualBoilerFillMechanism<'a, M: RawMutex> {
    mechanism: &'a Mutex<M, DualBoilerMechanism<'a>>,
    level_hold: LevelHold,
    is_filling_cycle: bool,
}

impl<'a, M: RawMutex> DualBoilerFillMechanism<'a, M> {
    pub fn new(mechanism: &'a Mutex<M, DualBoilerMechanism<'a>>) -> Self {
        DualBoilerFillMechanism {
            mechanism,
            level_hold: LevelHold::new(),
            is_filling_cycle: false,
        }
    }

    pub async fn set_fill_state(&mut self, filling: bool, duty_cycle: HexadecimalDutyCycleType) {
        let mut mechanism = self.mechanism.lock().await;
        mechanism.request_fill_state(filling, duty_cycle);
    }

    pub async fn check_and_fill_if_needed(
        &mut self,
        current_level: WaterLevelType,
        threshold: Option<WaterLevelType>,
        tank_empty: bool,
        prevent_on_empty: bool,
        allow_continue: bool,
    ) {
        if let Some(fill_threshold) = threshold {
            let mechanism = self.mechanism.lock().await;
            let is_idle = matches!(mechanism.state, DualBoilerMechanismState::Idle);
            drop(mechanism);

            if current_level < fill_threshold {
                // Below threshold - need to fill

                // Check tank before filling
                let should_block = if prevent_on_empty && tank_empty {
                    // Tank is empty. Should we block?
                    if self.is_filling_cycle {
                        // Fill in progress: respect allow_continue
                        !allow_continue
                    } else {
                        // Starting new fill: always block
                        true
                    }
                } else {
                    false // Tank not empty or feature disabled
                };

                if is_idle && !should_block {
                    // Start/continue filling cycle (tank has water or feature disabled)
                    self.is_filling_cycle = true;
                    self.level_hold.reset();
                    self.set_fill_state(true, HexadecimalDutyCycleType::FULL).await;
                } else {
                    // Can't fill (not idle OR tank empty). Not logged: this runs
                    // from the same 10 Hz loop, and an empty tank is a normal
                    // bench state that would hold for a whole session. The
                    // condition is carried structurally -- `TankStatus::water_level`
                    // shows the tank empty and `BoilerStatus::water_level` shows
                    // the boiler wanting water -- and unlike the boiler heating
                    // interlocks there is only one possible cause here, so there is
                    // no "which one tripped" ambiguity for text to resolve.
                    self.is_filling_cycle = false;
                    self.level_hold.reset();
                    self.set_fill_state(false, HexadecimalDutyCycleType::OFF).await;
                }
            } else {
                // At or above threshold
                if self.is_filling_cycle {
                    // We're in an active fill cycle - keep filling until the level has held
                    if self.level_hold.observe(current_level, fill_threshold, Instant::now()) {
                        self.is_filling_cycle = false;
                        self.level_hold.reset();
                        self.set_fill_state(false, HexadecimalDutyCycleType::OFF).await;
                    } else {
                        self.set_fill_state(true, HexadecimalDutyCycleType::FULL).await;
                    }
                } else {
                    // Not in a fill cycle and level is above threshold - do nothing (stay off)
                    self.set_fill_state(false, HexadecimalDutyCycleType::OFF).await;
                }
            }
        } else {
            // No threshold set - turn off fill and end any fill cycle
            self.is_filling_cycle = false;
            self.level_hold.reset();
            self.set_fill_state(false, HexadecimalDutyCycleType::OFF).await;
        }
    }
}

pub struct DualBoilerBrewMechanism<'a, M: RawMutex> {
    mechanism: &'a Mutex<M, DualBoilerMechanism<'a>>,
}

impl<'a, M: RawMutex> DualBoilerBrewMechanism<'a, M> {
    pub fn new(mechanism: &'a Mutex<M, DualBoilerMechanism<'a>>) -> Self {
        DualBoilerBrewMechanism { mechanism }
    }
}

#[async_trait]
impl<'a, M: RawMutex + Sync> BrewMechanism for DualBoilerBrewMechanism<'a, M> {
    async fn set_state(&mut self, brewing: bool, duty_cycle: HexadecimalDutyCycleType) -> Result<(), BrewMechanismError> {
        let mut mechanism = self.mechanism.lock().await;
        mechanism.request_brew_state(brewing, duty_cycle);
        Ok(())
    }

    fn get_pump_duty_cycle(&self) -> Option<HexadecimalDutyCycleType> {
        let mechanism = self.mechanism.try_lock();
        mechanism.ok().and_then(|m| m.get_pump_duty_cycle())
    }

    fn get_brew_state(&self) -> bool {
        let mechanism = self.mechanism.try_lock();
        mechanism.map_or(false, |m| m.is_brewing())
    }

    fn get_three_way_valve_open(&self) -> Option<bool> {
        let mechanism = self.mechanism.try_lock();
        mechanism.ok().and_then(|m| m.get_group_solenoid_state())
    }
}

pub struct DualBoilerServiceMechanism<'a, M: RawMutex> {
    mechanism: &'a Mutex<M, DualBoilerMechanism<'a>>,
}

impl<'a, M: RawMutex> DualBoilerServiceMechanism<'a, M> {
    pub fn new(mechanism: &'a Mutex<M, DualBoilerMechanism<'a>>) -> Self {
        DualBoilerServiceMechanism { mechanism }
    }
}

#[async_trait]
impl<'a, M: RawMutex + Sync> ServiceMechanism for DualBoilerServiceMechanism<'a, M> {
    async fn set_operation(&mut self, operation: Option<ServiceAction>) -> Result<(), ServiceMechanismError> {
        let mut mechanism = self.mechanism.lock().await;
        mechanism.request_service(operation)
    }

    fn get_operation(&self) -> Option<ServiceAction> {
        self.mechanism.try_lock().ok().and_then(|m| m.service_operation())
    }

    fn supports(&self, operation: ServiceAction) -> bool {
        // `try_lock` like the getters above; the actuator set never changes after construction,
        // so a contended lock answering "no" can only delay a start by one press.
        self.mechanism.try_lock().map_or(false, |m| m.supports_service(operation))
    }
}

pub struct DualBoilerWaterTapMechanism<'a, M: RawMutex> {
    mechanism: &'a Mutex<M, DualBoilerMechanism<'a>>,
}

impl<'a, M: RawMutex> DualBoilerWaterTapMechanism<'a, M> {
    pub fn new(mechanism: &'a Mutex<M, DualBoilerMechanism<'a>>) -> Self {
        DualBoilerWaterTapMechanism { mechanism }
    }
}

#[async_trait]
impl<'a, M: RawMutex + Sync> WaterTapMechanism for DualBoilerWaterTapMechanism<'a, M> {
    async fn set_state(&mut self, dispensing: bool, duty_cycle: HexadecimalDutyCycleType) -> Result<(), WaterTapMechanismError> {
        let mut mechanism = self.mechanism.lock().await;
        mechanism.request_water_dispersal_state(dispensing, duty_cycle);
        Ok(())
    }

    fn get_pump_duty_cycle(&self) -> Option<HexadecimalDutyCycleType> {
        let mechanism = self.mechanism.try_lock();
        mechanism.ok().and_then(|m| m.get_pump_duty_cycle())
    }

    fn get_dispensing_state(&self) -> bool {
        let mechanism = self.mechanism.try_lock();
        mechanism.map_or(false, |m| matches!(
            m.state,
            DualBoilerMechanismState::DispensingWater
                | DualBoilerMechanismState::BrewingAndDispensingWater
                | DualBoilerMechanismState::SteamingAndDispensingWater
        ))
    }
}