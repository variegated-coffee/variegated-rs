//! The dual-boiler machine's configuration, and how it reaches the wire.
//!
//! Split out of [`crate::dual_boiler_single_group`] and **deliberately ungated**, where the
//! controller that owns it is behind `hardware`. Nothing here touches a peripheral: it is
//! three plain structs, their stored representation, their defaults, and the projection
//! onto the published [`Configuration`]. The controller re-exports all of it, so no caller
//! outside this crate changes.
//!
//! See [`crate::single_boiler_config`] for why the split exists; the same reasoning applies
//! to both machines, and having only one of them out here would defeat it -- the command
//! handlers are shared, so both configurations have to be constructible in a host test.

use crc::{Crc, CRC_32_ISCSI};
use postcard::{from_bytes_crc32, to_slice_crc32};
use sequential_storage::map::{SerializationError, Value};
use variegated_log::{log_info, log_warn};

use variegated_controller_types::DualBoilerSingleGroupControllerBoilers::{BrewBoiler, SteamBoiler};
use variegated_controller_types::SingleGroupControllerGroups::SingleGroup;
use variegated_controller_types::{
    BoilerConfiguration, BoilerControlMode, BoilerControlState, BoilerControlTargetValues,
    BoilerIndex, BrewActions, Configuration, DutyCycleType, FillConfiguration, GroupBrewControlMode,
    GroupBrewControlState, GroupBrewControlTargetValues, GroupBrewLimitMode, GroupConfiguration,
    GroupIndex, MachineConfiguration, MachineMode, PidLimits, PidParameterTarget, PidParameters,
    PidTerm, SteamWandConfiguration, SteamWandControlState, TankConfiguration,
    WaterDispersalPumpStrategy, WaterTapConfiguration,
};

/// Persistent configuration for dual-boiler single-group machine
/// Uses nested leaf types from variegated-controller-types for clean structure
///
/// IMPORTANT: Structure must remain consistent regardless of feature flags for serialization compatibility
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DualBoilerSingleGroupPersistentConfiguration {
    // General configuration components (leaf types from variegated-controller-types)
    pub machine: MachineConfiguration,
    pub brew_boiler: BoilerConfiguration,
    pub steam_boiler: BoilerConfiguration,
    pub group: GroupConfiguration,
    pub water_tap: WaterTapConfiguration,
    pub tank: TankConfiguration,
    pub steam_wand: SteamWandConfiguration,

    // Default control states (what to reset to on restart)
    pub default_group_brew_control_state: GroupBrewControlState,
    pub default_steam_wand_control_state: SteamWandControlState,

    // Dual-boiler-specific fields (not in general Configuration)
    pub heating_element_contention_strategy: variegated_controller_types::HeatingElementContentionStrategy,
    pub allow_simultaneous_operations: bool,
    pub pump_tacho_pulses_per_liter: Option<f32>,
}

/// Ephemeral (runtime-only) configuration for dual-boiler single-group machine
/// Contains current state that resets to defaults on restart
///
/// IMPORTANT: Structure must remain consistent regardless of feature flags for serialization compatibility
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DualBoilerSingleGroupEphemeralConfiguration {
    pub mode: MachineMode,
    // Current runtime control states (reset to defaults on restart)
    pub group_brew_control_state: GroupBrewControlState,
    pub steam_wand_control_state: SteamWandControlState,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize, PartialEq)]
pub struct DualBoilerSingleGroupConfiguration {
    pub persistent: DualBoilerSingleGroupPersistentConfiguration,
    pub ephemeral: DualBoilerSingleGroupEphemeralConfiguration,
}

impl DualBoilerSingleGroupConfiguration {
    pub fn effective_brew_boiler_control_mode(&self) -> BoilerControlMode {
        if self.ephemeral.mode != MachineMode::On {
            BoilerControlMode::Off
        } else {
            self.persistent.brew_boiler.control_state.mode
        }
    }

    pub fn effective_steam_boiler_control_mode(&self) -> BoilerControlMode {
        if self.ephemeral.mode != MachineMode::On {
            BoilerControlMode::Off
        } else {
            self.persistent.steam_boiler.control_state.mode
        }
    }

    pub fn effective_group_brew_control_mode(&self) -> GroupBrewControlMode {
        if self.ephemeral.mode != MachineMode::On {
            GroupBrewControlMode::Off
        } else {
            self.ephemeral.group_brew_control_state.mode
        }
    }
}

impl crate::command::ConfigurationAccess for DualBoilerSingleGroupConfiguration {
    fn boiler_control_state_mut(&mut self, index: BoilerIndex) -> Option<&mut BoilerControlState> {
        match index {
            0 => Some(&mut self.persistent.brew_boiler.control_state),
            1 => Some(&mut self.persistent.steam_boiler.control_state),
            _ => None,
        }
    }

    fn group_brew_control_state_mut(
        &mut self,
        index: GroupIndex,
    ) -> Option<&mut GroupBrewControlState> {
        match index {
            0 => Some(&mut self.ephemeral.group_brew_control_state),
            _ => None,
        }
    }

    /// In the stored `GroupConfiguration`, where the byte `auto_tare_enabled` used to occupy
    /// still is. The single-boiler machine keeps it somewhere else entirely.
    fn brew_actions_mut(
        &mut self,
        index: GroupIndex,
    ) -> Option<&mut variegated_controller_types::BrewActions> {
        match index {
            0 => Some(&mut self.persistent.group.brew_actions),
            _ => None,
        }
    }

    /// The boiler index selects the tuning, unlike the single-boiler machine's impl -- this
    /// machine has two elements and two of everything that heats.
    fn pid_parameters_mut(&mut self, target: PidParameterTarget) -> Option<&mut PidParameters> {
        match target {
            PidParameterTarget::BoilerPressure(index) => match index {
                0 => Some(&mut self.persistent.brew_boiler.pressure_pid_parameters),
                1 => Some(&mut self.persistent.steam_boiler.pressure_pid_parameters),
                _ => None,
            },
            PidParameterTarget::BoilerTemperature(index) => match index {
                0 => Some(&mut self.persistent.brew_boiler.temperature_pid_parameters),
                1 => Some(&mut self.persistent.steam_boiler.temperature_pid_parameters),
                _ => None,
            },
            // The group commands carry an index too, and it was ignored here before this was
            // shared. Kept ignored rather than quietly tightened: there is one group, so the
            // only reachable value is 0, and refusing a stray index would be a new refusal.
            PidParameterTarget::GroupFlowRate(_) => {
                Some(&mut self.persistent.group.flow_rate_pid_parameters)
            }
            PidParameterTarget::GroupPressure(_) => {
                Some(&mut self.persistent.group.pressure_pid_parameters)
            }
            PidParameterTarget::GroupOutputFlowRate(_) => {
                Some(&mut self.persistent.group.output_flow_rate_pid_parameters)
            }
        }
    }

    fn machine_config(&self) -> &variegated_controller_types::MachineConfiguration {
        &self.persistent.machine
    }

    fn machine_config_mut(&mut self) -> &mut variegated_controller_types::MachineConfiguration {
        &mut self.persistent.machine
    }

    /// One tank on this machine, so only index 0 resolves.
    fn tank_config(
        &self,
        index: variegated_controller_types::TankIndex,
    ) -> Option<&variegated_controller_types::TankConfiguration> {
        match index {
            0 => Some(&self.persistent.tank),
            _ => None,
        }
    }

    fn tank_config_mut(
        &mut self,
        index: variegated_controller_types::TankIndex,
    ) -> Option<&mut variegated_controller_types::TankConfiguration> {
        match index {
            0 => Some(&mut self.persistent.tank),
            _ => None,
        }
    }

    /// Brew boiler at 0, steam boiler at 1 -- the same order `boiler_control_state_mut` uses.
    fn boiler_config(
        &self,
        index: BoilerIndex,
    ) -> Option<&variegated_controller_types::BoilerConfiguration> {
        match index {
            0 => Some(&self.persistent.brew_boiler),
            1 => Some(&self.persistent.steam_boiler),
            _ => None,
        }
    }
}

impl<'a> Value<'a> for DualBoilerSingleGroupPersistentConfiguration {
    fn serialize_into(&self, buffer: &mut [u8]) -> Result<usize, SerializationError> {
        let crc = Crc::<u32>::new(&CRC_32_ISCSI);

        log_info!("Serializing DualBoilerSingleGroupConfiguration");

        let slice = match to_slice_crc32(self, buffer, crc.digest()) {
            Ok(bytes) => Ok(bytes.len()),
            Err(postcard::Error::SerializeBufferFull) => {
                log_warn!("Serialization buffer too small");

                Err(SerializationError::BufferTooSmall)
            },
            Err(_) => {
                log_warn!("Serialization error");

                Err(SerializationError::InvalidData)
            },
        };

        log_info!("Serialized DualBoilerSingleGroupConfiguration, len = {}", slice.clone().unwrap_or(0));

        slice
    }

    fn deserialize_from(buffer: &'a [u8]) -> Result<(Self, usize), SerializationError>
    where
        Self: Sized
    {
        log_info!("Deserializing configuration");

        let crc = Crc::<u32>::new(&CRC_32_ISCSI);

        let v = match from_bytes_crc32(buffer, crc.digest()) {
            Ok(value) => Ok(value),
            Err(postcard::Error::DeserializeUnexpectedEnd) => {
                log_warn!("Deserialization buffer too small");

                Err(SerializationError::InvalidFormat)
            },
            Err(postcard::Error::DeserializeBadEnum) => {
                log_warn!("Deserialization bad enum");

                Err(SerializationError::InvalidFormat)
            },
            Err(_) => {
                log_warn!("Deserialization error");
                Err(SerializationError::InvalidFormat)
            },
        };

        match v {
            Ok(value) => {
                log_info!("Deserialized configuration");
                // See `ScheduleItem`'s impl: the whole slice is consumed.
                Ok((value, buffer.len()))
            }
            Err(e) => {
                log_warn!("Deserialization failed");
                Err(e)
            }
        }
    }
}

/// Convert persistent configuration to general Configuration
/// This eliminates manual field mapping and ensures all fields are converted
impl From<DualBoilerSingleGroupPersistentConfiguration> for Configuration {
    fn from(persistent: DualBoilerSingleGroupPersistentConfiguration) -> Self {
        let mut configuration = Configuration::default();

        // Machine-wide config
        configuration.machine_config = persistent.machine;

        // Boiler configurations
        configuration.insert_boiler_configuration(
            BrewBoiler.as_index(),
            persistent.brew_boiler
        );
        configuration.insert_boiler_configuration(
            SteamBoiler.as_index(),
            persistent.steam_boiler
        );

        // Group configuration
        configuration.insert_group_configuration(
            SingleGroup.as_index(),
            persistent.group
        );

        // Water tap configuration
        configuration.insert_water_tap_configuration(0, persistent.water_tap);

        // Tank configuration
        configuration.insert_tank_configuration(0, persistent.tank);

        // Steam wand configuration - only insert if feature is enabled (behavior, not structure)
        #[cfg(feature = "pwm-steam-valve")]
        {
            configuration.insert_steam_wand_configuration(0, persistent.steam_wand);
        }
        // Note: steam_wand field exists in persistent config regardless of feature,
        // but we only use it if the feature is enabled

        configuration
    }
}

/// Also implement the reference version for efficiency
impl From<&DualBoilerSingleGroupPersistentConfiguration> for Configuration {
    fn from(persistent: &DualBoilerSingleGroupPersistentConfiguration) -> Self {
        persistent.clone().into()
    }
}

impl Default for DualBoilerSingleGroupEphemeralConfiguration {
    fn default() -> Self {
        Self {
            group_brew_control_state: GroupBrewControlState {
                mode: GroupBrewControlMode::FixedDutyCycle,
                limit: GroupBrewLimitMode::Unlimited,
                values: GroupBrewControlTargetValues {
                    duty_cycle: DutyCycleType::FULL,
                    ..GroupBrewControlTargetValues::default()
                },
            },
            mode: MachineMode::default(),
            steam_wand_control_state: SteamWandControlState::default(),
        }
    }
}

impl Default for DualBoilerSingleGroupPersistentConfiguration {
    fn default() -> Self {
        // Create PID parameters with sensible defaults
        let brew_boiler_temperature_params = PidParameters {
            kp: PidTerm::new(12.0, PidLimits::default()),
            ki: PidTerm::new(0.0003, PidLimits::new_with_limits(0.0, 30.0).unwrap()),
            kd: PidTerm::new(0.0, PidLimits::new_with_limits(-10.0, 10.0).unwrap())
        };
        let brew_boiler_pressure_params = PidParameters {
            kp: PidTerm::new(3.0, PidLimits::default()),
            ki: PidTerm::new(0.01, PidLimits::new_with_limits(-10.0, 10.0).unwrap()),
            kd: PidTerm::new(30.0, PidLimits::new_with_limits(-10.0, 10.0).unwrap())
        };
        let steam_boiler_temperature_params = PidParameters {
            kp: PidTerm::new(12.0, PidLimits::default()),
            ki: PidTerm::new(0.0003, PidLimits::new_with_limits(0.0, 30.0).unwrap()),
            kd: PidTerm::new(0.0, PidLimits::new_with_limits(-10.0, 10.0).unwrap())
        };
        let steam_boiler_pressure_params = PidParameters {
            kp: PidTerm::new(3.0, PidLimits::default()),
            ki: PidTerm::new(0.01, PidLimits::new_with_limits(-10.0, 10.0).unwrap()),
            kd: PidTerm::new(30.0, PidLimits::new_with_limits(-10.0, 10.0).unwrap())
        };
        // The three pump loops, on the pump's own 0-255 scale.
        //
        // **These were 0-100-era numbers until now.** When the pump was given its own 0-255
        // duty cycle the single-boiler controller's defaults were rescaled by 2.55 and
        // carry a comment saying so; these were missed, so a GS3 starting from defaults ran
        // its pump at about 1/2.55 of the intended authority. The figures below are stated
        // directly in duty points, which is why no scale factor appears.
        //
        // `kd` is zero throughout. A derivative term needs a measurement that is fresh and
        // quiet, and neither is true here: the pressure sensor is stale for ~2.2 loop
        // iterations and the group flow meter has a resolution floor around 0.36 ml/s.
        //
        // # Where the pressure gains come from
        //
        // Measured, not guessed: a hand-tuned set from a working machine. The kp asymmetry
        // is the interesting part -- 1.5x stronger when *over* target -- and it is there
        // because the pump can add pressure faster than the puck can shed it. On a declining
        // ramp the loop sits above its target for 63-79% of its samples, so the downward
        // direction is the one short of authority and gets the larger gain.
        let pump_pressure_params = PidParameters {
            kp: PidTerm::new_asymmetric(20.4, 30.6, PidLimits::default()),
            ki: PidTerm::new(0.0102, PidLimits::new_with_limits(-26.0, 128.0).unwrap()),
            kd: PidTerm::new(0.0, PidLimits::new_with_limits(-26.0, 26.0).unwrap())
        };
        // # Where the flow gains come from
        //
        // Re-measured after the previous values oscillated. Shot
        // `tf6khdd10s6q9hwbceg7w9ty54` ran this loop at kp 25 and it diverged rather than
        // settled: peak output climbed 70 -> 83 -> 95 -> 125 over ten cycles while the
        // troughs reached zero duty, at a period of 0.85-0.95 s. The ceiling was not the
        // actuator -- with the estimate driven to zero the largest available error is the
        // setpoint itself, so p tops out at kp * setpoint and the loop runs out of error
        // rather than travel.
        //
        // The process gain comes from the open-loop duty staircase at the end of that same
        // shot: 30% to 45% duty moved flow from 3.0 to 4.5 ml/s, so 0.039 (ml/s) per duty
        // point. At kp 25 that is a loop gain of 0.98 -- unity before any phase lag is
        // counted, and the pump's own 0.3-0.5 s spin-up supplies plenty. 8.0 puts it at 0.31,
        // a gain margin of about three. The figure this comment used to carry was 0.0275;
        // the larger number is from a no-puck flush, the low-resistance extreme, and that is
        // the one stability has to hold against.
        //
        // **The old value was not wrong when it was written -- the plant changed underneath
        // it.** The derating argument here used to be that flow "is measured fresh every loop
        // iteration where pressure is stale for two". That describes publication cadence and
        // was blind to the meter's 900 ms boxcar, which carried ~450 ms of group delay and,
        // more to the point, has near-zero gain at its own window period: a ~1 Hz resonance
        // was invisible to the controller regulating against it. Moving the process variable
        // to [`crate::FlowEstimator`] removed that filter and exposed the resonance, and this
        // retune is what that costs.
        //
        // `Ti = kp/ki` stays at 2.0 s, so ki moves with kp. Deliberately, rather than by
        // inheritance: at the observed 0.9 s period the integral contributes
        // `arctan(1/(w*Ti))`, about 4 degrees of phase lag. Shortening it the way
        // Ziegler-Nichols would suggest costs roughly 12 degrees and buys nothing here,
        // because what destabilised this loop is proportional gain against pump lag, not
        // integral phase. The integral was never the problem: it stayed between 49 and 66
        // against a clamp of 204 and never saturated.
        //
        // **Symmetric, unlike pressure.** The pump is positive-displacement: cut the duty
        // and flow falls immediately, with nothing stored to bleed off. The asymmetry above
        // exists for a problem flow does not have.
        //
        // Measured with no puck, at 0.1-1.9 bar. A basket raises the leak term and should not
        // raise the process gain, so these should hold with coffee in it -- but that is an
        // expectation and has not been measured.
        let pump_flow_rate_params = PidParameters {
            kp: PidTerm::new(8.0, PidLimits::default()),
            ki: PidTerm::new(0.004, PidLimits::new_with_limits(-26.0, 204.0).unwrap()),
            kd: PidTerm::new(0.0, PidLimits::new_with_limits(-26.0, 26.0).unwrap())
        };
        // `Ti` at twice the group-flow loop's length, and a gain left where it was when that
        // loop's came down -- so this is now the larger of the two, where it used to be
        // roughly half. It has not been re-measured, and nothing has been seen to be wrong
        // with it; the shot that forced the group-flow retune never ran this mode.
        //
        // Its length is not because the process gain differs -- measured, the two are the
        // same to within the shot-to-shot spread -- but because of *where the measurement
        // sits*. The output loop closes around strictly more plant: the puck, the drop
        // transit and the scale's own filtering are all inside it and outside the group-flow
        // loop. Fluctuations in group flow produce essentially no correlated response in
        // scale-derived flow at any lag, which is a path with almost no high-frequency
        // transfer -- push it hard and the actuator moves, the measurement does not answer,
        // and the accumulated correction arrives all at once. The long `Ti` is the more
        // important half of this.
        let pump_output_flow_rate_params = PidParameters {
            kp: PidTerm::new(12.0, PidLimits::default()),
            ki: PidTerm::new(0.003, PidLimits::new_with_limits(-26.0, 204.0).unwrap()),
            kd: PidTerm::new(0.0, PidLimits::new_with_limits(-26.0, 26.0).unwrap())
        };

        Self {
            machine: MachineConfiguration {
                heating_element_interlock: false,
                max_shot_logs: 100,
                log_sample_decimation: 1,
                // On. This machine has a real tank sensor -- an FDC1004 on CIN4 -- and running
                // the pump dry is what happens without this. It reaches a machine only when the
                // stored blob is absent or fails CRC, though: a GS3 that has ever saved a
                // setting holds `false` here from when that was the default, and those bytes
                // decode cleanly. Such a machine turns it on once, from the menu or the web.
                prevent_start_on_empty_tank: true,
                // Left on: a routine whose puck is already wet is better finished than
                // abandoned. It governs routines only -- a service-boiler fill stops on an
                // empty tank whatever this says.
                allow_continue_on_empty_tank: true,
            },
            brew_boiler: BoilerConfiguration {
                temperature_pid_parameters: brew_boiler_temperature_params,
                pressure_pid_parameters: brew_boiler_pressure_params,
                control_state: BoilerControlState {
                    mode: BoilerControlMode::Temperature,
                    values: BoilerControlTargetValues {
                        target_temperature: 93.0,
                        target_pressure: 1.0,
                    },
                },
                max_temperature: Some(105.0),
                max_pressure: Some(15.0),
                temperature_sensor_kalman_parameters: None,
                pressure_sensor_kalman_parameters: None,
                fill_config: None, // Brew boiler typically doesn't auto-fill
                supply_tank_index: Some(0),
                // **Must stay `None`, and this is not the asymmetry it looks like.** No level
                // sensor is fitted to this boiler -- the GS3 builds exactly two FDC1004 channels,
                // CIN3 for the steam boiler and CIN4 for the tank -- so `get_water_level` is
                // `None` forever. `is_boiler_level_safe` treats a silent sensor as unsafe
                // whenever a minimum is configured, which is correct, and is exactly what makes
                // a value here fatal: brew heating would clamp to zero on every pass and the
                // machine would never reach temperature again. Pinned by a test.
                minimum_safe_level: None,
            },
            steam_boiler: BoilerConfiguration {
                temperature_pid_parameters: steam_boiler_temperature_params,
                pressure_pid_parameters: steam_boiler_pressure_params,
                control_state: BoilerControlState {
                    mode: BoilerControlMode::Temperature,
                    values: BoilerControlTargetValues {
                        target_temperature: 120.0,
                        target_pressure: 1.5,
                    },
                },
                max_temperature: Some(130.0),
                max_pressure: Some(2.0),
                temperature_sensor_kalman_parameters: None,
                pressure_sensor_kalman_parameters: None,
                fill_config: Some(FillConfiguration {
                    fill_threshold: Some(20),
                    pump_configuration: None,
                }),
                supply_tank_index: Some(0),
                // Dry-fire protection, and the one boiler that can have it: CIN3 reads this
                // level. Equal to `fill_threshold` above deliberately -- that is the only value
                // with no dead band. Set it higher and there is a window where the boiler
                // refuses to heat *and* refuses to fill, with nothing to close it; set it lower
                // and the element runs in the band the fill is already trying to correct.
                //
                // The sensor is binary, 0 or 100, so any value in 1..=100 behaves identically
                // today. The number is chosen for what it would mean if a proportional sensor
                // were ever fitted, and the relation to `fill_threshold` is what the test pins.
                minimum_safe_level: Some(20),
            },
            group: GroupConfiguration {
                flow_rate_pid_parameters: pump_flow_rate_params,
                output_flow_rate_pid_parameters: pump_output_flow_rate_params,
                pressure_pid_parameters: pump_pressure_params,
                brew_control_state: GroupBrewControlState::default(), // Not used - see default_group_brew_control_state
                max_brew_time_seconds: None,
                // `TARE`, where the `auto_tare_enabled` this replaces defaulted to `false`.
                // Not a change of mind: the machine has always tared at brew start regardless
                // of that flag, so taring *is* the behaviour a machine with nothing stored has
                // always had, and the flag was simply never consulted. A machine that does
                // have something stored inherits `NONE` instead -- see `BrewActions`.
                brew_actions: BrewActions::TARE,
                pump_configuration: None,
                pressure_sensor_kalman_parameters: None,
                flow_sensor_pulses_per_liter: None,
                supply_tank_index: Some(0),
            },
            water_tap: WaterTapConfiguration {
                pump_strategy: WaterDispersalPumpStrategy::AlwaysPump(DutyCycleType::FULL),
                temperature_target: None,
                max_dispense_time_seconds: None,
                flow_rate_limit: None,
                pump_configuration: None,
                supply_tank_index: Some(0),
            },
            tank: TankConfiguration {
                low_level_warning_threshold: None,
                water_level_sensor_kalman_parameters: None,
                // Below this the tank counts as empty. The sensor is binary -- the transformer
                // maps anything under 60 pF, underflow included, to 0 -- so the only readings
                // are 0 and 100 and any value in 1..=100 would behave the same. Without a
                // threshold at all `is_tank_empty` short-circuits to `false` without reading the
                // sensor, which was one of the two independent reasons this interlock had never
                // fired.
                empty_threshold: Some(20),
            },
            // Steam wand config - always present, defaults change based on feature
            steam_wand: {
                #[cfg(feature = "pwm-steam-valve")]
                {
                    SteamWandConfiguration {
                        temperature_target: None,
                        openness: Some(100),
                        purge_time_seconds: None,
                        max_steam_time_seconds: None,
                        auto_purge_enabled: false,
                        supply_tank_index: Some(0),
                    }
                }
                #[cfg(not(feature = "pwm-steam-valve"))]
                {
                    SteamWandConfiguration::default()
                }
            },
            // Default control states (what to reset to on restart)
            default_group_brew_control_state: GroupBrewControlState {
                mode: GroupBrewControlMode::FixedDutyCycle,
                limit: GroupBrewLimitMode::Unlimited,
                values: GroupBrewControlTargetValues {
                    duty_cycle: DutyCycleType::FULL,
                    ..GroupBrewControlTargetValues::default()
                },
            },
            // Steam wand default control state - always present, defaults change based on feature
            default_steam_wand_control_state: {
                #[cfg(feature = "pwm-steam-valve")]
                {
                    SteamWandControlState::default()
                }
                #[cfg(not(feature = "pwm-steam-valve"))]
                {
                    SteamWandControlState::default()
                }
            },
            // Machine-specific
            heating_element_contention_strategy: variegated_controller_types::HeatingElementContentionStrategy::default(),
            allow_simultaneous_operations: true,
            pump_tacho_pulses_per_liter: None,
        }
    }
}

impl Default for DualBoilerSingleGroupConfiguration {
    fn default() -> Self {
        let persistent = DualBoilerSingleGroupPersistentConfiguration::default();
        DualBoilerSingleGroupConfiguration {
            ephemeral: DualBoilerSingleGroupEphemeralConfiguration {
                mode: MachineMode::Off,
                // Initialize ephemeral control states from persistent defaults
                group_brew_control_state: persistent.default_group_brew_control_state,
                steam_wand_control_state: persistent.default_steam_wand_control_state,
            },
            persistent,
        }
    }
}

/// What this machine ships with, and what the interlocks make of it.
///
/// These run on the host, which is the point: the controller that reads these values is behind
/// the `hardware` feature and cannot be tested at all, so the defaults and the resolvers are
/// where the coverage has to live. See the module docs for why this file is ungated.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::command::interlocks::{is_boiler_level_safe, should_block_water_operation};
    use crate::command::ConfigurationAccess;

    const BREW: BoilerIndex = 0;
    const STEAM: BoilerIndex = 1;

    /// **The brew boiler must never gain a dry-fire minimum, and this is why.**
    ///
    /// No level sensor is fitted to it -- the GS3 builds exactly two `Fdc1004Sensor`s, for the
    /// steam boiler and the tank -- so `get_water_level` is `None` forever. And
    /// `is_boiler_level_safe` treats a silent sensor as unsafe whenever a minimum is configured,
    /// which is correct and is exactly what makes a minimum here fatal: it would clamp brew
    /// heating to zero on every pass and the machine would never brew hot again.
    ///
    /// One keystroke away, and nothing else in the tree would catch it.
    #[test]
    fn the_gs3_brew_boiler_has_no_level_sensor_and_must_not_gain_a_minimum() {
        let config = DualBoilerSingleGroupConfiguration::default();
        let brew = config.boiler_config(BREW).expect("the brew boiler resolves");

        assert!(
            brew.minimum_safe_level.is_none(),
            "the brew boiler has no level sensor, so a minimum here stops it heating forever"
        );
        assert!(
            is_boiler_level_safe(None, brew),
            "a boiler with no level sensor must still be allowed to heat"
        );
    }

    /// **A dry-fire minimum must never sit above the level that starts a fill.**
    ///
    /// Above it opens a window where the boiler refuses to heat *and* refuses to fill, with
    /// nothing to close it. Pinning the relation rather than the number, so choosing a different
    /// threshold later cannot reopen the window by accident.
    #[test]
    fn a_dry_fire_minimum_never_exceeds_the_fill_threshold() {
        let config = DualBoilerSingleGroupConfiguration::default();

        for index in [BREW, STEAM] {
            let boiler = config.boiler_config(index).expect("both boilers resolve");
            let fill_threshold = boiler.fill_config.as_ref().and_then(|fill| fill.fill_threshold);
            if let (Some(minimum), Some(fill)) = (boiler.minimum_safe_level, fill_threshold) {
                assert!(
                    minimum <= fill,
                    "boiler {index} stops heating at {minimum}% but only starts filling at \
                     {fill}%, which is a window nothing closes"
                );
            }
        }
    }

    /// **The stored threshold is what the interlock reads.**
    ///
    /// The regression test for the actual defect: the controller used to answer this from a copy
    /// cloned out of `Default` at construction, so a threshold written to flash never reached the
    /// guard. Nothing in the suite would have noticed, because the policy function it feeds was
    /// fully covered and entirely correct.
    #[test]
    fn the_stored_tank_threshold_is_what_the_interlock_reads() {
        let mut config = DualBoilerSingleGroupConfiguration::default();

        config.tank_config_mut(0).expect("the tank resolves").empty_threshold = Some(35);

        assert_eq!(
            config.tank_config(0).and_then(|tank| tank.empty_threshold),
            Some(35),
            "the resolver answered with something other than what was stored"
        );
        assert!(config.tank_config(1).is_none(), "this machine has one tank");
    }

    /// **The shipped defaults refuse a brew on an empty tank.**
    ///
    /// Both halves are needed and either alone disables the interlock: the policy flag, and a
    /// threshold for `is_tank_empty` to compare against. Until this change neither was set, so
    /// the guard could not fire for two independent reasons.
    ///
    /// This pins the *defaults*, which is all a test can reach. A machine with a stored blob
    /// keeps whatever it saved when the old defaults shipped, and turns the guard on by hand.
    #[test]
    fn the_shipped_defaults_block_a_brew_on_an_empty_tank() {
        let config = DualBoilerSingleGroupConfiguration::default();

        assert!(config.machine_config().prevent_start_on_empty_tank);
        assert_eq!(config.tank_config(0).and_then(|tank| tank.empty_threshold), Some(20));
        assert!(
            should_block_water_operation(config.machine_config(), true, false),
            "an empty tank must refuse a standalone operation"
        );
        assert!(
            !should_block_water_operation(config.machine_config(), false, false),
            "a tank with water in it must never block"
        );
    }

    /// **The steam boiler refuses to heat dry, and heats when full.**
    ///
    /// Both directions, because a guard that only ever refuses is indistinguishable from a
    /// machine that cannot heat. Tested against the sensor's only two readings: the transformer
    /// maps every measurement to 0 or 100, so these are not sampled values but the whole domain.
    #[test]
    fn the_gs3_steam_boiler_refuses_to_heat_dry_and_allows_it_full() {
        let config = DualBoilerSingleGroupConfiguration::default();
        let steam = config.boiler_config(STEAM).expect("the steam boiler resolves");

        assert!(
            !is_boiler_level_safe(Some(0), steam),
            "an empty steam boiler must not be heated"
        );
        assert!(is_boiler_level_safe(Some(100), steam), "a full steam boiler must heat");
        assert!(
            !is_boiler_level_safe(None, steam),
            "a silent sensor must read as unsafe once a minimum is configured"
        );
    }

    /// **The combination the fill path passes blocks, whatever the continue policy says.**
    ///
    /// `allow_continue_on_empty_tank` governs routines: a shot whose puck is already wet is
    /// better finished than abandoned. A fill is not a shot, and pumping from a tank that has
    /// just read empty is how the fill pump runs dry -- so `update_service_boiler_filling`
    /// passes a literal `false` rather than the stored flag.
    ///
    /// **What this does and does not cover.** The call site itself is inside the controller,
    /// which is behind the `hardware` feature and cannot be host-tested at all. What is pinned
    /// here is the policy that argument encodes: with no routine running, an empty tank refuses
    /// for both settings of the flag, so a fill can never inherit a routine's permission to
    /// continue. If someone later passes the stored flag here, this test will not catch it --
    /// the comment at the call site is the only guard against that, which is why it is a long
    /// one.
    #[test]
    fn a_fill_never_continues_on_an_empty_tank() {
        for allow_continue in [false, true] {
            let machine = MachineConfiguration {
                prevent_start_on_empty_tank: true,
                allow_continue_on_empty_tank: allow_continue,
                ..MachineConfiguration::default()
            };

            assert!(
                should_block_water_operation(&machine, true, false),
                "a fill is not a routine, so allow_continue={allow_continue} must not excuse it"
            );
        }
    }
}
