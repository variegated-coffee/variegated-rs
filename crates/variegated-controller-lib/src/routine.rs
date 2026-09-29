use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;
use alloc::collections::btree_map::BTreeMap;
use alloc::format;
use core::ops::{DerefMut, Range};
use variegated_log::{log_info, log_warn};
use variegated_controller_types::debug::{name, DebugEvent};
use embassy_sync::blocking_mutex::raw::RawMutex;
use embassy_sync::mutex::Mutex;
// Only `ROUTINES_CHANGED` names this, and that static is `hardware`-gated -- see the note
// on `notify_routines_changed`.
#[cfg(feature = "hardware")]
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer};
use embedded_storage_async::nor_flash::MultiwriteNorFlash;
use sequential_storage::cache::Cache;
use sequential_storage::map::{MapConfig, MapStorage};
use crate::flash::BorrowedFlash;
use variegated_controller_types::{BoilerControlMode, BoilerControlTargetValuesUpdate, BoilerIndex, BrewControlTarget, ControlCurve, ECType, ExtractedSolidsType, ExtractionRateType, GroupBrewControlMode, GroupBrewControlTargetValuesUpdate, GroupBrewLimitMode, GroupIndex, MachineCommand, RoutineIndex, Status, TransitionOrigin, UserActionIndex, DutyCycleType, ValveOpenType, OutputVolumeType};

// Re-export types that are commonly used by consumers of this module
pub use variegated_controller_types::{
    Routine, RoutineParameter, ParameterUnit, RoutineType, RoutineStep,
    RoutineCommand, RoutineExit, RoutineExitCondition, StateCondition,
    ParameterValue, RoutineStepExitType, RoutineParameters, DerivedFormula,
    DerivedParameter, RoutinePrerequisite, SensorCapability, ROUTINE_FORMAT_VERSION,
};

pub fn create_water_dispersal_routine(group: GroupIndex) -> Routine {
    let parameters = vec![
        RoutineParameter {
            index: 0,
            name: "Tgt Flow Rate".try_into().unwrap(),
            default: 2.0,
            unit: Some(ParameterUnit::MillilitersPerSecond),
            linked_attribute: None,
        },
        RoutineParameter {
            index: 1,
            name: "Water amt".try_into().unwrap(),
            default: 30.0,
            // Grams of water, not of coffee -- deliberately not linked to `DoseWeight`.
            unit: Some(ParameterUnit::Grams),
            linked_attribute: None,
        },
    ];

    Routine {
        version: ROUTINE_FORMAT_VERSION,
        routine_type: RoutineType::UserDefined,
        name: "Water dispersal".try_into().unwrap(),
        parameters,
        derived_parameters: vec![], // No derived parameters for this routine
        steps: vec![
            // Step 0: Tare group scale
            RoutineStep {
                entry_command: vec![RoutineCommand::TareGroupScale(group)],
                exits: vec![RoutineExit::new(
                    RoutineExitCondition::StateConditionMet(StateCondition::OutputWeightBelow(group, ParameterValue::Static(0.1))),
                    RoutineStepExitType::NextStep
                )],
                description: Some("Taring".try_into().unwrap()),
            },
            // Step 1: Set target to flow rate
            RoutineStep {
                // A soft start: nothing is commanding the pump this early, so the origin
                // falls through to the measured duty cycle, which is zero. Getting that
                // fallback wrong turned this into an instant step to 50% -- see
                // `resolve_transition_origin`.
                entry_command: vec![RoutineCommand::SetGroupFixedDutyCycleWithTransition(group, ParameterValue::Static(50.0), ParameterValue::Static(5.0), TransitionOrigin::CurrentTarget)],
//                entry_command: vec![RoutineCommand::SetGroupOutputFlowRateWithTransition(group, ParameterValue::Parameter(0), ParameterValue::Static(8.0))],
                exits: vec![RoutineExit::new(
                    RoutineExitCondition::Always,
                    RoutineStepExitType::NextStep,
                )],
                description: Some("Setting target flow rate".try_into().unwrap()),
            },
            // Step 2: Start brewing, wait for the group to reach output weight above the specified amount
            RoutineStep {
                entry_command: vec![RoutineCommand::StartBrewing(group)],
                exits: vec![RoutineExit::new(
                    RoutineExitCondition::StateConditionMet(StateCondition::OutputWeightAbove(group, ParameterValue::Parameter(1))),
                    RoutineStepExitType::NextStep
                )],
                description: Some("Dispensing water".try_into().unwrap()),
            },
            // Step 3: Stop brewing, then finish the routine
            RoutineStep {
                entry_command: vec![RoutineCommand::StopBrewing(group)],
                exits: vec![RoutineExit::new(
                    RoutineExitCondition::Always,
                    RoutineStepExitType::Finished
                )],
                description: Some("Stopping water flow".try_into().unwrap()),
            },
        ],
        finally: vec![],
        // Every step here is gated on the group's output weight, so without a scale this
        // routine cannot advance past taring -- `OutputWeightBelow` on an absent sensor is
        // never met. Declaring the need is what turns that hang into a refusal.
        prerequisites: vec![RoutinePrerequisite { capability: SensorCapability::Weight }],
        shot_annotations: vec![],
    }
}

/// What a [`ParameterValue`] is worth, given a routine's resolved parameters.
///
/// **This is the only correct implementation, and it is now the only one.** Three others
/// existed, one per display renderer, and none of them had the routine's formulas to work
/// from -- so each guessed at `DerivedParameter`, and they guessed differently.
///
/// `parameters` is the *base* parameter map: the routine's defaults, overridden by whatever
/// was passed at run time. It is what `Status.routine_execution.resolved_parameters`
/// carries. `derived` is the routine's `derived_parameters`, which is where the formulas
/// live and which the status does not carry.
///
/// The two index spaces are separate -- `DerivedParameter`'s own documentation says so --
/// which is why a derived index cannot simply be looked up in `parameters`. Doing that
/// returns zero when the index is absent and, when the two spaces happen to collide, an
/// unrelated parameter's value. A renderer did exactly that.
pub fn resolve_parameter_value(
    pv: &ParameterValue,
    parameters: &RoutineParameters,
    derived: &[DerivedParameter],
) -> f32 {
    match pv {
        ParameterValue::Static(v) => *v,
        ParameterValue::Parameter(idx) => parameters.get(idx).copied().unwrap_or(0.0),
        ParameterValue::DerivedParameter(idx) => resolve_derived_parameter(*idx, parameters, derived),
    }
}

/// Evaluate one derived parameter's formula.
///
/// `0.0` for an index with no formula, which is the same answer the execution context has
/// always given: a routine referring to a derived parameter it does not define is a
/// malformed routine, and there is nothing better to return from a pure function.
pub fn resolve_derived_parameter(
    idx: u8,
    parameters: &RoutineParameters,
    derived: &[DerivedParameter],
) -> f32 {
    let Some(derived) = derived.iter().find(|p| p.index == idx) else {
        return 0.0;
    };

    let base = |p: &u8| parameters.get(p).copied().unwrap_or(0.0);

    match &derived.formula {
        DerivedFormula::Linear { base_param, multiplier, offset } => {
            base(base_param) * multiplier + offset
        }
        DerivedFormula::Sum { params } => params.iter().map(&base).sum(),
        DerivedFormula::Difference { param_a, param_b } => base(param_a) - base(param_b),
        DerivedFormula::Product { params } => params.iter().map(&base).product(),
    }
}

// `routine_index`, `saved_state` and `saved_configuration` are read by the two machine
// controllers -- `handle_routine_start` restores `saved_configuration` when a routine ends,
// and the status publisher reports `routine_index` -- and those live behind the `hardware`
// feature. A host test build turns `hardware` off, compiles this struct anyway because the
// routine engine is exactly what those tests exercise, and then nothing reads the three.
// Hence the conditional allow: unconditional, it would hide a real regression on target.
#[cfg_attr(not(feature = "hardware"), allow(dead_code))]
pub struct RoutineExecutionContext<StateT, ConfigurationT> {
    pub(crate) routine_index: RoutineIndex,
    /// The CRC-32C of `routine` as the repository reported it at start, reported in every
    /// status so a remote reader can tell which body of `routine_index` is running.
    pub(crate) routine_crc: u32,
    pub(crate) routine: Routine,
    pub(crate) currently_executing: bool,
    pub(crate) finished_executing: bool,
    pub(crate) current_step: Option<usize>,
    pub(crate) execution_start_time: Option<Instant>,
    pub(crate) step_start_time: Option<Instant>,
    pub(crate) parameters: RoutineParameters, // resolved parameters

    pub(crate) saved_state: StateT,
    pub(crate) saved_configuration: ConfigurationT,
}

impl<StateT, ConfigurationT> RoutineExecutionContext<StateT, ConfigurationT> {
    pub fn new(routine_index: RoutineIndex, routine_crc: u32, routine: Routine, saved_state: StateT, saved_configuration: ConfigurationT, runtime_params: Option<RoutineParameters>) -> Self {
        // Merge runtime_params with defaults from routine.parameters
        let mut parameters = RoutineParameters::new();
        for param in &routine.parameters {
            let _ = parameters.insert(param.index, param.default);
        }
        if let Some(runtime) = runtime_params {
            for (idx, value) in runtime {
                let _ = parameters.insert(idx, value);
            }
        }
        
        Self {
            routine_index,
            routine_crc,
            routine,
            currently_executing: false,
            finished_executing: false,
            current_step: None,
            execution_start_time: None,
            step_start_time: None,
            parameters,
            saved_state,
            saved_configuration,
        }
    }

    fn resolve_value(&self, pv: &ParameterValue) -> f32 {
        resolve_parameter_value(pv, &self.parameters, &self.routine.derived_parameters)
    }

    /// Where a transition's ramp starts, or `None` when that cannot be answered.
    ///
    /// `measured` is the quantity's current reading and `modes` are the control modes under
    /// which [`TransitionOrigin::CurrentTarget`] refers to *this* quantity -- a pressure
    /// transition may only read the published target while the group is actually being
    /// commanded in pressure, since the number carries whatever unit the active mode uses.
    ///
    /// **`None` rather than `0.0`.** Every one of these used to end in `.unwrap_or(0.0)`, so
    /// a sensor reading `None` produced a ramp starting from zero bar -- a command the
    /// routine never asked for and the widest possible excursion from wherever the machine
    /// actually was. The caller starts at the destination instead, which is what the
    /// `transition_time <= 0.0` branch already does.
    fn resolve_transition_origin(
        &self,
        origin: &TransitionOrigin,
        measured: Option<f32>,
        target: Option<&BrewControlTarget>,
        modes: &[GroupBrewControlMode],
    ) -> Option<f32> {
        match origin {
            TransitionOrigin::Value(pv) => Some(self.resolve_value(pv)),
            TransitionOrigin::CurrentValue => measured,
            // **Falls through to the measurement when this quantity has no target.**
            //
            // A target in another quantity is not this quantity's target: 50 means duty
            // cycle, not 50 bar. But "no pressure setpoint" does not mean "nowhere" -- the
            // group is at *some* pressure, and that measurement is the only honest answer to
            // "where am I, in pressure". Ramping from it is what a transition out of duty
            // control into pressure control obviously means.
            //
            // This does not reopen the bug the type exists to close. That one is a
            // measurement lagging a setpoint *in the same quantity*, and there this still
            // prefers the setpoint. The fallback fires only where no such setpoint exists,
            // and there is nothing for the measurement to lag behind.
            //
            // It is also what makes the first transition of a routine a ramp rather than a
            // step: nothing is commanded before `StartBrewing`, so without this a soft start
            // would resolve to its own destination and jump straight there.
            //
            // The routine editor warns when a routine can reach this, since a step whose
            // behaviour depends on the mode it was entered in is worth seeing before it runs.
            TransitionOrigin::CurrentTarget => target
                .filter(|t| modes.contains(&t.mode))
                .map(|t| t.value)
                .or(measured),
        }
    }

    fn create_linear_transition_curve(
        &self, 
        current_value: f32, 
        target_value: f32, 
        transition_time: f32
    ) -> ControlCurve {
        // Linear transition: value(t) = current + (target - current) * (t / transition_time)
        // Rearranged to curve form: value(t) = 0*t² + b*t + c
        // At t=0: value(0) = c = current_value
        // At t=transition_time: value(transition_time) = b*transition_time + c = target_value
        // Therefore: b = (target_value - current_value) / transition_time
        
        let b = (target_value - current_value) / transition_time;
        let c = current_value;
        
        // Limits should constrain the curve to the exact range between start and end
        // This prevents overshooting and ensures safety
        let min_val = current_value.min(target_value);
        let max_val = current_value.max(target_value);
        
        ControlCurve {
            a: 0.0,  // No quadratic term for linear transition
            b,       // Linear coefficient for smooth transition
            c,       // Starting value (current value)
            min: min_val, // Lower bound of transition range
            max: max_val, // Upper bound of transition range
        }
    }
    
    fn resolve_duration(&self, pv: &ParameterValue) -> Duration {
        let seconds = self.resolve_value(pv);
        Duration::from_millis((seconds * 1000.0) as u64)
    }
    
    /// `pub(crate)` only so the tests at the foot of this file can drive it. Nothing outside
    /// this module calls it; the controllers go through `step`.
    pub(crate) fn resolve_command(&self, cmd: &RoutineCommand, status: &Status) -> MachineCommand {
        match cmd {
            RoutineCommand::StartBrewing(idx) => MachineCommand::StartBrewing(*idx),
            RoutineCommand::StopBrewing(idx) => MachineCommand::StopBrewing(*idx),
            RoutineCommand::TareGroupScale(idx) => MachineCommand::TareGroupScale(*idx),
            RoutineCommand::StartPumpingToWaterTap(idx) => MachineCommand::StartPumpingToWaterTap(*idx),
            RoutineCommand::StopPumpingToWaterTap(idx) => MachineCommand::StopPumpingToWaterTap(*idx),
            RoutineCommand::StartSteaming(idx) => MachineCommand::StartSteaming(*idx),
            RoutineCommand::StopSteaming(idx) => MachineCommand::StopSteaming(*idx),

            RoutineCommand::SetSteamValveOpenness(idx, pv) => {
                MachineCommand::SetSteamValveOpenness(*idx, self.resolve_value(pv) as ValveOpenType)
            }
            RoutineCommand::SetBoilerTemperature(idx, pv) => {
                MachineCommand::SetBoilerControlTarget(*idx,
                    BoilerControlMode::Temperature,
                    Some(BoilerControlTargetValuesUpdate {
                        temperature: Some(self.resolve_value(pv)),
                        pressure: None
                    }))
            }
            RoutineCommand::SetBoilerPressure(idx, pv) => {
                MachineCommand::SetBoilerControlTarget(*idx,
                    BoilerControlMode::Pressure,
                    Some(BoilerControlTargetValuesUpdate {
                        temperature: None,
                        pressure: Some(self.resolve_value(pv))
                    }))
            }
            RoutineCommand::SetGroupFlowRate(idx, pv) => {
                MachineCommand::SetGroupBrewControlTarget(*idx,
                    GroupBrewControlMode::GroupFlowRate,
                    Some(GroupBrewControlTargetValuesUpdate {
                        flow_rate: Some(self.resolve_value(pv)),
                        ..Default::default()
                    }))
            }
            RoutineCommand::SetGroupPressure(idx, pv) => {
                MachineCommand::SetGroupBrewControlTarget(*idx,
                    GroupBrewControlMode::Pressure,
                    Some(GroupBrewControlTargetValuesUpdate {
                        pressure: Some(self.resolve_value(pv)),
                        ..Default::default()
                    }))
            }
            RoutineCommand::SetGroupOutputFlowRate(idx, pv) => {
                MachineCommand::SetGroupBrewControlTarget(*idx,
                    GroupBrewControlMode::OutputFlowRate,
                    Some(GroupBrewControlTargetValuesUpdate {
                        output_flow_rate: Some(self.resolve_value(pv)),
                        ..Default::default()
                    }))
            }
            RoutineCommand::SetGroupFixedDutyCycle(idx, pv) => {
                MachineCommand::SetGroupBrewControlTarget(*idx,
                    GroupBrewControlMode::FixedDutyCycle,
                    Some(GroupBrewControlTargetValuesUpdate {
                        // Routines are authored in percent, so this stays a `DutyCycle`.
                        // `from_f32` clamps where the bare `as u8` it replaced did not: a
                        // routine parameter resolving above 100 used to arrive as-is.
                        duty_cycle: Some(DutyCycleType::from_f32(self.resolve_value(pv))),
                        ..Default::default()
                    }))
            }
            RoutineCommand::SetGroupFullOn(idx) => {
                MachineCommand::SetGroupBrewControlTarget(*idx, GroupBrewControlMode::FullOn, None)
            }
            RoutineCommand::SetGroupOff(idx) => {
                MachineCommand::SetGroupBrewControlTarget(*idx, GroupBrewControlMode::Off, None)
            }
            RoutineCommand::SetBoilerOff(idx) => {
                MachineCommand::SetBoilerControlTarget(*idx, BoilerControlMode::Off, None)
            }
            
            // Transition-enabled commands
            RoutineCommand::SetGroupFlowRateWithTransition(idx, target_pv, transition_pv, origin) => {
                let target_value = self.resolve_value(target_pv);
                let transition_time = self.resolve_value(transition_pv);
                
                if transition_time <= 0.0 {
                    // No transition - use direct command
                    MachineCommand::SetGroupBrewControlTarget(*idx,
                        GroupBrewControlMode::GroupFlowRate,
                        Some(GroupBrewControlTargetValuesUpdate {
                            flow_rate: Some(target_value),
                            ..Default::default()
                        }))
                } else {
                    let group = status.get_group_status(*idx);
                    let origin = self.resolve_transition_origin(
                        origin,
                        group.and_then(|gs| gs.input_flow_rate),
                        group.and_then(|gs| gs.brew_control_target.as_ref()),
                        &[
                            GroupBrewControlMode::GroupFlowRate,
                            GroupBrewControlMode::GroupFlowRateCurve,
                        ],
                    );
                    // Unknowable origin: go straight there rather than ramping from a made-up
                    // number. See `resolve_transition_origin`.
                    let curve = self.create_linear_transition_curve(
                        origin.unwrap_or(target_value), target_value, transition_time
                    );
                    MachineCommand::SetGroupBrewControlTarget(*idx,
                        GroupBrewControlMode::GroupFlowRateCurve,
                        Some(GroupBrewControlTargetValuesUpdate {
                            flow_rate_curve: Some(curve),
                            ..Default::default()
                        }))
                }
            }
            
            RoutineCommand::SetGroupPressureWithTransition(idx, target_pv, transition_pv, origin) => {
                let target_value = self.resolve_value(target_pv);
                let transition_time = self.resolve_value(transition_pv);
                
                if transition_time <= 0.0 {
                    MachineCommand::SetGroupBrewControlTarget(*idx,
                        GroupBrewControlMode::Pressure,
                        Some(GroupBrewControlTargetValuesUpdate {
                            pressure: Some(target_value),
                            ..Default::default()
                        }))
                } else {
                    let group = status.get_group_status(*idx);
                    let origin = self.resolve_transition_origin(
                        origin,
                        group.and_then(|gs| gs.pressure),
                        group.and_then(|gs| gs.brew_control_target.as_ref()),
                        &[
                            GroupBrewControlMode::Pressure,
                            GroupBrewControlMode::PressureCurve,
                        ],
                    );
                    let curve = self.create_linear_transition_curve(
                        origin.unwrap_or(target_value), target_value, transition_time
                    );
                    MachineCommand::SetGroupBrewControlTarget(*idx,
                        GroupBrewControlMode::PressureCurve,
                        Some(GroupBrewControlTargetValuesUpdate {
                            pressure_curve: Some(curve),
                            ..Default::default()
                        }))
                }
            }
            
            RoutineCommand::SetGroupOutputFlowRateWithTransition(idx, target_pv, transition_pv, origin) => {
                let target_value = self.resolve_value(target_pv);
                let transition_time = self.resolve_value(transition_pv);
                
                if transition_time <= 0.0 {
                    MachineCommand::SetGroupBrewControlTarget(*idx,
                        GroupBrewControlMode::OutputFlowRate,
                        Some(GroupBrewControlTargetValuesUpdate {
                            output_flow_rate: Some(target_value),
                            ..Default::default()
                        }))
                } else {
                    let group = status.get_group_status(*idx);
                    let origin = self.resolve_transition_origin(
                        origin,
                        group.and_then(|gs| gs.output_flow_rate),
                        group.and_then(|gs| gs.brew_control_target.as_ref()),
                        &[
                            GroupBrewControlMode::OutputFlowRate,
                            GroupBrewControlMode::OutputFlowRateCurve,
                        ],
                    );
                    let curve = self.create_linear_transition_curve(
                        origin.unwrap_or(target_value), target_value, transition_time
                    );
                    MachineCommand::SetGroupBrewControlTarget(*idx,
                        GroupBrewControlMode::OutputFlowRateCurve,
                        Some(GroupBrewControlTargetValuesUpdate {
                            output_flow_rate_curve: Some(curve),
                            ..Default::default()
                        }))
                }
            }
            
            RoutineCommand::SetGroupFixedDutyCycleWithTransition(idx, target_pv, transition_pv, origin) => {
                let target_value = self.resolve_value(target_pv);
                let transition_time = self.resolve_value(transition_pv);
                
                if transition_time <= 0.0 {
                    // No transition - use direct command
                    MachineCommand::SetGroupBrewControlTarget(*idx,
                        GroupBrewControlMode::FixedDutyCycle,
                        Some(GroupBrewControlTargetValuesUpdate {
                            duty_cycle: Some(DutyCycleType::from_f32(target_value)),
                            ..Default::default()
                        }))
                } else {
                    let group = status.get_group_status(*idx);
                    // Duty cycle is the one quantity whose "current value" is already a
                    // command rather than a measurement -- it is what the pump was last told,
                    // so `CurrentValue` here was never the bug the other three had. It stays
                    // distinct from `CurrentTarget` all the same: under a duty *curve* the
                    // target is where the ramp is now, while the reading has been through
                    // `apply_pump_configuration_limits` and may be clamped away from it.
                    let origin = self.resolve_transition_origin(
                        origin,
                        // As a percentage, because the curve this feeds is authored in
                        // percent -- `pump_output` itself is on the pump's 0-255 scale.
                        group.map(|gs| gs.pump_output.duty_cycle().value() as f32),
                        group.and_then(|gs| gs.brew_control_target.as_ref()),
                        &[
                            GroupBrewControlMode::FixedDutyCycle,
                            GroupBrewControlMode::FixedDutyCycleCurve,
                        ],
                    );
                    let curve = self.create_linear_transition_curve(
                        origin.unwrap_or(target_value), target_value, transition_time
                    );
                    MachineCommand::SetGroupBrewControlTarget(*idx,
                        GroupBrewControlMode::FixedDutyCycleCurve,
                        Some(GroupBrewControlTargetValuesUpdate {
                            duty_cycle_curve: Some(curve),
                            ..Default::default()
                        }))
                }
            }

            // Limits. All four land on one machine command; `Unlimited` is the clear.
            RoutineCommand::SetGroupPressureLimit(idx, pv) => {
                MachineCommand::SetGroupBrewLimit(*idx,
                    GroupBrewLimitMode::MaxPressure,
                    Some(GroupBrewControlTargetValuesUpdate {
                        max_pressure: Some(self.resolve_value(pv)),
                        ..Default::default()
                    }))
            }
            RoutineCommand::SetGroupFlowRateLimit(idx, pv) => {
                MachineCommand::SetGroupBrewLimit(*idx,
                    GroupBrewLimitMode::MaxGroupFlowRate,
                    Some(GroupBrewControlTargetValuesUpdate {
                        max_group_flow_rate: Some(self.resolve_value(pv)),
                        ..Default::default()
                    }))
            }
            RoutineCommand::SetGroupOutputFlowRateLimit(idx, pv) => {
                MachineCommand::SetGroupBrewLimit(*idx,
                    GroupBrewLimitMode::MaxOutputFlowRate,
                    Some(GroupBrewControlTargetValuesUpdate {
                        max_output_flow_rate: Some(self.resolve_value(pv)),
                        ..Default::default()
                    }))
            }
            RoutineCommand::ClearGroupLimit(idx) => {
                // No values: disarming says nothing about what the caps were, and a routine
                // that re-arms later restates its own.
                MachineCommand::SetGroupBrewLimit(*idx, GroupBrewLimitMode::Unlimited, None)
            }

            // Bumpless transfer commands
            RoutineCommand::InferGroupPressureIntegral(idx, pv) => {
                MachineCommand::InferGroupPressureIntegral(*idx, self.resolve_value(pv))
            }
            RoutineCommand::InferGroupFlowRateIntegral(idx, pv) => {
                MachineCommand::InferGroupFlowRateIntegral(*idx, self.resolve_value(pv))
            }
            RoutineCommand::InferGroupOutputFlowRateIntegral(idx, pv) => {
                MachineCommand::InferGroupOutputFlowRateIntegral(*idx, self.resolve_value(pv))
            }
        }
    }

    /// Get resolved finally commands to execute when routine exits
    pub fn finally(&self, status: &Status) -> Vec<MachineCommand> {
        self.routine.finally
            .iter()
            .map(|cmd| self.resolve_command(cmd, status))
            .collect()
    }

    pub fn step(&mut self, status: &Status, user_action: Option<UserActionIndex>) -> Vec<MachineCommand> {
        if self.finished_executing {
            return vec![]; // Routine has finished executing
        }

        if self.current_step.is_none() {
            self.currently_executing = true;
            self.execution_start_time = Some(Instant::now());
            return self.transition_to(0, status);
        }

        // Check exit conditions
        let exits = self.routine.steps[self.current_step.unwrap()].exits.clone();
        for exit in &exits {
            match exit.condition {
                RoutineExitCondition::Always => {
                    return self.handle_exit(exit, status);
                }
                RoutineExitCondition::Never => continue,
                RoutineExitCondition::After(pv) => {
                    let duration = self.resolve_duration(&pv);
                    if self.step_start_time.expect("Step start time is None - Shouldn't happen").elapsed() >= duration {
                        return self.handle_exit(exit, status);
                    }
                }
                RoutineExitCondition::AfterDurationRelativeToStart(pv) => {
                    let duration = self.resolve_duration(&pv);
                    if self.execution_start_time.expect("Execution start time is None - Shouldn't happen").elapsed() >= duration {
                        return self.handle_exit(exit, status);
                    }
                }
                RoutineExitCondition::StateConditionMet(condition) => {
                    if self.state_condition_met(condition, status) {
                        log_info!("State condition met: {:?}", condition);
                        return self.handle_exit(exit, status);
                    }
                }
                RoutineExitCondition::UserAction(action_index) => {
                    if let Some(user_action_index) = user_action {
                        if user_action_index == action_index {
                            log_info!("User action condition met: {:?}", action_index);
                            return self.handle_exit(exit, status);
                        }
                    }
                }
            }

        }

        vec![]
    }

    fn handle_exit(&mut self, exit: &RoutineExit, status: &Status) -> Vec<MachineCommand> {
        match exit.then {
            RoutineStepExitType::NextStep => {
                self.transition_to(self.current_step.unwrap() + 1, status)
            }
            RoutineStepExitType::JumpToStep(step) => {
                // `JumpToStep` is a wire type and carries u32; step indices are
                // `Vec` offsets internally.
                self.transition_to(step as usize, status)
            }
            RoutineStepExitType::Finished => {
                self.currently_executing = false;
                self.finished_executing = true;
                self.current_step = None;
                self.execution_start_time = None;
                self.step_start_time = None;

                vec![]
            }
        }
    }

    pub fn transition_to(&mut self, step: usize, status: &Status) -> Vec<MachineCommand> {
        log_info!("Transitioning to step {}", step);
        self.current_step = Some(step);
        self.step_start_time = Some(Instant::now());
        self.routine.steps[step].entry_command.iter()
            .map(|cmd| self.resolve_command(cmd, status))
            .collect()
    }

    fn state_condition_met(&self, state_condition: StateCondition, status: &Status) -> bool {
        match state_condition {
            StateCondition::Brewing(idx) => status.get_group_status(idx).map_or(false, |s| s.is_brewing),
            StateCondition::NotBrewing(idx) => status.get_group_status(idx).map_or(false, |s| !s.is_brewing),
            StateCondition::BoilerTemperatureAbove(idx, pv) => {
                let threshold = self.resolve_value(&pv);
                status.get_boiler_status(idx).map_or(false, |s| s.temperature.unwrap_or(0.0) > threshold)
            }
            StateCondition::BoilerTemperatureBelow(idx, pv) => {
                let threshold = self.resolve_value(&pv);
                status.get_boiler_status(idx).map_or(false, |s| s.temperature.unwrap_or(0.0) < threshold)
            }
            StateCondition::BoilerPressureAbove(idx, pv) => {
                let threshold = self.resolve_value(&pv);
                status.get_boiler_status(idx).map_or(false, |s| s.pressure.unwrap_or(0.0) > threshold)
            }
            StateCondition::BoilerPressureBelow(idx, pv) => {
                let threshold = self.resolve_value(&pv);
                status.get_boiler_status(idx).map_or(false, |s| s.pressure.unwrap_or(0.0) < threshold)
            }
            StateCondition::GroupInputFlowRateAbove(idx, pv) => {
                let threshold = self.resolve_value(&pv);
                status.get_group_status(idx).map_or(false, |s| s.input_flow_rate.unwrap_or(0.0) > threshold)
            }
            StateCondition::GroupInputFlowRateBelow(idx, pv) => {
                let threshold = self.resolve_value(&pv);
                status.get_group_status(idx).map_or(false, |s| s.input_flow_rate.unwrap_or(0.0) < threshold)
            }
            StateCondition::GroupPressureAbove(idx, pv) => {
                let threshold = self.resolve_value(&pv);
                status.get_group_status(idx).map_or(false, |s| s.pressure.unwrap_or(0.0) > threshold)
            }
            StateCondition::GroupPressureBelow(idx, pv) => {
                let threshold = self.resolve_value(&pv);
                status.get_group_status(idx).map_or(false, |s| s.pressure.unwrap_or(0.0) < threshold)
            }
            StateCondition::WaterTapFlowRateAbove(_idx, _pv) => {
                // WaterTapStatus doesn't currently track flow rate
                false
            }
            StateCondition::WaterTapFlowRateBelow(_idx, _pv) => {
                // WaterTapStatus doesn't currently track flow rate
                false
            }
            StateCondition::OutputWeightAbove(idx, pv) => {
                let threshold = self.resolve_value(&pv);
                status.get_group_status(idx).map_or(false, |s| s.output_weight.unwrap_or(0.0) > threshold)
            }
            StateCondition::OutputWeightBelow(idx, pv) => {
                let threshold = self.resolve_value(&pv);
                status.get_group_status(idx).map_or(false, |s| s.output_weight.unwrap_or(0.0) < threshold)
            }
            StateCondition::InputVolumeAboveRelativeToStart(idx, pv) => {
                let threshold = self.resolve_value(&pv);
                status.get_group_status(idx).map_or(false, |s| {
                    s.current_brew.as_ref()
                        .and_then(|b| b.brew_input_volume)
                        .map_or(false, |volume| volume > threshold as OutputVolumeType)
                })
            }

            // The extraction conditions.
            //
            // Note what these deliberately do *not* do: `unwrap_or(0.0)`, which the boiler,
            // pressure and weight arms above all use. An absent sensor is not a reading of
            // zero, and treating it as one makes every `...Below` condition on a machine
            // without the sensor fire instantly. `map_or(false, ...)` all the way down means
            // a missing measurement leaves the condition unmet in either direction, which is
            // the same thing a prerequisite would have refused the routine for.
            StateCondition::GroupOutputConductivityAbove(idx, pv) => {
                let threshold = self.resolve_value(&pv);
                status.get_group_status(idx).map_or(false, |s| {
                    s.output_electrical_conductivity.map_or(false, |ec| ec > threshold as ECType)
                })
            }
            StateCondition::GroupOutputConductivityBelow(idx, pv) => {
                let threshold = self.resolve_value(&pv);
                status.get_group_status(idx).map_or(false, |s| {
                    s.output_electrical_conductivity.map_or(false, |ec| ec < threshold as ECType)
                })
            }
            StateCondition::GroupExtractionRateAbove(idx, pv) => {
                let threshold = self.resolve_value(&pv);
                status.get_group_status(idx).map_or(false, |s| {
                    s.extraction_rate.map_or(false, |rate| rate > threshold as ExtractionRateType)
                })
            }
            StateCondition::GroupExtractionRateBelow(idx, pv) => {
                let threshold = self.resolve_value(&pv);
                status.get_group_status(idx).map_or(false, |s| {
                    s.extraction_rate.map_or(false, |rate| rate < threshold as ExtractionRateType)
                })
            }
            // `extracted_solids` lives on `BrewStatus`, so outside a brew there is nothing to
            // compare and the condition is unmet -- which is what stops a solids-terminated
            // step from ending the instant it is entered, before brewing has started.
            StateCondition::ExtractedSolidsAbove(idx, pv) => {
                let threshold = self.resolve_value(&pv);
                status.get_group_status(idx).map_or(false, |s| {
                    s.current_brew.as_ref()
                        .and_then(|b| b.extracted_solids)
                        .map_or(false, |solids| solids > threshold as ExtractedSolidsType)
                })
            }
            StateCondition::ExtractedSolidsBelow(idx, pv) => {
                let threshold = self.resolve_value(&pv);
                status.get_group_status(idx).map_or(false, |s| {
                    s.current_brew.as_ref()
                        .and_then(|b| b.extracted_solids)
                        .map_or(false, |solids| solids < threshold as ExtractedSolidsType)
                })
            }
            // `reached`, not `==`: the phases are transient and a step comparing for equality
            // would wait forever for one the machine passed through between evaluations.
            //
            // No shot, no phase. `shot_state` lives on `current_brew` and is `None` before
            // the tracker has classified anything, both of which correctly leave this unmet
            // rather than guessing at `HeadspaceFill`.
            StateCondition::ShotStateReached(idx, phase) => {
                status.get_group_status(idx).map_or(false, |s| {
                    s.current_brew.as_ref()
                        .and_then(|b| b.shot_state)
                        .map_or(false, |state| state.reached(phase))
                })
            }
        }
    }
}


/// Raised whenever the routine list changes -- a routine added, updated or removed, by any
/// path.
///
/// `esp_transceiver_main` waits on this and pushes a fresh `RoutineSummaryList` to the
/// comms processor unprompted, so a deletion reaches the browser when it happens rather
/// than on the next fifteen-second poll. It used to be the write path in
/// `variegated-comms` that pushed, which covered the one call site it was written at and
/// nothing else: a `MachineCommand::RemoveRoutine` handled by a controller changed the
/// list with nobody to say so, and the comms processor papered over it by guessing at half
/// a second. Raising it from the repository is what makes "every mutation is reported"
/// true by construction rather than by remembering.
///
/// A `Signal` rather than a channel because it coalesces: boot-time seeding raises this
/// once per internal routine, and one push covers all of them.
#[cfg(feature = "hardware")]
pub static ROUTINES_CHANGED: Signal<variegated_hal::SyncSendRawMutex, ()> = Signal::new();

/// Counts changes to the routine list, raised alongside [`ROUTINES_CHANGED`].
///
/// For a reader that is not `esp_transceiver_main`. A `Signal` wakes one waiter and the
/// transceiver already is that waiter, so a second one would take wake-ups from it and the
/// browser would miss changes. A reader of this compares it against the value it last saw
/// instead, whenever it next looks -- the GS3's button task does, to keep the function
/// buttons' lights in step with the routines behind them.
pub static ROUTINES_GENERATION: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// Raise [`ROUTINES_CHANGED`] and bump [`ROUTINES_GENERATION`].
///
/// With `hardware` off only the counter moves, so the call sites in the repositories below
/// need no `#[cfg]` of their own -- the same shape, and for the same reason, as
/// `variegated_log::emit_event`. `SyncSendRawMutex` comes from `variegated-hal`, which is
/// optional behind `hardware` and resolves to `CriticalSectionRawMutex` off-target, where a
/// host test build has no critical-section implementation to link against.
pub fn notify_routines_changed() {
    ROUTINES_GENERATION.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
    #[cfg(feature = "hardware")]
    ROUTINES_CHANGED.signal(());
}

// `async fn` in a public trait, deliberately. The lint's objection is that a caller
// cannot write `T::get_routine(): Send` and so cannot spawn the future on a work-stealing
// executor -- which does not describe this firmware. Everything that touches a
// `RoutineRepository` runs on one embassy executor pinned to one core, and several of the
// methods below return `impl Iterator<Item = &Routine>` borrowed from `&mut self`, which
// cannot be made `Send` in any useful way regardless. Desugaring to
// `-> impl Future<Output = _> + Send` would be a breaking API change that buys nothing.
//
// Same reasoning applies to `ScheduleStore`, `SettingsStorage` and nv3007's `DisplayModel`.
#[allow(async_fn_in_trait)]
pub trait RoutineRepository {
    /// Get a routine by its index. Returns None if the routine doesn't exist.
    async fn get_routine(&mut self, index: RoutineIndex) -> Option<&Routine>;

    /// The CRC-32C of the routine at this index, for stamping onto a shot log.
    ///
    /// A separate accessor rather than a second return value from [`Self::get_routine`],
    /// which has fourteen callers that want only the routine — menus, displays and the
    /// button handlers. One of them wants this, and that caller can afford a second lookup.
    ///
    /// Repositories compute this when a routine enters their cache, so this is a map lookup
    /// and not an encode. `None` for an index that holds nothing, and also for a routine too
    /// large to encode — which is the same condition that makes it unstorable.
    async fn get_routine_crc(&mut self, index: RoutineIndex) -> Option<u32>;

    /// Add a new routine. Always assigns a Custom variant index, using the first available slot.
    ///
    /// Returns the index it was given. That index is chosen here and nowhere else, so
    /// returning it is the only way a caller can name what it just created -- an HTTP
    /// client that posts a routine has to be told where it landed.
    ///
    /// Fallible rather than panicking. A routine whose encoding exceeds the 2048-byte
    /// serialization buffer cannot be stored, and that is a property of what the *user*
    /// typed, not an invariant of this code: it used to `expect`, which was unreachable
    /// only for as long as no client could submit a routine.
    async fn add_routine(&mut self, routine: Routine) -> Result<RoutineIndex, &'static str>;

    /// Add an internal routine at a specific Internal index. Internal routines are never persisted to flash.
    /// Returns an error if the index is not an Internal variant.
    async fn add_internal_routine(&mut self, index: RoutineIndex, routine: Routine) -> Result<(), &'static str>;

    /// Remove a routine by its index. Returns the removed routine, or None if it doesn't exist.
    /// Forget a stored routine.
    ///
    /// `Ok(None)` means there was nothing at `index`, or that it was an `Internal` routine,
    /// which is read-only. `Err` means the routine *was* there and could not be erased -- a
    /// distinction the previous `Option` return could not make, because the flash write's
    /// `Result` was discarded with `let _ =` and the cache entry removed first. See the
    /// identical fix on `ScheduleStore::remove_schedule`.
    async fn remove_routine(&mut self, index: RoutineIndex) -> Result<Option<Routine>, &'static str>;

    /// Update or create a routine at the specified index (works for any variant: Internal, Function, or Custom).
    async fn update_routine(&mut self, index: RoutineIndex, routine: Routine) -> Result<(), &'static str>;

    /// Iterate over all routines in the repository.
    async fn iterate_routines(&mut self) -> impl Iterator<Item = &Routine>;

    /// Iterate over all routines with their indices.
    async fn iterate_routines_with_indices(&mut self) -> impl Iterator<Item = (RoutineIndex, &Routine)>;

    /// Get the total count of routines.
    async fn get_routine_count(&mut self) -> usize;

    /// Optimize storage by erasing and rewriting all routines (flash storage only).
    async fn optimize_storage(&mut self) -> Result<(), &'static str>;
}

pub struct SequentialStorageRoutineRepository<'a, M: RawMutex, T: MultiwriteNorFlash> {
    flash: &'a Mutex<M, T>,
    range: Range<u32>,
    deserialization_buffer: [u8; 2048],
    cache: BTreeMap<u16, Routine>,
    /// Each cached routine's CRC-32C, computed as it enters the cache.
    ///
    /// Kept beside `cache` rather than folded into it so the dozen readers of `cache` stay
    /// unchanged; `cache_routine` and `uncache_routine` are the only things that touch
    /// either map, which is what keeps the two in agreement.
    ///
    /// Computed here rather than at shot start deliberately. The value is wanted once per
    /// shot and a routine changes far less often than that, so this pays the encode when a
    /// routine is loaded or written and never on the path that starts a brew.
    crc_cache: BTreeMap<u16, u32>,
    cache_initialized: bool
}

impl <'a, M: RawMutex, T: MultiwriteNorFlash> SequentialStorageRoutineRepository<'a, M, T> {
    pub fn new(flash: &'a Mutex<M, T>, range: Range<u32>) -> Self {
        Self {
            flash,
            range,
            deserialization_buffer: [0u8; 2048],
            cache: BTreeMap::new(),
            crc_cache: BTreeMap::new(),
            cache_initialized: false
        }
    }

    /// Put a routine in the cache and record its CRC-32C.
    ///
    /// The only way a routine enters `cache`, so `crc_cache` cannot fall behind it. A routine
    /// too large to encode gets no CRC entry rather than a wrong one — it is also too large
    /// to have been stored, so the case is unreachable from flash and only arises for a
    /// routine handed in directly.
    fn cache_routine(&mut self, key: u16, routine: Routine) {
        match routine.stored_crc32c() {
            Some(crc) => { self.crc_cache.insert(key, crc); }
            None => { self.crc_cache.remove(&key); }
        }
        self.cache.insert(key, routine);
    }

    /// Drop a routine and its CRC together.
    fn uncache_routine(&mut self, key: &u16) -> Option<Routine> {
        self.crc_cache.remove(key);
        self.cache.remove(key)
    }

    async fn load_from_flash(&mut self) -> Result<(), &'static str> {
        if self.cache_initialized {
            return Ok(());
        }

        let mut guard = self.flash.lock().await;
        let mut storage = MapStorage::<u16, _, _>::new(
            BorrowedFlash(guard.deref_mut()),
            MapConfig::try_new(self.range.clone()).map_err(|_| "Invalid routine flash range")?,
            Cache::new_uncached(),
        );

        log_info!("Loading routines from flash...");
        // Create the iterator of map items
        let mut iterator = storage
            .fetch_all_items(&mut self.deserialization_buffer)
            .await
            .unwrap();

        // An item that will not deserialize is **skipped, not fatal**, and this is the whole
        // difference between losing the routines written by an older firmware and losing the
        // store.
        //
        // This used to read `.unwrap_or(None)`, which ends the loop on `Err`. Nothing could
        // fail there before routines carried a version -- every stored item decoded. Now a
        // routine from an older firmware returns `SerializationError`, and terminating on it
        // is far worse than it first looks: `fetch_all_items` yields *superseded* items too
        // ("for the same key there might be multiple items returned, the last one is the
        // current active one"), and the log is in write order. So the stale item comes first,
        // the load stops there, and every routine after it is invisible -- including ones
        // written *after* the upgrade, which would then work for one session and disappear on
        // the next boot. Silently, and on every boot thereafter.
        //
        // Continuing is safe: `MapItemIter::next` advances past the item before it tries to
        // deserialize the value, so the error is reported from a position already moved on.
        let mut skipped = 0usize;
        loop {
            let item = match iterator
                .next::<Option<Routine>>(&mut self.deserialization_buffer)
                .await
            {
                Ok(Some(item)) => item,
                Ok(None) => break,
                Err(_) => {
                    skipped += 1;
                    continue;
                }
            };
            let (key, value) = item;

            // Skip Internal routines - they are never persisted to flash
            if let Some(idx) = RoutineIndex::from_storage_index(key) {
                if matches!(idx, RoutineIndex::Internal(_)) {
                    log_info!("Skipping internal routine at storage index {} during flash load", key);
                    continue;
                }
            }

            log_info!("Loaded routine at index {}: {:?}", key, value);
            if let Some(routine) = value {
                self.cache_routine(key, routine);
            } else {
                self.uncache_routine(&key);
            }
        }

        if skipped > 0 {
            // Expected exactly once, on the first boot after a routine format change. Said
            // out loud because the routines are genuinely gone and the user should hear it
            // from the machine rather than discover it in a menu -- and because a count that
            // keeps growing across boots would mean something other than an upgrade.
            //
            // Not compacted automatically: `optimize_storage` erases and rewrites the whole
            // range, and doing that unprompted during boot is a worse risk than leaving dead
            // bytes that are now correctly stepped over.
            log_warn!(
                "Skipped {} unreadable routine(s) while loading -- most likely written by an \
                 older firmware. Run routine storage optimization to reclaim the space.",
                skipped
            );
        }

        self.cache_initialized = true;

        Ok(())
    }

    async fn store_in_flash(&mut self, index: u16, routine: &Option<Routine>) -> Result<(), &'static str> {
        let mut guard = self.flash.lock().await;
        let mut storage = MapStorage::<u16, _, _>::new(
            BorrowedFlash(guard.deref_mut()),
            MapConfig::try_new(self.range.clone()).map_err(|_| "Invalid routine flash range")?,
            Cache::new_uncached(),
        );

        let key = index;

        storage.store_item(
            &mut self.deserialization_buffer,
            &key,
            routine
        ).await
            .map_err(|_| "Failed to store item in flash")?;

        // @todo Handle full storage by erasing the range and rewriting all items

        variegated_log::emit_event(DebugEvent::StorageWrite { store: name("routines"), index });

        Ok(())
    }
}

impl <'a, M: RawMutex, T: MultiwriteNorFlash> RoutineRepository for SequentialStorageRoutineRepository<'a, M, T> {
    async fn get_routine(&mut self, index: RoutineIndex) -> Option<&Routine> {
        log_info!("Getting routine at index {:?}", index);
        self.load_from_flash().await.ok()?;
        let storage_index = index.to_storage_index();
        self.cache.get(&storage_index)
    }

    async fn get_routine_crc(&mut self, index: RoutineIndex) -> Option<u32> {
        self.load_from_flash().await.ok()?;
        self.crc_cache.get(&index.to_storage_index()).copied()
    }

    async fn add_routine(&mut self, routine: Routine) -> Result<RoutineIndex, &'static str> {
        // Validated here rather than only at the chunked write path, because that is not the
        // only way in: `MachineCommand::AddRoutine` carries a whole `Routine` and reaches
        // this function directly from the debug channel, never passing through
        // `Value::deserialize_from`. A routine stored that way would sit in the cache and be
        // *runnable* at a version the machine has just declared it cannot read.
        routine.validate().map_err(|_| "Routine failed validation")?;

        self.load_from_flash().await?;

        // Find first available Custom index
        let mut inner_index = 0u32;
        loop {
            let test_index = RoutineIndex::Custom(inner_index);
            let storage_index = test_index.to_storage_index();
            if !self.cache.contains_key(&storage_index) {
                break;
            }
            inner_index += 1;
        }

        let routine_index = RoutineIndex::Custom(inner_index);
        let storage_index = routine_index.to_storage_index();
        let opt = Some(routine);
        // Flash first, cache second, and the failure returns rather than panicking. The
        // ordering matters as much as the fallibility: caching a routine the flash
        // refused would leave the machine serving something a reboot loses.
        self.store_in_flash(storage_index, &opt).await?;
        self.cache_routine(storage_index, opt.unwrap());
        notify_routines_changed();
        Ok(routine_index)
    }

    async fn add_internal_routine(&mut self, index: RoutineIndex, routine: Routine) -> Result<(), &'static str> {
        // Validate that the index is Internal variant
        if !matches!(index, RoutineIndex::Internal(_)) {
            return Err("add_internal_routine requires an Internal variant index");
        }

        let storage_index = index.to_storage_index();

        // Add to cache only, never write to flash
        self.cache_routine(storage_index, routine);

        log_info!("Added internal routine at index {:?} (not persisted to flash)", index);
        notify_routines_changed();
        Ok(())
    }

    async fn remove_routine(&mut self, index: RoutineIndex) -> Result<Option<Routine>, &'static str> {
        // Prevent removal of Internal routines (they are read-only)
        if matches!(index, RoutineIndex::Internal(_)) {
            log_info!("Cannot remove internal routine at index {:?}", index);
            return Ok(None);
        }

        self.load_from_flash().await?;

        let storage_index = index.to_storage_index();
        if !self.cache.contains_key(&storage_index) {
            return Ok(None);
        }

        // Flash first, cache second. The reverse -- which this did, with the write's error
        // discarded -- left RAM claiming a routine flash still held, and reported success for
        // a deletion that had not happened.
        let opt: Option<Routine> = None;
        self.store_in_flash(storage_index, &opt).await?;
        let routine = self.uncache_routine(&storage_index);

        // Still inside the "there was something there" path, so an index that held nothing
        // raises nothing -- and now also past the write, so a failed erase no longer announces
        // a change that did not happen.
        notify_routines_changed();

        Ok(routine)
    }

    async fn update_routine(&mut self, index: RoutineIndex, routine: Routine) -> Result<(), &'static str> {

        // Prevent updating Internal routines (they are read-only)
        if matches!(index, RoutineIndex::Internal(_)) {
            return Err("Cannot update internal routine - they are read-only");
        }

        // See `add_routine`: `MachineCommand::UpdateRoutine` reaches here directly.
        routine.validate().map_err(|_| "Routine failed validation")?;

        self.load_from_flash().await?;

        let storage_index = index.to_storage_index();
        // For update, we allow creating new routines (not just updating existing ones)
        let opt = Some(routine);
        self.store_in_flash(storage_index, &opt).await?;
        self.cache_routine(storage_index, opt.unwrap());
        notify_routines_changed();
        Ok(())
    }

    async fn iterate_routines(&mut self) -> impl Iterator<Item = &Routine> {
        let res = self.load_from_flash().await;
        if res.is_err() {
            log_info!("Error loading routines from flash: {:?}", res.err());
        }

        self.cache.values()
    }

    async fn iterate_routines_with_indices(&mut self) -> impl Iterator<Item = (RoutineIndex, &Routine)> {
        let res = self.load_from_flash().await;
        if res.is_err() {
            log_info!("Error loading routines from flash: {:?}", res.err());
        }

        self.cache.iter().filter_map(|(storage_index, routine)| {
            RoutineIndex::from_storage_index(*storage_index).map(|idx| (idx, routine))
        })
    }

    async fn get_routine_count(&mut self) -> usize {
        if let Err(e) = self.load_from_flash().await {
            log_info!("Error loading routines from flash: {:?}", e);
            return 0;
        }

        self.cache.len()
    }

    async fn optimize_storage(&mut self) -> Result<(), &'static str> {
        log_info!("Optimizing routine storage");

        // Load all routines into cache if not already loaded
        self.load_from_flash().await?;

        // Collect routines to re-store, excluding Internal routines (to avoid borrowing issues)
        let routines_to_store: Vec<(u16, Routine)> = self.cache.iter()
            .filter(|(storage_index, _)| {
                // Filter out Internal routines - they should never be written to flash
                if let Some(idx) = RoutineIndex::from_storage_index(**storage_index) {
                    !matches!(idx, RoutineIndex::Internal(_))
                } else {
                    true // Keep routines that can't be decoded (shouldn't happen)
                }
            })
            .map(|(index, routine)| (*index, routine.clone()))
            .collect();

        // Remove everything
        {
            let mut flash = self.flash.lock().await;
            let mut storage = MapStorage::<u16, _, _>::new(
                BorrowedFlash(flash.deref_mut()),
                MapConfig::try_new(self.range.clone()).map_err(|_| "Invalid routine flash range")?,
                Cache::new_uncached(),
            );

            storage
                .remove_all_items(&mut self.deserialization_buffer)
                .await
                .map_err(|_| "Failed to remove all routines from flash")?;
        }

        // Yield to allow other tasks (like watchdog feeding) to run after long erase operation
        Timer::after_millis(1).await;

        // Re-store all routines from the collected Vec (Internal routines already filtered out)
        log_info!("Rewriting {} routines (excluding internal routines)", routines_to_store.len());
        for (storage_index, routine) in routines_to_store {
            let opt = Some(routine);
            self.store_in_flash(storage_index, &opt).await?;
            // Yield after each routine to prevent watchdog timeout
            Timer::after_millis(1).await;
        }

        log_info!("Routine storage optimization complete");
        Ok(())
    }
}

pub struct InMemoryRoutineRepository {
    routines: BTreeMap<u16, Routine>,
    /// Each routine's CRC-32C, computed as it is inserted. See the flash repository's
    /// `crc_cache` for why it is computed here rather than at shot start.
    crcs: BTreeMap<u16, u32>,
}

impl InMemoryRoutineRepository {
    pub fn new() -> Self {
        Self {
            routines: BTreeMap::new(),
            crcs: BTreeMap::new(),
        }
    }

    /// Insert a routine and record its CRC-32C, the only way one enters this repository.
    fn insert_routine(&mut self, key: u16, routine: Routine) {
        match routine.stored_crc32c() {
            Some(crc) => { self.crcs.insert(key, crc); }
            None => { self.crcs.remove(&key); }
        }
        self.routines.insert(key, routine);
    }

    /// Drop a routine and its CRC together.
    fn take_routine(&mut self, key: &u16) -> Option<Routine> {
        self.crcs.remove(key);
        self.routines.remove(key)
    }
}

impl RoutineRepository for InMemoryRoutineRepository {
    async fn get_routine(&mut self, index: RoutineIndex) -> Option<&Routine> {
        let storage_index = index.to_storage_index();
        self.routines.get(&storage_index)
    }

    async fn get_routine_crc(&mut self, index: RoutineIndex) -> Option<u32> {
        self.crcs.get(&index.to_storage_index()).copied()
    }

    async fn add_routine(&mut self, routine: Routine) -> Result<RoutineIndex, &'static str> {
        // See `update_routine` below, and the flash-backed repository's `add_routine`.
        routine.validate().map_err(|_| "Routine failed validation")?;

        // Find first available Custom index
        let mut inner_index = 0u32;
        loop {
            let test_index = RoutineIndex::Custom(inner_index);
            let storage_index = test_index.to_storage_index();
            if !self.routines.contains_key(&storage_index) {
                break;
            }
            inner_index += 1;
        }

        let routine_index = RoutineIndex::Custom(inner_index);
        let storage_index = routine_index.to_storage_index();
        self.insert_routine(storage_index, routine);
        notify_routines_changed();
        Ok(routine_index)
    }

    async fn add_internal_routine(&mut self, index: RoutineIndex, routine: Routine) -> Result<(), &'static str> {
        // Validate that the index is Internal variant
        if !matches!(index, RoutineIndex::Internal(_)) {
            return Err("add_internal_routine requires an Internal variant index");
        }

        let storage_index = index.to_storage_index();
        self.insert_routine(storage_index, routine);
        notify_routines_changed();
        Ok(())
    }

    async fn remove_routine(&mut self, index: RoutineIndex) -> Result<Option<Routine>, &'static str> {
        // Prevent removal of Internal routines (they are read-only)
        if matches!(index, RoutineIndex::Internal(_)) {
            return Ok(None);
        }

        let storage_index = index.to_storage_index();
        let routine = self.take_routine(&storage_index);
        // Only when something was actually removed -- see the note in the flash-backed
        // repository's `remove_routine`.
        if routine.is_some() {
            notify_routines_changed();
        }

        // Infallible here, and the `Result` is the trait's rather than this repository's:
        // the flash-backed one is the one that can fail.
        Ok(routine)
    }

    async fn update_routine(&mut self, index: RoutineIndex, routine: Routine) -> Result<(), &'static str> {
        // Prevent updating Internal routines (they are read-only)
        if matches!(index, RoutineIndex::Internal(_)) {
            return Err("Cannot update internal routine - they are read-only");
        }

        // Validated even here, where nothing is persisted: the point is that a stored routine
        // is runnable, and this repository's routines are just as runnable as the flash-backed
        // one's. See the note in `SequentialStorageRoutineRepository::add_routine`.
        routine.validate().map_err(|_| "Routine failed validation")?;

        let storage_index = index.to_storage_index();
        // For update, we allow creating new routines (not just updating existing ones)
        self.insert_routine(storage_index, routine);
        notify_routines_changed();
        Ok(())
    }

    async fn iterate_routines(&mut self) -> impl Iterator<Item = &Routine> {
        self.routines.values()
    }

    async fn iterate_routines_with_indices(&mut self) -> impl Iterator<Item = (RoutineIndex, &Routine)> {
        self.routines.iter().filter_map(|(storage_index, routine)| {
            RoutineIndex::from_storage_index(*storage_index).map(|idx| (idx, routine))
        })
    }

    async fn get_routine_count(&mut self) -> usize {
        self.routines.len()
    }

    async fn optimize_storage(&mut self) -> Result<(), &'static str> {
        // InMemory storage doesn't need optimization
        Ok(())
    }
}


pub fn create_shot_routine(group: GroupIndex) -> Routine {
    Routine {
        version: ROUTINE_FORMAT_VERSION,
        routine_type: RoutineType::UserDefined,
        name: "Smart shot".try_into().unwrap(),
        parameters: vec![
            RoutineParameter {
                index: 0,
                name: "Preinf. Time".try_into().unwrap(),
                default: 5.0,
                unit: Some(ParameterUnit::Seconds),
                linked_attribute: None,
            },
            RoutineParameter {
                index: 1,
                // The *yield*, not the dose -- this is what comes out. `DoseWeight` is the
                // dry coffee going in, so these are not the same number and this is not
                // linked to it.
                name: "Brew Weight".try_into().unwrap(),
                default: 50.0,
                unit: Some(ParameterUnit::Grams),
                linked_attribute: None,
            },
            RoutineParameter {
                index: 2,
                name: "Tgt Press".try_into().unwrap(),
                default: 8.0,
                unit: Some(ParameterUnit::Bar),
                linked_attribute: None,
            },
            RoutineParameter {
                index: 3,
                name: "Resc Trigger".try_into().unwrap(),
                default: 2.5,
                unit: Some(ParameterUnit::MillilitersPerSecond),
                linked_attribute: None,
            },
            RoutineParameter {
                index: 4,
                name: "Rescue Flow".try_into().unwrap(),
                default: 1.5,
                unit: Some(ParameterUnit::MillilitersPerSecond),
                linked_attribute: None,
            },
        ],
        derived_parameters: vec![], // No derived parameters for this routine
        steps: vec![
            // Step 0
            RoutineStep {
                entry_command: vec![RoutineCommand::SetGroupFullOn(group)],
                exits: vec![RoutineExit::new(
                    RoutineExitCondition::Always,
                    RoutineStepExitType::NextStep
                )],
                description: None,
            },
            // Step 1/2: Start filling at FullOn for 1 second (to avoid swings), then until pressure is above 2.0 bar (where the grouphead is filled)
            RoutineStep {
                entry_command: vec![RoutineCommand::StartBrewing(group)],
                exits: vec![RoutineExit::new(
                    RoutineExitCondition::After(ParameterValue::Static(1.0)),
                    RoutineStepExitType::NextStep
                )],
                description: Some("Fast fill".try_into().unwrap()),
            },
            RoutineStep {
                entry_command: vec![],
                exits: vec![RoutineExit::with_description(
                    RoutineExitCondition::StateConditionMet(StateCondition::BoilerPressureAbove(group, ParameterValue::Static(2.0))),
                    RoutineStepExitType::NextStep,
                    "Group filled?".try_into().unwrap()
                )],
                description: Some("Fast fill".try_into().unwrap()),
            },
            // Step 3: Set pump to Off, then wait for preinfusion time
            RoutineStep {
                entry_command: vec![RoutineCommand::SetGroupOff(group)],
                exits: vec![RoutineExit::with_description(
                    RoutineExitCondition::After(ParameterValue::Parameter(0)),
                    RoutineStepExitType::NextStep,
                    "Pre-infusing".try_into().unwrap()
                )],
                description: Some("Pre-infusion".try_into().unwrap()),
            },
            // Step 4: Set pressure target to pressure, keep going for 4 seconds (to allow the pressure and flow to stabilize)
            RoutineStep {
                entry_command: vec![RoutineCommand::SetGroupPressure(group, ParameterValue::Parameter(2))],
                exits: vec![
                    RoutineExit::with_description(
                        RoutineExitCondition::After(ParameterValue::Static(2.0)),
                        RoutineStepExitType::NextStep,
                        "Stabilizing".try_into().unwrap()
                    )
                ],
                description: Some("Ramping to pressure".try_into().unwrap()),
            },
            // Step 5/6: Keep going at pressure for a total of total_brew_time seconds. If the flow rate is above rescue_trigger, switch to control by flow rate at rescue_flow_rate.
            RoutineStep {
                entry_command: vec![],
                exits: vec![
                    RoutineExit::with_description(
                        RoutineExitCondition::StateConditionMet(StateCondition::OutputWeightAbove(group, ParameterValue::Parameter(1))),
                        RoutineStepExitType::JumpToStep(7),
                        "Brew to weight".try_into().unwrap()
                    ),
                    RoutineExit::with_description(
                        RoutineExitCondition::StateConditionMet(StateCondition::GroupInputFlowRateAbove(group, ParameterValue::Parameter(3))),
                        RoutineStepExitType::NextStep,
                        "Shot rescue".try_into().unwrap()
                    )
                ],
                description: Some("Brewing".try_into().unwrap()),
            },
            RoutineStep {
                entry_command: vec![RoutineCommand::SetGroupFlowRate(group, ParameterValue::Parameter(4))],
                exits: vec![
                    RoutineExit::with_description(
                        RoutineExitCondition::StateConditionMet(StateCondition::OutputWeightAbove(group, ParameterValue::Parameter(1))),
                        RoutineStepExitType::NextStep,
                        "Brew to weight".try_into().unwrap()
                    ),
                ],
                description: Some("Shot rescue".try_into().unwrap()),
            },
            // Step 7: Stop brewing, then finish the routine
            RoutineStep {
                entry_command: vec![RoutineCommand::StopBrewing(group)],
                exits: vec![RoutineExit::new(
                    RoutineExitCondition::Never,
                    RoutineStepExitType::Finished,
                )],
                description: Some("Finishing extraction".try_into().unwrap()),
            },
        ],
        finally: vec![],
        // Brew-by-weight: the shot ends on `OutputWeightAbove`, and the rescue branch reads
        // the group's flow. Without a scale the shot has no end condition that can fire.
        prerequisites: vec![RoutinePrerequisite { capability: SensorCapability::Weight }],
        shot_annotations: vec![],
    }
}

pub fn create_heatup_routine(boiler_index: BoilerIndex) -> Routine {
    let parameters = vec![
    ];

    Routine {
        version: ROUTINE_FORMAT_VERSION,
        routine_type: RoutineType::HeatUp,
        name: "Heat-up".try_into().unwrap(),
        parameters,
        derived_parameters: vec![], // No derived parameters for this routine
        steps: vec![
            RoutineStep {
                entry_command: vec![RoutineCommand::SetBoilerTemperature(boiler_index, ParameterValue::Parameter(0))],
                exits: vec![ RoutineExit::new(
                    RoutineExitCondition::StateConditionMet(StateCondition::BoilerTemperatureAbove(boiler_index, ParameterValue::Static(120.0))),
                    RoutineStepExitType::NextStep,
                )],
                description: Some("Heating to overshoot".try_into().unwrap()),
            },
            RoutineStep {
                entry_command: vec![],
                exits: vec![ RoutineExit::with_description(
                    RoutineExitCondition::After(ParameterValue::Static(300.0)),
                    RoutineStepExitType::NextStep,
                    "Waiting".try_into().unwrap()
                )],
                description: Some("Stabilizing temperature".try_into().unwrap()),
            },
            RoutineStep {
                entry_command: vec![RoutineCommand::SetBoilerTemperature(boiler_index, ParameterValue::Static(95.0))],
                exits: vec![ RoutineExit::with_description(
                    RoutineExitCondition::StateConditionMet(StateCondition::BoilerTemperatureBelow(boiler_index, ParameterValue::Static(96.0))),
                    RoutineStepExitType::Finished,
                    "Waiting".try_into().unwrap()
                )],
                description: Some("Adjusting to target".try_into().unwrap()),
            },
        ],
        finally: vec![],
        // Boiler temperature only -- an on-board sensor, not a peripheral. Runs anywhere.
        prerequisites: vec![],
        shot_annotations: vec![],
    }
}

pub fn create_volumetric_shot_routine(group: GroupIndex, milliliters: f32, bloom_after: Option<Duration>, bloom_time: Option<Duration>, name: Option<String>) -> Routine {
    let mut steps = vec![
        RoutineStep {
            entry_command: vec![RoutineCommand::SetGroupFullOn(group)],
            exits: vec![RoutineExit::new(
                RoutineExitCondition::Always,
                RoutineStepExitType::NextStep
            )],
            description: None,
        },
        RoutineStep {
            entry_command: vec![RoutineCommand::StartBrewing(group)],
            exits: vec![RoutineExit::new(
                RoutineExitCondition::Always,
                RoutineStepExitType::NextStep
            )],
            description: Some("Filling".try_into().unwrap()),
        },
    ];

    if let (Some(bloom_after), Some(bloom_time)) = (bloom_after, bloom_time) {
        steps.push(RoutineStep {
            entry_command: vec![],
            exits: vec![RoutineExit::new(
                RoutineExitCondition::After(ParameterValue::Static(bloom_after.as_millis() as f32 / 1000.0)),
                RoutineStepExitType::NextStep
            )],
            description: Some("Filling".try_into().unwrap()),
        });
        steps.push(RoutineStep {
            entry_command: vec![RoutineCommand::SetGroupOff(group)],
            exits: vec![RoutineExit::with_description(
                // `bloom_time`, not `bloom_after`. This step is the bloom itself -- the
                // group is off and the puck is soaking -- so it lasts for as long as the
                // caller asked the bloom to last. `bloom_after` belongs to the step above,
                // which is the fill that precedes it.
                RoutineExitCondition::After(ParameterValue::Static(bloom_time.as_millis() as f32 / 1000.0)),
                RoutineStepExitType::NextStep,
                "Blooming".try_into().unwrap()
            )],
            description: Some("Blooming".try_into().unwrap()),
        });
        steps.push(RoutineStep {
            entry_command: vec![RoutineCommand::SetGroupFullOn(group)],
            exits: vec![RoutineExit::new(
                RoutineExitCondition::Always,
                RoutineStepExitType::NextStep
            )],
            description: Some("Brewing".try_into().unwrap()),
        });
    }

    steps.push(RoutineStep {
        entry_command: vec![],
        exits: vec![RoutineExit::with_description(
            RoutineExitCondition::StateConditionMet(StateCondition::InputVolumeAboveRelativeToStart(group, ParameterValue::Static(milliliters))),
            RoutineStepExitType::NextStep,
            "Reached target volume".try_into().unwrap()
        )],
        description: Some("Brewing".try_into().unwrap()),
    });

    steps.push(RoutineStep {
        entry_command: vec![RoutineCommand::StopBrewing(group)],
        exits: vec![RoutineExit::with_description(
            RoutineExitCondition::Always,
            RoutineStepExitType::Finished,
            "Reached target volume".try_into().unwrap()
        )],
        description: Some("Brewing".try_into().unwrap()),
    });

    let routine_name = name.unwrap_or_else(|| "Volumetric shot".into());

    Routine {
        version: ROUTINE_FORMAT_VERSION,
        routine_type: RoutineType::UserDefined,
        name: routine_name,
        parameters: vec![],
        derived_parameters: vec![], // No derived parameters for this routine
        steps,
        finally: vec![],
        // Volumetric, not gravimetric: it ends on `InputVolumeAboveRelativeToStart`, which
        // the group's own flow meter reports. No peripheral involved -- which is the point
        // of this routine existing alongside the weight-based one.
        prerequisites: vec![],
        shot_annotations: vec![],
    }
}

pub fn create_backflush_routine(group: GroupIndex, pump_duty_cycle: DutyCycleType) -> Routine {
    const PUMP_ON_TIME: f32 = 4.0; // seconds
    const PUMP_OFF_TIME: f32 = 5.0; // seconds
    const NUM_CYCLES: usize = 5;

    let mut steps = vec![
        // Step 0: Initialize - set group to full power
        RoutineStep {
            entry_command: vec![RoutineCommand::SetGroupFixedDutyCycle(group, ParameterValue::Static(pump_duty_cycle.value() as f32))],
            exits: vec![RoutineExit::new(
                RoutineExitCondition::Always,
                RoutineStepExitType::NextStep
            )],
            description: Some("Initializing".try_into().unwrap()),
        },
    ];

    // Generate 10 cycles of pump on/off
    for cycle in 0..NUM_CYCLES {
        let is_last_cycle = cycle == NUM_CYCLES - 1;

        // Pump ON step
        steps.push(RoutineStep {
            entry_command: vec![RoutineCommand::StartBrewing(group)],
            exits: vec![RoutineExit::new(
                RoutineExitCondition::After(ParameterValue::Static(PUMP_ON_TIME)),
                RoutineStepExitType::NextStep
            )],
            description: Some(format!("Backflush cycle {} - pump on", cycle + 1).try_into().unwrap()),
        });

        // Pump OFF step
        let exit_type = if is_last_cycle {
            RoutineStepExitType::Finished
        } else {
            RoutineStepExitType::NextStep
        };

        steps.push(RoutineStep {
            entry_command: vec![RoutineCommand::StopBrewing(group)],
            exits: vec![RoutineExit::new(
                RoutineExitCondition::After(ParameterValue::Static(PUMP_OFF_TIME)),
                exit_type
            )],
            description: Some(format!("Backflush cycle {} - pump off", cycle + 1).try_into().unwrap()),
        });
    }

    Routine {
        version: ROUTINE_FORMAT_VERSION,
        routine_type: RoutineType::Cleaning,
        name: "Backflush".try_into().unwrap(),
        parameters: vec![],
        derived_parameters: vec![],
        steps,
        finally: vec![RoutineCommand::StopBrewing(group)],
        // Timers only. A backflush must run on a machine stripped down for cleaning, which
        // is exactly when the scale is off the drip tray.
        prerequisites: vec![],
        shot_annotations: vec![],
    }
}

/// Pump duty through an open group, with no portafilter.
///
/// Nothing restricts the flow, so pressure stays near zero and the leak with it: what each step
/// measures is displacement per revolution against the flowmeter, and with it the meter's own
/// calibration. Fitting the leak needs [`create_blind_basket_hydraulic_calibration_routine`].
///
/// Five sparse steps of five seconds each, because every second here is water into the cup
/// underneath: denser, longer steps overflowed it.
pub fn create_open_group_hydraulic_calibration_routine(group: GroupIndex) -> Routine {
    stepped_hydraulic_calibration_routine(
        group,
        "Hydraulic cal: open",
        &[(20.0, 5.0), (40.0, 5.0), (60.0, 5.0), (80.0, 5.0), (100.0, 5.0)],
    )
}

/// Pump duty, stepped upward, against a blind basket.
///
/// A sealed group has nowhere to put water, so at a fixed speed the pressure climbs until the
/// pump's internal leak equals what it displaces, and holds there. Each step's settled pressure
/// and rpm are therefore one point on the leak curve: leak(P) = displacement x rpm.
///
/// **Fixed duty, not pressure setpoints.** The first version stepped a pressure PID through 3,
/// 6 and 9 bar, and measured nothing: the fill overshot to 8 bar, and a sealed group cannot
/// shed pressure -- with the pump stopped the check valve holds it -- so the PID sat at zero
/// through both lower steps. For the same reason the steps only go *up*: each equilibrium is
/// reachable from below and not from above.
///
/// The first step is longer because it also fills the group: about 22 mL on the Silvia, some
/// seven seconds at 20%. The top step stops at 60%, which the Silvia's brew-shot fit puts near
/// 10 bar; past the OPV a step reads the valve and not the pump.
pub fn create_blind_basket_hydraulic_calibration_routine(group: GroupIndex) -> Routine {
    stepped_hydraulic_calibration_routine(
        group,
        "Hydraulic cal: blind",
        &[(20.0, 15.0), (30.0, 10.0), (40.0, 10.0), (50.0, 10.0), (60.0, 10.0)],
    )
}

/// Hold each `(duty percent, seconds)` in turn, brewing throughout.
///
/// The analysis is off the device: the shot log already records rpm, pressure, flow in and
/// water in, which is everything a `PumpFlowModel` fit reads.
fn stepped_hydraulic_calibration_routine(
    group: GroupIndex,
    name: &str,
    steps: &[(f32, f32)],
) -> Routine {
    let last = steps.len() - 1;
    let steps = steps
        .iter()
        .enumerate()
        .map(|(i, &(duty, seconds))| {
            let mut entry_command =
                vec![RoutineCommand::SetGroupFixedDutyCycle(group, ParameterValue::Static(duty))];
            // Duty first, as the backflush does, so the pump never starts under whatever mode
            // the group was last left in.
            if i == 0 {
                entry_command.push(RoutineCommand::StartBrewing(group));
            }
            RoutineStep {
                entry_command,
                exits: vec![RoutineExit::new(
                    RoutineExitCondition::After(ParameterValue::Static(seconds)),
                    if i == last { RoutineStepExitType::Finished } else { RoutineStepExitType::NextStep },
                )],
                description: Some(format!("{duty:.0}% duty")),
            }
        })
        .collect();

    Routine {
        version: ROUTINE_FORMAT_VERSION,
        // A utility, so a shot library keeps these runs out of the list of what was pulled.
        routine_type: RoutineType::UserDefinedUtility,
        name: name.into(),
        parameters: vec![],
        derived_parameters: vec![],
        steps,
        // Pump off before the brew stops, whether the routine finished or was cancelled, so
        // the next manual brew does not inherit a fixed duty.
        finally: vec![RoutineCommand::SetGroupOff(group), RoutineCommand::StopBrewing(group)],
        // Pressure and the flowmeter are built into both machines; nothing to pair.
        prerequisites: vec![],
        shot_annotations: vec![],
    }
}

#[cfg(test)]
mod transition_origin_tests {
    //! Where a transition's ramp starts.
    //!
    //! These are regression tests for a bug that survived two shots on a real machine. The
    //! routine asked for 9 bar over one second and then a decline to 4 bar over thirty; what
    //! it got was a flat line at 4 bar, because the ramp was anchored to the *measurement*,
    //! real pressure had only reached 3.995 bar in that first second, and a ramp from 3.995
    //! to 4.0 does nothing. Rewritten as a 9-8-7-6-5-4 staircase, every "decline" instead
    //! ramped *upward* for the same reason.
    //!
    //! The curve is asserted directly rather than through a simulated shot: `c` is where the
    //! ramp begins and `b` is its slope, so those two numbers are the entire behaviour.

    use super::*;
    use variegated_controller_types::{BrewControlTarget, GroupStatus};

    const GROUP: GroupIndex = 0;

    fn context() -> RoutineExecutionContext<(), ()> {
        let routine = Routine::new(
            RoutineType::UserDefined,
            "Test".try_into().unwrap(),
            vec![],
            vec![],
            vec![],
        );
        RoutineExecutionContext::new(RoutineIndex::Custom(0), 0, routine, (), (), None)
    }

    /// A status whose group reports `pressure` as its measurement and, optionally, a
    /// resolved control target.
    fn status(pressure: Option<f32>, target: Option<BrewControlTarget>) -> Status {
        let mut status = Status::new();
        let mut group = GroupStatus::default();
        group.pressure = pressure;
        group.brew_control_target = target;
        let _ = status.group_statuses.insert(GROUP, group);
        status
    }

    fn pressure_target(mode: GroupBrewControlMode, value: f32) -> Option<BrewControlTarget> {
        Some(BrewControlTarget { mode, value })
    }

    /// The curve a pressure transition produces, or `None` if it emitted something else.
    fn curve_of(command: MachineCommand) -> ControlCurve {
        match command {
            MachineCommand::SetGroupBrewControlTarget(_, _, Some(update)) => update
                .pressure_curve
                .expect("a pressure transition sets a pressure curve"),
            // `label()` rather than `{:?}`: `MachineCommand` has no `Debug`.
            other => panic!("expected a brew control target, got {}", other.label()),
        }
    }

    fn transition(
        origin: TransitionOrigin,
        target: f32,
        seconds: f32,
        status: &Status,
    ) -> ControlCurve {
        let command = RoutineCommand::SetGroupPressureWithTransition(
            GROUP,
            ParameterValue::Static(target),
            ParameterValue::Static(seconds),
            origin,
        );
        curve_of(context().resolve_command(&command, status))
    }

    #[test]
    fn current_target_starts_the_ramp_at_the_setpoint_not_the_measurement() {
        // The bug, in one assertion. The machine was commanded to 9 bar and had physically
        // reached 3.995; a decline to 4 bar must start from 9, not from 3.995.
        let status = status(
            Some(3.995),
            pressure_target(GroupBrewControlMode::PressureCurve, 9.0),
        );

        let curve = transition(TransitionOrigin::CurrentTarget, 4.0, 30.0, &status);

        assert_eq!(curve.c, 9.0, "ramp must begin at the setpoint");
        // Declining, and at the rate the routine asked for: (4 - 9) / 30.
        assert!((curve.b - (-5.0 / 30.0)).abs() < 1e-6, "slope was {}", curve.b);
    }

    #[test]
    fn the_shot_that_produced_a_flat_line_now_declines() {
        // The exact numbers from 20260819-12493815.BIN. Under the old behaviour this built
        // a ramp from 3.995 to 4.0 -- thirty seconds of nothing.
        let measured = 3.9950066;
        let old = ControlCurve {
            a: 0.0,
            b: (4.0 - measured) / 30.0,
            c: measured,
            min: measured.min(4.0),
            max: measured.max(4.0),
        };
        assert!(
            (old.max - old.min) < 0.01,
            "precondition: the old curve really was flat, spanning {}",
            old.max - old.min,
        );

        let status = status(
            Some(measured),
            pressure_target(GroupBrewControlMode::PressureCurve, 9.0),
        );
        let curve = transition(TransitionOrigin::CurrentTarget, 4.0, 30.0, &status);

        assert_eq!(curve.c, 9.0);
        assert_eq!((curve.min, curve.max), (4.0, 9.0), "spans the whole decline");
    }

    #[test]
    fn every_step_of_the_staircase_declines() {
        // The rewrite that also failed: 9-8-7-6-5-4, each over five seconds, while the
        // measurement lagged far below. Each step's ramp used to *climb* toward its target
        // from wherever pressure had sagged.
        for (from, to) in [(9.0, 8.0), (8.0, 7.0), (7.0, 6.0), (6.0, 5.0), (5.0, 4.0)] {
            let status = status(
                Some(4.2), // measurement stuck low, as it was for the whole shot
                pressure_target(GroupBrewControlMode::PressureCurve, from),
            );
            let curve = transition(TransitionOrigin::CurrentTarget, to, 5.0, &status);

            assert_eq!(curve.c, from, "{from} -> {to} must start at {from}");
            assert!(curve.b < 0.0, "{from} -> {to} must decline, sloped {}", curve.b);
        }
    }

    #[test]
    fn current_value_still_starts_at_the_measurement() {
        // The old behaviour, kept and now chosen deliberately rather than by default.
        let status = status(
            Some(3.995),
            pressure_target(GroupBrewControlMode::PressureCurve, 9.0),
        );

        let curve = transition(TransitionOrigin::CurrentValue, 4.0, 30.0, &status);

        assert_eq!(curve.c, 3.995);
    }

    #[test]
    fn a_named_value_overrides_both() {
        let status = status(
            Some(3.995),
            pressure_target(GroupBrewControlMode::PressureCurve, 9.0),
        );

        let curve = transition(
            TransitionOrigin::Value(ParameterValue::Static(6.0)),
            4.0,
            30.0,
            &status,
        );

        assert_eq!(curve.c, 6.0);
    }

    #[test]
    fn a_target_in_another_quantity_falls_through_to_the_measurement() {
        // The group is being commanded in *flow*, so "2.5" is millilitres per second, and
        // reading it as a pressure would start the ramp at 2.5 bar -- a number nobody chose.
        // There is no pressure setpoint at all here, so the measurement is the only honest
        // answer to "where am I, in pressure", and the ramp is preserved.
        let status = status(
            Some(6.0),
            pressure_target(GroupBrewControlMode::GroupFlowRate, 2.5),
        );

        let curve = transition(TransitionOrigin::CurrentTarget, 4.0, 30.0, &status);

        assert_eq!(curve.c, 6.0, "starts at the measured pressure, not the flow target");
        assert!(curve.b < 0.0, "and still declines toward 4 bar");
    }

    #[test]
    fn the_first_transition_of_a_routine_is_a_ramp_and_not_a_step() {
        // Nothing commands the pump before `StartBrewing`, so `brew_control_target` is
        // `None`. Falling back to the *destination* here -- which an earlier draft of this
        // did -- silently turns every soft start into an instant jump to full output.
        let status = status(Some(0.0), None);

        let curve = transition(TransitionOrigin::CurrentTarget, 9.0, 5.0, &status);

        assert_eq!(curve.c, 0.0, "a soft start begins where the machine actually is");
        assert!((curve.b - 9.0 / 5.0).abs() < 1e-6, "slope was {}", curve.b);
    }

    #[test]
    fn an_unknown_origin_goes_to_the_target_rather_than_ramping_from_zero() {
        // Every one of these used to end in `.unwrap_or(0.0)`. On a machine with no pressure
        // sensor reading that meant a ramp starting at zero bar -- the widest possible
        // excursion from wherever the machine actually was, from a routine that asked for
        // neither end of it.
        for origin in [TransitionOrigin::CurrentTarget, TransitionOrigin::CurrentValue] {
            let curve = transition(origin, 6.0, 5.0, &status(None, None));

            assert_eq!(curve.c, 6.0, "{origin:?} must not invent a starting value");
            assert_eq!(curve.b, 0.0);
            assert_eq!((curve.min, curve.max), (6.0, 6.0));
        }
    }

    #[test]
    fn a_zero_length_transition_is_still_a_plain_set() {
        // Unchanged, and worth pinning: the origin is irrelevant when there is no ramp.
        let command = RoutineCommand::SetGroupPressureWithTransition(
            GROUP,
            ParameterValue::Static(7.0),
            ParameterValue::Static(0.0),
            TransitionOrigin::CurrentTarget,
        );
        let status = status(Some(3.0), pressure_target(GroupBrewControlMode::Pressure, 9.0));

        match context().resolve_command(&command, &status) {
            MachineCommand::SetGroupBrewControlTarget(_, mode, Some(update)) => {
                assert_eq!(mode, GroupBrewControlMode::Pressure);
                assert_eq!(update.pressure, Some(7.0));
                assert!(update.pressure_curve.is_none());
            }
            other => panic!("expected a plain pressure set, got {}", other.label()),
        }
    }
}
