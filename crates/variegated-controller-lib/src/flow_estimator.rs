//! Estimating input flow without waiting for the flow meter to average.
//!
//! The flow meter's published *rate* is a 900 ms trailing boxcar, so it carries about 450 ms
//! of group delay -- four and a half iterations of the 100 ms control loop. Its *cumulative
//! count*, by contrast, is exact and has no delay at all: the counter's total is a volatile
//! read of a DMA destination, and every millisecond of the lag is manufactured by the
//! differencing that turns it into a rate.
//!
//! So this does not difference it. It predicts with the pump model and corrects against the
//! count, which is the one arrangement that avoids the delay and the quantisation floor
//! together rather than trading one for the other.
//!
//! # Why not simply shorten the window
//!
//! Because the GS3's meter is quantisation-limited rather than filter-limited. At 2.79
//! pulses/ml and the ~1.5 ml/s this machine runs, a 900 ms window holds fewer than four
//! pulses, and `±1 pulse` over the window puts the floor at 0.36 ml/s -- 27% of working flow.
//! Halving the window doubles that. There is no window length that is both fast and quiet,
//! which is what makes the model worth having.
//!
//! # Why the correction is on volume rather than rate
//!
//! A pulse is a statement about *volume*: this much water has passed, exactly, since the last
//! one. It says nothing directly about the rate at any instant. Converting it to a rate
//! requires choosing an interval, and choosing an interval is precisely the operation whose
//! lag this module exists to avoid.
//!
//! Between pulses, then, the model carries the estimate. When a pulse lands, the volume the
//! model claimed to have delivered since the last anchor is compared against the volume that
//! actually passed, and the *ratio* nudges a persistent gain. That is integral action on
//! volume: a model that is consistently 8% high is corrected to within noise after a few
//! pulses, and stays corrected.
//!
//! The gain has to be the state rather than an offset applied to the output, because the
//! output is recomputed from the model every tick and any per-tick nudge would be wiped by
//! the next one.
//!
//! # What this is not
//!
//! It is not a filter, and the published estimate never passes through one. It is also not a
//! Kalman filter, despite the shape: `KalmanFilter` in `variegated-adc-tools` takes a
//! measurement *of the state*, and what arrives here is an exact integral of the state over a
//! variable-length interval. Feeding that to a scalar filter would mean first differencing the
//! counter into a windowed rate, which is the problem, not the solution.
//!
//! # `None` is not zero
//!
//! Every failure returns `None`, never `Some(0.0)`. This is the one rule worth stating twice.
//! The counter this replaces publishes a literal `0.0` when it cannot measure -- during its
//! two-second startup gate, and whenever less than half a window has elapsed -- and `0.0`
//! reads to the pump PID, the saturation detector and routine gating as *a stopped pump*
//! rather than as no information. `fused_input_flow_rate` is already `Option`, so `None`
//! reaches the wire with no sentinel and no ambiguity.

use variegated_controller_types::{
    FlowRateType, InputVolumeType, PressureType, PumpFlowModel, RPMType,
};

use crate::command::status::pump_flow_rate;

/// How hard a single anchor pulls the gain, as a fraction of the observed error.
///
/// 0.2 converges in about five anchors. At working flow a pulse lands every half second or
/// so, which puts that around 2.5 s -- deliberately slower than any transient within a shot,
/// because this is meant to track the pump's *calibration* and not its dynamics. A faster
/// adaptation would chase the ramp and hand back the latency this module exists to remove.
const GAIN_ADAPT: f32 = 0.2;

/// Bounds on the correction, either side of unity.
///
/// The model's error against recorded shots runs from about -4% during the fill to +8% at the
/// plateau, and +22% at the 9-bar point. ±50% bounds a runaway -- a stuck meter, a mis-fitted
/// constant -- without coming close to binding in normal use. If the gain sits on a rail, the
/// model is wrong in a way that adaptation should not be papering over.
const GAIN_MIN: f32 = 0.5;
const GAIN_MAX: f32 = 1.5;

/// The model must have claimed at least this much volume before a ratio means anything, in ml.
///
/// About three GS3 pulses. Below it the ±1 pulse quantisation dominates the denominator and
/// the "error" is mostly the meter's resolution.
const GAIN_MIN_VOLUME_ML: f32 = 1.0;

/// Adaptation is skipped when the model moved more than this across the anchor interval, in
/// ml/s.
///
/// The constants being corrected were themselves fitted over quasi-steady windows, so this is
/// the same criterion applied live. During a pressure ramp the model and the meter disagree
/// for reasons that are not calibration -- the meter is averaging and the model is not -- and
/// adapting there would teach the gain the lag rather than the bias.
const QUASI_STEADY_DELTA: f32 = 0.5;

/// The longest tick that is integrated rather than treated as a discontinuity, in seconds.
///
/// The control loop is a `Timer::after_millis(100)` rather than a `Ticker`, so its period is
/// 100 ms plus whatever the pass did, and a flash write or SD access can stretch it. Beyond
/// half a second the accumulated volume is guesswork and the anchor restarts.
const MAX_TICK_S: f32 = 0.5;

/// No pulse for this long, while the model insists water is moving, is a meter fault.
const SILENT_METER_S: f32 = 5.0;

/// How much flow the model must be claiming for silence to count as a fault, in ml/s.
///
/// Below this, silence is simply a slow shot: at 0.3 ml/s a GS3 pulse is more than a second
/// apart even when everything is working.
const SILENT_METER_MIN_FLOW: f32 = 1.0;

/// What the estimator needs each tick.
///
/// The pulse count and the volume are the same reading taken two ways -- `SensorReading.raw`
/// and `.transformed` -- and both are needed. The raw count makes "did a pulse land" an exact
/// integer comparison rather than a float tolerance, and the pair of them gives the
/// millilitres per pulse at runtime, so the same code is right for the GS3's 0.358 ml/pulse
/// and the Silvia's 0.0255 without a per-machine constant.
///
/// They arrive as plain floats rather than a `SensorReading` because that type lives in
/// `variegated-hal`, which is an optional dependency behind `hardware`. Naming it here would
/// gate this module out of every host test, and being host-testable against recorded shots is
/// the reason it is a module rather than four fields on a controller.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FlowEstimatorInputs {
    pub pump_rpm: Option<RPMType>,
    pub pressure: Option<PressureType>,
    /// The counter's cumulative pulse total, unwindowed and exact.
    pub input_pulses: Option<f32>,
    /// The same count in millilitres.
    pub input_volume: Option<InputVolumeType>,
    /// Whether the group is brewing. Adaptation is frozen when it is not.
    pub brewing: bool,
}

/// Where the model was last reconciled against the counter.
#[derive(Clone, Copy, Debug)]
struct Anchor {
    pulses: f32,
    volume_ml: f32,
    /// Millilitres the model has claimed since this anchor was set.
    predicted_ml: f32,
    /// The model's reading when it was set, for the quasi-steady test.
    model_at_anchor: f32,
}

/// Estimates input flow from the pump model, corrected against the pulse counter.
///
/// Drive it with [`update`](Self::update) every control-loop tick and [`start`](Self::start)
/// when brewing begins. The gain survives `start` deliberately -- it is a property of the pump
/// and the water temperature, not of one shot.
#[derive(Clone, Copy, Debug)]
pub struct FlowEstimator {
    pump: PumpFlowModel,
    gain: f32,
    anchor: Option<Anchor>,
    ml_per_pulse: Option<f32>,
    last_millis: Option<u64>,
    last_pulse_millis: Option<u64>,
}

impl FlowEstimator {
    /// No `Default`: there is no machine-independent pump, and a default would be the GS3's
    /// wearing no name -- which is how the Silvia came to publish it.
    pub fn new(pump: PumpFlowModel) -> Self {
        Self {
            pump,
            gain: 1.0,
            anchor: None,
            ml_per_pulse: None,
            last_millis: None,
            last_pulse_millis: None,
        }
    }

    /// The pump model this estimator predicts with. The controllers publish the raw model's
    /// reading through this too, so the two can never be computed from different machines.
    pub fn pump_flow_model(&self) -> &PumpFlowModel {
        &self.pump
    }

    /// The correction the model is currently carrying. 1.0 is "the model is believed as-is".
    pub fn gain(&self) -> f32 {
        self.gain
    }

    /// Begin a shot: drop the anchor, keep the gain.
    ///
    /// The three-way valve changes the hydraulic path, so volume accumulated against the old
    /// one means nothing. The gain is not about the path.
    pub fn start(&mut self) {
        self.anchor = None;
        self.last_millis = None;
        self.last_pulse_millis = None;
    }

    /// End a shot. Same reasoning as [`start`](Self::start).
    pub fn stop(&mut self) {
        self.start();
    }

    /// Advance the estimate, returning millilitres per second, or `None` for no estimate.
    ///
    /// `now_millis` is any monotonic millisecond clock; only differences of it are used. Plain
    /// milliseconds rather than an `embassy_time::Instant` so this can be replayed against
    /// recorded shots on a host, which is the only way its constants can be justified rather
    /// than guessed at.
    pub fn update(
        &mut self,
        now_millis: u64,
        inputs: FlowEstimatorInputs,
    ) -> Option<FlowRateType> {
        let model = match pump_flow_rate(&self.pump, inputs.pump_rpm, inputs.pressure) {
            Some(model) => model,
            None => {
                // No rpm or no pressure: the predictor has nothing to say, and saying zero
                // would be a claim rather than an absence. Drop the clock so the next tick
                // does not integrate across the gap.
                self.last_millis = None;
                return None;
            }
        };

        let dt = self
            .last_millis
            .map(|last| (now_millis.saturating_sub(last) as f32) / 1000.0)
            .filter(|dt| *dt > 0.0 && *dt <= MAX_TICK_S);
        self.last_millis = Some(now_millis);

        let estimate = self.gain * model;

        if let (Some(pulses), Some(volume)) = (inputs.input_pulses, inputs.input_volume) {
            self.reconcile(now_millis, pulses, volume, model, estimate, dt, inputs.brewing);
        }

        if self.meter_is_silent(now_millis, model) {
            return None;
        }

        Some(estimate)
    }

    /// Accumulate the model's claim, and settle up whenever a pulse lands.
    #[allow(clippy::too_many_arguments)]
    fn reconcile(
        &mut self,
        now_millis: u64,
        pulses: f32,
        volume: f32,
        model: f32,
        estimate: f32,
        dt: Option<f32>,
        brewing: bool,
    ) {
        let Some(anchor) = self.anchor.as_mut() else {
            self.anchor = Some(Anchor {
                pulses,
                volume_ml: volume,
                predicted_ml: 0.0,
                model_at_anchor: model,
            });
            self.last_pulse_millis = Some(now_millis);
            return;
        };

        if let Some(dt) = dt {
            anchor.predicted_ml += estimate * dt;
        } else {
            // A stretched or first tick. Restart the accounting rather than integrate a gap.
            anchor.pulses = pulses;
            anchor.volume_ml = volume;
            anchor.predicted_ml = 0.0;
            anchor.model_at_anchor = model;
            return;
        }

        // Exact: both counts are integral values produced by the same cast, so a pulse having
        // landed is an equality test and not a tolerance.
        if pulses == anchor.pulses {
            return;
        }

        // A pulse landed, so the meter is alive whatever is done with the number below.
        self.last_pulse_millis = Some(now_millis);

        let delta_pulses = pulses - anchor.pulses;
        let delta_volume = volume - anchor.volume_ml;
        if delta_pulses > 0.0 && delta_volume > 0.0 {
            self.ml_per_pulse = Some(delta_volume / delta_pulses);
        }

        // **Keep accumulating until the interval is worth dividing.** One pulse is not: at the
        // GS3's 0.358 ml/pulse and the ~1.5 ml/s this machine runs, a single interval carries
        // about a third of a millilitre, and there ±1 pulse *is* the signal rather than noise
        // around it.
        //
        // An earlier version re-anchored on every pulse and tested the accumulated volume
        // afterwards. The test was never true -- one interval never reaches a millilitre at any
        // flow this machine sees -- so the correction below was unreachable and the gain sat at
        // 1.0 forever. The volume threshold governs how long an anchor lasts; it does not veto
        // an anchor that has already been cut short.
        if delta_volume < GAIN_MIN_VOLUME_ML || anchor.predicted_ml < GAIN_MIN_VOLUME_ML {
            return;
        }

        let steady = (model - anchor.model_at_anchor).abs() <= QUASI_STEADY_DELTA;
        if brewing && steady {
            let error = (delta_volume - anchor.predicted_ml) / anchor.predicted_ml;
            self.gain = (self.gain * (1.0 + GAIN_ADAPT * error)).clamp(GAIN_MIN, GAIN_MAX);
        }

        // Reset whether or not the gain moved. A ramp or an idle stretch that was skipped above
        // must not leave its volume to be counted against the next quiet interval.
        anchor.pulses = pulses;
        anchor.volume_ml = volume;
        anchor.predicted_ml = 0.0;
        anchor.model_at_anchor = model;
    }

    /// The meter has said nothing for a long time while the model insists water is moving.
    ///
    /// A fault the signal this replaces cannot express: a silent counter there reads as a
    /// stopped pump, which is a measurement rather than an absence of one.
    fn meter_is_silent(&self, now_millis: u64, model: f32) -> bool {
        if model < SILENT_METER_MIN_FLOW {
            return false;
        }
        self.last_pulse_millis.is_some_and(|last| {
            (now_millis.saturating_sub(last) as f32) / 1000.0 > SILENT_METER_S
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The model these tests run against. Paired with the GS3's meter below.
    const PUMP: PumpFlowModel = PumpFlowModel::GS3;

    /// Rpm that puts the model at a given flow for a given pressure, by inverting it.
    fn rpm_for(flow: f32, pressure: f32) -> f32 {
        // `pump_flow_rate` is displacement minus leakage; invert the displacement half.
        (flow + PUMP.leakage_coefficient * pressure.powf(PUMP.leakage_pressure_exponent)) * 60.0
            / PUMP.displacement_ml_per_rev
    }

    fn inputs(flow: f32, pressure: f32, pulses: f32, ml_per_pulse: f32) -> FlowEstimatorInputs {
        FlowEstimatorInputs {
            pump_rpm: Some(rpm_for(flow, pressure)),
            pressure: Some(pressure),
            input_pulses: Some(pulses),
            input_volume: Some(pulses * ml_per_pulse),
            brewing: true,
        }
    }

    /// The GS3's meter: 2.79 pulses/ml.
    const GS3_ML_PER_PULSE: f32 = 1.0 / 2.79;

    /// Between pulses the estimate must hold the model's value, not fall to zero.
    ///
    /// This is the exact failure of differencing a coarse counter per tick: at 0.75 ml/s and
    /// 2.79 pulses/ml a pulse lands every ~480 ms, so four ticks in five see no change at all.
    /// A per-tick difference reads those four as a stopped pump.
    #[test]
    fn holds_the_estimate_between_pulses() {
        let mut est = FlowEstimator::new(PUMP);
        est.start();

        let flow = 0.75;
        let mut delivered = 0.0f32;
        let mut seen = 0;

        for tick in 0..60u64 {
            let now = tick * 100;
            delivered += flow * 0.1;
            let pulses = (delivered / GS3_ML_PER_PULSE).floor();
            let out = est.update(now, inputs(flow, 6.0, pulses, GS3_ML_PER_PULSE));
            if tick >= 2 {
                let q = out.expect("an estimate once the anchor is set");
                assert!(q > 0.3, "tick {tick} fell to {q}, which reads as a stopped pump");
                assert!((q - flow).abs() < 0.25, "tick {tick} gave {q}, want ~{flow}");
                seen += 1;
            }
        }
        assert!(seen > 50, "expected to check most ticks, checked {seen}");
    }

    /// A step in the model reaches the output immediately, because nothing filters it.
    ///
    /// Pin this. A future change that reintroduces smoothing will pass every other test here
    /// and quietly hand back the latency the module exists to remove.
    #[test]
    fn follows_a_step_without_lag() {
        let mut est = FlowEstimator::new(PUMP);
        est.start();
        est.update(0, inputs(0.0, 1.0, 0.0, GS3_ML_PER_PULSE));
        est.update(100, inputs(0.0, 1.0, 0.0, GS3_ML_PER_PULSE));

        let stepped = est
            .update(200, inputs(5.5, 1.0, 0.0, GS3_ML_PER_PULSE))
            .expect("an estimate");
        assert!(
            (stepped - 5.5).abs() < 0.1,
            "the step should arrive whole on the next tick, got {stepped}"
        );
    }

    /// A model biased high is pulled back down by the counter.
    #[test]
    fn absorbs_a_biased_model() {
        let mut est = FlowEstimator::new(PUMP);
        est.start();

        // The meter sees 20% less than the model claims.
        let claimed = 2.0f32;
        let truth = claimed * 0.8;
        let mut delivered = 0.0f32;

        for tick in 0..400u64 {
            delivered += truth * 0.1;
            let pulses = (delivered / GS3_ML_PER_PULSE).floor();
            est.update(tick * 100, inputs(claimed, 6.0, pulses, GS3_ML_PER_PULSE));
        }

        assert!(
            (est.gain() - 0.8).abs() < 0.05,
            "gain should converge on the meter, got {}",
            est.gain()
        );
    }

    /// Absent pressure, absent rpm and a silent meter are all "no estimate", never zero flow.
    #[test]
    fn never_fails_open_to_zero() {
        let mut est = FlowEstimator::new(PUMP);
        est.start();

        let no_pressure = FlowEstimatorInputs {
            pressure: None,
            ..inputs(2.0, 6.0, 0.0, GS3_ML_PER_PULSE)
        };
        assert_eq!(est.update(0, no_pressure), None);

        let no_rpm = FlowEstimatorInputs {
            pump_rpm: None,
            ..inputs(2.0, 6.0, 0.0, GS3_ML_PER_PULSE)
        };
        assert_eq!(est.update(100, no_rpm), None);

        // A meter that stops reporting while the model insists on 3 ml/s.
        let mut stuck = FlowEstimator::new(PUMP);
        stuck.start();
        for tick in 0..80u64 {
            let out = stuck.update(tick * 100, inputs(3.0, 6.0, 0.0, GS3_ML_PER_PULSE));
            if tick * 100 > 6000 {
                assert_eq!(out, None, "a silent meter must read as no estimate");
                assert_ne!(out, Some(0.0));
            }
        }
    }

    /// A stopped pump is a positive claim that nothing is flowing, and stays one.
    #[test]
    fn a_stopped_pump_reads_zero_rather_than_unknown() {
        let mut est = FlowEstimator::new(PUMP);
        est.start();
        for tick in 0..20u64 {
            let out = est.update(
                tick * 100,
                FlowEstimatorInputs {
                    pump_rpm: Some(0.0),
                    pressure: Some(9.0),
                    input_pulses: Some(0.0),
                    input_volume: Some(0.0),
                    brewing: false,
                },
            );
            assert_eq!(out, Some(0.0), "tick {tick}");
        }
    }

    /// The loop is a delay rather than a ticker, so ticks jitter and some carry two counter
    /// publications while others carry none.
    #[test]
    fn tolerates_a_jittering_tick() {
        let mut est = FlowEstimator::new(PUMP);
        est.start();

        let flow = 1.5f32;
        let periods = [100u64, 130, 95, 110, 100, 90, 140];
        let mut now = 0u64;
        let mut delivered = 0.0f32;

        for i in 0..120 {
            let dt = periods[i % periods.len()];
            now += dt;
            delivered += flow * (dt as f32) / 1000.0;
            let pulses = (delivered / GS3_ML_PER_PULSE).floor();
            let out = est.update(now, inputs(flow, 6.0, pulses, GS3_ML_PER_PULSE));
            if i > 4 {
                let q = out.expect("an estimate");
                assert!((q - flow).abs() < 0.3, "iteration {i} gave {q}");
            }
        }
    }

    /// Adaptation is frozen when the group is not brewing.
    ///
    /// A cold flush teaches the wrong number: the constants are fitted at 93 °C, where water
    /// is some 2.7x thinner than at room temperature, so the leakage the model expects is not
    /// the leakage a cold machine has.
    #[test]
    fn does_not_adapt_outside_a_brew() {
        let mut est = FlowEstimator::new(PUMP);
        est.start();

        let mut delivered = 0.0f32;
        for tick in 0..300u64 {
            delivered += 1.6 * 0.1;
            let pulses = (delivered / GS3_ML_PER_PULSE).floor();
            est.update(
                tick * 100,
                FlowEstimatorInputs {
                    brewing: false,
                    ..inputs(2.0, 6.0, pulses, GS3_ML_PER_PULSE)
                },
            );
        }

        assert_eq!(est.gain(), 1.0, "the gain must not move outside a brew");
    }
}
