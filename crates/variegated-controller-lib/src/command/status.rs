//! The parts of assembling a `Status` that are the same on both machines.
//!
//! `send_status` itself is not shared and should not be: what a machine reports about its
//! boilers, its tap and its wand is the machine. These are the pieces underneath that were
//! written twice regardless -- extrapolating the comms processor's clock, deriving extraction
//! rate, and projecting a running routine.

use embassy_time::Instant;
use heapless::index_map::FnvIndexMap;
// Supplies `powf` to `pump_flow_rate` on the embedded target, where there is no `std` and `f32`
// carries no inherent one. A host test build pulls `std` into the graph -- through this crate's
// own `std` feature and its dev-dependencies -- and `std`'s inherent `f32::powf` then wins method
// resolution, so the trait reads as unused there and only there. Deleting it on that advice takes
// both firmwares with it while leaving `cargo test-aarch64` green, which is the wrong way round
// to find out.
#[allow(unused_imports)]
use num_traits::Float;
use variegated_controller_types::{
    CommsStatus, PeripheralId, RoutineExecutionStatus, WirelessConnectionStatus,
};

use crate::routine::RoutineExecutionContext;

/// The peripheral map a [`CommsStatus`] carries.
pub type PeripheralConnectionStatus = FnvIndexMap<PeripheralId, WirelessConnectionStatus, 8>;

/// Advance the comms processor's last report to now, and say how old it is.
///
/// **Only the timestamp is extrapolated.** Everything else is a fact about the other
/// processor's radio at the moment it last reported, and there is no way to advance it from
/// here: a provisioning window this side guessed had expired would clear the display's
/// indicator while the radio was still advertising, and extrapolating a *count* of SNTP syncs
/// would be inventing one.
///
/// The age is published alongside precisely because the timestamp is not honest on its own: it
/// keeps advancing whether or not the comms processor is still alive, so the age is the only
/// thing in `Status` that can say it is not.
///
/// `peripherals` is passed in rather than taken from `status`, because the two machines
/// disagree: the dual-boiler carries the reported map through, and the single-boiler publishes
/// an empty one. **That looks like an oversight rather than a decision** -- a single-boiler
/// machine has a comms processor and can carry a Bluetooth scale like any other -- but changing
/// it is a behaviour change, so it stays the caller's choice and is named here instead.
pub fn extrapolate_comms_status(
    status: Option<&CommsStatus>,
    received_at: Option<Instant>,
    peripherals: PeripheralConnectionStatus,
) -> (Option<CommsStatus>, Option<core::time::Duration>) {
    let (Some(status), Some(received_at)) = (status, received_at) else {
        return (status.cloned(), None);
    };

    let elapsed = Instant::now().saturating_duration_since(received_at);

    (
        Some(CommsStatus {
            timestamp: status.timestamp.map(|ts| ts + elapsed.as_secs()),
            wifi_connected: status.wifi_connected,
            wifi_rssi: status.wifi_rssi,
            improv: status.improv,
            peripheral_connection_status: peripherals,
            sntp_sync_seq: status.sntp_sync_seq,
            wifi_ssid: status.wifi_ssid.clone(),
            wifi_ip: status.wifi_ip,
        }),
        Some(core::time::Duration::from_millis(elapsed.as_millis())),
    )
}

/// How fast dissolved solids are leaving the group, if both halves are measurable.
///
/// Conductivity times flow. The flow falls back to the *input* rate when there is no scale,
/// which is an approximation -- what leaves the group is not exactly what enters it -- but the
/// alternative is reporting nothing at all on a machine without a scale.
pub fn extraction_rate(
    output_electrical_conductivity: Option<f32>,
    output_flow_rate: Option<f32>,
    input_flow_rate: Option<f32>,
) -> Option<f32> {
    let ec = output_electrical_conductivity?;
    let flow = output_flow_rate.or(input_flow_rate)?;
    Some(ec * flow)
}

/// What the pump is delivering, modelled from how fast it is turning and what it is pushing
/// against.
///
/// A gear pump displaces a fixed volume per revolution, and leaks back through its internal
/// clearances at a rate set by the pressure it is working against. The rpm is divided by 60
/// because the tacho reports revolutions per *minute* and every flow in this codebase is mL/s.
///
/// **The displacement is the manufacturer's, not a fitted number.** This machine runs a
/// Fluid-o-Tech FG304, whose MG304 head has 4 mm gears and a nominal 0.3 mL/rev. An earlier
/// version of this model used 0.241 -- 80% of that, i.e. a figure with slip already baked in --
/// so the leakage term then subtracted slip a second time, and the model read low at every
/// pressure above about 6 bar. At the 9-bar plateau it reported 0.33 mL/s where the flowmeter
/// downstream of the OPV read 0.83, which a pump model cannot do.
///
/// **The leakage is sublinear in pressure.** `P^0.65`, fitted across 137 quasi-steady windows
/// from six recorded shots spanning 1-9 bar and 490-3030 rpm. A linear term fits the same data
/// four times worse. The fit is against the water counter, never the flowmeter's *rate*: the
/// counter is a raw pulse total, where the rate carries a 900 ms boxcar in firmware and a centred
/// mean in the viewer, and regressing against it inflates this coefficient by about 17%.
///
/// The structure is measured rather than assumed. Across a 3.2x speed range at a constant
/// ~1.1 bar the implied leak holds at 1.81 mL/s while displacement swings from 2.46 to
/// 7.92 mL/s, so the loss is pressure-driven and not speed-driven.
///
/// **These constants are the GS3's.** The Silvia runs the same FG304 but leaks materially more
/// at the same pressure, so another machine -- or this one after a rebuild -- needs a re-fit
/// rather than a re-use. They are brew-temperature constants: clearance leak scales roughly with
/// 1/viscosity, and water at 93 °C is some 2.7x thinner than the 20 °C the datasheet's curves
/// assume, which is also why the pump never reaches 0.3 mL/rev in service.
///
/// **What this predicts is flow into the group, not pump output.** An earlier version of this
/// comment claimed the opposite -- that the OPV sits between the pump and the meter, so the two
/// are supposed to diverge and the gap is the bleed. That does not survive the way the constants
/// were actually derived: they were fitted against this machine's own flowmeter, so the leakage
/// term absorbs pump clearance leak and whatever the valve bleeds off, together, and the result
/// predicts the quantity the meter measures.
///
/// The recorded shots say so directly. On `v2hfh1e26wta5jvehdwfaxp8g8` the counter's own slope
/// during the fill is 5.74 mL/s against a model of 5.54 -- the model **low** -- and at the plateau
/// 0.755 against 0.818, the model **high**. A bleed between pump and meter would put the model
/// consistently and largely *above* the meter. It does not.
///
/// The practical consequence is that this and `input_flow_rate` are two estimates of one
/// quantity, which is what makes fusing them in `flow_estimator` a like-for-like correction
/// rather than one that would have to model the bleed.
///
/// **Clamped at zero because the model is unphysical below it.** A pressurised line with a
/// stopped pump computes to roughly -7.6 mL/s at 9 bar, and a gear pump cannot flow backwards:
/// the check valve is what the model does not have. Reporting the negative number would put a
/// trace below the axis on every shot during the pressure hold, describing an event that did not
/// happen.
///
/// The *pressure* is clamped before the exponent, which matters more than it looks. The group's
/// transducer is mapped by a bare `linear_range_mapping(0.5, 4.5, ...)` with no clamp of its own,
/// so anything under 0.5 V -- a cold boot, an unplugged sensor -- arrives here negative, and a
/// fractional power of a negative base is NaN.
pub fn pump_flow_rate(pump_rpm: Option<f32>, pressure: Option<f32>) -> Option<f32> {
    let rpm = pump_rpm?;
    let pressure = pressure?;

    let displaced = PUMP_DISPLACEMENT_ML_PER_REV * rpm / 60.0;
    let leaked =
        PUMP_LEAKAGE_COEFFICIENT * pressure.max(0.0).powf(PUMP_LEAKAGE_PRESSURE_EXPONENT);

    Some((displaced - leaked).max(0.0))
}

/// Millilitres displaced per revolution: the FG304's MG304 head, 4 mm gears, taken from the
/// manufacturer's model-number matrix rather than from a fit.
const PUMP_DISPLACEMENT_ML_PER_REV: f32 = 0.300;

/// Internal leakage at one bar, mL/s, scaled by pressure raised to the exponent below.
const PUMP_LEAKAGE_COEFFICIENT: f32 = 1.81;

/// Leakage grows sublinearly with pressure -- transitional rather than laminar flow through the
/// clearances. Fitted; 1.0 fits the same recorded shots four times worse.
const PUMP_LEAKAGE_PRESSURE_EXPONENT: f32 = 0.65;

/// Project a running routine into the status the interfaces read.
///
/// Both elapsed times go out at full precision. Rounding is each renderer's business, and
/// every renderer already asks for one decimal -- the GS3 panel's `Quantity::Time` and the
/// comms frontend's `formatDuration` both do -- so truncating here made them print `12.0`
/// whatever the step had actually run. It also made the times useless as a clock: a live
/// chart places each 1 Hz status at `total_elapsed_time` and draws a step boundary at
/// `total_elapsed_time - step_elapsed_time`, and whole seconds put both up to a second out.
pub fn routine_execution_status<StateT, ConfigT>(
    context: Option<&RoutineExecutionContext<StateT, ConfigT>>,
) -> Option<RoutineExecutionStatus> {
    let context = context?;

    let elapsed = |start: Instant| core::time::Duration::from_micros(start.elapsed().as_micros());

    Some(RoutineExecutionStatus {
        routine_index: context.routine_index,
        current_step: context.current_step.map(|step| step as u32),
        step_elapsed_time: context.step_start_time.map(elapsed),
        total_elapsed_time: context.execution_start_time.map(elapsed),
        resolved_parameters: context.parameters.clone(),
        routine_crc: context.routine_crc,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// No conductivity means no rate, whatever the flow.
    #[test]
    fn extraction_rate_needs_conductivity() {
        assert_eq!(extraction_rate(None, Some(2.0), Some(3.0)), None);
    }

    /// No flow at all means no rate.
    #[test]
    fn extraction_rate_needs_a_flow() {
        assert_eq!(extraction_rate(Some(1.5), None, None), None);
    }

    /// The output flow is preferred when it is available.
    #[test]
    fn extraction_rate_prefers_the_output_flow() {
        assert_eq!(extraction_rate(Some(2.0), Some(3.0), Some(100.0)), Some(6.0));
    }

    /// Without a scale it falls back to the input flow rather than reporting nothing.
    #[test]
    fn extraction_rate_falls_back_to_the_input_flow() {
        assert_eq!(extraction_rate(Some(2.0), None, Some(4.0)), Some(8.0));
    }

    /// A machine with no tacho reports no pump flow, whatever the pressure.
    #[test]
    fn pump_flow_rate_needs_an_rpm() {
        assert_eq!(pump_flow_rate(None, Some(6.0)), None);
    }

    /// The leakage term needs a pressure, so there is no estimate without one.
    #[test]
    fn pump_flow_rate_needs_a_pressure() {
        assert_eq!(pump_flow_rate(Some(1500.0), None), None);
    }

    /// A normal operating point: 1500 rpm against 6 bar.
    ///
    /// 0.300 * 1500/60 = 7.5, less 1.81 * 6^0.65 = 5.800, is 1.700.
    ///
    /// Note how little this moved -- the previous constants gave 1.711 here. Six bar is very
    /// nearly where the old model happened to be right, which is why this test went on passing
    /// while the model was wrong everywhere else. The two tests below are the ones with teeth.
    #[test]
    fn pump_flow_rate_models_a_normal_point() {
        let flow = pump_flow_rate(Some(1500.0), Some(6.0)).expect("both inputs present");
        assert!((flow - 1.6997).abs() < 1e-3, "got {flow}");
    }

    /// Leakage grows *sublinearly* with pressure, which is the substance of this model.
    ///
    /// A linear leak would make the loss at 8 bar four times the loss at 2 bar. This one makes it
    /// `4^0.65`, about 2.46. A revert to the linear form, a mistyped exponent and a sign error all
    /// land outside that, and none of them would disturb the point test above.
    #[test]
    fn pump_flow_rate_leakage_grows_sublinearly_with_pressure() {
        // Fast enough that nothing clamps at either pressure.
        let dry = pump_flow_rate(Some(3000.0), Some(0.0)).expect("both inputs present");
        let at_two = pump_flow_rate(Some(3000.0), Some(2.0)).expect("both inputs present");
        let at_eight = pump_flow_rate(Some(3000.0), Some(8.0)).expect("both inputs present");

        let ratio = (dry - at_eight) / (dry - at_two);
        assert!((ratio - 2.462).abs() < 0.01, "got {ratio}");
        assert!(ratio < 4.0, "a linear leak would give 4.0, got {ratio}");
    }

    /// The model stays within 15% of the flowmeter at two measured operating points.
    ///
    /// Both points are measured, from the 2026-09-13 12:18 shot and the group flush ninety
    /// seconds after it. The previous constants missed by -60% and -19% there, which is what
    /// first showed they were wrong.
    ///
    /// **A band, not a one-sided bound.** This test used to assert `model >= meter`, on the
    /// reasoning that an OPV between the pump and the meter can only remove flow. That reasoning
    /// is wrong -- see the note on [`pump_flow_rate`] -- and the direction is not guaranteed: the
    /// model runs about 4% *below* the counter during a fill and about 8% above at a plateau. An
    /// honest re-fit could land either side of the meter at either point, and should not fail for
    /// it. What would still be a regression is missing by a lot, which is what this catches.
    #[test]
    fn pump_flow_rate_stays_close_to_the_flowmeter() {
        for (rpm, pressure, metered, label) in [
            (1689.0, 8.98, 0.83, "9-bar plateau"),
            (3032.0, 8.46, 7.52, "group flush"),
        ] {
            let modelled = pump_flow_rate(Some(rpm), Some(pressure)).expect("both inputs present");
            let ratio = modelled / metered;
            assert!(
                (0.85..=1.15).contains(&ratio),
                "{label}: modelled {modelled}, meter read {metered}, ratio {ratio}"
            );
        }
    }

    /// A negative pressure reading must not produce NaN.
    ///
    /// The group's transducer is a bare `linear_range_mapping(0.5, 4.5, ...)` with no clamp, so a
    /// cold boot or an unplugged sensor arrives here below zero. A fractional power of a negative
    /// base is NaN, and it would cross the debug wire, the inter-processor link and the shot log
    /// before anyone noticed. Clamping the *input* is what prevents that; relying on
    /// `f32::max(NaN, 0.0)` would work today and break the first time someone rewrites the outer
    /// clamp as a comparison.
    #[test]
    fn pump_flow_rate_survives_a_negative_pressure_reading() {
        let flow = pump_flow_rate(Some(1500.0), Some(-0.05)).expect("both inputs present");
        assert!(!flow.is_nan(), "got {flow}");
        // Treated as no back-pressure, so the full displacement comes through.
        assert!((flow - 7.5).abs() < 1e-3, "got {flow}");
    }

    /// A pressurised line with the pump stopped clamps to zero rather than flowing backwards.
    ///
    /// The unclamped model says -7.55 mL/s here, which is the case the clamp exists for.
    #[test]
    fn pump_flow_rate_clamps_a_stopped_pump_to_zero() {
        assert_eq!(pump_flow_rate(Some(0.0), Some(9.0)), Some(0.0));
    }

    /// With nothing received, there is nothing to extrapolate and no age to report.
    #[test]
    fn an_absent_report_has_no_age() {
        let (status, age) = extrapolate_comms_status(None, None, PeripheralConnectionStatus::new());
        assert!(status.is_none());
        assert!(age.is_none());
    }
}
