//! The parts of assembling a `Status` that are the same on both machines.
//!
//! `send_status` itself is not shared and should not be: what a machine reports about its
//! boilers, its tap and its wand is the machine. These are the pieces underneath that were
//! written twice regardless -- extrapolating the comms processor's clock, deriving extraction
//! rate, and projecting a running routine.

use embassy_time::Instant;
use heapless::index_map::FnvIndexMap;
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
/// A gear pump displaces a fixed volume per revolution, and leaks internally at a rate that
/// grows with the pressure it is working against. Both constants were fitted to this machine:
/// **0.241 mL per revolution** of displacement, and **0.719 mL/s per bar** of leakage. The rpm
/// is divided by 60 because the tacho reports revolutions per *minute* and every flow in this
/// codebase is mL/s.
///
/// This is a model, not a measurement -- which is the whole reason it is worth plotting against
/// the flowmeter's reading rather than instead of it. The two agree at steady state and part
/// company during a pressure ramp, and where they part is where the model is wrong.
///
/// **Clamped at zero because the model is unphysical below it.** Subtracting a leakage term
/// that depends only on pressure means a pressurised line with a stopped pump computes to
/// roughly -6.5 mL/s at 9 bar, and a gear pump cannot flow backwards: the check valve is what
/// the model does not have. Reporting the negative number would put a trace below the axis on
/// every shot during the pressure hold, describing an event that did not happen.
pub fn pump_flow_rate(pump_rpm: Option<f32>, pressure: Option<f32>) -> Option<f32> {
    let rpm = pump_rpm?;
    let pressure = pressure?;
    Some((0.241 * rpm / 60.0 - 0.719 * pressure).max(0.0))
}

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
    /// 0.241 * 1500/60 = 6.025, less 0.719 * 6 = 4.314, is 1.711.
    #[test]
    fn pump_flow_rate_models_a_normal_point() {
        let flow = pump_flow_rate(Some(1500.0), Some(6.0)).expect("both inputs present");
        assert!((flow - 1.711).abs() < 1e-4, "got {flow}");
    }

    /// A pressurised line with the pump stopped clamps to zero rather than flowing backwards.
    ///
    /// The unclamped model says -6.471 mL/s here, which is the case the clamp exists for.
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
