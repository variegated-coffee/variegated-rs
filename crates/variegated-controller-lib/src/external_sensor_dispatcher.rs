use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Sender;
use variegated_controller_types::{
    BelkaUpdate, BluetoothScaleUpdate, ExternalPeripheralSensorReading, PeripheralId,
};

/// Trait for dispatching external sensor readings to device-specific handlers.
///
/// Implementations of this trait receive sensor readings and connection status
/// updates from the comms layer and dispatch them to the appropriate device
/// controllers (e.g., BelkaDevice).
pub trait ExternalSensorDispatcher: Send + Sync {
    /// Dispatch a sensor reading to the appropriate handler.
    fn dispatch_reading(&self, reading: &ExternalPeripheralSensorReading);

    /// Dispatch a connection status change to the appropriate handler.
    fn dispatch_connection_status(&self, peripheral_id: PeripheralId, connected: bool);
}

/// A dispatcher for a machine with no externally-driven sensors.
///
/// `esp_transceiver_main` is generic over the dispatcher and takes an `Option` of one, but
/// a type still has to be named for the `None` -- so a board with nothing to dispatch to
/// needs a type that does nothing. Every such board would otherwise declare its own, and
/// one already had.
pub struct NoopDispatcher;

impl ExternalSensorDispatcher for NoopDispatcher {
    fn dispatch_reading(&self, _reading: &ExternalPeripheralSensorReading) {}
    fn dispatch_connection_status(&self, _peripheral_id: PeripheralId, _connected: bool) {}
}

/// Routes readings and connection changes from the comms processor to whichever
/// comms-fed devices a machine has.
///
/// The comms layer registers exactly one `&'static dyn ExternalSensorDispatcher` and hands
/// it *every* reading, regardless of id, so the id filtering has to happen here. Each
/// device gets its own channel and its own id; a reading matching neither is dropped,
/// which is what happens to anything the comms processor forwards for a peripheral this
/// machine does not know about.
///
/// # Why `Option` arms rather than a per-machine type
///
/// This began as a private struct in the GS3's `main.rs` with `#[cfg]`-gated fields, and
/// the Silvia was about to grow a second copy of it. `Option` says the same thing at
/// runtime that the `#[cfg]`s said at compile time -- a machine without a Belka Portal
/// passes `None` -- while leaving one type with one shape, which is what makes the routing
/// testable at all. The arms are named rather than a list because they carry different
/// message types, and the type of the channel a sender is wired to is what stops the two
/// devices being crossed.
pub struct CommsDeviceDispatcher {
    /// The group's Bluetooth scale, if this machine has one.
    pub scale: Option<(
        PeripheralId,
        Sender<'static, CriticalSectionRawMutex, BluetoothScaleUpdate, 10>,
    )>,
    /// The brew sensor -- today the Belka Portal -- if this machine has one.
    pub brew_sensor: Option<(
        PeripheralId,
        Sender<'static, CriticalSectionRawMutex, BelkaUpdate, 10>,
    )>,
}

impl ExternalSensorDispatcher for CommsDeviceDispatcher {
    fn dispatch_reading(&self, reading: &ExternalPeripheralSensorReading) {
        if let Some((id, sender)) = &self.brew_sensor {
            if reading.id == *id {
                let _ = sender.try_send(BelkaUpdate::Reading(reading.clone()));
                return;
            }
        }

        if let Some((id, sender)) = &self.scale {
            if reading.id == *id {
                // `try_send`, so a full channel drops one weight rather than blocking the
                // UART reader this runs on. A scale notifies far faster than the Belka
                // Portal, and the next weight supersedes this one within ~100 ms.
                let _ = sender.try_send(BluetoothScaleUpdate::Reading(reading.clone()));
            }
        }
    }

    fn dispatch_connection_status(&self, peripheral_id: PeripheralId, connected: bool) {
        if let Some((id, sender)) = &self.brew_sensor {
            if peripheral_id == *id {
                let _ = sender.try_send(BelkaUpdate::ConnectionChanged(connected));
                return;
            }
        }

        if let Some((id, sender)) = &self.scale {
            if peripheral_id == *id {
                let _ = sender.try_send(BluetoothScaleUpdate::ConnectionChanged(connected));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::boxed::Box;
    use embassy_sync::channel::Channel;

    const SCALE_ID: PeripheralId = 0xB5C0;
    const PORTAL_ID: PeripheralId = 0xB1CA;

    type ScaleChannel = Channel<CriticalSectionRawMutex, BluetoothScaleUpdate, 10>;
    type PortalChannel = Channel<CriticalSectionRawMutex, BelkaUpdate, 10>;

    /// Both channels have to outlive the dispatcher's `'static` senders, and a test that
    /// leaks them is simpler than one that threads a lifetime through. Each call leaks two
    /// channels; there are a handful of tests.
    fn channels() -> (&'static ScaleChannel, &'static PortalChannel) {
        let scale: &'static ScaleChannel = Box::leak(Box::new(Channel::new()));
        let portal: &'static PortalChannel = Box::leak(Box::new(Channel::new()));
        (scale, portal)
    }

    fn both_arms() -> (CommsDeviceDispatcher, &'static ScaleChannel, &'static PortalChannel) {
        let (scale, portal) = channels();
        let dispatcher = CommsDeviceDispatcher {
            scale: Some((SCALE_ID, scale.sender())),
            brew_sensor: Some((PORTAL_ID, portal.sender())),
        };
        (dispatcher, scale, portal)
    }

    fn reading(id: PeripheralId, value: f32) -> ExternalPeripheralSensorReading {
        ExternalPeripheralSensorReading {
            id,
            endpoint: 0,
            value,
        }
    }

    #[test]
    fn a_scale_reading_reaches_the_scale_and_not_the_portal() {
        let (dispatcher, scale, portal) = both_arms();

        dispatcher.dispatch_reading(&reading(SCALE_ID, 18.5));

        match scale.try_receive() {
            Ok(BluetoothScaleUpdate::Reading(r)) => {
                assert_eq!(r.id, SCALE_ID);
                assert_eq!(r.value, 18.5);
            }
            other => panic!("expected a scale reading, got {:?}", other.is_ok()),
        }
        assert!(portal.try_receive().is_err(), "the portal arm was written to");
    }

    #[test]
    fn a_portal_reading_reaches_the_portal_and_not_the_scale() {
        let (dispatcher, scale, portal) = both_arms();

        dispatcher.dispatch_reading(&reading(PORTAL_ID, 1.2));

        match portal.try_receive() {
            Ok(BelkaUpdate::Reading(r)) => assert_eq!(r.id, PORTAL_ID),
            other => panic!("expected a portal reading, got {:?}", other.is_ok()),
        }
        assert!(scale.try_receive().is_err(), "the scale arm was written to");
    }

    /// The case that happens in the field: the comms processor forwards a reading for a
    /// peripheral this machine has no arm for. It has to be dropped, not routed to
    /// whichever arm happens to be first.
    #[test]
    fn a_reading_for_an_unknown_peripheral_is_dropped() {
        let (dispatcher, scale, portal) = both_arms();

        dispatcher.dispatch_reading(&reading(0xBA1D, 3.0));
        dispatcher.dispatch_connection_status(0xBA1D, true);

        assert!(scale.try_receive().is_err());
        assert!(portal.try_receive().is_err());
    }

    /// The Silvia's shape: a scale and no brew sensor. A reading addressed to the absent
    /// arm's usual id must not fall through to the scale.
    #[test]
    fn an_absent_arm_is_never_consulted() {
        let (scale, _portal) = channels();
        let dispatcher = CommsDeviceDispatcher {
            scale: Some((SCALE_ID, scale.sender())),
            brew_sensor: None,
        };

        dispatcher.dispatch_reading(&reading(PORTAL_ID, 1.2));
        assert!(scale.try_receive().is_err(), "a portal reading reached the scale");

        dispatcher.dispatch_reading(&reading(SCALE_ID, 18.5));
        assert!(scale.try_receive().is_ok(), "the scale arm stopped working");
    }

    /// A machine with neither, which is what `NoopDispatcher` covers today -- but the
    /// struct has to survive it rather than panicking on an `unwrap`.
    #[test]
    fn a_dispatcher_with_no_arms_drops_everything() {
        let dispatcher = CommsDeviceDispatcher {
            scale: None,
            brew_sensor: None,
        };

        dispatcher.dispatch_reading(&reading(SCALE_ID, 18.5));
        dispatcher.dispatch_connection_status(PORTAL_ID, false);
    }

    /// The reason both sends are `try_send`. This runs on the UART reader; blocking here
    /// would stall every other message on the link behind one slow consumer.
    #[test]
    fn a_full_channel_drops_rather_than_blocking() {
        let (dispatcher, scale, _portal) = both_arms();

        // Capacity is 10; send eleven.
        for i in 0..11 {
            dispatcher.dispatch_reading(&reading(SCALE_ID, i as f32));
        }

        let mut received = 0;
        while scale.try_receive().is_ok() {
            received += 1;
        }
        assert_eq!(received, 10, "the eleventh reading should have been dropped");
    }

    #[test]
    fn connection_status_routes_on_the_same_ids() {
        let (dispatcher, scale, portal) = both_arms();

        dispatcher.dispatch_connection_status(SCALE_ID, true);
        dispatcher.dispatch_connection_status(PORTAL_ID, false);

        assert!(matches!(
            scale.try_receive(),
            Ok(BluetoothScaleUpdate::ConnectionChanged(true))
        ));
        assert!(matches!(
            portal.try_receive(),
            Ok(BelkaUpdate::ConnectionChanged(false))
        ));
    }
}
