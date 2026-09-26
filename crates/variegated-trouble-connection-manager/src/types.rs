/// Events sent from the connection manager to device handles (future use)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DeviceEvent {
    /// Device has successfully connected
    Connected,
    /// Device has disconnected
    Disconnected,
    /// Connection attempt failed
    ConnectionFailed,
}

/// What pairing on the current link came to.
///
/// Held as *state* on the device, not sent as a message, because of when it arrives. A
/// bonded peer re-encrypts the moment it connects, often before the driver that cares has
/// even looked at the link, and a broadcast nobody was yet subscribed to would be lost --
/// leaving the driver waiting out its pairing timeout on a link that had long since
/// encrypted. Stored, it waits for whoever asks; cleared when the link goes, it can never
/// be mistaken for the outcome of the next one.
pub enum PairingOutcome {
    Complete {
        security_level: trouble_host::prelude::SecurityLevel,
        /// `None` when no *new* bond was created, which includes a bonded reconnect.
        bond: Option<trouble_host::prelude::BondInformation>,
    },
    Failed,
}

/// Connection state for a device
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ConnectionState {
    /// Device is not connected
    Disconnected,
    /// Device is currently connected
    Connected,
    /// Connection is in progress
    Connecting,
}
