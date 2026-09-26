use core::cell::RefCell;
use core::marker::PhantomData;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_sync::watch::Watch;
use trouble_host::prelude::*;
use trouble_host::PacketPool;

use crate::manager::{BleConnectionManagerShared, CONNECTION_WATCHERS};
use crate::types::{ConnectionState, PairingOutcome};

/// The watch a [`DeviceHandle`] waits on. See `BleConnectionManager::connection_changed`.
type ConnectionWatch = Watch<CriticalSectionRawMutex, (), CONNECTION_WATCHERS>;

/// Handle to interact with the connection manager
pub struct ManagerHandle<'a, C: Controller, P: PacketPool> {
    pub(crate) shared: &'a RefCell<BleConnectionManagerShared<'a, P>>,
    /// Raised on every change to which devices want a link.
    ///
    /// The manager's loop keeps one connect outstanding indefinitely, so it has no moment
    /// at which it would re-read the device table on its own; without this, a device
    /// registered while an attempt was in flight would wait behind an accept list that
    /// predates it. See `BleConnectionManager::wanted_changed`.
    pub(crate) wanted_changed: &'a Signal<CriticalSectionRawMutex, ()>,
    /// See `BleConnectionManager::connection_changed`.
    pub(crate) connection_changed: &'a ConnectionWatch,
    pub(crate) _phantom: PhantomData<C>,
}

impl<'a, C: Controller, P: PacketPool> ManagerHandle<'a, C, P> {
    /// Register a device with the connection manager
    ///
    /// Returns a DeviceHandle that can be used to interact with the specific device.
    pub fn register_device(&self, address: BdAddr) -> DeviceHandle<'a, C, P> {
        DeviceHandle {
            address,
            shared: self.shared,
            wanted_changed: self.wanted_changed,
            connection_changed: self.connection_changed,
            _phantom: PhantomData,
        }
    }

    /// Drop a device from the manager entirely: stop maintaining it, disconnect it, and
    /// free its slot in the device table.
    ///
    /// See [`BleConnectionManagerShared::remove_device`] for why the disconnect matters.
    /// Prefer [`DeviceHandle::release`] where a handle is already in scope; this exists
    /// for callers that know an address but never held a handle for it.
    pub fn unregister_device(&self, address: BdAddr) {
        self.shared.borrow_mut().remove_device(address);
        self.wanted_changed.signal(());
    }

    /// Every address currently in the device table, for auditing against the caller's
    /// own idea of what it has registered. See
    /// [`BleConnectionManagerShared::registered_addresses`].
    pub fn registered_addresses(&self) -> heapless::Vec<BdAddr, 8> {
        self.shared.borrow().registered_addresses()
    }
}

impl<'a, C: Controller, P: PacketPool> Clone for ManagerHandle<'a, C, P> {
    fn clone(&self) -> Self {
        Self {
            shared: self.shared,
            wanted_changed: self.wanted_changed,
            connection_changed: self.connection_changed,
            _phantom: PhantomData,
        }
    }
}

/// Handle for a specific BLE device
pub struct DeviceHandle<'a, C: Controller, P: PacketPool> {
    pub(crate) address: BdAddr,
    pub(crate) shared: &'a RefCell<BleConnectionManagerShared<'a, P>>,
    /// See [`ManagerHandle::wanted_changed`].
    pub(crate) wanted_changed: &'a Signal<CriticalSectionRawMutex, ()>,
    /// See `BleConnectionManager::connection_changed`.
    pub(crate) connection_changed: &'a ConnectionWatch,
    pub(crate) _phantom: PhantomData<C>,
}

impl<'a, C: Controller, P: PacketPool> DeviceHandle<'a, C, P> {
    /// Set whether the connection manager should maintain a connection to this device
    ///
    /// When set to `true`, the manager will:
    /// - Attempt to connect when the device is discovered/available
    /// - Automatically reconnect if the connection is lost
    pub async fn set_maintain_connection(&self, maintain: bool) {
        {
            let mut shared = self.shared.borrow_mut();
            shared.set_maintain_connection(self.address, maintain);
        }
        // Scoped above, so the borrow is released before the manager's loop wakes: it takes
        // the same `RefCell` the moment it is signalled, and a `Signal` wakes its waiter
        // synchronously.
        self.wanted_changed.signal(());
    }

    /// Undo the registration: stop maintaining this device, drop its link, and free its
    /// slot in the manager's device table.
    ///
    /// See [`BleConnectionManagerShared::remove_device`] for why this disconnects rather
    /// than merely clearing the flag, and why leaving the entry behind is not harmless.
    ///
    /// A plain `fn`, unlike its `set_maintain_connection` sibling above, which is `async`
    /// without ever awaiting. That distinction is worth keeping: a caller tearing a
    /// device down in response to a cancelled future has no await point to spend, and the
    /// `RefCell` borrow here is confined to the call, so it cannot overlap the manager's
    /// own `borrow_mut` across a yield.
    pub fn release(&self) {
        self.shared.borrow_mut().remove_device(self.address);
        self.wanted_changed.signal(());
    }

    /// Get the current connection state for this device
    pub async fn get_connection_state(&self) -> ConnectionState {
        let shared = self.shared.borrow();
        shared.get_connection_state(self.address)
    }

    /// Check if this device is currently connected
    pub async fn is_connected(&self) -> bool {
        self.get_connection_state().await == ConnectionState::Connected
    }

    /// Block until this device has a link, however long that takes.
    ///
    /// Replaces the 1 Hz `is_connected` poll each slot task used to run while its
    /// peripheral was down. That poll was harmless in isolation -- it touches no radio --
    /// but it added up to a second on top of every reconnect, which was invisible next to
    /// the ten-second connect attempts it waited behind and is not invisible next to what
    /// replaced them.
    ///
    /// Level-checked on every wake rather than driven by an event carrying an address.
    /// One `Watch` therefore serves every slot: a wake meant for another device costs one
    /// re-read and nothing else, and no waiter can miss an edge that arrived while it was
    /// not looking, which is the failure mode a per-device event queue would have.
    ///
    /// Returns immediately if the device is already connected.
    pub async fn wait_until_connected(&self) {
        // Taken before the first check, so a connection established between the check and
        // the subscription cannot be missed.
        let mut receiver = self
            .connection_changed
            .receiver()
            .expect("the connection watch is sized for every slot");
        loop {
            if self.is_connected().await {
                return;
            }
            receiver.changed().await;
        }
    }

    /// Wait for pairing on the current link to finish; `None` if the link drops first.
    ///
    /// The only route to a pairing result. The manager is the one reader of every link's
    /// events -- see `BleConnectionManager::run_link_events` -- so a driver that read
    /// `Connection::next` itself would be racing it for them.
    ///
    /// Returns at once if the outcome is already in, which after a bonded reconnect it
    /// often is: the peer re-encrypts on connect. Level-checked on every wake, like
    /// [`Self::wait_until_connected`], and for the same reason.
    pub async fn pairing_outcome(&self) -> Option<PairingOutcome> {
        let mut receiver = self
            .connection_changed
            .receiver()
            .expect("the connection watch is sized for every slot");
        loop {
            {
                let mut shared = self.shared.borrow_mut();
                if let Some(outcome) = shared.take_pairing(self.address) {
                    return Some(outcome);
                }
                if shared.get_connection_state(self.address) != ConnectionState::Connected {
                    return None;
                }
            }
            receiver.changed().await;
        }
    }

    /// Get the BLE address of this device
    pub fn address(&self) -> BdAddr {
        self.address
    }

    /// Execute a synchronous operation with the connection for this device
    ///
    /// The provided closure is called with a reference to the Connection if the device is connected.
    /// Returns `Ok(result)` if connected and operation succeeds, `Err(())` if not connected.
    ///
    /// Note: The closure must be synchronous. For async GATT operations, use `clone_connection()`
    /// to get an owned Connection that can be used across await points.
    pub fn with_connection<F, R>(&self, f: F) -> Result<R, ()>
    where
        F: FnOnce(&Connection<'a, P>) -> R,
    {
        let shared = self.shared.borrow();
        match shared.get_connection(self.address) {
            Some(conn) => Ok(f(conn)),
            None => Err(()),
        }
    }

    /// Clone the connection for this device
    ///
    /// Returns a cloned Connection if the device is currently connected, or None if not connected.
    /// The cloned Connection can be used for async GATT operations without holding RefCell borrows.
    ///
    /// Connection implements Clone with reference counting, so cloning is safe and efficient.
    pub fn clone_connection(&self) -> Option<Connection<'a, P>> {
        let shared = self.shared.borrow();
        shared.get_connection(self.address).cloned()
    }
}

impl<'a, C: Controller, P: PacketPool> Clone for DeviceHandle<'a, C, P> {
    fn clone(&self) -> Self {
        Self {
            address: self.address,
            shared: self.shared,
            wanted_changed: self.wanted_changed,
            connection_changed: self.connection_changed,
            _phantom: PhantomData,
        }
    }
}
