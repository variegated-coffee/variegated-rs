use core::cell::RefCell;
use embassy_time::{Duration, Timer};
use heapless::Vec;
use heapless::index_map::FnvIndexMap;
use trouble_host::prelude::*;
use trouble_host::PacketPool;
use bt_hci::controller::ControllerCmdSync;
use bt_hci::cmd::le::{LeSetScanParams, LeSetScanEnable};

use embassy_futures::select::{select, select4, select_array, Either, Either4};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_sync::watch::Watch;

use crate::handle::ManagerHandle;
use crate::types::{ConnectionState, PairingOutcome};

/// A request to stop maintaining connections for a moment and look for new devices.
#[derive(Clone, Copy)]
pub struct ScanRequest {
    pub duration: Duration,
    /// Whether to solicit scan responses.
    ///
    /// **True for discovery.** Most peripherals put their name in the scan response
    /// rather than the advertisement, so a passive scan finds devices that are all
    /// address and no label -- useless for a list a human has to pick from. The cost is
    /// that the radio transmits, which is why the connection loop's own scans (below)
    /// stay passive.
    pub active: bool,
}

/// What a scan reports to, so the manager does not have to know how results are carried.
///
/// Reports themselves never come through here: they arrive at the host's `EventHandler`,
/// which is driven by a different task entirely. This is only the bracket, which is what
/// lets the handler tell "a device seen during the scan the user asked for" from "a
/// device seen incidentally while connecting".
pub trait ScanSink {
    fn begin(&self);
    /// `started` distinguishes a scan that ran and saw nothing from one the controller
    /// refused to start.
    ///
    /// Without it the two are indistinguishable from outside -- both end with an empty
    /// list -- and they call for opposite responses: one means the device is not
    /// advertising, the other means the radio never looked.
    fn end(&self, started: bool);
    /// Called once per failed start attempt, with the host error where there is one.
    ///
    /// Exists because this crate logs through `defmt` directly and the firmware's debug
    /// transports do not carry that, so a refusal reached the operator as silence. The
    /// HCI status is the whole diagnosis here -- `CommandDisallowed` means something
    /// still holds the accept list, anything else means this is not the race we think it
    /// is -- and guessing at it from the outside has already cost two flash cycles.
    ///
    /// `None` when the failure came from the controller's own error type, which has no
    /// `defmt::Format` bound available here.
    fn attempt_failed(&self, error: Option<&trouble_host::Error>);

    // -- Connect lifecycle ---------------------------------------------------------
    //
    // Not scanning, despite the trait's name, and kept here rather than in a second
    // trait because there is exactly one thing on the other end of both and `run` takes
    // one `sink`. They exist for the same reason `attempt_failed` does: this crate logs
    // with raw `defmt`, which the firmware's debug transports do not carry, so every
    // outcome below currently reaches the operator as silence.
    //
    // **Deliberately without default bodies.** One implementor exists, and a hook that
    // can be silently left unimplemented is a hook that will be, at which point a metric
    // reads a flat zero and gets believed.

    /// This address has been entered into the accept list of an attempt about to start.
    ///
    /// Called once per device, not once per attempt: a single `LE Create Connection` now
    /// covers every device waiting for a link. There is no queue wait to report, because
    /// there is no queue -- that was the point of the change.
    fn connect_attempt(&self, address: BdAddr);

    /// A link came up, `waited` after the device first wanted one.
    ///
    /// The measurement the loop is judged on, and it deliberately starts from when the
    /// device joined the wanted set rather than from when the current attempt was issued:
    /// an attempt re-issued because some *other* slot changed must not reset this one's
    /// clock, or the number flatters itself exactly when the loop is busiest.
    fn connected(&self, address: BdAddr, waited: Duration);

    /// The outstanding connect was cancelled so a new accept list could be programmed.
    ///
    /// Not a failure -- it is how a newly registered device gets waited for. It is counted
    /// because it is not free: the re-issue has to clear the controller's accept list,
    /// which is refused until the cancellation lands, so a high rate here is what shows up
    /// as [`Self::attempt_failed`].
    fn connect_restarted(&self);

    /// The host returned an error from the attempt.
    ///
    /// There is no timeout counterpart any more. An attempt that is merely waiting is
    /// working -- the controller is listening -- so the only way a connect ends without a
    /// link is that something refused it.
    fn connect_error(&self, address: BdAddr);

    /// A scan request arrived mid-attempt and the attempt was dropped for it.
    ///
    /// Less costly than it was: an abandoned attempt no longer starts a two-second
    /// cooldown, so the connect resumes as soon as the scan finishes rather than being
    /// starved by a stream of requests.
    fn connect_abandoned(&self, address: BdAddr);
}

/// How long the controller listens for advertisements in each scan pass.
///
/// This is the number that matters to Wi-Fi, not the duty cycle. An ESP32-C6 has one
/// 2.4 GHz antenna, so a scan window is a stretch of time the Wi-Fi side cannot
/// transmit or receive in -- and a *single* blackout longer than a round trip is enough
/// to cost a TCP retransmit and put the connection on the RTO ladder, which is measured
/// in seconds. Shortening the window shortens the worst thing that can happen to a
/// connection, independently of how often it happens.
///
/// 150 ms is chosen to stay comfortably above a connectable advertising interval, which
/// for a scale announcing itself after power-on is typically 20-100 ms. A window at
/// least one advertising interval long catches the device on its first pass; a shorter
/// one turns discovery into a coin flip repeated every [`SCAN_INTERVAL`]. If a scale
/// ever turns out to advertise more slowly than this, discovery degrades gracefully
/// (more passes needed) and this is the number to raise.
const SCAN_WINDOW: Duration = Duration::from_millis(150);

/// How often a scan pass starts.
///
/// Together with [`SCAN_WINDOW`] this is a 7.5% duty cycle, down from the 20% that
/// `400ms / 2s` gave. The machine is powered continuously while the scales are on for
/// seconds at a time, so the absent-device case is not an edge case -- it is what this
/// loop does essentially always, and it should be quiet.
///
/// The budget it is sized against is discovery within 5-10 s of a scale being switched
/// on. This is now very nearly the *whole* of that budget rather than one term in it: the
/// connect is left outstanding, so a device that powers on is caught by the first pass
/// that overlaps its advertising, giving a worst case of about one interval and a typical
/// case of half of one.
///
/// It used to share the budget with a two-second cooldown and a ten-second per-attempt
/// timeout that could hide several times this behind it, which is why the figure quoted
/// here never matched what the machine did. Re-measure before deciding this needs to
/// change: with one attempt now serving every device, there is more headroom here than
/// there has ever been, not less.
const SCAN_INTERVAL: Duration = Duration::from_secs(2);

/// Listen window for a user-initiated discovery scan.
///
/// # These are not the times they look like -- read this before changing them
///
/// `LeSetScanParams` and `LeCreateConn` take their scan interval and window as
/// `bt_hci::param::Duration<10_000>`, so trouble-host's `bt_hci_duration` divides what it
/// is given by 10 000 µs to get the raw HCI value. The Bluetooth spec defines that field
/// in units of **0.625 ms**. So the number reaching the air is *sixteen times shorter*
/// than the `Duration` written here, and what actually has to be legal is the raw value:
/// the spec requires `0x0004..=0x4000`, and window must not exceed interval.
///
/// Getting that wrong is not a subtle degradation. 30 ms here divides to a raw 3, which
/// is below the minimum, and the controller rejects the whole command with
/// `Invalid HCI Command Parameters` -- no scan at all, which is exactly what happened.
///
/// So, concretely:
///
/// | written here | raw HCI | on air |
/// |---|---|---|
/// | window 300 ms | 30 | 18.75 ms |
/// | interval 1000 ms | 100 | 62.5 ms |
///
/// # Why this regime
///
/// Different from [`SCAN_WINDOW`] above, deliberately. That one is sized for a background
/// loop that runs forever and must not starve Wi-Fi; this one runs for a few seconds
/// because somebody is standing at the machine waiting for their scale to appear, so it
/// buys discovery latency with airtime it only spends briefly.
///
/// The ratio -- 30% duty cycle -- is what matters and is unaffected by the unit
/// confusion above. That is heavy for a single-antenna radio also carrying Wi-Fi and the
/// live links to the peripherals themselves, since the ACAIA driver drops its connection
/// after a couple of missed heartbeats. Hence the caller's time box and the application
/// processor refusing a scan outright while a shot is running. If a connected scale turns
/// out not to survive a scan, widen the interval here first.
const DISCOVERY_SCAN_WINDOW: Duration = Duration::from_millis(300);
/// See [`DISCOVERY_SCAN_WINDOW`] -- in particular the note that this is not 1 s on air.
const DISCOVERY_SCAN_INTERVAL: Duration = Duration::from_millis(1000);

/// How many times to try starting a scan before giving up, and how long to wait between.
///
/// Together about a second, which is generously more than one HCI round trip -- the thing
/// actually being waited for is a `LeCreateConnCancel` reaching the controller and being
/// acknowledged. See the retry loop in `run_scan` for why this is a retry rather than a
/// delay.
const SCAN_START_ATTEMPTS: usize = 5;
/// See [`SCAN_START_ATTEMPTS`].
const SCAN_START_RETRY_INTERVAL: Duration = Duration::from_millis(200);

/// How much of the controller's filter accept list this loop is willing to use.
///
/// The whole design rests on one `LE Create Connection` covering *every* device that wants
/// connecting, so the accept list is the thing that caps how many peripherals can be waited
/// for at once. The ESP32-C6 controller advertises `whitelist_size: 12`
/// (`esp-radio-fork/src/ble/os_adapter_esp32c6.rs`), and each device costs **two** entries
/// because its address is offered under both kinds -- so this supports six devices, against
/// a firmware limit of four (`MAX_BLUETOOTH_PERIPHERALS`) and a device table of eight.
///
/// The table being larger than this is deliberate rather than an oversight: registering a
/// seventh device is a caller bug that [`BleConnectionManagerShared::set_maintain_connection`]
/// already reports, and silently connecting to some arbitrary six of them would hide it.
/// Overflow here is logged for the same reason.
const MAX_ACCEPT_LIST_ENTRIES: usize = 12;

/// How often the loop looks up to notice a dropped link -- both from a pending connect and
/// while parked with every wanted device connected.
///
/// This is *not* a retry interval and nothing is re-issued when it fires -- the outstanding
/// connect survives the tick untouched unless the set of wanted devices actually changed.
/// It exists only because a disconnect is discovered by polling `Connection::is_connected`
/// rather than by an event, so something has to look.
///
/// The parked case is the one that was missing. With every device connected the loop used
/// to wait on signals alone, so a link that dropped was never swept, never re-listed and
/// never reconnected, and `connection_changed` never fired for the slot waiting on it.
///
/// Keep it short: this is the delay between a peripheral dropping and the loop starting to
/// listen for it again, and it is now one of the few remaining fixed costs on the reconnect
/// path.
const HOUSEKEEPING_INTERVAL: Duration = Duration::from_millis(1000);

/// How long to wait before re-issuing a connect the controller refused.
///
/// Same reasoning as [`SCAN_START_RETRY_INTERVAL`], and for very nearly the same race.
/// `Central::connect` opens by calling `set_accept_filter`, which issues
/// `LE Clear Filter Accept List` -- Command Disallowed while a previous `LE Create
/// Connection` is still outstanding. Re-issuing after a set change drops the old future,
/// which queues `LeCreateConnCancel`, but completion is asynchronous and cannot be awaited
/// from here (`CommandState::wait_idle` is private to trouble-host).
///
/// Only the *error* path pays this. A connect that is merely waiting for a device to
/// appear is never retried, because there is nothing to retry -- it is already listening.
const CONNECT_RETRY_INTERVAL: Duration = Duration::from_millis(200);

/// How many tasks may wait on [`BleConnectionManager::connection_changed`] at once.
///
/// One per slot task that can be blocked waiting for its peripheral, plus headroom: four
/// scale/input slots, the Belka Portal loop, and the operator-forced reconnect. Exhausting
/// these is a wiring bug rather than a runtime condition, so
/// [`crate::DeviceHandle::wait_until_connected`] panics rather than degrading to a poll --
/// a slot that quietly went back to polling would be invisible.
pub(crate) const CONNECTION_WATCHERS: usize = 8;

/// The next event on one link, or never, for a slot of [`BleConnectionManager::run_link_events`]'s
/// fixed-size array that has no link in it.
///
/// Every element of a `select_array` must be the same future type, which is what this
/// buys: an empty slot and a live one are the same `async fn`.
async fn next_link_event<P: PacketPool>(
    link: Option<&(BdAddr, Connection<'_, P>)>,
) -> ConnectionEvent {
    match link {
        Some((_, conn)) => conn.next().await,
        None => core::future::pending().await,
    }
}

/// State for a single managed device
pub(crate) struct DeviceState<'a, P: PacketPool> {
    address: BdAddr,
    maintain_connection: bool,
    connection: Option<Connection<'a, P>>,
    state: ConnectionState,
    /// When this device first wanted a link it does not have.
    ///
    /// Set on the first attempt that lists it and left alone by subsequent ones, so that an
    /// attempt re-issued on another slot's behalf does not reset it. Cleared when the link
    /// is established, which is also when it is reported.
    wanted_since: Option<embassy_time::Instant>,
    /// What pairing on the current link came to, until a driver takes it.
    ///
    /// Written by [`BleConnectionManager::run_link_events`], cleared whenever the link is
    /// stored or dropped. See [`PairingOutcome`] for why this is state and not a message.
    pairing: Option<PairingOutcome>,
}

/// Shared state accessed by handles (no Central here!)
pub struct BleConnectionManagerShared<'a, P: PacketPool> {
    devices: FnvIndexMap<BdAddr, DeviceState<'a, P>, 8>,
}

impl<'a, P: PacketPool> BleConnectionManagerShared<'a, P> {
    fn new() -> Self {
        Self {
            devices: FnvIndexMap::new(),
        }
    }

    /// Set maintain connection flag for a device
    pub(crate) fn set_maintain_connection(&mut self, address: BdAddr, maintain: bool) {
        if let Some(state) = self.devices.get_mut(&address) {
            defmt::info!("Set maintain_connection={} for device {}", maintain, address);
            state.maintain_connection = maintain;
        } else if maintain {
            // Auto-register device if setting maintain_connection to true
            defmt::info!("Auto-registering device {} with maintain_connection=true", address);
            let state = DeviceState {
                address,
                maintain_connection: true,
                connection: None,
                state: ConnectionState::Disconnected,
                wanted_since: None,
                pairing: None,
            };
            // Capacity is a const generic on a heapless map, so this is the one failure
            // the caller cannot see coming and cannot recover from. It used to be
            // `let _ =`, which meant a full map turned `set_maintain_connection(_, true)`
            // into a silent no-op: the device is never connected, never reported, and
            // nothing anywhere says why. Registering more devices than the map holds is
            // a caller bug, so say so rather than hiding it.
            if self.devices.insert(address, state).is_err() {
                defmt::error!(
                    "Device table full ({} entries); refusing to register {}",
                    self.devices.len(),
                    address
                );
            }
        }
    }

    /// Stop maintaining a device, drop its link, and free its slot in the table.
    ///
    /// The counterpart to the auto-registration in [`Self::set_maintain_connection`].
    /// Without it the table is append-only: clearing `maintain_connection` leaves the
    /// entry in place forever, so a user re-pairing a peripheral a handful of times
    /// exhausts the eight slots and every subsequent registration fails.
    ///
    /// **The `disconnect` is not optional.** Dropping the stored [`Connection`] only
    /// releases one refcount; the controller keeps the ACL link up until supervision
    /// timeout, which is seconds to tens of seconds. For that whole window the
    /// peripheral still believes it is connected, and a `connect` for the same address
    /// -- exactly what happens when a slot is reassigned to a device that was just
    /// released -- collides with a link that is nominally still alive.
    ///
    /// Synchronous, deliberately. `Connection::disconnect` only queues a request for the
    /// control runner to service, so there is nothing to await, and callers need to be
    /// able to run this during a cancellation teardown where they cannot.
    pub(crate) fn remove_device(&mut self, address: BdAddr) {
        if let Some(state) = self.devices.get_mut(&address) {
            defmt::info!("Removing device {} from the table", address);
            state.maintain_connection = false;
            if let Some(connection) = state.connection.take() {
                connection.disconnect();
            }
        }
        let _ = self.devices.remove(&address);
    }

    /// Every address currently in the table, connected or not.
    ///
    /// For auditing only: a caller that tracks which devices it has registered can
    /// compare against this and report a discrepancy. Deliberately not paired with a
    /// "remove everything unclaimed" helper -- an orphan here means some caller failed
    /// to release what it registered, and collecting it silently would hide that bug
    /// while leaving its cause in place.
    pub(crate) fn registered_addresses(&self) -> Vec<BdAddr, 8> {
        let mut addrs = Vec::new();
        for address in self.devices.keys() {
            let _ = addrs.push(*address);
        }
        addrs
    }

    /// Get connection state for a device
    ///
    /// Asks the stored link rather than trusting `state` alone. `state` only changes when
    /// [`Self::sweep_disconnected`] runs, so between a drop and the next sweep it still
    /// reads `Connected` -- and a slot task that believes that hands the dead link to a
    /// fresh GATT client, whose task returns at once, and loops back to ask again without
    /// ever yielding. That spin starved the executor and crashed the comms MCU.
    pub(crate) fn get_connection_state(&self, address: BdAddr) -> ConnectionState {
        match self.devices.get(&address) {
            Some(state) => match &state.connection {
                Some(conn) if !conn.is_connected() => ConnectionState::Disconnected,
                _ => state.state,
            },
            None => ConnectionState::Disconnected,
        }
    }

    /// Get a reference to the connection for a device
    pub(crate) fn get_connection(&self, address: BdAddr) -> Option<&Connection<'a, P>> {
        self.devices
            .get(&address)
            .and_then(|state| state.connection.as_ref())
    }

    /// Every address that wants a link and does not have one.
    ///
    /// Deliberately *not* filtered on [`ConnectionState::Connecting`], the way the old
    /// per-device loop was. There is now one attempt covering all of these at once, so
    /// "connecting" is a property of the whole set rather than of an individual device,
    /// and excluding them here would empty the list the moment the attempt started.
    pub(crate) fn wanted_addresses(&self) -> Vec<BdAddr, 8> {
        let mut addrs = Vec::new();
        for (address, state) in self.devices.iter() {
            if state.maintain_connection && state.connection.is_none() {
                let _ = addrs.push(*address);
            }
        }
        addrs
    }

    /// Drop links the controller has already torn down.
    ///
    /// Returns whether anything changed, which is what tells the loop its accept list is
    /// stale and a device needs listening for again.
    pub(crate) fn sweep_disconnected(&mut self) -> bool {
        let mut changed = false;
        for (_address, state) in self.devices.iter_mut() {
            let dropped = state
                .connection
                .as_ref()
                .is_some_and(|conn| !conn.is_connected());
            if dropped {
                defmt::info!("Device {} disconnected, cleaning up", state.address);
                state.connection = None;
                state.state = ConnectionState::Disconnected;
                state.pairing = None;
                changed = true;
            }
        }
        changed
    }

    /// Every stored link that is still up, with the device it belongs to.
    ///
    /// Clones, which are refcounts, so [`BleConnectionManager::run_link_events`] can await
    /// on them without holding this table borrowed. Filtered on `is_connected` so a link
    /// that is down but not yet swept is never awaited: whatever it would yield, reading it
    /// again and again is the kind of loop that never yields to the executor.
    pub(crate) fn live_links(&self) -> Vec<(BdAddr, Connection<'a, P>), 8> {
        let mut links = Vec::new();
        for (address, state) in self.devices.iter() {
            if let Some(conn) = state.connection.as_ref().filter(|conn| conn.is_connected()) {
                let _ = links.push((*address, conn.clone()));
            }
        }
        links
    }

    /// Record how pairing on `address`'s current link ended.
    pub(crate) fn set_pairing(&mut self, address: BdAddr, outcome: PairingOutcome) {
        if let Some(state) = self.devices.get_mut(&address) {
            state.pairing = Some(outcome);
        }
    }

    /// Take the pairing outcome for `address`, if there is one.
    pub(crate) fn take_pairing(&mut self, address: BdAddr) -> Option<PairingOutcome> {
        self.devices.get_mut(&address)?.pairing.take()
    }

    /// Mark every address in `addrs` as being waited for.
    pub(crate) fn mark_connecting(&mut self, addrs: &[BdAddr]) {
        let now = embassy_time::Instant::now();
        for address in addrs {
            if let Some(state) = self.devices.get_mut(address) {
                state.state = ConnectionState::Connecting;
                // `get_or_insert`, not an assignment: a device already waiting keeps the
                // clock it started, so an attempt re-issued for someone else's benefit does
                // not make this one look faster than it was.
                let _ = state.wanted_since.get_or_insert(now);
            }
        }
    }

    /// Undo [`Self::mark_connecting`] for everything still without a link.
    ///
    /// Called when an attempt ends for any reason. A device left reading `Connecting` after
    /// nothing is connecting for it would be reported as mid-handshake forever.
    pub(crate) fn clear_connecting(&mut self) {
        for (_address, state) in self.devices.iter_mut() {
            if state.connection.is_none() && state.state == ConnectionState::Connecting {
                state.state = ConnectionState::Disconnected;
            }
        }
    }

    /// File a freshly established link under the device that actually answered.
    ///
    /// The attempt covers several addresses, so which one connected is not known until the
    /// link exists; `Connection::peer_address` is the only thing that says. Returns the
    /// address on success, or `None` if the peer is not one this manager asked for -- which
    /// should be impossible with an accept list in force, and is logged rather than ignored
    /// precisely because it would mean the filter is not doing what this design assumes.
    pub(crate) fn store_connection(
        &mut self,
        connection: Connection<'a, P>,
    ) -> Option<(BdAddr, Duration)> {
        let peer = connection.peer_address().addr;
        match self.devices.get_mut(&peer) {
            Some(state) => {
                defmt::info!("Successfully connected to device {}", peer);
                state.connection = Some(connection);
                state.state = ConnectionState::Connected;
                state.pairing = None;
                let waited = state
                    .wanted_since
                    .take()
                    .map(|since| since.elapsed())
                    .unwrap_or_default();
                Some((peer, waited))
            }
            None => {
                defmt::error!(
                    "Connected to {}, which is not in the device table; dropping the link",
                    peer
                );
                connection.disconnect();
                None
            }
        }
    }
}

/// BLE connection manager
pub struct BleConnectionManager<'a, C: Controller, P: PacketPool> {
    central: RefCell<Option<Central<'a, C, P>>>,
    shared: RefCell<BleConnectionManagerShared<'a, P>>,
    /// Pending discovery request, consumed by [`Self::run`].
    ///
    /// A `Signal` with exactly one waiter -- `run` -- and latest-wins, which is the right
    /// reading of a user pressing "scan" twice: they want one scan, not two queued.
    scan_request: Signal<CriticalSectionRawMutex, ScanRequest>,
    /// Raised whenever the set of devices wanting a link may have changed.
    ///
    /// The old loop re-read the device table every pass and so needed nothing like this.
    /// This one issues a single connect that stays outstanding indefinitely, which means
    /// there is no longer any moment at which it would naturally look again -- so a slot
    /// being assigned or released has to *pre-empt* the attempt, or a newly registered
    /// device would wait behind a connect whose accept list predates it, forever.
    ///
    /// Latest-wins is right here too: several registrations in a row need one rebuild.
    wanted_changed: Signal<CriticalSectionRawMutex, ()>,
    /// Asks [`Self::run`] to stop connecting until [`Self::resume`] is called.
    ///
    /// Exists for exactly one caller: installing bonds. `Stack::add_bond_information` does
    /// not write the controller's resolving list, it queues an update that trouble-host
    /// applies the next time advertising, scanning and connecting are all idle -- and this
    /// loop is otherwise never idle, so that moment would never arrive. A peer that
    /// distributed an IRK may advertise with a resolvable private address, which only the
    /// resolving list can match, so "never" means it silently never reconnects.
    idle_request: Signal<CriticalSectionRawMutex, ()>,
    /// Acknowledges [`Self::idle_request`]: the connect has been dropped.
    idle_granted: Signal<CriticalSectionRawMutex, ()>,
    /// Releases the idle window opened by [`Self::idle_request`].
    idle_release: Signal<CriticalSectionRawMutex, ()>,
    /// Ticked whenever a device's connection state changes.
    ///
    /// A wake-up, not a message: waiters re-read the state they care about rather than
    /// consuming an event, so nothing breaks if two devices connect between polls. That is
    /// what lets several slot tasks share one `Watch` without any of them missing an edge
    /// meant for a different device.
    ///
    /// It replaces a 1 Hz `is_connected` poll in each slot task, which sat on top of the
    /// connect latency this rewrite was about and would otherwise have been a visible
    /// fraction of what remains.
    connection_changed: Watch<CriticalSectionRawMutex, (), CONNECTION_WATCHERS>,
    /// Raised when a new link is stored, so [`Self::run_link_events`] starts reading it.
    ///
    /// Its one waiter is that loop, which otherwise sits on the events of the links it
    /// already has and would not see a new one until one of those spoke.
    links_changed: Signal<CriticalSectionRawMutex, ()>,
}

impl<'a, C: Controller, P: PacketPool> BleConnectionManager<'a, C, P> {
    /// Create a new connection manager
    pub fn new(central: Central<'a, C, P>) -> Self {
        Self {
            central: RefCell::new(Some(central)),
            shared: RefCell::new(BleConnectionManagerShared::new()),
            scan_request: Signal::new(),
            wanted_changed: Signal::new(),
            idle_request: Signal::new(),
            idle_granted: Signal::new(),
            idle_release: Signal::new(),
            connection_changed: Watch::new(),
            links_changed: Signal::new(),
        }
    }

    /// Read every link's own events, for as long as the firmware runs.
    ///
    /// # Why the manager, and why exactly one reader
    ///
    /// A link's events come out of one queue, `Connection::next`, and a read consumes what
    /// it reads -- so two readers of one link split its events between them. That rules out
    /// each driver answering what it cares about alongside some generic handler, and it is
    /// why this loop is the *only* reader of every link: what a driver needs from the
    /// stream, it gets from the manager's state instead (see [`PairingOutcome`]).
    ///
    /// It lives here rather than in each driver because the events are properties of the
    /// link, not of a protocol. The one that forced the issue is the connection parameter
    /// request. trouble requires every one to be accepted or rejected, and a peripheral
    /// whose request goes unanswered gives up on it and drops the link with `Unacceptable
    /// Connection Parameters`. The scales never read the stream, so a BooKoo dropped its
    /// link minutes into every session; the Ulanzi dial had learned the same lesson in its
    /// own loop, and the Belka Portal had not learned it at all. One reader here means no
    /// driver can forget it.
    ///
    /// # What it does with each event
    ///
    /// * A **parameter request** is accepted with the peripheral's own values -- it knows its
    ///   radio and its battery better than this firmware does.
    /// * A **pairing** result is stored for the driver that asked; see [`PairingOutcome`].
    /// * A **disconnect** is swept at once and the connect loop told, so the device goes
    ///   straight back into the accept list rather than waiting for a housekeeping tick.
    ///   The tick stays, as the failsafe for a disconnect this loop somehow never hears.
    ///
    /// `stack` is here, not on the manager, because accepting a parameter request goes
    /// through the host rather than through the link alone.
    pub async fn run_link_events(&self, stack: &Stack<'a, C, P>) -> ! {
        loop {
            // Rebuilt every pass. It is at most eight refcount bumps, and it means a link
            // that went down is gone from the next await without any bookkeeping here.
            let links = self.shared.borrow().live_links();
            let pending: [_; 8] = core::array::from_fn(|i| next_link_event(links.get(i)));

            match select(self.links_changed.wait(), select_array(pending)).await {
                Either::First(()) => {}
                Either::Second((event, index)) => {
                    let address = links[index].0;
                    match event {
                        ConnectionEvent::RequestConnectionParams(request) => {
                            match request.accept(None, stack).await {
                                Ok(()) => defmt::info!(
                                    "[ble] accepted connection parameters requested by {}",
                                    address
                                ),
                                Err(_) => defmt::warn!(
                                    "[ble] could not accept connection parameters requested by {}",
                                    address
                                ),
                            }
                        }
                        ConnectionEvent::PairingComplete { security_level, bond } => {
                            self.shared.borrow_mut().set_pairing(
                                address,
                                PairingOutcome::Complete { security_level, bond },
                            );
                            self.connection_changed.sender().send(());
                        }
                        ConnectionEvent::PairingFailed(_) => {
                            self.shared
                                .borrow_mut()
                                .set_pairing(address, PairingOutcome::Failed);
                            self.connection_changed.sender().send(());
                        }
                        ConnectionEvent::Disconnected { .. } => {
                            if self.shared.borrow_mut().sweep_disconnected() {
                                self.connection_changed.sender().send(());
                                self.wanted_changed.signal(());
                            }
                        }
                        _ => {}
                    }
                }
            }
        }
    }

    /// Hold the radio's central role idle across `f`.
    ///
    /// Drops any outstanding connect, waits for [`Self::run`] to confirm it is idle, runs
    /// `f`, then releases. See [`Self::idle_request`] for why bond installation needs this;
    /// nothing else should.
    ///
    /// The cost lands entirely on the pairing path -- bond installs are rare and
    /// event-driven -- so this does not reintroduce the latency the loop was rewritten to
    /// remove.
    pub async fn with_radio_idle<F, R>(&self, f: F) -> R
    where
        F: AsyncFnOnce() -> R,
    {
        self.idle_request.signal(());
        self.idle_granted.wait().await;
        let result = f().await;
        self.idle_release.signal(());
        result
    }

    /// Ask for a discovery scan.
    ///
    /// Never awaits and never fails, so it is callable from the UART reader, where
    /// back-pressure would stall every other message on the link. The scan itself happens
    /// inside [`Self::run`], because that is the only place that can hold the `Central`.
    pub fn request_scan(&self, request: ScanRequest) {
        self.scan_request.signal(request);
    }

    /// Get a manager handle
    ///
    /// The only way to build one. There used to be a `shared_state`/`from_shared` pair
    /// alongside this, for callers holding the `RefCell` but not the manager; nothing ever
    /// used them, and a handle now needs the `wanted_changed` signal as well as the shared
    /// state, which that pair could not supply.
    pub fn handle(&'a self) -> ManagerHandle<'a, C, P> {
        ManagerHandle {
            shared: &self.shared,
            wanted_changed: &self.wanted_changed,
            connection_changed: &self.connection_changed,
            _phantom: core::marker::PhantomData,
        }
    }

    /// Main connection manager loop
    ///
    /// This task should be spawned and will run forever, managing all registered devices.
    /// It owns Central and performs all connection operations -- including discovery
    /// scans, which cannot happen anywhere else: `Scanner::new` consumes the `Central`,
    /// and this loop holds it borrowed across every `connect` await.
    ///
    /// # One outstanding connect, not a poll
    ///
    /// Every wanted address goes into a *single* `LE Create Connection` with the
    /// controller's filter accept list in force, and it is left outstanding with no
    /// timeout. The controller scans and connects on its own; this loop hears nothing
    /// until a link exists. That is what every general-purpose host does -- BlueZ's
    /// auto-connect, Android's `connectGatt(autoConnect = true)`, CoreBluetooth's
    /// `connectPeripheral:` -- and it is the difference between catching a peripheral on
    /// its first advertisement and catching it on the next pass that happens to be looking
    /// for it.
    ///
    /// **What this replaced, and why the constants moved.** The previous loop tried each
    /// address in turn, with an accept list holding one device and a ten-second
    /// `with_timeout` around each attempt, then a two-second cooldown and a one-second
    /// sleep. The cost was not the timeout but the exclusivity: while an attempt for one
    /// device was in flight the accept list named only that device, so every *other*
    /// peripheral was invisible to the radio for up to ten seconds at a time -- and a
    /// device four places down the list could be half a minute from being tried without
    /// anything having failed. Switching a scale on during someone else's attempt cost the
    /// remainder of it.
    ///
    /// The radio does no more work than before: attempts were already serial, so only one
    /// scan ever ran at a time. What changes is that a scan window can now match *any*
    /// wanted device instead of exactly one, which is the same airtime for several times
    /// the chance of a hit. Expected time from power-on to connected is now roughly one
    /// [`SCAN_INTERVAL`], which finally makes that constant mean what its own
    /// documentation claims.
    ///
    /// Three things consequently no longer exist: the per-attempt timeout (there is
    /// nothing to time out -- an attempt that is waiting is working), the post-failure
    /// cooldown (there are no repeated failures to damp), and the inter-pass sleep. What
    /// remains is [`HOUSEKEEPING_INTERVAL`], which only looks for dropped links, and
    /// [`CONNECT_RETRY_INTERVAL`], which only applies when the controller *refuses* a
    /// command.
    pub async fn run<S: ScanSink>(&self, sink: &S) -> !
    where
        C: ControllerCmdSync<LeSetScanParams> + ControllerCmdSync<LeSetScanEnable>,
    {
        loop {
            // Handled before anything else in the pass, so a request that arrived while
            // the previous pass was connecting is served promptly rather than after
            // another round of attempts.
            if let Some(request) = self.scan_request.try_take() {
                self.run_scan(request, sink).await;
                continue;
            }

            // Bond installation needs the radio's central role genuinely idle; see
            // `idle_request`. Checked here, where nothing is borrowed, so the window is
            // simply a stretch of this loop not running rather than a cancellation.
            if self.idle_request.try_take().is_some() {
                defmt::info!("[ble] pausing connections for a bond install");
                self.shared.borrow_mut().clear_connecting();
                self.idle_granted.signal(());
                self.idle_release.wait().await;
                defmt::info!("[ble] resuming connections");
                continue;
            }

            // Drop links the controller has already torn down, so they rejoin the wanted
            // set below rather than waiting for the next tick.
            if self.shared.borrow_mut().sweep_disconnected() {
                self.connection_changed.sender().send(());
            }

            let wanted = self.shared.borrow().wanted_addresses();

            if wanted.is_empty() {
                // Everything that wants a link has one. Park until that stops being true,
                // rather than waking on a timer to re-establish it.
                //
                // `idle_request` is one of the arms because this is a genuinely unbounded
                // wait: without it, a bond install arriving while every peripheral was
                // connected would wait for a device to disconnect before being served,
                // which on a healthy machine is never.
                //
                // The timer is what notices a connected device dropping; see
                // `HOUSEKEEPING_INTERVAL`. Its arm does nothing because the sweep at the top
                // of the loop is the one place that does it.
                self.shared.borrow_mut().clear_connecting();
                match select4(
                    self.wanted_changed.wait(),
                    self.scan_request.wait(),
                    self.idle_request.wait(),
                    Timer::after(HOUSEKEEPING_INTERVAL),
                )
                .await
                {
                    Either4::First(()) | Either4::Fourth(()) => {}
                    // Re-signalled rather than serviced here, so that the top of the loop
                    // stays the only place a scan is started -- and likewise the only place
                    // an idle window is opened.
                    Either4::Second(request) => self.scan_request.signal(request),
                    Either4::Third(()) => self.idle_request.signal(()),
                }
                continue;
            }

            // Both address kinds per device, for the reason the single-address version
            // gave: an association may predate the `address_random` flag, so which kind a
            // device advertises with is not always known. trouble-host turns a list of more
            // than one entry into a real accept-list filter, which is exactly what is
            // wanted here -- and note that the old code already relied on that, since two
            // kinds of one address is itself a list of two.
            let mut accept_list: Vec<Address, MAX_ACCEPT_LIST_ENTRIES> = Vec::new();
            let mut listed: Vec<BdAddr, 8> = Vec::new();
            for address in wanted.iter() {
                let public = Address { kind: AddrKind::PUBLIC, addr: *address };
                let random = Address { kind: AddrKind::RANDOM, addr: *address };
                if accept_list.push(public).is_err() || accept_list.push(random).is_err() {
                    defmt::error!(
                        "Accept list full at {} entries; {} and any device after it will not be connected",
                        MAX_ACCEPT_LIST_ENTRIES,
                        address
                    );
                    break;
                }
                let _ = listed.push(*address);
            }

            let config = ConnectConfig {
                connect_params: Default::default(),
                scan_config: ScanConfig {
                    active: false,
                    filter_accept_list: &accept_list,
                    interval: SCAN_INTERVAL,
                    window: SCAN_WINDOW,
                    ..Default::default()
                },
            };

            {
                let mut shared = self.shared.borrow_mut();
                shared.clear_connecting();
                shared.mark_connecting(&listed);
            }
            defmt::info!("[ble] connecting, {} device(s) in the accept list", listed.len());
            for address in listed.iter() {
                sink.connect_attempt(*address);
            }

            // Held across the whole attempt, exactly as before. This is still what forces
            // `run_scan` to live in this loop: while a connect is outstanding, nothing else
            // can borrow the `Central`. It is dropped on every path out of the inner loop,
            // which is what lets the next pass hand it to the scanner.
            let mut central = self.central.borrow_mut();
            let Some(central) = central.as_mut() else {
                defmt::error!("[ble] no central available; connection loop cannot run");
                Timer::after(HOUSEKEEPING_INTERVAL).await;
                continue;
            };

            // Pinned so the attempt survives a housekeeping tick. This is the point of the
            // rewrite: a tick that finds nothing changed returns to waiting on the *same*
            // outstanding connect rather than cancelling and re-issuing one, so the
            // controller keeps listening without interruption.
            //
            // Dropping this future is trouble-host's supported cancellation: `connect`
            // installs an `OnDrop` that cancels the connection command state, which the
            // control runner turns into `LeCreateConnCancel`.
            let mut connect = core::pin::pin!(central.connect(&config));

            loop {
                match select4(
                    connect.as_mut(),
                    self.scan_request.wait(),
                    self.wanted_changed.wait(),
                    Timer::after(HOUSEKEEPING_INTERVAL),
                )
                .await
                {
                    Either4::First(Ok(connection)) => {
                        // Which device answered is not known until the link exists, because
                        // the attempt covered several.
                        if let Some((address, waited)) =
                            self.shared.borrow_mut().store_connection(connection)
                        {
                            sink.connected(address, waited);
                            // Wakes the slot task for whichever device this was, which is
                            // otherwise waiting with no reason to look.
                            self.connection_changed.sender().send(());
                            self.links_changed.signal(());
                        }
                        break;
                    }
                    Either4::First(Err(e)) => {
                        match &e {
                            BleHostError::BleHost(inner) => {
                                defmt::warn!("[ble] connect failed: {:?}", inner);
                                sink.attempt_failed(Some(inner));
                            }
                            _ => {
                                defmt::warn!("[ble] connect failed: controller error");
                                sink.attempt_failed(None);
                            }
                        }
                        for address in listed.iter() {
                            sink.connect_error(*address);
                        }
                        // The one place a delay is still warranted: a refused command
                        // re-issued immediately would spin. A connect that is merely
                        // waiting never reaches here.
                        Timer::after(CONNECT_RETRY_INTERVAL).await;
                        break;
                    }
                    Either4::Second(request) => {
                        defmt::info!("[ble] scan requested; abandoning the connect attempt");
                        for address in listed.iter() {
                            sink.connect_abandoned(*address);
                        }
                        self.scan_request.signal(request);
                        break;
                    }
                    Either4::Third(()) => {
                        defmt::info!("[ble] wanted set changed; rebuilding the accept list");
                        sink.connect_restarted();
                        break;
                    }
                    Either4::Fourth(()) => {
                        // Peeked, not taken: the outer loop is the only place that opens an
                        // idle window, and it needs the signal still standing when it gets
                        // there. Checked here at all because this inner loop is otherwise
                        // unbounded -- a connect waiting for a peripheral that never appears
                        // never completes, and a tick that finds nothing simply waits again,
                        // so without this a bond install would block until some unrelated
                        // device happened to connect or drop.
                        if self.idle_request.signaled() {
                            break;
                        }

                        // A dropped link is the only thing a tick can discover, and it is
                        // also the only thing that makes this accept list stale. Anything
                        // else and the attempt continues untouched.
                        if self.shared.borrow_mut().sweep_disconnected() {
                            self.connection_changed.sender().send(());
                            sink.connect_restarted();
                            break;
                        }
                    }
                }
            }

            self.shared.borrow_mut().clear_connecting();
        }
    }

    /// Run one discovery scan, then hand the `Central` back to the connection loop.
    ///
    /// Live connections survive this. `LeSetScanEnable` does not touch established ACL
    /// links -- only new connection attempts are paused, which is the whole reason the
    /// scan is time-boxed rather than left running.
    async fn run_scan<S: ScanSink>(&self, request: ScanRequest, sink: &S)
    where
        C: ControllerCmdSync<LeSetScanParams> + ControllerCmdSync<LeSetScanEnable>,
    {
        // `take`, and this is still why `central` is an `Option`, though no longer for the
        // reason it started as. Under trouble-host 0.7 `Scanner::new` consumed the `Central`
        // by value and `into_inner` gave it back, so there was no choice. In 0.8 it borrows
        // -- `Scanner<'d, 'stack, ..> { central: &'d mut Central<'stack, ..> }` -- so this
        // could hold the `RefCell` borrow instead and skip the dance.
        //
        // It deliberately does not. There are awaits below, and the connect loop borrows
        // this same `RefCell`; a `borrow_mut` held across them turns a concurrent borrow
        // from a skipped connection attempt into a panic. Taking the `Central` out is what
        // makes "no central available" a state the connect loop can *observe* rather than
        // collide with, and that property is worth more than the two lines it costs.
        let Some(mut central) = self.central.borrow_mut().take() else {
            defmt::warn!("[ble] scan requested with no central available");
            return;
        };
        let mut scanner = Scanner::new(&mut central);

        let config = ScanConfig {
            active: request.active,
            // Empty, which trouble-host turns into `BasicUnfiltered` -- the opposite of
            // the connect path above, which filters to exactly the devices being waited
            // for. Discovery is looking for peripherals nobody has associated yet, so it
            // has no list to filter on.
            filter_accept_list: &[],
            interval: DISCOVERY_SCAN_INTERVAL,
            window: DISCOVERY_SCAN_WINDOW,
            // Zero means "no controller-side deadline". The time box below is ours,
            // deliberately: `ScanSession` in trouble-host 0.6 has no awaitable
            // completion -- its `deadline` and `done` fields are written and never
            // polled -- so waiting on the session would wait forever.
            timeout: Duration::from_secs(0),
            ..Default::default()
        };

        sink.begin();

        // Retried against a *transient* refusal, which is a narrower thing than it may
        // look. The failure this was written for turned out to be a permanent one -- a
        // scan window below the spec minimum, see `DISCOVERY_SCAN_WINDOW` -- and no
        // number of retries would have helped; the parameters were simply illegal.
        //
        // It earns its place for a different case. `Scanner::scan` opens by calling
        // `set_accept_filter`, which issues `LE Clear Filter Accept List`, and the spec
        // makes that Command Disallowed while the list is in use by an outstanding
        // `LE Create Connection` -- which is precisely the state a scan that pre-empted a
        // connect leaves behind. Dropping the connect future queues the cancellation
        // (`OnDrop` -> `connect_command_state.cancel`, which the control runner turns
        // into `LeCreateConnCancel`), but completion is asynchronous and there is no way
        // to await it: `CommandState::wait_idle` exists and `connect_command_state` is
        // private to trouble-host.
        //
        // Retrying rather than sleeping a guessed interval, because it converges as soon
        // as the controller will accept the command. A failing `scan()` unwinds its own
        // `OnDrop` and returns the scan command state to idle, so each attempt is clean.
        //
        // Bounded at about a second. Anything still refused after that is a parameter
        // problem, not a race, and the error is reported through the sink so it says so.
        let mut started = false;
        for attempt in 0..SCAN_START_ATTEMPTS {
            match scanner.scan(&config).await {
                Ok(session) => {
                    defmt::info!("[ble] discovery scan started");
                    Timer::after(request.duration).await;
                    // Dropping the session cancels the scan, which the control runner
                    // turns into `LeSetScanEnable(false)`.
                    drop(session);
                    started = true;
                    break;
                }
                // Matched rather than formatted whole: `BleHostError`'s `Controller` arm
                // carries the controller's own error type, which has no `defmt::Format`
                // bound here and would force one on every caller. The host arm is the
                // informative one anyway -- it is where an HCI status such as
                // `CommandDisallowed` surfaces.
                Err(BleHostError::BleHost(e)) => {
                    defmt::warn!("[ble] scan attempt {} failed: {:?}", attempt, e);
                    sink.attempt_failed(Some(&e));
                }
                Err(_) => {
                    defmt::warn!("[ble] scan attempt {} failed: controller error", attempt);
                    sink.attempt_failed(None);
                }
            }
            Timer::after(SCAN_START_RETRY_INTERVAL).await;
        }
        sink.end(started);

        // Borrow-checked ordering: `scan` takes `&mut scanner` and the session borrows
        // it, so the session is necessarily dropped before this line -- and `scanner` itself
        // borrows `central`, so it must be dead before `central` can be moved back.
        drop(scanner);
        *self.central.borrow_mut() = Some(central);
        defmt::info!("[ble] discovery scan finished; resuming connections");
    }
}
