//! The Bluetooth LE side of `BenshiKISSInterface`: finding the radio,
//! connecting, reconnecting, and moving frames.

use std::pin::Pin;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::time::{Duration, Instant};

use btleplug::api::{
    Central, Characteristic, Peripheral as _, RetrievePeripheralsOptions, ScanFilter,
    ValueNotification, WriteType,
};
use btleplug::platform::{Adapter, Peripheral};
use bytes::Bytes;
use futures::{Stream, StreamExt};
use rns_transport::background_egress::BackgroundPacket;
use rns_transport::messages::{
    InboundPacket, InterfaceInspectionSource, InterfaceTransportSender, TransportMessage,
};
use tokio::sync::{mpsc, watch};
use uuid::Uuid;

use super::{
    BITRATE, BenshiFault, BenshiKISSConfig, BenshiLinkState, HW_MTU, Reassembler, Received,
    TxDecision, TxGate, build_frames, classify_frame, device_matches, is_pairing_error,
    next_backoff,
};
use crate::ax25kiss::AX25_HEADER_SIZE;
use crate::background_announce::BackgroundAnnounceReceiver;
use crate::benshi::{self, Message};
use crate::kiss;
use crate::kiss::{KissByteDeframer, KissEvent};
use crate::traits::{InterfaceDirection, InterfaceError, InterfaceHandle, InterfaceId};

const CONNECT_TIMEOUT: Duration = Duration::from_secs(20);
const GATT_TIMEOUT: Duration = Duration::from_secs(10);
/// A session that stayed up this long resets the reconnect backoff.
const STABLE_SESSION: Duration = Duration::from_secs(60);
/// Consecutive frames the radio fails to transmit before it counts as stuck.
const UNCONFIRMED_LIMIT: u32 = 3;

fn uuid(s: &str) -> Uuid {
    Uuid::parse_str(s).expect("constant UUID")
}

pub use super::radios::BenshiRadio;

/// Find nearby Benshi radios: those the OS is already connected to, then a
/// scan of `timeout` for radios advertising the BLE KISS or Benshi command
/// service or a known radio name. A picker should list only those with
/// `kiss_service` (see [`super::radios::picker_entries`]).
pub async fn scan_benshi_radios(timeout: Duration) -> Result<Vec<BenshiRadio>, String> {
    let adapter = crate::ble_rnode::get_adapter()
        .await
        .map_err(|e| e.to_string())?;
    let kiss = uuid(benshi::KISS_SERVICE_UUID);
    let cmd = uuid(benshi::COMMAND_SERVICE_UUID);
    // Ask by each service on its own, so each flag is known rather than
    // assumed from a lookup that matches either service.
    let with_kiss = os_connected_with(&adapter, vec![kiss], None).await;
    let with_cmd: Vec<String> = os_connected_with(&adapter, vec![cmd], None)
        .await
        .iter()
        .map(|p| p.id().to_string())
        .collect();
    let mut found: Vec<BenshiRadio> = Vec::new();
    for p in &with_kiss {
        let props = p.properties().await.ok().flatten();
        let id = p.id().to_string();
        found.push(BenshiRadio {
            command_service: with_cmd.contains(&id) || p.services().iter().any(|s| s.uuid == cmd),
            id,
            name: props.as_ref().and_then(|pr| pr.local_name.clone()),
            rssi: None,
            kiss_service: true,
            connected_to_os: true,
        });
    }
    adapter
        .start_scan(ScanFilter::default())
        .await
        .map_err(|e| format!("scan start: {e}"))?;
    tokio::time::sleep(timeout).await;
    let _ = adapter.stop_scan().await;
    for p in adapter
        .peripherals()
        .await
        .map_err(|e| format!("list peripherals: {e}"))?
    {
        let id = p.id().to_string();
        if found.iter().any(|r| r.id == id) {
            continue;
        }
        let Ok(Some(props)) = p.properties().await else {
            continue;
        };
        let name = props.local_name.clone();
        let upper = name.as_deref().unwrap_or_default().to_uppercase();
        let kiss_service = props.services.contains(&kiss);
        let command_service = props.services.contains(&cmd) || with_cmd.contains(&id);
        let named = benshi::RADIO_NAMES.iter().any(|n| upper.contains(n));
        if kiss_service || command_service || named {
            found.push(BenshiRadio {
                id,
                name,
                rssi: props.rssi,
                kiss_service,
                command_service,
                connected_to_os: false,
            });
        }
    }
    Ok(found)
}

/// The latest state of every running `BenshiKISSInterface` in this process,
/// by interface name, whoever started it (config file or app).
static LINK_STATES: std::sync::OnceLock<
    std::sync::Mutex<std::collections::HashMap<String, BenshiLinkState>>,
> = std::sync::OnceLock::new();

fn link_state_map() -> &'static std::sync::Mutex<std::collections::HashMap<String, BenshiLinkState>>
{
    LINK_STATES.get_or_init(Default::default)
}

fn publish_link_state(name: &str, state: &BenshiLinkState) {
    let mut map = link_state_map()
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    if matches!(state, BenshiLinkState::Stopped) {
        map.remove(name);
    } else {
        map.insert(name.to_string(), state.clone());
    }
}

/// The latest state of each running `BenshiKISSInterface` in this process,
/// by interface name, sorted by name. A stopped interface is left out.
pub fn link_states() -> Vec<(String, BenshiLinkState)> {
    let map = link_state_map()
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let mut states: Vec<_> = map.iter().map(|(n, s)| (n.clone(), s.clone())).collect();
    states.sort_by(|a, b| a.0.cmp(&b.0));
    states
}

/// The latest state of the running `BenshiKISSInterface` called `name`.
pub fn link_state(name: &str) -> Option<BenshiLinkState> {
    link_state_map()
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
        .get(name)
        .cloned()
}

/// What [`check_benshi_radio`] learned by connecting to a radio.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RadioCheck {
    /// BLE identifier on this host.
    pub id: String,
    /// The radio's name once connected ("RT-660", where it advertises "RT-6").
    pub name: Option<String>,
    /// Has the BLE KISS TX and RX characteristics.
    pub kiss_service: bool,
    /// Has the Benshi command write and indicate characteristics.
    pub command_service: bool,
}

/// Connect to a radio (identifier, address or name), list its services and
/// disconnect, for a picker to confirm a choice. Connecting the first time
/// may bring up the OS pairing prompt, which the user should accept.
pub async fn check_benshi_radio(
    device: &str,
    scan_timeout: Duration,
) -> Result<RadioCheck, String> {
    let adapter = tokio::time::timeout(CONNECT_TIMEOUT, crate::ble_rnode::get_adapter())
        .await
        .map_err(|_| BenshiFault::Bluetooth("adapter request timed out".into()).to_string())?
        .map_err(|e| BenshiFault::Bluetooth(e.to_string()).to_string())?;
    let p = resolve(&adapter, device, scan_timeout)
        .await
        .map_err(|f| f.to_string())?;
    let was_connected = p.is_connected().await.unwrap_or(false);
    if !was_connected {
        bounded("connect", CONNECT_TIMEOUT, p.connect())
            .await
            .map_err(|e| BenshiFault::ConnectFailed(e).to_string())?;
    }
    let discovered = bounded("service discovery", CONNECT_TIMEOUT, p.discover_services()).await;
    let has = |id: &str| {
        let id = uuid(id);
        p.characteristics().iter().any(|c| c.uuid == id)
    };
    let check = RadioCheck {
        id: p.id().to_string(),
        name: p
            .properties()
            .await
            .ok()
            .flatten()
            .and_then(|pr| pr.local_name),
        kiss_service: has(benshi::KISS_TX_CHAR_UUID) && has(benshi::KISS_RX_CHAR_UUID),
        command_service: has(benshi::COMMAND_WRITE_CHAR_UUID)
            && has(benshi::COMMAND_INDICATE_CHAR_UUID),
    };
    if !was_connected {
        let _ = p.disconnect().await;
    }
    discovered.map_err(|e| BenshiFault::ConnectFailed(e).to_string())?;
    Ok(check)
}

/// Radios the OS holds a connection to (bonded radios stop advertising), plus
/// on Apple the peripheral with a known identifier.
async fn os_connected(adapter: &Adapter, device: Option<&str>) -> Vec<Peripheral> {
    os_connected_with(
        adapter,
        vec![
            uuid(benshi::COMMAND_SERVICE_UUID),
            uuid(benshi::KISS_SERVICE_UUID),
        ],
        device,
    )
    .await
}

async fn os_connected_with(
    adapter: &Adapter,
    services: Vec<Uuid>,
    device: Option<&str>,
) -> Vec<Peripheral> {
    #[allow(unused_mut)]
    let mut opts = RetrievePeripheralsOptions {
        identifiers: None,
        services: Some(services),
    };
    #[cfg(any(target_os = "macos", target_os = "ios"))]
    if let Some(id) = device.and_then(|d| Uuid::parse_str(d.trim()).ok()) {
        opts.identifiers = Some(vec![id.into()]);
    }
    #[cfg(not(any(target_os = "macos", target_os = "ios")))]
    let _ = device;
    match bounded(
        "OS lookup",
        GATT_TIMEOUT,
        adapter.retrieve_peripherals(opts),
    )
    .await
    {
        Ok(found) => found,
        Err(e) => {
            tracing::info!("Benshi: OS lookup of connected radios unavailable: {e}");
            Vec::new()
        }
    }
}

async fn peripheral_matches(p: &Peripheral, device: &str) -> bool {
    let props = p.properties().await.ok().flatten();
    let address = props.as_ref().map(|pr| pr.address.to_string());
    let name = props.and_then(|pr| pr.local_name);
    device_matches(
        device,
        &p.id().to_string(),
        address.as_deref(),
        name.as_deref(),
    )
}

async fn resolve(
    adapter: &Adapter,
    device: &str,
    scan_timeout: Duration,
) -> Result<Peripheral, BenshiFault> {
    for p in os_connected(adapter, Some(device)).await {
        if peripheral_matches(&p, device).await {
            return Ok(p);
        }
    }
    adapter
        .start_scan(ScanFilter::default())
        .await
        .map_err(|e| BenshiFault::Bluetooth(format!("scan start: {e}")))?;
    let deadline = Instant::now() + scan_timeout;
    let result = loop {
        let peripherals = adapter.peripherals().await.unwrap_or_default();
        let mut hit = None;
        for p in peripherals {
            if peripheral_matches(&p, device).await {
                hit = Some(p);
                break;
            }
        }
        if let Some(p) = hit {
            break Ok(p);
        }
        if Instant::now() >= deadline {
            break Err(BenshiFault::NotFound);
        }
        tokio::time::sleep(Duration::from_millis(250)).await;
    };
    let _ = adapter.stop_scan().await;
    result
}

async fn bounded<T, E: std::fmt::Display>(
    what: &str,
    limit: Duration,
    fut: impl std::future::Future<Output = Result<T, E>>,
) -> Result<T, String> {
    tokio::time::timeout(limit, fut)
        .await
        .map_err(|_| format!("{what} timed out"))?
        .map_err(|e| format!("{what}: {e}"))
}

struct Session {
    peripheral: Peripheral,
    kiss_tx: Characteristic,
    kiss_rx: Uuid,
    cmd_indicate: Option<Uuid>,
    write_chunk: usize,
}

/// Remove the host's pairing with the radio so the next connection pairs
/// afresh. Only BlueZ lets an app do this; CoreBluetooth and Android keep
/// pairings to the system settings.
#[cfg(target_os = "linux")]
async fn forget_pairing(p: &Peripheral) -> Result<(), String> {
    let address = p
        .properties()
        .await
        .ok()
        .flatten()
        .map(|pr| pr.address)
        .ok_or("radio address unknown")?;
    let session = crate::ble_rnode::linux_bluer_session()
        .await
        .map_err(|e| e.to_string())?;
    let adapter = session.default_adapter().await.map_err(|e| e.to_string())?;
    bounded(
        "remove pairing",
        GATT_TIMEOUT,
        adapter.remove_device(bluer::Address::new(address.into_inner())),
    )
    .await
}

#[cfg(not(target_os = "linux"))]
async fn forget_pairing(_: &Peripheral) -> Result<(), String> {
    Err("this platform keeps pairings to its Bluetooth settings".into())
}

/// Open a session. With `may_repair`, an out-of-date pairing is removed
/// where the platform allows it and the session ends with
/// [`BenshiFault::Repairing`], so the next attempt pairs again.
async fn open_session(p: Peripheral, may_repair: bool) -> Result<Session, BenshiFault> {
    if !p.is_connected().await.unwrap_or(false) {
        bounded("connect", CONNECT_TIMEOUT, p.connect())
            .await
            .map_err(BenshiFault::ConnectFailed)?;
    }
    bounded("service discovery", CONNECT_TIMEOUT, p.discover_services())
        .await
        .map_err(BenshiFault::ConnectFailed)?;
    let find = |id: &str| {
        let id = uuid(id);
        p.characteristics().into_iter().find(|c| c.uuid == id)
    };
    let (Some(kiss_tx), Some(kiss_rx)) = (
        find(benshi::KISS_TX_CHAR_UUID),
        find(benshi::KISS_RX_CHAR_UUID),
    ) else {
        let _ = p.disconnect().await;
        return Err(BenshiFault::NoKissService);
    };
    bounded("subscribe KISS RX", GATT_TIMEOUT, p.subscribe(&kiss_rx))
        .await
        .map_err(BenshiFault::ConnectFailed)?;
    let mut cmd_indicate = None;
    if let (Some(wr), Some(ind)) = (
        find(benshi::COMMAND_WRITE_CHAR_UUID),
        find(benshi::COMMAND_INDICATE_CHAR_UUID),
    ) {
        // Status is a bonus: a radio without it still carries packets.
        let status = async {
            bounded(
                "subscribe command indications",
                GATT_TIMEOUT,
                p.subscribe(&ind),
            )
            .await?;
            // HT_STATUS_CHANGED also enables DATA_RXD; DATA_RXD alone is
            // rejected. Its copies of received packets are ignored.
            let m = Message::register_notification(benshi::EVENT_HT_STATUS_CHANGED);
            bounded(
                "register status events",
                GATT_TIMEOUT,
                p.write(&wr, &m.to_bytes(), WriteType::WithResponse),
            )
            .await
        };
        match status.await {
            Ok(()) => cmd_indicate = Some(ind.uuid),
            Err(e) if is_pairing_error(&e) => {
                if may_repair {
                    match forget_pairing(&p).await {
                        Ok(()) => {
                            let _ = p.disconnect().await;
                            return Err(BenshiFault::Repairing);
                        }
                        Err(why) => tracing::debug!("Benshi: can't remove the pairing: {why}"),
                    }
                }
                // Packets still flow over BLE KISS, which needs no pairing.
                tracing::error!(
                    "Benshi: {} ({e}); continuing without radio status",
                    BenshiFault::PairingOutOfDate
                );
            }
            Err(e) => {
                tracing::warn!("Benshi: radio status unavailable, continuing without it: {e}")
            }
        }
    }
    let mtu = p.mtu();
    let write_chunk = if mtu < 23 {
        20
    } else {
        usize::from(mtu - 3).min(512)
    };
    Ok(Session {
        peripheral: p,
        kiss_tx,
        kiss_rx: kiss_rx.uuid,
        cmd_indicate,
        write_chunk,
    })
}

/// A spawned interface and a live view of its link state.
pub struct SpawnedBenshiInterface {
    pub interface: InterfaceHandle,
    pub state: watch::Receiver<BenshiLinkState>,
}

/// Spawn a `BenshiKISSInterface`. The spawn itself does not touch Bluetooth:
/// the interface starts offline and keeps finding, connecting and
/// reconnecting to the radio in the background, publishing each step and
/// fault on `state` and in the log.
pub async fn spawn_benshi_kiss_interface(
    config: BenshiKISSConfig,
    id: InterfaceId,
    transport_tx: mpsc::Sender<TransportMessage>,
) -> Result<SpawnedBenshiInterface, InterfaceError> {
    config
        .validate()
        .map_err(|e| InterfaceError::SendFailed(format!("BenshiKISSInterface config: {e}")))?;
    let transport_tx = InterfaceTransportSender::new(id, transport_tx);
    let owner = transport_tx.owner();
    let online = Arc::new(AtomicBool::new(false));
    let rxb = Arc::new(AtomicU64::new(0));
    let txb = Arc::new(AtomicU64::new(0));
    let (tx, rx) = mpsc::channel::<Bytes>(256);
    let background = crate::background_announce::register(&tx)?;
    let (state_tx, state) = watch::channel(BenshiLinkState::Searching);
    let name = config.name.clone();
    let identity =
        rns_transport::messages::InterfaceIdentity::bracketed("BenshiKISSInterface", &name);
    let mode = config.mode;
    let worker = Worker {
        id,
        config,
        rx,
        background,
        transport_tx,
        online: online.clone(),
        rxb: rxb.clone(),
        txb: txb.clone(),
        state: state_tx,
        repaired: false,
    };
    let read_task = tokio::spawn(worker.run());
    Ok(SpawnedBenshiInterface {
        interface: InterfaceHandle {
            id,
            owner,
            packet_capacity: rns_transport::messages::InterfacePacketCapacity::new(
                500,
                u32::from(HW_MTU),
                false,
            ),
            parent_id: None,
            name,
            mode,
            direction: InterfaceDirection {
                inbound: true,
                outbound: true,
                forward: false,
                repeat: false,
            },
            bitrate: BITRATE,
            mtu: u32::from(HW_MTU),
            online,
            rxb: Some(rxb),
            txb: Some(txb),
            inspection: Some(InterfaceInspectionSource::identified(identity)),
            tx,
            read_task,
        },
        state,
    })
}

struct Worker {
    id: InterfaceId,
    config: BenshiKISSConfig,
    rx: mpsc::Receiver<Bytes>,
    background: BackgroundAnnounceReceiver,
    transport_tx: InterfaceTransportSender,
    online: Arc<AtomicBool>,
    rxb: Arc<AtomicU64>,
    txb: Arc<AtomicU64>,
    state: watch::Sender<BenshiLinkState>,
    /// An out-of-date pairing was removed and not yet replaced by a working
    /// one; don't remove it again (that could loop).
    repaired: bool,
}

/// Why a session ended.
enum End {
    Fault(BenshiFault),
    /// The interface was dropped.
    Closed,
}

enum Pending {
    Ordinary(Bytes),
    Background(BackgroundPacket),
}

impl Pending {
    fn raw(&self) -> &Bytes {
        match self {
            Self::Ordinary(b) => b,
            Self::Background(p) => p.raw(),
        }
    }
}

impl Worker {
    fn set_state(&self, s: BenshiLinkState) {
        let name = &self.config.name;
        match &s {
            BenshiLinkState::Searching => tracing::info!(
                "BenshiKISSInterface[{name}]: looking for {}",
                self.config.device
            ),
            BenshiLinkState::Connecting => {
                tracing::info!("BenshiKISSInterface[{name}]: connecting")
            }
            BenshiLinkState::Online { status: true } => {
                tracing::info!("BenshiKISSInterface[{name}]: online")
            }
            BenshiLinkState::Online { status: false } => tracing::warn!(
                "BenshiKISSInterface[{name}]: online without radio status; busy-channel and transmit checks are off"
            ),
            BenshiLinkState::Offline { fault, retry_in } => tracing::warn!(
                "BenshiKISSInterface[{name}]: {fault}; retrying in {}s",
                retry_in.as_secs()
            ),
            BenshiLinkState::TransmitStuck => tracing::error!(
                "BenshiKISSInterface[{name}]: {}",
                BenshiFault::TransmitStuck
            ),
            BenshiLinkState::Stopped => tracing::info!("BenshiKISSInterface[{name}]: stopped"),
        }
        publish_link_state(name, &s);
        self.state.send_replace(s);
    }

    async fn run(mut self) {
        let mut backoff = None;
        loop {
            self.online.store(false, Ordering::SeqCst);
            self.set_state(BenshiLinkState::Searching);
            let started = Instant::now();
            let end = self.connect_and_serve().await;
            self.online.store(false, Ordering::SeqCst);
            self.background.retire_generation();
            let fault = match end {
                End::Closed => {
                    self.set_state(BenshiLinkState::Stopped);
                    return;
                }
                End::Fault(f) => f,
            };
            if started.elapsed() >= STABLE_SESSION {
                backoff = None;
            }
            let wait = next_backoff(
                backoff,
                self.config.reconnect_min,
                self.config.reconnect_max,
            );
            backoff = Some(wait);
            self.set_state(BenshiLinkState::Offline {
                fault,
                retry_in: wait,
            });
            // Drop what queues up while offline, as a serial interface whose
            // port is closed would; Reticulum retransmits what matters.
            let deadline = tokio::time::Instant::now() + wait;
            loop {
                tokio::select! {
                    _ = tokio::time::sleep_until(deadline) => break,
                    msg = self.rx.recv() => if msg.is_none() {
                        self.set_state(BenshiLinkState::Stopped);
                        return;
                    },
                }
            }
        }
    }

    async fn connect_and_serve(&mut self) -> End {
        let name = self.config.name.clone();
        tracing::debug!("BenshiKISSInterface[{name}]: acquiring Bluetooth adapter");
        let adapter =
            match tokio::time::timeout(CONNECT_TIMEOUT, crate::ble_rnode::get_adapter()).await {
                Ok(Ok(a)) => a,
                Ok(Err(e)) => return End::Fault(BenshiFault::Bluetooth(e.to_string())),
                Err(_) => {
                    return End::Fault(BenshiFault::Bluetooth("adapter request timed out".into()));
                }
            };
        tracing::debug!("BenshiKISSInterface[{name}]: adapter ready, resolving radio");
        let peripheral =
            match resolve(&adapter, &self.config.device, self.config.scan_timeout).await {
                Ok(p) => p,
                Err(f) => return End::Fault(f),
            };
        tracing::debug!("BenshiKISSInterface[{name}]: radio is {}", peripheral.id());
        self.set_state(BenshiLinkState::Connecting);
        let session = match open_session(peripheral, !self.repaired).await {
            Ok(s) => {
                if s.cmd_indicate.is_some() {
                    self.repaired = false;
                }
                s
            }
            Err(f) => {
                if f == BenshiFault::Repairing {
                    self.repaired = true;
                }
                return End::Fault(f);
            }
        };
        let end = self.serve(&session).await;
        if !matches!(end, End::Fault(BenshiFault::Disconnected)) {
            let _ = session.peripheral.disconnect().await;
        }
        end
    }

    async fn serve(&mut self, s: &Session) -> End {
        let mut stream: Pin<Box<dyn Stream<Item = ValueNotification> + Send>> =
            match bounded("notifications", GATT_TIMEOUT, s.peripheral.notifications()).await {
                Ok(st) => st,
                Err(e) => return End::Fault(BenshiFault::ConnectFailed(e)),
            };
        let has_status = s.cmd_indicate.is_some();
        let mut gate = TxGate::new(&self.config, has_status);
        let mut deframer = KissByteDeframer::new(usize::from(HW_MTU) + AX25_HEADER_SIZE);
        let epoch = Instant::now();
        let mut pending: Option<Pending> = None;
        // AX.25 frames of the pending packet still to send.
        let mut frames: std::collections::VecDeque<Vec<u8>> = Default::default();
        let mut reassembler = Reassembler::new();
        let mut unconfirmed = 0u32;
        let mut tick = tokio::time::interval(Duration::from_millis(250));
        let mut last_link_check = Instant::now();
        self.online.store(true, Ordering::SeqCst);
        self.set_state(BenshiLinkState::Online { status: has_status });

        loop {
            tokio::select! {
                n = stream.next() => {
                    let Some(n) = n else { return End::Fault(BenshiFault::Disconnected) };
                    if n.uuid == s.kiss_rx {
                        if let Some(end) = self
                            .on_kiss_bytes(&mut deframer, &mut reassembler, epoch.elapsed(), &n.value)
                            .await {
                            return end;
                        }
                    } else if Some(n.uuid) == s.cmd_indicate
                        && let Some(st) = Message::parse(&n.value).and_then(|m| m.ht_status_event())
                    {
                        if st.in_tx {
                            if unconfirmed >= UNCONFIRMED_LIMIT {
                                tracing::info!(
                                    "BenshiKISSInterface[{}]: the radio is transmitting again",
                                    self.config.name
                                );
                                self.set_state(BenshiLinkState::Online { status: has_status });
                            }
                            unconfirmed = 0;
                        }
                        tracing::debug!(
                            "BenshiKISSInterface[{}]: radio {}{}",
                            self.config.name,
                            if st.in_tx { "transmitting" } else { "idle" },
                            if st.in_rx { ", receiving" } else { "" }
                        );
                        gate.on_status(st);
                    }
                }
                msg = self.rx.recv(), if pending.is_none() => match msg {
                    Some(b) => pending = Some(Pending::Ordinary(b)),
                    None => return End::Closed,
                },
                _ = self.background.offered(), if pending.is_none() => {}
                _ = tick.tick() => {
                    if gate.tx_overdue(epoch.elapsed()) {
                        unconfirmed = unconfirmed.saturating_add(1);
                        if unconfirmed < UNCONFIRMED_LIMIT {
                            tracing::warn!(
                                "BenshiKISSInterface[{}]: {}",
                                self.config.name,
                                BenshiFault::TxNotConfirmed
                            );
                        } else if unconfirmed == UNCONFIRMED_LIMIT {
                            // Reconnecting does not clear this (seen on an
                            // RT-660), so stay connected and keep receiving.
                            self.set_state(BenshiLinkState::TransmitStuck);
                        }
                    }
                    if last_link_check.elapsed() >= Duration::from_secs(2) {
                        last_link_check = Instant::now();
                        let connected = tokio::time::timeout(GATT_TIMEOUT, s.peripheral.is_connected())
                            .await
                            .is_ok_and(|r| r.unwrap_or(false));
                        if !connected {
                            return End::Fault(BenshiFault::Disconnected);
                        }
                    }
                }
            }

            if pending.is_none() && self.rx.is_empty() {
                pending = self
                    .background
                    .try_start(rns_transport::now_f64())
                    .map(Pending::Background);
            }
            let Some(packet) = &pending else { continue };
            if frames.is_empty() {
                frames = build_frames(
                    packet.raw(),
                    (&self.config.dst_call, self.config.dst_ssid),
                    (&self.config.callsign, self.config.ssid),
                    self.config.max_frame,
                )
                .into();
                if frames.len() > 1 {
                    tracing::debug!(
                        "BenshiKISSInterface[{}]: splitting {} byte packet into {} frames",
                        self.config.name,
                        packet.raw().len(),
                        frames.len()
                    );
                }
                // Counted without AX.25 header or framing, as AX25KISSInterface does.
                self.txb
                    .fetch_add(packet.raw().len() as u64, Ordering::Relaxed);
            }
            match gate.poll(epoch.elapsed()) {
                TxDecision::Wait => continue,
                TxDecision::SendAfterBusyTimeout => tracing::info!(
                    "BenshiKISSInterface[{}]: channel still busy after {}s, sending anyway",
                    self.config.name,
                    self.config.clear_channel_timeout.as_secs()
                ),
                TxDecision::Send => {}
            }
            let Some(frame) = frames.pop_front() else {
                continue;
            };
            let framed = kiss::frame(&frame);
            for chunk in framed.chunks(s.write_chunk) {
                if let Err(e) = bounded(
                    "KISS write",
                    GATT_TIMEOUT,
                    s.peripheral
                        .write(&s.kiss_tx, chunk, WriteType::WithResponse),
                )
                .await
                {
                    return End::Fault(BenshiFault::WriteFailed(e));
                }
            }
            tracing::debug!(
                "BenshiKISSInterface[{}]: wrote {} byte AX.25 frame ({} left of this packet)",
                self.config.name,
                frame.len(),
                frames.len()
            );
            gate.on_written(epoch.elapsed(), framed.len());
            if frames.is_empty() {
                pending = None;
            }
        }
    }

    async fn on_kiss_bytes(
        &self,
        deframer: &mut KissByteDeframer,
        reassembler: &mut Reassembler,
        now: Duration,
        bytes: &[u8],
    ) -> Option<End> {
        for event in deframer.feed(bytes) {
            let KissEvent::Data(frame) = event else {
                continue;
            };
            let Some(received) =
                classify_frame(&frame, (&self.config.dst_call, self.config.dst_ssid))
            else {
                continue;
            };
            self.rxb.fetch_add(frame.len() as u64, Ordering::Relaxed);
            let payload = match received {
                Received::Packet(p) => p.to_vec(),
                Received::Segment {
                    source,
                    first,
                    remaining,
                    data,
                } => match reassembler.push(source, first, remaining, data, now) {
                    Some(p) => p,
                    None => continue,
                },
            };
            if payload.is_empty() {
                continue;
            }
            tracing::debug!(
                "BenshiKISSInterface[{}]: received {} byte packet",
                self.config.name,
                payload.len()
            );
            let msg = TransportMessage::Inbound(InboundPacket {
                raw: Bytes::from(payload),
                interface_id: self.id,
                rssi: None,
                snr: None,
                q: None,
            });
            if self.transport_tx.send(msg).await.is_err() {
                return Some(End::Closed);
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn link_states_track_each_interface_until_it_stops() {
        publish_link_state("Test radio A", &BenshiLinkState::Connecting);
        publish_link_state("Test radio A", &BenshiLinkState::TransmitStuck);
        assert_eq!(
            link_state("Test radio A"),
            Some(BenshiLinkState::TransmitStuck)
        );
        assert!(link_states().iter().any(|(n, _)| n == "Test radio A"));
        publish_link_state("Test radio A", &BenshiLinkState::Stopped);
        assert_eq!(link_state("Test radio A"), None);
    }
}
