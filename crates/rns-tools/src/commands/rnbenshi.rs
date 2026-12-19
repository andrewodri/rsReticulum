//! rnbenshi-rs — probe a Benshi radio (Radtel RT-660, VGC VR-N76, BTech
//! UV-PRO…) over Bluetooth LE to learn which TNC data path it offers.
//!
//! This is a bring-up tool for the Benshi interface work, not a Reticulum
//! interface. It scans, dumps GATT, asks the radio for its device info,
//! listens for packets on both data paths, and sends test AX.25 UI frames.

use std::collections::BTreeSet;
use std::process;
use std::time::{Duration, Instant};

use btleplug::api::{
    Central, CharPropFlags, Characteristic, Manager as _, Peripheral as _,
    RetrievePeripheralsOptions, ScanFilter, WriteType,
};
use btleplug::platform::{Adapter, Manager, Peripheral};
use clap::{Parser, Subcommand, ValueEnum};
use futures::StreamExt;
use uuid::Uuid;

use rns_interface::ax25kiss::parse_callsign_ssid;
use rns_interface::benshi::{self, DevInfo, FragmentReassembler, Message};
use rns_interface::benshi_kiss::radios::{PickerEntry, RadioStore, SavedRadio, picker_entries};
use rns_interface::kiss::{self, KissDeframer};

#[derive(Parser)]
#[command(
    name = "rnbenshi-rs",
    about = "Probe a Benshi radio's Bluetooth LE TNC",
    disable_version_flag = true
)]
struct Args {
    #[command(subcommand)]
    command: Cmd,
    /// Seconds to scan before giving up on finding the device
    #[arg(long, default_value_t = 10, global = true)]
    scan_secs: u64,
    /// Reticulum config directory whose storage holds the saved radios
    #[arg(long, global = true)]
    config: Option<String>,
}

#[derive(Subcommand)]
enum Cmd {
    /// List nearby BLE devices, marking ones that offer a Benshi or KISS service
    Scan {
        /// Show every device, not only likely radios
        #[arg(long)]
        all: bool,
    },
    /// List radios the way an app's picker would (BenshiKISSInterface discovery)
    Radios,
    /// Pick a radio with the BLE KISS service, give it a nickname, save it,
    /// and optionally make it the default that BenshiKISSInterface connects
    /// to when its `device` is left out
    Pick {
        /// Turn on frequency and radio control for the picked radio: list only
        /// radios that have the Benshi command service (feature toggle; radio
        /// control is not implemented yet)
        #[arg(long, conflicts_with = "no_radio_control")]
        radio_control: bool,
        /// Turn radio control off for the picked radio
        #[arg(long)]
        no_radio_control: bool,
    },
    /// List saved radios
    Saved,
    /// Forget a saved radio
    Forget {
        /// Identifier or nickname
        radio: String,
    },
    /// Connect, dump services and characteristics, and query device info
    Inspect {
        /// Device name (substring, case-insensitive), identifier or address
        device: String,
    },
    /// Print packets arriving on the KISS and command data paths
    Listen {
        device: String,
        /// Seconds to listen (0 = until Ctrl-C)
        #[arg(long, default_value_t = 0)]
        secs: u64,
    },
    /// Transmit AX.25 UI frames carrying a test payload
    Send {
        device: String,
        /// Your callsign, e.g. VA3XYZ or VA3XYZ-7
        #[arg(long)]
        callsign: String,
        /// Which path to transmit on
        #[arg(long, value_enum, default_value_t = Path::Kiss)]
        via: Path,
        /// Digipeater path, comma separated (e.g. WIDE1-1); empty for none
        #[arg(long, default_value = "WIDE1-1")]
        path: String,
        /// Payload text. The default is an APRS status report (leading '>'),
        /// so iGates pass it to APRS-IS and it shows up on aprs.fi.
        #[arg(long, default_value = ">rnbenshi-rs BLE TX test")]
        text: String,
        /// Send one frame per listed total AX.25 frame size (header included),
        /// padding the payload with digits, e.g. --sizes 100,200,300,400,516.
        /// Overrides --count.
        #[arg(long, value_delimiter = ',')]
        sizes: Vec<usize>,
        /// Number of frames
        #[arg(short = 'n', long, default_value_t = 1, value_parser = clap::value_parser!(u32).range(1..))]
        count: u32,
        /// Seconds between frames
        #[arg(long, default_value_t = 5.0)]
        interval: f64,
        /// Seconds to keep listening after the last frame
        #[arg(long, default_value_t = 10)]
        linger: u64,
    },
    /// Turn the radio off or on over Bluetooth (SET_HT_ON_OFF), e.g. to try to
    /// clear a TNC that stopped transmitting
    Power {
        device: String,
        #[arg(value_enum)]
        action: Power,
        /// Seconds to stay off during a cycle
        #[arg(long, default_value_t = 3.0)]
        wait: f64,
    },
    /// Write a run of KISS frame delimiters (0xC0) to the BLE KISS TX
    /// characteristic, to reset a TNC stuck mid-frame
    KissFlush {
        device: String,
        /// Number of 0xC0 bytes
        #[arg(long, default_value_t = 32)]
        count: usize,
    },
    /// Send one raw Benshi command (hex, e.g. 0002000403) and print the reply
    Raw {
        device: String,
        hex: String,
        /// Seconds to wait for a reply
        #[arg(long, default_value_t = 3.0)]
        wait: f64,
    },
}

#[derive(Clone, Copy, ValueEnum, PartialEq, Eq)]
enum Power {
    Off,
    On,
    /// Off, wait, then on
    Cycle,
}

#[derive(Clone, Copy, ValueEnum, PartialEq, Eq)]
enum Path {
    /// Standard BLE KISS service
    Kiss,
    /// Benshi command service (HT_SEND_DATA)
    Command,
}

fn uuid(s: &str) -> Uuid {
    Uuid::parse_str(s).expect("constant UUID")
}

fn t0() -> &'static Instant {
    static T0: std::sync::OnceLock<Instant> = std::sync::OnceLock::new();
    T0.get_or_init(Instant::now)
}

macro_rules! log {
    ($($arg:tt)*) => {
        println!("[{:>8.3}] {}", t0().elapsed().as_secs_f64(), format!($($arg)*))
    };
}

pub fn main() {
    let _ = t0();
    let args = Args::parse();
    let rt = tokio::runtime::Builder::new_multi_thread()
        .enable_all()
        .build()
        .expect("tokio runtime");
    if let Err(e) = rt.block_on(run(args)) {
        eprintln!("error: {e}");
        process::exit(1);
    }
}

async fn run(args: Args) -> Result<(), String> {
    let store_path = store_path(args.config.as_deref());
    // Saved-radio commands need no Bluetooth.
    match &args.command {
        Cmd::Saved => return saved_cmd(&store_path),
        Cmd::Forget { radio } => {
            let mut store = RadioStore::load(&store_path)?;
            let r = store
                .forget(radio)
                .ok_or_else(|| format!("no saved radio {radio}"))?;
            store.save(&store_path)?;
            println!("forgot {} ({})", r.label(), r.id);
            return Ok(());
        }
        _ => {}
    }
    let manager = Manager::new().await.map_err(err("BLE manager"))?;
    let adapter = manager
        .adapters()
        .await
        .map_err(err("list adapters"))?
        .into_iter()
        .next()
        .ok_or("no Bluetooth adapter found (on macOS, allow Bluetooth for your terminal app in System Settings > Privacy & Security > Bluetooth)")?;
    let scan = Duration::from_secs(args.scan_secs);
    // Device arguments may also name a saved radio's nickname, or "default".
    let saved = |device: String| saved_device(&store_path, device);
    match args.command {
        Cmd::Pick {
            radio_control,
            no_radio_control,
        } => {
            let toggle = match (radio_control, no_radio_control) {
                (true, _) => Some(true),
                (_, true) => Some(false),
                _ => None,
            };
            pick_cmd(&store_path, scan, toggle).await
        }
        Cmd::Saved | Cmd::Forget { .. } => unreachable!("handled above"),
        Cmd::Scan { all } => scan_cmd(&adapter, scan, all).await,
        Cmd::Radios => {
            let radios = rns_interface::benshi_kiss::link::scan_benshi_radios(scan).await?;
            if radios.is_empty() {
                println!("no radios found");
            }
            for r in radios {
                println!(
                    "{}  {:<12} rssi {:>4}  kiss {}  command {}  {}",
                    r.id,
                    r.name.unwrap_or_default(),
                    r.rssi.map(|v| v.to_string()).unwrap_or_else(|| "-".into()),
                    r.kiss_service,
                    r.command_service,
                    if r.connected_to_os {
                        "connected to this computer"
                    } else {
                        "advertising"
                    }
                );
            }
            Ok(())
        }
        Cmd::Inspect { device } => {
            let device = saved(device)?;
            let p = connect(&adapter, &device, scan).await?;
            let r = inspect(&p).await;
            let _ = p.disconnect().await;
            r
        }
        Cmd::Listen { device, secs } => {
            let device = saved(device)?;
            let p = connect(&adapter, &device, scan).await?;
            let r = listen(&p, secs, None).await;
            let _ = p.disconnect().await;
            r
        }
        Cmd::Send {
            device,
            callsign,
            via,
            path,
            text,
            sizes,
            count,
            interval,
            linger,
        } => {
            let src = parse_callsign_ssid(&callsign)?;
            let digis = path
                .split(',')
                .map(str::trim)
                .filter(|d| !d.is_empty())
                .map(parse_callsign_ssid)
                .collect::<Result<Vec<_>, _>>()?;
            let header = ax25_ui_header(("APZRNS", 0), (&src.0, src.1), &digis);
            let frames: Vec<Vec<u8>> = if sizes.is_empty() {
                let mut frame = header.clone();
                frame.extend_from_slice(text.as_bytes());
                vec![frame]
            } else {
                sizes
                    .iter()
                    .map(|&size| padded_frame(&header, size))
                    .collect::<Result<_, _>>()?
            };
            let count = if sizes.is_empty() {
                count
            } else {
                frames.len() as u32
            };
            let device = saved(device)?;
            let p = connect(&adapter, &device, scan).await?;
            let plan = SendPlan {
                via,
                frames,
                count,
                interval: Duration::from_secs_f64(interval.max(0.0)),
            };
            let r = listen(&p, linger, Some(plan)).await;
            let _ = p.disconnect().await;
            r
        }
        Cmd::Power {
            device,
            action,
            wait,
        } => {
            let device = saved(device)?;
            let p = connect(&adapter, &device, scan).await?;
            let r = power_cmd(&p, action, Duration::from_secs_f64(wait.max(0.0))).await;
            let _ = p.disconnect().await;
            r
        }
        Cmd::KissFlush { device, count } => {
            let device = saved(device)?;
            let p = connect(&adapter, &device, scan).await?;
            let r = kiss_flush(&p, count).await;
            let _ = p.disconnect().await;
            r
        }
        Cmd::Raw { device, hex, wait } => {
            let device = saved(device)?;
            let p = connect(&adapter, &device, scan).await?;
            let r = raw_cmd(&p, &hex, Duration::from_secs_f64(wait.max(0.0))).await;
            let _ = p.disconnect().await;
            r
        }
    }
}

async fn power_cmd(p: &Peripheral, action: Power, wait: Duration) -> Result<(), String> {
    let mut link = CommandLink::open(p).await?;
    let set = |on: bool| Message::basic(SET_HT_ON_OFF, [u8::from(on)]);
    let steps: &[bool] = match action {
        Power::Off => &[false],
        Power::On => &[true],
        Power::Cycle => &[false, true],
    };
    for (i, &on) in steps.iter().enumerate() {
        if i > 0 {
            log!("waiting {:.1} s", wait.as_secs_f64());
            tokio::time::sleep(wait).await;
        }
        let reply = link.request(&set(on), Duration::from_secs(3)).await?;
        log!(
            "power {}: {:?}",
            if on { "on" } else { "off" },
            reply.reply_status()
        );
    }
    Ok(())
}

async fn kiss_flush(p: &Peripheral, count: usize) -> Result<(), String> {
    let tx = find_char(p, benshi::KISS_TX_CHAR_UUID).ok_or("no BLE KISS TX characteristic")?;
    let bytes = vec![0xC0u8; count.max(1)];
    for chunk in bytes.chunks(20) {
        p.write(&tx, chunk, WriteType::WithResponse)
            .await
            .map_err(err("KISS write"))?;
    }
    log!("wrote {} KISS delimiter bytes", bytes.len());
    Ok(())
}

async fn raw_cmd(p: &Peripheral, hex_msg: &str, wait: Duration) -> Result<(), String> {
    let bytes = hex::decode(hex_msg.trim()).map_err(err("hex"))?;
    let msg =
        Message::parse(&bytes).ok_or("not a Benshi command message (need at least 4 bytes)")?;
    let mut link = CommandLink::open(p).await?;
    let reply = link.request(&msg, wait).await?;
    log!("reply status {:?}", reply.reply_status());
    Ok(())
}

/// Basic command 21: the body is one byte, 1 = on, 0 = off.
const SET_HT_ON_OFF: u16 = 21;

fn err<E: std::fmt::Display>(what: &'static str) -> impl Fn(E) -> String {
    move |e| format!("{what}: {e}")
}

async fn scan_cmd(adapter: &Adapter, dur: Duration, all: bool) -> Result<(), String> {
    adapter
        .start_scan(ScanFilter::default())
        .await
        .map_err(err("start scan"))?;
    log!("scanning for {}s…", dur.as_secs());
    tokio::time::sleep(dur).await;
    let _ = adapter.stop_scan().await;
    let kiss = uuid(benshi::KISS_SERVICE_UUID);
    let cmd = uuid(benshi::COMMAND_SERVICE_UUID);
    let mut shown = 0;
    for p in adapter
        .peripherals()
        .await
        .map_err(err("list peripherals"))?
    {
        let Ok(Some(props)) = p.properties().await else {
            continue;
        };
        let has_kiss = props.services.contains(&kiss);
        let has_cmd = props.services.contains(&cmd);
        let name = props.local_name.clone().unwrap_or_default();
        // CoreBluetooth often hides the radio's 128-bit service until connect,
        // so a known product name is the other way to spot one.
        let by_name = benshi::RADIO_NAMES
            .iter()
            .any(|k| name.to_uppercase().contains(k));
        if !all && !has_kiss && !has_cmd && name.is_empty() {
            continue;
        }
        shown += 1;
        let mut tags = Vec::new();
        if by_name && !has_cmd {
            tags.push("RADIO-NAME");
        }
        if has_cmd {
            tags.push("BENSHI-CMD");
        }
        if has_kiss {
            tags.push("BLE-KISS");
        }
        println!(
            "{:<38} {:>4} dBm  {:<24} {}",
            p.id().to_string(),
            props
                .rssi
                .map(|r| r.to_string())
                .unwrap_or_else(|| "?".into()),
            name,
            tags.join(" ")
        );
        if !props.services.is_empty() {
            let s: Vec<String> = props.services.iter().map(|u| u.to_string()).collect();
            println!("    advertised services: {}", s.join(", "));
        }
        for (id, data) in &props.manufacturer_data {
            println!("    manufacturer 0x{id:04x}: {}", hex::encode(data));
        }
    }
    if shown == 0 {
        println!("no named devices found; try --all, or wake the radio's Bluetooth");
    }
    Ok(())
}

/// Whether a peripheral matches the user's target by identifier, address or
/// name. Advertised names are often truncated ("RT-6" for "RT-660"), so a
/// short name that is a prefix of the target also matches.
async fn matches(p: &Peripheral, want: &str) -> bool {
    let props = p.properties().await.ok().flatten();
    let name = props
        .as_ref()
        .and_then(|pr| pr.local_name.clone())
        .unwrap_or_default()
        .to_lowercase();
    let addr = props.map(|pr| pr.address.to_string().to_lowercase());
    p.id().to_string().to_lowercase() == want
        || addr.as_deref() == Some(want)
        || (!name.is_empty() && name.contains(want))
        || (name.len() >= 3 && want.starts_with(&name))
}

/// A radio that is bonded and already connected to the OS stops advertising,
/// so a scan never sees it. Ask the OS for connected radios first, and for a
/// known identifier (CoreBluetooth only).
async fn retrieve_known(adapter: &Adapter, want: &str) -> Option<Peripheral> {
    let mut opts = RetrievePeripheralsOptions {
        identifiers: None,
        services: Some(vec![
            uuid(benshi::COMMAND_SERVICE_UUID),
            uuid(benshi::KISS_SERVICE_UUID),
        ]),
    };
    #[cfg(any(target_os = "macos", target_os = "ios"))]
    if let Ok(id) = Uuid::parse_str(want) {
        opts.identifiers = Some(vec![id.into()]);
    }
    #[cfg(not(any(target_os = "macos", target_os = "ios")))]
    let _ = &mut opts;
    let found = match adapter.retrieve_peripherals(opts).await {
        Ok(found) => found,
        Err(e) => {
            log!("OS lookup of known radios unavailable: {e}");
            return None;
        }
    };
    for p in found {
        if matches(&p, want).await {
            return Some(p);
        }
    }
    None
}

async fn connect(adapter: &Adapter, target: &str, dur: Duration) -> Result<Peripheral, String> {
    let want = target.to_lowercase();
    if let Some(p) = retrieve_known(adapter, &want).await {
        log!(
            "{} is already known to the OS; connecting without a scan",
            p.id()
        );
        return finish_connect(p).await;
    }
    adapter
        .start_scan(ScanFilter::default())
        .await
        .map_err(err("start scan"))?;
    log!("looking for \"{target}\"…");
    let deadline = Instant::now() + dur;
    let found = loop {
        let mut hit = None;
        for p in adapter
            .peripherals()
            .await
            .map_err(err("list peripherals"))?
        {
            if matches(&p, &want).await {
                hit = Some(p);
                break;
            }
        }
        if let Some(p) = hit {
            break p;
        }
        if Instant::now() >= deadline {
            let _ = adapter.stop_scan().await;
            return Err(format!(
                "\"{target}\" not seen within {}s, and the OS has no connected radio by that name. Is the radio's Bluetooth on, and is it not connected to the phone app?",
                dur.as_secs()
            ));
        }
        tokio::time::sleep(Duration::from_millis(250)).await;
    };
    let _ = adapter.stop_scan().await;
    log!("found {}, connecting…", found.id());
    finish_connect(found).await
}

async fn finish_connect(found: Peripheral) -> Result<Peripheral, String> {
    let started = Instant::now();
    tokio::time::timeout(Duration::from_secs(20), found.connect())
        .await
        .map_err(|_| "connect timed out after 20s".to_string())?
        .map_err(err("connect"))?;
    log!("connected in {} ms", started.elapsed().as_millis());
    tokio::time::timeout(Duration::from_secs(20), found.discover_services())
        .await
        .map_err(|_| "service discovery timed out after 20s".to_string())?
        .map_err(err("discover services"))?;
    log!("MTU reported by the stack: {}", found.mtu());
    if let Ok(Some(props)) = found.properties().await {
        log!(
            "name {:?}, address {}",
            props.local_name.unwrap_or_default(),
            props.address
        );
    }
    Ok(found)
}

fn find_char(p: &Peripheral, id: &str) -> Option<Characteristic> {
    let id = uuid(id);
    p.characteristics().into_iter().find(|c| c.uuid == id)
}

fn props_str(f: CharPropFlags) -> String {
    let names = [
        (CharPropFlags::READ, "read"),
        (CharPropFlags::WRITE, "write"),
        (CharPropFlags::WRITE_WITHOUT_RESPONSE, "write-no-rsp"),
        (CharPropFlags::NOTIFY, "notify"),
        (CharPropFlags::INDICATE, "indicate"),
        (CharPropFlags::AUTHENTICATED_SIGNED_WRITES, "signed"),
        (CharPropFlags::EXTENDED_PROPERTIES, "ext"),
    ];
    names
        .iter()
        .filter(|(flag, _)| f.contains(*flag))
        .map(|(_, n)| *n)
        .collect::<Vec<_>>()
        .join(",")
}

fn known(u: &Uuid) -> &'static str {
    let s = u.to_string();
    match s.as_str() {
        benshi::KISS_SERVICE_UUID => "BLE KISS service",
        benshi::KISS_TX_CHAR_UUID => "BLE KISS TX",
        benshi::KISS_RX_CHAR_UUID => "BLE KISS RX",
        benshi::COMMAND_SERVICE_UUID => "Benshi command service",
        benshi::COMMAND_WRITE_CHAR_UUID => "Benshi command write",
        benshi::COMMAND_INDICATE_CHAR_UUID => "Benshi command indicate",
        _ => "",
    }
}

async fn inspect(p: &Peripheral) -> Result<(), String> {
    println!("\nGATT:");
    for s in p.services() {
        println!("  service {} {}", s.uuid, known(&s.uuid));
        for c in &s.characteristics {
            println!(
                "    char {} [{}] {}",
                c.uuid,
                props_str(c.properties),
                known(&c.uuid)
            );
            if c.properties.contains(CharPropFlags::READ)
                && let Ok(Ok(v)) = tokio::time::timeout(Duration::from_secs(3), p.read(c)).await
            {
                let text: String = v
                    .iter()
                    .map(|&b| {
                        if (0x20..0x7f).contains(&b) {
                            b as char
                        } else {
                            '.'
                        }
                    })
                    .collect();
                println!("      value {} \"{text}\"", hex::encode(&v));
            }
        }
    }
    let has_kiss = find_char(p, benshi::KISS_TX_CHAR_UUID).is_some()
        && find_char(p, benshi::KISS_RX_CHAR_UUID).is_some();
    let has_cmd = find_char(p, benshi::COMMAND_WRITE_CHAR_UUID).is_some()
        && find_char(p, benshi::COMMAND_INDICATE_CHAR_UUID).is_some();
    println!(
        "\nData paths: BLE KISS {}, Benshi command {}",
        if has_kiss { "present" } else { "absent" },
        if has_cmd { "present" } else { "absent" }
    );
    if has_cmd {
        let mut cmd = CommandLink::open(p).await?;
        let reply = cmd
            .request(&Message::get_dev_info(), Duration::from_secs(5))
            .await?;
        match DevInfo::parse_reply(&reply.body) {
            Ok(info) => println!(
                "Device info: vendor {} product 0x{:04x} hw {} firmware {} channels {}",
                info.vendor_id, info.product_id, info.hw_ver, info.soft_ver, info.channel_count
            ),
            Err(status) => println!("GET_DEV_INFO refused: {status:?}"),
        }
        println!("  raw reply body: {}", hex::encode(&reply.body));
        let reply = cmd
            .request(
                &Message::basic(benshi::CMD_READ_BSS_SETTINGS, Vec::new()),
                Duration::from_secs(5),
            )
            .await;
        match reply {
            Ok(r) => println!("READ_BSS_SETTINGS reply body: {}", hex::encode(&r.body)),
            Err(e) => println!("READ_BSS_SETTINGS: {e}"),
        }
    }
    Ok(())
}

/// Request/reply over the command characteristics, without the event loop.
struct CommandLink<'a> {
    p: &'a Peripheral,
    write: Characteristic,
    stream: std::pin::Pin<Box<dyn futures::Stream<Item = btleplug::api::ValueNotification> + Send>>,
}

impl<'a> CommandLink<'a> {
    async fn open(p: &'a Peripheral) -> Result<Self, String> {
        let write = find_char(p, benshi::COMMAND_WRITE_CHAR_UUID).ok_or("no command write char")?;
        let ind =
            find_char(p, benshi::COMMAND_INDICATE_CHAR_UUID).ok_or("no command indicate char")?;
        let stream = p.notifications().await.map_err(err("notifications"))?;
        p.subscribe(&ind)
            .await
            .map_err(err("subscribe command indicate"))?;
        Ok(Self { p, write, stream })
    }

    async fn request(&mut self, msg: &Message, wait: Duration) -> Result<Message, String> {
        log!("cmd > {}", hex::encode(msg.to_bytes()));
        self.p
            .write(&self.write, &msg.to_bytes(), WriteType::WithResponse)
            .await
            .map_err(err("command write"))?;
        let want = uuid(benshi::COMMAND_INDICATE_CHAR_UUID);
        let deadline = tokio::time::Instant::now() + wait;
        loop {
            let n = tokio::time::timeout_at(deadline, self.stream.next())
                .await
                .map_err(|_| format!("no reply to command {} within {:?}", msg.command, wait))?
                .ok_or("notification stream ended (radio disconnected?)")?;
            if n.uuid != want {
                continue;
            }
            log!("cmd < {}", hex::encode(&n.value));
            if let Some(m) = Message::parse(&n.value)
                && m.is_reply
                && m.group == msg.group
                && m.command == msg.command
            {
                return Ok(m);
            }
        }
    }
}

struct SendPlan {
    via: Path,
    frames: Vec<Vec<u8>>,
    count: u32,
    interval: Duration,
}

async fn listen(p: &Peripheral, secs: u64, plan: Option<SendPlan>) -> Result<(), String> {
    let kiss_rx = find_char(p, benshi::KISS_RX_CHAR_UUID);
    let kiss_tx = find_char(p, benshi::KISS_TX_CHAR_UUID);
    let cmd_ind = find_char(p, benshi::COMMAND_INDICATE_CHAR_UUID);
    let cmd_wr = find_char(p, benshi::COMMAND_WRITE_CHAR_UUID);
    let mut stream = p.notifications().await.map_err(err("notifications"))?;
    if let Some(c) = &kiss_rx {
        p.subscribe(c).await.map_err(err("subscribe KISS RX"))?;
        log!("subscribed to BLE KISS RX");
    }
    if let (Some(ind), Some(wr)) = (&cmd_ind, &cmd_wr) {
        p.subscribe(ind)
            .await
            .map_err(err("subscribe command indicate"))?;
        log!("subscribed to Benshi command indications");
        // Registering HT_STATUS_CHANGED also turns on DATA_RXD; the RT-660
        // rejects registering DATA_RXD by itself (INVALID_PARAMETER).
        let m = Message::register_notification(benshi::EVENT_HT_STATUS_CHANGED);
        p.write(wr, &m.to_bytes(), WriteType::WithResponse)
            .await
            .map_err(|e| {
                let e = e.to_string();
                if rns_interface::benshi_kiss::is_pairing_error(&e) {
                    format!(
                        "register notification: {e}\n{}; {}",
                        "the radio's pairing with this computer is out of date (the radio was reset or paired with another device)",
                        rns_interface::benshi_kiss::PAIRING_FIX
                    )
                } else {
                    format!("register notification: {e}")
                }
            })?;
        log!(
            "cmd > {} (register HT_STATUS_CHANGED)",
            hex::encode(m.to_bytes())
        );
    }
    if kiss_rx.is_none() && cmd_ind.is_none() {
        return Err("radio offers neither the BLE KISS nor the Benshi command service".into());
    }

    let kiss_rx_id = uuid(benshi::KISS_RX_CHAR_UUID);
    let cmd_ind_id = uuid(benshi::COMMAND_INDICATE_CHAR_UUID);
    let mut deframer = KissDeframer::new();
    let mut reasm = FragmentReassembler::new();
    let mut unknown_cmds = BTreeSet::new();

    let mut sent = 0u32;
    // Command path: one HT_SEND_DATA fragment in flight, the next one sent when
    // the radio replies, as HT Commander does.
    let mut queue: std::collections::VecDeque<benshi::TncFragment> = Default::default();
    let mut in_flight: Option<Instant> = None;
    let mut next_send = tokio::time::Instant::now() + Duration::from_millis(500);
    let total = plan.as_ref().map(|pl| pl.count).unwrap_or(0);
    let mut end = if secs == 0 && plan.is_none() {
        None
    } else if plan.is_none() {
        Some(tokio::time::Instant::now() + Duration::from_secs(secs))
    } else {
        None
    };
    let mut status_tick = tokio::time::interval(Duration::from_secs(5));
    status_tick.tick().await;

    loop {
        let send_due = plan.is_some() && sent < total;
        tokio::select! {
            _ = tokio::signal::ctrl_c() => { log!("interrupted"); break; }
            _ = async { tokio::time::sleep_until(end.unwrap()).await }, if end.is_some() => break,
            _ = tokio::time::sleep_until(next_send), if send_due => {
                let pl = plan.as_ref().unwrap();
                sent += 1;
                send_frame(p, pl, kiss_tx.as_ref(), cmd_wr.as_ref(), sent, &mut queue).await?;
                if in_flight.is_none() {
                    in_flight = send_next_fragment(p, cmd_wr.as_ref(), &mut queue).await?;
                }
                if sent == total {
                    end = Some(tokio::time::Instant::now() + Duration::from_secs(secs));
                } else {
                    next_send = tokio::time::Instant::now() + pl.interval;
                }
            }
            _ = status_tick.tick() => {
                if !p.is_connected().await.unwrap_or(false) {
                    return Err("radio disconnected".into());
                }
            }
            n = stream.next() => {
                let Some(n) = n else { return Err("notification stream ended (radio disconnected?)".into()) };
                if n.uuid == kiss_rx_id {
                    log!("kiss < {} bytes: {}", n.value.len(), hex::encode(&n.value));
                    for (cmd, payload) in deframer.feed(&n.value) {
                        log!("KISS frame cmd 0x{cmd:02x}: {}", describe_ax25(&payload));
                    }
                } else if n.uuid == cmd_ind_id {
                    let Some(m) = Message::parse(&n.value) else {
                        log!("cmd < short indication {}", hex::encode(&n.value));
                        continue;
                    };
                    if let Some(frag) = m.data_rxd() {
                        log!(
                            "DATA_RXD fragment id {} final {} channel {:?}: {} bytes",
                            frag.fragment_id, frag.is_final, frag.channel_id, frag.data.len()
                        );
                        if let Some(pkt) = reasm.push(&frag) {
                            log!("TNC packet: {}", describe_ax25(&pkt));
                        }
                    } else if let Some(st) = m.ht_status_event() {
                        log!(
                            "status: {}{}{} rssi {:?}",
                            if st.in_tx { "TRANSMITTING" } else { "idle" },
                            if st.in_rx { ", receiving" } else { "" },
                            if st.squelch_open { ", squelch open" } else { "" },
                            st.rssi
                        );
                    } else if m.is_reply && m.command == benshi::CMD_HT_SEND_DATA {
                        let took = in_flight.take().map(|t| t.elapsed().as_millis());
                        log!("HT_SEND_DATA reply {:?} after {:?} ms", m.reply_status(), took);
                        in_flight = send_next_fragment(p, cmd_wr.as_ref(), &mut queue).await?;
                    } else if m.is_reply {
                        log!("cmd < reply to {} status {:?}: {}", m.command, m.reply_status(), hex::encode(&m.body));
                    } else {
                        if unknown_cmds.insert((m.group, m.command, m.body.first().copied())) {
                            log!("cmd < group {} cmd {} (first of its kind): {}", m.group, m.command, hex::encode(&m.body));
                        }
                    }
                } else {
                    log!("notify from {}: {}", n.uuid, hex::encode(&n.value));
                }
            }
        }
    }
    Ok(())
}

async fn send_frame(
    p: &Peripheral,
    pl: &SendPlan,
    kiss_tx: Option<&Characteristic>,
    cmd_wr: Option<&Characteristic>,
    n: u32,
    queue: &mut std::collections::VecDeque<benshi::TncFragment>,
) -> Result<(), String> {
    match pl.via {
        Path::Kiss => {
            let tx = kiss_tx.ok_or("radio has no BLE KISS TX characteristic; try --via command")?;
            let frame = &pl.frames[(n as usize - 1) % pl.frames.len()];
            let bytes = kiss::frame(frame);
            let chunk = (usize::from(p.mtu()).saturating_sub(3)).max(20);
            let started = Instant::now();
            for part in bytes.chunks(chunk) {
                p.write(tx, part, WriteType::WithResponse)
                    .await
                    .map_err(err("KISS write"))?;
            }
            log!(
                "kiss > frame {n}: {} bytes in {} write(s), acknowledged in {} ms",
                bytes.len(),
                bytes.len().div_ceil(chunk),
                started.elapsed().as_millis()
            );
        }
        Path::Command => {
            if cmd_wr.is_none() {
                return Err("radio has no Benshi command service; try --via kiss".into());
            }
            let frame = &pl.frames[(n as usize - 1) % pl.frames.len()];
            let frags = benshi::fragment_packet(frame, benshi::MAX_TNC_FRAGMENT);
            log!(
                "frame {n}: {} bytes queued as {} HT_SEND_DATA fragment(s)",
                frame.len(),
                frags.len()
            );
            queue.extend(frags);
        }
    }
    Ok(())
}

/// Write the next queued fragment, if any; returns when it went out.
async fn send_next_fragment(
    p: &Peripheral,
    cmd_wr: Option<&Characteristic>,
    queue: &mut std::collections::VecDeque<benshi::TncFragment>,
) -> Result<Option<Instant>, String> {
    let (Some(wr), Some(f)) = (cmd_wr, queue.pop_front()) else {
        return Ok(None);
    };
    let m = Message::ht_send_data(&f);
    p.write(wr, &m.to_bytes(), WriteType::WithResponse)
        .await
        .map_err(err("HT_SEND_DATA write"))?;
    log!(
        "cmd > {} (HT_SEND_DATA frag {})",
        hex::encode(m.to_bytes()),
        f.fragment_id
    );
    Ok(Some(Instant::now()))
}

/// AX.25 UI header with an optional digipeater path (unlike
/// `ax25kiss::build_ax25_header`, which has none).
/// A frame of exactly `size` bytes: `header`, then ">size N " and digits.
fn padded_frame(header: &[u8], size: usize) -> Result<Vec<u8>, String> {
    let label = format!(">size {size} ");
    if size < header.len() + label.len() {
        return Err(format!("size {size} is smaller than the header and label"));
    }
    let mut f = header.to_vec();
    f.extend_from_slice(label.as_bytes());
    let mut d = b'0';
    while f.len() < size {
        f.push(d);
        d = if d == b'9' { b'0' } else { d + 1 };
    }
    Ok(f)
}

fn ax25_ui_header(dst: (&str, u8), src: (&str, u8), digis: &[(String, u8)]) -> Vec<u8> {
    fn push(out: &mut Vec<u8>, call: &str, ssid: u8, last: bool) {
        let call = call.as_bytes();
        for i in 0..6 {
            out.push(call.get(i).copied().unwrap_or(b' ') << 1);
        }
        out.push(0x60 | ((ssid & 0x0F) << 1) | u8::from(last));
    }
    let mut out = Vec::with_capacity(16 + 7 * digis.len());
    push(&mut out, dst.0, dst.1, false);
    push(&mut out, src.0, src.1, digis.is_empty());
    for (i, (call, ssid)) in digis.iter().enumerate() {
        push(&mut out, call, *ssid, i + 1 == digis.len());
    }
    out.extend_from_slice(&[0x03, 0xF0]);
    out
}

/// One-line summary of an AX.25 frame, or hex if it does not look like one.
fn describe_ax25(frame: &[u8]) -> String {
    fn addr(b: &[u8]) -> String {
        let call: String = b[..6]
            .iter()
            .map(|c| (c >> 1) as char)
            .collect::<String>()
            .trim_end()
            .to_string();
        let ssid = (b[6] >> 1) & 0x0F;
        if ssid == 0 {
            call
        } else {
            format!("{call}-{ssid}")
        }
    }
    if frame.len() < 16 {
        return format!("{} bytes: {}", frame.len(), hex::encode(frame));
    }
    let mut i = 14;
    let mut via = Vec::new();
    while frame[i - 1] & 1 == 0 && i + 7 <= frame.len() {
        via.push(addr(&frame[i..i + 7]));
        i += 7;
    }
    if i + 2 > frame.len() {
        return format!("{} bytes: {}", frame.len(), hex::encode(frame));
    }
    let info = &frame[i + 2..];
    let printable = info.iter().all(|&b| (0x20..0x7f).contains(&b));
    format!(
        "{} > {}{} ctrl 0x{:02x} pid 0x{:02x}, {} info bytes: {}",
        addr(&frame[7..14]),
        addr(&frame[0..7]),
        if via.is_empty() {
            String::new()
        } else {
            format!(" via {}", via.join(","))
        },
        frame[i],
        frame[i + 1],
        info.len(),
        if printable {
            format!("\"{}\"", String::from_utf8_lossy(info))
        } else {
            hex::encode(info)
        }
    )
}

// ---- Radio picker ---------------------------------------------------------

fn store_path(config: Option<&str>) -> std::path::PathBuf {
    let dir = rns_runtime::platform::resolve_config_dir(config);
    RadioStore::path_in(&rns_runtime::platform::StoragePaths::from_config_dir(&dir).storage_dir)
}

/// A device argument naming a saved radio (nickname or "default") becomes its
/// identifier; anything else is used as it is.
fn saved_device(path: &std::path::Path, device: String) -> Result<String, String> {
    let resolved = match RadioStore::load(path) {
        Ok(store) => store.resolve_device(&device)?,
        Err(e) if device.trim().eq_ignore_ascii_case("default") => return Err(e),
        Err(e) => {
            log!("{e}; using {device:?} as given");
            device.trim().to_string()
        }
    };
    if resolved != device.trim() {
        log!("using saved radio {resolved}");
    }
    Ok(resolved)
}

async fn prompt(question: String) -> Option<String> {
    tokio::task::spawn_blocking(move || {
        use std::io::Write as _;
        print!("{question}");
        let _ = std::io::stdout().flush();
        let mut line = String::new();
        match std::io::stdin().read_line(&mut line) {
            Ok(0) | Err(_) => None,
            Ok(_) => Some(line.trim().to_string()),
        }
    })
    .await
    .ok()
    .flatten()
}

fn command_label(c: Option<bool>) -> &'static str {
    match c {
        Some(true) => "yes",
        Some(false) => "no",
        None => "?",
    }
}

fn print_rows(rows: &[PickerEntry]) {
    println!(
        "  {:>2}  {:<10} {:<16} {:<38} {:>6}  {:<7} Status",
        "#", "Name", "Nickname", "Id", "Signal", "Command"
    );
    for (i, r) in rows.iter().enumerate() {
        let mut status = Vec::new();
        if r.is_default {
            status.push("default");
        } else if r.saved {
            status.push("saved");
        }
        if !r.in_range {
            status.push("not seen in scan");
        } else if r.connected_to_os {
            status.push("connected to this computer");
        }
        println!(
            "  {:>2}  {:<10} {:<16} {:<38} {:>6}  {:<7} {}",
            i + 1,
            r.name.as_deref().unwrap_or("?"),
            r.nickname.as_deref().unwrap_or("-"),
            r.id,
            r.rssi.map(|v| v.to_string()).unwrap_or_else(|| "-".into()),
            command_label(r.command_service),
            status.join(", ")
        );
    }
}

/// Scan, list radios with the BLE KISS service, and save the one picked.
async fn pick_cmd(
    path: &std::path::Path,
    scan: Duration,
    radio_control: Option<bool>,
) -> Result<(), String> {
    let require_command = radio_control == Some(true);
    let row = loop {
        println!(
            "Looking for radios with the BLE KISS service{} ({} s)…",
            if require_command {
                " and the Benshi command service"
            } else {
                ""
            },
            scan.as_secs()
        );
        let found = rns_interface::benshi_kiss::link::scan_benshi_radios(scan).await?;
        let store = RadioStore::load(path)?;
        let rows = picker_entries(&found, &store, require_command);
        if rows.is_empty() {
            println!(
                "No radios found. Check the radio and Bluetooth are on, and that the radio's phone app is disconnected."
            );
        } else {
            print_rows(&rows);
            if rows.iter().any(|r| r.command_service.is_none()) {
                println!(
                    "  Command ? = the radio doesn't advertise the Benshi command service; it is checked when you pick it."
                );
            }
        }
        let Some(answer) =
            prompt("Pick a radio by number, r to scan again, q to quit: ".into()).await
        else {
            return Ok(());
        };
        match answer.to_lowercase().as_str() {
            "q" | "quit" => return Ok(()),
            "r" | "" => continue,
            n => match n.parse::<usize>() {
                Ok(i) if (1..=rows.len()).contains(&i) => break rows[i - 1].clone(),
                _ => println!("{answer:?} is not on the list"),
            },
        }
    };

    let mut store = RadioStore::load(path)?;
    let mut radio = store
        .get(&row.id)
        .cloned()
        .unwrap_or_else(|| SavedRadio::new(&row.id));
    // A paired radio often isn't seen by a scan (it advertises only to the
    // host it is paired with), but can still be connected to by identifier,
    // so saved radios are checked too.
    println!(
        "Connecting to {} to check it (accept the pairing prompt if one appears)…",
        row.name.as_deref().unwrap_or(&row.id)
    );
    match rns_interface::benshi_kiss::link::check_benshi_radio(&row.id, scan).await {
        Ok(check) => {
            if !check.kiss_service {
                return Err("this radio has no BLE KISS service, so Reticulum can't use it".into());
            }
            if require_command && !check.command_service {
                return Err(
                    "this radio has no Benshi command service, so radio control can't be turned on"
                        .into(),
                );
            }
            if check.name.is_some() {
                radio.name = check.name;
            }
            radio.command_service = Some(check.command_service);
        }
        Err(e) if !row.in_range => {
            println!("Couldn't reach it ({e}); you can still change its nickname and default.");
        }
        Err(e) => return Err(e),
    }
    if let Some(on) = radio_control {
        radio.radio_control = on;
    }
    println!(
        "  Name:            {}",
        radio.name.as_deref().unwrap_or("?")
    );
    println!("  Id:              {}", radio.id);
    println!(
        "  Command service: {}",
        command_label(radio.command_service)
    );
    println!(
        "  Radio control:   {}",
        if radio.radio_control { "on" } else { "off" }
    );

    store.upsert(SavedRadio {
        nickname: None,
        ..radio.clone()
    })?;
    loop {
        let current = radio.nickname.clone().unwrap_or_default();
        let q = if current.is_empty() {
            "Nickname (Enter for none): ".to_string()
        } else {
            format!("Nickname [{current}] (Enter keeps it, - clears it): ")
        };
        let Some(answer) = prompt(q).await else {
            return Ok(());
        };
        let nickname = match answer.as_str() {
            "" => radio.nickname.clone(),
            "-" => None,
            n => Some(n.to_string()),
        };
        match store.set_nickname(&radio.id, nickname.as_deref()) {
            Ok(()) => break,
            Err(e) => println!("{e}"),
        }
    }

    let is_default = store.is_default(&radio.id);
    let suggest = is_default || store.default_radio().is_none();
    let q = format!(
        "Connect to this radio automatically (make it the default)? {} ",
        if suggest { "[Y/n]" } else { "[y/N]" }
    );
    let Some(answer) = prompt(q).await else {
        return Ok(());
    };
    let make_default = match answer.to_lowercase().as_str() {
        "" => suggest,
        a => a.starts_with('y'),
    };
    if make_default {
        store.set_default(Some(&radio.id))?;
    } else if is_default {
        store.set_default(None)?;
    }
    store.save(path)?;
    let saved = store.get(&radio.id).cloned().unwrap_or(radio);
    println!("Saved {} to {}.", saved.label(), path.display());
    if make_default {
        println!(
            "BenshiKISSInterface connects to it when the interface's device is left out or set to \"default\"."
        );
    }
    Ok(())
}

fn saved_cmd(path: &std::path::Path) -> Result<(), String> {
    let store = RadioStore::load(path)?;
    if store.radios.is_empty() {
        println!("no saved radios; pick one with `rnbenshi-rs pick`");
        return Ok(());
    }
    let rows = picker_entries(&[], &store, false);
    println!(
        "  {:<10} {:<16} {:<38} {:<7} {:<13} Default",
        "Name", "Nickname", "Id", "Command", "Radio control"
    );
    for r in rows {
        println!(
            "  {:<10} {:<16} {:<38} {:<7} {:<13} {}",
            r.name.as_deref().unwrap_or("?"),
            r.nickname.as_deref().unwrap_or("-"),
            r.id,
            command_label(r.command_service),
            if r.radio_control { "on" } else { "off" },
            if r.is_default { "yes" } else { "" }
        );
    }
    println!("saved in {}", path.display());
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use rns_interface::ax25kiss::build_ax25_header;

    #[test]
    fn describes_a_ui_frame() {
        let mut f = build_ax25_header(b"APZRNS", 0, b"VA3XYZ", 7).to_vec();
        f.extend_from_slice(b"hello");
        assert_eq!(
            describe_ax25(&f),
            "VA3XYZ-7 > APZRNS ctrl 0x03 pid 0xf0, 5 info bytes: \"hello\""
        );
        assert!(describe_ax25(&[1, 2]).starts_with("2 bytes"));
        let h = ax25_ui_header(("APZRNS", 0), ("VA3XYZ", 0), &[]);
        let f = padded_frame(&h, 300).unwrap();
        assert_eq!(f.len(), 300);
        assert!(f[16..].starts_with(b">size 300 0123"));
        assert!(padded_frame(&h, 20).is_err());
        // Without a path the header matches the existing AX.25 helper.
        assert_eq!(
            ax25_ui_header(("APZRNS", 0), ("VA3XYZ", 7), &[]),
            build_ax25_header(b"APZRNS", 0, b"VA3XYZ", 7).to_vec()
        );
        let mut g = ax25_ui_header(("APZRNS", 0), ("VA3XYZ", 0), &[("WIDE1".into(), 1)]);
        g.extend_from_slice(b">hi");
        assert_eq!(
            describe_ax25(&g),
            "VA3XYZ > APZRNS via WIDE1-1 ctrl 0x03 pid 0xf0, 3 info bytes: \">hi\""
        );
    }
}
