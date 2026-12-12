//! rnbenshi-rs — probe a Benshi radio (Radtel RT-660, VGC VR-N76, BTech
//! UV-PRO…) over Bluetooth LE to learn which TNC data path it offers.
//!
//! This is a bring-up tool for the Benshi interface work, not a Reticulum
//! interface. It scans, dumps GATT, asks the radio for its device info,
//! listens for packets on both data paths, and sends test AX.25 UI frames.
//! The `spp` mode checks the Bluetooth Classic serial port instead (macOS,
//! Linux, Android; iOS cannot open SPP to non-MFi radios).

use std::collections::BTreeSet;
use std::io::{Read, Write};
use std::process;
use std::time::{Duration, Instant};

use btleplug::api::{
    Central, CharPropFlags, Characteristic, Manager as _, Peripheral as _, ScanFilter, WriteType,
};
use btleplug::platform::{Adapter, Manager, Peripheral};
use clap::{Parser, Subcommand, ValueEnum};
use futures::StreamExt;
use uuid::Uuid;

use rns_interface::ax25kiss::{build_ax25_header, parse_callsign_ssid};
use rns_interface::benshi::{self, DevInfo, FragmentReassembler, GaiaDecoder, GaiaItem, Message};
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
}

#[derive(Subcommand)]
enum Cmd {
    /// List nearby BLE devices, marking ones that offer a Benshi or KISS service
    Scan {
        /// Show every device, not only likely radios
        #[arg(long)]
        all: bool,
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
    /// Read-only check over Bluetooth Classic SPP (a /dev/cu.* serial port):
    /// send GET_DEV_INFO and READ_BSS_SETTINGS and decode the replies.
    /// With no port, lists serial ports.
    Spp {
        /// Serial port, e.g. /dev/cu.RT-660
        port: Option<String>,
        /// Seconds to wait for each reply
        #[arg(long, default_value_t = 5)]
        secs: u64,
    },
    /// Transmit AX.25 UI frames carrying a test payload
    Send {
        device: String,
        /// Your callsign, e.g. VA3XYZ or VA3XYZ-7
        #[arg(long)]
        callsign: String,
        /// Which path to transmit on
        #[arg(long, value_enum, default_value_t = Path::Command)]
        via: Path,
        /// Payload text
        #[arg(long, default_value = "rnbenshi-rs test")]
        text: String,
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
    if let Cmd::Spp { port, secs } = &args.command {
        let (port, secs) = (port.clone(), *secs);
        return tokio::task::spawn_blocking(move || spp(port, Duration::from_secs(secs)))
            .await
            .map_err(err("SPP task"))?;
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
    match args.command {
        Cmd::Scan { all } => scan_cmd(&adapter, scan, all).await,
        Cmd::Inspect { device } => {
            let p = connect(&adapter, &device, scan).await?;
            let r = inspect(&p).await;
            let _ = p.disconnect().await;
            r
        }
        Cmd::Listen { device, secs } => {
            let p = connect(&adapter, &device, scan).await?;
            let r = listen(&p, secs, None).await;
            let _ = p.disconnect().await;
            r
        }
        Cmd::Spp { .. } => unreachable!("handled above"),
        Cmd::Send {
            device,
            callsign,
            via,
            text,
            count,
            interval,
            linger,
        } => {
            let (call, ssid) = parse_callsign_ssid(&callsign)?;
            let mut frame = build_ax25_header(b"APZRNS", 0, call.as_bytes(), ssid).to_vec();
            frame.extend_from_slice(text.as_bytes());
            let p = connect(&adapter, &device, scan).await?;
            let plan = SendPlan {
                via,
                frame,
                count,
                interval: Duration::from_secs_f64(interval.max(0.0)),
            };
            let r = listen(&p, linger, Some(plan)).await;
            let _ = p.disconnect().await;
            r
        }
    }
}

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
        if !all && !has_kiss && !has_cmd && name.is_empty() {
            continue;
        }
        shown += 1;
        let mut tags = Vec::new();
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

async fn connect(adapter: &Adapter, target: &str, dur: Duration) -> Result<Peripheral, String> {
    adapter
        .start_scan(ScanFilter::default())
        .await
        .map_err(err("start scan"))?;
    log!("looking for \"{target}\"…");
    let want = target.to_lowercase();
    let deadline = Instant::now() + dur;
    let found = loop {
        let mut hit = None;
        for p in adapter
            .peripherals()
            .await
            .map_err(err("list peripherals"))?
        {
            let props = p.properties().await.ok().flatten();
            let name = props
                .as_ref()
                .and_then(|pr| pr.local_name.clone())
                .unwrap_or_default()
                .to_lowercase();
            let addr = props.map(|pr| pr.address.to_string().to_lowercase());
            if p.id().to_string().to_lowercase() == want
                || addr.as_deref() == Some(&want)
                || (!name.is_empty() && name.contains(&want))
            {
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
                "\"{target}\" not seen within {}s. Is the radio's Bluetooth on, and is it not connected to the phone app?",
                dur.as_secs()
            ));
        }
        tokio::time::sleep(Duration::from_millis(250)).await;
    };
    let _ = adapter.stop_scan().await;
    log!("found {}, connecting…", found.id());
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
    frame: Vec<u8>,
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
        // benlink notes that HT_STATUS_CHANGED also turns on DATA_RXD; ask for both.
        for ev in [benshi::EVENT_HT_STATUS_CHANGED, benshi::EVENT_DATA_RXD] {
            let m = Message::register_notification(ev);
            p.write(wr, &m.to_bytes(), WriteType::WithResponse)
                .await
                .map_err(err("register notification"))?;
            log!("cmd > {} (register event {ev})", hex::encode(m.to_bytes()));
        }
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
                send_frame(p, pl, kiss_tx.as_ref(), cmd_wr.as_ref(), sent).await?;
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
) -> Result<(), String> {
    match pl.via {
        Path::Kiss => {
            let tx = kiss_tx.ok_or("radio has no BLE KISS TX characteristic; try --via command")?;
            let bytes = kiss::frame(&pl.frame);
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
            let wr = cmd_wr.ok_or("radio has no Benshi command service; try --via kiss")?;
            let started = Instant::now();
            let frags = benshi::fragment_packet(&pl.frame, benshi::MAX_TNC_FRAGMENT);
            for f in &frags {
                let m = Message::ht_send_data(f);
                p.write(wr, &m.to_bytes(), WriteType::WithResponse)
                    .await
                    .map_err(err("HT_SEND_DATA write"))?;
                log!(
                    "cmd > {} (HT_SEND_DATA frag {})",
                    hex::encode(m.to_bytes()),
                    f.fragment_id
                );
            }
            log!(
                "frame {n}: {} bytes in {} fragment(s), writes acknowledged in {} ms (watch for the HT_SEND_DATA reply status)",
                pl.frame.len(),
                frags.len(),
                started.elapsed().as_millis()
            );
        }
    }
    Ok(())
}

fn spp(port: Option<String>, wait: Duration) -> Result<(), String> {
    let Some(port) = port else {
        let ports = serialport::available_ports().map_err(err("list serial ports"))?;
        if ports.is_empty() {
            println!("no serial ports found; pair the radio in System Settings > Bluetooth first");
        }
        for p in ports {
            println!("{}", p.port_name);
        }
        return Ok(());
    };
    log!("opening {port}…");
    let mut sp = serialport::new(&port, 115_200)
        .timeout(Duration::from_millis(200))
        .open()
        .map_err(|e| format!("open {port}: {e} (is the radio paired, powered on and not connected to the phone app?)"))?;
    log!("opened");
    let mut decoder = GaiaDecoder::new();
    let mut kiss = KissDeframer::new();
    let mut pass = true;
    let requests = [
        (Message::get_dev_info(), "GET_DEV_INFO"),
        (
            Message::basic(benshi::CMD_READ_BSS_SETTINGS, Vec::new()),
            "READ_BSS_SETTINGS",
        ),
    ];
    for (msg, name) in requests {
        let frame = benshi::gaia_frame(&msg).ok_or("message too long for a GAIA frame")?;
        log!("spp > {} ({name})", hex::encode(&frame));
        sp.write_all(&frame).map_err(err("SPP write"))?;
        let deadline = Instant::now() + wait;
        let mut reply = None;
        let mut buf = [0u8; 512];
        while reply.is_none() && Instant::now() < deadline {
            let n = match sp.read(&mut buf) {
                Ok(n) => n,
                Err(e) if e.kind() == std::io::ErrorKind::TimedOut => continue,
                Err(e) => return Err(format!("SPP read: {e}")),
            };
            log!("spp < {}", hex::encode(&buf[..n]));
            for item in decoder.feed(&buf[..n]) {
                match item {
                    GaiaItem::Message(bytes) => {
                        let Some(m) = Message::parse(&bytes) else {
                            continue;
                        };
                        if m.is_reply && m.group == msg.group && m.command == msg.command {
                            reply = Some(m);
                        } else {
                            log!(
                                "other message: group {} cmd {} reply {}: {}",
                                m.group,
                                m.command,
                                m.is_reply,
                                hex::encode(&m.body)
                            );
                        }
                    }
                    GaiaItem::Other(bytes) => {
                        for (cmd, payload) in kiss.feed(&bytes) {
                            log!(
                                "interleaved KISS frame cmd 0x{cmd:02x}: {}",
                                describe_ax25(&payload)
                            );
                        }
                    }
                }
            }
        }
        match (name, reply) {
            ("GET_DEV_INFO", None) => {
                pass = false;
                println!("FAIL {name}: no reply within {}s", wait.as_secs());
            }
            (_, None) => println!("INFO {name}: no reply within {}s", wait.as_secs()),
            ("GET_DEV_INFO", Some(r)) => match DevInfo::parse_reply(&r.body) {
                Ok(i) => println!(
                    "PASS GET_DEV_INFO: vendor {} product 0x{:04x} hw {} firmware {} channels {}",
                    i.vendor_id, i.product_id, i.hw_ver, i.soft_ver, i.channel_count
                ),
                Err(st) => {
                    pass = false;
                    println!(
                        "FAIL GET_DEV_INFO: radio replied {st:?} ({})",
                        hex::encode(&r.body)
                    );
                }
            },
            (_, Some(r)) => println!(
                "{} {name}: status {:?}, body {}",
                if r.reply_status().is_some_and(|s| s.is_success()) {
                    "PASS"
                } else {
                    "INFO"
                },
                r.reply_status(),
                hex::encode(&r.body)
            ),
        }
    }
    println!(
        "{}",
        if pass {
            "SPP command channel works"
        } else {
            "SPP command channel did not answer as expected"
        }
    );
    Ok(())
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn describes_a_ui_frame() {
        let mut f = build_ax25_header(b"APZRNS", 0, b"VA3XYZ", 7).to_vec();
        f.extend_from_slice(b"hello");
        assert_eq!(
            describe_ax25(&f),
            "VA3XYZ-7 > APZRNS ctrl 0x03 pid 0xf0, 5 info bytes: \"hello\""
        );
        assert!(describe_ax25(&[1, 2]).starts_with("2 bytes"));
    }
}
