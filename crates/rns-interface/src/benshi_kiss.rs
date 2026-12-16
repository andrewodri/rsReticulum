//! `BenshiKISSInterface`: Reticulum over a Benshi radio's built-in TNC
//! (Radtel RT-660, VGC VR-N76, BTech UV-PRO and relatives) via Bluetooth LE.
//!
//! Packets travel both ways as AX.25 UI frames over the radio's BLE KISS
//! service, the same framing as `AX25KISSInterface`. The radio's Benshi
//! command service runs alongside it and is used only for status: it tells
//! the interface when the channel is busy, confirms that each frame actually
//! went out on air, and so lets it report a radio that is holding frames
//! instead of transmitting them. The radio also copies every received packet
//! to the command service; those copies are ignored so nothing arrives twice.
//!
//! The parts here are plain state machines with no Bluetooth in them; the BLE
//! link that drives them is in [`link`] (feature `ble`).

use std::time::Duration;

use crate::ax25kiss::{AX25_CTRL_UI, AX25_PID_NOLAYER3, DEFAULT_DST_CALL};
use crate::benshi::HtStatus;
use crate::traits::InterfaceMode;

#[cfg(feature = "ble")]
pub mod link;

/// Same ceiling as `AX25KISSInterface`.
pub const HW_MTU: u16 = crate::ax25kiss::HW_MTU;
/// The radio's TNC is 1200 baud AFSK.
pub const BITRATE: u64 = 1200;

#[derive(Debug, Clone)]
pub struct BenshiKISSConfig {
    pub name: String,
    /// The radio: a saved BLE identifier (CoreBluetooth UUID or BlueZ
    /// address) or a name such as `RT-660`. Names match case-insensitively,
    /// and also when the radio advertises a shortened one ("RT-6").
    pub device: String,
    /// 3-6 characters.
    pub callsign: String,
    /// 0-15.
    pub ssid: u8,
    /// AX.25 destination. Only received frames sent to it are accepted.
    pub dst_call: String,
    pub dst_ssid: u8,
    pub mode: InterfaceMode,
    /// Hold a frame while the radio reports the channel busy.
    pub wait_for_clear_channel: bool,
    /// Longest wait for a clear channel before sending anyway.
    pub clear_channel_timeout: Duration,
    /// How long the radio has to start transmitting a written frame before
    /// the interface reports it as held by the radio.
    pub tx_confirm_timeout: Duration,
    /// Delay before the first reconnect attempt; doubles up to
    /// `reconnect_max`.
    pub reconnect_min: Duration,
    pub reconnect_max: Duration,
    /// How long one discovery attempt scans for the radio.
    pub scan_timeout: Duration,
}

impl BenshiKISSConfig {
    pub fn new(name: &str, device: &str, callsign: &str, ssid: u8) -> Self {
        Self {
            name: name.to_string(),
            device: device.to_string(),
            callsign: callsign.to_uppercase(),
            ssid,
            dst_call: String::from_utf8_lossy(DEFAULT_DST_CALL).into_owned(),
            dst_ssid: 0,
            mode: InterfaceMode::Full,
            wait_for_clear_channel: true,
            clear_channel_timeout: Duration::from_secs(30),
            tx_confirm_timeout: Duration::from_secs(10),
            reconnect_min: Duration::from_secs(2),
            reconnect_max: Duration::from_secs(60),
            scan_timeout: Duration::from_secs(10),
        }
    }

    pub fn validate(&self) -> Result<(), String> {
        if self.device.trim().is_empty() {
            return Err("device must name the radio (identifier or name)".into());
        }
        crate::ax25kiss::parse_callsign_ssid(&format!("{}-{}", self.callsign, self.ssid))?;
        crate::ax25kiss::parse_callsign_ssid(&format!("{}-{}", self.dst_call, self.dst_ssid))?;
        if self.reconnect_min.is_zero() || self.reconnect_max < self.reconnect_min {
            return Err("reconnect delays must be positive and min <= max".into());
        }
        Ok(())
    }
}

/// What the interface is doing, for logs and for a UI.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BenshiLinkState {
    /// Looking for the radio (OS lookup, then a scan).
    Searching,
    Connecting,
    /// Connected; `status` is false when the radio has no command service,
    /// so busy-channel and TX checks are off.
    Online {
        status: bool,
    },
    /// Waiting to retry after a fault.
    Offline {
        fault: BenshiFault,
        retry_in: Duration,
    },
    Stopped,
}

/// Known failure modes, each with a message a person can act on.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BenshiFault {
    /// No Bluetooth adapter, Bluetooth off, or permission denied.
    Bluetooth(String),
    /// Neither the OS nor a scan found the radio.
    NotFound,
    /// Connecting or service discovery failed or timed out, which also covers
    /// a pairing prompt that was declined or not answered.
    ConnectFailed(String),
    /// Connected, but the radio has no BLE KISS service.
    NoKissService,
    /// The link dropped.
    Disconnected,
    /// A write to the radio failed.
    WriteFailed(String),
    /// The radio accepted a frame but never keyed up: it is holding frames.
    TxNotConfirmed,
}

impl std::fmt::Display for BenshiFault {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Bluetooth(e) => write!(
                f,
                "Bluetooth unavailable ({e}); check it is on and this app may use it"
            ),
            Self::NotFound => write!(
                f,
                "radio not found; check it is on, in range, and not connected to the phone app"
            ),
            Self::ConnectFailed(e) => write!(
                f,
                "could not connect to the radio ({e}); if a pairing prompt appeared, accept it"
            ),
            Self::NoKissService => write!(
                f,
                "the radio has no BLE KISS service; check its KISS TNC is supported and enabled"
            ),
            Self::Disconnected => write!(f, "the radio disconnected"),
            Self::WriteFailed(e) => write!(f, "write to the radio failed ({e})"),
            Self::TxNotConfirmed => write!(
                f,
                "the radio accepted a frame but did not transmit it; it may be holding frames, and power-cycling it usually clears this"
            ),
        }
    }
}

/// Whether a radio matches the configured `device`: by identifier or address
/// (exact, case-insensitive), or by name. A name matches when it contains
/// `device`, or when it is a shortened prefix of it (radios advertise
/// "RT-6" for "RT-660"); prefixes shorter than 3 characters never match.
pub fn device_matches(device: &str, id: &str, address: Option<&str>, name: Option<&str>) -> bool {
    let want = device.trim().to_lowercase();
    if want.is_empty() {
        return false;
    }
    if id.to_lowercase() == want || address.is_some_and(|a| a.to_lowercase() == want) {
        return true;
    }
    let Some(name) = name.map(str::to_lowercase).filter(|n| !n.is_empty()) else {
        return false;
    };
    name.contains(&want) || (name.len() >= 3 && want.starts_with(&name))
}

/// Next reconnect delay: doubles from `min` and stays at `max`.
pub fn next_backoff(current: Option<Duration>, min: Duration, max: Duration) -> Duration {
    match current {
        None => min,
        Some(d) => (d * 2).clamp(min, max),
    }
}

/// Parse an AX.25 UI frame (no KISS framing) and return its information
/// field if it is addressed to `dst` (`call`, `ssid`), has no digipeater
/// path, and carries no layer 3 protocol. Anything else on the channel,
/// such as APRS, is not for this interface.
pub fn accept_frame<'a>(frame: &'a [u8], dst: (&str, u8)) -> Option<&'a [u8]> {
    const ADDR: usize = 7;
    if frame.len() <= 2 * ADDR + 2 {
        return None;
    }
    // The source address must end the address field: no digipeaters.
    if frame[2 * ADDR - 1] & 0x01 == 0 {
        return None;
    }
    if frame[2 * ADDR] != AX25_CTRL_UI || frame[2 * ADDR + 1] != AX25_PID_NOLAYER3 {
        return None;
    }
    let call = dst.0.as_bytes();
    let call_ok = (0..6).all(|i| frame[i] >> 1 == call.get(i).copied().unwrap_or(b' '));
    let ssid_ok = (frame[6] >> 1) & 0x0F == dst.1;
    (call_ok && ssid_ok).then(|| &frame[2 * ADDR + 2..])
}

/// Decides when a frame may go out and whether the last one went out.
///
/// Without status from the radio it always permits sending and confirms
/// nothing. With status it holds frames while the channel is busy (up to a
/// limit), and after each write waits for the radio to key up and back down
/// before the next frame, reporting a frame the radio never transmits.
#[derive(Debug)]
pub struct TxGate {
    has_status: bool,
    wait_for_clear: bool,
    clear_timeout: Duration,
    confirm_timeout: Duration,
    status: Option<HtStatus>,
    /// When a frame was written and we are waiting for TX to start.
    awaiting_start: Option<Duration>,
    /// Whether the radio is transmitting our frame.
    transmitting: bool,
    /// When we started waiting for a clear channel.
    busy_since: Option<Duration>,
}

/// What [`TxGate::poll`] says about the next frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxDecision {
    Send,
    /// Hold the frame and ask again later.
    Wait,
    /// The channel stayed busy past the limit; send anyway.
    SendAfterBusyTimeout,
}

impl TxGate {
    pub fn new(config: &BenshiKISSConfig, has_status: bool) -> Self {
        Self {
            has_status,
            wait_for_clear: config.wait_for_clear_channel,
            clear_timeout: config.clear_channel_timeout,
            confirm_timeout: config.tx_confirm_timeout,
            status: None,
            awaiting_start: None,
            transmitting: false,
            busy_since: None,
        }
    }

    /// Feed a status report from the radio.
    pub fn on_status(&mut self, st: HtStatus) {
        if st.in_tx && self.awaiting_start.is_some() {
            self.awaiting_start = None;
            self.transmitting = true;
        } else if !st.in_tx {
            self.transmitting = false;
        }
        self.status = Some(st);
    }

    /// May a frame be written now (`now` is time since any fixed start)?
    pub fn poll(&mut self, now: Duration) -> TxDecision {
        if !self.has_status {
            return TxDecision::Send;
        }
        if self.awaiting_start.is_some() || self.transmitting {
            return TxDecision::Wait;
        }
        let busy = self.wait_for_clear && self.status.is_some_and(|s| !s.channel_clear());
        if !busy {
            self.busy_since = None;
            return TxDecision::Send;
        }
        let since = *self.busy_since.get_or_insert(now);
        if now.saturating_sub(since) >= self.clear_timeout {
            self.busy_since = None;
            TxDecision::SendAfterBusyTimeout
        } else {
            TxDecision::Wait
        }
    }

    /// A frame was written to the radio at `now`.
    pub fn on_written(&mut self, now: Duration) {
        if self.has_status {
            self.awaiting_start = Some(now);
        }
    }

    /// True once, when a written frame has gone `confirm_timeout` without the
    /// radio keying up. The gate then stops waiting for it.
    pub fn tx_overdue(&mut self, now: Duration) -> bool {
        match self.awaiting_start {
            Some(at) if now.saturating_sub(at) >= self.confirm_timeout => {
                self.awaiting_start = None;
                true
            }
            _ => false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ax25kiss::build_ax25_header;

    fn cfg() -> BenshiKISSConfig {
        BenshiKISSConfig::new("benshi", "RT-660", "va3xyz", 0)
    }

    fn st(in_tx: bool, in_rx: bool) -> HtStatus {
        HtStatus {
            power_on: true,
            in_tx,
            squelch_open: in_rx,
            in_rx,
            rssi: Some(0),
        }
    }

    const S: Duration = Duration::from_secs(1);

    #[test]
    fn config_defaults_and_validation() {
        let c = cfg();
        assert_eq!(c.callsign, "VA3XYZ");
        assert_eq!(c.dst_call, "APZRNS");
        assert!(c.validate().is_ok());
        let mut bad = cfg();
        bad.device = " ".into();
        assert!(bad.validate().is_err());
        let mut bad = cfg();
        bad.ssid = 16;
        assert!(bad.validate().is_err());
        let mut bad = cfg();
        bad.callsign = "AB".into();
        assert!(bad.validate().is_err());
    }

    #[test]
    fn device_matching() {
        let id = "993c32a2-21c0-78e9-d7f1-bb38728cb2af";
        assert!(device_matches("RT-660", id, None, Some("RT-660")));
        assert!(device_matches("rt-660", id, None, Some("RT-6")));
        assert!(device_matches("RT-6", id, None, Some("RT-660")));
        assert!(device_matches(&id.to_uppercase(), id, None, None));
        assert!(device_matches(
            "AA:BB:CC:DD:EE:FF",
            "x",
            Some("aa:bb:cc:dd:ee:ff"),
            None
        ));
        assert!(!device_matches("RT-660", id, None, Some("RT")));
        assert!(!device_matches("RT-660", id, None, Some("Andrew's iPhone")));
        assert!(!device_matches("RT-660", id, None, None));
        assert!(!device_matches(" ", id, None, Some("RT-660")));
    }

    #[test]
    fn backoff_doubles_and_caps() {
        let (min, max) = (Duration::from_secs(2), Duration::from_secs(60));
        let mut d = None;
        let seen: Vec<u64> = (0..7)
            .map(|_| {
                let n = next_backoff(d, min, max);
                d = Some(n);
                n.as_secs()
            })
            .collect();
        assert_eq!(seen, [2, 4, 8, 16, 32, 60, 60]);
    }

    #[test]
    fn accepts_only_direct_frames_to_our_destination() {
        let mut ours = build_ax25_header(b"APZRNS", 0, b"VA3ABC", 1).to_vec();
        ours.extend_from_slice(b"rns");
        assert_eq!(accept_frame(&ours, ("APZRNS", 0)), Some(&b"rns"[..]));
        assert_eq!(accept_frame(&ours, ("APZRNS", 1)), None);
        assert_eq!(accept_frame(&ours, ("APWW11", 0)), None);

        // The APRS beacon captured from the RT-660: has a WIDE2-2 path.
        let aprs =
            hex::decode("82a0aeae6262e0ac8a668a848a74ae92888a64406503f03e464e303368722f").unwrap();
        assert_eq!(accept_frame(&aprs, ("APWW11", 0)), None);

        // Header only, or not UI / no-L3.
        assert_eq!(accept_frame(&ours[..16], ("APZRNS", 0)), None);
        let mut i_frame = ours.clone();
        i_frame[14] = 0x00;
        assert_eq!(accept_frame(&i_frame, ("APZRNS", 0)), None);
    }

    #[test]
    fn gate_without_status_always_sends() {
        let mut g = TxGate::new(&cfg(), false);
        g.on_written(Duration::ZERO);
        assert_eq!(g.poll(Duration::ZERO), TxDecision::Send);
        assert!(!g.tx_overdue(100 * S));
    }

    #[test]
    fn gate_paces_frames_on_tx_start_and_end() {
        let mut g = TxGate::new(&cfg(), true);
        g.on_status(st(false, false));
        assert_eq!(g.poll(Duration::ZERO), TxDecision::Send);
        g.on_written(Duration::ZERO);
        assert_eq!(g.poll(Duration::ZERO), TxDecision::Wait);
        g.on_status(st(true, false));
        assert_eq!(g.poll(S), TxDecision::Wait);
        g.on_status(st(false, false));
        assert_eq!(g.poll(2 * S), TxDecision::Send);
        assert!(!g.tx_overdue(60 * S));
    }

    #[test]
    fn gate_reports_a_frame_the_radio_never_sends() {
        let mut g = TxGate::new(&cfg(), true);
        g.on_status(st(false, false));
        g.on_written(Duration::ZERO);
        assert!(!g.tx_overdue(9 * S));
        assert!(g.tx_overdue(10 * S));
        assert!(!g.tx_overdue(11 * S));
        assert_eq!(g.poll(11 * S), TxDecision::Send);
    }

    #[test]
    fn gate_holds_for_busy_channel_then_gives_up() {
        let mut g = TxGate::new(&cfg(), true);
        g.on_status(st(false, true));
        assert_eq!(g.poll(Duration::ZERO), TxDecision::Wait);
        assert_eq!(g.poll(29 * S), TxDecision::Wait);
        assert_eq!(g.poll(30 * S), TxDecision::SendAfterBusyTimeout);
        g.on_status(st(false, false));
        assert_eq!(g.poll(31 * S), TxDecision::Send);

        let mut eager = cfg();
        eager.wait_for_clear_channel = false;
        let mut g = TxGate::new(&eager, true);
        g.on_status(st(false, true));
        assert_eq!(g.poll(Duration::ZERO), TxDecision::Send);
    }
}
