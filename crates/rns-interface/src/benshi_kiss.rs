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

use std::collections::HashMap;
use std::time::Duration;

use crate::ax25kiss::{
    AX25_CTRL_UI, AX25_HEADER_SIZE, AX25_PID_NOLAYER3, DEFAULT_DST_CALL, build_ax25_header,
};
use crate::benshi::HtStatus;
use crate::traits::InterfaceMode;

#[cfg(feature = "ble")]
pub mod link;
pub mod radios;

/// Same ceiling as `AX25KISSInterface`.
pub const HW_MTU: u16 = crate::ax25kiss::HW_MTU;
/// The radio's TNC is 1200 baud AFSK.
pub const BITRATE: u64 = 1200;
/// Default largest AX.25 frame: the 16-byte header plus the 256-octet
/// information field that AX.25 v2.2 sets as the default N1 every station
/// accepts. The RT-660 (firmware 147) transmits up to at least 300 bytes and
/// silently drops 330-byte frames, so this also stays under its limit.
pub const DEFAULT_MAX_FRAME: usize = 272;
/// Largest `max_frame_size` allowed. A longer frame is silently dropped by
/// the RT-660, and afterwards it transmits nothing until power-cycled.
pub const MAX_MAX_FRAME: usize = 300;
/// Default quiet time between frames, so the receiving radio's modem
/// recovers before the next one (Benshi TNCs lose frames sent back to back).
pub const DEFAULT_FRAME_GAP: Duration = Duration::from_millis(250);
/// Smallest `max_frame_size` that leaves room for a segment header and data.
pub const MIN_MAX_FRAME: usize = 64;
/// AX.25 v2.2 segmentation-fragment PID.
pub const AX25_PID_SEGMENT: u8 = 0x08;
/// Largest packet the reassembler will build.
const MAX_REASSEMBLED: usize = 2048;
/// A partly received packet is dropped after this long.
pub const REASSEMBLY_TIMEOUT: Duration = Duration::from_secs(60);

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
    /// Largest AX.25 frame to hand the radio. Bigger packets are split into
    /// AX.25 v2.2 segments (PID 0x08) and rebuilt by the receiving
    /// `BenshiKISSInterface`; packets that fit go out as plain UI frames
    /// that `AX25KISSInterface` also understands.
    pub max_frame: usize,
    /// Quiet time after one frame ends before the next is written.
    pub frame_gap: Duration,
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
            max_frame: DEFAULT_MAX_FRAME,
            frame_gap: DEFAULT_FRAME_GAP,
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
        if !(MIN_MAX_FRAME..=MAX_MAX_FRAME).contains(&self.max_frame) {
            return Err(format!(
                "max_frame_size must be from {MIN_MAX_FRAME} to {MAX_MAX_FRAME}"
            ));
        }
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
    /// Connected and still receiving, but the radio has stopped keying up for
    /// our frames ([`BenshiFault::TransmitStuck`]). Frames are still offered
    /// to it, and the state returns to `Online` once it transmits again.
    TransmitStuck,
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
    /// Several frames in a row were not transmitted while reception works.
    TransmitStuck,
    /// The radio refused an encrypted write: this host and the radio no
    /// longer share a pairing (the radio was reset or paired elsewhere and
    /// dropped this host's key, or the host forgot the radio).
    PairingOutOfDate,
    /// The pairing was out of date and the interface removed it; the next
    /// connection pairs again.
    Repairing,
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
            Self::TransmitStuck => write!(
                f,
                "the radio has stopped transmitting but still receives; turn it off and on at the radio to fix this (RT-660s do this after being sent a frame over about 300 bytes, for example by another app)"
            ),
            Self::WriteFailed(e) => write!(f, "write to the radio failed ({e})"),
            Self::TxNotConfirmed => write!(f, "the radio accepted a frame but did not transmit it"),
            Self::Repairing => write!(
                f,
                "the radio's pairing with this device was out of date; removed it, and pairing again (accept a pairing prompt if one appears)"
            ),
            Self::PairingOutOfDate => write!(
                f,
                "the radio's pairing with this device is out of date (the radio was reset or paired with another device); {}",
                PAIRING_FIX
            ),
        }
    }
}

/// What the user does about [`BenshiFault::PairingOutOfDate`] when the
/// interface can't remove the pairing itself (it can only on Linux).
pub const PAIRING_FIX: &str = "forget the radio in this device's Bluetooth settings, turn the radio off and on, and connect again to pair (accept the pairing prompt)";

/// Whether a Bluetooth error says the radio wants an encrypted (paired) link
/// that this host could not provide. On a radio that was paired before, the
/// two sides no longer share a pairing key. Covers CoreBluetooth ("Encryption
/// is insufficient."), BlueZ ("ATT error: 0x0f") and Android
/// (`GATT_INSUFFICIENT_ENCRYPTION`) wordings, for encryption and
/// authentication.
pub fn is_pairing_error(error: &str) -> bool {
    let e = error.to_lowercase();
    (e.contains("insufficient") && (e.contains("encryption") || e.contains("authentication")))
        || e.contains("att error: 0x0f")
        || e.contains("att error: 0x05")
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

/// AX.25 frames (no KISS framing) carrying one packet: a single UI frame
/// with PID 0xF0 when it fits in `max_frame`, otherwise AX.25 v2.2
/// segments. Each segment's info field starts with a byte holding the
/// number of segments still to come, with bit 7 set on the first; the first
/// segment then carries the original PID (0xF0).
pub fn build_frames(
    packet: &[u8],
    dst: (&str, u8),
    src: (&str, u8),
    max_frame: usize,
) -> Vec<Vec<u8>> {
    let mut header = build_ax25_header(dst.0.as_bytes(), dst.1, src.0.as_bytes(), src.1);
    if AX25_HEADER_SIZE + packet.len() <= max_frame {
        let mut f = header.to_vec();
        f.extend_from_slice(packet);
        return vec![f];
    }
    header[AX25_HEADER_SIZE - 1] = AX25_PID_SEGMENT;
    let first_cap = max_frame - AX25_HEADER_SIZE - 2;
    let rest_cap = max_frame - AX25_HEADER_SIZE - 1;
    let rest_len = packet.len() - first_cap;
    let count = 1 + rest_len.div_ceil(rest_cap);
    let mut frames = Vec::with_capacity(count);
    let mut offset = 0;
    for i in 0..count {
        let remaining = (count - 1 - i) as u8;
        let mut f = header.to_vec();
        if i == 0 {
            f.push(0x80 | remaining);
            f.push(AX25_PID_NOLAYER3);
            f.extend_from_slice(&packet[..first_cap]);
            offset = first_cap;
        } else {
            let end = (offset + rest_cap).min(packet.len());
            f.push(remaining);
            f.extend_from_slice(&packet[offset..end]);
            offset = end;
        }
        frames.push(f);
    }
    frames
}

/// A received frame that is addressed to this interface.
#[derive(Debug, PartialEq, Eq)]
pub enum Received<'a> {
    /// A whole packet in a plain UI frame.
    Packet(&'a [u8]),
    /// One segment of a larger packet from `source` (its 7-byte address).
    Segment {
        source: [u8; 7],
        first: bool,
        remaining: u8,
        data: &'a [u8],
    },
}

/// Classify an AX.25 frame (no KISS framing). Frames not addressed to `dst`
/// (`call`, `ssid`), with a digipeater path, not UI, or with any PID other
/// than no-layer-3 or segmentation are not for this interface; anything else
/// on the channel, such as APRS, is ignored.
pub fn classify_frame<'a>(frame: &'a [u8], dst: (&str, u8)) -> Option<Received<'a>> {
    const ADDR: usize = 7;
    if frame.len() <= AX25_HEADER_SIZE {
        return None;
    }
    // The source address must end the address field: no digipeaters.
    if frame[2 * ADDR - 1] & 0x01 == 0 || frame[2 * ADDR] != AX25_CTRL_UI {
        return None;
    }
    let call = dst.0.as_bytes();
    let call_ok = (0..6).all(|i| frame[i] >> 1 == call.get(i).copied().unwrap_or(b' '));
    if !call_ok || (frame[6] >> 1) & 0x0F != dst.1 {
        return None;
    }
    let info = &frame[AX25_HEADER_SIZE..];
    match frame[2 * ADDR + 1] {
        AX25_PID_NOLAYER3 => Some(Received::Packet(info)),
        AX25_PID_SEGMENT => {
            let (&seg, rest) = info.split_first()?;
            let first = seg & 0x80 != 0;
            let data = if first {
                let (&pid, data) = rest.split_first()?;
                if pid != AX25_PID_NOLAYER3 {
                    return None;
                }
                data
            } else {
                rest
            };
            let mut source = [0u8; 7];
            source.copy_from_slice(&frame[ADDR..2 * ADDR]);
            source[6] &= 0x1E; // keep only the SSID bits
            Some(Received::Segment {
                source,
                first,
                remaining: seg & 0x7F,
                data,
            })
        }
        _ => None,
    }
}

/// The information field of a plain UI frame addressed to `dst`.
pub fn accept_frame<'a>(frame: &'a [u8], dst: (&str, u8)) -> Option<&'a [u8]> {
    match classify_frame(frame, dst)? {
        Received::Packet(p) => Some(p),
        Received::Segment { .. } => None,
    }
}

/// Rebuilds segmented packets, one in progress per sender. A segment out of
/// order, or a partial packet older than [`REASSEMBLY_TIMEOUT`], drops that
/// packet; Reticulum retransmits what matters.
#[derive(Debug, Default)]
pub struct Reassembler {
    partial: HashMap<[u8; 7], Partial>,
}

#[derive(Debug)]
struct Partial {
    buf: Vec<u8>,
    expect_remaining: u8,
    started: Duration,
}

impl Reassembler {
    pub fn new() -> Self {
        Self::default()
    }

    /// Feed one segment received at `now`; returns the packet it completes.
    pub fn push(
        &mut self,
        source: [u8; 7],
        first: bool,
        remaining: u8,
        data: &[u8],
        now: Duration,
    ) -> Option<Vec<u8>> {
        self.partial
            .retain(|_, p| now.saturating_sub(p.started) < REASSEMBLY_TIMEOUT);
        if first {
            if remaining == 0 {
                self.partial.remove(&source);
                return Some(data.to_vec());
            }
            self.partial.insert(
                source,
                Partial {
                    buf: data.to_vec(),
                    expect_remaining: remaining - 1,
                    started: now,
                },
            );
            return None;
        }
        let p = self.partial.get_mut(&source)?;
        if remaining != p.expect_remaining || p.buf.len() + data.len() > MAX_REASSEMBLED {
            self.partial.remove(&source);
            return None;
        }
        p.buf.extend_from_slice(data);
        if remaining == 0 {
            return self.partial.remove(&source).map(|p| p.buf);
        }
        p.expect_remaining -= 1;
        None
    }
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
    frame_gap: Duration,
    status: Option<HtStatus>,
    /// No frame before this time.
    hold_until: Duration,
    /// Our frame finished transmitting; the gap starts at the next poll.
    tx_ended: bool,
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
            frame_gap: config.frame_gap,
            status: None,
            hold_until: Duration::ZERO,
            tx_ended: false,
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
        } else if !st.in_tx && self.transmitting {
            self.transmitting = false;
            self.tx_ended = true;
        }
        self.status = Some(st);
    }

    /// May a frame be written now (`now` is time since any fixed start)?
    pub fn poll(&mut self, now: Duration) -> TxDecision {
        if std::mem::take(&mut self.tx_ended) {
            self.hold_until = now + self.frame_gap;
        }
        if now < self.hold_until {
            return TxDecision::Wait;
        }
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

    /// A frame of `len` bytes was written to the radio at `now`. Without
    /// status reports the next frame waits for its estimated airtime (plus
    /// a second of TX delay) and the gap.
    pub fn on_written(&mut self, now: Duration, len: usize) {
        if self.has_status {
            self.awaiting_start = Some(now);
        } else {
            let airtime = Duration::from_secs_f64((len * 8) as f64 / BITRATE as f64);
            self.hold_until = now + airtime + Duration::from_secs(1) + self.frame_gap;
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

    #[test]
    fn pairing_errors_are_recognised() {
        for e in [
            "register status events: Runtime Error: Encryption is insufficient.",
            "Authentication is insufficient.",
            "org.bluez.Error.Failed: Operation failed with ATT error: 0x0f",
            "Operation failed with ATT error: 0x05",
            "GATT_INSUFFICIENT_ENCRYPTION",
        ] {
            assert!(is_pairing_error(e), "{e}");
        }
        for e in [
            "connect timed out",
            "Insufficient resources",
            "Device not connected",
        ] {
            assert!(!is_pairing_error(e), "{e}");
        }
    }
    use crate::ax25kiss::build_ax25_header;

    fn cfg() -> BenshiKISSConfig {
        let mut c = BenshiKISSConfig::new("benshi", "RT-660", "va3xyz", 0);
        c.frame_gap = Duration::from_secs(1);
        c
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
        let mut bad = cfg();
        bad.max_frame = MIN_MAX_FRAME - 1;
        assert!(bad.validate().is_err());
        bad.max_frame = MAX_MAX_FRAME + 1;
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
    fn small_packets_are_plain_ui_frames() {
        let frames = build_frames(&[7; 284], ("APZRNS", 0), ("VA3XYZ", 1), 300);
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].len(), 300);
        assert_eq!(
            accept_frame(&frames[0], ("APZRNS", 0)),
            Some(&[7u8; 284][..])
        );
    }

    #[test]
    fn large_packets_segment_within_the_limit_and_reassemble() {
        // A full-size Reticulum packet still takes only two default frames.
        let frames = build_frames(&[0; 500], ("APZRNS", 0), ("VA3XYZ", 1), DEFAULT_MAX_FRAME);
        assert_eq!(frames.len(), 2);
        assert!(frames.iter().all(|f| f.len() - AX25_HEADER_SIZE <= 256));

        let packet: Vec<u8> = (0..500u32).map(|i| (i % 251) as u8).collect();
        let frames = build_frames(&packet, ("APZRNS", 0), ("VA3XYZ", 1), 300);
        assert_eq!(frames.len(), 2);
        assert!(frames.iter().all(|f| f.len() <= 300));
        assert_eq!(frames[0][15], AX25_PID_SEGMENT);
        assert_eq!(frames[0][16], 0x81);
        assert_eq!(frames[1][16], 0x00);
        let mut r = Reassembler::new();
        let mut out = None;
        for (i, f) in frames.iter().enumerate() {
            let Some(Received::Segment {
                source,
                first,
                remaining,
                data,
            }) = classify_frame(f, ("APZRNS", 0))
            else {
                panic!("not a segment");
            };
            assert_eq!(accept_frame(f, ("APZRNS", 0)), None);
            out = r.push(
                source,
                first,
                remaining,
                data,
                Duration::from_secs(i as u64),
            );
        }
        assert_eq!(out, Some(packet));

        // Small limits make many segments, still in order and in bounds.
        let frames = build_frames(&[1; 1000], ("APZRNS", 0), ("VA3XYZ", 1), 64);
        assert!(frames.iter().all(|f| f.len() <= 64));
        let mut r = Reassembler::new();
        let mut out = None;
        for f in &frames {
            if let Some(Received::Segment {
                source,
                first,
                remaining,
                data,
            }) = classify_frame(f, ("APZRNS", 0))
            {
                out = r.push(source, first, remaining, data, Duration::ZERO);
            }
        }
        assert_eq!(out, Some(vec![1; 1000]));
    }

    #[test]
    fn reassembly_drops_gaps_timeouts_and_keeps_senders_apart() {
        let a = build_frames(&[1; 700], ("APZRNS", 0), ("VA3AAA", 0), 300);
        let b = build_frames(&[2; 500], ("APZRNS", 0), ("VA3BBB", 0), 300);
        assert_eq!(a.len(), 3);
        let seg = |f: &Vec<u8>| match classify_frame(f, ("APZRNS", 0)) {
            Some(Received::Segment {
                source,
                first,
                remaining,
                data,
            }) => (source, first, remaining, data.to_vec()),
            other => panic!("{other:?}"),
        };
        let mut r = Reassembler::new();
        let t = Duration::ZERO;
        // Interleaved senders.
        let (s, f, n, d) = seg(&a[0]);
        assert_eq!(r.push(s, f, n, &d, t), None);
        let (s, f, n, d) = seg(&b[0]);
        assert_eq!(r.push(s, f, n, &d, t), None);
        let (s, f, n, d) = seg(&b[1]);
        assert_eq!(r.push(s, f, n, &d, t), Some(vec![2; 500]));
        // A gap drops A's packet.
        let (s, f, n, d) = seg(&a[2]);
        assert_eq!(r.push(s, f, n, &d, t), None);
        // A timeout drops a partial packet.
        let (s, f, n, d) = seg(&a[0]);
        assert_eq!(r.push(s, f, n, &d, t), None);
        let (s, f, n, d) = seg(&a[1]);
        assert_eq!(r.push(s, f, n, &d, REASSEMBLY_TIMEOUT), None);
    }

    #[test]
    fn gate_without_status_always_sends() {
        let mut g = TxGate::new(&cfg(), false);
        assert_eq!(g.poll(Duration::ZERO), TxDecision::Send);
        // 150 bytes is 1 s of airtime, plus 1 s TX delay and the 1 s gap.
        g.on_written(Duration::ZERO, 150);
        assert_eq!(g.poll(2 * S), TxDecision::Wait);
        assert_eq!(g.poll(3 * S), TxDecision::Send);
        assert!(!g.tx_overdue(100 * S));
    }

    #[test]
    fn gate_paces_frames_on_tx_start_and_end() {
        let mut g = TxGate::new(&cfg(), true);
        g.on_status(st(false, false));
        assert_eq!(g.poll(Duration::ZERO), TxDecision::Send);
        g.on_written(Duration::ZERO, 100);
        assert_eq!(g.poll(Duration::ZERO), TxDecision::Wait);
        g.on_status(st(true, false));
        assert_eq!(g.poll(S), TxDecision::Wait);
        g.on_status(st(false, false));
        // The gap after TX ends.
        assert_eq!(g.poll(2 * S), TxDecision::Wait);
        assert_eq!(g.poll(3 * S - Duration::from_millis(1)), TxDecision::Wait);
        assert_eq!(g.poll(3 * S), TxDecision::Send);
        assert!(!g.tx_overdue(60 * S));
    }

    #[test]
    fn gate_reports_a_frame_the_radio_never_sends() {
        let mut g = TxGate::new(&cfg(), true);
        g.on_status(st(false, false));
        g.on_written(Duration::ZERO, 100);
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
