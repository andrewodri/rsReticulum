//! Benshi radio protocol pieces needed to carry Reticulum over a Benshi radio's
//! built-in TNC (Radtel RT-660, VGC VR-N76, BTech UV-PRO and relatives).
//!
//! Benshi radios expose two possible data paths over Bluetooth LE:
//!
//! * the standard BLE KISS TNC service (`00000001-ba2a-…`), where some models
//!   accept plain KISS frames, and
//! * the vendor command service (`00001100-d102-…`), where TNC data travels as
//!   `HT_SEND_DATA` commands and `DATA_RXD` events in fragments of at most
//!   [`MAX_TNC_FRAGMENT`] bytes. The radio's own short-message feature ("BSS")
//!   uses this same path.
//!
//! On BLE the command service carries bare messages, without the `FF 01`
//! GAIA frame used on RFCOMM. Wire details were derived from benlink
//! (Apache-2.0, <https://github.com/khusmann/benlink>), which credits
//! HTCommander for the original reverse engineering.

/// BLE KISS TNC service (hessu's BLE KISS API).
pub const KISS_SERVICE_UUID: &str = "00000001-ba2a-46c9-ae49-01b0961f68bb";
/// BLE KISS TX characteristic: KISS bytes written to the TNC, with response.
pub const KISS_TX_CHAR_UUID: &str = "00000002-ba2a-46c9-ae49-01b0961f68bb";
/// BLE KISS RX characteristic: KISS bytes notified from the TNC.
pub const KISS_RX_CHAR_UUID: &str = "00000003-ba2a-46c9-ae49-01b0961f68bb";

/// Benshi vendor command service.
pub const COMMAND_SERVICE_UUID: &str = "00001100-d102-11e1-9b23-00025b00a5a5";
/// Command write characteristic (write with response).
pub const COMMAND_WRITE_CHAR_UUID: &str = "00001101-d102-11e1-9b23-00025b00a5a5";
/// Command reply and event characteristic (indicate).
pub const COMMAND_INDICATE_CHAR_UUID: &str = "00001102-d102-11e1-9b23-00025b00a5a5";

/// Largest TNC payload benlink sends in one `HT_SEND_DATA` fragment.
pub const MAX_TNC_FRAGMENT: usize = 50;

pub const GROUP_BASIC: u16 = 2;
pub const GROUP_EXTENDED: u16 = 10;

pub const CMD_GET_DEV_INFO: u16 = 4;
pub const CMD_REGISTER_NOTIFICATION: u16 = 6;
pub const CMD_CANCEL_NOTIFICATION: u16 = 7;
pub const CMD_EVENT_NOTIFICATION: u16 = 9;
pub const CMD_READ_SETTINGS: u16 = 10;
pub const CMD_GET_HT_STATUS: u16 = 20;
pub const CMD_HT_SEND_DATA: u16 = 31;
pub const CMD_READ_BSS_SETTINGS: u16 = 33;

pub const EVENT_HT_STATUS_CHANGED: u8 = 1;
/// A received APRS or BSS packet.
pub const EVENT_DATA_RXD: u8 = 2;
pub const EVENT_HT_CH_CHANGED: u8 = 5;
pub const EVENT_HT_SETTINGS_CHANGED: u8 = 6;

const REPLY_BIT: u16 = 0x8000;
const HEADER_LEN: usize = 4;

/// One command-channel message: group, reply flag, 15-bit command, body.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Message {
    pub group: u16,
    pub is_reply: bool,
    pub command: u16,
    pub body: Vec<u8>,
}

impl Message {
    pub fn basic(command: u16, body: impl Into<Vec<u8>>) -> Self {
        Self {
            group: GROUP_BASIC,
            is_reply: false,
            command,
            body: body.into(),
        }
    }

    pub fn to_bytes(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(HEADER_LEN + self.body.len());
        out.extend_from_slice(&self.group.to_be_bytes());
        let mut cmd = self.command & !REPLY_BIT;
        if self.is_reply {
            cmd |= REPLY_BIT;
        }
        out.extend_from_slice(&cmd.to_be_bytes());
        out.extend_from_slice(&self.body);
        out
    }

    pub fn parse(bytes: &[u8]) -> Option<Self> {
        if bytes.len() < HEADER_LEN {
            return None;
        }
        let cmd = u16::from_be_bytes([bytes[2], bytes[3]]);
        Some(Self {
            group: u16::from_be_bytes([bytes[0], bytes[1]]),
            is_reply: cmd & REPLY_BIT != 0,
            command: cmd & !REPLY_BIT,
            body: bytes[HEADER_LEN..].to_vec(),
        })
    }

    /// The reply-status byte that leads every reply body.
    pub fn reply_status(&self) -> Option<ReplyStatus> {
        if !self.is_reply {
            return None;
        }
        self.body.first().map(|b| ReplyStatus::from_byte(*b))
    }

    /// `GET_DEV_INFO` request (body is a literal 3 in benlink).
    pub fn get_dev_info() -> Self {
        Self::basic(CMD_GET_DEV_INFO, [3])
    }

    pub fn register_notification(event: u8) -> Self {
        Self::basic(CMD_REGISTER_NOTIFICATION, [event])
    }

    pub fn ht_send_data(fragment: &TncFragment) -> Self {
        Self::basic(CMD_HT_SEND_DATA, fragment.to_bytes())
    }

    /// If this is a `DATA_RXD` event, its TNC fragment.
    pub fn data_rxd(&self) -> Option<TncFragment> {
        if self.group != GROUP_BASIC || self.command != CMD_EVENT_NOTIFICATION || self.is_reply {
            return None;
        }
        match self.body.split_first() {
            Some((&EVENT_DATA_RXD, rest)) => TncFragment::parse(rest),
            _ => None,
        }
    }
}

/// Reply status codes; anything else is kept as `Other`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReplyStatus {
    Success,
    NotSupported,
    NotAuthenticated,
    InsufficientResources,
    Authenticating,
    InvalidParameter,
    IncorrectState,
    InProgress,
    Other(u8),
}

impl ReplyStatus {
    pub fn from_byte(b: u8) -> Self {
        match b {
            0 => Self::Success,
            1 => Self::NotSupported,
            2 => Self::NotAuthenticated,
            3 => Self::InsufficientResources,
            4 => Self::Authenticating,
            5 => Self::InvalidParameter,
            6 => Self::IncorrectState,
            7 => Self::InProgress,
            other => Self::Other(other),
        }
    }

    pub fn is_success(self) -> bool {
        self == Self::Success
    }
}

/// One TNC data fragment as carried by `HT_SEND_DATA` and `DATA_RXD`.
///
/// Byte 0: bit 7 final fragment, bit 6 a channel id trails the data,
/// bits 0..5 fragment id. Then the data, then the optional channel id.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TncFragment {
    pub is_final: bool,
    pub fragment_id: u8,
    pub data: Vec<u8>,
    pub channel_id: Option<u8>,
}

impl TncFragment {
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut head = self.fragment_id & 0x3F;
        if self.is_final {
            head |= 0x80;
        }
        if self.channel_id.is_some() {
            head |= 0x40;
        }
        let mut out = Vec::with_capacity(2 + self.data.len());
        out.push(head);
        out.extend_from_slice(&self.data);
        if let Some(ch) = self.channel_id {
            out.push(ch);
        }
        out
    }

    pub fn parse(bytes: &[u8]) -> Option<Self> {
        let (&head, rest) = bytes.split_first()?;
        let with_channel = head & 0x40 != 0;
        let (data, channel_id) = if with_channel {
            let (&ch, data) = rest.split_last()?;
            (data, Some(ch))
        } else {
            (rest, None)
        };
        Some(Self {
            is_final: head & 0x80 != 0,
            fragment_id: head & 0x3F,
            data: data.to_vec(),
            channel_id,
        })
    }
}

/// Split one packet into `HT_SEND_DATA` fragments with ids 0, 1, 2…
pub fn fragment_packet(packet: &[u8], max_len: usize) -> Vec<TncFragment> {
    let max_len = max_len.max(1);
    if packet.is_empty() {
        return vec![TncFragment {
            is_final: true,
            fragment_id: 0,
            data: Vec::new(),
            channel_id: None,
        }];
    }
    let count = packet.len().div_ceil(max_len);
    packet
        .chunks(max_len)
        .enumerate()
        .map(|(i, chunk)| TncFragment {
            is_final: i + 1 == count,
            fragment_id: (i & 0x3F) as u8,
            data: chunk.to_vec(),
            channel_id: None,
        })
        .collect()
}

/// Reassembles `DATA_RXD` fragments into packets. A fragment whose id does not
/// follow the previous one discards the partial packet, so a dropped
/// indication costs one packet and never splices two together.
#[derive(Debug, Default)]
pub struct FragmentReassembler {
    buf: Vec<u8>,
    next_id: u8,
}

impl FragmentReassembler {
    pub fn new() -> Self {
        Self::default()
    }

    /// Feed one fragment; returns a whole packet when `fragment` completes one.
    pub fn push(&mut self, fragment: &TncFragment) -> Option<Vec<u8>> {
        if fragment.fragment_id == 0 {
            self.buf.clear();
        } else if fragment.fragment_id != self.next_id {
            self.reset();
            return None;
        }
        self.buf.extend_from_slice(&fragment.data);
        if fragment.is_final {
            self.next_id = 0;
            Some(std::mem::take(&mut self.buf))
        } else {
            self.next_id = (fragment.fragment_id + 1) & 0x3F;
            None
        }
    }

    pub fn reset(&mut self) {
        self.buf.clear();
        self.next_id = 0;
    }
}

/// GAIA frame start byte, used to wrap messages on Bluetooth Classic (SPP).
pub const GAIA_START: u8 = 0xFF;
pub const GAIA_VERSION: u8 = 0x01;
const GAIA_FLAG_CHECKSUM: u8 = 0x01;

/// Wrap one message for SPP: `FF 01 <flags> <body len> <message>`. The length
/// byte counts only the body after the 4-byte message header.
pub fn gaia_frame(msg: &Message) -> Option<Vec<u8>> {
    let data = msg.to_bytes();
    let body_len = u8::try_from(data.len() - HEADER_LEN).ok()?;
    let mut out = Vec::with_capacity(4 + data.len());
    out.extend_from_slice(&[GAIA_START, GAIA_VERSION, 0, body_len]);
    out.extend_from_slice(&data);
    Some(out)
}

/// What a [`GaiaDecoder`] found in the byte stream.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum GaiaItem {
    /// A whole message (header plus body) from one GAIA frame.
    Message(Vec<u8>),
    /// Bytes that are not part of a GAIA frame, such as KISS traffic that
    /// some radios interleave on the same SPP channel.
    Other(Vec<u8>),
}

/// Streaming GAIA deframer for SPP reads, which split frames arbitrarily.
#[derive(Debug, Default)]
pub struct GaiaDecoder {
    buf: Vec<u8>,
}

impl GaiaDecoder {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn feed(&mut self, data: &[u8]) -> Vec<GaiaItem> {
        self.buf.extend_from_slice(data);
        let mut out = Vec::new();
        loop {
            let skip = self
                .buf
                .iter()
                .position(|&b| b == GAIA_START)
                .unwrap_or(self.buf.len());
            if skip > 0 {
                out.push(GaiaItem::Other(self.buf.drain(..skip).collect()));
            }
            if self.buf.len() < 4 {
                return out;
            }
            if self.buf[1] != GAIA_VERSION {
                out.push(GaiaItem::Other(self.buf.drain(..1).collect()));
                continue;
            }
            let mut total = 4 + HEADER_LEN + usize::from(self.buf[3]);
            if self.buf[2] & GAIA_FLAG_CHECKSUM != 0 {
                total += 1;
            }
            if self.buf.len() < total {
                return out;
            }
            let frame: Vec<u8> = self.buf.drain(..total).collect();
            out.push(GaiaItem::Message(
                frame[4..4 + HEADER_LEN + usize::from(frame[3])].to_vec(),
            ));
        }
    }
}

/// The parts of `GET_DEV_INFO` that matter for choosing a data path.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DevInfo {
    pub vendor_id: u8,
    pub product_id: u16,
    pub hw_ver: u8,
    pub soft_ver: u16,
    pub channel_count: u8,
}

impl DevInfo {
    /// Parse a `GET_DEV_INFO` reply body, including its leading status byte.
    pub fn parse_reply(body: &[u8]) -> Result<Self, ReplyStatus> {
        let (&status, rest) = body.split_first().ok_or(ReplyStatus::Other(0xFF))?;
        let status = ReplyStatus::from_byte(status);
        if !status.is_success() {
            return Err(status);
        }
        // vendor u8, product u16, hw u8, soft u16, two flag bytes, channels u8.
        if rest.len() < 9 {
            return Err(ReplyStatus::Other(0xFF));
        }
        Ok(Self {
            vendor_id: rest[0],
            product_id: u16::from_be_bytes([rest[1], rest[2]]),
            hw_ver: rest[3],
            soft_ver: u16::from_be_bytes([rest[4], rest[5]]),
            channel_count: rest[8],
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn get_dev_info_matches_benlink_bytes() {
        assert_eq!(Message::get_dev_info().to_bytes(), [0, 2, 0, 4, 3]);
    }

    #[test]
    fn reply_bit_round_trips() {
        let raw = [0x00, 0x02, 0x80, 0x1F, 0x00];
        let msg = Message::parse(&raw).unwrap();
        assert!(msg.is_reply);
        assert_eq!(msg.command, CMD_HT_SEND_DATA);
        assert_eq!(msg.reply_status(), Some(ReplyStatus::Success));
        assert_eq!(msg.to_bytes(), raw);
        assert!(Message::parse(&[0, 2, 0]).is_none());
    }

    #[test]
    fn fragment_header_bits() {
        let f = TncFragment {
            is_final: true,
            fragment_id: 5,
            data: vec![1, 2],
            channel_id: Some(9),
        };
        let bytes = f.to_bytes();
        assert_eq!(bytes, [0x80 | 0x40 | 5, 1, 2, 9]);
        assert_eq!(TncFragment::parse(&bytes).unwrap(), f);
        assert!(TncFragment::parse(&[]).is_none());
        assert!(TncFragment::parse(&[0x40]).is_none());
    }

    #[test]
    fn fragments_reassemble_to_the_original_packet() {
        let packet: Vec<u8> = (0..=255u8).collect();
        let frags = fragment_packet(&packet, MAX_TNC_FRAGMENT);
        assert_eq!(frags.len(), 6);
        assert!(frags.iter().all(|f| f.data.len() <= MAX_TNC_FRAGMENT));
        assert!(frags.last().unwrap().is_final);
        assert!(frags[..5].iter().all(|f| !f.is_final));
        let mut r = FragmentReassembler::new();
        let mut out = None;
        for f in &frags {
            out = r.push(f);
        }
        assert_eq!(out.unwrap(), packet);
    }

    #[test]
    fn missing_fragment_drops_the_packet_and_recovers() {
        let a = fragment_packet(&[1; 120], 50);
        let b = fragment_packet(&[2; 10], 50);
        let mut r = FragmentReassembler::new();
        assert_eq!(r.push(&a[0]), None);
        assert_eq!(r.push(&a[2]), None); // a[1] lost
        assert_eq!(r.push(&b[0]), Some(vec![2; 10]));
    }

    #[test]
    fn data_rxd_event_is_recognised() {
        let frag = TncFragment {
            is_final: true,
            fragment_id: 0,
            data: b"hi".to_vec(),
            channel_id: None,
        };
        let mut body = vec![EVENT_DATA_RXD];
        body.extend(frag.to_bytes());
        let msg = Message::basic(CMD_EVENT_NOTIFICATION, body);
        assert_eq!(msg.data_rxd(), Some(frag));
        let other = Message::basic(CMD_EVENT_NOTIFICATION, vec![EVENT_HT_STATUS_CHANGED, 0]);
        assert_eq!(other.data_rxd(), None);
    }

    #[test]
    fn gaia_frame_matches_benlink_layout() {
        assert_eq!(
            gaia_frame(&Message::get_dev_info()).unwrap(),
            [0xFF, 0x01, 0x00, 0x01, 0x00, 0x02, 0x00, 0x04, 0x03]
        );
    }

    #[test]
    fn gaia_decoder_handles_splits_and_interleaved_bytes() {
        let reply = Message {
            group: GROUP_BASIC,
            is_reply: true,
            command: CMD_GET_DEV_INFO,
            body: vec![0, 1, 2, 3],
        };
        let mut stream = vec![0xC0, 0x00, 0x41, 0xC0];
        stream.extend(gaia_frame(&reply).unwrap());
        let mut d = GaiaDecoder::new();
        let mut items = Vec::new();
        for b in stream.chunks(3) {
            items.extend(d.feed(b));
        }
        let msgs: Vec<_> = items
            .iter()
            .filter_map(|i| match i {
                GaiaItem::Message(m) => Some(Message::parse(m).unwrap()),
                _ => None,
            })
            .collect();
        assert_eq!(msgs, vec![reply]);
        let other: Vec<u8> = items
            .iter()
            .filter_map(|i| match i {
                GaiaItem::Other(o) => Some(o.clone()),
                _ => None,
            })
            .flatten()
            .collect();
        assert_eq!(other, [0xC0, 0x00, 0x41, 0xC0]);
    }

    #[test]
    fn dev_info_parses_and_reports_status() {
        let body = [0, 0x01, 0x00, 0x2A, 0x03, 0x00, 0x8C, 0xFF, 0xFF, 0xFC];
        let info = DevInfo::parse_reply(&body).unwrap();
        assert_eq!(info.product_id, 0x2A);
        assert_eq!(info.soft_ver, 0x8C);
        assert_eq!(info.channel_count, 0xFC);
        assert_eq!(DevInfo::parse_reply(&[1]), Err(ReplyStatus::NotSupported));
    }
}
