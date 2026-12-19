//! Saved Benshi radios for a radio picker: which radios this host knows,
//! their nicknames, and which one is the default that `BenshiKISSInterface`
//! connects to when its `device` is left out.
//!
//! The store is a small JSON file in Reticulum's storage directory. Nothing
//! here touches Bluetooth; scanning and checking a radio are in
//! [`super::link`] (feature `ble`).

use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

/// File name of the store inside Reticulum's storage directory.
pub const RADIO_STORE_FILE: &str = "benshi_radios.json";
/// `device` value (also used when `device` is left out) meaning the saved
/// default radio.
pub const DEFAULT_DEVICE: &str = "default";
/// Longest nickname, in characters.
pub const MAX_NICKNAME: usize = 32;

/// A radio found by a scan, for a picker in a UI. Save `id` as the
/// interface's `device`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BenshiRadio {
    /// Stable BLE identifier on this host (CoreBluetooth UUID, BlueZ address).
    pub id: String,
    /// Advertised name. Radios often shorten it ("RT-6" for "RT-660").
    pub name: Option<String>,
    pub rssi: Option<i16>,
    /// Offers the BLE KISS service.
    pub kiss_service: bool,
    /// Offers the Benshi command service. Radios usually leave it out of
    /// their advertisement (it appears after connecting), so false for an
    /// advertising radio means "not known yet"; check with
    /// [`super::link::check_benshi_radio`].
    pub command_service: bool,
    /// Already connected to this host, so it is not advertising.
    pub connected_to_os: bool,
}

/// A radio the user picked and saved.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SavedRadio {
    /// BLE identifier on this host.
    pub id: String,
    /// The radio's own name, as read after connecting ("RT-660").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nickname: Option<String>,
    /// Whether the radio offered the Benshi command service when it was
    /// checked; `None` if it was never checked.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub command_service: Option<bool>,
    /// The user turned on frequency and radio control (Benshi command
    /// service) for this radio. Feature toggle: radio control itself is not
    /// implemented yet.
    #[serde(default)]
    pub radio_control: bool,
}

impl SavedRadio {
    pub fn new(id: &str) -> Self {
        Self {
            id: id.to_string(),
            name: None,
            nickname: None,
            command_service: None,
            radio_control: false,
        }
    }

    /// Nickname, else name, else identifier.
    pub fn label(&self) -> &str {
        self.nickname
            .as_deref()
            .or(self.name.as_deref())
            .unwrap_or(&self.id)
    }
}

/// The saved radios and the default.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct RadioStore {
    /// Identifier of the default radio.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub default: Option<String>,
    #[serde(default)]
    pub radios: Vec<SavedRadio>,
}

fn same(a: &str, b: &str) -> bool {
    a.trim().eq_ignore_ascii_case(b.trim())
}

impl RadioStore {
    /// Where the store lives in a Reticulum storage directory.
    pub fn path_in(storage_dir: &Path) -> PathBuf {
        storage_dir.join(RADIO_STORE_FILE)
    }

    /// Read the store; a missing file is an empty store.
    pub fn load(path: &Path) -> Result<Self, String> {
        match std::fs::read(path) {
            Ok(bytes) => serde_json::from_slice(&bytes)
                .map_err(|e| format!("{} is not a valid radio list: {e}", path.display())),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(Self::default()),
            Err(e) => Err(format!("could not read {}: {e}", path.display())),
        }
    }

    /// Write the store, replacing the file in one step.
    pub fn save(&self, path: &Path) -> Result<(), String> {
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir)
                .map_err(|e| format!("could not create {}: {e}", dir.display()))?;
        }
        let json = serde_json::to_vec_pretty(self).map_err(|e| e.to_string())?;
        let tmp = path.with_extension("json.tmp");
        std::fs::write(&tmp, json)
            .and_then(|()| std::fs::rename(&tmp, path))
            .map_err(|e| format!("could not write {}: {e}", path.display()))
    }

    pub fn get(&self, id: &str) -> Option<&SavedRadio> {
        self.radios.iter().find(|r| same(&r.id, id))
    }

    /// A saved radio by identifier or nickname (case-insensitive).
    pub fn find(&self, key: &str) -> Option<&SavedRadio> {
        self.get(key).or_else(|| {
            self.radios
                .iter()
                .find(|r| r.nickname.as_deref().is_some_and(|n| same(n, key)))
        })
    }

    pub fn default_radio(&self) -> Option<&SavedRadio> {
        self.default.as_deref().and_then(|id| self.get(id))
    }

    pub fn is_default(&self, id: &str) -> bool {
        self.default.as_deref().is_some_and(|d| same(d, id))
    }

    /// Add a radio, or update the saved one with the same identifier. The
    /// nickname is checked as by [`Self::set_nickname`].
    pub fn upsert(&mut self, radio: SavedRadio) -> Result<(), String> {
        if let Some(n) = &radio.nickname {
            self.check_nickname(&radio.id, n)?;
        }
        match self.radios.iter_mut().find(|r| same(&r.id, &radio.id)) {
            Some(r) => *r = radio,
            None => self.radios.push(radio),
        }
        Ok(())
    }

    /// Set or clear a saved radio's nickname. Nicknames are trimmed, at most
    /// [`MAX_NICKNAME`] characters, unique (case-insensitive), and can't be
    /// `default` or another radio's identifier.
    pub fn set_nickname(&mut self, id: &str, nickname: Option<&str>) -> Result<(), String> {
        let nickname = nickname.map(str::trim).filter(|n| !n.is_empty());
        if let Some(n) = nickname {
            self.check_nickname(id, n)?;
        }
        let radio = self
            .radios
            .iter_mut()
            .find(|r| same(&r.id, id))
            .ok_or_else(|| format!("no saved radio {id}"))?;
        radio.nickname = nickname.map(str::to_string);
        Ok(())
    }

    fn check_nickname(&self, id: &str, nickname: &str) -> Result<(), String> {
        let n = nickname.trim();
        if n.is_empty() {
            return Err("nickname is empty".into());
        }
        if n.chars().count() > MAX_NICKNAME {
            return Err(format!("nickname is longer than {MAX_NICKNAME} characters"));
        }
        if same(n, DEFAULT_DEVICE) {
            return Err(format!("\"{DEFAULT_DEVICE}\" can't be a nickname"));
        }
        for r in self.radios.iter().filter(|r| !same(&r.id, id)) {
            if same(&r.id, n) || r.nickname.as_deref().is_some_and(|o| same(o, n)) {
                return Err(format!("another saved radio is already called \"{n}\""));
            }
        }
        Ok(())
    }

    /// Make a saved radio the default, or clear the default with `None`.
    pub fn set_default(&mut self, id: Option<&str>) -> Result<(), String> {
        self.default = match id {
            None => None,
            Some(id) => Some(
                self.get(id)
                    .ok_or_else(|| format!("no saved radio {id}"))?
                    .id
                    .clone(),
            ),
        };
        Ok(())
    }

    /// Forget a radio by identifier or nickname; returns it if it was saved.
    pub fn forget(&mut self, key: &str) -> Option<SavedRadio> {
        let id = self.find(key)?.id.clone();
        if self.is_default(&id) {
            self.default = None;
        }
        let i = self.radios.iter().position(|r| r.id == id)?;
        Some(self.radios.remove(i))
    }

    /// What `BenshiKISSInterface` should look for, given its `device`
    /// setting: empty or `default` is the saved default radio, a nickname is
    /// that radio's identifier, and anything else (an identifier, address or
    /// radio name) is used as it is.
    pub fn resolve_device(&self, device: &str) -> Result<String, String> {
        let device = device.trim();
        if device.is_empty() || same(device, DEFAULT_DEVICE) {
            return self.default_radio().map(|r| r.id.clone()).ok_or_else(|| {
                "no default Benshi radio is saved; pick one with `rnbenshi-rs pick`, or set device".into()
            });
        }
        Ok(self
            .find(device)
            .map_or_else(|| device.to_string(), |r| r.id.clone()))
    }
}

/// [`RadioStore::resolve_device`] with the store in `storage_dir`. The store
/// is only required when `device` asks for the default; otherwise a store
/// that can't be read is logged and `device` is used as it is.
pub fn resolve_device_in(storage_dir: &Path, device: &str) -> Result<String, String> {
    let path = RadioStore::path_in(storage_dir);
    match RadioStore::load(&path) {
        Ok(store) => store.resolve_device(device),
        Err(e) => {
            let d = device.trim();
            if d.is_empty() || same(d, DEFAULT_DEVICE) {
                Err(e)
            } else {
                tracing::warn!("Benshi: {e}; using device \"{d}\" as given");
                Ok(d.to_string())
            }
        }
    }
}

/// One row of a radio picker.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PickerEntry {
    pub id: String,
    /// The radio's name: the saved full name when the advertised one is a
    /// shortened form of it.
    pub name: Option<String>,
    pub nickname: Option<String>,
    pub rssi: Option<i16>,
    /// Found by this scan (advertising or connected to this host). A saved
    /// radio paired with this host may be reachable even when this is false.
    pub in_range: bool,
    pub connected_to_os: bool,
    /// Benshi command service: `Some(true)` offered, `Some(false)` checked
    /// and missing, `None` not known until the radio is checked.
    pub command_service: Option<bool>,
    pub saved: bool,
    pub is_default: bool,
    pub radio_control: bool,
}

/// Rows for a radio picker: radios from a scan that offer the BLE KISS
/// service, merged with saved radios (saved ones not found are listed as
/// not seen; a paired radio often advertises only to its host, so it may
/// still be reachable). With `require_command`, radios known to lack the Benshi command
/// service are left out; ones not known yet stay, to be checked when picked.
/// The default comes first, then other saved radios, then the rest by signal.
pub fn picker_entries(
    found: &[BenshiRadio],
    store: &RadioStore,
    require_command: bool,
) -> Vec<PickerEntry> {
    let mut rows: Vec<PickerEntry> = Vec::new();
    for f in found.iter().filter(|f| f.kiss_service) {
        if rows.iter().any(|r| same(&r.id, &f.id)) {
            continue;
        }
        let saved = store.get(&f.id);
        let advertised = f.name.clone().filter(|n| !n.is_empty());
        let saved_name = saved.and_then(|s| s.name.clone());
        let name = match (&advertised, &saved_name) {
            (Some(a), Some(s)) if s.to_lowercase().starts_with(&a.to_lowercase()) => saved_name,
            (Some(_), _) => advertised,
            (None, _) => saved_name,
        };
        let command_service = if f.command_service {
            Some(true)
        } else {
            saved.and_then(|s| s.command_service)
        };
        rows.push(PickerEntry {
            id: f.id.clone(),
            name,
            nickname: saved.and_then(|s| s.nickname.clone()),
            rssi: f.rssi,
            in_range: true,
            connected_to_os: f.connected_to_os,
            command_service,
            saved: saved.is_some(),
            is_default: store.is_default(&f.id),
            radio_control: saved.is_some_and(|s| s.radio_control),
        });
    }
    for s in &store.radios {
        if rows.iter().any(|r| same(&r.id, &s.id)) {
            continue;
        }
        rows.push(PickerEntry {
            id: s.id.clone(),
            name: s.name.clone(),
            nickname: s.nickname.clone(),
            rssi: None,
            in_range: false,
            connected_to_os: false,
            command_service: s.command_service,
            saved: true,
            is_default: store.is_default(&s.id),
            radio_control: s.radio_control,
        });
    }
    if require_command {
        rows.retain(|r| r.command_service != Some(false));
    }
    rows.sort_by_key(|r| {
        (
            !r.is_default,
            !r.saved,
            !r.in_range,
            std::cmp::Reverse(r.rssi.unwrap_or(i16::MIN)),
        )
    });
    rows
}

#[cfg(test)]
mod tests {
    use super::*;

    fn found(id: &str, name: &str, kiss: bool, cmd: bool, rssi: i16) -> BenshiRadio {
        BenshiRadio {
            id: id.into(),
            name: Some(name.into()),
            rssi: Some(rssi),
            kiss_service: kiss,
            command_service: cmd,
            connected_to_os: false,
        }
    }

    fn saved(id: &str, name: &str, nickname: Option<&str>, cmd: Option<bool>) -> SavedRadio {
        SavedRadio {
            id: id.into(),
            name: Some(name.into()),
            nickname: nickname.map(Into::into),
            command_service: cmd,
            radio_control: false,
        }
    }

    #[test]
    fn nicknames_are_unique_and_checked() {
        let mut store = RadioStore::default();
        store
            .upsert(saved("A", "RT-660", Some("Base"), None))
            .unwrap();
        store.upsert(saved("B", "RT-660", None, None)).unwrap();
        assert!(store.set_nickname("B", Some("base")).is_err());
        assert!(store.set_nickname("B", Some("Default")).is_err());
        assert!(store.set_nickname("B", Some("a")).is_err());
        assert!(store.set_nickname("B", Some(&"x".repeat(33))).is_err());
        assert!(store.set_nickname("C", Some("Mobile")).is_err());
        store.set_nickname("B", Some("  Mobile ")).unwrap();
        assert_eq!(store.find("mobile").unwrap().id, "B");
        // Renaming a radio to its own nickname is fine.
        store.set_nickname("A", Some("BASE")).unwrap();
        store.set_nickname("A", Some("  ")).unwrap();
        assert_eq!(store.get("A").unwrap().nickname, None);
    }

    #[test]
    fn device_resolves_default_nickname_or_passes_through() {
        let mut store = RadioStore::default();
        assert!(store.resolve_device("").is_err());
        assert!(store.resolve_device("default").is_err());
        store
            .upsert(saved("ID-A", "RT-660", Some("Base"), None))
            .unwrap();
        store.set_default(Some("id-a")).unwrap();
        assert_eq!(store.default.as_deref(), Some("ID-A"));
        assert_eq!(store.resolve_device("").unwrap(), "ID-A");
        assert_eq!(store.resolve_device(" DEFAULT ").unwrap(), "ID-A");
        assert_eq!(store.resolve_device("base").unwrap(), "ID-A");
        assert_eq!(store.resolve_device("RT-660").unwrap(), "RT-660");
        assert!(store.set_default(Some("nope")).is_err());
        assert_eq!(store.forget("Base").unwrap().id, "ID-A");
        assert_eq!(store.default, None);
        assert!(store.forget("Base").is_none());
    }

    #[test]
    fn store_round_trips_and_missing_file_is_empty() {
        let dir = std::env::temp_dir().join(format!("benshi-radios-{}", std::process::id()));
        let path = RadioStore::path_in(&dir.join("storage"));
        assert_eq!(RadioStore::load(&path).unwrap(), RadioStore::default());
        let mut store = RadioStore::default();
        let mut r = saved("ID-A", "RT-660", Some("Base"), Some(true));
        r.radio_control = true;
        store.upsert(r).unwrap();
        store.set_default(Some("ID-A")).unwrap();
        store.save(&path).unwrap();
        assert_eq!(RadioStore::load(&path).unwrap(), store);
        assert_eq!(resolve_device_in(&dir.join("storage"), "").unwrap(), "ID-A");
        std::fs::write(&path, b"not json").unwrap();
        assert!(RadioStore::load(&path).is_err());
        assert!(resolve_device_in(&dir.join("storage"), "").is_err());
        assert_eq!(
            resolve_device_in(&dir.join("storage"), "RT-660").unwrap(),
            "RT-660"
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn picker_lists_kiss_radios_merged_with_saved_ones() {
        let mut store = RadioStore::default();
        store
            .upsert(saved("A", "RT-660", Some("Base"), Some(true)))
            .unwrap();
        store
            .upsert(saved("GONE", "UV-PRO", None, Some(false)))
            .unwrap();
        store.set_default(Some("A")).unwrap();
        let scan = [
            found("X", "RT-6", true, false, -40),
            found("A", "RT-6", true, false, -80),
            found("NOKISS", "RT-6", false, true, -30),
            found("Y", "UV-PRO", true, true, -60),
        ];
        let rows = picker_entries(&scan, &store, false);
        let ids: Vec<&str> = rows.iter().map(|r| r.id.as_str()).collect();
        assert_eq!(ids, ["A", "GONE", "X", "Y"]);
        let a = &rows[0];
        assert!(a.is_default && a.saved && a.in_range);
        assert_eq!(a.name.as_deref(), Some("RT-660"));
        assert_eq!(a.nickname.as_deref(), Some("Base"));
        assert_eq!(a.command_service, Some(true));
        assert!(!rows[1].in_range);
        assert_eq!(rows[2].command_service, None);
        assert_eq!(rows[2].name.as_deref(), Some("RT-6"));
        assert_eq!(rows[3].command_service, Some(true));

        let rows = picker_entries(&scan, &store, true);
        let ids: Vec<&str> = rows.iter().map(|r| r.id.as_str()).collect();
        assert_eq!(ids, ["A", "X", "Y"]);
    }
}
