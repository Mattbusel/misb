//! Client for **Tensorust UAS Pro**, the hosted layer on top of this crate
//! (feature `pro`).
//!
//! [`crate::conform`] tells you what is wrong with a KLV stream. UAS Pro
//! (<https://uas.tensorust.com>) adds what a pipeline team needs next:
//!
//! * **repair**: a corrected ST 0601 KLV stream (checksums recomputed,
//!   Precision Time Stamp moved first, malformed tails and duplicate tags
//!   removed, untimed packets dropped, LS version inserted on request) with a
//!   change log of every edit;
//! * **conformance reports**: a MISB ST 0601 / STANAG 4609 metadata report
//!   (HTML) with every finding tied to a packet and byte offset, ready to
//!   hand to a vendor or an accreditor;
//! * **telemetry to map**: sensor track, frame-centre track and image
//!   footprints as GeoJSON, KML or CSV, straight from an MPEG-TS file.
//!
//! Plans and keys: <https://uas.tensorust.com/#pricing>. Set `TUAS_KEY` and:
//!
//! ```no_run
//! # fn main() -> Result<(), misb::pro::ProError> {
//! use misb::pro::{Format, ProClient, RepairOptions};
//!
//! let pro = ProClient::from_env()?;
//! let ts = std::fs::read("flight.ts").unwrap();
//! std::fs::write("conformance.html", pro.analyze(&ts, Format::Html)?).unwrap();
//! std::fs::write("footprints.kml", pro.analyze(&ts, Format::Kml)?).unwrap();
//! let fixed = pro.repair(&ts, RepairOptions { insert_version: Some(19), drop_time_regressions: true })?;
//! std::fs::write("repaired.klv", &fixed.klv).unwrap();
//! println!("{}", fixed.summary);
//! # Ok(()) }
//! ```

use std::format;
use std::io::Read;
use std::string::{String, ToString};
use std::vec::Vec;

/// Default service address.
pub const DEFAULT_BASE: &str = "https://uas.tensorust.com";

/// Where to get a key.
pub const PRICING_URL: &str = "https://uas.tensorust.com/#pricing";

/// Output of [`ProClient::analyze`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    /// Findings and per-packet geometry, JSON.
    Json,
    /// Conformance report page.
    Html,
    /// Sensor track, frame-centre track, footprints.
    GeoJson,
    /// The same as KML (footprints time-stamped).
    Kml,
    /// One row per packet.
    Csv,
}

impl Format {
    fn name(self) -> &'static str {
        match self {
            Format::Json => "json",
            Format::Html => "html",
            Format::GeoJson => "geojson",
            Format::Kml => "kml",
            Format::Csv => "csv",
        }
    }
}

/// Options for [`ProClient::repair`].
#[derive(Clone, Copy, Debug, Default)]
pub struct RepairOptions {
    /// Insert UAS Datalink LS Version (tag 65) with this value where missing.
    pub insert_version: Option<u8>,
    /// Drop packets whose time stamp repeats or goes backwards.
    pub drop_time_regressions: bool,
}

/// A repaired stream.
#[derive(Clone, Debug)]
pub struct Repaired {
    /// The repaired ST 0601 KLV bytes.
    pub klv: Vec<u8>,
    /// JSON summary: packets out, count of each repair action, errors and
    /// warnings left after repair.
    pub summary: String,
}

/// Errors from the Pro client.
#[derive(Debug)]
pub enum ProError {
    /// `TUAS_KEY` is not set.
    NoKey,
    /// The service answered with an error status (401 bad key, 403 lapsed
    /// subscription, 413 too large, 429 monthly quota).
    Http(u16, String),
    /// Transport failure.
    Transport(String),
}

impl core::fmt::Display for ProError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            ProError::NoKey => write!(f, "set TUAS_KEY to a UAS Pro API key ({PRICING_URL})"),
            ProError::Http(s, b) => write!(f, "UAS Pro HTTP {s}: {b}"),
            ProError::Transport(e) => write!(f, "UAS Pro transport: {e}"),
        }
    }
}

impl std::error::Error for ProError {}

/// A UAS Pro API client.
#[derive(Clone, Debug)]
pub struct ProClient {
    base: String,
    key: String,
}

impl ProClient {
    /// A client for `key` against the default service.
    pub fn new(key: impl Into<String>) -> Self {
        ProClient {
            base: DEFAULT_BASE.to_string(),
            key: key.into(),
        }
    }

    /// Reads `TUAS_KEY` (and optionally `TUAS_BASE`).
    pub fn from_env() -> Result<Self, ProError> {
        let key = std::env::var("TUAS_KEY").map_err(|_| ProError::NoKey)?;
        let base = std::env::var("TUAS_BASE").unwrap_or_else(|_| DEFAULT_BASE.to_string());
        Ok(ProClient { base, key })
    }

    fn post(&self, path: &str, body: &[u8]) -> Result<ureq::Response, ProError> {
        match ureq::post(&format!("{}{}", self.base, path))
            .set("Authorization", &format!("Bearer {}", self.key))
            .set("Content-Type", "application/octet-stream")
            .set(
                "User-Agent",
                concat!("misb/", env!("CARGO_PKG_VERSION"), " pro"),
            )
            .send_bytes(body)
        {
            Ok(r) => Ok(r),
            Err(ureq::Error::Status(s, r)) => {
                Err(ProError::Http(s, r.into_string().unwrap_or_default()))
            }
            Err(e) => Err(ProError::Transport(e.to_string())),
        }
    }

    /// Conformance findings, report or map extraction for a KLV stream or
    /// MPEG-TS file. Returns the body as text in the chosen format.
    pub fn analyze(&self, input: &[u8], format: Format) -> Result<String, ProError> {
        self.post(
            &format!("/api/v1/misb/analyze?format={}", format.name()),
            input,
        )?
        .into_string()
        .map_err(|e| ProError::Transport(e.to_string()))
    }

    /// Repairs a KLV stream (or the KLV of an MPEG-TS file).
    pub fn repair(&self, input: &[u8], opt: RepairOptions) -> Result<Repaired, ProError> {
        let mut path = String::from("/api/v1/misb/repair?");
        if let Some(v) = opt.insert_version {
            path.push_str(&format!("insert_version={v}&"));
        }
        if opt.drop_time_regressions {
            path.push_str("drop_time_regressions=true");
        }
        let r = self.post(&path, input)?;
        let summary = r.header("X-Repair-Summary").unwrap_or("{}").to_string();
        let mut klv = Vec::new();
        r.into_reader()
            .take(1 << 30)
            .read_to_end(&mut klv)
            .map_err(|e| ProError::Transport(e.to_string()))?;
        Ok(Repaired { klv, summary })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn formats_and_errors() {
        assert_eq!(Format::GeoJson.name(), "geojson");
        assert!(ProError::NoKey.to_string().contains("uas.tensorust.com"));
    }
}
