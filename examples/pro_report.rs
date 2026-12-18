//! Conformance report, footprints and a repaired stream from Tensorust UAS Pro.
//!
//! ```text
//! TUAS_KEY=tuas_live_... cargo run --example pro_report --features pro -- flight.ts
//! ```
//! Writes conformance.html, footprints.kml and repaired.klv. Get a key at
//! https://uas.tensorust.com/#pricing.

use misb::pro::{Format, ProClient, RepairOptions};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let path = std::env::args()
        .nth(1)
        .ok_or("usage: pro_report <file.ts|file.klv>")?;
    let input = std::fs::read(&path)?;
    let pro = ProClient::from_env()?;
    std::fs::write("conformance.html", pro.analyze(&input, Format::Html)?)?;
    std::fs::write("footprints.kml", pro.analyze(&input, Format::Kml)?)?;
    let fixed = pro.repair(&input, RepairOptions::default())?;
    std::fs::write("repaired.klv", &fixed.klv)?;
    println!(
        "conformance.html, footprints.kml, repaired.klv written; repair: {}",
        fixed.summary
    );
    Ok(())
}
