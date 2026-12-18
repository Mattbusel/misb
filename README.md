# misb | MISB ST 0601 KLV regression testing for drone video

Catch lost KLV packets, invalid checksums and new metadata warnings after a video encoder change. Compare ST 0601 streams in CI and inspect STANAG 4609 transport streams with misb-check.

**Run `klv-regression` without Rust** · [Linux x64](https://github.com/Mattbusel/misb/releases/download/klv-regression-v0.5.2/klv-regression-linux-x64) · [Windows x64, unsigned](https://github.com/Mattbusel/misb/releases/download/klv-regression-v0.5.2/klv-regression-windows-x64.exe) · [SHA-256](https://github.com/Mattbusel/misb/releases/download/klv-regression-v0.5.2/SHA256SUMS)

[Claude Code and Codex plugin](plugins/klv-regression/) · [GitHub Actions workflow](#github-actions) · [Homebrew and Scoop](#prebuilt-cli) · [Stream validation on GitHub Marketplace](https://github.com/marketplace/actions/misb-check)

**Try it locally** with stable Rust and Cargo from [the repository](https://github.com/Mattbusel/misb). Run these commands from the repository root.

```sh
cargo run --example klv_regression -- --sample --sample
```

**Sample result** — One valid synthetic packet on each side passes. Substituting tests/data/day_flight.klv for the second sample fails.

Replace the two sample flags with matching raw KLV clips from the same recording. The baseline must have zero errors. CSV output compares packet totals and finding counts by code. This checks structure and counts. It cannot prove field equality or frame alignment.

ImpleoTV KlvInspector supports interactive inspection. Run this comparison on every encoder build and send failing files to an analyst.

[Explore KLV repair and reports in UAS Pro](https://uas.tensorust.com/?utm_source=misb&utm_campaign=encoder_qa#pricing)

## GitHub Actions

Replace both sample flags with raw KLV file paths. The check fails if packet counts change, the baseline is invalid or findings increase for a code.

Save [the workflow](https://github.com/Mattbusel/misb/blob/master/examples/klv-regression.yml) as `.github/workflows/klv-regression.yml` on your default branch. Select **Actions → MISB ST 0601 KLV regression → Run workflow**. The action verifies the Linux x64 executable against a pinned SHA-256 before running it. Remove the upload step for sensitive reports. You can read the file in the same job with `${{ steps.check.outputs.report }}`.

```yaml
name: MISB ST 0601 KLV regression
on: [workflow_dispatch]
permissions:
  contents: read
jobs:
  klv-regression:
    runs-on: ubuntu-24.04
    steps:
      - uses: actions/checkout@d23441a48e516b6c34aea4fa41551a30e30af803
        with:
          persist-credentials: false
      - uses: Mattbusel/misb/actions/klv-regression@19ab4192228f9ad93d0b39fc6f51e3e7decacc23
        id: check
        with:
          baseline: '--sample'
          candidate: '--sample'
      - name: Save CSV
        if: always() && steps.check.outputs.report != ''
        uses: actions/upload-artifact@ea165f8d65b6e75b540449e92b4886f43607fa02
        with:
          name: klv-regression
          path: ${{ steps.check.outputs.report }}
          retention-days: 3
```

## Prebuilt CLI

Compare raw ST 0601 streams across video encoder builds. A bad baseline, a packet count change or a new error fails the run.

Linux x86-64 with Homebrew and glibc 2.35 or later

```sh
brew install mattbusel/tap/klv-regression
klv-regression --sample --sample
```

Windows x64 with Scoop

```powershell
scoop bucket add mattbusel https://github.com/Mattbusel/scoop-bucket
scoop install mattbusel/klv-regression
```

Replace the sample flags with `before.klv after.klv` to compare your own files. For a direct download, verify [the checksum](https://github.com/Mattbusel/misb/releases/download/klv-regression-v0.5.2/SHA256SUMS) before running the binary. On Linux, run `chmod +x klv-regression-linux-x64` and use `./klv-regression-linux-x64` in place of `klv-regression`.

[Repair a stream or request a conformance report](https://uas.tensorust.com/?utm_source=klv_regression&utm_medium=github_action#pricing)

## Library and installation

[![crates.io](https://img.shields.io/crates/v/misb.svg)](https://crates.io/crates/misb)
[![downloads](https://img.shields.io/crates/d/misb.svg)](https://crates.io/crates/misb)
[![docs.rs](https://docs.rs/misb/badge.svg)](https://docs.rs/misb)
[![license](https://img.shields.io/crates/l/misb.svg)](https://github.com/Mattbusel/misb#license)
[![CI](https://github.com/Mattbusel/misb/actions/workflows/ci.yml/badge.svg)](https://github.com/Mattbusel/misb/actions/workflows/ci.yml)

**The video plays. The map pin lands. *The numbers behind it are wrong.*** Drone video carries KLV metadata: where the aircraft was, where the sensor pointed, what was detected in each frame. Every public sample we could find was broken in ways no player shows you. misb decodes and encodes it to the MISB standards, pulls KLV straight out of MPEG-TS, and misb-check fails the file, naming the packet, byte offset and tag.


```sh
cargo add misb
```

ST 0601 · ST 0903 VMTI · ST 0102 · ST 1201 · STANAG 4609 · no_std, no dependencies, no ffmpeg · Python and a C++17 single header · [Live demo](https://mattbusel.github.io/drone-demos/)

**Already done.**

- **It failed the famous sample.** On "Day Flight.mpg" every one of 24 packets sent tag 22 oversized and 5 put the frame center hundreds of meters below the ground that slant range and terrain data agree on.
- **Tested byte for byte.** Against real KWIVER and ffmpeg packets, so findings are reproducible, not claims.
- **Others build on it.** An independent crate, [motion-imagery-metadata](https://crates.io/crates/motion-imagery-metadata), depends on misb.

**Where this goes.**

- **Metadata as evidence.** Built so a frame's position, pointing and detections can be trusted, or rejected, automatically.

> **UAS Pro:** MISB KLV conformance reports and repair, alongside Remote ID fusion, spoofing analysis and live FAA airspace checks. [See UAS Pro](https://uas.tensorust.com)

Project site: https://mattbusel.github.io/misb/

## Quick look

```text
$ misb-check "Day Flight.mpg"
Day Flight.mpg
  packet 1  @0x0  tag 22 (Target Width): 4 bytes, ST 0601 maps it onto 2  WRONG-SIZE
  packet 13 @0x6e tag 25 (Frame Center Elevation): -36.7 m, but Slant Range (1018 m)
            and sensor altitude put the ground near +600 m (SRTM agrees)  SLANT-RANGE-MISMATCH
  ... 24 packets, 5 fail SLANT-RANGE-MISMATCH, all 24 send tag 22 oversized

FAIL  exit 1
```

## How it works: watch the bytes decode

You are watching the real wire bytes of a real frame resolve into the decoded fields. A real MISB ST 0601 KLV packet: the 16-byte Universal Label resolving to "UAS Datalink Local Set", then each tag-length-value resolving to sensor lat/lon and frame center, checksum verifying. This crate does the decode.

![byte-level decode of a MISB ST 0601 packet](docs/bit-misb-st0601.gif)

[Live gallery piece](https://mattbusel.github.io/drone-demos/bits/misb-st0601/)

## What it found in the public samples (Nov 20 2026)

Every public ST 0601 sample we found in the KLV projects on GitHub and on samples.ffmpeg.org:

| File | Where it comes from | misb-check |
|---|---|---|
| `Day Flight.mpg`, `Night Flight IR.mpg` | [samples.ffmpeg.org](https://samples.ffmpeg.org/MPEG2/mpegts-klv/), the usual KLV test videos | **FAIL.** All 24 packets send Target Width (tag 22) in 4 bytes; ST 0601 maps it onto 2. Frame Center Elevation (tag 25) carries the sensor *elevation angle* in every packet (within 0.15): night packet 13 says the ground is at -36.7 m, where SRTM terrain is 600 m. The Slant Range (1,018 m) fits 600 m terrain; the sent elevation puts the ground 1,244 m below the sensor. 5 packets fail `SLANT-RANGE-MISMATCH`. |
| `DynamicConstantMISMMSPacketData.bin` | MISB example packet, test data in [klvdata](https://github.com/paretech/klvdata/tree/master/data), [misb.js](https://github.com/vidterra/misb.js/tree/main/test) and [QGIS FMV](https://github.com/All4Gis/QGISFMV/tree/master/code/tests/data) | **FAIL.** Checksum says `0xAA43`, the bytes sum to `0x3E1E`. The sensor looks at a frame center 11,535 km away. |
| `h264_klv.ts`, `h265_klv.ts`, `h265_tricky_klv.ts`, `mpeg2_klv.ts` | [KWIVER test data](https://github.com/Kitware/kwiver/tree/af3554f1fbe3cb30a29b77c2006aa78d6aa97902/test_data/videos) | **FAIL.** In each file's 30 full packets: Sensor Ellipsoid Height Extended (tag 104) says 23,456 m and Sensor Ellipsoid Height (tag 75) says 14,191 m, 4 to 7 more tag pairs disagree the same way, and the frame center is beyond the sensor's horizon. |
| `aphill_klv_10s.ts`, `aphill_short.ts` | KWIVER test data | **FAIL.** No ST 0601 at all, only the 2006 EG 0104 Predator universal set. |
| `foreman_cif_klv.ts`, `svt_testset_420_720p50_klved_4774.klv` | [jimcavoy/KlvDecoder](https://github.com/jimcavoy/KlvDecoder), [jimcavoy/klvp](https://github.com/jimcavoy/klvp) | PASS, with repeated time stamps as warnings. |

Then the parsers, fed the same 2,859 packets from 7 of those files:

| Parser | What happens |
|---|---|
| [klv-uas](https://crates.io/crates/klv-uas) 0.1.2 (6,102 downloads) | **Panics on 2,858 of 2,859 packets**: `todo!()` on the Security Local Set (tag 48, `klv_value.rs:189`) and a bitvec panic on the 4-byte Target Width. |
| [klvdata](https://pypi.org/project/klvdata/) (16,131 downloads last month) | Reads tags as one byte, so on KWIVER's ST 0601.19 packets it invents a tag 0, returns garbage for Platform Course Angle (tag 112), drops or garbles tags 128 to 143 and stops with `OverflowError` at packet 16 of 30. Halves Platform Sideslip Angle (Full) (tag 93: `_range = (-90, 90)`, ST 0601 says ±180). Never checks the checksum. |
| [marlin-klv](https://crates.io/crates/marlin-klv) 0.3.0 | Rejects all 30 KWIVER packets (it reads tags as one byte) and marks Target Width unparsable in the ffmpeg samples. |
| misb 0.1.3 (this crate) | Read Take-off Time (tag 131) as invalid when KWIVER sends it in 7 bytes. Fixed in 0.2.0. |

Details, commits and commands: [docs/conformance.md](docs/conformance.md).

## Check a file

```text
cargo install misb
misb-check flight.ts                  # or a directory, or a raw .klv stream
misb-check --format json flight.ts    # machine-readable
misb-check --strict flight.ts         # warnings fail too
```

Exit status: 0 pass, 1 fail, 2 unreadable input. In GitHub Actions:

```yaml
- uses: Mattbusel/misb@v0.4.0
  with:
    paths: test_data/videos    # files or directories, space separated
```

Findings show up as annotations on the run. In Rust, `misb::conform::check_stream` gives the same report, and `misb::ts` takes the KLV out of a transport stream (see below).

The decoder itself:

- ST 0601 UAS Datalink: all 143 tags, sensor and frame-center position, footprint corners, and `aimpoint` for the ground point the camera is filming (frame center, target location, or projected from sensor position, angles and slant range)
- ST 0601 packs and lists, typed both ways: the flight plan (Waypoint List), take-off and recovery airfields, payloads on board and which are on, sensor frame rate as an exact fraction, country codes, control commands and their acknowledgements, wavelength bands, view domain, horizon line
- ST 0903 VMTI: detections per frame, pixel boxes and ground positions, the Algorithm and Ontology series that say which detector found a target and what it is
- MPEG-TS in and out without ffmpeg: KLV with its PTS per packet, synchronous (ST 1402 AU cells) and asynchronous carriage, a push demuxer for live UDP feeds, a muxer for test files
- ST 0102 security markings, ST 1201 IMAPB
- Checks the checksum and every length. No panics on bad input, no dependencies, `no_std`
- Matches klvdata on every value of 26 public sample packets

## Install

```toml
[dependencies]
misb = "0.4"
```

C++17: copy [`cpp/misb.hpp`](cpp/misb.hpp).

Python: wheels are attached to each [GitHub release](https://github.com/Mattbusel/misb/releases) (`pip install misb-*.whl`, built from [`python/`](python/), see [python/DESCRIPTION.md](python/DESCRIPTION.md)).

## Use

```rust,no_run
use misb::{klv, st0601::Packet};

// ffmpeg -i in.ts -map 0:d -c copy -f data day_flight.klv
let stream = std::fs::read("day_flight.klv")?;
for unit in klv::split(&stream) {
    let Ok(p) = Packet::from_unit(&unit) else { continue };
    println!("{:?} sensor {:?} looking at {:?}", p.timestamp(), p.sensor_position(), p.frame_center());
}
# Ok::<(), std::io::Error>(())
```

### Where is the camera pointed

The question a counter-UAS operator, an airfield or prison security post, or
an investigator asks of a drone feed is not where the aircraft is, it is what
the camera is filming. `Packet::aimpoint` answers it: the ground point the
sensor is looking at, with how far downrange and on what compass bearing it
lies from the aircraft. It takes the most trustworthy source the packet
carries, in order: the sensor's own Frame Center (tags 23/24/25), else Target
Location (tags 40/41/42), else a projection from the sensor position, pointing
angles and slant range (tags 13/14/15, 5, 18, 19, 21). `aimpoint().source`
says which was used. `footprint` gives the four ground corners, the patch of
ground in frame.

```rust,no_run
use misb::{klv, st0601::Packet};

let stream = std::fs::read("day_flight.klv")?;
for unit in klv::split(&stream) {
    let Ok(p) = Packet::from_unit(&unit) else { continue };
    if let Some(a) = p.aimpoint() {
        // e.g. "camera aimed at 54.74912, -110.04664 (FrameCenter),
        //       10900 m downrange, bearing 46 deg"
        println!(
            "camera aimed at {:.5}, {:.5} ({:?}), {:.0} m downrange, bearing {:.0} deg",
            a.point.lat, a.point.lon, a.source, a.ground_range_m, a.bearing_deg
        );
    }
}
# Ok::<(), std::io::Error>(())
```

The projection runs in ECEF on the WGS84 ellipsoid (no flat-earth error) and
is validated in the test suite against the closed-form slant/azimuth/depression
geometry and the real ffmpeg "Day Flight" sample. When Frame Center is present
it is used as is, because the sensor's onboard computer has already solved the
terrain intersection; the projection is the fallback for packets that omit it.
See `misb::geo` for the method and its stated limits (sensor height should be
above the ellipsoid; angles are taken as exact).

### Straight from the video, with the frame time

`ts::klv_units` gives every KLV payload with its PID and 90 kHz PTS, so a
packet can be matched to the frame it describes. Synchronous KLV (stream
type 0x15, stream id 0xFC) comes wrapped in 5-byte metadata AU cell
headers; they are removed, so the bytes are plain KLV.

```rust,no_run
use misb::{klv, st0601::Packet, ts};

let file = std::fs::read("flight.ts")?;
for unit in ts::klv_units(&file) {
    for k in klv::split(&unit.data) {
        let Ok(p) = Packet::from_unit(&k) else { continue };
        println!("PTS {:?} s: frame center {:?}", unit.pts_seconds(), p.frame_center());
    }
}
# Ok::<(), std::io::Error>(())
```

For a live feed (UDP multicast, a pipe), `ts::Demuxer` takes datagrams of
any size, finds the sync byte again after loss, and returns each packet as
soon as its PES is complete:

```rust,no_run
let socket = std::net::UdpSocket::bind("0.0.0.0:5000")?;
let mut demux = misb::ts::Demuxer::new();
let mut buf = [0u8; 65_536];
loop {
    let n = socket.recv(&mut buf)?;
    demux.push(&buf[..n]);
    while let Some(unit) = demux.pop() {
        println!("PID {:#x} PTS {:?}: {} bytes of KLV", unit.pid, unit.pts, unit.data.len());
    }
}
# Ok::<(), std::io::Error>(())
```

`ts::Muxer` writes KLV into a transport stream, asynchronous (`KLVA`
registration) or synchronous (metadata descriptor, AU cells, PTS). ffmpeg
8.1 reads both back as `klv` and `ffmpeg -map 0:d -c copy -f data` returns
the original bytes, so it is a quick way to make test files for a ground
station:

```rust
use misb::{st0601::{Builder, Tag}, ts::Muxer};

let mut mux = Muxer::synchronous(0x1F1);
let mut file = mux.tables();
for frame in 0..30u64 {
    let mut b = Builder::new(1_700_000_000_000_000 + frame * 33_367);
    b.float(Tag::SensorLatitude, 38.8895)?.float(Tag::SensorLongitude, -77.0353)?;
    file.extend(mux.write(&b.finish(), Some(frame * 3_003)));
}
assert_eq!(misb::ts::klv_units(&file).len(), 30);
# Ok::<(), misb::Error>(())
```

### The flight plan and the rest of the packs

ST 0601.19 tags 115 to 142 carry structures, not numbers: the waypoint
list the aircraft is flying, its airfields, the payloads on board, the
commands it was sent. Parsers that read tags as one byte never reach them
(see the table above); others hand back the bytes. `misb` types each one,
reads and writes it, and matches KWIVER's ST 0601 test packet byte for
byte on all twelve. A malformed pack is `None` from the accessor and a
precise `Error` from the type's `parse`, never a panic.

```rust
use misb::st0601::{packs::{AirbaseLocations, ControlCommand, Waypoint}, Builder, Packet};
use misb::GeoPoint;

let home = GeoPoint { lat: 38.8418, lon: -77.0368, height: Some(3.0) };
let mut b = Builder::new(1_700_000_000_000_000);
b.waypoints(&[
    Waypoint::new(1, 1, GeoPoint { lat: 38.8894, lon: -77.0352, height: Some(200.0) }),
    Waypoint::new(2, 2, GeoPoint { lat: 38.8897, lon: -77.0129, height: Some(100.0) }),
])?
.airbase_locations(&AirbaseLocations { takeoff: Some(home), recovery: Some(home) })?
.control_command(&ControlCommand { id: 5, text: "Fly to Waypoint 1", time: None })?
.active_payloads(&[0, 2])?;
let bytes = b.finish();

let (p, _) = Packet::parse(&bytes)?;
for w in p.waypoints().unwrap() {
    let at = w.location.unwrap();
    println!("waypoint {} (order {}): {:.4}, {:.4}", w.id, w.order, at.lat, at.lon);
}
let airbase = p.airbase_locations().unwrap();
assert_eq!(airbase.recovery, airbase.takeoff); // sent once, read as both
assert!((airbase.takeoff.unwrap().lat - home.lat).abs() < 1e-6);
assert_eq!(p.control_commands().next().unwrap().text, "Fly to Waypoint 1");
assert!(p.active_payloads().unwrap().is_active(2));
# Ok::<(), misb::Error>(())
```

Details that are easy to get wrong and are handled here:

- Airbase Locations: a recovery location left out means "same as take-off"; a zero length means "unknown". The two read differently.
- Waypoints: the info byte and the location are both optional, and the prosecution order is signed (KWIVER sends -2 and 32767).
- Country Codes: trailing codes may be left out and a zero-length code is "none", not an empty string.
- Sensor Frame Rate: numerator and denominator are BER-OID, so 59.94 fps arrives as exactly 60000/1001.
- Control Command (tag 115) may appear several times in one packet; `Packet::control_commands` returns all of them.

## Docs

- [docs/conformance.md](docs/conformance.md): every check, the public samples and parsers it was run on
- [docs/format.md](docs/format.md): byte layouts and value mappings
- [docs/testing.md](docs/testing.md): reference data and how it is checked
- [docs/cpp.md](docs/cpp.md): the C++ header
- [python/DESCRIPTION.md](python/DESCRIPTION.md): the Python bindings (`parse`, `decode_item`, `Builder`, `split`)
- [docs/integration.md](docs/integration.md): using it inside another project (features, the API to depend on, MSRV, versioning)
- API: [docs.rs/misb](https://docs.rs/misb)

## License

MIT OR Apache-2.0.