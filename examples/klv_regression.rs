use misb::conform::check_stream;
use std::collections::BTreeMap;
fn main() -> Result<(), String> {
    let a: Vec<_> = std::env::args_os().skip(1).collect();
    let [before, after] = a.as_slice() else {
        return Err("expected baseline.klv candidate.klv".into());
    };
    let read = |p: &std::ffi::OsString| {
        if p == "--sample" {
            return Ok(check_stream(
                &misb::st0601::Builder::new(1_700_000_000_000_000).finish(),
            ));
        }
        std::fs::read(p)
            .map(|b| check_stream(&b))
            .map_err(|e| e.to_string())
    };
    let (b, c) = (read(before)?, read(after)?);
    if b.packets == 0 || b.errors() != 0 {
        return Err("invalid baseline".into());
    }
    let mut codes = BTreeMap::new();
    for f in &b.findings {
        codes.entry(f.code).or_insert((0usize, 0usize)).0 += 1
    }
    for f in &c.findings {
        codes.entry(f.code).or_insert((0usize, 0usize)).1 += 1
    }
    let mut fail = c.errors() > 0 || b.packets != c.packets;
    println!("code,baseline,candidate");
    println!("packets,{},{}", b.packets, c.packets);
    for (code, (old, new)) in codes {
        println!("{code},{old},{new}");
        fail |= new > old;
    }
    if fail {
        return Err("packet count changed, invalid candidate or increased findings".into());
    }
    Ok(())
}
