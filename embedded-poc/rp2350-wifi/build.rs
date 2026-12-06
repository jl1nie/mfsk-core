// memory.x for the linker; the build settings that are read with option_env! rebuild the crate when they change.
use std::{env, fs, path::PathBuf};
fn main() {
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    fs::copy("memory.x", out.join("memory.x")).unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=memory.x");
    // `BENCH=<file>` (`make_bench_slots.py`): the bench build, the decoder fed those recorded slots from flash, no Wi-Fi; otherwise an empty file is included
    println!("cargo::rustc-check-cfg=cfg(bench)");
    println!("cargo:rerun-if-env-changed=BENCH");
    let bench = out.join("bench.raw");
    match env::var("BENCH") {
        Ok(path) if !path.is_empty() => {
            println!("cargo:rerun-if-changed={path}");
            fs::copy(&path, &bench).expect("BENCH: the slots file");
            println!("cargo:rustc-cfg=bench");
        }
        _ => fs::write(&bench, b"").unwrap(),
    }
    for v in ["WIFI_SSID", "WIFI_PASS", "SPY_ADDR", "DIAL_HZ", "NTP_HOST", "HEAP_KB", "RATE_OFFSET", "DUMP", "BLIND_CQ", "QSO", "QSO_PARITY", "INJECT", "SOURCE", "ICOM_ADDR", "ICOM_USER", "ICOM_PASS", "BENCH_FIXED", "PROTO"] {
        println!("cargo:rerun-if-env-changed={v}");
    }
}
