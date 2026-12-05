// Puts memory.x where the linker finds it (with the SRAM code's input sections when `PICO_RAMFUNC` is set), and rebuilds when it changes.
use std::{env, fs, path::PathBuf};
fn main() {
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let inputs = if env::var_os("PICO_RAMFUNC").is_some() {
        "*(.text.*mfsk_core*) *(.text.*microfft*) *(.text.*F32Plan2560*) *(.rodata.*mfsk_core*)"
    } else {
        ""
    };
    let x = fs::read_to_string("memory.x.in").unwrap().replace("RAMFUNC_INPUTS", inputs);
    fs::write(out.join("memory.x"), x).unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=memory.x.in");
    for v in ["PICO_QSO", "PICO_QSO_ROUNDS", "PICO_HEAP_KB", "PICO_FLOW", "PICO_BANDS", "PICO_PASSES", "PICO_RAMFUNC"] {
        println!("cargo:rerun-if-env-changed={v}");
    }
}
