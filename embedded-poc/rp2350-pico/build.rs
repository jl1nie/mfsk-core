// Puts memory.x where the linker finds it (with the SRAM code's input sections when `PICO_RAMFUNC` is set), and rebuilds when it changes.
use std::{env, fs, path::PathBuf};
fn main() {
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    // `PICO_RAMFUNC=hot`: only the hot loops (the FFTs, the cells' demux, the subtraction, the narrow band's read, the search, BP, LLR), for a build whose heap
    // leaves no room for the whole library's code; any other value: all of mfsk-core
    let inputs = match env::var("PICO_RAMFUNC").ok().as_deref() {
        None => "",
        Some("hot") => {
            "*(.text.*F32Plan2560*) *(.text.*microfft*) *(.text.*demux_pair*) *(.text.*compute_half_db*) *(.text.*ResidualSource*) \
             *(.text.*NbSource*) *(.text.*Rotor*)"
        }
        Some(_) => "*(.text.*mfsk_core*) *(.text.*microfft*) *(.text.*F32Plan2560*) *(.rodata.*mfsk_core*)",
    };
    let x = fs::read_to_string("memory.x.in").unwrap().replace("RAMFUNC_INPUTS", inputs);
    fs::write(out.join("memory.x"), x).unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=memory.x.in");
    for v in ["PICO_QSO", "PICO_QSO_ROUNDS", "PICO_HEAP_KB", "PICO_FLOW", "PICO_BANDS", "PICO_PASSES", "PICO_RAMFUNC", "PICO_TSIC", "PICO_NBBENCH", "PICO_SIC_SPLIT", "PICO_NB_TAPS", "PICO_INJECT", "PICO_RESID_PASS"] {
        println!("cargo:rerun-if-env-changed={v}");
    }
}
