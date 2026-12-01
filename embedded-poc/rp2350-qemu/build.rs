// Links Arm's CMSIS-DSP (built by cmsis/build.sh) when `RP2350_CMSIS` is set: only the FFT kernel benchmark (`RP2350_BENCH=q15|cf32`) uses it.
fn main() {
    println!("cargo:rerun-if-env-changed=RP2350_CMSIS");
    if std::env::var("RP2350_CMSIS").is_ok() {
        let dir = std::env::current_dir().unwrap().join("target/cmsis");
        println!("cargo:rustc-link-search=native={}", dir.display());
        println!("cargo:rustc-link-lib=static=cmsis");
    }
}
