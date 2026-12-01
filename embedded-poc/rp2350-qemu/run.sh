#!/usr/bin/env bash
# The FT8 cells flow's window path on a Cortex-M33 under QEMU (`qemu-system-arm -M mps2-an505`): decodes, peak heap, instructions.
#   ./run.sh fit               the Pico 2's sizes: RAM 512 KB, heap arena 360 KB (the link fails, or the run panics, if it does not fit)
#   ./run.sh measure           RAM 2 MB, heap arena 1536 KB: the PEAK heap is printed whatever it is
#   FRONT=i16 ./run.sh ...     the front end's 2560-point FFT in the library's i16 kernel (the default is microfft's f32 inner kernel: same contract, 14.6 % fewer instructions)
#   SLOT=<file.raw> ./run.sh   the slot (240 000 bytes, i16 8 kHz; default qso3_busy), loaded into the machine's PSRAM at run time
#   PRESET=late ./run.sh ...   p0_late instead of p0_window
# Needs: qemu-system-arm (apt), gcc + libglib2.0-dev (the plugin), `rustup target add thumbv8m.main-none-eabihf`, curl (qemu-plugin.h, once).
set -euo pipefail
cd "$(dirname "$0")"
mode="${1:-fit}"
export CARGO_TARGET_DIR="$PWD/target"
mkdir -p target/plugin
[ -f target/plugin/qemu-plugin.h ] || curl -sL https://raw.githubusercontent.com/qemu/qemu/v6.2.0/include/qemu/qemu-plugin.h -o target/plugin/qemu-plugin.h
[ -f target/plugin/libinsncount.so ] || gcc -shared -fPIC -O2 -Itarget/plugin $(pkg-config --cflags glib-2.0) -o target/plugin/libinsncount.so tools/insncount.c
# the slot: qso3_busy at 8 kHz, resampled exactly as the host's embedded-p0 does
[ -f qso3_busy_8k.raw ] || (cd ../.. && cargo run -q --release -p embedded-host-hosttest --bin embedded-slot8k -- embedded-poc/assets/qso3_busy.wav embedded-poc/rp2350-qemu/qso3_busy_8k.raw)
cp memory.x target/memory.fit.x
case "$mode" in
  fit) export RP2350_HEAP_KB="${RP2350_HEAP_KB:-360}" ;;
  measure) cp memory-measure.x memory.x; export RP2350_HEAP_KB=1536; trap 'cp target/memory.fit.x memory.x' EXIT ;;
  *) echo "usage: $0 fit|measure" >&2; exit 2 ;;
esac
[ -n "${FRONT:-}" ] && export RP2350_FRONT="$FRONT"
[ -n "${PRESET:-}" ] && export RP2350_PRESET="$PRESET"
touch memory.x src/main.rs
cargo build --release 2>&1 | grep -E "^(error|warning: unused)" -A8 || true
E=target/thumbv8m.main-none-eabihf/release/rp2350-qemu
ls -l "$E" | awk '{print "image (with debug info):", $5, "bytes"}'
size_out=$(cargo size --release 2>/dev/null || true); [ -n "$size_out" ] && echo "$size_out"
timeout 600 qemu-system-arm -M mps2-an505 -cpu cortex-m33 -nographic -semihosting-config enable=on,target=native \
  -device loader,file="${SLOT:-qso3_busy_8k.raw}",addr=0x80000000 \
  -plugin "$PWD/target/plugin/libinsncount.so" -kernel "$E" 2>&1
