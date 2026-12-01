#!/usr/bin/env bash
# The Pico 2 path over many slots: the host's `embedded-p0 window` (the board's build) against this firmware on the Cortex-M33, per slot: the messages, the instructions,
# the peak heap. The firmware is built once (the fit build: RAM 512 KB, heap 360 KB, window feed, f32 front end); each slot is loaded at run time.
#   ./run-slots.sh <slot.wav>...
#   SLOT_RESAMPLER=lib ./run-slots.sh ...   the slots resampled by the library's resample_to_8k (as pi3_sweep does), not by this crate's windowed sinc
set -uo pipefail
cd "$(dirname "$0")"
export CARGO_TARGET_DIR="$PWD/target"
mkdir -p target/slots
(cd ../.. && CARGO_TARGET_DIR="$OLDPWD/target/host" cargo build -q --release -p embedded-host-hosttest --features fixed-point --bin embedded-p0 --bin embedded-slot8k) || exit 1
HOST=target/host/release
# PRESET=late needs the slot's audio and does not fit 512 KB: build it as a measurement (RAM 2 MB, heap 1536 KB); the default is the fit build
cp memory.x target/memory.fit.x; trap 'cp target/memory.fit.x memory.x' EXIT
if [ "${RP2350_PRESET:-window}" = late ]; then cp memory-measure.x memory.x; KB=1536; else KB=360; fi
touch memory.x src/main.rs; RP2350_HEAP_KB=$KB cargo build --release 2>&1 | grep -E "^error" -A6
E=target/thumbv8m.main-none-eabihf/release/rp2350-qemu
"$HOST/embedded-p0" "${RP2350_PRESET:-window}" "$@" > target/slots/host.txt 2>/dev/null
printf "%-16s %6s %6s %6s %8s %10s\n" slot host m33 same peakKB insns_M
for w in "$@"; do
  n=$(basename "$w" .wav)
  "$HOST/embedded-slot8k" "$w" target/slots/$n.raw ${SLOT_RESAMPLER:-} 2>/dev/null || echo "slot8k failed for $w"
  truncate -s 240000 target/slots/$n.raw
  out=$(timeout 300 qemu-system-arm -M mps2-an505 -cpu cortex-m33 -nographic -semihosting-config enable=on,target=native \
        -device loader,file=target/slots/$n.raw,addr=0x80000000 -plugin "$PWD/target/plugin/libinsncount.so" -kernel "$E" 2>&1)
  grep '^D ' <<<"$out" | cut -c3- | sort -u > target/slots/$n.m33
  grep "^D $n " target/slots/host.txt | cut -d' ' -f3- | sort -u > target/slots/$n.host
  nh=$(wc -l < target/slots/$n.host); nm=$(wc -l < target/slots/$n.m33)
  same=$(comm -12 target/slots/$n.host target/slots/$n.m33 | wc -l)
  peak=$(grep -oE "peak heap [0-9]+ bytes" <<<"$out" | grep -oE "[0-9]+" | tail -1)
  ins=$(grep -oE "INSNS [0-9]+" <<<"$out" | grep -oE "[0-9]+")
  pan=$(grep -c PANIC <<<"$out")
  printf "%-16s %6s %6s %6s %8s %10s %s\n" "$n" "$nh" "$nm" "$same" "$((${peak:-0}/1024))" "$((${ins:-0}/1000000))" "$([ "$pan" != 0 ] && echo PANIC)"
done
