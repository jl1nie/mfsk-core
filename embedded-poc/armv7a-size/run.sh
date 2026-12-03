#!/usr/bin/env bash
# Build each probe for armv7a-none-eabihf as ICAP's loader takes it (word relocations only: +no-movt) and print its size and
# its relocation types. Needs the nightly named below (build-std, immediate-abort) and arm-none-eabi binutils.
#   ./run.sh                 # ft8w ft4c ft4c8, each with and without text
#   ./run.sh ft4c,text       # one
set -euo pipefail
cd "$(dirname "$0")"
NIGHTLY=${NIGHTLY:-nightly-2026-11-17}
OUT=${CARGO_TARGET_DIR:-$PWD/target}
mkdir -p "$OUT"
arm-none-eabi-as -mcpu=cortex-a9 host.s -o "$OUT/host.o"
probes=("$@")
[ ${#probes[@]} -eq 0 ] && probes=(ft8w ft8w,text ft4c ft4c,text ft4c8 ft4c8,text ft8w,fft ft4c8,fft)
for f in "${probes[@]}"; do
  t="$OUT/${f//,/-}"
  CARGO_TARGET_DIR="$t" RUSTFLAGS="-Zunstable-options -Cpanic=immediate-abort -Ctarget-cpu=cortex-a9 -Ctarget-feature=+no-movt ${EXTRA_RUSTFLAGS:-}" \
    cargo "+$NIGHTLY" build -q --release --target armv7a-none-eabihf --features "$f" \
    -Z build-std=core,alloc,compiler_builtins -Z build-std-features=optimize_for_size
  arm-none-eabi-ld --gc-sections --emit-relocs -e probe -u probe "$OUT/host.o" \
    "$t/armv7a-none-eabihf/release/libarmv7a_size.a" -o "$t.elf" 2>&1 | grep -v -i -E 'warning|note' || true
  printf '%-10s ' "$f"
  arm-none-eabi-size -A "$t.elf" | awk '/^\.(text|rodata|data|bss) /{printf "%s=%d ",$1,$2; s+=$2} END{printf "total=%d  ", s}'
  arm-none-eabi-readelf -rW "$t.elf" | awk '/R_ARM/{c[$3]++} END{for(k in c) printf "%s:%d ",k,c[k]; print ""}'
done
