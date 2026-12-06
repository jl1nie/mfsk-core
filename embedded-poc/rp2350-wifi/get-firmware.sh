#!/bin/bash
# The CYW43439's firmware, CLM and the Pico 2 W's NVRAM (Infineon Permissive Binary License; embassy's cyw43-firmware), into fw/ (not committed).
set -e
cd "$(dirname "$0")"; mkdir -p fw
for f in 43439A0.bin 43439A0_clm.bin nvram_rp2040.bin LICENSE-permissive-binary-license-1.0.txt; do
  [ -f fw/$f ] || curl -sfL "https://raw.githubusercontent.com/embassy-rs/embassy/main/cyw43-firmware/$f" -o fw/$f
done
ls -l fw
