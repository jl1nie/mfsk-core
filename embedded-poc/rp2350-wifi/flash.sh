#!/bin/bash
# Build, UF2, BOOTSEL (`B` on a running bench's CDC port, either crate's), copy to the RP2350 drive (found by its volume label; `UF2_DRIVE=X` forces a letter), then capture the report for SECONDS (default 30) into logs/.
# The Wi-Fi credentials come from .wifi.env (not committed; `WIFI_SSID=...` / `WIFI_PASS=...` lines), sourced here and never printed.
# Usage: ./flash.sh <log-tag> [seconds] [build env...]
set -e
tag=$1; shift; secs=${1:-30}; shift || true
cd "$(dirname "$0")"
[ -f .wifi.env ] || { echo "no .wifi.env (WIFI_SSID / WIFI_PASS lines)"; exit 1; }
set -a; . ./.wifi.env; [ -f .icom.env ] && . ./.icom.env; set +a
[ -f fw/43439A0.bin ] || ./get-firmware.sh >/dev/null
env "$@" cargo build --release 2>&1 | grep -E "^error" -A5 && exit 1
python3 elf2uf2.py target/thumbv8m.main-none-eabihf/release/rp2350-wifi target/fw.uf2
# the ELF of every build that is flashed, by its log's tag: a fault's PC is mapped against the image that ran, not the next one built
mkdir -p logs; stamp=$(date +%Y%m%d_%H%M%S); cp target/thumbv8m.main-none-eabihf/release/rp2350-wifi logs/${tag}_${stamp}.elf
# the BOOTSEL drive's letter changes (D: one day, E: the next): found by its volume label, or `UF2_DRIVE=X` to force it
drive_of() { ps "(Get-Volume | ? FileSystemLabel -eq 'RP2350' | select -first 1).DriveLetter"; }
ps() { powershell.exe -NoProfile -c "$1" 2>&1 | tr -d '\r'; }
port() { ps "(Get-PnpDevice -PresentOnly | ? InstanceId -match 'VID_2E8A&PID_000A' | % { if (\$_.FriendlyName -match '(COM\d+)') { \$matches[1] } }) | select -first 1"; }
p=$(port)
if [ -n "$p" ]; then ps "\$s=New-Object System.IO.Ports.SerialPort '$p',115200; \$s.DtrEnable=\$true; \$s.Open(); \$s.Write('B'); Start-Sleep -m 200; try { \$s.Close() } catch {}" >/dev/null; fi
for i in $(seq 1 20); do
    UF2_DRIVE=${UF2_DRIVE:-$(drive_of)}
    [ -n "$UF2_DRIVE" ] && ps "Test-Path '${UF2_DRIVE}:\\INFO_UF2.TXT'" | grep -q True && break
    sleep 1
done
[ -n "$UF2_DRIVE" ] && ps "Test-Path '${UF2_DRIVE}:\\INFO_UF2.TXT'" | grep -q True || { echo "no RP2350 drive (volume label RP2350; hold BOOTSEL and plug in)"; exit 1; }
ps "Copy-Item -LiteralPath '$(wslpath -w target/fw.uf2)' -Destination '${UF2_DRIVE}:\\'"
# what the board runs, for `pico.sh` (it flashes only an image that differs): one record for every worktree of this repository, written where the board is
# written. A record in the worktree's own logs/ said "the board runs this image" of a board a build from another worktree had overwritten (2026-12-13)
git rev-parse --git-common-dir >/dev/null 2>&1 && sha256sum target/fw.uf2 | cut -d' ' -f1 > "$(git rev-parse --git-common-dir)/pico-rp2350-wifi-flashed"
log=logs/${tag}_${stamp}.log
for i in $(seq 1 30); do p=$(port); [ -n "$p" ] && break; sleep 1; done
[ -n "$p" ] || { echo "the CDC port did not appear"; exit 1; }
ps "\$s=New-Object System.IO.Ports.SerialPort '$p',115200; \$s.DtrEnable=\$true; \$s.Open(); \$o=''; \$t=[DateTime]::Now; while(([DateTime]::Now-\$t).TotalSeconds -lt $secs){ \$o+=\$s.ReadExisting(); Start-Sleep -m 100 }; \$s.Close(); \$o" > "$log"
echo "log: $log"; tail -20 "$log"
