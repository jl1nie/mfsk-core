#!/bin/bash
# Build, UF2, BOOTSEL (`B` on a running bench's CDC port, either crate's), copy to D:, then capture the report for SECONDS (default 30) into logs/.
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
ps() { powershell.exe -NoProfile -c "$1" 2>&1 | tr -d '\r'; }
port() { ps "(Get-PnpDevice -PresentOnly | ? InstanceId -match 'VID_2E8A&PID_000A' | % { if (\$_.FriendlyName -match '(COM\d+)') { \$matches[1] } }) | select -first 1"; }
p=$(port)
if [ -n "$p" ]; then ps "\$s=New-Object System.IO.Ports.SerialPort '$p',115200; \$s.DtrEnable=\$true; \$s.Open(); \$s.Write('B'); Start-Sleep -m 200; try { \$s.Close() } catch {}" >/dev/null; fi
for i in $(seq 1 20); do ps "Test-Path 'D:\\INFO_UF2.TXT'" | grep -q True && break; sleep 1; done
ps "Test-Path 'D:\\INFO_UF2.TXT'" | grep -q True || { echo "no RP2350 drive on D: (hold BOOTSEL and plug in)"; exit 1; }
ps "Copy-Item -LiteralPath '$(wslpath -w target/fw.uf2)' -Destination 'D:\\'"
log=logs/${tag}_${stamp}.log
for i in $(seq 1 30); do p=$(port); [ -n "$p" ] && break; sleep 1; done
[ -n "$p" ] || { echo "the CDC port did not appear"; exit 1; }
ps "\$s=New-Object System.IO.Ports.SerialPort '$p',115200; \$s.DtrEnable=\$true; \$s.Open(); \$o=''; \$t=[DateTime]::Now; while(([DateTime]::Now-\$t).TotalSeconds -lt $secs){ \$o+=\$s.ReadExisting(); Start-Sleep -m 100 }; \$s.Close(); \$o" > "$log"
echo "log: $log"; tail -20 "$log"
