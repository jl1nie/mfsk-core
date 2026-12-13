#!/bin/bash
# Build, convert to UF2, put the Pico in BOOTSEL (if the bench firmware is running: `B` on its CDC port), copy, and read the report.
# Usage: ./flash.sh <log-tag> [env for the build, e.g. PICO_QSO="K1JT HA5WA rogers 1500 0.1"]
set -e
tag=$1; shift || true
cd "$(dirname "$0")"
# the slots the firmware embeds (generated, not committed): 8 kHz by the boards' sinc resampler (as rp2350-qemu), 12 kHz as recorded
[ -f qso3_busy_8k.raw ] || (cd ../.. && cargo run -q --release -p embedded-host-hosttest --bin embedded-slot8k -- embedded-poc/assets/qso3_busy.wav embedded-poc/rp2350-pico/qso3_busy_8k.raw)
[ -f qso3_busy_12k.raw ] || python3 -c "import wave; w = wave.open('../assets/qso3_busy.wav'); open('qso3_busy_12k.raw', 'wb').write(w.readframes(w.getnframes()))"
env "$@" cargo build --release 2>&1 | grep -E "^error" -A5 && exit 1
python3 elf2uf2.py target/thumbv8m.main-none-eabihf/release/rp2350-pico target/fw.uf2
ps() { powershell.exe -NoProfile -c "$1" 2>&1 | tr -d '\r'; }
port=$(ps "(Get-PnpDevice -PresentOnly | ? InstanceId -match 'VID_2E8A&PID_000A' | % { if (\$_.FriendlyName -match '(COM\d+)') { \$matches[1] } }) | select -first 1")
if [ -n "$port" ]; then ps "\$p=New-Object System.IO.Ports.SerialPort '$port',115200; \$p.DtrEnable=\$true; \$p.Open(); \$p.Write('B'); Start-Sleep -m 200; try { \$p.Close() } catch {}" >/dev/null; fi
# the BOOTSEL drive's letter changes: found by its volume label, or `UF2_DRIVE=X` to force it
drive_of() { ps "(Get-Volume | ? FileSystemLabel -eq 'RP2350' | select -first 1).DriveLetter"; }
for i in $(seq 1 20); do
  UF2_DRIVE=${UF2_DRIVE:-$(drive_of)}
  [ -n "$UF2_DRIVE" ] && ps "Test-Path '${UF2_DRIVE}:\\INFO_UF2.TXT'" | grep -q True && break
  sleep 1
done
[ -n "$UF2_DRIVE" ] && ps "Test-Path '${UF2_DRIVE}:\\INFO_UF2.TXT'" | grep -q True || { echo "no RP2350 drive (volume label RP2350; hold BOOTSEL and plug in)"; exit 1; }
ps "Copy-Item -LiteralPath '$(wslpath -w target/fw.uf2)' -Destination '${UF2_DRIVE}:\\'"
mkdir -p logs; log=logs/${tag}_$(date +%Y%m%d_%H%M%S).log
for i in $(seq 1 40); do
  port=$(ps "(Get-PnpDevice -PresentOnly | ? InstanceId -match 'VID_2E8A&PID_000A' | % { if (\$_.FriendlyName -match '(COM\d+)') { \$matches[1] } }) | select -first 1")
  [ -n "$port" ] && break; sleep 1
done
[ -n "$port" ] || { echo "the bench's CDC port did not appear"; exit 1; }
sleep 1
ps "\$p=New-Object System.IO.Ports.SerialPort '$port',115200; \$p.DtrEnable=\$true; \$p.Open(); Start-Sleep -m 300; \$p.Write('r'); \$s=''; \$t=[DateTime]::Now; while(([DateTime]::Now-\$t).TotalSeconds -lt 5){ \$s+=\$p.ReadExisting(); if(\$s -match 'DONE'){break}; Start-Sleep -m 100 }; \$p.Close(); \$s" > "$log"
echo "log: $log"; grep -v "^D " "$log" | head -20
