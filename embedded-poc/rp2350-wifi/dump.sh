#!/bin/bash
# The comparison run: flash a DUMP build, then capture its CDC output for SECONDS straight into a file (appended as it comes: 21 KB/s of audio lines),
# then cut it into slots (analyze_dump.py). Usage: ./dump.sh <tag> <seconds> [build env...]
set -e
tag=$1; secs=$2; shift 2
cd "$(dirname "$0")"
./flash.sh "${tag}_boot" 2 DUMP=1 "$@" >/dev/null
ps() { powershell.exe -NoProfile -c "$1" 2>&1 | tr -d '\r'; }
p=$(ps "(Get-PnpDevice -PresentOnly | ? InstanceId -match 'VID_2E8A&PID_000A' | % { if (\$_.FriendlyName -match '(COM\d+)') { \$matches[1] } }) | select -first 1")
mkdir -p dumps; out=dumps/${tag}_$(date +%Y%m%d_%H%M%S).txt
win=$(wslpath -w "$out")
# The board is watched while it is captured: every 5 s the USB device is looked up, and the capture stops with a `CAPTURE STOPPED` line when the board has gone to BOOTSEL
# (PID 000F: a HardFault, a panic or the heap ran out, `die`) or the port has given nothing for 30 s after the first minute (a hang; the boot's Wi-Fi join, SNTP and the server's handshake take 10-20 s of silence). A dead port is never recorded as data (2026-12-06: Windows
# kept handing the stale buffer of a board in BOOTSEL to the reader, and the capture recorded it for minutes).
ps "\$s=New-Object System.IO.Ports.SerialPort '$p',115200; \$s.DtrEnable=\$true; \$s.ReadBufferSize=1048576; \$s.Open(); \$w=[System.IO.StreamWriter]::new('$win'); \$t=[DateTime]::Now; \$last=[DateTime]::Now; \$chk=[DateTime]::Now; \$why=''; while(([DateTime]::Now-\$t).TotalSeconds -lt $secs){ try { \$x=\$s.ReadExisting() } catch { \$why='the port went away'; break }; if(\$x.Length){ \$w.Write(\$x); \$last=[DateTime]::Now }; if((([DateTime]::Now-\$t).TotalSeconds -gt 60) -and (([DateTime]::Now-\$last).TotalSeconds -gt 30)){ \$why='nothing for 30 s'; break }; if(([DateTime]::Now-\$chk).TotalSeconds -gt 5){ \$chk=[DateTime]::Now; if(Get-PnpDevice -PresentOnly -ErrorAction SilentlyContinue | ? InstanceId -match 'VID_2E8A&PID_000F'){ \$why='the board is in BOOTSEL'; break } }; Start-Sleep -m 50 }; if(\$why){ \$w.Write(\"\`r\`nCAPTURE STOPPED: \$why\`r\`n\") }; \$w.Close(); try { \$s.Close() } catch {}"
echo "dump: $out ($(stat -c %s "$out") bytes)"
if grep -aq "^CAPTURE STOPPED" "$out"; then
    grep -a "^CAPTURE STOPPED" "$out"
    # the stop record, from the same image booted again (`flash.sh` rebuilds nothing that changed: the same build)
    ./flash.sh "${tag}_stop" 15 DUMP=1 "$@" >/dev/null 2>&1 || true
    l=$(ls -t logs/${tag}_stop_*.log 2>/dev/null | head -1)
    [ -n "$l" ] && grep -a "LAST RUN STOPPED" "$l" | tee -a "$out"
    exit 2
fi
