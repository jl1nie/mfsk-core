#!/bin/bash
# The board's CDC output into OUT for at most SECONDS, appended as it comes (dump.sh and pico.sh both capture through this). It stops early, with a
# `CAPTURE STOPPED: <why>` line, when the board has gone to BOOTSEL (PID 000F: a HardFault, a panic or the heap ran out, `die`), when the port has given
# nothing for 30 s after the first minute (a hang; the boot's Wi-Fi join, SNTP and the server's handshake take 10-20 s of silence), or when OUT.stop
# exists (pico.sh's Ctrl-C: the reader is a Windows process, which a signal from WSL does not reliably reach). The lines of OUT.cmd, when it appears, are
# written to the board (its settings: `config.rs`) and the file removed: the port is one Windows handle, so the commands go through the reader. A dead port is never recorded as data
# (2026-12-06: Windows kept handing the stale buffer of a board in BOOTSEL to the reader, and the capture recorded it for minutes).
# Usage: ./capture.sh OUT SECONDS
set -e
out=$1; secs=$2
cd "$(dirname "$0")"
ps() { powershell.exe -NoProfile -c "$1" 2>&1 | tr -d '\r'; }
p=""
for i in $(seq 1 30); do
    p=$(ps "(Get-PnpDevice -PresentOnly | ? InstanceId -match 'VID_2E8A&PID_000A' | % { if (\$_.FriendlyName -match '(COM\d+)') { \$matches[1] } }) | select -first 1")
    [ -n "$p" ] && break; sleep 1
done
[ -n "$p" ] || { echo "CAPTURE STOPPED: the board's CDC port did not appear" | tee -a "$out"; exit 1; }
rm -f "$out.stop"
win=$(wslpath -w "$out"); stop=$(wslpath -w "$out.stop"); cmd=$(wslpath -w "$out.cmd")
ps "\$s=New-Object System.IO.Ports.SerialPort '$p',115200; \$s.DtrEnable=\$true; \$s.ReadBufferSize=1048576; \$s.Open(); \$w=[System.IO.StreamWriter]::new('$win', \$true); \$w.AutoFlush=\$true; \$t=[DateTime]::Now; \$last=[DateTime]::Now; \$chk=[DateTime]::Now; \$chs=[DateTime]::Now; \$why=''; while(([DateTime]::Now-\$t).TotalSeconds -lt $secs){ try { \$x=\$s.ReadExisting() } catch { \$why='the port went away'; break }; if(\$x.Length){ \$w.Write(\$x); \$last=[DateTime]::Now }; if((([DateTime]::Now-\$t).TotalSeconds -gt 60) -and (([DateTime]::Now-\$last).TotalSeconds -gt 30)){ \$why='nothing for 30 s'; break }; if(([DateTime]::Now-\$chs).TotalSeconds -gt 1){ \$chs=[DateTime]::Now; if(Test-Path '$stop'){ break }; if(Test-Path '$cmd'){ \$c=[IO.File]::ReadAllText('$cmd'); Remove-Item '$cmd'; \$s.Write(\$c) } }; if(([DateTime]::Now-\$chk).TotalSeconds -gt 5){ \$chk=[DateTime]::Now; if(Get-PnpDevice -PresentOnly -ErrorAction SilentlyContinue | ? InstanceId -match 'VID_2E8A&PID_000F'){ \$why='the board is in BOOTSEL'; break } }; Start-Sleep -m 50 }; if(\$why){ \$w.Write(\"\`r\`nCAPTURE STOPPED: \$why\`r\`n\") }; \$w.Close(); try { \$s.Close() } catch {}"
rm -f "$out.stop"
