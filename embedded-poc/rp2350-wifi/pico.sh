#!/bin/bash
# One command for the board: capture and show the decodes as they come, the settings sent over the USB serial (no rebuild for them); Ctrl-C (or the time)
# ends the run with a summary. The image is built (a no-op when nothing changed) and flashed only when it differs from the one last flashed.
#
#   ./pico.sh live  [options]          the Wi-Fi receiver on a SpyServer's IQ
#   ./pico.sh bench FILE [options]     recorded slots from flash (make_bench_slots.py / make_threshold_bench.py), no Wi-Fi
#   ./pico.sh send "LINE" ...          a setting to the running board (the capture of `live` / `bench` must be running), e.g. send "dial 7074000"
#   ./pico.sh watch [FILE]             show a capture (the newest by default) without touching the board
#
# settings (sent at the start; the board keeps them until it reboots, then the build's defaults):
#   --proto ft8|ft4    the protocol decoded (one at a time; the switch waits for the decode in flight)
#   --source spy|icom  the audio: a SpyServer's IQ (spy), or an Icom radio's own audio over its network remote (icom; its account from .icom.env)
#   --icom A.B.C.D     the Icom radio
#   --dial HZ          the dial frequency (spy: the IQ asked for; icom: the radio tuned to it over CI-V, otherwise the radio keeps its own)
#   --mode M           the radio's mode (icom): usb, usb-d, lsb, lsb-d, cw, am, fm, rtty ... (otherwise the radio keeps its own) (7041000 is the busy daytime frequency here, 7074000 evenings)
#   --spy ADDR:PORT    the SpyServer
#   --qso "MYCALL PARTNER stage freq dt" | --qso off    the QSO context (stage: calling, replying, report, rogers, signoff)
#   --parity 0|1|any   the slots the QSO context applies in (the partner's)
#   --blind off|tail|all   the blind-CQ rung (off: measured not to fit the emit)
#   --dump             the slots' audio too, and at the end the comparison with jt9 and the host (analyze_dump.py)
#   --me "CALL GRID"   this station, for the QSO machines
#   --txdf HZ          our audio frequency (default 1500)
#
# the QSO machines (with source icom; `send` them while `live` runs; unarmed they only log what they would send):
#   send "cq"  |  send "cq 1 POTA"         call CQ (in the next slot's parity, or 0 / 1), answer whoever calls, log
#   send "call JA1ABC"                     answer JA1ABC's CQ (heard in the decodes), work it to the log
#   send "arm" | send "arm 3" | send "disarm"   transmit the next 10 (or N) decisions; disarm drops a frame on the air and unkeys
#   send "stop" | send "status" | send "sim JL1NIE JA1ABC -12"   (sim: a decode of that text now, for a test)
#   a logged contact's ADIF goes to logs/qso.adi when the run ends
# other options:
#   -v, --verbose      also the emit's lines, the boot, reconnections, the settings and drops (by default only the decodes and one line a slot)
#   --minutes N        stop after N minutes (default: until Ctrl-C)
#   --flash            flash even if the image is the one already flashed
#   --tag NAME         the capture's name (default live / bench)
#   KEY=VALUE          a build setting (HEAP_KB=..., README.md): rebuilds, and flashes if the image changed
#
# The capture goes to logs/<tag>_<stamp>.txt (dumps/ with --dump); every flashed image's ELF is kept beside its boot log (flash.sh).
set -e
cd "$(dirname "$0")"
cmd=${1:-}; shift || true
usage() { sed -n '2,30p' "$0" | sed 's/^# \{0,1\}//'; }
case "$cmd" in
    watch) exec ./watch.sh "$@" ;;   # watch [-v] [FILE]
    send)
        out=$(ls -t logs/*.txt dumps/*.txt 2>/dev/null | head -1)
        [ -n "$out" ] && pgrep -x powershell.exe >/dev/null || { echo "no capture running (./pico.sh live ...)"; exit 1; }
        printf '%s\n' "$@" >> "$out.cmd"
        echo "sent to the board (its answer, a config: line, is in $out)"
        exit 0 ;;
    live | bench) ;;
    *) usage; exit 1 ;;
esac
build=(HEAP_KB=380); cmds=(show); minutes=0; dump=0; force=0; verbose=0; tag=$cmd
if [ "$cmd" = bench ]; then
    [ -f "${1:-}" ] || { echo "bench: the slots file (bench/*.raw)"; exit 1; }
    build+=(BENCH="$(realpath "$1")"); shift
fi
while [ $# -gt 0 ]; do
    case "$1" in
        --proto) cmds+=("proto $2"); shift 2 ;;
        --ft4cand) cmds+=("ft4cand $2"); shift 2 ;;
        --source) cmds+=("source $2"); shift 2 ;;
        --icom) cmds+=("icom $2"); shift 2 ;;
        --dial) cmds+=("dial $2"); shift 2 ;;
        --mode) cmds+=("mode $2"); shift 2 ;;
        --spy) cmds+=("spy $2"); shift 2 ;;
        --qso) cmds+=("qso $2"); shift 2 ;;
        --parity) cmds+=("parity $2"); shift 2 ;;
        --blind) cmds+=("blind $2"); shift 2 ;;
        --dump) dump=1; cmds+=("dump on"); shift ;;
        --me) cmds+=("me $2"); shift 2 ;;
        --txdf) cmds+=("txdf $2"); shift 2 ;;
        -v | --verbose) verbose=1; shift ;;
        --minutes) minutes=$2; shift 2 ;;
        --flash) force=1; shift ;;
        --tag) tag=$2; shift 2 ;;
        -h | --help) usage; exit 0 ;;
        *=*) build+=("$1"); shift ;;
        *) echo "unknown option $1 (./pico.sh --help)"; exit 1 ;;
    esac
done
[ "$dump" = 1 ] || cmds+=("dump off")

# the image: built (a no-op when nothing changed), flashed only when it is not the one on the board
[ -f .wifi.env ] || { echo "no .wifi.env (WIFI_SSID / WIFI_PASS lines)"; exit 1; }
( set -a; . ./.wifi.env; [ -f .icom.env ] && . ./.icom.env; set +a; env "${build[@]}" cargo build --release 2>&1 | grep -E "^error" -A5 ) && { echo "build failed"; exit 1; }
python3 elf2uf2.py target/thumbv8m.main-none-eabihf/release/rp2350-wifi target/fw.uf2 >/dev/null
sum=$(sha256sum target/fw.uf2 | cut -d' ' -f1)
board=$(powershell.exe -NoProfile -c "Get-PnpDevice -PresentOnly | ? InstanceId -match 'VID_2E8A&PID_000A' | select -first 1 -expand InstanceId" 2>/dev/null | tr -d '\r')
# the record is flash.sh's, shared by every worktree (a per-worktree one was stale after a build from another worktree was flashed)
flashed_rec="$(git rev-parse --git-common-dir 2>/dev/null)/pico-rp2350-wifi-flashed"
if [ "$force" = 1 ] || [ -z "$board" ] || [ "$(cat "$flashed_rec" 2>/dev/null)" != "$sum" ]; then
    echo "flashing (${build[*]}) ..."
    ./flash.sh "${tag}_boot" 2 "${build[@]}" >/dev/null || { echo "flash failed (run flash.sh alone for its output)"; exit 1; }
else
    echo "the board runs this image already: not flashed (--flash to force)"
fi

stamp=$(date +%Y%m%d_%H%M%S)
if [ "$dump" = 1 ]; then mkdir -p dumps; out=dumps/${tag}_${stamp}.txt; else mkdir -p logs; out=logs/${tag}_${stamp}.txt; fi
: > "$out"
printf '%s\n' "${cmds[@]}" > "$out.cmd"
secs=$(( minutes > 0 ? minutes * 60 : 86400 ))
./capture.sh "$out" "$secs" > /dev/null 2>&1 &
cap=$!
tail -n +1 -F "$out" 2>/dev/null | awk -v verbose=$verbose -f fmt.awk &
show=$!
finish() {
    trap - INT TERM
    touch "$out.stop"
    # the reader (a Windows process) sees the stop file within a second or two; if it has not gone in 10 s it is stopped by its PID, or it would hold the port
    # and the next flash could not reach the board (2026-12-06: one reader outlived its capture by an hour)
    for i in $(seq 1 10); do kill -0 "$cap" 2>/dev/null || break; sleep 1; done
    if kill -0 "$cap" 2>/dev/null; then
        for c in $(pgrep -P "$cap"); do kill "$c" 2>/dev/null || true; done
    fi
    wait "$cap" 2>/dev/null || true
    sleep 1
    kill "$show" 2>/dev/null || true
    wait "$show" 2>/dev/null || true
    rm -f "$out.cmd"
    echo
    echo "capture: $out"
    tr -d '\r' < "$out" | awk '
        /^slot [0-9]+: / { n++; match($0, /[0-9]+ decodes \([0-9]+ at the emit/); split(substr($0, RSTART, RLENGTH), a, /[ (]+/); d += a[1]; e += a[3]
                           match($0, /done [-+][0-9]+ ms after/); t[n] = substr($0, RSTART + 5, RLENGTH - 14) + 0 }
        /emit at row/ { m++; match($0, /done [-+][0-9]+ ms/); v = substr($0, RSTART + 5, RLENGTH - 8) + 0; em[m] = v; if (v > 0) late++ }
        /^D [0-9]{6} / { k++; s[k] = $3 + 0 }
        /^CAPTURE STOPPED/ { stop = $0 }
        /^config:/ { conf = $0 }
        /^net:/ { net = $0 }
        END {
            if (conf) print conf
            if (n == 0) { print "no slot decoded"; if (stop) print stop; exit }
            asort(t); asort(em); asort(s)
            printf "%d slots, %d decodes (%d at the emit, %d %%)\n", n, d, e, 100 * e / (d ? d : 1)
            if (m) printf "emit done: median %+d ms, latest %+d ms, past the boundary %d of %d\n", em[int((m + 1) / 2)], em[m], late, m
            printf "tail done: median %+d ms, latest %+d ms\n", t[int((n + 1) / 2)], t[n]
            if (k) printf "SNR: %+d .. %+d dB, median %+d\n", s[1], s[k], s[int((k + 1) / 2)]
            if (net) { sub(/; core 1.*/, "", net); print net }
            if (stop) print stop
        }'
    # the logged contacts' ADIF records into logs/qso.adi (its header, as the board wrote it, when the file is new)
    if grep -q "^ADIF: " "$out"; then
        [ -s logs/qso.adi ] || tr -d '\r' < "$out" | awk '/^ADIFH: /{ sub(/^ADIFH: /, ""); print; if ($0 == "<eoh>") exit }' > logs/qso.adi
        tr -d '\r' < "$out" | sed -n 's/^ADIF: //p' >> logs/qso.adi
        echo "$(grep -c '^ADIF: ' "$out") contact(s) appended to logs/qso.adi"
    fi
    if [ "$dump" = 1 ]; then
        echo "comparing with jt9 and the host (a few minutes) ..."
        python3 analyze_dump.py "$out" 2>&1 | tail -6
    fi
    exit 0
}
trap finish INT TERM
wait "$cap" 2>/dev/null || true
finish
