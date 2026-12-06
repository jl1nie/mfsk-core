#!/bin/bash
# The comparison run: flash a DUMP build, then capture its CDC output for SECONDS straight into a file (appended as it comes: 21 KB/s of audio lines),
# then cut it into slots (analyze_dump.py). Usage: ./dump.sh <tag> <seconds> [build env...]
set -e
tag=$1; secs=$2; shift 2
cd "$(dirname "$0")"
./flash.sh "${tag}_boot" 2 DUMP=1 "$@" >/dev/null
mkdir -p dumps; out=dumps/${tag}_$(date +%Y%m%d_%H%M%S).txt
# the capture and its stop checks: capture.sh
./capture.sh "$out" "$secs" || true
echo "dump: $out ($(stat -c %s "$out") bytes)"
if grep -aq "^CAPTURE STOPPED" "$out"; then
    grep -a "^CAPTURE STOPPED" "$out"
    # the stop record, from the same image booted again (`flash.sh` rebuilds nothing that changed: the same build)
    ./flash.sh "${tag}_stop" 15 DUMP=1 "$@" >/dev/null 2>&1 || true
    l=$(ls -t logs/${tag}_stop_*.log 2>/dev/null | head -1)
    [ -n "$l" ] && grep -a "LAST RUN STOPPED" "$l" | tee -a "$out"
    exit 2
fi
