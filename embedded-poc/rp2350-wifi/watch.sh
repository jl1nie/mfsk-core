#!/usr/bin/env bash
# Follow the board's newest capture (`dumps/*.txt` from dump.sh, else `logs/*.log` from flash.sh) as it is written: each decode, one line a slot, and
# anything that looks like trouble. The audio lines (`A ...`) are not shown. Ctrl-C to stop; the capture itself goes on.
#
#   ./watch.sh [-v] [FILE]   the newest capture (or FILE); -v also the emit's lines, the boot, reconnections, settings and drops
cd "$(dirname "$0")" || exit 1
v=0; [ "${1:-}" = -v ] || [ "${1:-}" = --verbose ] && { v=1; shift; }
f=${1:-$(ls -t dumps/*.txt logs/*.txt logs/*.log 2>/dev/null | head -1)}
[ -n "$f" ] || { echo "no capture yet (dumps/ or logs/)"; exit 1; }
echo "following $f (Ctrl-C to stop)"
tail -n +1 -F "$f" 2>/dev/null | awk -v verbose=$v -f fmt.awk
