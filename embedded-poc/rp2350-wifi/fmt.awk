# The board's capture as a person reads it: each decode, one line a slot, the boot's steps, and anything that looks like trouble; the audio lines (`A ...`)
# are not shown. Used by watch.sh and pico.sh (`awk -f fmt.awk`, the capture on stdin). By default only the decodes, one line a slot and a stopped capture
# (`CAPTURE STOPPED`, the board's stop record); `-v verbose=1` adds the emit's line, the boot's steps, reconnections, the settings and the status lines
# with drops or losses.
function c(code, s) { return "\033[" code "m" s "\033[0m" }
BEGIN { printf "%-8s %8s %7s %8s  %-28s %s\n", "UTC", "SNR", "DT", "freq", "message", "where, ms from the slot's end"; fflush() }
# the capture is written through Windows (CR LF): a CR left on the last field sent the cursor back to the start of the line, over the time and the SNR
{ sub(/\r$/, "") }
/^A / { next }
# D hhmmss snr dt freq ms-from-the-boundary where msg
/^D [0-9]{6} / {
    t = substr($2, 1, 2) ":" substr($2, 3, 2) ":" substr($2, 5, 2)
    msg = ""; for (i = 8; i <= NF; i++) msg = msg (i > 8 ? " " : "") $i
    printf "%-8s %5s dB %5s s %5s Hz  %-28s %s\n", t, $3, $4, $5, msg, c("2", $7 " " $6 " ms"); fflush(); next
}
/^slot [0-9]+ emit at row/ {
    if (!verbose) next
    match($0, /done [-+][0-9]+ ms/); d = substr($0, RSTART + 5, RLENGTH - 8)
    print c((d + 0 > 0) ? "33" : "36", "  emit done " d " ms from the boundary"); fflush(); next
}
/^slot [0-9]+: / {
    match($0, /^slot [0-9]+: [0-9]+ decodes \([0-9]+ at the emit\)/); head = substr($0, RSTART, RLENGTH)
    match($0, /done [-+][0-9]+ ms after/); d = substr($0, RSTART + 5, RLENGTH - 14)
    match($0, /peak [0-9]+ KB/); p = substr($0, RSTART, RLENGTH)
    print c("1;32", "== " head ", tail done " d " ms, heap " p " =="); fflush(); next
}
/^(LAST|CAPTURE)|panic|STOPPED|out of memory/ { print c("1;31", $0); fflush(); next }
/^config error/ { print c("1;31", $0); fflush(); next }
# the QSO machines and the transmitter, always: decisions, frames, PTT, the meters, a logged contact
/^QSO: / { print c("1;32", $0); fflush(); next }
/^qso error|^tx: .*(too late|key limit|stopped)/ { print c("1;31", $0); fflush(); next }
/^(qso|tx|sim)[: ]|^radio: (ALC|Po) |not decoded \(this station/ { print c("1;36", $0); fflush(); next }
/^ADIF/ { next }
!verbose { next }
/slots decoded [0-9]+, dropped [1-9]|lost [1-9]/ { print c("33", $0); fflush(); next }
/^config:/ { print c("1;35", $0); fflush(); next }
/joined|SNTP|SpyServer|streaming|^receiver|^bench|reconnecting|^device/ { print c("2", $0); fflush(); next }
