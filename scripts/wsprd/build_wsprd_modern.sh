#!/usr/bin/env bash
# Build upstream `wsprd` of v3.3.0-beta11 or later from a clean export of a WSJT-X tag, without CMake/Qt: the sources of `add_executable(wsprd ...)` (CMakeLists.txt, `wsprd_CSRCS`
# + `wspr_decoder_CSRCS` + `wsprd_decode_CSRCS` of CMake/Sources.cmake + lib/indexx.f90, osdwspr.f90, wspr_parallel.f90) with the flags a default (RELEASE) CMake build gives them on
# GCC, as `build_wsprd.sh` does for beta6 (whose source list changed in beta11: the decoder moved to wspr_decoder.c and friends). Then upstream's own golden check, as there.
#
#   scripts/wsprd/build_wsprd_modern.sh [WSJT-X-dir] [out-dir]     WSPRD_TAG defaults to v3.3.0-beta13
#   FFTW3_PREFIX=/opt/homebrew  where fftw3.h and libfftw3f live when not under /usr (macOS Homebrew)
# Output: <out-dir>/wsprd (+ exported-commit). Requires gcc, gfortran, fftw3f, git, tar. The clone is not touched (`git archive`).
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(cd "$HERE/../.." && pwd)"
TAG="${WSPRD_TAG:-v3.3.0-beta13}"
WSJTX_DIR="${1:-$REPO_ROOT/../WSJT-X}"
OUT_DIR="${2:-$REPO_ROOT/target/wsprd-$TAG}"
FFTW="${FFTW3_PREFIX:-/usr}"
for t in gcc gfortran git tar; do command -v "$t" >/dev/null || { echo "error: $t not found" >&2; exit 1; }; done
[[ -f "$FFTW/include/fftw3.h" ]] || { echo "error: $FFTW/include/fftw3.h not found (set FFTW3_PREFIX)" >&2; exit 1; }
git -C "$WSJTX_DIR" rev-parse --verify --quiet "$TAG^{commit}" >/dev/null || { echo "tag $TAG not found in $WSJTX_DIR" >&2; exit 1; }
rm -rf "$OUT_DIR"; mkdir -p "$OUT_DIR/src" "$OUT_DIR/obj"; OUT_DIR="$(cd "$OUT_DIR" && pwd)"
git -C "$WSJTX_DIR" archive "$TAG" lib $(git -C "$WSJTX_DIR" ls-tree --name-only "$TAG" | grep -E '^Decoder[A-Za-z]*\.h$' || true) | tar -x -C "$OUT_DIR/src"
git -C "$WSJTX_DIR" rev-parse "$TAG^{commit}" > "$OUT_DIR/exported-commit"
S="$OUT_DIR/src"
CFLAGS=(-O3 -DNDEBUG -fdata-sections -ffunction-sections -pthread -w -I"$S" -I"$S/lib" -I"$S/lib/wsprd" -I"$FFTW/include")
FFLAGS=(-O3 -DNDEBUG -funroll-loops -fno-f2c -ffpe-summary=invalid,zero,overflow,underflow -Wno-conversion -Wno-c-binding-type -fno-second-underscore -w)
cd "$OUT_DIR/obj"
for c in lib/lookup3.c lib/wsprd/wsprd.c lib/wsprd/nhash.c lib/init_random_seed.c \
         lib/wsprd/wspr_decoder.c lib/wsprd/wspr_tsan.c lib/wsprd/wspr_noncoherent.c lib/wsprd/wspr_demodulation.c lib/wsprd/wsprsim_utils.c \
         lib/wsprd/wspr_pack.c lib/wsprd/wsprd_utils.c lib/wsprd/fano.c lib/wsprd/jelinek.c lib/wsprd/tab.c \
         lib/wsprd/wsprd_decode.c lib/wsprd/wav_metadata.c; do
  [[ -f "$S/$c" ]] || continue
  gcc "${CFLAGS[@]}" -c "$S/$c" -o "$(basename "$c" .c).o"
done
for f in lib/indexx.f90 lib/wsprd/osdwspr.f90 lib/wsprd/wspr_parallel.f90; do
  gfortran "${FFLAGS[@]}" -c "$S/$f" -o "$(basename "$f" .f90).o"
done
gfortran -o "$OUT_DIR/wsprd" ./*.o -L"$FFTW/lib" -lfftw3f -lm -pthread
echo "built $OUT_DIR/wsprd ($TAG $(cat "$OUT_DIR/exported-commit"))"
SAMPLE="$WSJTX_DIR/samples/WSPR/150426_0918.wav"
EXPECTED_REL="test/fixtures/wspr_150426_0918.expected.txt"
if [[ -f "$SAMPLE" ]]; then
  W="$OUT_DIR/golden"; mkdir -p "$W"
  git -C "$WSJTX_DIR" show "$TAG:$EXPECTED_REL" > "$W/expected.txt"
  ( cd "$W" && "$OUT_DIR/wsprd" -a "$W" "$SAMPLE" > actual.txt 2> stderr.txt )
  if [[ -s "$W/stderr.txt" ]] || ! cmp -s "$W/expected.txt" "$W/actual.txt"; then
    echo "error: wsprd differs from upstream's $EXPECTED_REL (see $W)" >&2; exit 1
  fi
  echo "upstream golden ($EXPECTED_REL): identical"
else
  echo "warning: $SAMPLE not found; upstream golden check skipped" >&2
fi
