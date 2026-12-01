#!/usr/bin/env bash
# Builds Arm's CMSIS-DSP (Apache-2.0) FFT objects for the Cortex-M33 with clang into target/cmsis/libcmsis.a, for the FFT kernel benchmark only (RP2350_BENCH=q15|cf32).
# Needs: clang, git, ar. Sources are cloned (shallow) into target/cmsis/src. Header stubs for string.h / math.h: the FFT needs no libc.
set -euo pipefail
cd "$(dirname "$0")/.."
O=target/cmsis; mkdir -p $O/obj $O/stub
[ -d $O/src/CMSIS-DSP ] || git clone -q --depth 1 https://github.com/ARM-software/CMSIS-DSP.git $O/src/CMSIS-DSP
[ -d $O/src/CMSIS_6 ] || git clone -q --depth 1 https://github.com/ARM-software/CMSIS_6.git $O/src/CMSIS_6
printf '#pragma once\n#include <stddef.h>\nvoid *memcpy(void *, const void *, size_t);\nvoid *memset(void *, int, size_t);\nvoid *memmove(void *, const void *, size_t);\nint memcmp(const void *, const void *, size_t);\n' > $O/stub/string.h
printf '#pragma once\n' > $O/stub/math.h
D=$O/src/CMSIS-DSP
FL="--target=thumbv8m.main-none-eabihf -mcpu=cortex-m33 -mfloat-abi=hard -O3 -ffreestanding -ffunction-sections -fdata-sections -isystem $O/stub -I$D/Include -I$D/PrivateInclude -I$O/src/CMSIS_6/CMSIS/Core/Include"
for f in TransformFunctions/arm_cfft_q15 TransformFunctions/arm_cfft_f32 TransformFunctions/arm_cfft_init_q15 TransformFunctions/arm_cfft_init_f32 \
         TransformFunctions/arm_bitreversal2 TransformFunctions/arm_bitreversal TransformFunctions/arm_cfft_radix8_f32 TransformFunctions/arm_cfft_radix4_q15 CommonTables/arm_common_tables CommonTables/arm_const_structs; do
  clang $FL -c $D/Source/$f.c -o $O/obj/$(basename $f).o
done
rm -f $O/libcmsis.a; ar rcs $O/libcmsis.a $O/obj/*.o
echo "$(git -C $D log -1 --format='CMSIS-DSP %h')" > $O/VERSION; cat $O/VERSION
