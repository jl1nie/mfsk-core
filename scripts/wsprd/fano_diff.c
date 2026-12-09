/* Differential harness for lib/wsprd/fano.c: feeds `fano()` a fixed pseudo-random list of 162-symbol soft inputs and prints what it returns, one line per input
 * (return value, metric, cycles, maxnp, the decoded bytes). Built twice by scripts/wsprd/fano_diff.sh, against two WSJT-X tags, whose outputs must be identical:
 * v3.3.0-beta13's response-vector rewrite of the branch ranking (the tie goes to the 1-branch as before) claims to change nothing. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "fano.h"

static uint64_t s = 0x9E3779B97F4A7C15ull;
static uint32_t rnd(void) { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (uint32_t)(s >> 16); }

int main(void)
{
    int mettab[2][256];
    for (int i = 0; i < 256; ++i) mettab[0][i] = (int)(10 * ((i - 128) / 20.0));
    for (int i = 0; i < 256; ++i) mettab[1][i] = mettab[0][255 - i];
    for (int trial = 0; trial < 60000; ++trial) {
        unsigned char info[11] = {0}, symbols[162], data[11];
        for (int i = 0; i < 7; ++i) info[i] = (unsigned char)rnd();
        info[6] &= 0xc0;
        encode(symbols, info, 11);
        int mode = trial % 6;
        for (int i = 0; i < 162; ++i) {
            int soft;
            if (mode == 0)      soft = symbols[i] ? 128 + 60 : 128 - 60;               // clean
            else if (mode == 1) soft = (symbols[i] ? 128 + 40 : 128 - 40) + (int)(rnd() % 120) - 60;   // noisy
            else if (mode == 2) soft = (int)(rnd() % 256);                              // no signal
            else if (mode == 3) soft = 128;                                             // every branch ties
            else if (mode == 4) soft = (symbols[i] ? 128 + 10 : 128 - 10) + (int)(rnd() % 40) - 20; // weak
            else                soft = (rnd() % 7 == 0) ? 128 : (symbols[i] ? 255 : 0);  // ties among saturated values
            if (soft < 0) soft = 0;
            if (soft > 255) soft = 255;
            symbols[i] = (unsigned char)soft;
        }
        unsigned int metric = 0, cycles = 0, maxnp = 0;
        memset(data, 0, sizeof data);
        unsigned int maxc = (trial % 5 == 0) ? 20 : 10000;                              // some runs time out
        int ret = fano(&metric, &cycles, &maxnp, data, symbols, 81, mettab, 60, maxc);
        printf("%d %u %u %u", ret, metric, cycles, maxnp);
        for (int i = 0; i < 11; ++i) printf(" %02x", data[i]);
        printf("\n");
    }
    return 0;
}
