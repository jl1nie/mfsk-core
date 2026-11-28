/* Feeds WSJT-X's own `wspr_pack_message` (lib/wsprd/wspr_pack.c, v3.3.0-beta11, unmodified; the one packer `wqencode`, `wsprsim` and `wsprd` share since f28bd7b43) the messages in
 * argv[1] and writes what it answers to stdout: the oracle behind `tests/fixtures/wspr_pack_beta11.tsv` (#767 B3).
 *
 *   in : repeated records, little-endian: u32 length, then that many message bytes (a message may hold any byte, so no line format)
 *   out: one line a record: "ok\t<ntype>\t<50 bits>" or "reject\t0\t<50 zeros>"
 *
 * The 50 bits are the first 50 bits of the 11-byte payload `wspr_pack_message` writes (the rest is the zero tail). Built by scripts/wspr/build_pack_c_oracle.sh. */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include "wspr_pack.h"

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: %s in.bin\n", argv[0]); return 2; }
    FILE *in = fopen(argv[1], "rb");
    if (!in) { perror("open"); return 1; }
    uint32_t len;
    while (fread(&len, 4, 1, in) == 1) {
        char *msg = malloc(len + 1);
        if (len && fread(msg, 1, len, in) != len) return 1;
        unsigned char data[WSPR_PACKED_SIZE];
        int ntype = wspr_pack_message(msg, len, data);
        if (ntype == WSPR_PACK_INVALID) {
            printf("reject\t0\t");
            for (int i = 0; i < 50; ++i) putchar('0');
            putchar('\n');
        } else {
            printf("ok\t%d\t", ntype);
            for (int i = 0; i < 50; ++i) putchar('0' + ((data[i / 8] >> (7 - i % 8)) & 1));
            putchar('\n');
        }
        free(msg);
    }
    return 0;
}
