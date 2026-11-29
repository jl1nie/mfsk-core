/* decode_rs_int of WSJT-X (lib/ftrsd/decode_rs.c) on the JT65 code RS(63,12), for tests/rs_erasure_oracle.rs.
 *   rs_erasure_oracle in.bin out.bin
 * in.bin:  i32 count; per record: 63 x i32 data, i32 no_eras, 64 x i32 eras_pos (the first no_eras are read).
 * out.bin: per record: i32 return value of decode_rs_int(rs, data, eras_pos, no_eras, 1), then the 63 x i32 data after it (corrected in place).
 * The code is the one `ftrsdap.c` / `sfrsd3.c` build: 6-bit symbols, gfpoly 0x43, fcr 3, prim 1, 51 roots. */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
extern void *init_rs_int(unsigned int, unsigned int, unsigned int, unsigned int, unsigned int);
extern int decode_rs_int(void *, int *, int *, int, int);

static int rd(FILE *f, int *v, int n) { return fread(v, sizeof(int), n, f) == (size_t)n; }

int main(int argc, char **argv) {
  if (argc != 3) { fprintf(stderr, "usage: %s in.bin out.bin\n", argv[0]); return 2; }
  FILE *fi = fopen(argv[1], "rb"), *fo = fopen(argv[2], "wb");
  if (!fi || !fo) { perror("open"); return 1; }
  int count;
  if (!rd(fi, &count, 1)) return 1;
  void *rs = init_rs_int(6, 0x43, 3, 1, 51);
  if (!rs) { fprintf(stderr, "init_rs_int failed\n"); return 1; }
  for (int r = 0; r < count; r++) {
    int data[63], no_eras, eras[64];
    if (!rd(fi, data, 63) || !rd(fi, &no_eras, 1) || !rd(fi, eras, 64)) return 1;
    int ret = decode_rs_int(rs, data, eras, no_eras, 1);
    fwrite(&ret, sizeof(int), 1, fo);
    fwrite(data, sizeof(int), 63, fo);
  }
  fclose(fo);
  return 0;
}
