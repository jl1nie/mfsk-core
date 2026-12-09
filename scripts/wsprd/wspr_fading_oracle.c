/* Feeds WSJT-X's own `wspr_noncoherent_prepare_tones`, `refine_fading_phase` and `wspr_fading_soft_metrics` (lib/wsprd/wspr_noncoherent.c and
 * wspr_demodulation.c, v3.3.0-beta13, unmodified; the latter is `#include`d, because `refine_fading_phase` is static) the records in argv[1] and writes
 * what they give to argv[2]: the oracle behind `wspr::demod`'s `fading_bit_metrics` test (#767, A2; #786, the beta13 frequency refinement).
 * The soft symbols are those the fading trial of `wspr_demodulation_soft_metrics` makes: on a scratch copy refined by `refine_fading_phase`.
 *
 *   in  (little-endian): i32 count, then per record
 *       i32 n, f32 freq_hz, i32 start_sample, f32 drift_hz, i32 metric_scale, u8 sync[162], i16 real[n], i16 imag[n]
 *       (the baseband as integers: both sides cast them to float, so no FFT's last bit decides the input)
 *   out: per record f32 real[4][162], imag[4][162], phase_real[4][162], phase_imag[4][162] (the tones, as prepared, before the refinement), u8 soft[162],
 *        f32 refined_phase_real[162], refined_phase_imag[162] (tone 0's phasors after `refine_fading_phase`: what the metric reads)
 *
 * Built by scripts/wsprd/build_fading_oracle.sh from a `git archive` of the tag. */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include "wspr_demodulation.c"

int main(int argc, char **argv)
{
    if (argc < 3) { fprintf(stderr, "usage: %s in.bin out.bin\n", argv[0]); return 2; }
    FILE *in = fopen(argv[1], "rb"), *out = fopen(argv[2], "wb");
    if (!in || !out) { perror("open"); return 1; }
    int32_t count;
    if (fread(&count, 4, 1, in) != 1) return 1;
    for (int r = 0; r < count; ++r) {
        int32_t n, start, scale;
        float freq, drift;
        unsigned char sync[162], soft[162];
        if (fread(&n, 4, 1, in) != 1 || fread(&freq, 4, 1, in) != 1 || fread(&start, 4, 1, in) != 1 ||
            fread(&drift, 4, 1, in) != 1 || fread(&scale, 4, 1, in) != 1 || fread(sync, 1, 162, in) != 162) return 1;
        int16_t *ri = malloc(n * sizeof *ri), *qi = malloc(n * sizeof *qi);
        float *re = malloc(n * sizeof *re), *im = malloc(n * sizeof *im);
        if (fread(ri, 2, n, in) != (size_t)n || fread(qi, 2, n, in) != (size_t)n) return 1;
        for (int k = 0; k < n; ++k) { re[k] = (float)ri[k]; im[k] = (float)qi[k]; }
        struct wspr_noncoherent_tones tones;
        wspr_noncoherent_prepare_tones(re, im, n, freq, start, drift, &tones);
        struct wspr_noncoherent_tones refined = tones;
        refine_fading_phase(&refined, sync);
        wspr_fading_soft_metrics(&refined, sync, scale, soft);
        fwrite(tones.real, 4, 4 * 162, out);
        fwrite(tones.imag, 4, 4 * 162, out);
        fwrite(tones.phase_real, 4, 4 * 162, out);
        fwrite(tones.phase_imag, 4, 4 * 162, out);
        fwrite(soft, 1, 162, out);
        fwrite(refined.phase_real[0], 4, 162, out);
        fwrite(refined.phase_imag[0], 4, 162, out);
        free(re); free(im); free(ri); free(qi);
    }
    fclose(out);
    return 0;
}
