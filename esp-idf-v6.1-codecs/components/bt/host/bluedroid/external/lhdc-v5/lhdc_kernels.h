/* LHDC V5 decoder: the inner loops. lhdc_kernels.c has portable versions; on the Xtensa LX6 (ESP32) lhdc_loops_lx6.S and
 * lhdc_fft_lx6.S replace them with the same operations scheduled for that pipeline (bit-identical output). */
#ifndef LHDC_KERNELS_H
#define LHDC_KERNELS_H
#include <stdint.h>

#if defined(__XTENSA__)
#define LHDC_LX6 1
#else
#define LHDC_LX6 0
#endif

/* Range decoder with its adaptive ternary model (field order is used by the assembly). */
typedef struct {
    uint32_t range, code;
    int32_t pos, end;        /* next byte, number of bytes (reads past the end give 0) */
    const uint32_t *bits;    /* the bytes as big-endian words */
    uint32_t freq;           /* three frequencies, 8 bits each */
    uint32_t room;           /* 127 + (rescale threshold - frequency), 8 bits each */
    uint32_t c1, c2, c3;     /* cumulative table, 15 bits */
    uint32_t total, scale;   /* sum of the frequencies, 2^31 / total */
} lhdc_fac_t;
void lhdc_fac_run(lhdc_fac_t *S, uint8_t *out, int n, int window);

/* Mantissa and sign bits (field order is used by the assembly). */
typedef struct {
    const uint32_t *bits;    /* big-endian words, two zero words after the last one */
    uint32_t words;          /* index of the first zero word */
    uint32_t pos;            /* bit position */
    uint32_t pred;           /* bit-width predictor, 7 fractional bits */
    uint32_t peak;           /* largest magnitude so far */
    const uint32_t *width;   /* weighted bit width by number of leading zeros of the magnitude */
    uint32_t weight;         /* predictor weight: 3 or 7 (of 8) */
    float step;              /* quantizer step */
} lhdc_mant_t;
/* top coefficients, highest line first: out points at line top - 1 and walks down to line 0 (out[1] is read and written back). gain and
 * off point at the entries of the band that holds line top - 1; off[..] are the first lines of the bands, down to 0. */
void lhdc_mant_run(lhdc_mant_t *m, const int32_t *coeff, float *out, int top, const float *gain, const uint16_t *off);

/* Inverse transform of M = 30*n1 coefficients (n1 = 8, 16, 32): first stage in -> G, second stage G -> X, then rotation, window and
 * overlap-add. in, G and X are M floats each; X may be in. */
void lhdc_fft_first_8(const float *in, float *G, const float *rot, const float *tw, const float *w);
void lhdc_fft_first_16(const float *in, float *G, const float *rot, const float *tw, const float *w);
void lhdc_fft_first_32(const float *in, float *G, const float *rot, const float *tw, const float *w);
void lhdc_fft_second_8(const float *G, float *X, const float *consts);
void lhdc_fft_second_16(const float *G, float *X, const float *consts);
void lhdc_fft_second_32(const float *G, float *X, const float *consts);
typedef struct {             /* sizes in the form the assembly uses */
    int32_t half;            /* bytes of P/2 complex values, P = M/2 */
    float inv;               /* 1/M */
    int32_t flat, slope;     /* blocks of 4 samples where the window is 0/1, and on the ramp */
    int32_t pcm_last, overlap_last, ramp_last;   /* byte offsets of the last 4 values */
} lhdc_ola_dim_t;
/* overlap keeps zero-run + ramp values only: the rest of the window's second half is 0. */
void lhdc_ola(const float *X, const float *rot, const float *ramp, float *overlap, float *pcm, const lhdc_ola_dim_t *d);

/* Scale, truncate and interleave, last sample first (out may start at left), two stereo samples per block. *peak: largest integer
 * magnitude. Stops before a block that contains a saturated sample; returns the blocks left. */
int lhdc_out_s32(const float *left, const float *right, int32_t *out, int blocks, const float *scale, uint32_t *peak);
int lhdc_out_s16(const float *left, const float *right, int32_t *out, int blocks, const float *scale, uint32_t *peak);
#endif
