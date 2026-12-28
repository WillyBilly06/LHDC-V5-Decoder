#ifndef LHDC_TABLES_H
#define LHDC_TABLES_H
#include "lhdc_kernels.h"

/* Inverse transform of M coefficients to M new samples. */
typedef struct {
    int M;
    const float *rot, *tw, *w, *ramp;
    lhdc_ola_dim_t ola;
} lhdc_transform_t;
/* Coding layout of a frame. */
typedef struct {
    const lhdc_transform_t *tr;
    const uint16_t *band_off;
    uint8_t bands, window1, window2;
} lhdc_format_t;
const lhdc_format_t *lhdc_get_format(uint32_t sample_rate, uint32_t frame_ms, uint32_t channel_bytes);

extern const int16_t lhdc_sns_step[64];
extern const float lhdc_gain_recip[161];
extern const float lhdc_dft15_consts[22];
#endif
