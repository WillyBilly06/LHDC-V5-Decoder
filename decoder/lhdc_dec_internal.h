#ifndef LHDC_DEC_INTERNAL_H
#define LHDC_DEC_INTERNAL_H
#include "lhdc_dec.h"
#include "lhdc_tables.h"

#define LHDC_NOINLINE __attribute__((noinline))

#if defined(ESP_PLATFORM)
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_rom_sys.h"
/* 8-byte aligned blocks of internal memory: all of them are read and written for every sample */
#define LHDC_MALLOC(n) heap_caps_aligned_alloc(8, (n), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)
#define LHDC_FREE(p) heap_caps_free(p)
#define LHDC_CLOCK() esp_cpu_get_cycle_count()
#define LHDC_CLOCK_PER_US() esp_rom_get_cpu_ticks_per_us()
#else
#include <stdlib.h>
#define LHDC_MALLOC(n) malloc(n)
#define LHDC_FREE(p) free(p)
#define LHDC_CLOCK() 0u
#define LHDC_CLOCK_PER_US() 1u
#endif

struct lhdc_decoder_t {
    lhdc_dec_config_t config;
    float *out, *work;            /* 2H + 1 and H + 1 words, H samples per channel */
    uint32_t *bits;               /* one channel slice as big-endian words (behind work) */
    float *rot, *tw, *w, *dft15, *ramp;   /* transform tables in RAM (one block from tw on) */
    float *overlap[2];            /* tail of the last frame; the part that is always 0 is not stored */
    float scale;                  /* internal level to output integers */
    int gain_bytes, gain_split;   /* gain table parameters for this slice length */
    float gain_slope;
    uint32_t frame_index;
    uint16_t overlap_bytes, frame_bytes;
    uint8_t channels, initialized;
};
#endif
