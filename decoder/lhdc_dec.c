/* LHDC V5 decoder.
 *
 * A frame is [u16 LE: payload words, flags << 10][payload]; the payload holds one equal slice per channel, each coded on its own:
 *   side information   gain index, noise-shaping scale factors, number of coefficients, predictor choice
 *   range-coded part   two ternary streams: low symbols, then Rice quotients (adaptive sliding-window model)
 *   bit plane          mantissa bits and signs
 * followed by dequantization, band gains and a low-overlap inverse MDCT. The inner loops are in lhdc_kernels.c / *_lx6.S.
 *
 * Buffers. H samples per channel; `out` holds 2H words, `work` H. Each stage reads one H-word area and writes another:
 *                      symbols + coefficients -> spectrum -> first FFT stage -> second stage -> time signal
 *   channel 0          out[0..H)                 work        out[0..H)          work            out[0..H)
 *   channel 1          work                      out[H..2H)  work               out[H..2H)      work
 * so both time signals survive until they are scaled and interleaved into `out`, from the last sample to the first.
 * The transform tables are copied to RAM while the decoder is open; all other tables stay in flash. */
#include "lhdc_dec.h"
#include "lhdc_dec_internal.h"
#include <math.h>
#include <string.h>
#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__)
#error LHDC output safety requires strict finite and unordered comparisons
#endif

#define FAC_BYTES_MAX 768            /* the range decoder never reads more */
#define SYMBOLS_AHEAD 64             /* quotient symbols decoded at a time */

/* ------------------------------------------------ side information ------------------------------------------------ */

/* The first 8 bytes of every channel slice are permuted (one of two ways) and masked. */
static void descramble(const uint8_t *in, uint32_t head[2])
{
    static const uint8_t perm[2][8] = {{4, 0, 1, 5, 7, 3, 2, 6}, {6, 3, 7, 0, 2, 1, 4, 5}}, mask[8] = {0xFF, 0xE7, 0x7A, 0xB3, 0xDA, 0xE5, 0xCD, 0x73};
    const uint8_t *p = perm[in[8] & 1];
    head[0] = head[1] = 0;
    for (int i = 0; i < 8; i++) { const unsigned k = p[i]; head[k >> 2] |= (uint32_t)(in[i] ^ mask[k]) << (24 - 8 * (k & 3)); }
}

typedef struct { uint32_t head[2]; int pos, total; } side_t;
/* n bits (n <= 31); a read past the end returns the bits that are left. */
static uint32_t side_bits(side_t *s, int n)
{
    if (n > s->total - s->pos) n = s->total - s->pos;
    if (n <= 0) return 0;
    const int w = s->pos >> 5, b = s->pos & 31; s->pos += n;
    const uint32_t v = b ? s->head[w] << b | (w ? 0u : s->head[1] >> (32 - b)) : s->head[w];
    return v >> (32 - n);
}

/* Band gains from the scale factors: 1-bit DPCM with an adaptive step, mean removal, 4-tap smoothing, clamp. */
static void band_gains(uint32_t bits, int mode, int n, float *gain)
{
    int32_t sf[32], sum = 0, value = 0;
    if (mode == 23) { for (int i = 0; i < n; i++) gain[i] = 1.0f; return; }   /* flat spectrum: nothing was coded */
    int state = mode, run = 1; uint32_t prev = 0;
    bits <<= 33 - n;                                     /* first bit on top */
    sf[0] = 0;
    for (int i = 1; i < n; i++, bits <<= 1) {
        const uint32_t bit = bits >> 31;
        if (i > 1) {
            if (bit == prev) { state += ++run; if (state > 63) state = 63; }
            else { state = (3 * state + 2) >> 2; run = 1; }
        }
        value += bit ? -lhdc_sns_step[state] : lhdc_sns_step[state];
        sf[i] = value; sum += value; prev = bit;
    }
    const int32_t mean = (int32_t)(((int64_t)-sum * (n == 24 ? 89478485 : 67108864)) >> 31);
    for (int i = 0; i < n; i++) sf[i] += mean;           /* sf[0] was 0 */
    int32_t acc = sf[0] + sf[1] + sf[2] + sf[3];
    for (int i = 0; i < n; i++) {
        int32_t v;
        if (i == 0) v = sf[0];
        else if (i == 1) v = (acc + 2) >> 2;
        else if (i < n - 2) { acc += sf[i + 2] - sf[i - 2]; v = (acc + 2) >> 2; }
        else if (i == n - 2) { acc -= sf[i - 2]; v = (int32_t)(((int64_t)acc * 715827882) >> 31); }
        else v = sf[n - 2];
        v = v < -2560 ? 2560 : v > 1024 ? -1024 : -v;
        gain[i] = v >= 0 ? lhdc_gain_recip[v >> 4] * 0x1p20f : lhdc_gain_recip[(v + 0xa0f) >> 4] * 0x1p30f;
    }
}

/* 2^y for 0 <= y <= 30, bit for bit the exp2f() of the ESP32 C library (powf(2, y) of fdlibm). For base 2 its logarithm part is exact, so
 * only the polynomial remains. ROUNDED keeps the compiler from fusing a product into the next addition: the library is built without that. */
#if LHDC_LX6
#define ROUNDED(x) ({ float r_ = (x); __asm__("" : "+f"(r_)); r_; })
#else
#define ROUNDED(x) ({ volatile float r_ = (x); r_; })
#endif
static float lhdc_exp2(float y)
{
    union { float f; uint32_t u; } hi = {y}, t, z; hi.u &= 0xfffff000u;
    const float lo = y - hi.f; const int n = (int)(y + 0.5f);
    const float rest = hi.f - (float)n;
    t.f = lo + rest; t.u &= 0xfffff000u;
    const float u = ROUNDED(t.f * 0x1.62e400p-1f), v = ROUNDED((lo - (t.f - rest)) * 0x1.62e430p-1f) + ROUNDED(t.f * 0x1.7f7d18p-20f);
    z.f = u + v;
    const float w = v - (z.f - u), q = ROUNDED(z.f * z.f);
    float p = ROUNDED(q * 0x1.637698p-25f) - 0x1.bbd41cp-20f;
    p = ROUNDED(q * p) + 0x1.1566aap-14f; p = ROUNDED(q * p) - 0x1.6c16c2p-9f; p = ROUNDED(q * p) + 0x1.555556p-3f;
    p = z.f - ROUNDED(q * p);
    const float r = ROUNDED(z.f * p) / (p - 2.0f) - (w + ROUNDED(z.f * w));
    z.f = 1.0f - (r - z.f); z.u += (uint32_t)n << 23;
    return z.f;
}

/* Exponent of the quantizer step: linear in the gain index up to a split point, then with a smaller slope that depends on the frame
 * length, bit depth and rate. */
static float gain_exponent(lhdc_decoder_t *dec, int idx, int bytes)
{
    if (dec->gain_bytes != bytes) {
        const uint32_t rate = dec->config.sample_rate; const float x = (float)(bytes - 50);
        float top = 30.0f, div;
        if (dec->config.bit_depth == 24) {
            div = 4.0f;
            if (rate == 96000)       top = 25.7f - (25.7f - 20.75f) / 575.0f * x;
            else if (rate == 192000) top = 25.7f - (25.7f - 24.42f) / 575.0f * x;
            else if (rate <= 48000)  top = 26.2f - (26.2f  - 16.4f)  / 575.0f * x;
        } else {
            div = 2.5f;
            if (rate == 48000)       top = 26.18f - (26.18f - 16.32f) / 575.0f * x;
            else if (rate <= 44100)  top = 26.15f - (26.15f - 16.42f) / 575.0f * x;
        }
        const int start = (int)(top / div), rest = 503 - start;
        dec->gain_split = start; dec->gain_slope = rest ? (top - (float)start) / (float)rest : 0.0f; dec->gain_bytes = bytes;
    }
    const int start = dec->gain_split;
    if (idx <= start) return (float)idx;
    const int lo = idx < 504 ? idx : 504, hi = idx > 504 ? idx : 504;
    const float e = (float)(lo - start) * dec->gain_slope + (float)start + (float)(hi - 504);
    return e > 30.0f ? 30.0f : e;
}

/* The slice from start_bit on, as big-endian words followed by two zero words. The bits that were still scrambled come from head. */
static uint32_t load_bits(uint32_t *bits, const uint8_t *in, int bytes, const side_t *side)
{
    const int left = 8 * bytes - side->pos, words = (left + 31) >> 5;
    const uint8_t *p = in + (side->pos >> 3);
    const uint32_t *w = (const uint32_t *)((uintptr_t)p & ~(uintptr_t)3);
    const unsigned skip = 8u * ((unsigned)(uintptr_t)p & 3u) + ((unsigned)side->pos & 7u);
    const uint32_t *const last = (const uint32_t *)((uintptr_t)(in + bytes - 1) & ~(uintptr_t)3);   /* last word with payload */
    if (words > 0) {
        uint32_t cur = __builtin_bswap32(*w);
        for (int i = 0; i < words; i++) {
            const uint32_t next = w < last ? __builtin_bswap32(w[1]) : 0; w++;
            bits[i] = skip ? cur << skip | next >> (32 - skip) : cur;
            cur = next;
        }
        if (bytes >= 9) { const int n = 64 - side->pos; bits[0] = side->head[1] << (32 - n) | (bits[0] & 0xffffffffu >> n); }
        if (left & 31) bits[words - 1] &= ~0u << (32 - (left & 31));
    }
    bits[words] = bits[words + 1] = 0;
    return (uint32_t)words;
}

/* ------------------------------------------------ range-coded part ------------------------------------------------ */

static void model_init(lhdc_fac_t *S, uint32_t f0, uint32_t f1, uint32_t f2)
{
    S->freq = f0 | f1 << 8 | f2 << 16;
    S->room = (S->freq >> 5 & 0x00070707u) + 0x007F7F7Fu;
    S->total = f0 + f1 + f2; S->scale = 0x80000000u / S->total;
    S->c1 = f0 * S->scale >> 16; S->c2 = (f0 + f1) * S->scale >> 16; S->c3 = S->total * S->scale >> 16;
}

/* Quotient symbols, decoded ahead in chunks. The bit plane starts where the coder stands after the last symbol that was used, so the
 * state at the start of the current chunk is kept and its first symbols are decoded once more at the end. */
typedef struct {
    lhdc_fac_t *now; lhdc_fac_t at_chunk;
    uint8_t *area, *limit, *chunk, *end;
    int first, produced, cap, window, ended;             /* first: number of the chunk's first symbol */
} symbols_t;

/* Decodes the next chunk; returns its first symbol, or -1 at the end of the stream (the cursor may then run past `end`). */
static LHDC_NOINLINE int next_chunk(symbols_t *z)
{
    int n = z->now->end - z->now->pos + 1;               /* a symbol may start only while pos <= end; each uses at most one byte */
    if (z->ended) return -1;
    if (n <= 0 || z->produced >= z->cap) { z->ended = 1; return -1; }
    if (n > SYMBOLS_AHEAD) n = SYMBOLS_AHEAD;
    if (n > z->cap - z->produced) n = z->cap - z->produced;
    uint8_t *to = z->end;
    if (to + SYMBOLS_AHEAD > z->limit) { memcpy(z->area, to - 64, 64); to = z->area + 64; }   /* the model looks back 64 symbols */
    z->at_chunk = *z->now; z->chunk = to; z->end = to + n; z->first = z->produced; z->produced += n;
    lhdc_fac_run(z->now, to, n, z->window);
    return *to;
}
#define SYMBOL(v) do { if (q < end) (v) = *q; else if (((v) = next_chunk(z)) >= 0) { q = z->chunk; end = z->end; } } while (0)

/* Low symbols (at the end of the coefficient area, expanded in place) + quotients -> high part of the coefficients. Up to the last
 * symbol 2, a 0 or 1 stands for itself and a 2 means 2 + quotient; behind it every symbol is the low bit of 2 * quotient + bit.
 * Returns the number of quotient symbols used, or -1 for a value that does not fit. */
static LHDC_NOINLINE int rice_decode(symbols_t *z, int32_t *coeff, const uint8_t *low, int count, int split)
{
    const uint8_t *q = z->end, *end = q, *const stop = low + count, *esc;
    int last2 = count - 1, pivot = count > split ? count - split : 0, bits = 0;
    while (last2 > 0 && low[last2] != 2) last2--;        /* last symbol 2, or 0 */
    esc = last2 < pivot ? stop : low + (last2 + 1 < count ? last2 + 1 : count);
    for (;;) {
        if (!bits) {
            for (; low + 4 <= esc; low += 4, coeff += 4) {   /* four symbols at a time while there is no 2 among them */
                const uint32_t w = *(const uint32_t *)low;
                if (w & 0x02020202u) break;
                coeff[0] = (int32_t)(w & 255u); coeff[1] = (int32_t)(w >> 8 & 255u); coeff[2] = (int32_t)(w >> 16 & 255u); coeff[3] = (int32_t)(w >> 24);
            }
        }
        const uint8_t *const until = bits ? stop : low + 4 <= esc ? low + 4 : esc;
        while (low < until) {
            const int s = *low++; int v; uint32_t value;
            if (!bits && s < 2) { *coeff++ = s; continue; }
            SYMBOL(v);
            if (v == 0) { q++; value = 0; }
            else if (v == 1) {                           /* unary, at most 3 */
                q++; SYMBOL(v); value = 1;
                if (v == 1) { q++; SYMBOL(v); value = 2; if (v == 1) { q++; value = 3; v = -1; } }
                if (v == 0) q++;
            } else if (v < 0) value = 0;
            else {                                       /* base-4 digits, then unary */
                uint32_t digits = 0, ones = 1; unsigned shift = 0; int hi, lo;
                do {
                    if (shift >= 32) return -1;
                    q++; SYMBOL(hi); q++; SYMBOL(lo); q++;
                    digits |= (((hi < 0 ? 0u : (uint32_t)hi) << 1) | (lo < 0 ? 0u : (uint32_t)lo)) << shift; shift += 2;
                    SYMBOL(v);
                } while (v == 2);
                while (v == 1) { ones++; q++; SYMBOL(v); }
                if (v == 0) q++;
                if (shift >= 31 || ones > (uint32_t)INT32_MAX >> shift) return -1;
                value = digits | ones << shift;
                if (value > (uint32_t)INT32_MAX) return -1;
            }
            if (bits) { if (value > (uint32_t)(INT32_MAX - s) / 2) return -1; *coeff++ = (int32_t)(value << 1 | (uint32_t)s); }
            else { if (value > (uint32_t)INT32_MAX - 2) return -1; *coeff++ = (int32_t)value + 2; }
        }
        if (low == stop) break;
        if (low == esc) bits = 1;
    }
    return z->first + (int)(q - z->chunk);
}

/* ------------------------------------------------ one channel ------------------------------------------------ */

/* Bit plane, dequantization and band gains. Coefficients were coded from the highest line down. Returns the largest magnitude. */
static uint32_t decode_plane(lhdc_mant_t *m, const lhdc_format_t *f, const int32_t *coeff, float *spectrum, int count, const float *gain,
                             uint32_t pos, uint32_t shift)
{
    int b = f->bands - 1;
    while (f->band_off[b] >= count) b--;                 /* highest band with coefficients; band 0 starts at 0 */
    m->pos = pos; m->pred = shift << 7; m->peak = 0;
    lhdc_mant_run(m, coeff, spectrum + count - 1, count, gain + b, f->band_off + b);
    return m->peak;
}

/* A and B: H words each (B one more, see lhdc_mant_run). The time signal ends up in A. */
static LHDC_NOINLINE lhdc_dec_ret_t decode_channel(lhdc_decoder_t *dec, const lhdc_format_t *f, const uint8_t *in, int bytes, int frame_bytes,
                                                   int ch, float *A, float *B, uint32_t *bits)
{
    const lhdc_transform_t *t = f->tr; const int H = t->M, bands = f->bands;
    int32_t *const coeff = (int32_t *)A;
    float gain[32]; side_t s; s.pos = 0; s.total = bytes < 8 ? 8 * bytes : 64;
    if (bytes >= 9) descramble(in, s.head);
    else { s.head[0] = s.head[1] = 0; for (int i = 0; i < bytes && i < 8; i++) s.head[i >> 2] |= (uint32_t)in[i] << (24 - 8 * (i & 3)); }

    if (side_bits(&s, 1)) return LHDC_DEC_BITSTREAM_ERROR;
    const int gain_idx = (int)side_bits(&s, 9), mode = (int)side_bits(&s, 4) + 8;
    const int have = s.total - s.pos < bands - 1 ? s.total - s.pos : bands - 1;    /* missing bits read as 0 */
    band_gains(side_bits(&s, bands - 1) << (bands - 1 - have), mode, bands, gain);
    int count = ((int)side_bits(&s, H == 240 ? 7 : H == 480 ? 8 : 9) + 1) * 2; if (count > H) count = H;
    const int slow = (int)side_bits(&s, 1);              /* bit-width predictor: x = 1/8 or 5/8 of the new value */
    const uint32_t shift = frame_bytes >= 320 ? side_bits(&s, 4) : 0;
    const uint32_t words = load_bits(bits, in, bytes, &s);

    lhdc_fac_t S; S.bits = bits; S.end = (8 * bytes - s.pos) >> 3; if (S.end > FAC_BYTES_MAX) S.end = FAC_BYTES_MAX;
    S.range = 0xffffffffu; S.code = words ? bits[0] : 0; S.pos = 4;
    if (S.end < 4) S.code = S.end ? S.code & ~0u << (32 - 8 * S.end) : 0;
    uint8_t *const low = (uint8_t *)A + 3 * H;           /* expanded in place from the front: never overtakes the unread symbols */
    memset(low - 96, 3, 96); model_init(&S, 54, 12, 1); lhdc_fac_run(&S, low, count, f->window1);

    symbols_t z; z.now = &S; z.area = (uint8_t *)B; z.limit = z.area + 4 * H; z.chunk = z.end = z.area + 64;
    z.first = z.produced = z.ended = 0; z.cap = 16 * count; z.window = f->window2;
    memset(z.area, 3, 64); model_init(&S, 90, 16, 1); z.at_chunk = S;
    const int used = rice_decode(&z, coeff, low, count, H / 3);
    if (used < 0) return LHDC_DEC_BITSTREAM_ERROR;
    if (used < z.produced) { S = z.at_chunk; lhdc_fac_run(&S, z.chunk, used - z.first, z.window); }
    else for (int n = used - z.produced; n > 0; n--) {   /* the stream ended inside a quotient */
        uint8_t *const end = z.area + 64; memmove(z.area, z.chunk + (z.produced - z.first) - 64, 64);
        z.chunk = end; z.first = z.produced; lhdc_fac_run(&S, end, 1, z.window); z.produced++;
    }

    /* The coder leaves 2 or 3 unused bytes, depending on its range. If the values explode, the other choice was right. */
    const float step = lhdc_exp2(gain_exponent(dec, gain_idx, frame_bytes / dec->channels));
    uint32_t width[32];                                  /* 5x or x of (5x + 3p)/8 and (x + 7p)/8, x = bit width << 7 */
    for (int i = 0; i < 32; i++) width[i] = (uint32_t)(i ? 32 - i : 31) * (slow ? 128u : 640u);
    lhdc_mant_t m = {bits, words, 0, 0, 0, width, slow ? 7u : 3u, step};
    const int gap = S.range <= 0x2000000u ? 2 : 3; uint32_t at[2];
    for (int i = 0; i < 2; i++) { const int b = S.pos - (i ? 5 - gap : gap); at[i] = b > 0 ? 8u * (uint32_t)b : 0u; }
    const uint32_t peak = decode_plane(&m, f, coeff, B, count, gain, at[0], shift);
    if (peak > 1u << 26 && decode_plane(&m, f, coeff, B, count, gain, at[1], shift) >= peak) decode_plane(&m, f, coeff, B, count, gain, at[0], shift);
    memset(B + count, 0, (size_t)(H - count) * sizeof(float));

    if (H == 960) { lhdc_fft_first_32(B, A, dec->rot, dec->tw, dec->w); lhdc_fft_second_32(A, B, dec->dft15); }
    else if (H == 480) { lhdc_fft_first_16(B, A, dec->rot, dec->tw, dec->w); lhdc_fft_second_16(A, B, dec->dft15); }
    else { lhdc_fft_first_8(B, A, dec->rot, dec->tw, dec->w); lhdc_fft_second_8(A, B, dec->dft15); }
    lhdc_ola(B, dec->rot, dec->ramp, dec->overlap[ch], A, &t->ola);
    return LHDC_DEC_OK;
}

/* ------------------------------------------------ frames ------------------------------------------------ */

/* Decode times since the last lhdc_dec_latency_stats(.., reset), in clock ticks. */
static struct { uint64_t sum; uint32_t frames, max, over, frame_ms, worst_bytes; } latency;

/* Samples left over by the fast loop (all of them for mono): exact peak, clip count, saturation. */
static void emit_slow(const float *l, const float *r, void *out, int n, int channels, int bits, float scale, float *peak, int *clipped)
{
    const float hi = bits == 16 ? 32767.0f : 2147483647.0f, lo = bits == 16 ? -32768.0f : -2147483648.0f;
    while (n--) {                                        /* last sample first; read both channels before writing (out may be l) */
        const float in[2] = {l[n] * scale, channels > 1 ? r[n] * scale : 0.0f};
        for (int c = 0; c < channels; c++) {
            const float v = in[c], a = v < 0 ? -v : v, s = v > hi ? hi : v < lo ? lo : v;
            const int32_t x = s < 2147483648.0f ? (int32_t)s : s == s ? INT32_MAX : 0;
            if (!(a <= *peak)) *peak = a >= 0.0f ? a : INFINITY;
            if (a > hi) ++*clipped;
            if (bits == 16) ((int16_t *)out)[n * channels + c] = (int16_t)x;
            else ((int32_t *)out)[n * channels + c] = x;
        }
    }
}

lhdc_dec_ret_t lhdc_dec_decode_frame(lhdc_decoder_t *dec, const uint8_t *in_data, size_t in_bytes, void *out_pcm, uint32_t out_samples,
                                     size_t *consumed, uint32_t *generated, lhdc_dec_frame_info_t *info)
{
    if (!dec || !dec->initialized) return LHDC_DEC_NOT_INITIALIZED;
    if (!in_data || in_bytes < 4 || !out_pcm || !consumed || !generated) return LHDC_DEC_INVALID_PARAM;
    *consumed = 0; *generated = 0;
    const uint32_t t0 = LHDC_CLOCK();
    const int payload = 2 * ((in_data[0] | in_data[1] << 8) & 0x3ff), channels = dec->channels;
    if (!payload) return LHDC_DEC_BITSTREAM_ERROR;
    if (in_bytes < 2u + (size_t)payload) return LHDC_DEC_NEED_MORE_DATA;
    dec->frame_bytes = (uint16_t)payload;
    const int bytes0 = payload / channels;
    const lhdc_format_t *f = lhdc_get_format(dec->config.sample_rate, dec->config.frame_duration, (uint32_t)bytes0);
    const int H = f->tr->M;
    if ((uint32_t)H > out_samples) return LHDC_DEC_BUF_NOT_ENOUGH;

    const uint8_t *in = in_data + 2; float *left = dec->out, *right = dec->work; lhdc_dec_ret_t ret;
    ret = decode_channel(dec, f, in, bytes0, payload, 0, left, dec->work, dec->bits);
    if (ret != LHDC_DEC_OK) return ret;
    if (channels > 1) {
        ret = decode_channel(dec, f, in + bytes0, payload - bytes0, payload, 1, right, dec->out + H, dec->bits);
        if (ret != LHDC_DEC_OK) memset(right, 0, (size_t)H * sizeof(float));   /* keep channel 0, silence channel 1 */
    }

    /* The codec works at a fixed 24-bit scale; the level trims match the other codecs. 24-bit audio is emitted in 32-bit words. */
    const int bits = dec->config.bit_depth == 16 ? 16 : 32;
    const float limit = bits == 16 ? 32767.0f : 2147483647.0f;
    float peak = 0.0f; int clipped = 0, blocks = H / 2;
    if (channels > 1) {
        uint32_t top = 0;
        blocks = (bits == 16 ? lhdc_out_s16 : lhdc_out_s32)(left, right, out_pcm, blocks, &dec->scale, &top);
        peak = (float)top;
    }
    if (blocks) emit_slow(left, right, out_pcm, 2 * blocks, channels, bits, dec->scale, &peak, &clipped);
    const int conceal = peak > 2.0f * limit;             /* no valid frame gets there: mute it and forget its tail */
    if (conceal) { memset(out_pcm, 0, (size_t)H * (size_t)channels * (size_t)bits / 8); lhdc_dec_flush(dec); }

    *consumed = 2u + (size_t)payload; *generated = (uint32_t)H;
    if (info) {
        memset(info, 0, sizeof *info);
        info->frame_index = dec->frame_index; info->encoded_frame_bytes = (uint32_t)payload; info->samples_per_channel = (uint32_t)H;
        info->channels = (uint8_t)channels; info->sample_rate = dec->config.sample_rate; info->bit_depth = (uint8_t)bits;
        info->frame_duration_ms = (uint8_t)dec->config.frame_duration; info->version = LHDC_DEC_VERSION_1;
    }
    dec->frame_index++;
    const uint32_t dt = LHDC_CLOCK() - t0;
    latency.sum += dt; latency.frames++; latency.frame_ms = (uint32_t)dec->config.frame_duration;
    if (dt > latency.max) { latency.max = dt; latency.worst_bytes = (uint32_t)payload; }
    if (dt > 1000u * latency.frame_ms * LHDC_CLOCK_PER_US()) latency.over++;
    return LHDC_DEC_OK;
}

/* ------------------------------------------------ setup ------------------------------------------------ */

size_t lhdc_dec_get_workspace_size(uint32_t sample_rate, uint8_t frame_duration)
{
    (void)sample_rate; (void)frame_duration;
    return sizeof(lhdc_decoder_t);                       /* the buffers are separate, smaller allocations */
}

void *lhdc_dec_output(lhdc_decoder_t *dec) { return dec ? dec->out : NULL; }

void lhdc_dec_deinit(lhdc_decoder_t *dec)
{
    if (!dec) return;
    if (dec->rot) LHDC_FREE(dec->rot);
    if (dec->tw) LHDC_FREE(dec->tw);
    if (dec->out) LHDC_FREE(dec->out);
    if (dec->work) LHDC_FREE(dec->work);
    if (dec->overlap[0]) LHDC_FREE(dec->overlap[0]);
    if (dec->overlap[1]) LHDC_FREE(dec->overlap[1]);
    dec->rot = dec->tw = dec->out = dec->work = dec->overlap[0] = dec->overlap[1] = NULL; dec->initialized = 0;
}

/* Level trim in dB, so that every format plays as loud as its input (measured with the reference encoder at 900 kbps). */
static float level_trim(uint32_t rate, int depth)
{
    const float db = depth < 24 ? -5.60f : rate == 44100 ? -1.32f : rate == 48000 ? -0.21f : rate == 96000 ? -1.29f : rate == 192000 ? 0.79f : 0.0f;
    return exp2f(db / 6.020599913f);
}

lhdc_decoder_t *lhdc_dec_init(void *workspace, const lhdc_dec_config_t *config)
{
    static const lhdc_dec_config_t standard = {LHDC_DEC_SR_48000, LHDC_DEC_BITDEPTH_24, LHDC_DEC_FRAME_5MS, 2, 2046, 0};
    lhdc_decoder_t *dec = workspace;
    if (!dec) return NULL;
    lhdc_dec_deinit(dec);                                /* the workspace must be zeroed before the first call */
    memset(dec, 0, sizeof *dec);
    dec->config = config ? *config : standard;
    dec->channels = dec->config.channels ? dec->config.channels : 2; if (dec->channels > 2) return NULL;
    const lhdc_transform_t *t = lhdc_get_format(dec->config.sample_rate, dec->config.frame_duration ? dec->config.frame_duration : 5, 2046)->tr;
    const size_t H = (size_t)t->M, bits = 2046u / dec->channels / 4u + 4u;
    dec->overlap_bytes = (uint16_t)(t->ola.overlap_last + 16);
    dec->out = LHDC_MALLOC((2 * H + 1) * sizeof(float));
    dec->work = LHDC_MALLOC((H + 1 + bits) * sizeof(float));
    for (int c = 0; c < dec->channels; c++) dec->overlap[c] = LHDC_MALLOC(dec->overlap_bytes);
    /* The transform reads its tables all the time: from flash they would compete with the code for the 32 KB cache. */
    const size_t w = H == 240 ? 1 : H / 30;               /* floats in t->w */
    dec->rot = LHDC_MALLOC(H * sizeof(float)); dec->tw = LHDC_MALLOC((H + w + 22 + 8 * (size_t)t->ola.slope) * sizeof(float));
    if (!dec->rot || !dec->tw || !dec->out || !dec->work || !dec->overlap[0] || (dec->channels > 1 && !dec->overlap[1])) { lhdc_dec_deinit(dec); return NULL; }
    dec->bits = (uint32_t *)dec->work + H + 1;
    dec->w = dec->tw + H; dec->dft15 = dec->w + w; dec->ramp = dec->dft15 + 22;
    memcpy(dec->rot, t->rot, H * sizeof(float)); memcpy(dec->tw, t->tw, H * sizeof(float));
    memcpy(dec->w, t->w, w * sizeof(float)); memcpy(dec->dft15, lhdc_dft15_consts, sizeof lhdc_dft15_consts);
    memcpy(dec->ramp, t->ramp, 8 * (size_t)t->ola.slope * sizeof(float));
    /* 2^(output bits - 23), the transform gain, and the level trim */
    const int depth = dec->config.bit_depth, out_bits = depth == 24 ? 32 : depth;
    dec->scale = ldexpf(1.0f, out_bits - 23) * (float)(t->M / 240) * level_trim(dec->config.sample_rate, depth);
    dec->gain_bytes = -1;
    lhdc_dec_flush(dec);
    dec->initialized = 1;
    return dec;
}

void lhdc_dec_flush(lhdc_decoder_t *dec)
{
    if (dec) for (int c = 0; c < 2; c++) if (dec->overlap[c]) memset(dec->overlap[c], 0, dec->overlap_bytes);
}

void lhdc_dec_reset(lhdc_decoder_t *dec)
{
    if (!dec) return;
    lhdc_dec_flush(dec); dec->frame_index = 0; dec->frame_bytes = 0;
}

lhdc_dec_ret_t lhdc_dec_get_config(lhdc_decoder_t *dec, lhdc_dec_config_t *config)
{
    if (!dec || !config) return LHDC_DEC_INVALID_PARAM;
    *config = dec->config;
    if (dec->frame_bytes) { config->channels = dec->channels; config->max_frame_bytes = dec->frame_bytes; }
    return LHDC_DEC_OK;
}

void lhdc_dec_latency_stats(lhdc_dec_latency_t *out, int reset)
{
    if (out) {
        const uint32_t per_us = LHDC_CLOCK_PER_US();
        out->frames = latency.frames; out->avg_us = latency.frames ? (uint32_t)(latency.sum / latency.frames) / per_us : 0;
        out->max_us = latency.max / per_us; out->over = latency.over; out->budget_us = 1000u * latency.frame_ms; out->worst_bytes = latency.worst_bytes;
    }
    if (reset) memset(&latency, 0, sizeof latency);
}

const char *lhdc_dec_strerror(lhdc_dec_ret_t ret)
{
    static const char *const text[] = {"Success", "Generic error", "Invalid parameter", "Invalid handle", "Decoder not initialized",
        "Output buffer not large enough", "Bitstream error", "Unsupported LHDC version", "Unsupported sample rate", "Unsupported format",
        "Need more input data"};
    return ret <= 0 && ret >= -10 ? text[-ret] : "Unknown error";
}

/* The same counters without this header, for an extern declaration in the application. */
void lhdc_dec_latency_stats_raw(uint32_t *frames, uint32_t *avg_us, uint32_t *max_us, uint32_t *over, uint32_t *budget_us, uint32_t *worst_bytes, int reset)
{
    lhdc_dec_latency_t st;
    lhdc_dec_latency_stats(&st, reset);
    if (frames) *frames = st.frames;
    if (avg_us) *avg_us = st.avg_us;
    if (max_us) *max_us = st.max_us;
    if (over) *over = st.over;
    if (budget_us) *budget_us = st.budget_us;
    if (worst_bytes) *worst_bytes = st.worst_bytes;
}

volatile int g_lhdc_trace;
void lhdc_dec_free_window(void) {}
void lhdc_dec_free_slot_scratch(void) {}
