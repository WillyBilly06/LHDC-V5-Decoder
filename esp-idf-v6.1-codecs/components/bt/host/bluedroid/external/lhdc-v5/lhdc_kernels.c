/* Portable versions of the LHDC V5 inner loops (see lhdc_kernels.h). Not compiled into Xtensa builds. */
#include "lhdc_kernels.h"
#include <string.h>
#if !LHDC_LX6

/* ---------------- range decoder ---------------- */
void lhdc_fac_run(lhdc_fac_t *S, uint8_t *out, int n, int window)
{
    uint32_t range = S->range, code = S->code, F = S->freq, R = S->room;
    for (int i = 0; i < n; i++) {
        const uint32_t r = range >> 15, t1 = r * S->c1;
        int sym;
        if (code < t1) { sym = 0; range = t1; }
        else {
            const uint32_t t2 = r * S->c2;
            if (code < t2) { sym = 1; code -= t1; range = t2 - t1; }
            else { sym = 2; code -= t2; range = r * S->c3 - t2; }
        }
        /* one symbol enters the window, out[i - window] leaves it (3: none yet, touches only the unused top byte) */
        const uint32_t in = 1u << (8 * sym), old = 1u << (8 * out[i - window]);
        out[i] = (uint8_t)sym;
        F += in - old; R += old - in;
        if (!(R >> (8 * sym + 7) & 1u)) {            /* frequency reached its threshold f + (f >> 5) */
            const uint32_t f0 = F & 255u, s2 = f0 + (F >> 8 & 255u), s3 = s2 + (F >> 16 & 255u);
            if (s3 != S->total) { S->total = s3; S->scale = 0x80000000u / s3; S->c3 = s3 * S->scale >> 16; }
            S->c1 = f0 * S->scale >> 16; S->c2 = s2 * S->scale >> 16;
            R = (F >> 5 & 0x00070707u) + 0x007F7F7Fu;
        }
        if (range < 1u << 24) {                      /* one byte is always enough: see lhdc_loops_lx6.S */
            code = code << 8 | (S->pos < S->end ? S->bits[S->pos >> 2] >> (24 - 8 * (S->pos & 3)) & 255u : 0u);
            S->pos++; range <<= 8;
        }
    }
    S->range = range; S->code = code; S->freq = F; S->room = R;
}

/* ---------------- mantissa and sign bits, dequantization, band gain ---------------- */
void lhdc_mant_run(lhdc_mant_t *m, const int32_t *coeff, float *out, int top, const float *gain, const uint16_t *off)
{
    for (int line = top - 1; line >= 0; line--, coeff++, out--) {
        if (line < *off) { off--; gain--; }
        uint32_t w = m->pos >> 5; if (w > m->words) w = m->words;
        const unsigned b = m->pos & 31u, s = (m->pred + 64u) >> 7;
        const uint32_t v = b ? m->bits[w] << b | m->bits[w + 1] >> (32 - b) : m->bits[w];
        const uint32_t mag = s ? (uint32_t)*coeff << s | v >> (32 - s) : (uint32_t)*coeff;
        m->pos += s; m->pred *= m->weight;
        if (mag) {
            const uint32_t a = (int32_t)mag < 0 ? 0u - mag : mag;
            m->pos++;
            if (a > m->peak) m->peak = a;
            m->pred += m->width[__builtin_clz(a)];
            const float f = (float)(int32_t)(v << s >> 31 ? 0u - mag : mag) * m->step;
            *out = f * *gain;
        } else *out = 0.0f;
        m->pred >>= 3;
    }
}

/* ---------------- transform ---------------- */
typedef struct { float r, i; } cpx;
static inline int bitrev(int v, int bits) { int r = 0; while (bits--) { r = r << 1 | (v & 1); v >>= 1; } return r; }
/* u +- w*b */
#define BUTTERFLY(u, b, tr, ti) do { const cpx u_ = (u); const float tr_ = (tr), ti_ = (ti); \
    (u).r = u_.r + tr_; (u).i = u_.i + ti_; (b).r = u_.r - tr_; (b).i = u_.i - ti_; } while (0)

static void first_stage(int n1, const float *in, float *G, const float *rot, const float *tw, const float *w)
{
    const int M = 30 * n1, bits = n1 == 8 ? 3 : n1 == 16 ? 4 : 5;
    cpx x[32];
    for (int n2 = 0; n2 < 15; n2++) {
        for (int i = 0; i < n1; i++) {               /* gather in bit-reversed order, pre-rotation folded in */
            const int k = n2 + 15 * bitrev(i, bits);
            const float r0 = in[2 * k], i0 = in[M - 1 - 2 * k], rr = rot[2 * k], ri = rot[2 * k + 1];
            x[i].r = r0 * rr - i0 * ri; x[i].i = r0 * ri + i0 * rr;
        }
        for (int k = 0; k < n1; k += 2) BUTTERFLY(x[k], x[k + 1], x[k + 1].r, x[k + 1].i);
        for (int k = 0; k < n1; k += 4) {
            BUTTERFLY(x[k], x[k + 2], x[k + 2].r, x[k + 2].i);
            BUTTERFLY(x[k + 1], x[k + 3], x[k + 3].i, -x[k + 3].r);
        }
        if (n1 == 8) {                               /* twiddles 1, c(1-i), -i, -c(1+i) */
            const float c = w[0];
            BUTTERFLY(x[0], x[4], x[4].r, x[4].i);
            BUTTERFLY(x[1], x[5], c * (x[5].r + x[5].i), c * (x[5].i - x[5].r));
            BUTTERFLY(x[2], x[6], x[6].i, -x[6].r);
            BUTTERFLY(x[3], x[7], c * (x[7].i - x[7].r), -c * (x[7].r + x[7].i));
        } else for (int m = 8; m <= n1; m *= 2) {
            const int h = m / 2, step = n1 / m;
            for (int k = 0; k < n1; k += m) {
                BUTTERFLY(x[k], x[k + h], x[k + h].r, x[k + h].i);
                for (int j = 1; j < h; j++) {
                    const float wr = w[2 * j * step], wi = w[2 * j * step + 1]; const cpx b = x[k + j + h];
                    BUTTERFLY(x[k + j], x[k + j + h], wr * b.r - wi * b.i, wr * b.i + wi * b.r);
                }
            }
        }
        for (int k1 = 0; k1 < n1; k1++, tw += 2) {   /* four-step twiddle, stored transposed */
            G[2 * (15 * k1 + n2)] = x[k1].r * tw[0] - x[k1].i * tw[1];
            G[2 * (15 * k1 + n2) + 1] = x[k1].r * tw[1] + x[k1].i * tw[0];
        }
    }
}

/* 15-point DFTs (3 x 5). consts: 1/2, sin 2pi/3, cos 2pi/5, sin 2pi/5, -cos 4pi/5, sin 4pi/5, then exp(-2 pi i k1 n2 / 15) */
static void second_stage(int n1, const float *G, float *X, const float *c)
{
    for (int k = 0; k < n1; k++, G += 30, X += 2) {
        cpx B[15];
        for (int n2 = 0; n2 < 5; n2++) {
            const cpx g0 = {G[2 * n2], G[2 * n2 + 1]}, g1 = {G[10 + 2 * n2], G[11 + 2 * n2]}, g2 = {G[20 + 2 * n2], G[21 + 2 * n2]};
            const float sr = g1.r + g2.r, si = g1.i + g2.i, dr = g1.r - g2.r, di = g1.i - g2.i;
            const float ur = g0.r - c[0] * sr, ui = g0.i - c[0] * si, vr = c[1] * dr, vi = c[1] * di;
            const cpx a1 = {ur + vi, ui - vr}, a2 = {ur - vi, ui + vr};
            B[n2].r = g0.r + sr; B[n2].i = g0.i + si;
            if (!n2) { B[5] = a1; B[10] = a2; continue; }
            const float *t1 = c + 4 + 2 * n2, *t2 = t1 + 8;
            B[5 + n2].r = a1.r * t1[0] - a1.i * t1[1]; B[5 + n2].i = a1.r * t1[1] + a1.i * t1[0];
            B[10 + n2].r = a2.r * t2[0] - a2.i * t2[1]; B[10 + n2].i = a2.r * t2[1] + a2.i * t2[0];
        }
        for (int k1 = 0; k1 < 3; k1++) {
            const cpx *b = B + 5 * k1;
            const float t1r = b[1].r + b[4].r, t1i = b[1].i + b[4].i, t2r = b[2].r + b[3].r, t2i = b[2].i + b[3].i;
            const float t3r = b[1].r - b[4].r, t3i = b[1].i - b[4].i, t4r = b[2].r - b[3].r, t4i = b[2].i - b[3].i;
            const float m1r = b[0].r + c[2] * t1r - c[4] * t2r, m1i = b[0].i + c[2] * t1i - c[4] * t2i;
            const float m2r = b[0].r - c[4] * t1r + c[2] * t2r, m2i = b[0].i - c[4] * t1i + c[2] * t2i;
            const float p1r = c[3] * t3r + c[5] * t4r, p1i = c[3] * t3i + c[5] * t4i;
            const float p2r = c[5] * t3r - c[3] * t4r, p2i = c[5] * t3i - c[3] * t4i;
            float *x = X + 2 * n1 * k1; const int st = 6 * n1;
            x[0] = b[0].r + t1r + t2r;   x[1] = b[0].i + t1i + t2i;
            x[st] = m1r + p1i;           x[st + 1] = m1i - p1r;
            x[2 * st] = m2r + p2i;       x[2 * st + 1] = m2i - p2r;
            x[3 * st] = m2r - p2i;       x[3 * st + 1] = m2i + p2r;
            x[4 * st] = m1r - p1i;       x[4 * st + 1] = m1i + p1r;
        }
    }
}
void lhdc_fft_first_8(const float *in, float *G, const float *rot, const float *tw, const float *w) { first_stage(8, in, G, rot, tw, w); }
void lhdc_fft_first_16(const float *in, float *G, const float *rot, const float *tw, const float *w) { first_stage(16, in, G, rot, tw, w); }
void lhdc_fft_first_32(const float *in, float *G, const float *rot, const float *tw, const float *w) { first_stage(32, in, G, rot, tw, w); }
void lhdc_fft_second_8(const float *G, float *X, const float *c) { second_stage(8, G, X, c); }
void lhdc_fft_second_16(const float *G, float *X, const float *c) { second_stage(16, G, X, c); }
void lhdc_fft_second_32(const float *G, float *X, const float *c) { second_stage(32, G, X, c); }

/* Each rotated value v appears twice in the block (once mirrored), so sample n and its mirror 2P-1-n are made together:
 *   re of the upper half -> pcm[n], -pcm[mirror];  im of the upper half -> overlap[n], overlap[mirror]   (n even)
 *   im of the lower half -> -pcm[n], pcm[mirror];  re of the lower half -> -overlap[n], -overlap[mirror] (n odd) */
void lhdc_ola(const float *X, const float *rot, const float *ramp, float *overlap, float *pcm, const lhdc_ola_dim_t *d)
{
    const int half = d->half / 8, last = d->pcm_last / 4 + 3, z = 4 * d->flat, t = d->ramp_last / 4 + 4;
    for (int n = 0; n < 2 * half; n++) {
        const int up = !(n & 1), k = up ? half + n / 2 : half - 1 - n / 2, m = last - n;
        const float xr = X[2 * k], xi = X[2 * k + 1], rr = rot[2 * k], ri = rot[2 * k + 1];
        const float re = (xr * rr - xi * ri) * d->inv, im = (xr * ri + xi * rr) * d->inv;
        const float a = up ? re : -im, b = up ? im : -re;
        if (n < z) { pcm[n] = overlap[n]; pcm[m] = -a; overlap[n] = b; }
        else {
            const float rise = ramp[n - z], fall = ramp[t - 1 - (n - z)];
            pcm[n] = a * rise + overlap[n]; pcm[m] = -a * fall + overlap[m];
            overlap[n] = b * fall; overlap[m] = b * rise;
        }
    }
}

/* ---------------- output ---------------- */
static int32_t trunc_sat(float v) { return v >= 2147483648.0f ? INT32_MAX : v < -2147483648.0f ? INT32_MIN : v == v ? (int32_t)v : INT32_MAX; }
static int out_blocks(const float *left, const float *right, int32_t *out, int blocks, float scale, uint32_t *peak, int wide)
{
    const uint32_t rail = wide ? 0x7fffffffu : 32767u;
    for (; blocks; blocks--) {
        int32_t v[4]; uint32_t top = 0; const int n = 2 * blocks - 2;
        for (int i = 0; i < 4; i++) {
            v[i] = trunc_sat((i & 1 ? right : left)[n + i / 2] * scale);
            const uint32_t a = v[i] < 0 ? 0u - (uint32_t)v[i] : (uint32_t)v[i]; if (a > top) top = a;
        }
        if (top > *peak) *peak = top;
        if (top >= rail) break;
        if (wide) memcpy(out + 2 * n, v, sizeof v);
        else for (int i = 0; i < 2; i++) { const int16_t s[2] = {(int16_t)v[2 * i], (int16_t)v[2 * i + 1]}; memcpy(out + n + i, s, 4); }
    }
    return blocks;
}
int lhdc_out_s32(const float *l, const float *r, int32_t *out, int blocks, const float *scale, uint32_t *peak) { return out_blocks(l, r, out, blocks, *scale, peak, 1); }
int lhdc_out_s16(const float *l, const float *r, int32_t *out, int blocks, const float *scale, uint32_t *peak) { return out_blocks(l, r, out, blocks, *scale, peak, 0); }
#endif
