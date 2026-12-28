/* LHDC V5 inner loops for the Xtensa LX6 (ESP32): range decoder, coefficient bit plane, PCM output.
 * Same results as the portable versions in lhdc_kernels.c. Everything runs from flash through the instruction cache.
 *
 * LX6 timing used here: one instruction per cycle; a load or a truncated float is usable 3-4 cycles later, a product after 2; a taken
 * branch costs about 4 cycles, so the most frequent case always falls through. */
#if defined(__XTENSA__)
    .text

/* void lhdc_fac_run(lhdc_fac_t *S, uint8_t *out, int n, int window)
 *
 * Decodes n ternary symbols. The adaptive model counts the symbols of a sliding window; the symbol that leaves the window is simply
 * out[-window], so there is no history buffer (the caller puts 3 = "nothing leaves" before the first symbol).
 *   F: the three frequencies, 8 bits each (at most 90 + 96 = 186).
 *   R: for each symbol 127 + (rescale threshold - frequency), 8 bits each: bit 7 clears exactly when the frequency reaches its threshold.
 * A symbol shrinks the range by at most 2^15/190, so one byte always renormalizes it.
 * a2 range  a5 code  a6 c1  a7 c2  a8 F  a9 R  a3 out  a10 oldest symbol  a11 2^24  a12 1  a13 0  a4 a14 a15 scratch */
    .align  4
    .literal_position
    .global lhdc_fac_run
    .type   lhdc_fac_run, @function
lhdc_fac_run:
    entry   a1, 64
    s32i    a2, a1, 0
    l32i    a6, a2, 36              /* c3 */
    l32i    a7, a2, 40              /* total */
    l32i    a8, a2, 44              /* scale */
    l32i    a9, a2, 8               /* pos */
    l32i    a11, a2, 12             /* end */
    l32i    a12, a2, 16             /* bits */
    s32i    a6, a1, 4
    s32i    a7, a1, 8
    s32i    a8, a1, 12
    s32i    a9, a1, 16
    s32i    a11, a1, 20
    s32i    a12, a1, 24
    sub     a10, a3, a5
    l32i    a5, a2, 4
    l32i    a6, a2, 28
    l32i    a7, a2, 32
    l32i    a8, a2, 20
    l32i    a9, a2, 24
    l32i    a2, a2, 0
    movi    a12, 1
    slli    a11, a12, 24
    movi    a13, 0
    loopnez a4, .Lfac_end
    srli    a14, a2, 15             /* r = range >> 15 */
    l8ui    a15, a10, 0             /* symbol leaving the window */
    mull    a4, a14, a6             /* r * c1 */
    addi    a10, a10, 1
    bgeu    a5, a4, .Lfac_not0
    mov     a2, a4                  /* symbol 0 */
    ssa8b   a15
    sll     a15, a12                /* 1 << 8*old */
    s8i     a13, a3, 0
    addi    a8, a8, 1
    addi    a9, a9, -1
    sub     a8, a8, a15
    add     a9, a9, a15
    bbci    a9, 7, .Lfac_rescale
.Lfac_join:
    bltu    a2, a11, .Lfac_byte
.Lfac_next:
    addi    a3, a3, 1
.Lfac_end:
    l32i    a4, a1, 0
    l32i    a10, a1, 4
    l32i    a11, a1, 8
    l32i    a12, a1, 12
    l32i    a13, a1, 16
    s32i    a2, a4, 0
    s32i    a5, a4, 4
    s32i    a13, a4, 8
    s32i    a8, a4, 20
    s32i    a9, a4, 24
    s32i    a6, a4, 28
    s32i    a7, a4, 32
    s32i    a10, a4, 36
    s32i    a11, a4, 40
    s32i    a12, a4, 44
    retw

.Lfac_not0:
    mull    a14, a14, a7            /* r * c2 */
    ssa8b   a15
    sll     a15, a12
    bgeu    a5, a14, .Lfac_2
    sub     a5, a5, a4              /* symbol 1 */
    sub     a2, a14, a4
    s8i     a12, a3, 0
    addmi   a8, a8, 256
    addmi   a9, a9, -256
    sub     a8, a8, a15
    add     a9, a9, a15
    bbci    a9, 15, .Lfac_rescale
    bgeu    a2, a11, .Lfac_next
    j       .Lfac_byte
.Lfac_2:
    srli    a4, a2, 15              /* symbol 2 */
    l32i    a2, a1, 4
    sub     a5, a5, a14
    mull    a2, a2, a4
    movi    a4, 2
    s8i     a4, a3, 0
    sub     a2, a2, a14
    slli    a4, a12, 16
    add     a8, a8, a4
    sub     a9, a9, a4
    sub     a8, a8, a15
    add     a9, a9, a15
    bbci    a9, 23, .Lfac_rescale
    j       .Lfac_join

.Lfac_rescale:                      /* new thresholds f + (f >> 5) and cumulative table */
    extui   a4, a8, 0, 8
    extui   a14, a8, 8, 8
    extui   a15, a8, 16, 8
    l32i    a6, a1, 8
    l32i    a7, a1, 12
    add     a14, a14, a4
    add     a15, a15, a14
    bne     a6, a15, .Lfac_total    /* only while the window fills up */
.Lfac_table:
    mull    a6, a4, a7
    mull    a7, a14, a7
    srli    a4, a8, 5
    movi    a14, 0x00070707
    movi    a15, 0x007F7F7F
    extui   a6, a6, 16, 16
    extui   a7, a7, 16, 16
    and     a4, a4, a14
    add     a9, a4, a15
    j       .Lfac_join
.Lfac_total:
    slli    a6, a12, 31
    quou    a7, a6, a15             /* 2^31 / total */
    s32i    a15, a1, 8
    s32i    a7, a1, 12
    mull    a6, a15, a7
    extui   a6, a6, 16, 16
    s32i    a6, a1, 4
    j       .Lfac_table

.Lfac_byte:                         /* renormalize: shift in one byte (0 past the end) */
    l32i    a4, a1, 16
    l32i    a14, a1, 20
    l32i    a15, a1, 24
    slli    a5, a5, 8
    slli    a2, a2, 8
    bgeu    a4, a14, .Lfac_past
    movi    a14, 3                  /* bytes are stored in big-endian words */
    xor     a14, a4, a14
    add     a14, a14, a15
    l8ui    a14, a14, 0
    addi    a4, a4, 1
    s32i    a4, a1, 16
    or      a5, a5, a14
    j       .Lfac_next
.Lfac_past:
    addi    a4, a4, 1
    s32i    a4, a1, 16
    j       .Lfac_next
    .size   lhdc_fac_run, .-lhdc_fac_run

/* void lhdc_mant_run(lhdc_mant_t *m, const int32_t *coeff, float *out, int top, const float *gain, const uint16_t *off)
 *
 * magnitude = coeff << s | s bits, sign bit if non-zero, s predicted from the previous magnitudes, then value * step * band gain.
 * out walks downwards. The funnel shift (src) reads the bit field and joins it to the high part in one step.
 * a3 coeff  a4 out  a6 bits  a7 word limit  a8 bit position  a9 predictor  a10 peak  a11 width table  a2 predictor weight */
    .align  4
    .global lhdc_mant_run
    .type   lhdc_mant_run, @function
lhdc_mant_run:
    entry   a1, 48
    s32i    a2, a1, 0
    s32i    a5, a1, 4               /* line above the current band */
    s32i    a6, a1, 8               /* gain */
    s32i    a7, a1, 12              /* off */
    lsi     f0, a2, 28              /* step */
    l32i    a6, a2, 0
    l32i    a7, a2, 4
    l32i    a8, a2, 8
    l32i    a9, a2, 12
    l32i    a10, a2, 16
    l32i    a11, a2, 20
    l32i    a2, a2, 24
    movi    a13, 0
    wfr     f4, a13
    lsi     f3, a4, 4               /* the loop stores the previous result first: start by storing back what is there */
.Lmant_band:
    l32i    a14, a1, 12
    l32i    a13, a1, 8
    l32i    a12, a1, 4
    l16ui   a15, a14, 0             /* first line of the band */
    lsi     f1, a13, 0
    addi    a14, a14, -2
    addi    a13, a13, -4
    sub     a5, a12, a15
    s32i    a14, a1, 12
    s32i    a13, a1, 8
    s32i    a15, a1, 4
    loopnez a5, .Lmant_end
    srli    a13, a8, 5
    minu    a13, a13, a7
    addx4   a13, a13, a6
    l32i    a12, a13, 0
    l32i    a13, a13, 4
    l32i    a14, a3, 0
    ssi     f3, a4, 4
    addi    a15, a9, 64
    srli    a15, a15, 7             /* s */
    ssl     a8
    src     a12, a12, a13           /* the 32 bits at the bit position */
    addi    a3, a3, 4
    ssl     a15
    src     a14, a14, a12           /* coeff << s | first s bits */
    sll     a12, a12                /* sign bit first */
    add     a8, a8, a15
    beqz    a14, .Lmant_zero
    abs     a13, a14
    nsau    a15, a13
    maxu    a10, a10, a13
    neg     a13, a14
    movgez  a13, a14, a12
    float.s f2, a13, 0
    addx4   a15, a15, a11
    l32i    a15, a15, 0             /* weighted bit width */
    mul.s   f2, f2, f0
    mull    a9, a9, a2
    addi    a8, a8, 1
    add     a9, a9, a15
    srli    a9, a9, 3
    mul.s   f3, f2, f1
.Lmant_last:
    addi    a4, a4, -4
.Lmant_end:
    l32i    a12, a1, 4
    bnez    a12, .Lmant_band
    l32i    a2, a1, 0
    s32i    a8, a2, 8
    s32i    a9, a2, 12
    s32i    a10, a2, 16
    ssi     f3, a4, 4
    retw
.Lmant_zero:
    mull    a9, a9, a2
    mov.s   f3, f4
    srli    a9, a9, 3
    j       .Lmant_last
    .size   lhdc_mant_run, .-lhdc_mant_run

/* int lhdc_out_s32(const float *left, const float *right, int32_t *out, int blocks, const float *scale, uint32_t *peak)
 *
 * Scales, truncates and interleaves two stereo samples per block, from the last sample to the first (so out may start at left).
 * Stops before the first block in which a sample saturates; returns the number of blocks left. */
    .align  4
    .global lhdc_out_s32
    .type   lhdc_out_s32, @function
lhdc_out_s32:
    entry   a1, 32
    lsi     f15, a6, 0
    s32i    a7, a1, 0
    l32i    a6, a7, 0
    movi    a7, -1
    srli    a7, a7, 1               /* 0x7fffffff: a saturated sample */
    addx8   a2, a5, a2
    addx8   a3, a5, a3
    slli    a8, a5, 4
    add     a4, a4, a8
    addi    a2, a2, -8
    addi    a3, a3, -8
    addi    a4, a4, -16
.Lout32:
    lsi     f0, a2, 0
    lsi     f1, a3, 0
    lsi     f2, a2, 4
    lsi     f3, a3, 4
    mul.s   f0, f0, f15
    mul.s   f1, f1, f15
    mul.s   f2, f2, f15
    mul.s   f3, f3, f15
    trunc.s a8, f0, 0
    trunc.s a9, f1, 0
    trunc.s a10, f2, 0
    trunc.s a11, f3, 0
    abs     a12, a8
    abs     a13, a9
    abs     a14, a10
    abs     a15, a11
    maxu    a12, a12, a13
    maxu    a14, a14, a15
    maxu    a12, a12, a14
    maxu    a6, a6, a12
    bgeu    a12, a7, .Lout32_done
    s32i    a8, a4, 0
    s32i    a9, a4, 4
    s32i    a10, a4, 8
    s32i    a11, a4, 12
    addi    a5, a5, -1
    addi    a2, a2, -8
    addi    a3, a3, -8
    addi    a4, a4, -16
    bnez    a5, .Lout32
.Lout32_done:
    l32i    a7, a1, 0
    s32i    a6, a7, 0
    mov     a2, a5
    retw
    .size   lhdc_out_s32, .-lhdc_out_s32

/* Same for 16-bit output: one word per stereo sample, stops before the first block with a magnitude of 32767 or more. */
    .align  4
    .global lhdc_out_s16
    .type   lhdc_out_s16, @function
lhdc_out_s16:
    entry   a1, 32
    lsi     f15, a6, 0
    s32i    a7, a1, 0
    l32i    a6, a7, 0
    movi    a7, -1
    srli    a7, a7, 17              /* 32767 */
    addx8   a2, a5, a2
    addx8   a3, a5, a3
    addx8   a4, a5, a4
    addi    a2, a2, -8
    addi    a3, a3, -8
    addi    a4, a4, -8
.Lout16:
    lsi     f0, a2, 0
    lsi     f1, a3, 0
    lsi     f2, a2, 4
    lsi     f3, a3, 4
    mul.s   f0, f0, f15
    mul.s   f1, f1, f15
    mul.s   f2, f2, f15
    mul.s   f3, f3, f15
    trunc.s a8, f0, 0
    trunc.s a9, f1, 0
    trunc.s a10, f2, 0
    trunc.s a11, f3, 0
    abs     a12, a8
    abs     a13, a9
    abs     a14, a10
    abs     a15, a11
    maxu    a12, a12, a13
    maxu    a14, a14, a15
    maxu    a12, a12, a14
    maxu    a6, a6, a12
    bgeu    a12, a7, .Lout16_done
    slli    a9, a9, 16
    slli    a11, a11, 16
    extui   a8, a8, 0, 16
    extui   a10, a10, 0, 16
    or      a8, a8, a9
    or      a10, a10, a11
    s32i    a8, a4, 0
    s32i    a10, a4, 4
    addi    a5, a5, -1
    addi    a2, a2, -8
    addi    a3, a3, -8
    addi    a4, a4, -8
    bnez    a5, .Lout16
.Lout16_done:
    l32i    a7, a1, 0
    s32i    a6, a7, 0
    mov     a2, a5
    retw
    .size   lhdc_out_s16, .-lhdc_out_s16
#endif
