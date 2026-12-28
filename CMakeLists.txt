# ESP-IDF component: LHDC V5 software decoder.
#
# Drop this repo into your project's `components/` directory (copy or
# `git submodule add`), and the decoder API in `decoder/lhdc_dec.h` becomes
# available to any component that lists `lhdcv5_decoder` in its REQUIRES.
#
# Only the portable decoder in `decoder/` is compiled here. The files under
# `a2dp_integration/` are reference glue for a Bluedroid A2DP sink (they patch
# the BT stack, so they are NOT built as part of this component - see README),
# and `test/` is host-only tooling.
#
# All code and constant tables stay in flash. The .S files hold the inner loops
# for the Xtensa core of the ESP32; on other processors they are empty and the
# C versions in lhdc_kernels.c are used.
idf_component_register(
    SRCS
        "decoder/lhdc_dec.c"
        "decoder/lhdc_kernels.c"
        "decoder/lhdc_tables.c"
        "decoder/lhdc_loops_lx6.S"
        "decoder/lhdc_fft_lx6.S"
    INCLUDE_DIRS
        "decoder"
    PRIV_REQUIRES
        esp_hw_support # esp_cpu.h, cycle counter for lhdc_dec_latency_stats()
        esp_rom        # esp_rom_sys.h, processor clock
        heap           # esp_heap_caps.h, buffers in internal memory
)

# The same optimization level in every project. -fwrapv: the entropy decoder
# relies on wrapping integer arithmetic for damaged input.
target_compile_options(${COMPONENT_LIB} PRIVATE $<$<COMPILE_LANGUAGE:C>:-std=gnu11 -fwrapv -O2>)
