# LHDC V5 Decoder

A from-scratch software decoder for the **LHDC V5** Bluetooth audio codec, written in
portable C and tuned to run in real time on the **ESP32 (Xtensa LX6)** as part of a
Bluedroid **A2DP sink**. It takes the raw LHDC V5 frame stream delivered over A2DP and
reconstructs interleaved stereo PCM.

> **Note on LHDC:** LHDC is a proprietary high-resolution Bluetooth codec developed by
> Savitech. This repository is an **independent decoder implementation** for
> interoperability/research. It contains no Savitech/Qualcomm binaries. You are
> responsible for ensuring you have the rights to use LHDC in your jurisdiction and
> product. The round-trip test tool additionally requires the proprietary `liblhdcv5.so`
> encoder, which is **not** included here (see [Testing](#testing)).

## Table of contents

1. [Features](#features)
2. [Hardware requirements](#hardware-requirements)
3. [Repository layout](#repository-layout)
4. [Add to your ESP-IDF project](#add-to-your-esp-idf-project)
5. [Quick start](#quick-start)
6. [Decoder API reference](#decoder-api-reference)
7. [Data types](#data-types)
8. [Memory model](#memory-model)
9. [How the decode pipeline works](#how-the-decode-pipeline-works)
10. [Integrating into an ESP-IDF A2DP sink](#integrating-into-an-esp-idf-a2dp-sink)
11. [192 kHz](#192-khz)
12. [Testing](#testing)
13. [Verification results](#verification-results)
14. [Performance](#performance)
15. [Diagnostics](#diagnostics)
16. [Troubleshooting](#troubleshooting)
17. [Limitations](#limitations)
18. [License](#license)

---

## Features

- **Sample rates:** 44.1 kHz, 48 kHz, 96 kHz, 192 kHz
- **Bit depths:** 16-bit and 24-bit (24-bit is emitted in a 32-bit-aligned container)
- **Target bitrates:** 64 to 1000 kbps, and Auto Bit Rate
- **Channels:** stereo (direct L/R) and mono
- **Frame duration:** 5 ms
- **192 kHz / 24-bit / 1000 kbps takes 25 % of one ESP32 core**, without PSRAM and without a
  second core
- 8 to 27 KB of RAM while a stream is open, nothing afterwards; no code or tables in IRAM
- Fully float pipeline: FAC range decoder -> Rice -> mantissa bit-plane -> SNS synthesis ->
  inverse quantization -> fast LD-IMDCT -> windowed overlap-add
- The inner loops exist twice with the same results: portable C, and assembly scheduled for the
  Xtensa LX6 of the original ESP32
- Self-contained: the decoder math has no ESP-IDF dependency and builds on a host PC too

### Real-time support matrix

| Sample rate | 16-bit | 24-bit | Real-time on ESP32 | MDCT size |
|-------------|:------:|:------:|--------------------|:---------:|
| 44.1 kHz    | yes    | yes    | yes, single core    | 480 |
| 48 kHz      | yes    | yes    | yes, single core    | 480 |
| 96 kHz      | yes    | yes    | yes, single core    | 960 |
| 192 kHz     | yes    | yes    | yes, single core    | 1920 |

---

## Hardware requirements

- **ESP32** (classic, dual-core LX6), **ESP-IDF 5.x**.
- 240 MHz. No PSRAM needed at any sample rate.
- The decoder math is portable C; it also compiles on a host (Linux/Android/Windows) for testing.

---

## Repository layout

```
CMakeLists.txt       ESP-IDF component manifest — makes this repo a drop-in component
idf_component.yml    Component-manager metadata (version, description)

decoder/             Core decoder (no ESP-IDF dependency in the math)
  lhdc_dec.c/.h         Public API, frame and channel decode, setup
  lhdc_dec_internal.h   Decoder struct, allocator
  lhdc_kernels.c/.h     The inner loops in portable C
  lhdc_loops_lx6.S      Range decoder, bit plane, output loops for the ESP32 (Xtensa LX6)
  lhdc_fft_lx6.S        Transform for the ESP32
  lhdc_tables.c/.h, lhdc_fft_tables.inc   Band configs, window ramps, transform tables

a2dp_integration/    Bluedroid A2DP-sink glue (ESP-IDF)
  a2dp_vendor_lhdcv5.c/.h            Codec capability / negotiation
  a2dp_vendor_lhdcv5_decoder.c/.h    Frame reassembly + workspace mgmt + decode call
  a2dp_vendor_lhdcv5_constants.h     Vendor/codec IDs, sampling-freq bits

test/                Host verification tools (build on PC/Android, not ESP32)
  lhdc_roundtrip.c   Encode with real encoder -> decode with this decoder -> compare PCM
  fac_roundtrip.c    Standalone FAC range-coder round-trip
  test_roundtrip.py, roundtrip_pr.py  PCM analysis (THD, sideband, correlation)

docs/                Technical notes on specific fixes (windowing, channel selector, etc.)
```

The minimum you need to decode is everything in `decoder/`. `a2dp_integration/` is only
needed when wiring the decoder into a Bluedroid A2DP sink.

---

## The bundled ESP-IDF fork (`esp-idf-v6.1-codecs/`)

If you would rather have a tree that already works than integrate the decoder
yourself, `esp-idf-v6.1-codecs/` is a **complete, self-contained snapshot of
ESP-IDF v6.1** with this decoder (and an AAC-LC decoder) already wired into
Bluedroid's A2DP sink path, plus the worked sink application under
`examples/bluetooth/bluedroid/classic_bt/`.

Every submodule Espressif normally pulls in (BT controller blobs, PHY, WiFi,
mbedTLS, NimBLE, …) is vendored as ordinary files, so there is **no submodule
step** — a plain clone builds:

```
cd esp-idf-v6.1-codecs
. ./export.sh          # export.ps1 on Windows
idf.py set-target esp32
idf.py build
```

See `esp-idf-v6.1-codecs/README-FORK.md` for exactly what differs from stock
v6.1. Note this makes the repository large (~110 MB fetched); if you only want
the decoder, `decoder/` is self-contained and you can ignore that folder
entirely, or use a partial clone:

```
git clone --filter=blob:none --sparse https://github.com/WillyBilly06/LHDC-V5-Decoder.git
cd LHDC-V5-Decoder && git sparse-checkout set decoder a2dp_integration docs test
```

---

## Add to your ESP-IDF project

This repo **is** a self-contained ESP-IDF component. Drop it into your project's
`components/` directory — copy it, or add it as a git submodule:

```sh
cd your_project
git submodule add https://github.com/WillyBilly06/LHDC-V5-Decoder.git \
    components/lhdcv5_decoder
```

Then list it in the `REQUIRES` of whichever component calls the decoder — e.g. in
`main/CMakeLists.txt`:

```cmake
idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES lhdcv5_decoder)
```

That's it — `#include "lhdc_dec.h"` and the decoder API is available (see
[Quick start](#quick-start)). The component compiles only the portable decoder in
`decoder/`, pulls in just `heap` / `esp_rom` / `esp_hw_support`, and builds for the
classic dual-core ESP32 (and any variant with enough internal RAM). The
`a2dp_integration/` and `test/` folders are shipped for reference but are **not**
part of the component build.

> **Decoding audio from a phone (A2DP sink)** is a further step: it requires
> patching Bluedroid's vendor-codec path with the files in `a2dp_integration/`.
> See [Integrating into an ESP-IDF A2DP sink](#integrating-into-an-esp-idf-a2dp-sink).

---

## Quick start

Decoding a raw LHDC V5 frame stream with the bare decoder API:

```c
#include "lhdc_dec.h"
#include <stdlib.h>

/* 1. Allocate the decoder struct. It must be zeroed before the first init. */
size_t ws_size = lhdc_dec_get_workspace_size(48000 /* Hz */, 5 /* ms */);
void  *ws      = calloc(1, ws_size);

/* 2. Configure and initialize. config may be NULL to auto-detect from the bitstream. */
lhdc_dec_config_t cfg = {
    .sample_rate     = LHDC_DEC_SR_48000,
    .bit_depth       = LHDC_DEC_BITDEPTH_24,
    .frame_duration  = LHDC_DEC_FRAME_5MS,
    .channels        = 2,
    .max_frame_bytes = 1024,
    .lossless_enable = 0,
};
lhdc_decoder_t *dec = lhdc_dec_init(ws, &cfg);

/* 3. Decode. out_pcm holds samples_per_channel * channels samples.
 *    samples_per_channel = mdct_size/2: 240 @48k, 480 @96k, 960 @192k.
 *    24-bit output is written as 32-bit little-endian containers. */
int32_t pcm[960 * 2];                 /* big enough for the 192k case */
size_t   consumed  = 0;
uint32_t generated = 0;
lhdc_dec_ret_t r = lhdc_dec_decode_frame(dec, frame, frame_len,
                                         pcm, 960, &consumed, &generated, NULL);
if (r == LHDC_DEC_OK) {
    /* `generated` samples per channel are now interleaved in `pcm`. */
}

/* 4. Free the decoder's buffers, then the struct. */
lhdc_dec_deinit(dec);
free(ws);
```

A real A2DP payload usually contains several frames back-to-back; call
`lhdc_dec_decode_frame` in a loop, advancing your input pointer by `consumed` each time
until the payload is exhausted.

---

## Decoder API reference

All functions are declared in `decoder/lhdc_dec.h` and are C-linkage.

### `size_t lhdc_dec_get_workspace_size(uint32_t sample_rate, uint8_t frame_duration)`
Returns the size of the decoder struct the caller must allocate (a little over 100 bytes, the same for
every format). The rate-sized work buffers are allocated by `lhdc_dec_init`.

### `lhdc_decoder_t *lhdc_dec_init(void *workspace, const lhdc_dec_config_t *config)`
Initializes a decoder instance in the caller-provided `workspace` and allocates its work buffers
(see [Memory model](#memory-model)). The workspace must be zeroed before the first call; calling
it again for another format frees the old buffers first. With `config == NULL` the format is
48 kHz / 24-bit stereo. Returns `NULL` when memory runs out.

### `void lhdc_dec_deinit(lhdc_decoder_t *dec)`
Frees the work buffers. The workspace itself belongs to the caller.

### `void *lhdc_dec_output(lhdc_decoder_t *dec)`
The decoder's own output area. Pass it to `lhdc_dec_decode_frame` as `out_pcm` and the frame is
built in place, without another PCM buffer (7.7 KB at 192 kHz). It stays valid until the next
decode, flush or deinit call.

### `lhdc_dec_ret_t lhdc_dec_decode_frame(...)`
```c
lhdc_dec_ret_t lhdc_dec_decode_frame(
    lhdc_decoder_t *dec,
    const uint8_t  *in_data,    /* encoded input */
    size_t          in_bytes,   /* bytes available at in_data */
    void           *out_pcm,    /* interleaved PCM out, native endian */
    uint32_t        out_samples,/* capacity of out_pcm in samples-per-channel */
    size_t         *consumed,   /* [out] input bytes consumed by this frame */
    uint32_t       *generated,  /* [out] samples-per-channel written */
    lhdc_dec_frame_info_t *info /* [out] optional per-frame info, may be NULL */);
```
Decodes exactly one frame. Returns `LHDC_DEC_OK` on success. On error it returns one of the
[return codes](#return-codes) and leaves `out_pcm` untouched.

### `void lhdc_dec_flush(lhdc_decoder_t *dec)`
Clears the overlap-add history (use on a seek/discontinuity so the next frame doesn't smear
the previous content).

### `void lhdc_dec_reset(lhdc_decoder_t *dec)`
Resets the decoder to its just-initialized state.

### `lhdc_dec_ret_t lhdc_dec_get_config(lhdc_decoder_t *dec, lhdc_dec_config_t *config)`
Fills `config` with the active configuration (useful after auto-detect).

### `const char *lhdc_dec_strerror(lhdc_dec_ret_t ret)`
Returns a human-readable string for a return code.

---

## Data types

### Configuration — `lhdc_dec_config_t`
```c
typedef struct {
    lhdc_dec_sample_rate_t    sample_rate;     /* 44100/48000/96000/192000 */
    lhdc_dec_bitdepth_t       bit_depth;       /* 16 or 24 (32 = container width) */
    lhdc_dec_frame_duration_t frame_duration;  /* 5 ms */
    uint8_t                   channels;        /* 1 or 2 */
    uint32_t                  max_frame_bytes; /* largest encoded frame you'll feed */
    uint8_t                   lossless_enable; /* reserved; 0 */
} lhdc_dec_config_t;
```

### Frame info — `lhdc_dec_frame_info_t`
Populated by `lhdc_dec_decode_frame` when `info != NULL`: `frame_index`,
`encoded_frame_bytes`, `samples_per_channel`, `channels`, `sample_rate`, `bit_depth`,
`frame_duration_ms`, `version`, `ext_func_flags`, `target_bitrate`.

### Return codes
| Code | Value | Meaning |
|------|:-----:|---------|
| `LHDC_DEC_OK` | 0 | success |
| `LHDC_DEC_ERROR` | -1 | generic failure |
| `LHDC_DEC_INVALID_PARAM` | -2 | bad argument |
| `LHDC_DEC_INVALID_HANDLE` | -3 | bad/`NULL` handle |
| `LHDC_DEC_NOT_INITIALIZED` | -4 | decode before init |
| `LHDC_DEC_BUF_NOT_ENOUGH` | -5 | `out_pcm` too small |
| `LHDC_DEC_BITSTREAM_ERROR` | -6 | malformed frame |
| `LHDC_DEC_UNSUPPORTED_VERSION` | -7 | unknown stream version |
| `LHDC_DEC_UNSUPPORTED_SR` | -8 | unsupported sample rate |
| `LHDC_DEC_UNSUPPORTED_FORMAT` | -9 | unsupported format |
| `LHDC_DEC_NEED_MORE_DATA` | -10 | partial frame |

---

## Memory model

- `lhdc_dec_init` allocates six buffers with `heap_caps_malloc` (internal RAM; `malloc` on a
  PC), the largest 7.7 KB, so a fragmented heap is no problem. `lhdc_dec_deinit` frees them all.
  There are no static buffers and no allocations while decoding.

  | Rate | MDCT | RAM while a stream is open |
  |------|:----:|:--------------------------:|
  | 44.1 / 48 kHz | 480 | 7.7 KB |
  | 96 kHz | 960 | 14.2 KB |
  | 192 kHz | 1920 | 27.2 KB |

- Each stage reads one work area and writes another one, so the symbols, the spectrum, both FFT
  stages, the time signals and the output share three areas (the comment at the top of
  `lhdc_dec.c` shows how).
- The transform tables are copied to RAM while a stream is open: from flash they would compete
  with the code for the 32 KB cache of the core. All other tables and the code stay in flash.

---

## How the decode pipeline works

A 5 ms LHDC V5 frame carries two independently-coded channels. Each channel is decoded as:

1. **Header descramble** — each channel's 8-byte header is descrambled independently.
2. **SNS side info** — a 4-bit mode + per-band direction bits reconstruct per-band scale
   factors (adsq DPCM).
3. **Spectral data** — two ternary streams (an LSB/marker plane and the Rice quotient codes)
   are **FAC range coded** with sliding-window adaptive models, sharing one byte stream.
4. **Mantissa + sign plane** — a causal bit-plane reconstructs full coefficient magnitudes
   from the Rice quotients (the shift is predicted per coefficient), plus a sign bit per
   non-zero coefficient.
5. **Inverse quantization** — `coeff * 2^gain_exponent` using the frame's global gain step.
6. **SNS synthesis** — undo the per-band spectral shaping.
7. **LD-IMDCT** — fast inverse MDCT (size = 2 x samples-per-channel: 480/960/1920),
   implemented as a length-N/4 complex FFT with pre/post twiddle and a symmetric unfold.
8. **Windowed overlap-add** — low-overlap synthesis window with 50% TDAC overlap.

The two channels are then interleaved to stereo PCM.

### IMDCT internals
The inverse MDCT uses an N/4-point complex FFT with rotations before and after it, factored into
a radix-2 part (8/16/32 points for N = 480/960/1920) and a 15-point part (3 x 5). The synthesis
window has low overlap: 60 % of its coefficients are exactly 0 or 1, so only the two slopes are
multiplied, and only the part of the last frame that is not zero is kept.

---

## Integrating into an ESP-IDF A2DP sink

The `a2dp_integration/` layer plugs the decoder into Bluedroid's vendor-codec sink path.

1. **Place the sources.** Add `decoder/` and `a2dp_integration/` to the Bluedroid tree
   (`components/bt/host/bluedroid/...`) or as an IDF component, and add them to the build.
2. **Register the codec.** Use the vendor ID / codec ID and the sampling-frequency bit
   definitions in `a2dp_vendor_lhdcv5_constants.h`. Advertise the rates you support in the
   sink capability table (`a2dp_vendor_lhdcv5.c`).
3. **Wire the decoder callbacks** (`a2dp_vendor_lhdcv5_decoder.h`):
   ```c
   bool    a2dp_lhdcv5_decoder_init(decoded_data_callback_t cb);   /* cb receives PCM */
   void    a2dp_lhdcv5_decoder_configure(const uint8_t *codec_info);/* on SET_CONFIG */
   ssize_t a2dp_lhdcv5_decoder_decode_packet_header(BT_HDR *p);     /* strip RTP/frag hdr */
   bool    a2dp_lhdcv5_decoder_decode_packet(BT_HDR *p, uint8_t *out, size_t out_len);
   void    a2dp_lhdcv5_decoder_cleanup(void);
   ```
   `configure` parses the negotiated CIE, sizes/allocates the workspace, and calls
   `lhdc_dec_init`. `decode_packet` reassembles fragments and calls
   `lhdc_dec_decode_frame`, delivering PCM through your `decoded_data_callback_t`.
4. **Output container.** 24-bit is delivered as interleaved 32-bit little-endian samples;
   feed your I2S path accordingly.

The decode runs on Bluedroid's A2DP sink task. Pin that task and your audio render task to
**different cores** so decode doesn't starve the I2S writer.

### Sink-side requirements that are NOT the decoder's job

Everything below was found while getting 192 kHz/24-bit to play cleanly on a classic
ESP32. None of it is a decoder bug -- the decoder held `over=0` frames per 1000 against
a 5 ms budget throughout -- but each one produced audible stutter that looks exactly
like a slow decoder, so they are worth knowing before you blame this library.

**1. Never drop on a full output ring.** If your PCM ring uses a zero timeout, a burst
of arrivals destroys audio you will need 200 ms later, and you then underflow by
approximately the amount discarded. Measured over 13.5 s at 192 kHz: 20,582,400 B
accepted + 245,760 B dropped = **100.04% of realtime offered** -- the source was
essentially exact, delivery was merely bursty. Let the ring write *wait* (20 ms is
ample; a 192 kHz render drains ~1.5 MB/s) so the burst backs up into the A2DP receive
queue in **encoded** form, ~250 B per 5 ms frame instead of 7680 B of PCM -- about 30x
cheaper per unit of buffered time.

**2. Size the ring from measured free memory, not a constant.** On the classic ESP32
the ring, this decoder's work buffers, the A2DP task stack and every BT media packet
come from one small byte-addressable pool. Allocate the ring *after* `decoder_configure`
and take `free(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT) - reserve`; 192 kHz then
automatically gets a smaller ring than 48 kHz with no rate table. Watch out for other
codecs leaking into that pool -- a missing `aac_decoder_deinit()` elsewhere in our tree
held ~27 KB for the whole session and silently halved the LHDC ring.

**3. Track the source's clock, or accept a periodic gap.** The phone and your board run
off different crystals. Measured here: **~127 ppm**, which drained a 44 KB ring in about
3-4 minutes, every time, forever -- a brief stutter then clean again. No buffer size
fixes this; it only sets the interval. Use `i2s_channel_tune_rate()` (its stated purpose
is "fine-tuning the mclk to match the speed of producer and consumer") driven by the
ring fill level, following the control structure in ESP-IDF's `i2s_usb` example: act
only on a sustained trend, step ~10 ppm, and disable the channel around the change.

**4. Logging is not free.** `ESP_LOGx` blocks the calling task until the bytes leave the
UART. At 115200 one ~120-character line is ~10 ms -- **two entire 5 ms frame budgets**.
A periodic three-line status print was ~31 ms and audibly stuttered playback on its own.
Raise the console baud (note `CONFIG_ESP_CONSOLE_UART_BAUDRATE` is only settable with
`ESP_CONSOLE_UART_CUSTOM=y`; with the default channel kconfig silently forces 115200
back -- verify in `build/config/sdkconfig.h`, not `sdkconfig`), and rate-limit anything
in the decode path.

---

## 192 kHz

192 kHz / 24-bit plays on a plain ESP32 without PSRAM, on one core. The first versions of this
decoder needed 84 % of a core at 1000 kbps and more RAM than a WROOM module had left next to
Bluedroid; earlier advice about PSRAM and splitting the channels over both cores no longer
applies. What matters now is the sink around the decoder: see
[Sink-side requirements](#sink-side-requirements-that-are-not-the-decoders-job).

---

## Testing

`test/lhdc_roundtrip.c` is the primary correctness harness. It encodes a known signal with
the **real** LHDC encoder, decodes it with this decoder, and writes both PCM streams for
comparison. Because LHDC is lossy, the test validates spectral fidelity (correct frequency,
low THD, no frame-rate sidebands), not bit-exact PCM.

It requires the proprietary `liblhdcv5.so` encoder at runtime (provide your own; not
included). Build it with the Android NDK against the decoder sources:

```sh
aarch64-linux-android21-clang test/lhdc_roundtrip.c \
    decoder/lhdc_dec.c decoder/lhdc_kernels.c decoder/lhdc_tables.c \
    -Idecoder -ldl -lm -o lhdc_roundtrip
```

Run on a device that has `liblhdcv5.so`:
```sh
# generate a test tone as raw interleaved PCM, then:
LHDC_SR=96000 LHDC_BPS=24 LHDC_CH=2 LHDC_BR=900 \
    ./lhdc_roundtrip ./liblhdcv5.so in.pcm out.pcm
```
Environment knobs: `LHDC_SR` (sample rate), `LHDC_BPS` (16/24), `LHDC_CH` (1/2),
`LHDC_BR` (target kbps).

Analyze the result with the Python scripts (NumPy):
```sh
python test/test_roundtrip.py in.pcm out.pcm     # THD+N, RMS/peak error, correlation
python test/roundtrip_pr.py  in.pcm out.pcm      # sideband energy around fixed tones
```

`test/fac_roundtrip.c` is a smaller harness that round-trips just the FAC range coder.

---

## Verification results

Validated by phone-encoder round-trip (real `liblhdcv5.so`) and on-device playback:

- **Bit-exact decode** confirmed on the host round-trip across all configurations,
  including 96 kHz and 192 kHz (decoded spectrum matches the encoder input within lossy
  tolerance, no added leakage).
- **Scale-factor (SNS) and gain reconstruction are now bit-exact against the reference.**
  This corrected an earlier low-frequency error that showed up as elevated THD / "watery"
  distortion on sub-~50 Hz tones and slow bass sweeps at 96/192 kHz, plus a level-scaling
  bug that clipped 192 kHz. Every sample rate and bit depth now reconstructs down to the
  codec's clean quantization floor.
- **THD+N (tone in -> tone out):** -80 to -102 dB with 24-bit streams of a phone at about 400 kbps
  (60 Hz to 17 kHz at -3 dBFS; 48, 96 and 192 kHz). Earlier versions stayed at -64 dB because their
  synthesis window was an approximation. It is now the window of the encoder,
  `sin(pi/2 * sin^2(pi/2 * (i + 0.5) / slope))` with slopes of 96, 192 and 384 samples, so only the
  quantization of the encoder is left.
- **On-device (ESP32):** all sample rates play in real time at all bitrates.
- **Apart from that window, the current version gives the same PCM as the one before it**, bit for bit: compared on the
  ESP32 with 192 streams of all sample rates, bit depths and bitrates from 64 to 1000 kbps
  (music-like mix, dense stress signals, very short frames; stereo and mono).

| Sample rate | Bit depth | 256k | 400k | 500k | 900k | Auto | Result |
|-------------|:---------:|:----:|:----:|:----:|:----:|:----:|--------|
| 44.1 kHz | 16/24 | ok | ok | ok | ok | ok | clean, real-time |
| 48 kHz   | 16/24 | ok | ok | ok | ok | ok | clean, real-time |
| 96 kHz   | 24    | ok | ok | ok | ok | ok | clean, real-time |
| 192 kHz  | 24    | ok | ok | ok | ok | ok | clean, real-time |

---

## Performance

Original ESP32 at 240 MHz, one core, everything running from flash (80 MHz DIO; set
`CONFIG_ESPTOOLPY_FLASHFREQ_80M=y`, cache misses take twice as long at 40 MHz), 24-bit music-like signal.
Share of one core, previous version → now:

| Stream | Core load | Worst frame of 5 ms |
|---|---|---|
| 192 kHz / 1000 kbps | 84 % → **25 %** | 5.2 → 1.9 ms |
| 192 kHz / 900 kbps | 81 % → 24 % | 4.2 → 1.6 ms |
| 192 kHz / 400 kbps | 59 % → 18 % | 3.5 → 1.2 ms |
| 96 kHz / 1000 kbps | 49 % → 14 % | 2.9 → 1.0 ms |
| 48 kHz / 1000 kbps | 32 % → 9 % | 1.9 → 0.6 ms |

The decoder takes 35 KB of flash (55 KB before) and no IRAM (its hot functions were in IRAM
before).

What makes it fast:

- **Range decoder:** the adaptive model lives in registers. The three frequencies and their
  rescale limits are packed into two words, and the symbol that leaves the window is read back
  from the output instead of a history buffer.
- **Mantissa plane, inverse quantization and band gain** are one pass over the coefficients, and
  zeros above the last coded coefficient are never touched.
- **Transform:** the FFT stages, rotations and the overlap work in place and read their tables in
  sequence.
- **Loops scheduled for the LX6 pipeline:** a load is usable three cycles later, a product two,
  a taken branch costs three to four cycles, multiply-add takes one instruction. The most
  frequent case always falls through.
- **Flash cache:** a miss costs about 490 cycles. The loops are small and next to each other,
  and constants come from tables, not from literals in the code area.

On other processors the C versions in `lhdc_kernels.c` are used. They do the same operations, but
a compiler may merge a multiplication and an addition into one instruction with one rounding, so
the last bit of a float can differ between platforms (about -140 dB, below 24-bit resolution).

---

## Diagnostics

- `lhdc_dec_latency_stats()` returns frame count, average and worst decode time, frames over
  budget and the size of the worst frame since the last reset. The decoder only counts; call it
  from a low-priority task.
- `g_lhdc_trace`, `lhdc_dec_free_window()` and `lhdc_dec_free_slot_scratch()` are kept for source
  compatibility and do nothing. The bring-up switches of `lhdc_diag_config.h` are gone.

---

## Troubleshooting

- **`decode_packet null guard (dec=0x0)` / no audio:** the decoder could not allocate its
  buffers. It needs up to 27 KB of internal RAM in blocks of at most 7.7 KB.
- **Slowed-down / "slow-motion" audio at high bitrate:** CPU starvation. Check that the clock is
  240 MHz and that no task of higher priority occupies the decoder's core.
- **Clicks/pops on codec switch:** flush the decoder (`lhdc_dec_flush`) and ramp the output
  on a reconfigure so the IMDCT overlap history doesn't smear across the discontinuity.

---

## Limitations

- Frame duration is 5 ms (LHDC V5's stream duration); 7.5/10 ms enums exist but the live
  path is the 5 ms framing.
- `lossless_enable` is reserved.

---

## License

This decoder implementation is released under the **Apache License 2.0**. Note that this
does **not** grant any rights to the LHDC codec itself, which is the property of Savitech;
obtaining LHDC licensing for your use case is your responsibility.
