<div align="center">

# LHDC V5 Decoder

**A from-scratch LHDC V5 decoder in C, fast enough for 192 kHz / 24-bit / 1000 kbps on a quarter of one ESP32 core.**

![Platform: ESP32](https://img.shields.io/badge/platform-ESP32-red.svg)
![Portable C](https://img.shields.io/badge/C-portable-blue.svg)
![LHDC V5](https://img.shields.io/badge/LHDC%20V5-up%20to%20192%20kHz%20%2F%2024--bit-8A2BE2.svg)
![RAM](https://img.shields.io/badge/RAM-8%20to%2027%20KB-2ea44f.svg)

[Performance](#performance) · [Quick start](#quick-start) · [API](#api) · [Bluetooth speaker](#from-a-phone-to-a-dac) ·
[Sound quality](#sound-quality) · [How it works](docs/how-it-works.md)

</div>

---

## Highlights

| | |
|---|---|
| **All of LHDC V5** | 44.1 / 48 / 96 / 192 kHz, 16 and 24-bit, 64 to 1000 kbps and automatic bitrate, stereo and mono |
| **One core is plenty** | 192 kHz / 1000 kbps takes 25 % of one 240 MHz core; no second core and no PSRAM needed |
| **Little memory** | 8 to 27 KB while a stream is open, nothing afterwards, and nothing in IRAM |
| **The encoder's own window** | distortion of -80 to -102 dB with the encoder of a phone |
| **Two versions of every loop** | portable C, and assembly scheduled for the Xtensa LX6, with the same output |
| **Drop-in component** | one folder for ESP-IDF; the decoder itself also builds on a PC |

> LHDC is a proprietary codec of Savitech. This is an independent implementation for interoperability and research. It
> contains no code or binaries of Savitech. You are responsible for the rights to use LHDC in your product.

## Performance

Original ESP32 at 240 MHz, one core, everything running from flash, 24-bit music-like signal:

| Stream | Before | Now | Slowest 5 ms frame |
|---|---|---|---|
| 192 kHz / 1000 kbps | 84 % of a core | **25 %** | 5.2 → 1.9 ms |
| 192 kHz / 900 kbps | 81 % | **24 %** | 4.2 → 1.6 ms |
| 192 kHz / 400 kbps | 59 % | **18 %** | 3.5 → 1.2 ms |
| 96 kHz / 1000 kbps | 49 % | **14 %** | 2.9 → 1.0 ms |
| 48 kHz / 1000 kbps | 32 % | **9 %** | 1.9 → 0.6 ms |

| Sample rate | RAM while a stream is open | Largest block |
|---|---|---|
| 44.1 / 48 kHz | 7.5 KB | 2.0 KB |
| 96 kHz | 13.9 KB | 3.8 KB |
| 192 kHz | 26.7 KB | 7.5 KB |

The decoder takes 35 KB of flash. Run the flash at 80 MHz (`CONFIG_ESPTOOLPY_FLASHFREQ_80M=y`), and in QIO mode if the module
allows it: when Bluetooth runs on the same core, both share the cache, and a miss then costs less.

## Quick start

Copy or clone this repository into the `components` folder of your ESP-IDF project:

```sh
git submodule add https://github.com/WillyBilly06/LHDC-V5-Decoder.git components/lhdcv5_decoder
```

Add `lhdcv5_decoder` to the `REQUIRES` of your component, then:

```c
#include <stdlib.h>
#include "lhdc_dec.h"

lhdc_dec_config_t config = {
    .sample_rate = LHDC_DEC_SR_192000,
    .bit_depth = LHDC_DEC_BITDEPTH_24,
    .frame_duration = LHDC_DEC_FRAME_5MS,
    .channels = 2,
    .max_frame_bytes = 1024,
};
void *memory = calloc(1, lhdc_dec_get_workspace_size(192000, 5)); /* zeroed before the first init */
lhdc_decoder_t *decoder = lhdc_dec_init(memory, &config);         /* NULL = out of memory */

/* A Bluetooth packet holds several frames: decode until it is used up. */
while (size) {
    size_t used = 0;
    uint32_t samples = 0;                                         /* per channel */
    int32_t *pcm = lhdc_dec_output(decoder);                      /* the decoder's own buffer, no copy */
    if (lhdc_dec_decode_frame(decoder, data, size, pcm, 960, &used, &samples, NULL) != LHDC_DEC_OK) break;
    play(pcm, samples);                                           /* interleaved, 24 bits in the top of 32 */
    data += used;
    size -= used;
}

lhdc_dec_deinit(decoder);                                         /* frees all buffers */
free(memory);
```

## API

Everything is in [`decoder/lhdc_dec.h`](decoder/lhdc_dec.h).

| Function | What it does |
|---|---|
| `lhdc_dec_get_workspace_size` | size of the decoder struct you allocate (a little over 100 bytes) |
| `lhdc_dec_init` | sets the format and allocates the work buffers; call it again to change the format |
| `lhdc_dec_decode_frame` | decodes one 5 ms frame: 240 samples per channel at 44.1 and 48 kHz, 480 at 96 kHz, 960 at 192 kHz |
| `lhdc_dec_output` | the decoder's own output buffer; pass it as `out_pcm` and nothing is copied |
| `lhdc_dec_flush`, `lhdc_dec_reset` | forget the last frame, for example after a pause or a gap |
| `lhdc_dec_get_config`, `lhdc_dec_strerror` | format in use, text of an error |
| `lhdc_dec_latency_stats` | number of frames, average and longest decoding time |
| `lhdc_dec_deinit` | frees the work buffers |

16-bit streams give `int16_t`, 24-bit streams `int32_t` samples. A frame with an error returns a negative code. A
damaged packet cannot make the decoder read or write outside its buffers.

## From a phone to a DAC

| You want | Take |
|---|---|
| a finished speaker | [esp32-hifi-a2dp-sink](https://github.com/WillyBilly06/esp32-hifi-a2dp-sink): firmware with its own Bluetooth stack, this decoder, LDAC, aptX HD, AAC, SSC and more |
| Espressif's Bluedroid | [`esp-idf-v6.1-codecs`](esp-idf-v6.1-codecs): a complete ESP-IDF 6.1 with this decoder built in, and the application [`WROVER_A2DP_Sink`](WROVER_A2DP_Sink) for it |
| your own Bluetooth stack | the files in [`a2dp_integration`](a2dp_integration) show the negotiation, the packet format and the calls |

A sink that stutters is rarely the decoder's fault. [docs/sink-guide.md](docs/sink-guide.md) lists what to look at: buffering,
the clock of the phone, memory and logging.

## Sound quality

LHDC is lossy, so no decoder returns the samples that went into the encoder. What a decoder can do is add nothing of its own:

* **Same PCM as the version before it**, bit for bit, apart from the window below: 192 streams with all sample rates, bit depths and
  bitrates, stereo and mono, compared on the ESP32.
* **Exact synthesis window:** earlier versions approximated it and added a distortion of -64 dB to every signal. It is now the
  encoder's own, `sin(pi/2 * sin^2(pi/2 * (i + 0.5) / slope))` with slopes of 96, 192 and 384 samples at 48, 96 and 192 kHz.

| Tone at -3 dBFS, 24-bit, about 400 kbps | 48 kHz | 96 kHz | 192 kHz |
|---|---|---|---|
| 100 Hz | -63 → **-102 dB** | -63 → **-97 dB** | -63 → **-95 dB** |
| 1 kHz | -64 → **-92 dB** | -65 → **-92 dB** | -64 → **-91 dB** |
| 10 kHz | -64 → **-85 dB** | -64 → **-85 dB** | -64 → **-83 dB** |

Distortion and noise of tones that a phone sent over Bluetooth with its own LHDC V5 encoder.

## Repository layout

```
decoder/                  the decoder: this folder is all you need
  lhdc_dec.c, .h            interface, frames and channels
  lhdc_kernels.c, .h        the inner loops in portable C
  lhdc_loops_lx6.S          range decoder, mantissas and output for the ESP32
  lhdc_fft_lx6.S            transform for the ESP32
  lhdc_tables.c, lhdc_fft_tables.inc   bands, window, twiddle factors
a2dp_integration/         Bluedroid side: negotiation, packets, calls
esp-idf-v6.1-codecs/      complete ESP-IDF 6.1 with the decoder built in (large)
WROVER_A2DP_Sink/         speaker application for that ESP-IDF
test/                     round trip with the original encoder on a phone, analysis scripts
docs/                     how the decoder works, guide for sinks
```

Only the decoder, without the large ESP-IDF tree:

```sh
git clone --filter=blob:none --sparse https://github.com/WillyBilly06/LHDC-V5-Decoder.git
cd LHDC-V5-Decoder && git sparse-checkout set decoder a2dp_integration docs test
```

## Testing

`test/lhdc_roundtrip.c` encodes a signal with the original encoder and decodes it again. It needs an Android phone that has
`liblhdcv5.so`, which is not included:

```sh
aarch64-linux-android21-clang test/lhdc_roundtrip.c decoder/lhdc_dec.c decoder/lhdc_kernels.c decoder/lhdc_tables.c \
    -Idecoder -ldl -lm -o lhdc_roundtrip
LHDC_SR=96000 LHDC_BPS=24 LHDC_CH=2 LHDC_BR=900 ./lhdc_roundtrip ./liblhdcv5.so in.pcm out.pcm     # on the phone
python test/test_roundtrip.py in.pcm out.pcm
```

## Troubleshooting

| Problem | Look at |
|---|---|
| `lhdc_dec_init` returns `NULL` | up to 27 KB of internal RAM are needed, in blocks of at most 7.5 KB |
| slow or choppy at high bitrates | CPU clock (240 MHz), flash at 80 MHz, tasks with a higher priority on the same core |
| a click after a pause or a codec change | call `lhdc_dec_flush` before the next stream |

Only frames of 5 ms exist in LHDC V5 streams; the other values of `lhdc_dec_frame_duration_t` are reserved, and so is
`lossless_enable`.

## Related projects

* [LHDC-V5-Encoder](https://github.com/WillyBilly06/LHDC-V5-Encoder): the other direction.
* [esp32-hifi-a2dp-sink](https://github.com/WillyBilly06/esp32-hifi-a2dp-sink): the speaker firmware.
* [samsung-ssc-decoder](https://github.com/WillyBilly06/samsung-ssc-decoder): decoder for Samsung's Scalable Codec.

## License

Apache License 2.0. It covers this implementation, not the LHDC codec itself, which belongs to Savitech.
