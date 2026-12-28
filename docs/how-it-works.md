# How the decoder works

An LHDC V5 frame holds 5 ms of audio. It starts with two bytes (length in words and flags), followed by one slice per channel. Both
slices have the same length and are coded independently of each other.

## From bits to samples

1. **Header.** Eight bytes per channel, descrambled first.
2. **Scale factors.** A mode of 4 bits and one direction bit per band give the spectral envelope (DPCM).
3. **Spectrum.** Two streams of ternary symbols, the markers and the Rice quotients, are range coded with adaptive models that look at
   a sliding window of past symbols. Both streams share the same bytes.
4. **Mantissas and signs.** The remaining bits of every coefficient. How many there are is predicted from its neighbours.
5. **Dequantization.** The coefficients get the gain of the frame and of their band.
6. **Inverse MDCT** with 480, 960 or 1920 points, then window and overlap-add with the end of the last frame.

## What makes it fast

* **Range decoder.** The adaptive model lives in registers. Its three frequencies share one word, and their distances to the rescale
  limits another one, so one test finds out when the model has to be scaled again. The symbol that leaves the window is read back
  from the output; there is no history buffer.
* **One pass** for mantissas, dequantization and band gain. Zeros above the last coded coefficient are never touched.
* **Transform.** A complex FFT with a quarter of the MDCT's points between two rotations, all of it in place: radix 2 (8, 16 or 32
  points) and a part of 15 points (3 x 5). It reads its tables in sequence.
* **Window.** 60 % of its values are exactly 0 or 1, so only the two slopes are multiplied, and only the part of the last frame that is
  not zero is kept.
* **Loops for the pipeline of the LX6.** The instructions are ordered so that hardly any result is waited for, and the most frequent
  case falls through without a taken branch.
* **Flash cache.** A miss costs about 490 cycles with two data lines. The loops are small and lie next to each other, and constants
  come from tables instead of the code area.

`lhdc_kernels.c` holds the same loops in C; other processors use those. A compiler may join a multiplication and an addition with a
single rounding, so the last bit of a float can differ between platforms: about -140 dB, below 24 bits.

## The window

The slopes of the synthesis window are those of the encoder:

```
w(i) = sin(pi/2 * sin^2(pi/2 * (i + 0.5) / slope))      slope = 96, 192, 384 samples for 48, 96, 192 kHz
```

With them the overlapping halves of two frames cancel exactly, and only the quantization of the encoder is left. An approximation that
looks nearly the same leaves a distortion of -64 dB on every signal.

## Memory

`lhdc_dec_init` allocates six blocks, `lhdc_dec_deinit` frees them, and nothing is allocated while decoding. Every stage reads one work
area and writes another one, so symbols, spectrum, FFT, time signals and output share three areas; the comment at the top of
`lhdc_dec.c` shows how. The tables of the transform are copied to RAM while a stream is open, because in flash they would compete with
the code for the cache. All other tables and all code stay in flash.
