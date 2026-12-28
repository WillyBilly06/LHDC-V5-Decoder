# Guide for Bluetooth sinks

What to look at around the decoder when 192 kHz / 24-bit has to play without gaps on a plain ESP32. The numbers were measured on
an ESP32-D0WD without PSRAM. [esp32-hifi-a2dp-sink](https://github.com/WillyBilly06/esp32-hifi-a2dp-sink) does all of this.

## Keep the buffer compressed

Bluetooth delivers in bursts, so 150 to 200 ms of audio should wait in the speaker. 5 ms of 192 kHz / 24-bit stereo are 7.5 KB of PCM
but only about 0.6 KB of LHDC at 1000 kbps. Keep the reserve in the packet queue and only a few milliseconds decoded.

## Never throw audio away

If the output is full, let the decoder wait. If the packet queue is full, hold back the receive credits (HCI flow control) or let the
task that receives block for a moment; the phone then waits as well. Dropping a packet makes a gap now, and an empty buffer later.

## Follow the clock of the phone

The crystals of the phone and the board differ by up to about 130 ppm. That empties or fills every buffer in the end, whatever its size.
Tune the clock of the I2S output so that the average fill level stays constant: act on a slow average (a few seconds), in small
steps, a few ppm per millisecond of deviation. ESP-IDF has `i2s_channel_tune_rate()` for this; on the ESP32 the audio PLL can also be
tuned while it runs. No sample has to be dropped or repeated.

## Memory

Bluetooth, the decoder and the output share one pool of byte-addressable RAM. Create the I2S channel once at startup and only change its
clock, so that its DMA buffers do not split the heap between two streams. The packet queue can live in instruction RAM, which takes
aligned 32-bit accesses only and is otherwise unused.

## Logging takes time

A log line blocks the task that prints it until it has left the UART: about 10 ms for 120 characters at 115200 baud, which is two
frames. Use a high baud rate (`CONFIG_ESP_CONSOLE_UART_CUSTOM=y` and `CONFIG_ESP_CONSOLE_UART_BAUDRATE=921600`) and never log per packet.

## Cores

One core can do everything at 192 kHz / 1000 kbps: Bluetooth, decoding and output leave about half of it free. With two cores, put the
decoder on one and Bluetooth on the other, so that they do not compete for the same flash cache.
