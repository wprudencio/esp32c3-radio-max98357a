# 📻 esp32c3-radio-max98357a

**ESP32-C3 internet radio through a MAX98357A I2S amplifier.**

![ESP32-C3](https://img.shields.io/badge/MCU-ESP32--C3-e7352c?style=flat-square)
![ESP-IDF](https://img.shields.io/badge/ESP--IDF-v5.5-1a73e8?style=flat-square)
![I2S](https://img.shields.io/badge/out-I2S%20MAX98357A-8e24aa?style=flat-square)
![Stream](https://img.shields.io/badge/stream-Icecast%20MP3%20128k-f57c00?style=flat-square)

ESP32-C3 **internet radio through a MAX98357A I2S amplifier** — a variant of
[esp32-radio-max98357a](https://github.com/wprudencio/esp32-radio-max98357a)
(single RISC-V core at 160 MHz, **no PSRAM**, no USB audio). The audio
buffers live in internal SRAM and are sized for the C3.

```
Wi-Fi → HTTPS Icecast → MP3 decode → SRAM ring → I2S → MAX98357A
```

## 🔌 Wiring

| Signal | ESP32-C3 | MAX98357A |
|---|---|---|
| BCLK | GPIO5 | BCLK |
| LRC (WS) | GPIO4 | LRC |
| DIN | GPIO3 | DIN |
| Power | 5V | VIN |
| Ground | GND | GND |

> **SD** pin: leave floating → (L+R)/2 mono. **GAIN**: → VIN = 3 dB (cleanest),
> floating = 9 dB, → GND = 15 dB (loudest/noisiest).

GPIO3/4/5 are driven through the C3 GPIO matrix, so the I2S peripheral uses
them without any special pin function. GPIO4/5 are also the JTAG pads; that
does not matter unless you want to attach an external JTAG probe.

## 🎛️ Volume

**No volume pot is wired in this build.** The firmware runs a fixed software
volume of **20 %** (`DEFAULT_VOLUME_PERCENT`) and does not start the ADC task,
which keeps GPIO0–2 free.

To add the HW-233 pot later: wire the wiper to a free ADC1 pin (e.g. **GPIO1 /
ADC1_CH1** — GPIO3/4/5 are the I2S pins), then set `USE_VOLUME_POT 1` and
`POT_ADC_CHANNEL ADC_CHANNEL_1` in `main/main.c`.

## 🚀 Build & flash

The defaults assume the usual **4 MB** C3 module; change
`CONFIG_ESPTOOLPY_FLASHSIZE_*` in `sdkconfig.defaults` and `partitions.csv`
if yours has 2 MB or 8 MB.

```sh
cp main/secrets_example.h main/secrets.h   # Wi-Fi SSID/password
. ~/esp/esp-idf/export.sh
idf.py set-target esp32c3
idf.py -p /dev/cu.usbserial-XXXX flash monitor
```

`main/secrets.h` is gitignored. The console stays enabled (UART0 on GPIO20/21,
mirrored to the USB Serial/JTAG port by default), so `idf.py monitor` shows
logs on either port. Set `CONFIG_ESP_CONSOLE_NONE=y` for a standalone build
with no serial output.

## 🧪 Step 0 — standalone sine test (recommended)

The `sine-test/` project is a minimal, self-contained bring-up firmware (no
Wi-Fi, no decoder): it clocks I2S at 48 kHz and plays a 440 Hz tone on the same
pins. Flash this first to prove the amp and wiring before touching the radio.

```sh
. ~/esp/esp-idf/export.sh
cd sine-test
idf.py set-target esp32c3
idf.py -p /dev/cu.usbserial-XXXX flash monitor
```

Expected log:

```
sine: ESP32-C3 sine test: 440 Hz, 10% amplitude
sine: I2S 48000 Hz, BCLK=GPIO5 LRC=GPIO4 DIN=GPIO3
```

Tone settings live at the top of `sine-test/main/main.c`
(`SINE_FREQ_HZ`, `SINE_AMPLITUDE`). If it is silent, check VIN/GND first, then
the SD and GAIN pins on the MAX98357A.

## 🧪 Radio's built-in sine test

Once the wiring is proven, set `AUDIO_SINE_TEST 1` in `main/main.c` to run the
same 440 Hz tone through the full radio pipeline (I2S + volume + limiter):

```
radio: I2S out: 44100 Hz, BCLK=GPIO5 LRC=GPIO4 DIN=GPIO3
radio: sine test: 440 Hz, amplitude 0.10
```

Set it back to `0` to stream the radio.

## 📊 Health line

```
radio: stats: ring=... min=... (..%) net=... dec=... mp3=..f/s underruns=0 resyncs=0 drops=0
```

On the single-core C3, watch `underruns` and the resampler/net timing lines if
audio stutters. The network task still has the same priority as the player, and
the I2S DMA plus the 12 KB prebuffer cover normal Wi-Fi jitter.

## 🎧 Stereo option

Two MAX98357A amps share the same BCLK/LRC/DIN bus; tie **SD → GND** on one
(left channel) and **SD → VIN** on the other (right channel) — the firmware
already outputs stereo, so no code changes.

---

*SPDX-License-Identifier: Apache-2.0*
