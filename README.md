# DM-TB4C01 audio meter

Firmware for the DM-TB4C01 audio controller. It drives the TDA7440
volume/bass/treble/balance chip and puts eight screens on a 160x80 panel: spectrum,
level bars, needle dials, falling blocks, a 3D waterfall, a triggered scope and an
X-Y Lissajous, plus an idle clock with the weather. An ESP32 reads both audio
channels with hardware-timed ADC over DMA, so the meters track real levels rather
than a guess from the pot position.

![The eight screens](docs/screens/meters.png)

## Screens

| view | what it shows |
|---|---|
| spectrum | 14 log-spaced bands, 15 segments each at a 3 px pitch, with peak caps, and 21-segment L/R level bars underneath |
| bars | 20 chunky segments per channel on a printed dB scale (-26, -16, -6, 0) with white peak segments |
| needles | two 76x66 cream dials in a dark case: scale arc graded green through amber and red, minor ticks every 4 degrees, four dB labels, a peak-hold wedge that drifts back over ~2 s, and a peak LED that flashes when the level enters the red |
| blocks | 20 columns of 7x6 bricks on an 8x7 pitch, colour sweeping round an eight-anchor hue wheel, with peak caps; tetrominoes fall in front of the wall |
| waterfall | 18 spectrum snapshots drawn as a receding terrain, newest at the front, colour carrying level and dimmed with distance |
| scope | two lanes, L over R, triggered on a rising zero crossing and auto-gained to each channel's peak, with a 2 / 5 / 10 / 20 ms window |
| X-Y | Lissajous in a 62x62 box, auto-gained, newest samples in white, with phase correlation and short-term loudness beside it |
| clock | 24 pt time with inline seconds, weather icon and temperature top-right, the station address under the input pill, and the WiFi signal level |

Every meter screen carries the input pill, the WiFi indicator and the volume
badge. With no network configured, the clock is replaced by a setup screen giving
the access point name, password and address.

Ballistics are switchable between VU (300 ms) and PPM (fast attack, 20 dB in
1.7 s) on `/meter`, and every view feeds the clip lamp and the LUFS readout
(ITU-R BS.1770 K-weighting over 3 s).

## Hardware

| part | detail |
|---|---|
| MCU | ESP32-D0WD-V3, 4 MB flash, no PSRAM |
| panel | ST7735S 160x80 (0.96" 80x160 module, landscape), SPI at 27 MHz |
| audio chip | TDA7440 on I2C, address 0x44 (SDA 21, SCL 22) |
| audio tap | L = GPIO34, R = GPIO35, hardware-timed ADC over DMA (I2S0), 20 kHz per channel, 4 conversions folded into each sample |

Pins: TFT CS 15, DC 2, RST 4, backlight 32; SRC 33, BAS 27, TRE 14, BAL 13,
PUSH 12; encoder A 26, B 25.

![The board](docs/photos/board.jpg)

An ESP32 dev board soldered to the DM-TB4C01 carrier, with the audio tap and its
bias network on the small perfboard, and the encoder on the front panel.

The tap is AC-coupled and needs a mid-rail bias, otherwise half of every waveform
falls off the bottom of the ADC's 0 - 3.1 V range. [docs/bias-ams1117.svg](docs/bias-ams1117.svg)
is a 1.5 V bias built round an AMS1117-1.5.


## Build and flash

```
pio run                                # build
pio run -t upload --upload-port COM5   # over USB
pio run -e ota -t upload               # over WiFi (espota, password meter1234)
pio run -t erase                       # wipe flash and NVS, then upload again
```

PlatformIO with the `espressif32` platform and the Adafruit GFX and ST7735/ST7789
libraries. The partition table is `min_spiffs.csv`, which gives two 1.9 MB app
slots so OTA works.

`platformio.ini` sets `-fno-use-cxa-atexit` on purpose. With the compiler default,
every global object with a destructor (the panel object and the canvas) registers
a destructor through `__cxa_atexit` during C++ static initialisation, which is
before `setup()` and before the network stack exists. That registration faults and
the image panics a millisecond into boot, after which the bootloader rolls back to
the previous app - an upload looks successful but the old firmware comes back. The
firmware never returns from `main`, so global destructors never run and skipping
their registration changes nothing at runtime.

If `pio run -t upload` dies with a Python `UnicodeEncodeError`, that is the cp1252
console choking on the progress bar, not the upload: re-run it with
`PYTHONIOENCODING=utf-8`.

## Controls

| control | action |
|---|---|
| dial | adjust the selected value (volume by default) |
| dial, pressed | back to volume; pressed again, mute |
| SRC | next input; held 1 s, switch the radio on |
| BAS | select bass |
| TRE | select treble |
| BAL | next screen; held, select balance |

## Web interface

The radio comes up at boot and drops 2 minutes after the last page request (a
setting, 1 minute to 3 hours). It wakes again every 6 hours to re-time the clock,
or when SRC is held.

| page | what it does |
|---|---|
| `/` | dashboard: levels, clip lamp, loudness, phase, spectrum, clock, radio state |
| `/meter` | gate, full scale, spectrum floor, averaging, meter style, scope window, brightness, ballistics |
| `/setup` | panel invert/colour order/rotation/geometry, timezone, radio hold, gain ceiling, weather location and units |
| `/diag` | diagnostics: sampling rate, DC offset, swing, RMS, heap, reset reason, screen test patterns, noise probes |
| `/live` | JSON feed of everything above |
| `/shot` | BMP grab of the current frame |
| `/update` | firmware upload - POST `firmware.bin`, reboots when done |
| `/act` | `w=1/0` radio on/off, `v=N` view, `s=N` input, `t=1` sync time, `sc=N` test pattern, `bl=N` backlight, `np=1` freeze the SPI |
| `/setsave` | form target: `n` gate, `f` full, `b` floor, `o` reads, `v` view, `t` scope ms, `q` ballistics, `d` brightness, `m` ceiling, `k` radio hold, `z` timezone, `i` invert, `g` colour order, `r` rotation, `p` geometry, `u` units, `la`/`lo` weather |
| `/gate` | set the gate just above the current noise |
| `/wifi`, `/wifisave` | network selection and credentials |
| `/sampler` | switch between the DMA and software ADC paths |
| `/scan` | I2C bus scan |

With no credentials saved the board comes up as an access point
(`AudioMeter-XXXX`, password `meter1234`, page at `http://192.168.4.1/wifi`) and
says so on the panel. With credentials it gives the association 30 seconds; if
that fails the radio stops rather than opening an access point, and the next wake
tries again.

## Defaults

The values a blank board comes up with, all editable at runtime and stored in NVS:

| setting | default |
|---|---|
| gate / full scale / spectrum floor | 40 / 900 / 5 mV |
| ADC averaging | 1 read (2 when quiet) |
| ballistics | VU |
| meter view | spectrum |
| scope window | 10 ms |
| idle brightness | 90 |
| gain ceiling | +3 dB |
| input | IN1 at 0 dB, the other three at -20 dB |
| panel | no inversion, BGR, rotation 1, 160x80 at offset 24/0 |
| timezone | `GMT0BST,M3.5.0/1,M10.5.0/2` (Europe/London) |
| weather | 51.5072, -0.1276, Celsius |
| radio hold | 2 minutes |

## Notes for anyone editing this

- **DMA is paused while the radio starts.** On the original ESP32 the ADC DMA
  interrupt runs from RAM while the `adc_hal` functions it calls live in flash
  (ESP-IDF issue #17526). WiFi writes NVS flash on core 0 at startup, and with the
  cache off the interrupt faults with `Cache disabled but cached memory region
  accessed`. `radioBusy` stops the DMA driver before `wifiBegin()` and restarts it
  a second after WiFi is up, so the meters run on software sampling during radio
  startup. If the driver gives up the board falls back to software sampling and
  saves `dma=false`. `/diag` shows the DMA counters.

- **The scope is triggered, not free-running.** The audio task finds the first
  rising crossing of the window mean (10% hysteresis) in the left channel, walks
  back to the crossing, and publishes `scopeMs` worth of both channels from there.
  That is what stops the trace sliding; the auto-gain is smoothed per lane so the
  picture does not pump.

- **Light couples into the audio tap.** On this board a largely-lit panel shows up
  as level on a disconnected input: a full-bright field measured 9-25% of level on
  the 160x80 panel, enough to look like audio and take the screen back from the
  clock. Any new screen
  that fills the panel with light has to be checked with the input disconnected
  before it ships - `/diag` has the patterns and the noise probe for exactly that.
  The blocks screen keeps its lit area low for this reason.

- **The canvas is double-buffered and pushed in tiles.** `blit()` hashes the
  160x80 canvas as 10 x 4 tiles of 16x20 px and only sends the ones that changed,
  which keeps the meters from shimmering and leaves the SPI bus idle between
  frames. The canvas is RGB565 and the panel is told to match via MADCTL, so
  `pushRect()` hands the buffer straight to `writePixels()`.


- **Settings live in NVS**: `ui` for scale/radio/display, `audio-settings` for
  volume/tone/balance/view, `net` for WiFi credentials. The defaults in the source
  are the single source of truth - the loaders read them as fallbacks, so changing
  one place changes what a blank board does.

- Timezone needs a POSIX TZ string, not an IANA name: the ESP32 has no tzdata, so
  `Europe/London` does nothing while `GMT0BST,M3.5.0/1,M10.5.0/2` works.
- Sampling noise is broadband, not hum: one ADC read shows 100-200 mV peaks, two
  or more averaged reads show none. Raise the averaging on `/meter` if the meters
  twitch in silence.


Coded by asking a AI nicely.

