# esp32-sdr-trx for the ESP32-C5: receive and transmit on 13 cm and 6 cm (experimental)

This is a fork of [jochenhammes/esp32-sdr-trx](https://github.com/jochenhammes/esp32-sdr-trx), the ESP32-S3 receiver
and transmitter, with a port to the ESP32-C5. This page is about the C5; the original documentation of the S3
firmware and its tools is in [README-S3.md](README-S3.md) and still holds for the S3. The port is offered upstream
from the branch [`esp32c5`](https://github.com/sjunger/esp32-sdr-trx/tree/esp32c5).

The ESP32-C5 has a dual-band Wi-Fi 6 radio (2.4 and 5 GHz). [`firmware-c5/`](firmware-c5/) runs **this repository's own firmware** on it: the
command loop, the packet stream and the control protocol of the ESP32-S3 firmware in [`firmware/`](firmware/src/main.c), with
a C5 platform layer, radio bring-up, capture and decimator underneath. `espdr-rx` recognises the C5, loads its image and serves
it over `rtl_tcp` like the S3, so SDR++ and other `rtl_tcp` clients work unchanged. `espdr-tx` drives its transmitter
with the S3's host code and records: FM and SSB measured on 13 and 6 cm, RTTY on 13 cm (decoded with a receiver that
follows the tones).

| | ESP32-S3 (`firmware/`) | ESP32-C5 (`firmware-c5/`) |
|---|---|---|
| Receive | 1.84 to 2.79 GHz | 2.2 to 2.6 GHz and 4.9 to 5.95 GHz (measured with a carrier: 2320 and 5760 MHz; above 4294 MHz not through `rtl_tcp`) |
| Stream | 250 or 333 ksps | 250 ksps (500 ksps possible, `R2 = 2`) |
| Transmit | 2320 to 2450 MHz, `espdr-tx` | 2320 to 2450 and 5650 to 5850 MHz, `espdr-tx` (measured at 2320.1, 2350 and 5760 MHz) |
| Status | stable (RX), experimental (TX) | experimental receiver and transmitter, one board tested, macOS host |

## What is measured

One board, a Waveshare ESP32-C5-WIFI6-KIT-N32R8-U (chip revision v1.2), a MacBook (Apple Silicon) as host, a HackRF One as
signal source over cable and 40 dB. All numbers below were measured on this setup.

![The measurement setup: the ESP32-C5 board on a breadboard with both USB ports connected, a HackRF One (in a PortaPack case) as signal source, joined by cable through a 40 dB attenuator, a USB hub and the MacBook](docs/images/esp32c5-setup.jpg)

The 40 dB attenuator is specified up to 3 GHz. The 6 cm measurements (5.76 GHz) ran beyond that: what they show about
function (gapless stream, spectrum sign, intelligible speech) holds; their levels and signal-to-noise ratios are
uncertain, since the attenuation at 5.76 GHz is not known.

| | Result |
|---|---|
| CPU clock | 240.03 MHz (cycle counter against the 16 MHz system timer) |
| PHY | full calibration with ESP-IDF's PHY library, receive path on, tuning at any MHz plus a kHz offset |
| Gapless stream | **600 s: 149 999 984 samples, 250.0 ksps, none lost, dropped or bad** (through the S3's host code, `nb.Link.run`) |
| Ring | 40.0 MB/s (4-bit I and Q at 40 MS/s); one unit of 14 336 ring bytes takes at most 60 000 cycles (250 µs of 358 µs) |
| Carrier | HackRF at 2320.100 MHz, LO 2320.065 MHz: in `espdr-rx`'s `rtl_tcp` output at **+36.08 kHz, 76.9 dB above the noise**, no blocks dropped |
| Carrier, 6 cm | HackRF at 5760.100 and 5760.120 MHz, LO 5760.000 and 5760.065 MHz, through the stream (`tools/c5_check.py --tune --run`): gapless at 250 ksps, the carrier 33 to 50 dB above the noise where the LO and the kHz offset put it, with the same spectrum sign as on 13 cm. The C5 was 2.1 ppm below the HackRF then, as at 2320 MHz in the same session (2.2 ppm; 0.47 ppm in an earlier session) |
| LO accuracy | within 0.2 ppm of the HackRF (itself calibrated against LTE to +0.39 ppm) |
| Image | about -35 dBc (raw bursts at 4 MS/s) |
| Spur | 2320.000 MHz (58 x 40 MHz), mostly from the HackRF, as measured before with another firmware |
| USB | 1.03 MB/s (`NB_BENCH`, the S3's own throughput test) |
| Chip temperature | `TX_OP_TEMP`, the S3's encoding and conversion: 20.3 C after start |
| Transmit session | `espdr-tx -m usb --test-tone 1000` at 2320.1 MHz, 7 to 28 s: **0 underruns**, the end of each session reported by the firmware |
| Modes, 2350 MHz | FM test tone: 1000.0 Hz, SINAD 20.8 to 22.2 dB in 300 to 3000 Hz (the S3: 19 to 31 dB); FM and USB speech sent and demodulated from the HackRF's recording (USB: the lower sideband 15 dB down), judged fine by ear; RTTY (45.45 baud, 170 Hz): with the FM/RTTY thermal model from a cold board **decoded completely** (`RYRY TEST 0123456789 THE QUICK BROWN FOX`, shift 169 Hz) when the receiver follows the tones' centre; the tones still drift by -58 Hz/s (-110 with the SSB model), so with a fixed centre only part of it (`ST 0123456789 THE `). All sessions 0 underruns |
| Modes, 5760 MHz | FM test tone: 1000.0 Hz, SINAD 22.8 dB; FM speech judged usable by ear; USB test tone with the pilot 1 kHz below the tone at -17 dBc, as on 13 cm (the spectrum is not mirrored on 5 GHz); USB speech intelligible by ear, sent with `--carrier 0.3` and demodulated along the pilot, because the carrier drifts by about 0.5 kHz/s here even with the correction (below). All sessions 0 underruns |
| Speech received, 5760 MHz | the HackRF's FM speech (2.5 kHz deviation) through the stream: 12 s gapless, 49 to 52 dB above the noise, demodulated from `tools/c5_check.py --run-save` |
| Receive window, re-checked | with the window of 16 bursts plus 12 dB and gain index 60: the HackRF's carrier 78.7 dB above the noise at 2320.1 MHz and 62.1 dB at 5760.1 MHz, its FM speech 75.4 and 56.1 dB, all gapless (before, at index 40: 68 to 77 and 33 to 52 dB) |
| Back to receive | the transmitter image, after FM, SSB and RTTY sessions and without a new load: a HackRF carrier at 2320.1 MHz in the stream, 67 dB above the noise, gapless |
| Transmit level | `--power 0 / -6 / -12`: **0 / -7.0 / -13.7 dB** (power within 400 Hz of the tone); the DAC does not compress at the port's peak of 240 counts |
| Transmit spectrum | the tone holds 98 % of the power in the HackRF's 2 MHz; opposite sideband -35 dBc; carrier -17 to -19 dBc and a line 2 kHz above the carrier (-40 dBc at `--power 0`, -25 at `-12`): both come from the host's SSB modulator, as on the S3 (a simulation of its records through this NCO gives the same figures) |
| Transmit drift | without correction the carrier falls by 10.7 kHz in 180 s from a cold board (-4.6 ppm, at first 0.2 kHz/s), as with the esp-sdr-zephyr firmware on the same board; **with this board's model (`--thermal`) the SSB test tone stays within ±0.31 kHz over 120 s from a cold start**; FM and RTTY drift more, see below |

## Build, load, use

ESP-IDF v5.5 (headers, ROM linker scripts, some clock and PMU sources, the PHY libraries) and its `riscv32-esp-elf` toolchain;
the S3's [`firmware/`](firmware/src/main.c) must be next to this folder (its sources are compiled from there).

```sh
. $IDF_PATH/export.sh
make -C firmware-c5                 # firmware-c5/build/iq-source.bin, a RAM image
espdr-rx                            # finds the C5, loads the image into its RAM, serves rtl_tcp on 127.0.0.1:1234
espdr-rx --listen 0.0.0.0:1234      # as for the S3; the C5 takes --decim 4 only, gain index 0..89 (default 60)
make -C firmware-c5 TX=1            # firmware-c5/build-tx/, the image with the transmitter (make images: both)
espdr-tx -f 2320.1 -m usb -i speech.wav   # as for the S3: finds the C5, loads build-tx, sends
espdr-tx -f 5760 -m fm -i speech.wav      # 6 cm: the C5 only (espdr-tx asks the chip; a S3 refuses)
```

**Transmit only into a dummy load or over cable with attenuation, and only with a licence for the band.** The DAC is written at
480 kS/s: expect its replicas at multiples of that rate (not measured here) and filter before any antenna.

The board needs both USB ports connected: the CH343 port loads the image, the native port streams. Nothing is written to the
flash. **Nothing may be connected to GPIO 0, 1, 3, 4, 5, 7, 10 and 23**: the receive ring drives them at up to 40 MHz.
The image needs chip revision v1.2 or later (it is linked against the ECO3 ROM).

[`firmware-c5/tools/c5_check.py`](firmware-c5/tools/c5_check.py) loads the image and runs every bring-up check: `CTL_INFO`, tuning, temperature, raw
bursts (`--burst`, saved as `.cs16`), the gapless stream (`--run`), the decimator and USB benchmarks.
[`firmware-c5/tools/c5_burst_analyse.py`](firmware-c5/tools/c5_burst_analyse.py) prints a saved burst's spectrum.

## How it is built

| | Source |
|---|---|
| Command loop, control protocol | [`firmware/src/main.c`](firmware/src/main.c), with `ESPDR_C5` switches (no FPGA link: its GPIOs would include the C5's USB pins 13/14; no WS2812 on GPIO48; the C5's firmware id) |
| Packet stream, USB pump | [`firmware/src/stream.c`](firmware/src/stream.c), unchanged but for one switch (`NB_SET_DECIM` 2 or 4) |
| Protocol headers, `libc.c` | `firmware/`, unchanged |
| Start code, memory map | `src/startup.S`, `memory.ld`: RISC-V, one core, the image below the ROM loader's memory |
| Platform | `src/platform.c`: watchdogs, analog I2C clock, PMU, access permissions, BBPLL and CPU clock, system timer, USB-Serial-JTAG, bring-up messages, trap report |
| Radio | `src/radio.c`: modem clocks, PHY calibration, receive path, tuning, gain, temperature, the MAC's receive gate; with `TX=1` the transmitter |
| Capture | `src/capture.c`: raw bursts from the dump engine; the gapless ring over the diagnostic bus, PARLIO and GDMA |
| Decimator | `src/dsp_c5.c`, with the interface of `firmware/src/dsp.h`: 16-byte boxcar, third-order CIC |
| Host | `src/espdr/board.py`, `nb.py`, `rtltcp.py`, `cli_rx.py`: chip detection and C5 commands; `espdr-tx` unchanged but for the C5 image; the S3 paths unchanged |

The ESP32-S3 images do not change: their MD5 sums were checked before and after each switch in `firmware/`.

## ESP32-S3 and ESP32-C5: what had to change

| | ESP32-S3 | ESP32-C5 | What this port does |
|---|---|---|---|
| CPU | Xtensa LX7, two cores, SIMD | RISC-V, one core, no SIMD | new start code; core-1 code runs on the one core |
| Radio samples | dump engine into four SRAM banks, both cores | the dump engine's ring gives only short snapshots on the C5 | bursts from the dump engine; the stream over the diagnostic bus, PARLIO and GDMA |
| Sample format | 10-bit I/Q at 16 MS/s | stream: 4-bit I/Q at 40 MS/s (window from the level); bursts: 10-bit at 80 to 4 MS/s | own capture and decimator |
| Decimator | `dsp.c`, CIC and FIR with SIMD | `dsp.c` would need 84 cycles a pair, 5.6 times one core's budget | `dsp_c5.c`: boxcar of 16, CIC by 10, 2 cycles a byte; no droop compensation yet |
| Spectrum | `I + jQ` is LO minus RF | the C5's radio gives RF minus LO | the decimator negates Q, so the host stays as it is |
| Tuning | own PLL word, 30 MHz x (32 + W/65536) | the PHY library's channel set-up plus a kHz offset | `ESP_SET_LO` in Hz up to 4294 MHz; new `C5_SET_LO_KHZ` for 5 GHz |
| Gain | selector 0..127 | index 0..89 | clamped on the host |
| Crystal | 40 MHz | 48 MHz | |
| ROM | one | ECO3 ROM on chip v1.2 moved many functions | linked with ESP-IDF's ECO3 script; needs chip v1.2 or later |
| Clocks after the ROM loader | usable | BBPLL at 576 MHz instead of 480: the CPU ran at 288 MHz | ESP-IDF's CPU clock set-up recalibrates the PLL to 480 MHz |
| Core voltage | fixed | PVT control needed at 240 MHz | ESP-IDF's `pmu_init()` |
| Analog blocks | | need the analog I2C master's clock first | switched on first, as ESP-IDF's bootloader does |
| Access permissions | | on after the ROM loader; the GDMA cannot read SRAM | switched off, as in a running ESP-IDF application |
| Modem clocks | always on | gated per power state | ungated as ESP-IDF does |
| Wi-Fi MAC | not involved | a MAC register gates the samples, and opens the MAC's own receive DMA | gate bit set; the MAC's receive pointers parked on an empty descriptor |
| Transmitter | the Wi-Fi test tone, steered by the PLL word in frequency and by a gain code in amplitude (polar modulation) | no PLL word: the PHY library tunes | the PHY's tone path turns the transmit chain on and is stopped; an NCO at 480 kS/s writes I and Q into the TX DC register (`0x600A0C08`, bit 26), at each record's frequency offset (1/16 S3 step, 28.6 Hz) and amplitude (the gain code, 0.28 dB a code); the S3's records unchanged; `espdr-tx` takes 5650 to 5850 MHz for the C5 (the LO is 64 bits wide in the firmware, the PLL word the host checks still fits 24 bits) |
| Protocol | | | `C5_SET_LO_KHZ` (0x60), `C5_BURST` (0x61), firmware id `0x49514305`; `TX_OP_TEMP` also in the receiver build |

## Thermal correction

The C5 on this board drifts about five times as far as the S3 while it transmits, and its sensor reads another scale (22.5 C
idle instead of about 42 C). `espdr-tx`'s correction works unchanged (the host adds it to the records); it needs the C5's own
model numbers. Measured at 2350 MHz, `--power -6`, SSB test tone, HackRF over cable and 40 dB:

| | Result |
|---|---|
| Series without correction | six transmissions of 15 to 240 s from 22.5 to 27.8 C: spread 2253 Hz rms; the start frequency follows the start temperature at about -1.3 kHz per degree |
| Fitted model | [`thermal-example.json`](firmware-c5/thermal-example.json): 165 Hz rms against the same series (the S3's model refitted within its own bounds: 1242 Hz) |
| Crystal | -9.9 kHz at the model's turning point, -4.22 ppm against the HackRF: `--ppm -4.22` on this board |
| Check, cold start, 120 s each | without correction (`--ppm -4.22`): +6.56 kHz at 2 s, -1.84 kHz at 118 s, a span of 8.7 kHz; **with the model: -0.31 to 0.00 kHz, a span of 0.4 kHz** |
| The S3's built-in model on the C5 | span 2.2 kHz over 180 s, but 11.7 kHz off frequency from the first second (its turning point is on the S3's scale) |
| FM and RTTY with the SSB model | cold start: still -107 (RTTY) and -109 Hz/s (FM) against -37 Hz/s for the SSB test tone. Likely, not proven: the C5's output follows the DAC amplitude, so a constant envelope (FM, RTTY) heats more than SSB, whose mean envelope here is about 8 dB below its peak |
| Series in RTTY | the same six runs: 240 s from 22.5 C -12.2 kHz (SSB -10.6), 45 s -4.5 kHz (SSB -2.5), up to 230 Hz/s (SSB 162). The SSB model leaves 864 Hz rms against it; a model fitted to it, [`thermal-example-fm-rtty.json`](firmware-c5/thermal-example-fm-rtty.json), 242 Hz rms. Checked with RTTY from a cold board: the tones drift by -58 Hz/s instead of -110 with the SSB model |

A model for another C5 board (one session, about 45 minutes, 10 of them transmitting):

```sh
scripts/drift/ab_series.py c5.json --receiver hackrf --freq 2350 --ppm 0 --power -6 --only usb --variants A \
    --runs usb:240:A:23:1500,usb:120:A:28:240,usb:45:A:28:240,usb:120:A:25:900,usb:15:A:28:240,usb:60:A:26:600
scripts/drift/fit_thermal.py thermal-c5.json c5.json --idle 22.5 --start t0=60,t_inf=40 \
    --bounds k=0:2000,k3=-200:200,t0=-100:200,t_inf=23:150,tau_chip=5:1000,tau_xtal=0.5:300,early_hz=-30000:30000,early_tau=0.5:300,c_usb=-30000:30000
espdr-tx -f 2350 -m usb -i speech.wav --thermal-model thermal-c5.json --ppm PPM     # PPM: c_usb printed by the fit, in ppm of 2350 MHz
```

The first run of the series starts at once: begin with a board that has rested for 20 minutes. The `--wait-c` values in
`--runs` are on the C5's sensor scale. Named `thermal-SERIAL.json` in the configuration directory, the model should be used
automatically, as on the S3 ([transmitter](docs/transmitter.md)); this is not tested on the C5 (here: `--thermal-model`).

## Where the knowledge came from

| Source | What was used |
|---|---|
| This repository's S3 firmware and host code | the whole architecture, kept: command loop, protocol, packet stream, host tools, tests |
| [ESP-IDF v5.5](https://github.com/espressif/esp-idf) (Apache-2.0) | headers, ROM linker scripts, the PHY libraries; the clock, PMU, PVT, eFuse, regi2c, modem-clock and timer sources are compiled from the ESP-IDF installation, not copied here |
| [esp-sdr-zephyr](https://github.com/cyber-murmel/esp-sdr-zephyr) (GPL-3.0), which ran earlier microwave tests on the C5 | the order of the PHY and receive calls, register addresses and values, the diagnostic-bus method (which it credits to ESPsoup), the transmit method (tone path on and stopped, then CPU-paced writes of the TX DC register); no code taken, everything here written anew |
| JTAG register dumps, this port's firmware against the running esp-sdr-zephyr firmware | while transmitting: 99 of 1280 baseband registers differ, none needed (the three likeliest, set by hand, changed nothing); earlier: the PMU states, the modem clock gating, the MAC's sample gate (one of 137 differing MAC registers, found by bisection), the access permissions, the MAC's receive pointers |
| Measurements on the board | the BBPLL at 576 MHz, the kHz offset, the spectrum's sign, every number in this file |

Found and fixed along the way, each by measurement: the ECO3 ROM addresses; the core voltage at 240 MHz; the analog I2C
clock; the PMU; the PHY's calibration waiting for gated modem clocks; the MAC's sample gate; the BBPLL left at 576 MHz;
the DMA descriptors' reserved bits; the access permissions; the MAC writing received frames through unset pointers; the
spectrum's sign.

## Honest limits

* One board, one macOS host, cable measurements only. Linux is not tested with the C5.
* RTTY decodes only with a receiver that follows the tones (they still drift by about 58 Hz/s with the FM/RTTY model);
  whether common RTTY programs' AFC keeps up is not checked. FM and SSB speech were judged by ear from one 10 s recording each.
* The thermal correction depends on the mode's envelope: one model for SSB, one for FM and RTTY (checked with RTTY), chosen by hand with
  `--thermal-model`; a model that follows the transmitted power would serve all modes.
* The thermal model is fitted on one board in one session, checked from a cold start over 120 s at 2350 MHz only: warm starts,
  longer transmissions and other frequencies are not checked yet. `k` and the turning point are uncertain beyond the measured
  temperatures (22.5 to 33 C).
* 6 cm transmit drifts more: without correction about 1 kHz/s at first (-0.17 ppm/s, more than 13 cm's scaled), with the SSB model
  still about 0.5 kHz/s, with the FM/RTTY model about 0.6 kHz/s for FM. The models are fitted at 2350 MHz; the correction is in
  the records, whose offsets reach about ±19 kHz, which a cold start at 6 cm nearly uses up. An SSB receiver has to follow.
* Between sessions the carrier lay up to ±1.8 ppm apart against the HackRF (which has no TCXO); at 5.76 GHz that is ±10 kHz.
* SSB reception is only partly intelligible. Two causes were found and fixed: too little gain (`espdr-rx` gave the C5 index 20
  for SDRangel's 0 dB; two tones at 2320.1 MHz: IM3 -14 dBc at index 20, -28 at 40, -44 at 60, so the C5 default is now 60, also
  for a client's 0 dB), and the 4-bit ring wrapping on louder syllables (its window came from one 51 us burst; now the highest of
  16 bursts over 50 ms plus 12 dB: the noise far from the signal no longer jumps with the speech, 20 dB and 184 jumps in 14 s
  before, 3 dB and none after). Index 60 with the fix sounded best, but the demodulated speech still matches the original's
  envelope only about 0.55 (an ideal receiver at this noise: 0.96 to 1.0); the rest is not found yet. The 12 dB cost resolution at
  low gain (two tones at index 40: IM3 -16 dBc with the fix against -28 before).
* `espdr-tx --no-load` right after a load fails ("does not answer") while the firmware still starts; wait a few seconds.
* The CIC's droop is not compensated (the S3's FIR does this); the 333 ksps rate (`--decim 3`) does not exist on the C5.
* The 4-bit ring limits the dynamic range to about 80 dB from the strongest signal to the floor: a HackRF carrier at
  2320.0665 MHz stood 82 dB above the floor, but the floor itself rose by about 16 dB with it (the wider window), so weak
  signals next to a very strong one are lost. The window is set from the level when a run starts (16 bursts over 50 ms
  plus 12 dB); a much stronger signal that comes later wraps the samples and lifts the floor across the band until the
  next run. `espdr-rx` starts a run at every retune; a client can watch the floor and start a new run (measured:
  one restart, then the same 82 dB as with the carrier there from the start). Following the level inside the firmware
  would be better and is not done.
* 6 cm is measured through the stream, not yet through `espdr-rx`: `rtl_tcp`'s frequency command has 32 bits and ends at
  4294.967 MHz, so SDR++ and other `rtl_tcp` clients cannot ask for 5.7 GHz. For now 6 cm needs software that talks this
  repository's protocol (`C5_SET_LO_KHZ`, `ESP_RUN`).

## Credits and licence

The ESP32-C5 port (`firmware-c5/`, the C5 parts of the host tools and the `ESPDR_C5` switches in `firmware/`) was developed by
Stefan Junger with Claude (Anthropic) as the coding assistant, on top of Jochen Hammes' ESP32-S3 firmware and host tools and
h0m3us3r's eSpDR (see [NOTICE](NOTICE)). Every number in this file was measured.

As the rest of this repository, Zero-Clause BSD. ESP-IDF's sources and vendor libraries are used from the ESP-IDF
installation at build time and are not part of this repository.
