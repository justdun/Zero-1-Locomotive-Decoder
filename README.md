# RP2040-Decoder: Zero 1, DCC and DC

This fork of [gab-k/RP2040-Decoder](https://github.com/gab-k/RP2040-Decoder) adds **Hornby Zero 1** support to the open-source RP2040 DCC loco decoder. With it, one decoder runs a loco on:

- **Hornby Zero 1** track, from an original Zero 1 master controller or a Zero 1 command station
- **DCC** track (tested with DCC-EX)
- **plain DC** track (analog mode)

The decoder works out which kind of track it is on every time it powers up. You don't need to set anything.

It targets the **iLabs OpenDec02 V2.0** board (RP2040), which The Pi Hut sells as the "Open Source DCC Locomotive Decoder V2.0". gab-k's original USB and Legacy boards still build from the same source.

[A video demonstration is available here.](https://youtu.be/r9EsDB-Nsj4)

Made by [The Zero 1 Guy](https://www.youtube.com/@zero1guy).

## Features

**Zero 1**
- Decodes the 33-bit Zero 1 track frame, using the same timing as the ZeroDCC_Mega interface.
- Zero 1 loco number 1–16 is set in CV 100. The 14 Zero 1 speed steps are scaled to match ZeroDCC (speed *n* = DCC-EX speed 9×*n*).
- Runs either way round on the track. Turning a loco round inverts the signal it senses, so the decoder reads both edge directions and uses whichever one decodes.
- The signal-loss timeout (CV 101) can be set for stay-alive capacitors.
- **CV programming from a Zero 1 controller with Accessory 91.** You can read and write any CV with the Zero 1 keypad. The decoder answers with audible motor beeps, so no programming track or computer is needed.

**DC**
- Speed-controlled mode (default): the track voltage sets a speed step, and acceleration, the speed curve and back-EMF control all work as they do on DCC. The loco waits for a steady voltage, then starts from step 1 (CV 97, 98, 99).
- Direct mode: the motor gets the track voltage, with an adjustable soft start and top voltage (CV 102, 103).
- Works with smooth, pulsed and PWM DC controllers. Direction comes from track polarity.

**DCC**
- Everything in the upstream firmware: 128 speed steps, PID back-EMF motor control, function mapping, and the programming track.

All the CVs, the Accessory 91 key sequences, flashing instructions and hardware notes are in the **[tech note](docs/zero1/TECH-NOTE.md)**.

## New CVs at a glance

| CV | Setting | Default |
| --- | --- | --- |
| 29 bit 2 | Analog DC enable | on (CV 29 = 4) |
| 96 | Acc 91 feedback beep strength, % | 80 |
| 97 | DC start voltage, V | 7 |
| 98 | DC full-speed voltage, V | 12 |
| 99 | DC mode: 0 = speed controlled, 1 = direct | 0 |
| 100 | Zero 1 loco number (1–16) | 1 |
| 101 | Zero 1 signal-loss timeout, 0.1 s steps (255 = never) | 10 |
| 102 | DC direct mode top voltage, % | 0 (= 100) |
| 103 | DC direct mode soft start, 0.1 s steps | 10 |
| 104 | Zero 1 edge direction: 0 = auto, 1 = falling, 2 = rising | 0 |

## Programming a CV from a Zero 1 controller

```
91->                start
n<- ... any ->      loco number (keys 1–10, 10 = 0; loco 0 = whichever is on the track)
n<- ... any ->      CV number
n<- ... any ->      value: 3 beeps = written, long buzz = rejected
any ->              (no digits) read: the value is beeped out digit by digit
91<-                end
```

The loco must be stopped and the decoder must be in Zero 1 mode. The [tech note](docs/zero1/TECH-NOTE.md#setting-cvs-from-a-zero-1-controller-accessory-91) has full details.

## Flashing the OpenDec02 V2.0

The V2.0 board has no USB, so it is flashed over SWD through its 4-pin debug connector. A Raspberry Pi Pico 2 running `debugprobe_on_pico2.uf2` works as the probe:

```
openocd -f interface/cmsis-dap.cfg -f target/rp2040.cfg -c "adapter speed 5000" \
        -c "program OpenDec02-Zero1-DC-v12.elf verify exit"
```

Then power-cycle the decoder. Avoid OpenOCD's `reset run`, which can lock up the RP2040. The tech note has the wiring table and the debug UART setup.

Ready-built `.elf` files are attached to each [release](../../releases).

## Building

You need the Arm GNU toolchain (tested with xPack arm-none-eabi-gcc 13.3.1), CMake, and Pico SDK 2.1.0 with its submodules.

```
git clone -b 2.1.0 https://github.com/raspberrypi/pico-sdk.git
cd pico-sdk && git submodule update --init && cd ..
export PICO_SDK_PATH=$PWD/pico-sdk

# Normal build
cmake -B build -S Software -DCMAKE_BUILD_TYPE=Release -DPICO_BOARD=RP2040-Decoder-board-OpenDec02
cmake --build build

# Build with the debug log on the UART (GPIO 12, 115200 baud)
cmake -B build-debug -S Software -DCMAKE_BUILD_TYPE=Release -DPICO_BOARD=RP2040-Decoder-board-OpenDec02 \
      -DLOGLEVEL=2 -DSTDIO_UART_ENABLED=1
cmake --build build-debug
```

The output is `build/RP2040-Decoder.elf`. Every push to `zero1-support` is built by GitHub Actions ([workflow](.github/workflows/build_opendec02.yml)). A tag such as `v12-zero1` builds both versions and attaches them to a release.

## Source layout

| File | What it does |
| --- | --- |
| `Software/zero1.c`, `zero1.h` | Zero 1 frame decoding (both edge directions), loco and accessory frames |
| `Software/core0.c` | Track mode detection (DCC / Zero 1 / DC), Zero 1 and DC speed handling, Accessory 91 programming |
| `Software/core1.c` | Motor control. Adds DC direct drive and the track-voltage measurement for DC speed mode |
| `Software/RP2040-Decoder-board-OpenDec02.h` | iLabs OpenDec02 V2.0 pin map and flash settings |
| `Software/CV.h` | CV defaults, including CVs 96–104 |
| `docs/zero1/TECH-NOTE.md` | Full CV reference, Accessory 91, flashing, stay-alive and hardware notes |

## Status

Tested on an OpenDec02 V2.0 in an HO loco:

- Zero 1 speed and direction: working, with the loco either way round (v8 onwards)
- DCC with DCC-EX: working, including programming-track reads and writes with a motor fitted
- Stay-alive (2 × 2200 µF): smooth running on Zero 1 and DCC
- Accessory 91 CV writes: working

Still to confirm:

- DC speed mode on a rolling road
- Mapping the AUX pads to lights

The [tech note](docs/zero1/TECH-NOTE.md#open-items) lists the open items. Reports and pull requests are welcome.

## Credits and licence

Based on [RP2040-Decoder](https://github.com/gab-k/RP2040-Decoder) by Gabriel Koppenstein. The original project README is kept in [README-upstream.md](README-upstream.md). The OpenDec02 pin map comes from [iLabs' firmware fork](https://github.com/PontusO/RP2040-Decoder).

- Software: MIT License (see [LICENSE](LICENSE))
- Hardware (KiCad files from upstream): CERN Open Hardware Licence Version 2 – Permissive

Hornby and Zero 1 are trademarks of Hornby Hobbies Ltd. This project is not affiliated with Hornby.
