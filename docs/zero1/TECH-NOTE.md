# Zero 1 / DCC / DC Loco Decoder — Tech Note

## Overview

An iLabs OpenDec02 V2.0 (RP2040) loco decoder running a modified build of gab-k's open-source RP2040-Decoder firmware. It runs a loco on **DCC**, **Hornby Zero 1** or **plain DC** track and picks the mode by itself at every power-up.

| Mode | How it is recognised | Speed and direction from |
| --- | --- | --- |
| DCC | 3 valid DCC packets | DCC speed/direction packets for its address (CV 1 or CV 17/18) |
| Zero 1 | 3 complete 33-bit Zero 1 frames | Speed nibble (0–14) and direction bit for its Zero 1 loco number (CV 100) |
| DC (analog) | 120 ms with no valid DCC packets or Zero 1 frames, and CV 29 bit 2 set | Track voltage (speed) and polarity (direction) |

Zero 1 timing matches the ZeroDCC\_Mega rc3.0 decoder: a 0 bit is 10–150 µs between falling edges, a 1 bit is 160–250 µs, and a gap over 1 ms ends the frame. Zero 1 speed step *n* maps to DCC-EX speed 9×*n* on the 0–126 scale, so a loco runs at the same speed on Zero 1 track as through Zero DCC.

The decoder restarts whenever track power is lost, so detection runs again each time it is placed on a different layout. Acceleration, back-EMF and PID motor control work the same in DCC and Zero 1 modes. DC mode drives the motor directly from track voltage, with a soft start.

## Firmware versions

The current build is **v12**. Flash `OpenDec02-Zero1-DC-v12.elf` for normal running, or `OpenDec02-Zero1-DC-debug-uart-v12.elf` to see the startup and Zero 1/DC log on the debug UART (GPIO 12, 115200 baud). Both are attached to the GitHub release, or build them yourself (see the README).

| Version | Date | Change |
| --- | --- | --- |
| v12 | 29 Dec 2026 | First GitHub release: same features as v11, source rebuilt from the change history; CV 97/98 = 0 fall back to 7 V / 12 V |
| v11 | 13 Nov 2026 | Acc 91 feedback is an audible motor hum (beeps) instead of faint nudges; strength in CV 96 |
| v10 | 12 Nov 2026 | Set and read CVs from a Zero 1 controller with Accessory 91; motor-nudge feedback |
| v9 | 12 Nov 2026 | Speed-controlled DC: waits for steady power, then runs from speed step 1 through the normal motor controller (CV 97, 98, 99) |
| v8 | 12 Nov 2026 | Zero 1 works with the loco either way round (both edge directions decoded, CV 104); DC mode never triggers on a fast-switching signal |
| v7 | 7 Nov 2026 | DC soft start, adjustable with CV 103; quick ramp down for reversing |
| v6 | 7 Nov 2026 | DC detection copes with pulsed and PWM DC controllers; startup about 300 ms faster |
| v5 | 7 Nov 2026 | Analog DC mode added (CV 29 bit 2, CV 102) |
| v4 | 6 Nov 2026 | Zero 1 signal-loss timeout adjustable with CV 101, for stay-alives |
| v3 | 6 Nov 2026 | Invalid CV 100 falls back to Zero 1 loco 1; CV 1 and CV 100 printed at startup |
| v2 | 6 Nov 2026 | Longer crystal start-up delay for the OpenDec02, as in iLabs' own firmware |
| v1 | 1 Nov 2026 | Zero 1 decoding with DCC auto-detect; OpenDec02 V2.0 pin map |

Source: this repository, a fork of gab-k/RP2040-Decoder (MIT licence), branch `zero1-support`, with board file `RP2040-Decoder-board-OpenDec02.h`. Zero 1 decoding is in `zero1.c`/`zero1.h`; mode detection, Zero 1 and DC handling are in `core0.c`; the DC motor drive is in `core1.c`.

## Quick-start settings by mode

With default CVs the decoder works in all three modes as DCC address 3 and Zero 1 loco 1. These are the only CVs most locos need. Set them on the DCC-EX programming track, with the motor connected.

| Mode | CV | Value | DCC-EX command | Effect |
| --- | --- | --- | --- | --- |
| All | 8 | 8 | `<W 8 8>` | Reset every CV to its default (no acknowledgement; reports -1) |
| All | 29 bit 0 | 1 | `<W 29 5>` (with DC on) | Reverse the loco's direction in every mode |
| DCC | 1 | 1–127 | `<W 1 n>` | Short address (default 3) |
| DCC | 17/18, 29 bit 5 | Long address | `<W n>` | Long address; DCC-EX sets CV 17, 18 and 29 bit 5 |
| DCC / Zero 1 | 3, 4 | 0–255 | `<W 3 n>`, `<W 4 n>` | Acceleration and deceleration (0 = instant) |
| Zero 1 | 100 | 1–16 | `<W 100 n>` | Zero 1 loco number (default 1) |
| Zero 1 | 101 | 1–255 | `<W 101 n>` | Stop after this long without a Zero 1 signal, in 0.1 s steps (255 = never) |
| DC | 29 bit 2 | 1 | `<W 29 4>` | Enable DC running (default on for new CVs) |
| DC | 102 | 0–100 | `<W 102 n>` | Top motor voltage, as % of track voltage (0 = 100%) |
| DC | 103 | 0–255 | `<W 103 n>` | Soft-start time to full voltage, in 0.1 s steps (default 1 s) |

CV 29 holds several settings, so add the bits together: 4 = DC on, 5 = DC on and reversed, 36 = DC on with a long address.

### Speed curve (DCC and Zero 1)

Three CVs set the speed curve: CV 2 (start), CV 6 (mid) and CV 5 (top). Zero 1 speeds 1–7 sit on the line from CV 2 to CV 6, and speeds 8–14 on the line from CV 6 to CV 5. The table is built at startup, so lift the loco off and replace it after a change. Keep CV 6 at or below CV 5.

| Goal | Commands | Result |
| --- | --- | --- |
| Slower low end, same top speed | `<W 6 30>` | Speeds 1–7 roughly halved; 14 unchanged |
| Everything slower | `<W 5 60>`, `<W 6 30>` | All steps at about 60% or less |
| Loco stalls at speed 1 after lowering CV 6 | `<W 2 n>`, n above 8 | Raises the start point |

Defaults: CV 2 = 8, CV 6 = 63, CV 5 = 100. DC mode ignores this curve; use CV 102 to cap DC speed.

## CVs added for Zero 1 and DC

These CVs are new in this firmware; the original RP2040-Decoder leaves them unused. Values left over from older firmware are handled safely, as shown in the last column.

| CV | Name | Default | Range and meaning | If the value is out of range |
| --- | --- | --- | --- | --- |
| 29 bit 0 | Direction reverse | 0 | 1 = reverse direction in DCC, Zero 1 and DC | — |
| 29 bit 2 | Analog DC enable | 1 (CV 29 = 4) | 1 = run on plain DC track; 0 = ignore DC | Old CVs with CV 29 = 0 leave DC off until set |
| 100 | Zero 1 loco number | 1 | 1–16, the number selected on the Zero 1 controller | Outside 1–16 → uses 1 |
| 101 | Zero 1 signal-loss timeout | 10 (1 s) | 1–254 in 0.1 s steps; 255 = keep running until power runs out | 0 → 1 s |
| 102 | DC top motor voltage | 0 (100%) | 1–100 = % of track voltage; caps top speed on DC | 0 or over 100 → 100% |
| 103 | DC soft start | 10 (1 s) | 1–255 in 0.1 s steps: time from 0 to full motor voltage | 0 → 1 s |
| 104 | Zero 1 edge direction | 0 (automatic) | 0 = automatic, 1 = falling edges, 2 = rising edges; set 1 or 2 only if automatic picks wrongly | Other values → automatic |
| 97 | DC start voltage | 7 V | Volts. The loco moves once the supply has stayed above this for 0.3 s, and stops 0.5 V below it | 0 → 7 V |
| 98 | DC full-speed voltage | 12 V | Volts. Supply voltage that gives top speed (speed step 126) | 0 → 12 V |
| 99 | DC mode type | 0 | 0 = speed controlled (speed curve, acceleration and back-EMF as on DCC); 1 = direct track voltage to the motor (CV 102 and 103 apply) | Other values → speed controlled |

On Zero 1 track F0 is switched on automatically, so lights mapped to F0 follow direction. In DC mode the loco reverses only after ramping to a stop, which takes about 0.25 s.

## Full CV reference

The defaults come from the firmware's `CV.h`. “Modes” shows where each CV has an effect: D = DCC, Z = Zero 1, A = analog DC. CVs not listed are unused.

| CV | Name | Default | Meaning | Modes |
| --- | --- | --- | --- | --- |
| 1 | Short address | 3 | 1–127 | D |
| 2 | V start (V\_min) | 8 | Speed-table start point | D Z |
| 3 | Acceleration rate | 0 | CV 3 × CV 175 ms per speed step (0 = instant) | D Z |
| 4 | Deceleration rate | 0 | CV 4 × CV 175 ms per speed step (0 = instant) | D Z |
| 5 | V max | 100 | Speed-table top point (×16) | D Z |
| 6 | V mid | 63 | Speed-table mid point (×16) | D Z |
| 7 | Version | 2 | Read-only | — |
| 8 | Manufacturer | 13 | Read-only (13 = DIY). Write 8 to reset all CVs | All |
| 9 | Motor PWM frequency | 150 | Hz = CV 9 × 100 + 10000 (default 25 kHz) | D Z A |
| 11 | Packet timeout | 255 | Seconds without DCC packets before stopping | D |
| 12 | Permitted operating modes | 4 | Informational | — |
| 17, 18 | Long address | 195, 232 | 14-bit long address (high, low) | D |
| 29 | Configuration | 4 | Bit 0 reverse, bit 2 analog DC, bit 5 long address | D Z A |
| 31, 32 | Extended CV pointer | 16, 0 | Pointer for CVs above 256 | D |
| 47 | Feed-forward factor | 230 | k\_ff = CV 47 / 255 (90%) | D Z |
| 48 | PID filter time constant | 10 | ms | D Z |
| 49 | PID sampling time | 5 | ms | D Z |
| 50 | PID I factor | 25 | CV 50 / 10 (2.5) | D Z |
| 51 | PID D factor | 50 | CV 51 / 10000 (0.005) | D Z |
| 52, 53 | PID integral limits | 100, 100 | ± CV × 10 | D Z |
| 54–59 | k\_p at x0, x1, x2 | 2000, 250, 150 | 16-bit pairs (high, low), ÷100 → 20, 2.5, 1.5 | D Z |
| 60 | x1 shift | 13 | % = CV 60 / 255 | D Z |
| 61 | Back-EMF measurement iterations | 100 | Samples per measurement | D Z |
| 62 | Back-EMF measurement delay | 100 | µs before sampling | D Z |
| 63, 64 | Back-EMF sample cut-offs | 15, 15 | Lowest / highest samples discarded | D Z |
| 65 | Factory flag | 0 | Over 0 = flash in factory state (triggers a reset to defaults) | — |
| 100–103 | Zero 1 and DC settings | see above | See “CVs added for Zero 1 and DC” | Z A |
| 105, 106 | User data | 0 | Free for your own notes | — |
| 107, 108 | DIY manufacturer ID | 1, 11 | Read-only | — |
| 109 | Decoder ID | 3 | Board ID (3 = OpenDec02 build) | — |
| 112–115 | GPIO PWM enable | 0 | Bit per GPIO: 112 = GPIO 24–31 … 115 = GPIO 0–7 | All |
| 116–171 | PWM slice settings | 0 | Per slice 0–7: wrap (2 bytes), clock divider, channel A and B levels | All |
| 172 | ADC offset | 255 | 255 = measure the offset at the next startup | D Z |
| 173 | ADC offset cycles | 127 | Samples for that measurement | D Z |
| 174 | Motor PWM clock divider | 1 | Extra divider for the motor PWM | D Z A |
| 175 | Speed helper delay | 7 | ms; scales CV 3 and CV 4 | D Z |
| 257–512 | Function mapping | 0 | 8 CVs per function: F*n* forward = 257 + 8*n* … +3, reverse = 261 + 8*n* … +3 | All |

Function mapping: each 4-CV group is a 32-bit GPIO mask, byte 3 first (GPIO 31–24, then 23–16, 15–8, 7–0). A set bit turns that GPIO on while the function is active in that direction. The OpenDec02 aux outputs are on GPIO 23–26 and the logic pads on GPIO 0–5. The pad-to-GPIO order for AUX 0–3 is still to be confirmed on the board.

## Programming and flashing

### Setting CVs with DCC-EX

- **Fit a motor (or a 100–150 Ω, 2 W resistor) across A/B.** The decoder acknowledges by pulsing motor current. Without a load every read and write returns -1, even when the write worked.
- **Inrush:** the decoder's input capacitor can draw about 3 A at power-up, which trips the programming track (`TRACK B ALERT`). Send `<D PROGBOOST>` first, especially with a stay-alive fitted.
- **Boot time:** the decoder needs about 0.2 s to start. If reads fail, power the track first with `<1 PROG>`, wait 2 s, then read.
- Reads: `<R>` for the address, `<R cv>` for a CV. Writes: `<W cv value>`. `<D ACK ON>` shows the current DCC-EX sees.

### Setting CVs from a Zero 1 controller (Accessory 91)

On real Zero 1, CVs are set with key presses, using the same digit entry as ZeroDCC's Acc 92. Use a programming track that is the only live track: a changeover switch sends the controller output to either the main layout or the programming siding, so point modules on the main never see the keys.

| Step | Keys | Loco response |
| --- | --- | --- |
| Start | `91->` | — |
| Loco number | digits `n<-` (keys 1–10, 10 = 0), then any key `->` | 1 beep. Loco 0 = whichever loco is on the track |
| CV number | digits `n<-`, then any key `->` | 1 beep |
| Value | digits `n<-`, then any key `->` | 3 beeps = written; 1 long beep = rejected |
| Read instead | any key `->` with no digits at the value step | The value's digits as groups of beeps (10 beeps = 0), with a pause between digits |
| Next CV | carries on at the CV number step | — |
| End | `91<-` (or 60 s without a key) | — |

A beep is the motor humming for 0.2 s (driven back and forth quickly, so the loco does not move), loud enough to hear through the body. CV 96 sets its strength in % of full motor voltage (default 80; 0 = 80).

Example, setting CV 3 to 20 and CV 6 to 30: `91->`, `10<- ->` (loco 0), `3<- ->`, `2<- 10<- ->`, `6<- ->`, `3<- 10<- ->`, `91<-`.

The decoder must be in Zero 1 mode (on Zero 1 track for a second or so) and the loco stopped. Only the addressed decoder writes or responds, apart from an invalid loco number, which makes every listening loco buzz. `91->` at any point starts again from the loco number. Writing 8 to CV 8 resets all CVs; writing 7 to CV 7 re-measures the ADC offset. Speed-curve and PWM CVs take effect after the next power-up, so lift the loco off and replace it.

### Flashing over SWD

The OpenDec02 V2.0 has no USB, so flash it through the debug connector using a Pico 2 running Raspberry Pi's `debugprobe_on_pico2.uf2`.

| Debug connector pin | Signal | Pico 2 |
| --- | --- | --- |
| 1 (towards board centre) | GND | GND |
| 2 | SWDIO | GP3 (pin 5) |
| 3 | SWCLK | GP2 (pin 4) |
| 4 (board edge) | TXD, debug UART | GP5 (pin 7) |
| +3V3 pad | Power for flashing only | 3V3 OUT (pin 36) |

1. Install OpenOCD (`brew install open-ocd` on a Mac with Homebrew, or the xPack OpenOCD build for older Macs, Windows and Linux).
2. Check the connection: `openocd -f interface/cmsis-dap.cfg -f target/rp2040.cfg -c "adapter speed 1000" -c "init; exit"`. Look for “target has 4 breakpoints”.
3. Flash: `openocd -f interface/cmsis-dap.cfg -f target/rp2040.cfg -c "adapter speed 5000" -c "program <file>.elf verify exit"`. Look for “Verified OK”.
4. Power-cycle by removing and replacing the 3.3 V wire. Do not use OpenOCD's `reset run`: on 0.12.0 it can leave the RP2040 locked up.

### Debug log

Open the Pico 2's serial port in the **Arduino IDE Serial Monitor at 115200**. The macOS `screen` command showed garbage. Never connect the Pico's 3.3 V while the decoder is on track power. Keep the Pico disconnected on the DCC-EX layout if the command station shares the same laptop, because track current can flow through the USB grounds.

## Hardware notes and open items

### OpenDec02 V2.0 pin map

| Function | GPIO |
| --- | --- |
| Track signal input | 20 |
| Motor A / B | 22 (forward), 21 (reverse) |
| Back-EMF ADC | 28, 29 |
| Aux outputs (transistor) | 23–26 |
| Logic outputs (GPIO pads 0–5) | 0–5 |
| LED | 15 |
| Debug UART TX | 12 |

The crystal is 12 MHz and needs the longer start-up delay; the flash is an 8 MB W25Q64JV, erased by OpenOCD in 64 KB blocks. CVs are stored in the last 4 KB of flash.

### Stay-alive

Fit it across the **V+ and GND pads**, which carry the rectified track supply, never across the track pads. Use a 100 Ω charging resistor with a diode across it (stripe towards V+): a 1N4004, SS14 or 1N5819, not a 1N914.

| Capacitor | Run-through, motor running |
| --- | --- |
| 220 µF | A few ms; helps hold the decoder up between pulses on pulsed DC |
| 1000–2200 µF, 25 V or more | 50–100 ms |
| 3 × 0.33 F 5.5 V supercaps in series (4 if V+ is over 15 V) | A few seconds |
| 2 × 2200 µF 25 V low-ESR electrolytics in parallel (4400 µF) — tested 12 Nov 2026 | About 100–200 ms; Zero 1 smooth even at speed 1, DCC smooth. Charges in about 2 s through 100 Ω |

The same circuit works on Zero 1, DCC and DC. Set CV 101 to match a large stay-alive.

In parallel, both + leads go to the resistor and diode and both − leads to GND; one resistor and one diode serve both capacitors. The tested 4400 µF pair works well but is bulky, so the next step is finding the smallest reliable size. Try one 2200 µF, then 1000 µF, on the worst section of track at Zero 1 speed 1, and keep the smallest that runs without a stutter.

### Open items

- [ ] DC mode: confirm smooth running on the rolling road with v7, the stay-alive, and a regulated 12 V supply
- [ ] DC mode: identify the DC controller type (smooth, pulsed or PWM) from the log's “input low %”
- [ ] Confirm which AUX pad is which GPIO (23–26) and map the lights
- [ ] Measure Zero 1 track peak voltage and confirm it is under the 24 V input limit
- [ ] Zero 1 functions: decide on Acc 98/99 key sequences (same as Zero DCC) for lights; check that the Zero DCC relay does not block these frames from the track
- [ ] Check whether Zero 1 loco-frame bits 1–2 and 25–33 are always 0 on the Hornby controller
- [ ] Stay-alive: find the smallest reliable capacitor (4400 µF works; try 2200 µF and 1000 µF)
- [ ] Zero 1 with v8: confirm the loco runs both ways round on the track
- [ ] Tune CV 5 and CV 6 so Zero 1 speed 1 is a realistic crawl
