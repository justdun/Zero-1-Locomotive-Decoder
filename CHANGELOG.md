# Changelog

Changes in this fork, on top of gab-k/RP2040-Decoder at commit `efe4c32` ("Update README", Feb 2026). Each firmware version below is one commit on the `zero1-support` branch.

## v12 (29 Dec 2026): first GitHub release
- Same features as v11. The source was rebuilt from the v1–v11 change history for publishing.
- If CV 97 or CV 98 is 0, DC speed mode now uses 7 V and 12 V, as the tech note says.
- Adds a README, this changelog, the tech note (`docs/zero1/TECH-NOTE.md`) and a GitHub Actions build for the OpenDec02.

## v11 (13 Nov 2026)
- Accessory 91 feedback is now an audible motor hum ("beeps") instead of faint nudges. The motor is driven back and forth at 125 Hz, so the loco doesn't move.
- CV 96 sets the beep strength in % of full motor voltage (default 80).

## v10 (12 Nov 2026)
- Read and write CVs from a Zero 1 controller with Accessory 91. The decoder answers with motor feedback.
- Accessory key presses are decoded from Zero 1 accessory frames. Repeats of the same key are filtered out.

## v9 (12 Nov 2026)
- DC speed mode (CV 99 = 0, the default). The measured track voltage sets a speed step through the normal motor controller. The loco waits for the voltage to stay above CV 97 for 0.3 s, then starts at step 1. CV 98 sets the voltage for full speed.
- CV 99 = 1 keeps the earlier direct drive.

## v8 (12 Nov 2026)
- Zero 1 frames are decoded from both rising and falling edges, and whichever stream gives more frames is used. The loco now works either way round on the track.
- CV 104 can fix the edge direction (0 = automatic).
- DC detection ignores fast-switching signals that haven't been decoded yet.

## v7 (7 Nov 2026)
- DC soft start is adjustable with CV 103 (0.1 s steps, default 1 s). The ramp down for stopping and reversing is fast.

## v6 (7 Nov 2026)
- DC is now detected when there are no valid DCC packets or Zero 1 frames for 120 ms, rather than when there are no edges. Polarity comes from the input duty, so pulsed and PWM DC controllers work.
- The startup LED blink is shorter (60 ms).

## v5 (7 Nov 2026)
- Analog DC mode added. It is enabled with CV 29 bit 2 (on by default), and CV 102 caps the motor voltage.

## v4 (6 Nov 2026)
- The Zero 1 signal-loss timeout is adjustable with CV 101 (0.1 s steps; 255 = never stop), for use with stay-alives.

## v3 (6 Nov 2026)
- OpenDec02: longer crystal start-up delay (`PICO_XOSC_STARTUP_DELAY_MULTIPLIER 64`).
- If CV 100 is out of range, the decoder uses Zero 1 loco 1.
- CV 1 and CV 100 are printed at startup.

## v2 (6 Nov 2026)
- Board support for the iLabs OpenDec02 V2.0.
- LOGLEVEL and stdio options can be set from the CMake command line.
- The Zero 1 frame log only prints frames that changed.

## v1 (1 Nov 2026)
- Hornby Zero 1 track signal decoding, with automatic DCC or Zero 1 detection at power-up.
- CV 100 sets the Zero 1 loco number.
