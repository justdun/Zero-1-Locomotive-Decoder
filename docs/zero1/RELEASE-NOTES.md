Firmware for the iLabs OpenDec02 V2.0 (RP2040) loco decoder. It runs on Hornby Zero 1, DCC and plain DC track, and picks the mode by itself at every power-up.

**Files**
- `OpenDec02-Zero1-DC-<version>.elf` is the normal build.
- `OpenDec02-Zero1-DC-debug-uart-<version>.elf` is the same firmware with a startup and Zero 1/DC log on the debug UART (GPIO 12, 115200 baud).

**Flash over SWD** with a Pico 2 running `debugprobe_on_pico2.uf2`:

```
openocd -f interface/cmsis-dap.cfg -f target/rp2040.cfg -c "adapter speed 5000" -c "program OpenDec02-Zero1-DC-<version>.elf verify exit"
```

Then power-cycle the decoder. Your CVs are kept, because flashing doesn't touch the last 4 KB of flash where they are stored.

See `CHANGELOG.md` in the repository for what changed, and `docs/zero1/TECH-NOTE.md` for the CVs, Accessory 91 programming and wiring.
