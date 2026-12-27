# License and credits

This project is released under the **GNU General Public License v3.0** (see `LICENSE`).

## Why GPL-3.0

The ESC passthrough in `main/main.c` (the MSP v1 and BLHeli 4-way interface, and the BLHeli_S / Bluejay bootloader sequence) follows
Betaflight's `serial_4way`, which is GPL-3.0, as ported in
[blheli_passthrough by fluxin](https://codeberg.org/fluxin/blheli_passthrough). That repository has no license file of its own and
says its 4-way and bootloader code is adapted from Betaflight, ArduPilot and madflight, which are GPL projects. Code derived from them
has to stay GPL, so the whole firmware is GPL-3.0.

## Credits

- Betaflight (`serial_4way`, MSP): https://github.com/betaflight/betaflight
- blheli_passthrough by fluxin: https://codeberg.org/fluxin/blheli_passthrough
- Bluejay ESC firmware (the ESC this stand was developed against): https://github.com/bird-sanctuary/bluejay
- ESP-IDF (Apache-2.0, linked, not modified): https://github.com/espressif/esp-idf

## Not covered

Photos, plots and the video itself are not part of this license unless a file says so.

## Suggested header for each source file

```c
/* SPDX-License-Identifier: GPL-3.0-or-later */
```
