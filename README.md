# Mini motor test stand

A DIY thrust stand for tiny FPV motors (0802, 0803, 1S whoops). An ESP32-C3 reads a load cell (thrust), an INA226 (voltage, current, power) and the ESC's bidirectional DShot telemetry (RPM). A PC program shows live values, runs one-button throttle sweeps and compares tests.

The firmware and tools are open source (GPL-3.0). Everything on the stand is off the shelf.

[![Animation: the parts fly in and the stand assembles](docs/assembly.gif)](docs/assembly.mp4)

![The viewer: dark window, eight live readout tiles, thrust and speed plots, controls on the left](docs/viewer.png)

**Flash the firmware from your browser:** <https://zhuxiazx-max.github.io/motor-test-stand/>

![The built stand: motor and prop on the 1 kg load cell, HAKRC ESC on top, everything else inside the printed enclosure](docs/photo_side.jpg)

<table>
<tr>
<td><img src="docs/photo_top.jpg" alt="Top view: motor on the load cell, ESC, INA226 and the signal and power connectors"></td>
<td><img src="docs/photo_front.jpg" alt="Rear view: ESC connectors and the USB-C port in the enclosure"></td>
</tr>
<tr>
<td><img src="docs/photo_loadcell.jpg" alt="Close-up: printed motor mount bolted to the 1 kg load cell"></td>
<td><img src="docs/render_angle.jpg" alt="Render of the stand from above"></td>
</tr>
</table>

The motor sits on a printed mount bolted to the free end of the 1 kg load cell bar. The other end of the bar is fixed to the 3D-printed enclosure. The ESP32-C3 (its USB-C port is the opening at the back) and the HX711 are inside it, and the ESC and the INA226 sit on top. All four boards are fixed with VHB double-sided tape, which keeps the build fast and flexible. See the [exploded view](#mechanical-parts-and-drawings).

More views: [render from above](docs/render_top.jpg), [render from the side](docs/render_side.jpg), [exploded view](docs/stand_exploded.jpg).

## What it measures

| Quantity | How |
|---|---|
| Thrust (g) | bar load cell + HX711 |
| RPM | bidirectional DShot (the ESC answers on the signal wire) |
| Voltage, current, power | INA226 with a 10 mohm shunt, in series with the battery |
| Efficiency (g/W) | computed |

A test steps the throttle (default 10 to 60 percent, steps of 10, 4 s each), skips the first 1.5 s of every step, subtracts the zero thrust, and saves a JSON and a PNG in `tools/tests/`.

## Parts

- ESP32-C3 SuperMini (flashed over its USB port)
- Load cell (bar type, 1 kg) and an HX711 board
- INA226 module with a 10 mohm shunt (the code searches I2C addresses 0x40 to 0x4F)
- An ESC with firmware that supports **bidirectional DShot** (see below), 1S battery
- The motor and propeller you want to test, a prop guard

### Bigger motors, more cells

- **2S or more:** the stand itself stays the same. Pair it with an ESC rated for the battery voltage (and the motor's current). Run `vscale` against a multimeter again at the new voltage, and keep the ESC's battery pads off the ESP32.
- **Very powerful motors:** swap the load cell for a bigger one (for example 3 to 5 kg, same HX711 board), re-do **Tare** and **Cal** with a known weight, and keep the thrust-to-cell lever ratio in mind.
- **Current range:** an INA226 with a 10 mohm shunt reads up to about 8 A. Above that, use a lower-value shunt and set it with `shunt <mohm>`. The overcurrent trip (`ilimit`, default 7 A) and the 30 percent throttle cap (`max`) are conservative defaults, raise them deliberately.

### ESC firmware: bidirectional DShot is required for RPM

The RPM reading comes from bidirectional DShot, so the ESC firmware has to support it. Not every ESC does out of the box:

- **BLHeli_S hardware:** flash **Bluejay**. Stock BLHeli_S firmware does not support bidirectional DShot. I tested with Bluejay 0.17 on a HAKRC 10Ax4.
- **BLHeli_32:** needs version 32.7 or newer.
- **AM32:** supports it in recent versions (not tested here).
- **ESC with DShot but no bidirectional support:** the motor can still be driven with plain DShot (`bidir 0`), but RPM stays at 0. Thrust, current and power still work.

Check it in the viewer: the Telemetry tile should read close to 100 % with the motor stopped. After flashing or changing the ESC firmware, power-cycle the ESC (unplug and replug the battery).

### Mechanical parts and drawings

The whole stand is modelled in SolidWorks. The drawing sheet is in [cad/assembly_drawing.pdf](cad/assembly_drawing.pdf).

The assembly animation is at the top of this page ([full video](docs/assembly.mp4)).

**Exploded view** (numbers match the parts list):

![Exploded view of the stand, parts numbered 1 to 16](docs/cad_exploded_view.png)

**Parts list:**

| # | Part | Qty |
|---|---|---|
| 1 | Load cell, 1 kg, 80 x 12.7 mm bar | 1 |
| 2 | Button-head screw M5 x 10 mm (ISO 7380) | 2 |
| 3 | Motor (modelled: 0802, 25000KV) | 1 |
| 4 | Motor connector (printed motor mount) | 1 |
| 5 | M4 screw | 2 |
| 6 | M1.4 screw | 3 |
| 7 | ESP32-C3 SuperMini | 1 |
| 8 | HAKRC 10Ax4 ESC | 1 |
| 9 | INA226 module, 27 x 20 mm | 1 |
| 10 | VHB double-sided tape | 1 |
| 11 | Enclosure (3D printed, `cad/enclosure.stl`) | 1 |
| 12, 13, 14 | VHB double-sided tape (three more pieces) | 3 |
| 15 | HX711 board | 1 |
| 16 | Propeller, 2 inch, 3 blades | 1 |

![The parts list exactly as it is on the drawing](docs/cad_bom.png)

**Drawing views** (side and top, in millimetres): 100.6 long, 41.9 wide, 65.78 high with the motor and propeller.

![Side and top views with the main dimensions](docs/cad_drawing_views.png)

### 3D printing the enclosure

For speed and flexibility the boards are fixed with VHB double-sided tape, with no screws or standoffs. If you use different hardware (a different ESC, for example), you are welcome to design your own enclosure. The STL here is the one I used, and the drawing above has the dimensions to start from.

The enclosure is [`cad/enclosure.stl`](cad/enclosure.stl) ([direct download](https://github.com/zhuxiazx-max/motor-test-stand/raw/main/cad/enclosure.stl)). The motor mount (item 4 in the parts list, the white part in the photos) is a separate printed part, and its file is not in this repo yet. If you print at PCBWay, upload the STL from here.

### Where to get the boards

- ESP32-C3 SuperMini: [PCBWay store](https://www.pcbway.com/project/gifts_detail/ESP32_C3_SuperMini_Development_Board_with_4MB_Flash_memory_with_pin_headers_alr_6e8629d8.html)
- HX711 amplifier: [PCBWay store](https://www.pcbway.com/project/gifts_detail/HX711_module_24_bit_precision_AD_module_pressure_sensor.html)
- The INA226 module, the load cell and the ESC are not in the PCBWay store (checked when this was written), buy them elsewhere.
- The enclosure in `cad/` can be 3D printed, for example at [PCBWay](https://www.pcbway.com/rapid-prototyping/3d-printing/).

**AliExpress links** (the parts I used or tested; these are affiliate links, so I may earn a small commission if you buy through them, at no extra cost to you):

| Part | Link |
|---|---|
| INA226 module | [AliExpress](https://s.click.aliexpress.com/e/_c3Dm0v76) |
| Load cells and HX711 | [AliExpress](https://s.click.aliexpress.com/e/_c2QajHqC) |
| ESP32-C3 SuperMini | [AliExpress](https://s.click.aliexpress.com/e/_c3jzBNNe) |
| Motor 0803II 25000KV | [AliExpress](https://s.click.aliexpress.com/e/_c3vC5wZE) |
| Motor 0802II 27000KV | [AliExpress](https://s.click.aliexpress.com/e/_c4l0AR1A) |

Check the listing before you order: pick the 1 kg bar load cell (80 x 12.7 mm) and the INA226 board with the 10 mohm shunt, as in the parts list.

## Wiring

![Wiring: battery, INA226, ESC, motor, ESP32-C3, HX711 and load cell](docs/wiring.png)

| ESP32-C3 | Connects to |
|---|---|
| GPIO4 | ESC motor signal pad (DShot, also carries the ESC's reply) |
| GPIO5 | HX711 DT |
| GPIO6 | HX711 SCK |
| GPIO7 | INA226 SDA |
| GPIO10 | INA226 SCL |
| 3V3, GND | HX711 and INA226 supply, plus the ESC's signal ground |
| GPIO9 (BOOT button) | emergency stop |

- The INA226 goes in series with the battery's positive lead: VIN+ to the battery, VIN- to the ESC.
- The ESP32 is powered by USB only. **Never connect the ESC's VBAT, 5 V or 10 V pins to the board.** Common ground only.
- Optional: wire GPIO0 to GPIO3 to the signal line. They add pull-ups that helped one ESC arm. Harmless if unwired.
- The ESC must be power-cycled after changing `bidir` or `dshot` modes.

## Flash the firmware

1. **Browser (easiest):** open the page above in Chrome or Edge, click *Connect and install*. If the port does not show up, hold BOOT while plugging in the USB cable.
2. **esptool:** `python -m esptool --chip esp32c3 write-flash 0x0 docs/motor_stand_full.bin`
3. **From source (ESP-IDF 6.0.x):**
   ```
   idf.py set-target esp32c3
   idf.py -p COMxx build flash
   ```

Close anything else that holds the port first.

**After flashing, calibrate the load cell.** Flashing (especially with "erase") wipes the saved tare and calibration, so thrust reads 0 g until you press **Tare** (nothing on the cell) and **Cal** (a known weight in grams) in the viewer. The `raw` value should change when you press on the cell. If it stays frozen, check the HX711 wiring.

## PC viewer

You need Python 3.10 or newer from [python.org](https://www.python.org/downloads/). On Windows tick **Add python.exe to PATH** in the installer (Tkinter is included). The tools need three packages, listed in `requirements.txt`. From the repository folder:

```
python -m pip install -r requirements.txt
python tools/viewer.py
```

- Use `python -m pip`, not plain `pip`: on Windows, `pip` can belong to a different Python than `python`.
- The package is **pyserial**. Do not install the unrelated package called `serial`: it installs without an error but breaks `import serial`. If you did, run `python -m pip uninstall serial` and then install `pyserial` again.
- If the install fails with a long build error on a very new Python (for example 3.14), install Python 3.12 or 3.13 and use that.
- On Linux also install Tkinter: `sudo apt install python3-tk`.
- "Could not open port" or "access denied": another program holds the port (a serial monitor, the ESP-IDF monitor, another viewer, the ESC configurator). Close it.

The viewer finds the ESP32-C3 on its own. If several boards are plugged in (or none), a small window lets you choose or wait. You can still pass a port by hand: `python tools/viewer.py COM5`.

**The interface in a few words** (screenshot at the top of this page): a dark window with eight live tiles on top (thrust, rpm, throttle, volts, amps, watts, g/W, telemetry), two scrolling plots, and a left column with a big STOP button, throttle slider, Tare/Cal, limits and the test buttons. A scrollable box at the bottom shows the board's messages.

- STOP button or the space bar stops the motor at once. The BOOT button on the board does the same. The viewer sends a heartbeat five times a second, and the firmware ramps the throttle to zero if it goes quiet for 1.5 s.
- **Tare** with nothing on the cell. **Cal** with a known weight in grams.
- Set the pole count (`POLES` at the top of `viewer.py`, default 12 magnets) for your motor, or RPM will be wrong.
- The throttle cap is 30 percent until a test raises it to the test's top value. The overcurrent trip defaults to 7 A (`ilimit <A>`).
- **Run test** runs the fixed profile and saves the result. **Compare** (`tools/compare.py`) overlays saved tests.

Serial commands (115200 baud, `h` prints the list): `t <pct>`, `s`, `sweep <from> <to> <step> <hold_ms>`, `tare`, `cal <g>`, `p <poles>`, `shunt <mohm>`, `ilimit <A>`, `max <pct>`, `dshot 300|600`, `bidir 0..3`, `ina`, `vscale <f>`.

## Safety

- Props off for the first tests. Use a prop guard, and keep your hands and face away from the line of the propeller.
- The first run should be at a low throttle cap with the motor unloaded.
- A 1S LiPo can deliver far more current than any wire here should carry. Use a fuse or a protected battery if you can.

## Calibrating the numbers

- **Voltage:** `vscale` corrects the INA226's gain (default 0.945 was fitted to one module and a multimeter). Check yours against a multimeter and set it with `vscale <f>`.
- **Current:** set the shunt value with `shunt <mohm>` (10 for the common R010 module).
- **KV from a bare motor** (`tools/kv_test.py`) is not a real KV: the ESC adds a start-up boost and tops out around 80,000 rpm on these motors, so RPM divided by (volts times throttle) falls with throttle. Use the thrust, current and efficiency results.

## ESC settings through the stand

The firmware also speaks MSP and the BLHeli 4-way protocol on the USB port, so a WebSerial ESC configurator can read the ESC through the stand (signal pad GPIO4, BLHeli_S / Bluejay with the SiLabs bootloader only). It reads reliably. Writing settings through it has been flaky in testing: read back and check every write.

## Layout

```
main/            stand firmware (ESP-IDF, C)
hx711_test/      standalone load cell test firmware
tools/           viewer.py, compare.py, kv_test.py, plot_run.py
tools/tests/     example results (0802 and 0803 motors, Gemfan props)
cad/             enclosure (STL, 3D print), assembly drawing (PDF)
docs/            web flasher page, photos, renders, drawings, assembly animation, wiring picture, prebuilt firmware image
```

## Example results

1S, Gemfan 45 mm two-blade, 50 percent throttle: 0802II 27000KV makes 31.4 g from 20.2 W, 0803II 25000KV makes 36.4 g from 21.8 W. More in `tools/tests/`. The 0803 runs with two- and three-blade props stop at 50 percent and were on a slightly fuller battery.

## License and credits

- Firmware and tools (`main/`, `hx711_test/`, `tools/`): GPL-3.0, see `LICENSE` and `CREDITS.md` (the ESC passthrough follows Betaflight's `serial_4way`).
- Enclosure, drawings and pictures (`cad/`, `docs/*.jpg`, `docs/*.png`, `docs/assembly.*`): CC BY-SA 4.0, see `cad/LICENSE.md`. The 3D models of the bought parts in the drawing (ESC, boards, load cell, motor, prop) are simplified stand-ins, not the manufacturers' files.
