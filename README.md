# Mini motor test stand

A DIY thrust stand for tiny FPV motors (0802, 0803, 1S whoops). An ESP32-C3 reads a load cell (thrust), an INA226 (voltage, current, power) and the ESC's bidirectional DShot telemetry (RPM). A PC program shows live values, runs one-button throttle sweeps and compares tests.

The firmware and tools are open source (GPL-3.0). Everything on the stand is off the shelf.

**Flash the firmware from your browser:** <https://zhuxiazx-max.github.io/motor-test-stand/>

![The stand: motor on the load cell bar, HX711, INA226 and the ESP32-C3 in a 3D-printed enclosure](docs/stand.jpg)

Exploded view of the parts: [docs/stand_exploded.jpg](docs/stand_exploded.jpg).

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
- A BLHeli_S / Bluejay ESC that supports bidirectional DShot, 1S battery
- The motor and propeller you want to test, a prop guard

### Bigger motors, more cells

- **2S or more:** the stand itself stays the same. Pair it with an ESC rated for the battery voltage (and the motor's current). Run `vscale` against a multimeter again at the new voltage, and keep the ESC's battery pads off the ESP32.
- **Very powerful motors:** swap the load cell for a bigger one (for example 3 to 5 kg, same HX711 board), re-do **Tare** and **Cal** with a known weight, and keep the thrust-to-cell lever ratio in mind.
- **Current range:** an INA226 with a 10 mohm shunt reads up to about 8 A. Above that, use a lower-value shunt and set it with `shunt <mohm>`. The overcurrent trip (`ilimit`, default 7 A) and the 30 percent throttle cap (`max`) are conservative defaults, raise them deliberately.

### Where to get the boards

- ESP32-C3 SuperMini: [PCBWay store](https://www.pcbway.com/project/gifts_detail/ESP32_C3_SuperMini_Development_Board_with_4MB_Flash_memory_with_pin_headers_alr_6e8629d8.html)
- HX711 amplifier: [PCBWay store](https://www.pcbway.com/project/gifts_detail/HX711_module_24_bit_precision_AD_module_pressure_sensor.html)
- The INA226 module, the load cell and the ESC are not in the PCBWay store (checked when this was written), buy them elsewhere.
- The enclosure in `cad/` can be 3D printed, for example at [PCBWay](https://www.pcbway.com/rapid-prototyping/3d-printing/).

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
cad/             enclosure (STL, 3D print)
docs/            web flasher page, wiring picture, prebuilt firmware image
```

## Example results

1S, Gemfan 45 mm two-blade, 50 percent throttle: 0802II 27000KV makes 31.4 g from 20.2 W, 0803II 25000KV makes 36.4 g from 21.8 W. More in `tools/tests/`. The 0803 runs with two- and three-blade props stop at 50 percent and were on a slightly fuller battery.

## License and credits

- Firmware and tools (`main/`, `hx711_test/`, `tools/`): GPL-3.0, see `LICENSE` and `CREDITS.md` (the ESC passthrough follows Betaflight's `serial_4way`).
- Enclosure and pictures (`cad/`, `docs/*.jpg`, `docs/wiring.png`): CC BY-SA 4.0, see `cad/LICENSE.md`.
