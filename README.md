# MPPT Tester

I-V curve tracer / MPPT tester for small solar modules (up to ~20 W).

An N-MOSFET (D70N02L) in linear mode is the load. A MCP4725 DAC ramps its gate, and an INA228 measures voltage and current at every step. An optional PT100 with a MAX31865 reports the module temperature. The PC tool evaluates the sweep: Vmpp, Impp, Pmpp, Isc, Voc, fill factor, k, and up/down hysteresis.

![Schematic](schematic/mppt-tester-schematic.png)

## Hardware

| Part | Purpose |
|---|---|
| Raspberry Pi Pico (also builds for Uno/Nano, ESP32) | MCU |
| INA228 breakout, 10..15 mΩ shunt in the plus line | V/I measurement (I2C 0x40) |
| MCP4725 breakout | gate DAC (I2C, `DAC_ADDR`) |
| D70N02L dual MOSFET module with gate resistor network | load |
| PT100 + MAX31865 module | module temperature |

Pins and calibration values are documented in the header and config block of `src/main.cpp`.

**First-time setup:** send `z` once to program the MCP4725 EEPROM to 0. Otherwise the gate powers up half open.

**Current calibration:** connect a lab supply in constant-current mode (low voltage, limit ≤ 2 A) in place of the module, with an ammeter in series. Run `python3 mppt_tracer/mppt_tracer.py --port /dev/ttyACM0 --load` and compare the raw current with the meter, then set `CAL_I_GAIN`/`CAL_I_OFS`. The load switches off on Ctrl+C, after 60 s, or above 2.2 A. Never connect a battery or a supply without current limit.

## Firmware

```
pio run -t upload
pio device monitor        # 250000 baud; s = measure, v = read V/I/T, z = DAC EEPROM to 0, i = ident + I2C scan
```

## PC tool

```
python3 -m venv .venv && source .venv/bin/activate
pip install -r mppt_tracer/requirements.txt
python3 mppt_tracer/mppt_tracer.py --port /dev/ttyACM0 --runs 3
python3 mppt_tracer/mppt_tracer.py --replay mppt_YYYYMMDD_HHMMSS.log --no-plot   # offline, no hardware
```

Each run writes `mppt_<timestamp>.log` (raw capture), `_raw.csv`, `_summary.csv` and a plot. Use `--help` for all options.

Tests: `python3 mppt_tracer/test_evaluate.py`

## License

[MIT](LICENSE)
