# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

MPPT tester / I-V curve tracer for small solar modules (up to ~20 W). Two parts that only talk over a serial text protocol:

- `src/main.cpp` — Arduino-framework firmware. An N-MOSFET (D70N02L) in linear mode is the load; a MCP4725 DAC drives its gate step by step while an INA228 (raw register access over I2C, no library) measures V/I at each step. Optional PT100 via MAX31865 (SPI) for module temperature.
- `mppt_tracer/mppt_tracer.py` — PC side: sends `s`, logs the raw serial stream to `.log`, parses it, computes Vmpp/Impp/Pmpp/Isc/FF/k, writes `_raw.csv` + `_summary.csv`, plots.

## Commands

Firmware (PlatformIO, only env is `pico`; Earle Philhower's arduino-pico core via the maxgerhardt platform fork and `board_build.core = earlephilhower` — not the official Mbed-based `raspberrypi` platform):

```
pio run                      # build
pio run -t upload            # flash
pio device monitor           # serial console (250000 baud); type s / v / l / o / z / i
```

PC tool (deps in `mppt_tracer/requirements.txt`; use a venv: `python3 -m venv .venv && source .venv/bin/activate && pip install -r mppt_tracer/requirements.txt`):

```
python3 mppt_tracer/mppt_tracer.py --port /dev/ttyACM0 --runs 3
python3 mppt_tracer/mppt_tracer.py --replay mppt_YYYYMMDD_HHMMSS.log --no-plot   # offline re-evaluation, no hardware
```

`--replay` on a saved log tests evaluation changes without hardware. `python3 mppt_tracer/test_evaluate.py` checks `evaluate()` against a single-diode model (pytest also works); there are no firmware tests (`test/` is the PlatformIO stub).

## Serial protocol (contract between the two files)

Commands, 250000 baud: `s` measure, `v` read V/I/T, load off unless `l` is active (reply `V,<v>,I,<a>,T,<°C>,VR,<v>,IR,<a>,TR,<°C>`: calibrated then raw; used by `--read`), `l` DAC full-scale for current calibration (reply `OK,load on`; firmware switches off after 60 s or above 2.2 A with an `OK,load off: ...`/`ERR,load off: ...` line; used by `--load`), `o` load off, `z` program MCP4725 EEPROM to 0 (replies `ERR,MCP4725 no ACK at DAC_ADDR` if the chip doesn't answer), `i` ident followed by an I2C bus scan (`I2C,0x<addr>` per device found).

Reply to `s`: `BEGIN`, `T,<°C|nan>`, `VOC,<V>`, then `U,<code>,<V>,<A>` rows (sweep up, Voc→Isc), `D,...` rows (sweep down), `END` — or a single `ERR,...` line instead (e.g. `ERR,I2C read failed at code <n>` after 3 failed reads at that DAC code). Changing the format means changing `printRow`/`runMeasurement` in firmware and `parse_log` in Python together. `parse_log` discards a run with < 5 `U` or < 5 `D` points.

## Firmware design constraints

- Must stay portable to Arduino Uno/Nano (2 KB RAM), Pico and ESP32: no sample buffer — every point is printed as soon as it is measured. Keep strings in `F()`.
- Sweep uses adaptive step size (`adaptStep`): coarse steps until current exceeds `I_ACTIVE_A`, then halve/double based on ΔV/ΔI thresholds. Down-sweep reuses the active code range found by the up-sweep; up/down Pmpp difference is reported as hysteresis.
- Safety: the DAC is always set to 0 on boot and after every measurement; the only path that holds the load on is `l`, supervised by `superviseLoad()`. On RP2040 a 1 s watchdog (`WDT_FEED()`, fed per sweep point and in `loop`) resets a hung MCU; `setup()` sets the DAC to 0 before anything else so the reset drops the load. Any new long blocking code must call `WDT_FEED()`. The MCP4725 powers up with its EEPROM value (factory: mid-scale = half-open gate), hence the `z` command.
- `VBUS_AT_LOAD_SIDE` corrects for INA228 breakouts whose VBUS sits on VIN- (adds I·R_shunt back). `SHUNT_OHM`, `DAC_ADDR` (0x60 vs Adafruit 0x62; per-step `dacWrite()` ignores NACKs, so a wrong address looks like a DAC stuck at its power-up mid-scale: run `i` and check the scan first), `RTD_REF_OHM` and `CAL_{V,I,T}_{GAIN,OFS}` (corrected = gain·raw + offset, applied in firmware) are per-hardware calibration values in the config block at the top of `main.cpp`.
- `USE_MAX31865` (default 1) compiles out the temperature sensor and its library when set to 0.
- Wiring per MCU is documented in the header comment of `main.cpp`; keep it in sync when changing pins.

## Conventions

Everything is English: comments, serial messages, CLI help, summary table, plot labels. The CSV `dir` column uses `up`/`down`.
