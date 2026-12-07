/*
 * MPPT tester / I-V curve tracer for small solar modules (up to approx. 20 W)
 * Michael Wolf, Mictronics (c) 2026
 *
 * Principle: an N-MOSFET in linear mode acts as a fast, pulsed load.
 * The DAC ramps up the gate voltage, the INA228 measures current and voltage
 * at every step. Evaluation (Vmpp, Impp, ...) is done by mppt_tracer.py.
 * Target: Raspberry Pi Pico (RP2040); also builds for Uno/Nano and ESP32.
 *
 * Hardware (off-the-shelf modules only):
 *   MCU            Pico
 *   INA228         I2C breakout (0x40, A0 = A1 = GND), shunt ~10..15 mOhm in the PLUS line (high side)
 *   MCP4725        I2C DAC breakout (DAC_ADDR), output drives the MOSFET gate
 *   D70N02L        dual logic-level MOSFET module, the load (10 kOhm gate pulldown on the module)
 *   PT100 + MAX31865 module   temperature on the back of the solar module (optional)
 *
 * Wiring (Pico, default arduino-pico pins):
 *   I2C0   GP4 = SDA, GP5 = SCL  -> INA228 + MCP4725 (shared bus, 400 kHz)
 *   SPI0   GP18 = SCK, GP19 = MOSI (SDI), GP16 = MISO (SDO), GP17 = CS (PIN_RTD_CS) -> MAX31865
 *   Uno/Nano: I2C A4/A5, SPI D11/D12/D13, CS = D10 (PIN_RTD_CS)
 *   Current path: module + -> INA228 shunt -> MOSFET drain, source -> module -
 *
 * MAX31865: for PT100 the module's reference resistor must be 430 Ohm (RTD_REF_OHM)
 * and the solder jumpers must match the 2-/3-/4-wire connection (RTD_3WIRE).
 *
 * INA228 VBUS: some breakouts tie VBUS to VIN- (load side), so it reads
 * U_module - I*R_shunt; set VBUS_AT_LOAD_SIDE = 1 to correct for that.
 * With VBUS tied to VIN+ (or, better, wired to module + for Kelvin sensing) leave it at 0.
 * Cross-check once with a multimeter at the module terminals.
 *
 * Serial commands (250000 baud, with line ending):
 *   s   measurement (sweep up + down), output see protocol
 *   v   print V/I/T (load off unless 'l' is active): calibrated, then raw (for calibration, see CAL_*)
 *   l   load fully on for current calibration (lab supply in CC mode ONLY), auto-off
 *   o   load off
 *   z   program MCP4725 EEPROM to 0 (do this ONCE, see below)
 *   i   identification
 *
 * Protocol of the reply to 's':
 *   BEGIN
 *   T,<deg C or nan>
 *   VOC,<V>
 *   U,<dac_code>,<V>,<A>      (sweep up, Voc -> Isc)
 *   D,<dac_code>,<V>,<A>      (sweep down, Isc -> Voc)
 *   END                       (on error a single ERR,... line instead)
 *
 * Libraries (Library Manager): "Adafruit MAX31865 library" (>= 1.6) plus
 * Adafruit BusIO, only if USE_MAX31865 = 1.
 *
 * Safety: after power-up the MCP4725 starts with its EEPROM value.
 * Factory default is (per datasheet) mid-scale, i.e. a half-open gate.
 * Use the 'z' command once to write EEPROM = 0, so the load stays off at
 * power-up. The 10 kOhm gate pulldown on the MOSFET module is mandatory regardless.
 */

#include <Arduino.h>
#include <Wire.h>

#ifndef USE_MAX31865
#define USE_MAX31865 1
#endif

#if USE_MAX31865
#include <SPI.h>
#include <Adafruit_MAX31865.h>
#endif

// ---------------------------------------------------------------- Configuration
static const long BAUD = 250000;       // ignored on native USB (Pico/ESP32)
static const uint8_t INA_ADDR = 0x40;  // A0 = A1 = GND
static const uint8_t DAC_ADDR = 0x62;  // MCP4725A0: 0x60; A0 high / Adafruit breakout: 0x62
static const float SHUNT_OHM = 0.015f; // match your breakout, ideally measure it
#define VBUS_AT_LOAD_SIDE 0            // 0: VBUS is tied to VIN+ or via extra wire to Module + (Kelvin routing)
                                       // 1: VBUS is tied to VIN- (load side)

#if defined(ARDUINO_ARCH_RP2040)
static const uint8_t PIN_RTD_CS = 17; // Pico: GP17 = SPI0 CS (arduino-pico)
#else
static const uint8_t PIN_RTD_CS = 10; // Uno: D10; ESP32: any free pin
#endif
static const float RTD_NOMINAL = 100.0f; // PT100
static const float RTD_REF_OHM = 430.0f; // 430 Ohm reference on the PT100 module
#define RTD_3WIRE 0                      // 1: 3-wire connection, 0: 2-/4-wire

// Calibration: corrected = gain * raw + offset (V, A, deg C). Defaults = identity.
// Get the values with `mppt_tracer.py --read` against a reference meter.
static const float CAL_V_GAIN = 1.0f, CAL_V_OFS = 0.0f;
static const float CAL_I_GAIN = 1.0f, CAL_I_OFS = 0.0f;
// static const float CAL_I_GAIN = 1.00344f, CAL_I_OFS = 0.00019f; // lab supply at 5 V, 0.1..2 A
static const float CAL_T_GAIN = 1.0f, CAL_T_OFS = 0.0f;
// static const float CAL_T_GAIN = 0.9833f, CAL_T_OFS = -2.663f; // climate chamber, 20..38 deg C

static const uint16_t DAC_MAX = 4095;
static const uint16_t MAX_POINTS = 1500; // safety limit per sweep
static const uint16_t SETTLE_US = 1200;  // wait after DAC step (> 2 INA conversion cycles)
static const float I_ACTIVE_A = 0.0005f; // above this the load counts as "active"
static const float V_STOP = 0.15f;       // sweep ends when V drops below this
static const float VOC_MIN = 0.5f;       // below this: no module detected

// 'l' (current calibration) switches itself off above this current or after this time
static const float LOAD_MAX_A = 2.2f; // headroom for calibrating at 2 A
static const uint32_t LOAD_TIMEOUT_MS = 60000UL;

// Step size control (DAC codes per step)
static const uint8_t COARSE_STEP = 8; // before current starts flowing
static const uint8_t MAX_STEP = 8;
static const float DV_HI = 0.05f, DI_HI = 0.02f;  // above: halve step
static const float DV_LO = 0.01f, DI_LO = 0.005f; // below: double step

// INA228 registers
static const uint8_t REG_CONFIG = 0x00;
static const uint8_t REG_ADC_CONFIG = 0x01;
static const uint8_t REG_VSHUNT = 0x04;
static const uint8_t REG_VBUS = 0x05;
static const uint8_t REG_MANUF_ID = 0x3E;
static const float VSHUNT_LSB = 312.5e-9f; // ADCRANGE = 0 (+-163.84 mV)
static const float VBUS_LSB = 195.3125e-6f;
// Continuous shunt+bus (mode 0xB), VBUSCT=150 us (2), VSHCT=280 us (3), no averaging
static const uint16_t ADC_CONFIG_VAL = (0xB << 12) | (2 << 9) | (3 << 6) | (0 << 3) | 0;

// Watchdog (RP2040 only): a hung MCU would leave the DAC holding the gate open.
// On reset, setup() switches the load off first thing. Must stay > the longest gap between feeds.
#if defined(ARDUINO_ARCH_RP2040)
static const uint16_t WDT_MS = 1000;
#define WDT_FEED() rp2040.wdt_reset()
#else
#define WDT_FEED() ((void)0)
#endif

#if USE_MAX31865
static Adafruit_MAX31865 rtd(PIN_RTD_CS); // hardware SPI
#endif

// ---------------------------------------------------------------- Helpers
static float absf(float x) { return x < 0 ? -x : x; }

static bool inaWrite16(uint8_t reg, uint16_t val)
{
  Wire.beginTransmission(INA_ADDR);
  Wire.write(reg);
  Wire.write((uint8_t)(val >> 8));
  Wire.write((uint8_t)(val & 0xFF));
  return Wire.endTransmission() == 0;
}

static bool inaRead(uint8_t reg, uint8_t n, uint32_t &out)
{
  Wire.beginTransmission(INA_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0)
    return false;
  if (Wire.requestFrom((uint8_t)INA_ADDR, (uint8_t)n) != n)
    return false;
  uint32_t v = 0;
  for (uint8_t k = 0; k < n; k++)
    v = (v << 8) | (uint8_t)Wire.read();
  out = v;
  return true;
}

static bool inaInit()
{
  uint32_t id = 0;
  if (!inaRead(REG_MANUF_ID, 2, id) || id != 0x5449)
    return false;                 // "TI"
  inaWrite16(REG_CONFIG, 0x8000); // reset
  delay(5);
  inaWrite16(REG_CONFIG, 0x0000); // ADCRANGE = 0
  inaWrite16(REG_ADC_CONFIG, ADC_CONFIG_VAL);
  return true;
}

// Raw (uncalibrated) voltage (V) and current (A). Positive current = out of the module into the load.
static bool readVIraw(float &v, float &i)
{
  uint32_t rs, rb;
  if (!inaRead(REG_VSHUNT, 3, rs))
    return false;
  if (!inaRead(REG_VBUS, 3, rb))
    return false;
  int32_t sh = (int32_t)rs;
  if (sh & 0x800000L)
    sh |= (int32_t)0xFF000000L; // sign-extend (24 bit)
  sh >>= 4;                     // 20 bit, left-aligned
  i = (float)sh * VSHUNT_LSB / SHUNT_OHM;
  v = (float)(rb >> 4) * VBUS_LSB;
#if VBUS_AT_LOAD_SIDE
  v += i * SHUNT_OHM;
#endif
  return true;
}

// Calibrated; used by every measurement.
static bool readVI(float &v, float &i)
{
  if (!readVIraw(v, i))
    return false;
  v = CAL_V_GAIN * v + CAL_V_OFS;
  i = CAL_I_GAIN * i + CAL_I_OFS;
  return true;
}

static void dacWrite(uint16_t code)
{
  if (code > DAC_MAX)
    code = DAC_MAX;
  Wire.beginTransmission(DAC_ADDR);
  Wire.write((uint8_t)((code >> 8) & 0x0F)); // fast-mode write, normal operation
  Wire.write((uint8_t)(code & 0xFF));
  Wire.endTransmission();
}

static bool dacProgramEepromZero()
{
  Wire.beginTransmission(DAC_ADDR);
  Wire.write((uint8_t)0x60); // write DAC register + EEPROM
  Wire.write((uint8_t)0x00);
  Wire.write((uint8_t)0x00);
  bool ok = Wire.endTransmission() == 0;
  delay(100); // EEPROM write time
  WDT_FEED();
  return ok;
}

static bool loadOn = false; // only set by 'l'
static uint32_t loadSince = 0;

static void loadOff()
{
  dacWrite(0);
  loadOn = false;
}

static void superviseLoad()
{
  if (!loadOn)
    return;
  float v, i;
  if (!readVIraw(v, i))
  {
    loadOff();
    Serial.println(F("ERR,load off: INA228 not responding"));
  }
  else if (absf(i) > LOAD_MAX_A)
  {
    loadOff();
    Serial.print(F("ERR,load off: over-current "));
    Serial.println(i, 3);
  }
  else if (millis() - loadSince >= LOAD_TIMEOUT_MS)
  {
    loadOff();
    Serial.println(F("OK,load off: timeout"));
  }
}

static bool errPrinted = false; // measureAt already reported the error

static bool measureAt(uint16_t code, float &v, float &i)
{
  WDT_FEED(); // called once per sweep point
  dacWrite(code);
  delayMicroseconds(SETTLE_US);
  for (uint8_t k = 0; k < 3; k++) // retry rare I2C glitches
    if (readVI(v, i))
      return true;
  Serial.print(F("ERR,I2C read failed at code "));
  Serial.println(code);
  errPrinted = true;
  return false;
}

static float readTemperatureRaw()
{
#if USE_MAX31865
  float t = rtd.temperature(RTD_NOMINAL, RTD_REF_OHM);
  if (rtd.readFault())
  {
    rtd.clearFault();
    return NAN;
  }
  return t;
#else
  return NAN;
#endif
}

static float readTemperature() { return CAL_T_GAIN * readTemperatureRaw() + CAL_T_OFS; }

// Open-circuit voltage: load off, average of several readings
static bool measureVoc(float &voc)
{
  dacWrite(0);
  delay(30);
  float sum = 0;
  uint8_t n = 0;
  for (uint8_t k = 0; k < 8; k++)
  {
    float v, i;
    if (readVI(v, i))
    {
      sum += v;
      n++;
    }
    delay(2);
    WDT_FEED();
  }
  if (n == 0)
    return false;
  voc = sum / n;
  return true;
}

static void printRow(char tag, uint16_t code, float v, float i)
{
  Serial.print(tag);
  Serial.print(',');
  Serial.print(code);
  Serial.print(',');
  Serial.print(v, 4);
  Serial.print(',');
  Serial.println(i, 5);
}

// ---------------------------------------------------------------- Sweep
static uint8_t adaptStep(uint8_t step, float dv, float di)
{
  if (dv > DV_HI || di > DI_HI)
  {
    if (step > 1)
      step >>= 1;
  }
  else if (dv < DV_LO && di < DI_LO)
  {
    if (step < MAX_STEP)
      step <<= 1;
  }
  return step;
}

// Up: Voc -> Isc. Prints every point immediately. firstCode/lastCode = active range.
static bool sweepUp(uint16_t &firstCode, uint16_t &lastCode)
{
  uint16_t n = 0, code = 0;
  uint8_t step = COARSE_STEP;
  bool active = false;
  float pv = 0, pi = 0;

  while (n < MAX_POINTS)
  {
    float v, i;
    if (!measureAt(code, v, i))
      return false;

    if (i > I_ACTIVE_A)
    {
      if (!active)
      {
        active = true;
        firstCode = code;
        step = 2;
      }
      else
      {
        step = adaptStep(step, absf(v - pv), absf(i - pi));
      }
      printRow('U', code, v, i);
      n++;
      lastCode = code;
      pv = v;
      pi = i;
      if (v < V_STOP)
        break;
    }
    else if (!active)
    {
      step = COARSE_STEP; // load not active yet: coarse search
    }

    if (code >= DAC_MAX)
      break;
    uint32_t next = (uint32_t)code + step;
    code = next > DAC_MAX ? DAC_MAX : (uint16_t)next;
  }
  return n >= 5;
}

// Down: from lastCode back to firstCode, also with adaptive step size.
static bool sweepDown(uint16_t firstCode, uint16_t lastCode)
{
  uint16_t code = lastCode;
  uint8_t step = 2;
  float pv = 0, pi = 0;
  bool have = false;

  for (uint16_t n = 0; n < MAX_POINTS; n++)
  {
    float v, i;
    if (!measureAt(code, v, i))
      return false;
    if (have)
      step = adaptStep(step, absf(v - pv), absf(i - pi));
    printRow('D', code, v, i);
    pv = v;
    pi = i;
    have = true;
    if (code <= firstCode)
      break;
    code = (code - firstCode > step) ? (uint16_t)(code - step) : firstCode;
  }
  return true;
}

static void runMeasurement()
{
  float temp = readTemperature(); // before the sweep, so it doesn't hold the load on

  float voc;
  if (!measureVoc(voc))
  {
    Serial.println(F("ERR,INA228 not responding"));
    return;
  }
  if (voc < VOC_MIN)
  {
    Serial.print(F("ERR,Voc too low: "));
    Serial.println(voc, 3);
    return;
  }

  Serial.println(F("BEGIN"));
  Serial.print(F("T,"));
  if (isnan(temp))
    Serial.println(F("nan"));
  else
    Serial.println(temp, 2);
  Serial.print(F("VOC,"));
  Serial.println(voc, 4);

  errPrinted = false;
  uint16_t first = 0, last = 0;
  bool ok = sweepUp(first, last);
  if (ok)
    ok = sweepDown(first, last);
  dacWrite(0); // load off immediately

  if (ok)
    Serial.println(F("END"));
  else if (!errPrinted)
    Serial.println(F("ERR,sweep without current"));
}

// ---------------------------------------------------------------- Arduino
void setup()
{
  Wire.begin();
  Wire.setClock(400000);
  dacWrite(0); // first, so a watchdog reset drops the load before the USB wait

  Serial.begin(BAUD);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 2000)
  {
  }

#if USE_MAX31865
  rtd.begin(RTD_3WIRE ? MAX31865_3WIRE : MAX31865_2WIRE);
  rtd.enable50Hz(true); // reject 50 Hz mains hum
#endif

  if (!inaInit())
    Serial.println(F("ERR,INA228 not found (check address/wiring)"));
  else
    Serial.println(F("OK,MPPT tracer ready"));

#if defined(ARDUINO_ARCH_RP2040)
  rp2040.wdt_begin(WDT_MS);
#endif
}

void loop()
{
  WDT_FEED();
  superviseLoad();
  if (Serial.available())
  {
    char c = (char)Serial.read();
    if (c == 's')
    {
      loadOff();
      runMeasurement();
    }
    else if (c == 'l')
    {
      float v, i;
      if (readVIraw(v, i))
      {
        dacWrite(DAC_MAX);
        delay(50); // supply's output capacitor discharges first; don't trip on that
        loadOn = true;
        loadSince = millis();
        Serial.println(F("OK,load on"));
      }
      else
        Serial.println(F("ERR,INA228 not responding"));
    }
    else if (c == 'o')
    {
      loadOff();
      Serial.println(F("OK,load off"));
    }
    else if (c == 'v')
    {
      float v, i;
      if (!loadOn)
        dacWrite(0);
      delay(5);
      if (readVIraw(v, i))
      {
        float t = readTemperatureRaw();
        Serial.print(F("V,"));
        Serial.print(CAL_V_GAIN * v + CAL_V_OFS, 4);
        Serial.print(F(",I,"));
        Serial.print(CAL_I_GAIN * i + CAL_I_OFS, 6);
        Serial.print(F(",T,"));
        Serial.print(CAL_T_GAIN * t + CAL_T_OFS, 2);
        Serial.print(F(",VR,"));
        Serial.print(v, 4);
        Serial.print(F(",IR,"));
        Serial.print(i, 6);
        Serial.print(F(",TR,"));
        Serial.println(t, 2);
      }
      else
        Serial.println(F("ERR,INA228 not responding"));
    }
    else if (c == 'z')
    {
      loadOff();
      if (dacProgramEepromZero())
        Serial.println(F("OK,MCP4725-EEPROM = 0"));
      else
        Serial.println(F("ERR,MCP4725 no ACK at DAC_ADDR"));
    }
    else if (c == 'i')
    {
      Serial.println(F("MPPT-Tracer v2"));
      for (uint8_t a = 1; a < 127; a++) // I2C scan
      {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0)
        {
          Serial.print(F("I2C,0x"));
          Serial.println(a, HEX);
        }
      }
    }
  }
}
