// test-rpi-bme688.cpp
//
// Loads the driver through the VSCP Level II driver API (VSCPOpen, VSCPRead,
// VSCPClose) with simulated BME688 sensors and checks the measurement
// events: the measurements and their values, types, units and sensor
// indexes, the heater profile (a gas resistance for each step), the classes
// and codings, the temperature correction, height and sea level pressure,
// the measurement settings (enable, index, guid-id), oversampling, the gas
// measurement, the interval, autodetection, that a BME680 is refused and the
// error event of a sensor that does not answer.
//
// Usage: test-rpi-bme688 <path to the driver shared library>
//
// This file is part of the VSCP (https://www.vscp.org)
//
// The MIT License (MIT)
//
// Copyright © 2000-2026 Ake Hedman and contributors, the VSCP Project
// <info@vscp.org>
//

#include <dlfcn.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <chrono>
#include <string>
#include <vector>

#include <vscp.h>
#include <vscp-class.h>
#include <vscp-type.h>

// The driver API
typedef long (*fnOpen)(const char *, const char *);
typedef int (*fnClose)(long);
typedef int (*fnRead)(long, vscpEvent *, unsigned long);
typedef unsigned long (*fnGetVersion)(void);

static fnOpen pOpen;
static fnClose pClose;
static fnRead pRead;
static fnGetVersion pGetVersion;

static int g_failed = 0;
static int g_passed = 0;

// The driver's GUID
static const uint8_t g_guid[16] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC,
                                    0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x00, 0x02 };

struct event_t {
  uint16_t vscp_class;
  uint16_t vscp_type;
  std::vector<uint8_t> data;
  uint8_t guid[16];
};

static void
check(bool ok, const std::string &what)
{
  if (ok) {
    g_passed++;
    printf("PASS: %s\n", what.c_str());
  }
  else {
    g_failed++;
    printf("FAIL: %s\n", what.c_str());
  }
}

// The driver configuration: no autodetection on the real I2C buses, a
// short interval, no logging
static std::string
config(const std::string &extra)
{
  return std::string("{ \"interval\" : 1, \"autodetect\" : false, ") + extra +
         ", \"logging\" : { \"console-enable-log\" : false, \"file-enable-log\" : false } }";
}

// Read one event from the driver. Returns false on timeout.
static bool
receive(long h, event_t &e, unsigned long timeout = 3000)
{
  vscpEvent ev;
  memset(&ev, 0, sizeof(ev));
  if (0 != pRead(h, &ev, timeout)) {
    return false;
  }
  e.vscp_class = ev.vscp_class;
  e.vscp_type  = ev.vscp_type;
  e.data.assign(ev.pdata, ev.pdata + ev.sizeData);
  memcpy(e.guid, ev.GUID, 16);
  delete[] ev.pdata;
  return true;
}

// Big endian (MSB first) float and double
static double
getFloat(const uint8_t *p)
{
  uint32_t u = ((uint32_t) p[0] << 24) | ((uint32_t) p[1] << 16) | ((uint32_t) p[2] << 8) | p[3];
  float f;
  memcpy(&f, &u, 4);
  return f;
}

static double
getDouble(const uint8_t *p)
{
  uint64_t u = 0;
  for (int i = 0; i < 8; i++) {
    u = (u << 8) | p[i];
  }
  double d;
  memcpy(&d, &u, 8);
  return d;
}

static bool
near(double a, double b, double rel = 0.005)
{
  return fabs(a - b) <= rel * fabs(b) + 1e-9;
}

// All events of one reading: they come together, the next reading a
// second later
static std::vector<event_t>
reading(long h)
{
  std::vector<event_t> v;
  event_t e;
  if (!receive(h, e)) {
    return v;
  }
  v.push_back(e);
  while (receive(h, e, 300)) {
    v.push_back(e);
  }
  return v;
}

// Open the driver, take the events of its first reading, close it
static std::vector<event_t>
firstReading(const std::string &cfg)
{
  std::vector<event_t> v;
  long h = pOpen(config(cfg).c_str(), (const char *) g_guid);
  if (0 == h) {
    return v;
  }
  v = reading(h);
  pClose(h);
  return v;
}

// The event of a type and CLASS1.MEASUREMENT sensor index (or Level II index)
static const event_t *
find(const std::vector<event_t> &v, uint16_t type, int index)
{
  for (const event_t &e : v) {
    if (e.vscp_type != type) {
      continue;
    }
    int idx = -1;
    if (VSCP_CLASS1_MEASUREMENT == e.vscp_class) {
      idx = e.data[0] & 7;
    }
    else if ((VSCP_CLASS2_MEASUREMENT_FLOAT == e.vscp_class) || (VSCP_CLASS2_MEASUREMENT_STR == e.vscp_class) ||
             (VSCP_CLASS1_MEASUREZONE == e.vscp_class)) {
      idx = e.data[0];
    }
    if ((index < 0) || (idx == index)) {
      return &e;
    }
  }
  return NULL;
}

// CLASS1.MEASUREMENT float: unit and value
static bool
isFloat(const event_t *pe, int unit, double value, double rel = 0.001)
{
  return (NULL != pe) && (VSCP_CLASS1_MEASUREMENT == pe->vscp_class) && (5 == pe->data.size()) &&
         (0xA0 == (pe->data[0] & 0xE0)) && (unit == ((pe->data[0] >> 3) & 3)) &&
         near(getFloat(&pe->data[1]), value, rel);
}

// The formulas of the driver
static double
dewPoint(double t, double rh)
{
  double g = (17.62 * t / (243.12 + t)) + log(rh / 100.0);
  return 243.12 * g / (17.62 - g);
}

static double
altitude(double p, double p0)
{
  return 44330.0 * (1.0 - pow(p / p0, 1.0 / 5.255));
}

// The value of a normalized integer (exponent byte, then a signed integer
// MSB first)
static double
getNormalized(const uint8_t *p, size_t len)
{
  if (len < 3) {
    return NAN;
  }
  int64_t n = static_cast<int8_t>(p[2]);
  for (size_t i = 3; i < len; i++) {
    n = n * 256 + p[i];
  }
  double v = static_cast<double>(n);
  double f = pow(10.0, p[1] & 0x1F);
  return (p[1] & 0x80) ? v / f : v * f;
}

int
main(int argc, char *argv[])
{
  // Unbuffered: if the test is stopped, what it printed is not lost
  setvbuf(stdout, NULL, _IONBF, 0);

  if (argc < 2) {
    fprintf(stderr, "Usage: %s <path to the driver>\n", argv[0]);
    return 2;
  }

  void *lib = dlopen(argv[1], RTLD_NOW);
  if (NULL == lib) {
    fprintf(stderr, "Failed to load %s: %s\n", argv[1], dlerror());
    return 2;
  }

  pOpen       = (fnOpen) dlsym(lib, "VSCPOpen");
  pClose      = (fnClose) dlsym(lib, "VSCPClose");
  pRead       = (fnRead) dlsym(lib, "VSCPRead");
  pGetVersion = (fnGetVersion) dlsym(lib, "VSCPGetVersion");
  if (!pOpen || !pClose || !pRead || !pGetVersion) {
    fprintf(stderr, "The driver does not have the Level II driver API\n");
    return 2;
  }
  printf("Driver version 0x%08lX\n", pGetVersion());

  std::vector<event_t> v;
  const event_t *pe;
  const std::string sim = "\"sensors\" : [ { \"device\" : \"simulate:21.5,45,101325,150000\" } ]";

  // ---- The seven measurements, CLASS1.MEASUREMENT float ----

  v = firstReading(sim);
  check(7 == v.size(), "Seven measurement events in a reading");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 0), 1, 21.5, 0.001), "Temperature, index 0, °C: 21.5");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_HUMIDITY, 1), 0, 45, 0.002), "Humidity, index 1, %RH: 45");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_PRESSURE, 2), 0, 101325, 0.0001), "Pressure, index 2, Pa: 101325");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_PRESSURE, 3), 0, 101325, 0.0001),
        "Sea level pressure, index 3, height 0: 101325");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_ELECTRICAL_RESISTANCE, 6), 0, 150000, 0.01),
        "Gas resistance, index 6, ohm: 150000");
  pe = find(v, VSCP_TYPE_MEASUREMENT_ALTITUDE, 4);
  check((NULL != pe) && (VSCP_CLASS1_MEASUREMENT == pe->vscp_class) && (0 == ((pe->data[0] >> 3) & 3)) &&
          (fabs(getFloat(&pe->data[1])) < 0.5),
        "Altitude, index 4, m: 0 at the standard sea level pressure");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_DEWPOINT, 5), 1, dewPoint(21.5, 45), 0.003),
        "Dew point, index 5, °C: " + std::to_string(dewPoint(21.5, 45)));
  check((7 == v.size()) && (0 == memcmp(v[0].guid, g_guid, 16)), "The events have the driver's GUID");

  // ---- Settings from vscp-python-sensor-bme680 ----

  v  = firstReading(sim + ", \"temperature-correction\" : 2.3");
  pe = find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 0);
  check(isFloat(pe, 1, 19.2, 0.001) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_DEWPOINT, 5), 1, dewPoint(21.5, 45), 0.003),
        "Temperature correction 2.3: 19.2, the dew point is from the measured temperature");

  v = firstReading(sim + ", \"height\" : 420");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_PRESSURE, 2), 0, 101325, 0.0001) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_PRESSURE, 3), 0, 101325 / pow(1 - 420 / 44330.0, 5.255), 0.0001),
        "Height 420 m: sea level pressure " + std::to_string(101325 / pow(1 - 420 / 44330.0, 5.255)));

  v  = firstReading("\"sensors\" : [ { \"device\" : \"simulate:15,60,96000\" } ], \"sea-level-pressure\" : 102000");
  pe = find(v, VSCP_TYPE_MEASUREMENT_ALTITUDE, 4);
  check((NULL != pe) && near(getFloat(&pe->data[1]), altitude(96000, 102000), 0.002),
        "Sea level pressure 102000 Pa, 96000 Pa measured: altitude " + std::to_string(altitude(96000, 102000)) + " m");

  v  = firstReading(sim + ", \"measurements\" : { \"temperature\" : { \"index\" : 7, \"guid-id\" : 258 }, "
                          "\"altitude\" : false, \"gas\" : { \"enable\" : false } }");
  pe = find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 7);
  check((5 == v.size()) && (NULL != pe) && (1 == pe->guid[14]) && (2 == pe->guid[15]) &&
          (0 == memcmp(pe->guid, g_guid, 14)) && !find(v, VSCP_TYPE_MEASUREMENT_ALTITUDE, -1) &&
          !find(v, VSCP_TYPE_MEASUREMENT_ELECTRICAL_RESISTANCE, -1),
        "Measurements: temperature index 7 with GUID id 0x0102; altitude and gas off");
  pe = find(v, VSCP_TYPE_MEASUREMENT_HUMIDITY, 1);
  check((NULL != pe) && (0 == memcmp(pe->guid, g_guid, 16)), "... the others keep the driver's GUID");

  v  = firstReading("\"sensors\" : [ { \"device\" : \"simulate:21.5,45,101325,150000\", \"index\" : 8, \"zone\" : 4, "
                    "\"subzone\" : 5, \"height\" : 100 } ], \"vscp-class\" : 1060");
  pe = find(v, VSCP_TYPE_MEASUREMENT_PRESSURE, 11);
  check((7 == v.size()) && (NULL != pe) && (12 == pe->data.size()) && (4 == pe->data[1]) && (5 == pe->data[2]) &&
          (0 == pe->data[3]) && near(getDouble(&pe->data[4]), 101325 / pow(1 - 100 / 44330.0, 5.255), 0.0001),
        "Sensor index 8, zone 4, subzone 5, height 100 m: sea level pressure at index 11");

  // ---- Units, classes and codings ----

  v = firstReading(sim + ", \"temperature-unit\" : \"K\"");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 0), 0, 294.65, 0.0001) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_DEWPOINT, 5), 0, dewPoint(21.5, 45) + 273.15, 0.0002),
        "Temperature unit K: 294.65 K, unit 0");

  v = firstReading(sim + ", \"temperature-unit\" : \"F\"");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 0), 2, 70.7, 0.001), "Temperature unit F: 70.7 °F, unit 2");

  v  = firstReading(sim + ", \"vscp-class\" : 1060, \"zone\" : 4, \"subzone\" : 5");
  pe = find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 0);
  check((7 == v.size()) && (NULL != pe) && (VSCP_CLASS2_MEASUREMENT_FLOAT == pe->vscp_class) &&
          (12 == pe->data.size()) && (4 == pe->data[1]) && (5 == pe->data[2]) && (1 == pe->data[3]) &&
          near(getDouble(&pe->data[4]), 21.5, 0.001),
        "CLASS2.MEASUREMENT_FLOAT: index 0, zone 4, subzone 5, °C, 21.5");

  v  = firstReading(sim + ", \"vscp-class\" : 1040");
  pe = find(v, VSCP_TYPE_MEASUREMENT_HUMIDITY, 1);
  check((NULL != pe) && (VSCP_CLASS2_MEASUREMENT_STR == pe->vscp_class) && (0 == pe->data[3]) &&
          near(atof(std::string(pe->data.begin() + 4, pe->data.end()).c_str()), 45, 0.002),
        "CLASS2.MEASUREMENT_STR: humidity \"45\"");

  v  = firstReading(sim + ", \"vscp-class\" : 65, \"zone\" : 4, \"subzone\" : 5");
  pe = find(v, VSCP_TYPE_MEASUREMENT_PRESSURE, 2);
  check((7 == v.size()) && (NULL != pe) && (VSCP_CLASS1_MEASUREZONE == pe->vscp_class) && (4 == pe->data[1]) &&
          (5 == pe->data[2]) && (pe->data.size() >= 6),
        "CLASS1.MEASUREZONE: pressure index 2, zone 4, subzone 5");

  v = firstReading(sim + ", \"vscp-class\" : 70");
  check((7 == v.size()) && (VSCP_CLASS1_MEASUREMENT32 == v[0].vscp_class) && (4 == v[0].data.size()),
        "CLASS1.MEASUREMENT32: 4 bytes");

  v = firstReading(sim + ", \"vscp-class\" : 60");
  check((7 == v.size()) && (VSCP_CLASS1_MEASUREMENT64 == v[0].vscp_class) && (8 == v[0].data.size()),
        "CLASS1.MEASUREMENT64: 8 bytes");

  v  = firstReading(sim + ", \"coding\" : \"string\"");
  pe = find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 0);
  check((NULL != pe) && (0x40 == (pe->data[0] & 0xE0)) &&
          near(atof(std::string(pe->data.begin() + 1, pe->data.end()).c_str()), 21.5, 0.001),
        "CLASS1.MEASUREMENT, string coding: \"21.5\"");

  v  = firstReading(sim + ", \"coding\" : \"normalized\"");
  pe = find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 0);
  check((NULL != pe) && (0x80 == (pe->data[0] & 0xE0)) && (pe->data.size() >= 3),
        "CLASS1.MEASUREMENT, normalized integer coding");

  // Negative values (the VSCP library's coder handles positive values only)
  {
    const std::string cold = "\"sensors\" : [ { \"device\" : \"simulate:-12.25,45,101325,150000\" } ]";
    v                      = firstReading(cold + ", \"coding\" : \"normalized\"");
    pe                     = find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 0);
    check((NULL != pe) && (0x80 == (pe->data[0] & 0xE0)) &&
            near(getNormalized(pe->data.data(), pe->data.size()), -12.25, 0.01),
          "CLASS1.MEASUREMENT, normalized integer coding: -12.25 °C gives " +
            (pe ? std::to_string(getNormalized(pe->data.data(), pe->data.size())) : std::string("-")));

    v  = firstReading(cold + ", \"vscp-class\" : 65");
    pe = find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 0);
    check((NULL != pe) && (VSCP_CLASS1_MEASUREZONE == pe->vscp_class) && (pe->data.size() >= 6) &&
            (pe->data.size() <= 8) && near(getNormalized(&pe->data[3], pe->data.size() - 3), -12.25, 0.01),
          "CLASS1.MEASUREZONE: -12.25 °C gives " +
            (pe ? std::to_string(getNormalized(&pe->data[3], pe->data.size() - 3)) : std::string("-")));
  }

  // ---- Measurement settings ----

  v = firstReading(sim + ", \"oversampling-humidity\" : 0");
  check((5 == v.size()) && !find(v, VSCP_TYPE_MEASUREMENT_HUMIDITY, -1) && !find(v, VSCP_TYPE_MEASUREMENT_DEWPOINT, -1),
        "Oversampling humidity 0: no humidity and no dew point");

  v = firstReading(sim + ", \"oversampling-pressure\" : 0");
  check((4 == v.size()) && !find(v, VSCP_TYPE_MEASUREMENT_PRESSURE, -1) && !find(v, VSCP_TYPE_MEASUREMENT_ALTITUDE, -1),
        "Oversampling pressure 0: no pressures and no altitude");

  v = firstReading(sim + ", \"oversampling-temperature\" : 16, \"oversampling-pressure\" : 16, "
                         "\"oversampling-humidity\" : 16, \"filter\" : 127");
  check((7 == v.size()) && isFloat(find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 0), 1, 21.5, 0.001),
        "Oversampling 16, filter 127: 21.5");

  v = firstReading(sim + ", \"gas\" : false");
  check((6 == v.size()) && !find(v, VSCP_TYPE_MEASUREMENT_ELECTRICAL_RESISTANCE, -1), "Gas false: no gas resistance");

  v = firstReading("\"sensors\" : [ { \"device\" : \"simulate:21.5,45,101325\" } ]");
  check((6 == v.size()) && !find(v, VSCP_TYPE_MEASUREMENT_ELECTRICAL_RESISTANCE, -1),
        "Heater does not reach its temperature (no valid gas reading): no gas event");

  v = firstReading("\"sensors\" : [ { \"device\" : \"simulate:30,70,99000,80000\" } ]");
  check((7 == v.size()) && isFloat(find(v, VSCP_TYPE_MEASUREMENT_ELECTRICAL_RESISTANCE, 6), 0, 80000, 0.01) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 0), 1, 30, 0.001) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_PRESSURE, 2), 0, 99000, 0.0001),
        "30 °C, 99000 Pa, 80000 ohm");

  // ---- Heater profile ----

  const std::string sim3 =
    "\"sensors\" : [ { \"device\" : \"simulate:21.5,45,101325,150000/80000/40000\" } ], "
    "\"vscp-class\" : 1060, \"heater-profile\" : [ { \"temperature\" : 200, \"duration\" : 100 }, "
    "{ \"temperature\" : 300, \"duration\" : 100 }, { \"temperature\" : 400, \"duration\" : 100 } ]";
  v = firstReading(sim3);
  {
    const event_t *g6 = find(v, VSCP_TYPE_MEASUREMENT_ELECTRICAL_RESISTANCE, 6);
    const event_t *g7 = find(v, VSCP_TYPE_MEASUREMENT_ELECTRICAL_RESISTANCE, 7);
    const event_t *g8 = find(v, VSCP_TYPE_MEASUREMENT_ELECTRICAL_RESISTANCE, 8);
    check((9 == v.size()) && g6 && g7 && g8 && near(getDouble(&g6->data[4]), 150000, 0.01) &&
            near(getDouble(&g7->data[4]), 80000, 0.01) && near(getDouble(&g8->data[4]), 40000, 0.01),
          "Heater profile of 3 steps: gas resistance of each step at indexes 6, 7 and 8");
    const event_t *pt = find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 0);
    check(pt && near(getDouble(&pt->data[4]), 21.5, 0.001) && find(v, VSCP_TYPE_MEASUREMENT_DEWPOINT, 5),
          "... and the other six measurements once");
  }

  {
    long h = pOpen(config(sim3).c_str(), (const char *) g_guid);
    if (h) {
      reading(h);
      v = reading(h);
      check(9 == v.size() &&
              near(getDouble(&find(v, VSCP_TYPE_MEASUREMENT_ELECTRICAL_RESISTANCE, 8)->data[4]), 40000, 0.01),
            "... the same steps in the next reading");
      pClose(h);
    }
    else {
      check(false, "VSCPOpen with a heater profile");
    }
  }

  v = firstReading("\"sensors\" : [ { \"device\" : \"simulate:21.5,45,101325,150000/80000\" } ], "
                   "\"heater-profile\" : [ { \"temperature\" : 250, \"duration\" : 50 }, "
                   "{ \"temperature\" : 350, \"duration\" : 50 } ], "
                   "\"measurements\" : { \"gas\" : { \"guid-id\" : 256 } }");
  {
    const event_t *g6 = find(v, VSCP_TYPE_MEASUREMENT_ELECTRICAL_RESISTANCE, 6);
    const event_t *g7 = find(v, VSCP_TYPE_MEASUREMENT_ELECTRICAL_RESISTANCE, 7);
    check((8 == v.size()) && g6 && g7 && (1 == g6->guid[14]) && (0 == g6->guid[15]) && (1 == g7->guid[14]) &&
            (1 == g7->guid[15]) && isFloat(g7, 0, 80000, 0.01),
          "Two steps with GUID id 0x0100: the steps get GUID ids 0x0100 and 0x0101 (CLASS1.MEASUREMENT index 6, 7)");
  }

  v = firstReading(sim3 + ", \"gas\" : false");
  check((6 == v.size()) && !find(v, VSCP_TYPE_MEASUREMENT_ELECTRICAL_RESISTANCE, -1),
        "Heater profile with gas false: one measurement, no gas");

  {
    auto t0  = std::chrono::steady_clock::now();
    v        = firstReading("\"sensors\" : [ { \"device\" : \"simulate:21.5,45,101325,150000\" } ], "
                            "\"heater-profile\" : [ { \"temperature\" : 320, \"duration\" : 600 }, "
                            "{ \"temperature\" : 320, \"duration\" : 600 } ]");
    double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    printf("      first reading after %.2f s\n", s);
    check((8 == v.size()) && (s > 1.2), "Two heater steps of 600 ms: the reading takes more than 1.2 s");
  }

  {
    std::string steps;
    for (int i = 0; i < 11; i++) {
      steps += std::string(i ? ", " : "") + "{ \"temperature\" : 320, \"duration\" : 10 }";
    }
    v = firstReading(sim + ", \"heater-profile\" : [ " + steps + " ]");
    check(7 == v.size(), "A heater profile of 11 steps is refused: one step is used");
  }

  // The pressure and humidity are compensated with the temperature: it is
  // measured even when it is not sent
  v = firstReading(sim + ", \"oversampling-temperature\" : 0");
  check(!find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, -1) && !find(v, VSCP_TYPE_MEASUREMENT_DEWPOINT, -1) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_PRESSURE, 2), 0, 101325, 0.0001) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_HUMIDITY, 1), 0, 45, 0.002),
        "Oversampling temperature 0: no temperature or dew point, the pressure and humidity are right");

  // ---- Logging ----

  {
    // A log file that cannot be opened must not stop the driver
    std::string cfg = "{ \"interval\" : 1, \"autodetect\" : false, " + sim +
                      ", \"logging\" : { \"console-enable-log\" : false, \"file-enable-log\" : true, "
                      "\"file-path\" : \"/does-not-exist/vscpl2drv-test.log\" } }";
    long h = pOpen(cfg.c_str(), (const char *) g_guid);
    check(0 != h, "A log file that cannot be opened: VSCPOpen still works");
    if (h) {
      check(!reading(h).empty(), "A log file that cannot be opened: readings are sent");
      pClose(h);
    }
  }

  // ---- Interval ----

  {
    long h = pOpen(config(sim).c_str(), (const char *) g_guid);
    check(0 != h, "VSCPOpen with interval 1 s");
    if (h) {
      reading(h);
      auto t0 = std::chrono::steady_clock::now();
      int n   = 0;
      for (int i = 0; i < 3; i++) {
        if (7 == reading(h).size()) {
          n++;
        }
      }
      // reading() waits 0.3 s after the last event of each reading
      double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      printf("      3 readings in %.2f s\n", s);
      check((3 == n) && (s > 2.5) && (s < 3.6), "Readings 1 s apart");
      pClose(h);
    }
  }

  // ---- Errors ----

  event_t e;
  {
    // A configured sensor is used even if it does not answer (it may get
    // power later): it is reported with CLASS1.ERROR
    long h = pOpen(config("\"sensors\" : [ { \"device\" : \"simulate:none\", \"index\" : 6, \"zone\" : 1, "
                          "\"subzone\" : 2 } ]")
                     .c_str(),
                   (const char *) g_guid);
    check(0 != h, "VSCPOpen with a configured sensor that does not answer");
    if (h) {
      bool ok = receive(h, e);
      check(ok && (VSCP_CLASS1_ERROR == e.vscp_class) && (VSCP_TYPE_ERROR_HARDWARE == e.vscp_type) &&
              (3 == e.data.size()) && (6 == e.data[0]) && (1 == e.data[1]) && (2 == e.data[2]),
            "Sensor not answering: CLASS1.ERROR hardware error, index 6, zone 1, subzone 2");
      check(!receive(h, e, 2500), "... reported once");
      pClose(h);
    }
  }

  {
    // A simulated sensor answers at 0x76 only
    long h = pOpen(config("\"sensors\" : [ { \"device\" : \"simulate:20,50,100000\", \"address\" : \"0x77\", "
                          "\"index\" : 2 } ]")
                     .c_str(),
                   (const char *) g_guid);
    if (h) {
      bool ok = receive(h, e);
      check(ok && (VSCP_CLASS1_ERROR == e.vscp_class) && (2 == e.data[0]),
            "Address \"0x77\": the sensor is looked for there (nothing answers: CLASS1.ERROR)");
      pClose(h);
    }
    else {
      check(false, "VSCPOpen with address \"0x77\"");
    }
  }

  check(0 == pOpen(std::string("{ \"autodetect\" : true, \"autodetect-devices\" : [ \"simulate:none\" ], "
                               "\"logging\" : { \"console-enable-log\" : false, \"file-enable-log\" : false } }")
                     .c_str(),
                   (const char *) g_guid),
        "Nothing configured and nothing found: VSCPOpen fails");

  check(0 == pOpen(config("\"sensors\" : [ { \"device\" : \"/dev/does-not-exist\" } ]").c_str(), (const char *) g_guid),
        "Missing I2C bus: VSCPOpen fails");

  check(0 == pOpen(config("\"sensors\" : [ { \"device\" : \"/dev/spidev-does-not-exist\" } ]").c_str(),
                   (const char *) g_guid),
        "Missing SPI device: VSCPOpen fails");

  check(0 == pOpen(config("\"sensors\" : [ { \"device\" : \"simulate:21.5\" } ]").c_str(), (const char *) g_guid),
        "Bad simulated sensor: VSCPOpen fails");

  // ---- A BME680 is refused ----

  {
    long h =
      pOpen(config("\"sensors\" : [ { \"device\" : \"simulate:20,50,100000,100000,bme680\", \"index\" : 9 } ]").c_str(),
            (const char *) g_guid);
    if (h) {
      bool ok = receive(h, e);
      check(ok && (VSCP_CLASS1_ERROR == e.vscp_class) && (9 == e.data[0]),
            "A configured BME680: not used (CLASS1.ERROR, index 9)");
      pClose(h);
    }
    else {
      check(false, "VSCPOpen with a configured BME680");
    }
  }

  check(0 == pOpen(std::string(
                     "{ \"autodetect\" : true, \"autodetect-devices\" : [ \"simulate:20,50,100000,1000,bme680\" ], "
                     "\"logging\" : { \"console-enable-log\" : false, \"file-enable-log\" : false } }")
                     .c_str(),
                   (const char *) g_guid),
        "Autodetection skips a BME680: nothing found, VSCPOpen fails");

  // ---- Autodetection ----

  {
    std::string cfg = "\"sensors\" : [ { \"device\" : \"simulate:20,40,100000\", \"index\" : 0 } ], "
                      "\"autodetect\" : true, \"vscp-class\" : 1060, "
                      "\"autodetect-devices\" : [ \"simulate:none\", \"simulate:30,60,95000\", "
                      "\"simulate:20,40,100000\" ]";
    // config() turns autodetection off, so the configuration is built here
    std::string full = std::string("{ \"interval\" : 1, ") + cfg +
                       ", \"logging\" : { \"console-enable-log\" : false, \"file-enable-log\" : false } }";
    long h = pOpen(full.c_str(), (const char *) g_guid);
    check(0 != h, "VSCPOpen with autodetection");
    if (h) {
      v                 = reading(h);
      const event_t *t0 = find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 0);
      const event_t *t8 = find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 16);
      check((12 == v.size()) && (NULL != t0) && near(getDouble(&t0->data[4]), 20, 0.001) && (NULL != t8) &&
              near(getDouble(&t8->data[4]), 30, 0.001),
            "Configured sensor keeps index 0, the one found gets index 16 (6 events each, no gas), nothing else");
      pClose(h);
    }
  }

  printf("\n%d passed, %d failed\n", g_passed, g_failed);
  return g_failed ? 1 : 0;
}
