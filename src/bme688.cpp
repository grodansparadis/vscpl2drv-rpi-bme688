// bme688.cpp:
//
// This file is part of the VSCP (https://www.vscp.org)
//
// The MIT License (MIT)
//
// Copyright © 2000-2026 Ake Hedman and contributors, the VSCP Project
// <info@vscp.org>
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//
// ----------------------------------------------------------------------------
//  The chip is read with Bosch Sensortec's BME68x Sensor API
//  (https://github.com/boschsensortec/BME68x_SensorAPI), Copyright (c) 2023
//  Bosch Sensortec GmbH, BSD-3-Clause, with its floating point compensation.
//  This file gives it the I2C and SPI buses.
//
//  The simulated sensor turns the values it is given into raw readings with
//  the compensation formulas of the datasheet (its own copy of them, so the
//  tests also check Bosch's code against them).
// ----------------------------------------------------------------------------

#include <chrono>
#include <cmath>
#include <thread>
#include <vector>

#include <stdlib.h>
#include <string.h>

#include "bme688.h"

///////////////////////////////////////////////////////////////////////////////
//                         Simulated sensor
///////////////////////////////////////////////////////////////////////////////

// Calibration registers of the chip
#define SIM_REG_RES_HEAT_VAL   0x00
#define SIM_REG_RES_HEAT_RANGE 0x02
#define SIM_REG_RANGE_SW_ERR   0x04
#define SIM_REG_COEFF1         0x89 // 25 bytes
#define SIM_REG_COEFF2         0xE1 // 16 bytes
#define SIM_COEFF1_LENGTH      25
#define SIM_COEFF2_LENGTH      16

// Control bits
#define SIM_HEAT_OFF    0x08 // ctrl_gas_0
#define SIM_RUN_GAS_680 0x10 // ctrl_gas_1, BME680
#define SIM_RUN_GAS_688 0x20 // ctrl_gas_1, BME688

// The raw readings when a measurement is skipped (oversampling 0)
#define SIM_SKIPPED_20BIT 0x80000
#define SIM_SKIPPED_16BIT 0x8000

// Calibration data
struct sim_calib_t {
  uint16_t par_t1;
  int16_t par_t2;
  int8_t par_t3;
  uint16_t par_p1;
  int16_t par_p2;
  int8_t par_p3;
  int16_t par_p4;
  int16_t par_p5;
  int8_t par_p6;
  int8_t par_p7;
  int16_t par_p8;
  int16_t par_p9;
  uint8_t par_p10;
  uint16_t par_h1;
  uint16_t par_h2;
  int8_t par_h3;
  int8_t par_h4;
  int8_t par_h5;
  uint8_t par_h6;
  int8_t par_h7;
  int8_t par_gh1;
  int16_t par_gh2;
  int8_t par_gh3;
  uint8_t res_heat_range;
  int8_t res_heat_val;
  int8_t range_sw_err;
};

// Gas range constants of the BME680
static const double g_k1Range[16] = { 0.0, 0.0, 0.0,  0.0,  0.0, -1.0, 0.0, -0.8,
                                      0.0, 0.0, -0.2, -0.5, 0.0, -1.0, 0.0, 0.0 };
static const double g_k2Range[16] = {
  0.0, 0.0, 0.0, 0.0, 0.1, 0.7, 0.0, -0.8, -0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
};

// The calibration data of the simulated sensor: values like those of a chip
static const sim_calib_t g_simCalib = {
  26000,  // par_t1
  26200,  // par_t2
  3,      // par_t3
  36000,  // par_p1
  -10300, // par_p2
  88,     // par_p3
  6500,   // par_p4
  -150,   // par_p5
  30,     // par_p6
  40,     // par_p7
  -2500,  // par_p8
  -2000,  // par_p9
  30,     // par_p10
  780,    // par_h1
  1000,   // par_h2
  0,      // par_h3
  45,     // par_h4
  20,     // par_h5
  120,    // par_h6
  -100,   // par_h7
  -30,    // par_gh1
  -12000, // par_gh2
  18,     // par_gh3
  1,      // res_heat_range
  40,     // res_heat_val
  -1,     // range_sw_err
};

///////////////////////////////////////////////////////////////////////////////
// calcTemperature
//

static double
simCalcTemperature(const sim_calib_t &c, uint32_t adc, double &tfine)
{
  double var1 = ((adc / 16384.0) - (c.par_t1 / 1024.0)) * c.par_t2;
  double d    = (adc / 131072.0) - (c.par_t1 / 8192.0);
  double var2 = d * d * (c.par_t3 * 16.0);
  tfine       = var1 + var2;
  return tfine / 5120.0;
}

///////////////////////////////////////////////////////////////////////////////
// calcPressure
//

static double
simCalcPressure(const sim_calib_t &c, uint32_t adc, double tfine)
{
  double var1 = (tfine / 2.0) - 64000.0;
  double var2 = var1 * var1 * (c.par_p6 / 131072.0);
  var2        = var2 + (var1 * c.par_p5 * 2.0);
  var2        = (var2 / 4.0) + (c.par_p4 * 65536.0);
  var1        = (((c.par_p3 * var1 * var1) / 16384.0) + (c.par_p2 * var1)) / 524288.0;
  var1        = (1.0 + (var1 / 32768.0)) * c.par_p1;
  if (0 == static_cast<int>(var1)) {
    return 0; // No division by zero
  }
  double p    = 1048576.0 - adc;
  p           = ((p - (var2 / 4096.0)) * 6250.0) / var1;
  var1        = (c.par_p9 * p * p) / 2147483648.0;
  var2        = p * (c.par_p8 / 32768.0);
  double var3 = (p / 256.0) * (p / 256.0) * (p / 256.0) * (c.par_p10 / 131072.0);
  return p + (var1 + var2 + var3 + (c.par_p7 * 128.0)) / 16.0;
}

///////////////////////////////////////////////////////////////////////////////
// calcHumidity
//

static double
simCalcHumidity(const sim_calib_t &c, uint16_t adc, double tfine)
{
  double t    = tfine / 5120.0;
  double var1 = adc - ((c.par_h1 * 16.0) + ((c.par_h3 / 2.0) * t));
  double var2 = var1 * ((c.par_h2 / 262144.0) * (1.0 + ((c.par_h4 / 16384.0) * t) + ((c.par_h5 / 1048576.0) * t * t)));
  double var3 = c.par_h6 / 16384.0;
  double var4 = c.par_h7 / 2097152.0;
  double h    = var2 + ((var3 + (var4 * t)) * var2 * var2);
  if (h > 100.0) {
    h = 100.0;
  }
  else if (h < 0.0) {
    h = 0.0;
  }
  return h;
}

///////////////////////////////////////////////////////////////////////////////
// calcGasResistance
//

static double
simCalcGasResistance(const sim_calib_t &c, uint16_t adc, uint8_t range)
{
  range       = range & 0x0F;
  double var1 = 1340.0 + (5.0 * c.range_sw_err);
  double var2 = var1 * (1.0 + g_k1Range[range] / 100.0);
  double var3 = 1.0 + (g_k2Range[range] / 100.0);
  double d    = var3 * 0.000000125 * static_cast<double>(1u << range) * (((adc - 512.0) / var2) + 1.0);
  if (d <= 0) {
    return 0;
  }
  return 1.0 / d;
}

///////////////////////////////////////////////////////////////////////////////
// calcGasResistance688
//

static double
simCalcGasResistance688(uint16_t adc, uint8_t range)
{
  double var1 = static_cast<double>(262144u >> (range & 0x0F));
  double var2 = 4096.0 + 3.0 * (static_cast<double>(adc) - 512.0);
  return 1000000.0 * var1 / var2;
}

///////////////////////////////////////////////////////////////////////////////
// Constructor
//

CBme688::CBme688(void)
{
  m_address      = BME688_ADDRESS_LOW;
  m_bus          = BUS_I2C;
  m_bOpen        = false;
  m_bInitialized = false;
  m_bBme688      = false;
  memset(&m_dev, 0, sizeof(m_dev));
  memset(&m_settings, 0, sizeof(m_settings));

  m_bSimPresent = false;
  memset(m_simRegs, 0, sizeof(m_simRegs));
  m_simTemperature = 20;
  m_simHumidity    = 50;
  m_simPressure    = 101325;
  m_simGasStep     = 0;
}

///////////////////////////////////////////////////////////////////////////////
// Destructor
//

CBme688::~CBme688(void)
{
  close();
}

///////////////////////////////////////////////////////////////////////////////
// open
//

bool
CBme688::open(const std::string &device, uint8_t address, uint32_t spiSpeed, std::string &errmsg)
{
  close();
  m_device       = device;
  m_address      = address;
  m_bInitialized = false;
  m_bBme688      = false;

  // Simulated sensor: "simulate:<°C>,<%RH>,<Pa>[,<ohm>[/<ohm>...][,bme680]]"
  // (a BME688, or a BME680, at 0x76) or "simulate:none" (no sensor: it does
  // not answer)
  if (0 == device.rfind(BME688_SIMULATE, 0)) {
    std::string what = device.substr(strlen(BME688_SIMULATE));
    bool bme688      = true;
    if ("none" == what) {
      m_bSimPresent = false;
    }
    else {
      std::vector<std::string> parts;
      size_t start = 0;
      while (true) {
        size_t pos = what.find(',', start);
        parts.push_back(what.substr(start, (std::string::npos == pos) ? std::string::npos : pos - start));
        if (std::string::npos == pos) {
          break;
        }
        start = pos + 1;
      }
      if (!parts.empty() && ("bme680" == parts.back())) {
        bme688 = false;
        parts.pop_back();
      }
      auto number = [](const std::string &s, double &v) {
        char *pend = NULL;
        v          = strtod(s.c_str(), &pend);
        return !s.empty() && (NULL != pend) && (0 == *pend);
      };
      double v[3] = { 0, 0, 0 };
      std::vector<double> gas;
      bool ok = (parts.size() >= 3) && (parts.size() <= 4);
      for (size_t i = 0; ok && (i < 3); i++) {
        ok = number(parts[i], v[i]);
      }
      if (ok && (4 == parts.size())) {
        // One or more ohm values, separated by '/'
        size_t start = 0;
        while (ok) {
          size_t pos = parts[3].find('/', start);
          double r   = 0;
          ok = number(parts[3].substr(start, (std::string::npos == pos) ? std::string::npos : pos - start), r) &&
               (r > 0) && (r <= 10e6);
          gas.push_back(r);
          if (std::string::npos == pos) {
            break;
          }
          start = pos + 1;
        }
      }
      ok = ok && (v[0] >= -40) && (v[0] <= 85) && (v[1] >= 0) && (v[1] <= 100) && (v[2] >= 30000) && (v[2] <= 110000);
      if (!ok) {
        errmsg = "'" + device +
                 "' is not a simulated sensor (simulate:<-40-85 °C>,<0-100 %RH>,<30000-110000 Pa>[,<ohm>[/<ohm>...]"
                 "[,bme680]] or simulate:none)";
        return false;
      }
      m_simTemperature = v[0];
      m_simHumidity    = v[1];
      m_simPressure    = v[2];
      m_simGas         = gas;
      m_simGasStep     = 0;
      m_bSimPresent    = (BME688_ADDRESS_LOW == address);
    }

    // The chip's registers after power on, with the calibration data
    memset(m_simRegs, 0, sizeof(m_simRegs));
    m_simRegs[BME68X_REG_CHIP_ID] = BME68X_CHIP_ID;
    const sim_calib_t &c          = g_simCalib;
    uint8_t coeff[SIM_COEFF1_LENGTH + SIM_COEFF2_LENGTH];
    memset(coeff, 0, sizeof(coeff));
    coeff[1]  = c.par_t2 & 0xFF;
    coeff[2]  = (c.par_t2 >> 8) & 0xFF;
    coeff[3]  = static_cast<uint8_t>(c.par_t3);
    coeff[5]  = c.par_p1 & 0xFF;
    coeff[6]  = (c.par_p1 >> 8) & 0xFF;
    coeff[7]  = c.par_p2 & 0xFF;
    coeff[8]  = (c.par_p2 >> 8) & 0xFF;
    coeff[9]  = static_cast<uint8_t>(c.par_p3);
    coeff[11] = c.par_p4 & 0xFF;
    coeff[12] = (c.par_p4 >> 8) & 0xFF;
    coeff[13] = c.par_p5 & 0xFF;
    coeff[14] = (c.par_p5 >> 8) & 0xFF;
    coeff[15] = static_cast<uint8_t>(c.par_p7);
    coeff[16] = static_cast<uint8_t>(c.par_p6);
    coeff[19] = c.par_p8 & 0xFF;
    coeff[20] = (c.par_p8 >> 8) & 0xFF;
    coeff[21] = c.par_p9 & 0xFF;
    coeff[22] = (c.par_p9 >> 8) & 0xFF;
    coeff[23] = c.par_p10;
    coeff[25] = (c.par_h2 >> 4) & 0xFF;
    coeff[26] = static_cast<uint8_t>(((c.par_h2 & 0x0F) << 4) | (c.par_h1 & 0x0F));
    coeff[27] = (c.par_h1 >> 4) & 0xFF;
    coeff[28] = static_cast<uint8_t>(c.par_h3);
    coeff[29] = static_cast<uint8_t>(c.par_h4);
    coeff[30] = static_cast<uint8_t>(c.par_h5);
    coeff[31] = c.par_h6;
    coeff[32] = static_cast<uint8_t>(c.par_h7);
    coeff[33] = c.par_t1 & 0xFF;
    coeff[34] = (c.par_t1 >> 8) & 0xFF;
    coeff[35] = c.par_gh2 & 0xFF;
    coeff[36] = (c.par_gh2 >> 8) & 0xFF;
    coeff[37] = static_cast<uint8_t>(c.par_gh1);
    coeff[38] = static_cast<uint8_t>(c.par_gh3);
    memcpy(m_simRegs + SIM_REG_COEFF1, coeff, SIM_COEFF1_LENGTH);
    memcpy(m_simRegs + SIM_REG_COEFF2, coeff + SIM_COEFF1_LENGTH, SIM_COEFF2_LENGTH);
    // After the calibration data, whose last byte (0xF0) is the variant id
    m_simRegs[BME68X_REG_VARIANT_ID]  = bme688 ? BME68X_VARIANT_GAS_HIGH : 0;
    m_simRegs[SIM_REG_RES_HEAT_VAL]   = static_cast<uint8_t>(c.res_heat_val);
    m_simRegs[SIM_REG_RES_HEAT_RANGE] = static_cast<uint8_t>((c.res_heat_range << 4) & 0x30);
    m_simRegs[SIM_REG_RANGE_SW_ERR]   = static_cast<uint8_t>((c.range_sw_err << 4) & 0xF0);

    m_bus   = BUS_SIM;
    m_bOpen = true;
    return true;
  }

  if (0 == device.rfind(BME688_SPIDEV, 0)) {
    m_bus = BUS_SPI;
    // SPI mode 0 (the BME680 also takes mode 3)
    if (!m_spi.open(device, spiSpeed, 0, errmsg)) {
      return false;
    }
    m_bOpen = true;
    return true;
  }

  m_bus = BUS_I2C;
  if (!m_i2c.open(device, address, errmsg)) {
    return false;
  }
  m_bOpen = true;
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// close
//

void
CBme688::close(void)
{
  if (m_bOpen && m_bInitialized) {
    // Sleep mode (it goes back to sleep after a forced measurement anyway)
    bme68x_set_op_mode(BME68X_SLEEP_MODE, &m_dev);
  }
  m_i2c.close();
  m_spi.close();
  m_bOpen        = false;
  m_bInitialized = false;
}

///////////////////////////////////////////////////////////////////////////////
// busRead
//
// Read registers for the Bosch API. On SPI the API has set the memory page
// and the read bit of the register address.
//

BME68X_INTF_RET_TYPE
CBme688::busRead(uint8_t reg, uint8_t *pdata, uint32_t len, void *intf_ptr)
{
  CBme688 *p = static_cast<CBme688 *>(intf_ptr);
  if ((NULL == p) || !p->m_bOpen) {
    return -1;
  }

  switch (p->m_bus) {

    case BUS_SIM:
      if (!p->m_bSimPresent) {
        return -1;
      }
      for (uint32_t i = 0; i < len; i++) {
        pdata[i] = p->m_simRegs[(reg + i) & 0xFF];
      }
      return 0;

    case BUS_SPI: {
      std::vector<uint8_t> tx(len + 1, 0);
      std::vector<uint8_t> rx(len + 1, 0);
      tx[0] = reg;
      if (!p->m_spi.transfer(tx.data(), rx.data(), len + 1)) {
        return -1;
      }
      memcpy(pdata, rx.data() + 1, len);
      return 0;
    }

    default:
      return p->m_i2c.writeRead(&reg, 1, pdata, len) ? 0 : -1;
  }
}

///////////////////////////////////////////////////////////////////////////////
// busWrite
//
// Write registers for the Bosch API: the first register, then its value,
// then pairs of register and value. On SPI the API has set the memory page
// and cleared the read bit.
//

BME68X_INTF_RET_TYPE
CBme688::busWrite(uint8_t reg, const uint8_t *pdata, uint32_t len, void *intf_ptr)
{
  CBme688 *p = static_cast<CBme688 *>(intf_ptr);
  if ((NULL == p) || !p->m_bOpen || (0 == len)) {
    return -1;
  }

  if (BUS_SIM == p->m_bus) {
    if (!p->m_bSimPresent) {
      return -1;
    }
    p->simWrite(reg, pdata[0]);
    for (uint32_t i = 1; i + 1 < len; i += 2) {
      p->simWrite(pdata[i], pdata[i + 1]);
    }
    return 0;
  }

  std::vector<uint8_t> buf(len + 1);
  buf[0] = reg;
  memcpy(buf.data() + 1, pdata, len);

  if (BUS_SPI == p->m_bus) {
    std::vector<uint8_t> rx(len + 1, 0);
    return p->m_spi.transfer(buf.data(), rx.data(), len + 1) ? 0 : -1;
  }
  return p->m_i2c.write(buf.data(), len + 1) ? 0 : -1;
}

///////////////////////////////////////////////////////////////////////////////
// busDelay
//

void
CBme688::busDelay(uint32_t period, void *intf_ptr)
{
  CBme688 *p = static_cast<CBme688 *>(intf_ptr);
  if ((NULL != p) && (BUS_SIM == p->m_bus)) {
    return; // The simulated sensor is never busy
  }
  std::this_thread::sleep_for(std::chrono::microseconds(period));
}

///////////////////////////////////////////////////////////////////////////////
// probe
//

bool
CBme688::probe(void)
{
  // The chip id register is on SPI memory page 0, the page after power on
  uint8_t id = 0;
  return (0 == busRead(BME68X_REG_CHIP_ID | (isSpi() ? BME68X_SPI_RD_MSK : 0), &id, 1, this)) && (BME68X_CHIP_ID == id);
}

///////////////////////////////////////////////////////////////////////////////
// init
//

bool
CBme688::init(std::string &errmsg)
{
  m_bInitialized = false;
  if (!m_bOpen) {
    errmsg = "is not open";
    return false;
  }

  memset(&m_dev, 0, sizeof(m_dev));
  m_dev.intf     = isSpi() ? BME68X_SPI_INTF : BME68X_I2C_INTF;
  m_dev.intf_ptr = this;
  m_dev.read     = busRead;
  m_dev.write    = busWrite;
  m_dev.delay_us = busDelay;
  m_dev.amb_temp = 25;

  // Soft reset, chip id, variant id and calibration data
  int8_t rslt = bme68x_init(&m_dev);
  if (BME68X_OK != rslt) {
    if (BME68X_E_DEV_NOT_FOUND == rslt) {
      char buf[80];
      snprintf(buf,
               sizeof(buf),
               "chip id is 0x%02X, not 0x%02X: not a BME680 or BME688",
               m_dev.chip_id,
               BME68X_CHIP_ID);
      errmsg = buf;
    }
    else if (BME68X_E_COM_FAIL == rslt) {
      errmsg = "does not answer";
    }
    else {
      errmsg = "init failed (BME68x API error " + std::to_string(rslt) + ")";
    }
    return false;
  }

  m_bBme688 = (BME68X_VARIANT_GAS_HIGH == m_dev.variant_id);
  if (!m_bBme688) {
    errmsg = "is a BME680, not a BME688: use the vscpl2drv-rpi-bme680 driver for it";
    return false;
  }
  m_bInitialized = true;
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// startMeasurement
//

bool
CBme688::startMeasurement(const bme688_settings_t &s, double ambient)
{
  if (!m_bInitialized) {
    return false;
  }
  m_settings = s;

  struct bme68x_conf conf;
  memset(&conf, 0, sizeof(conf));
  // The pressure and humidity are compensated with the temperature, so it
  // is always measured (x1 if it is not wanted)
  conf.os_temp = (BME68X_OS_NONE != s.osTemperature) ? s.osTemperature : BME68X_OS_1X;
  conf.os_pres = s.osPressure;
  conf.os_hum  = s.osHumidity;
  conf.filter  = s.filter;
  conf.odr     = BME68X_ODR_NONE;
  if (BME68X_OK != bme68x_set_conf(&conf, &m_dev)) {
    return false;
  }

  // The heater resistance is worked out from the ambient temperature
  if (ambient < -40) {
    ambient = -40;
  }
  else if (ambient > 85) {
    ambient = 85;
  }
  m_dev.amb_temp = static_cast<int8_t>(lround(ambient));

  struct bme68x_heatr_conf heatr;
  memset(&heatr, 0, sizeof(heatr));
  heatr.enable     = s.bGas ? BME68X_ENABLE : BME68X_DISABLE;
  heatr.heatr_temp = s.heaterTemp;
  heatr.heatr_dur  = s.heaterDuration;
  if (BME68X_OK != bme68x_set_heatr_conf(BME68X_FORCED_MODE, &heatr, &m_dev)) {
    return false;
  }

  return BME68X_OK == bme68x_set_op_mode(BME68X_FORCED_MODE, &m_dev);
}

///////////////////////////////////////////////////////////////////////////////
// readData
//

bool
CBme688::readData(bme688_data_t &data, bool &bReady)
{
  memset(&data, 0, sizeof(data));
  bReady = false;
  if (!m_bInitialized) {
    return false;
  }

  struct bme68x_data d;
  memset(&d, 0, sizeof(d));
  uint8_t n   = 0;
  int8_t rslt = bme68x_get_data(BME68X_FORCED_MODE, &d, &n, &m_dev);
  if (rslt < 0) {
    return false; // The chip did not answer
  }
  if ((BME68X_W_NO_NEW_DATA == rslt) || (0 == n)) {
    return true;
  }
  bReady = true;

  // A value whose oversampling is 0 is not measured (the chip gives a
  // placeholder that the compensation turns into a number)
  data.bTemperature  = (BME68X_OS_NONE != m_settings.osTemperature);
  data.temperature   = d.temperature;
  data.bPressure     = (BME68X_OS_NONE != m_settings.osPressure);
  data.pressure      = d.pressure;
  data.bHumidity     = (BME68X_OS_NONE != m_settings.osHumidity);
  data.humidity      = d.humidity;
  data.bHeatStable   = (0 != (d.status & BME68X_HEAT_STAB_MSK));
  data.bGas          = m_settings.bGas && (0 != (d.status & BME68X_GASM_VALID_MSK)) && data.bHeatStable;
  data.gasResistance = d.gas_resistance;

  return true;
}

///////////////////////////////////////////////////////////////////////////////
// measurementTime
//

int
CBme688::measurementTime(const bme688_settings_t &s)
{
  struct bme68x_conf conf;
  memset(&conf, 0, sizeof(conf));
  // The pressure and humidity are compensated with the temperature, so it
  // is always measured (x1 if it is not wanted)
  conf.os_temp = (BME68X_OS_NONE != s.osTemperature) ? s.osTemperature : BME68X_OS_1X;
  conf.os_pres = s.osPressure;
  conf.os_hum  = s.osHumidity;
  conf.filter  = s.filter;
  conf.odr     = BME68X_ODR_NONE;

  // The device is only used for warnings about the settings
  struct bme68x_dev dev;
  memset(&dev, 0, sizeof(dev));
  uint32_t us = bme68x_get_meas_dur(BME68X_FORCED_MODE, &conf, &dev);

  int ms = static_cast<int>((us + 999) / 1000);
  if (s.bGas) {
    ms += s.heaterDuration;
  }
  return ms;
}

///////////////////////////////////////////////////////////////////////////////
// oversamplingCode
//

int
CBme688::oversamplingCode(int factor)
{
  static const int factors[6] = { 0, 1, 2, 4, 8, 16 };
  for (int i = 0; i < 6; i++) {
    if (factors[i] == factor) {
      return i; // BME68X_OS_NONE ... BME68X_OS_16X
    }
  }
  return -1;
}

///////////////////////////////////////////////////////////////////////////////
// filterCode
//

int
CBme688::filterCode(int coefficient)
{
  static const int coefficients[8] = { 0, 1, 3, 7, 15, 31, 63, 127 };
  for (int i = 0; i < 8; i++) {
    if (coefficients[i] == coefficient) {
      return i; // BME68X_FILTER_OFF ... BME68X_FILTER_SIZE_127
    }
  }
  return -1;
}

///////////////////////////////////////////////////////////////////////////////
// simWrite
//

void
CBme688::simWrite(uint8_t reg, uint8_t value)
{
  if (BME68X_REG_SOFT_RESET == reg) {
    if (BME68X_SOFT_RESET_CMD == value) {
      // The configuration and the readings are cleared
      for (int r = BME68X_REG_FIELD0; r <= BME68X_REG_CONFIG; r++) {
        m_simRegs[r] = 0;
      }
      m_simGasStep = 0;
    }
    return;
  }

  m_simRegs[reg] = value;

  if ((BME68X_REG_CTRL_MEAS == reg) && (BME68X_FORCED_MODE == (value & 0x03))) {
    simMeasure();
    m_simRegs[BME68X_REG_CTRL_MEAS] = value & 0xFC; // Back to sleep
  }
}

///////////////////////////////////////////////////////////////////////////////
// simMeasure
//
// The raw readings that give the simulated values are found by bisection
// (each compensation is monotonic in its raw reading).
//

void
CBme688::simMeasure(void)
{
  const sim_calib_t &c = g_simCalib;
  bool bme688          = (BME68X_VARIANT_GAS_HIGH == m_simRegs[BME68X_REG_VARIANT_ID]);
  uint8_t osT          = (m_simRegs[BME68X_REG_CTRL_MEAS] >> 5) & 0x07;
  uint8_t osP          = (m_simRegs[BME68X_REG_CTRL_MEAS] >> 2) & 0x07;
  uint8_t osH          = m_simRegs[BME68X_REG_CTRL_HUM] & 0x07;

  // Temperature: rises with the reading
  uint32_t lo = 0, hi = 0xFFFFF;
  double tfine = 0;
  while (lo < hi) {
    uint32_t mid = (lo + hi) / 2;
    if (simCalcTemperature(c, mid, tfine) < m_simTemperature) {
      lo = mid + 1;
    }
    else {
      hi = mid;
    }
  }
  uint32_t adcTemp = lo;
  simCalcTemperature(c, adcTemp, tfine);

  // Pressure: falls as the reading rises
  lo = 0;
  hi = 0xFFFFF;
  while (lo < hi) {
    uint32_t mid = (lo + hi) / 2;
    if (simCalcPressure(c, mid, tfine) > m_simPressure) {
      lo = mid + 1;
    }
    else {
      hi = mid;
    }
  }
  uint32_t adcPres = lo;

  // Humidity: rises with the reading
  lo = 0;
  hi = 0xFFFF;
  while (lo < hi) {
    uint32_t mid = (lo + hi) / 2;
    if (simCalcHumidity(c, static_cast<uint16_t>(mid), tfine) < m_simHumidity) {
      lo = mid + 1;
    }
    else {
      hi = mid;
    }
  }
  uint16_t adcHum = static_cast<uint16_t>(lo);

  if (0 == osT) {
    adcTemp = SIM_SKIPPED_20BIT;
  }
  if (0 == osP) {
    adcPres = SIM_SKIPPED_20BIT;
  }
  if (0 == osH) {
    adcHum = SIM_SKIPPED_16BIT;
  }

  m_simRegs[0x1F] = (adcPres >> 12) & 0xFF;
  m_simRegs[0x20] = (adcPres >> 4) & 0xFF;
  m_simRegs[0x21] = static_cast<uint8_t>((adcPres & 0x0F) << 4);
  m_simRegs[0x22] = (adcTemp >> 12) & 0xFF;
  m_simRegs[0x23] = (adcTemp >> 4) & 0xFF;
  m_simRegs[0x24] = static_cast<uint8_t>((adcTemp & 0x0F) << 4);
  m_simRegs[0x25] = (adcHum >> 8) & 0xFF;
  m_simRegs[0x26] = adcHum & 0xFF;

  // Gas: the range that puts the reading nearest the middle of its span,
  // then the reading by bisection. Only with the gas measurement and the
  // heater on, and a heater set-point. The ohm values are taken in turn.
  uint8_t gasMsb = 0, gasLsb = 0;
  uint8_t runGas = bme688 ? SIM_RUN_GAS_688 : SIM_RUN_GAS_680;
  if ((m_simRegs[BME68X_REG_CTRL_GAS_1] & runGas) && !(m_simRegs[BME68X_REG_CTRL_GAS_0] & SIM_HEAT_OFF) &&
      m_simRegs[BME68X_REG_RES_HEAT0] && m_simRegs[BME68X_REG_GAS_WAIT0] && !m_simGas.empty()) {
    double gas        = m_simGas[m_simGasStep % m_simGas.size()];
    m_simGasStep      = (m_simGasStep + 1) % m_simGas.size();
    uint8_t bestRange = 0;
    uint16_t bestAdc  = 0;
    int bestDist      = 100000;
    for (uint8_t range = 0; range < 16; range++) {
      // Falls as the reading rises
      uint32_t a = 0, b = 1023;
      while (a < b) {
        uint32_t mid = (a + b) / 2;
        double r     = bme688 ? simCalcGasResistance688(static_cast<uint16_t>(mid), range)
                              : simCalcGasResistance(c, static_cast<uint16_t>(mid), range);
        if (r > gas) {
          a = mid + 1;
        }
        else {
          b = mid;
        }
      }
      int dist = abs(static_cast<int>(a) - 512);
      if ((a > 0) && (a < 1023) && (dist < bestDist)) {
        bestDist  = dist;
        bestRange = range;
        bestAdc   = static_cast<uint16_t>(a);
      }
    }
    gasMsb = static_cast<uint8_t>(bestAdc >> 2);
    gasLsb = static_cast<uint8_t>(((bestAdc & 0x03) << 6) | BME68X_GASM_VALID_MSK | BME68X_HEAT_STAB_MSK | bestRange);
  }
  m_simRegs[0x2A] = bme688 ? 0 : gasMsb;
  m_simRegs[0x2B] = bme688 ? 0 : gasLsb;
  m_simRegs[0x2C] = bme688 ? gasMsb : 0;
  m_simRegs[0x2D] = bme688 ? gasLsb : 0;

  m_simRegs[BME68X_REG_FIELD0] = BME68X_NEW_DATA_MSK;
  m_simRegs[0x1E]++; // Measurement index
}
