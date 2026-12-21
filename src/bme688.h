// bme688.h:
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
//  One Bosch BME688 environmental sensor (temperature, humidity, pressure and
//  gas resistance) on a Linux I2C bus (/dev/i2c-N) or SPI bus
//  (/dev/spidevB.C), read with Bosch Sensortec's BME68x Sensor API
//  (https://github.com/boschsensortec/BME68x_SensorAPI, BSD-3-Clause): this
//  class gives it the bus (read, write and delay functions) and uses it for
//  the reset, the calibration data, the settings, the heater, the forced mode
//  measurement and the compensation.
//
//  Also a simulated sensor for tests ("simulate:<°C>,<%RH>,<Pa>[,<ohm>[/<ohm>
//  ...][,bme680]]", "simulate:none"): it has the chip's registers and
//  calibration data, and the values it is given are turned into the raw
//  readings the chip would give, so Bosch's code reads and compensates it as a
//  real chip. Its gas measurements take the ohm values in turn (one for each
//  heater step); ",bme680" makes it a BME680, which init() refuses.
// ----------------------------------------------------------------------------

#if !defined(VSCP_BME688_H__INCLUDED_)
#define VSCP_BME688_H__INCLUDED_

#include <stdint.h>
#include <string>
#include <vector>

#include "bme68x.h"

#include "i2c.h"
#include "spi.h"

// Device name prefix of simulated sensors
#define BME688_SIMULATE "simulate:"

// Device name prefix of SPI devices
#define BME688_SPIDEV "/dev/spidev"

// The I2C addresses of the BME688 (SDO pin low and high)
#define BME688_ADDRESS_LOW  BME68X_I2C_ADDR_LOW
#define BME688_ADDRESS_HIGH BME68X_I2C_ADDR_HIGH

// Heater limits
#define BME688_HEATER_TEMP_MAX     400  // °C
#define BME688_HEATER_DURATION_MAX 4032 // ms

///////////////////////////////////////////////////////////////////////////////
// bme688_settings_t
//
// How a measurement is made
//

struct bme688_settings_t {
  uint8_t osTemperature;   // Oversampling (BME68X_OS_*): 0 skip, 1 x1, 2 x2, 3 x4, 4 x8, 5 x16
  uint8_t osPressure;      // Oversampling
  uint8_t osHumidity;      // Oversampling
  uint8_t filter;          // IIR filter (BME68X_FILTER_*, 0-7: coefficient 0, 1, 3, 7, 15, 31, 63, 127)
  bool bGas;               // Measure the gas resistance
  uint16_t heaterTemp;     // Heater temperature (°C, at most 400)
  uint16_t heaterDuration; // Heater duration (ms, at most 4032)
};

///////////////////////////////////////////////////////////////////////////////
// bme688_data_t
//
// The compensated readings of one measurement
//

struct bme688_data_t {
  bool bTemperature;    // A temperature was measured
  double temperature;   // °C
  bool bPressure;       // A pressure was measured
  double pressure;      // Pa
  bool bHumidity;       // A humidity was measured
  double humidity;      // %RH
  bool bGas;            // A gas resistance was measured, and is valid
  bool bHeatStable;     // The heater reached its temperature
  double gasResistance; // Ohm
};

///////////////////////////////////////////////////////////////////////////////
// CBme688
//

class CBme688 {

public:
  CBme688(void);
  ~CBme688(void);

  /*!
    @brief Open the sensor (the bus only: init() talks to the chip)
    @param device The I2C bus (/dev/i2c-N), the SPI device (/dev/spidevB.C)
      or a simulated sensor (it answers at address 0x76)
    @param address The I2C address (0x76 or 0x77), not used with SPI
    @param spiSpeed SPI clock in Hz
    @param errmsg Set to a description of the problem if the open fails
    @return true on success
  */
  bool open(const std::string &device, uint8_t address, uint32_t spiSpeed, std::string &errmsg);

  /*!
    @brief Close the sensor
  */
  void close(void);

  /*!
    @brief Check if the sensor is open
  */
  bool isOpen(void) const { return m_bOpen; }

  /*!
    @brief Check that a BME680 or BME688 answers (chip id 0x61; init() tells
      them apart). Only reads the chip id: nothing is written to the device.
    @return true if it does
  */
  bool probe(void);

  /*!
    @brief Reset the chip, check its id and read its calibration data
      (bme68x_init). A BME680 is refused (errmsg says so).
    @param errmsg Set to a description of the problem if it fails
    @return true on success
  */
  bool init(std::string &errmsg);

  /*!
    @brief Check that init() has been done
  */
  bool isInitialized(void) const { return m_bInitialized; }

  /*!
    @brief Forget the init (the chip must be set up again)
  */
  void setUninitialized(void) { m_bInitialized = false; }

  /*!
    @brief Check if the chip is a BME688
  */
  bool isBme688(void) const { return m_bBme688; }

  /*!
    @brief The chip name (BME680 or BME688)
  */
  const char *chipName(void) const { return m_bBme688 ? "BME688" : "BME680"; }

  /*!
    @brief Start a forced mode measurement
    @param settings How to measure
    @param ambient The ambient temperature (°C), for the heater
    @return true if the chip took the settings
  */
  bool startMeasurement(const bme688_settings_t &settings, double ambient);

  /*!
    @brief Read the measurement
    @param data The compensated readings
    @param bReady Set to true if the measurement was done (new data)
    @return true if the chip answered
  */
  bool readData(bme688_data_t &data, bool &bReady);

  /*!
    @brief The time a measurement takes, in ms (with the heater time)
  */
  static int measurementTime(const bme688_settings_t &settings);

  /*!
    @brief Oversampling register code from a factor (0, 1, 2, 4, 8, 16)
    @return The code, or -1 if the factor is not one of them
  */
  static int oversamplingCode(int factor);

  /*!
    @brief IIR filter register code from a coefficient (0, 1, 3, 7, 15, 31,
      63, 127)
    @return The code, or -1 if the coefficient is not one of them
  */
  static int filterCode(int coefficient);

  /*!
    @brief The device name (bus or simulated sensor)
  */
  const std::string &getDevice(void) const { return m_device; }

  /*!
    @brief The I2C address
  */
  uint8_t getAddress(void) const { return m_address; }

  /*!
    @brief True if the sensor is on an SPI bus
  */
  bool isSpi(void) const { return BUS_SPI == m_bus; }

private:
  // The bus functions of the Bosch API (intf_ptr is the CBme688)
  static BME68X_INTF_RET_TYPE busRead(uint8_t reg, uint8_t *pdata, uint32_t len, void *intf_ptr);
  static BME68X_INTF_RET_TYPE busWrite(uint8_t reg, const uint8_t *pdata, uint32_t len, void *intf_ptr);
  static void busDelay(uint32_t period, void *intf_ptr);

  /*!
    @brief Simulated sensor: a register was written
  */
  void simWrite(uint8_t reg, uint8_t value);

  /*!
    @brief Simulated sensor: make a measurement (fill in the readings)
  */
  void simMeasure(void);

  enum busType { BUS_I2C, BUS_SPI, BUS_SIM };

  std::string m_device;         // Device name
  uint8_t m_address;            // I2C address
  busType m_bus;                // The kind of bus
  CI2c m_i2c;                   // The I2C bus
  CSpi m_spi;                   // The SPI bus
  bool m_bOpen;                 // True when open
  bool m_bInitialized;          // True when the calibration data has been read
  bool m_bBme688;               // The chip is a BME688
  struct bme68x_dev m_dev;      // The Bosch API's device
  bme688_settings_t m_settings; // Settings of the last measurement

  // Simulated sensor
  bool m_bSimPresent;      // A simulated sensor answers
  uint8_t m_simRegs[256];  // Its registers
  double m_simTemperature; // °C
  double m_simHumidity;    // %RH
  double m_simPressure;    // Pa
  std::vector<double> m_simGas; // Ohm of each gas measurement in turn (empty: no gas resistance)
  size_t m_simGasStep;          // The one the next gas measurement gives
};

#endif // !defined(VSCP_BME688_H__INCLUDED_)
