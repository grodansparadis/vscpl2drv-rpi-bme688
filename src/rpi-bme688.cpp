// rpi-bme688.cpp:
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
//  The main driver class of the BME688 driver. It finds the BME688 sensors,
//  makes forced mode measurements in each at the configured interval, one
//  for each step of the heater profile, and sends temperature, humidity,
//  pressure, sea level pressure, altitude, dew point and the gas resistance
//  of each heater step to the host as measurement events.
// ----------------------------------------------------------------------------

#include <fstream>
#include <chrono>
#include <cmath>
#include <set>
#include <thread>
#include <iostream>
#include <string>

#include <limits.h>
#include <stdlib.h>
#include <string.h>

#include <sys/stat.h>
#include <sys/types.h>
#include <glob.h>
#include <unistd.h>

#include <vscp.h>
#include <vscphelper.h>

#include "spdlog/async.h"
#include "spdlog/sinks/rotating_file_sink.h"
#include "spdlog/sinks/stdout_color_sinks.h"

#include "rpi-bme688.h"

// Read an optional value from the configuration. A value of the wrong type or
// out of range is logged and the default is kept.
template<typename T>
static void
readConfigValue(const json &j, const char *name, T &value)
{
  if (!j.contains(name)) {
    return;
  }
  try {
    value = j[name].get<T>();
  }
  catch (const std::exception &ex) {
    spdlog::error("ReadConfig: Failed to read '{}' Error='{}'", name, ex.what());
  }
}

// Read a byte (0-255) from the configuration
static void
readConfigByte(const json &j, const char *name, uint8_t &value)
{
  int v = value;
  readConfigValue(j, name, v);
  if ((v < 0) || (v > 255)) {
    spdlog::error("ReadConfig: '{}' must be 0-255, is {}. {} is used.", name, v, value);
    return;
  }
  value = static_cast<uint8_t>(v);
}

// Read an I2C address: a number (16) or a string ("0x10", "16")
static void
readConfigAddress(const json &j, const char *name, uint8_t &value)
{
  if (!j.contains(name)) {
    return;
  }
  long v = -1;
  if (j[name].is_number_integer()) {
    v = j[name].get<long>();
  }
  else if (j[name].is_string()) {
    std::string str = j[name].get<std::string>();
    char *pend      = NULL;
    v               = strtol(str.c_str(), &pend, 0);
    if ((NULL == pend) || (0 != *pend) || str.empty()) {
      v = -1;
    }
  }
  if ((v < 0x03) || (v > 0x77)) {
    spdlog::error("ReadConfig: '{}' must be an I2C address (0x03-0x77). 0x{:02X} is used.", name, value);
    return;
  }
  value = static_cast<uint8_t>(v);
}

// The measurements: configuration name, VSCP type and default sensor index.
// The gas is last, so the indexes of its heater steps (6, 7, ...) follow.
static const struct {
  const char *name;
  uint16_t type;
  uint8_t index;
} g_measurements[MEAS_COUNT] = {
  { "temperature", VSCP_TYPE_MEASUREMENT_TEMPERATURE, 0 },
  { "humidity", VSCP_TYPE_MEASUREMENT_HUMIDITY, 1 },
  { "pressure", VSCP_TYPE_MEASUREMENT_PRESSURE, 2 },
  { "sea-level-pressure", VSCP_TYPE_MEASUREMENT_PRESSURE, 3 },
  { "altitude", VSCP_TYPE_MEASUREMENT_ALTITUDE, 4 },
  { "dewpoint", VSCP_TYPE_MEASUREMENT_DEWPOINT, 5 },
  { "gas", VSCP_TYPE_MEASUREMENT_ELECTRICAL_RESISTANCE, 6 },
};

// Read the "measurements" object: for each measurement "enable", "index"
// and "guid-id". Measurements that are not in it are kept.
static void
readConfigMeasurements(const json &j, measurement_t *pmeas)
{
  if (!j.contains("measurements")) {
    return;
  }
  const json &jm = j["measurements"];
  if (!jm.is_object()) {
    spdlog::error("ReadConfig: 'measurements' must be an object.");
    return;
  }
  for (auto it = jm.begin(); it != jm.end(); ++it) {
    int id = -1;
    for (int i = 0; i < MEAS_COUNT; i++) {
      if (it.key() == g_measurements[i].name) {
        id = i;
      }
    }
    if (id < 0) {
      spdlog::error("ReadConfig: '{}' is not a measurement (temperature, humidity, pressure, sea-level-pressure, "
                    "altitude, dewpoint or gas).",
                    it.key());
      continue;
    }
    const json &jv = it.value();
    if (jv.is_boolean()) {
      // "temperature" : false is short for { "enable" : false }
      pmeas[id].bEnable = jv.get<bool>();
      continue;
    }
    if (!jv.is_object()) {
      spdlog::error("ReadConfig: measurement '{}' must be an object.", it.key());
      continue;
    }
    readConfigValue(jv, "enable", pmeas[id].bEnable);
    readConfigByte(jv, "index", pmeas[id].index);
    int guidId = pmeas[id].guidId;
    readConfigValue(jv, "guid-id", guidId);
    if ((guidId < -1) || (guidId > 0xFFFF)) {
      spdlog::error("ReadConfig: 'guid-id' of '{}' must be -1 (the driver GUID) or 0-65535.", it.key());
    }
    else {
      pmeas[id].guidId = guidId;
    }
  }
}

// Read an oversampling factor (0 = skip, 1, 2, 4, 8, 16) into its code
static void
readConfigOversampling(const json &j, const char *name, uint8_t &code)
{
  static const int factors[6] = { 0, 1, 2, 4, 8, 16 };
  int factor                  = factors[code % 6];
  readConfigValue(j, name, factor);
  int c = CBme688::oversamplingCode(factor);
  if (c < 0) {
    spdlog::error("ReadConfig: '{}' must be 0, 1, 2, 4, 8 or 16. {} is used.", name, factors[code % 6]);
    return;
  }
  code = static_cast<uint8_t>(c);
}

// The driver's logger is the default spdlog logger of the library. When an
// instance is closed it is replaced by one without sinks, so a later
// instance in the same process (a driver restart, a failed open followed by
// a new one) can log and set up its own. spdlog::shutdown() is not used: it
// would destroy the thread pool another instance may still use.
static void
releaseLogger(void)
{
  spdlog::drop("logger");
  spdlog::drop("vscpl2drv-rpi-bme688-idle");
  spdlog::set_default_logger(std::make_shared<spdlog::logger>("vscpl2drv-rpi-bme688-idle"));
}

// Forward declaration of worker thread
void *
workerThread(void *pData);

////////////////////////////////////////////////////////////////////////////////
// Constructor
//

CBme688Drv::CBme688Drv(void)
{
  m_bQuit = false;

  vscp_clearVSCPFilter(&m_rxfilter); // Accept all events

  m_workerThread = 0;
  m_bDebug       = false;
  m_bWriteEnable = false;
  m_maxQueueSize = MAX_ITEMS_IN_QUEUE;

  // Initialise semaphores
  sem_init(&m_semSendQueue, 0, 0);
  sem_init(&m_semReceiveQueue, 0, 0);

  // Initialise mutexes
  pthread_mutex_init(&m_mutexSendQueue, NULL);
  pthread_mutex_init(&m_mutexReceiveQueue, NULL);

  // Setting up logging defaults
  m_bConsoleLogEnable = true;
  m_consoleLogLevel   = spdlog::level::info;
  m_consoleLogPattern = "[vscpl2drv-rpi-bme688: %c] [%^%l%$] %v";

  m_bEnableFileLog   = false;
  m_fileLogLevel     = spdlog::level::info;
  m_fileLogPattern   = "[vscpl2drv-rpi-bme688: %c] [%^%l%$] %v";
  m_path_to_log_file = "/tmp/vscpl2drv-rpi-bme688.log";
  m_max_log_size     = 5242880; // 5 MB
  m_max_log_files    = 7;

  // Init logging pool
  if (nullptr == spdlog::thread_pool()) {
    spdlog::init_thread_pool(8192, 1);
  }

  // Flush log every five seconds
  spdlog::flush_every(std::chrono::seconds(5));

  ////////////////////////////////////////////////////////
  //      Log files are configured in doLoadConfig      //
  ////////////////////////////////////////////////////////

  // Sensor defaults
  m_interval              = 60;
  m_vscpClass             = VSCP_CLASS1_MEASUREMENT;
  m_coding                = measurementCoding::FLOAT;
  m_temperatureUnit       = UNIT_CELSIUS;
  m_index                 = 0;
  m_zone                  = 0;
  m_subzone               = 0;
  m_temperatureCorrection = 0;
  m_height                = 0;
  m_seaLevelPressure      = BME688_STD_SEA_LEVEL_PRESSURE;
  for (int i = 0; i < MEAS_COUNT; i++) {
    m_meas[i].bEnable = true;
    m_meas[i].index   = g_measurements[i].index;
    m_meas[i].guidId  = -1;
  }
  // The settings of the Adafruit BME680 library, which vscp-python-sensor-
  // bme680 used: oversampling x8 temperature, x4 pressure, x2 humidity, IIR
  // filter coefficient 3, heater 320 °C for 150 ms (one heater step)
  m_settings.osTemperature  = 4;
  m_settings.osPressure     = 3;
  m_settings.osHumidity     = 2;
  m_settings.filter         = 2;
  m_settings.bGas           = true;
  m_settings.heaterTemp     = 320;
  m_settings.heaterDuration = 150;
  m_profile                 = { { 320, 150 } };
  m_spiSpeed                = BME688_SPI_SPEED;
  m_bAutodetect             = true;
  m_bReportErrors           = true;
  m_j_sensors               = json::array();
}

////////////////////////////////////////////////////////////////////////////////
// Destructor
//

CBme688Drv::~CBme688Drv(void)
{
  close();

  sem_destroy(&m_semSendQueue);
  sem_destroy(&m_semReceiveQueue);

  pthread_mutex_destroy(&m_mutexSendQueue);
  pthread_mutex_destroy(&m_mutexReceiveQueue);

  // Clear send queue
  while (!m_sendQueue.empty()) {
    vscpEvent *pEvent = m_sendQueue.front();
    m_sendQueue.pop_front();
    vscp_deleteEvent_v2(&pEvent);
  }

  // Clear receive queue
  while (!m_receiveQueue.empty()) {
    vscpEvent *pEvent = m_receiveQueue.front();
    m_receiveQueue.pop_front();
    vscp_deleteEvent_v2(&pEvent);
  }
}

////////////////////////////////////////////////////////////////////////////////
// open
//

int
CBme688Drv::open(std::string &path, const uint8_t *pguid)
{
  int rv;

  // Must have a valid GUID
  if (NULL == pguid) {
    return VSCP_ERROR_PARAMETER;
  }

  // Set GUID
  m_guid.getFromArray(pguid);

  // Save path for config file
  m_path = path;

  // Read configuration file
  if (VSCP_ERROR_SUCCESS != (rv = doLoadConfig(path))) {
    spdlog::error("[vscpl2drv-rpi-bme688] Failed to load configuration file.");
    return rv;
  }

  // Open the converters
  if (0 == openSensors()) {
    spdlog::critical("[vscpl2drv-rpi-bme688] No BME688 found. Check the wiring, that I2C (or SPI) is enabled and "
                     "the 'sensors' and 'autodetect' settings.");
    closeSensors();
    releaseLogger();
    return VSCP_ERROR_INIT_FAIL;
  }

  // Start the worker thread
  if (VSCP_ERROR_SUCCESS != start()) {
    spdlog::critical("[vscpl2drv-rpi-bme688] Failed to start driver.");
    closeSensors();
    releaseLogger();
    return VSCP_ERROR_INIT_FAIL;
  }

  // Everything is OK
  m_bQuit = false;

  return VSCP_ERROR_SUCCESS;
}

////////////////////////////////////////////////////////////////////////////////
// close
//

int
CBme688Drv::close(void)
{
  // Do nothing if already terminated
  if (m_bQuit) {
    releaseLogger();
    return VSCP_ERROR_SUCCESS;
  }

  // Stop the worker thread
  stop();

  closeSensors();

  releaseLogger();

  return VSCP_ERROR_SUCCESS;
}

///////////////////////////////////////////////////////////////////////////////
// doLoadConfig
//

int
CBme688Drv::doLoadConfig(std::string &path)
{
  // Take away possible whitespace
  vscp_trim(path);

  // If first character of path is "{" we expect path to be a JSON
  // configuration string for us to parse
  if ('{' == path.at(0)) {
    spdlog::info("Configuration appears to be a JSON string.");
    try {
      m_j_config = json::parse(path);
    }
    catch (const json::parse_error &) {
      spdlog::critical("Failed to parse JSON configuration.");
      return VSCP_ERROR_PARSING;
    }
    catch (std::exception &e) {
      spdlog::critical("Failed to parse configuration. Exception='{}'", e.what());
      return VSCP_ERROR_PARSING;
    }
    catch (...) {
      spdlog::critical("Failed to parse configuration due to unknown error.");
      return VSCP_ERROR_PARSING;
    }
  }
  // If path is a file read it
  else if (vscp_fileExists(path)) {
    spdlog::info("Configuration appears to be a file.");
    try {
      std::ifstream in(path, std::ifstream::in);
      in >> m_j_config;
    }
    catch (const json::parse_error &) {
      spdlog::critical("Failed to parse JSON configuration.");
      return VSCP_ERROR_PARSING;
    }
    catch (std::exception &e) {
      spdlog::critical("Failed to parse configuration. Exception='{}'", e.what());
      return VSCP_ERROR_PARSING;
    }
    catch (...) {
      spdlog::critical("Failed to parse configuration due to unknown error.");
      return VSCP_ERROR_PARSING;
    }
  }
  else {
    // Configuration file does not exist
    return VSCP_ERROR_PARAMETER;
  }

  // Enable extra debug output
  if (m_j_config.contains("debug")) {
    try {
      m_bDebug = m_j_config["debug"].get<bool>();
    }
    catch (const std::exception &ex) {
      spdlog::error("ReadConfig: Failed to read 'debug' Error='{0}'", ex.what());
    }
    catch (...) {
      spdlog::error("ReadConfig: Failed to read 'debug' due to unknown error.");
    }
  }
  else {
    spdlog::warn("ReadConfig: Failed to read 'debug' Defaults will be used.");
  }

  // write
  if (m_j_config.contains("write")) {
    try {
      m_bWriteEnable = m_j_config["write"].get<bool>();
    }
    catch (const std::exception &ex) {
      spdlog::error("ReadConfig: Failed to read 'write' Error='{0}'", ex.what());
    }
    catch (...) {
      spdlog::error("ReadConfig: Failed to read 'write' due to unknown error.");
    }
  }
  else {
    spdlog::warn("ReadConfig: Failed to read 'write' Defaults will be used.");
  }

  // Receive filter
  if (m_j_config.contains("rx-filter")) {
    try {
      std::string filter = m_j_config["rx-filter"].get<std::string>();
      if (!vscp_readFilterFromString(&m_rxfilter, filter.c_str())) {
        spdlog::error("ReadConfig: Failed to parse 'rx-filter' filter='{}'", filter);
      }
    }
    catch (const std::exception &ex) {
      spdlog::error("ReadConfig: Failed to read 'rx-filter' Error='{}'", ex.what());
    }
    catch (...) {
      spdlog::error("ReadConfig: Failed to read 'rx-filter' due to unknown error.");
    }
  }
  else {
    spdlog::warn("ReadConfig: Failed to read 'rx-filter' Defaults will be used.");
  }

  // Max queue size
  if (m_j_config.contains("max-queue-size")) {
    try {
      m_maxQueueSize = m_j_config["max-queue-size"].get<uint16_t>();
    }
    catch (const std::exception &ex) {
      spdlog::error("ReadConfig: Failed to read 'max-queue-size' Error='{}'", ex.what());
    }
    catch (...) {
      spdlog::error("ReadConfig: Failed to read 'max-queue-size' due to unknown error.");
    }
  }

  // Measurement interval in seconds
  readConfigValue(m_j_config, "interval", m_interval);
  if (m_interval < BME688_MIN_INTERVAL) {
    spdlog::error("ReadConfig: 'interval' must be at least {} s.", BME688_MIN_INTERVAL);
    m_interval = BME688_MIN_INTERVAL;
  }

  // Class of the measurement events
  int vscpClass = m_vscpClass;
  readConfigValue(m_j_config, "vscp-class", vscpClass);
  switch (vscpClass) {
    case VSCP_CLASS1_MEASUREMENT:
    case VSCP_CLASS1_MEASUREMENT64:
    case VSCP_CLASS1_MEASUREZONE:
    case VSCP_CLASS1_MEASUREMENT32:
    case VSCP_CLASS2_MEASUREMENT_STR:
    case VSCP_CLASS2_MEASUREMENT_FLOAT:
      m_vscpClass = static_cast<uint16_t>(vscpClass);
      break;
    default:
      spdlog::error("ReadConfig: 'vscp-class' {} is not supported (10, 60, 65, 70, 1040 or 1060). 10 is used.",
                    vscpClass);
      m_vscpClass = VSCP_CLASS1_MEASUREMENT;
      break;
  }

  // Data coding of CLASS1.MEASUREMENT
  std::string coding = "float";
  readConfigValue(m_j_config, "coding", coding);
  vscp_makeLower(coding);
  if ("float" == coding) {
    m_coding = measurementCoding::FLOAT;
  }
  else if ("string" == coding) {
    m_coding = measurementCoding::STRING;
  }
  else if ("normalized" == coding) {
    m_coding = measurementCoding::NORMALIZED;
  }
  else {
    spdlog::error("ReadConfig: 'coding' must be float, string or normalized. float is used.");
    m_coding = measurementCoding::FLOAT;
  }

  // Unit of the temperature and the dew point
  std::string unit = "C";
  readConfigValue(m_j_config, "temperature-unit", unit);
  vscp_makeUpper(unit);
  if (("C" == unit) || ("CELSIUS" == unit)) {
    m_temperatureUnit = UNIT_CELSIUS;
  }
  else if (("K" == unit) || ("KELVIN" == unit)) {
    m_temperatureUnit = UNIT_KELVIN;
  }
  else if (("F" == unit) || ("FAHRENHEIT" == unit)) {
    m_temperatureUnit = UNIT_FAHRENHEIT;
  }
  else {
    spdlog::error("ReadConfig: 'temperature-unit' must be C, K or F. C is used.");
    m_temperatureUnit = UNIT_CELSIUS;
  }

  readConfigByte(m_j_config, "index", m_index);
  readConfigByte(m_j_config, "zone", m_zone);
  readConfigByte(m_j_config, "subzone", m_subzone);
  readConfigValue(m_j_config, "temperature-correction", m_temperatureCorrection);
  readConfigValue(m_j_config, "height", m_height);
  readConfigValue(m_j_config, "sea-level-pressure", m_seaLevelPressure);
  if (m_seaLevelPressure <= 0) {
    spdlog::error("ReadConfig: 'sea-level-pressure' must be a pressure in Pa. {} is used.",
                  BME688_STD_SEA_LEVEL_PRESSURE);
    m_seaLevelPressure = BME688_STD_SEA_LEVEL_PRESSURE;
  }
  readConfigMeasurements(m_j_config, m_meas);

  // How the sensors measure
  readConfigOversampling(m_j_config, "oversampling-temperature", m_settings.osTemperature);
  readConfigOversampling(m_j_config, "oversampling-humidity", m_settings.osHumidity);
  readConfigOversampling(m_j_config, "oversampling-pressure", m_settings.osPressure);
  static const int coefficients[8] = { 0, 1, 3, 7, 15, 31, 63, 127 };
  int filter                       = coefficients[m_settings.filter & 7];
  readConfigValue(m_j_config, "filter", filter);
  if (CBme688::filterCode(filter) < 0) {
    spdlog::error("ReadConfig: 'filter' must be 0, 1, 3, 7, 15, 31, 63 or 127. {} is used.",
                  coefficients[m_settings.filter & 7]);
  }
  else {
    m_settings.filter = static_cast<uint8_t>(CBme688::filterCode(filter));
  }
  readConfigValue(m_j_config, "gas", m_settings.bGas);
  int heaterTemp = m_settings.heaterTemp;
  readConfigValue(m_j_config, "heater-temperature", heaterTemp);
  if ((heaterTemp < 200) || (heaterTemp > BME688_HEATER_TEMP_MAX)) {
    spdlog::error("ReadConfig: 'heater-temperature' must be 200-{} °C. {} is used.",
                  BME688_HEATER_TEMP_MAX,
                  m_settings.heaterTemp);
  }
  else {
    m_settings.heaterTemp = static_cast<uint16_t>(heaterTemp);
  }
  int heaterDuration = m_settings.heaterDuration;
  readConfigValue(m_j_config, "heater-duration", heaterDuration);
  if ((heaterDuration < 1) || (heaterDuration > BME688_HEATER_DURATION_MAX)) {
    spdlog::error("ReadConfig: 'heater-duration' must be 1-{} ms. {} is used.",
                  BME688_HEATER_DURATION_MAX,
                  m_settings.heaterDuration);
  }
  else {
    m_settings.heaterDuration = static_cast<uint16_t>(heaterDuration);
  }
  // The heater profile: one forced measurement for each step. Without it,
  // one step with heater-temperature and heater-duration.
  m_profile = { { m_settings.heaterTemp, m_settings.heaterDuration } };
  if (m_j_config.contains("heater-profile")) {
    const json &jp = m_j_config["heater-profile"];
    std::vector<heater_step_t> profile;
    bool ok = jp.is_array() && !jp.empty() && (jp.size() <= BME688_MAX_HEATER_STEPS);
    for (size_t i = 0; ok && (i < jp.size()); i++) {
      int temp = -1, duration = -1;
      if (jp[i].is_object()) {
        readConfigValue(jp[i], "temperature", temp);
        readConfigValue(jp[i], "duration", duration);
      }
      ok = (temp >= 200) && (temp <= BME688_HEATER_TEMP_MAX) && (duration >= 1) &&
           (duration <= BME688_HEATER_DURATION_MAX);
      profile.push_back({ static_cast<uint16_t>(temp), static_cast<uint16_t>(duration) });
    }
    if (ok) {
      m_profile = profile;
    }
    else {
      spdlog::error("ReadConfig: 'heater-profile' must be a list of 1-{} steps, each with 'temperature' (200-{} °C) "
                    "and 'duration' (1-{} ms). One step of {} °C for {} ms is used.",
                    BME688_MAX_HEATER_STEPS,
                    BME688_HEATER_TEMP_MAX,
                    BME688_HEATER_DURATION_MAX,
                    m_settings.heaterTemp,
                    m_settings.heaterDuration);
    }
  }
  int readingTime = 0;
  for (size_t i = 0; i < stepCount(); i++) {
    readingTime += CBme688::measurementTime(stepSettings(i));
  }
  if (readingTime > m_interval * 1000) {
    spdlog::warn("ReadConfig: a reading takes {} ms (all heater steps), more than 'interval'. The readings come "
                 "{} ms apart.",
                 readingTime,
                 readingTime);
  }

  readConfigValue(m_j_config, "spi-speed", m_spiSpeed);

  readConfigValue(m_j_config, "autodetect", m_bAutodetect);
  readConfigValue(m_j_config, "autodetect-devices", m_autodetectDevices);
  readConfigValue(m_j_config, "report-errors", m_bReportErrors);

  if (m_j_config.contains("sensors")) {
    if (m_j_config["sensors"].is_array()) {
      m_j_sensors = m_j_config["sensors"];
    }
    else {
      spdlog::error("ReadConfig: 'sensors' must be a list.");
    }
  }

  ///////////////////////////////////////////////////////////////////////////
  //                             Logging
  ///////////////////////////////////////////////////////////////////////////

  if (m_j_config.contains("logging") && m_j_config["logging"].is_object()) {

    json j = m_j_config["logging"];

    // Logging: file-enable-log
    if (j.contains("file-enable-log")) {
      try {
        m_bEnableFileLog = j["file-enable-log"].get<bool>();
      }
      catch (const std::exception &ex) {
        spdlog::error("ReadConfig: Failed to read 'file-enable-log' Error='{}'", ex.what());
      }
      catch (...) {
        spdlog::error("ReadConfig: Failed to read 'file-enable-log' due to unknown error.");
      }
    }

    // Logging: file-log-level
    if (j.contains("file-log-level")) {
      std::string str;
      try {
        str = j["file-log-level"].get<std::string>();
      }
      catch (const std::exception &ex) {
        spdlog::error("ReadConfig: Failed to read 'file-log-level' Error='{0}'", ex.what());
      }
      catch (...) {
        spdlog::error("ReadConfig: Failed to read 'file-log-level' due to unknown error.");
      }
      vscp_makeLower(str);
      if (std::string::npos != str.find("off")) {
        m_fileLogLevel = spdlog::level::off;
      }
      else if (std::string::npos != str.find("critical")) {
        m_fileLogLevel = spdlog::level::critical;
      }
      else if (std::string::npos != str.find("err")) {
        m_fileLogLevel = spdlog::level::err;
      }
      else if (std::string::npos != str.find("warn")) {
        m_fileLogLevel = spdlog::level::warn;
      }
      else if (std::string::npos != str.find("info")) {
        m_fileLogLevel = spdlog::level::info;
      }
      else if (std::string::npos != str.find("debug")) {
        m_fileLogLevel = spdlog::level::debug;
      }
      else if (std::string::npos != str.find("trace")) {
        m_fileLogLevel = spdlog::level::trace;
      }
      else {
        spdlog::error("ReadConfig: LOGGING 'file-log-level' has invalid value [{}]. Default value used.", str);
      }
    }

    // Logging: file-pattern
    if (j.contains("file-pattern")) {
      try {
        m_fileLogPattern = j["file-pattern"].get<std::string>();
      }
      catch (const std::exception &ex) {
        spdlog::error("ReadConfig: Failed to read 'file-pattern' Error='{}'", ex.what());
      }
      catch (...) {
        spdlog::error("ReadConfig: Failed to read 'file-pattern' due to unknown error.");
      }
    }

    // Logging: file-path
    if (j.contains("file-path")) {
      try {
        m_path_to_log_file = j["file-path"].get<std::string>();
      }
      catch (const std::exception &ex) {
        spdlog::error("ReadConfig: Failed to read 'file-path' Error='{}'", ex.what());
      }
      catch (...) {
        spdlog::error("ReadConfig: Failed to read 'file-path' due to unknown error.");
      }
    }

    // Logging: file-max-size
    if (j.contains("file-max-size")) {
      try {
        m_max_log_size = j["file-max-size"].get<uint32_t>();
      }
      catch (const std::exception &ex) {
        spdlog::error("ReadConfig: Failed to read 'file-max-size' Error='{}'", ex.what());
      }
      catch (...) {
        spdlog::error("ReadConfig: Failed to read 'file-max-size' due to unknown error.");
      }
    }

    // Logging: file-max-files
    if (j.contains("file-max-files")) {
      try {
        m_max_log_files = j["file-max-files"].get<uint16_t>();
      }
      catch (const std::exception &ex) {
        spdlog::error("ReadConfig: Failed to read 'file-max-files' Error='{}'", ex.what());
      }
      catch (...) {
        spdlog::error("ReadConfig: Failed to read 'file-max-files' due to unknown error.");
      }
    }

    // Logging: console-enable-log
    if (j.contains("console-enable-log")) {
      try {
        m_bConsoleLogEnable = j["console-enable-log"].get<bool>();
      }
      catch (const std::exception &ex) {
        spdlog::error("ReadConfig: Failed to read 'console-enable-log' Error='{}'", ex.what());
      }
      catch (...) {
        spdlog::error("ReadConfig: Failed to read 'console-enable-log' due to unknown error.");
      }
    }

    // Logging: console-log-level
    if (j.contains("console-log-level")) {
      std::string str;
      try {
        str = j["console-log-level"].get<std::string>();
      }
      catch (const std::exception &ex) {
        spdlog::error("ReadConfig: Failed to read 'console-log-level' Error='{0}'", ex.what());
      }
      catch (...) {
        spdlog::error("ReadConfig: Failed to read 'console-log-level' due to unknown error.");
      }
      vscp_makeLower(str);
      if (std::string::npos != str.find("off")) {
        m_consoleLogLevel = spdlog::level::off;
      }
      else if (std::string::npos != str.find("critical")) {
        m_consoleLogLevel = spdlog::level::critical;
      }
      else if (std::string::npos != str.find("err")) {
        m_consoleLogLevel = spdlog::level::err;
      }
      else if (std::string::npos != str.find("warn")) {
        m_consoleLogLevel = spdlog::level::warn;
      }
      else if (std::string::npos != str.find("info")) {
        m_consoleLogLevel = spdlog::level::info;
      }
      else if (std::string::npos != str.find("debug")) {
        m_consoleLogLevel = spdlog::level::debug;
      }
      else if (std::string::npos != str.find("trace")) {
        m_consoleLogLevel = spdlog::level::trace;
      }
      else {
        spdlog::error("ReadConfig: LOGGING 'console-log-level' has invalid value [{}]. Default value used.", str);
      }
    }

    // Logging: console-pattern
    if (j.contains("console-pattern")) {
      try {
        m_consoleLogPattern = j["console-pattern"].get<std::string>();
      }
      catch (const std::exception &ex) {
        spdlog::error("ReadConfig: Failed to read 'console-pattern' Error='{}'", ex.what());
      }
      catch (...) {
        spdlog::error("ReadConfig: Failed to read 'console-pattern' due to unknown error.");
      }
    }

  } // Logging
  else {
    spdlog::info("ReadConfig: No logging has been setup.");
  }

  ///////////////////////////////////////////////////////////////////////////
  //                          Setup logger
  ///////////////////////////////////////////////////////////////////////////

  // Console log
  auto console_sink = std::make_shared<spdlog::sinks::stdout_color_sink_mt>();

  if (m_bConsoleLogEnable) {
    console_sink->set_level(m_consoleLogLevel);
    console_sink->set_pattern(m_consoleLogPattern);
  }
  else {
    // If disabled set to off
    console_sink->set_level(spdlog::level::off);
  }

  std::vector<spdlog::sink_ptr> sinks{ console_sink };

  // The file log, if it is enabled. A log file that cannot be opened must not
  // stop the driver (spdlog throws): it then logs to the console only.
  std::string fileLogError;
  if (m_bEnableFileLog) {
    try {
      auto rotating_file_sink = std::make_shared<spdlog::sinks::rotating_file_sink_mt>(m_path_to_log_file.c_str(),
                                                                                       m_max_log_size,
                                                                                       m_max_log_files);
      rotating_file_sink->set_level(m_fileLogLevel);
      rotating_file_sink->set_pattern(m_fileLogPattern);
      sinks.push_back(rotating_file_sink);
    }
    catch (const std::exception &ex) {
      fileLogError = ex.what();
    }
  }
  auto logger = std::make_shared<spdlog::async_logger>("logger",
                                                       sinks.begin(),
                                                       sinks.end(),
                                                       spdlog::thread_pool(),
                                                       spdlog::async_overflow_policy::block);
  // The sinks have the levels: the logger passes everything to them
  logger->set_level(spdlog::level::trace);
  spdlog::drop("logger"); // From an earlier configuration of this or another instance
  spdlog::register_logger(logger);
  spdlog::set_default_logger(logger);

  if (!fileLogError.empty()) {
    // Shown on the console even when the console log is off
    fprintf(stderr, "[vscpl2drv-rpi-bme688] No log file: %s\n", fileLogError.c_str());
    spdlog::error("No log file: {}", fileLogError);
  }

  spdlog::debug("Read configuration.");

  return VSCP_ERROR_SUCCESS;
}

///////////////////////////////////////////////////////////////////////////////
// doSaveConfig
//

int
CBme688Drv::doSaveConfig(void)
{
  // The driver has no settings that can be changed remotely
  return VSCP_ERROR_SUCCESS;
}

////////////////////////////////////////////////////////////////////////////////
// start
//

int
CBme688Drv::start(void)
{
  spdlog::debug("[vscpl2drv-rpi-bme688] Starting worker thread...");

  m_bQuit = false;

  if (pthread_create(&m_workerThread, NULL, workerThread, this)) {
    spdlog::error("[vscpl2drv-rpi-bme688] Unable to start the worker thread.");
    return VSCP_ERROR_ERROR;
  }

  return VSCP_ERROR_SUCCESS;
}

////////////////////////////////////////////////////////////////////////////////
// stop
//

int
CBme688Drv::stop(void)
{
  // Tell the thread it's time to quit
  m_bQuit = true;

  spdlog::debug("[vscpl2drv-rpi-bme688] Terminating worker thread.");

  // Wait for thread to finish and clean up
  if (!m_workerThread) { // Check if thread was created
    // Not started
    return VSCP_ERROR_SUCCESS;
  }
  pthread_join(m_workerThread, NULL);
  m_workerThread = 0; // Reset thread ID

  spdlog::debug("[vscpl2drv-rpi-bme688] Terminated worker thread.");

  return VSCP_ERROR_SUCCESS;
}

///////////////////////////////////////////////////////////////////////////////
// restart
//

int
CBme688Drv::restart(void)
{
  if (VSCP_ERROR_SUCCESS != stop()) {
    spdlog::warn("[vscpl2drv-rpi-bme688] Failed to stop driver.");
  }

  if (VSCP_ERROR_SUCCESS != start()) {
    spdlog::warn("[vscpl2drv-rpi-bme688] Failed to start driver.");
  }

  return VSCP_ERROR_SUCCESS;
}

////////////////////////////////////////////////////////////////////
// addEvent2SendQueue
//
//  Add event to send queue (host --> driver --> device)
//

int
CBme688Drv::addEvent2SendQueue(const vscpEvent *pEvent)
{
  pthread_mutex_lock(&m_mutexSendQueue);
  if (m_maxQueueSize && (m_sendQueue.size() >= m_maxQueueSize)) {
    pthread_mutex_unlock(&m_mutexSendQueue);
    spdlog::warn("[vscpl2drv-rpi-bme688] Send queue full, dropping event.");
    return VSCP_ERROR_FIFO_FULL;
  }
  m_sendQueue.push_back((vscpEvent *) pEvent);
  sem_post(&m_semSendQueue);
  pthread_mutex_unlock(&m_mutexSendQueue);
  return VSCP_ERROR_SUCCESS;
}

//////////////////////////////////////////////////////////////////////
// addEvent2ReceiveQueue
//
//  Add event to receive queue (device --> driver --> host)
//

int
CBme688Drv::addEvent2ReceiveQueue(const vscpEvent *pEvent)
{
  pthread_mutex_lock(&m_mutexReceiveQueue);
  if (m_maxQueueSize && (m_receiveQueue.size() >= m_maxQueueSize)) {
    pthread_mutex_unlock(&m_mutexReceiveQueue);
    spdlog::warn("[vscpl2drv-rpi-bme688] Receive queue full, dropping event.");
    return VSCP_ERROR_FIFO_FULL;
  }
  m_receiveQueue.push_back((vscpEvent *) pEvent);
  pthread_mutex_unlock(&m_mutexReceiveQueue);
  sem_post(&m_semReceiveQueue);
  return VSCP_ERROR_SUCCESS;
}

//////////////////////////////////////////////////////////////////////
// addEvent2ReceiveQueue
//

int
CBme688Drv::addEvent2ReceiveQueue(vscpEventEx &ex)
{
  vscpEvent *pev = new vscpEvent();
  if (NULL == pev) {
    spdlog::error("[vscpl2drv-rpi-bme688] addEvent2ReceiveQueue - Unable to allocate event storage.");
    return VSCP_ERROR_MEMORY;
  }

  pev->pdata = NULL;

  if (!vscp_convertEventExToEvent(pev, &ex)) {
    spdlog::error("[vscpl2drv-rpi-bme688] Failed to convert event from ex to ev.");
    vscp_deleteEvent(pev);
    return VSCP_ERROR_ERROR;
  }

  // The rx-filter is for events from the host: the driver's own events
  // always go to the host
  if (VSCP_ERROR_SUCCESS != addEvent2ReceiveQueue(pev)) {
    vscp_deleteEvent(pev);
    return VSCP_ERROR_FIFO_FULL;
  }

  return VSCP_ERROR_SUCCESS;
}

///////////////////////////////////////////////////////////////////////////////
// openSensors
//

size_t
CBme688Drv::openSensors(void)
{
  closeSensors();

  std::set<std::string> used; // Bus and address pairs already in use
  std::set<uint8_t> indexes;  // Sensor indexes already in use
  auto now = std::chrono::steady_clock::now();

  auto initSensor = [&](sensor_t &sensor) {
    sensor.address               = BME688_ADDRESS_LOW;
    sensor.index                 = m_index;
    sensor.zone                  = m_zone;
    sensor.subzone               = m_subzone;
    sensor.temperatureCorrection = m_temperatureCorrection;
    sensor.height                = m_height;
    sensor.seaLevelPressure      = m_seaLevelPressure;
    for (int i = 0; i < MEAS_COUNT; i++) {
      sensor.meas[i] = m_meas[i];
    }
    sensor.bAutodetected = false;
    sensor.bLostReported = false;
    sensor.bGasReported  = false;
    sensor.bDue          = false;
    sensor.bMeasuring    = false;
    sensor.tries         = 0;
    sensor.ambient       = 25;
    sensor.step          = 0;
    memset(&sensor.reading, 0, sizeof(sensor.reading));
    sensor.gas.assign(m_profile.size(), 0);
    sensor.gasValid.assign(m_profile.size(), false);
    sensor.readyAt = now;
    sensor.psensor = NULL;
  };

  // The configured sensors
  for (const json &j : m_j_sensors) {
    if (!j.is_object()) {
      spdlog::error("[vscpl2drv-rpi-bme688] A sensor must be an object: {}", j.dump());
      continue;
    }
    if (!j.value("enable", true)) {
      continue;
    }

    sensor_t sensor;
    initSensor(sensor);
    sensor.device = j.value("device", std::string());
    if (sensor.device.empty()) {
      spdlog::error("[vscpl2drv-rpi-bme688] A sensor has no 'device': {}", j.dump());
      continue;
    }
    readConfigAddress(j, "address", sensor.address);
    sensor.name = j.value("name", sensor.device);
    readConfigByte(j, "index", sensor.index);
    readConfigByte(j, "zone", sensor.zone);
    readConfigByte(j, "subzone", sensor.subzone);
    readConfigValue(j, "temperature-correction", sensor.temperatureCorrection);
    readConfigValue(j, "height", sensor.height);
    readConfigValue(j, "sea-level-pressure", sensor.seaLevelPressure);
    if (sensor.seaLevelPressure <= 0) {
      spdlog::error("[vscpl2drv-rpi-bme688] {}: 'sea-level-pressure' must be a pressure in Pa.", sensor.name);
      sensor.seaLevelPressure = m_seaLevelPressure;
    }
    readConfigMeasurements(j, sensor.meas);

    sensor.psensor = new CBme688();
    std::string errmsg;
    if (!sensor.psensor->open(sensor.device, sensor.address, m_spiSpeed, errmsg)) {
      spdlog::error("[vscpl2drv-rpi-bme688] {}: {}", sensor.name, errmsg);
      delete sensor.psensor;
      continue;
    }

    // A configured sensor is used even if it does not answer now (it may get
    // power later). It is set up again before each reading until it answers.
    if (!sensor.psensor->init(errmsg)) {
      spdlog::warn("[vscpl2drv-rpi-bme688] Sensor '{}': {}. It is tried again at each reading.", sensor.name, errmsg);
    }

    if (!sensor.psensor->isSpi()) {
      used.insert(sensor.device + "@" + std::to_string(sensor.address));
    }
    indexes.insert(sensor.index);
    m_sensors.push_back(sensor);
    spdlog::info("[vscpl2drv-rpi-bme688] Sensor '{}' ({}) on {}{}: index {}, zone {}, subzone {}.",
                 sensor.name,
                 sensor.psensor->isInitialized() ? sensor.psensor->chipName() : "not answering",
                 sensor.device,
                 sensor.psensor->isSpi() ? "" : fmt::format(" at 0x{:02X}", sensor.address),
                 sensor.index,
                 sensor.zone,
                 sensor.subzone);
  }

  if (m_bAutodetect) {

    // The buses to look at: the configured list, or all I2C buses
    std::vector<std::string> candidates = m_autodetectDevices;
    if (candidates.empty()) {
      candidates = CI2c::listBuses();
    }

    // A BME688 is at 0x76 or 0x77 and has chip id 0x61 (as the BME680, which
    // init() refuses). SPI devices are not looked at: an SPI device does not
    // tell what is connected to it.
    const uint8_t addresses[] = { BME688_ADDRESS_LOW, BME688_ADDRESS_HIGH };
    for (const std::string &dev : candidates) {
      if (0 == dev.rfind(BME688_SPIDEV, 0)) {
        spdlog::warn("[vscpl2drv-rpi-bme688] Autodetect: {} is an SPI device; configure it in 'sensors'.", dev);
        continue;
      }
      for (uint8_t address : addresses) {
        if (used.count(dev + "@" + std::to_string(address))) {
          continue;
        }
        CBme688 *psensor = new CBme688();
        std::string errmsg;
        if (!psensor->open(dev, address, m_spiSpeed, errmsg)) {
          spdlog::debug("[vscpl2drv-rpi-bme688] Autodetect: {}", errmsg);
          delete psensor;
          continue;
        }
        if (!psensor->probe()) {
          spdlog::debug("[vscpl2drv-rpi-bme688] Autodetect: no BME688 on {} at 0x{:02X}.", dev, address);
          delete psensor;
          continue;
        }
        if (!psensor->init(errmsg)) {
          spdlog::info("[vscpl2drv-rpi-bme688] Autodetect: the chip on {} at 0x{:02X} {}.", dev, address, errmsg);
          delete psensor;
          continue;
        }

        sensor_t sensor;
        initSensor(sensor);
        sensor.device  = dev;
        sensor.address = address;
        sensor.name    = dev + (BME688_ADDRESS_LOW == address ? "" : "@0x77");
        // Each sensor found gets the first free index from 'index' in steps
        // of 16, so its measurements (indexes 0-15 with ten heater steps) do
        // not overlap others
        int index = m_index;
        while (indexes.count(static_cast<uint8_t>(index)) && (index + 16 <= 255)) {
          index += 16;
        }
        sensor.index         = static_cast<uint8_t>(index);
        sensor.bAutodetected = true;
        sensor.psensor       = psensor;
        indexes.insert(sensor.index);
        m_sensors.push_back(sensor);
        spdlog::info("[vscpl2drv-rpi-bme688] Found a {} on {} at 0x{:02X}: index {}, zone {}, subzone {}.",
                     psensor->chipName(),
                     sensor.device,
                     sensor.address,
                     sensor.index,
                     sensor.zone,
                     sensor.subzone);
      }
    }
  }

  // Measurements that cannot be made with the settings
  const bme688_settings_t &s = m_settings;
  for (const sensor_t &sensor : m_sensors) {
    const measurement_t *m = sensor.meas;
    auto skipped           = [&](bool bNeeded, const char *what, const char *setting) {
      if (bNeeded) {
        spdlog::warn("[vscpl2drv-rpi-bme688] Sensor '{}': {} is not sent, since '{}' is 0.",
                     sensor.name,
                     what,
                     setting);
      }
    };
    skipped(m[MEAS_TEMPERATURE].bEnable && !s.osTemperature, "the temperature", "oversampling-temperature");
    skipped(m[MEAS_HUMIDITY].bEnable && !s.osHumidity, "the humidity", "oversampling-humidity");
    skipped((m[MEAS_PRESSURE].bEnable || m[MEAS_SEA_LEVEL_PRESSURE].bEnable || m[MEAS_ALTITUDE].bEnable) &&
              !s.osPressure,
            "the pressure, sea level pressure and altitude",
            "oversampling-pressure");
    skipped(m[MEAS_DEWPOINT].bEnable && (!s.osTemperature || !s.osHumidity),
            "the dew point",
            "oversampling-temperature' or 'oversampling-humidity");
    if (m[MEAS_GAS].bEnable && !s.bGas) {
      spdlog::info("[vscpl2drv-rpi-bme688] Sensor '{}': the gas resistance is not measured ('gas' is false).",
                   sensor.name);
    }
  }

  return m_sensors.size();
}

///////////////////////////////////////////////////////////////////////////////
// closeSensors
//

void
CBme688Drv::closeSensors(void)
{
  for (sensor_t &sensor : m_sensors) {
    delete sensor.psensor; // Puts the sensor to sleep
    sensor.psensor = NULL;
  }
  m_sensors.clear();
}

///////////////////////////////////////////////////////////////////////////////
// workerStarted
//

void
CBme688Drv::workerStarted(void)
{
  // The first measurement right away
  m_nextRead = std::chrono::steady_clock::now();
}

///////////////////////////////////////////////////////////////////////////////
// handleHostEvent
//

void
CBme688Drv::handleHostEvent(const vscpEvent * /*pEvent*/)
{
  // The driver only sends events
}

///////////////////////////////////////////////////////////////////////////////
// poll
//

void
CBme688Drv::poll(void)
{
  auto now = std::chrono::steady_clock::now();
  if (now >= m_nextRead) {
    m_nextRead += std::chrono::microseconds(static_cast<int64_t>(m_interval * 1e6));
    if (m_nextRead < now) {
      m_nextRead = now + std::chrono::microseconds(static_cast<int64_t>(m_interval * 1e6));
    }
    for (sensor_t &sensor : m_sensors) {
      sensor.bDue = true;
    }
  }

  // A measurement is started in each sensor, and read when it is done
  for (sensor_t &sensor : m_sensors) {
    if (sensor.bDue && (now >= sensor.readyAt)) {
      readSensor(sensor);
    }
  }
}

///////////////////////////////////////////////////////////////////////////////
// readSensor
//

void
CBme688Drv::readSensor(sensor_t &sensor)
{
  auto now = std::chrono::steady_clock::now();
  std::string errmsg;

  auto lost = [&](void) {
    sensor.bDue       = false;
    sensor.bMeasuring = false;
    sensor.tries      = 0;
    sensor.step       = 0;              // The next reading starts with the first heater step
    sensor.psensor->setUninitialized(); // Set up again at the next reading
    if (!sensor.bLostReported) {
      spdlog::error("[vscpl2drv-rpi-bme688] Sensor '{}' ({}{}) does not answer{}.",
                    sensor.name,
                    sensor.device,
                    sensor.psensor->isSpi() ? "" : fmt::format(" at 0x{:02X}", sensor.address),
                    errmsg.empty() ? "" : ": " + errmsg);
      sensor.bLostReported = true;
      if (m_bReportErrors) {
        sendSensorError(sensor, VSCP_TYPE_ERROR_HARDWARE);
      }
    }
  };

  // Start a forced mode measurement with the heater step. A sensor that has
  // not answered, or has been lost, is set up again first (reset and
  // calibration data).
  if (!sensor.bMeasuring) {
    if (!sensor.psensor->isInitialized() && !sensor.psensor->init(errmsg)) {
      lost();
      return;
    }
    if (!sensor.psensor->startMeasurement(stepSettings(sensor.step), sensor.ambient)) {
      lost();
      return;
    }
    sensor.bMeasuring = true;
    sensor.tries      = 0;
    sensor.readyAt    = now + std::chrono::milliseconds(CBme688::measurementTime(stepSettings(sensor.step)));
    return;
  }

  bme688_data_t data;
  bool bReady = false;
  if (!sensor.psensor->readData(data, bReady)) {
    lost();
    return;
  }
  if (!bReady) {
    // Not done yet: look again in a while
    if (++sensor.tries >= BME688_READ_TRIES) {
      errmsg = "the measurement does not finish";
      lost();
      return;
    }
    sensor.readyAt = now + std::chrono::milliseconds(BME688_READ_RETRY_MS);
    return;
  }

  sensor.bMeasuring = false;
  sensor.tries      = 0;
  if (sensor.bLostReported) {
    spdlog::info("[vscpl2drv-rpi-bme688] Sensor '{}' answers again.", sensor.name);
    sensor.bLostReported = false;
  }

  // The temperature, humidity and pressure are from the first step, the gas
  // resistance from each
  if (0 == sensor.step) {
    sensor.reading = data;
    if (data.bTemperature) {
      sensor.ambient = data.temperature;
    }
  }
  if (sensor.step < sensor.gas.size()) {
    sensor.gas[sensor.step]      = data.gasResistance;
    sensor.gasValid[sensor.step] = data.bGas;
  }

  // The next heater step right away
  if (++sensor.step < stepCount()) {
    sensor.readyAt = now;
    return;
  }

  sensor.step = 0;
  sensor.bDue = false;
  sendReading(sensor, sensor.reading);
}

///////////////////////////////////////////////////////////////////////////////
// stepCount
//

size_t
CBme688Drv::stepCount(void) const
{
  return m_settings.bGas ? m_profile.size() : 1;
}

///////////////////////////////////////////////////////////////////////////////
// stepSettings
//

bme688_settings_t
CBme688Drv::stepSettings(size_t step) const
{
  bme688_settings_t s = m_settings;
  if (step < m_profile.size()) {
    s.heaterTemp     = m_profile[step].temperature;
    s.heaterDuration = m_profile[step].duration;
  }
  return s;
}

///////////////////////////////////////////////////////////////////////////////
// sendReading
//

void
CBme688Drv::sendReading(sensor_t &sensor, const bme688_data_t &data)
{
  auto send = [&](measurementId id, double value, size_t step = 0) {
    if (!sensor.meas[id].bEnable) {
      return;
    }
    vscpEventEx ex;
    if (!makeMeasurementEvent(ex, sensor, id, value, step)) {
      spdlog::error("[vscpl2drv-rpi-bme688] Failed to make the {} event of sensor '{}'.",
                    g_measurements[id].name,
                    sensor.name);
      return;
    }
    if (VSCP_ERROR_SUCCESS != addEvent2ReceiveQueue(ex)) {
      spdlog::warn("[vscpl2drv-rpi-bme688] The {} of sensor '{}' was dropped (queue full).",
                   g_measurements[id].name,
                   sensor.name);
    }
  };

  // The temperature correction is for the sensor heating itself (and its
  // surroundings): the reported temperature is lowered by it. The dew point
  // is from the temperature and humidity the chip measured, since the
  // humidity is relative to the chip's temperature.
  double temperature = data.temperature - sensor.temperatureCorrection;

  if (data.bTemperature) {
    send(MEAS_TEMPERATURE, temperature);
  }
  if (data.bHumidity) {
    send(MEAS_HUMIDITY, data.humidity);
  }
  if (data.bPressure) {
    send(MEAS_PRESSURE, data.pressure);
    send(MEAS_SEA_LEVEL_PRESSURE, seaLevelPressure(data.pressure, sensor.height));
    send(MEAS_ALTITUDE, altitude(data.pressure, sensor.seaLevelPressure));
  }
  if (data.bTemperature && data.bHumidity) {
    send(MEAS_DEWPOINT, dewPoint(data.temperature, data.humidity));
  }

  // The gas resistance of each heater step
  if (m_settings.bGas) {
    bool bAllValid = true;
    for (size_t step = 0; step < m_profile.size(); step++) {
      if (sensor.gasValid[step]) {
        send(MEAS_GAS, sensor.gas[step], step);
      }
      else {
        bAllValid = false;
        if (!sensor.bGasReported && sensor.meas[MEAS_GAS].bEnable) {
          spdlog::warn("[vscpl2drv-rpi-bme688] Sensor '{}': no gas resistance in heater step {} (the heater did not "
                       "reach {} °C in {} ms).",
                       sensor.name,
                       step,
                       m_profile[step].temperature,
                       m_profile[step].duration);
        }
      }
    }
    sensor.bGasReported = !bAllValid;
  }

  if (m_bDebug) {
    spdlog::debug("[vscpl2drv-rpi-bme688] Sensor '{}': {:.2f} °C (measured {:.2f} °C), {:.2f} %RH, {:.0f} Pa, "
                  "{:.0f} Pa at sea level, {:.0f} ohm{} (first heater step), {:.1f} m, dew point {:.2f} °C.",
                  sensor.name,
                  temperature,
                  data.temperature,
                  data.humidity,
                  data.pressure,
                  seaLevelPressure(data.pressure, sensor.height),
                  sensor.gas[0],
                  sensor.gasValid[0] ? "" : " (not valid)",
                  altitude(data.pressure, sensor.seaLevelPressure),
                  dewPoint(data.temperature, data.humidity));
  }
}

///////////////////////////////////////////////////////////////////////////////
// seaLevelPressure
//
// The pressure at sea level that gives the measured pressure at the height,
// from the international barometric formula (the inverse of altitude()).
//

double
CBme688Drv::seaLevelPressure(double pressure, double height)
{
  return pressure / pow(1.0 - (height / 44330.0), 5.255);
}

///////////////////////////////////////////////////////////////////////////////
// altitude
//

double
CBme688Drv::altitude(double pressure, double seaLevel)
{
  return 44330.0 * (1.0 - pow(pressure / seaLevel, 1.0 / 5.255));
}

///////////////////////////////////////////////////////////////////////////////
// dewPoint
//
// https://en.wikipedia.org/wiki/Dew_point#Calculating_the_dew_point
//

double
CBme688Drv::dewPoint(double temperature, double humidity)
{
  const double b = 17.62;
  const double c = 243.12;
  if (humidity < 0.01) {
    humidity = 0.01; // No logarithm of zero
  }
  double gamma = (b * temperature / (c + temperature)) + log(humidity / 100.0);
  return (c * gamma) / (b - gamma);
}

// Store a value MSB first
static void
putBigEndian(uint8_t *p, const void *pvalue, size_t size)
{
  const uint8_t *v = static_cast<const uint8_t *>(pvalue);
  for (size_t i = 0; i < size; i++) {
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    p[i] = v[size - 1 - i];
#else
    p[i] = v[i];
#endif
  }
}

// The normalized integer coding of a value: the data coding byte, the
// exponent byte (bit 7 set: the decimal point is moved left by bits 0-4)
// and a signed integer, MSB first, of at most maxBytes bytes. The value is
// given with up to seven significant digits (a float's), fewer if the
// integer does not fit. vscp_convertFloatToNormalizedEventData() is not
// used: it handles only positive values.
static bool
makeNormalized(uint8_t *p, uint16_t &size, double value, uint8_t unit, uint8_t index, int maxBytes)
{
  if (!std::isfinite(value)) {
    return false;
  }
  int decimals = (0 == value) ? 0 : 6 - static_cast<int>(floor(log10(fabs(value))));
  decimals     = (decimals < 0) ? 0 : ((decimals > 31) ? 31 : decimals); // Bits 0-4 of the exponent
  for (; decimals >= 0; decimals--) {
    double scaled = round(value * pow(10.0, decimals));
    if (fabs(scaled) > 1e15) {
      continue;
    }
    int64_t n = static_cast<int64_t>(scaled);
    int d     = decimals;
    while ((d > 0) && (0 == n % 10)) {
      n /= 10;
      d--;
    }
    int bytes = 1;
    while ((bytes < 8) && ((n < -(INT64_C(1) << (8 * bytes - 1))) || (n > (INT64_C(1) << (8 * bytes - 1)) - 1))) {
      bytes++;
    }
    if (bytes > maxBytes) {
      continue;
    }
    p[0] = VSCP_DATACODING_NORMALIZED | ((unit & 3) << 3) | (index & 7);
    p[1] = d ? static_cast<uint8_t>(0x80 | d) : 0;
    for (int i = 0; i < bytes; i++) {
      p[2 + i] = static_cast<uint8_t>(static_cast<uint64_t>(n) >> (8 * (bytes - 1 - i)));
    }
    size = static_cast<uint16_t>(2 + bytes);
    return true;
  }
  return false;
}

///////////////////////////////////////////////////////////////////////////////
// makeMeasurementEvent
//

bool
CBme688Drv::makeMeasurementEvent(vscpEventEx &ex, const sensor_t &sensor, measurementId id, double value, size_t step)
{
  uint16_t type = g_measurements[id].type;

  // Temperature and dew point in the configured unit, the others in the
  // standard unit (0): %RH, Pa, ohm and m
  uint8_t unit = 0;
  if ((MEAS_TEMPERATURE == id) || (MEAS_DEWPOINT == id)) {
    unit = static_cast<uint8_t>(m_temperatureUnit);
    if (UNIT_KELVIN == m_temperatureUnit) {
      value += 273.15;
    }
    else if (UNIT_FAHRENHEIT == m_temperatureUnit) {
      value = value * 9.0 / 5.0 + 32.0;
    }
  }

  // Heater step n of the gas has the next indexes and GUID ids
  uint8_t index = static_cast<uint8_t>(sensor.index + sensor.meas[id].index + step);

  memset(&ex, 0, sizeof(ex));
  ex.head       = VSCP_PRIORITY_NORMAL;
  ex.vscp_class = m_vscpClass;
  ex.vscp_type  = type;
  memcpy(ex.GUID, m_guid.getGUID(), 16);
  if (sensor.meas[id].guidId >= 0) {
    // The measurement has its own GUID: the two last bytes are its id
    uint16_t guidId = static_cast<uint16_t>(sensor.meas[id].guidId + step);
    ex.GUID[14]     = static_cast<uint8_t>((guidId >> 8) & 0xFF);
    ex.GUID[15]     = static_cast<uint8_t>(guidId & 0xFF);
  }
  vscp_setEventExToNow(&ex);

  switch (m_vscpClass) {

    case VSCP_CLASS1_MEASUREMENT: {
      // Sensor index 0-7 in the data coding byte
      uint8_t idx = index & 7;
      if (measurementCoding::STRING == m_coding) {
        return vscp_makeStringMeasurementEventEx(&ex, value, unit, idx);
      }
      if (measurementCoding::NORMALIZED == m_coding) {
        // Data coding, exponent and up to six bytes
        uint16_t size = 0;
        if (!makeNormalized(ex.data, size, value, unit, idx, 6)) {
          return false;
        }
        ex.sizeData = size;
        return true;
      }
      return vscp_makeFloatMeasurementEventEx(&ex, static_cast<float>(value), unit, idx);
    }

    case VSCP_CLASS1_MEASUREMENT64: {
      putBigEndian(ex.data, &value, 8);
      ex.sizeData = 8;
      return true;
    }

    case VSCP_CLASS1_MEASUREMENT32: {
      float f = static_cast<float>(value);
      putBigEndian(ex.data, &f, 4);
      ex.sizeData = 4;
      return true;
    }

    case VSCP_CLASS1_MEASUREZONE: {
      // Index, zone, subzone, then a normalized integer (data coding,
      // exponent and up to three bytes)
      uint16_t size = 0;
      if (!makeNormalized(ex.data + 3, size, value, unit, 0, 3)) {
        return false;
      }
      ex.data[0]  = index;
      ex.data[1]  = sensor.zone;
      ex.data[2]  = sensor.subzone;
      ex.sizeData = 3 + size;
      return true;
    }

    case VSCP_CLASS2_MEASUREMENT_STR:
      return vscp_makeLevel2StringMeasurementEventEx(&ex, type, value, unit, index, sensor.zone, sensor.subzone);

    case VSCP_CLASS2_MEASUREMENT_FLOAT:
      return vscp_makeLevel2FloatMeasurementEventEx(&ex, type, value, unit, index, sensor.zone, sensor.subzone);
  }

  return false;
}

///////////////////////////////////////////////////////////////////////////////
// sendSensorError
//

void
CBme688Drv::sendSensorError(const sensor_t &sensor, uint16_t type)
{
  vscpEventEx ex;
  memset(&ex, 0, sizeof(ex));
  ex.head       = VSCP_PRIORITY_NORMAL;
  ex.vscp_class = VSCP_CLASS1_ERROR;
  ex.vscp_type  = type;
  memcpy(ex.GUID, m_guid.getGUID(), 16);
  ex.sizeData = 3;
  ex.data[0]  = sensor.index;
  ex.data[1]  = sensor.zone;
  ex.data[2]  = sensor.subzone;
  vscp_setEventExToNow(&ex);
  addEvent2ReceiveQueue(ex);
}

///////////////////////////////////////////////////////////////////////////////
//                           Worker thread
///////////////////////////////////////////////////////////////////////////////

//
// The worker thread reads the sensors at the configured interval (poll) and
// drops the events from the host: the driver acts on none of them.
//

void *
workerThread(void *pData)
{
  CBme688Drv *pDrv = (CBme688Drv *) pData;
  if (NULL == pDrv) {
    spdlog::error("[vscpl2drv-rpi-bme688] workerThread: Invalid CBme688Drv pointer.");
    return NULL;
  }

  spdlog::info("[vscpl2drv-rpi-bme688] Worker thread started.");

  pDrv->workerStarted();

  while (!pDrv->m_bQuit) {

    //--------------------------------------------------------------------
    // Wait (max 100 ms) for an event from the host to send to the device
    //--------------------------------------------------------------------

    bool bEventAvailable = false;

    struct timespec ts;
    if (clock_gettime(CLOCK_REALTIME, &ts) == -1) {
      continue;
    }
    ts.tv_nsec += 50 * 1000000L; // 50 ms
    if (ts.tv_nsec >= 1000000000) {
      ts.tv_sec++;
      ts.tv_nsec -= 1000000000;
    }
    if (sem_timedwait(&pDrv->m_semSendQueue, &ts) == 0) {
      bEventAvailable = true;
    }

    if (bEventAvailable && !pDrv->m_bQuit) {

      // Get the event from the send queue
      vscpEvent *pEvent = NULL;
      pthread_mutex_lock(&pDrv->m_mutexSendQueue);
      if (!pDrv->m_sendQueue.empty()) {
        pEvent = pDrv->m_sendQueue.front();
        pDrv->m_sendQueue.pop_front();
      }
      pthread_mutex_unlock(&pDrv->m_mutexSendQueue);

      if (NULL == pEvent) {
        continue;
      }

      if (pDrv->m_bDebug) {
        std::string str;
        vscp_convertEventToString(str, pEvent);
        spdlog::debug("[vscpl2drv-rpi-bme688] Event from host: {}", str);
      }

      if (vscp_doLevel2Filter(pEvent, &pDrv->m_rxfilter)) {
        pDrv->handleHostEvent(pEvent);
      }
      vscp_deleteEvent_v2(&pEvent);
    }

    // Periodic work (readings, timers, polling)
    pDrv->poll();
  }

  spdlog::info("[vscpl2drv-rpi-bme688] Worker thread terminated.");

  return NULL;
}
