# vscpl2drv-rpi-bme688

![License](https://img.shields.io/badge/license-MIT-blue.svg)
[![Linux](https://github.com/grodansparadis/vscpl2drv-rpi-bme688/actions/workflows/build-linux.yml/badge.svg?branch=main)](https://github.com/grodansparadis/vscpl2drv-rpi-bme688/actions/workflows/build-linux.yml?query=branch%3Amain+is%3Asuccess)
[![Raspberry Pi arm64](https://github.com/grodansparadis/vscpl2drv-rpi-bme688/actions/workflows/build-raspberry-pi-arm64.yml/badge.svg?branch=main)](https://github.com/grodansparadis/vscpl2drv-rpi-bme688/actions/workflows/build-raspberry-pi-arm64.yml?query=branch%3Amain+is%3Asuccess)
[![Raspberry Pi armhf](https://github.com/grodansparadis/vscpl2drv-rpi-bme688/actions/workflows/build-raspberry-pi-armhf.yml/badge.svg?branch=main)](https://github.com/grodansparadis/vscpl2drv-rpi-bme688/actions/workflows/build-raspberry-pi-armhf.yml?query=branch%3Amain+is%3Asuccess)
[![Project Status: Active](https://www.repostatus.org/badges/latest/active.svg)](https://www.repostatus.org/#active)

<img src="./logo.png" width="100">

**Documentation:** <https://grodansparadis.github.io/vscpl2drv-rpi-bme688/>

  * **Available for**: Linux (Raspberry Pi 32-bit and 64-bit, and other Linux computers with I²C or SPI)
  * **Driver**: libvscpl2drv-rpi-bme688.so

## Introduction

A VSCP Level II driver that reads Bosch BME688 environmental sensors on the I²C or SPI bus, with heater profiles, and sends their readings as VSCP measurement events. It has the features of [vscp-python-sensor-bme680](https://github.com/grodansparadis/vscp-python-sensor-bme680), as a standard driver of the VSCP daemon. For the BME680 use [vscpl2drv-rpi-bme680](https://github.com/grodansparadis/vscpl2drv-rpi-bme680).

* **Seven measurements**: temperature, humidity, pressure, sea level pressure, altitude, dew point and gas resistance, each with its own sensor index (0-6 by default) and, if you want, its own GUID. A temperature correction, the height of the sensor (for the sea level pressure) and the sea level pressure (for the altitude) can be set, as in the Python scripts.
* **Heater profiles**: up to ten heater temperatures and times. Each is a forced mode measurement, and each gives its own gas resistance event (index 6, 7, ...).
* **I²C or SPI**: both BME688 addresses (0x76 and 0x77) on every `/dev/i2c-*` bus are looked at; sensors on `/dev/spidevB.C`, or with their own settings, are listed in the configuration.
* **Chip settings**: oversampling and IIR filter. The chip is read with [Bosch Sensortec's BME68x Sensor API](https://github.com/boschsensortec/BME68x_SensorAPI), Bosch's own driver: forced mode, its floating point compensation and each chip's calibration data. A BME680 is refused.
* **Any measurement class**: CLASS1.MEASUREMENT (float, string or normalized), CLASS1.MEASUREMENT32/64, CLASS1.MEASUREZONE, CLASS2.MEASUREMENT_FLOAT or CLASS2.MEASUREMENT_STR; temperature in °C, K or °F.
* **Errors**: a sensor that stops answering is reported with CLASS1.ERROR, and set up again when it answers.
* **No libraries**: the kernel's i2c-dev and spidev interfaces are used directly (no wiringPi or pigpio), and no root rights are needed, only the `i2c` or `spi` group.
* `"device" : "simulate:21.5,45,101325,150000/90000/60000"` gives a sensor in memory (one gas value for each heater step) with the chip's registers and calibration data, to try the driver without hardware.

The driver has been tested with simulated sensors only, not yet with a real BME688.

## Documentation

The manual is at <https://grodansparadis.github.io/vscpl2drv-rpi-bme688> and [as a PDF](https://github.com/grodansparadis/vscpl2drv-rpi-bme688/releases/download/docs-latest/vscpl2drv-rpi-bme688.pdf). The sources are in the [docs](./docs) folder.

## Install

Install with apt from the VSCP apt repository, <https://apt.vscp.org> (see [Install the driver](https://grodansparadis.github.io/vscpl2drv-rpi-bme688/#/./install)), or download the Debian package for your computer (arm64 for 64-bit Raspberry Pi OS, armhf for 32-bit, amd64 for a PC) from the [releases](https://github.com/grodansparadis/vscpl2drv-rpi-bme688/releases) and install it with `sudo apt install ./vscpl2drv-rpi-bme688_x.y.z_arm64.deb`. Turn on I²C (or SPI) with `raspi-config`.

## Build

```bash
sudo apt install build-essential cmake libssl-dev libexpat1-dev pandoc
./build-unix.sh
```

Everything else (the VSCP code, spdlog, nlohmann/json and Bosch's BME68x Sensor API) is fetched by CMake. `ctest --test-dir build` runs the tests. See [docs/build.md](./docs/build.md), which also shows how to cross-compile for the Raspberry Pi.

## Other sources of information

 * The VSCP site - https://www.vscp.org
 * The VSCP document site - https://docs.vscp.org/
 * VSCP discussions - https://github.com/grodansparadis/vscp/discussions

## License

The driver code is released under the [MIT license](./LICENSE). The documentation is licensed under Creative Commons BY 4.0.

The driver includes Bosch Sensortec's BME68x Sensor API, which is licensed under BSD-3-Clause; its license is installed with the driver (*share/doc/vscpl2drv-rpi-bme688/LICENSE.BME68x_SensorAPI*).
