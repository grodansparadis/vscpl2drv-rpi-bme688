# Changes in vscpl2drv-rpi-bme688

Every change that goes into a release is listed here, newest release first.
Add each change under **Unreleased** when it is made. When a release is
tagged, rename **Unreleased** to the version and date, and start a new
**Unreleased** section above it.

## Unreleased

- Docs: link to the documentation at the top of the README
- vscp library b77097bc: VSCP event dates read from JSON and XML were one month late, and the legacy JSON key `vscpObId` is read
## v2026.12.5-alpha - 2026-12-22

First alpha: tested with simulated sensors only, not yet on a Raspberry Pi with a real sensor.

- Fixed: with `oversampling-temperature` 0 the pressure and humidity were wrong (about 2000 Pa and 1.5 %RH at 21.5 °C), since the chip compensates them with the temperature, which was then not measured. The temperature is now always measured (x1 when it is not wanted) and only its event, and the dew point's, is left out.
- Fixed: negative values (a temperature below 0 °C) with CLASS1.MEASUREMENT normalized coding and CLASS1.MEASUREZONE. The VSCP library's vscp_convertFloatToNormalizedEventData() handles positive values only (the event was not sent on x86, and gave 0 on ARM): the driver now codes them itself.
- First version of the driver, made from vscpl2drv-rpi-bme680: reads BME688 environmental sensors on Linux I²C buses and SPI devices (Raspberry Pi 32-bit and 64-bit and other Linux computers) through the kernel's i2c-dev and spidev interfaces, and sends temperature, humidity, pressure, sea level pressure, altitude, dew point and the gas resistance of each heater step as VSCP measurement events (CLASS1.MEASUREMENT float, string or normalized, CLASS1.MEASUREMENT32/64, CLASS1.MEASUREZONE, CLASS2.MEASUREMENT_FLOAT or CLASS2.MEASUREMENT_STR).
- Heater profiles of 1-10 steps (`heater-profile`): one forced mode measurement for each step, and one gas resistance event for each, at the gas's index + the step. A BME680 is refused (with a pointer to vscpl2drv-rpi-bme680).
- The features of vscp-python-sensor-bme680: temperature correction, height for the sea level pressure, sea level pressure for the altitude, and a sensor index and GUID id for each measurement.
- The chip is read with Bosch Sensortec's BME68x Sensor API v4.4.8 (fetched by CMake, BSD-3-Clause, its license installed with the driver): forced mode measurements with its floating point compensation and each chip's calibration data; oversampling, IIR filter and gas heater settings; temperature in °C, K or °F.
- Autodetection: both BME688 addresses (0x76 and 0x77) on every `/dev/i2c-*` bus are looked at; sensors found get indexes 16 apart. Sensors can also be listed (I²C or SPI) with their own settings.
- A sensor that stops answering is reported with CLASS1.ERROR hardware error, and set up again when it answers.
- JSON configuration, spdlog logging, simulated sensors (with the chip's registers and calibration data) for tests without hardware.
- CMake build with the VSCP code, spdlog, nlohmann/json and the BME68x Sensor API fetched by CMake, Debian packages for amd64, arm64 and armhf, and a test with simulated sensors that the CI runs on all three (arm64 and armhf under QEMU).
- docsify manual with a PDF, and a man page.
