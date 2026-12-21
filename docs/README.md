# vscpl2drv-rpi-bme688

<img src="images/logo_100.png" alt="VSCP logo" width="100">

**vscpl2drv-rpi-bme688** is a VSCP Level II driver that reads Bosch BME680 and BME688 environmental sensors on the I²C or SPI bus and sends temperature, humidity, pressure, sea level pressure, gas resistance, altitude and dew point as VSCP measurement events. It does what the [vscp-python-sensor-bme680](https://github.com/grodansparadis/vscp-python-sensor-bme680) scripts do, as a standard driver of the VSCP daemon.

* Raspberry Pi with 32-bit (armhf) or 64-bit (arm64) Raspberry Pi OS, and any other Linux computer with I²C or SPI.
* Uses the kernel's i2c-dev and spidev interfaces: no wiringPi, pigpio or other library, and no root rights.
* Finds the sensors by itself, at both of the BME688's addresses (0x76 and 0x77) on every I²C bus. SPI sensors are listed in the configuration.
* Seven measurements from each reading, each with its own sensor index, and its own GUID if you want: temperature (with a correction), humidity, pressure, pressure at sea level (from the height of the sensor), altitude, dew point and the gas resistance of each heater step.
* Heater profiles: up to ten heater temperatures and times, with a gas resistance from each.
* Oversampling and IIR filter can be set.
* Reports at the interval you set. Forced mode: the chip sleeps between the readings.
* Any measurement class: CLASS1.MEASUREMENT (float, string or normalized integer), CLASS1.MEASUREMENT32/64, CLASS1.MEASUREZONE, CLASS2.MEASUREMENT_FLOAT or CLASS2.MEASUREMENT_STR.
* A sensor that stops answering is reported with CLASS1.ERROR.

The driver is loaded by the [VSCP daemon](https://github.com/grodansparadis/vscp), [VSCP Works](https://github.com/grodansparadis/vscp-works-qt) or any other program that uses the [VSCP Level II driver API](https://grodansparadis.github.io/vscp-doc-spec/#/./vscp_driver_interfaces).

* Driver version: ${/var/driver-name} ${/var/document-version}
* Document created: ${/var/creation-time}
* Source code: [GitHub](https://github.com/grodansparadis/vscpl2drv-rpi-bme688)
* Manual as PDF: [vscpl2drv-rpi-bme688.pdf](https://github.com/grodansparadis/vscpl2drv-rpi-bme688/releases/download/docs-latest/vscpl2drv-rpi-bme688.pdf)

## The BME688

The Bosch BME688 measures temperature (−40 to 85 °C), relative humidity (0-100 %), pressure (300-1100 hPa) and the resistance of a heated metal oxide gas sensor, which falls as volatile organic compounds (VOC) in the air rise. Unlike its predecessor, the BME680, its heater can run through a profile of temperatures, and the gas resistance at each tells more about the gases in the air. It is read over I²C at address 0x76 or 0x77, chosen with its SDO pin, or over SPI. Each chip has its own calibration data. The driver reads the chip with [Bosch Sensortec's BME68x Sensor API](https://github.com/boschsensortec/BME68x_SensorAPI), Bosch's own driver, which uses the calibration data to compensate the readings. For the BME680 use [vscpl2drv-rpi-bme680](https://github.com/grodansparadis/vscpl2drv-rpi-bme680). Boards with the sensor, a regulator and pull-up resistors are made by Adafruit, Pimoroni and many others.

[filename](./bottom-copyright.md ':include')
