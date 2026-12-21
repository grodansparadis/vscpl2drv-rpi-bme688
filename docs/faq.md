# FAQ

## The driver does not start: "No BME688 found"

* Check that I²C is on: `ls /dev/i2c-*` must list devices (see [Install the driver](./install.md#turn-on-i2c)).
* Check the wiring, and that the board has power. `i2cdetect -y 1` (package i2c-tools) must show `76` or `77`.
* A sensor on SPI is not found by itself: list it in `sensors` with its `/dev/spidevB.C`.
* Run the driver with `"debug" : true` and `"console-log-level" : "debug"`: the log tells which buses were looked at.
* List the sensor in `sensors`: a listed sensor is used even if it does not answer at start.

## "Failed to open /dev/i2c-1: Permission denied"

The user that runs the driver is not in the **i2c** group (**spi** for `/dev/spidev*`):

```bash
sudo usermod -aG i2c,spi vscp
```

Then restart the daemon (or log in again).

## "Failed to select address 0x77 on /dev/i2c-1: Device or resource busy"

A kernel driver has the sensor (`dtoverlay=i2c-sensor,bme680` (the kernel driver for both chips) in */boot/firmware/config.txt*). Remove the overlay and reboot.

## "chip id is 0x60, not 0x61"

That is a BME280 (or 0x58, a BMP280): another Bosch sensor at the same addresses, without gas sensor. This driver is for the BME688 only.

## The temperature is too high

The chip warms itself a little, and the gas sensor's heater warms it more. Set `temperature-correction` to the difference from a good thermometer next to it. A longer `interval`, or `"gas" : false`, warms it less. Keep the sensor away from the Raspberry Pi's processor.

## The altitude changes with the weather

The altitude is worked out from the pressure, which changes with the weather. Set `sea-level-pressure` to the current pressure at sea level (from a weather service) for a good value, or turn the altitude off: `"measurements" : { "altitude" : false }`.

## There is no gas event

* `gas` is false, or the gas measurement is turned off in `measurements`.
* The heater did not reach `heater-temperature` in `heater-duration` (the log says so): try a longer `heater-duration` or a lower `heater-temperature`.

## What does the gas resistance mean?

The resistance of a heated metal oxide layer, which falls when there are more volatile organic compounds (VOC) in the air. It is not a calibrated value of any one gas, and differs from chip to chip and over time: watch how it changes. Bosch's BSEC library turns it into an air quality index (IAQ); it is closed source and not part of this driver.

## Can I use two BME688 on one bus?

Yes, with SDO of one low (0x76) and of the other high (0x77). More sensors need more I²C buses, or SPI (one sensor per chip select). With more than one sensor, use a class with room for more sensor indexes, see [Finding the sensors](./configure.md#finding-the-sensors).

## Does it work with the BME680?

No: it refuses it, and the log says so. Use [vscpl2drv-rpi-bme680](https://github.com/grodansparadis/vscpl2drv-rpi-bme680), which has the same configuration without heater profiles.

## Does the driver use the BME688's parallel mode?

No. Each heater step is a forced mode measurement of its own, see [The heater profile](./configure.md#the-heater-profile).

## Can it tell which gas is in the air?

Not by itself. The resistances of the heater steps are the input for that: Bosch's BME AI-Studio and BSEC library (closed source, not part of this driver) train a model on them for gases you choose. Or watch the pattern of the steps yourself.

## Does it work on other computers than the Raspberry Pi?

Yes, on any Linux computer with I²C (i2c-dev) or SPI (spidev), such as BeagleBone, Orange Pi or Rock Pi boards.

## Where do I find the VSCP level II driver API specification?

[Here](https://grodansparadis.github.io/vscp-doc-spec/#/./vscp_driver_interfaces).

## Which license is used?

The driver code is released under the MIT license. The documentation is licensed under Creative Commons BY 4.0.

[filename](./bottom-copyright.md ':include')
