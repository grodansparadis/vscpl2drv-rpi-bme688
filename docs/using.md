# Events and wiring

## Wiring on a Raspberry Pi

### I²C

| BME688 board | Raspberry Pi pin | Signal |
|--------------|------------------|--------|
| VIN / VCC | 1 (3.3 V) | Power. Boards with a regulator also take 5 V, but 3.3 V keeps the bus at the Pi's level. |
| GND | 6 | Ground |
| SDA / SDI | 3 (GPIO 2) | I²C1 SDA (`/dev/i2c-1`) |
| SCL / SCK | 5 (GPIO 3) | I²C1 SCL |
| SDO | GND, or 1 (3.3 V) | Address 0x76 (low) or 0x77 (high). Many boards set it already. |
| CS | not connected, or 3.3 V | Must be high for I²C (boards pull it up). |

The Pi has pull-up resistors on pins 3 and 5. Two sensors can share the bus with SDO low on one and high on the other.

### SPI

| BME688 board | Raspberry Pi pin | Signal |
|--------------|------------------|--------|
| VIN / VCC | 1 (3.3 V) | Power |
| GND | 6 | Ground |
| SCK | 23 (GPIO 11) | SPI0 SCLK |
| SDI | 19 (GPIO 10) | SPI0 MOSI |
| SDO | 21 (GPIO 9) | SPI0 MISO |
| CS | 24 (GPIO 8) or 26 (GPIO 7) | CE0 (`/dev/spidev0.0`) or CE1 (`/dev/spidev0.1`) |

The chip goes to SPI mode the first time its CS pin goes low, and stays in it until it loses power.

### Placing the sensor

The BME688 measures the air around it, so give it air: not inside a closed box, and away from the Pi's processor and other warm parts. The gas sensor's heater and the chip itself warm it a little: correct the temperature with `temperature-correction`. A longer `interval` warms it less.

## The measurements

Every `interval` seconds the driver makes a forced mode measurement in each sensor (the chip measures once, then sleeps) and sends seven events:

| Measurement | Type | Unit | Index | How it is made |
|-------------|------|------|-------|----------------|
| Temperature | 6 | °C (1), K (0) or °F (2) | 0 | The chip's temperature minus `temperature-correction`. |
| Humidity | 35 | %RH (0) | 1 | The chip's relative humidity. |
| Pressure | 12 | Pa (0) | 2 | The chip's pressure. |
| Sea level pressure | 12 | Pa (0) | 3 | p / (1 − h / 44330)^5.255, with h = `height`: the pressure at sea level that gives the measured pressure at the height. |
| Altitude | 51 | m (0) | 4 | 44330 × (1 − (p / p0)^(1/5.255)), with p0 = `sea-level-pressure`. |
| Dew point | 49 | °C (1), K (0) or °F (2) | 5 | Magnus formula (b = 17.62, c = 243.12 °C) from the chip's temperature and humidity. |
| Gas resistance | 18 | ohm (0) | 6, 7, ... | The resistance of the heated metal oxide layer in each step of the heater profile: step *n* at index 6 + *n*. |

The chip is read with [Bosch Sensortec's BME68x Sensor API](https://github.com/boschsensortec/BME68x_SensorAPI), Bosch's own driver, which compensates the values with the calibration data in each chip. The dew point uses the temperature the chip measured, not the corrected one: the humidity is relative to the chip's own temperature, so together they give the dew point of the air, and a warm chip does not change it.

The gas resistance falls as volatile organic compounds (VOC) in the air rise. It is not a calibrated gas concentration: it drifts, and differs from chip to chip, so look at how it changes over hours and days. A new sensor needs a day or two of use before it is stable. With a [heater profile](./configure.md#the-heater-profile) there is one gas event for each step, and it is the pattern of the steps, and how it changes, that says something about the air. When the heater does not reach a step's temperature in its time, that step has no gas value and no gas event is sent; the log says so once.

### Measurement events

The class and its data depend on `vscp-class`:

| `vscp-class` | Class | Data |
|--------------|-------|------|
| 10 (default) | [CLASS1.MEASUREMENT](https://grodansparadis.github.io/vscp-doc-spec/#/./class1.measurement) | Byte 0: coding, unit and sensor index (0-7). Bytes 1-: the value as a float, a string or a normalized integer (`coding`). |
| 60 | [CLASS1.MEASUREMENT64](https://grodansparadis.github.io/vscp-doc-spec/#/./class1.measurement64) | The value as a double. |
| 65 | [CLASS1.MEASUREZONE](https://grodansparadis.github.io/vscp-doc-spec/#/./class1.measurezone) | Byte 0: index, byte 1: zone, byte 2: subzone, bytes 3-: the value as a normalized integer. |
| 70 | [CLASS1.MEASUREMENT32](https://grodansparadis.github.io/vscp-doc-spec/#/./class1.measurement32) | The value as a float. |
| 1040 | [CLASS2.MEASUREMENT_STR](https://grodansparadis.github.io/vscp-doc-spec/#/./class2.measurement_str) | Byte 0: index, byte 1: zone, byte 2: subzone, byte 3: unit, bytes 4-: the value as a string. |
| 1060 | [CLASS2.MEASUREMENT_FLOAT](https://grodansparadis.github.io/vscp-doc-spec/#/./class2.measurement_float) | Byte 0: index, byte 1: zone, byte 2: subzone, byte 3: unit, bytes 4-11: the value as a double. |

All multi-byte values are sent MSB first. CLASS1.MEASUREMENT has room for sensor index 0-7 only (the three lowest bits are used). CLASS1.MEASUREMENT32 and 64 have no index or unit: tell the measurements apart by type and with `guid-id`, and the two pressures by `guid-id` only, or turn one off.

### Examples

21.5 °C from the temperature (index 0) as CLASS1.MEASUREMENT with float coding (the default):

```
class 10, type 6, data A8,41,AC,00,00
```

0xA8 is float coding (101), unit °C (01) and sensor index 0 (000). 0x41AC0000 is 21.5.

101325 Pa from the pressure (index 2):

```
class 10, type 12, data A2,47,C5,E6,80
```

The temperature as CLASS2.MEASUREMENT_FLOAT with zone 1 and subzone 2:

```
class 1060, type 6, data 00,01,02,01,40,35,80,00,00,00,00,00
```

## Error events

When a sensor stops answering, the driver sends [CLASS1.ERROR](https://grodansparadis.github.io/vscp-doc-spec/#/./class1.error), type 13 (hardware error), once:

| Byte | Content |
|------|---------|
| 0 | Sensor index (the sensor's `index`) |
| 1 | Zone |
| 2 | Subzone |

No reading is sent for the sensor while the error lasts. Before each later reading the driver resets the chip and reads its calibration data again, and when it answers the readings start again. A measurement that does not finish is handled the same way. Turn the error events off with `"report-errors" : false`; the log still has the errors.

## Events to the driver

The driver acts on no events from the host.

## Moving from the Python scripts

The driver does what [vscp-python-sensor-bme680](https://github.com/grodansparadis/vscp-python-sensor-bme680) (*vscp-bme680.py* and *mqtt-bme680.py*, written for the BME680) does, for the BME688, as a driver of the VSCP daemon instead of a script run by cron. The settings of its *config.ini* are:

| config.ini | Driver |
|------------|--------|
| `bUseSPI` | `device` of the sensor: `/dev/spidev0.0` for SPI, `/dev/i2c-1` for I²C |
| `bVerbose` | `debug` and the log level |
| `[VSCP] host`, `user`, `password` | Not needed: the daemon loads the driver. The daemon's own interfaces (TCP/IP, MQTT, websockets) take the events further. |
| `[VSCP] guid` | `guid` of the driver in the daemon's configuration |
| `sensorindex_temperature` … `sensorindex_dewpoint` | `measurements` … `index` (the defaults differ: the gas is last here, index 6, so its heater steps follow it) |
| `id_temperature` … `id_dewpoint` | `measurements` … `guid-id` |
| `zone`, `subzone` | `zone`, `subzone` |
| `[BME680] temp_corr` | `temperature-correction` |
| `[BME680] height_at_location` | `height` |
| `[BME680] sea_level_pressure` (hPa) | `sea-level-pressure` (Pa: 1013.25 hPa is 101325) |
| `[MQTT]` topics and notes | The MQTT driver ([vscpl2drv-mqtt](https://github.com/grodansparadis/vscpl2drv-mqtt)) or the daemon's MQTT interface |
| The cron job | `interval` |

The scripts always sent CLASS2.MEASUREMENT_STR; set `"vscp-class" : 1040` for the same events. The driver also fixes some things:

* The sea level pressure is made with the barometric formula. The scripts added `height` / 8.3 hPa, about 1.4 hPa less than the formula at 420 m.
* The scripts sent the dew point with unit 0 (kelvin) and the altitude's value in it. The driver sends the dew point in °C (or the `temperature-unit`).

[filename](./bottom-copyright.md ':include')
