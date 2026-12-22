% VSCPL2DRV-RPI-BME688(1) VSCP Level II driver
% Åke Hedman, Grodans Paradis AB
% December 2026

# NAME

vscpl2drv-rpi-bme688 - VSCP Level II driver for BME688 environmental sensors on I2C or SPI, with heater profiles

# SYNOPSIS

**libvscpl2drv-rpi-bme688.so**

A VSCP Level II driver. It is loaded by the VSCP daemon (**vscpd**(8)), VSCP Works or any other program that uses the VSCP Level II driver API, and is configured with the JSON configuration file described below. The path of the configuration file is given to the driver when it is opened (**path-config** in the daemon's driver configuration).

# DESCRIPTION

The driver reads Bosch BME688 environmental sensors connected to an I2C bus (*/dev/i2c-N*) or an SPI bus (*/dev/spidevB.C*) of a Raspberry Pi (32-bit or 64-bit) or any other Linux computer, with Bosch Sensortec's BME68x Sensor API (included in the driver; BSD-3-Clause). For the BME680 use **vscpl2drv-rpi-bme680**(1): this driver refuses it.

Every **interval** seconds the driver makes one forced mode measurement for each step of the **heater-profile** (up to 10 steps, each a heater temperature and time) in each sensor, and sends:

| Measurement | Type | Unit | Index |
| --- | --- | --- | --- |
| temperature | 6 temperature | °C (1), or K/°F | 0 |
| humidity | 35 humidity | %RH (0) | 1 |
| pressure | 12 pressure | Pa (0) | 2 |
| sea-level-pressure | 12 pressure | Pa (0) | 3 |
| altitude | 51 altitude | m (0) | 4 |
| dewpoint | 49 dew point | °C (1), or K/°F | 5 |
| gas | 18 electrical resistance | ohm (0) | 6, 7, ... (one for each heater step) |

Temperature, humidity and pressure are from the first step. The gas resistance of heater step *n* has index 6 + *n* (and, with **guid-id**, GUID id **guid-id** + *n*). The gas resistance at different heater temperatures tells different gases apart: that is what the BME688's heater profiles are for.

The sea level pressure is the measured pressure brought down from **height** with the international barometric formula. The altitude is the height that gives the measured pressure when the pressure at sea level is **sea-level-pressure**. The dew point is from the measured temperature and humidity (Magnus formula, b = 17.62, c = 243.12 °C). **temperature-correction** is subtracted from the temperature event only.

A heater step where the heater did not reach its temperature has no gas event (it is logged once).

With **autodetect** on, the driver looks at addresses 0x76 and 0x77 on all I2C buses (or the ones in **autodetect-devices**) when it starts and uses every BME688 there. SPI sensors are not looked for: list them in **sensors**. Sensors listed in **sensors** are always used, even if they do not answer at the start.

A sensor that stops answering is reported once with CLASS1.ERROR hardware error (class 1, type 13) with the sensor's index, zone and subzone in data bytes 0-2. It is set up again before each later reading until it answers.

The device **simulate:**_°C_,_%RH_,_Pa_[,_ohm_[/_ohm_...][,**bme680**]] gives a BME688 in memory at address 0x76 with those readings; its gas measurements give the ohm values in turn, one for each heater step. **,bme680** makes it a BME680. **simulate:none** is a missing sensor.

# CONFIGURATION

```json
{
    "debug": false,
    "write": false,
    "rx-filter": "0,0,0,-,0,0,0,-",
    "max-queue-size": 32000,
    "interval": 60,
    "vscp-class": 10,
    "coding": "float",
    "temperature-unit": "C",
    "index": 0,
    "zone": 0,
    "subzone": 0,
    "temperature-correction": 0.0,
    "height": 0.0,
    "sea-level-pressure": 101325.0,
    "oversampling-temperature": 8,
    "oversampling-humidity": 2,
    "oversampling-pressure": 4,
    "filter": 3,
    "gas": true,
    "heater-profile": [
        {
            "temperature": 320,
            "duration": 150
        }
    ],
    "spi-speed": 1000000,
    "autodetect": true,
    "autodetect-devices": [],
    "report-errors": true,
    "measurements": {
        "temperature": {
            "enable": true,
            "index": 0,
            "guid-id": -1
        },
        "humidity": {
            "enable": true,
            "index": 1,
            "guid-id": -1
        },
        "pressure": {
            "enable": true,
            "index": 2,
            "guid-id": -1
        },
        "sea-level-pressure": {
            "enable": true,
            "index": 3,
            "guid-id": -1
        },
        "altitude": {
            "enable": true,
            "index": 4,
            "guid-id": -1
        },
        "dewpoint": {
            "enable": true,
            "index": 5,
            "guid-id": -1
        },
        "gas": {
            "enable": true,
            "index": 6,
            "guid-id": -1
        }
    },
    "sensors": [],
    "logging": {
        "console-enable-log": false,
        "console-log-level": "info",
        "console-pattern": "[vscpl2drv-rpi-bme688 %c] [%^%l%$] %v",
        "file-enable-log": true,
        "file-log-level": "info",
        "file-pattern": "[vscpl2drv-rpi-bme688 %c] [%^%l%$] %v",
        "file-path": "/var/log/vscp/vscpl2drv-rpi-bme688.log",
        "file-max-size": 5242880,
        "file-max-files": 7
    }
}
```

**interval**
:   Seconds between the readings (at least 1). Default 60. A reading takes about 35 ms plus the heater times of all steps.

**vscp-class**
:   Class of the measurement events: 10 CLASS1.MEASUREMENT (default), 60 CLASS1.MEASUREMENT64, 65 CLASS1.MEASUREZONE, 70 CLASS1.MEASUREMENT32, 1040 CLASS2.MEASUREMENT_STR or 1060 CLASS2.MEASUREMENT_FLOAT. CLASS1.MEASUREMENT has sensor index 0-7 only: with more than two heater steps use another class.

**coding**
:   Data coding of CLASS1.MEASUREMENT: **float** (default), **string** or **normalized**.

**temperature-unit**
:   Unit of the temperature and dew point: **C** (default), **K** or **F**.

**index**, **zone**, **subzone**
:   Zone and subzone of the events, and a sensor index added to the index of each measurement. Default 0. Each sensor that is found gets the first free index from **index** in steps of 16 (0, 16, 32, ...).

**temperature-correction**, **height**, **sea-level-pressure**
:   Subtracted from the temperature (°C); height above sea level (m) for the sea level pressure; pressure at sea level (Pa, default 101325) for the altitude.

**measurements**
:   For each of **temperature**, **humidity**, **pressure**, **sea-level-pressure**, **altitude**, **dewpoint** and **gas**: **enable** (default true; *false* alone is short for { "enable" : false }), **index** (defaults in the table above) and **guid-id** (-1, the default: the driver's GUID; 0-65535: the two last bytes of the GUID).

**heater-profile**
:   1-10 steps, each { "temperature" : 200-400 °C, "duration" : 1-4032 ms }. Default one step of 320 °C for 150 ms (or **heater-temperature** and **heater-duration**, if given).

**oversampling-temperature**, **oversampling-humidity**, **oversampling-pressure**
:   0 (not measured; the temperature is then measured x1, since the pressure and humidity are compensated with it, but not sent), 1, 2, 4, 8 or 16. Defaults 8, 2 and 4.

**filter**
:   IIR filter coefficient: 0, 1, 3, 7, 15, 31, 63 or 127. Default 3.

**gas**
:   Measure the gas resistance (all heater steps). Default true. Without it each reading is one measurement.

**spi-speed**
:   SPI clock in Hz. Default 1000000.

**autodetect**, **autodetect-devices**
:   Look for sensors when the driver starts (default true), on these I2C buses (empty: all */dev/i2c-\**).

**report-errors**
:   Send CLASS1.ERROR when a sensor stops answering. Default true.

**sensors**
:   Sensors that are always used. Each has **device**, and optionally **address** (0x76, the default, or 0x77), **name**, **enable**, **index**, **zone**, **subzone**, **temperature-correction**, **height**, **sea-level-pressure** and **measurements**.

**debug**, **rx-filter**, **max-queue-size**, **write**, **logging**
:   As for all VSCP Level II drivers. The driver does not act on events from the host.

# EXAMPLES

A sensor on I2C bus 1 at 0x77 with a heater profile of four steps, as CLASS2.MEASUREMENT_FLOAT:

    "vscp-class" : 1060, "autodetect" : false,
    "heater-profile" : [ { "temperature" : 200, "duration" : 150 },
                         { "temperature" : 250, "duration" : 150 },
                         { "temperature" : 320, "duration" : 150 },
                         { "temperature" : 400, "duration" : 150 } ],
    "sensors" : [ { "device" : "/dev/i2c-1", "address" : "0x77" } ]

# FILES

*/var/lib/vscp/drivers/level2/libvscpl2drv-rpi-bme688.so*
:   The driver.

*/usr/local/share/vscpl2drv-rpi-bme688/bme688.json*
:   Sample configuration.

# SEE ALSO

**vscpd**(8), **vscpl2drv-rpi-bme680**(1)

The source code and the full documentation: <https://github.com/grodansparadis/vscpl2drv-rpi-bme688> and <https://grodansparadis.github.io/vscpl2drv-rpi-bme688>

# COPYRIGHT

Copyright 2000-2026 Åke Hedman, Grodans Paradis AB. See the LICENSE file of the driver.
