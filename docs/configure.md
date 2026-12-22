# Configure the driver

The driver is configured with a JSON file, or a JSON string given to the driver in place of the path to the file. Sample files are in the *resources/* folder of the repository, and */usr/local/share/vscpl2drv-rpi-bme688/bme688.json* is installed with the driver.

## Adding the driver to the VSCP daemon

Add the driver to the level II driver section of the VSCP daemon configuration file (default */etc/vscp/vscpd.json*):

```json
"drivers" : {
  "level2" : [
    {
      "enable" : true,
      "name" : "environment",
      "path-driver" : "/var/lib/vscp/drivers/level2/libvscpl2drv-rpi-bme688.so",
      "path-config" : "/etc/vscp/bme688.json",
      "guid" : "FF:FF:FF:FF:FF:FF:FF:FC:88:99:AA:BB:CC:DD:00:00"
    }
  ]
}
```

| Option | Description |
|--------|-------------|
| `enable` | The driver is loaded if `true`. |
| `name` | A name of your choice for the driver instance. |
| `path-driver` | Path to the driver. |
| `path-config` | Path to the driver configuration file (described below). |
| `guid` | GUID of the driver instance. The measurement events carry it (see `guid-id` below for giving each measurement its own). |

## The configuration file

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

### Readings

| Option | Default | Description |
|--------|---------|-------------|
| `interval` | 60 | Seconds between the readings. Decimals are allowed; the least is 1. |
| `vscp-class` | 10 | Class of the measurement events, see [Events](./using.md#measurement-events). |
| `coding` | `"float"` | Data coding of CLASS1.MEASUREMENT: `"float"`, `"string"` or `"normalized"`. |
| `temperature-unit` | `"C"` | Unit of the temperature and the dew point: `"C"` (°C, unit 1), `"K"` (kelvin, unit 0) or `"F"` (°F, unit 2). |
| `report-errors` | true | Send [CLASS1.ERROR](./using.md#error-events) when a sensor stops answering. |

The other measurements are sent in their standard units: %RH, Pa, ohm and m.

### Location and corrections

These are the settings of the `[BME680]` section of vscp-python-sensor-bme680, the Python scripts for the BME680 (see [Moving from the Python scripts](./using.md#moving-from-the-python-scripts)). They can also be set for each sensor in `sensors`.

| Option | Default | Description |
|--------|---------|-------------|
| `temperature-correction` | 0 | Subtracted from the temperature, in °C. The chip and its heater warm the sensor, so it usually reads a little high; compare with a good thermometer next to it. |
| `height` | 0 | Height of the sensor above sea level, in m. Used for the sea level pressure. |
| `sea-level-pressure` | 101325 | Pressure at sea level, in Pa, now. Used for the altitude. The standard atmosphere's 101325 Pa gives an altitude that changes with the weather; set the current value (from a weather service) for a good altitude. Note: Pa, not hPa as in the Python scripts (1013.25 hPa is 101325 Pa). |

### Measurements

Each of the seven measurements can be turned off, given its own sensor index, and given its own GUID:

```json
"measurements" : {
  "temperature" : { "enable" : true, "index" : 0, "guid-id" : -1 },
  "altitude" : false
}
```

| Measurement | Default index | |
|-------------|---------------|-|
| `temperature` | 0 | Temperature, minus `temperature-correction` |
| `humidity` | 1 | Relative humidity |
| `pressure` | 2 | Pressure where the sensor is |
| `sea-level-pressure` | 3 | The pressure brought down to sea level from `height` |
| `altitude` | 4 | Altitude from the pressure and `sea-level-pressure` |
| `dewpoint` | 5 | Dew point |
| `gas` | 6 | Gas resistance of heater step 0. Step *n* of the [heater profile](#the-heater-profile) has index 6 + *n*. |

| Option | Default | Description |
|--------|---------|-------------|
| `enable` | true | Send the measurement. `"altitude" : false` is short for `"altitude" : { "enable" : false }`. |
| `index` | see above | Sensor index of the measurement. The sensor's `index` is added to it. |
| `guid-id` | -1 | -1: the event has the driver's GUID. 0-65535: the two last bytes of the GUID are set to this number (MSB first), so the measurement has a GUID of its own. For the gas, heater step *n* gets `guid-id` + *n*. This is the `id_*` setting of the Python scripts: with the driver's GUID ending in 00:00 and `guid-id` 1-7, each measurement gets GUID …:00:01 to …:00:07. |

Only the measurements given are changed; the others keep their settings. See [Events](./using.md#the-measurements) for how they are worked out.

### How the sensor measures

| Option | Default | Description |
|--------|---------|-------------|
| `oversampling-temperature` | 8 | Oversampling of the temperature: 1, 2, 4, 8 or 16, or 0 to not send it (it is still measured x1, since the chip compensates the pressure and humidity with it). More gives less noise and a longer measurement. |
| `oversampling-humidity` | 2 | Oversampling of the humidity. |
| `oversampling-pressure` | 4 | Oversampling of the pressure. |
| `filter` | 3 | IIR filter coefficient of temperature and pressure: 0 (off), 1, 3, 7, 15, 31, 63 or 127. It smooths sudden changes, such as a door slamming. |
| `gas` | true | Measure the gas resistance (in each step of the heater profile). |
| `heater-profile` | one step, 320 °C, 150 ms | The heater steps, see below. |
| `heater-temperature`, `heater-duration` | 320, 150 | The one step used without `heater-profile`. |
| `spi-speed` | 1000000 | SPI clock in Hz (at most 10 MHz). |

The defaults are those of the Adafruit library the Python scripts for the BME680 used. With these settings a measurement takes about 35 ms, plus the heater time. A measurement that is not done skips the measurements made from it: with `oversampling-humidity` 0 there is neither humidity nor dew point.

### The heater profile

The BME688's gas sensor answers differently at different heater temperatures, and the pattern of resistances over a few temperatures tells more about what is in the air than one resistance does. A heater profile is a list of 1-10 steps:

```json
"heater-profile" : [
  { "temperature" : 200, "duration" : 150 },
  { "temperature" : 250, "duration" : 150 },
  { "temperature" : 320, "duration" : 150 },
  { "temperature" : 400, "duration" : 150 }
]
```

| Key | Range | Description |
|-----|-------|-------------|
| `temperature` | 200-400 | Heater temperature, °C. |
| `duration` | 1-4032 | How long the heater is on before the gas is measured, ms. |

Each reading is one forced mode measurement for each step, one after the other, with no pause between them. Temperature, humidity and pressure (and what is made from them) come from the first step, so they are sent once. The gas resistance of each step is sent as its own event: step 0 at the gas's index (6), step 1 at 7, and so on. A reading of the four steps above takes 4 × (35 + 150) ms, about 0.75 s. When the profile takes longer than `interval`, the log says so and the readings come one after the other.

A profile that is not valid (no steps, more than 10, or a value out of range) is logged as an error and one step of `heater-temperature` and `heater-duration` is used.

The driver does not use the BME688's parallel mode, where the chip itself runs through the steps while it measures. Forced mode, one step at a time, gives a reading at a known time with each step's settings, works the same on I²C and SPI, and needs no data from Bosch's closed BSEC library to make sense of. Ask for parallel mode if you need it.

### Finding the sensors

| Option | Default | Description |
|--------|---------|-------------|
| `autodetect` | true | Look for sensors when the driver starts. |
| `autodetect-devices` | `[]` | The I²C buses to look at. Empty: all `/dev/i2c-*`. |
| `index` | 0 | Added to the measurements' indexes. Each sensor found gets the first free one of `index`, `index` + 16, `index` + 32, ... (16 leaves room for ten heater steps) |
| `zone`, `subzone` | 0 | Zone and subzone of the events. |

Autodetection looks at addresses 0x76 and 0x77 on each bus and uses the BME688s there. A BME680 has the same chip id (0x61) but another variant id: it is not used, and the log tells you to use [vscpl2drv-rpi-bme680](https://github.com/grodansparadis/vscpl2drv-rpi-bme680) for it. SPI sensors are not looked for, since an SPI device does not tell what is on it: list them in `sensors`. The sensors are found in bus number order, 0x76 before 0x77. The log tells which bus and address got which index.

With more than one sensor, or more than two heater steps, CLASS1.MEASUREMENT runs out of sensor indexes: it has 0-7 only, and one sensor with two steps uses 0-7. Use class 65, 1040 or 1060 (index 0-255, and zone and subzone), give the sensors different `zone` or `subzone` with those classes, or give the measurements their own GUIDs with `guid-id`.

### Sensors

Sensors listed in `sensors` are always used, also when autodetection is off:

```json
"sensors" : [
  { "device" : "/dev/i2c-1", "address" : "0x77", "name" : "living room", "zone" : 1,
    "height" : 420, "temperature-correction" : 1.5 },
  { "device" : "/dev/spidev0.0", "name" : "garage", "index" : 8, "zone" : 2,
    "measurements" : { "gas" : false } }
]
```

| Option | Default | Description |
|--------|---------|-------------|
| `device` | (required) | The I²C bus, `/dev/i2c-N`, or the SPI device, `/dev/spidevB.C`. |
| `address` | 0x76 | The I²C address, as a number (118) or a string (`"0x76"`): 0x76 with SDO low, 0x77 with SDO high. Not used with SPI. |
| `name` | the device | Name in the log. |
| `index` | `index` | Added to the measurements' indexes. |
| `zone`, `subzone` | `zone`, `subzone` | Zone and subzone of the events. |
| `temperature-correction`, `height`, `sea-level-pressure` | the driver's | As above, for this sensor. |
| `measurements` | the driver's | As above: only the measurements and options given replace the driver's. |
| `enable` | true | Set to false to leave the sensor out. |

A listed sensor that does not answer is still used: the driver reports it with CLASS1.ERROR and starts sending its readings when it answers. Autodetection skips the bus and address pairs listed in `sensors`. The driver does not start if no sensor is listed and none is found.

### Simulated sensors

For tests without hardware, a device can be `simulate:<°C>,<%RH>,<Pa>[,<ohm>[/<ohm>...][,bme680]]`, for example `simulate:21.5,45,101325,150000/90000/60000`: a BME688 at address 0x76 with those readings. Its gas measurements give the ohm values in turn, so with a profile of three steps each step gets its own. `,bme680` makes it a BME680, which the driver refuses. It has the chip's registers and calibration data, and the readings are turned into the raw values the chip would give, so Bosch's code reads and compensates it just like a real chip. Without the ohm value the gas measurement is never valid, as when the heater does not reach its temperature. `simulate:none` is a missing sensor.

### General

| Option | Default | Description |
|--------|---------|-------------|
| `debug` | false | Log every reading. |
| `write` | false | Not used: the driver has no settings that can be changed remotely. |
| `rx-filter` | all | Filter for the events from the host. The driver does not act on them. |
| `max-queue-size` | 32000 | Maximum number of events in the queues. |

### Logging

| Option | Description |
|--------|-------------|
| `console-enable-log` | Log to the console. |
| `console-log-level` | off, critical, error, warn, info, debug or trace. |
| `console-pattern` | [spdlog pattern](https://github.com/gabime/spdlog/wiki/3.-Custom-formatting). |
| `file-enable-log` | Log to a file. |
| `file-log-level` | off, critical, error, warn, info, debug or trace. |
| `file-pattern` | spdlog pattern. |
| `file-path` | The log file. The user that runs the driver must be allowed to write it. |
| `file-max-size` | Size in bytes at which the file is rotated. |
| `file-max-files` | Number of rotated files kept. |

[filename](./bottom-copyright.md ':include')
