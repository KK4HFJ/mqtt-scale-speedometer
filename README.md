# MQTT scale speedometer for model railroads

An ESP32 times each train between two IR sensors set between the rails, works out its **scale speed**,
and publishes it over **MQTT**, so a panel, a dashboard, n8n or a speed-matching script can use it.

It's the 2016 [Arduino model railroad scale speedometer](https://learnarduinonow.com/2016/11/26/arduino-model-railroad-scale.html)
rebuilt for a connected layout:

| 2016 Nano version | This version |
|---|---|
| Timed A → B only | **Both directions**: whichever sensor is covered first starts the clock |
| A 25 s `delay()` after each reading | One reading per train: it waits until both sensors have been clear for `clear_s` |
| A train that stopped between the sensors jammed it | **Timeout** (`timeout_s`), then it's ready for the next train |
| Polled the sensors in `loop()` | Sensor edges are **timestamped in an interrupt**, so Wi-Fi/MQTT work can't add error |
| 7-segment display only | **MQTT** readings + the same optional 7-segment display |
| Distance and scale fixed in the code | Change them over MQTT; they're saved in flash |
| — | Names the loco when only one is moving (from [dccex_mqtt_bridge](https://github.com/KK4HFJ/dccex-panelworks/tree/main/mqtt)) |

## Hardware

- Any ESP32 (tested target: ESP32-S3 DevKitC-1, with its onboard RGB LED as a status light)
- Two reflective IR sensors (IR LED + phototransistor, or a ready-made IR obstacle module), mounted
  between the rails **no higher than the railheads** so couplers can't catch them
- Optional: Adafruit 0.56" 4-digit 7-segment I2C backpack (0x70)

| Signal | Default GPIO |
|---|---|
| Sensor A | 4 |
| Sensor B | 5 |
| 7-segment SDA / SCL | 8 / 9 |
| Onboard RGB | 48 (38 on DevKitC-1 v1.1) |

Sensor pins must be GPIO 0–31 (they're read straight from the input register in the interrupt). Most IR
modules pull their output **low** when they see a car (`SENSOR_ACTIVE_LOW 1`). The ESP32 is a 3.3 V
part: power the sensors from 3.3 V, or make sure their output never goes above 3.3 V.

Measure the sensor spacing **centre to centre** as carefully as you can: a 1/8" error on 24" is 0.5 %
on every reading.

## Speed

```
scale mph = (distance_in / seconds) × 3600 / 63360 × scale
```

24" in 1.000 s at HO (1:87) is 118.6 scale mph. Scales: HO 87, N 160, O 48, S 64, TT 120, Z 220.

## Build

1. Arduino IDE (or arduino-cli) with the ESP32 core. For the S3: board *ESP32S3 Dev Module*,
   *USB CDC On Boot: Enabled*.
2. Library Manager: **PubSubClient**. With the display: **Adafruit LED Backpack** and **Adafruit GFX**,
   and set `USE_7SEG 1`.
3. Copy `speedometer/secrets.example.h` to `speedometer/secrets.h` and fill in Wi-Fi and the broker
   (port 1883 plain, or 8883 with the broker's CA).
4. Set `NODE_NAME`, the pins, `DEFAULT_DISTANCE_IN` and `DEFAULT_SCALE` at the top of `speedometer.ino`,
   and upload.

## MQTT

Prefix `layout/speedo/<NODE_NAME>`:

| Topic | Payload |
|---|---|
| `.../reading` (retained) | `{"mph":42.1,"kmh":67.8,"dir":"AB","ms":1234.5,"scale":87,"distance_in":24.00,"count":7,"cab":3,"step":40}` |
| `.../event` | `timeout` when a timing never finished |
| `.../status` (retained) | `online` / `offline` (Last Will) |
| `.../diag` (retained, every 60 s) | `{"boots":1,"reason":"power-on","uptime_s":3600,"heap":210000,"rssi":-61}` |
| `.../config` (retained) | `{"distance_in":24.00,"scale":87,"timeout_s":30,"clear_s":2.0}` |
| `.../config/set` | any of those keys, e.g. `{"distance_in":23.875}` or `{"scale":160}` |

`cab` and `step` (the loco's DCC-EX speed step, 1–126) are included only when exactly one loco is
moving, according to `layout/loco/+` from the bridge. That pairing of "step N gives X scale mph" is
the raw material for speed tables and matching locos for consists.

Watch it: `mosquitto_sub -v -t 'layout/speedo/#'`

## Tests

The timing logic (`speedometer/speedo_core.h`) has no hardware in it, so it's tested on a PC:

```bash
cd test
g++ -std=c++17 -I../speedometer -o speedo_test speedo_test.cpp && ./speedo_test
```

It checks the formula, both directions, a 10-car train giving one reading, two trains in opposite
directions, a stopped train timing out, and timing across the `micros()` wrap.

## Status

Timing logic: passes the host tests. Firmware: written for the ESP32, hardware test pending.

## License

MIT. Steve Spence, KK4HFJ.
