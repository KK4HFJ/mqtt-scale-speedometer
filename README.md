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
| — | Optional **RFID**: a tag under each loco names it for certain, even with several trains running, and lists every unit of a lash-up |

## Hardware

- An ESP32-S3 (onboard RGB LED as a status light) or a classic ESP32 (tested: ESP32-D0WDQ6 DevKit)
- Two reflective IR sensors (IR LED + phototransistor, or a ready-made IR obstacle module), mounted
  between the rails **no higher than the railheads** so couplers can't catch them
- Optional: Adafruit 0.56" 4-digit 7-segment I2C backpack (0x70)
- Optional: PN532 NFC/RFID board (tested target: HiLetgo PN532 V3) plus an NTAG213 sticker under each loco

| Signal | ESP32-S3 | Classic ESP32 |
|---|---|---|
| Sensor A | 4 | 4 |
| Sensor B | 5 | 5 |
| 7-segment and PN532 SDA / SCL (shared I2C) | 8 / 9 | 21 / 22 |
| PN532 IRQ / RSTO | 6 / 7 | 25 / 26 |
| Onboard RGB | 48 (38 on DevKitC-1 v1.1) | none |

The sketch picks the column for the board you compile for. On a classic ESP32, GPIO 6–11 belong to
the flash chip: never use them.

Sensor pins must be GPIO 0–31 (they're read straight from the input register in the interrupt). Most IR
modules pull their output **low** when they see a car (`SENSOR_ACTIVE_LOW 1`); the inputs have pull-ups,
so a plain switch to GND works for bench testing. Cheap LM393 IR boards chatter for about a millisecond
on every slow edge; the interrupt keeps the first change and ignores the rest for `GLITCH_US` (3 ms). The ESP32 is a 3.3 V
part: power the sensors from 3.3 V, or make sure their output never goes above 3.3 V.

Measure the sensor spacing **centre to centre** as carefully as you can: a 1/8" error on 24" is 0.5 %
on every reading.

## RFID: which loco it was

Set `USE_RFID 1` and install **Adafruit PN532**. On the HiLetgo V3, set the DIP switches to I2C
(switch 1 ON, switch 2 OFF), power it from 3.3 V, and wire SDA, SCL, IRQ and RSTO as in the table
(the Adafruit library uses IRQ to know when the reader has an answer). The reader runs in its own task,
used the same way as Adafruit's `readMifare` example. On the HiLetgo V3, RSTO is the chip's reset
*output*, so the ESP32 can't reset the PN532: if it's ever "not found" after a reset, power-cycle it.

- **Reader:** the board is about 43 mm square, wider than HO track, so it goes *under* the track: cut
  the roadbed so the antenna sits right under the ties, near the IR sensors.
- **Tags:** NTAG213 stickers on the loco's underside (fuel tank, or the tender on a steam loco). A 25 mm
  round tag gives the most range and fits under an HO diesel; N scale needs smaller tags (10-15 mm),
  which read at shorter range. Metal right behind a tag kills it: put it on plastic, or use
  "anti-metal" (ferrite-backed) tags.
- **Register a loco** (retained, one topic per tag, shared by every reader on the layout):
  `mosquitto_pub -r -t layout/tags/04A1B2C3 -m '{"cab":3,"name":"GP38 2041"}'`.
  An unregistered tag shows up on `.../tag` with `"known":false`, which is how you find its UID.
  An empty retained message unregisters it.

With RFID on, a reading is published when the whole train has cleared the sensors (the 7-segment still
shows the speed straight away), so every tag on the train is in it. The first registered tag is taken
as the lead loco; its DCC speed step comes from the bridge at the moment it was timed.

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
| `.../reading` (retained) | `{"mph":42.1,"kmh":67.8,"dir":"AB","ms":1234.5,"scale":87,"distance_in":24.00,"count":7,"cab":3,"step":40,"by":"only_moving"}` |
| `.../reading` with RFID | `{..., "tags":["04A1B2C3","04D5E6F7"],"loco":"GP38 2041","cab":3,"step":40,"by":"tag"}` |
| `.../tag` | `{"uid":"04A1B2C3","cab":3,"loco":"GP38 2041"}` each time a tag passes (`"known":false` if unregistered) |
| `layout/tags/<uid>` (retained, you publish) | `{"cab":3,"name":"GP38 2041"}`: the tag register |
| `.../event` | `timeout` when a timing never finished |
| `.../status` (retained) | `online` / `offline` (Last Will) |
| `.../diag` (retained, every 60 s) | `{"boots":1,"reason":"power-on","uptime_s":3600,"heap":210000,"rssi":-61}` |
| `.../config` (retained) | `{"distance_in":24.00,"scale":87,"timeout_s":30,"clear_s":2.0}` |
| `.../config/set` | any of those keys, e.g. `{"distance_in":23.875}` or `{"scale":160}` |

Without RFID, `cab` and `step` (the loco's DCC-EX speed step, 1–126) are included only when exactly
one loco is moving, according to `layout/loco/+` from the bridge (`"by":"only_moving"`), and only
while `layout/bridge/status` is `online` (the retained loco topics outlive the bridge). With a
registered tag, `cab` is always there (`"by":"tag"`), and `step` too while the bridge is online. That pairing of "step N gives X scale mph" is
the raw material for speed tables and matching locos for consists.

Watch it: `mosquitto_sub -v -t 'layout/speedo/#'`

## Tests

The timing logic (`speedometer/speedo_core.h`) has no hardware in it, so it's tested on a PC:

```bash
cd test
g++ -std=c++17 -I../speedometer -o speedo_test speedo_test.cpp && ./speedo_test
```

It checks the formula, both directions, a 10-car train giving one reading, two trains in opposite
directions, a stopped train timing out, timing across the `micros()` wrap, and which RFID tags
belong to a train (`tag_window.h`: a loco parked on the reader counted once, lash-ups in order, old
tags ignored).

## Status

- Timing and tag logic: pass the host tests.
- Hardware, 28 Nov 2026, classic ESP32 (core 3.3.12), LM393 IR module plus a jumper: A→B, B→A, many
  passes giving one reading, timeout and recovery, and config saved across a reboot all pass. Compiles
  for the S3 and the classic ESP32, with RFID on or off.
- PN532, 28 Nov, classic ESP32, HiLetgo V3, MIFARE card: boot detection, taps read (4 of 5 on the
  clean run), a card held on the reader reported once, a reading naming the tagged loco, detection after
  two software resets, and IR timing with a card on the reader all pass. (The first version, armed
  through IRQ, read one tag and then stopped; the reader now runs in its own task.) Still to try: NTAG213
  stickers.
- Not yet tested on hardware: the status LED, cab/step with the bridge running.

## License

MIT. Steve Spence, KK4HFJ.
