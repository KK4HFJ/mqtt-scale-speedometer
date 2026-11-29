// MQTT scale speedometer for model railroads: an ESP32 times trains between two IR
// sensors, in either direction, and publishes the scale speed over MQTT.
//
// Based on my 2016 Arduino Nano speedometer (learnarduinonow.com, "Arduino model railroad
// scale speedometer"). What's new:
//   - both directions: whichever sensor is covered first starts the clock
//   - one reading per train: the gaps between cars don't start new timings
//   - a timeout, so a train that stops or backs out doesn't jam it
//   - sensor edges are timestamped in an interrupt, so Wi-Fi and MQTT work in loop()
//     can't add milliseconds of error
//   - MQTT: readings, status, health, and settings you can change without reflashing
//   - it names the loco when only one is moving (from dccex_mqtt_bridge.py), which is
//     what makes automatic speed matching possible
//   - optional RFID (PN532): a tag under each loco says exactly which loco it was, even
//     with several trains running, and every unit of a lash-up
//
// MQTT (prefix layout/speedo/<NODE_NAME>):
//   .../reading     {"mph":42.1,"kmh":67.8,"dir":"AB","ms":1234.5,"scale":87,
//                    "distance_in":24.00,"count":7,"cab":3,"step":40}   retained;
//                    cab/step only when exactly one loco is moving; with RFID:
//                    "tags":["04A1B2C3"],"loco":"GP38 2041","cab":3,"step":40,"by":"tag"
//   .../tag         {"uid":"04A1B2C3","cab":3,"loco":"GP38 2041"} each time a tag passes
//                    ("known":false for a tag that isn't registered yet; not retained)
//   .../event       "timeout" when a timing never finished (not retained)
//   .../status      online / offline (Last Will, retained)
//   .../diag        {"boots":..,"reason":"..","uptime_s":..,"heap":..,"rssi":..} every 60 s
//   .../config      {"distance_in":24.00,"scale":87,"timeout_s":30,"clear_s":2.0} retained
//   .../config/set  send any of those keys to change them; saved in flash
//   subscribes layout/loco/+ and layout/bridge/status (from the bridge) to know which loco
//     is moving; ignored while the bridge is offline
//   subscribes layout/tags/+ : the tag register, shared by every reader on the layout.
//     Register a loco (retained): layout/tags/04A1B2C3  {"cab":3,"name":"GP38 2041"}
//
// Hardware: ESP32-S3 or classic ESP32 (pins are set per board below). Two reflective IR sensors
// between the rails, no higher than the railheads, DISTANCE_IN apart (centre to centre).
// Optional: Adafruit 0.56" 4-digit 7-segment I2C backpack (address 0x70), as in 2016.
// Optional: PN532 NFC/RFID board (HiLetgo V3 etc.) in I2C mode, on the same I2C pins,
// with its IRQ pin wired, so reading tags never holds up the loop.
// Libraries: PubSubClient; if USE_7SEG: Adafruit LED Backpack + Adafruit GFX;
// if USE_RFID: Adafruit PN532.
// Copy secrets.example.h to secrets.h and fill it in.

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <Preferences.h>
#include "secrets.h"
#include "speedo_core.h"
#include "tag_window.h"
#include "soc/soc.h"
#include "soc/gpio_reg.h"

// ---- settings ---------------------------------------------------------------------------
#define NODE_NAME          "speedo1"   // unique per speedometer
#define SENSOR_A_PIN       4           // the "A" end (GPIO 0-31: read directly in the interrupt)
#define SENSOR_B_PIN       5           // the "B" end
#define SENSOR_ACTIVE_LOW  1           // most IR modules pull their output LOW when they see a car
#define DEFAULT_DISTANCE_IN 24.0       // sensor spacing, inches
#if SENSOR_A_PIN > 31 || SENSOR_B_PIN > 31
#error "Use sensor pins GPIO 0-31"
#endif
#define DEFAULT_SCALE      87          // HO 87, N 160, O 48, S 64, TT 120, Z 220, G 22.5..29
#define PREFIX             "layout"
#define USE_7SEG           0           // 1 = Adafruit 7-segment backpack on I2C
#define USE_RFID           0           // 1 = PN532 RFID reader on I2C (DIP switches: 1 ON, 2 OFF)
#define TAG_BEFORE_S       5           // a tag counts for a train if seen up to 5 s before timing starts
#define GLITCH_US          3000        // ignore a sensor flickering within 3 ms of its last change

// Board pins. On a classic ESP32, GPIO 6-11 are the flash chip: never use them.
#if defined(CONFIG_IDF_TARGET_ESP32S3)
#define I2C_SDA            8
#define I2C_SCL            9
#define PN532_IRQ_PIN      6           // PN532 IRQ -> this GPIO
#define PN532_RST_PIN      7           // PN532 RSTO -> this GPIO (on the HiLetgo V3 it can't reset the chip)
#define RGB_PIN            48          // onboard WS2812 (38 on DevKitC-1 v1.1); -1 = none
#elif defined(CONFIG_IDF_TARGET_ESP32)
#define I2C_SDA            21
#define I2C_SCL            22
#define PN532_IRQ_PIN      25
#define PN532_RST_PIN      26
#define RGB_PIN            -1          // most classic ESP32 boards have no RGB LED
#else
#error "Set I2C_SDA, I2C_SCL, PN532_IRQ_PIN, PN532_RST_PIN and RGB_PIN for this board"
#endif

#if USE_7SEG
#include <Wire.h>
#include <Adafruit_GFX.h>
#include "Adafruit_LEDBackpack.h"
Adafruit_7segment display = Adafruit_7segment();
#endif
#if USE_RFID
#include <Wire.h>
#include <Adafruit_PN532.h>
Adafruit_PN532 nfc(PN532_IRQ_PIN, PN532_RST_PIN, &Wire);
#endif
bool rfidOk = false;

WiFiClient plain;
WiFiClientSecure tls;
PubSubClient mqtt;
Preferences prefs;

float distanceIn = DEFAULT_DISTANCE_IN;
float scale = DEFAULT_SCALE;
uint32_t timeoutS = 30;
float clearS = 2.0;
SpeedoCore core(DEFAULT_DISTANCE_IN, DEFAULT_SCALE);

uint32_t boots = 0, count = 0;
unsigned long lastDiag = 0;
String base;

// The Arduino IDE puts its own function prototypes above the first function, so the
// structs they use have to be declared before then.
struct Moving;
struct TagInfo;

// ---- sensor edges, timestamped in the interrupt ----------------------------------------
struct Edge { uint32_t us; uint8_t a, b; };
volatile Edge ring[32];
volatile uint8_t head = 0, tail = 0;
volatile uint8_t recA = 0, recB = 0;          // the state last recorded for each sensor
volatile uint32_t changedA = 0, changedB = 0; // and when it last changed

// Read the pin straight from the GPIO input register: safe in an interrupt even while
// Preferences is writing to flash (digitalRead() lives in flash and might not be).
static inline IRAM_ATTR bool covered(int pin) {
  bool high = (REG_READ(GPIO_IN_REG) >> pin) & 1;
  return SENSOR_ACTIVE_LOW ? !high : high;
}

// IR comparator boards without hysteresis chatter for a millisecond or so on every slow
// edge. The first change is the one that counts (it's the timestamp we want); further
// changes on the same sensor within GLITCH_US are ignored. loop() also reads the live pin
// state, so whatever the sensor settles on is never missed.
void IRAM_ATTR onEdge() {
  uint32_t now = micros();
  bool changed = false;
  uint8_t a = covered(SENSOR_A_PIN), b = covered(SENSOR_B_PIN);
  if (a != recA && now - changedA >= GLITCH_US) { recA = a; changedA = now; changed = true; }
  if (b != recB && now - changedB >= GLITCH_US) { recB = b; changedB = now; changed = true; }
  if (!changed) return;
  uint8_t next = (head + 1) & 31;
  if (next == tail) return;                 // full: drop this one; the older edges keep their order
  ring[head].us = now;
  ring[head].a = recA;
  ring[head].b = recB;
  head = next;
}

// ---- which loco is moving (from the bridge) ---------------------------------------------
// Only trusted while layout/bridge/status is "online": the retained layout/loco/<cab>
// messages are left behind when the bridge stops, and would credit a loco that isn't running.
bool bridgeOnline = false;
const int MAX_LOCOS = 16;
struct Moving { int cab; int step; } moving[MAX_LOCOS];

void setMoving(int cab, int step) {
  int freeSlot = -1;
  for (int i = 0; i < MAX_LOCOS; i++) {
    if (moving[i].cab == cab) { if (step > 0) moving[i].step = step; else moving[i].cab = 0; return; }
    if (!moving[i].cab && freeSlot < 0) freeSlot = i;
  }
  if (step > 0 && freeSlot >= 0) moving[freeSlot] = {cab, step};
}

int stepOf(const Moving *snap, int cab) {
  for (int i = 0; i < MAX_LOCOS; i++) if (snap[i].cab == cab) return snap[i].step;
  return 0;
}

// ---- tag register (layout/tags/<uid>, retained) and recent tags ---------------------------
const int MAX_TAGS = 64;
struct TagInfo { char uid[15]; int cab; char name[25]; } tags[MAX_TAGS];
RecentTags recent;

TagInfo *findTag(const char *uid) {
  for (int i = 0; i < MAX_TAGS; i++) if (tags[i].uid[0] && !strcmp(tags[i].uid, uid)) return &tags[i];
  return nullptr;
}

// A reading waits here until the whole train has cleared the sensors, so every tag on
// the train (lead loco, lash-up) has been read. The display shows it straight away.
bool pending = false;
SpeedoReading pendingReading;
Moving pendingMoving[MAX_LOCOS];     // who was moving at the moment it was timed
bool pendingBridge = false;          // and whether the bridge was online then
uint32_t timingStartMs = 0;
unsigned long tagFlashUntil = 0;     // status LED flashes cyan when a tag is read

// ---- helpers ----------------------------------------------------------------------------
void rgb(int r, int g, int b) {
#if RGB_PIN >= 0
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  rgbLedWrite(RGB_PIN, r, g, b);
#else
  neopixelWrite(RGB_PIN, r, g, b);
#endif
#endif
}

const char *resetReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "power-on";
    case ESP_RST_SW: return "software";
    case ESP_RST_PANIC: return "crash";
    case ESP_RST_INT_WDT: case ESP_RST_TASK_WDT: case ESP_RST_WDT: return "watchdog";
    case ESP_RST_BROWNOUT: return "brownout";
    default: return "other";
  }
}

bool jsonNumber(const char *json, const char *key, float &out) {
  char pat[32];
  snprintf(pat, sizeof pat, "\"%s\"", key);
  const char *p = strstr(json, pat);
  if (!p) return false;
  p = strchr(p + strlen(pat), ':');
  if (!p) return false;
  out = atof(p + 1);
  return true;
}

bool jsonString(const char *json, const char *key, char *out, size_t size) {
  char pat[32];
  snprintf(pat, sizeof pat, "\"%s\"", key);
  const char *p = strstr(json, pat);
  if (!p || !(p = strchr(p + strlen(pat), ':')) || !(p = strchr(p, '"'))) return false;
  size_t n = 0;
  for (p++; *p && *p != '"' && n < size - 1; p++) if (*p != '\\') out[n++] = *p;
  out[n] = 0;
  return true;
}

void applySettings() {
  core = SpeedoCore(distanceIn, scale, timeoutS * 1000UL, (uint32_t)(clearS * 1000));
}

void publishConfig() {
  char j[128];
  snprintf(j, sizeof j, "{\"distance_in\":%.2f,\"scale\":%g,\"timeout_s\":%lu,\"clear_s\":%.1f}",
           distanceIn, scale, (unsigned long)timeoutS, clearS);
  mqtt.publish((base + "/config").c_str(), j, true);
}

void publishDiag() {
  char j[180];
  snprintf(j, sizeof j, "{\"boots\":%lu,\"reason\":\"%s\",\"uptime_s\":%lu,\"heap\":%lu,\"rssi\":%d,\"rfid\":%s}",
           (unsigned long)boots, resetReason(), millis() / 1000, (unsigned long)ESP.getFreeHeap(), WiFi.RSSI(),
           USE_RFID ? (rfidOk ? "true" : "false") : "null");
  mqtt.publish((base + "/diag").c_str(), j, true);
}

void show(float mph) {
#if USE_7SEG
  display.print(mph, 1);
  display.writeDisplay();
#endif
}

// ---- MQTT -------------------------------------------------------------------------------
void onMessage(char *topic, byte *payload, unsigned int len) {
  char msg[200];
  len = len < sizeof(msg) - 1 ? len : sizeof(msg) - 1;
  memcpy(msg, payload, len);
  msg[len] = 0;
  String t(topic);
  if (t == base + "/config/set") {
    float v;
    if (jsonNumber(msg, "distance_in", v) && v > 0.5 && v < 200) { distanceIn = v; prefs.putFloat("dist", v); }
    if (jsonNumber(msg, "scale", v) && v >= 1 && v <= 1000) { scale = v; prefs.putFloat("scale", v); }
    if (jsonNumber(msg, "timeout_s", v) && v >= 2 && v <= 600) { timeoutS = (uint32_t)v; prefs.putUInt("tout", timeoutS); }
    if (jsonNumber(msg, "clear_s", v) && v >= 0.2 && v <= 30) { clearS = v; prefs.putFloat("clear", v); }
    applySettings();
    publishConfig();
  } else if (t.startsWith(PREFIX "/loco/")) {
    String rest = t.substring(strlen(PREFIX "/loco/"));
    if (rest.indexOf('/') < 0) {             // layout/loco/<cab>: {"speed": 40, ...}
      float sp = 0;
      jsonNumber(msg, "speed", sp);
      setMoving(rest.toInt(), (int)sp);
    }
  } else if (t == PREFIX "/bridge/status") {
    bridgeOnline = !strcmp(msg, "online");
  } else if (t.startsWith(PREFIX "/tags/")) {  // layout/tags/<uid>: {"cab":3,"name":"GP38 2041"}
    String uid = t.substring(strlen(PREFIX "/tags/"));
    uid.toUpperCase();
    if (uid.length() == 0 || uid.length() > 14) return;
    TagInfo *e = findTag(uid.c_str());
    if (len == 0) { if (e) e->uid[0] = 0; return; }   // empty retained message = unregister
    if (!e) for (int i = 0; i < MAX_TAGS && !e; i++) if (!tags[i].uid[0]) e = &tags[i];
    if (!e) return;                                    // register full
    float cab = 0;
    jsonNumber(msg, "cab", cab);
    e->cab = (int)cab;
    if (!jsonString(msg, "name", e->name, sizeof e->name)) e->name[0] = 0;
    strncpy(e->uid, uid.c_str(), sizeof e->uid);
  }
}

bool connectMqtt() {
  String will = base + "/status";
  if (!mqtt.connect(NODE_NAME, MQTT_USER, MQTT_PASS, will.c_str(), 1, true, "offline")) {
    Serial.printf("MQTT connect failed, state %d\n", mqtt.state());
    return false;
  }
  mqtt.publish(will.c_str(), "online", true);
  mqtt.subscribe((base + "/config/set").c_str());
  mqtt.subscribe(PREFIX "/loco/+");
  mqtt.subscribe(PREFIX "/tags/+");
  mqtt.subscribe(PREFIX "/bridge/status");
  publishConfig();
  publishDiag();
  lastDiag = millis();
  Serial.println("MQTT connected");
  return true;
}

void publishReading(const SpeedoReading &r, const Moving *snap) {
  count++;
  char j[400];
  int n = snprintf(j, sizeof j, "{\"mph\":%.1f,\"kmh\":%.1f,\"dir\":\"%s\",\"ms\":%.1f,\"scale\":%g,\"distance_in\":%.2f,\"count\":%lu",
                   r.scaleMph, r.scaleKmh, r.dir, r.us / 1000.0, scale, distanceIn, (unsigned long)count);
  // Tags seen on this train: from TAG_BEFORE_S before the timing started until now.
  const char *seen[4];
  int nt = recent.since(timingStartMs - TAG_BEFORE_S * 1000UL, millis(), seen, 4);
  TagInfo *lead = nullptr;
  if (nt) {
    n += snprintf(j + n, sizeof j - n, ",\"tags\":[");
    for (int i = 0; i < nt; i++) {
      n += snprintf(j + n, sizeof j - n, "%s\"%s\"", i ? "," : "", seen[i]);
      if (!lead) lead = findTag(seen[i]);           // first registered tag = the lead loco
    }
    n += snprintf(j + n, sizeof j - n, "]");
  }
  int cab = 0, step = 0;
  if (lead) {
    n += snprintf(j + n, sizeof j - n, ",\"loco\":\"%s\"", lead->name);
    if (lead->cab) n += snprintf(j + n, sizeof j - n, ",\"cab\":%d", lead->cab);
    if (lead->cab && pendingBridge)               // the speed step only comes from a live bridge
      n += snprintf(j + n, sizeof j - n, ",\"step\":%d", stepOf(snap, lead->cab));
    n += snprintf(j + n, sizeof j - n, ",\"by\":\"tag\"");
  } else {
    int movers = 0;
    for (int i = 0; i < MAX_LOCOS; i++) if (snap[i].cab) { movers++; cab = snap[i].cab; step = snap[i].step; }
    if (movers == 1) n += snprintf(j + n, sizeof j - n, ",\"cab\":%d,\"step\":%d,\"by\":\"only_moving\"", cab, step);
  }
  snprintf(j + n, sizeof j - n, "}");
  Serial.println(j);
  if (mqtt.connected()) mqtt.publish((base + "/reading").c_str(), j, true);
}

// ---- RFID -------------------------------------------------------------------------------
// The PN532 runs in its own task and is used exactly as Adafruit's readMifare example: a
// blocking readPassiveTargetID() that waits for a tag. (An earlier version armed the reader
// and watched IRQ from loop(); on the bench that read one tag and then never again.)
// Blocking costs nothing here: IR edges are timestamped in their own interrupt, and MQTT
// runs in loop(). The 7-segment display can share the I2C bus: the ESP32 Wire library
// locks each transaction.
#if USE_RFID
struct TagRead { char uid[15]; uint32_t ms; };
QueueHandle_t tagQueue;

void rfidTask(void *) {
  for (;;) {
    uint8_t uid[7], len = 0;
    if (nfc.readPassiveTargetID(PN532_MIFARE_ISO14443A, uid, &len) && len > 0 && len <= 7) {
      TagRead t;
      t.ms = millis();
      for (int i = 0; i < len; i++) sprintf(t.uid + i * 2, "%02X", uid[i]);
      xQueueSend(tagQueue, &t, 0);
      vTaskDelay(pdMS_TO_TICKS(100));                 // a tag held on the reader reads ~10 times a second
    } else {
      vTaskDelay(pdMS_TO_TICKS(20));
    }
  }
}

void rfidBegin() {
  nfc.begin();
  uint32_t v = 0;
  for (int i = 0; i < 3 && !v; i++) { v = nfc.getFirmwareVersion(); if (!v) delay(200); }
  if (!v) { Serial.println("PN532 not found: check wiring and the I2C DIP switches (power-cycle it)"); return; }
  Serial.printf("PN532 firmware %lu.%lu\n", (v >> 16) & 0xFF, (v >> 8) & 0xFF);
  nfc.SAMConfig();
  rfidOk = true;
  tagQueue = xQueueCreate(8, sizeof(TagRead));
  xTaskCreate(rfidTask, "rfid", 4096, nullptr, 1, nullptr);
}

// In loop(): publish each tag the reader task found.
void rfidPoll() {
  if (!rfidOk) return;
  TagRead t;
  while (xQueueReceive(tagQueue, &t, 0) == pdTRUE) {
    if (!recent.add(t.uid, t.ms)) continue;          // same loco still on the reader
    TagInfo *e = findTag(t.uid);
    char j[120];
    if (e) snprintf(j, sizeof j, "{\"uid\":\"%s\",\"cab\":%d,\"loco\":\"%s\"}", t.uid, e->cab, e->name);
    else snprintf(j, sizeof j, "{\"uid\":\"%s\",\"known\":false}", t.uid);
    Serial.println(j);
    if (mqtt.connected()) mqtt.publish((base + "/tag").c_str(), j, false);
    tagFlashUntil = millis() + 300;
  }
}
#endif

// ---- setup / loop -----------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  rgb(0, 0, 20);
  prefs.begin("speedo", false);
  boots = prefs.getUInt("boots", 0) + 1;
  prefs.putUInt("boots", boots);
  distanceIn = prefs.getFloat("dist", DEFAULT_DISTANCE_IN);
  scale = prefs.getFloat("scale", DEFAULT_SCALE);
  timeoutS = prefs.getUInt("tout", 30);
  clearS = prefs.getFloat("clear", 2.0);
  applySettings();
  base = String(PREFIX "/speedo/") + NODE_NAME;

  pinMode(SENSOR_A_PIN, INPUT_PULLUP);       // harmless with IR modules; stops a bare switch floating
  pinMode(SENSOR_B_PIN, INPUT_PULLUP);
  recA = covered(SENSOR_A_PIN);
  recB = covered(SENSOR_B_PIN);
  attachInterrupt(digitalPinToInterrupt(SENSOR_A_PIN), onEdge, CHANGE);
  attachInterrupt(digitalPinToInterrupt(SENSOR_B_PIN), onEdge, CHANGE);

#if USE_7SEG || USE_RFID
  Wire.begin(I2C_SDA, I2C_SCL);
#endif
#if USE_7SEG
  display.begin(0x70);
  show(0);
#endif
#if USE_RFID
  rfidBegin();
#endif

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(NODE_NAME);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  if (MQTT_PORT == 8883) { tls.setCACert(MQTT_CA); mqtt.setClient(tls); }
  else mqtt.setClient(plain);
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setBufferSize(512);
  mqtt.setCallback(onMessage);
  Serial.printf("%s: boot %lu (%s), %.2f in apart, 1:%g\n", NODE_NAME, (unsigned long)boots,
                resetReason(), distanceIn, scale);
}

// Called with every update: notes when a timing starts, and holds a finished reading.
void took(const SpeedoReading &r) {
  static SpeedoCore::State was = SpeedoCore::IDLE;
  SpeedoCore::State now = core.state();
  if (was == SpeedoCore::IDLE && (now == SpeedoCore::TIMING_AB || now == SpeedoCore::TIMING_BA))
    timingStartMs = millis();
  was = now;
  if (!r.valid) return;
  show(r.scaleMph);                                  // display: right away
  pendingReading = r;                                // MQTT: when the train has cleared
  pendingBridge = bridgeOnline;
  if (bridgeOnline) memcpy(pendingMoving, moving, sizeof moving);
  else memset(pendingMoving, 0, sizeof pendingMoving);
  pending = true;
}

void loop() {
  // 1. Feed every timestamped edge to the timer, in order.
  while (tail != head) {
    Edge e;
    noInterrupts();
    e.us = ring[tail].us; e.a = ring[tail].a; e.b = ring[tail].b;
    tail = (tail + 1) & 31;
    interrupts();
    took(core.update(e.a, e.b, e.us));
  }
  // 2. Let it see the time pass (timeouts, "both clear for clear_s").
  took(core.update(covered(SENSOR_A_PIN), covered(SENSOR_B_PIN), micros()));
  // 3. Once the train has cleared, publish its reading with every tag seen on it.
  if (pending && core.state() == SpeedoCore::IDLE) {
    pending = false;
    publishReading(pendingReading, pendingMoving);
  }
#if USE_RFID
  rfidPoll();
#endif
  if (core.timedOut()) {
    Serial.println("timeout");
    if (mqtt.connected()) mqtt.publish((base + "/event").c_str(), "timeout", false);
  }

  // 4. Network.
  static unsigned long lastTry = 0, lostAt = 0;
  if (WiFi.status() == WL_CONNECTED) {
    if (!mqtt.connected() && millis() - lastTry > 5000) {
      lastTry = millis();
      tls.stop();
      plain.stop();
      connectMqtt();
    }
    mqtt.loop();
    if (mqtt.connected() && millis() - lastDiag >= 60000) { lastDiag = millis(); publishDiag(); }
    lostAt = 0;
  } else {
    // ESP32 core 3.x doesn't always rejoin by itself after a drop (e.g. reason 8, when the
    // access point changes channel), so after 15 s without Wi-Fi, ask it to.
    if (!lostAt) lostAt = millis();
    else if (millis() - lostAt > 15000) {
      Serial.println("Wi-Fi lost for 15 s: reconnecting");
      WiFi.reconnect();
      lostAt = millis();
    }
  }

  // 5. Status LED, written only when it changes: blue = no network, green = ready,
  //    yellow = timing a train, dim yellow = waiting for the train to clear,
  //    cyan flash = a tag was read.
  static int shown = -1;
  int want = millis() < tagFlashUntil ? 4 : !mqtt.connected() ? 0 : core.state() == SpeedoCore::IDLE ? 1
           : core.state() == SpeedoCore::WAIT_CLEAR ? 3 : 2;
  if (want != shown) {
    shown = want;
    if (want == 0) rgb(0, 0, 20);
    else if (want == 1) rgb(0, 20, 0);
    else if (want == 2) rgb(40, 25, 0);
    else if (want == 3) rgb(8, 5, 0);
    else rgb(0, 25, 25);
  }
}
