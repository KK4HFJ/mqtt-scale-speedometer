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
//
// MQTT (prefix layout/speedo/<NODE_NAME>):
//   .../reading     {"mph":42.1,"kmh":67.8,"dir":"AB","ms":1234.5,"scale":87,
//                    "distance_in":24.00,"count":7,"cab":3,"step":40}   retained;
//                    cab/step only when exactly one loco is moving
//   .../event       "timeout" when a timing never finished (not retained)
//   .../status      online / offline (Last Will, retained)
//   .../diag        {"boots":..,"reason":"..","uptime_s":..,"heap":..,"rssi":..} every 60 s
//   .../config      {"distance_in":24.00,"scale":87,"timeout_s":30,"clear_s":2.0} retained
//   .../config/set  send any of those keys to change them; saved in flash
//   subscribes layout/loco/+ (from the bridge) to know which loco is moving
//
// Hardware: any ESP32 (tested target: ESP32-S3 DevKitC-1). Two reflective IR sensors
// between the rails, no higher than the railheads, DISTANCE_IN apart (centre to centre).
// Optional: Adafruit 0.56" 4-digit 7-segment I2C backpack (address 0x70), as in 2016.
// Libraries: PubSubClient; if USE_7SEG: Adafruit LED Backpack + Adafruit GFX.
// Copy secrets.example.h to secrets.h and fill it in.

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <Preferences.h>
#include "secrets.h"
#include "speedo_core.h"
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
#define I2C_SDA            8
#define I2C_SCL            9
#define RGB_PIN            48          // onboard WS2812 shows state; -1 = none

#if USE_7SEG
#include <Wire.h>
#include <Adafruit_GFX.h>
#include "Adafruit_LEDBackpack.h"
Adafruit_7segment display = Adafruit_7segment();
#endif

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

// ---- sensor edges, timestamped in the interrupt ----------------------------------------
struct Edge { uint32_t us; uint8_t a, b; };
volatile Edge ring[32];
volatile uint8_t head = 0, tail = 0;

// Read the pin straight from the GPIO input register: safe in an interrupt even while
// Preferences is writing to flash (digitalRead() lives in flash and might not be).
static inline IRAM_ATTR bool covered(int pin) {
  bool high = (REG_READ(GPIO_IN_REG) >> pin) & 1;
  return SENSOR_ACTIVE_LOW ? !high : high;
}

void IRAM_ATTR onEdge() {
  uint8_t next = (head + 1) & 31;
  if (next == tail) return;                 // full: drop (can't happen at train speeds)
  ring[head].us = micros();
  ring[head].a = covered(SENSOR_A_PIN);
  ring[head].b = covered(SENSOR_B_PIN);
  head = next;
}

// ---- which loco is moving (from the bridge) ---------------------------------------------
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

bool onlyMover(int &cab, int &step) {
  int n = 0;
  for (int i = 0; i < MAX_LOCOS; i++) if (moving[i].cab) { n++; cab = moving[i].cab; step = moving[i].step; }
  return n == 1;
}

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
  char j[160];
  snprintf(j, sizeof j, "{\"boots\":%lu,\"reason\":\"%s\",\"uptime_s\":%lu,\"heap\":%lu,\"rssi\":%d}",
           (unsigned long)boots, resetReason(), millis() / 1000, (unsigned long)ESP.getFreeHeap(), WiFi.RSSI());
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
  publishConfig();
  publishDiag();
  lastDiag = millis();
  Serial.println("MQTT connected");
  return true;
}

void publishReading(const SpeedoReading &r) {
  count++;
  char j[200];
  int n = snprintf(j, sizeof j, "{\"mph\":%.1f,\"kmh\":%.1f,\"dir\":\"%s\",\"ms\":%.1f,\"scale\":%g,\"distance_in\":%.2f,\"count\":%lu",
                   r.scaleMph, r.scaleKmh, r.dir, r.us / 1000.0, scale, distanceIn, (unsigned long)count);
  int cab, step;
  if (onlyMover(cab, step)) n += snprintf(j + n, sizeof j - n, ",\"cab\":%d,\"step\":%d", cab, step);
  snprintf(j + n, sizeof j - n, "}");
  Serial.println(j);
  if (mqtt.connected()) mqtt.publish((base + "/reading").c_str(), j, true);
}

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

  pinMode(SENSOR_A_PIN, INPUT);
  pinMode(SENSOR_B_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(SENSOR_A_PIN), onEdge, CHANGE);
  attachInterrupt(digitalPinToInterrupt(SENSOR_B_PIN), onEdge, CHANGE);

#if USE_7SEG
  Wire.begin(I2C_SDA, I2C_SCL);
  display.begin(0x70);
  show(0);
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

void loop() {
  // 1. Feed every timestamped edge to the timer, in order.
  while (tail != head) {
    Edge e;
    noInterrupts();
    e.us = ring[tail].us; e.a = ring[tail].a; e.b = ring[tail].b;
    tail = (tail + 1) & 31;
    interrupts();
    SpeedoReading r = core.update(e.a, e.b, e.us);
    if (r.valid) { publishReading(r); show(r.scaleMph); }
  }
  // 2. Let it see the time pass (timeouts, "both clear for clear_s").
  SpeedoReading r = core.update(covered(SENSOR_A_PIN), covered(SENSOR_B_PIN), micros());
  if (r.valid) { publishReading(r); show(r.scaleMph); }
  if (core.timedOut()) {
    Serial.println("timeout");
    if (mqtt.connected()) mqtt.publish((base + "/event").c_str(), "timeout", false);
  }

  // 3. Network.
  static unsigned long lastTry = 0;
  if (WiFi.status() == WL_CONNECTED) {
    if (!mqtt.connected() && millis() - lastTry > 5000) {
      lastTry = millis();
      tls.stop();
      plain.stop();
      connectMqtt();
    }
    mqtt.loop();
    if (mqtt.connected() && millis() - lastDiag >= 60000) { lastDiag = millis(); publishDiag(); }
  }

  // 4. Status LED, written only when it changes: blue = no network, green = ready,
  //    yellow = timing a train, dim yellow = waiting for the train to clear.
  static int shown = -1;
  int want = !mqtt.connected() ? 0 : core.state() == SpeedoCore::IDLE ? 1
           : core.state() == SpeedoCore::WAIT_CLEAR ? 3 : 2;
  if (want != shown) {
    shown = want;
    if (want == 0) rgb(0, 0, 20);
    else if (want == 1) rgb(0, 20, 0);
    else if (want == 2) rgb(40, 25, 0);
    else rgb(8, 5, 0);
  }
}
