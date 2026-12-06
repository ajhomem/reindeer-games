// Reindeer light node: one ESP32 per reindeer.
//
// Drives a WS2814 RGBW strip on GPIO16, and optionally the reins strip on
// GPIO17 (both through the 74AHCT125 level shifter), and takes orders over ESP-NOW from the bridge ESP32 that is
// plugged into the Raspberry Pi. Every board running this sketch is told
// apart by its MAC address, so there is nothing to configure per board:
// name it, set its pixel count and color order from the Pi touchscreen.
//
// What it sends: a status message once a second and right after any change
// (state, name, signal strength). The Pi marks a node offline when these stop.
// What it listens for: SET (on/off, color, brightness, effect, speed),
// CONFIG (name, pixel count, color order), IDENTIFY (blink white for 3 s),
// and the bridge beacon, which keeps every reindeer's animation in step.
//
// Relay: every node also passes on whatever it hears (beacons, commands and
// other reindeer's statuses), so a reindeer out of the bridge's range is
// reached through its neighbours. See protocol.h. Nothing to set up: just
// make sure each reindeer can hear at least one other board.
//
// Neighbours: every few seconds the node also reports which boards it hears
// directly and how strongly, so the Pi's Network screen can show the signal
// between reindeer. Serial 's' prints the same list.
//
// Firmware updates come over the reindeer network from the Pi (rd_ota.h);
// the node keeps running its lights while the new image arrives.
//
// Pixel map (rd_map.h): the Pi can tell the node where each part of the strip
// sits on the reindeer. Effects then run across the reindeer instead of along
// the strip, so folded or overlapping parts show the same colors. Mapping is
// done on the touch screen: the node lights one section at a time (MSG_TEST)
// and you tap where it is. Serial 'm' prints the map.
//
// Reins and scene chain: a second strip on GPIO17 (REINS_PIN) lights the reins
// from this reindeer to the next one. The Pi can put every reindeer and its
// reins on one long line (MSG_SCENE, see protocol.h), so effects flow from
// Deer 1 through the reins to Deer 2 and on to the sleigh. Without a scene the
// node works exactly as before. Serial 'c' prints the scene.
//
// Local controls for the bench: BOOT toggles, GPIO19 to GND = on,
// GPIO21 to GND = off. Serial monitor: t / 1 / 0 / f (next effect) / s.
// Onboard blue LED (GPIO2): solid = Pi bridge heard, blinking = not heard.
// GPIO18 LED: follows on/off, like the old espnow_sync sketch.
//
// Needs the "Adafruit NeoPixel" library (Arduino library manager).

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Preferences.h>
#include <Adafruit_NeoPixel.h>
#include "protocol.h"
#include "rd_ota.h"
#include "rd_map.h"

// Build stamp. The Pi finds the same text inside an uploaded .bin, so it can
// tell node and bridge images apart and see which boards are up to date.
__attribute__((used)) const char RD_FW_TAG[] = "RDFW:node:" __DATE__ " " __TIME__;
const char *const FW_BUILD = RD_FW_TAG + 10;

const int STRIP_PIN = 16;
const int REINS_PIN = 17;  // second strip: the reins (board pin "17", often marked TX2)
const int LINK_LED_PIN = 2;
const int STATE_LED_PIN = 18;

// Test output for a plain 4-leg RGB LED (no strip needed): each color leg
// through its own 220-330 ohm resistor to these pins, common leg to GND
// (common cathode) or 3V3 (common anode). It shows the same color as the
// first pixel of the strip, so on/off, color, brightness and effects all
// show on it. Type 'a' in the serial monitor to switch cathode/anode.
const bool ANALOG_RGB_TEST = true;
const int RGB_R_PIN = 25;
const int RGB_G_PIN = 26;
const int RGB_B_PIN = 27;
const int BOOT_BTN_PIN = 0;
const int ON_PIN = 19;
const int OFF_PIN = 21;

const uint16_t DEFAULT_PIXELS = 200;   // 10 m of WS2814 at 20 pixels/m
const uint16_t MAX_PIXELS = 1000;
const uint32_t FRAME_MS = 20;          // 50 frames per second
const uint32_t STATUS_MS = 1000;
const uint32_t LINK_TIMEOUT_MS = 3000;
const uint32_t NEIGHBOR_MS = 3000;     // how often to report neighbours
const uint32_t NEIGHBOR_FRESH_MS = 10000;  // forget a neighbour not heard for this long
const uint32_t INFO_MS = 10000;        // how often to report the firmware build
const uint32_t MAPST_MS = 10000;       // how often to report the pixel map and scene

// Software current cap (see the power plan): about 12 A per module.
// WS2814 12 V draws roughly 16 mA per channel per pixel at full value.
const uint32_t MAX_MILLIAMPS = 12000;
const uint32_t MA_PER_CHANNEL = 16;

// Color orders the Pi can pick from. WS2814 reels differ, so use IDENTIFY
// and the boot test (red, green, blue, white on the first 4 pixels) to check.
const char *ORDER_NAMES[] = {"GRBW", "RGBW", "WRGB", "RBGW", "GRB (no white)"};
const neoPixelType ORDER_TYPES[] = {NEO_GRBW, NEO_RGBW, NEO_WRGB, NEO_RBGW, NEO_GRB};
const uint8_t ORDER_COUNT = 5;

const char *FX_NAMES[] = {"solid", "breathe", "rainbow", "chase", "twinkle", "candy cane", "map colors"};

Adafruit_NeoPixel strip(DEFAULT_PIXELS, STRIP_PIN, NEO_RGBW + NEO_KHZ800);
Adafruit_NeoPixel reins(1, REINS_PIN, NEO_RGBW + NEO_KHZ800);  // sized from the scene
bool reinsBegun = false;
Preferences prefs;

// Current settings (loaded from flash at boot, saved a moment after changes)
LightState st = {1, 255, 120, 40, 60, 160, FX_SOLID, 128};  // warm white, on
uint16_t pixelCount = DEFAULT_PIXELS;
uint8_t colorOrder = 1;  // RGBW
char nodeName[16];
uint32_t lastSeq = 0;
bool commonAnode = false;

uint8_t myMac[6];

// Filled in by the receive callback (WiFi task), applied in loop()
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
volatile bool pendSet = false, pendCfg = false, pendId = false;
SetMsg inSet;
ConfigMsg inCfg;
volatile uint32_t lastBeaconAt = 0;   // local millis when bridge last heard
volatile int32_t clockOffset = 0;     // bridge ms - local ms
volatile int8_t beaconRssi = 0;
volatile uint8_t beaconHops = 0;      // relays the beacon came through (0 = bridge heard directly)

// Relay mesh
SeenCache seenCache;                  // only touched by the receive callback
uint16_t msgId;                       // id of the last message this node created
struct Relay { uint8_t data[RD_MAX_LEN]; uint8_t len; uint8_t repeats; uint32_t rxAt, sendAt; };
QueueHandle_t relayQueue;             // receive callback -> loop()
uint32_t relayedCount = 0;
NeighborTable neighbors;              // guarded by mux

// Firmware update: begin/data messages for this node, receive callback -> loop()
struct OtaIn { uint8_t data[sizeof(OtaDataMsg)]; uint8_t len; };
QueueHandle_t otaQueue;
OtaRx otaRx;
UpdateSink otaSink;
OtaState otaState;

// Pixel map
PixelMap pmap;                         // current map (count 0 = none)
PixelMapRx pmapRx;                     // parts of an upload, only touched in loop()
uint16_t mapU[MAX_PIXELS];             // position of each pixel along the map, MAP_OFF = dark
struct MapIn { uint8_t data[sizeof(MapMsg)]; uint8_t len; };
QueueHandle_t mapQueue;                // receive callback -> loop()
volatile bool pendTest = false;
TestMsg inTest;
uint16_t testStart = 0, testCount = 0;
uint32_t testUntil = 0;                // lighting one section for the map setup
volatile bool pendHilite = false;
HiliteMsg inHilite;
HiliteMsg hilite = {};                 // ranges shown at full brightness
uint32_t hiliteUntil = 0;
bool mapDirty = false;                 // report the map right away

// Scene chain (reins strip + place on the whole line)
SceneCfg scene = {};                   // total 0 = no chain; reinsPx 0 = no reins
volatile bool pendScene = false;
SceneMsg inScene;
bool sceneDirty = false;               // report the scene right away

// Where a pixel sits for the effects (pixelPos). Declared up here so the
// Arduino IDE's automatic prototypes know it. v = place along the effect's
// line (0..span-1, counted from its end, so stripes move from the start to
// the end), hp = hue position (rainbow hue = drift - hp), lag = how far
// behind the start of the chain this pixel breathes (0..65535 of a breath).
struct Pos { uint32_t v; uint16_t hp; uint16_t lag; };

bool statusDirty = true;
uint32_t saveAt = 0;        // when to write settings to flash (0 = nothing pending)
uint32_t identifyUntil = 0;
float level = 0;            // fade level 0..1 for smooth on/off

String macStr(const uint8_t *m) {
  char b[18];
  snprintf(b, sizeof(b), "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
  return String(b);
}

// Time shared with every other reindeer (the bridge clock), for animations
uint32_t syncedMillis() { return millis() + clockOffset; }

// Keep names JSON- and screen-safe
void setName(const char *src) {
  int j = 0;
  for (int i = 0; src[i] && i < 15 && j < 15; i++) {
    char c = src[i];
    if (isalnum((unsigned char)c) || c == ' ' || c == '-' || c == '_') nodeName[j++] = c;
  }
  nodeName[j] = 0;
  if (j == 0) snprintf(nodeName, sizeof(nodeName), "Node-%02X%02X", myMac[4], myMac[5]);
}

// ---------- ESP-NOW ----------

void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len < (int)sizeof(RdHeader) || len > RD_MAX_LEN) return;
  const RdHeader *h = (const RdHeader *)data;
  if (h->magic != RD_MAGIC || h->version != RD_VERSION) return;

  // Whoever transmitted this copy is in direct range. Count every copy, even
  // duplicates and our own messages relayed back, since each one is a reading.
  if (info->rx_ctrl) {
    portENTER_CRITICAL(&mux);
    neighbors.heard(info->src_addr, info->rx_ctrl->rssi, millis());
    portEXIT_CRITICAL(&mux);
  }

  if (memcmp(h->src, myMac, 6) == 0) return;      // our own message coming back
  if (seenCache.seen(*h, millis())) return;       // another copy of one we already had

  if (rdForMe(*h, myMac)) {
    if (h->type == MSG_BEACON && len == sizeof(BeaconMsg)) {
      const BeaconMsg *b = (const BeaconMsg *)data;
      clockOffset = (int32_t)(b->ms - millis());
      lastBeaconAt = millis();
      beaconRssi = info->rx_ctrl ? info->rx_ctrl->rssi : 0;
      beaconHops = h->hops;
    } else if (h->type == MSG_SET && len == sizeof(SetMsg)) {
      portENTER_CRITICAL(&mux);
      memcpy(&inSet, data, sizeof(SetMsg));
      pendSet = true;
      portEXIT_CRITICAL(&mux);
    } else if (h->type == MSG_CONFIG && len == sizeof(ConfigMsg)) {
      portENTER_CRITICAL(&mux);
      memcpy(&inCfg, data, sizeof(ConfigMsg));
      pendCfg = true;
      portEXIT_CRITICAL(&mux);
    } else if (h->type == MSG_IDENTIFY && len == sizeof(IdentifyMsg)) {
      pendId = true;
    } else if (h->type == MSG_MAP && memcmp(h->dst, myMac, 6) == 0) {
      MapIn m;
      memcpy(m.data, data, len);
      m.len = len;
      xQueueSend(mapQueue, &m, 0);  // the Pi sends it again if it doesn't take
    } else if (h->type == MSG_SCENE && len == sizeof(SceneMsg) && memcmp(h->dst, myMac, 6) == 0) {
      portENTER_CRITICAL(&mux);
      memcpy(&inScene, data, sizeof(SceneMsg));
      pendScene = true;
      portEXIT_CRITICAL(&mux);
    } else if (h->type == MSG_HILITE && len == sizeof(HiliteMsg)) {
      portENTER_CRITICAL(&mux);
      memcpy(&inHilite, data, sizeof(HiliteMsg));
      pendHilite = true;
      portEXIT_CRITICAL(&mux);
    } else if (h->type == MSG_TEST && len == sizeof(TestMsg)) {
      portENTER_CRITICAL(&mux);
      memcpy(&inTest, data, sizeof(TestMsg));
      pendTest = true;
      portEXIT_CRITICAL(&mux);
    } else if ((h->type == MSG_OTA_BEGIN || h->type == MSG_OTA_DATA) && memcmp(h->dst, myMac, 6) == 0) {
      OtaIn o;
      memcpy(o.data, data, len);
      o.len = len;
      xQueueSend(otaQueue, &o, 0);  // dropped if full; the Pi sends it again
    }
  }

  // Pass it on, unless it was for this node alone or its hop budget is spent.
  // Sending happens in loop(), after a short random wait.
  if (h->ttl > 1 && memcmp(h->dst, myMac, 6) != 0) {
    Relay r;
    memcpy(r.data, data, len);
    r.len = len;
    r.rxAt = millis();
    RdHeader *rh = (RdHeader *)r.data;
    rh->ttl--;
    rh->hops++;
    // Commands go out twice (no acks on broadcast); beacons and statuses repeat anyway
    r.repeats = (h->type == MSG_SET || h->type == MSG_CONFIG || h->type == MSG_IDENTIFY ||
                 h->type == MSG_MAP || h->type == MSG_TEST || h->type == MSG_HILITE ||
                 h->type == MSG_SCENE) ? 2 : 1;
    xQueueSend(relayQueue, &r, 0);
  }
}

// Send queued relays once their random wait is up. The wait keeps two
// neighbours that heard the same message from transmitting on top of each other.
void serviceRelays() {
  static Relay pend[12];
  static uint8_t n = 0;
  Relay r;
  while (n < 12 && xQueueReceive(relayQueue, &r, 0) == pdTRUE) {
    r.sendAt = millis() + 3 + esp_random() % 25;
    pend[n++] = r;
  }
  for (uint8_t i = 0; i < n;) {
    Relay &p = pend[i];
    if ((int32_t)(millis() - p.sendAt) < 0) { i++; continue; }
    if (((RdHeader *)p.data)->type == MSG_BEACON) {
      BeaconMsg *b = (BeaconMsg *)p.data;  // keep the clock right: add our queue time
      uint32_t now = millis();
      b->ms += now - p.rxAt;
      p.rxAt = now;
    }
    esp_now_send(RD_ALL, p.data, p.len);
    relayedCount++;
    if (--p.repeats) { p.sendAt = millis() + 10 + esp_random() % 15; i++; }
    else pend[i] = pend[--n];
  }
}

bool linked() { return lastBeaconAt && millis() - lastBeaconAt < LINK_TIMEOUT_MS; }

void sendStatus() {
  StatusMsg m = {};
  rdHeader(m.h, MSG_STATUS, myMac, RD_ALL, ++msgId);
  m.st = st;
  m.px = pixelCount;
  m.ord = colorOrder;
  m.rssi = linked() ? beaconRssi : 0;
  m.bhops = linked() ? beaconHops : 0;
  m.uptime = millis() / 1000;
  m.lastSeq = lastSeq;
  strncpy(m.name, nodeName, sizeof(m.name));
  esp_now_send(RD_ALL, (uint8_t *)&m, sizeof(m));
}

uint8_t readNeighbors(NeighborEntry *out, uint8_t max) {
  portENTER_CRITICAL(&mux);
  uint8_t n = neighbors.fill(out, max, millis(), NEIGHBOR_FRESH_MS);
  portEXIT_CRITICAL(&mux);
  return n;
}

void sendNeighbors() {
  NeighborMsg m = {};
  rdHeader(m.h, MSG_NEIGHBORS, myMac, RD_ALL, ++msgId);
  m.count = readNeighbors(m.n, RD_MAX_NB);
  esp_now_send(RD_ALL, (uint8_t *)&m, sizeof(m));
}

void sendMapState() {
  MapStMsg m = {};
  rdHeader(m.h, MSG_MAPST, myMac, RD_ALL, ++msgId);
  m.session = pmap.session;
  m.count = pmap.count;
  m.span = pmap.span;
  m.crc = pmap.count ? pmap.crc() : 0;
  esp_now_send(RD_ALL, (uint8_t *)&m, sizeof(m));
}

void sendSceneState() {
  SceneMsg m = {};
  rdHeader(m.h, MSG_SCENEST, myMac, RD_ALL, ++msgId);
  m.c = scene;
  esp_now_send(RD_ALL, (uint8_t *)&m, sizeof(m));
}

// ---------- scene chain ----------

bool sceneValid(const SceneCfg &c) {
  if (c.reinsPx > REINS_MAX_PIXELS) return false;
  if (!c.total) return true;
  return (uint32_t)c.deer.off + c.deer.len <= c.total && (uint32_t)c.reins.off + c.reins.len <= c.total;
}

// Size the reins strip to the scene and use the reindeer's color order
void applyReins() {
  if (!scene.reinsPx) {
    if (reinsBegun) { reins.clear(); reins.show(); }  // switch off what was lit
    return;
  }
  if (!reinsBegun) { reins.begin(); reinsBegun = true; }
  reins.clear();
  reins.show();
  reins.updateType(ORDER_TYPES[colorOrder] + NEO_KHZ800);
  reins.updateLength(scene.reinsPx);
  reins.clear();
}

void loadScene() {
  prefs.begin("reindeer", true);
  if (prefs.getBytesLength("scene") == sizeof(SceneCfg)) prefs.getBytes("scene", &scene, sizeof(SceneCfg));
  prefs.end();
  if (!sceneValid(scene)) scene = {};
}

void saveScene() {
  prefs.begin("reindeer", false);
  prefs.putBytes("scene", &scene, sizeof(SceneCfg));
  prefs.end();
}

void printScene() {
  if (scene.reinsPx) Serial.printf("Reins: %u pixels on GPIO %d\n", scene.reinsPx, REINS_PIN);
  else Serial.println("Reins: none");
  if (!scene.total) { Serial.println("Scene: none, this reindeer animates on its own"); return; }
  Serial.printf("Scene: line %u long. Reindeer at %u-%u%s", scene.total, scene.deer.off,
                scene.deer.off + scene.deer.len, scene.deer.rev ? " (reversed)" : "");
  if (scene.reinsPx) Serial.printf(", reins at %u-%u%s", scene.reins.off, scene.reins.off + scene.reins.len,
                                   scene.reins.rev ? " (reversed)" : "");
  Serial.println();
}

// ---------- pixel map ----------

void rebuildMap() {
  if (pmap.count) pmap.build(mapU, pixelCount);
}

void serviceMap() {
  MapIn m;
  while (xQueueReceive(mapQueue, &m, 0) == pdTRUE) {
    if (!pmapRx.add(*(const MapMsg *)m.data, m.len, pmap)) continue;
    rebuildMap();
    saveMap();
    mapDirty = true;
    if (pmap.count) Serial.printf("Pixel map: %u anchors, line %u px long\n", pmap.count, pmap.span);
    else Serial.println("Pixel map removed: effects run along the strip");
  }
}

void loadMap() {
  prefs.begin("reindeer", true);
  size_t len = prefs.getBytesLength("map");
  if (len >= 6 && len <= 6 + sizeof(pmap.a) && (len - 6) % sizeof(MapAnchor) == 0) {
    uint8_t buf[6 + sizeof(pmap.a)];
    prefs.getBytes("map", buf, len);
    memcpy(&pmap.count, buf, 2);
    memcpy(&pmap.span, buf + 2, 2);
    memcpy(&pmap.session, buf + 4, 2);
    memcpy(pmap.a, buf + 6, len - 6);
    if (pmap.count != (len - 6) / sizeof(MapAnchor) || !pmap.valid()) pmap.count = 0;
  }
  prefs.end();
}

void saveMap() {
  static uint8_t buf[6 + sizeof(pmap.a)];
  memcpy(buf, &pmap.count, 2);
  memcpy(buf + 2, &pmap.span, 2);
  memcpy(buf + 4, &pmap.session, 2);
  memcpy(buf + 6, pmap.a, pmap.count * sizeof(MapAnchor));
  prefs.begin("reindeer", false);
  prefs.putBytes("map", buf, 6 + pmap.count * sizeof(MapAnchor));
  prefs.end();
}

void printMap() {
  if (!pmap.count) { Serial.println("No pixel map: effects run along the strip"); return; }
  Serial.printf("Pixel map: %u anchors, line %u px long, check %04X\n", pmap.count, pmap.span, pmap.crc());
  for (uint16_t i = 0; i < pmap.count; i++) {
    if (pmap.a[i].u == MAP_OFF) Serial.printf("  pixel %u on: dark\n", pmap.a[i].px);
    else Serial.printf("  pixel %u at %u%%\n", pmap.a[i].px, (unsigned)((uint32_t)pmap.a[i].u * 100 / 65534));
  }
}

// ---------- firmware updates ----------

void sendOtaReq(uint16_t session, uint16_t base, uint32_t mask, uint8_t state, uint8_t err) {
  OtaReqMsg m = {};
  rdHeader(m.h, MSG_OTA_REQ, myMac, RD_ALL, ++msgId);
  m.session = session;
  m.base = base;
  m.mask = mask;
  m.state = state;
  m.err = err;
  esp_now_send(RD_ALL, (uint8_t *)&m, sizeof(m));
  if (state != OTA_ST_NEED) delay(15);  // DONE/FAIL go out three times; space them
}

void sendInfo() {
  InfoMsg m = {};
  rdHeader(m.h, MSG_INFO, myMac, RD_ALL, ++msgId);
  m.otaErr = otaState.err;
  m.otaCount = otaState.count;
  strncpy(m.build, FW_BUILD, sizeof(m.build));
  esp_now_send(RD_ALL, (uint8_t *)&m, sizeof(m));
}

void serviceOta() {
  OtaIn o;
  while (xQueueReceive(otaQueue, &o, 0) == pdTRUE) {
    const RdHeader *h = (const RdHeader *)o.data;
    if (h->type == MSG_OTA_BEGIN && o.len == sizeof(OtaBeginMsg)) {
      const OtaBeginMsg *b = (const OtaBeginMsg *)o.data;
      uint8_t tag[8];
      rdOtaTag(*b, tag);
      if (memcmp(tag, b->tag, 8) != 0) {
        Serial.println("Firmware update refused: wrong key");
        sendOtaReq(b->session, 0, 0, OTA_ST_FAIL, OTA_BAD_TAG);
        continue;
      }
      if (!otaRx.active && b->session != otaRx.session)
        Serial.printf("Firmware update: receiving %lu bytes\n", (unsigned long)b->size);
      otaRx.begin(otaSink, b->session, b->size, b->sha, millis());
    } else if (h->type == MSG_OTA_DATA && o.len >= offsetof(OtaDataMsg, data)) {
      const OtaDataMsg *d = (const OtaDataMsg *)o.data;
      if (o.len != offsetof(OtaDataMsg, data) + d->len) continue;
      otaRx.chunk(otaSink, d->session, d->idx, d->len, d->data, millis());
    }
    if (otaRx.justEnded) break;
  }
  otaRx.poll(otaSink, millis());
  if (!otaRx.justEnded) return;
  otaRx.justEnded = false;
  uint8_t err = otaRx.result;
  rdOtaFinish(otaState, err);
  if (err == OTA_OK) {
    Serial.println("Firmware update: installed, restarting");
    saveSettings();
    delay(300);  // let the DONE message and its relays get out
    ESP.restart();
  }
  Serial.printf("Firmware update failed (error %d), keeping this firmware\n", err);
  sendInfo();
}

// ---------- settings ----------

void loadSettings() {
  prefs.begin("reindeer", true);
  if (prefs.getBytesLength("st") == sizeof(st)) prefs.getBytes("st", &st, sizeof(st));
  pixelCount = prefs.getUShort("px", DEFAULT_PIXELS);
  colorOrder = prefs.getUChar("ord", 1);
  commonAnode = prefs.getBool("anode", false);
  String n = prefs.getString("name", "");
  prefs.end();
  if (pixelCount < 1 || pixelCount > MAX_PIXELS) pixelCount = DEFAULT_PIXELS;
  if (colorOrder >= ORDER_COUNT) colorOrder = 1;
  if (st.fx >= FX_COUNT) st.fx = FX_SOLID;
  setName(n.c_str());
}

void saveSettings() {
  prefs.begin("reindeer", false);
  prefs.putBytes("st", &st, sizeof(st));
  prefs.putUShort("px", pixelCount);
  prefs.putUChar("ord", colorOrder);
  prefs.putBool("anode", commonAnode);
  prefs.putString("name", nodeName);
  prefs.end();
  Serial.println("Settings saved");
}

// Save 2 s after the last change, so dragging a slider doesn't wear the flash
void changed() {
  statusDirty = true;
  saveAt = millis() + 2000;
  digitalWrite(STATE_LED_PIN, st.on);
}

void applyStrip() {
  strip.clear();
  strip.show();
  strip.updateType(ORDER_TYPES[colorOrder] + NEO_KHZ800);
  strip.updateLength(pixelCount);
  strip.clear();
  rebuildMap();
  applyReins();
}

// ---------- effects ----------

static inline uint8_t scale8(uint8_t v, uint16_t s) { return (uint16_t)v * s / 255; }

// Small deterministic hash, so twinkles match on every reindeer
static inline uint32_t hash32(uint32_t x) {
  x ^= x >> 16; x *= 0x7feb352d; x ^= x >> 15; x *= 0x846ca68b; x ^= x >> 16;
  return x;
}

// Pixel picked on the map screen: shown at full brightness over the effect
bool hilited(uint16_t i) {
  if (!hiliteUntil || (int32_t)(millis() - hiliteUntil) >= 0) return false;
  for (uint8_t j = 0; j < hilite.count && j < HILITE_MAX; j++)
    if (i >= hilite.r[j].start && i < (uint32_t)hilite.r[j].start + hilite.r[j].count) return true;
  return false;
}

// Where a pixel sits for the effects: see pixelPos()
// s = 0 for the reindeer strip, 1 for the reins. local = ignore the scene
// (the map screen's still colors are worked out for this reindeer alone).
Pos pixelPos(uint8_t s, uint16_t i, uint16_t n, bool local) {
  Pos p = {0, 0, 0};
  if (scene.total && !local) {
    const ScenePart &sp = s ? scene.reins : scene.deer;
    // f = 0..65535 along this part: the map line for the reindeer, the strip for the reins
    uint32_t f = (s == 0 && pmap.count) ? mapU[i] : (n > 1 ? (uint32_t)i * 65535 / (n - 1) : 0);
    if (f > 65535) f = 65535;
    if (sp.rev) f = 65535 - f;
    uint32_t g = sp.off + ((f * sp.len) >> 16);
    if (g >= scene.total) g = scene.total - 1;
    p.v = scene.total - 1 - g;
    p.hp = (uint16_t)((g << 16) / scene.total);
    p.lag = p.hp;
    return p;
  }
  if (s == 0 && pmap.count) {  // along the map line
    uint32_t span = pmap.span ? pmap.span : 1;
    p.v = span - 1 - (((uint32_t)mapU[i] * span) >> 16);
    p.hp = mapU[i];
  } else {  // along the strip
    p.v = i;
    p.hp = (uint16_t)(0 - (uint32_t)i * 65536UL / (n ? n : 1));
  }
  return p;
}

// Color of one pixel for the current effect, before brightness k
void effectAt(const Pos &p, uint64_t t, uint32_t spd, uint16_t k, uint8_t c[4], uint16_t &kk) {
  kk = k;
  c[0] = st.r; c[1] = st.g; c[2] = st.b; c[3] = st.w;
  switch (st.fx) {
    case FX_BREATHE: {
      uint32_t period = 8000 - spd * 28;  // ~0.9 to 8 s
      float ph = (t % period) / (float)period - p.lag / 65536.0f;  // in a chain the breath travels along it
      if (ph < 0) ph += 1;
      float s = 0.15f + 0.85f * (0.5f - 0.5f * cosf(ph * 2 * PI));
      kk = k * s;
      break;
    }
    case FX_RAINBOW:
    case FX_MAPVIEW: {  // map colors = the rainbow at time 0, standing still
      uint16_t base = st.fx == FX_RAINBOW ? (uint16_t)(t * spd / 8) : 0;
      uint32_t col = strip.gamma32(strip.ColorHSV((uint16_t)(base - p.hp)));
      c[0] = col >> 16; c[1] = col >> 8; c[2] = col; c[3] = 0;
      break;
    }
    case FX_CHASE: {
      uint32_t off = (uint32_t)(t * spd / 8000);  // pixels moved
      if (((p.v + off) % 10) >= 3) kk = k / 12;
      break;
    }
    case FX_TWINKLE: {
      uint32_t frame = (uint32_t)(t * spd / 40000);  // new sparkle pattern every few hundred ms
      if (hash32(p.v * 7919 + frame) % 18 == 0) { c[0] = c[1] = c[2] = 0; c[3] = 255; }
      else kk = k / 3;
      break;
    }
    case FX_CANDY: {
      uint32_t off = (uint32_t)(t * spd / 8000);
      bool red = ((p.v + off) / 6) % 2;
      c[0] = red ? 255 : 0; c[1] = 0; c[2] = 0; c[3] = red ? 0 : 255;
      break;
    }
    default:
      break;  // solid
  }
}

void render() {
  uint64_t t = syncedMillis();
  uint16_t n = strip.numPixels();
  uint16_t rn = scene.reinsPx ? reins.numPixels() : 0;
  uint16_t k = (uint16_t)(st.bri * level);  // overall brightness 0..255
  uint32_t spd = st.spd ? st.spd : 1;
  bool mapped = pmap.count > 0;

  // Map setup: light only the section being placed, whatever else is going on
  if (testUntil && (int32_t)(millis() - testUntil) < 0) {
    strip.clear();
    if (rn) reins.clear();
    bool rgbOnly = colorOrder == 4;
    for (uint32_t i = testStart; i < (uint32_t)testStart + testCount && i < n; i++)
      strip.setPixelColor(i, rgbOnly ? 150 : 0, rgbOnly ? 150 : 0, rgbOnly ? 150 : 0, rgbOnly ? 0 : 200);
    return;
  }

  if (millis() < identifyUntil) {
    bool lit = (millis() / 250) % 2;
    for (uint16_t i = 0; i < n; i++) strip.setPixelColor(i, 0, 0, 0, lit ? 180 : 0);
    for (uint16_t i = 0; i < rn; i++) reins.setPixelColor(i, 0, 0, 0, lit ? 180 : 0);
    if (n >= 4 && lit) {  // color-order check: red, green, blue, white
      strip.setPixelColor(0, 180, 0, 0, 0);
      strip.setPixelColor(1, 0, 180, 0, 0);
      strip.setPixelColor(2, 0, 0, 180, 0);
      strip.setPixelColor(3, 0, 0, 0, 180);
    }
    return;
  }

  // Effects run along each pixel's place: on the map line, on the strip, or
  // on the whole chain of reindeer and reins when the Pi set up a scene
  bool local = st.fx == FX_MAPVIEW;
  uint8_t c[4];
  uint16_t kk;
  for (uint16_t i = 0; i < n; i++) {
    effectAt(pixelPos(0, i, n, local), t, spd, k, c, kk);
    if (hiliteUntil && hilited(i)) kk = 255;  // section picked on the map screen
    strip.setPixelColor(i, scale8(c[0], kk), scale8(c[1], kk), scale8(c[2], kk), scale8(c[3], kk));
  }
  for (uint16_t i = 0; i < rn; i++) {
    effectAt(pixelPos(1, i, rn, local), t, spd, k, c, kk);
    reins.setPixelColor(i, scale8(c[0], kk), scale8(c[1], kk), scale8(c[2], kk), scale8(c[3], kk));
  }

  // Parts of the strip the map marks as hidden stay dark
  if (mapped)
    for (uint16_t i = 0; i < n; i++)
      if (mapU[i] == MAP_OFF) strip.setPixelColor(i, 0);

  // Current cap over both strips (one power supply): scale the frame down if
  // it would draw too much
  uint8_t bpp = (colorOrder == 4) ? 3 : 4;
  uint8_t *p = strip.getPixels();
  uint8_t *q = rn ? reins.getPixels() : nullptr;
  uint32_t bytes = (uint32_t)n * bpp, rbytes = q ? (uint32_t)rn * bpp : 0;
  uint32_t sum = 0;
  for (uint32_t i = 0; i < bytes; i++) sum += p[i];
  for (uint32_t i = 0; i < rbytes; i++) sum += q[i];
  uint32_t ma = sum * MA_PER_CHANNEL / 255;
  if (ma > MAX_MILLIAMPS) {
    uint32_t f = MAX_MILLIAMPS * 256 / ma;
    for (uint32_t i = 0; i < bytes; i++) p[i] = (p[i] * f) >> 8;
    for (uint32_t i = 0; i < rbytes; i++) q[i] = (q[i] * f) >> 8;
  }
}

// Mirror pixel 0 onto the plain RGB test LED. White is mixed into R, G and B.
void showTestLed() {
  uint32_t c = strip.getPixelColor(0);  // 0xWWRRGGBB whatever the strip order
  uint8_t w = c >> 24;
  uint8_t ch[3] = {(uint8_t)(c >> 16), (uint8_t)(c >> 8), (uint8_t)c};
  // A small LED looks much brighter than a strip pixel at low values; gamma evens it out
  const int pins[3] = {RGB_R_PIN, RGB_G_PIN, RGB_B_PIN};
  for (int i = 0; i < 3; i++) {
    uint16_t v = ch[i] + w;
    uint8_t out = strip.gamma8(v > 255 ? 255 : v);
    analogWrite(pins[i], commonAnode ? 255 - out : out);
  }
}

// ---------- local controls ----------

struct Button {
  int pin; bool last; uint32_t lastPress;
  bool pressed() {
    bool now = digitalRead(pin);
    bool hit = (now == LOW && last == HIGH && millis() - lastPress > 200);
    if (hit) lastPress = millis();
    last = now;
    return hit;
  }
};
Button bootBtn = {BOOT_BTN_PIN, HIGH, 0};
Button onBtn = {ON_PIN, HIGH, 0};
Button offBtn = {OFF_PIN, HIGH, 0};

void setOn(bool on, const char *why) {
  st.on = on;
  Serial.printf("%s -> %s\n", why, on ? "ON" : "OFF");
  changed();
}

void printStatus() {
  Serial.printf("%s  %s  %s  rgbw %d,%d,%d,%d  bri %d  fx %s  spd %d  px %d  order %s\n",
                nodeName, macStr(myMac).c_str(), st.on ? "ON" : "OFF", st.r, st.g, st.b, st.w,
                st.bri, FX_NAMES[st.fx], st.spd, pixelCount, ORDER_NAMES[colorOrder]);
  if (ANALOG_RGB_TEST)
    Serial.printf("RGB test LED on GPIO %d/%d/%d, common %s\n", RGB_R_PIN, RGB_G_PIN, RGB_B_PIN,
                  commonAnode ? "anode" : "cathode");
  Serial.printf("Bridge: %s", linked() ? "linked" : "not heard");
  if (linked()) {
    Serial.printf(", %d dBm", beaconRssi);
    if (beaconHops) Serial.printf(", through %d relay%s", beaconHops, beaconHops > 1 ? "s" : "");
    else Serial.print(", direct");
  }
  Serial.printf(". Relayed %lu messages for others\n", (unsigned long)relayedCount);
  NeighborEntry nb[8];
  uint8_t n = readNeighbors(nb, 8);
  Serial.printf("Firmware %s, last update result %d%s\n", FW_BUILD, otaState.err,
                otaRx.active ? ", update in progress" : "");
  Serial.printf("Hears %d board%s directly:\n", n, n == 1 ? "" : "s");
  for (uint8_t i = 0; i < n; i++) Serial.printf("  %s  %d dBm\n", macStr(nb[i].mac).c_str(), nb[i].rssi);
  printScene();
}

// ---------- main ----------

void setup() {
  Serial.begin(115200);
  pinMode(LINK_LED_PIN, OUTPUT);
  pinMode(STATE_LED_PIN, OUTPUT);
  pinMode(BOOT_BTN_PIN, INPUT_PULLUP);
  pinMode(ON_PIN, INPUT_PULLUP);
  pinMode(OFF_PIN, INPUT_PULLUP);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(RD_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_get_mac(WIFI_IF_STA, myMac);
  msgId = esp_random();  // so a reboot doesn't reuse ids that neighbours still remember
  relayQueue = xQueueCreate(16, sizeof(Relay));
  mapQueue = xQueueCreate(8, sizeof(MapIn));
  otaQueue = xQueueCreate(40, sizeof(OtaIn));
  otaRx.sendReq = sendOtaReq;
  rdOtaBoot(otaState);

  loadSettings();
  loadMap();
  loadScene();
  strip.begin();
  applyStrip();
  digitalWrite(STATE_LED_PIN, st.on);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed, restarting");
    delay(1000);
    ESP.restart();
  }
  esp_now_register_recv_cb(onRecv);
  esp_now_peer_info_t p = {};
  memcpy(p.peer_addr, RD_ALL, 6);
  p.channel = RD_CHANNEL;
  p.encrypt = false;
  esp_now_add_peer(&p);
  if (!rdRadioSetup()) Serial.println("Long Range / TX power setting refused, using normal rate");

  Serial.printf("\nReindeer node \"%s\" (%s), channel %d%s\n", nodeName, macStr(myMac).c_str(), RD_CHANNEL, RD_LONG_RANGE ? ", long range" : "");
  Serial.println("BOOT/'t' toggles, GPIO19/'1' on, GPIO21/'0' off, 'f' next effect, 's' status, 'm' pixel map, 'c' scene");
  identifyUntil = millis() + 1500;  // boot test: blink + color-order check
}

void loop() {
  static uint32_t lastFrame = 0, lastStatus = 0, lastNeighbors = 0, lastInfo = 0, lastMapSt = 0;

  serviceRelays();
  serviceOta();
  serviceMap();

  // Trial run of new firmware: keep it once the bridge is heard, else go back
  if (linked()) rdOtaGood(otaState);
  rdOtaCheckTrial(otaState);

  // Commands received over ESP-NOW
  if (pendSet) {
    SetMsg m;
    portENTER_CRITICAL(&mux);
    m = inSet; pendSet = false;
    portEXIT_CRITICAL(&mux);
    if (m.mask & F_ON) st.on = m.st.on;
    if (m.mask & F_COLOR) { st.r = m.st.r; st.g = m.st.g; st.b = m.st.b; st.w = m.st.w; }
    if (m.mask & F_BRI) st.bri = m.st.bri;
    if ((m.mask & F_FX) && m.st.fx < FX_COUNT) st.fx = m.st.fx;
    if ((m.mask & F_SPD) && m.st.spd) st.spd = m.st.spd;
    lastSeq = m.seq;
    changed();
  }
  if (pendCfg) {
    ConfigMsg m;
    portENTER_CRITICAL(&mux);
    m = inCfg; pendCfg = false;
    portEXIT_CRITICAL(&mux);
    bool restrip = false;
    if ((m.mask & C_PX) && m.px >= 1 && m.px <= MAX_PIXELS) { pixelCount = m.px; restrip = true; }
    if ((m.mask & C_ORD) && m.ord < ORDER_COUNT) { colorOrder = m.ord; restrip = true; }
    if (m.mask & C_NAME) { char n[17] = {0}; memcpy(n, m.name, 16); setName(n); }
    if (restrip) applyStrip();
    lastSeq = m.seq;
    Serial.printf("Config: \"%s\", %d pixels, %s\n", nodeName, pixelCount, ORDER_NAMES[colorOrder]);
    changed();
  }
  if (pendTest) {
    TestMsg m;
    portENTER_CRITICAL(&mux);
    m = inTest; pendTest = false;
    portEXIT_CRITICAL(&mux);
    testStart = m.start;
    testCount = m.count;
    testUntil = m.count ? millis() + (m.hold ? m.hold : 30) * 1000UL : 0;
  }
  if (pendHilite) {
    portENTER_CRITICAL(&mux);
    hilite = inHilite; pendHilite = false;
    portEXIT_CRITICAL(&mux);
    hiliteUntil = hilite.count ? millis() + (hilite.hold ? hilite.hold : 10) * 1000UL : 0;
  }
  if (pendScene) {
    SceneMsg m;
    portENTER_CRITICAL(&mux);
    m = inScene; pendScene = false;
    portEXIT_CRITICAL(&mux);
    if (sceneValid(m.c)) {
      bool same = memcmp(&m.c, &scene, sizeof(SceneCfg)) == 0;
      bool resize = m.c.reinsPx != scene.reinsPx;
      scene = m.c;
      if (resize) applyReins();
      if (!same) { saveScene(); printScene(); }
    }
    sceneDirty = true;  // tell the Pi either way, it waits for this
  }
  if (pendId) {
    pendId = false;
    identifyUntil = millis() + 3000;
    Serial.println("Identify");
  }

  // Local buttons and serial
  if (bootBtn.pressed()) setOn(!st.on, "BOOT");
  if (onBtn.pressed()) setOn(true, "ON button");
  if (offBtn.pressed()) setOn(false, "OFF button");
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 't') setOn(!st.on, "serial");
    if (c == '1') setOn(true, "serial");
    if (c == '0') setOn(false, "serial");
    if (c == 'f') { st.fx = (st.fx + 1) % FX_COUNT; Serial.printf("Effect: %s\n", FX_NAMES[st.fx]); changed(); }
    if (c == 's') printStatus();
    if (c == 'm') printMap();
    if (c == 'c') printScene();
    if (c == 'a') {
      commonAnode = !commonAnode;
      Serial.printf("RGB test LED: common %s\n", commonAnode ? "anode" : "cathode");
      changed();
    }
  }

  // Animation
  if (millis() - lastFrame >= FRAME_MS) {
    lastFrame = millis();
    float target = st.on ? 1.0f : 0.0f;
    level += (target - level) * 0.15f;  // ~300 ms fade
    if (fabsf(target - level) < 0.005f) level = target;
    render();
    if (ANALOG_RGB_TEST) showTestLed();
    strip.show();
    if (scene.reinsPx) reins.show();
    // Link LED: solid when the Pi bridge is heard, slow blink when not
    digitalWrite(LINK_LED_PIN, linked() ? HIGH : ((millis() / 500) % 2));
  }

  // Status heartbeat, and right away after a change
  if (statusDirty || millis() - lastStatus >= STATUS_MS) {
    statusDirty = false;
    lastStatus = millis();
    sendStatus();
  }

  // Neighbour report, kept half a status period away from the status
  if (millis() - lastNeighbors >= NEIGHBOR_MS && millis() - lastStatus >= STATUS_MS / 2) {
    lastNeighbors = millis();
    sendNeighbors();
  }

  // Firmware build, every 10 s starting 3 s after boot
  if ((lastInfo == 0 && millis() > 3000) || (lastInfo && millis() - lastInfo >= INFO_MS)) {
    lastInfo = millis();
    sendInfo();
  }

  // Pixel map and scene, every 10 s starting 5 s after boot, and right after a change
  if (mapDirty || (lastMapSt == 0 && millis() > 5000) || (lastMapSt && millis() - lastMapSt >= MAPST_MS)) {
    mapDirty = false;
    lastMapSt = millis();
    sendMapState();
    sceneDirty = true;  // goes out on a later loop, so the two don't collide
  } else if (sceneDirty && millis() - lastMapSt >= 40) {
    sceneDirty = false;
    sendSceneState();
  }

  serviceRelays();

  if (saveAt && (int32_t)(millis() - saveAt) >= 0) {
    saveAt = 0;
    saveSettings();
  }
  delay(2);
}
