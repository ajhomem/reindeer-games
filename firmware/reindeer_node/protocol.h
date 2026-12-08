// Shared ESP-NOW protocol between reindeer_node and reindeer_bridge.
// Keep this file identical in both sketch folders.
//
// Version 2 is a flooding relay mesh. Every message is broadcast and carries
// the MAC of the board that first sent it (src), who it is for (dst), a
// per-sender message id and a hop budget (ttl). Every node that hears a
// message it hasn't seen before handles it if it's for it, then sends it on
// again with ttl - 1. Copies that come back by another path are recognised by
// (src, id) and dropped. So a reindeer that can't hear the bridge still gets
// commands and the beacon through its neighbours, and its status finds its
// way back the same way. Version 1 boards ignore version 2 traffic, so every
// board needs the new firmware.
//
// Neighbour report (added later, still version 2): every node also tells the
// bridge which boards it hears directly and how strongly (MSG_NEIGHBORS), so
// the Pi can draw node-to-node signal. Older version 2 boards relay these
// reports without understanding them, so boards can be updated one at a time.
//
// Pixel map (added later, still version 3): the Pi can give each reindeer a
// map that puts every pixel at a position along an imaginary line across the
// reindeer (MSG_MAP), so folded or overlapping parts of the strip animate
// together. MSG_TEST lights one section for the map setup on the touch screen,
// and MSG_MAPST tells the Pi which map a node has. Older boards relay these
// without understanding them.
//
// Scene chain (added later, still version 3): several reindeer, the reins
// between them and the sleigh act as one long line, so an animation flows
// from Deer 1 through its reins to Deer 2 and on to the sleigh. Each node
// can drive a second strip (the reins) on its own data pin. The Pi works out
// where each node's reindeer and reins sit on the line and sends each node
// its share (MSG_SCENE); the node reports what it uses (MSG_SCENEST). Every
// node already runs on the bridge clock, so their parts join up. Older boards
// relay these without understanding them and keep animating on their own.
#pragma once
#include <stdint.h>
#include <string.h>

const uint32_t RD_MAGIC = 0x52444552;  // "RDER": ignore unrelated ESP-NOW traffic
const uint8_t RD_VERSION = 3;          // 3: Long Range, neighbour lists, updates over the air
const uint8_t RD_CHANNEL = 1;          // every board must use the same WiFi channel
const uint8_t RD_TTL = 5;              // most relay hops a message may take

// Long Range mode: ESP-NOW is sent at Espressif's 250 kbit/s LR rate, which
// reaches roughly twice as far as normal Wi-Fi rates. Boards still receive
// normal-rate traffic, but a board with this off can't hear one with it on,
// so set it the same on every board and reflash them all together.
const bool RD_LONG_RANGE = true;

enum : uint8_t { MSG_BEACON = 1, MSG_STATUS = 2, MSG_SET = 3, MSG_CONFIG = 4, MSG_IDENTIFY = 5, MSG_NEIGHBORS = 6,
               MSG_OTA_BEGIN = 7, MSG_INFO = 8, MSG_OTA_DATA = 9, MSG_OTA_REQ = 10,
               MSG_MAP = 11, MSG_TEST = 12, MSG_MAPST = 13, MSG_HILITE = 14,
               MSG_SCENE = 15, MSG_SCENEST = 16, MSG_DIAG = 17, MSG_CRASH = 18 };

// Which LightState fields a SET message carries
enum : uint8_t { F_ON = 1, F_COLOR = 2, F_BRI = 4, F_FX = 8, F_SPD = 16 };

// Which fields a CONFIG message carries
enum : uint8_t { C_PX = 1, C_ORD = 2, C_NAME = 4 };

// FX_MAPVIEW: rainbow laid along the pixel map that doesn't move, for the map screen
enum : uint8_t { FX_SOLID = 0, FX_BREATHE, FX_RAINBOW, FX_CHASE, FX_TWINKLE, FX_CANDY, FX_MAPVIEW, FX_COUNT };

static const uint8_t RD_ALL[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

struct __attribute__((packed)) RdHeader {
  uint32_t magic;
  uint8_t type;
  uint8_t version;
  uint8_t ttl;      // hops left; a relay sends the message on only if ttl > 1
  uint8_t hops;     // relays it has been through so far (0 = straight from src)
  uint16_t id;      // per-sender message number, for dropping duplicate copies
  uint8_t src[6];   // board that created the message
  uint8_t dst[6];   // board it is for, or RD_ALL
};

struct __attribute__((packed)) LightState {
  uint8_t on, r, g, b, w;  // on/off and RGBW color
  uint8_t bri;             // master brightness 0-255
  uint8_t fx;              // effect number (FX_*)
  uint8_t spd;             // effect speed 1-255
};

// Bridge -> everyone, twice a second. Carries the bridge clock so every
// reindeer runs its animation in step with the others. Relays add the time a
// beacon waited in their queue, so the clock stays right after several hops.
struct __attribute__((packed)) BeaconMsg { RdHeader h; uint32_t ms; };

// Node -> bridge (dst = RD_ALL, relayed like everything else), once a second
// and right after any change.
struct __attribute__((packed)) StatusMsg {
  RdHeader h;
  LightState st;
  uint16_t px;       // pixel count
  uint8_t ord;       // color order index
  int8_t rssi;       // signal of the beacon as this node hears it (0 = none)
  uint8_t bhops;     // relay hops the beacon took to reach this node (0 = direct)
  uint32_t uptime;   // seconds
  uint32_t lastSeq;  // last command sequence applied
  char name[16];
};

struct __attribute__((packed)) SetMsg { RdHeader h; uint32_t seq; uint8_t mask; LightState st; };
// Sweep on (2026-12-08): SetMsg st.on with bit 7 set = turn on with a sweep:
// pixels light along the scene line (or the reindeer's own map/strip) over
// (on & 0x3F) seconds, backwards when bit 6 is set. Older nodes just see
// "on" (any nonzero value) and switch straight on.
#define SET_SWEEP 0x80
#define SET_SWEEP_BACK 0x40
#define SET_SWEEP_SECS 0x3F
struct __attribute__((packed)) ConfigMsg { RdHeader h; uint32_t seq; uint8_t mask; uint16_t px; uint8_t ord; char name[16]; };
struct __attribute__((packed)) IdentifyMsg { RdHeader h; uint32_t seq; };

// Node -> bridge every few seconds: the boards this node hears directly (the
// last transmitter of any message, so the bridge, other reindeer, or a relay)
// and their average signal. Strongest first, at most RD_MAX_NB of them. Must
// fit in 59 bytes, the most that older version 2 relays pass on.
const uint8_t RD_MAX_NB = 5;
struct __attribute__((packed)) NeighborEntry { uint8_t mac[6]; int8_t rssi; };
struct __attribute__((packed)) NeighborMsg { RdHeader h; uint8_t count; NeighborEntry n[RD_MAX_NB]; };

// Firmware updates over the reindeer network (see rd_ota.h).
// Bridge -> one node: get ready for a new firmware image. tag = first 8 bytes
// of HMAC-SHA256(RD_OTA_KEY, dst, session, size, sha), made by the Pi.
struct __attribute__((packed)) OtaBeginMsg {
  RdHeader h; uint16_t session; uint32_t size; uint8_t sha[32]; uint8_t tag[8];
};
// Bridge -> node: one piece of the image. Every piece is OTA_CHUNK bytes except the last.
const uint8_t OTA_CHUNK = 200;
struct __attribute__((packed)) OtaDataMsg { RdHeader h; uint16_t session; uint16_t idx; uint8_t len; uint8_t data[OTA_CHUNK]; };
// Node -> bridge: which pieces it still needs from base (bit i = piece base+i),
// or that it is done or has given up.
enum : uint8_t { OTA_ST_NEED = 1, OTA_ST_DONE = 2, OTA_ST_FAIL = 3 };
struct __attribute__((packed)) OtaReqMsg { RdHeader h; uint16_t session; uint16_t base; uint32_t mask; uint8_t state; uint8_t err; };

// Node -> bridge every 10 s and at boot: which firmware build it runs and the
// result of its last update (see OTA_* in rd_ota.h).
struct __attribute__((packed)) InfoMsg { RdHeader h; uint8_t otaErr; uint8_t otaCount; char build[20]; };

// Node -> bridge 4 s after boot and every 30 s: why the node last restarted and
// how it is doing, so the Pi can log what makes a reindeer drop out. Older
// boards relay it without understanding it; an older bridge ignores it.
enum : uint8_t { DIAG_NONE = 0, DIAG_SETUP, DIAG_RELAY, DIAG_OTA, DIAG_MAP, DIAG_CMD, DIAG_RENDER,
                 DIAG_SHOW, DIAG_SEND, DIAG_SAVE, DIAG_SERIAL, DIAG_RADIO };
struct __attribute__((packed)) DiagMsg {
  RdHeader h;
  uint8_t reset;       // esp_reset_reason() of the last start (esp_reset_reason_t)
  uint8_t crumb;       // DIAG_* step loop() was in when a watchdog/crash reset hit, DIAG_RADIO
                       // after the node restarted itself because its radio went silent, else 0
  uint16_t boots;      // starts counted in flash
  uint16_t heapKb;     // free heap now
  uint16_t minHeapKb;  // lowest free heap since start
  uint16_t maxLoopMs;  // longest pass through loop() since the last report
  uint16_t sendFails;  // ESP-NOW sends refused since the last report
  uint16_t linkLost;   // times the bridge beacon went missing (>3 s) since start
  uint16_t noBeaconS;  // seconds since the bridge beacon was last heard (0xFFFF = never)
};

// Node -> bridge after a crash or watchdog reset: the crash snapshot the ESP32
// saved to flash (core dump summary). Sent with each health report for the
// first few minutes, then the snapshot is erased. pc and bt are code addresses
// in the firmware the node ran then; elf = start of that firmware's SHA-256.
const uint8_t RD_CRASH_BT = 12;
struct __attribute__((packed)) CrashMsg {
  RdHeader h;
  uint16_t boots;      // start number this report belongs to
  char task[16];       // task that was running when it crashed
  uint32_t pc;         // where it was
  uint32_t cause;      // exception cause (Xtensa EXCCAUSE)
  uint8_t depth;       // backtrace entries in bt
  uint8_t corrupted;   // backtrace could not be followed to the end
  uint8_t elf[4];      // first bytes of the crashed firmware's SHA-256
  uint32_t bt[RD_CRASH_BT];
};

// Pixel map. A list of anchors, sorted by pixel: anchor (px, u) puts pixel px
// at position u (0..65534) along the effect's direction; MAP_OFF keeps that
// part of the strip dark. Pixels between two anchors get positions in between;
// pixels after an anchor that is followed by an off anchor (or nothing) keep
// its position. Effects then run along u instead of along the strip, so two
// pixels with the same u always show the same color. span = how many pixels
// long the mapped line is, so chase stripes keep about their usual size.
// Sent by the Pi in up to MAP_PARTS messages of MAP_PER_MSG anchors;
// parts = 0 removes the map.
const uint8_t MAP_PER_MSG = 48;
const uint8_t MAP_PARTS = 16;  // up to 768 anchors: 1-pixel sections on a 300+ px reindeer
const uint16_t MAP_MAX = MAP_PER_MSG * MAP_PARTS;
const uint16_t MAP_OFF = 0xFFFF;
struct __attribute__((packed)) MapAnchor { uint16_t px; uint16_t u; };
struct __attribute__((packed)) MapMsg {
  RdHeader h; uint16_t session; uint8_t part; uint8_t parts; uint16_t span; uint8_t count; MapAnchor a[MAP_PER_MSG];
};
// Bridge -> node: light pixels start..start+count-1 for hold seconds (count 0 = stop)
struct __attribute__((packed)) TestMsg { RdHeader h; uint16_t start; uint16_t count; uint8_t hold; };
// Bridge -> node: while the effect keeps running, show these pixel ranges at
// full brightness for hold seconds (count 0 = stop). Used on the map screen to
// find the section belonging to a dot.
const uint8_t HILITE_MAX = 8;
struct __attribute__((packed)) HiliteRange { uint16_t start; uint16_t count; };
struct __attribute__((packed)) HiliteMsg { RdHeader h; uint8_t hold; uint8_t count; HiliteRange r[HILITE_MAX]; };
// Node -> bridge every 10 s and after a change: the map it uses (count 0 = none)
struct __attribute__((packed)) MapStMsg { RdHeader h; uint16_t session; uint16_t count; uint16_t span; uint16_t crc; };

// Scene chain. Positions are in scene units (about one pixel each) along the
// whole chain, 0 = the start (Deer 1), total = its length. A part covers
// off..off+len-1; rev = 1 runs it the other way (the reindeer's map line or
// the reins' pixels end to start). total = 0: no chain, the node animates on
// its own as before (its reins, if any, run along their own length).
// reinsPx = pixels on the second strip (0 = no reins strip).
struct __attribute__((packed)) ScenePart { uint16_t off; uint16_t len; uint8_t rev; };
struct __attribute__((packed)) SceneCfg {
  uint16_t session; uint16_t total; ScenePart deer; uint16_t reinsPx; ScenePart reins;
};
// Bridge -> one node (MSG_SCENE), and node -> bridge every 10 s and after a
// change (MSG_SCENEST, same layout: what the node uses now).
struct __attribute__((packed)) SceneMsg { RdHeader h; SceneCfg c; };
const uint16_t REINS_MAX_PIXELS = 600;

// CRC-16/CCITT of a map, so the Pi can check a node has the map it sent
inline uint16_t rdCrc16(uint16_t crc, const uint8_t *p, size_t n) {
  while (n--) {
    crc ^= (uint16_t)(*p++) << 8;
    for (int i = 0; i < 8; i++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
  }
  return crc;
}
inline uint16_t rdMapCrc(uint16_t span, const MapAnchor *a, uint16_t count) {
  uint16_t c = rdCrc16(0xFFFF, (const uint8_t *)&span, 2);
  return rdCrc16(c, (const uint8_t *)a, (size_t)count * sizeof(MapAnchor));
}

const int RD_MAX_LEN = sizeof(OtaDataMsg);  // largest message (ESP-NOW allows 250)
static_assert(RD_MAX_LEN <= 250, "ESP-NOW messages are at most 250 bytes");
static_assert(sizeof(StatusMsg) <= RD_MAX_LEN && sizeof(OtaBeginMsg) <= RD_MAX_LEN && sizeof(MapMsg) <= RD_MAX_LEN,
              "RD_MAX_LEN too small");

inline void rdHeader(RdHeader &h, uint8_t type, const uint8_t *src, const uint8_t *dst, uint16_t id) {
  h.magic = RD_MAGIC;
  h.type = type;
  h.version = RD_VERSION;
  h.ttl = RD_TTL;
  h.hops = 0;
  h.id = id;
  memcpy(h.src, src, 6);
  memcpy(h.dst, dst, 6);
}

inline bool rdForMe(const RdHeader &h, const uint8_t *me) {
  return memcmp(h.dst, RD_ALL, 6) == 0 || memcmp(h.dst, me, 6) == 0;
}

// Remembers recently seen (src, id) pairs. Copies of one message arrive
// within a few hundred ms, so 64 entries and a 10 s window is plenty.
struct SeenCache {
  struct Entry { uint8_t src[6]; uint16_t id; uint32_t at; };
  Entry e[64] = {};
  uint8_t next = 0;

  // True if this message was already seen; otherwise remembers it.
  bool seen(const RdHeader &h, uint32_t now) {
    for (const Entry &x : e)
      if (x.at && x.id == h.id && now - x.at < 10000 && memcmp(x.src, h.src, 6) == 0) return true;
    Entry &n = e[next];
    next = (next + 1) % 64;
    memcpy(n.src, h.src, 6);
    n.id = h.id;
    n.at = now ? now : 1;
    return false;
  }
};

// Signal of every board heard directly, averaged over the last few messages.
// Fed from the receive callback; the caller guards it with a spinlock.
struct NeighborTable {
  struct Entry { uint8_t mac[6]; int16_t avg; uint32_t at; };  // avg = dBm * 16
  Entry e[16] = {};

  void heard(const uint8_t *mac, int rssi, uint32_t now) {
    if (rssi >= 0) return;  // no reading
    if (!now) now = 1;
    for (Entry &x : e)
      if (x.at && memcmp(x.mac, mac, 6) == 0) {
        x.avg += (rssi * 16 - x.avg) / 4;
        x.at = now;
        return;
      }
    Entry *o = &e[0];  // a free slot, else the one heard longest ago
    for (Entry &x : e) {
      if (!x.at) { o = &x; break; }
      if ((int32_t)(x.at - o->at) < 0) o = &x;
    }
    memcpy(o->mac, mac, 6);
    o->avg = rssi * 16;
    o->at = now;
  }

  static int8_t dbm(int16_t avg) { return (avg - 8) / 16; }

  // Boards heard in the last fresh_ms, strongest first. Returns how many.
  uint8_t fill(NeighborEntry *out, uint8_t max, uint32_t now, uint32_t fresh_ms) const {
    bool used[16] = {};
    uint8_t n = 0;
    while (n < max) {
      int best = -1;
      for (int i = 0; i < 16; i++)
        if (!used[i] && e[i].at && now - e[i].at < fresh_ms && (best < 0 || e[i].avg > e[best].avg)) best = i;
      if (best < 0) break;
      used[best] = true;
      memcpy(out[n].mac, e[best].mac, 6);
      out[n].rssi = dbm(e[best].avg);
      n++;
    }
    return n;
  }
};

#ifdef ESP_PLATFORM
#include <esp_wifi.h>
#include <esp_now.h>
#include <esp_idf_version.h>

// Call after esp_now_init() and after the broadcast peer is added.
// Returns false if the radio refused a setting (it still works at normal rates).
inline bool rdRadioSetup() {
  bool ok = true;
  if (RD_LONG_RANGE) {
    ok &= esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G |
                                                 WIFI_PROTOCOL_11N | WIFI_PROTOCOL_LR) == ESP_OK;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
    esp_now_rate_config_t rc = {};
    rc.phymode = WIFI_PHY_MODE_LR;
    rc.rate = WIFI_PHY_RATE_LORA_250K;
    ok &= esp_now_set_peer_rate_config(RD_ALL, &rc) == ESP_OK;
#else
    ok &= esp_wifi_config_espnow_rate(WIFI_IF_STA, WIFI_PHY_RATE_LORA_250K) == ESP_OK;
#endif
  }
  ok &= esp_wifi_set_max_tx_power(84) == ESP_OK;  // 84 = 21 dBm, the most the ESP32 allows
  return ok;
}
#endif
