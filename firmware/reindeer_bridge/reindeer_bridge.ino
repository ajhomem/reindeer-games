// Reindeer bridge: the ESP32 plugged into the Raspberry Pi over USB.
//
// It turns USB serial lines from the Pi into ESP-NOW messages for the
// reindeer nodes, and reports every node it hears back to the Pi as one
// JSON object per line. It also broadcasts a beacon twice a second so the
// nodes know the controller is there and keep their animations in step.
// Everything goes out as a broadcast with a hop budget; the reindeer relay it
// to each other, so one that can't hear the bridge is reached through the
// others, and its status comes back the same way (see protocol.h).
//
// Pi -> bridge (115200 baud, one command per line, fields optional):
//   SET <mac|*> on=1 r=255 g=0 b=0 w=0 bri=160 fx=2 spd=128
//   CFG <mac|*> px=200 ord=1 name=Dasher        (name takes the rest of the line)
//   ID  <mac|*>                                  (blink that reindeer white for 3 s)
//   PING                                         (bridge answers with its info)
//   OTB <mac|SELF> s=<session> size=<bytes> ttl=<hops> sha=<64 hex> tag=<16 hex>
//   OTD <mac|SELF> s=<session> i=<piece> ttl=<hops> d=<base64>
//        firmware update (see rd_ota.h): begin, then the pieces the board asks
//        for. SELF updates the bridge itself, and needs no tag.
//   MAP <mac> s=<session> p=<part> of=<parts> span=<px> d=<base64 anchors>
//        one part of a pixel map (see MapMsg in protocol.h); of=0 removes it
//   TST <mac|*> start=<pixel> n=<count> hold=<seconds>
//        light only that section, for mapping on the touch screen (n=0 stops)
//   HIL <mac> hold=<seconds> r=<start>-<count>,<start>-<count>...
//        show up to 8 pixel ranges at full brightness over the effect (no r= stops)
//   SCN <mac> s=<session> total=<len> d=<off>,<len>,<rev> rpx=<reins pixels> r=<off>,<len>,<rev>
//        the node's share of the scene chain and its reins strip (see SceneMsg
//        in protocol.h); total=0 = no chain
// "*" means every reindeer at once.
//
// Bridge -> Pi:
//   {"t":"bridge","mac":"..","fw":1,"ch":1}             at boot and on PING
//   {"t":"hb","up":123,"ms":123456}                      every 2 s (ms = the clock
//        the reindeer animate from, so the Pi can show effects in step)
//   {"t":"st","mac":"..","rssi":-48,"nrssi":-50,"hops":1,"via":"..","bhops":1,...}
//        every node status. hops = relays the status came through (0 = heard
//        directly), via = MAC of the last relay, rssi = signal of that last
//        hop, bhops = relays the beacon took to reach the node
//   {"t":"nb","mac":"..","hops":1,"n":[{"mac":"..","rssi":-61},..]}
//        boards a node hears directly and their signal, every 3 s. The bridge
//        sends its own list the same way with "bridge":1.
//   {"t":"info","mac":"..","build":"Dec  3 2026 07:45:12","oerr":0,"ocount":2}
//        firmware build and last update result of a node, every 10 s ("bridge":1
//        for the bridge's own, sent on PING and every 10 s)
//   {"t":"oreq","mac":"..","s":123,"base":64,"mask":4294967295,"st":1,"err":0}
//        a board updating its firmware asks for pieces (st 1), or is done (2)
//        or gave up (3, err = OTA_* code)
//   {"t":"map","mac":"..","s":123,"n":14,"span":35,"crc":4660}
//        the pixel map a node uses (n = anchors, 0 = none), every 10 s
//   {"t":"scn","mac":"..","s":123,"total":420,"d":[0,140,0],"rpx":70,"r":[140,70,0]}
//        the scene share and reins a node uses, every 10 s and after a change
//   {"t":"diag","mac":"..","rst":15,"crumb":0,"boots":12,"heap":180,"minheap":170,
//        "loopms":24,"sendfail":0,"lost":1,"nobeacon":0}
//        a node's health, every 30 s: reset reason of its last start
//        (esp_reset_reason_t), loop step it was stuck in (DIAG_*), starts,
//        free heap KB, longest loop pass, refused sends, bridge beacon losses
//   ("bridge" also carries "rst", the bridge's own reset reason)
//   {"t":"crash","mac":"..","boots":3,"task":"wifi","pc":1074000000,"cause":0,"corrupt":0,
//        "elf":"1a2b3c4d","bt":[...]}
//        crash snapshot a node saved to flash at its last crash or watchdog reset
//   {"t":"err","msg":".."}                               bad command

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "protocol.h"
#include "rd_ota.h"

// Build stamp, also found by the Pi inside an uploaded .bin
__attribute__((used)) const char RD_FW_TAG[] = "RDFW:bridge:" __DATE__ " " __TIME__;
const char *const FW_BUILD = RD_FW_TAG + 12;

const uint32_t BEACON_MS = 500;
const uint32_t HB_MS = 2000;
const int LED_PIN = 2;
const uint32_t NEIGHBOR_MS = 3000;
const uint32_t NEIGHBOR_FRESH_MS = 10000;
const uint32_t INFO_MS = 10000;

uint8_t myMac[6];
uint32_t seq = 0;
uint16_t msgId;          // id of the last message the bridge created
SeenCache seenCache;     // only touched by the receive callback

// Node statuses and neighbour reports are queued by the WiFi task and
// printed from loop()
struct Rx { uint8_t data[RD_MAX_LEN]; uint8_t len; uint8_t via[6]; int8_t rssi; };
QueueHandle_t rxQueue;
volatile uint32_t lastRxAt = 0;
NeighborTable neighbors;  // boards the bridge hears directly, guarded by mux
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// Updating the bridge's own firmware (pieces come over USB from the Pi)
OtaRx otaRx;
UpdateSink otaSink;
OtaState otaState;

String macStr(const uint8_t *m) {
  char b[18];
  snprintf(b, sizeof(b), "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
  return String(b);
}

bool parseMac(const String &s, uint8_t *out) {
  if (s == "*") { memcpy(out, RD_ALL, 6); return true; }
  unsigned v[6];
  if (sscanf(s.c_str(), "%x:%x:%x:%x:%x:%x", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 6) return false;
  for (int i = 0; i < 6; i++) out[i] = v[i];
  return true;
}

void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len < (int)sizeof(RdHeader) || len > RD_MAX_LEN) return;
  const RdHeader *h = (const RdHeader *)data;
  if (h->magic != RD_MAGIC || h->version != RD_VERSION) return;
  int8_t rssi = info->rx_ctrl ? info->rx_ctrl->rssi : 0;

  // Every copy counts as a signal reading of whoever transmitted it
  portENTER_CRITICAL(&mux);
  neighbors.heard(info->src_addr, rssi, millis());
  portEXIT_CRITICAL(&mux);

  if (memcmp(h->src, myMac, 6) == 0) return;  // our own beacon or command relayed back
  bool wanted = (h->type == MSG_STATUS && len == sizeof(StatusMsg)) ||
                (h->type == MSG_NEIGHBORS && len == sizeof(NeighborMsg)) ||
                (h->type == MSG_OTA_REQ && len == sizeof(OtaReqMsg)) ||
                (h->type == MSG_INFO && len == sizeof(InfoMsg)) ||
                (h->type == MSG_MAPST && len == sizeof(MapStMsg)) ||
                (h->type == MSG_SCENEST && len == sizeof(SceneMsg)) ||
                (h->type == MSG_DIAG && len == sizeof(DiagMsg)) ||
                (h->type == MSG_CRASH && len == sizeof(CrashMsg));
  if (!wanted) return;
  if (seenCache.seen(*h, millis())) return;  // a relayed copy of one we already have
  Rx r;
  memcpy(r.data, data, len);
  r.len = len;
  memcpy(r.via, info->src_addr, 6);
  r.rssi = rssi;
  xQueueSend(rxQueue, &r, 0);
  lastRxAt = millis();
}

// Every message is a broadcast so any reindeer in range can relay it. Commands
// go out twice with the same id: broadcasts have no acks, and the receivers
// drop the second copy if the first arrived.
void send(RdHeader &h, uint8_t type, const uint8_t *dst, size_t len, int copies, uint8_t ttl = RD_TTL) {
  rdHeader(h, type, myMac, dst, ++msgId);
  h.ttl = ttl < 1 ? 1 : (ttl > RD_TTL ? RD_TTL : ttl);
  for (int i = 0; i < copies; i++) {
    if (i) delay(8);
    esp_now_send(RD_ALL, (const uint8_t *)&h, len);
  }
}

void printOtaReq(const uint8_t *mac, uint16_t session, uint16_t base, uint32_t mask, uint8_t state, uint8_t err) {
  Serial.printf("{\"t\":\"oreq\",\"mac\":\"%s\",\"s\":%u,\"base\":%u,\"mask\":%lu,\"st\":%u,\"err\":%u}\n",
                macStr(mac).c_str(), session, base, (unsigned long)mask, state, err);
}

// The bridge's own update asks the Pi for pieces the same way a node does
void selfOtaReq(uint16_t session, uint16_t base, uint32_t mask, uint8_t state, uint8_t err) {
  printOtaReq(myMac, session, base, mask, state, err);
}

void printInfo(const uint8_t *mac, const char *build, uint8_t oerr, uint8_t ocount, bool self) {
  char b[21] = {0};
  memcpy(b, build, 20);
  for (int i = 0; b[i]; i++) if (b[i] == '"' || b[i] == '\\' || b[i] < 32) b[i] = '_';
  Serial.printf("{\"t\":\"info\",\"mac\":\"%s\",%s\"build\":\"%s\",\"oerr\":%u,\"ocount\":%u}\n",
                macStr(mac).c_str(), self ? "\"bridge\":1," : "", b, oerr, ocount);
}

void printOwnInfo() { printInfo(myMac, FW_BUILD, otaState.err, otaState.count, true); }

void printBridge() {
  Serial.printf("{\"t\":\"bridge\",\"mac\":\"%s\",\"fw\":%d,\"ch\":%d,\"lr\":%d,\"rst\":%d}\n",
                macStr(myMac).c_str(), RD_VERSION, RD_CHANNEL, RD_LONG_RANGE ? 1 : 0, (int)esp_reset_reason());
}

void printStatus(const Rx &r) {
  const StatusMsg &m = *(const StatusMsg *)r.data;
  char name[17] = {0};
  memcpy(name, m.name, 16);
  for (int i = 0; name[i]; i++) if (name[i] == '"' || name[i] == '\\' || name[i] < 32) name[i] = '_';
  const LightState &s = m.st;
  Serial.printf("{\"t\":\"st\",\"mac\":\"%s\",\"name\":\"%s\",\"rssi\":%d,\"nrssi\":%d,"
                "\"on\":%d,\"r\":%d,\"g\":%d,\"b\":%d,\"w\":%d,\"bri\":%d,\"fx\":%d,\"spd\":%d,"
                "\"px\":%d,\"ord\":%d,\"up\":%lu,\"seq\":%lu,\"hops\":%d,\"via\":\"%s\",\"bhops\":%d}\n",
                macStr(m.h.src).c_str(), name, r.rssi, m.rssi, s.on, s.r, s.g, s.b, s.w, s.bri,
                s.fx, s.spd, m.px, m.ord, (unsigned long)m.uptime, (unsigned long)m.lastSeq,
                m.h.hops, m.h.hops ? macStr(r.via).c_str() : "", m.bhops);
}

// One neighbour list as a JSON line: a node's (relayed to us) or the bridge's own
void printNeighbors(const uint8_t *mac, const NeighborEntry *n, uint8_t count, int hops, bool self) {
  Serial.printf("{\"t\":\"nb\",\"mac\":\"%s\",\"hops\":%d,%s\"n\":[", macStr(mac).c_str(), hops,
                self ? "\"bridge\":1," : "");
  for (uint8_t i = 0; i < count && i < RD_MAX_NB; i++)
    Serial.printf("%s{\"mac\":\"%s\",\"rssi\":%d}", i ? "," : "", macStr(n[i].mac).c_str(), n[i].rssi);
  Serial.print("]}\n");
}

void printOwnNeighbors() {
  NeighborEntry n[RD_MAX_NB];
  portENTER_CRITICAL(&mux);
  uint8_t count = neighbors.fill(n, RD_MAX_NB, millis(), NEIGHBOR_FRESH_MS);
  portEXIT_CRITICAL(&mux);
  printNeighbors(myMac, n, count, 0, true);
}

uint8_t clamp255(long v) { return v < 0 ? 0 : (v > 255 ? 255 : v); }

void err(const char *msg) { Serial.printf("{\"t\":\"err\",\"msg\":\"%s\"}\n", msg); }

// Value of key=val in a space-separated argument string, or -1
long field(const String &args, const char *key) {
  String k = String(" ") + key + "=";
  int i = (" " + args).indexOf(k);
  if (i < 0) return -1;
  return (" " + args).substring(i + k.length()).toInt();
}

// Text after key= up to the next space, or ""
String sfield(const String &args, const char *key) {
  String k = String(" ") + key + "=";
  String a = " " + args;
  int i = a.indexOf(k);
  if (i < 0) return "";
  int st = i + k.length();
  int e = a.indexOf(' ', st);
  return e < 0 ? a.substring(st) : a.substring(st, e);
}

bool parseHex(const String &s, uint8_t *out, int n) {
  if ((int)s.length() != n * 2) return false;
  for (int i = 0; i < n; i++) {
    char b[3] = {s[2 * i], s[2 * i + 1], 0};
    char *end;
    out[i] = strtoul(b, &end, 16);
    if (*end) return false;
  }
  return true;
}

void handleOta(const String &cmd, const String &target, const String &args) {
  bool self = target == "SELF";
  uint8_t mac[6];
  if (!self && (!parseMac(target, mac) || target == "*")) { err("bad mac"); return; }
  long session = field(args, "s");
  long ttl = field(args, "ttl");
  if (session < 0) { err("OTA needs s="); return; }
  if (cmd == "OTB") {
    OtaBeginMsg m = {};
    long size = field(args, "size");
    if (size <= 0 || !parseHex(sfield(args, "sha"), m.sha, 32)) { err("OTB needs size and sha"); return; }
    m.session = session;
    m.size = size;
    if (self) { otaRx.begin(otaSink, m.session, m.size, m.sha, millis()); return; }
    if (!parseHex(sfield(args, "tag"), m.tag, 8)) { err("OTB needs tag"); return; }
    send(m.h, MSG_OTA_BEGIN, mac, sizeof(m), 2, ttl < 0 ? RD_TTL : ttl);
  } else {
    OtaDataMsg m = {};
    long idx = field(args, "i");
    String d = sfield(args, "d");
    int n = rdBase64Decode(d.c_str(), d.length(), m.data, sizeof(m.data));
    if (idx < 0 || n <= 0) {
      err("bad OTD");
      return;
    }
    m.session = session;
    m.idx = idx;
    m.len = n;
    if (self) { otaRx.chunk(otaSink, m.session, m.idx, m.len, m.data, millis()); return; }
    send(m.h, MSG_OTA_DATA, mac, offsetof(OtaDataMsg, data) + n, 1, ttl < 0 ? RD_TTL : ttl);
  }
}

// "off,len,rev" -> ScenePart (empty = all zero)
bool parsePart(const String &v, ScenePart &p) {
  p = {};
  if (!v.length()) return true;
  int a = v.indexOf(','), b = a < 0 ? -1 : v.indexOf(',', a + 1);
  if (a < 0 || b < 0) return false;
  long off = v.substring(0, a).toInt(), len = v.substring(a + 1, b).toInt(), rev = v.substring(b + 1).toInt();
  if (off < 0 || off > 65535 || len < 0 || len > 65535) return false;
  p.off = off;
  p.len = len;
  p.rev = rev ? 1 : 0;
  return true;
}

void handleLine(String line) {
  line.trim();
  if (!line.length()) return;
  rdOtaGood(otaState);  // the Pi is talking to us: new firmware works
  int sp = line.indexOf(' ');
  String cmd = sp < 0 ? line : line.substring(0, sp);
  String rest = sp < 0 ? "" : line.substring(sp + 1);
  cmd.toUpperCase();

  if (cmd == "PING") { printBridge(); printOwnInfo(); return; }

  sp = rest.indexOf(' ');
  String target = sp < 0 ? rest : rest.substring(0, sp);
  String args = sp < 0 ? "" : rest.substring(sp + 1);
  if (cmd == "OTB" || cmd == "OTD") { handleOta(cmd, target, args); return; }

  uint8_t mac[6];
  if (!parseMac(target, mac)) { err("bad mac"); return; }

  if (cmd == "SET") {
    SetMsg m = {};
    m.seq = ++seq;
    long v;
    if ((v = field(args, "on")) >= 0) { m.mask |= F_ON; m.st.on = (v & SET_SWEEP) ? (uint8_t)constrain(v, 0, 255) : (v ? 1 : 0); }  // >= 128 = sweep on
    long r = field(args, "r"), g = field(args, "g"), b = field(args, "b"), w = field(args, "w");
    if (r >= 0 || g >= 0 || b >= 0 || w >= 0) {
      m.mask |= F_COLOR;
      m.st.r = clamp255(r); m.st.g = clamp255(g); m.st.b = clamp255(b); m.st.w = clamp255(w);
    }
    if ((v = field(args, "bri")) >= 0) { m.mask |= F_BRI; m.st.bri = constrain(v, 0, 255); }
    if ((v = field(args, "fx")) >= 0) { m.mask |= F_FX; m.st.fx = constrain(v, 0, FX_COUNT - 1); }
    if ((v = field(args, "spd")) >= 0) { m.mask |= F_SPD; m.st.spd = constrain(v, 1, 255); }
    if (!m.mask) { err("SET needs a field"); return; }
    send(m.h, MSG_SET, mac, sizeof(m), 2);
  } else if (cmd == "CFG") {
    ConfigMsg m = {};
    m.seq = ++seq;
    long v;
    int ni = args.indexOf("name=");
    String pre = ni < 0 ? args : args.substring(0, ni);
    if ((v = field(pre, "px")) > 0) { m.mask |= C_PX; m.px = v; }
    if ((v = field(pre, "ord")) >= 0) { m.mask |= C_ORD; m.ord = v; }
    if (ni >= 0) {
      m.mask |= C_NAME;
      String n = args.substring(ni + 5);
      n.trim();
      strncpy(m.name, n.c_str(), sizeof(m.name));
    }
    if (!m.mask) { err("CFG needs a field"); return; }
    send(m.h, MSG_CONFIG, mac, sizeof(m), 2);
  } else if (cmd == "MAP") {
    if (target == "*") { err("MAP needs one mac"); return; }
    MapMsg m = {};
    long s = field(args, "s"), p = field(args, "p"), of = field(args, "of"), span = field(args, "span");
    if (s < 0 || p < 0 || of < 0 || of > MAP_PARTS || (of && p >= of)) { err("bad MAP"); return; }
    String d = sfield(args, "d");
    int n = d.length() ? rdBase64Decode(d.c_str(), d.length(), (uint8_t *)m.a, sizeof(m.a)) : 0;
    if (n < 0 || n % sizeof(MapAnchor) || (of && n == 0)) { err("bad MAP data"); return; }
    m.session = s;
    m.part = p;
    m.parts = of;
    m.span = span < 1 ? 1 : (span > 65535 ? 65535 : span);
    m.count = n / sizeof(MapAnchor);
    send(m.h, MSG_MAP, mac, offsetof(MapMsg, a) + n, 2);
  } else if (cmd == "SCN") {
    if (target == "*") { err("SCN needs one mac"); return; }
    SceneMsg m = {};
    long s = field(args, "s"), total = field(args, "total"), rpx = field(args, "rpx");
    if (s < 0 || total < 0 || total > 65535 || rpx > REINS_MAX_PIXELS) { err("bad SCN"); return; }
    m.c.session = s;
    m.c.total = total;
    m.c.reinsPx = rpx < 0 ? 0 : rpx;
    if (!parsePart(sfield(args, "d"), m.c.deer) || !parsePart(sfield(args, "r"), m.c.reins)) { err("bad SCN part"); return; }
    send(m.h, MSG_SCENE, mac, sizeof(m), 2);
  } else if (cmd == "TST") {
    TestMsg m = {};
    long st = field(args, "start"), n = field(args, "n"), hold = field(args, "hold");
    m.start = st < 0 ? 0 : st;
    m.count = n < 0 ? 0 : n;
    m.hold = hold < 1 ? 30 : (hold > 255 ? 255 : hold);
    send(m.h, MSG_TEST, mac, sizeof(m), 2);
  } else if (cmd == "HIL") {
    HiliteMsg m = {};
    long hold = field(args, "hold");
    m.hold = hold < 1 ? 10 : (hold > 255 ? 255 : hold);
    String r = sfield(args, "r");  // "0-10,30-10": start-count pairs
    while (r.length() && m.count < HILITE_MAX) {
      int c = r.indexOf(',');
      String one = c < 0 ? r : r.substring(0, c);
      int d = one.indexOf('-');
      if (d > 0) {
        m.r[m.count].start = one.substring(0, d).toInt();
        m.r[m.count].count = one.substring(d + 1).toInt();
        m.count++;
      }
      if (c < 0) break;
      r = r.substring(c + 1);
    }
    send(m.h, MSG_HILITE, mac, sizeof(m), 2);
  } else if (cmd == "ID") {
    IdentifyMsg m = {};
    m.seq = ++seq;
    send(m.h, MSG_IDENTIFY, mac, sizeof(m), 2);
  } else {
    err("unknown command");
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setRxBufferSize(1024);
  pinMode(LED_PIN, OUTPUT);
  rxQueue = xQueueCreate(32, sizeof(Rx));
  otaRx.sendReq = selfOtaReq;
  rdOtaBoot(otaState);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(RD_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_get_mac(WIFI_IF_STA, myMac);
  msgId = esp_random();  // so a reboot doesn't reuse ids the nodes still remember

  if (esp_now_init() != ESP_OK) {
    err("ESP-NOW init failed, restarting");
    delay(1000);
    ESP.restart();
  }
  esp_now_register_recv_cb(onRecv);
  esp_now_peer_info_t p = {};
  memcpy(p.peer_addr, RD_ALL, 6);
  p.channel = RD_CHANNEL;
  p.encrypt = false;
  esp_now_add_peer(&p);
  if (!rdRadioSetup()) err("Long Range or TX power setting refused");

  delay(200);
  printBridge();
  printOwnInfo();
}

void loop() {
  static uint32_t lastBeacon = 0, lastHb = 0, lastNb = 0, lastInfo = 0;
  static String line;

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { handleLine(line); line = ""; }
    else if (c >= 32 && c < 127 && line.length() < 400) line += c;  // drop noise from USB resets
  }

  Rx r;
  while (xQueueReceive(rxQueue, &r, 0) == pdTRUE) {
    const RdHeader &h = *(const RdHeader *)r.data;
    if (h.type == MSG_STATUS) printStatus(r);
    else if (h.type == MSG_NEIGHBORS) {
      const NeighborMsg &m = *(const NeighborMsg *)r.data;
      printNeighbors(m.h.src, m.n, m.count, m.h.hops, false);
    } else if (h.type == MSG_OTA_REQ) {
      const OtaReqMsg &m = *(const OtaReqMsg *)r.data;
      printOtaReq(m.h.src, m.session, m.base, m.mask, m.state, m.err);
    } else if (h.type == MSG_INFO) {
      const InfoMsg &m = *(const InfoMsg *)r.data;
      printInfo(m.h.src, m.build, m.otaErr, m.otaCount, false);
    } else if (h.type == MSG_MAPST) {
      const MapStMsg &m = *(const MapStMsg *)r.data;
      Serial.printf("{\"t\":\"map\",\"mac\":\"%s\",\"s\":%u,\"n\":%u,\"span\":%u,\"crc\":%u}\n",
                    macStr(m.h.src).c_str(), m.session, m.count, m.span, m.crc);
    } else if (h.type == MSG_SCENEST) {
      const SceneCfg &c = ((const SceneMsg *)r.data)->c;
      Serial.printf("{\"t\":\"scn\",\"mac\":\"%s\",\"s\":%u,\"total\":%u,\"d\":[%u,%u,%u],\"rpx\":%u,\"r\":[%u,%u,%u]}\n",
                    macStr(h.src).c_str(), c.session, c.total, c.deer.off, c.deer.len, c.deer.rev, c.reinsPx,
                    c.reins.off, c.reins.len, c.reins.rev);
    } else if (h.type == MSG_DIAG) {
      const DiagMsg &m = *(const DiagMsg *)r.data;
      Serial.printf("{\"t\":\"diag\",\"mac\":\"%s\",\"rst\":%u,\"crumb\":%u,\"boots\":%u,\"heap\":%u,\"minheap\":%u,"
                    "\"loopms\":%u,\"sendfail\":%u,\"lost\":%u,\"nobeacon\":%u}\n",
                    macStr(h.src).c_str(), m.reset, m.crumb, m.boots, m.heapKb, m.minHeapKb, m.maxLoopMs,
                    m.sendFails, m.linkLost, m.noBeaconS);
    } else if (h.type == MSG_CRASH) {
      const CrashMsg &m = *(const CrashMsg *)r.data;
      char task[17] = {0};
      memcpy(task, m.task, 16);
      for (char *p = task; *p; p++) if (*p == '"' || *p == '\\' || *p < 32) *p = '?';
      Serial.printf("{\"t\":\"crash\",\"mac\":\"%s\",\"boots\":%u,\"task\":\"%s\",\"pc\":%lu,\"cause\":%lu,"
                    "\"corrupt\":%u,\"elf\":\"%02x%02x%02x%02x\",\"bt\":[",
                    macStr(h.src).c_str(), m.boots, task, (unsigned long)m.pc, (unsigned long)m.cause, m.corrupted,
                    m.elf[0], m.elf[1], m.elf[2], m.elf[3]);
      for (uint8_t i = 0; i < m.depth && i < RD_CRASH_BT; i++) Serial.printf(i ? ",%lu" : "%lu", (unsigned long)m.bt[i]);
      Serial.println("]}");
    }
  }

  if (millis() - lastBeacon >= BEACON_MS) {
    lastBeacon = millis();
    BeaconMsg b = {};
    b.ms = millis();
    send(b.h, MSG_BEACON, RD_ALL, sizeof(b), 1);
  }
  if (millis() - lastHb >= HB_MS) {
    lastHb = millis();
    Serial.printf("{\"t\":\"hb\",\"up\":%lu,\"ms\":%lu}\n", (unsigned long)(millis() / 1000), (unsigned long)millis());
  }
  if (millis() - lastNb >= NEIGHBOR_MS) {
    lastNb = millis();
    printOwnNeighbors();
  }
  if (millis() - lastInfo >= INFO_MS) {
    lastInfo = millis();
    printOwnInfo();
  }

  // Own firmware update
  otaRx.poll(otaSink, millis());
  if (otaRx.justEnded) {
    otaRx.justEnded = false;
    rdOtaFinish(otaState, otaRx.result);
    if (otaRx.result == OTA_OK) {
      Serial.flush();
      delay(100);
      ESP.restart();
    }
    printOwnInfo();
  }
  rdOtaCheckTrial(otaState);
  // Onboard LED flickers when node traffic arrives
  digitalWrite(LED_PIN, millis() - lastRxAt < 60);
  delay(2);
}
