// Firmware updates over the reindeer network, shared by reindeer_node and
// reindeer_bridge. Keep this file identical in both sketch folders.
//
// The Pi holds the new image and sends it through the bridge in pieces of
// OTA_CHUNK bytes, relayed like any other message. The receiving board asks
// for OTA_WIN pieces at a time and asks again for any that went missing, so
// lost radio messages only cost time. Pieces are written in order to the
// spare app slot while a SHA-256 is worked out; only if it matches the one in
// the (key-signed) begin message is the new firmware switched to. Anything
// else leaves the running firmware untouched.
//
// Safety net: the first boot of new firmware is a trial. If it doesn't hear
// the controller within 3 minutes (a node: the bridge beacon; the bridge: a
// line from the Pi), it switches back to the firmware it came from.
#pragma once
#include <stdint.h>
#include <string.h>
#include "protocol.h"

#if __has_include("ota_key.h")
#include "ota_key.h"  // #define RD_OTA_KEY "...": same text as ~/reindeer/ota_key.txt on the Pi
#endif
#ifndef RD_OTA_KEY
#define RD_OTA_KEY ""
#endif

enum : uint8_t {
  OTA_OK = 0, OTA_BAD_TAG = 1, OTA_TOO_BIG = 2, OTA_WRITE = 4, OTA_BAD_SHA = 5,
  OTA_TIMEOUT = 6, OTA_ROLLED_BACK = 8
};
const uint8_t OTA_WIN = 32;              // pieces asked for at a time (bits in OtaReqMsg.mask)
const uint32_t OTA_GAP_MS = 250;         // a gap this long after a piece means the burst is over
const uint32_t OTA_REASK_MS = 600;       // so ask again for what's missing, at most this often
const uint32_t OTA_GIVE_UP_MS = 30000;   // abandon an update after this long with no pieces
const uint32_t OTA_TRIAL_MS = 180000;

// Small SHA-256, HMAC and base64, so this doesn't depend on the ESP32 core's
// crypto library (its headers moved in core 4.0).
struct RdSha256 {
  uint32_t h[8], len[2];
  uint8_t buf[64];
  uint8_t n;
  static uint32_t ror(uint32_t x, int r) { return (x >> r) | (x << (32 - r)); }
  void init() {
    static const uint32_t iv[8] = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
                                   0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
    memcpy(h, iv, sizeof(h));
    len[0] = len[1] = 0;
    n = 0;
  }
  void block(const uint8_t *p) {
    static const uint32_t k[64] = {
      0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
      0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
      0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
      0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
      0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
      0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
      0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
      0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};
    uint32_t w[64];
    for (int i = 0; i < 16; i++) w[i] = (uint32_t)p[4 * i] << 24 | p[4 * i + 1] << 16 | p[4 * i + 2] << 8 | p[4 * i + 3];
    for (int i = 16; i < 64; i++) {
      uint32_t s0 = ror(w[i - 15], 7) ^ ror(w[i - 15], 18) ^ (w[i - 15] >> 3);
      uint32_t s1 = ror(w[i - 2], 17) ^ ror(w[i - 2], 19) ^ (w[i - 2] >> 10);
      w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
    for (int i = 0; i < 64; i++) {
      uint32_t t1 = hh + (ror(e, 6) ^ ror(e, 11) ^ ror(e, 25)) + ((e & f) ^ (~e & g)) + k[i] + w[i];
      uint32_t t2 = (ror(a, 2) ^ ror(a, 13) ^ ror(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
      hh = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
  }
  void update(const uint8_t *p, size_t l) {
    uint32_t old = len[0];
    len[0] += l;
    if (len[0] < old) len[1]++;
    while (l--) {
      buf[n++] = *p++;
      if (n == 64) { block(buf); n = 0; }
    }
  }
  void finish(uint8_t out[32]) {
    uint64_t bits = ((uint64_t)len[1] << 32 | len[0]) * 8;
    uint8_t pad = 0x80, zero = 0;
    uint32_t l0 = len[0], l1 = len[1];
    update(&pad, 1);
    while (n != 56) update(&zero, 1);
    uint8_t lb[8];
    for (int i = 0; i < 8; i++) lb[i] = bits >> (56 - 8 * i);
    update(lb, 8);
    len[0] = l0; len[1] = l1;
    for (int i = 0; i < 32; i++) out[i] = h[i / 4] >> (24 - 8 * (i % 4));
  }
};

inline void rdHmacSha256(const uint8_t *key, size_t klen, const uint8_t *msg, size_t mlen, uint8_t out[32]) {
  uint8_t k[64] = {0}, pad[64], inner[32];
  RdSha256 s;
  if (klen > 64) { s.init(); s.update(key, klen); s.finish(k); }
  else memcpy(k, key, klen);
  for (int i = 0; i < 64; i++) pad[i] = k[i] ^ 0x36;
  s.init(); s.update(pad, 64); s.update(msg, mlen); s.finish(inner);
  for (int i = 0; i < 64; i++) pad[i] = k[i] ^ 0x5c;
  s.init(); s.update(pad, 64); s.update(inner, 32); s.finish(out);
}

// Decodes standard base64 into out; returns bytes written, or -1 if invalid or too long
inline int rdBase64Decode(const char *in, size_t inlen, uint8_t *out, size_t outmax) {
  uint32_t acc = 0;
  int bits = 0;
  size_t o = 0;
  for (size_t i = 0; i < inlen; i++) {
    char c = in[i];
    int v;
    if (c >= 'A' && c <= 'Z') v = c - 'A';
    else if (c >= 'a' && c <= 'z') v = c - 'a' + 26;
    else if (c >= '0' && c <= '9') v = c - '0' + 52;
    else if (c == '+') v = 62;
    else if (c == '/') v = 63;
    else if (c == '=') break;
    else return -1;
    acc = acc << 6 | v;
    bits += 6;
    if (bits >= 8) {
      bits -= 8;
      if (o >= outmax) return -1;
      out[o++] = acc >> bits;
    }
  }
  return (int)o;
}

// The receiving side. Sink does the writing: begin(size), write(data, n),
// end(sha) -> OTA_* and abort(). Requests go out through sendReq.
struct OtaRx {
  typedef void (*SendReq)(uint16_t session, uint16_t base, uint32_t mask, uint8_t state, uint8_t err);
  SendReq sendReq = nullptr;
  bool active = false;
  uint16_t session = 0, nchunks = 0, base = 0;
  uint32_t have = 0;
  uint32_t size = 0, lastData = 0, lastReq = 0;
  uint8_t sha[32];
  uint8_t win[OTA_WIN][OTA_CHUNK];
  uint8_t result = 0xFF;  // OTA_* once an update has ended, 0xFF while none has
  bool justEnded = false; // set when an update ends; the caller clears it

  uint16_t pieceLen(uint16_t idx) const { return idx + 1 == nchunks ? size - (uint32_t)idx * OTA_CHUNK : OTA_CHUNK; }
  uint32_t want() const {
    uint32_t left = nchunks - base;
    return left >= OTA_WIN ? 0xFFFFFFFFu : ((1u << left) - 1);
  }
  void ask(uint32_t now) {
    lastReq = now;
    if (sendReq) sendReq(session, base, want() & ~have, OTA_ST_NEED, 0);
  }

  template <class Sink> void fail(Sink &sink, uint8_t err) {
    sink.abort();
    active = false;
    result = err;
    justEnded = true;
    if (sendReq) sendReq(session, base, 0, OTA_ST_FAIL, err);
  }

  // A begin message whose tag has been checked
  template <class Sink> void begin(Sink &sink, uint16_t sess, uint32_t sz, const uint8_t *hash, uint32_t now) {
    if (active && sess == session) { ask(now); return; }  // a repeat: say where we are
    if (!active && sess == session && result != 0xFF) {    // already ended: say how
      if (sendReq) sendReq(session, base, 0, result == OTA_OK ? OTA_ST_DONE : OTA_ST_FAIL, result);
      return;
    }
    if (active) sink.abort();
    session = sess;
    size = sz;
    base = have = 0;
    memcpy(sha, hash, 32);
    nchunks = (sz + OTA_CHUNK - 1) / OTA_CHUNK;
    if (!sz || sz > 65535UL * OTA_CHUNK || !sink.begin(sz)) { active = true; fail(sink, OTA_TOO_BIG); return; }
    active = true;
    result = 0xFF;
    lastData = now;
    ask(now);
  }

  template <class Sink> void chunk(Sink &sink, uint16_t sess, uint16_t idx, uint8_t len, const uint8_t *data, uint32_t now) {
    if (!active || sess != session || idx < base || idx >= base + OTA_WIN || idx >= nchunks) return;
    if (len != pieceLen(idx)) return;
    uint32_t bit = 1u << (idx - base);
    lastData = now;
    if (have & bit) return;
    memcpy(win[idx - base], data, len);
    have |= bit;
    if ((have & want()) != want()) return;
    // Window complete: write it out in order
    for (uint16_t i = 0; i < OTA_WIN && base + i < nchunks; i++)
      if (!sink.write(win[i], pieceLen(base + i))) { fail(sink, OTA_WRITE); return; }
    base += OTA_WIN;
    have = 0;
    if (base < nchunks) { ask(now); return; }
    uint8_t err = sink.end(sha);
    active = false;
    result = err;
    justEnded = true;
    base = nchunks;
    // Said three times: it's the last thing this board sends before restarting
    for (int i = 0; i < 3 && sendReq; i++) sendReq(session, base, 0, err == OTA_OK ? OTA_ST_DONE : OTA_ST_FAIL, err);
  }

  template <class Sink> void poll(Sink &sink, uint32_t now) {
    if (!active) return;
    if (now - lastData > OTA_GIVE_UP_MS) { fail(sink, OTA_TIMEOUT); return; }
    if (now - lastReq > OTA_REASK_MS && now - lastData > OTA_GAP_MS) ask(now);
  }
};

#ifdef ESP_PLATFORM
#include <Update.h>
#include <Preferences.h>
#include <esp_ota_ops.h>

// Writes the image to the spare app slot through the Arduino Update library
struct UpdateSink {
  RdSha256 sha;
  bool begin(uint32_t size) {
    sha.init();
    return Update.begin(size);
  }
  bool write(const uint8_t *d, size_t n) {
    sha.update(d, n);
    return Update.write((uint8_t *)d, n) == n;
  }
  uint8_t end(const uint8_t *want) {
    uint8_t dig[32];
    sha.finish(dig);
    if (memcmp(dig, want, 32) != 0) { Update.abort(); return OTA_BAD_SHA; }
    return Update.end() ? OTA_OK : OTA_WRITE;
  }
  void abort() { Update.abort(); }
};

// Expected tag of a begin message (see protocol.h)
inline void rdOtaTag(const OtaBeginMsg &m, uint8_t out[8]) {
  uint8_t d[44], full[32];
  memcpy(d, m.h.dst, 6);
  memcpy(d + 6, &m.session, 2);
  memcpy(d + 8, &m.size, 4);
  memcpy(d + 12, m.sha, 32);
  rdHmacSha256((const uint8_t *)RD_OTA_KEY, strlen(RD_OTA_KEY), d, sizeof(d), full);
  memcpy(out, full, 8);
}

// Update results and the trial flag, kept in flash across restarts
struct OtaState { uint8_t err = 0, count = 0; bool trial = false; };

inline void rdOtaBoot(OtaState &s) {
  Preferences p;
  p.begin("ota", true);
  s.err = p.getUChar("err", 0);
  s.count = p.getUChar("count", 0);
  s.trial = p.getBool("trial", false);
  p.end();
}

inline void rdOtaSave(OtaState &s, uint8_t err, bool trial) {
  s.err = err;
  s.count++;
  s.trial = trial;
  Preferences p;
  p.begin("ota", false);
  p.putUChar("err", s.err);
  p.putUChar("count", s.count);
  p.putBool("trial", s.trial);
  p.end();
}

// The controller has been heard: keep this firmware
inline void rdOtaGood(OtaState &s) {
  if (!s.trial) return;
  s.trial = false;
  Preferences p;
  p.begin("ota", false);
  p.putBool("trial", false);
  p.end();
}

// Call from loop(): go back to the previous firmware if the trial ran out
inline void rdOtaCheckTrial(OtaState &s) {
  if (!s.trial || millis() < OTA_TRIAL_MS) return;
  const esp_partition_t *old = esp_ota_get_next_update_partition(NULL);
  s.count--;  // rdOtaSave counts it again; a rollback isn't a new attempt
  rdOtaSave(s, OTA_ROLLED_BACK, false);
  if (old && esp_ota_set_boot_partition(old) == ESP_OK) {
    Serial.println("New firmware never heard the controller: going back to the previous one");
    delay(100);
    ESP.restart();
  }
}

// After a finished update: record it, give the DONE message time to get out, restart
inline void rdOtaFinish(OtaState &s, uint8_t err) {
  rdOtaSave(s, err, err == OTA_OK);
}
#endif
