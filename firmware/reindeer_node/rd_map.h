// Pixel map for a reindeer node (see MapMsg in protocol.h).
//
// The Pi sends the map in parts. PixelMapRx collects them; once every part of
// one session is in, the map is checked and becomes current. build() turns
// the anchors into one position per pixel, which the effects use instead of
// the pixel number. No Arduino code in here, so it can be tested on a PC.
#pragma once
#include "protocol.h"

struct PixelMap {
  uint16_t count = 0;    // anchors; 0 = no map, effects run along the strip
  uint16_t span = 0;     // length of the mapped line in pixels
  uint16_t session = 0;  // which upload this came from (for the Pi)
  MapAnchor a[MAP_MAX];

  uint16_t crc() const { return rdMapCrc(span, a, count); }

  // Sorted by pixel, at most MAP_MAX anchors
  bool valid() const {
    if (count > MAP_MAX) return false;
    for (uint16_t i = 1; i < count; i++)
      if (a[i].px <= a[i - 1].px) return false;
    return true;
  }

  // Position of every pixel: u[i] = 0..65534, or MAP_OFF to keep it dark
  void build(uint16_t *u, uint16_t n) const {
    uint16_t k = 0;  // last anchor at or before pixel i
    for (uint16_t i = 0; i < n; i++) {
      while (k + 1 < count && a[k + 1].px <= i) k++;
      const MapAnchor &A = a[k];
      if (A.u == MAP_OFF) { u[i] = MAP_OFF; continue; }
      if (A.px < i && k + 1 < count && a[k + 1].u != MAP_OFF) {
        const MapAnchor &B = a[k + 1];
        int32_t d = (int32_t)B.u - (int32_t)A.u;
        u[i] = (uint16_t)((int32_t)A.u + d * (int32_t)(i - A.px) / (int32_t)(B.px - A.px));
      } else {
        u[i] = A.u;  // before the first anchor, or after the last on one
      }
      if (u[i] == MAP_OFF) u[i] = MAP_OFF - 1;
    }
  }
};

// Collects the parts of one map upload
struct PixelMapRx {
  uint16_t session = 0;
  uint8_t parts = 0;
  uint32_t have = 0;  // bit p = part p arrived
  uint16_t span = 0;
  uint8_t counts[MAP_PARTS] = {};
  MapAnchor a[MAP_MAX];

  // Feed one MSG_MAP. Returns true when out holds a new, complete map.
  bool add(const MapMsg &m, int len, PixelMap &out) {
    if (len < (int)offsetof(MapMsg, a) || m.count > MAP_PER_MSG ||
        len != (int)(offsetof(MapMsg, a) + m.count * sizeof(MapAnchor)))
      return false;
    if (m.parts == 0) {  // remove the map
      if (out.count == 0 && out.session == m.session) return false;  // the repeat copy
      out.count = 0;
      out.span = 0;
      out.session = m.session;
      parts = have = 0;
      return true;
    }
    if (m.parts > MAP_PARTS || m.part >= m.parts) return false;
    if (m.session == out.session && out.count) return false;  // already have this one
    if (m.session != session || m.parts != parts || m.span != span) {  // a new upload
      session = m.session;
      parts = m.parts;
      span = m.span;
      have = 0;
    }
    memcpy(&a[m.part * MAP_PER_MSG], m.a, m.count * sizeof(MapAnchor));
    counts[m.part] = m.count;
    have |= 1UL << m.part;
    if (have != (1UL << parts) - 1) return false;
    // Every part but the last must be full, so the anchors join up
    uint16_t total = 0;
    for (uint8_t p = 0; p < parts; p++) {
      if (p + 1 < parts && counts[p] != MAP_PER_MSG) { have = 0; return false; }
      total += counts[p];
    }
    have = 0;
    static PixelMap t;  // 3 KB: kept off the stack
    t.count = total;
    t.span = span ? span : 1;
    t.session = session;
    memcpy(t.a, a, total * sizeof(MapAnchor));
    if (!t.valid() || total == 0) return false;
    out = t;
    return true;
  }
};
