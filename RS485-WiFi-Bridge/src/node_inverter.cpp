// Inverter side: sits on the Deye "Meter" RS485 port and answers the inverter
// as if it were the DTSU666.
//
//  - Every request from the inverter is forwarded to the meter side, which
//    learns it and keeps polling the real meter with it.
//  - The meter side pushes every fresh answer back; they are cached here.
//  - A request is answered immediately from the cache if the cached answer is
//    younger than CACHE_MAX_AGE_MS, otherwise we wait up to SYNC_WAIT_MS for
//    the live answer. Nothing is answered with old data: if the link is down
//    the inverter simply sees no meter.

#include "config.h"

#ifdef ROLE_INVERTER_SIDE

#include "log.h"
#include "modbus_rtu.h"
#include "node.h"
#include "radio.h"

namespace node {

namespace {

struct CacheEntry {
  bool used;
  uint32_t key;
  uint32_t updatedMs;
  uint32_t lastServedMs;
  uint32_t lastForwardMs;
  uint32_t served;
  uint16_t len;
  uint8_t func;       // request that produced this answer (for the status page)
  uint16_t regStart;
  uint16_t regCount;  // 0 = request not seen since boot
  uint8_t rsp[mb::MAX_FRAME];
};

struct LastRequest {
  uint32_t key;
  uint8_t func;
  uint16_t start;
  uint16_t count;
};

struct Pending {
  bool active;
  uint32_t key;
  uint32_t startMs;
};

mb::Rs485Port g_port;
CacheEntry g_cache[CACHE_SLOTS];
Pending g_pending = {};
proto::NodeStats g_stats = {};
proto::NodeStats g_remote = {};
bool g_remoteValid = false;
uint32_t g_remoteMs = 0;
uint32_t g_lastHelloMs = 0;
uint32_t g_lastLogMs = 0;
uint32_t g_lateAnswers = 0;
uint32_t g_tooBig = 0;
LastRequest g_lastReq = {};

void noteRequest(CacheEntry* e) {
  if (e && e->key == g_lastReq.key) {
    e->func = g_lastReq.func;
    e->regStart = g_lastReq.start;
    e->regCount = g_lastReq.count;
  }
}

CacheEntry* findEntry(uint32_t key) {
  for (auto& e : g_cache) {
    if (e.used && e.key == key) {
      return &e;
    }
  }
  return nullptr;
}

CacheEntry* slotFor(uint32_t key) {
  CacheEntry* e = findEntry(key);
  if (e) {
    return e;
  }
  CacheEntry* oldest = &g_cache[0];
  for (auto& c : g_cache) {
    if (!c.used) {
      return &c;
    }
    if ((int32_t)(c.updatedMs - oldest->updatedMs) < 0) {
      oldest = &c;
    }
  }
  return oldest;
}

uint16_t usedEntries() {
  uint16_t n = 0;
  for (auto& e : g_cache) {
    n += e.used ? 1 : 0;
  }
  return n;
}

void storeResponse(uint32_t key, const uint8_t* frame, uint16_t len) {
  CacheEntry* e = slotFor(key);
  if (!e->used || e->key != key) {
    memset(e, 0, sizeof(*e));
    e->used = true;
    e->key = key;
  }
  e->len = len;
  memcpy(e->rsp, frame, len);
  e->updatedMs = millis();
  if (e->regCount == 0) {
    noteRequest(e);
  }
}

void handleRadio() {
  radio::Packet p;
  while (radio::receive(p)) {
    g_stats.radioRx++;
    switch (p.hdr.type) {
      case proto::RSP: {
        if (!mb::frameValid(p.payload, p.hdr.len)) {
          break;
        }
        if (!(p.hdr.flags & proto::FLAG_NOCACHE)) {
          storeResponse(p.hdr.key, p.payload, p.hdr.len);
        }
        if (g_pending.active && g_pending.key == p.hdr.key) {
          g_pending.active = false;
          if ((uint32_t)(millis() - g_pending.startMs) <= SYNC_WAIT_MS && !g_port.receiving()) {
            g_port.send(p.payload, p.hdr.len);
          } else {
            g_lateAnswers++;
          }
        }
        break;
      }
      case proto::HELLO:
        if (p.hdr.len >= sizeof(proto::NodeStats)) {
          memcpy(&g_remote, p.payload, sizeof(g_remote));
          g_remoteValid = true;
          g_remoteMs = millis();
        }
        break;
      default:
        break;
    }
  }
}

void handleBus() {
  if (!g_port.poll()) {
    return;
  }
  const uint8_t* f = g_port.frame();
  const uint16_t n = g_port.length();
  if (!mb::frameValid(f, n)) {
    g_stats.busCrcErrors++;
    return;
  }
  g_stats.busFrames++;
  g_pending.active = false;  // a new request supersedes an unanswered one

  const uint32_t key = mb::fnv1a(f, n);
  const uint32_t now = millis();
  const bool broadcastAddr = f[0] == 0;
  if (n >= 8) {
    g_lastReq = {key, f[1], (uint16_t)((f[2] << 8) | f[3]), (uint16_t)((f[4] << 8) | f[5])};
  }

  if (!broadcastAddr && mb::isCacheableRead(f[1])) {
    CacheEntry* e = findEntry(key);
    noteRequest(e);
    if (e && (uint32_t)(now - e->updatedMs) <= CACHE_MAX_AGE_MS) {
      if ((uint32_t)(now - e->lastForwardMs) >= REQ_KEEPALIVE_MS) {
        if (radio::send(proto::REQ, key, f, n)) {
          e->lastForwardMs = now;
        }
      }
      e->lastServedMs = now;
      e->served++;
      g_stats.cacheHits++;
      g_port.send(e->rsp, e->len);  // invalidates f
      return;
    }
  }

  // Cache miss, write request or broadcast: forward and wait for the live answer.
  g_stats.cacheMisses++;
  if (!radio::send(proto::REQ, key, f, n, proto::FLAG_URGENT)) {
    if (n > radio::maxPayload()) {
      g_tooBig++;
    }
    return;
  }
  CacheEntry* e = findEntry(key);
  if (e) {
    e->lastForwardMs = now;
  }
  if (!broadcastAddr) {
    g_pending = {true, key, now};
  }
}

void fillStats() {
  g_stats.role = proto::ROLE_INVERTER;
  g_stats.uptimeS = millis() / 1000;
  g_stats.radioTxFail = radio::txFailures();
  g_stats.entries = usedEntries();
  g_stats.rssi = radio::rssi();
  g_stats.lastOkAgeMs = 0xFFFFFFFFu;
}

void housekeeping() {
  const uint32_t now = millis();
  if (g_pending.active && (uint32_t)(now - g_pending.startMs) > SYNC_WAIT_MS) {
    g_pending.active = false;
    g_stats.busTimeouts++;
  }
  if ((uint32_t)(now - g_lastHelloMs) >= HELLO_INTERVAL_MS) {
    g_lastHelloMs = now;
    fillStats();
    radio::send(proto::HELLO, 0, &g_stats, sizeof(g_stats), 0, true);
  }
  if ((uint32_t)(now - g_lastLogMs) >= STATS_LOG_INTERVAL_MS) {
    g_lastLogMs = now;
    LOG("[inv] req %u, cache hits %u, live %u, timeouts %u, late %u, crc err %u, entries %u, peer %s (%s)\n",
        g_stats.busFrames, g_stats.cacheHits, g_stats.cacheMisses, g_stats.busTimeouts, g_lateAnswers,
        g_stats.busCrcErrors, usedEntries(), radio::peerDescription().c_str(),
        status::formatAge(radio::msSinceLastRx()).c_str());
  }
}

}  // namespace

void setup() {
  g_port.begin(INVERTER_BAUD, INVERTER_SERIAL_CONFIG, PIN_RS485_DE);
  LOG("[inv] RS485 %u baud, frame gap %u us\n", (unsigned)INVERTER_BAUD, (unsigned)g_port.frameGapUs());
}

void loop() {
  handleRadio();
  handleBus();
  housekeeping();
}

void statusHtml(String& out) {
  fillStats();
  status::appendStatsTable(out, "This node (inverter side)", g_stats, true, 0xFFFFFFFFu);
  out += F("<table>");
  status::headerRow(out);
  status::row(out, F("late answers"), String(g_lateAnswers),
              F("Răspunsuri de la contor venite după ce invertorul nu mai aștepta. Nu i s-au mai trimis, dar "
                "au intrat în cache pentru următoarea întrebare."));
  status::row(out, F("too big for radio"), String(g_tooBig),
              F("Cereri prea mari pentru un pachet radio, care nu au putut fi trimise. Ideal 0."));
  out += F("</table>");

  out += F("<h3>Cached meter answers</h3><table><tr><th>key</th><th>addr</th><th>func</th><th>bytes</th>"
           "<th>age</th><th>served</th><th>descriere</th></tr>");
  const uint32_t now = millis();
  for (auto& e : g_cache) {
    if (!e.used) {
      continue;
    }
    uint32_t age = now - e.updatedMs;
    out += F("<tr><td>");
    out += String(e.key, HEX);
    out += F("</td><td>");
    out += e.rsp[0];
    out += F("</td><td>0x");
    out += String(e.rsp[1], HEX);
    out += F("</td><td>");
    out += e.len;
    out += age <= CACHE_MAX_AGE_MS ? F("</td><td class=ok>") : F("</td><td class=bad>");
    out += status::formatAge(age);
    out += F("</td><td>");
    out += e.served;
    out += F("</td><td class=d>");
    out += status::registerDescription(e.func, e.regStart, e.regCount);
    out += F(": ultimul răspuns al contorului la această întrebare. age = cât e de vechi (verde = sub "
             "2 s, poate fi trimis invertorului), served = de câte ori i s-a dat invertorului.");
    out += F("</td></tr>");
  }
  out += F("</table>");

  status::appendStatsTable(out, "Peer (meter side)", g_remote, g_remoteValid,
                           g_remoteValid ? (uint32_t)(now - g_remoteMs) : 0xFFFFFFFFu);
}

void statusJson(String& out) {
  fillStats();
  status::appendStatsJson(out, "local", g_stats, true);
  status::appendStatsJson(out, "peer", g_remote, g_remoteValid);
}

}  // namespace node

#endif  // ROLE_INVERTER_SIDE
