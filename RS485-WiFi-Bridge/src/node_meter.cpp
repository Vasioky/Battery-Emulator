// Meter side: Modbus master on the DTSU666 bus.
//
//  - Learns every read request the inverter side forwards and polls the meter
//    with them round-robin, as fast as the bus allows (METER_POLL_GAP_MS).
//  - Every valid meter answer is pushed to the inverter side, keeping its cache fresh.
//  - Urgent requests (inverter is waiting) are polled first.
//  - Write / non-read requests are executed once and the answer is returned.
//  - Requests the inverter stops asking for are forgotten after LEARN_TTL_MS.

#include "config.h"

#ifdef ROLE_METER_SIDE

#include "log.h"
#include "modbus_rtu.h"
#include "node.h"
#include "radio.h"

namespace node {

namespace {

struct Learned {
  bool used;
  bool urgent;
  uint8_t fails;  // consecutive timeouts
  uint16_t len;
  uint32_t key;
  uint32_t lastSeenMs;  // last time the inverter asked for it
  uint32_t lastPollMs;
  uint32_t lastOkMs;
  uint32_t okCount;
  uint32_t failCount;
  uint8_t req[mb::MAX_FRAME];
};

struct OneShot {
  bool active;
  uint32_t key;
  uint16_t len;
  uint8_t req[mb::MAX_FRAME];
};

enum class State { Idle, Waiting };

mb::Rs485Port g_port;
Learned g_table[MAX_LEARNED_REQUESTS];
OneShot g_oneShot = {};
State g_state = State::Idle;
int g_current = -1;  // index in g_table, -1 = one-shot
uint32_t g_currentKey = 0;
uint8_t g_curAddr = 0;
uint8_t g_curFc = 0;
uint32_t g_txMs = 0;
uint32_t g_idleSinceMs = 0;
int g_rr = -1;

proto::NodeStats g_stats = {};
proto::NodeStats g_remote = {};
bool g_remoteValid = false;
uint32_t g_remoteMs = 0;
uint32_t g_lastOkMs = 0;
bool g_everOk = false;
uint32_t g_lastHelloMs = 0;
uint32_t g_lastLogMs = 0;
uint32_t g_unexpected = 0;
uint32_t g_tooBig = 0;

uint16_t usedEntries() {
  uint16_t n = 0;
  for (auto& e : g_table) {
    n += e.used ? 1 : 0;
  }
  return n;
}

void learn(uint32_t key, const uint8_t* f, uint16_t n, bool urgent) {
  const uint32_t now = millis();
  Learned* slot = nullptr;
  for (auto& e : g_table) {
    if (e.used && e.key == key) {
      e.lastSeenMs = now;
      e.urgent |= urgent;
      return;
    }
  }
  for (auto& e : g_table) {
    if (!e.used) {
      slot = &e;
      break;
    }
  }
  if (!slot) {  // table full: replace the one asked for least recently
    slot = &g_table[0];
    for (auto& e : g_table) {
      if ((int32_t)(e.lastSeenMs - slot->lastSeenMs) < 0) {
        slot = &e;
      }
    }
    if (g_current == (int)(slot - g_table)) {
      g_current = -2;  // in flight: answer still goes out, but no stats update
    }
  }
  memset(slot, 0, sizeof(*slot));
  slot->used = true;
  slot->urgent = urgent;
  slot->key = key;
  slot->len = n;
  memcpy(slot->req, f, n);
  slot->lastSeenMs = now;
  LOG("[mtr] learned request addr %u func 0x%02X start 0x%04X count %u\n", f[0], f[1], (f[2] << 8) | f[3],
      (f[4] << 8) | f[5]);
}

void handleRadio() {
  radio::Packet p;
  while (radio::receive(p)) {
    g_stats.radioRx++;
    switch (p.hdr.type) {
      case proto::REQ: {
        const uint8_t* f = p.payload;
        const uint16_t n = p.hdr.len;
        if (!mb::frameValid(f, n)) {
          break;
        }
        if (mb::isCacheableRead(f[1]) && f[0] != 0 && n >= 8) {
          learn(p.hdr.key, f, n, p.hdr.flags & proto::FLAG_URGENT);
        } else {
          g_oneShot.active = true;
          g_oneShot.key = p.hdr.key;
          g_oneShot.len = n;
          memcpy(g_oneShot.req, f, n);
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

bool backoffOk(const Learned& e, uint32_t now) {
  return e.fails < FAIL_BACKOFF_COUNT || (uint32_t)(now - e.lastPollMs) >= FAIL_BACKOFF_MS;
}

int pickNext() {
  const uint32_t now = millis();
  for (auto& e : g_table) {
    if (e.used && (uint32_t)(now - e.lastSeenMs) > LEARN_TTL_MS) {
      LOG("[mtr] forgetting request func 0x%02X start 0x%04X (not asked for %u s)\n", e.req[1],
          (e.req[2] << 8) | e.req[3], (unsigned)(LEARN_TTL_MS / 1000));
      e.used = false;
    }
  }
  for (int i = 0; i < MAX_LEARNED_REQUESTS; i++) {
    if (g_table[i].used && g_table[i].urgent) {
      return i;
    }
  }
  for (int k = 1; k <= MAX_LEARNED_REQUESTS; k++) {
    int i = (g_rr + k + MAX_LEARNED_REQUESTS) % MAX_LEARNED_REQUESTS;
    if (g_table[i].used && backoffOk(g_table[i], now)) {
      g_rr = i;
      return i;
    }
  }
  return -1;
}

void finish() {
  g_state = State::Idle;
  g_idleSinceMs = millis();
}

void startTransaction(const uint8_t* f, uint16_t n, uint32_t key) {
  g_currentKey = key;
  g_curAddr = f[0];
  g_curFc = f[1];
  g_port.send(f, n);
  g_txMs = millis();
  if (g_curAddr == 0) {  // Modbus broadcast: no answer expected
    finish();
  } else {
    g_state = State::Waiting;
  }
}

void runBus() {
  if (g_state == State::Idle) {
    g_port.poll();  // drain anything unexpected on the bus
    if ((uint32_t)(millis() - g_idleSinceMs) < METER_POLL_GAP_MS) {
      return;
    }
    if (g_oneShot.active) {
      g_oneShot.active = false;
      g_current = -1;
      startTransaction(g_oneShot.req, g_oneShot.len, g_oneShot.key);
      return;
    }
    int i = pickNext();
    if (i < 0) {
      return;
    }
    Learned& e = g_table[i];
    e.urgent = false;
    e.lastPollMs = millis();
    g_current = i;
    startTransaction(e.req, e.len, e.key);
    return;
  }

  // Waiting for the meter
  if (g_port.poll()) {
    const uint8_t* f = g_port.frame();
    const uint16_t n = g_port.length();
    if (!mb::frameValid(f, n)) {
      g_stats.busCrcErrors++;
      finish();
      return;
    }
    if (f[0] != g_curAddr || (f[1] & 0x7F) != g_curFc) {
      g_unexpected++;
      finish();
      return;
    }
    g_stats.busFrames++;
    g_lastOkMs = millis();
    g_everOk = true;
    const uint8_t flags = g_current == -1 ? proto::FLAG_NOCACHE : 0;
    if (!radio::send(proto::RSP, g_currentKey, f, n, flags) && n > radio::maxPayload()) {
      g_tooBig++;
    }
    if (g_current >= 0) {
      g_table[g_current].fails = 0;
      g_table[g_current].okCount++;
      g_table[g_current].lastOkMs = g_lastOkMs;
    }
    finish();
    return;
  }

  if ((uint32_t)(millis() - g_txMs) > METER_RESPONSE_TIMEOUT_MS) {
    g_stats.busTimeouts++;
    if (g_current >= 0) {
      Learned& e = g_table[g_current];
      e.failCount++;
      if (e.fails < 255) {
        e.fails++;
      }
    }
    finish();
  }
}

void fillStats() {
  g_stats.role = proto::ROLE_METER;
  g_stats.uptimeS = millis() / 1000;
  g_stats.radioTxFail = radio::txFailures();
  g_stats.entries = usedEntries();
  g_stats.rssi = radio::rssi();
  g_stats.lastOkAgeMs = g_everOk ? (uint32_t)(millis() - g_lastOkMs) : 0xFFFFFFFFu;
}

void housekeeping() {
  const uint32_t now = millis();
  if ((uint32_t)(now - g_lastHelloMs) >= HELLO_INTERVAL_MS) {
    g_lastHelloMs = now;
    fillStats();
    radio::send(proto::HELLO, 0, &g_stats, sizeof(g_stats), 0, true);
  }
  if ((uint32_t)(now - g_lastLogMs) >= STATS_LOG_INTERVAL_MS) {
    g_lastLogMs = now;
    fillStats();
    LOG("[mtr] meter ok %u, timeouts %u, crc err %u, unexpected %u, learned %u, last ok %s, peer %s (%s)\n",
        g_stats.busFrames, g_stats.busTimeouts, g_stats.busCrcErrors, g_unexpected, g_stats.entries,
        status::formatAge(g_stats.lastOkAgeMs).c_str(), radio::peerDescription().c_str(),
        status::formatAge(radio::msSinceLastRx()).c_str());
  }
}

}  // namespace

void setup() {
  g_port.begin(METER_BAUD, METER_SERIAL_CONFIG, PIN_RS485_DE);
  g_idleSinceMs = millis();
  LOG("[mtr] RS485 %u baud, frame gap %u us\n", (unsigned)METER_BAUD, (unsigned)g_port.frameGapUs());
}

void loop() {
  handleRadio();
  runBus();
  housekeeping();
}

void statusHtml(String& out) {
  fillStats();
  status::appendStatsTable(out, "This node (meter side)", g_stats, true, 0xFFFFFFFFu);
  out += F("<p>unexpected answers: ");
  out += g_unexpected;
  out += F(", too big for radio: ");
  out += g_tooBig;
  out += F("</p>");

  out += F("<h3>Requests learned from the inverter</h3><table><tr><th>addr</th><th>func</th><th>start</th>"
           "<th>count</th><th>ok</th><th>fail</th><th>last ok</th></tr>");
  const uint32_t now = millis();
  for (auto& e : g_table) {
    if (!e.used) {
      continue;
    }
    char buf[16];
    out += F("<tr><td>");
    out += e.req[0];
    snprintf(buf, sizeof(buf), "0x%02X", e.req[1]);
    out += F("</td><td>");
    out += buf;
    snprintf(buf, sizeof(buf), "0x%04X", (e.req[2] << 8) | e.req[3]);
    out += F("</td><td>");
    out += buf;
    out += F("</td><td>");
    out += (e.req[4] << 8) | e.req[5];
    out += F("</td><td>");
    out += e.okCount;
    out += F("</td><td>");
    out += e.failCount;
    out += e.okCount && (uint32_t)(now - e.lastOkMs) < 2000 ? F("</td><td class=ok>") : F("</td><td class=bad>");
    out += e.okCount ? status::formatAge(now - e.lastOkMs) : String(F("never"));
    out += F("</td></tr>");
  }
  out += F("</table>");

  status::appendStatsTable(out, "Peer (inverter side)", g_remote, g_remoteValid,
                           g_remoteValid ? (uint32_t)(millis() - g_remoteMs) : 0xFFFFFFFFu);
}

void statusJson(String& out) {
  fillStats();
  status::appendStatsJson(out, "local", g_stats, true);
  status::appendStatsJson(out, "peer", g_remote, g_remoteValid);
}

}  // namespace node

#endif  // ROLE_METER_SIDE
