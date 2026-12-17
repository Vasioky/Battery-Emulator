// Meter side: Modbus master on the DTSU666 bus.
//
//  - Learns every read request the inverter side forwards and polls the meter
//    with them round-robin, as fast as the bus allows (METER_POLL_GAP_MS).
//  - Every valid meter answer is pushed to the inverter side, keeping its cache fresh.
//  - Urgent requests (inverter is waiting) are polled first.
//  - Write / non-read requests are executed once and the answer is returned.
//  - Requests the inverter stops asking for are forgotten after LEARN_TTL_MS.
//  - Between them it reads U / I / P / Q / PF / frequency for its own status
//    page (LOCAL_POLL_INTERVAL_MS). Those answers stay local.

#include "config.h"

#ifdef ROLE_METER_SIDE

#include "log.h"
#include "meter_sign.h"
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

// g_current values that are not an index in g_table
constexpr int CUR_ONESHOT = -1;
constexpr int CUR_REPLACED = -2;  // learned entry replaced while in flight
constexpr int CUR_LOCAL = -3;     // our own read for the status page

// Reads for the status page, in turn: start register, register count.
struct LocalBlock {
  uint16_t start;
  uint16_t count;
};
constexpr LocalBlock LOCAL_BLOCKS[] = {
    {0x2000, 0x22},  // U L-L, U L-N, I, P, Q (17 floats)
    {0x202A, 0x08},  // PF total, L1..L3
    {0x2044, 0x02},  // frequency
#if METER_REVERSED
    {metersign::ENERGY_START, metersign::ENERGY_COUNT},  // import / export, to swap them
#endif
};
constexpr int LOCAL_BLOCK_COUNT = sizeof(LOCAL_BLOCKS) / sizeof(LOCAL_BLOCKS[0]);

struct MeterValues {
  float uLL[3];  // V, L1-L2, L2-L3, L3-L1
  float uLN[3];  // V
  float i[3];    // A
  float p[4];    // W, total, L1..L3
  float q[4];    // var, total, L1..L3
  float pf[4];   // total, L1..L3
  float freq;    // Hz
  uint32_t okMs[LOCAL_BLOCK_COUNT];
  bool ok[LOCAL_BLOCK_COUNT];
  uint32_t reads;
  uint32_t fails;
};

mb::Rs485Port g_port;
Learned g_table[MAX_LEARNED_REQUESTS];
OneShot g_oneShot = {};
State g_state = State::Idle;
int g_current = -1;  // index in g_table, -1 = one-shot
uint32_t g_currentKey = 0;
uint8_t g_curAddr = 0;
uint8_t g_curFc = 0;
uint16_t g_curStart = 0;  // first register and count of the request in flight
uint16_t g_curCount = 0;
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
MeterValues g_mv = {};
int g_localBlock = 0;
uint32_t g_lastLocalMs = 0;
#if METER_REVERSED
uint8_t g_energy[metersign::ENERGY_COUNT * 2];  // last raw import / export registers
bool g_energyOk = false;
// The inverter's energy question waits this long after a start for the first
// g_energy; a meter that never answers that read must not look disconnected.
constexpr uint32_t ENERGY_WAIT_MS = 15000;
#endif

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
      g_current = CUR_REPLACED;  // in flight: answer still goes out, but no stats update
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

// DTSU666 values are IEEE 754 floats, high word first, then scaled.
float regFloat(const uint8_t* d, int index, float scale) {
  const uint8_t* b = d + index * 4;
  const uint32_t raw = ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | b[3];
  float v;
  memcpy(&v, &raw, sizeof(v));
  return v * scale;
}

void storeLocal(const uint8_t* f, uint16_t n) {
  const LocalBlock& blk = LOCAL_BLOCKS[g_localBlock];
  if (f[1] != 0x03 || n < 5u + blk.count * 2u || f[2] != blk.count * 2) {
    g_mv.fails++;
    return;
  }
#if METER_REVERSED
  if (blk.start == metersign::ENERGY_START) {
    memcpy(g_energy, f + 3, sizeof(g_energy));
    g_energyOk = true;
    g_mv.reads++;
    return;
  }
  uint8_t turned[256];
  memcpy(turned, f + 3, blk.count * 2u);
  metersign::reverse(turned, blk.start, blk.count, nullptr);
  const uint8_t* d = turned;
#else
  const uint8_t* d = f + 3;
#endif
  switch (g_localBlock) {
    case 0:
      for (int k = 0; k < 3; k++) {
        g_mv.uLL[k] = regFloat(d, k, 0.1f);
        g_mv.uLN[k] = regFloat(d, 3 + k, 0.1f);
        g_mv.i[k] = regFloat(d, 6 + k, 0.001f);
      }
      for (int k = 0; k < 4; k++) {
        g_mv.p[k] = regFloat(d, 9 + k, 0.1f);
        g_mv.q[k] = regFloat(d, 13 + k, 0.1f);
      }
      break;
    case 1:
      for (int k = 0; k < 4; k++) {
        g_mv.pf[k] = regFloat(d, k, 0.001f);
      }
      break;
    default:
      g_mv.freq = regFloat(d, 0, 0.01f);
      break;
  }
  g_mv.ok[g_localBlock] = true;
  g_mv.okMs[g_localBlock] = millis();
  g_mv.reads++;
}

bool anyUrgent() {
  for (auto& e : g_table) {
    if (e.used && e.urgent) {
      return true;
    }
  }
  return false;
}

// Modbus address of the meter: the one the inverter talks to, else the default.
uint8_t meterAddr() {
  for (auto& e : g_table) {
    if (e.used && e.okCount) {
      return e.req[0];
    }
  }
  return METER_MODBUS_ADDR;
}

#if METER_REVERSED
// Turns the answer in flight around. Returns false when it must not be sent yet.
bool reverseAnswer(uint8_t* f, uint16_t n) {
  if ((f[1] != 0x03 && f[1] != 0x04) || g_curCount == 0 || f[2] != g_curCount * 2 || n < 5u + g_curCount * 2u) {
    return true;  // exception or something else: pass on as it is
  }
  if (metersign::touchesEnergy(g_curStart, g_curCount) && !g_energyOk && millis() < ENERGY_WAIT_MS) {
    return false;
  }
  metersign::reverse(f + 3, g_curStart, g_curCount, g_energyOk ? g_energy : nullptr);
  const uint16_t crc = mb::crc16(f, n - 2);
  f[n - 2] = crc & 0xFF;
  f[n - 1] = crc >> 8;
  return true;
}
#endif

void finish() {
  g_state = State::Idle;
  g_idleSinceMs = millis();
}

void startTransaction(const uint8_t* f, uint16_t n, uint32_t key) {
  g_currentKey = key;
  g_curAddr = f[0];
  g_curFc = f[1];
  g_curStart = n >= 8 ? (f[2] << 8) | f[3] : 0;
  g_curCount = n >= 8 ? (f[4] << 8) | f[5] : 0;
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
      g_current = CUR_ONESHOT;
      startTransaction(g_oneShot.req, g_oneShot.len, g_oneShot.key);
      return;
    }
    if (LOCAL_POLL_INTERVAL_MS && (uint32_t)(millis() - g_lastLocalMs) >= LOCAL_POLL_INTERVAL_MS &&
        !anyUrgent()) {
      g_lastLocalMs = millis();
      g_localBlock = (g_localBlock + 1) % LOCAL_BLOCK_COUNT;
      const LocalBlock& blk = LOCAL_BLOCKS[g_localBlock];
      uint8_t req[8] = {meterAddr(), 0x03, (uint8_t)(blk.start >> 8), (uint8_t)blk.start,
                        (uint8_t)(blk.count >> 8), (uint8_t)blk.count, 0, 0};
      const uint16_t crc = mb::crc16(req, 6);
      req[6] = crc & 0xFF;
      req[7] = crc >> 8;
      g_current = CUR_LOCAL;
      startTransaction(req, sizeof(req), 0);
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
      if (g_current == CUR_LOCAL) {
        g_mv.fails++;
      }
      finish();
      return;
    }
    if (f[0] != g_curAddr || (f[1] & 0x7F) != g_curFc) {
      g_unexpected++;
      if (g_current == CUR_LOCAL) {
        g_mv.fails++;
      }
      finish();
      return;
    }
    g_stats.busFrames++;
    g_lastOkMs = millis();
    g_everOk = true;
    if (g_current == CUR_LOCAL) {  // our own read: keep it, never send it
      storeLocal(f, n);
      finish();
      return;
    }
    const uint8_t flags = g_current == CUR_ONESHOT ? proto::FLAG_NOCACHE : 0;
    const uint8_t* answer = f;
    bool ready = true;
#if METER_REVERSED
    static uint8_t turned[mb::MAX_FRAME];
    if (n <= sizeof(turned)) {
      memcpy(turned, f, n);
      ready = reverseAnswer(turned, n);
      answer = turned;
    }
#endif
    if (ready && !radio::send(proto::RSP, g_currentKey, answer, n, flags) && n > radio::maxPayload()) {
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
    if (g_current == CUR_LOCAL) {
      g_mv.fails++;
    }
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

namespace {

// One value cell; "-" when the block is not read yet or older than 10 s.
void valueCell(String& out, bool fresh, float v, int decimals) {
  out += F("<td>");
  if (fresh) {
    out += String(v, decimals);
  } else {
    out += '-';
  }
  out += F("</td>");
}

bool blockFresh(int b) {
  return g_mv.ok[b] && (uint32_t)(millis() - g_mv.okMs[b]) < 10000;
}

// Row: name, L1, L2, L3, total, description. total < 0: no total cell value.
void phaseRow(String& out, const __FlashStringHelper* name, bool fresh, const float* l, const float* total,
              int decimals, const __FlashStringHelper* desc) {
  out += F("<tr><td>");
  out += name;
  out += F("</td>");
  for (int k = 0; k < 3; k++) {
    valueCell(out, fresh, l[k], decimals);
  }
  if (total) {
    valueCell(out, fresh, *total, decimals);
  } else {
    out += F("<td></td>");
  }
  out += F("<td class=d>");
  out += desc;
  out += F("</td></tr>");
}

void appendMeterValues(String& out) {
  const bool b0 = blockFresh(0), b1 = blockFresh(1), b2 = blockFresh(2);
  out += F("<h3>Valori citite din contor (DTSU666)</h3><table><tr><th>mărime</th><th>L1</th><th>L2</th>"
           "<th>L3</th><th>total</th><th>descriere</th></tr>");
  phaseRow(out, F("U fază (V)"), b0, g_mv.uLN, nullptr, 1,
           F("Tensiunea fiecărei faze față de nul. Normal 207-253 V, ideal în jur de 230 V."));
  phaseRow(out, F("U între faze (V)"), b0, g_mv.uLL, nullptr, 1,
           F("Tensiunea dintre faze: coloana L1 = L1-L2, L2 = L2-L3, L3 = L3-L1. Normal în jur de 400 V."));
  phaseRow(out, F("I (A)"), b0, g_mv.i, nullptr, 2,
           F("Curentul pe fiecare fază. La contorul legat direct (5(80)A) Ct trebuie să fie 1; la cel cu clame depinde "
             "de raportul Ct. Dacă diferă mult de un clește ampermetric, Ct e greșit."));
  phaseRow(out, F("P (W)"), b0, g_mv.p + 1, g_mv.p, 0,
           F("Puterea activă. Pozitiv = consum din rețea, negativ = injectare în rețea. Dacă o fază e negativă în "
             "timp ce consumi din rețea, faza aceea e legată invers. Asta e valoarea pe care o folosește "
             "invertorul."));
  phaseRow(out, F("Q (var)"), b0, g_mv.q + 1, g_mv.q, 0,
           F("Puterea reactivă (motoare, surse în comutație). Doar informativ."));
  phaseRow(out, F("PF"), b1, g_mv.pf + 1, g_mv.pf, 3,
           F("Factorul de putere, 0..1 (semnul urmează puterea). Aproape de 1 = sarcină rezistivă; valoare mică la "
             "consum foarte mic e normală."));
  out += F("<tr><td>frecvența (Hz)</td><td colspan=4>");
  out += b2 ? String(g_mv.freq, 2) : String('-');
  out += F("</td><td class=d>Frecvența rețelei. Normal 49,8-50,2 Hz.</td></tr></table>");
  out += F("<small>Citite de bridge direct din contor, una din trei citiri pe secundă, adresa Modbus ");
  out += meterAddr();
  out += F("; nu se trimit invertorului. ");
#if METER_REVERSED
  out += F("<b>Sens inversat din firmware (METER_REVERSED)</b>: contorul e legat invers, iar aici și la invertor "
           "ajunge semnul corect. Ecranul contorului arată în continuare pe dos. Energie import / export: ");
  out += g_energyOk ? F("schimbate între ele. ") : F("încă necitite. ");
#endif
  out += F("Citiri ok ");
  out += g_mv.reads;
  out += F(", eșuate ");
  out += g_mv.fails;
  out += F(". \"-\" = nu există o citire mai nouă de 10 s.</small>");
}

}  // namespace

void statusHtml(String& out) {
  fillStats();
  status::appendStatsTable(out, "This node (meter side)", g_stats, true, 0xFFFFFFFFu);
  out += F("<table>");
  status::headerRow(out);
  status::row(out, F("unexpected answers"), String(g_unexpected),
              F("Răspunsuri de la contor cu altă adresă sau funcție decât cererea trimisă. Se aruncă. Ideal 0."));
  status::row(out, F("too big for radio"), String(g_tooBig),
              F("Răspunsuri prea mari pentru un pachet radio, care nu au putut fi trimise. Ideal 0."));
  out += F("</table>");

  out += F("<h3>Requests learned from the inverter</h3><table><tr><th>addr</th><th>func</th><th>start</th>"
           "<th>count</th><th>ok</th><th>fail</th><th>last ok</th><th>descriere</th></tr>");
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
    out += F("</td><td class=d>");
    out += status::registerDescription(e.req[1], (e.req[2] << 8) | e.req[3], (e.req[4] << 8) | e.req[5]);
    out += F(": întrebare învățată de la invertor (addr = adresa contorului, start / count = primul registru și "
             "câte registre). ok / fail = de câte ori contorul a răspuns / nu a răspuns.");
    out += F("</td></tr>");
  }
  out += F("</table>");

  if (LOCAL_POLL_INTERVAL_MS) {
    appendMeterValues(out);
  }

  status::appendStatsTable(out, "Peer (inverter side)", g_remote, g_remoteValid,
                           g_remoteValid ? (uint32_t)(millis() - g_remoteMs) : 0xFFFFFFFFu);
}

void statusJson(String& out) {
  fillStats();
  status::appendStatsJson(out, "local", g_stats, true);
  status::appendStatsJson(out, "peer", g_remote, g_remoteValid);
  if (LOCAL_POLL_INTERVAL_MS && blockFresh(0)) {
    out += F(",\"meter\":{\"u\":[");
    for (int k = 0; k < 3; k++) {
      out += String(g_mv.uLN[k], 1);
      out += k < 2 ? ',' : ']';
    }
    out += F(",\"i\":[");
    for (int k = 0; k < 3; k++) {
      out += String(g_mv.i[k], 3);
      out += k < 2 ? ',' : ']';
    }
    out += F(",\"p\":[");
    for (int k = 0; k < 4; k++) {
      out += String(g_mv.p[k], 1);
      out += k < 3 ? ',' : ']';
    }
    out += F(",\"pf\":[");
    for (int k = 0; k < 4; k++) {
      out += String(g_mv.pf[k], 3);
      out += k < 3 ? ',' : ']';
    }
    out += F(",\"hz\":");
    out += String(g_mv.freq, 2);
    out += METER_REVERSED ? F(",\"reversed\":true") : F(",\"reversed\":false");
#if METER_REVERSED
    out += F(",\"energyOk\":");
    out += g_energyOk ? F("true") : F("false");
    if (g_energyOk) {  // raw meter counters, before the swap
      out += F(",\"rawImpExpKwh\":[");
      out += String(regFloat(g_energy, 0, 1.0f), 2);
      out += ',';
      out += String(regFloat(g_energy, metersign::ENERGY_HALF / 2, 1.0f), 2);
      out += ']';
    }
#endif
    out += '}';
  }
}

}  // namespace node

#endif  // ROLE_METER_SIDE
