#include "radio.h"
#include <ESP8266WiFi.h>
#include "config.h"
#include "log.h"
#include "node.h"

#if TRANSPORT != TRANSPORT_ESPNOW && TRANSPORT != TRANSPORT_UDP && TRANSPORT != TRANSPORT_DUAL
#error "Unknown TRANSPORT"
#endif

#define USE_NOW (TRANSPORT == TRANSPORT_ESPNOW || TRANSPORT == TRANSPORT_DUAL)
#define USE_UDP (TRANSPORT == TRANSPORT_UDP || TRANSPORT == TRANSPORT_DUAL)

#if TRANSPORT != TRANSPORT_ESPNOW
static_assert(sizeof(WIFI_SSID) > 1, "TRANSPORT_UDP / TRANSPORT_DUAL need WIFI_SSID in config_local.h");
#endif

#if USE_NOW
#include <espnow.h>
#endif
extern "C" {
#include <user_interface.h>
}
#if USE_UDP
#include <WiFiUdp.h>
#endif
#if TRANSPORT == TRANSPORT_DUAL
#include <EEPROM.h>
#endif

namespace radio {

namespace {

#ifdef ROLE_INVERTER_SIDE
constexpr uint8_t kMyRole = proto::ROLE_INVERTER;
#else
constexpr uint8_t kMyRole = proto::ROLE_METER;
#endif

uint16_t g_seq = 0;
uint8_t g_boot = 0;
uint32_t g_lastRxMs = 0;
bool g_everRx = false;
uint32_t g_rxCount = 0;
uint32_t g_txFail = 0;
uint32_t g_rxDropped = 0;
#if TRANSPORT == TRANSPORT_DUAL
uint32_t g_duplicates = 0;
#endif
// What the peer reports about its own ESP-NOW reception (FLAG_NOW_RX_OK).
bool g_peerNowRxOk = false;
uint32_t g_peerFlagMs = 0;

bool fresh(bool ever, uint32_t lastMs, uint32_t maxAgeMs) {
  return ever && (uint32_t)(millis() - lastMs) < maxAgeMs;
}

uint32_t age(bool ever, uint32_t lastMs) {
  return ever ? (uint32_t)(millis() - lastMs) : 0xFFFFFFFFu;
}

// Checks a raw packet and copies it into `out`.
bool decode(const uint8_t* data, size_t len, Packet& out) {
  if (len < sizeof(proto::Header)) {
    return false;
  }
  proto::Header h;
  memcpy(&h, data, sizeof(h));
  if (h.magic0 != proto::MAGIC0 || h.magic1 != proto::MAGIC1 || h.version != proto::VERSION ||
      h.netId != NET_ID) {
    return false;
  }
  if (h.role == kMyRole) {  // our own kind (e.g. a second bridge of the same pair)
    return false;
  }
  if (h.len > proto::MAX_PAYLOAD_ANY || sizeof(h) + h.len != len) {
    return false;
  }
  out.hdr = h;
  memcpy(out.payload, data + sizeof(h), h.len);
  return true;
}

// In dual mode every packet arrives twice (ESP-NOW + UDP): keep the first one.
bool isDuplicate(const proto::Header& h) {
#if TRANSPORT == TRANSPORT_DUAL
  static uint32_t seen[32] = {0};
  static uint8_t next = 0;
  const uint32_t id = 0x80000000u | ((uint32_t)h.boot << 16) | h.seq;
  for (uint32_t s : seen) {
    if (s == id) {
      g_duplicates++;
      return true;
    }
  }
  seen[next] = id;
  next = (next + 1) % 32;
#else
  (void)h;
#endif
  return false;
}

void notePacket(const proto::Header& h) {
  g_lastRxMs = millis();
  g_everRx = true;
  g_rxCount++;
  g_peerNowRxOk = (h.flags & proto::FLAG_NOW_RX_OK) != 0;
  g_peerFlagMs = g_lastRxMs;
}

bool nowRxFresh();

size_t encode(uint8_t* buf, proto::Type type, uint32_t key, const void* payload, uint16_t len,
              uint8_t flags) {
  proto::Header h{};
  h.magic0 = proto::MAGIC0;
  h.magic1 = proto::MAGIC1;
  h.version = proto::VERSION;
  h.netId = NET_ID;
  h.role = kMyRole;
  h.type = type;
  h.flags = flags | (nowRxFresh() ? proto::FLAG_NOW_RX_OK : 0);
  h.boot = g_boot;
  h.seq = g_seq++;
  h.key = key;
  h.len = len;
  memcpy(buf, &h, sizeof(h));
  if (len) {
    memcpy(buf + sizeof(h), payload, len);
  }
  return sizeof(h) + len;
}

#if USE_NOW
String macToString(const uint8_t* m) {
  char s[18];
  snprintf(s, sizeof(s), "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
  return String(s);
}
#endif

using status::row;

String formatAge(uint32_t ms) {
  if (ms == 0xFFFFFFFFu) {
    return F("never");
  }
  return ms < 10000 ? String(ms) + F(" ms") : String(ms / 1000) + F(" s");
}

// ============================================================================
//  ESP-NOW path
// ============================================================================
#if USE_NOW
constexpr uint8_t kQueueLen = 12;
struct RawPacket {
  uint8_t mac[6];
  uint8_t len;
  uint8_t data[proto::ESPNOW_MAX_PACKET];
};
RawPacket g_queue[kQueueLen];
volatile uint8_t g_head = 0;
volatile uint8_t g_tail = 0;

uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
uint8_t g_nowPeer[6] = {0};
bool g_nowPeerAdded = false;
bool g_nowPeerKnown = false;
uint8_t g_nowConsecutiveFail = 0;
uint8_t g_nowChannel = ESPNOW_CHANNEL;
uint32_t g_nowLastRxMs = 0;
bool g_nowEverRx = false;
uint32_t g_nowRx = 0;

// ESP8266: SDK callbacks run in the system context between loop() iterations,
// never in parallel with loop(), so this simple queue needs no locking.
void onRecv(uint8_t* mac, uint8_t* data, uint8_t len) {
  if (len < sizeof(proto::Header) || len > proto::ESPNOW_MAX_PACKET) {
    return;
  }
  uint8_t next = (g_head + 1) % kQueueLen;
  if (next == g_tail) {
    g_rxDropped++;
    return;
  }
  RawPacket& p = g_queue[g_head];
  memcpy(p.mac, mac, 6);
  p.len = len;
  memcpy(p.data, data, len);
  g_head = next;
}

void onSent(uint8_t* mac, uint8_t status) {
  if (memcmp(mac, kBroadcast, 6) == 0) {
    return;  // broadcasts are never acknowledged
  }
  if (status != 0) {
    g_txFail++;
    if (++g_nowConsecutiveFail >= 10 && g_nowPeerKnown) {
      g_nowPeerKnown = false;
      LOG("[now] 10 unicast failures -> broadcast\n");
    }
  } else {
    g_nowConsecutiveFail = 0;
  }
}

#if TRANSPORT == TRANSPORT_DUAL
// Keeps the ESP-NOW peer entries on the channel the radio is on.
void nowTrackChannel(uint8_t ch) {
  if (ch < 1 || ch > 14 || ch == g_nowChannel) {
    return;
  }
  g_nowChannel = ch;
  esp_now_set_peer_channel(kBroadcast, ch);
  if (g_nowPeerAdded) {
    esp_now_set_peer_channel(g_nowPeer, ch);
  }
  LOG("[now] channel %u\n", ch);
}
#endif

void nowLearnPeer(const uint8_t* mac) {
  if (g_nowPeerAdded && memcmp(mac, g_nowPeer, 6) == 0) {
    if (!g_nowPeerKnown) {
      g_nowPeerKnown = true;
      g_nowConsecutiveFail = 0;
    }
    return;
  }
  if (g_nowPeerAdded && esp_now_is_peer_exist(g_nowPeer)) {
    esp_now_del_peer(g_nowPeer);
  }
  memcpy(g_nowPeer, mac, 6);
  esp_now_add_peer(g_nowPeer, ESP_NOW_ROLE_COMBO, g_nowChannel, nullptr, 0);
  g_nowPeerAdded = true;
  g_nowPeerKnown = true;
  g_nowConsecutiveFail = 0;
  LOG("[now] peer %s\n", macToString(mac).c_str());
}

void nowBegin() {
  if (esp_now_init() != 0) {
    LOG("[now] esp_now_init failed, restarting\n");
    delay(1000);
    ESP.restart();
  }
  esp_now_set_self_role(ESP_NOW_ROLE_COMBO);
  esp_now_register_recv_cb(onRecv);
  esp_now_register_send_cb(onSent);
  esp_now_add_peer(kBroadcast, ESP_NOW_ROLE_COMBO, g_nowChannel, nullptr, 0);
  LOG("[now] ESP-NOW ready, channel %u, MAC %s\n", g_nowChannel, WiFi.macAddress().c_str());
}

bool nowSend(uint8_t* buf, size_t n, bool broadcast) {
  if (n > proto::ESPNOW_MAX_PACKET) {
    return false;
  }
  uint8_t* dst = (g_nowPeerKnown && !broadcast) ? g_nowPeer : kBroadcast;
  if (esp_now_send(dst, buf, n) != 0) {
    g_txFail++;
    return false;
  }
  return true;
}

bool nowReceive(Packet& out) {
  while (g_tail != g_head) {
    RawPacket& p = g_queue[g_tail];
    bool ok = decode(p.data, p.len, out);
    if (ok) {
      nowLearnPeer(p.mac);
      g_nowLastRxMs = millis();
      g_nowEverRx = true;
      g_nowRx++;
      ok = !isDuplicate(out.hdr);
      if (ok) {
        notePacket(out.hdr);
      }
    }
    g_tail = (g_tail + 1) % kQueueLen;
    if (ok) {
      return true;
    }
  }
  return false;
}

bool nowRxFresh() {
  return fresh(g_nowEverRx, g_nowLastRxMs, NOW_HEALTHY_MS);
}

#if TRANSPORT == TRANSPORT_DUAL
// Both directions work: we hear the peer, and the peer says it hears us.
bool nowLinkHealthy() {
  return nowRxFresh() && g_peerNowRxOk && fresh(true, g_peerFlagMs, NOW_HEALTHY_MS);
}
#endif
#else
bool nowRxFresh() {
  return false;
}
#endif

// ============================================================================
//  UDP path (home WiFi)
// ============================================================================
#if USE_UDP
WiFiUDP g_udp;
IPAddress g_udpPeer;
bool g_udpPeerKnown = false;
uint32_t g_udpLastRxMs = 0;
bool g_udpEverRx = false;
uint32_t g_udpRx = 0;

bool wifiConnected() {
  return WiFi.status() == WL_CONNECTED;
}

void udpLearnPeer(const IPAddress& ip) {
  if (g_udpPeerKnown && ip == g_udpPeer) {
    return;
  }
  g_udpPeer = ip;
  g_udpPeerKnown = true;
  LOG("[udp] peer %s\n", ip.toString().c_str());
}

void udpRestart() {
  g_udp.stop();
  g_udp.begin(UDP_PORT);
}

bool udpSend(const uint8_t* buf, size_t n, bool broadcast) {
  if (!wifiConnected()) {
    return false;
  }
  IPAddress dst = (g_udpPeerKnown && !broadcast) ? g_udpPeer : WiFi.broadcastIP();
  if (!g_udp.beginPacket(dst, UDP_PORT)) {
    g_txFail++;
    return false;
  }
  g_udp.write(buf, n);
  if (!g_udp.endPacket()) {
    g_txFail++;
    return false;
  }
  return true;
}

bool udpReceive(Packet& out) {
  if (!wifiConnected()) {
    return false;
  }
  for (int i = 0; i < 8; i++) {
    int n = g_udp.parsePacket();
    if (n <= 0) {
      return false;
    }
    uint8_t buf[sizeof(proto::Header) + proto::MAX_PAYLOAD_ANY];
    if (n > (int)sizeof(buf)) {
      g_udp.flush();
      g_rxDropped++;
      continue;
    }
    int got = g_udp.read(buf, n);
    if (got != n || !decode(buf, n, out)) {
      continue;
    }
    udpLearnPeer(g_udp.remoteIP());
    g_udpLastRxMs = millis();
    g_udpEverRx = true;
    g_udpRx++;
    if (isDuplicate(out.hdr)) {
      continue;
    }
    notePacket(out.hdr);
    return true;
  }
  return false;
}
#endif

// ============================================================================
//  WiFi management per mode
// ============================================================================
#if TRANSPORT == TRANSPORT_DUAL
// The last router channel is kept in flash, so a board that reboots while the
// router is down comes back on the same channel as its partner. Written only
// when the router channel changes.
constexpr int kEepromSize = 8;

uint8_t loadSavedChannel() {
  EEPROM.begin(kEepromSize);
  uint8_t m0 = EEPROM.read(0), m1 = EEPROM.read(1), ch = EEPROM.read(2), chk = EEPROM.read(3);
  EEPROM.end();
  if (m0 == 'C' && m1 == 'H' && chk == (uint8_t)(ch ^ 0x5A) && ch >= 1 && ch <= 13) {
    return ch;
  }
  return ESPNOW_CHANNEL;
}

void saveChannel(uint8_t ch) {
  if (ch < 1 || ch > 13 || ch == loadSavedChannel()) {
    return;
  }
  EEPROM.begin(kEepromSize);
  EEPROM.write(0, 'C');
  EEPROM.write(1, 'H');
  EEPROM.write(2, ch);
  EEPROM.write(3, ch ^ 0x5A);
  EEPROM.end();  // commits
  LOG("[wifi] router channel %u saved\n", ch);
}
#endif

uint8_t initialChannel() {
#if TRANSPORT == TRANSPORT_DUAL
  return loadSavedChannel();
#else
  return ESPNOW_CHANNEL;
#endif
}

void commonWifiSetup(uint8_t channel) {
  WiFi.persistent(false);
#if STATUS_AP_ENABLE && TRANSPORT != TRANSPORT_UDP
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(NODE_NAME, AP_PASSWORD, channel, 0, 2);
  LOG("[wifi] maintenance AP '%s', http://%s/\n", NODE_NAME, WiFi.softAPIP().toString().c_str());
#else
  WiFi.mode(WIFI_STA);
#endif
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.setOutputPower(20.5f);
  WiFi.hostname(NODE_NAME);
}

#if TRANSPORT == TRANSPORT_UDP
bool g_wasConnected = false;

void wifiLoop() {
  bool connected = wifiConnected();
  if (connected != g_wasConnected) {
    g_wasConnected = connected;
    if (connected) {
      LOG("[wifi] connected, IP %s, RSSI %d dBm, channel %d\n", WiFi.localIP().toString().c_str(), WiFi.RSSI(),
          WiFi.channel());
      udpRestart();
    } else {
      LOG("[wifi] disconnected\n");
      g_udpPeerKnown = false;
    }
  }
}

#elif TRANSPORT == TRANSPORT_DUAL
// The radio has a single channel. While connected to the router, ESP-NOW runs
// on the router channel. When the router is gone we must stop the station from
// scanning (that hops channels and breaks ESP-NOW): stay on the last router
// channel and only retry the router now and then.
enum class WifiState { Idle, Connecting, Connected };
WifiState g_wifi = WifiState::Idle;
uint32_t g_wifiStateMs = 0;
uint32_t g_lastAttemptMs = 0;
bool g_attempted = false;
uint8_t g_fallbackChannel = ESPNOW_CHANNEL;
uint32_t g_wifiAttempts = 0;

void wifiStartAttempt() {
  g_attempted = true;
  g_wifiAttempts++;
  g_lastAttemptMs = millis();
  g_wifiStateMs = g_lastAttemptMs;
  g_wifi = WifiState::Connecting;
  LOG("[wifi] connecting to '%s'\n", WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

void wifiGoIdle(const char* why) {
  WiFi.disconnect();
  wifi_set_channel(g_fallbackChannel);
  nowTrackChannel(g_fallbackChannel);
  g_udpPeerKnown = false;
  g_wifi = WifiState::Idle;
  g_wifiStateMs = millis();
  LOG("[wifi] %s -> ESP-NOW only on channel %u\n", why, g_fallbackChannel);
}

void wifiLoop() {
  switch (g_wifi) {
    case WifiState::Connecting:
      if (wifiConnected()) {
        g_wifi = WifiState::Connected;
        g_wifiStateMs = millis();
        g_fallbackChannel = WiFi.channel();
        nowTrackChannel(g_fallbackChannel);
        saveChannel(g_fallbackChannel);
        udpRestart();
        LOG("[wifi] connected, IP %s, RSSI %d dBm, channel %d\n", WiFi.localIP().toString().c_str(),
            WiFi.RSSI(), WiFi.channel());
      } else if ((uint32_t)(millis() - g_wifiStateMs) > WIFI_CONNECT_TIMEOUT_MS) {
        wifiGoIdle("router not found");
      }
      break;
    case WifiState::Connected:
      if (!wifiConnected()) {
        wifiGoIdle("router lost");
      } else if (WiFi.channel() != g_nowChannel) {  // router changed channel ("Auto")
        g_fallbackChannel = WiFi.channel();
        nowTrackChannel(g_fallbackChannel);
        saveChannel(g_fallbackChannel);
      }
      break;
    case WifiState::Idle: {
      const uint32_t interval = nowLinkHealthy() ? (uint32_t)WIFI_RETRY_HEALTHY_MS : (uint32_t)WIFI_RETRY_MS;
      if (!g_attempted || (interval > 0 && (uint32_t)(millis() - g_lastAttemptMs) >= interval)) {
        wifiStartAttempt();
      }
      break;
    }
  }
}
#endif

#define AP_MANAGED (TRANSPORT == TRANSPORT_DUAL && STATUS_AP_ENABLE && AP_AUTO_OFF)
#if AP_MANAGED
// The AP is only needed while the board cannot be reached through the router.
// If the partner was talking to our AP MAC, it re-learns our STA MAC from the
// next packet (nowLearnPeer), so the link heals by itself.
bool g_apOn = true;
uint32_t g_apGoodSinceMs = 0;  // 0 = condition not running
uint32_t g_apBadSinceMs = 0;

void apSet(bool on, const char* why) {
  if (on == g_apOn) {
    return;
  }
  g_apOn = on;
  if (on) {
    WiFi.softAP(NODE_NAME, AP_PASSWORD, g_nowChannel, 0, 2);  // back to AP+STA
    LOG("[wifi] maintenance AP on (%s), channel %u\n", why, g_nowChannel);
  } else {
    WiFi.softAPdisconnect(true);  // STA only, the router connection stays up
    LOG("[wifi] maintenance AP off (%s)\n", why);
  }
}

void apLoop() {
  const uint32_t now = millis();
  const bool routerUp = g_wifi == WifiState::Connected;
  if (routerUp && nowLinkHealthy()) {
    g_apBadSinceMs = 0;
    if (g_apGoodSinceMs == 0) {
      g_apGoodSinceMs = now | 1;
    }
    if (g_apOn && (uint32_t)(now - g_apGoodSinceMs) >= AP_OFF_AFTER_MS) {
      apSet(false, "router + peer OK");
    }
  } else {
    g_apGoodSinceMs = 0;
    if (g_apBadSinceMs == 0) {
      g_apBadSinceMs = now | 1;
    }
    if (!g_apOn) {
      if (!routerUp) {
        apSet(true, "router lost");
      } else if ((uint32_t)(now - g_apBadSinceMs) >= AP_ON_AFTER_MS) {
        apSet(true, "peer link lost");
      }
    }
  }
}
#endif

void checkPeerTimeouts() {
#if USE_NOW
  if (g_nowPeerKnown && !fresh(true, g_nowLastRxMs, PEER_TIMEOUT_MS)) {
    g_nowPeerKnown = false;
    LOG("[now] peer silent -> broadcast\n");
  }
#endif
#if USE_UDP
  if (g_udpPeerKnown && !fresh(true, g_udpLastRxMs, PEER_TIMEOUT_MS)) {
    g_udpPeerKnown = false;
    LOG("[udp] peer silent -> broadcast\n");
  }
#endif
}

}  // namespace

// ============================================================================
//  Public API
// ============================================================================
void begin() {
  g_boot = (uint8_t)(ESP.random() | 1);
  const uint8_t channel = initialChannel();
  (void)channel;
  commonWifiSetup(channel);

#if TRANSPORT == TRANSPORT_UDP
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  udpRestart();
  LOG("[wifi] UDP mode, connecting to '%s'\n", WIFI_SSID);
#else
  // Never let the station scan on its own for a saved network: that hops channels.
  wifi_station_set_auto_connect(false);
  WiFi.setAutoReconnect(false);
  WiFi.disconnect();
  wifi_set_channel(channel);
  g_nowChannel = channel;
#if TRANSPORT == TRANSPORT_DUAL
  g_fallbackChannel = channel;
#endif
  nowBegin();
#if USE_UDP
  udpRestart();
#endif
#endif
  LOG("[radio] %s, NET_ID 0x%02X\n", transportName(), NET_ID);
}

void loop() {
#if TRANSPORT != TRANSPORT_ESPNOW
  wifiLoop();
#endif
#if AP_MANAGED
  apLoop();
#endif
  checkPeerTimeouts();
}

bool send(proto::Type type, uint32_t key, const void* payload, uint16_t len, uint8_t flags, bool broadcast) {
  if (len > maxPayload()) {
    return false;
  }
  uint8_t buf[sizeof(proto::Header) + proto::MAX_PAYLOAD_ANY];
  size_t n = encode(buf, type, key, payload, len, flags);
  bool ok = false;
#if USE_NOW
  ok |= nowSend(buf, n, broadcast);
#endif
#if USE_UDP
  ok |= udpSend(buf, n, broadcast);
#endif
  return ok;
}

bool receive(Packet& out) {
#if USE_NOW
  if (nowReceive(out)) {
    return true;
  }
#endif
#if USE_UDP
  if (udpReceive(out)) {
    return true;
  }
#endif
  return false;
}

size_t maxPayload() {
#if USE_UDP
  return proto::MAX_PAYLOAD_ANY;  // in dual mode, too big for ESP-NOW goes over UDP only
#else
  return proto::ESPNOW_MAX_PACKET - sizeof(proto::Header);
#endif
}

bool peerKnown() {
  bool known = false;
#if USE_NOW
  known |= g_nowPeerKnown;
#endif
#if USE_UDP
  known |= g_udpPeerKnown;
#endif
  return known;
}

uint32_t msSinceLastRx() {
  return age(g_everRx, g_lastRxMs);
}

String peerDescription() {
  String s;
#if USE_NOW
  s += g_nowPeerKnown ? macToString(g_nowPeer) : String(F("-"));
#endif
#if TRANSPORT == TRANSPORT_DUAL
  s += F(" / ");
#endif
#if USE_UDP
  s += g_udpPeerKnown ? g_udpPeer.toString() : String(F("-"));
#endif
  return s;
}

int8_t rssi() {
#if USE_UDP
  return wifiConnected() ? (int8_t)WiFi.RSSI() : 0;
#else
  return 0;
#endif
}

uint32_t rxCount() {
  return g_rxCount;
}

uint32_t txFailures() {
  return g_txFail;
}

uint32_t rxDropped() {
  return g_rxDropped;
}

const char* transportName() {
#if TRANSPORT == TRANSPORT_ESPNOW
  return "ESP-NOW";
#elif TRANSPORT == TRANSPORT_UDP
  return "UDP/WiFi";
#else
  return "ESP-NOW + WiFi (dual)";
#endif
}

void statusRows(String& out) {
  row(out, F("transport"), transportName(),
      F("Cum vorbesc cele două plăci: ESP-NOW direct, UDP prin routerul de acasă, sau ambele (dual)."));
  row(out, F("NET_ID"), String(F("0x")) + String(NET_ID, HEX),
      F("Numărul perechii. Ambele plăci trebuie să aibă același, altfel își ignoră pachetele."));
  row(out, F("last packet from peer"), formatAge(msSinceLastRx()),
      F("De când a venit ultimul pachet de la cealaltă placă, pe orice cale. Verde = sub 3 s, legătura e vie."),
      fresh(g_everRx, g_lastRxMs, NOW_HEALTHY_MS));
#if USE_NOW
  row(out, F("ESP-NOW peer"), g_nowPeerAdded ? macToString(g_nowPeer) : String(F("none")),
      F("Adresa MAC a celeilalte plăci, învățată pe ESP-NOW. none = nu s-au auzit direct."), g_nowPeerKnown);
  row(out, F("ESP-NOW last rx / packets"),
      formatAge(age(g_nowEverRx, g_nowLastRxMs)) + F(" / ") + String(g_nowRx),
      F("De când a venit ultimul pachet ESP-NOW / câte pachete ESP-NOW au venit în total."), nowRxFresh());
  row(out, F("ESP-NOW channel"), String(g_nowChannel),
      F("Canalul WiFi pe care merge ESP-NOW. Trebuie să fie același pe ambele plăci."));
#endif
#if TRANSPORT == TRANSPORT_DUAL
  row(out, F("ESP-NOW both directions"), nowLinkHealthy() ? F("yes") : F("no"),
      F("yes = pachetele ESP-NOW ajung în ambele sensuri."), nowLinkHealthy());
#endif
#if USE_UDP
  if (wifiConnected()) {
    row(out, F("router WiFi"),
        String(F("connected, IP ")) + WiFi.localIP().toString() + F(", ") + String(WiFi.RSSI()) + F(" dBm, ch ") +
            String(WiFi.channel()),
        F("Conexiunea la routerul de acasă: IP-ul plăcii, semnalul (peste -70 dBm e bine) și canalul WiFi."), 1);
  } else {
    row(out, F("router WiFi"), F("not connected"),
        F("Placa nu e conectată la routerul de acasă: verifică numele și parola WiFi sau distanța."), 0);
  }
  row(out, F("UDP peer"), g_udpPeerKnown ? g_udpPeer.toString() : String(F("none")),
      F("IP-ul celeilalte plăci, învățat din pachetele UDP. none = nu s-a auzit încă prin router."),
      g_udpPeerKnown);
  row(out, F("UDP last rx / packets"), formatAge(age(g_udpEverRx, g_udpLastRxMs)) + F(" / ") + String(g_udpRx),
      F("De când a venit ultimul pachet prin router / câte pachete au venit în total pe calea asta."),
      fresh(g_udpEverRx, g_udpLastRxMs, NOW_HEALTHY_MS));
#endif
#if AP_MANAGED
  row(out, F("maintenance AP"), g_apOn ? String(F("on, SSID " NODE_NAME)) : String(F("off (router + peer OK)")),
      F("Rețeaua WiFi proprie a plăcii, pentru mentenanță. Se oprește singură cât merg routerul și legătura."));
#endif
#if TRANSPORT == TRANSPORT_DUAL
  row(out, F("router attempts / duplicates dropped"), String(g_wifiAttempts) + F(" / ") + String(g_duplicates),
      F("De câte ori a încercat să se conecteze la router / pachete venite pe ambele căi (a doua copie se "
        "aruncă)."));
#endif
  row(out, F("rx dropped / tx failures"), String(g_rxDropped) + F(" / ") + String(g_txFail),
      F("Pachete primite dar aruncate (coadă plină sau invalide) / pachete care nu s-au putut trimite. Ideal 0."));
}

}  // namespace radio
