#include "status_web.h"
#include "config.h"
#include "log.h"
#include "node.h"
#include "radio.h"

#if WEB_ENABLE
#include <ESP8266HTTPUpdateServer.h>
#include <ESP8266WebServer.h>
#if TRANSPORT != TRANSPORT_ESPNOW
#include <ESP8266mDNS.h>
#define MDNS_ENABLE 1  // http://meterbridge-inv.local/ and http://meterbridge-mtr.local/ on the home WiFi
#endif
#endif

#define STR_(x) #x
#define STR(x) STR_(x)

namespace status {

String formatAge(uint32_t ms) {
  if (ms == 0xFFFFFFFFu) {
    return F("never");
  }
  if (ms < 10000) {
    return String(ms) + F(" ms");
  }
  return String(ms / 1000) + F(" s");
}

void row(String& out, const __FlashStringHelper* name, const String& value, const __FlashStringHelper* desc, int good) {
  out += F("<tr><td>");
  out += name;
  out += good < 0 ? F("</td><td>") : (good ? F("</td><td class=ok>") : F("</td><td class=bad>"));
  out += value;
  out += F("</td><td class=d>");
  out += desc;
  out += F("</td></tr>");
}

void headerRow(String& out) {
  out += F("<tr><th>parametru</th><th>valoare</th><th>descriere</th></tr>");
}

namespace {
// CHINT DTSU666 register map (32-bit floats, 2 registers each).
const __FlashStringHelper* dtsuName(uint16_t reg) {
  switch (reg) {
    case 0x2000: return F("U L1-L2");
    case 0x2002: return F("U L2-L3");
    case 0x2004: return F("U L3-L1");
    case 0x2006: return F("U L1");
    case 0x2008: return F("U L2");
    case 0x200A: return F("U L3");
    case 0x200C: return F("I L1");
    case 0x200E: return F("I L2");
    case 0x2010: return F("I L3");
    case 0x2012: return F("P total");
    case 0x2014: return F("P L1");
    case 0x2016: return F("P L2");
    case 0x2018: return F("P L3");
    case 0x201A: return F("Q total");
    case 0x201C: return F("Q L1");
    case 0x201E: return F("Q L2");
    case 0x2020: return F("Q L3");
    case 0x202A: return F("PF total");
    case 0x202C: return F("PF L1");
    case 0x202E: return F("PF L2");
    case 0x2030: return F("PF L3");
    case 0x2044: return F("frecvența");
    case 0x101E: return F("energie import total");
    case 0x1020: return F("import L1");
    case 0x1022: return F("import L2");
    case 0x1024: return F("import L3");
    case 0x1026: return F("import net");
    case 0x1028: return F("energie export total");
    case 0x102A: return F("export L1");
    case 0x102C: return F("export L2");
    case 0x102E: return F("export L3");
    case 0x1030: return F("export net");
    default: return nullptr;
  }
}
}  // namespace

String registerDescription(uint8_t func, uint16_t start, uint16_t count) {
  if (count == 0) {
    return F("cererea nu s-a mai văzut de la repornire");
  }
  if (func != 3 && func != 4) {
    return String(F("funcția 0x")) + String(func, HEX) + F(" (nu e citire de registre)");
  }
  String names;
  uint16_t known = 0;
  for (uint32_t r = start; r < (uint32_t)start + count; r += 2) {
    const __FlashStringHelper* n = dtsuName((uint16_t)r);
    if (names.length()) {
      names += F(", ");
    }
    if (n) {
      names += n;
      known++;
    } else {
      char buf[8];
      snprintf(buf, sizeof(buf), "0x%04X", (unsigned)r);
      names += buf;
    }
  }
  return known ? names : String(F("registre necunoscute pentru DTSU666"));
}

void appendStatsTable(String& out, const char* title, const proto::NodeStats& s, bool valid, uint32_t ageMs) {
  out += F("<h3>");
  out += title;
  out += F("</h3>");
  if (!valid) {
    out += F("<p class=bad>no data</p>");
    return;
  }
  out += F("<table>");
  headerRow(out);
  const bool meter = s.role == proto::ROLE_METER;
  if (ageMs != 0xFFFFFFFFu) {
    row(out, F("report age"), formatAge(ageMs),
        F("Cât de vechi e acest raport, trimis de cealaltă placă o dată pe secundă."));
  }
  row(out, F("uptime"), String(s.uptimeS) + F(" s"), F("De cât timp rulează placa fără repornire."));
  row(out, F("RS485 frames ok"), String(s.busFrames),
      meter ? F("Răspunsuri corecte primite de la contor pe firul RS485.")
            : F("Cereri corecte primite de la invertor pe firul RS485."));
  row(out, F("RS485 CRC errors"), String(s.busCrcErrors),
      F("Cadre stricate pe firul RS485 (suma de control greșită): zgomot, lipsa rezistorului de 120 Ω, "
        "GND nelegat sau fire A/B prea lungi. Ideal aproape de 0."));
  if (meter) {
    row(out, F("meter timeouts"), String(s.busTimeouts),
        F("De câte ori contorul nu a răspuns în " STR(METER_RESPONSE_TIMEOUT_MS) " ms. Aici intră și cererile "
          "broadcast sau de scriere ale invertorului, la care contorul nu răspunde niciodată."));
  } else {
    row(out, F("live wait timeouts"), String(s.busTimeouts),
        F("Cereri fără valoare proaspătă în cache la care răspunsul nu a venit în " STR(SYNC_WAIT_MS)
          " ms: invertorul a rămas fără răspuns la acea întrebare."));
  }
  if (!meter) {
    row(out, F("answered from cache"), String(s.cacheHits),
        F("Cereri la care s-a răspuns imediat cu ultima valoare citită de la contor (mai nouă de "
          STR(CACHE_MAX_AGE_MS) " ms)."));
    row(out, F("live waits"), String(s.cacheMisses),
        F("Cereri fără valoare proaspătă în cache (sau scrieri / broadcast): s-a așteptat răspunsul direct "
          "de la contor."));
    row(out, F("cache entries"), String(s.entries),
        F("Câte răspunsuri diferite ține minte, adică câte tipuri de întrebări pune invertorul."));
  } else {
    row(out, F("learned requests"), String(s.entries),
        F("Câte cereri diferite a învățat de la invertor; le repetă singură la contor ca valorile să fie mereu "
          "proaspete."));
    row(out, F("last good meter answer"), formatAge(s.lastOkAgeMs),
        F("De când a venit ultimul răspuns corect de la contor. Ar trebui să fie sub o secundă."));
  }
  row(out, F("radio packets rx"), String(s.radioRx), F("Pachete primite de la cealaltă placă, în total."));
  row(out, F("radio tx failures"), String(s.radioTxFail),
      F("Pachete care nu s-au putut trimite către cealaltă placă. Ideal 0."));
  if (s.rssi != 0) {
    row(out, F("WiFi RSSI"), String(s.rssi) + F(" dBm"),
        F("Puterea semnalului WiFi: -30 excelent, -67 bun, -75 slab, sub -80 se pierd pachete."));
  }
  out += F("</table>");
}

void appendStatsJson(String& out, const char* name, const proto::NodeStats& s, bool valid) {
  out += F(",\"");
  out += name;
  out += F("\":");
  if (!valid) {
    out += F("null");
    return;
  }
  out += F("{\"uptime\":");
  out += s.uptimeS;
  out += F(",\"busFrames\":");
  out += s.busFrames;
  out += F(",\"busCrcErrors\":");
  out += s.busCrcErrors;
  out += F(",\"busTimeouts\":");
  out += s.busTimeouts;
  out += F(",\"cacheHits\":");
  out += s.cacheHits;
  out += F(",\"cacheMisses\":");
  out += s.cacheMisses;
  out += F(",\"radioRx\":");
  out += s.radioRx;
  out += F(",\"radioTxFail\":");
  out += s.radioTxFail;
  out += F(",\"entries\":");
  out += s.entries;
  out += F(",\"rssi\":");
  out += s.rssi;
  out += F(",\"lastOkAgeMs\":");
  out += s.lastOkAgeMs;
  out += F("}");
}

}  // namespace status

namespace web {

#if WEB_ENABLE

namespace {
ESP8266WebServer g_server(80);
ESP8266HTTPUpdateServer g_updater;
uint32_t g_restartAtMs = 0;  // != 0: restart once the reply has gone out

void handleRoot() {
  String out;
  out.reserve(12000);
  out += F(
      "<!doctype html><html><head><meta charset=utf-8>"
      "<meta name=viewport content='width=device-width,initial-scale=1'>"
      "<meta http-equiv=refresh content=2><title>" NODE_NAME
      "</title><style>"
      "body{font-family:sans-serif;margin:12px;max-width:1000px}"
      "table{border-collapse:collapse;margin-bottom:8px}td,th{border:1px solid #bbb;padding:3px 8px;text-align:left}"
      "th{background:#eee}td.d{color:#555;font-size:13px}"
      ".ok{color:#080;font-weight:bold}.bad{color:#c00;font-weight:bold}small{color:#666}"
      "</style></head><body><h2>" NODE_NAME "</h2><small>firmware " FW_VERSION "</small>");

  out += F("<h3>Radio link</h3><table>");
  status::headerRow(out);
  radio::statusRows(out);
  status::row(out, F("free heap"), String(ESP.getFreeHeap()) + F(" bytes"),
              F("Memorie RAM liberă pe ESP. Dacă scade continuu de la o zi la alta, e o scurgere de memorie."));
  out += F("</table>");

  node::statusHtml(out);

  out += F("<p><a href=/json>JSON</a> &middot; <a href=/update>firmware update</a></p>"
           "<form method=post action=/restart onsubmit=\"return confirm('Restart " NODE_NAME "?')\">"
           "<button>Restart</button></form></body></html>");
  g_server.send(200, F("text/html"), out);
}

// Same user / password as /update. The board is back in a few seconds.
void handleRestart() {
  if (!g_server.authenticate(OTA_USER, OTA_PASSWORD)) {
    return g_server.requestAuthentication();
  }
  g_server.send(200, F("text/html"),
                F("<!doctype html><meta charset=utf-8><meta http-equiv=refresh content='8;url=/'>"
                  "<p>Restarting " NODE_NAME "...</p>"));
  LOG("[web] restart requested from the status page\n");
  g_restartAtMs = millis() | 1;
}

void handleJson() {
  String out;
  out.reserve(1024);
  out += F("{\"node\":\"" NODE_NAME "\",\"fw\":\"" FW_VERSION "\",\"peerKnown\":");
  out += radio::peerKnown() ? F("true") : F("false");
  out += F(",\"msSinceLastRx\":");
  out += radio::msSinceLastRx();
  node::statusJson(out);
  out += F("}");
  g_server.send(200, F("application/json"), out);
}
}  // namespace

void begin() {
  g_server.on("/", handleRoot);
  g_server.on("/json", handleJson);
  g_server.on("/restart", HTTP_POST, handleRestart);
  g_updater.setup(&g_server, "/update", OTA_USER, OTA_PASSWORD);
  g_server.begin();
  LOG("[web] status page on port 80, firmware upload at /update\n");
#ifdef MDNS_ENABLE
  // LEAmDNS follows the station interface by itself: it answers once the router connection is up.
  if (MDNS.begin(NODE_NAME)) {
    MDNS.addService("http", "tcp", 80);
    LOG("[web] mDNS name http://%s.local/\n", NODE_NAME);
  } else {
    LOG("[web] mDNS start failed\n");
  }
#endif
}

void loop() {
  g_server.handleClient();
  if (g_restartAtMs != 0 && (uint32_t)(millis() - g_restartAtMs) > 500) {
    ESP.restart();
  }
#ifdef MDNS_ENABLE
  MDNS.update();
#endif
}

#else

void begin() {}
void loop() {}

#endif

}  // namespace web
