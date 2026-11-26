#include "status_web.h"
#include "config.h"
#include "log.h"
#include "node.h"
#include "radio.h"

#if WEB_ENABLE
#include <ESP8266HTTPUpdateServer.h>
#include <ESP8266WebServer.h>
#endif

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

void appendStatsTable(String& out, const char* title, const proto::NodeStats& s, bool valid, uint32_t ageMs) {
  out += F("<h3>");
  out += title;
  out += F("</h3>");
  if (!valid) {
    out += F("<p class=bad>no data</p>");
    return;
  }
  out += F("<table>");
  auto row = [&out](const __FlashStringHelper* k, const String& v) {
    out += F("<tr><td>");
    out += k;
    out += F("</td><td>");
    out += v;
    out += F("</td></tr>");
  };
  if (ageMs != 0xFFFFFFFFu) {
    row(F("report age"), formatAge(ageMs));
  }
  row(F("uptime"), String(s.uptimeS) + F(" s"));
  row(F("RS485 frames ok"), String(s.busFrames));
  row(F("RS485 CRC errors"), String(s.busCrcErrors));
  row(s.role == proto::ROLE_METER ? F("meter timeouts") : F("live wait timeouts"), String(s.busTimeouts));
  if (s.role == proto::ROLE_INVERTER) {
    row(F("answered from cache"), String(s.cacheHits));
    row(F("live waits"), String(s.cacheMisses));
    row(F("cache entries"), String(s.entries));
  } else {
    row(F("learned requests"), String(s.entries));
    row(F("last good meter answer"), formatAge(s.lastOkAgeMs));
  }
  row(F("radio packets rx"), String(s.radioRx));
  row(F("radio tx failures"), String(s.radioTxFail));
  if (s.rssi != 0) {
    row(F("WiFi RSSI"), String(s.rssi) + F(" dBm"));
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

void handleRoot() {
  String out;
  out.reserve(4096);
  out += F(
      "<!doctype html><html><head><meta charset=utf-8>"
      "<meta name=viewport content='width=device-width,initial-scale=1'>"
      "<meta http-equiv=refresh content=2><title>" NODE_NAME
      "</title><style>"
      "body{font-family:sans-serif;margin:12px;max-width:720px}"
      "table{border-collapse:collapse;margin-bottom:8px}td,th{border:1px solid #bbb;padding:3px 8px;text-align:left}"
      ".ok{color:#080;font-weight:bold}.bad{color:#c00;font-weight:bold}small{color:#666}"
      "</style></head><body><h2>" NODE_NAME "</h2><small>firmware " FW_VERSION "</small>");

  out += F("<h3>Radio link</h3><table>");
  radio::statusRows(out);
  out += F("<tr><td>free heap</td><td>");
  out += ESP.getFreeHeap();
  out += F(" bytes</td></tr></table>");

  node::statusHtml(out);

  out += F("<p><a href=/json>JSON</a> &middot; <a href=/update>firmware update</a></p></body></html>");
  g_server.send(200, F("text/html"), out);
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
  g_updater.setup(&g_server, "/update", OTA_USER, OTA_PASSWORD);
  g_server.begin();
  LOG("[web] status page on port 80, firmware upload at /update\n");
}

void loop() {
  g_server.handleClient();
}

#else

void begin() {}
void loop() {}

#endif

}  // namespace web
