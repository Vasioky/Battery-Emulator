#pragma once
#include <Arduino.h>
#include "protocol.h"

// Implemented once per role (node_inverter.cpp / node_meter.cpp).
namespace node {
void setup();
void loop();
// Appends role specific HTML rows/tables to the status page.
void statusHtml(String& out);
// Appends role specific JSON members (without surrounding braces, leading comma included).
void statusJson(String& out);
}  // namespace node

// Shared helpers for the status page.
namespace status {
String formatAge(uint32_t ms);
void appendStatsTable(String& out, const char* title, const proto::NodeStats& s, bool valid, uint32_t ageMs);
void appendStatsJson(String& out, const char* name, const proto::NodeStats& s, bool valid);
}  // namespace status
