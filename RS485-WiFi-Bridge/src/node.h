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
// One table row: name, value, description. good: -1 = plain, 0 = red, 1 = green value.
void row(String& out, const __FlashStringHelper* name, const String& value, const __FlashStringHelper* desc,
         int good = -1);
// Header row for the name / value / description tables.
void headerRow(String& out);
// Human readable list of the DTSU666 registers a read request covers ("P L1, P L2, P L3").
String registerDescription(uint8_t func, uint16_t start, uint16_t count);
void appendStatsTable(String& out, const char* title, const proto::NodeStats& s, bool valid, uint32_t ageMs);
void appendStatsJson(String& out, const char* name, const proto::NodeStats& s, bool valid);
}  // namespace status
