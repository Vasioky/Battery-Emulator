// RS485 <-> WiFi bridge: Deye hybrid inverter  <->  CHINT DTSU666 meter
//
//   [Deye "Meter" RJ45]--RS485--[ESP-01 + MAX485]  ~~ WiFi ~~  [ESP-01 + MAX485]--RS485--[DTSU666 24/25]
//                                 inverter_side                    meter_side
//
// See README.md for wiring, configuration and commissioning.

#include <Arduino.h>
#include "config.h"
#include "log.h"
#include "node.h"
#include "radio.h"
#include "status_web.h"

void setup() {
  LOG_BEGIN();
  LOG("\n\n%s firmware %s\n", NODE_NAME, FW_VERSION);
  node::setup();  // RS485 first so DE goes low as early as possible
  radio::begin();
  web::begin();
}

void loop() {
  radio::loop();
  node::loop();
  web::loop();
}
