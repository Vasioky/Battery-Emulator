#pragma once
#include <Arduino.h>
#include "protocol.h"

// Link between the two nodes. ESP-NOW, UDP or both, selected by TRANSPORT in config.h.
// Packets go to the learned peer (unicast) or to broadcast until the peer is known.
namespace radio {

struct Packet {
  proto::Header hdr;
  uint8_t payload[proto::MAX_PAYLOAD_ANY];
};

void begin();
void loop();

// Returns false if the packet could not be queued (too large, no WiFi, ...).
bool send(proto::Type type, uint32_t key, const void* payload, uint16_t len, uint8_t flags = 0,
          bool broadcast = false);

// Pops the next valid packet from the peer. Returns false when none is waiting.
bool receive(Packet& out);

size_t maxPayload();
bool peerKnown();
uint32_t msSinceLastRx();  // 0xFFFFFFFF if nothing received yet
String peerDescription();
int8_t rssi();
uint32_t rxCount();
uint32_t txFailures();
uint32_t rxDropped();
const char* transportName();
// Appends <tr> rows describing the link(s) for the status page.
void statusRows(String& out);

}  // namespace radio
