#pragma once
#include <stddef.h>
#include <stdint.h>

// Packets exchanged between the two bridge nodes (ESP-NOW or UDP).
namespace proto {

constexpr uint8_t MAGIC0 = 'M';
constexpr uint8_t MAGIC1 = 'B';
constexpr uint8_t VERSION = 1;

enum Role : uint8_t { ROLE_INVERTER = 1, ROLE_METER = 2 };

enum Type : uint8_t {
  REQ = 1,    // inverter side -> meter side: Modbus request frame (with CRC)
  RSP = 2,    // meter side -> inverter side: Modbus response frame (with CRC)
  HELLO = 3,  // both: NodeStats, broadcast every HELLO_INTERVAL_MS
};

enum Flags : uint8_t {
  FLAG_URGENT = 0x01,   // REQ: inverter is waiting right now, poll it first
  FLAG_NOCACHE = 0x02,  // RSP: answer to a write / one-shot request, do not cache
  FLAG_NOW_RX_OK = 0x04,  // set by the radio layer: sender currently receives us fine over ESP-NOW
};

struct __attribute__((packed)) Header {
  uint8_t magic0;
  uint8_t magic1;
  uint8_t version;
  uint8_t netId;
  uint8_t role;  // sender role
  uint8_t type;
  uint8_t flags;
  uint8_t boot;  // random per boot, used with seq to drop duplicates (dual mode)
  uint16_t seq;
  uint32_t key;  // FNV-1a hash of the Modbus request frame
  uint16_t len;  // payload length
};
static_assert(sizeof(Header) == 16, "header size");

constexpr size_t MAX_MODBUS_FRAME = 256;
constexpr size_t ESPNOW_MAX_PACKET = 250;
constexpr size_t MAX_PAYLOAD_ANY = MAX_MODBUS_FRAME;

struct __attribute__((packed)) NodeStats {
  uint8_t role;
  uint32_t uptimeS;
  uint32_t busFrames;     // valid Modbus frames received on the RS485 side
  uint32_t busCrcErrors;  // broken frames on the RS485 side
  uint32_t busTimeouts;   // meter side: meter did not answer; inverter side: live wait expired
  uint32_t cacheHits;     // inverter side: answered from cache
  uint32_t cacheMisses;   // inverter side: had to wait for a live answer
  uint32_t radioRx;
  uint32_t radioTxFail;
  uint16_t entries;  // cache entries (inverter side) / learned requests (meter side)
  int8_t rssi;       // UDP mode only, 0 otherwise
  uint32_t lastOkAgeMs;  // meter side: ms since last good meter answer (0xFFFFFFFF = never)
};

}  // namespace proto
