#pragma once
#include <Arduino.h>
#include "protocol.h"

namespace mb {

constexpr size_t MAX_FRAME = proto::MAX_MODBUS_FRAME;

uint16_t crc16(const uint8_t* data, size_t len);
// true when len >= 4 and the last two bytes are a correct Modbus CRC
bool frameValid(const uint8_t* frame, size_t len);
uint32_t fnv1a(const uint8_t* data, size_t len);
// Read functions (1,2,3,4) can be answered from cache; everything else is forwarded live.
bool isCacheableRead(uint8_t functionCode);

// Half-duplex RS485 on UART0 with a MAX485 (DE and /RE tied together).
// Frames are delimited by the Modbus 3.5 character silence.
class Rs485Port {
 public:
  void begin(uint32_t baud, SerialConfig config, int dePin);

  // Call often. Returns true once when a complete frame has been received;
  // frame()/length() stay valid until the next poll() or send().
  bool poll();
  const uint8_t* frame() const { return buf_; }
  uint16_t length() const { return len_; }

  // A frame is currently being received (bytes seen, silence not reached yet).
  bool receiving() const { return !ready_ && len_ > 0; }

  // Blocking transmit (DE high, write, wait until the last bit left, DE low).
  void send(const uint8_t* data, uint16_t len);

  uint32_t frameGapUs() const { return gapUs_; }

 private:
  uint8_t buf_[MAX_FRAME + 4];
  uint16_t len_ = 0;
  bool overflow_ = false;
  bool ready_ = false;
  uint32_t lastByteUs_ = 0;
  uint32_t gapUs_ = 4000;
  int de_ = -1;
};

}  // namespace mb
