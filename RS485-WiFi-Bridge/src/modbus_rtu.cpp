#include "modbus_rtu.h"
#include "config.h"

namespace mb {

uint16_t crc16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int b = 0; b < 8; b++) {
      crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : (crc >> 1);
    }
  }
  return crc;
}

bool frameValid(const uint8_t* frame, size_t len) {
  if (len < 4) {
    return false;
  }
  uint16_t crc = crc16(frame, len - 2);
  return frame[len - 2] == (crc & 0xFF) && frame[len - 1] == (crc >> 8);
}

uint32_t fnv1a(const uint8_t* data, size_t len) {
  uint32_t h = 2166136261u;
  for (size_t i = 0; i < len; i++) {
    h ^= data[i];
    h *= 16777619u;
  }
  return h;
}

bool isCacheableRead(uint8_t functionCode) {
  return functionCode >= 1 && functionCode <= 4;
}

void Rs485Port::begin(uint32_t baud, SerialConfig config, int dePin) {
  de_ = dePin;
  pinMode(de_, OUTPUT);
  digitalWrite(de_, LOW);  // receive

  Serial.setRxBufferSize(512);
  Serial.begin(baud, config);
  Serial.setDebugOutput(false);

  // Worst case 11 bits per character (start + 8 data + parity + stop).
  uint32_t charUs = (11UL * 1000000UL) / baud;
  gapUs_ = (baud > 19200) ? 1750 : (charUs * 7) / 2;

  while (Serial.available()) {
    Serial.read();
  }
  len_ = 0;
  ready_ = false;
}

bool Rs485Port::poll() {
  if (ready_) {  // previous frame consumed
    ready_ = false;
    len_ = 0;
    overflow_ = false;
  }

  // Read everything first, then look at the silence: if loop() was blocked
  // for a while the bytes are waiting in the buffer and must not be split.
  while (Serial.available() > 0) {
    int c = Serial.read();
    if (c < 0) {
      break;
    }
    if (len_ < sizeof(buf_)) {
      buf_[len_++] = static_cast<uint8_t>(c);
    } else {
      overflow_ = true;
    }
    lastByteUs_ = micros();
  }

  if (len_ > 0 && (uint32_t)(micros() - lastByteUs_) >= gapUs_) {
    if (overflow_ || len_ > MAX_FRAME) {
      len_ = 0;
      overflow_ = false;
      return false;
    }
    ready_ = true;
    return true;
  }
  return false;
}

void Rs485Port::send(const uint8_t* data, uint16_t len) {
  digitalWrite(de_, HIGH);
  Serial.write(data, len);
  Serial.flush();  // ESP8266 core: waits for the FIFO to drain + one character time
  delayMicroseconds(RS485_TX_TAIL_US);
  digitalWrite(de_, LOW);

  // /RE is tied to DE, so nothing should have been received; drop any glitch.
  while (Serial.available() > 0) {
    Serial.read();
  }
  len_ = 0;
  ready_ = false;
  overflow_ = false;
  lastByteUs_ = micros();
}

}  // namespace mb
