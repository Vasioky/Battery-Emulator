#pragma once
#include <stdint.h>

// METER_REVERSED: the grid cables enter the DTSU666 from the load side, so the
// meter counts import as export. These helpers turn a register block around
// before it goes to the inverter. No Arduino dependency: testable on a PC.
//
//  - P, Q, PF: the sign is flipped (float, the high word comes first)
//  - energy:   import <-> export are swapped (0x101E..0x1027 <-> 0x1028..0x1031)
//  - U, I, frequency and everything else stay as they are
namespace metersign {

constexpr uint16_t ENERGY_START = 0x101E;  // ImpEp, A, B, C, net, ExpEp, A, B, C, net
constexpr uint16_t ENERGY_COUNT = 20;
constexpr uint16_t ENERGY_HALF = ENERGY_COUNT / 2;

inline bool isSigned(uint16_t reg) {
  return (reg >= 0x2012 && reg <= 0x2021) || (reg >= 0x202A && reg <= 0x2031);
}

inline bool isEnergy(uint16_t reg) {
  return reg >= ENERGY_START && reg < ENERGY_START + ENERGY_COUNT;
}

inline bool touchesEnergy(uint16_t start, uint16_t count) {
  for (uint16_t k = 0; k < count; k++) {
    if (isEnergy(start + k)) {
      return true;
    }
  }
  return false;
}

// data: count registers (big endian) read from start. energy: the last raw
// ENERGY_COUNT registers from ENERGY_START, or nullptr to leave energy alone.
inline void reverse(uint8_t* data, uint16_t start, uint16_t count, const uint8_t* energy) {
  for (uint16_t k = 0; k < count; k++) {
    const uint16_t reg = start + k;
    uint8_t* w = data + k * 2;
    if (isSigned(reg)) {
      if ((reg & 1) == 0 && (w[0] & 0x7F || w[1])) {  // high word, and not 0.0
        w[0] ^= 0x80;
      }
    } else if (energy && isEnergy(reg)) {
      const uint16_t from = (reg - ENERGY_START + ENERGY_HALF) % ENERGY_COUNT;
      w[0] = energy[from * 2];
      w[1] = energy[from * 2 + 1];
    }
  }
}

}  // namespace metersign
