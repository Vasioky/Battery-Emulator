// Nissan LEAF battery simulator, for an Arduino Nano, an STM32 Blue Pill or an ESP32.
//
// Pretends to be the LBC (battery controller) of a LEAF pack on CAN, so a Battery-Emulator set up for
// "Nissan LEAF battery" can be tested on the bench without a real pack. Connect CAN-H to CAN-H and
// CAN-L to CAN-L between the two boards, then open the serial monitor at 115200 baud and type "help".
// See README.md next to this file for the wiring.

// ---- CAN hardware -----------------------------------------------------------------------------
// 1: an MCP2515 module on SPI. Needs the ACAN2515 library by Pierre Molinaro (Arduino IDE:
//    Tools > Manage Libraries, search ACAN2515). Always used on an Arduino Nano or an STM32.
// 0: an ESP32's built-in CAN controller with a 3.3 V transceiver: LilyGo T-CAN485, Stark CMR, or a
//    DevKit with an SN65HVD230 module.
#ifndef USE_MCP2515
#define USE_MCP2515 1
#endif
// -----------------------------------------------------------------------------------------------

#if !defined(ARDUINO_ARCH_ESP32)
#undef USE_MCP2515
#define USE_MCP2515 1  //Only the ESP32 has a CAN controller of its own
#endif

#include <Arduino.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>
#include "LeafBatterySimulator.h"

#if USE_MCP2515
#include <ACAN2515.h>
#include <SPI.h>

#if defined(ARDUINO_ARCH_ESP32)
// ESP32 DevKit: the same pins the Battery-Emulator's DevKit build uses for its MCP2515 add-on
const uint8_t MCP2515_SCK_PIN = 22;   // to SCK on the module
const uint8_t MCP2515_MOSI_PIN = 21;  // to SI
const uint8_t MCP2515_MISO_PIN = 19;  // to SO
const uint8_t MCP2515_CS_PIN = 18;    // to CS
const uint8_t MCP2515_INT_PIN = 23;   // to INT
const uint8_t MCP2515_CS2_PIN = 5;    // CS of an optional second module, for the can2 test
static const char MCP2515_CS2_NAME[] = "GPIO 5";
static SPIClass& can_spi = SPI;
#elif defined(ARDUINO_ARCH_STM32)
// Blue Pill (STM32F103): SPI2, whose pins are 5 V tolerant, so the 5 V module connects directly.
// SPI1 (PA5-PA7) is not 5 V tolerant.
const uint32_t MCP2515_SCK_PIN = PB13;   // to SCK on the module
const uint32_t MCP2515_MISO_PIN = PB14;  // to SO
const uint32_t MCP2515_MOSI_PIN = PB15;  // to SI
const uint32_t MCP2515_CS_PIN = PB12;    // to CS
const uint32_t MCP2515_INT_PIN = PA8;    // to INT
const uint32_t MCP2515_CS2_PIN = PB11;   // CS of an optional second module, for the can2 test
static const char MCP2515_CS2_NAME[] = "PB11";
static SPIClass can_spi(MCP2515_MOSI_PIN, MCP2515_MISO_PIN, MCP2515_SCK_PIN);
#else
// Arduino Nano / Uno: SCK, SI and SO are fixed on D13, D11 and D12 (the hardware SPI pins)
const uint8_t MCP2515_CS_PIN = 10;  // to CS
const uint8_t MCP2515_INT_PIN = 2;  // to INT, must be an interrupt pin (D2 or D3)
const uint8_t MCP2515_CS2_PIN = 9;  // CS of an optional second module, for the can2 test
static const char MCP2515_CS2_NAME[] = "D9";
const uint8_t MCP2515_MISO_PIN = MISO;
static SPIClass& can_spi = SPI;
#endif
// The crystal on the module, printed on its metal can: 8000000 (most blue modules) or 16000000.
// 0 measures it at startup. Can also be set from the build flags.
#ifndef MCP2515_QUARTZ_HZ
#define MCP2515_QUARTZ_HZ 0UL
#endif
#else
#include "driver/twai.h"

// LilyGo T-CAN485: TX 27, RX 26, transceiver enable 23 (driven low), 5 V boost 16 (high)
// Stark CMR:       TX 27, RX 26, set CAN_SE_PIN and BOOST_EN_PIN to -1
// ESP32 DevKit with an SN65HVD230 module: TX 27, RX 26 (as the Battery-Emulator DevKit build), and -1
// for the enable pins
const int CAN_TX_PIN = 27;
const int CAN_RX_PIN = 26;
const int CAN_SE_PIN = 23;
const int BOOST_EN_PIN = 16;
#endif

static uint32_t tx_failures = 0;
static bool can_ok = false;

struct BusStatus {
  const __FlashStringHelper* state;
  uint32_t tx_errors;
  uint32_t rx_errors;
  uint32_t queued;
};

// ---- Printing ---------------------------------------------------------------------------------
// Plain Serial.print rather than printf, which the AVR core does not have, and its sprintf cannot
// format floats

static void print_signed(float value, uint8_t digits) {
  if (value >= 0.0f) {
    Serial.print('+');
  }
  Serial.print(value, digits);
}

static void print_hex(uint32_t value, uint8_t digits) {
  for (int8_t shift = (int8_t)((digits - 1) * 4); shift >= 0; shift -= 4) {
    Serial.print("0123456789ABCDEF"[(value >> shift) & 0x0F]);
  }
}

// Defined on every platform: the Arduino IDE generates a prototype for each function whatever #if it
// sits in, and an unmatched one is a warning
static int free_ram() {
#if defined(ARDUINO_ARCH_AVR)
  extern int __heap_start, *__brkval;
  int top;
  return (int)&top - (__brkval == 0 ? (int)&__heap_start : (int)__brkval);
#else
  return -1;
#endif
}

// ---- CAN driver: MCP2515 ----------------------------------------------------------------------
#if USE_MCP2515

static ACAN2515 can2515(MCP2515_CS_PIN, can_spi, MCP2515_INT_PIN);
static uint32_t quartz_hz = 0;
static uint32_t probe_us = 0;  // Duration of the startup probe frame, shown by regs
static volatile uint32_t int_events = 0;  // Calls of the INT handler, to show whether the wire works

// The crystal probe talks to the chip directly, without the library, so no interrupt handler is left
// behind. Plain functions rather than a namespace: the Arduino IDE inserts its generated prototypes
// ahead of the first function, which would put them inside the namespace.
static const SPISettings probe_spi(1000000, MSBFIRST, SPI_MODE0);

// The chip the probe functions talk to: the main module, or the second one during the can2 test
static uint32_t probe_cs = MCP2515_CS_PIN;

static void probe_command(const uint8_t* bytes, uint8_t len, uint8_t* reply) {
#if !defined(ARDUINO_ARCH_ESP32)
  //Keep the INT handler from starting an SPI exchange in the middle of this one. On the ESP32 the
  //SPI transaction lock keeps the ACAN2515 task out instead.
  noInterrupts();
#endif
  can_spi.beginTransaction(probe_spi);
  digitalWrite(probe_cs, LOW);
  for (uint8_t i = 0; i < len; i++) {
    uint8_t in = can_spi.transfer(bytes[i]);
    if (reply) {
      reply[i] = in;
    }
  }
  digitalWrite(probe_cs, HIGH);
  can_spi.endTransaction();
#if !defined(ARDUINO_ARCH_ESP32)
  interrupts();
#endif
}

static void probe_write(uint8_t reg, uint8_t value) {
  const uint8_t bytes[3] = {0x02, reg, value};
  probe_command(bytes, 3, nullptr);
}

static uint8_t probe_read(uint8_t reg) {
  const uint8_t bytes[3] = {0x03, reg, 0x00};
  uint8_t reply[3];
  probe_command(bytes, 3, reply);
  return reply[2];
}

static void probe_reset() {
  const uint8_t bytes[1] = {0xC0};
  probe_command(bytes, 1, nullptr);
  delay(5);
}

// Returns 0 if no MCP2515 answers. Otherwise sends one frame in loopback at 7813 bit/s, as an
// 8 MHz crystal would give, and times it: about 16.6 ms at 8 MHz, half that at 16 MHz. The same
// method the firmware's own MCP2515 driver uses.
static uint32_t probe_quartz() {
  pinMode(probe_cs, OUTPUT);
  digitalWrite(probe_cs, HIGH);
  probe_reset();
  uint8_t canstat = probe_read(0x0E);
  if ((canstat & 0xE0) != 0x80) {  //CANSTAT: a freshly reset chip is in configuration mode
    //What came back says which part of the wiring to look at
    Serial.print(F("MCP2515 did not answer: read 0x"));
    print_hex(canstat, 2);
    Serial.println(F(" where 0x80 was expected."));
    if (canstat == 0xFF) {
      Serial.println(F("  SO always high: no 5 V on the module, SO not on the MISO pin, or CS not on the CS pin"));
    } else if (canstat == 0x00) {
      Serial.println(F("  SO always low: SO shorted to GND, or the module has no power"));
    } else {
      Serial.println(F("  Garbled reply: SI and SCK swapped, a loose wire, or wires too long"));
    }
    return 0;
  }
  probe_write(0x2A, 0x1F);  //CNF1: BRP 32 -> 8 us time quantum at 8 MHz
  probe_write(0x29, 0xAA);  //CNF2: phase segment 1 of 6, propagation 3
  probe_write(0x28, 0x05);  //CNF3: phase segment 2 of 6, 16 quanta per bit in all
  probe_write(0x60, 0x60);  //RXB0CTRL: accept every frame
  probe_write(0x2C, 0x00);  //CANINTF: clear flags
  //An extended frame with 8 bytes of 0x55, which needs no stuff bits, so its length is known
  const uint32_t id = 0x12345678;
  probe_write(0x31, (uint8_t)(id >> 21));
  probe_write(0x32, (uint8_t)((((id >> 18) & 0x07) << 5) | 0x08 | ((id >> 16) & 0x03)));
  probe_write(0x33, (uint8_t)(id >> 8));
  probe_write(0x34, (uint8_t)id);
  probe_write(0x35, 8);
  for (uint8_t i = 0; i < 8; i++) {
    probe_write(0x36 + i, 0x55);
  }
  probe_write(0x0F, 0x40);  //CANCTRL: loopback mode
  uint32_t wait = millis();
  while ((probe_read(0x0E) & 0xE0) != 0x40) {
    if (millis() - wait > 50) {
      return 0;
    }
  }
  const uint8_t request_to_send[1] = {0x81};
  uint32_t start = micros();
  probe_command(request_to_send, 1, nullptr);
  while (!(probe_read(0x2C) & 0x01)) {  //RX0IF
    if (micros() - start > 100000) {
      probe_reset();
      return 0;
    }
  }
  uint32_t elapsed_us = micros() - start;
  probe_us = elapsed_us;
  probe_reset();
  Serial.print(F("MCP2515 found, probe frame took "));
  Serial.print(elapsed_us);
  Serial.println(F(" us"));
  return (elapsed_us < 12000) ? 16000000UL : 8000000UL;
}

// Reads a line once with the internal pull-down and once with the pull-up: 'F' if it follows them,
// so nothing is driving it, 'H' or 'L' if something holds it high or low.
static char line_state(uint32_t pin) {
#if defined(INPUT_PULLDOWN)
  pinMode(pin, INPUT_PULLDOWN);
  delay(2);
  bool with_pulldown = digitalRead(pin);
#else
  bool with_pulldown = true;  //No pull-down on an AVR, so only a line held low can be told apart
#endif
  pinMode(pin, INPUT_PULLUP);
  delay(2);
  bool with_pullup = digitalRead(pin);
  if (with_pulldown && with_pullup) {
    return 'H';
  }
  if (!with_pulldown && !with_pullup) {
    return 'L';
  }
  return with_pullup ? 'F' : '?';
}

// Checks the module's power and its INT and SO lines without SPI, using the pin pulls. A powered
// MCP2515 drives INT high while no interrupt is pending, and leaves SO free while CS is high.
static void pin_check() {
  if (can_ok) {
    Serial.println(F("CAN is running, the pin check would interrupt it"));
    return;
  }
  can_spi.end();  //Hands the SPI pins back for the test; "can" starts SPI again
  pinMode(MCP2515_CS_PIN, OUTPUT);
  digitalWrite(MCP2515_CS_PIN, HIGH);
  delay(5);

  char intr = line_state(MCP2515_INT_PIN);
  Serial.print(F("INT: "));
  if (intr == 'H') {
    Serial.println(F("held high -> the module has power and the INT wire is connected"));
  } else if (intr == 'F') {
    Serial.println(F("floating -> the INT wire does not reach the module"));
  } else {
    Serial.println(F("held low -> the module has NO power (or INT is shorted to GND)"));
  }

  char so = line_state(MCP2515_MISO_PIN);
  Serial.print(F("SO with CS released: "));
  if (so == 'F') {
    Serial.println(F("free -> as expected"));
  } else if (so == 'L') {
    Serial.println(F("held low -> the module has NO power (or SO is shorted to GND)"));
  } else {
    Serial.println(F("held high -> the chip is driving SO although CS is released: check the CS wire"));
  }
  pinMode(MCP2515_INT_PIN, INPUT);
  pinMode(MCP2515_MISO_PIN, INPUT);
}

// Reads the controller's own registers, to show why frames are not leaving.
static void reg_dump() {
  if (!can_ok) {
    Serial.println(F("CAN is not running, use can first"));
    return;
  }
  static const uint8_t regs[] = {0x0E, 0x0F, 0x2D, 0x1C, 0x1D, 0x2B, 0x2C, 0x30, 0x40, 0x50};
  static const char names[] = "CANSTAT\0CANCTRL\0EFLG\0TEC\0REC\0CANINTE\0CANINTF\0TXB0CTRL\0TXB1CTRL\0TXB2CTRL\0";
  uint8_t value[sizeof(regs)];
  const char* name = names;
  for (uint8_t i = 0; i < sizeof(regs); i++) {
    value[i] = probe_read(regs[i]);
    Serial.print(name);
    Serial.print(F(" 0x"));
    print_hex(value[i], 2);
    if (i % 4 == 3) {
      Serial.println();
    } else {
      Serial.print(F("  "));
    }
    name += strlen(name) + 1;
  }
  Serial.println();
  //Bit timing as the chip really holds it: the library writes it at 10 MHz SPI, where long wires
  //can corrupt bits, while these reads go at 1 MHz
  uint8_t cnf1 = probe_read(0x2A);
  uint8_t cnf2 = probe_read(0x29);
  uint8_t cnf3 = probe_read(0x28);
  uint8_t quanta = 1 + (cnf2 & 0x07) + 1 + ((cnf2 >> 3) & 0x07) + 1 + (cnf3 & 0x07) + 1;
  uint32_t rate = quartz_hz / (2UL * ((cnf1 & 0x3F) + 1) * quanta);
  Serial.print(F("CNF1 0x"));
  print_hex(cnf1, 2);
  Serial.print(F("  CNF2 0x"));
  print_hex(cnf2, 2);
  Serial.print(F("  CNF3 0x"));
  print_hex(cnf3, 2);
  Serial.print(F("  -> "));
  Serial.print(rate);
  Serial.print(F(" bit/s, "));
  Serial.print(quanta);
  Serial.println(F(" quanta per bit"));
  Serial.print(F("Startup probe frame: "));
  Serial.print(probe_us);
  Serial.println(F(" us (about 16600 with an 8 MHz crystal, 8300 with 16 MHz)"));
  if (rate != 500000UL) {
    Serial.println(F("-> Wrong bit rate: the settings reached the chip corrupted"));
  }

  uint8_t mode = value[0] >> 5;
  uint8_t tec = value[3];
  uint8_t txb0 = value[7];
  if (mode != 0) {
    Serial.print(F("-> Not in normal mode (mode "));
    Serial.print(mode);
    Serial.println(F("), the controller cannot send"));
  } else if (!(txb0 & 0x08)) {
    Serial.println(F("-> No frame waiting in the controller: it sends normally"));
  } else if (txb0 & 0x10) {
    Serial.println(F("-> Bus error while sending: the transceiver does not reach the bus."));
    Serial.println(F("   Check 5 V on the module VCC, and the CAN H / CAN L wires"));
  } else if (txb0 & 0x20) {
    Serial.println(F("-> Lost arbitration: another node keeps sending a higher-priority frame"));
  } else if (tec >= 128) {
    Serial.println(F("-> Nobody acknowledges the frames: the other board is off, CAN H/L are not"));
    Serial.println(F("   connected, or it runs at another bit rate"));
  } else if (tec == 0) {
    Serial.println(F("-> The frame is waiting for the bus to go idle, so the controller sees the bus"));
    Serial.println(F("   held dominant: CAN H and L swapped or shorted, or the transceiver has no 5 V"));
  } else {
    Serial.println(F("-> Errors while sending, the controller keeps retrying"));
  }
}

// Sets 500 kbit/s through CNF1-3, for either crystal.
static void probe_bitrate(uint32_t hz) {
  probe_write(0x2A, 0x00);                        //CNF1: no prescaler
  probe_write(0x29, hz == 16000000UL ? 0xF0 : 0x90);  //CNF2: phase 1 and propagation
  probe_write(0x28, hz == 16000000UL ? 0x86 : 0x02);  //CNF3: phase 2
}

// Tests a second module on CS2 by itself: starts it at 500 kbit/s, sends one frame and reports what
// happened, then resets it so it leaves the bus. Wiring its CAN H/L to the main module's tests both
// against each other, with no Battery-Emulator needed.
static void second_module_test() {
  Serial.print(F("Second module, CS on "));
  Serial.println(MCP2515_CS2_NAME);
  probe_cs = MCP2515_CS2_PIN;
  uint32_t hz = probe_quartz();
  if (hz == 0) {
    probe_cs = MCP2515_CS_PIN;
    return;
  }
  if (MCP2515_QUARTZ_HZ) {
    hz = MCP2515_QUARTZ_HZ;
  }
  Serial.print(F("  crystal "));
  Serial.print(hz / 1000000UL);
  Serial.println(F(" MHz"));
  probe_bitrate(hz);
  probe_write(0x60, 0x60);  //RXB0CTRL and RXB1CTRL: accept every frame
  probe_write(0x70, 0x60);
  probe_write(0x2C, 0x00);  //CANINTF: clear flags
  probe_write(0x31, 0x123 >> 3);  //Standard frame 0x123, one byte 0xA5
  probe_write(0x32, (0x123 & 0x07) << 5);
  probe_write(0x35, 1);
  probe_write(0x36, 0xA5);
  probe_write(0x0F, 0x00);  //CANCTRL: normal mode
  uint32_t wait = millis();
  while ((probe_read(0x0E) & 0xE0) != 0x00) {
    if (millis() - wait > 50) {
      Serial.println(F("-> It would not enter normal mode"));
      probe_reset();
      probe_cs = MCP2515_CS_PIN;
      return;
    }
  }
  probe_write(0x30, 0x08);  //TXB0CTRL: request to send
  delay(300);
  uint8_t txb0 = probe_read(0x30);
  uint8_t tec = probe_read(0x1C);
  uint8_t rec = probe_read(0x1D);
  uint8_t eflg = probe_read(0x2D);
  uint8_t intf = probe_read(0x2C);
  uint16_t rx_id = ((uint16_t)probe_read(0x61) << 3) | (probe_read(0x62) >> 5);
  probe_reset();  //Leave the bus again
  probe_cs = MCP2515_CS_PIN;

  Serial.print(F("  TXB0CTRL 0x"));
  print_hex(txb0, 2);
  Serial.print(F("  TEC "));
  Serial.print(tec);
  Serial.print(F("  REC "));
  Serial.print(rec);
  Serial.print(F("  EFLG 0x"));
  print_hex(eflg, 2);
  Serial.print(F("  CANINTF 0x"));
  print_hex(intf, 2);
  Serial.println();
  if (!(txb0 & 0x08)) {
    Serial.println(F("-> Its frame went out and another node acknowledged it: the bus works"));
  } else if (txb0 & 0x10) {
    Serial.println(F("-> Bus error while sending: its transceiver does not reach the bus"));
  } else if (tec >= 128) {
    Serial.println(F("-> It sends, but nobody acknowledged: its transceiver works, and no other"));
    Serial.println(F("   working node is connected to its CAN H/L"));
  } else if (tec == 0) {
    Serial.println(F("-> It sees the bus held dominant as well: transceiver without 5 V, or CAN H/L shorted"));
  } else {
    Serial.println(F("-> Errors while sending"));
  }
  if (intf & 0x03) {
    Serial.print(F("-> It received frames, the last with id 0x"));
    print_hex(rx_id, 3);
    Serial.println();
  }
}

static bool can_begin() {
  //A second module's CS must never float low, or that chip answers on SO at the same time
  pinMode(MCP2515_CS2_PIN, OUTPUT);
  digitalWrite(MCP2515_CS2_PIN, HIGH);
#if defined(ARDUINO_ARCH_ESP32)
  SPI.begin(MCP2515_SCK_PIN, MCP2515_MISO_PIN, MCP2515_MOSI_PIN, MCP2515_CS_PIN);
#else
  can_spi.begin();
#endif
  uint32_t detected = probe_quartz();
  if (detected == 0) {
    Serial.println(F("No MCP2515 answering on SPI: check SCK/SI/SO/CS wiring, power and ground"));
    return false;
  }
  quartz_hz = MCP2515_QUARTZ_HZ ? MCP2515_QUARTZ_HZ : detected;
  Serial.print(F("MCP2515 crystal: "));
  Serial.print(quartz_hz / 1000000UL);
  Serial.println(MCP2515_QUARTZ_HZ ? F(" MHz (set in the sketch)") : F(" MHz (measured)"));

  ACAN2515Settings settings(quartz_hz, 500UL * 1000UL);  //LEAF EV-CAN
  settings.mRequestedMode = ACAN2515Settings::NormalMode;
#if !defined(ARDUINO_ARCH_AVR)
  settings.mReceiveBufferSize = 64;
  settings.mTransmitBuffer0Size = 64;  //Every frame goes through buffer 0, which keeps them in order
#else
  //Each queued frame costs 16 bytes of the Nano's 2 KB RAM
  settings.mReceiveBufferSize = 16;
  settings.mTransmitBuffer0Size = 12;
#endif
  settings.mTransmitBuffer1Size = 0;
  settings.mTransmitBuffer2Size = 0;
  uint16_t error = can2515.begin(settings, [] {
    int_events = int_events + 1;
    can2515.isr();
  });
  if (error != 0) {
    Serial.print(F("MCP2515 start failed, ACAN2515 error 0x"));
    print_hex(error, 4);
    Serial.println();
    return false;
  }
  return true;
}

static void send_frame(const LeafSimFrame& frame, void*) {
  CANMessage message;
  message.id = frame.id;
  message.len = frame.dlc;
  memcpy(message.data, frame.data, 8);
  if (!can2515.tryToSend(message)) {
    tx_failures++;  //Buffer full: with nothing acknowledging on the bus, frames are dropped
  }
}

static bool can_receive(LeafSimFrame& frame) {
  CANMessage message;
  while (can2515.receive(message)) {
    if (message.ext || message.rtr) {
      continue;
    }
    frame.id = message.id;
    frame.dlc = message.len;
    memset(frame.data, 0, 8);
    memcpy(frame.data, message.data, (message.len > 8) ? 8 : message.len);
    return true;
  }
  return false;
}

static BusStatus can_status() {
  BusStatus status;
  uint8_t flags = can2515.errorFlagRegister();  //EFLG
  status.state = (flags & 0x20) ? F("BUS OFF") : ((flags & 0x18) ? F("error passive") : F("running"));
  status.tx_errors = can2515.transmitErrorCounter();
  status.rx_errors = can2515.receiveErrorCounter();
  status.queued = can2515.transmitBufferCount(0);
  return status;
}

static void can_maintain(uint32_t now) {
  //The MCP2515 leaves bus-off by itself once the bus has been quiet long enough.
#if !defined(ARDUINO_ARCH_ESP32)
  //Service the chip every millisecond as well as on INT. Without this, a broken INT wire stops
  //transmission after the first frame and reception entirely. It also covers the STM32F1 core, which
  //only has edge interrupts where ACAN2515 asks for a level one: an event that lands while the
  //handler is finishing keeps INT low with no new edge.
  static uint32_t last_poll = 0;
  if (now != last_poll || digitalRead(MCP2515_INT_PIN) == LOW) {
    last_poll = now;
    can2515.poll();
  }
#else
  (void)now;
#endif
}

static void print_can_hardware() {
  Serial.print(F("MCP2515, "));
  Serial.print(quartz_hz / 1000000UL);
  Serial.print(F(" MHz crystal, INT interrupts "));
  Serial.print(int_events);
}

// ---- CAN driver: built-in TWAI (ESP32 only) ---------------------------------------------------
#else

static uint32_t bus_off_count = 0;

static bool can_begin() {
  if (CAN_SE_PIN >= 0) {
    pinMode(CAN_SE_PIN, OUTPUT);
    digitalWrite(CAN_SE_PIN, LOW);  //Transceiver out of standby
  }
  if (BOOST_EN_PIN >= 0) {
    pinMode(BOOST_EN_PIN, OUTPUT);
    digitalWrite(BOOST_EN_PIN, HIGH);
  }

  twai_general_config_t general =
      TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
  general.tx_queue_len = 64;  //A health block answered to a block-size-0 tester is 48 frames
  general.rx_queue_len = 64;
  twai_timing_config_t timing = TWAI_TIMING_CONFIG_500KBITS();  //LEAF EV-CAN
  twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&general, &timing, &filter) != ESP_OK || twai_start() != ESP_OK) {
    Serial.println(F("CAN driver failed to start, check the pin configuration at the top of the sketch"));
    return false;
  }
  return true;
}

static void send_frame(const LeafSimFrame& frame, void*) {
  twai_message_t message = {};
  message.identifier = frame.id;
  message.data_length_code = frame.dlc;
  memcpy(message.data, frame.data, 8);
  //Short timeout: with nothing on the bus to acknowledge, the queue fills and frames are dropped
  //rather than stalling the serial console
  if (twai_transmit(&message, pdMS_TO_TICKS(2)) != ESP_OK) {
    tx_failures++;
  }
}

static bool can_receive(LeafSimFrame& frame) {
  twai_message_t message;
  while (twai_receive(&message, 0) == ESP_OK) {
    if (message.extd || message.rtr) {
      continue;
    }
    frame.id = message.identifier;
    frame.dlc = message.data_length_code;
    memset(frame.data, 0, 8);
    memcpy(frame.data, message.data, (message.data_length_code > 8) ? 8 : message.data_length_code);
    return true;
  }
  return false;
}

static BusStatus can_status() {
  BusStatus status = {F("stopped"), 0, 0, 0};
  twai_status_info_t bus;
  if (twai_get_status_info(&bus) == ESP_OK) {
    switch (bus.state) {
      case TWAI_STATE_RUNNING:
        status.state = F("running");
        break;
      case TWAI_STATE_BUS_OFF:
        status.state = F("BUS OFF");
        break;
      case TWAI_STATE_RECOVERING:
        status.state = F("recovering");
        break;
      default:
        break;
    }
    status.tx_errors = bus.tx_error_counter;
    status.rx_errors = bus.rx_error_counter;
    status.queued = bus.msgs_to_tx;
  }
  return status;
}

static void can_maintain(uint32_t now) {
  static uint32_t last_check = 0;
  if (now - last_check < 100) {
    return;
  }
  last_check = now;
  twai_status_info_t bus;
  if (twai_get_status_info(&bus) != ESP_OK) {
    return;
  }
  if (bus.state == TWAI_STATE_BUS_OFF) {
    bus_off_count++;
    twai_initiate_recovery();
  } else if (bus.state == TWAI_STATE_STOPPED) {
    twai_start();  //Recovery finished
  }
}

static void pin_check() {
  Serial.println(F("The pin check is for an MCP2515 module"));
}

static void reg_dump() {
  Serial.println(F("The register dump is for an MCP2515 module"));
}

static void second_module_test() {
  Serial.println(F("The second module test is for MCP2515 modules"));
}

static void print_can_hardware() {
  Serial.print(F("built-in, bus-offs "));
  Serial.print(bus_off_count);
}

#endif
// -----------------------------------------------------------------------------------------------

static LeafBatterySimulator sim(send_frame, nullptr);
static uint32_t watch_interval_ms = 0;
static uint32_t last_watch_ms = 0;
static char line[64];
static uint8_t line_len = 0;

static const __FlashStringHelper* generation_name(LeafBatterySimulator::Generation generation) {
  switch (generation) {
    case LeafBatterySimulator::ZE0:
      return F("ZE0");
    case LeafBatterySimulator::AZE0:
      return F("AZE0");
    default:
      return F("ZE1");
  }
}

static const __FlashStringHelper* balancing_name(LeafBatterySimulator::BalancingMode mode) {
  switch (mode) {
    case LeafBatterySimulator::BALANCING_ACTIVE:
      return F("active");
    case LeafBatterySimulator::BALANCING_HOLDING:
      return F("holding");
    default:
      return F("off");
  }
}

static const __FlashStringHelper* on_off(bool value) {
  return value ? F("ON") : F("off");
}

static void cell_range(uint16_t& low, uint16_t& high) {
  low = 0xFFFF;
  high = 0;
  for (uint8_t i = 0; i < LeafBatterySimulator::CELL_COUNT; i++) {
    uint16_t mV = sim.cell_mV(i);
    low = (mV < low) ? mV : low;
    high = (mV > high) ? mV : high;
  }
}

static BusStatus bus_status() {
  if (!can_ok) {
    BusStatus none = {F("not started"), 0, 0, 0};
    return none;
  }
  return can_status();
}

static void print_help() {
  Serial.println(F("Commands:"));
  Serial.println(F("  status                     full state"));
  Serial.println(F("  can                        retry starting the CAN controller (wiring check)"));
  Serial.println(F("  pins                       check the module's power, INT and SO lines"));
  Serial.println(F("  regs                       MCP2515 registers, and why frames are not leaving"));
  Serial.println(F("  can2                       test a second MCP2515 module on its own CS pin"));
  Serial.println(F("  watch <s>                  one-line summary every s seconds, 0 = off"));
  Serial.println(F("  pack <24|24a|30|40|62>     24 = ZE0, 24a = AZE0 24 kWh, 30 = AZE0, 40/62 = ZE1"));
  Serial.println(F("  soc <0-100>                state of charge in %"));
  Serial.println(F("  current <A>                + charges, - discharges; SOC follows unless held"));
  Serial.println(F("  hold <on|off>              freeze SOC whatever the current"));
  Serial.println(F("  temp <C> [spread]          pack temperature, spread between min and max sensor"));
  Serial.println(F("  soh <pct> [published]      real SOH, and what the LBC reports (default the same)"));
  Serial.println(F("  cell <1-96> <mV>           offset of one cell from the rest, e.g. cell 17 -150"));
  Serial.println(F("  spread <mV>                re-randomise all cell offsets within +/- mV"));
  Serial.println(F("  rint <mOhm>                resistance per series cell"));
  Serial.println(F("  12v <V>                    12 V battery voltage as the LBC measures it"));
  Serial.println(F("  insulation <kOhm>          HV isolation resistance"));
  Serial.println(F("  failsafe <0-7>             0 normal, 4 caution lamp, 5-7 caution + stop requests"));
  Serial.println(F("  relaycut <0-3>             ask for the contactors to open"));
  Serial.println(F("  interlock <on|off>         HVIL closed or open"));
  Serial.println(F("  balance <off|active|hold>  balancing shunt behaviour"));
  Serial.println(F("  silent <on|off>            stop transmitting, as an LBC that lost power"));
  Serial.println(F("  badcrc <on|off>            corrupt the CRC of 0x1DB/0x1DC/0x55B"));
  Serial.println(F("  seckey <ok|reject>         outcome of the degradation reset key check"));
  Serial.println(F("  dtc list | clear | add <hex> [status]   e.g. dtc add C10000 (U1000)"));
  Serial.println(F("  defaults                   restore all defaults, the pack is kept"));
}

static void print_summary() {
  uint16_t low, high;
  cell_range(low, high);
  BusStatus bus = bus_status();
  Serial.print(generation_name(sim.generation()));
  Serial.print(' ');
  Serial.print(sim.pack_kWh());
  Serial.print(F("kWh SOC "));
  Serial.print(sim.soc_pct, 1);
  Serial.print(F("% "));
  Serial.print(sim.pack_voltage_V(), 1);
  Serial.print(F("V "));
  print_signed(sim.current_A, 1);
  Serial.print(F("A cells "));
  Serial.print(low);
  Serial.print('-');
  Serial.print(high);
  Serial.print(F("mV "));
  Serial.print(sim.temperature_C, 0);
  Serial.print(F("C SOH "));
  Serial.print(sim.soh_pct, 0);
  Serial.print('/');
  Serial.print(sim.published_soh_pct, 0);
  Serial.print(F(" GIDs "));
  Serial.print(sim.gids());
  Serial.print(F(" | rx "));
  Serial.print(sim.stats.frames_received);
  Serial.print(F(" vcm "));
  Serial.print(sim.stats.vcm_frames);
  Serial.print(F(" polls "));
  Serial.print(sim.stats.group_requests);
  Serial.print(F(" | bus "));
  Serial.print(bus.state);
  Serial.print(F(" tec "));
  Serial.println(bus.tx_errors);
}

static void print_status() {
  uint16_t low, high;
  cell_range(low, high);
  Serial.print(F("Pack        "));
  Serial.print(generation_name(sim.generation()));
  Serial.print(' ');
  Serial.print(sim.pack_kWh());
  Serial.print(F(" kWh, max GIDs "));
  Serial.print(sim.max_gids());
  Serial.print(F(", capacity "));
  Serial.print(sim.capacity_Ah(), 1);
  Serial.println(F(" Ah"));

  Serial.print(F("SOC         "));
  Serial.print(sim.soc_pct, 2);
  Serial.print(sim.hold_soc ? F(" % (held)") : F(" %"));
  Serial.print(F(", GIDs "));
  Serial.println(sim.gids());

  Serial.print(F("Voltage     "));
  Serial.print(sim.pack_voltage_V(), 1);
  Serial.print(F(" V, cells "));
  Serial.print(low);
  Serial.print('-');
  Serial.print(high);
  Serial.print(F(" mV (dev "));
  Serial.print(high - low);
  Serial.print(F(" mV), "));
  Serial.print(sim.cell_resistance_mOhm, 2);
  Serial.println(F(" mOhm/cell"));

  Serial.print(F("Current     "));
  print_signed(sim.current_A, 1);
  Serial.print(F(" A ("));
  print_signed(sim.current_A * sim.pack_voltage_V() / 1000.0f, 2);
  Serial.println(F(" kW)"));

  Serial.print(F("Limits      discharge "));
  Serial.print(sim.discharge_limit_kW(), 2);
  Serial.print(F(" kW, charge "));
  Serial.print(sim.charge_limit_kW(), 2);
  Serial.println(F(" kW"));

  Serial.print(F("Temperature "));
  Serial.print(sim.temperature_C, 1);
  Serial.print(F(" C, spread "));
  Serial.print(sim.temperature_spread_C, 1);
  Serial.println(F(" C"));

  Serial.print(F("SOH         real "));
  Serial.print(sim.soh_pct, 1);
  Serial.print(F(" %, published "));
  Serial.print(sim.published_soh_pct, 1);
  Serial.println(F(" %"));

  Serial.print(F("12V         "));
  Serial.print(sim.vbat_V, 2);
  Serial.print(F(" V, insulation "));
  Serial.print(sim.insulation_kOhm);
  Serial.println(F(" kOhm"));

  Serial.print(F("Flags       failsafe "));
  Serial.print(sim.failsafe_status);
  Serial.print(F(", relaycut "));
  Serial.print(sim.relay_cut_request);
  Serial.print(F(", interlock "));
  Serial.print(sim.interlock ? F("closed") : F("OPEN"));
  Serial.print(F(", full "));
  Serial.print(sim.full() ? F("yes") : F("no"));
  Serial.print(F(", empty "));
  Serial.println(sim.empty() ? F("yes") : F("no"));

  Serial.print(F("Faults      silent "));
  Serial.print(on_off(sim.silent));
  Serial.print(F(", bad CRC "));
  Serial.print(on_off(sim.corrupt_crc));
  Serial.print(F(", security key "));
  Serial.print(sim.reject_security_key ? F("REJECT") : F("ok"));
  Serial.print(F(", balancing "));
  Serial.print(balancing_name(sim.balancing));
  Serial.print(F(", DTCs "));
  Serial.println(sim.dtc_count);

  BusStatus bus = bus_status();
  Serial.print(F("CAN         "));
  print_can_hardware();
  Serial.print(F(", "));
  Serial.print(bus.state);
  Serial.print(F(", tx errors "));
  Serial.print(bus.tx_errors);
  Serial.print(F(", rx errors "));
  Serial.print(bus.rx_errors);
  Serial.print(F(", queued "));
  Serial.print(bus.queued);
  Serial.print(F(", send failures "));
  Serial.println(tx_failures);

  Serial.print(F("Traffic     sent "));
  Serial.print(sim.stats.frames_sent);
  Serial.print(F(", received "));
  Serial.print(sim.stats.frames_received);
  Serial.print(F(", from VCM "));
  Serial.print(sim.stats.vcm_frames);
  Serial.print(F(", diag requests "));
  Serial.print(sim.stats.diag_requests);
  Serial.print(F(", group polls "));
  Serial.print(sim.stats.group_requests);
  Serial.print(F(" (last 0x"));
  print_hex(sim.stats.last_group, 2);
  Serial.println(')');

  Serial.print(F("            DTC reads "));
  Serial.print(sim.stats.dtc_reads);
  Serial.print(F(", DTC clears "));
  Serial.print(sim.stats.dtc_clears);
  Serial.print(F(", SOH resets "));
  Serial.println(sim.stats.soh_resets);

  if (free_ram() >= 0) {  //Only measured where RAM is scarce enough to matter
    Serial.print(F("Memory      "));
    Serial.print(free_ram());
    Serial.println(F(" bytes free"));
  }

  if (!can_ok) {
    Serial.println(F("  -> The CAN controller did not start, see the messages printed at boot."));
  } else if (bus.tx_errors > 96) {
    Serial.println(F("  -> Nothing is acknowledging our frames: check CAN-H/CAN-L wiring, termination,"));
    Serial.println(F("     and that the Battery-Emulator is powered and set to Nissan LEAF."));
  } else if (sim.stats.vcm_frames == 0 && millis() > 5000) {
    Serial.println(F("  -> No frames from the Battery-Emulator yet: check its battery type and CAN interface."));
  }
}

static void print_dtcs() {
  for (uint8_t i = 0; i < sim.dtc_count; i++) {
    Serial.print(F("  "));
    print_hex(sim.dtc_code[i], 6);
    Serial.print(F(" status "));
    print_hex(sim.dtc_status[i], 2);
    Serial.println();
  }
  Serial.print(sim.dtc_count);
  Serial.println(F(" DTC(s)"));
}

static bool parse_on_off(const char* arg, bool& out) {
  if (!arg) {
    return false;
  }
  if (!strcmp(arg, "on") || !strcmp(arg, "1") || !strcmp(arg, "true")) {
    out = true;
    return true;
  }
  if (!strcmp(arg, "off") || !strcmp(arg, "0") || !strcmp(arg, "false")) {
    out = false;
    return true;
  }
  return false;
}

static void handle_command(char* text) {
  for (char* p = text; *p; p++) {
    *p = (char)tolower((unsigned char)*p);
  }
  char* cmd = strtok(text, " \t");
  if (!cmd) {
    return;
  }
  char* a1 = strtok(nullptr, " \t");
  char* a2 = strtok(nullptr, " \t");
  bool flag;

  if (!strcmp(cmd, "help") || !strcmp(cmd, "?")) {
    print_help();
    return;
  } else if (!strcmp(cmd, "status")) {
    print_status();
    return;
  } else if (!strcmp(cmd, "pins")) {
    pin_check();
    return;
  } else if (!strcmp(cmd, "regs")) {
    reg_dump();
    return;
  } else if (!strcmp(cmd, "can2")) {
    second_module_test();
    return;
  } else if (!strcmp(cmd, "can")) {
    //Retry the CAN controller without a reset, for checking the wiring
    if (can_ok) {
      Serial.println(F("CAN is already running"));
    } else {
      can_ok = can_begin();
      Serial.println(can_ok ? F("CAN started") : F("CAN still not started"));
    }
    return;
  } else if (!strcmp(cmd, "watch") && a1) {
    watch_interval_ms = (uint32_t)(atof(a1) * 1000.0f);
  } else if (!strcmp(cmd, "pack") && a1) {
    bool ok = false;
    if (!strcmp(a1, "24") || !strcmp(a1, "ze0")) {
      ok = sim.set_pack(LeafBatterySimulator::ZE0, 24);
    } else if (!strcmp(a1, "24a")) {
      ok = sim.set_pack(LeafBatterySimulator::AZE0, 24);
    } else if (!strcmp(a1, "30") || !strcmp(a1, "aze0")) {
      ok = sim.set_pack(LeafBatterySimulator::AZE0, 30);
    } else if (!strcmp(a1, "40") || !strcmp(a1, "ze1")) {
      ok = sim.set_pack(LeafBatterySimulator::ZE1, 40);
    } else if (!strcmp(a1, "62")) {
      ok = sim.set_pack(LeafBatterySimulator::ZE1, 62);
    }
    if (!ok) {
      Serial.println(F("Unknown pack, use 24, 24a, 30, 40 or 62"));
      return;
    }
    Serial.println(F("Note: the Battery-Emulator only detects a newer generation, never an older one."));
    Serial.println(F("      Reboot it after switching to an older pack."));
  } else if (!strcmp(cmd, "soc") && a1) {
    sim.soc_pct = constrain((float)atof(a1), 0.0f, 100.0f);
  } else if (!strcmp(cmd, "current") && a1) {
    sim.current_A = constrain((float)atof(a1), -500.0f, 500.0f);
  } else if (!strcmp(cmd, "hold") && parse_on_off(a1, flag)) {
    sim.hold_soc = flag;
  } else if (!strcmp(cmd, "temp") && a1) {
    sim.temperature_C = constrain((float)atof(a1), -15.0f, 80.0f);
    if (a2) {
      sim.temperature_spread_C = constrain((float)atof(a2), 0.0f, 30.0f);
    }
  } else if (!strcmp(cmd, "soh") && a1) {
    sim.soh_pct = constrain((float)atof(a1), 1.0f, 100.0f);
    sim.published_soh_pct = a2 ? constrain((float)atof(a2), 1.0f, 100.0f) : sim.soh_pct;
  } else if (!strcmp(cmd, "cell") && a1 && a2) {
    int index = atoi(a1);
    if (index < 1 || index > LeafBatterySimulator::CELL_COUNT) {
      Serial.println(F("Cell number is 1-96"));
      return;
    }
    sim.cell_offset_mV[index - 1] = (int16_t)constrain(atoi(a2), -2000, 2000);
  } else if (!strcmp(cmd, "spread") && a1) {
    sim.randomise_cells((uint16_t)constrain(atoi(a1), 0, 500));
  } else if (!strcmp(cmd, "rint") && a1) {
    sim.cell_resistance_mOhm = constrain((float)atof(a1), 0.0f, 50.0f);
  } else if (!strcmp(cmd, "12v") && a1) {
    sim.vbat_V = constrain((float)atof(a1), 0.0f, 20.0f);
  } else if (!strcmp(cmd, "insulation") && a1) {
    sim.insulation_kOhm = (uint16_t)constrain(atol(a1), 0L, 65535L);
  } else if (!strcmp(cmd, "failsafe") && a1) {
    sim.failsafe_status = (uint8_t)constrain(atoi(a1), 0, 7);
  } else if (!strcmp(cmd, "relaycut") && a1) {
    sim.relay_cut_request = (uint8_t)constrain(atoi(a1), 0, 3);
  } else if (!strcmp(cmd, "interlock") && parse_on_off(a1, flag)) {
    sim.interlock = flag;
  } else if (!strcmp(cmd, "balance") && a1) {
    if (!strcmp(a1, "active")) {
      sim.balancing = LeafBatterySimulator::BALANCING_ACTIVE;
    } else if (!strcmp(a1, "hold") || !strcmp(a1, "holding")) {
      sim.balancing = LeafBatterySimulator::BALANCING_HOLDING;
    } else {
      sim.balancing = LeafBatterySimulator::BALANCING_OFF;
    }
  } else if (!strcmp(cmd, "silent") && parse_on_off(a1, flag)) {
    sim.silent = flag;
  } else if (!strcmp(cmd, "badcrc") && parse_on_off(a1, flag)) {
    sim.corrupt_crc = flag;
  } else if (!strcmp(cmd, "seckey") && a1) {
    sim.reject_security_key = !strcmp(a1, "reject");
  } else if (!strcmp(cmd, "dtc") && a1) {
    if (!strcmp(a1, "clear")) {
      sim.dtc_count = 0;
    } else if (!strcmp(a1, "add") && a2) {
      char* a3 = strtok(nullptr, " \t");
      uint8_t status = a3 ? (uint8_t)strtoul(a3, nullptr, 16) : 0x0B;
      if (!sim.add_dtc(strtoul(a2, nullptr, 16), status)) {
        Serial.println(F("DTC list full"));
        return;
      }
    }
    print_dtcs();
    return;
  } else if (!strcmp(cmd, "defaults")) {
    sim.restore_defaults();
  } else {
    Serial.println(F("Unknown command or missing value, type help"));
    return;
  }
  print_summary();
}

static void read_serial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (line_len > 0) {
        line[line_len] = '\0';
        handle_command(line);
        line_len = 0;
      }
    } else if (line_len < sizeof(line) - 1) {
      line[line_len++] = c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);

  Serial.println();
  Serial.println(F("Nissan LEAF battery simulator - 500 kbit/s"));
  can_ok = can_begin();
  Serial.println(F("Type help for the commands"));
  print_summary();
}

void loop() {
  uint32_t now = millis();

  if (can_ok) {
    LeafSimFrame frame;
    while (can_receive(frame)) {
      sim.handle_frame(frame);
    }
    sim.update(now);
    can_maintain(now);
  }
  read_serial();

  if (watch_interval_ms > 0 && now - last_watch_ms >= watch_interval_ms) {
    last_watch_ms = now;
    print_summary();
  }
}
