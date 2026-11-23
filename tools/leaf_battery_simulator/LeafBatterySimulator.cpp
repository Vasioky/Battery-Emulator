#include "LeafBatterySimulator.h"

#include <math.h>
#include <string.h>

namespace {

// Open circuit voltage of one LEAF cell against state of charge, every 10 %.
const uint16_t OCV_MV[11] = {3300, 3550, 3640, 3700, 3745, 3790, 3840, 3905, 3985, 4065, 4130};

// Same figure the firmware driver uses to turn GIDs into energy.
const uint16_t WH_PER_GID = 77;

// Copy of Temp_fromRAW_to_F() in NISSAN-LEAF-BATTERY.cpp, in tenths of a degree F. Kept identical,
// odd breakpoints included, so the raw values sent decode to exactly the temperature asked for.
int32_t raw_to_F10(uint16_t temperature) {
  if (temperature == 1021) {
    return 10;
  } else if (temperature == 65535) {
    return 718;
  } else if (temperature >= 589) {
    return static_cast<int32_t>(1620 - temperature * 1.81);
  } else if (temperature >= 569) {
    return static_cast<int32_t>(572 + (579 - temperature) * 1.80);
  } else if (temperature >= 558) {
    return static_cast<int32_t>(608 + (558 - temperature) * 1.6363636363636364);
  } else if (temperature >= 548) {
    return static_cast<int32_t>(626 + (548 - temperature) * 1.80);
  } else if (temperature >= 537) {
    return static_cast<int32_t>(644 + (537 - temperature) * 1.6363636363636364);
  } else if (temperature >= 447) {
    return static_cast<int32_t>(662 + (527 - temperature) * 1.8);
  } else if (temperature >= 438) {
    return static_cast<int32_t>(824 + (438 - temperature) * 2);
  } else if (temperature >= 428) {
    return static_cast<int32_t>(842 + (428 - temperature) * 1.80);
  } else if (temperature >= 365) {
    return static_cast<int32_t>(860 + (419 - temperature) * 2.0);
  } else if (temperature >= 357) {
    return static_cast<int32_t>(986 + (357 - temperature) * 2.25);
  } else if (temperature >= 348) {
    return static_cast<int32_t>(1004 + (348 - temperature) * 2);
  } else if (temperature >= 316) {
    return static_cast<int32_t>(1022 + (340 - temperature) * 2.25);
  }
  return static_cast<int32_t>(1094 + (309 - temperature) * 2.5714285714285715);
}

float clampf(float value, float low, float high) {
  return (value < low) ? low : ((value > high) ? high : value);
}

int32_t round_clamp(float value, int32_t low, int32_t high) {
  int32_t rounded = (int32_t)lroundf(value);
  return (rounded < low) ? low : ((rounded > high) ? high : rounded);
}

void put16(uint8_t* out, uint16_t value) {
  out[0] = (uint8_t)(value >> 8);
  out[1] = (uint8_t)(value & 0xFF);
}

void put32(uint8_t* out, uint32_t value) {
  out[0] = (uint8_t)(value >> 24);
  out[1] = (uint8_t)(value >> 16);
  out[2] = (uint8_t)(value >> 8);
  out[3] = (uint8_t)(value & 0xFF);
}

}  // namespace

LeafBatterySimulator::LeafBatterySimulator(SendFunction send, void* context)
    : send_fn(send),
      send_ctx(context),
      soc_pending(0.0f),
      started(false),
      last_update_ms(0),
      last_10ms(0),
      last_100ms(0),
      last_500ms(0),
      counter_5bc(0),
      counter_5c0(0),
      rng(0x4C454146) {
  memset(&stats, 0, sizeof(stats));
  set_pack(ZE1, 40);
  restore_defaults();
}

bool LeafBatterySimulator::set_pack(Generation generation, uint8_t kWh) {
  //Max GIDs is the GID count of the pack as new, the figure the 30/40/62 kWh packs announce in the
  //0x5BC mux. The 24 kWh packs do not announce it, and the driver assumes 273, so that is used here.
  if (generation == ZE0 && kWh == 24) {
    max_gids_new = 273;
    max_discharge_kW = 90;
    max_charge_kW = 50;
  } else if (generation == AZE0 && kWh == 24) {
    max_gids_new = 273;
    max_discharge_kW = 90;
    max_charge_kW = 50;
  } else if (generation == AZE0 && kWh == 30) {
    max_gids_new = 356;
    max_discharge_kW = 90;
    max_charge_kW = 50;
  } else if (generation == ZE1 && kWh == 40) {
    max_gids_new = 502;
    max_discharge_kW = 110;
    max_charge_kW = 50;
  } else if (generation == ZE1 && kWh == 62) {
    max_gids_new = 775;
    max_discharge_kW = 160;
    max_charge_kW = 70;
  } else {
    return false;
  }
  gen = generation;
  kwh = kWh;
  nominal_dV = (generation == ZE1) ? 3504 : 3600;  //Same nominal voltages as the driver
  return true;
}

void LeafBatterySimulator::restore_defaults() {
  soc_pct = 50.0f;
  soc_pending = 0.0f;
  current_A = 0.0f;
  temperature_C = 20.0f;
  temperature_spread_C = 2.0f;
  soh_pct = 90.0f;
  published_soh_pct = 90.0f;
  vbat_V = 12.6f;
  cell_resistance_mOhm = 1.0f;
  insulation_kOhm = 2500;
  failsafe_status = 0;
  relay_cut_request = 0;
  interlock = true;
  main_relay_on = true;
  hold_soc = false;
  silent = false;
  corrupt_crc = false;
  reject_security_key = false;
  balancing = BALANCING_OFF;
  charge_count_l1l2 = 1234;
  charge_count_qc = 56;
  //Obviously not a real pack, so a screenshot of the battery page cannot be mistaken for one
  strncpy(serial_number, "SIMULATOR0000001", sizeof(serial_number));
  strncpy(part_number, "SIMLEAF", sizeof(part_number));
  dtc_count = 0;
  tx_active = false;
  rx_active = false;
  session = 0x81;
  unlocked = false;
  seed = 0;
  randomise_cells(10);
}

void LeafBatterySimulator::randomise_cells(uint16_t spread_mV) {
  for (uint8_t i = 0; i < CELL_COUNT; i++) {
    cell_offset_mV[i] = (spread_mV == 0) ? 0 : (int16_t)((next_random() % (2u * spread_mV + 1u)) - spread_mV);
  }
}

bool LeafBatterySimulator::add_dtc(uint32_t code, uint8_t status) {
  if (dtc_count >= MAX_DTCS) {
    return false;
  }
  dtc_code[dtc_count] = code & 0xFFFFFF;
  dtc_status[dtc_count] = status;
  dtc_count++;
  return true;
}

uint32_t LeafBatterySimulator::next_random() {
  //xorshift32: deterministic, so the host tests see the same cells on every run
  rng ^= rng << 13;
  rng ^= rng >> 17;
  rng ^= rng << 5;
  return rng;
}

// --- Pack model ---

int32_t LeafBatterySimulator::base_cell_mV() const {
  float soc = clampf(soc_pct, 0.0f, 100.0f);
  int step = (int)(soc / 10.0f);
  if (step > 9) {
    step = 9;
  }
  float fraction = (soc - step * 10.0f) / 10.0f;
  float ocv = OCV_MV[step] + (OCV_MV[step + 1] - OCV_MV[step]) * fraction;
  //Amps times milliohms is millivolts. Charging pushes the terminal voltage up, discharging pulls it down.
  return round_clamp(ocv + current_A * cell_resistance_mOhm, -10000, 10000);
}

uint16_t LeafBatterySimulator::cell_mV(uint8_t index) const {
  if (index >= CELL_COUNT) {
    return 0;
  }
  int32_t terminal = base_cell_mV() + cell_offset_mV[index];
  return (uint16_t)((terminal < 0) ? 0 : ((terminal > 5000) ? 5000 : terminal));
}

float LeafBatterySimulator::pack_voltage_V() const {
  //One float calculation and 96 integer additions: this runs every 10 ms, and an 8-bit AVR without
  //a floating point unit cannot afford 96 float evaluations that often
  int32_t base = base_cell_mV();
  uint32_t total_mV = 0;
  for (uint8_t i = 0; i < CELL_COUNT; i++) {
    int32_t terminal = base + cell_offset_mV[i];
    total_mV += (uint32_t)((terminal < 0) ? 0 : ((terminal > 5000) ? 5000 : terminal));
  }
  return total_mV / 1000.0f;
}

uint16_t LeafBatterySimulator::gids() const {
  //The LBC scales its GID count by the capacity it believes in, which a degradation reset puts back
  //to nameplate, so this follows the published SOH rather than the real one.
  float g = clampf(soc_pct, 0.0f, 100.0f) / 100.0f * max_gids_new * clampf(published_soh_pct, 0.0f, 100.0f) / 100.0f;
  return (uint16_t)round_clamp(g, 0, 1023);
}

float LeafBatterySimulator::capacity_Ah() const {
  //Chosen so the driver, which compares this capacity against max GIDs x 77 Wh at the nominal
  //voltage, derives a state of health equal to soh_pct.
  return clampf(soh_pct, 0.0f, 100.0f) / 100.0f * max_gids_new * WH_PER_GID / (nominal_dV / 10.0f);
}

float LeafBatterySimulator::discharge_limit_kW() const {
  float factor = 1.0f;
  if (soc_pct < 10.0f) {
    factor = clampf(soc_pct, 0.0f, 10.0f) / 10.0f;
  }
  if (temperature_C < -10.0f) {
    factor *= 0.3f;
  } else if (temperature_C < 0.0f) {
    factor *= 0.6f;
  } else if (temperature_C > 55.0f) {
    factor *= 0.3f;
  }
  return max_discharge_kW * factor;
}

float LeafBatterySimulator::charge_limit_kW() const {
  float factor = 1.0f;
  if (soc_pct > 80.0f) {
    factor = (100.0f - clampf(soc_pct, 80.0f, 100.0f)) / 20.0f;
  }
  if (temperature_C < 0.0f) {
    factor *= 0.2f;  //Lithium plating risk
  } else if (temperature_C < 10.0f) {
    factor *= 0.5f;
  } else if (temperature_C > 50.0f) {
    factor *= 0.3f;
  }
  return max_charge_kW * factor;
}

void LeafBatterySimulator::sensor_temperatures(float (&sensor_C)[4]) const {
  //Sensor 3 only exists on the 2011-2012 ZE0 pack; the later packs report it as not fitted.
  sensor_C[0] = temperature_C - temperature_spread_C / 2.0f;
  sensor_C[1] = temperature_C + temperature_spread_C / 2.0f;
  sensor_C[2] = temperature_C;
  sensor_C[3] = temperature_C;
}

uint16_t LeafBatterySimulator::temperature_raw(float celsius) {
  //The driver turns raw into F and F into tenths of a degree C. Search for the raw value that lands
  //closest. Only the span where that conversion stays positive is used, about -17 C upwards.
  int32_t target_dC = (int32_t)lroundf(celsius * 10.0f);
  //The search is 640 float evaluations, slow on an AVR, and asked for the same few temperatures on
  //every poll. Keep the last results.
  static int32_t cached_dC[4] = {INT32_MIN, INT32_MIN, INT32_MIN, INT32_MIN};
  static uint16_t cached_raw[4] = {0, 0, 0, 0};
  static uint8_t cache_next = 0;
  for (uint8_t i = 0; i < 4; i++) {
    if (cached_dC[i] == target_dC) {
      return cached_raw[i];
    }
  }
  uint16_t best_raw = 467;  //About 25 C
  int32_t best_error = INT32_MAX;
  for (uint16_t raw = 250; raw <= 890; raw++) {
    int32_t F10 = raw_to_F10(raw);
    if (F10 < 0) {
      continue;
    }
    int32_t dC = ((F10 - 320) * 5) / 9;
    int32_t error = (dC > target_dC) ? (dC - target_dC) : (target_dC - dC);
    if (error < best_error) {
      best_error = error;
      best_raw = raw;
    }
  }
  cached_dC[cache_next] = target_dC;
  cached_raw[cache_next] = best_raw;
  cache_next = (uint8_t)((cache_next + 1) % 4);
  return best_raw;
}

// --- Periodic broadcasts ---

void LeafBatterySimulator::update(uint32_t now_ms) {
  if (!started) {
    started = true;
    last_update_ms = last_10ms = last_100ms = last_500ms = now_ms;
  }

  uint32_t elapsed_ms = now_ms - last_update_ms;
  last_update_ms = now_ms;

  //At a few amps the change per millisecond is below what a float holding 50 % can resolve, and on
  //an AVR double is no wider than float. So the change is collected on its own, where it is small
  //enough to be held precisely, and only added to soc_pct once it amounts to something.
  float capacity = capacity_Ah();
  if (!hold_soc && elapsed_ms > 0 && capacity > 0.0f) {
    soc_pending += current_A * (float)elapsed_ms / 3600000.0f / capacity * 100.0f;
    if (soc_pending > 0.001f || soc_pending < -0.001f) {
      soc_pct = clampf(soc_pct + soc_pending, 0.0f, 100.0f);
      soc_pending = 0.0f;
    }
  }

  if (silent) {
    //Keep the schedule current so leaving silent mode does not send a burst of overdue frames
    last_10ms = last_100ms = last_500ms = now_ms;
    return;
  }

  if (now_ms - last_10ms >= 10) {
    last_10ms = now_ms;
    send_10ms();
  }
  if (now_ms - last_100ms >= 100) {
    last_100ms = now_ms;
    send_100ms();
  }
  if (now_ms - last_500ms >= 500) {
    last_500ms = now_ms;
    send_500ms();
  }
}

void LeafBatterySimulator::send_10ms() {
  //0x1DB: current (11 bit two's complement, 0.5 A/bit), voltage (10 bit, 0.5 V/bit), status flags
  uint16_t current = (uint16_t)round_clamp(current_A / 0.5f, -1024, 1023) & 0x7FF;
  uint16_t voltage = (uint16_t)round_clamp(pack_voltage_V() / 0.5f, 0, 0x3FE);  //0x3FF means unavailable
  uint8_t d[8] = {0};
  d[0] = (uint8_t)(current >> 3);
  d[1] = (uint8_t)(((current & 0x07) << 5) | ((relay_cut_request & 0x03) << 3) | (failsafe_status & 0x07));
  d[2] = (uint8_t)(voltage >> 2);
  d[3] = (uint8_t)(((voltage & 0x03) << 6) | (main_relay_on ? 0x20 : 0) | (full() ? 0x10 : 0) | (interlock ? 0x08 : 0));
  send_with_crc(0x1DB, d);

  //0x1DC: discharge and charge power limits (10 bit, 0.25 kW/bit), on-board charger limit (10 bit,
  //0.1 kW/bit, offset -10 kW)
  uint16_t discharge = (uint16_t)round_clamp(discharge_limit_kW() * 4.0f, 0, 1023);
  uint16_t charge = (uint16_t)round_clamp(charge_limit_kW() * 4.0f, 0, 1023);
  float charger_kW = (charge_limit_kW() < 6.6f) ? charge_limit_kW() : 6.6f;
  uint16_t charger = (uint16_t)round_clamp((charger_kW + 10.0f) * 10.0f, 0, 1023);
  uint8_t c[8] = {0};
  c[0] = (uint8_t)(discharge >> 2);
  c[1] = (uint8_t)(((discharge & 0x03) << 6) | (charge >> 4));
  c[2] = (uint8_t)(((charge & 0x0F) << 4) | (charger >> 6));
  c[3] = (uint8_t)((charger & 0x3F) << 2);
  send_with_crc(0x1DC, c);
}

void LeafBatterySimulator::send_100ms() {
  //0x55B: state of charge (10 bit, 0.1 %/bit), capacity empty flag
  uint16_t soc = (uint16_t)round_clamp(soc_pct * 10.0f, 0, 1000);
  uint8_t s[8] = {0};
  s[0] = (uint8_t)(soc >> 2);
  s[1] = (uint8_t)((soc & 0x03) << 6);
  s[6] = empty() ? 0x80 : 0x00;
  send_with_crc(0x55B, s);

  //0x5BC: GIDs (10 bit), average temperature (ZE0 only, +40 offset), SOH. On the larger packs one
  //frame in ten carries the max GIDs instead, flagged by byte 5 bit 4.
  bool max_mux = (kwh != 24) && (counter_5bc == 0);
  counter_5bc = (uint8_t)((counter_5bc + 1) % 10);
  uint16_t g = max_mux ? max_gids_new : gids();
  uint8_t b[8] = {0};
  b[0] = (uint8_t)(g >> 2);
  b[1] = (uint8_t)((g & 0x03) << 6);
  b[3] = (uint8_t)round_clamp(temperature_C + 40.0f, 0, 255);
  b[4] = (uint8_t)(round_clamp(published_soh_pct, 0, 127) << 1);
  b[5] = max_mux ? 0x10 : 0x00;
  send(0x5BC, b);

  if (gen == ZE1) {
    //Content not decoded by the driver; its presence is what identifies a 2018+ ZE1 pack
    const uint8_t ze1[8] = {0};
    send(0x1ED, ze1);
  }
}

void LeafBatterySimulator::send_500ms() {
  //0x5C0: muxed history data. Mux 1 carries the max and mux 3 the min temperature, (T+40)*2.
  float sensor_C[4];
  sensor_temperatures(sensor_C);
  float t_min = sensor_C[0];
  float t_max = sensor_C[0];
  for (uint8_t i = 1; i < 4; i++) {
    t_min = (sensor_C[i] < t_min) ? sensor_C[i] : t_min;
    t_max = (sensor_C[i] > t_max) ? sensor_C[i] : t_max;
  }
  uint8_t mux = (counter_5c0++ & 1) ? 3 : 1;
  uint8_t h[8] = {0};
  h[0] = (uint8_t)(mux << 6);
  h[2] = (uint8_t)round_clamp(((mux == 1) ? t_max : t_min) * 2.0f + 80.0f, 0, 255);
  send(0x5C0, h);

  if (gen != ZE0) {
    //Sent by AZE0 and ZE1 packs only, which is how the driver tells them from a ZE0
    const uint8_t aze0[8] = {0};
    send(0x59E, aze0);
  }
}

uint8_t LeafBatterySimulator::crc8(const uint8_t* data, uint8_t len) {
  //Polynomial 0x85, the same table crctable_nissan_leaf holds in the firmware
  uint8_t crc = 0;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; bit++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x85) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

void LeafBatterySimulator::send_with_crc(uint32_t id, uint8_t (&data)[8]) {
  data[7] = crc8(data, 7);
  if (corrupt_crc) {
    data[7] ^= 0x5A;
  }
  send(id, data);
}

void LeafBatterySimulator::send(uint32_t id, const uint8_t (&data)[8]) {
  LeafSimFrame frame;
  frame.id = id;
  frame.dlc = 8;
  memcpy(frame.data, data, 8);
  stats.frames_sent++;
  if (send_fn) {
    send_fn(frame, send_ctx);
  }
}

// --- Diagnostics on 0x79B / 0x7BB ---

void LeafBatterySimulator::handle_frame(const LeafSimFrame& frame) {
  stats.frames_received++;
  if (frame.id == 0x1D4 || frame.id == 0x1F2 || frame.id == 0x50B || frame.id == 0x50C) {
    stats.vcm_frames++;
  }
  if (silent) {
    return;
  }
  if (frame.id == 0x79B) {
    handle_diagnostic(frame);
  }
}

void LeafBatterySimulator::handle_diagnostic(const LeafSimFrame& frame) {
  const uint8_t* d = frame.data;
  switch (d[0] >> 4) {
    case 0x0: {  //Single frame request
      uint8_t len = d[0] & 0x0F;
      if (len == 0 || len > 7) {
        return;
      }
      tx_active = false;  //A new request abandons whatever answer was still being sent
      rx_active = false;
      handle_request(&d[1], len);
      break;
    }
    case 0x1: {  //First frame of a multi-frame request
      uint16_t len = (uint16_t)(((d[0] & 0x0F) << 8) | d[1]);
      if (len < 8 || len > sizeof(rx_buf)) {
        rx_active = false;
        return;
      }
      tx_active = false;
      memcpy(rx_buf, &d[2], 6);
      rx_len = len;
      rx_pos = 6;
      rx_active = true;
      const uint8_t flow_control[8] = {0x30, 0x01, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
      send(0x7BB, flow_control);
      break;
    }
    case 0x2: {  //Consecutive frame of a multi-frame request
      if (!rx_active) {
        return;
      }
      uint16_t n = (uint16_t)(rx_len - rx_pos);
      n = (n > 7) ? 7 : n;
      memcpy(&rx_buf[rx_pos], &d[1], n);
      rx_pos += n;
      if (rx_pos >= rx_len) {
        rx_active = false;
        handle_request(rx_buf, rx_len);
      } else {
        //Block size 1 was granted, so every further frame needs its own flow control
        const uint8_t flow_control[8] = {0x30, 0x01, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
        send(0x7BB, flow_control);
      }
      break;
    }
    case 0x3: {  //Flow control from the tester: send the next block of our answer
      if (!tx_active) {
        return;  //The driver acknowledges every frame, the last one included
      }
      uint8_t flow_status = d[0] & 0x0F;
      if (flow_status == 2) {  //Overflow, the tester gave up
        tx_active = false;
        return;
      }
      if (flow_status != 0) {  //Wait
        return;
      }
      //Block size 0 means send everything. The separation time is not honoured: the frames are
      //queued back to back, which every tester in use here copes with.
      uint16_t credit = (d[1] == 0) ? 0xFFFF : d[1];
      while (tx_active && credit > 0) {
        send_next_consecutive();
        credit--;
      }
      break;
    }
    default:
      break;
  }
}

void LeafBatterySimulator::handle_request(const uint8_t* request, uint16_t len) {
  stats.diag_requests++;
  uint8_t service = request[0];
  switch (service) {
    case 0x21: {  //Read data by local identifier: the group polls
      if (len < 2) {
        respond_negative(service, 0x13);
        return;
      }
      stats.group_requests++;
      stats.last_group = request[1];
      uint16_t n = build_group(request[1], tx_buf);
      if (n == 0) {
        respond_negative(service, 0x31);  //Request out of range
      } else {
        respond(tx_buf, n);
      }
      break;
    }
    case 0x19: {  //Read DTC information, only report-by-status-mask is supported
      if (len < 3 || request[1] != 0x02) {
        respond_negative(service, 0x12);
        return;
      }
      stats.dtc_reads++;
      uint8_t mask = request[2];
      uint16_t n = 0;
      tx_buf[n++] = 0x59;
      tx_buf[n++] = 0x02;
      tx_buf[n++] = 0xFF;  //Status availability mask
      for (uint8_t i = 0; i < dtc_count; i++) {
        if (dtc_status[i] & mask) {
          tx_buf[n++] = (uint8_t)(dtc_code[i] >> 16);
          tx_buf[n++] = (uint8_t)(dtc_code[i] >> 8);
          tx_buf[n++] = (uint8_t)(dtc_code[i] & 0xFF);
          tx_buf[n++] = dtc_status[i];
        }
      }
      respond(tx_buf, n);
      break;
    }
    case 0x14: {  //Clear diagnostic information
      stats.dtc_clears++;
      dtc_count = 0;
      const uint8_t positive[1] = {0x54};
      respond(positive, 1);
      break;
    }
    case 0x10: {  //Diagnostic session control
      if (len < 2) {
        respond_negative(service, 0x13);
        return;
      }
      session = request[1];
      if (session == 0x81 || session == 0x01) {
        unlocked = false;  //Back in the default session, security access is lost
      }
      const uint8_t positive[2] = {0x50, session};
      respond(positive, 2);
      break;
    }
    case 0x3E: {  //Tester present
      const uint8_t positive[2] = {0x7E, (uint8_t)((len >= 2) ? request[1] : 0x00)};
      respond(positive, 2);
      break;
    }
    case 0x27: {  //Security access, as used by the degradation reset
      uint8_t sub = (len >= 2) ? request[1] : 0;
      if (sub == 0x65) {
        if (session != 0xC0) {
          respond_negative(service, 0x7F);  //Not supported in the active session
          return;
        }
        do {
          seed = next_random();
        } while (seed == 0);
        const uint8_t positive[6] = {
            0x67, 0x65, (uint8_t)(seed >> 24), (uint8_t)(seed >> 16), (uint8_t)(seed >> 8), (uint8_t)seed};
        respond(positive, 6);
      } else if (sub == 0x66) {
        //The key is not checked against the seed: the algorithm lives in the firmware and the point
        //here is the sequence. reject_security_key stands in for a wrong key.
        if (seed == 0) {
          respond_negative(service, 0x24);  //Request sequence error, no seed was asked for
        } else if (len < 10 || reject_security_key) {
          respond_negative(service, 0x35);  //Invalid key
        } else {
          unlocked = true;
          const uint8_t positive[2] = {0x67, 0x66};
          respond(positive, 2);
        }
        seed = 0;
      } else {
        respond_negative(service, 0x12);
      }
      break;
    }
    case 0x31: {  //Routine control 03: 00 checks the unlock, 01 erases the degradation data
      if (len < 3 || request[1] != 0x03 || !unlocked) {
        respond_negative(service, 0x12);  //What the LBC answers to a wrong key
        return;
      }
      if (request[2] == 0x00) {
        const uint8_t positive[3] = {0x71, 0x03, 0x01};
        respond(positive, 3);
      } else if (request[2] == 0x01) {
        //What the pack can hold is unchanged; only the figure it publishes goes back to new
        published_soh_pct = 100.0f;
        stats.soh_resets++;
        const uint8_t positive[3] = {0x71, 0x03, 0x02};
        respond(positive, 3);
      } else {
        respond_negative(service, 0x12);
      }
      break;
    }
    default:
      respond_negative(service, 0x11);  //Service not supported
      break;
  }
}

void LeafBatterySimulator::respond_negative(uint8_t service, uint8_t code) {
  const uint8_t negative[3] = {0x7F, service, code};
  respond(negative, 3);
}

void LeafBatterySimulator::respond(const uint8_t* payload, uint16_t len) {
  uint8_t d[8];
  memset(d, 0xFF, sizeof(d));
  if (len <= 7) {
    tx_active = false;
    d[0] = (uint8_t)len;
    memcpy(&d[1], payload, len);
    send(0x7BB, d);
    return;
  }
  if (len > MAX_RESPONSE) {
    len = MAX_RESPONSE;
  }
  if (payload != tx_buf) {
    memcpy(tx_buf, payload, len);
  }
  tx_len = len;
  tx_pos = 6;
  tx_seq = 1;
  tx_active = true;
  d[0] = (uint8_t)(0x10 | ((len >> 8) & 0x0F));
  d[1] = (uint8_t)(len & 0xFF);
  memcpy(&d[2], tx_buf, 6);
  send(0x7BB, d);
}

void LeafBatterySimulator::send_next_consecutive() {
  uint8_t d[8];
  memset(d, 0xFF, sizeof(d));
  d[0] = (uint8_t)(0x20 | (tx_seq & 0x0F));
  uint16_t n = (uint16_t)(tx_len - tx_pos);
  n = (n > 7) ? 7 : n;
  memcpy(&d[1], &tx_buf[tx_pos], n);
  tx_pos += n;
  tx_seq++;
  //Cleared before sending, so a flow control that arrives in response is not taken as a request for more
  if (tx_pos >= tx_len) {
    tx_active = false;
  }
  send(0x7BB, d);
}

uint16_t LeafBatterySimulator::build_group(uint8_t group, uint8_t* out) {
  //Each reply starts 61 <group>. Lengths and offsets are the ones the driver decodes; the bytes it
  //does not read are left as zero or the 0xFF padding the LBC uses.
  uint16_t hx_pptt = (uint16_t)round_clamp(soh_pct * 108.0f, 0, 20000);  //Hx sits above SOH on a healthy pack
  uint16_t published_pptt = (uint16_t)round_clamp(published_soh_pct * 100.0f, 0, 10000);
  uint32_t capacity_raw = (uint32_t)lroundf(capacity_Ah() * 10000.0f);  //Ten-thousandths of an Ah
  uint16_t len = 0;

  switch (group) {
    case 0x01: {  //Pack data. The layout length is what tells the driver which generation answered
      len = (gen == ZE0) ? 0x29 : ((gen == AZE0) ? 0x2B : 0x35);
      memset(out, 0x00, len);
      put16(&out[22], (uint16_t)round_clamp(vbat_V * 1000.0f, 0, 0xFFFF));
      put16(&out[24], insulation_kOhm);
      if (gen != ZE1) {  //ZE1 carries these in the health block instead
        put16(&out[28], hx_pptt);
        put32(&out[34], capacity_raw);
      }
      break;
    }
    case 0x02: {  //Cell voltages, 96 big-endian mV values
      len = 0xC6;
      memset(out, 0xFF, len);
      for (uint8_t i = 0; i < CELL_COUNT; i++) {
        put16(&out[2 + 2 * i], cell_mV(i));
      }
      break;
    }
    case 0x04: {  //Temperature sensors: a raw u16 then the same reading in whole degrees C
      len = 0x1F;
      memset(out, 0xFF, len);
      float sensor_C[4];
      sensor_temperatures(sensor_C);
      const uint8_t offset[4] = {2, 5, 8, 11};
      for (uint8_t i = 0; i < 4; i++) {
        if (i == 2 && gen != ZE0) {
          continue;  //Not fitted, left at 0xFFFF / 0xFF
        }
        put16(&out[offset[i]], temperature_raw(sensor_C[i]));
        out[offset[i] + 2] = (uint8_t)(int8_t)round_clamp(sensor_C[i], -128, 127);
      }
      break;
    }
    case 0x06: {  //Balancing shunts, one bit per cell from payload[2]
      len = 0x1A;
      memset(out, 0xFF, len);
      memset(&out[2], 0x00, 12);
      for (uint8_t i = 0; i < CELL_COUNT; i++) {
        bool flagged = false;
        if (balancing == BALANCING_HOLDING) {
          flagged = cell_offset_mV[i] > 0;
        } else if (balancing == BALANCING_ACTIVE) {
          flagged = (cell_offset_mV[i] > 0) && (next_random() & 1);
        }
        if (flagged) {
          out[2 + i / 8] |= (uint8_t)(1 << (i % 8));
        }
      }
      break;
    }
    case 0x61: {  //Health block: Hx, SOH and, read on ZE1, the pack capacity
      len = 0x14B;
      memset(out, 0x00, len);
      put16(&out[2], hx_pptt);
      put16(&out[4], published_pptt);
      out[6] = 0xFF;  //Bar count, not populated with the pack off a car
      put16(&out[7], published_pptt);
      put16(&out[9], published_pptt);
      put32(&out[14], capacity_raw);
      break;
    }
    case 0x62: {  //Charge counters, followed by usage histograms left empty
      len = (gen == ZE1) ? 0x78 : 0x76;
      memset(out, 0x00, len);
      put16(&out[2], charge_count_l1l2);
      put16(&out[4], charge_count_qc);
      break;
    }
    case 0x83: {  //Part number
      len = 0x1A;
      memset(out, 0x00, len);
      memcpy(&out[2], part_number, 7);
      break;
    }
    case 0x84: {  //Serial number
      len = 0x16;
      memset(out, 0x00, len);
      memcpy(&out[2], serial_number, 16);
      out[18] = 0x20;
      out[19] = 0xA0;
      break;
    }
    default:
      return 0;
  }
  out[0] = 0x61;
  out[1] = group;
  return len;
}
