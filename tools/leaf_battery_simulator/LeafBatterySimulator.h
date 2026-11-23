#ifndef LEAF_BATTERY_SIMULATOR_H
#define LEAF_BATTERY_SIMULATOR_H

#include <stdint.h>

// Simulates the Li-ion Battery Controller (LBC) of a Nissan LEAF pack on CAN, so the Battery-Emulator
// Nissan LEAF driver can be exercised without a real battery on the bench.
//
// It has no dependency on Arduino or on the firmware: frames leave through the send callback and
// arrive through handle_frame(). The same code runs on a second ESP32 (leaf_battery_simulator.ino)
// and in the host unit tests, where it is wired straight to NissanLeafBattery.
//
// What is simulated:
//  - The broadcasts the driver decodes: 0x1DB, 0x1DC, 0x55B, 0x5BC, 0x5C0, plus 0x59E (AZE0/ZE1)
//    and 0x1ED (ZE1) so the driver detects the generation.
//  - The diagnostic channel 0x79B -> 0x7BB with ISO-TP segmentation and flow control: group polls
//    0x01, 0x02, 0x04, 0x06, 0x61, 0x62, 0x83, 0x84, DTC read (19 02) and clear (14), and the
//    degradation (SOH) reset sequence.
//  - A simple pack model: SOC follows the current, cell voltages follow an OCV curve plus the
//    resistive drop, power limits derate at the SOC and temperature extremes.
//
// The figures are plausible, not measured. The capacity the LBC reports is chosen so that the
// state of health the firmware derives from it comes out equal to soh_pct.

struct LeafSimFrame {
  uint32_t id;
  uint8_t dlc;
  uint8_t data[8];
};

class LeafBatterySimulator {
 public:
  enum Generation : uint8_t { ZE0 = 0, AZE0 = 1, ZE1 = 2 };
  enum BalancingMode : uint8_t {
    BALANCING_OFF = 0,  // No shunts flagged
    BALANCING_ACTIVE,   // The flagged set changes on every read, as during a real balance
    BALANCING_HOLDING   // A fixed set is flagged and held, as while the LBC waits for the pack to settle
  };

  typedef void (*SendFunction)(const LeafSimFrame& frame, void* context);

  static const uint8_t CELL_COUNT = 96;
  static const uint8_t MAX_DTCS = 16;

  LeafBatterySimulator(SendFunction send, void* context);

  // Selects one of the packs the LEAF shipped with: 24 kWh ZE0, 24 or 30 kWh AZE0, 40 or 62 kWh ZE1.
  // Returns false, and changes nothing, for a combination that never existed.
  bool set_pack(Generation generation, uint8_t kWh);

  // Puts every adjustable value back to its default. The pack selection is kept.
  void restore_defaults();

  // Call as often as possible with a millisecond clock. Advances the state of charge and sends the
  // periodic broadcasts when they are due.
  void update(uint32_t now_ms);

  // Feed every frame received from the bus. Diagnostic requests on 0x79B are answered; the frames
  // the VCM sends are only counted, so the status output can show the other side is transmitting.
  void handle_frame(const LeafSimFrame& frame);

  // Re-draws every cell offset at random within +/- spread_mV.
  void randomise_cells(uint16_t spread_mV);

  bool add_dtc(uint32_t code, uint8_t status = 0x0B);

  // --- Adjustable state ---
  float soc_pct;
  float current_A;  // Positive = charging, the same convention as the Battery-Emulator datalayer
  float temperature_C;
  float temperature_spread_C;  // Difference between the coldest and the warmest sensor
  float soh_pct;               // What the pack can really hold, relative to new
  float published_soh_pct;     // What the LBC reports. A degradation reset puts it back to 100
  float vbat_V;                // 12 V accessory battery, as the LBC measures it
  float cell_resistance_mOhm;  // Per series cell, sets the voltage drop under current
  uint16_t insulation_kOhm;    // HV isolation resistance reported in group 0x01
  uint8_t failsafe_status;     // 0-7, 0x1DB byte 1 bits 2-0
  uint8_t relay_cut_request;   // 0-3, 0x1DB byte 1 bits 4-3
  bool interlock;              // HVIL closed
  bool main_relay_on;
  bool hold_soc;             // Keep SOC fixed whatever the current
  bool silent;               // Send nothing at all, like an LBC that has lost its supply
  bool corrupt_crc;          // Send 0x1DB, 0x1DC and 0x55B with a wrong CRC
  bool reject_security_key;  // Make the degradation reset fail at the key check
  BalancingMode balancing;
  int16_t cell_offset_mV[CELL_COUNT];  // Each cell's deviation from the pack's OCV
  uint16_t charge_count_l1l2;
  uint16_t charge_count_qc;
  char serial_number[17];  // 16 ASCII characters
  char part_number[8];     // 7 ASCII characters

  uint32_t dtc_code[MAX_DTCS];  // 3-byte codes as the LBC reports them, e.g. 0xC10000 for U1000
  uint8_t dtc_status[MAX_DTCS];
  uint8_t dtc_count;

  // --- Derived from the state above ---
  Generation generation() const { return gen; }
  uint8_t pack_kWh() const { return kwh; }
  uint16_t max_gids() const { return max_gids_new; }
  uint16_t nominal_voltage_dV() const { return nominal_dV; }
  uint16_t cell_mV(uint8_t index) const;
  float pack_voltage_V() const;
  uint16_t gids() const;
  float capacity_Ah() const;
  float discharge_limit_kW() const;
  float charge_limit_kW() const;
  bool full() const { return soc_pct >= 100.0f; }
  bool empty() const { return soc_pct <= 0.0f; }
  bool security_unlocked() const { return unlocked; }
  // Raw value the LBC reports in group 0x04 for this temperature. It is the inverse of the
  // conversion in the firmware driver, found by search since that conversion is piecewise.
  static uint16_t temperature_raw(float celsius);

  struct Stats {
    uint32_t frames_sent;
    uint32_t frames_received;
    uint32_t vcm_frames;  // 0x1D4, 0x1F2, 0x50B and 0x50C from Battery-Emulator acting as the VCM
    uint32_t diag_requests;
    uint32_t group_requests;
    uint32_t dtc_reads;
    uint32_t dtc_clears;
    uint32_t soh_resets;
    uint8_t last_group;
  };
  Stats stats;

 private:
  static const uint16_t MAX_RESPONSE = 340;

  SendFunction send_fn;
  void* send_ctx;

  Generation gen;
  uint8_t kwh;
  uint16_t max_gids_new;
  uint16_t nominal_dV;
  float max_discharge_kW;
  float max_charge_kW;

  float soc_pending;  // SOC change not yet applied to soc_pct, see update()
  bool started;
  uint32_t last_update_ms;
  uint32_t last_10ms;
  uint32_t last_100ms;
  uint32_t last_500ms;
  uint8_t counter_5bc;
  uint8_t counter_5c0;
  uint32_t rng;

  // ISO-TP transmit state: a multi-frame response waiting for flow control
  uint8_t tx_buf[MAX_RESPONSE];
  uint16_t tx_len;
  uint16_t tx_pos;
  uint8_t tx_seq;
  bool tx_active;

  // ISO-TP receive state: a multi-frame request (only the security key is ever sent as one)
  uint8_t rx_buf[16];
  uint16_t rx_len;
  uint16_t rx_pos;
  bool rx_active;

  uint8_t session;
  bool unlocked;
  uint32_t seed;

  uint32_t next_random();
  int32_t base_cell_mV() const;  // Terminal voltage of a cell with no offset
  void send(uint32_t id, const uint8_t (&data)[8]);
  void send_with_crc(uint32_t id, uint8_t (&data)[8]);
  static uint8_t crc8(const uint8_t* data, uint8_t len);

  void send_10ms();
  void send_100ms();
  void send_500ms();

  void handle_diagnostic(const LeafSimFrame& frame);
  void handle_request(const uint8_t* request, uint16_t len);
  void respond(const uint8_t* payload, uint16_t len);
  void respond_negative(uint8_t service, uint8_t code);
  void send_next_consecutive();
  uint16_t build_group(uint8_t group, uint8_t* out);
  void sensor_temperatures(float (&sensor_C)[4]) const;
};

#endif
