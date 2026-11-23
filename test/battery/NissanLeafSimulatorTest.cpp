#include <gtest/gtest.h>

#include "../../Software/src/battery/NISSAN-LEAF-BATTERY.h"
#include "../../Software/src/datalayer/datalayer.h"

#include <cstring>
#include <vector>

#include "../../Software/src/datalayer/datalayer_extended.h"
#include "../../tools/leaf_battery_simulator/LeafBatterySimulator.h"
#include "Arduino.h"

// Recorder for everything the emulated CAN interface transmits (test/emul/can.cpp).
void clear_transmitted_frames();
const std::vector<CAN_frame>& get_transmitted_frames();

namespace {

// Wires the bench simulator to the real driver on a 1 ms clock. What the simulator sends goes
// straight into handle_incoming_can_frame(), and what the driver transmits is fed back to the
// simulator, so both directions of the protocol are exercised: broadcasts, group polls with their
// flow control, DTC services and the degradation reset.
class LeafBench {
 public:
  LeafBench(LeafBatterySimulator::Generation generation, uint8_t kWh) : sim(&LeafBench::to_battery, this) {
    datalayer.battery = DATALAYER_BATTERY_TYPE{};
    datalayer_extended.nissanleaf = DATALAYER_INFO_NISSAN_LEAF{};
    datalayer.system.status.bms_reset_status = BMS_RESET_IDLE;
    clear_transmitted_frames();
    EXPECT_TRUE(sim.set_pack(generation, kWh));
    set_millis64(now);
    battery.setup();
  }

  void run_for(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
      now++;
      set_millis64(now);
      sim.update(now);
      battery.transmit_can(now);
      deliver_to_simulator();
      if (now % 1000 == 0) {
        battery.update_values();
      }
    }
  }

  NissanLeafBattery battery;
  LeafBatterySimulator sim;
  uint32_t now = 100000;

 private:
  size_t consumed = 0;

  static void to_battery(const LeafSimFrame& sent, void* context) {
    CAN_frame frame = {};
    frame.ID = sent.id;
    frame.DLC = sent.dlc;
    memcpy(frame.data.u8, sent.data, 8);
    static_cast<LeafBench*>(context)->battery.handle_incoming_can_frame(frame);
  }

  // Handing a frame to the simulator can make it answer, and the driver can transmit again in
  // response, so the recorder grows while it is being walked. Indexing rather than iterating keeps
  // that safe.
  void deliver_to_simulator() {
    const std::vector<CAN_frame>& transmitted = get_transmitted_frames();
    while (consumed < transmitted.size()) {
      CAN_frame frame = transmitted[consumed++];
      LeafSimFrame received = {};
      received.id = frame.ID;
      received.dlc = frame.DLC;
      memcpy(received.data, frame.data.u8, 8);
      sim.handle_frame(received);
    }
    clear_transmitted_frames();
    consumed = 0;
  }
};

}  // namespace

TEST(NissanLeafSimulator, DriverDecodesEverythingTheSimulatorSends) {
  LeafBench bench(LeafBatterySimulator::ZE1, 40);
  bench.sim.soc_pct = 63.4f;
  bench.sim.current_A = -42.5f;
  bench.sim.hold_soc = true;  //Keep the cells still, so the polled values can be compared exactly
  bench.sim.temperature_C = 21.0f;
  bench.sim.temperature_spread_C = 4.0f;
  bench.sim.soh_pct = 87.0f;
  bench.sim.published_soh_pct = 87.0f;

  bench.run_for(30000);  //Long enough for the startup burst to poll every group once

  EXPECT_EQ(datalayer_extended.nissanleaf.LEAF_gen, LeafBatterySimulator::ZE1);
  EXPECT_NEAR(datalayer.battery.status.real_soc, 6340, 10);
  EXPECT_EQ(datalayer.battery.status.current_dA, -425);
  EXPECT_NEAR(datalayer.battery.status.voltage_dV, bench.sim.pack_voltage_V() * 10.0f, 5);

  uint16_t cell_min = 0xFFFF;
  uint16_t cell_max = 0;
  for (uint8_t i = 0; i < LeafBatterySimulator::CELL_COUNT; i++) {
    EXPECT_EQ(datalayer.battery.status.cell_voltages_mV[i], bench.sim.cell_mV(i)) << "cell " << (int)i;
    cell_min = std::min(cell_min, bench.sim.cell_mV(i));
    cell_max = std::max(cell_max, bench.sim.cell_mV(i));
  }
  EXPECT_EQ(datalayer.battery.status.cell_min_voltage_mV, cell_min);
  EXPECT_EQ(datalayer.battery.status.cell_max_voltage_mV, cell_max);

  EXPECT_NEAR(datalayer.battery.status.temperature_min_dC, 190, 10);
  EXPECT_NEAR(datalayer.battery.status.temperature_max_dC, 230, 10);

  EXPECT_TRUE(datalayer.battery.status.soh_available);
  EXPECT_NEAR(datalayer.battery.status.soh_pptt, 8700, 10);
  EXPECT_NEAR(datalayer.battery.info.total_capacity_Wh, bench.sim.capacity_Ah() * 350.4f, 5);

  //The driver keeps whole kW, the wire carries quarters
  EXPECT_NEAR(datalayer.battery.status.max_discharge_power_W, bench.sim.discharge_limit_kW() * 1000.0f, 1000);
  EXPECT_NEAR(datalayer.battery.status.max_charge_power_W, bench.sim.charge_limit_kW() * 1000.0f, 1000);

  EXPECT_EQ(memcmp(datalayer_extended.nissanleaf.BatterySerialNumber, "SIMULATOR0000001", 16), 0);
  EXPECT_EQ(memcmp(datalayer_extended.nissanleaf.BatteryPartNumber, "SIMLEAF", 7), 0);
  EXPECT_EQ(datalayer.battery.status.insulation_resistance_kOhm, 2500);
  EXPECT_EQ(datalayer_extended.nissanleaf.VBAT_mV, 12600);
  EXPECT_EQ(datalayer_extended.nissanleaf.ChargeCountL1L2, 1234);
  EXPECT_EQ(datalayer_extended.nissanleaf.ChargeCountQC, 56);
  EXPECT_TRUE(datalayer_extended.nissanleaf.Interlock);

  EXPECT_EQ(datalayer.battery.status.CAN_error_counter, 0);
  EXPECT_GT(bench.sim.stats.vcm_frames, 0u);  //The driver is keeping the pack awake
}

struct PackCase {
  LeafBatterySimulator::Generation generation;
  uint8_t kWh;
};

class NissanLeafSimulatorPacks : public ::testing::TestWithParam<PackCase> {};

TEST_P(NissanLeafSimulatorPacks, GenerationTemperatureAndHealthComeThroughOnEveryPack) {
  LeafBench bench(GetParam().generation, GetParam().kWh);
  bench.sim.temperature_C = 25.0f;
  bench.sim.temperature_spread_C = 4.0f;
  bench.sim.soh_pct = 76.0f;
  bench.sim.published_soh_pct = 76.0f;

  bench.run_for(30000);

  EXPECT_EQ(datalayer_extended.nissanleaf.LEAF_gen, GetParam().generation);
  EXPECT_NEAR(datalayer.battery.status.soh_pptt, 7600, 10);

  //Each generation takes its temperatures from a different place
  switch (GetParam().generation) {
    case LeafBatterySimulator::ZE0:  //The average in 0x5BC, minimum assumed 1 C below
      EXPECT_EQ(datalayer.battery.status.temperature_min_dC, 240);
      EXPECT_EQ(datalayer.battery.status.temperature_max_dC, 250);
      break;
    case LeafBatterySimulator::AZE0:  //Muxed min and max in 0x5C0
      EXPECT_EQ(datalayer.battery.status.temperature_min_dC, 230);
      EXPECT_EQ(datalayer.battery.status.temperature_max_dC, 270);
      break;
    case LeafBatterySimulator::ZE1:  //Polled sensors in group 0x04
      EXPECT_NEAR(datalayer.battery.status.temperature_min_dC, 230, 10);
      EXPECT_NEAR(datalayer.battery.status.temperature_max_dC, 270, 10);
      break;
  }
}

INSTANTIATE_TEST_SUITE_P(AllPacks, NissanLeafSimulatorPacks,
                         ::testing::Values(PackCase{LeafBatterySimulator::ZE0, 24},
                                           PackCase{LeafBatterySimulator::AZE0, 24},
                                           PackCase{LeafBatterySimulator::AZE0, 30},
                                           PackCase{LeafBatterySimulator::ZE1, 40},
                                           PackCase{LeafBatterySimulator::ZE1, 62}));

TEST(NissanLeafSimulator, StateOfChargeFollowsTheCurrent) {
  LeafBench bench(LeafBatterySimulator::ZE1, 62);
  bench.sim.soc_pct = 40.0f;
  bench.sim.current_A = 50.0f;  //Charging

  bench.run_for(60000);

  float expected = 40.0f + 50.0f * 60.0f / 3600.0f / bench.sim.capacity_Ah() * 100.0f;
  EXPECT_NEAR(bench.sim.soc_pct, expected, 0.01f);
  EXPECT_NEAR(datalayer.battery.status.real_soc, bench.sim.soc_pct * 100.0f, 10);
  EXPECT_EQ(datalayer.battery.status.current_dA, 500);
}

TEST(NissanLeafSimulator, DtcsAreReadAndClearedThroughTheDriver) {
  LeafBench bench(LeafBatterySimulator::AZE0, 30);
  bench.sim.add_dtc(0xC10000, 0x0B);  //U1000, failed
  bench.sim.add_dtc(0x318E00, 0x08);  //P318E, confirmed
  bench.sim.add_dtc(0x33D700, 0x40);  //Not tested this cycle: filtered out by the driver's 0x0E mask
  bench.run_for(5000);

  bench.battery.read_DTC();
  bench.run_for(3000);

  EXPECT_FALSE(datalayer.battery.dtc.dtc_read_failed);
  ASSERT_EQ(datalayer.battery.dtc.dtc_count, 2);
  EXPECT_EQ(datalayer.battery.dtc.dtc_codes[0], 0xC10000u);
  EXPECT_EQ(datalayer.battery.dtc.dtc_status[0], 0x0B);
  EXPECT_EQ(datalayer.battery.dtc.dtc_codes[1], 0x318E00u);

  bench.battery.reset_DTC();
  bench.run_for(3000);

  EXPECT_EQ(bench.sim.dtc_count, 0);
  EXPECT_EQ(bench.sim.stats.dtc_clears, 1u);
  EXPECT_EQ(datalayer.battery.dtc.dtc_count, 0);
}

TEST(NissanLeafSimulator, DegradationResetRestoresPublishedSohButNotCapacity) {
  LeafBench bench(LeafBatterySimulator::AZE0, 30);
  bench.sim.soh_pct = 80.0f;
  bench.sim.published_soh_pct = 80.0f;
  bench.run_for(30000);
  ASSERT_TRUE(bench.battery.supports_reset_SOH());
  ASSERT_NEAR(datalayer.battery.status.soh_pptt, 8000, 10);

  bench.battery.reset_SOH();
  bench.run_for(3000);  //Nine steps, one per 100 ms tick

  EXPECT_FALSE(datalayer_extended.nissanleaf.challengeFailed);
  EXPECT_EQ(bench.sim.stats.soh_resets, 1u);
  EXPECT_FLOAT_EQ(bench.sim.published_soh_pct, 100.0f);

  //Polling resumes 100 s after the reset. The LBC then publishes 100 %, but the SOH the firmware
  //reports is derived from the measured capacity, which the reset leaves alone.
  bench.run_for(150000);
  EXPECT_EQ(datalayer_extended.nissanleaf.battery_SOHavg_pptt, 10000);
  EXPECT_NEAR(datalayer.battery.status.soh_pptt, 8000, 10);
}

TEST(NissanLeafSimulator, RejectedSecurityKeyIsReportedAsFailedChallenge) {
  LeafBench bench(LeafBatterySimulator::AZE0, 24);
  bench.sim.reject_security_key = true;
  bench.run_for(30000);

  bench.battery.reset_SOH();
  bench.run_for(3000);

  EXPECT_TRUE(datalayer_extended.nissanleaf.challengeFailed);
  EXPECT_EQ(bench.sim.stats.soh_resets, 0u);
  EXPECT_FLOAT_EQ(bench.sim.published_soh_pct, 90.0f);
}

TEST(NissanLeafSimulator, CorruptCrcIsCountedAndNotDecoded) {
  LeafBench bench(LeafBatterySimulator::ZE1, 40);
  bench.sim.corrupt_crc = true;
  bench.run_for(2000);

  EXPECT_GT(datalayer.battery.status.CAN_error_counter, 100);
  EXPECT_EQ(datalayer_extended.nissanleaf.StatusSeen & 0x03, 0);  //Neither 0x1DB nor 0x55B accepted
}

TEST(NissanLeafSimulator, HeldBalancingSetIsMirroredOnTheCellPage) {
  LeafBench bench(LeafBatterySimulator::ZE1, 40);
  bench.sim.balancing = LeafBatterySimulator::BALANCING_HOLDING;
  bench.run_for(30000);

  uint8_t flagged = 0;
  for (uint8_t i = 0; i < LeafBatterySimulator::CELL_COUNT; i++) {
    bool expected = bench.sim.cell_offset_mV[i] > 0;
    EXPECT_EQ(datalayer.battery.status.cell_balancing_status[i], expected) << "cell " << (int)i;
    flagged += expected ? 1 : 0;
  }
  EXPECT_GT(flagged, 10);
}
