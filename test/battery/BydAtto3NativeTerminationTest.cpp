#include <gtest/gtest.h>
#include <memory>
#include <vector>
#include "../../Software/src/battery/BATTERIES.h"
#include "../../Software/src/devboard/safety/parallel_safety.h"
#include "../../Software/src/devboard/safety/safety.h"
#include "../../Software/src/inverter/BYD-CAN.h"
#include "../../Software/src/inverter/INVERTERS.h"

#include "../../Software/src/battery/BYD-ATTO-3-BATTERY.h"
#include "../../Software/src/battery/BYD-ATTO-3-DUAL-PACK.h"
#include "../../Software/src/communication/contactorcontrol/comm_contactorcontrol.h"
#include "../../Software/src/datalayer/battery_aggregate.h"
#include "../../Software/src/devboard/utils/events.h"

extern uint8_t computeBydChecksum(const uint8_t* bytes);
void clear_transmitted_frames();
const std::vector<CAN_frame>& get_transmitted_frames();
const std::vector<CAN_Interface>& get_transmitted_interfaces();

namespace {

CAN_frame frame(uint32_t id, std::initializer_list<uint8_t> bytes) {
  CAN_frame result = {};
  result.ID = id;
  result.DLC = 8;
  size_t i = 0;
  for (uint8_t byte : bytes) {
    result.data.u8[i++] = byte;
  }
  result.data.u8[7] = computeBydChecksum(result.data.u8);
  return result;
}

class BydNativeTerminationTest : public testing::TestWithParam<int> {
 protected:
  std::unique_ptr<BydAttoBattery> packs[2];
  DATALAYER_BATTERY_TYPE* data[2] = {&datalayer.battery, &datalayer.battery2};
  DATALAYER_INFO_BYDATTO3* extended[2] = {&datalayer_extended.bydAtto3, &datalayer_extended.bydAtto3_2};
  uint8_t mode[2] = {0x86, 0x86};
  int16_t current[2] = {50, 50};
  uint16_t top[2] = {3600, 3600};
  uint16_t bottom[2] = {3500, 3500};
  uint32_t now = 10000;
  bool feed[2] = {true, true};
  uint16_t voltage[2] = {4260, 4260};
  uint8_t soc[2] = {80, 80};                 // 0x444 byte 5, the BMS whole-percent SOC
  bool full[2] = {false, false};             // the BMS has called the pack full
  uint16_t bms_charge[2] = {1000, 1000};     // 0x345 allowed charge, 0.1 kW
  uint16_t bms_discharge[2] = {1000, 1000};  // 0x345 allowed discharge, 0.1 kW
  uint8_t temp_max[2] = {65, 65};            // 0x447 highest cell temperature, +40 offset
  uint16_t soc_tenths[2] = {800, 800};       // 0x447 SOC in 0.1 %, the one the datalayer reports
  bool run_safety = false;                   // also run update_machineryprotection() each tick
  int values_every = 1;                      // ticks per values pass; 10 = the firmware's 1 s cadence
  uint32_t tick_count = 0;
  // Fail if a contactor opens while the inverter is told anything but zero, or closes onto the other
  // pack's live bus with the two voltages more than a volt apart.
  bool check_moves = false;
  uint32_t precharge_delay_ms = 0;  // from a close request to the BMS showing its precharge
  bool last_closed[2] = {true, true};
  int opens[2] = {0, 0};
  bool bad438[2] = {false, false};  // 0x438 disagrees with 0x444, so the fine voltage reads 0
  bool model_contactors = false;
  uint32_t closing_since[2] = {};
  using BankState = BydDualPackCoordinator::State;
  bool old_contactor_control;
  bool old_filter, old_taper;
  CAN_Interface old_primary_interface;

  void SetUp() override {
    old_filter = inverter_low_pass_filter;
    old_taper = charge_taper_soc;
    inverter_low_pass_filter = charge_taper_soc = false;
    emulator_pause_request_ON = false;
    datalayer = DataLayer();
    datalayer.system.info.CPU_free_heap = 100000;
    init_events();
    reset_all_events();
    for (int i = 0; i < 2; ++i) {
      *extended[i] = {};
      extended[i]->native_termination_enabled = true;
      extended[i]->balancing_hold_minutes = 30;
    }
    user_selected_second_battery = true;
    old_contactor_control = contactor_control_enabled;
    contactor_control_enabled = false;
    old_primary_interface = can_config.battery;
    can_config.battery = CAN_Interface::CAN_NATIVE;
    datalayer.system.status.system_status = ACTIVE;
    datalayer.system.status.inverter_allows_contactor_closing = true;
    datalayer.system.info.equipment_stop_active = false;
    packs[0] = std::make_unique<BydAttoBattery>();
    packs[1] = std::make_unique<BydAttoBattery>(data[1], extended[1], CAN_Interface::CAN_ADDON_MCP2515);
    packs[1]->battery_index = 2;  // as setup_battery() assigns it
    battery = packs[0].get();
    battery2 = packs[1].get();
    for (int i = 0; i < 2; ++i) {
      packs[i]->setup();
      for (uint8_t mux = 0; mux < 42; ++mux) {
        packs[i]->handle_incoming_can_frame(frame(0x43D, {mux, 0xAC, 0x0D, 0xAC, 0x0D, 0xAC, 0x0D}));
      }
      packs[i]->handle_incoming_can_frame(frame(0x43A, {126, 10, 0x88, 0x13}));  // cells, modules, 5000 Ohm/V
    }
    datalayer.system.info.configured_batteries = 2;
    battery2_detected = true;
    byd_dual_pack.configure(packs[0].get(), packs[1].get());  // as setup_battery() does for two BYD packs
    clear_transmitted_frames();
    set_millis64(now);
  }

  void TearDown() override {
    byd_dual_pack.configure(nullptr, nullptr);
    battery2_detected = false;
    battery = battery2 = nullptr;
    inverter_low_pass_filter = old_filter;
    charge_taper_soc = old_taper;
    emulator_pause_request_ON = false;
    packs[0].reset();
    packs[1].reset();
    user_selected_second_battery = false;
    contactor_control_enabled = old_contactor_control;
    can_config.battery = old_primary_interface;
    datalayer_extended = DataLayerExtended();
    reset_all_events();
    clear_transmitted_frames();
    set_millis64(0);
  }

  void telemetry(int i) {
    if (!feed[i])
      return;
    // 0x444 uses discharge-positive current with a 5000 offset; the datalayer is charge-positive.
    const uint16_t raw_current = 5000 - current[i];
    // 0x344 byte 2 low nibble, the BMS charge state: 1 charging, 2 finished, F none
    const uint8_t charge_state = (mode[i] & 0x01) ? 0x01 : (full[i] ? 0x02 : 0x0F);
    // Byte 1 bit 0x40 is the BMS closing, precharging or running; an open, idle pack does not show it.
    const uint8_t running = (mode[i] & 0xC0) ? 0x41 : 0x01;
    packs[i]->handle_incoming_can_frame(frame(0x344, {mode[i], running, charge_state}));
    packs[i]->handle_incoming_can_frame(frame(0x444, {uint8_t(voltage[i] / 10), uint8_t((voltage[i] / 10) >> 8),
                                                      uint8_t(raw_current), uint8_t(raw_current >> 8), 99, soc[i]}));
    packs[i]->handle_incoming_can_frame(
        frame(0x446, {1, uint8_t(bottom[i]), uint8_t(bottom[i] >> 8), 0, 2, uint8_t(top[i]), uint8_t(top[i] >> 8)}));
    packs[i]->handle_incoming_can_frame(frame(0x345, {uint8_t(bms_discharge[i]), uint8_t(bms_discharge[i] >> 8),
                                                      uint8_t(bms_charge[i]), uint8_t(bms_charge[i] >> 8), 1}));
    const uint16_t v438 = bad438[i] ? voltage[i] + 200 : voltage[i];
    packs[i]->handle_incoming_can_frame(frame(0x438, {0, 0, 0, 0, 0, uint8_t(v438), uint8_t(v438 >> 8)}));
    packs[i]->handle_incoming_can_frame(
        frame(0x447, {1, 65, 2, temp_max[i], uint8_t(soc_tenths[i]), uint8_t(soc_tenths[i] >> 8), 65}));
  }

  void tick() {
    now += 100;
    set_millis64(now);
    clear_transmitted_frames();
    const bool values = (++tick_count % values_every) == 0;
    for (int i = 0; i < 2; ++i)
      telemetry(i);
    for (int i = 0; i < 2; ++i) {
      packs[i]->transmit_can(now);
      if (values)
        packs[i]->update_values();
      // A feedback model, not a claim about real BMS timing or contactor behaviour.
      if (model_contactors) {
        if (extended[i]->contactor_control_state == 5 || (extended[i]->contactor_control_state == 4 && mode[i] == 0x44))
          mode[i] = 0;
        if (extended[i]->contactor_control_state == 0 && !(mode[i] & 0x80)) {
          if (!closing_since[i])
            closing_since[i] = now;
          const uint32_t since = now - closing_since[i];
          mode[i] = since > precharge_delay_ms + 1200 ? 0x86 : since >= precharge_delay_ms ? 0x44 : 0;
        } else {
          closing_since[i] = 0;
        }
      }
    }
    if (values) {  // in Software.cpp's order
      check_parallel_battery_safety(2);
      update_aggregate_values();  // the end of update_calculated_values()
      if (run_safety)
        update_machineryprotection(now);
      combine_pack_limits();
      update_aggregate_limits();  // what the inverter is told
    }
    for (int i = 0; i < 2; ++i) {
      const bool is_closed = mode[i] & 0x80;
      if (is_closed == last_closed[i])
        continue;
      last_closed[i] = is_closed;
      if (!is_closed)
        ++opens[i];
      if (!check_moves)
        continue;
      if (is_closed && (mode[1 - i] & 0x80)) {
        EXPECT_LE(std::abs(int(voltage[0]) - int(voltage[1])), 10) << "pack " << i << " closed unmatched, t=" << now;
      } else {
        EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0) << "pack " << i << " moved under charge, t=" << now;
        EXPECT_EQ(datalayer.aggregate.max_discharge_power_W, 0) << "pack " << i << " moved under discharge, t=" << now;
      }
    }
  }

  void run_for(uint32_t duration) {
    for (uint32_t elapsed = 0; elapsed < duration; elapsed += 100) {
      tick();
    }
  }

  void start_both() {
    soc[0] = soc[1] = 80;
    full[0] = full[1] = false;
    run_for(34000);  // Closed/drive-ready, then 30s of charging before requesting a session.
    ASSERT_EQ(extended[0]->charge_session_state, 2);
    ASSERT_EQ(extended[1]->charge_session_state, 2);
    mode[0] = mode[1] = 0x85;
    tick();
    ASSERT_EQ(extended[0]->charge_session_state, 3);
    ASSERT_EQ(extended[1]->charge_session_state, 3);
  }

  // The Atto's own order: grant counts down to 0, SOC reads 100, then the charge flag clears with
  // the finished verdict in the same 0x344 frame.
  void terminate(int i) {
    top[i] = 3745;
    tick();                     // charging into the band, the BMS still reporting it is charging
    packs[i]->update_values();  // on a real charge the band reading reached the datalayer minutes ago
    packs[i]->handle_incoming_can_frame(frame(0x347, {0, 0x16}));  // the Atto counts down through 0x16
    packs[i]->handle_incoming_can_frame(frame(0x345, {0xE8, 0x03, 0xE8, 0x03, 0}));
    packs[i]->handle_incoming_can_frame(frame(0x347, {0, 0}));
    packs[i]->update_values();
    soc[i] = 100;
    full[i] = true;
    mode[i] &= ~0x01;
    tick();  // the flag clears with the verdict
    tick();  // and BE acts on it on its next pass
  }

  bool sent(uint32_t id, CAN_Interface bus) {
    const auto& frames = get_transmitted_frames();
    const auto& interfaces = get_transmitted_interfaces();
    for (size_t i = 0; i < frames.size(); ++i) {
      if (frames[i].ID == id && interfaces[i] == bus) {
        return true;
      }
    }
    return false;
  }
};

TEST_P(BydNativeTerminationTest, EitherPackCanFinishWithoutMarkingTheOtherFull) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  const int finished = GetParam();
  const int other = 1 - finished;
  terminate(finished);
  EXPECT_EQ(data[finished]->status.max_charge_power_W, 0);
  EXPECT_GT(data[other]->status.max_charge_power_W, 0);
  EXPECT_EQ(extended[finished]->termination_cell_max_mV, 3745);
  EXPECT_EQ(extended[other]->termination_cell_max_mV, 0);

  // The inverter stops bank current. The other BMS clears its charge flag without a grant-zero edge.
  current[0] = current[1] = 0;
  mode[0] = mode[1] = 0x84;
  run_for(5000);
  EXPECT_EQ(extended[0]->charge_session_state, 5);
  EXPECT_EQ(extended[1]->charge_session_state, 5);
  EXPECT_EQ(extended[other]->termination_cell_max_mV, 0);
  EXPECT_EQ(data[finished]->status.max_charge_power_W, 0);
  EXPECT_GT(data[finished]->status.max_discharge_power_W, 0);
  EXPECT_GT(data[other]->status.max_discharge_power_W, 0);
  EXPECT_TRUE(sent(0x36D, CAN_Interface::CAN_NATIVE));
  EXPECT_TRUE(sent(0x36D, CAN_Interface::CAN_ADDON_MCP2515));

  // Cell relaxation and discharge in only the other pack must not rearm the finished pack.
  top[finished] = 3400;
  current[other] = -30;
  run_for(31000);
  EXPECT_EQ(data[finished]->status.max_charge_power_W, 0);
  current[finished] = -30;
  run_for(31000);
  EXPECT_GT(data[finished]->status.max_charge_power_W, 0);
  current[0] = current[1] = 50;
  run_for(31000);
  EXPECT_NE(extended[finished]->charge_session_state, 5);
  EXPECT_EQ(extended[other]->termination_cell_max_mV, 0);
}

// The setting is bank-wide and lives with battery 1. Battery 2's own copy defaults to on and is never
// loaded, so it must not keep pack 2 charging natively once the user has turned the feature off.
TEST_F(BydNativeTerminationTest, BankSettingOffStopsBothPacksRegardlessOfPack2sOwnCopy) {
  extended[0]->native_termination_enabled = false;
  extended[1]->native_termination_enabled = true;
  run_for(34000);
  EXPECT_EQ(extended[0]->charge_session_state, 0);
  EXPECT_EQ(extended[1]->charge_session_state, 0);
}

TEST_F(BydNativeTerminationTest, DisablingDuringChargeRestsBothPacksAndKeepsThemClosed) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  extended[0]->native_termination_enabled = false;
  tick();
  for (int i = 0; i < 2; ++i) {
    EXPECT_EQ(extended[i]->charge_session_state, 5);
    EXPECT_EQ(extended[i]->termination_cell_max_mV, 0);
    EXPECT_GT(data[i]->status.max_discharge_power_W, 0);
  }
}

TEST_F(BydNativeTerminationTest, BankUserLimitBelowTailPreventsBothSessions) {
  datalayer.battery_settings.max_user_set_charge_dA = 40;
  run_for(40000);
  EXPECT_EQ(extended[0]->charge_session_state, 0);
  EXPECT_EQ(extended[1]->charge_session_state, 0);
  EXPECT_LE(data[1]->status.max_charge_power_W, 1704);  // 4A at 426V
}

TEST_F(BydNativeTerminationTest, EachPackRunsItsSessionOnItsOwnBus) {
  run_for(34000);
  for (auto id : {0x24A, 0x47E, 0x36A, 0x36D}) {
    EXPECT_TRUE(sent(id, CAN_Interface::CAN_NATIVE)) << std::hex << id;
    EXPECT_TRUE(sent(id, CAN_Interface::CAN_ADDON_MCP2515)) << std::hex << id;
  }
}

TEST_F(BydNativeTerminationTest, TerminationEventsKeepEachPacksSpread) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  bottom[0] = 3625;
  terminate(0);
  terminate(1);
  EXPECT_EQ(get_event_pointer(EVENT_BYD_CHARGE_TERMINATED)->data, 12);
  EXPECT_EQ(get_event_pointer(EVENT_BYD_CHARGE_TERMINATED_BAT2)->data, 24);
  EXPECT_EQ(get_event_pointer(EVENT_BYD_CHARGE_TERMINATED)->state, EVENT_STATE_ACTIVE);
  EXPECT_EQ(get_event_pointer(EVENT_BYD_CHARGE_TERMINATED_BAT2)->state, EVENT_STATE_ACTIVE);
}

TEST_P(BydNativeTerminationTest, ElevatedRailsSurviveOpeningUntilCellsRelax) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  const int finished = GetParam();
  terminate(finished);
  current[0] = current[1] = 0;
  mode[0] = mode[1] = 0x84;
  run_for(5000);
  EXPECT_EQ(data[finished]->info.max_cell_voltage_mV, 3780);
  EXPECT_EQ(data[finished]->info.max_design_voltage_dV, 4762);
  packs[finished]->request_open_contactors();
  run_for(5500);
  mode[finished] = 0;
  tick();
  EXPECT_EQ(extended[finished]->charge_session_state, 0);
  top[finished] = 3700;
  bottom[finished] = 3600;
  tick();
  EXPECT_EQ(data[finished]->info.max_cell_voltage_mV, 3780);
  top[finished] = 3600;
  tick();
  EXPECT_EQ(data[finished]->info.max_cell_voltage_mV, 3650);
  EXPECT_EQ(data[finished]->info.max_design_voltage_dV, 4599);
}

TEST_F(BydNativeTerminationTest, SecondPackTabShowsItsOwnSessionButNotTheBankControls) {
  BydAtto3HtmlRenderer primary(extended[0]);
  BydAtto3HtmlRenderer secondary(extended[1], "2");
  const std::string first = primary.get_status_html().c_str();
  const std::string second = secondary.get_status_html().c_str();
  EXPECT_EQ(second.find("Not available on the second battery"), std::string::npos);
  EXPECT_NE(second.find("Charge session:"), std::string::npos);
  EXPECT_NE(second.find("Last termination:"), std::string::npos);
  EXPECT_NE(first.find("id='nativeTerm'"), std::string::npos);
  EXPECT_EQ(second.find("id='nativeTerm2'"), std::string::npos);
  EXPECT_EQ(second.find("id='balancingEnabled'"), std::string::npos);
}

// Balancing off: no contactor ever cycles, and the first pack to finish ends the charge for both,
// because the inverter is told the lower of the two limits.
TEST_P(BydNativeTerminationTest, BalancingOffFirstFinishEndsTheChargeWithoutOpeningAnything) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  terminate(GetParam());
  current[0] = current[1] = 0;
  mode[0] = mode[1] = 0x84;
  run_for(20000);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Off);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
  EXPECT_GT(datalayer.aggregate.max_discharge_power_W, 0);
  for (int i = 0; i < 2; ++i) {
    EXPECT_TRUE(mode[i] & 0x80);
    EXPECT_FALSE(data[i]->status.off_dc_link);
    EXPECT_EQ(extended[i]->balancing_state, 0);  // the single-pack cycle is never used with two packs
  }
}

// With balancing off the first pack to finish ends the charge for both, so it ends a forced full charge too.
TEST_P(BydNativeTerminationTest, BalancingOffEitherPackEndsAForcedFullCharge) {
  datalayer.battery_settings.soc_scaling_active = true;
  extended[0]->full_charge_every_days = 1;
  extended[0]->full_charge_hours = 24;
  ASSERT_NO_FATAL_FAILURE(start_both());
  ASSERT_TRUE(datalayer.battery_settings.soc_window_top_lifted);
  terminate(GetParam());
  run_for(200);
  EXPECT_FALSE(datalayer.battery_settings.soc_window_top_lifted);
  EXPECT_EQ(extended[0]->full_charge_hours, 0);
}

TEST_P(BydNativeTerminationTest, StaleDischargeCannotRearmACompletedPack) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  const int done = GetParam();
  terminate(done);
  mode[0] = mode[1] = 0x84;
  current[0] = current[1] = 0;
  run_for(5000);
  current[done] = -30;
  tick();
  feed[done] = false;
  run_for(32000);
  EXPECT_EQ(data[done]->status.max_charge_power_W, 0);
  feed[done] = true;
  run_for(29000);
  EXPECT_EQ(data[done]->status.max_charge_power_W, 0);
  run_for(2000);
  EXPECT_GT(data[done]->status.max_charge_power_W, 0);
}

// Turning balancing on while a driver is still precharging on its own must not let that close finish
// without the bank's checks: the bank cancels it and closes the packs itself.
TEST_F(BydNativeTerminationTest, TurningBalancingOnCancelsAnUnmanagedCloseInProgress) {
  datalayer.battery_settings.soc_scaling_active = false;
  model_contactors = true;
  current[0] = current[1] = 0;
  run_for(5000);
  ASSERT_EQ(byd_dual_pack.get_state(), BankState::Off);
  datalayer.system.status.inverter_allows_contactor_closing = false;
  run_for(15000);
  ASSERT_FALSE(mode[0] & 0x80);
  ASSERT_FALSE(mode[1] & 0x80);
  datalayer.system.status.inverter_allows_contactor_closing = true;
  tick();
  ASSERT_EQ(extended[1]->contactor_control_state, 0);  // its own driver is precharging it
  model_contactors = false;                            // precharge feedback lingers after the standby request
  extended[0]->balancing_enabled = true;
  tick();
  EXPECT_EQ(extended[1]->contactor_control_state, 4);
  EXPECT_FALSE(mode[1] & 0x80);
  run_for(1000);
  ASSERT_EQ(byd_dual_pack.get_state(), BankState::Starting);
  ASSERT_NE(extended[0]->contactor_control_state, 0);
  mode[0] = mode[1] = 0;  // both BMSs acknowledge standby after the cancellation
  model_contactors = true;
  for (int k = 0; k < 1500 && byd_dual_pack.get_state() != BankState::Parallel; ++k)
    tick();
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Parallel);
}

class BydCoordinatedTest : public BydNativeTerminationTest {
 protected:
  void SetUp() override {
    BydNativeTerminationTest::SetUp();
    datalayer.battery_settings.soc_scaling_active = false;  // NVM default; DataLayer() defaults it on
    extended[0]->balancing_enabled = true;
    extended[0]->balancing_hold_minutes = 1;
    model_contactors = true;
    byd_dual_pack.configure(packs[0].get(), packs[1].get());
  }
  void until(BankState expected, uint32_t timeout = 150000) {
    for (uint32_t elapsed = 0; elapsed < timeout && byd_dual_pack.get_state() != expected; elapsed += 100)
      tick();
    ASSERT_EQ(byd_dual_pack.get_state(), expected) << "reason=" << static_cast<int>(byd_dual_pack.get_reason());
  }
  void finish(int i) {
    terminate(i);
    mode[i] = 0x84;
    current[0] = current[1] = 0;
  }
};

// A forced full charge is for both packs: the SOC window stays lifted until the second has finished too.
TEST_P(BydCoordinatedTest, AForcedFullChargeLastsUntilBothPacksHaveTerminated) {
  datalayer.battery_settings.soc_scaling_active = true;
  extended[0]->full_charge_every_days = 1;
  extended[0]->full_charge_hours = 24;
  ASSERT_NO_FATAL_FAILURE(start_both());
  ASSERT_TRUE(datalayer.battery_settings.soc_window_top_lifted);
  const int first = GetParam(), second = 1 - first;
  finish(first);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  EXPECT_TRUE(datalayer.battery_settings.soc_window_top_lifted);
  EXPECT_EQ(extended[0]->full_charge_hours, 24);
  finish(second);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Settling));
  EXPECT_FALSE(datalayer.battery_settings.soc_window_top_lifted);
  EXPECT_EQ(extended[0]->full_charge_hours, 0);
}

TEST_P(BydCoordinatedTest, BothPacksTerminateHoldAndRejoinInEitherOrder) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  const int first = GetParam(), second = 1 - first;
  finish(first);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  EXPECT_FALSE(mode[first] & 0x80);
  EXPECT_TRUE(mode[second] & 0x80);
  EXPECT_TRUE(data[first]->status.off_dc_link);
  EXPECT_FALSE(data[second]->status.off_dc_link);
  EXPECT_EQ(byd_dual_pack.completed_packs(), 1 << first);
  EXPECT_GT(datalayer.aggregate.max_charge_power_W, 0);     // the open pack no longer holds the other at zero
  EXPECT_GT(datalayer.aggregate.max_discharge_power_W, 0);  // and the finishing pack still runs the house
  EXPECT_TRUE(datalayer.system.status.dc_bus_live);
  EXPECT_EQ(extended[first]->charge_session_state, 0);
  run_for(62000);
  EXPECT_EQ(byd_dual_pack.held_packs(), 1 << first);

  // The second comes off for its own hold with the first still open, as a lone pack would.
  finish(second);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Settling));
  const uint32_t settled_at = now;
  EXPECT_FALSE(mode[0] & 0x80);
  EXPECT_FALSE(mode[1] & 0x80);
  EXPECT_FALSE(datalayer.system.status.dc_bus_live);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
  EXPECT_EQ(datalayer.aggregate.max_discharge_power_W, 0);
  // After its hold the second, which finished higher, goes back on first. The first rejoins once
  // the two match.
  ASSERT_NO_FATAL_FAILURE(until(BankState::Converging));
  EXPECT_GE(now - settled_at, 60000u);
  EXPECT_TRUE(mode[second] & 0x80);
  EXPECT_FALSE(mode[first] & 0x80);
  EXPECT_TRUE(data[first]->status.off_dc_link);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Complete));
  EXPECT_EQ(byd_dual_pack.completed_packs(), 3);
  EXPECT_EQ(byd_dual_pack.held_packs(), 3);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
  EXPECT_GT(datalayer.aggregate.max_discharge_power_W, 0);
  for (int i = 0; i < 2; ++i) {
    EXPECT_TRUE(mode[i] & 0x80);
    EXPECT_FALSE(data[i]->status.off_dc_link);
    EXPECT_EQ(extended[i]->balancing_state, 0);
  }
  current[first] = -30;
  run_for(32000);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Complete);
  EXPECT_EQ(data[second]->status.max_charge_power_W, 0);  // its own inhibit, not the coordinator's
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
  current[first] = 0;  // discharges do not overlap
  current[second] = -30;
  run_for(32000);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Parallel);
  EXPECT_EQ(byd_dual_pack.completed_packs(), 0);
  current[0] = current[1] = 50;
  top[0] = top[1] = 3600;
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(second);  // next cycle, opposite completion order
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  finish(first);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Complete, 300000));
  EXPECT_EQ(byd_dual_pack.held_packs(), 3);
}

// Opening a finished pack must not clear its full-pack inhibit, so whichever pack re-closes last
// cannot restart a charge - even with its charge flag raised and current on offer.
TEST_P(BydCoordinatedTest, PackThatReclosesLastDoesNotRecharge) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  const int early = GetParam(), late = 1 - early;  // `early` finishes first, so it re-closes last
  finish(early);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  finish(late);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Converging));
  EXPECT_TRUE(mode[late] & 0x80);
  EXPECT_FALSE(mode[early] & 0x80);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Complete));

  mode[0] = mode[1] = 0x85;
  current[0] = current[1] = 50;
  run_for(34000);
  for (int i = 0; i < 2; ++i) {
    EXPECT_EQ(extended[i]->charge_session_state, 0) << "pack " << i;
    EXPECT_EQ(data[i]->status.max_charge_power_W, 0) << "pack " << i;
  }

  // Discharging `late` re-arms it, leaving only `early`'s own inhibit in the way.
  mode[0] = mode[1] = 0x84;
  current[early] = 0;
  current[late] = -30;
  run_for(32000);
  EXPECT_EQ(byd_dual_pack.completed_packs(), 1 << early);
  EXPECT_GT(data[late]->status.max_charge_power_W, 0);
  current[late] = 0;
  mode[early] = 0x85;
  current[early] = 50;
  run_for(34000);
  EXPECT_EQ(extended[early]->charge_session_state, 0);
  EXPECT_EQ(data[early]->status.max_charge_power_W, 0);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
}

TEST_F(BydCoordinatedTest, EqualAndOppositeCurrentsCannotAuthorizeOpening) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(0);
  current[0] = 30;
  current[1] = -30;
  run_for(125000);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Blocked);
  EXPECT_TRUE(mode[0] & 0x80);
  EXPECT_TRUE(mode[1] & 0x80);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
  EXPECT_EQ(datalayer.aggregate.max_discharge_power_W, 0);
  EXPECT_EQ(get_event_pointer(EVENT_BYD_BANK_COORD_BLOCKED)->state, EVENT_STATE_ACTIVE);
  EXPECT_TRUE(byd_dual_pack.recovery_available());
  const std::string first = BydAtto3HtmlRenderer(extended[0]).get_status_html().c_str();
  const std::string second = BydAtto3HtmlRenderer(extended[1], "2").get_status_html().c_str();
  EXPECT_NE(first.find("onclick='bankRecover()'"), std::string::npos);
  EXPECT_EQ(second.find("Two-pack bank:"), std::string::npos);
}

// No current can flow with both packs open, so a reconnect gated on matching voltages could never
// be satisfied. The higher pack goes back on alone; the other is never bonded to it unequal.
TEST_F(BydCoordinatedTest, BootWithBothPacksOpenAndMismatchedClosesOnlyTheHigherPack) {
  mode[0] = mode[1] = 0;
  current[0] = current[1] = 0;
  voltage[0] = 4240;
  run_for(20000);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Converging);
  EXPECT_TRUE(mode[1] & 0x80);
  EXPECT_FALSE(mode[0] & 0x80);
  EXPECT_TRUE(data[0]->status.off_dc_link);
  voltage[1] = voltage[0];
  ASSERT_NO_FATAL_FAILURE(until(BankState::Parallel));
  EXPECT_TRUE(mode[0] & 0x80);
  EXPECT_FALSE(data[0]->status.off_dc_link);
}

TEST_F(BydCoordinatedTest, TransientStopDoesNotLatchTheBankOff) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  datalayer.system.status.inverter_allows_contactor_closing = false;
  current[0] = current[1] = 0;  // model the inverter responding to the zero limits
  run_for(3000);
  EXPECT_NE(byd_dual_pack.get_state(), BankState::Blocked);
  datalayer.system.status.inverter_allows_contactor_closing = true;
  run_for(20000);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Parallel);
  EXPECT_GT(datalayer.aggregate.max_discharge_power_W, 0);
}

TEST_F(BydCoordinatedTest, MismatchedPacksDegradeToOneConnectedPackRatherThanStranding) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(0);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  voltage[0] = 4240;  // pack 0 ends the cycle two volts low and will not match on reconnect
  finish(1);
  run_for(180000);
  // The last pack to finish carries the house alone, and discharging it is what closes the gap.
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Converging);
  EXPECT_EQ(byd_dual_pack.get_reason(), BydDualPackCoordinator::Reason::Voltage);
  EXPECT_TRUE(mode[1] & 0x80);
  EXPECT_FALSE(mode[0] & 0x80);
  EXPECT_TRUE(datalayer.system.status.dc_bus_live);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);  // the connected pack is full
  EXPECT_GT(datalayer.aggregate.max_discharge_power_W, 0);
  voltage[1] = voltage[0];
  ASSERT_NO_FATAL_FAILURE(until(BankState::Complete));
  EXPECT_TRUE(mode[0] & 0x80);
  EXPECT_TRUE(mode[1] & 0x80);
}

TEST_F(BydCoordinatedTest, StaleIsolatedPackStopsBankAndCannotBeManuallyClosed) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(0);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  feed[0] = false;
  run_for(4000);
  // Nothing is moving, so the bank waits for fresh readings rather than latching off.
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::FinishingOther);
  EXPECT_EQ(byd_dual_pack.get_reason(), BydDualPackCoordinator::Reason::Telemetry);
  EXPECT_FALSE(data[0]->status.off_dc_link);  // stale: back in the aggregate, where it stops the bank
  packs[0]->request_close_contactors();
  run_for(3000);
  EXPECT_FALSE(mode[0] & 0x80);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
  EXPECT_EQ(datalayer.aggregate.max_discharge_power_W, 0);
}

TEST_F(BydCoordinatedTest, MissingCloseFeedbackStopsWithoutRetrying) {
  mode[0] = mode[1] = 0;
  current[0] = current[1] = 0;
  model_contactors = false;
  run_for(30000);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Blocked);
  EXPECT_EQ(byd_dual_pack.get_reason(), BydDualPackCoordinator::Reason::Contactor);
  run_for(45000);
  EXPECT_EQ(extended[0]->contactor_control_state, 4);
  EXPECT_EQ(extended[1]->contactor_control_state, 4);
}

TEST_F(BydCoordinatedTest, NativeTerminationOffKeepsTheBankFromArming) {
  extended[0]->native_termination_enabled = false;
  run_for(34000);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Starting);
  EXPECT_EQ(byd_dual_pack.get_reason(), BydDualPackCoordinator::Reason::Configuration);
  EXPECT_EQ(extended[0]->charge_session_state, 0);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
}

TEST_P(BydCoordinatedTest, BootAdoptsEitherSingleClosedPack) {
  const int live = GetParam();
  mode[1 - live] = 0;
  current[0] = current[1] = 0;
  voltage[live] = 4300;
  run_for(3000);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Converging);
  EXPECT_TRUE(mode[live] & 0x80);
  EXPECT_FALSE(mode[1 - live] & 0x80);
  EXPECT_GT(datalayer.aggregate.max_discharge_power_W, 0);
  EXPECT_EQ(datalayer.aggregate.voltage_dV, 4300);
}

TEST_P(BydCoordinatedTest, CurrentReturningDuringDriverWaitCancelsOptionalOpen) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(GetParam());
  ASSERT_NO_FATAL_FAILURE(until(BankState::Opening));
  // 1.5 A is below the driver's standalone 2.5 A opening threshold, but above the
  // coordinator's 1 A threshold. Opposite signs must not cancel in this decision.
  current[0] = 15;
  current[1] = -15;
  run_for(7000);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Blocked);
  EXPECT_EQ(byd_dual_pack.get_reason(), BydDualPackCoordinator::Reason::Current);
  EXPECT_TRUE(mode[0] & 0x80);
  EXPECT_TRUE(mode[1] & 0x80);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
  EXPECT_EQ(datalayer.aggregate.max_discharge_power_W, 0);
}

TEST_F(BydCoordinatedTest, DisablingCannotReleaseOwnershipDuringAPendingOpen) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  ASSERT_TRUE(byd_dual_pack.can_disable());
  finish(0);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Opening));
  EXPECT_FALSE(byd_dual_pack.can_disable());
  extended[0]->balancing_enabled = false;
  tick();
  EXPECT_TRUE(byd_dual_pack.owns_contactors());
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Blocked);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
}

TEST_F(BydCoordinatedTest, ResumeWaitsForCommittedShutdownAndFreshOpenFeedback) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  current[0] = current[1] = 0;
  model_contactors = false;  // keep reporting closed after shutdown has been sent
  datalayer.system.status.inverter_allows_contactor_closing = false;
  run_for(5500);
  ASSERT_EQ(extended[0]->contactor_control_state, 3);  // OPENING
  datalayer.system.status.inverter_allows_contactor_closing = true;
  run_for(3000);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Starting);
  EXPECT_EQ(extended[0]->contactor_control_state, 5);  // waiting for open feedback
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
  EXPECT_EQ(datalayer.aggregate.max_discharge_power_W, 0);
  mode[0] = mode[1] = 0;
  model_contactors = true;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Parallel));
}

TEST_P(BydCoordinatedTest, FinishTimeoutPreservesPhysicalInhibitAndDoesNotRepeatIsolation) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  const int done = GetParam();
  finish(done);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  now += 21600000;  // next tick refreshes every telemetry input after the six-hour wait
  tick();
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Converging);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Parallel));
  run_for(15000);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Parallel);
  EXPECT_EQ(byd_dual_pack.completed_packs(), 0);
  EXPECT_EQ(data[done]->status.max_charge_power_W, 0);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
  EXPECT_GT(datalayer.aggregate.max_discharge_power_W, 0);
  current[done] = -30;
  run_for(32000);
  EXPECT_GT(data[done]->status.max_charge_power_W, 0);
}

// A pack left open is not a fault: the connected one runs the house, both ways, for as long as it
// takes. The higher pack goes back on first, even when it finished first, and the house draws it down.
TEST_F(BydCoordinatedTest, HigherPackCarriesTheHouseUntilTheOtherCanRejoin) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(0);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  finish(1);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Settling));
  voltage[1] = 4240;  // the last pack to finish relaxes below its isolated peer
  ASSERT_NO_FATAL_FAILURE(until(BankState::Converging));
  tick();
  EXPECT_EQ(byd_dual_pack.get_reason(), BydDualPackCoordinator::Reason::Voltage);
  EXPECT_TRUE(mode[0] & 0x80);
  EXPECT_FALSE(mode[1] & 0x80);
  EXPECT_FALSE(byd_dual_pack.recovery_available());
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);  // its own full-pack inhibit
  EXPECT_GT(datalayer.aggregate.max_discharge_power_W, 0);
  // An evening's discharge brings it down, and re-arms it for the next charge.
  current[0] = -30;
  voltage[0] = 4260;
  run_for(32000);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Converging);
  EXPECT_GT(datalayer.aggregate.max_charge_power_W, 0);
  EXPECT_GT(datalayer.aggregate.max_discharge_power_W, 0);
  // The discharge carries on to the open pack's voltage, and it joins with that discharge still running.
  voltage[0] = voltage[1];
  for (int k = 0; k < 100 && byd_dual_pack.get_state() != BankState::Parallel; ++k) {
    ASSERT_GT(datalayer.aggregate.max_discharge_power_W, 0) << "tick " << k;
    tick();
  }
  ASSERT_EQ(byd_dual_pack.get_state(), BankState::Parallel);
  EXPECT_TRUE(mode[1] & 0x80);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);  // the rejoined pack is still full
  EXPECT_GT(datalayer.aggregate.max_discharge_power_W, 0);
}

// The load is in the connected pack's own contactors. The open pack's contactor sees only the
// difference between the two voltages, so it joins the moment they match, and the export never stops.
TEST_F(BydCoordinatedTest, APackRejoinsUnderLoadWithoutInterruptingIt) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(0);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  finish(1);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Settling));
  voltage[1] = 4330;  // fresh from its charge, seven volts above the rested pack
  ASSERT_NO_FATAL_FAILURE(until(BankState::Converging));
  current[1] = -210;  // a 9 kW export
  run_for(10000);
  ASSERT_EQ(byd_dual_pack.get_state(), BankState::Converging);
  EXPECT_EQ(byd_dual_pack.get_reason(), BydDualPackCoordinator::Reason::Voltage);
  voltage[1] = voltage[0];  // the load and the fading surface charge bring the bus down to the open pack
  for (int k = 0; k < 100 && byd_dual_pack.get_state() != BankState::Parallel; ++k) {
    ASSERT_GT(datalayer.aggregate.max_discharge_power_W, 0) << "tick " << k;
    tick();
  }
  ASSERT_EQ(byd_dual_pack.get_state(), BankState::Parallel);
  EXPECT_TRUE(mode[0] & 0x80);
  EXPECT_GT(datalayer.aggregate.max_discharge_power_W, 0);
}

// A match only means something if it will still be true when the contactor closes a second or two
// later, so the load has to be steady first.
TEST_F(BydCoordinatedTest, AnUnsteadyLoadDelaysTheRejoin) {
  mode[0] = 0;
  current[0] = 0;
  current[1] = -100;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Converging));
  for (int k = 0; k < 100; ++k) {
    current[1] = (k / 10) % 2 ? -100 : -200;  // 10 A steps, every second
    tick();
  }
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Converging);
  EXPECT_FALSE(mode[0] & 0x80);
  current[1] = -260;
  tick();
  EXPECT_EQ(byd_dual_pack.get_reason(), BydDualPackCoordinator::Reason::Current);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Parallel, 10000));
}

// Nor above 50 A, where a load dropping out mid-close would move the bus by several volts.
TEST_F(BydCoordinatedTest, ARejoinWaitsForTheLoadToComeUnderTheCap) {
  mode[0] = 0;
  current[0] = 0;
  current[1] = -600;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Converging));
  run_for(10000);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Converging);
  EXPECT_EQ(byd_dual_pack.get_reason(), BydDualPackCoordinator::Reason::Current);
  current[1] = -300;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Parallel, 10000));
}

// The BMS takes about a second to start its precharge. A load step in that second calls the close
// off and the bank goes back to waiting: nothing has moved, so nothing needs a person.
TEST_F(BydCoordinatedTest, AVoltageStepBeforeTheBmsMovesCallsTheRejoinOff) {
  precharge_delay_ms = 1000;
  mode[0] = 0;
  current[0] = 0;
  current[1] = -210;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Rejoining));
  voltage[1] = voltage[0] - 40;  // the export drops out and the bus moves four volts
  current[1] = 0;
  run_for(300);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Converging);
  EXPECT_EQ(extended[0]->contactor_control_state, 4);
  EXPECT_FALSE(mode[0] & 0x80);
  EXPECT_GT(datalayer.aggregate.max_discharge_power_W, 0);
  voltage[1] = voltage[0];
  ASSERT_NO_FATAL_FAILURE(until(BankState::Parallel, 10000));
}

// Once the BMS is precharging, the close is committed: interrupting it then is worse than the few
// volts a load step leaves across the contactor.
TEST_F(BydCoordinatedTest, AVoltageStepAfterTheBmsMovesLetsTheCloseFinish) {
  precharge_delay_ms = 1000;
  mode[0] = 0;
  current[0] = 0;
  current[1] = -210;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Rejoining));
  for (int k = 0; k < 30 && mode[0] != 0x44; ++k)
    tick();
  ASSERT_EQ(mode[0], 0x44);
  tick();  // the driver has seen the precharge
  voltage[1] = voltage[0] - 40;
  current[1] = 0;
  for (int k = 0; k < 30 && byd_dual_pack.get_state() == BankState::Rejoining; ++k)
    tick();
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Parallel);
  EXPECT_TRUE(mode[0] & 0x80);
}

TEST_F(BydCoordinatedTest, PermissionLossDuringRejoinCanRecoverWithoutBypassingPrecharge) {
  mode[0] = mode[1] = 0;
  current[0] = current[1] = 0;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Rejoining));
  datalayer.system.status.inverter_allows_contactor_closing = false;
  run_for(1000);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Starting);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
  datalayer.system.status.inverter_allows_contactor_closing = true;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Parallel));
}

// The link a joining pack reports stays low until its own BMS starts precharging, as in the car: a live
// link before that reads as a stuck contactor (P1A3400). Only from the precharge edge does it rise.
TEST_P(BydCoordinatedTest, AJoiningPackHoldsTheLinkLowUntilItsPrechargeEdge) {
  const int joining = GetParam(), live = 1 - joining;
  mode[joining] = 0x20;  // DM pack, also sends 0x343
  voltage[live] = 4267;
  voltage[joining] = 4260;
  current[0] = current[1] = 0;
  precharge_delay_ms = 1000;
  const auto bus = joining ? CAN_Interface::CAN_ADDON_MCP2515 : CAN_Interface::CAN_NATIVE;
  auto link_on_bus = [&](int& v441, int& v343) {
    v441 = v343 = -1;
    const auto& frames = get_transmitted_frames();
    for (size_t i = 0; i < frames.size(); ++i) {
      const auto& f = frames[i];
      if (get_transmitted_interfaces()[i] != bus || (f.ID != 0x441 && f.ID != 0x343))
        continue;
      const int offset = f.ID == 0x441 ? 4 : 1;
      (f.ID == 0x441 ? v441 : v343) = f.data.u8[offset] | (f.data.u8[offset + 1] << 8);
      EXPECT_EQ(f.data.u8[7], computeBydChecksum(f.data.u8));
    }
  };
  int v441, v343;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Converging));
  run_for(1200);
  link_on_bus(v441, v343);
  EXPECT_EQ(v441, 12);  // the floating link, while it waits
  EXPECT_EQ(v343, 0);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Rejoining));
  for (int k = 0; k < 9 && byd_dual_pack.get_state() == BankState::Rejoining; ++k) {
    tick();  // requested, the BMS has not moved yet
    link_on_bus(v441, v343);
    if (v441 >= 0)
      EXPECT_EQ(v441, 12) << "tick " << k;
  }
  for (int k = 0; k < 30 && !(mode[joining] & 0x44); ++k)
    tick();
  ASSERT_TRUE(mode[joining] & 0x44);
  run_for(200);
  ASSERT_EQ(byd_dual_pack.get_state(), BankState::Rejoining);
  link_on_bus(v441, v343);
  EXPECT_GT(v441, 12);
  EXPECT_LE(v441, 425);  // never above the joining pack, less a volt
  EXPECT_GT(v343, 12);
}

TEST_F(BydCoordinatedTest, CorruptFeedbackCannotConfirmMainClosed) {
  mode[0] = 0;
  current[0] = current[1] = 0;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Rejoining));
  feed[0] = false;
  CAN_frame bad = frame(0x344, {0x86, 0x41});
  bad.data.u8[7] ^= 1;
  packs[0]->handle_incoming_can_frame(bad);
  tick();
  ASSERT_EQ(byd_dual_pack.get_state(), BankState::Rejoining);
  run_for(3500);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Blocked);
}

TEST_F(BydCoordinatedTest, LossOfLivePeerDoesNotTurnARejoinIntoABootClose) {
  mode[1] = 0;
  current[0] = current[1] = 0;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Rejoining));
  mode[0] = 0;
  tick();
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Blocked);
  EXPECT_EQ(byd_dual_pack.get_reason(), BydDualPackCoordinator::Reason::Contactor);
}

TEST_F(BydCoordinatedTest, UnexpectedPeerPrechargeBlocksTheFirstClose) {
  mode[0] = mode[1] = 0;
  current[0] = current[1] = 0;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Rejoining));  // equal voltages, pack 0 goes first
  feed[1] = false;
  packs[1]->handle_incoming_can_frame(frame(0x344, {0x22, 0x41}));
  tick();
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Blocked);
  EXPECT_EQ(byd_dual_pack.get_reason(), BydDualPackCoordinator::Reason::Contactor);
}

// An isolated pack that starts precharging by itself while the other finishes is caught at its
// precharge, not a second later when its main contactor reports closed.
TEST_P(BydCoordinatedTest, UnexpectedPrechargeOfTheIsolatedPackBlocksFinishingOther) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  const int first = GetParam();
  finish(first);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  feed[first] = false;
  packs[first]->handle_incoming_can_frame(frame(0x344, {0x44, 0x41}));
  tick();
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Blocked);
  EXPECT_EQ(byd_dual_pack.get_reason(), BydDualPackCoordinator::Reason::Contactor);
}

// A pause must not clear a bank that is waiting for a person.
TEST_F(BydCoordinatedTest, APauseDoesNotClearAStoppedBank) {
  mode[1] = 0;
  current[0] = current[1] = 0;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Rejoining));
  mode[0] = 0;
  tick();
  ASSERT_EQ(byd_dual_pack.get_state(), BankState::Blocked);
  emulator_pause_request_ON = true;
  run_for(1000);
  emulator_pause_request_ON = false;
  run_for(10000);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Blocked);
}

// Parallel packs share one bus voltage, so their cell counts must match; any common count will do.
TEST_F(BydCoordinatedTest, CellCountsMustMatchButAnyCountWorks) {
  packs[1]->handle_incoming_can_frame(frame(0x43A, {104, 8, 0x88, 0x13}));
  run_for(3000);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Starting);
  EXPECT_EQ(byd_dual_pack.get_reason(), BydDualPackCoordinator::Reason::Configuration);
  for (auto& pack : packs)
    pack->handle_incoming_can_frame(frame(0x43A, {200, 17, 0x88, 0x13}));
  ASSERT_NO_FATAL_FAILURE(until(BankState::Parallel));
}

// An SOC window only means the packs seldom reach their own finish. The bank still runs.
TEST_F(BydCoordinatedTest, SocWindowLeavesTheBankRunning) {
  datalayer.battery_settings.soc_scaling_active = true;
  datalayer.battery_settings.max_percentage = 8000;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Parallel, 5000));
  run_for(2000);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Parallel);
  EXPECT_GT(datalayer.aggregate.max_discharge_power_W, 0);
}

// Precharge into a discharged DC link draws current through the closing pack. That is the close
// working, not a reason to abandon it.
TEST_F(BydCoordinatedTest, PrechargeCurrentDoesNotAbortABootClose) {
  mode[0] = mode[1] = 0;
  current[0] = current[1] = 0;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Rejoining));
  for (int k = 0; k < 50; ++k) {  // pack 0 closes first at equal voltages
    current[0] = (mode[0] & 0x80) ? 0 : 30;
    tick();
  }
  EXPECT_NE(byd_dual_pack.get_state(), BankState::Blocked);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Parallel));
}

// Closing within a volt still lets a little current circulate as the two settle. That is the join
// succeeding, so it must not be read as current that forbids the move.
TEST_F(BydCoordinatedTest, EqualisationCurrentAfterARejoinCloseIsNotAFault) {
  mode[1] = 0;
  current[0] = current[1] = 0;
  voltage[1] = 4258;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Rejoining));
  for (int k = 0; k < 50; ++k) {
    if (mode[1] & 0x80) {
      current[0] = 20;
      current[1] = -20;
    }
    tick();
  }
  EXPECT_NE(byd_dual_pack.get_state(), BankState::Blocked);
  current[0] = current[1] = 0;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Parallel));
}

// A pack that was opened and closed again sits with an idle session. Recover after an early block
// must still be able to open it for the hold it never finished.
TEST_F(BydCoordinatedTest, RecoverAfterAnEarlyBlockFinishesTheCycle) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(0);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  mode[1] = 0;  // the connected pack blips open
  tick();
  mode[1] = 0x84;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Blocked, 5000));
  byd_dual_pack.request_recovery();
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther, 60000));
  EXPECT_FALSE(mode[0] & 0x80);
  // The blip ended pack 1's session; with charge on offer again it starts a new one and finishes.
  current[1] = 50;
  for (uint32_t t = 0; t < 60000 && extended[1]->charge_session_state != 2; t += 100)
    tick();
  ASSERT_EQ(extended[1]->charge_session_state, 2);
  mode[1] = 0x85;
  tick();
  finish(1);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Complete, 400000));
}

// The BMS can open its own contactors (a fault, HVIL) while its driver still thinks it is running.
// After Recover the coordinator must be able to close that pack again.
TEST_F(BydCoordinatedTest, APackTheBmsOpenedItselfCanRejoinAfterRecover) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  current[0] = current[1] = 0;
  mode[1] = 0;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Blocked, 5000));
  EXPECT_EQ(byd_dual_pack.get_reason(), BydDualPackCoordinator::Reason::Contactor);
  byd_dual_pack.request_recovery();
  ASSERT_NO_FATAL_FAILURE(until(BankState::Parallel, 60000));
  EXPECT_TRUE(mode[1] & 0x80);
}

// A few seconds without a frame stops all power, but with nothing moving it must not leave the bank
// off until someone presses Recover.
TEST_F(BydCoordinatedTest, ATelemetryGapStopsPowerButDoesNotLatchTheBankOff) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  feed[1] = false;
  run_for(3500);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
  EXPECT_EQ(datalayer.aggregate.max_discharge_power_W, 0);
  EXPECT_NE(byd_dual_pack.get_state(), BankState::Blocked);
  feed[1] = true;
  run_for(2000);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Parallel);
  EXPECT_GT(datalayer.aggregate.max_discharge_power_W, 0);
}

// Quiet time counted before a gap cannot authorise a close on the first fresh reading after it.
TEST_F(BydCoordinatedTest, ATelemetryGapRestartsTheSteadyCount) {
  mode[1] = 0;
  current[0] = current[1] = 0;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Converging));
  feed[0] = feed[1] = false;  // goes stale just before the 3 s of steady match are reached
  run_for(5000);
  feed[0] = feed[1] = true;
  run_for(1000);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Converging);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Rejoining, 10000));
}

// A pause does not open anything. A pack that finished just before it must still be taken off
// afterwards, or its zero charge limit holds the other pack at zero (#2940).
TEST_F(BydCoordinatedTest, APauseJustAfterATerminationStillOpensThatPack) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(0);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Pausing));  // the bank has seen the termination
  opens[0] = opens[1] = 0;
  emulator_pause_request_ON = true;
  run_for(10000);
  emulator_pause_request_ON = false;
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  EXPECT_FALSE(mode[0] & 0x80);
  EXPECT_EQ(byd_dual_pack.completed_packs(), 1);
  finish(1);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Complete, 400000));
  EXPECT_EQ(opens[0], 1);
  EXPECT_EQ(opens[1], 1);
}

// Pausing the bank to open the finished pack also stops current into the other, and its BMS may
// clear its charge flag. That interruption was ours, so its session must not sit out a 15 min backoff.
TEST_F(BydCoordinatedTest, TheOtherPackResumesChargingSoonAfterTheFirstOpens) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(0);
  mode[1] = 0x84;
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  current[1] = 50;
  run_for(40000);
  EXPECT_EQ(extended[1]->charge_session_state, 2);
  mode[1] = 0x85;
  tick();
  EXPECT_EQ(extended[1]->charge_session_state, 3);  // delivering, not merely requested
}

// A pack never heard from is not proof it is gone either: running without it is a battery setting.
TEST_F(BydCoordinatedTest, BalancingStaysOnWhileAPackHasNeverReported) {
  feed[1] = false;
  run_for(65000);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Starting);
  EXPECT_FALSE(byd_dual_pack.can_disable());
}

// Nor do the last readings from a pack gone quiet: closed packs are handed back only on fresh feedback.
TEST_F(BydCoordinatedTest, StaleFeedbackCannotHandBackClosedPacks) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  ASSERT_TRUE(byd_dual_pack.can_disable());
  feed[1] = false;
  run_for(4000);
  EXPECT_FALSE(byd_dual_pack.can_disable());
  feed[1] = true;
  run_for(1000);
  EXPECT_TRUE(byd_dual_pack.can_disable());
}

// With two BYD packs forced recovery is off, balancing or not.
TEST_F(BydNativeTerminationTest, ForcedRecoveryIsOffWithTwoBydPacks) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  ASSERT_EQ(byd_dual_pack.get_state(), BankState::Off);
  datalayer.battery_settings.user_requests_forced_charging_recovery_mode = true;
  tick();
  EXPECT_FALSE(datalayer.battery_settings.user_requests_forced_charging_recovery_mode);
}

// Forced recovery replaces the packs' limits, but with neither pack on the link there is nothing to charge.
TEST_F(BydCoordinatedTest, ForcedRecoveryCannotOfferPowerWithNoPackOnTheLink) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(0);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  finish(1);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Settling));
  datalayer.battery_settings.user_requests_forced_charging_recovery_mode = true;
  tick();
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
  datalayer.battery_settings.user_requests_forced_charging_recovery_mode = false;
}

// The 32-bit millis() rolls over every 49.7 days; a cycle across it must still complete.
TEST_F(BydCoordinatedTest, AFullCycleAcrossTheMillisWrap) {
  now = 0xFFFFFFFFu - 40000u;
  set_millis64(now);
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(0);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  finish(1);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Complete, 400000));
  EXPECT_EQ(byd_dual_pack.held_packs(), 3);
}

TEST_F(BydCoordinatedTest, BothPacksFinishingTogetherStillCycleBoth) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(0);
  finish(1);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Complete, 400000));
  EXPECT_EQ(byd_dual_pack.held_packs(), 3);
  EXPECT_TRUE(mode[0] & 0x80);
  EXPECT_TRUE(mode[1] & 0x80);
}

// A stop while the second pack is holding must not leave the bank re-isolating a pack every minute:
// the cycle finishes with each pack opened once more at most.
TEST_F(BydCoordinatedTest, AStopDuringTheSecondHoldStillCompletesTheCycle) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(0);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  run_for(62000);  // pack 0 has served its hold
  finish(1);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Settling));
  run_for(20000);  // pack 1 is part-way through its own
  datalayer.system.status.inverter_allows_contactor_closing = false;
  run_for(3000);
  datalayer.system.status.inverter_allows_contactor_closing = true;
  opens[0] = opens[1] = 0;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Complete, 400000));
  EXPECT_EQ(byd_dual_pack.held_packs(), 3);
  EXPECT_LE(opens[0], 1);
  EXPECT_LE(opens[1], 1);
}

// Handing the contactors back while both packs are open and apart would let their drivers close both
// blind when a stop releases, or at the next boot.
TEST_F(BydCoordinatedTest, BalancingCannotBeHandedBackWithOpenPacksApart) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(0);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  voltage[0] = 4240;  // the isolated pack has drifted 2 V below
  current[0] = current[1] = 0;
  datalayer.system.info.equipment_stop_active = true;
  run_for(15000);  // the stop opens the connected pack too
  ASSERT_FALSE(mode[0] & 0x80);
  ASSERT_FALSE(mode[1] & 0x80);
  EXPECT_FALSE(byd_dual_pack.can_disable());
  voltage[0] = voltage[1];  // within the rejoin window, closing both is no worse than a rejoin
  tick();
  EXPECT_TRUE(byd_dual_pack.can_disable());
  bad438[0] = bad438[1] = true;  // two unread voltages are not a match
  tick();
  EXPECT_FALSE(byd_dual_pack.can_disable());
  datalayer.system.info.equipment_stop_active = false;
}

// The firmware computes values once a second while the coordinator acts every few milliseconds. Across
// a whole cycle at that cadence, no contactor may open while the inverter is told anything but zero,
// and none may close onto the other pack's bus unless the voltages match.
TEST_P(BydCoordinatedTest, NoUnsafeContactorMovesAtRealCadence) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  values_every = 10;
  check_moves = true;
  const int first = GetParam(), second = 1 - first;
  finish(first);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  run_for(62000);
  finish(second);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Complete, 400000));
  EXPECT_EQ(opens[0], 1);
  EXPECT_EQ(opens[1], 1);
}

// A completed bank still inhibits charging, but a load-dependent voltage difference must
// not repeatedly interrupt discharge once both contactors have closed.
TEST_F(BydCoordinatedTest, TransientVoltageDifferencesAfterBothHoldsDoNotCycleDischarge) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(0);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  finish(1);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Complete));
  values_every = 10;
  run_safety = true;
  for (int second = 0; second < 60; ++second) {
    voltage[1] = voltage[0] + (second % 2 ? 15 : 16);
    current[0] = current[1] = second % 2 ? 0 : -50;
    run_for(1000);
    ASSERT_EQ(byd_dual_pack.get_state(), BankState::Complete);
    ASSERT_GT(datalayer.aggregate.max_discharge_power_W, 0) << second;
    ASSERT_EQ(datalayer.aggregate.max_charge_power_W, 0);
  }
  EXPECT_EQ(opens[0], 1);
  EXPECT_EQ(opens[1], 1);
}

// Nor while either pack is apart: the recovery current would all go through the one left connected,
// which goes on with exactly the limits it had.
TEST_P(BydCoordinatedTest, ForcedRecoveryCannotReplaceTheLimitsWhileAPackIsApart) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(GetParam());
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  run_for(2000);
  const uint32_t charge_W = datalayer.aggregate.max_charge_power_W;
  const uint16_t charge_dA = datalayer.aggregate.max_charge_current_dA;
  datalayer.battery_settings.user_requests_forced_charging_recovery_mode = true;
  tick();
  EXPECT_FALSE(datalayer.battery_settings.user_requests_forced_charging_recovery_mode);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, charge_W);
  EXPECT_EQ(datalayer.aggregate.max_charge_current_dA, charge_dA);
}

TEST_F(BydCoordinatedTest, BootWithNoPriorVoltageAgreementCannotPublishPackOneAlone) {
  voltage[1] = voltage[0] + 16;
  current[0] = current[1] = 0;
  run_for(500);
  ASSERT_EQ(byd_dual_pack.get_state(), BankState::Parallel);
  EXPECT_FALSE(datalayer.system.status.battery2_allowed_contactor_closing);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
  EXPECT_EQ(datalayer.aggregate.max_discharge_power_W, 0);
  voltage[1] = voltage[0];
  tick();
  EXPECT_TRUE(datalayer.system.status.battery2_allowed_contactor_closing);
  EXPECT_GT(datalayer.aggregate.max_charge_power_W, 0);
  EXPECT_GT(datalayer.aggregate.max_discharge_power_W, 0);
}

// Machinery protection detects pack 2 only after parallel safety has run on the same pass. On a boot
// with both packs closed, the bank holds power until then rather than publishing pack 1's limits alone.
TEST_F(BydCoordinatedTest, BankHoldsPowerUntilPackTwoIsDetected) {
  battery2_detected = false;
  current[0] = current[1] = 0;
  run_for(500);
  ASSERT_EQ(byd_dual_pack.get_state(), BankState::Parallel);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
  EXPECT_EQ(datalayer.aggregate.max_discharge_power_W, 0);
  battery2_detected = true;  // as update_machineryprotection() sets it at the end of the first pass
  tick();
  EXPECT_TRUE(datalayer.system.status.battery2_allowed_contactor_closing);
  EXPECT_GT(datalayer.aggregate.max_charge_power_W, 0);
  EXPECT_GT(datalayer.aggregate.max_discharge_power_W, 0);
}

// Pack 2 was excluded while open. Even if its first closed sample reads apart, its limits
// must apply immediately, including on the last pass before parallel safety times out.
TEST_P(BydCoordinatedTest, RejoinedPackLimitsApplyUntilTheVoltageTimeoutStopsBothPacks) {
  datalayer.battery_settings.parallel_headroom_tracking = GetParam() != 0;
  current[0] = current[1] = 0;
  mode[1] = 0;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Rejoining));
  ASSERT_FALSE(datalayer.system.status.battery2_allowed_contactor_closing);
  for (int k = 0; k < 50 && !(mode[1] & 0x80); ++k)
    tick();
  ASSERT_TRUE(mode[1] & 0x80);
  values_every = 10;
  tick_count = 0;
  run_safety = true;
  bms_charge[1] = 12;
  bms_discharge[1] = 23;
  voltage[1] = voltage[0] + 16;
  run_for(1000);
  ASSERT_EQ(datalayer.aggregate.max_charge_power_W, 1200);
  ASSERT_EQ(datalayer.aggregate.max_discharge_power_W, 2300);
  bms_charge[1] = 0;
  run_for(1000);
  ASSERT_EQ(datalayer.aggregate.max_charge_power_W, 0);
  ASSERT_EQ(datalayer.aggregate.max_discharge_power_W, 2300);
  voltage[1] = voltage[0] + 15;  // an in-sync sample resets the timeout
  run_for(1000);
  bms_charge[1] = 12;
  voltage[1] = voltage[0] + 16;
  for (int second = 1; second <= 10; ++second) {
    run_for(1000);
    ASSERT_EQ(byd_dual_pack.get_state(), BankState::Parallel);
    ASSERT_TRUE(datalayer.system.status.battery2_allowed_contactor_closing);
    ASSERT_EQ(datalayer.aggregate.max_charge_power_W, 1200) << second;
    ASSERT_EQ(datalayer.aggregate.max_discharge_power_W, 2300) << second;
  }
  run_for(1000);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
  EXPECT_EQ(datalayer.aggregate.max_discharge_power_W, 0);
  tick();
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Blocked);
  EXPECT_EQ(byd_dual_pack.get_reason(), BydDualPackCoordinator::Reason::Voltage);
}

// Silence does not prove a pack is gone, so open packs that are apart are never handed back to drivers
// that would close them blind, however long one has been quiet.
TEST_F(BydCoordinatedTest, ASilentPackNeverHandsBackPacksThatAreApart) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(0);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  voltage[0] = 4240;
  current[0] = current[1] = 0;
  datalayer.system.info.equipment_stop_active = true;
  run_for(15000);
  ASSERT_FALSE(mode[0] & 0x80);
  ASSERT_FALSE(mode[1] & 0x80);
  ASSERT_FALSE(byd_dual_pack.can_disable());
  feed[0] = false;
  run_for(65000);
  EXPECT_FALSE(byd_dual_pack.can_disable());
  datalayer.system.info.equipment_stop_active = false;
}

// An equipment stop already active at boot opens a pack that is still closed, as it would a single
// pack, and the bank starts normally once it clears.
TEST_F(BydCoordinatedTest, AStopActiveAtBootOpensAPackStillClosed) {
  datalayer.system.info.equipment_stop_active = true;
  current[0] = current[1] = 0;
  run_for(15000);
  EXPECT_FALSE(mode[0] & 0x80);
  EXPECT_FALSE(mode[1] & 0x80);
  datalayer.system.info.equipment_stop_active = false;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Parallel));
}

// ---- The QA safety checklist, held per pack in every coordinator state ----

class BydBankSafetyTest : public BydCoordinatedTest {
 protected:
  void SetUp() override {
    BydCoordinatedTest::SetUp();
    battery_detected = true;
    datalayer.system.info.CPU_free_heap = 200000;
  }
  // A FAULT stops all power at once, opens every pack, closes none while it lasts, and the bank comes
  // back by itself once it clears. It is raised the way the firmware raises one, by an ERROR event:
  // the status is recomputed from the active events every time any event is set.
  void expect_fault_holds_the_bank() {
    set_event(EVENT_BATTERY_OVERHEAT, 600);
    ASSERT_EQ(datalayer.system.status.system_status, FAULT);
    current[0] = current[1] = 0;  // the inverter follows the zero limits
    tick();
    EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
    EXPECT_EQ(datalayer.aggregate.max_discharge_power_W, 0);
    const bool was_open[2] = {!(mode[0] & 0x80), !(mode[1] & 0x80)};
    for (int k = 0; k < 150; ++k) {
      tick();
      ASSERT_EQ(datalayer.aggregate.max_charge_power_W, 0) << "tick " << k;
      ASSERT_EQ(datalayer.aggregate.max_discharge_power_W, 0) << "tick " << k;
      for (int i = 0; i < 2; ++i) {
        ASSERT_NE(extended[i]->contactor_control_state, 0) << "pack " << i << " closing during a FAULT";
        if (was_open[i])
          ASSERT_FALSE(mode[i] & 0x80) << "pack " << i << " closed during a FAULT";
      }
    }
    EXPECT_FALSE(mode[0] & 0x80);
    EXPECT_FALSE(mode[1] & 0x80);
    clear_event(EVENT_BATTERY_OVERHEAT);
    ASSERT_NE(datalayer.system.status.system_status, FAULT);
    for (uint32_t t = 0; t < 120000 && !(datalayer.aggregate.max_discharge_power_W > 0); t += 100)
      tick();
    EXPECT_GT(datalayer.aggregate.max_discharge_power_W, 0) << "bank did not come back after the FAULT";
    EXPECT_NE(byd_dual_pack.get_state(), BankState::Blocked);
  }
};

// While pack 1 is off the link, pack 2 carries the installation alone and gets the installation-wide
// limits a single pack gets: the full and empty SOC, and the user's voltage limits read on the link.
TEST_F(BydBankSafetyTest, ThePackCarryingTheLinkAloneGetsTheInstallationLimits) {
  run_safety = true;
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(0);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  run_for(2000);
  ASSERT_GT(datalayer.aggregate.max_charge_power_W, 0);
  ASSERT_GT(datalayer.aggregate.max_discharge_power_W, 0);
  soc_tenths[1] = 1000;
  run_for(1000);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
  soc_tenths[1] = 0;
  run_for(1000);
  EXPECT_EQ(datalayer.aggregate.max_discharge_power_W, 0);
  soc_tenths[1] = 900;
  run_for(1000);
  ASSERT_GT(datalayer.aggregate.max_charge_power_W, 0);
  ASSERT_GT(datalayer.aggregate.max_discharge_power_W, 0);
  voltage[0] = 4200;  // the open pack's own stack, far from both limits
  auto& settings = datalayer.battery_settings;
  settings.user_set_voltage_limits_active = true;
  settings.max_user_set_charge_voltage_dV = voltage[1] - 10;
  settings.max_user_set_discharge_voltage_dV = 3000;
  run_for(1000);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
  EXPECT_GT(datalayer.aggregate.max_discharge_power_W, 0);
  settings.max_user_set_charge_voltage_dV = 4500;
  settings.max_user_set_discharge_voltage_dV = voltage[1] + 10;
  run_for(1000);
  EXPECT_GT(datalayer.aggregate.max_charge_power_W, 0);
  EXPECT_EQ(datalayer.aggregate.max_discharge_power_W, 0);
  settings.max_user_set_discharge_voltage_dV = 3000;  // release both latches before leaving
  run_for(1000);
  settings.user_set_voltage_limits_active = false;
}

TEST_F(BydBankSafetyTest, FaultWithBothPacksConnected) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  expect_fault_holds_the_bank();
}

TEST_F(BydBankSafetyTest, FaultWithOnePackOpenForItsHold) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(0);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  expect_fault_holds_the_bank();
}

TEST_F(BydBankSafetyTest, FaultWithBothPacksOpen) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(0);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  finish(1);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Settling));
  expect_fault_holds_the_bank();
}

TEST_F(BydBankSafetyTest, FaultWhileWaitingToRejoin) {
  mode[1] = 0;
  current[0] = current[1] = 0;
  voltage[1] = 4240;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Converging));
  expect_fault_holds_the_bank();
}

TEST_F(BydBankSafetyTest, FaultInTheMiddleOfAClose) {
  mode[0] = mode[1] = 0;
  current[0] = current[1] = 0;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Rejoining));
  expect_fault_holds_the_bank();
}

// The battery saying 0 A allowed stops power that way while one pack carries the house alone. (A
// charging native session deliberately overrides only the charge advisory, which collapses early.)
TEST_F(BydBankSafetyTest, ABmsZeroLimitOnTheConnectedPackStopsTheBank) {
  mode[1] = 0;
  current[0] = current[1] = 0;
  voltage[1] = 4240;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Converging));
  ASSERT_GT(datalayer.aggregate.max_discharge_power_W, 0);
  ASSERT_GT(datalayer.aggregate.max_charge_power_W, 0);
  bms_discharge[0] = 0;
  run_for(1000);
  EXPECT_EQ(datalayer.aggregate.max_discharge_power_W, 0);
  bms_discharge[0] = 1000;
  bms_charge[0] = 0;
  run_for(1000);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
}

// The safety layer still holds each pack to its own cell limits while the coordinator runs it.
TEST_F(BydBankSafetyTest, CellLimitsOnTheConnectedPackStillStopTheBank) {
  run_safety = true;
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(0);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  top[1] = data[1]->info.max_cell_voltage_mV + 10;
  run_for(2000);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
  EXPECT_NE(datalayer.system.status.system_status, FAULT);
  top[1] = 3600;
  bottom[1] = data[1]->info.min_cell_voltage_mV - 10;
  run_for(2000);
  EXPECT_EQ(datalayer.aggregate.max_discharge_power_W, 0);
}

// A critical cell on the pack that is open for balancing is not hidden by it being off the link.
TEST_F(BydBankSafetyTest, ACriticalCellOnTheOpenPackStillFaultsTheBank) {
  run_safety = true;
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(0);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  top[0] = data[0]->info.max_cell_voltage_mV + 150;
  run_for(2000);
  EXPECT_EQ(datalayer.system.status.system_status, FAULT);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
  EXPECT_EQ(datalayer.aggregate.max_discharge_power_W, 0);
  current[1] = 0;
  run_for(15000);
  EXPECT_FALSE(mode[0] & 0x80);
  EXPECT_FALSE(mode[1] & 0x80);
}

// An overheating pack faults the bank even while it is the one open for balancing.
TEST_F(BydBankSafetyTest, AnOverheatingOpenPackFaultsTheBank) {
  run_safety = true;
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(0);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  temp_max[0] = 40 + 60;  // 60 degC
  run_for(7000);
  EXPECT_EQ(datalayer.system.status.system_status, FAULT);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
  EXPECT_EQ(datalayer.aggregate.max_discharge_power_W, 0);
}

INSTANTIATE_TEST_SUITE_P(BothCoordinatedOrders, BydCoordinatedTest, testing::Values(0, 1));

// ---- Single-pack regressions: a lone BYD pack must behave exactly as it did before ----

// The two-pack frame-length check stays out of a lone pack's way: a short 0x344 still lands.
TEST(BydSinglePackRegressionTest, AShortContactorFrameStillReachesALonePack) {
  user_selected_second_battery = false;
  datalayer_extended = DataLayerExtended();
  BydAttoBattery pack;
  pack.setup();
  CAN_frame f = frame(0x344, {0x86, 0x41});
  f.DLC = 2;
  pack.handle_incoming_can_frame(f);
  pack.update_values();
  EXPECT_TRUE(datalayer_extended.bydAtto3.contactor_main_closed);
  datalayer_extended = DataLayerExtended();
}

INSTANTIATE_TEST_SUITE_P(BothCompletionOrders, BydNativeTerminationTest, testing::Values(0, 1));

}  // namespace
