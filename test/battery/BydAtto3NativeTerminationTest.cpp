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
  uint8_t soc[2] = {80, 80};      // 0x444 byte 5, the BMS whole-percent SOC
  bool full[2] = {false, false};  // the BMS has called the pack full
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
    packs[i]->handle_incoming_can_frame(frame(0x344, {mode[i], 0x41, charge_state}));
    packs[i]->handle_incoming_can_frame(frame(0x444, {uint8_t(voltage[i] / 10), uint8_t((voltage[i] / 10) >> 8),
                                                      uint8_t(raw_current), uint8_t(raw_current >> 8), 99, soc[i]}));
    packs[i]->handle_incoming_can_frame(
        frame(0x446, {1, uint8_t(bottom[i]), uint8_t(bottom[i] >> 8), 0, 2, uint8_t(top[i]), uint8_t(top[i] >> 8)}));
    packs[i]->handle_incoming_can_frame(frame(0x345, {0xE8, 0x03, 0xE8, 0x03, 1}));
    packs[i]->handle_incoming_can_frame(frame(0x438, {0, 0, 0, 0, 0, uint8_t(voltage[i]), uint8_t(voltage[i] >> 8)}));
    packs[i]->handle_incoming_can_frame(frame(0x447, {1, 65, 2, 65, 0x20, 0x03, 65}));
    packs[i]->update_values();
  }

  void tick() {
    now += 100;
    set_millis64(now);
    clear_transmitted_frames();
    for (int i = 0; i < 2; ++i)
      telemetry(i);
    for (int i = 0; i < 2; ++i) {
      packs[i]->transmit_can(now);
      packs[i]->update_values();
      // A feedback model, not a claim about real BMS timing or contactor behaviour.
      if (model_contactors) {
        if (extended[i]->contactor_control_state == 5)
          mode[i] = 0;
        if (extended[i]->contactor_control_state == 0 && !(mode[i] & 0x80)) {
          if (!closing_since[i])
            closing_since[i] = now;
          mode[i] = now - closing_since[i] > 1200 ? 0x86 : 0x44;
        } else {
          closing_since[i] = 0;
        }
      }
    }
    check_parallel_battery_safety(2);  // as Software.cpp runs it after battery 2's values
    update_aggregate_values();
    update_aggregate_limits();  // what the inverter is told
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
    tick();  // charging into the band, the BMS still reporting it is charging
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
  voltage[0] = 4250;  // pack 0 ends the cycle a volt low and will not match on reconnect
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
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Blocked);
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
// takes. Power stops only inside the rejoin window, so current can settle before the close.
TEST_F(BydCoordinatedTest, ConnectedPackRunsTheHouseUntilItCanRejoin) {
  ASSERT_NO_FATAL_FAILURE(start_both());
  finish(0);
  ASSERT_NO_FATAL_FAILURE(until(BankState::FinishingOther));
  finish(1);
  ASSERT_NO_FATAL_FAILURE(until(BankState::Settling));
  voltage[1] = 4250;  // the last pack to finish relaxes below its isolated peer
  ASSERT_NO_FATAL_FAILURE(until(BankState::Converging));
  tick();
  EXPECT_EQ(byd_dual_pack.get_reason(), BydDualPackCoordinator::Reason::Voltage);
  EXPECT_TRUE(mode[1] & 0x80);
  EXPECT_FALSE(mode[0] & 0x80);
  EXPECT_FALSE(byd_dual_pack.recovery_available());
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);  // its own full-pack inhibit
  EXPECT_GT(datalayer.aggregate.max_discharge_power_W, 0);
  // An evening's discharge takes it further away, and re-arms it for the next charge.
  current[1] = -30;
  voltage[1] = 4230;
  run_for(32000);
  EXPECT_EQ(byd_dual_pack.get_state(), BankState::Converging);
  EXPECT_GT(datalayer.aggregate.max_charge_power_W, 0);
  EXPECT_GT(datalayer.aggregate.max_discharge_power_W, 0);
  // Charging brings it back to the open pack's voltage, where all power stops...
  current[1] = 50;
  voltage[1] = voltage[0];
  tick();
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);
  EXPECT_EQ(datalayer.aggregate.max_discharge_power_W, 0);
  run_for(6000);
  EXPECT_FALSE(mode[0] & 0x80);  // ...and nothing joins while current still flows
  current[1] = 0;
  ASSERT_NO_FATAL_FAILURE(until(BankState::Parallel));
  EXPECT_TRUE(mode[0] & 0x80);
  EXPECT_EQ(datalayer.aggregate.max_charge_power_W, 0);  // the rejoined pack is still full
  EXPECT_GT(datalayer.aggregate.max_discharge_power_W, 0);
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

INSTANTIATE_TEST_SUITE_P(BothCoordinatedOrders, BydCoordinatedTest, testing::Values(0, 1));

INSTANTIATE_TEST_SUITE_P(BothCompletionOrders, BydNativeTerminationTest, testing::Values(0, 1));

}  // namespace
