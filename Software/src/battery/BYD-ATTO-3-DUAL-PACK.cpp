#include "BYD-ATTO-3-DUAL-PACK.h"
#include <algorithm>
#include <cstdlib>
#include "../communication/contactorcontrol/comm_contactorcontrol.h"
#include "../devboard/safety/safety.h"
#include "../devboard/utils/events.h"
#include "BYD-ATTO-3-BATTERY.h"

BydDualPackCoordinator byd_dual_pack;

void BydDualPackCoordinator::configure(BydAttoBattery* first, BydAttoBattery* second) {
  *this = BydDualPackCoordinator();
  packs[0] = first;
  packs[1] = second;
  if (!configured()) {
    return;
  }
  if (datalayer_extended.bydAtto3.balancing_enabled) {
    state = State::Starting;
    for (auto* pack : packs) {
      // setup_battery configures us before the first transmission. A reboot during an isolated
      // hold must not invoke the driver's blind boot-close on either pack.
      pack->bank_managed = true;
      pack->bank_inhibit_session = true;
      pack->contactorState = BydAttoBattery::CONTACTORS_STANDBY;
      pack->set_12D_payload(0x50, 0x14, 0x02, 0x10, 0x04, 0x31);
    }
  }
}

bool BydDualPackCoordinator::can_disable() const {
  if (!owns_contactors())
    return true;
  // Safe to hand back whenever no pack is deliberately open and no move is in flight: the drivers
  // then hold exactly what the contactors are doing.
  if (!configured() || opened)
    return false;
  for (auto* pack : packs) {
    if (pack->requestContactorOpen || pack->requestContactorClose || pack->contactorOpenOptional ||
        (pack->contactorState != BydAttoBattery::CONTACTORS_ACTIVE &&
         pack->contactorState != BydAttoBattery::CONTACTORS_STANDBY))
      return false;
  }
  // Open packs handed back are closed blind by their drivers (when a stop releases, or at the next
  // boot), so only on fresh readings that show both closed or both matched. Silence proves nothing:
  // a pack out of service is removed in the battery settings.
  return fresh(millis()) && ((closed(0) && closed(1)) || matched());
}

bool BydDualPackCoordinator::closed(uint8_t i) const {
  return packs[i]->contactor_feedback & BydAttoBattery::BMS_FEEDBACK_MAIN_CLOSED;
}

bool BydDualPackCoordinator::fresh(uint32_t now) const {
  for (auto* pack : packs) {
    const auto& b = *pack->datalayer_battery;
    for (uint32_t sample : {uint32_t(pack->lastCurrentSampleMillis), uint32_t(pack->lastContactorFeedbackMillis),
                            uint32_t(pack->lastVoltageSampleMillis), uint32_t(pack->lastCellSampleMillis),
                            uint32_t(pack->lastPowerSampleMillis), uint32_t(pack->lastTemperatureSampleMillis)}) {
      if (!sample || now - sample >= FRESH_MS) {
        return false;
      }
    }
    if (!pack->battery_voltage_dV || b.status.cell_min_voltage_mV < 2000 ||
        b.status.cell_max_voltage_mV < b.status.cell_min_voltage_mV || b.status.cell_max_voltage_mV > 4500) {
      return false;
    }
  }
  return true;
}

bool BydDualPackCoordinator::quiet() const {
  // Sum-of-bank current can be zero while substantial current circulates between packs.
  // Note battery_current_dA is the raw 0x444 reading: NEGATIVE while charging, the opposite
  // sign to datalayer status.current_dA. Only this file's raw comparisons depend on that.
  return std::abs(packs[0]->battery_current_dA) < QUIET_CURRENT_DA &&
         std::abs(packs[1]->battery_current_dA) < QUIET_CURRENT_DA;
}

bool BydDualPackCoordinator::matched(uint16_t limit_dV) const {
  // An unread voltage is 0, and two of them are not a match.
  return packs[0]->battery_voltage_dV && packs[1]->battery_voltage_dV &&
         std::abs(int(packs[0]->battery_voltage_dV) - int(packs[1]->battery_voltage_dV)) <= limit_dV;
}

uint8_t BydDualPackCoordinator::higher_pack(uint8_t tie) const {
  return packs[tie]->battery_voltage_dV >= packs[1 - tie]->battery_voltage_dV ? tie : 1 - tie;
}

bool BydDualPackCoordinator::voltages_disagree(uint32_t now) const {
  // Give parallel safety a values pass to recognise the join. Its timeout stops power
  // on the same pass that it withdraws permission, before we latch the bank fault here.
  return now - entered >= FRESH_MS && !datalayer.system.status.battery2_allowed_contactor_closing;
}

bool BydDualPackCoordinator::compatible() const {
  const auto& a = *packs[0]->datalayer_battery;
  const auto& b = *packs[1]->datalayer_battery;
  // Parallel packs share one bus voltage, so the cell counts must match. Capacities may differ.
  return a.info.number_of_cells > 0 && a.info.number_of_cells == b.info.number_of_cells &&
         a.info.chemistry == b.info.chemistry && packs[0]->can_interface != packs[1]->can_interface &&
         !contactor_control_enabled && !contactor_control_enabled_double_battery &&
         datalayer_extended.bydAtto3.native_termination_enabled && !datalayer.battery_settings.user_requests_balancing;
}

void BydDualPackCoordinator::transition(State next, uint32_t now) {
  state = next;
  entered = now;
  quiet_since = 0;
  reason = Reason::None;
  if (next != State::Blocked)
    clear_event(EVENT_BYD_BANK_COORD_BLOCKED);
}

void BydDualPackCoordinator::block(Reason why, uint32_t now) {
  transition(State::Blocked, now);
  reason = why;
  set_event(EVENT_BYD_BANK_COORD_BLOCKED, static_cast<uint8_t>(why));
  cancel_moves();
  for (auto* pack : packs) {
    // ACTIVE while open: the BMS opened on its own, and its driver would refuse a close from there.
    if (!(pack->contactor_feedback & BydAttoBattery::BMS_FEEDBACK_MAIN_CLOSED) &&
        pack->contactorState == BydAttoBattery::CONTACTORS_ACTIVE) {
      pack->contactorState = BydAttoBattery::CONTACTORS_STANDBY;
      pack->set_12D_payload(0x50, 0x14, 0x02, 0x10, 0x04, 0x31);
    }
  }
}

void BydDualPackCoordinator::cancel_moves() {
  // Abandon any move in flight and leave each pack in the state its contactors are actually in.
  for (uint8_t i = 0; i < 2; ++i) {
    auto* pack = packs[i];
    pack->bank_close_allowed = false;
    pack->requestContactorClose = false;
    // Only an open WE asked for may be cancelled. A fault or stop requested open must still happen.
    if (pack->contactorOpenOptional) {
      pack->requestContactorOpen = false;
      pack->contactorOpenOptional = false;
      if (closed(i) && pack->contactorState == BydAttoBattery::CONTACTORS_AWAIT_ZERO_CURRENT) {
        pack->contactorState = BydAttoBattery::CONTACTORS_ACTIVE;
        pack->set_12D_payload(0xA0, 0x28, 0x00, 0x22, 0x0C, 0x31);
      }
    }
    if (!closed(i) && pack->contactorState == BydAttoBattery::CONTACTORS_CLOSING) {
      pack->closeConfirmPending = false;
      pack->contactorState = BydAttoBattery::CONTACTORS_STANDBY;
      pack->set_12D_payload(0x50, 0x14, 0x02, 0x10, 0x04, 0x31);
    }
  }
}

void BydDualPackCoordinator::pause_for(uint8_t pack, uint32_t now) {
  moving = pack;
  transition(State::Pausing, now);
}

void BydDualPackCoordinator::command_close(uint8_t pack, uint32_t now) {
  moving = pack;
  packs[pack]->bank_close_allowed = true;
  packs[pack]->request_close_contactors();
  transition(State::Rejoining, now);
}

void BydDualPackCoordinator::publish_control() {
  for (uint8_t i = 0; i < 2; ++i) {
    packs[i]->bank_managed = owns_contactors();
    packs[i]->bank_inhibit_session =
        owns_contactors() && ((completed & (1 << i)) || (state != State::Parallel && state != State::FinishingOther));
    if (state != State::Rejoining || moving != i) {
      packs[i]->bank_close_allowed = false;
    }
  }
}

bool BydDualPackCoordinator::charge_finished() const {
  if (owns_contactors())
    return completed == 3;
  return packs[0]->chargeSessionTerminated || packs[1]->chargeSessionTerminated;
}

void BydDualPackCoordinator::update(uint32_t now) {
  if (!configured()) {
    return;
  }
  const bool enabled = datalayer_extended.bydAtto3.balancing_enabled;
  if (!enabled) {
    if (owns_contactors()) {
      if (can_disable()) {
        for (uint8_t i = 0; i < 2; ++i) {
          if (completed & (1 << i)) {
            packs[i]->chargeSessionTerminated = true;
            packs[i]->chargeRearmAllowed = false;
          }
        }
        transition(State::Off, now);
      } else {
        block(Reason::Disabled, now);
      }
    }
    publish_control();
    return;
  }
  if (state == State::Off || (state == State::Blocked && recovery_requested)) {
    if (state == State::Off)
      cancel_moves();  // a close the drivers began on their own must not finish without our checks
    transition(State::Starting, now);
  }
  recovery_requested = false;

  if (datalayer.system.info.equipment_stop_active || datalayer.system.status.system_status == FAULT ||
      !datalayer.system.status.inverter_allows_contactor_closing || emulator_pause_request_ON) {
    // A transient stop abandons the bank move, but cannot undo shutdown already sent.
    // Starting waits for each driver's committed opening before it adopts or closes anything.
    cancel_moves();
    if (state == State::Blocked) {
      publish_control();
      return;
    }
    if (state != State::Starting)
      transition(State::Starting, now);
    entered = now;
    opened = 0;  // completions stay: a pause opens nothing, and a full pack must still be taken off
    reason = Reason::Stop;
    publish_control();
    return;
  }
  if (!fresh(now) || !compatible()) {
    // A move in flight cannot finish on readings it cannot trust. Otherwise nothing is moving and
    // apply_limits() already holds power at zero, so wait and say why. Quiet time restarts after.
    const Reason why = fresh(now) ? Reason::Configuration : Reason::Telemetry;
    quiet_since = 0;
    if (state == State::Pausing || state == State::Opening || state == State::Rejoining) {
      block(why, now);
    } else if (state != State::Blocked) {
      reason = why;
    }
    publish_control();
    return;
  }
  if (state != State::Blocked) {
    for (uint8_t i = 0; i < 2; ++i) {
      const uint8_t bit = 1 << i;
      if (packs[i]->chargeSessionTerminated) {  // a confirmed full; a pending end can still be ruled not full
        if (!(seen_termination & bit)) {
          completed |= bit;
          seen_termination |= bit;
        }
      } else if (packs[i]->chargeRearmAllowed) {
        // Rearm belongs to each physical pack: their discharge dwells need not overlap.
        seen_termination &= ~bit;
        completed &= ~bit;
        held &= ~bit;
      }
    }
    switch (state) {
      case State::Starting: {
        bool move_pending = false;
        for (auto* pack : packs) {
          move_pending |=
              pack->requestContactorOpen ||
              (pack->precharge_feedback && !(pack->contactor_feedback & BydAttoBattery::BMS_FEEDBACK_MAIN_CLOSED)) ||
              pack->contactorState == BydAttoBattery::CONTACTORS_AWAIT_ZERO_CURRENT ||
              pack->contactorState == BydAttoBattery::CONTACTORS_OPENING ||
              pack->contactorState == BydAttoBattery::CONTACTORS_OPEN_REQUESTED ||
              pack->contactorState == BydAttoBattery::CONTACTORS_OPEN_SETTLE ||
              pack->contactorState == BydAttoBattery::CONTACTORS_BOOT_ESTOP;
        }
        if (move_pending) {
          reason = Reason::Contactor;
          if (now - entered >= MOVE_TIMEOUT_MS)
            block(Reason::Contactor, now);
          break;
        }
        if (closed(0) && closed(1)) {
          for (auto* pack : packs) {
            // Adopt a pack already closed at boot; do not send it a new precharge sequence.
            pack->contactorState = BydAttoBattery::CONTACTORS_ACTIVE;
            pack->set_12D_payload(0xA0, 0x28, 0x00, 0x22, 0x0C, 0x31);
          }
          opened = 0;
          transition(State::Parallel, now);
        } else if (!closed(0) && !closed(1)) {
          // Both packs report open; this does not prove the inverter DC link is discharged.
          // The BMS must still perform precharge when the higher pack is closed first.
          if (!quiet()) {
            reason = Reason::Current;
            break;
          }
          opened = 3;
          command_close(higher_pack(0), now);
        } else {
          // Exactly one pack on the bus: that is precisely the Converging situation, so run the
          // bank on it and let load walk it toward the open one. Adopt the connected pack first -
          // without that its driver sits in STANDBY with zero power and can carry no load at all.
          const uint8_t live = closed(0) ? 0 : 1;
          packs[live]->contactorState = BydAttoBattery::CONTACTORS_ACTIVE;
          packs[live]->set_12D_payload(0xA0, 0x28, 0x00, 0x22, 0x0C, 0x31);
          opened = uint8_t(1 << (1 - live));
          transition(State::Converging, now);
        }
        break;
      }

      case State::Parallel:
        if (!closed(0) || !closed(1)) {
          block(Reason::Contactor, now);
          break;
        }
        if (voltages_disagree(now)) {
          block(Reason::Voltage, now);
          break;
        }
        if (completed == 3 && held == 3) {
          transition(State::Complete, now);
        } else if (completed & ~held) {
          // This pack's limit is now zero, which would hold the whole bank at zero. Open it so
          // the other can finish, and so its own balancing arms.
          pause_for((completed & ~held & 1) ? 0 : 1, now);
        }
        break;

      case State::Pausing:
        if (!closed(moving)) {
          block(Reason::Contactor, now);
        } else if (now - entered >= MOVE_TIMEOUT_MS) {
          block(Reason::Current, now);
        } else if (quiet()) {
          if (!quiet_since)
            quiet_since = now;
          // A pack opened and closed again earlier this cycle is idle rather than resting.
          const auto* p = packs[moving];
          const bool settled = p->chargeSessionTerminated && !p->cell_balance_time_active &&
                               (p->chargeSessionState == BydAttoBattery::CHG_SESSION_IDLE ||
                                (p->chargeSessionState == BydAttoBattery::CHG_SESSION_HOLD &&
                                 now - uint32_t(p->chargeSessionEntryMillis) >= 10000));
          if (now - quiet_since >= QUIET_MS && settled) {
            packs[moving]->request_open_contactors_optional();
            transition(State::Opening, now);
          }
        } else {
          quiet_since = 0;
        }
        break;

      case State::Opening:
        // The driver has its own delay before shutdown. Recheck BOTH currents throughout it,
        // including equal/opposite current that a bank sum would hide.
        if (!quiet() && packs[moving]->contactorOpenOptional) {
          block(Reason::Current, now);
        } else if (!closed(moving) && !packs[moving]->precharge_feedback && quiet()) {
          opened |= 1 << moving;
          hold_since[moving] = now;
          if (opened != 3)
            packs[1 - moving]->chargeBackoffActive = false;  // our pause stopped its charge, not its BMS
          // Settling means BOTH packs are actually off the bus - not merely that both have
          // terminated. FinishingOther routes to the second open when the other pack is done.
          transition(opened == 3 ? State::Settling : State::FinishingOther, now);
        } else if (now - entered >= MOVE_TIMEOUT_MS ||
                   (now - entered > 11000 && packs[moving]->contactorState == BydAttoBattery::CONTACTORS_ACTIVE)) {
          block(Reason::Contactor, now);
        }
        break;

      case State::FinishingOther: {
        const uint8_t other = 1 - moving;
        if (closed(moving) || packs[moving]->precharge_feedback || !closed(other)) {
          block(Reason::Contactor, now);
          break;
        }
        mark_held(now);
        if (completed == 3) {
          pause_for(other, now);  // it has terminated too - take it off the bus as well
        } else if (now - entered >= FINISH_TIMEOUT_MS) {
          // Abort the cycle, preserving each pack's physical post-charge inhibit. Remember
          // the consumed termination so it cannot immediately start the same isolation again.
          completed = held = 0;
          transition(State::Converging, now);
        }
        break;
      }

      case State::Settling:
        if (closed(0) || closed(1) || packs[0]->precharge_feedback || packs[1]->precharge_feedback) {
          block(Reason::Contactor, now);
          break;
        }
        mark_held(now);
        // The higher pack goes back on once both holds are served; discharge pulls it toward the other.
        if (held == 3 && quiet()) {
          command_close(higher_pack(moving), now);
        }
        break;

      case State::Rejoining: {
        // With neither pack connected there is no peer voltage to match; the BMS owns DC-link precharge.
        // Onto a live bus the match has to last. Until the BMS starts its precharge the close can still
        // be called off, back to waiting. After that it is committed: a load step then lands as a few
        // volts across the closing contactor, and the current between the packs is the close working.
        const bool live_bus = opened != 3;
        if (closed(1 - moving) != live_bus || (!live_bus && packs[1 - moving]->precharge_feedback)) {
          block(Reason::Contactor, now);
        } else if (closed(moving) && int32_t(uint32_t(packs[moving]->lastContactorFeedbackMillis) - entered) >= 0) {
          packs[moving]->bank_close_allowed = false;
          opened &= ~(1 << moving);
          transition(opened ? State::Converging : State::Parallel, now);
        } else if (live_bus && !packs[moving]->prechargeEdgeSeen && !matched(REJOIN_ABORT_DV)) {
          cancel_moves();
          transition(State::Converging, now);
        } else if (now - entered >= 20000) {
          block(Reason::Contactor, now);
        }
        break;
      }

      case State::Converging: {
        const uint8_t still_open = (opened & 1) ? 0 : 1;
        if (closed(still_open) || packs[still_open]->precharge_feedback || !closed(1 - still_open)) {
          block(Reason::Contactor, now);
          break;
        }
        // The connected pack runs the house at any load: that current is in its own contactors. The
        // open pack's contactor sees only the difference between the two voltages, so it closes when
        // they match. Stopping the load first would move the bus and undo the match; a steady
        // current keeps it true through the close instead.
        const int16_t load_dA = packs[1 - still_open]->battery_current_dA;
        if (!matched()) {
          quiet_since = 0;
          reason = Reason::Voltage;
        } else if (!quiet_since || std::abs(load_dA - steady_dA) > STEADY_BAND_DA ||
                   std::abs(load_dA) > REJOIN_MAX_CURRENT_DA) {
          quiet_since = now;
          steady_dA = load_dA;
          reason = Reason::Current;
        } else {
          reason = Reason::None;
          if (now - quiet_since >= STEADY_MS)
            command_close(still_open, now);
        }
        break;
      }

      case State::Complete:
        if (!closed(0) || !closed(1)) {
          block(Reason::Contactor, now);
        } else if (voltages_disagree(now)) {
          block(Reason::Voltage, now);
        } else if (completed == 0) {
          transition(State::Parallel, now);
        }
        break;

      default:
        break;
    }
  }
  publish_control();
}

void BydDualPackCoordinator::apply_limits() {
  if (!configured())
    return;
  // No forced recovery charge with two packs: its fixed current knows neither which pack is on the
  // link nor when the bank holds power at zero. Cleared before the safety layer and aggregate read it.
  datalayer.battery_settings.user_requests_forced_charging_recovery_mode = false;
  if (!contactor_control_enabled)
    datalayer.system.status.dc_bus_live = closed(0) || closed(1);

  // Only a fresh, deliberately opened pack leaves the installation. An unexpected open or stale
  // telemetry keeps the pack in the aggregate, where its zero limits stop the bank.
  const bool telemetry_ok = fresh(millis());
  const bool second_was_isolated = packs[1]->datalayer_battery->status.off_dc_link;
  for (uint8_t i = 0; i < 2; ++i) {
    packs[i]->datalayer_battery->status.off_dc_link =
        owns_contactors() && (opened & (1 << i)) && !closed(i) && telemetry_ok;
  }
  if (!owns_contactors())
    return;

  // Pack 2 is detected after parallel safety has run, so until then it could not be counted in.
  const bool stopped = emulator_pause_request_ON || datalayer.system.status.system_status == FAULT ||
                       datalayer.system.info.equipment_stop_active || !telemetry_ok || !compatible() ||
                       !datalayer.system.status.inverter_allows_contactor_closing || !battery2_detected;
  // Nothing may flow while a contactor opens, or while both packs are open. A lone connected pack
  // runs the house both ways, and keeps doing so while the other closes onto its bus: stopping the
  // load then would move the voltage the close was matched at. A full pack's own driver still
  // refuses charge.
  const bool no_bank =
      opened == 3 || (state != State::Parallel && state != State::FinishingOther && state != State::Converging &&
                      state != State::Complete && state != State::Rejoining);
  if (!stopped && !no_bank) {
    // Parallel safety leaves the joined flag unchanged during a transient voltage difference.
    // Count pack 2's limits from its first confirmed closed sample, even if it was just isolated.
    if (second_was_isolated && closed(0) && closed(1))
      datalayer.system.status.battery2_allowed_contactor_closing = true;
    return;
  }
  stop_power();
}

void BydDualPackCoordinator::stop_power() {
  if (!owns_contactors())
    return;
  for (auto* pack : packs) {
    pack->datalayer_battery->status.max_charge_power_W = 0;
    pack->datalayer_battery->status.max_discharge_power_W = 0;
  }
}

// A pack that has been open this long has armed its balancing. The community floor is ~5 min;
// the bleed itself runs later, with the contactors closed.
void BydDualPackCoordinator::mark_held(uint32_t now) {
  const uint32_t dwell_ms = uint32_t(datalayer_extended.bydAtto3.balancing_hold_minutes) * 60000U;
  for (uint8_t i = 0; i < 2; ++i) {
    if ((opened & (1 << i)) && now - hold_since[i] >= dwell_ms)
      held |= 1 << i;
  }
}
