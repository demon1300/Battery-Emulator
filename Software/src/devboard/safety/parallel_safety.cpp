#include "parallel_safety.h"
#include "../../battery/BATTERIES.h"
#include "../../battery/BYD-ATTO-3-DUAL-PACK.h"
#include "../../datalayer/datalayer.h"
#include "../utils/events.h"

void check_parallel_battery_safety(uint8_t batteryNumber) {
  /* Before the checks are started, we need to know the battery is alive via CAN, and that the voltages have ben read*/
  if ((batteryNumber == 2) && battery2_detected) {
    static uint8_t secondsOutOfVoltageSyncBattery2 = 0;
    if (datalayer.battery.status.off_dc_link || datalayer.battery2.status.off_dc_link) {
      secondsOutOfVoltageSyncBattery2 = 0;
      clear_event(EVENT_VOLTAGE_DIFFERENCE_BAT2);
      // Apart on purpose, so their voltages legitimately differ. It is joined if it is the one still on the link.
      datalayer.system.status.battery2_allowed_contactor_closing =
          !datalayer.battery2.status.off_dc_link && datalayer.system.status.system_status != FAULT;
      return;
    }
    if (datalayer.battery.status.voltage_dV == 0 || datalayer.battery2.status.voltage_dV == 0) {
      return;  // 0 = not decoded yet, every pack starts there. Both are needed to start the check
    }
    uint16_t voltage_diff_battery2_towards_main =
        abs(datalayer.battery.status.voltage_dV - datalayer.battery2.status.voltage_dV);

    if (voltage_diff_battery2_towards_main <= 15) {  // If we are within 1.5V between the batteries
      clear_event(EVENT_VOLTAGE_DIFFERENCE_BAT2);
      secondsOutOfVoltageSyncBattery2 = 0;
      if (datalayer.system.status.system_status == FAULT) {
        // If main battery is in fault state, disengage the second battery
        datalayer.system.status.battery2_allowed_contactor_closing = false;
      } else {  // If main battery is OK, allow second battery to join
        datalayer.system.status.battery2_allowed_contactor_closing = true;
      }
    } else {  //Voltage between the two packs is too large
      // Warn after three seconds and withdraw permission after ten consecutive out-of-sync passes.
      if (secondsOutOfVoltageSyncBattery2 < 10) {
        secondsOutOfVoltageSyncBattery2++;
        if (secondsOutOfVoltageSyncBattery2 > 3) {
          set_event(EVENT_VOLTAGE_DIFFERENCE_BAT2, (uint8_t)(voltage_diff_battery2_towards_main / 10));
        }
      } else {
        datalayer.system.status.battery2_allowed_contactor_closing = false;
      }
      // A managed BYD pack can still be physically connected at startup or on the timeout
      // pass. Never publish pack 1's limits alone while pack 2 is excluded by this check.
      if (!datalayer.system.status.battery2_allowed_contactor_closing)
        byd_dual_pack.stop_power();
    }
  }

  if ((batteryNumber == 3) && battery3_detected) {
    if (datalayer.battery.status.off_dc_link || datalayer.battery3.status.off_dc_link) {
      // Apart on purpose, so their voltages legitimately differ. It is joined if it is the one still on the link.
      datalayer.system.status.battery3_allowed_contactor_closing =
          !datalayer.battery3.status.off_dc_link && datalayer.system.status.system_status != FAULT;
      return;
    }
    if (datalayer.battery.status.voltage_dV == 0 || datalayer.battery3.status.voltage_dV == 0) {
      return;  // 0 = not decoded yet, every pack starts there. Both are needed to start the check
    }
    uint16_t voltage_diff_battery3_towards_main =
        abs(datalayer.battery.status.voltage_dV - datalayer.battery3.status.voltage_dV);
    static uint8_t secondsOutOfVoltageSyncBattery3 = 0;

    if (voltage_diff_battery3_towards_main <= 15) {  // If we are within 1.5V between the batteries
      clear_event(EVENT_VOLTAGE_DIFFERENCE_BAT3);
      secondsOutOfVoltageSyncBattery3 = 0;
      if (datalayer.system.status.system_status == FAULT) {
        // If main battery is in fault state, disengage the second battery
        datalayer.system.status.battery3_allowed_contactor_closing = false;
      } else {  // If main battery is OK, allow second battery to join
        datalayer.system.status.battery3_allowed_contactor_closing = true;
      }
    } else {  //Voltage between the two packs is too large
      //If we start to drift out of sync between the two packs for more than 10 seconds, open contactors
      //We alert user if we have been out of sync for more than 3 seconds, but we allow 10 seconds before we disengage the second battery
      if (secondsOutOfVoltageSyncBattery3 < 10) {
        secondsOutOfVoltageSyncBattery3++;
        if (secondsOutOfVoltageSyncBattery3 > 3) {
          set_event(EVENT_VOLTAGE_DIFFERENCE_BAT3, (uint8_t)(voltage_diff_battery3_towards_main / 10));
        }
      } else {  //10 seconds out of sync, disengage the second battery
        datalayer.system.status.battery3_allowed_contactor_closing = false;
      }
    }
  }
}
