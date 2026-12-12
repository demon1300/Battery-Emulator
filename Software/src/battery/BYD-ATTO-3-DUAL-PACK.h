#ifndef BYD_ATTO_3_DUAL_PACK_H
#define BYD_ATTO_3_DUAL_PACK_H

#include <stdint.h>

class BydAttoBattery;

// Two BYD packs on one inverter. With balancing enabled, the coordinator owns both packs' contactors:
// it takes a terminated pack off the DC link so the other can finish, holds each open long enough
// to arm BMS balancing, then rejoins them. Each driver keeps its own post-charge inhibit until that
// pack has discharged enough to rearm.
class BydDualPackCoordinator {
 public:
  // Finish each pack and isolate it for its balancing hold. The higher pack goes back on first;
  // the other joins when the two voltages match, at whatever load the first is carrying.
  enum class State : uint8_t {
    Off,
    Starting,
    Parallel,        // both closed, charge and discharge
    Pausing,         // quiescing the bus before opening `moving`
    Opening,         // waiting for `moving` to confirm open
    FinishingOther,  // one pack open and arming, the other finishing and carrying the house
    Settling,        // both open for the last pack's balancing hold
    Rejoining,       // closing `moving`, waiting for confirmation
    Converging,      // one pack closed and carrying the house, waiting for the open one to match
    Complete,        // both closed and done; balancing bleeds from here, contactors closed
    Blocked
  };
  enum class Reason : uint8_t { None, Telemetry, Configuration, Stop, Current, Voltage, Contactor, Disabled };

  void configure(BydAttoBattery* first, BydAttoBattery* second);
  bool configured() const { return packs[0] && packs[1]; }
  bool owns_contactors() const { return state != State::Off; }
  bool can_disable() const;
  // True only while a pack is deliberately off the bus, so its voltage legitimately differs.
  bool pack_isolated() const { return opened != 0; }
  void update(uint32_t now);
  // Runs after both packs have published their values each cycle, before safety and the aggregate.
  // Only ever lowers a pack's limits, and marks a deliberately opened pack off the DC link.
  void apply_limits();
  // Parallel safety can withdraw permission after apply_limits(), before aggregation.
  void stop_power();
  // Both packs finished when the bank isolates them; otherwise the first to finish ends the charge.
  bool charge_finished() const;
  bool recovery_available() const { return state == State::Blocked; }
  void request_recovery() { recovery_requested = true; }
  State get_state() const { return state; }
  Reason get_reason() const { return reason; }
  uint8_t completed_packs() const { return completed; }
  uint8_t held_packs() const { return held; }

 private:
  BydAttoBattery* packs[2] = {};
  State state = State::Off;
  Reason reason = Reason::None;
  uint32_t entered = 0;
  uint32_t quiet_since = 0;  // when the state's waiting condition last began to hold
  int16_t steady_dA = 0;     // the connected pack's current when a rejoin match began
  uint32_t hold_since[2] = {};
  uint8_t seen_termination = 0;  // consumed edges, retained across an aborted cycle
  uint8_t completed = 0;         // packs whose BMS has terminated this cycle
  uint8_t held = 0;              // packs that have been open long enough to arm balancing
  uint8_t opened = 0;            // packs WE deliberately took off the bus
  uint8_t moving = 0;
  bool recovery_requested = false;

  static constexpr uint32_t FRESH_MS = 3000;
  static constexpr uint32_t QUIET_MS = 5000;
  static constexpr uint32_t MOVE_TIMEOUT_MS = 120000;
  // A rejoin needs the checked 0x438 decivolt reading on BOTH packs. The connected pack's is the bus,
  // the open pack's is its own, so their difference is what the closing contactor will make onto.
  // About 0.15 ohm a pack (measured on one) turns each volt into 3-4 A between them.
  static constexpr uint16_t REJOIN_DELTA_DV = 10;  // start a close within this
  static constexpr uint16_t REJOIN_ABORT_DV = 30;  // call it off beyond this, while the BMS has not moved
  static constexpr uint32_t STEADY_MS = 3000;      // matched this long at a steady current
  static constexpr int16_t STEADY_BAND_DA = 50;
  static constexpr int16_t REJOIN_MAX_CURRENT_DA = 500;
  static constexpr int16_t QUIET_CURRENT_DA = 10;
  // If the other pack has not finished in this long, the charge is not coming back today.
  static constexpr uint32_t FINISH_TIMEOUT_MS = 21600000;  // 6 h

  bool fresh(uint32_t now) const;
  bool closed(uint8_t i) const;
  bool quiet() const;
  bool matched(uint16_t limit_dV = REJOIN_DELTA_DV) const;
  uint8_t higher_pack(uint8_t tie) const;
  bool voltages_disagree(uint32_t now) const;
  bool compatible() const;
  void mark_held(uint32_t now);
  void transition(State next, uint32_t now);
  void block(Reason why, uint32_t now);
  void cancel_moves();
  void pause_for(uint8_t pack, uint32_t now);  // always to OPEN; closes go straight to Rejoining
  void command_close(uint8_t pack, uint32_t now);
  void publish_control();
};

extern BydDualPackCoordinator byd_dual_pack;

#endif
