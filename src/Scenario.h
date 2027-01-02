#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <functional>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "DriverCommand.h"
#include "SteeringRack.h"
#include "VehicleState.h"

class ExternalSimConnector;

namespace ev1sim {

// The PIM code a "pim_dtc_NNN_active" stats field names (NNN three digits,
// 001..128, the range of the PIM's published active-code bitmap), or 0 when
// `field` is not such a name.
inline unsigned PimDtcActiveFieldCode(const std::string& field) {
    static const std::string kPrefix = "pim_dtc_";
    static const std::string kSuffix = "_active";
    if (field.size() != kPrefix.size() + 3u + kSuffix.size()) return 0u;
    if (field.compare(0, kPrefix.size(), kPrefix) != 0) return 0u;
    if (field.compare(kPrefix.size() + 3u, kSuffix.size(), kSuffix) != 0) return 0u;
    unsigned code = 0u;
    for (std::size_t i = kPrefix.size(); i < kPrefix.size() + 3u; ++i) {
        const char c = field[i];
        if (c < '0' || c > '9') return 0u;
        code = code * 10u + static_cast<unsigned>(c - '0');
    }
    return (code >= 1u && code <= 128u) ? code : 0u;
}

class PhysicalWorld;

// One scheduled scenario action. Fires when sim_time crosses at_time_s.
//
// Action semantics:
//   set_throttle / set_brake / set_steering:  override the corresponding
//       DriverCommand field for every subsequent tick until another set_*
//       overrides it.  Use value = 0 to release.  Steering value is in
//       [-1, 1], and the wheel turns to it at kHandSpeedPerS, not in one tick.
//   key_on_cycle:  cycle the RSA key one detent (OFF → ACC → RUN → OFF, …).
//       After two cycles from cold the vehicle is in RUN; a cycle never
//       downgrades RUN→ACC.  The first cycle enters the keypad code (opening
//       the RSA auth window) then presses ACC; the second presses RUN, queued
//       after the code so RUN is authenticated even when the two cycles are
//       only ~300 ms apart.  See RsaKeypadDriver (src/PhysicalWorld.h).
//   headlight_cycle:  cycle the combination switch (OFF → PARK → ON → HI).
//   prnd_up / prnd_down:  shift the PRND selector one position toward D / P.
//   turn_signal_left / turn_signal_right:  toggle that turn-signal direction.
//   hazard:  toggle the hazard switch.
//   ipc_trip_reset:  press the IPC trip-reset button (momentary).
//   cruise_set / cruise_resume / cruise_cancel / cruise_speed_up / cruise_speed_down:
//       press the corresponding cruise stalk button (momentary).
//   exterior_keypad_code:  enter the factory 5-digit code "11111" on the RSA
//       EXTERIOR keypad as a timed button sequence (~100 ms per digit, so the
//       whole entry takes ~0.5 s — schedule any follow-on door_handle_driver
//       at least 1 s later).
//   door_handle_driver:  pull the driver door handle (momentary).
//   door_lock_switch:  press a door-lock rocker once.  value != 0 is a LOCK
//       press, value == 0 an UNLOCK press (the same 1=locked/0=unlocked
//       encoding as the door_lock_cmd_* columns).  value2 picks the door:
//       0 (default) = LH/driver, non-zero = RH/passenger.  The contact closes
//       for a few hundred ms and opens again, because the junction block's
//       lock module one-shots on the RISING edge and a held rocker never
//       re-pulses.  Nothing about the lock state is asserted here: what the
//       motors then do is the electronics' answer, read back on the
//       door_lock_motor_* columns.
//       Press ONE side per event.  The lock module ORs the two doors' inputs,
//       so a single press is what commands both motors — pressing both at once
//       would hide whether that OR works.
//   set_horn:      value != 0 closes the driver horn contact (circuit 28) and
//       holds it until a set_horn 0; the LHJB decides which tones sound.
//   park_brake_press:  press the momentary park brake button once (held
//       about 200 ms, ParkBrakeButton).  The button has no position: each
//       press asks the BTCM to apply or release, and what the rear brakes then
//       do is the BTCM's answer.
//   set_charge_coupler:  value != 0 mates the charge paddle in the
//       receptacle and holds it there until a set_charge_coupler 0 pulls it.
//       The paddle is all this sets: whether the car then charges is the
//       BPM's and the charger's answer.
//   lane_hold:  engage the scenario's lane-keeping driver: every tick until
//       lane_release, steering is computed to hold the chassis on the world
//       line y = value (metres), travelling along it toward +x, from pos_x /
//       pos_y / yaw_rate in the VehicleState of the previous scenario tick
//       (SimApp ticks the scenario once per render tick, 60 Hz).  Assumes
//       travel in the +x direction, which every shipped level spawns for; a
//       -x scenario would need the course and target wrapped.  This is the
//       scripted driver's hands on the wheel during a SETTLE: an open-loop
//       coast holds whatever heading the launch wrote (measured on
//       abs_split_mu: +0.40 deg by the throttle release, the two driven
//       fronts not spinning equally under full throttle), and 0.4 deg held
//       over the 145 m to the brake is 1.3 m — more than the EV1's 0.735 m
//       front half-track, so the brake event landed with all four wheels
//       on one surface.  A spawn offset cannot fix that, because the drift
//       is not a constant (measured 2026-09-08 on the same scenario:
//       +1.28 m and +1.30 m on one pair of runs, +0.49 m on another,
//       +0.47 m from a spawn 1.15 m to the right).
//       Overrides any set_steering while engaged.  Steers on the measured
//       course, not the body heading: see Scenario::LaneHoldSteering.
//       value2 picks the driver: 0 (default) the gentle coast-settle driver
//       above; 1 the split-stop TEST DRIVER, who keeps the car on the seam
//       through a braked stop with the steering budget UN ECE R13-H Annex 6
//       sec. 5.3.7 allows (120 deg of steering wheel).  Re-issue lane_hold
//       with value2 1 on the brake tick to hand over.
//   lane_release:  disengage lane_hold and centre the wheel (steering held
//       at 0 until a later set_steering).  Schedule it on the brake tick
//       so the stop itself is open-loop: what the car does under the
//       brake is then the brake system's answer, not the driver's.
//   decel_hold:  engage the scenario's braking driver: every tick until
//       decel_release or a set_brake, the brake pedal is computed to hold a
//       steady deceleration of value m/s^2 (positive), from accel_long in the
//       VehicleState of the previous scenario tick.  A person asked for a
//       firm stop presses until the car slows the way they want, so the
//       pedal TRAVEL it took is the measured answer: after a fault that
//       leaves less braking behind the pedal, the same deceleration needs
//       more travel (brakes manual p310: "In the event of a failure resulting
//       in front braking system apply only, the brake pedal travel will
//       increase").  Overrides a held set_brake while engaged; below
//       kDecelHoldStopMps the pedal is held where it is, because a car at
//       rest has no deceleration left to steer by.  See
//       Scenario::DecelHoldPedal for the law and its gains.
//   decel_release:  disengage decel_hold and lift the pedal (brake held at
//       0 until a later set_brake).
//   flash_to_pass: value != 0 holds the combination-switch flash-to-pass lever
//       until a flash_to_pass 0.
//
// Conditional events (gate event-list progression):
//   wait_for_speed:  block subsequent events until speed_mps >= value.
//       Once the threshold is reached the gate releases and the next
//       event fires on the same tick.  Acts as a barrier — useful when
//       a follow-on action (cruise_set) requires the car to first reach
//       a minimum speed.  No timeout — pair with the scenario's
//       max_time_s if a runaway is possible.
//
// Assertions:
//   assert_speed_within:  at this scheduled time, check |speed_mps - value|
//       <= value2.  Result is logged; if it fails, IsScenarioFailed()
//       returns true and the run reports a non-zero exit code.  Useful
//       for verifying cruise-control hold, brake-stopping distance, etc.
//
// Unknown actions log a warning and are skipped — keeps a typo from
// killing the run.
struct ScenarioEvent {
    double      at_time_s = 0.0;
    std::string action;
    double      value = 0.0;     // primary value (set_throttle target, wait_for_speed threshold, etc.)
    double      value2 = 0.0;    // secondary value (assert_speed_within tolerance, etc.)
};

// What to record at the configured sample period.  Fields recognised by
// Scenario::WriteStatsRow:
//   sim_time_s, speed_mps, accel_long, accel_lat, accel_vert, yaw_rate,
//   applied_throttle, applied_front_brake, applied_rear_brake,
//   throttle_cmd_q8, throttle_cmd_fresh,
//   cruise_active (bus, when published), motor_rpm, motor_torque_nm,
//   front_brake_pressure, rear_brake_position,
//   ipc_brake_telltale, ipc_antilock_telltale, ipc_air_bag_telltale,
//   ipc_service_now_telltale, ipc_reduced_perf_telltale,
//   ipc_check_messages_telltale, applied_steering, charge_coupler_present,
//   decel_target_mps2, prnd_position (0 = P, 1 = R, 2 = N, 3 = D)
struct ScenarioStats {
    std::string              output_csv;
    std::vector<std::string> fields;
    double                   sample_period_s = 0.05;  // 20 Hz default
};

// Scenario hook interface — SimApp implements these so the Scenario can
// dispatch physical-world actions without depending on Irrlicht / Chrono.
class ScenarioHooks {
public:
    virtual ~ScenarioHooks() = default;
    virtual void KeyOnCycle()         = 0;
    virtual void HeadlightCycle()     = 0;
    virtual void PrndUp()             = 0;
    virtual void PrndDown()           = 0;
    virtual void TurnSignalLeft()     = 0;
    virtual void TurnSignalRight()    = 0;
    virtual void HazardToggle()       = 0;
    virtual void IpcTripResetPress()  = 0;
    virtual void ParkBrakePress()     = 0;
    virtual void CruiseSet()          = 0;
    virtual void CruiseResume()       = 0;
    virtual void CruiseCancel()       = 0;
    virtual void CruiseSpeedUp()      = 0;
    virtual void CruiseSpeedDown()    = 0;
    // Door locks: headless equivalents of the Lock All / Unlock All UI
    // buttons — drive every door-lock to LOCKED / unlocked at once, so
    // acceptance scenarios can exercise the lock/unlock actuation timeline
    // without the interactive UI.
    virtual void DoorLockAll()        = 0;
    virtual void DoorUnlockAll()      = 0;
    // One momentary press of a door-lock rocker: lock=true closes that door's
    // LOCK contact, lock=false its UNLOCK contact; driver_door=true is the
    // LH/driver rocker, false the RH/passenger one.  Unlike DoorLockAll this
    // does NOT set a lock state — it closes a switch contact and leaves the
    // outcome to the junction block, so a scenario using it exercises the
    // electronics instead of asserting the answer it wanted.
    virtual void DoorLockSwitchPress(bool lock, bool driver_door) = 0;
    // RSA EXTERIOR keypad (the five buttons on the driver's door pillar) —
    // queues the factory 5-digit code "11111" as a timed button sequence,
    // exactly as the interactive `K` binding does. This is the physical way
    // a locked EV1 is opened from outside; door_unlock_all is the UI
    // shortcut that bypasses the RSA's code validation entirely.
    virtual void ExteriorKeypadCode() = 0;
    // Driver door handle pull. With the RSA's code-OK window open the RSA
    // publishes door_lock_cmd = unlocked; with it closed the pull is refused.
    virtual void DoorHandleDriver()   = 0;
    // Combination-switch flash-to-pass lever, held until released.
    virtual void FlashToPass(bool held) = 0;
    // Fault injection (used by external acceptance scenarios): fail=true
    // opens the accelerator pedal sensor's connector
    // (DRIVER_ES_PEDAL_SENSOR_OPEN): all three tracks read 0 at the PIM.
    // fail=false reconnects it.
    virtual void FailThrottleInput(bool fail) = 0;
    // Vehicle-plant fault injection (scenario action "hv_isolation_fault"):
    // an insulation fault from ONE HV lead to chassis. lead 1 = HV+, 2 = HV-,
    // 0 = none (clears); leak_kohm = the fault path's resistance (0 = dead
    // short). The EV1's Auto Disconnect detects it as an imbalance of the
    // chassis-to-lead voltages (batt-685 ISOLATION DETECTION).
    virtual void HvIsolationFault(int lead, double leak_kohm) = 0;
    // Vehicle-plant fault injection (scenario action "bpm_memory_fault"): which
    // of the BPM's internal memories has failed, as the bitmask
    // BPM_INTERNAL_MEMORY_FAULT carries (0x01 RAM, 0x02 ROM, 0x04 EEPROM,
    // 0x08 EEPROM checksum; 0 = none). Held until the next action.
    virtual void BpmMemoryFault(std::uint8_t mask) = 0;
    // A crash pulse at the SDM (scenario actions "sdm_velocity_exceed" and
    // "sdm_arming_sensor"). The SDM's sensing device and arming sensor are
    // inside the module, and the sim models them at their outputs (sir-94):
    // `count` more times the velocity-change signal exceeded its stored
    // value, and whether the arming sensor is closed (held until the next
    // action).
    virtual void SdmVelocityExceed(std::uint32_t count) = 0;
    virtual void SdmArmingSensor(bool closed) = 0;
    // The shifter's coast-down button position (scenario action
    // "coast_down_switch"), held until the next action. The RSA reports it to
    // the PIM, which then commands coast-down drag (propulsion p57).
    virtual void CoastDownSwitch(bool on) = 0;
    // The charge paddle (scenario action "set_charge_coupler"): mated=true
    // puts it in the receptacle, false pulls it. The level the connector
    // publishes on 4060, exactly as the interactive coupler toggle sets it.
    // Not pure: a hooks implementer with no physical world has no paddle.
    virtual void SetChargeCoupler(bool /*mated*/) {}
};

class Scenario {
public:
    // How fast a scripted set_steering turns the wheel, in DriverCommand
    // steering units per second: 963 deg/s of steering wheel, the fastest a
    // test driver kept up for one second in NHTSA's emergency manoeuvres
    // (DOT HS 809 875, Table 5.3).
    static constexpr double kHandSpeedPerS = 963.0 / kHandwheelDegPerSteeringUnit;

    // Load a scenario from the given JSON file.  Returns std::nullopt on
    // parse / IO failure (with a [Scenario] error logged to stderr).
    static std::optional<Scenario> LoadFromFile(const std::string& path);

    // Construct from raw fields (tests + LoadFromFile).
    Scenario() = default;

    // Apply pending events for the current sim time.  Holds for any
    // set_throttle / set_brake / set_steering values.  Calls hooks for
    // physical-world events.  state.speed_mps is read by wait_for_speed
    // / assert_speed_within actions; pass the physics state from the
    // previous substep.
    void Tick(double sim_time, const VehicleState& state,
              ScenarioHooks& hooks, DriverCommand& cmd);

    // True if any assert_* action has failed during the run.  Surfaces
    // the failure to the SimApp run loop so it can return a non-zero
    // exit code.
    bool IsScenarioFailed() const { return m_failed_assertions > 0; }
    int  FailedAssertions() const { return m_failed_assertions; }
    int  PassedAssertions() const { return m_passed_assertions; }

    // Write the CSV header (idempotent — only the first call does work).
    void OpenStats();

    // Sample stats if the configured sample period has elapsed.
    //
    // `physical` is the body-peripheral plant: some columns report what an
    // ev1sim actuator DID (a door-lock motor's winding state and stroke), which
    // is not derivable from `state` or from `bus` alone.  It is a required
    // argument rather than an optional one so a caller that forgot it is a
    // compile error — the alternative silently writes a column of zeros, which
    // is indistinguishable from a plant that never moved.
    void MaybeSampleStats(double sim_time, const VehicleState& state,
                          const PhysicalWorld& physical,
                          const ExternalSimConnector& bus,
                          const DriverCommand& applied_cmd);

    // Flush + close the stats file.
    void Close();

    // Names this writer did not recognise, in the order they were first seen.
    // Empty on a scenario whose every stats field is implemented.
    const std::set<std::string>& unknown_fields() const { return m_warned_fields; }

    bool IsDone(double sim_time) const {
        return m_max_time_s > 0.0 && sim_time >= m_max_time_s;
    }

    double               max_time_s() const { return m_max_time_s; }
    const std::string&   driver_mode() const { return m_driver_mode; }
    const std::string&   name()        const { return m_name; }
    // True if this scenario drives/asserts on signals only the external
    // electronics sim produces (BTCM ABS, PIM cruise, ...); SimApp skips the
    // run when that sim can never be present (stub build / --external-sim off).
    bool                 requires_external_sim() const { return m_requires_external_sim; }
    bool                 has_stats()   const { return !m_stats.output_csv.empty(); }
    const ScenarioStats& stats() const { return m_stats; }
    std::size_t          event_count() const { return m_events.size(); }
    // The parsed event list, in fire order.  Exposed so tests can reason about
    // the SCHEDULE — in particular where a set_brake sits relative to a
    // wait_for_speed barrier, which decides whether the car gets any settle
    // before the brake or is braked on the tick the throttle releases.
    const std::vector<ScenarioEvent>& events() const { return m_events; }

    bool lane_hold_engaged() const { return m_lane_hold_y.has_value(); }
    bool decel_hold_engaged() const { return m_decel_target.has_value(); }
    // The decel_hold target (m/s^2), 0 while disengaged: the stats column
    // decel_target_mps2.
    double decel_target_mps2() const { return m_decel_target.value_or(0.0); }

    // Test-only setters.
    void set_events(std::vector<ScenarioEvent> e) { m_events = std::move(e); }
    void set_stats(ScenarioStats s)               { m_stats  = std::move(s); }
    void set_max_time_s(double v)                 { m_max_time_s = v; }
    void set_driver_mode(const std::string& v)    { m_driver_mode = v; }
    void set_requires_external_sim(bool v)        { m_requires_external_sim = v; }

private:
    std::string                m_name;
    std::string                m_driver_mode = "local";
    double                     m_max_time_s  = 0.0;
    bool                       m_requires_external_sim = false;

    std::vector<ScenarioEvent> m_events;
    std::size_t                m_next_event = 0;

    // Held DriverCommand overrides (set_throttle / set_brake / set_steering).
    // optional: when engaged, the scenario forces the field to this value
    // every tick until released by another set_* event.
    std::optional<double>      m_held_throttle;
    std::optional<double>      m_held_brake;
    std::optional<double>      m_held_steering;
    // Where the steering command stood at the last tick, and when: a scripted
    // set_steering turns on from here at kHandSpeedPerS.
    double                     m_hand = 0.0;
    std::optional<double>      m_hand_t;
    // lane_hold target (world y, metres); disengaged when empty.
    std::optional<double>      m_lane_hold_y;
    // Which lane-hold driver: 0 the coast-settle driver, 1 the split-stop
    // test driver (lane_hold value2; see LaneHoldSteering).
    int                        m_lane_profile = 0;
    // Previous-tick chassis position, from which the lane hold derives the
    // COURSE (direction of travel) — see LaneHoldSteering for why it steers
    // on course rather than on body heading.  Empty on the first tick.
    struct LanePoint { double x, y; };
    std::optional<LanePoint>   m_lane_prev;
    // Last lane-hold steering output and its sim time: the test driver's
    // hand lag filters from here (see LaneHoldSteering).
    double                     m_lane_out = 0.0;
    std::optional<double>      m_lane_out_t;
    // Lane-hold output when the test driver took the wheel: its steering
    // budget is measured from here.
    double                     m_lane_base = 0.0;
    // Lane-keeping steering command in [-1, 1] for the current state; see
    // the definition for the law and the gain provenance.  Updates
    // m_lane_prev and the hand-lag state.
    double LaneHoldSteering(const VehicleState& state, double sim_time);
    // Below this speed decel_hold holds the pedal still (see DecelHoldPedal).
    static constexpr double    kDecelHoldStopMps = 0.5;
    // decel_hold target deceleration (m/s^2, positive); disengaged when empty.
    std::optional<double>      m_decel_target;
    // The braking driver's state: its integral term and its last pedal
    // output with the sim time it was written (the foot lag filters from
    // there).
    double                     m_decel_integ = 0.0;
    double                     m_decel_out = 0.0;
    std::optional<double>      m_decel_out_t;
    // Brake pedal travel in [0, 1] that the braking driver applies for the
    // current state; see the definition for the law and the gains.
    double DecelHoldPedal(const VehicleState& state, double sim_time);
    // Horn contact, held like the pedals: set_horn value != 0 closes the
    // single driver horn contact (circuit 28) until the next set_horn 0.
    std::optional<bool>        m_held_horn;

    ScenarioStats              m_stats;
    std::ofstream              m_csv;
    bool                       m_csv_opened = false;
    double                     m_last_stats_sim_time = -1.0;

    int                        m_passed_assertions = 0;
    int                        m_failed_assertions = 0;

    // Stats field names this writer does not implement, so the warning fires
    // once per name rather than once per sample row.
    std::set<std::string>      m_warned_fields;

    // Report an unrecognised stats field once. The cell stays blank; see the
    // definition for why that is deliberate and what the warning adds.
    void WarnUnknownField(const std::string& f);
};

}  // namespace ev1sim
