#include "Scenario.h"

#include "BusSnoop.h"  // BtcmResponseField

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <iostream>
#include <nlohmann/json.hpp>
#include <sstream>

#include "ExternalSimConnector.h"
#include "PhysicalWorld.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace ev1sim {

using json = nlohmann::json;

namespace {

bool ApplyDriverFieldEvent(const ScenarioEvent& e, std::optional<double>& held) {
    if (e.action == "set_throttle" || e.action == "set_brake" ||
        e.action == "set_steering") {
        held = e.value;
        return true;
    }
    return false;
}

}  // namespace

std::optional<Scenario> Scenario::LoadFromFile(const std::string& path) {
    std::ifstream f(path);
    if (!f.is_open()) {
        std::cerr << "[Scenario] cannot open '" << path << "'\n";
        return std::nullopt;
    }
    json j;
    try {
        j = json::parse(f);
    } catch (const std::exception& ex) {
        std::cerr << "[Scenario] parse error in '" << path << "': "
                  << ex.what() << "\n";
        return std::nullopt;
    }

    Scenario s;
    if (j.contains("name"))        s.m_name        = j["name"].get<std::string>();
    if (j.contains("driver_mode")) s.m_driver_mode = j["driver_mode"].get<std::string>();
    if (j.contains("max_time_s"))  s.m_max_time_s  = j["max_time_s"].get<double>();
    if (j.contains("requires_external_sim"))
        s.m_requires_external_sim = j["requires_external_sim"].get<bool>();

    if (j.contains("events") && j["events"].is_array()) {
        for (const auto& ev : j["events"]) {
            ScenarioEvent e;
            if (ev.contains("at_time_s")) e.at_time_s = ev["at_time_s"].get<double>();
            if (ev.contains("action"))    e.action    = ev["action"].get<std::string>();
            if (ev.contains("value"))     e.value     = ev["value"].get<double>();
            if (ev.contains("value2"))    e.value2    = ev["value2"].get<double>();
            // Comment-only entries (e.g. {"//": "explanation"}) carry no
            // action — skip them.  This lets scenario authors interleave
            // free-form notes with real events.
            if (e.action.empty()) continue;
            s.m_events.push_back(std::move(e));
        }
    }
    // Stable ordering by time so events fire in the right order regardless of
    // file authoring order.
    std::stable_sort(s.m_events.begin(), s.m_events.end(),
              [](const ScenarioEvent& a, const ScenarioEvent& b) {
                  return a.at_time_s < b.at_time_s;
              });

    if (j.contains("stats") && j["stats"].is_object()) {
        const auto& st = j["stats"];
        if (st.contains("output_csv"))      s.m_stats.output_csv      = st["output_csv"].get<std::string>();
        if (st.contains("sample_period_s")) s.m_stats.sample_period_s = st["sample_period_s"].get<double>();
        if (st.contains("fields") && st["fields"].is_array()) {
            for (const auto& f : st["fields"]) {
                s.m_stats.fields.push_back(f.get<std::string>());
            }
        }
    }

    if (s.m_stats.fields.empty() && !s.m_stats.output_csv.empty()) {
        // Sensible default: speed + applied actuators + bus throttle freshness.
        s.m_stats.fields = {"sim_time_s", "speed_mps", "applied_throttle",
                            "applied_front_brake", "throttle_cmd_q8",
                            "throttle_cmd_fresh"};
    }

    std::cout << "[Scenario] loaded '" << s.m_name
              << "' from " << path
              << " (" << s.m_events.size() << " events, "
              << "driver_mode=" << s.m_driver_mode << ", "
              << "max_time=" << s.m_max_time_s << " s"
              << (s.m_requires_external_sim ? ", requires_external_sim" : "")
              << ")\n";
    return s;
}

void Scenario::Tick(double sim_time, const VehicleState& state,
                    ScenarioHooks& hooks, DriverCommand& cmd) {
    while (m_next_event < m_events.size() &&
           m_events[m_next_event].at_time_s <= sim_time) {
        const auto& e = m_events[m_next_event];

        // Conditional barrier: wait_for_speed blocks subsequent events
        // until vehicle speed reaches the threshold.  Don't advance the
        // index; just bail out of the dispatch loop.
        if (e.action == "wait_for_speed") {
            if (state.speed_mps >= e.value) {
                std::cout << "[Scenario] t=" << sim_time
                          << " wait_for_speed released "
                          << "(speed=" << state.speed_mps
                          << " >= " << e.value << " m/s)\n";
                ++m_next_event;
                continue;  // try next event on the same tick
            }
            // Still waiting — leave the index where it is.
            break;
        }

        ++m_next_event;
        std::cout << "[Scenario] t=" << sim_time
                  << " action=" << e.action;
        if (e.action.rfind("set_", 0) == 0)        std::cout << " value=" << e.value;
        if (e.action == "assert_speed_within")     std::cout << " target=" << e.value
                                                              << " tol=" << e.value2;
        std::cout << "\n";

        if (e.action == "set_throttle") {
            m_held_throttle = e.value;
        } else if (e.action == "set_brake") {
            m_held_brake = e.value;
            m_decel_target.reset();
        } else if (e.action == "set_steering") {
            m_held_steering = e.value;
            if (!m_hand_t) m_hand_t = e.at_time_s;
        } else if (e.action == "assert_speed_within") {
            const double err = state.speed_mps - e.value;
            const double abs_err = err < 0.0 ? -err : err;
            if (abs_err <= e.value2) {
                ++m_passed_assertions;
                std::cout << "[Scenario] ASSERT PASS: speed "
                          << state.speed_mps << " ≈ " << e.value
                          << " (|err|=" << abs_err
                          << " <= " << e.value2 << ")\n";
            } else {
                ++m_failed_assertions;
                std::cerr << "[Scenario] ASSERT FAIL: speed "
                          << state.speed_mps << " not within "
                          << e.value2 << " of " << e.value
                          << " (|err|=" << abs_err << ")\n";
            }
        } else if (e.action == "key_on_cycle")        { hooks.KeyOnCycle();
        } else if (e.action == "headlight_cycle")     { hooks.HeadlightCycle();
        } else if (e.action == "prnd_up")             { hooks.PrndUp();
        } else if (e.action == "prnd_down")           { hooks.PrndDown();
        } else if (e.action == "turn_signal_left")    { hooks.TurnSignalLeft();
        } else if (e.action == "turn_signal_right")   { hooks.TurnSignalRight();
        } else if (e.action == "hazard")              { hooks.HazardToggle();
        } else if (e.action == "ipc_trip_reset")      { hooks.IpcTripResetPress();
        } else if (e.action == "cruise_set")          { hooks.CruiseSet();
        } else if (e.action == "cruise_resume")       { hooks.CruiseResume();
        } else if (e.action == "cruise_cancel")       { hooks.CruiseCancel();
        } else if (e.action == "cruise_speed_up")     { hooks.CruiseSpeedUp();
        } else if (e.action == "cruise_speed_down")   { hooks.CruiseSpeedDown();
        } else if (e.action == "door_lock_all")       { hooks.DoorLockAll();
        } else if (e.action == "door_unlock_all")     { hooks.DoorUnlockAll();
        } else if (e.action == "door_lock_switch")    {
            // value  != 0 → LOCK press, == 0 → UNLOCK press: the same
            //               1=locked / 0=unlocked encoding the door_lock_cmd_*
            //               columns use.
            // value2 == 0 → LH/driver rocker (default), != 0 → RH/passenger.
            hooks.DoorLockSwitchPress(e.value != 0.0, e.value2 == 0.0);
        } else if (e.action == "exterior_keypad_code"){ hooks.ExteriorKeypadCode();
        } else if (e.action == "door_handle_driver")  { hooks.DoorHandleDriver();
        } else if (e.action == "set_horn")            { m_held_horn = (e.value != 0.0);
        } else if (e.action == "park_brake_press")    { hooks.ParkBrakePress();
        } else if (e.action == "flash_to_pass")       { hooks.FlashToPass(e.value != 0.0);
        } else if (e.action == "fail_throttle_input") {
            // value != 0 → fail, 0 → restore.
            hooks.FailThrottleInput(e.value != 0.0);
        } else if (e.action == "set_charge_coupler") {
            // The charge paddle: value != 0 mates it in the receptacle,
            // 0 pulls it. Held until the next set_charge_coupler.
            hooks.SetChargeCoupler(e.value != 0.0);
        } else if (e.action == "coast_down_switch") {
            // The shifter's coast-down button: value != 0 → coast down.
            hooks.CoastDownSwitch(e.value != 0.0);
        } else if (e.action == "hv_isolation_fault") {
            // value = fault-path resistance, kOhm (0 = dead short).
            // value2 = which HV lead: 1 = HV+, 2 = HV-, 0 = clear the fault.
            // A negative value also clears. BL-2026-07-18-hv-isolation-loss-vat.
            const int lead = (e.value < 0.0) ? 0 : static_cast<int>(e.value2);
            hooks.HvIsolationFault(lead, e.value < 0.0 ? 0.0 : e.value);
        } else if (e.action == "bpm_memory_fault") {
            // value = the failed-memory bitmask (Scenario.h BpmMemoryFault).
            hooks.BpmMemoryFault(static_cast<std::uint8_t>(
                std::clamp(e.value, 0.0, 255.0)));
        } else if (e.action == "sdm_velocity_exceed") {
            // value = how many exceedances in this event (at least 1).
            hooks.SdmVelocityExceed(static_cast<std::uint32_t>(
                std::clamp(e.value, 1.0, 255.0)));
        } else if (e.action == "sdm_arming_sensor") {
            // value != 0 closes the SDM's arming sensor, 0 opens it.
            hooks.SdmArmingSensor(e.value != 0.0);
        } else if (e.action == "lane_hold") {
            m_lane_hold_y = e.value;
            m_lane_profile = (e.value2 == 1.0) ? 1 : 0;
            // The test driver's budget is wheel ROTATION from where it
            // takes over (R13-H counts rotation), not wheel position.
            m_lane_base = m_lane_out;
            m_lane_prev.reset();
        } else if (e.action == "decel_hold") {
            m_decel_target = std::max(0.0, e.value);
            m_decel_integ  = 0.0;
            m_decel_out    = 0.0;
            m_decel_out_t.reset();
        } else if (e.action == "decel_release") {
            m_decel_target.reset();
            m_decel_out  = 0.0;
            m_decel_out_t.reset();
            m_held_brake = 0.0;
        } else if (e.action == "lane_release") {
            m_lane_hold_y.reset();
            m_lane_profile = 0;
            m_lane_out = 0.0;
            m_lane_out_t.reset();
            m_lane_base = 0.0;
            m_held_steering = 0.0;
        } else {
            std::cerr << "[Scenario] unknown action '" << e.action
                      << "' — skipping\n";
        }
    }

    if (m_held_throttle) cmd.throttle    = *m_held_throttle;
    if (m_held_brake)    cmd.front_brake = cmd.rear_brake = *m_held_brake;
    if (m_held_steering) {
        // Turn toward the scripted angle no faster than hands can.
        const double dt   = m_hand_t ? std::max(0.0, sim_time - *m_hand_t) : 0.0;
        const double step = kHandSpeedPerS * dt;
        cmd.steering = std::clamp(*m_held_steering, m_hand - step, m_hand + step);
    }
    if (m_lane_hold_y)   cmd.steering    = LaneHoldSteering(state, sim_time);
    m_hand   = cmd.steering;
    m_hand_t = sim_time;
    if (m_decel_target)  cmd.front_brake = cmd.rear_brake = DecelHoldPedal(state, sim_time);
    // One physical horn contact (circuit 28); SimApp ORs low||high into
    // HornButton::set_held, so driving both mirrors a closed contact.
    if (m_held_horn)     cmd.horn_low    = cmd.horn_high = *m_held_horn;
}

// Lane-keeping law: a look-ahead COURSE controller with yaw-rate damping.
//
//   psi_des = -atan2(y - y_target, L_look)        course that closes the offset
//   course  = atan2(dy, dx) over the last tick    direction of travel
//   steer   = k * (psi_des - course) - k_r * r    clamped to +/- kSteerLimit
//
// COURSE, NOT BODY HEADING — measured, not assumed.  A car coasting straight
// along a split-mu seam runs with a crab angle: the drag asymmetry is a yaw
// moment, the tyres balance it with a force couple, and a rear lateral force
// needs a rear slip angle, so the body sits ~0.8 deg off its own direction of
// travel (measured -0.83 deg at 17 m/s on level/flat_split_mu.json).  A
// heading-error controller reads that crab as "already turning toward the
// line" and parks the car 0.18 m off the seam, satisfied.  The course has no
// such offset: y is constant exactly when the course is zero, and the law
// asks for a zero course exactly when y is on target, so the closed loop
// settles ON the line with no integral term.  The tick displacement at 60 Hz
// and 17 m/s is 0.28 m in double precision, ample for the angle; below
// kMinStepM the course is undefined and the body heading stands in (only
// reachable if lane_hold is engaged on a stationary car).
//
// Sign convention: DriverCommand.steering > 0 is a LEFT turn (toward +y),
// yaw_deg > 0 is a nose toward +y (VehicleWorld: atan2(fwd.y, fwd.x)), so a
// car left of the line travelling straight gets a negative (rightward)
// command.  Verified against abs_brake_and_steer: set_steering +0.4 yaws
// +139 deg in the recorded baseline.
//
// @design 2026-09-08 claude — gains sized on the EV1 rack
// (kRoadWheelDegPerSteeringUnit, SteeringRack.h) at the
// ~20 m/s the ABS scenarios settle at:
//   kLookAheadM  15 m   ≈ 0.75 s of travel; lateral loop ≈ V / L_look
//                       ≈ 1.3 rad/s, well below the yaw dynamics.
//   kCourseGain  2.0    per rad of course error → 0.93 rad road-wheel per
//                       rad, i.e. 1 deg of error asks for 0.93 deg at the
//                       wheels.  Loop gain ≈ V/L * 0.93 ≈ 7.4 rad/s on the
//                       2.5 m wheelbase.
//   kYawRateGain 0.3    per rad/s, damps the loop.
//   kSteerLimit  0.3    8 deg road-wheel — a settle correction, not a swerve;
//                       the lane-keeping driver must never be the thing that
//                       writes a yaw story into a directional-stability test.
// Measured on abs_split_mu: see config/scenarios/abs_split_mu.json's header
// for the brake-entry position this delivers against the open-loop drift.
//
// THE SPLIT-STOP TEST DRIVER (lane_hold value2 = 1).  The settle driver above
// is deliberately gentle, and on the driver-corrected split stop that is the
// wrong driver: measured 2026-10-04 (electricsim abs_split_mu_hands_on), it
// let the car drift 0.74 m onto the
// asphalt, so the ice-side wheels crossed the seam.  A proving-ground driver
// on that test (UN ECE R13-H Annex 6 sec. 5.3.7) may use 120 deg of steering
// wheel in the first 2 s and must keep every tyre on its own side.  Same law,
// sharper gains, and the limit set to that budget:
// @design 2026-10-04 claude
//   kLookAheadM  6 m     ≈ 0.3 s at the stop's entry speed: answers the
//                        offset before it reaches the half-track.
//   kCourseGain  6.0     three times the settle driver's.
//   kYawRateGain 0.9     three times the settle driver's, to damp the ~1 Hz
//                        split-stop yaw mode.  With both at twice, the car
//                        is already 0.5 m across when the limit is reached
//                        and a front and a rear tyre cross the seam.
//   kSteerLimit  0.275   120 deg of steering-wheel ROTATION from the wheel
//                        position at handover
//                        (kHandwheelDegPerSteeringUnit, SteeringRack.h).
//   kHandLagS    0.2 s   a first-order lag on the command: hands, not a
//                        servo.  Without it the yaw-rate term answers every
//                        anti-lock pressure cycle and the wheel saws +-10 deg
//                        at ~8 Hz, which no driver does.  0.2 s (~0.8 Hz) is
//                        @inferred from the driver-model literature (McRuer's
//                        crossover model: an attentive driver's effective
//                        delay is 0.1-0.3 s), not measured on a person.
double Scenario::LaneHoldSteering(const VehicleState& state, double sim_time) {
    const bool test = (m_lane_profile == 1);
    const double kLookAheadM  = test ? 6.0 : 15.0;
    const double kCourseGain  = test ? 6.0 : 2.0;
    const double kYawRateGain = test ? 0.9 : 0.3;
    const double kSteerLimit  = test ? 120.0 / kHandwheelDegPerSteeringUnit : 0.3;
    constexpr double kMinStepM    = 1e-3;
    constexpr double kDegToRad    = M_PI / 180.0;

    double course = state.yaw_deg * kDegToRad;
    if (m_lane_prev) {
        const double dx = state.pos_x - m_lane_prev->x;
        const double dy = state.pos_y - m_lane_prev->y;
        if (std::hypot(dx, dy) >= kMinStepM) course = std::atan2(dy, dx);
    }
    m_lane_prev = LanePoint{state.pos_x, state.pos_y};

    const double e_y     = state.pos_y - *m_lane_hold_y;
    const double psi_des = -std::atan2(e_y, kLookAheadM);
    const double steer   = kCourseGain * (psi_des - course) - kYawRateGain * state.yaw_rate;
    const double base    = test ? m_lane_base : 0.0;
    // The budget is rotation from the handover position, but the command
    // itself never leaves the -1..1 range DriverCommand.steering promises.
    const double demand  = std::clamp(steer, std::max(base - kSteerLimit, -1.0),
                                             std::min(base + kSteerLimit,  1.0));

    // The test driver's hands lag the demand; the settle driver's do not
    // (its command is already gentle).  Tracking the output in both keeps
    // the handover on the brake tick continuous.
    constexpr double kHandLagS = 0.2;
    double out = demand;
    if (test) {
        const double dt = m_lane_out_t ? std::max(0.0, sim_time - *m_lane_out_t) : 0.0;
        out = m_lane_out + (demand - m_lane_out) * dt / (kHandLagS + dt);
    }
    m_lane_out   = out;
    m_lane_out_t = sim_time;
    return out;
}

// Braking-driver law: a PI loop on the measured deceleration, through a foot
// lag, clamped to the pedal's travel.
//
//   e     = target - (-accel_long)              deceleration still missing
//   integ = clamp(integ + kI * e * dt, 0, 1)    the foot's held position
//   want  = clamp(integ + kP * e, 0, 1)
//   pedal = pedal + (want - pedal) * dt / (kFootLagS + dt)
//
// The integral term is what makes the TRAVEL meaningful: at steady state the
// error is zero and the pedal sits wherever this car needs it for this
// deceleration, whatever braking is left behind the pedal.  Below
// kDecelHoldStopMps the pedal is frozen (a stopped car reads accel_long 0 and
// the loop would otherwise floor the pedal for no reason).
//
// @design 2026-11-28 claude — gains sized on the ev1sim pedal curve (full
// travel is 3448 kPa at the fronts with the rears at full clamp; roughly
// 8-10 m/s^2 per unit of travel on dry asphalt with every brake working):
//   kP         0.05 per m/s^2   a 3 m/s^2 shortfall asks for 0.15 travel now
//   kI         0.6  per m/s^2/s a 3 m/s^2 shortfall adds 0.18 travel per
//                               0.1 s; loop crossover ~0.5-1 rad/s on the
//                               healthy car, slower on a weakened one
//   kFootLagS  0.2 s            the same 0.1-0.3 s attentive-driver delay as
//                               the lane hold's hand lag (McRuer's crossover
//                               model), @inferred, not measured on a person
double Scenario::DecelHoldPedal(const VehicleState& state, double sim_time) {
    constexpr double kP = 0.05;
    constexpr double kI = 0.6;
    constexpr double kFootLagS = 0.2;
    const double dt = m_decel_out_t ? std::max(0.0, sim_time - *m_decel_out_t) : 0.0;
    m_decel_out_t = sim_time;
    if (state.speed_mps < kDecelHoldStopMps && m_decel_out > 0.0) return m_decel_out;
    const double e = *m_decel_target + state.accel_long;
    m_decel_integ = std::clamp(m_decel_integ + kI * e * dt, 0.0, 1.0);
    const double want = std::clamp(m_decel_integ + kP * e, 0.0, 1.0);
    m_decel_out += (want - m_decel_out) * dt / (kFootLagS + dt);
    return m_decel_out;
}

void Scenario::OpenStats() {
    if (m_csv_opened || m_stats.output_csv.empty()) return;
    m_csv.open(m_stats.output_csv, std::ios::out | std::ios::trunc);
    if (!m_csv.is_open()) {
        std::cerr << "[Scenario] cannot open stats CSV '"
                  << m_stats.output_csv << "'\n";
        return;
    }
    bool first = true;
    for (const auto& f : m_stats.fields) {
        if (!first) m_csv << ",";
        m_csv << f;
        first = false;
    }
    m_csv << "\n";
    m_csv_opened = true;
    std::cout << "[Scenario] stats → " << m_stats.output_csv
              << " (fields: " << m_stats.fields.size()
              << ", period " << m_stats.sample_period_s << " s)\n";
}

void Scenario::WarnUnknownField(const std::string& f) {
    // An unrecognised stats field is written as an EMPTY cell, and that stays
    // true: the acceptance tooling downstream keys its never-produced diagnostic
    // on an all-blank column, so making it a 0 would hide a missing producer
    // behind a plausible number.
    //
    // What changes here is that the run says so. A scenario naming a field this
    // writer does not implement used to be silent on this side and only visible
    // two repos away, as a rule scored on data nobody measured — which is how
    // the door-lock columns went four nightlies without anyone noticing they
    // were empty. Once per distinct name, so a 20 Hz sampler cannot flood.
    if (!m_warned_fields.insert(f).second) return;
    std::cerr << "[Scenario] stats field '" << f << "' is not implemented by "
              << "Scenario::MaybeSampleStats — its column will be BLANK in "
              << "every row of " << m_stats.output_csv << "\n";
}

void Scenario::MaybeSampleStats(double sim_time, const VehicleState& state,
                                const PhysicalWorld& physical,
                                const ExternalSimConnector& bus,
                                const DriverCommand& applied_cmd) {
    if (!m_csv_opened) return;
    if (m_last_stats_sim_time >= 0.0 &&
        sim_time - m_last_stats_sim_time < m_stats.sample_period_s) {
        return;
    }
    m_last_stats_sim_time = sim_time;

    const auto bus_throttle =
        bus.GetThrottleCmd(std::chrono::milliseconds(200));

    // Freshness window for the BTCM-sourced ABS-phase and rear-EMB reads.
    // This MUST match the control path's window (SimApp::kAbsFreshnessWindow
    // = 3000 ms, the authoritative source of truth).  The two diverged once:
    // this stats-CSV observer read the same signals with a 200 ms window while
    // the control path used 3000 ms.  Liveness comes from the BTCM's 120 ms
    // $91 Data Response, and the observed gap between frames can stretch
    // past 200 ms, so the observer wrongly declared the BTCM dead and
    // emitted the -1 no-data sentinel for a phase that was actually live (and
    // that the control path, on 3000 ms, still saw).  Keep the two in lockstep.
    //
    // That gap is measured in sim time now — see
    // ExternalSimConnector::SetSimTime.  The previous version of this comment
    // said the frames are "paced in sim time"; it is not.  The producer paces
    // its bit-level output on its own host clock, which is the second finding
    // in DECISION_QUEUE.md.
    constexpr auto kAbsPhaseFreshness = std::chrono::milliseconds(3000);
    const auto bus_abs    = bus.GetAbsPhaseFront(kAbsPhaseFreshness);
    const auto bus_rear   = bus.GetRearEmbCmd(kAbsPhaseFreshness);

    // Encode ABS phase as int for CSV-friendly plotting.
    auto phase_to_int = [](ExternalSimConnector::AbsPhaseFront::Phase p) -> int {
        switch (p) {
            case ExternalSimConnector::AbsPhaseFront::Phase::APPLY: return 0;
            case ExternalSimConnector::AbsPhaseFront::Phase::HOLD:  return 1;
            case ExternalSimConnector::AbsPhaseFront::Phase::DUMP:  return 2;
        }
        return 0;
    };

    auto write_field = [&](const std::string& f) -> void {
        if      (f == "sim_time_s")           m_csv << sim_time;
        else if (f == "speed_mps")            m_csv << state.speed_mps;
        else if (f == "accel_long")           m_csv << state.accel_long;
        else if (f == "accel_lat")            m_csv << state.accel_lat;
        else if (f == "accel_vert")           m_csv << state.accel_vert;
        else if (f == "yaw_rate")             m_csv << state.yaw_rate;
        else if (f == "yaw_deg")              m_csv << state.yaw_deg;
        else if (f == "pitch_deg")            m_csv << state.pitch_deg;
        else if (f == "road_grade_pct")       m_csv << state.road_grade_pct;
        else if (f == "applied_throttle")     m_csv << applied_cmd.throttle;
        else if (f == "applied_front_brake")  m_csv << applied_cmd.front_brake;
        else if (f == "applied_rear_brake")   m_csv << applied_cmd.rear_brake;
        else if (f == "applied_steering")     m_csv << applied_cmd.steering;
        // The road wheels' command after the rack (SteeringRack.h): differs
        // from applied_steering (the driver's) under the PSCM gear's faults.
        else if (f == "road_wheel_steering")  m_csv << state.applied_steering;
        // The PSCM steering gear's cells as last received; empty (force) or
        // -1 (linkage) until first received.
        else if (f == "pscm_rack_assist_force_n") {
            if (const auto v = bus.GetPscmRackAssistForceN()) m_csv << *v;
        }
        else if (f == "pscm_steering_linkage_intact") {
            const auto v = bus.GetPscmSteeringLinkageIntact();
            m_csv << (v ? (*v ? 1 : 0) : -1);
        }
        else if (f == "decel_target_mps2")    m_csv << decel_target_mps2();
        else if (f == "front_brake_pressure") m_csv << state.front_brake_pressure;
        else if (f == "rear_brake_position")  m_csv << state.rear_brake_position;
        else if (f == "throttle_cmd_q8")      m_csv << static_cast<int>(bus_throttle.q8);
        else if (f == "throttle_cmd_fresh")   m_csv << (bus_throttle.fresh ? 1 : 0);
        // Vehicle pose — useful for stopping-distance computations.
        else if (f == "pos_x")                m_csv << state.pos_x;
        else if (f == "pos_y")                m_csv << state.pos_y;
        // Per-wheel angular speed (rad/s).  VehicleState array order is
        // FL, FR, RL, RR.  For ABS validation, watching these chatter
        // during a hard brake is the key diagnostic.
        else if (f == "wheel_omega_fl")       m_csv << state.wheel_omega[0];
        else if (f == "wheel_omega_fr")       m_csv << state.wheel_omega[1];
        else if (f == "wheel_omega_rl")       m_csv << state.wheel_omega[2];
        else if (f == "wheel_omega_rr")       m_csv << state.wheel_omega[3];
        // Per-wheel longitudinal slip ratio: 0 = free rolling, +1 = locked,
        // -1 = spinning.  Same FL/FR/RL/RR order as wheel_omega.
        else if (f == "slip_ratio_fl")        m_csv << state.slip_ratio[0];
        else if (f == "slip_ratio_fr")        m_csv << state.slip_ratio[1];
        else if (f == "slip_ratio_rl")        m_csv << state.slip_ratio[2];
        else if (f == "slip_ratio_rr")        m_csv << state.slip_ratio[3];
        // Terrain friction coefficient under each contact patch, same order;
        // -1 when unavailable.  THE surface each wheel is actually on — on a
        // split-mu level this is what tells a reader (or an acceptance rule)
        // that the brake event landed with the fronts on different surfaces,
        // which pos_y alone only implies.  @design 2026-09-08 claude.
        else if (f == "wheel_mu_fl")          m_csv << state.wheel_mu[0];
        else if (f == "wheel_mu_fr")          m_csv << state.wheel_mu[1];
        else if (f == "wheel_mu_rl")          m_csv << state.wheel_mu[2];
        else if (f == "wheel_mu_rr")          m_csv << state.wheel_mu[3];
        // BTCM-side bus state — captures what the controller is commanding,
        // independent of what the physics is doing.  Useful for annotating
        // ABS events on a wheel-speed graph.
        //   abs_phase_fl/fr:  0=APPLY (full pressure), 1=HOLD (frozen),
        //                     2=DUMP (release).  Only meaningful when the
        //                     bus value is fresh; -1 when BTCM is silent.
        //   abs_fresh_fl/fr:  1 when the BTCM is alive per the freshness
        //                     window (3000 ms, matching the control path).
        //   emb_cmd_lr/rr:    rear motor command in [-1, +1].  +1=full apply.
        //   emb_fresh_lr/rr:  1 when the BTCM is alive per the freshness
        //                     window (3000 ms, matching the control path).
        else if (f == "abs_phase_fl")
            m_csv << (bus_abs.fl_fresh ? phase_to_int(bus_abs.fl) : -1);
        else if (f == "abs_phase_fr")
            m_csv << (bus_abs.fr_fresh ? phase_to_int(bus_abs.fr) : -1);
        else if (f == "abs_fresh_fl")         m_csv << (bus_abs.fl_fresh ? 1 : 0);
        else if (f == "abs_fresh_fr")         m_csv << (bus_abs.fr_fresh ? 1 : 0);
        else if (f == "emb_cmd_lr")           m_csv << bus_rear.lr;
        else if (f == "emb_cmd_rr")           m_csv << bus_rear.rr;
        else if (f == "emb_fresh_lr")         m_csv << (bus_rear.lr_fresh ? 1 : 0);
        else if (f == "emb_fresh_rr")         m_csv << (bus_rear.rr_fresh ? 1 : 0);
        // IPC telltale states mirrored from the chassis bus (IDs 4134
        // brake / 4136 antilock / 4138 air-bag / 4140 service-now /
        // 4141 check-messages / 4144 reduced-perf) —
        // lets acceptance scenarios assert the driver-facing indication
        // timeline (e.g. brake telltale lighting after a BTCM death, the
        // reduced-perf latch after a pedal-feed loss). Latched IPC state:
        // false until first received.
        else if (f == "ipc_brake_telltale")
            m_csv << (bus.GetIpcBrakeTelltale() ? 1 : 0);
        else if (f == "ipc_antilock_telltale")
            m_csv << (bus.GetIpcAntilockTelltale() ? 1 : 0);
        else if (f == "ipc_service_now_telltale")
            m_csv << (bus.GetIpcServiceNowTelltale() ? 1 : 0);
        else if (f == "ipc_reduced_perf_telltale")
            m_csv << (bus.GetIpcReducedPerfTelltale() ? 1 : 0);
        // AIR BAG (4138) is the IPC's SIR/SDM occupant-restraint telltale —
        // lit on airbag-system faults (IPC DTC 40) — the driver-facing
        // indication the SIR acceptance scenarios assert on.
        else if (f == "ipc_air_bag_telltale")
            m_csv << (bus.GetIpcAirBagTelltale() ? 1 : 0);
        // The SDM's fire commands on the two inflator loops
        // (SDM_DRIVER/PASSENGER_SQUIB_FIRE). 0 until first received.
        else if (f == "sdm_driver_squib_fire")
            m_csv << (bus.GetSdmDriverSquibFire() ? 1 : 0);
        else if (f == "sdm_passenger_squib_fire")
            m_csv << (bus.GetSdmPassengerSquibFire() ? 1 : 0);
        // CHECK MESSAGES (4141) is the IPC's aggregate comm-loss telltale —
        // the one that lights when a peer's UART stream dies (e.g. IPC
        // DTC 15 on BTCM eavesdrop loss), so it's the loss-of-module
        // indicator the safety scenarios assert on.
        else if (f == "ipc_check_messages_telltale")
            m_csv << (bus.GetIpcCheckMessagesTelltale() ? 1 : 0);
        // Auto Disconnect HV status mirrored from the main harness (5224
        // main contactor / 5225 precharge relay / 5230 state enum) — lets
        // acceptance scenarios assert the HV power-up sequence (precharge
        // then main) and its failure modes (precharge-timeout latch with
        // the main contactor never closing). 0 until first received.
        else if (f == "ad_main_contactor_closed")
            m_csv << (bus.GetAdMainContactorClosed() ? 1 : 0);
        else if (f == "ad_precharge_relay_closed")
            m_csv << (bus.GetAdPrechargeRelayClosed() ? 1 : 0);
        else if (f == "ad_state_enum")
            m_csv << bus.GetAdStateEnum();
        // HV isolation-loss chain (BL-2026-07-18-hv-isolation-loss-vat), leg by
        // leg. The AD's detector measurand: where chassis sits between the HV
        // leads, permille of pack voltage (500 balanced; batt-685 trips below
        // 300 or above 700). Blank until the AD has published it.
        else if (f == "ad_isolation_chassis_ref_permille") {
            if (bus.HasReceivedAdIsolationChassisRefPermille())
                m_csv << bus.GetAdIsolationChassisRefPermille();
        }
        // The AD's own detection: AD DTC 003 (isolation loss) active, bit 2 of
        // CHASSIS_AD_ACTIVE_DTC_BITMAP.
        else if (f == "ad_isolation_fault_detected")
            m_csv << (((bus.GetAdActiveDtcBitmap() >> 2) & 1u) ? 1 : 0);
        // The BPM's stored code: DTC 279 AD ISOLATION FAULT (batt-714), bit 7
        // of CHASSIS_BPM_AD_DTC_BITMAP.
        else if (f == "bpm_dtc_279_active")
            m_csv << (((bus.GetBpmAdDtcBitmap() >> 7) & 1u) ? 1 : 0);
        // HV rail sag witnesses (electricsim hv_sag_weak_pack). Blank until
        // the producing module has published, so "never arrived" stays
        // distinguishable from a real zero.
        //   hv_bus_voltage_v      — the DC-link rail at the PIM (HV_BUS_VOLTAGE_MV)
        //   hv_bus_pack_current_a — current out of the pack through the
        //                           contactors, discharge positive
        //   bpm_pack_voltage_v    — pack terminal voltage (BPM_PACK_VOLTAGE)
        //   bpm_pack_current_a    — pack shunt current (BPM_PACK_CURRENT)
        //   pim_dtc_NNN_active    — PIM DTC NNN active (001..128), e.g. 053
        //                           LOW BATTERY OUTPUT CAPABILITY
        else if (f == "hv_bus_voltage_v") {
            if (bus.HasReceivedHvBusVoltageMv())
                m_csv << static_cast<double>(bus.GetHvBusVoltageMv()) / 1000.0;
        }
        else if (f == "hv_bus_pack_current_a") {
            if (bus.HasReceivedHvBusPackCurrentMa())
                m_csv << static_cast<double>(bus.GetHvBusPackCurrentMa()) / 1000.0;
        }
        else if (f == "bpm_pack_voltage_v") {
            if (bus.HasReceivedBpmPackVoltageV())
                m_csv << bus.GetBpmPackVoltageV();
        }
        else if (f == "bpm_pack_current_a") {
            if (bus.HasReceivedBpmPackCurrentA())
                m_csv << bus.GetBpmPackCurrentA();
        }
        else if (unsigned code = PimDtcActiveFieldCode(f); code != 0u) {
            if (bus.HasReceivedPimActiveDtcBitmap())
                m_csv << (bus.IsPimDtcActive(code) ? 1 : 0);
        }
        // The driver's warning: the SERVICE SOON lamp (batt-714 "the WAIT and
        // SERVICE SOON telltales are illuminated"; circuit 1885, elec-296).
        else if (f == "ipc_service_soon_telltale")
            m_csv << (bus.GetIpcServiceSoonTelltale() ? 1 : 0);
        // The other lamp batt-714 names for DTC 279: WAIT (circuit 2029),
        // lit by the IPC whenever the AD is open (elec-488, prop-106).
        else if (f == "ipc_wait_telltale")
            m_csv << (bus.GetIpcWaitTelltale() ? 1 : 0);
        // The IPC's command on that lamp's output stage (main.D4 -> 2029),
        // independent of whether the lamp's bank has B+.
        else if (f == "ipc_wait_drive")
            m_csv << (bus.GetIpcWaitDrive() ? 1 : 0);
        // TEMP (CHASSIS_IPC_TEMP_TELLTALE), the lamp an APM over-temperature
        // (HTCM DTC 46) lights. Blank until received.
        else if (f == "ipc_temp_telltale") {
            if (bus.HasReceivedIpcTempTelltale())
                m_csv << (bus.GetIpcTempTelltale() ? 1 : 0);
        }
        // The APM's 12 V status code (0-7) the HTCM reads; bit n = STATUS n ON.
        // Blank until all three lines are written.
        else if (f == "apm_12v_status_code") {
            if (bus.HasReceivedApm12vStatusCode())
                m_csv << static_cast<int>(bus.GetApm12vStatusCode());
        }
        // Latched precharge participation (derived from 5225) — sticky-true
        // once the precharge relay has ever been observed closed. Alias-proofs
        // a brief relay-closed transient the periodic sampler could step over,
        // so the HV power-up assertion is witnessed regardless of the CSV
        // sample-grid alignment. 0 until the relay is first seen closed.
        else if (f == "ad_precharge_participated")
            m_csv << (bus.GetAdPrechargeParticipated() ? 1 : 0);
        // HVAC blower level mirrored from the chassis bus (4082) — the
        // commanded fan speed enum (0=OFF, 1=LOW, 2=MED, 3=HIGH). Cast to int
        // so it prints as a number, not the char of a small uint8_t.
        //
        // BEFORE THE FIRST 4082 ARRIVES this reports OFF (0), not the raw
        // cache. ExternalSimConnector seeds hvac_blower_level to 0xFF as its
        // "nothing received yet" marker, and 255 is OUTSIDE this field's own
        // declared 0..3 enum — so emitting the raw cache published a value the
        // column's own contract says cannot occur. Measured on the 2026-07-31
        // electricsim nightly: 255 from t=0.017 s to t=1.241 s, while the
        // RSA->RHJB-PMM->HTCM key-on chain settled, which turned that run's
        // actuator-range rule (max(hvac_blower_level) <= 3) red on a number no
        // module ever commanded. The HTCM cannot be the source — it clamps its
        // own setpoint to 3 (ev1/htcm tests: "level 255 clamped to 3").
        //
        // Reporting OFF matches the documented convention of every neighbouring
        // mirrored field above ("false until first received", "0 until first
        // received") and is physically honest for a COMMAND: no command
        // received yet is not commanding the fan. Deliberately NOT emitted as
        // an empty cell — an empty cell is already this writer's "unknown field
        // name" output (see the final else), and electricsim's VAT keys its
        // never-produced-column diagnostic on all-blank columns, so a blank
        // here would make "the signal never arrived" indistinguishable from
        // "this scenario named a field that does not exist".
        else if (f == "hvac_blower_level")
            m_csv << (bus.HasReceivedHvacBlowerLevel()
                          ? static_cast<int>(bus.GetHvacBlowerLevel())
                          : 0);
        // ── Door locks: the relay legs, the winding, and the mechanics ───────
        //
        // Three layers, deliberately distinct columns.  None of them echoes the
        // scenario's own press — that goes out on the switch contacts
        // (4170-4173), and everything below is what came back.
        //
        //   door_lock_motor_*  — the RELAY LEG exactly as the junction block
        //              published it (4182 LH lock / 4183 LH unlock / 4184 RH
        //              lock / 4185 RH unlock).  1 = that leg is energised.
        //              `door_lock_motor_*_drive` is an accepted synonym.
        //   door_lock_winding_* — the derived ELECTRICAL state of the motor:
        //              live only when its leg is driven AND the opposite leg is
        //              not, because two relay commons sit across one reversible
        //              motor and closing both parks the brushes on one rail.
        //   *_stroke / *_stalled / door_lock_state_* — the MECHANICS: pawl
        //              travel 0..1, whether a live winding is against its stop,
        //              and the latched per-door result.
        //
        // THE LEG IS WHAT THE ACCEPTANCE RULES SCORE, deliberately.  Their
        // interlock rule is "a LOCK press must never energise the UNLOCK leg",
        // and its whole purpose is catching both relays closed at once.  Serve
        // that rule the winding instead and it reads 0 through a lock pulse no
        // matter what the junction block did with the unlock relay — the one
        // failure it exists to catch becomes the one failure it cannot see.
        // The winding is the honest input to the PLANT (a motor with both
        // relays closed does not turn); it is the wrong answer to give a rule
        // that is auditing the relays.
        else if (f == "door_lock_motor_lh_lock" ||
                 f == "door_lock_motor_lh_lock_drive")
            m_csv << (bus.GetDoorLockMotorDrive(0) ? 1 : 0);
        else if (f == "door_lock_motor_lh_unlock" ||
                 f == "door_lock_motor_lh_unlock_drive")
            m_csv << (bus.GetDoorLockMotorDrive(1) ? 1 : 0);
        else if (f == "door_lock_motor_rh_lock" ||
                 f == "door_lock_motor_rh_lock_drive")
            m_csv << (bus.GetDoorLockMotorDrive(2) ? 1 : 0);
        else if (f == "door_lock_motor_rh_unlock" ||
                 f == "door_lock_motor_rh_unlock_drive")
            m_csv << (bus.GetDoorLockMotorDrive(3) ? 1 : 0);
        else if (f == "door_lock_winding_lh_lock")
            m_csv << (physical.door_lock_motor_lh().lock_energised() ? 1 : 0);
        else if (f == "door_lock_winding_lh_unlock")
            m_csv << (physical.door_lock_motor_lh().unlock_energised() ? 1 : 0);
        else if (f == "door_lock_winding_rh_lock")
            m_csv << (physical.door_lock_motor_rh().lock_energised() ? 1 : 0);
        else if (f == "door_lock_winding_rh_unlock")
            m_csv << (physical.door_lock_motor_rh().unlock_energised() ? 1 : 0);
        // Pawl travel, 0..1.  The one column that distinguishes "the motor was
        // energised" from "the lock actually moved".
        else if (f == "door_lock_stroke_lh")
            m_csv << physical.door_lock_motor_lh().position();
        else if (f == "door_lock_stroke_rh")
            m_csv << physical.door_lock_motor_rh().position();
        // Winding live but the pawl is already against its stop — the real
        // motor stalls there for the rest of the pulse, so a drive that is
        // stalled for seconds is the held-drive failure this case hunts.
        else if (f == "door_lock_motor_lh_stalled")
            m_csv << (physical.door_lock_motor_lh().stalled() ? 1 : 0);
        else if (f == "door_lock_motor_rh_stalled")
            m_csv << (physical.door_lock_motor_rh().stalled() ? 1 : 0);
        // Latched per-door state after the stroke reached an end of travel —
        // the same value ev1sim feeds back to the bus on 4165/4166.
        else if (f == "door_lock_state_driver")
            m_csv << (physical.door_locks().driver() ==
                          DoorLocks::State::LOCKED ? 1 : 0);
        else if (f == "door_lock_state_passenger")
            m_csv << (physical.door_locks().passenger() ==
                          DoorLocks::State::LOCKED ? 1 : 0);
        // The driver stimulus itself (4170-4173), so a run that produced no
        // motor drive can be read as "the press never went out" vs "the
        // junction block ignored it".
        else if (f == "door_lock_switch_lh_lock")
            m_csv << (bus.GetDoorLockSwitchContact(0) ? 1 : 0);
        else if (f == "door_lock_switch_lh_unlock")
            m_csv << (bus.GetDoorLockSwitchContact(1) ? 1 : 0);
        else if (f == "door_lock_switch_rh_lock")
            m_csv << (bus.GetDoorLockSwitchContact(2) ? 1 : 0);
        else if (f == "door_lock_switch_rh_unlock")
            m_csv << (bus.GetDoorLockSwitchContact(3) ? 1 : 0);
        // Two-tone horn commands (1 = commanded sounding, 0 otherwise).
        else if (f == "horn_low_cmd")
            m_csv << (bus.GetHornLowCmd() ? 1 : 0);
        else if (f == "horn_high_cmd")
            m_csv << (bus.GetHornHighCmd() ? 1 : 0);
        // RSA power mode as ev1sim resolves it from RHJB_PMM_RUN1_CMD_IN: 0 = OFF,
        // 2 = RUN.  ev1sim cannot see the ACC detent (the RSA's ACC output has
        // no wire cell), so this column is a two-state "is the RSA commanding
        // run mode" readout, NOT the full OFF/ACC/RUN/START enum.
        else if (f == "rsa_run_mode")
            m_csv << static_cast<int>(bus.GetRsaRunMode());
        // RSA shift-blocked cue (4088): 1 while a P→non-P selector request is
        // refused because the brake switch is open — the BTSI (brake/
        // transmission shift interlock) saying no.
        else if (f == "rsa_shift_blocked")
            m_csv << (bus.GetRsaShiftBlocked() ? 1 : 0);
        // Where the PRND lever stands: 0 = P, 1 = R, 2 = N, 3 = D.  The
        // shift interlock's solenoid holds the lever itself in P, so a refused
        // shift shows here and nowhere on the RSA's side, which only ever sees
        // the lever's own switches (rsa_shift_blocked above).
        else if (f == "prnd_position")
            m_csv << static_cast<int>(physical.prnd_selector().position());
        // PARKING BRAKE telltale (4135, IPC ← BTCM park_brake_ind).
        // @source:manual brakes-314: "The PARKING BRAKE light will illuminate
        // when the park brake is applied."  This is the driver-facing witness
        // that the rear electric park brake latched.
        else if (f == "ipc_park_brake_telltale")
            m_csv << (bus.GetIpcParkBrakeTelltale() ? 1 : 0);
        // RSA door-lock commands (4084/4085): 0 = unlocked, 1 = locked,
        // 0xFF = never received.  Cast so a uint8 prints as a number.
        else if (f == "door_lock_cmd_driver")
            m_csv << static_cast<int>(bus.GetDoorLockCmd(0));
        else if (f == "door_lock_cmd_passenger")
            m_csv << static_cast<int>(bus.GetDoorLockCmd(1));
        // BTCM published front caliper pressures (4153/4154), kPa: what the
        // front corners brake on (FrontCaliperBrake.h). Blank while stale.
        else if (f == "btcm_cyl_pressure_fl_kpa" || f == "btcm_cyl_pressure_fr_kpa") {
            const auto c = bus.GetFrontWheelCylinderPressuresKpa(std::chrono::milliseconds(3000));
            const bool fl = (f == "btcm_cyl_pressure_fl_kpa");
            if (fl ? c.fl_fresh : c.fr_fresh) m_csv << (fl ? c.fl_kpa : c.fr_kpa);
        }
        // BTCM retard-request PWM duty (4191), Q8 percent 0..25600 — regen
        // torque the BTCM is asking the propulsion side to produce.
        else if (f == "btcm_retard_request_duty_q8")
            m_csv << static_cast<int>(bus.GetBtcmRetardRequestDutyQ8());
        // The BTCM's $91 Data Response decoded off its serial line,
        // "btcm91_<field>" (BusSnoop.h BtcmResponseField); blank until a $91
        // is decoded and again once it goes stale.
        else if (f.rfind("btcm91_", 0) == 0) {
            const std::string name = f.substr(7);
            if (!BtcmResponseField(DashBrakeStatus{}, name)) {
                WarnUnknownField(f);
                m_csv << "";
            } else if (const auto b = bus.GetDashSnapshot().brake) {
                m_csv << *BtcmResponseField(*b, name);
            }
        }
        // PIM coast-down drag (CHASSIS_PIM_COAST_DRAG_NM), Nm at the motor
        // shaft; -1 until the PIM has written it.
        else if (f == "pim_coast_drag_nm")
            m_csv << bus.GetPimCoastDragNm().value_or(-1.0f);
        // TJB rear-lamp branches, downstream of the trunk junction block's
        // RUN1 gate (4198/4199 tail, 4203/4204 stop).
        else if (f == "tjb_lr_tail_lamp")  m_csv << (bus.GetTjbLampBranch(0) ? 1 : 0);
        else if (f == "tjb_rr_tail_lamp")  m_csv << (bus.GetTjbLampBranch(1) ? 1 : 0);
        else if (f == "tjb_lr_stop_lamp")  m_csv << (bus.GetTjbLampBranch(2) ? 1 : 0);
        else if (f == "tjb_rr_stop_lamp")  m_csv << (bus.GetTjbLampBranch(3) ? 1 : 0);
        // Interior lamps: 1 = lit (each lamp's circuit through the RHJB's
        // interior-lamp module is live), and the module's dimming level 0..255.
        else if (f == "four_bar_lamp")   m_csv << (bus.GetInteriorLamp(0) ? 1 : 0);
        else if (f == "mirror_map_lamp") m_csv << (bus.GetInteriorLamp(1) ? 1 : 0);
        else if (f == "dilm_level")      m_csv << static_cast<int>(bus.GetDilmLevel());
        // Climate loads, 1 = current flowing through the load (ClimateLoads.h
        // names the columns), 0 also before the solver writes it.
        else if (auto load = ClimateLoadForColumn(f))
            m_csv << (bus.GetClimateLoad(*load).value_or(false) ? 1 : 0);
        // Climate readout (ClimateReadout.h), "climate_<reading>", in the
        // reading's unit; blank until electricsim writes the cell.
        else if (auto reading = ClimateReadingForColumn(f)) {
            if (const auto& v = bus.GetClimateReadings()[static_cast<int>(*reading)]) m_csv << *v;
        }
        // Drive and power readout (DriveReadout.h), "drive_<reading>", same rules.
        else if (auto reading = DriveReadingForColumn(f)) {
            if (const auto& v = bus.GetDriveReadings()[static_cast<int>(*reading)]) m_csv << *v;
        }
        // The off-board charger's report (ChargerStatus.h), blank until the
        // charger has written the cell (-1 would read as a real temperature or
        // current). Current is signed, charging negative.
        else if (f.rfind("charger_", 0) == 0) {
            const ChargerStatus& c = bus.GetChargerStatus();
            auto put = [this](const auto& v) {
                if (v) m_csv << *v;
            };
            if (f == "charger_state")                put(c.state);
            else if (f == "charger_delivering")
                put(c.delivering ? std::optional<int>(*c.delivering ? 1 : 0) : std::nullopt);
            else if (f == "charger_current_a")       put(c.current_a);
            else if (f == "charger_voltage_v")       put(c.voltage_v);
            else if (f == "charger_temp_c")          put(c.charger_temp_c);
            else if (f == "charger_coupler_temp_c")  put(c.coupler_temp_c);
            else if (f == "charger_ac_input_v")      put(c.ac_input_v);
            else if (f == "charger_fault_bits")      put(c.fault_bits);
            else { WarnUnknownField(f); m_csv << ""; }
        }
        // Sounder / piezo drive (LHJB flasher module).
        else if (f == "sounder_piezo_drive")
            m_csv << (bus.GetSounderPiezoDrive() ? 1 : 0);
        // The charge paddle as the operator left it (published on 4060):
        // 1 = mated in the receptacle. Set by the set_charge_coupler action.
        else if (f == "charge_coupler_present")
            m_csv << (physical.charge_coupler().present() ? 1 : 0);
        // Bulb feed lines by EV1-manual short name — "<abbrev>_bulb_feed_line"
        // (e.g. lhbh_bulb_feed_line, lrsl_bulb_feed_line): 1 = the junction
        // block is commanding the bulb lit. Covers all NUM_LIGHTS elements so
        // lighting/HMI scenarios can assert indication timelines (turn
        // signal flash cadence, stop lamps on brake) without bespoke
        // per-bulb plumbing. 0 until a bulb command is first received.
        else if (f.size() > 15 &&
                 f.compare(f.size() - 15, 15, "_bulb_feed_line") == 0) {
            bool matched = false;
            const std::string abbrev = f.substr(0, f.size() - 15);
            for (int i = 0; i < NUM_LIGHTS; ++i) {
                std::string name = LightIDName(static_cast<LightID>(i));
                for (auto& ch : name) ch = static_cast<char>(std::tolower(
                    static_cast<unsigned char>(ch)));
                if (name == abbrev) {
                    m_csv << (bus.GetBulbCmd(static_cast<LightID>(i)) ? 1 : 0);
                    matched = true;
                    break;
                }
            }
            if (!matched) { WarnUnknownField(f); m_csv << ""; }
        }
        else { WarnUnknownField(f); m_csv << ""; }   // unknown field
    };

    bool first = true;
    for (const auto& f : m_stats.fields) {
        if (!first) m_csv << ",";
        write_field(f);
        first = false;
    }
    m_csv << "\n";
}

void Scenario::Close() {
    if (m_csv_opened) {
        m_csv.flush();
        m_csv.close();
        m_csv_opened = false;
        std::cout << "[Scenario] stats CSV closed\n";
    }
}

}  // namespace ev1sim
