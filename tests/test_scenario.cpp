// Tests for the data-driven scenario harness.
//
// Covers:
//   - JSON parsing (events, stats, driver_mode, max_time)
//   - Event firing at scheduled times
//   - DriverCommand override semantics (set_throttle / set_brake / set_steering hold)
//   - Hooks dispatch (counts each invocation type)
//   - Stats CSV writes the requested fields with the expected period
//   - IsDone() vs max_time_s

#include <memory>
#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include <algorithm>
#include <cmath>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

#include "Scenario.h"
#include "ExternalSimConnector.h"
#include "PhysicalWorld.h"
#include "VehicleState.h"

namespace {

struct CountingHooks : public ev1sim::ScenarioHooks {
    int key_on_cycle = 0, headlight_cycle = 0;
    int prnd_up = 0, prnd_down = 0;
    int turn_left = 0, turn_right = 0, hazard = 0;
    int ipc_trip_reset = 0;
    int park_brake_press = 0;
    int cruise_set = 0, cruise_resume = 0, cruise_cancel = 0;
    int cruise_speed_up = 0, cruise_speed_down = 0;
    int door_lock_all = 0, door_unlock_all = 0;
    int door_lock_sw_lock = 0, door_lock_sw_unlock = 0;
    int door_lock_sw_lh = 0, door_lock_sw_rh = 0;
    int exterior_keypad_code = 0, door_handle_driver = 0;
    int flash_to_pass_on = 0, flash_to_pass_off = 0;
    int fail_throttle = 0, restore_throttle = 0;
    int hv_iso_calls = 0, hv_iso_lead = -1;
    int bpm_fault_calls = 0, bpm_fault_mask = -1;
    std::uint32_t sdm_exceeds = 0;
    int sdm_exceed_calls = 0, sdm_arming_closed = 0, sdm_arming_open = 0;
    int coast_down_on = 0, coast_down_off = 0;
    int coupler_mated = 0, coupler_pulled = 0;
    double hv_iso_kohm = -1.0;

    void KeyOnCycle()        override { ++key_on_cycle; }
    void HeadlightCycle()    override { ++headlight_cycle; }
    void PrndUp()            override { ++prnd_up; }
    void PrndDown()          override { ++prnd_down; }
    void TurnSignalLeft()    override { ++turn_left; }
    void TurnSignalRight()   override { ++turn_right; }
    void HazardToggle()      override { ++hazard; }
    void IpcTripResetPress() override { ++ipc_trip_reset; }
    void ParkBrakePress()    override { ++park_brake_press; }
    void CruiseSet()         override { ++cruise_set; }
    void CruiseResume()      override { ++cruise_resume; }
    void CruiseCancel()      override { ++cruise_cancel; }
    void CruiseSpeedUp()     override { ++cruise_speed_up; }
    void CruiseSpeedDown()   override { ++cruise_speed_down; }
    void DoorLockAll()       override { ++door_lock_all; }
    void DoorUnlockAll()     override { ++door_unlock_all; }
    void DoorLockSwitchPress(bool lock, bool driver_door) override {
        if (lock) ++door_lock_sw_lock; else ++door_lock_sw_unlock;
        if (driver_door) ++door_lock_sw_lh; else ++door_lock_sw_rh;
    }
    void ExteriorKeypadCode() override { ++exterior_keypad_code; }
    void DoorHandleDriver()  override { ++door_handle_driver; }
    void FlashToPass(bool held) override {
        if (held) ++flash_to_pass_on; else ++flash_to_pass_off;
    }
    void FailThrottleInput(bool fail) override {
        if (fail) ++fail_throttle; else ++restore_throttle;
    }
    void HvIsolationFault(int lead, double leak_kohm) override {
        ++hv_iso_calls;
        hv_iso_lead = lead;
        hv_iso_kohm = leak_kohm;
    }
    void BpmMemoryFault(std::uint8_t mask) override {
        ++bpm_fault_calls;
        bpm_fault_mask = mask;
    }
    void SdmVelocityExceed(std::uint32_t count) override {
        ++sdm_exceed_calls;
        sdm_exceeds += count;
    }
    void SdmArmingSensor(bool closed) override {
        if (closed) ++sdm_arming_closed; else ++sdm_arming_open;
    }
    void CoastDownSwitch(bool on) override {
        if (on) ++coast_down_on; else ++coast_down_off;
    }
    void SetChargeCoupler(bool mated) override {
        if (mated) ++coupler_mated; else ++coupler_pulled;
    }
};

}  // namespace

TEST_CASE("Scenario: events fire at scheduled times in order",
          "[Scenario]") {
    using ev1sim::ScenarioEvent;
    using ev1sim::Scenario;

    Scenario s;
    s.set_events({
        {0.10, "key_on_cycle",   0.0},
        {0.20, "key_on_cycle",   0.0},
        {0.50, "set_throttle",   0.5},
        {1.00, "cruise_set",     0.0},
        {1.20, "cruise_speed_up",0.0},
    });

    CountingHooks hooks;
    DriverCommand cmd{};

    // No events have fired before t=0.05.
    s.Tick(0.05, VehicleState{}, hooks, cmd);
    CHECK(hooks.key_on_cycle == 0);
    CHECK(cmd.throttle == 0.0);

    // Tick at t=0.30 — the two key_on_cycle events both fire (cumulative).
    s.Tick(0.30, VehicleState{}, hooks, cmd);
    CHECK(hooks.key_on_cycle == 2);

    // Tick at t=0.55 — set_throttle fires; cmd is overridden.
    s.Tick(0.55, VehicleState{}, hooks, cmd);
    CHECK(cmd.throttle == 0.5);

    // Tick at t=1.30 — both cruise events fire.
    s.Tick(1.30, VehicleState{}, hooks, cmd);
    CHECK(hooks.cruise_set == 1);
    CHECK(hooks.cruise_speed_up == 1);
}

TEST_CASE("Scenario: set_throttle holds the override on subsequent ticks",
          "[Scenario]") {
    using ev1sim::Scenario;
    Scenario s;
    s.set_events({
        {0.10, "set_throttle", 0.7},
    });

    CountingHooks hooks;
    DriverCommand cmd{};
    cmd.throttle = 0.0;

    s.Tick(0.20, VehicleState{}, hooks, cmd);
    CHECK(cmd.throttle == 0.7);

    // Even with an external mutation, the next Tick re-applies the held value.
    cmd.throttle = 0.0;
    s.Tick(0.30, VehicleState{}, hooks, cmd);
    CHECK(cmd.throttle == 0.7);

    // A later set_throttle replaces the held value.
    Scenario s2;
    s2.set_events({
        {0.10, "set_throttle", 0.7},
        {0.30, "set_throttle", 0.0},
    });
    DriverCommand cmd2{};
    s2.Tick(0.20, VehicleState{}, hooks, cmd2);
    CHECK(cmd2.throttle == 0.7);
    s2.Tick(0.40, VehicleState{}, hooks, cmd2);
    CHECK(cmd2.throttle == 0.0);
}

TEST_CASE("Scenario: set_brake overrides front + rear together",
          "[Scenario]") {
    using ev1sim::Scenario;
    Scenario s;
    s.set_events({
        {0.10, "set_brake", 0.3},
    });
    CountingHooks hooks;
    DriverCommand cmd{};
    s.Tick(0.20, VehicleState{}, hooks, cmd);
    CHECK(cmd.front_brake == 0.3);
    CHECK(cmd.rear_brake  == 0.3);
}

TEST_CASE("Scenario: drive-cycle body actions reach their hooks",
          "[Scenario]") {
    using ev1sim::Scenario;
    Scenario s;
    s.set_events({
        {0.10, "exterior_keypad_code", 0.0},
        {0.20, "door_handle_driver",   0.0},
        {0.30, "flash_to_pass",        1.0},
        {0.40, "flash_to_pass",        0.0},
        {0.50, "set_horn",             1.0},
    });
    CountingHooks hooks;
    DriverCommand cmd{};

    s.Tick(0.25, VehicleState{}, hooks, cmd);
    CHECK(hooks.exterior_keypad_code == 1);
    CHECK(hooks.door_handle_driver == 1);
    // flash_to_pass value is a level, not a count: on then off.
    s.Tick(0.45, VehicleState{}, hooks, cmd);
    CHECK(hooks.flash_to_pass_on == 1);
    CHECK(hooks.flash_to_pass_off == 1);
    // The horn is held on the DriverCommand, like the pedals — one physical
    // contact, so both tones go true together.
    CHECK(cmd.horn_low == false);
    s.Tick(0.55, VehicleState{}, hooks, cmd);
    CHECK(cmd.horn_low == true);
    CHECK(cmd.horn_high == true);
    // …and stays held on later ticks with no further event.
    DriverCommand cmd2{};
    s.Tick(0.90, VehicleState{}, hooks, cmd2);
    CHECK(cmd2.horn_low == true);
}

TEST_CASE("Scenario: park_brake_press presses the button once per event",
          "[Scenario]") {
    using ev1sim::Scenario;
    Scenario s;
    s.set_events({
        {0.10, "park_brake_press", 0.0},
        {0.50, "park_brake_press", 0.0},
    });
    CountingHooks hooks;
    DriverCommand cmd{};
    s.Tick(0.05, VehicleState{}, hooks, cmd);
    CHECK(hooks.park_brake_press == 0);
    s.Tick(0.20, VehicleState{}, hooks, cmd);
    CHECK(hooks.park_brake_press == 1);
    // No held level: later ticks press nothing more until the next event.
    s.Tick(0.30, VehicleState{}, hooks, cmd);
    CHECK(hooks.park_brake_press == 1);
    s.Tick(0.60, VehicleState{}, hooks, cmd);
    CHECK(hooks.park_brake_press == 2);
}

TEST_CASE("Scenario: unknown action logs warning, doesn't crash",
          "[Scenario]") {
    using ev1sim::Scenario;
    Scenario s;
    s.set_events({
        {0.10, "make_coffee", 0.0},
        {0.20, "key_on_cycle", 0.0},
    });
    CountingHooks hooks;
    DriverCommand cmd{};
    s.Tick(0.30, VehicleState{}, hooks, cmd);
    // Unknown action skipped; subsequent valid action still fires.
    CHECK(hooks.key_on_cycle == 1);
}

TEST_CASE("Scenario: wait_for_speed blocks subsequent events until threshold reached",
          "[Scenario]") {
    using ev1sim::Scenario;
    Scenario s;
    s.set_events({
        {0.10, "set_throttle",   0.5,  0.0},
        {1.00, "wait_for_speed", 10.0, 0.0},
        {1.00, "cruise_set",     0.0,  0.0},
    });

    CountingHooks hooks;
    DriverCommand cmd{};
    VehicleState slow{};
    slow.speed_mps = 5.0;

    // At t=1.5 the wait_for_speed barrier is reached but speed is below
    // threshold — cruise_set must NOT fire yet.
    s.Tick(1.5, slow, hooks, cmd);
    CHECK(cmd.throttle == 0.5);    // set_throttle did fire
    CHECK(hooks.cruise_set == 0);  // cruise_set blocked

    // Speed crosses the threshold — cruise_set fires on the next Tick
    // even though sim_time hasn't moved.
    VehicleState fast = slow;
    fast.speed_mps = 12.0;
    s.Tick(1.5, fast, hooks, cmd);
    CHECK(hooks.cruise_set == 1);
}

TEST_CASE("Scenario: lane_hold steers back toward the target line, "
          "lane_release centres the wheel", "[Scenario][LaneHold]") {
    using ev1sim::Scenario;
    Scenario s;
    s.set_events({
        {1.00, "lane_hold",    0.0, 0.0},
        {5.00, "lane_release", 0.0, 0.0},
        {5.00, "set_brake",    1.0, 0.0},
    });
    CountingHooks hooks;
    DriverCommand cmd{};

    // Before the event: no steering authority.
    VehicleState st{};
    st.pos_y = 1.0;
    s.Tick(0.5, st, hooks, cmd);
    CHECK_FALSE(s.lane_hold_engaged());
    CHECK(cmd.steering == 0.0);

    // First engaged tick has no previous position, so the body heading
    // stands in for the course: LEFT of the line (+y) with a straight nose,
    // the driver steers RIGHT (negative — DriverCommand: positive is a left
    // turn).
    s.Tick(1.5, st, hooks, cmd);
    CHECK(s.lane_hold_engaged());
    CHECK(cmd.steering < 0.0);
    const double from_offset = cmd.steering;

    // Travelling straight along +x (course 0) at the same offset: same
    // demand — the body heading is not what the law reads once it has a
    // course, so a crabbed body (nose off the direction of travel) changes
    // nothing.
    VehicleState next = st;
    next.pos_x = 0.3;
    next.yaw_deg = -0.9;   // the split-mu coast crab, measured
    s.Tick(1.6, next, hooks, cmd);
    CHECK(cmd.steering == Catch::Approx(from_offset));

    // Now travelling on the look-ahead course toward the line — at y=0.5
    // the law wants course -atan2(0.5, 15), and that is the course the last
    // tick shows: no correction needed, and none commanded.
    VehicleState toward = next;
    toward.pos_x = next.pos_x + 15.0;
    toward.pos_y = next.pos_y - 0.5;
    s.Tick(1.7, toward, hooks, cmd);
    CHECK(std::abs(cmd.steering) < 1e-9);

    // Mirror image: right of the line, travelling straight, steers left.
    VehicleState right{};
    right.pos_x = 100.0;
    right.pos_y = -1.0;
    s.Tick(1.8, right, hooks, cmd);   // establishes the previous point
    VehicleState right2 = right;
    right2.pos_x = 100.3;
    s.Tick(1.9, right2, hooks, cmd);
    CHECK(cmd.steering > 0.0);
    CHECK(cmd.steering == Catch::Approx(-from_offset));

    // Yaw-rate damping opposes the turn already in progress.
    VehicleState turning = right2;
    turning.pos_y = 0.0;
    turning.pos_x = right2.pos_x + 0.3;
    s.Tick(2.0, turning, hooks, cmd);   // previous point
    VehicleState turning2 = turning;
    turning2.pos_x += 0.3;
    turning2.yaw_rate = 0.5;   // rad/s, nose swinging left
    s.Tick(2.1, turning2, hooks, cmd);
    CHECK(cmd.steering < 0.0);

    // The command is a settle correction, never a swerve: clamped well
    // inside the rack's authority even for a gross error.  From the last
    // point (~(100.9, 0)) to (0, 100) the course is ~135 deg while the law
    // wants -atan2(100, 15) ≈ -81 deg: a huge leftward course error, so
    // the demand is a hard right, clamped.
    VehicleState far{};
    far.pos_y = 100.0;
    s.Tick(2.2, far, hooks, cmd);
    CHECK(cmd.steering == Catch::Approx(-0.3));

    // lane_release on the brake tick: wheel centred, brake applied, and the
    // controller stays off however far the car then wanders.
    s.Tick(5.0, far, hooks, cmd);
    CHECK_FALSE(s.lane_hold_engaged());
    CHECK(cmd.steering == 0.0);
    CHECK(cmd.front_brake == 1.0);
    s.Tick(6.0, far, hooks, cmd);
    CHECK(cmd.steering == 0.0);
}

TEST_CASE("Scenario: lane_hold wins over a held set_steering while engaged",
          "[Scenario][LaneHold]") {
    using ev1sim::Scenario;
    Scenario s;
    s.set_events({
        {1.00, "set_steering", 0.4, 0.0},
        {2.00, "lane_hold",    0.0, 0.0},
    });
    CountingHooks hooks;
    DriverCommand cmd{};
    VehicleState st{};
    st.pos_y = 1.0;
    s.Tick(1.5, st, hooks, cmd);
    CHECK(cmd.steering == 0.4);
    s.Tick(2.5, st, hooks, cmd);
    CHECK(cmd.steering < 0.0);
}

TEST_CASE("Scenario: a scripted set_steering turns the wheel at the speed of hands",
          "[Scenario]") {
    ev1sim::Scenario s;
    s.set_events({{1.00, "set_steering", 0.4, 0.0},
                  {3.00, "set_steering", -0.1, 0.0}});
    CountingHooks hooks;
    VehicleState st{};
    DriverCommand cmd{};
    double last = 0.0, fastest = 0.0, reached = 0.0;
    for (int i = 0; i <= 400; ++i) {
        const double t = 0.01 * i;
        s.Tick(t, st, hooks, cmd);
        fastest = std::max(fastest, std::abs(cmd.steering - last) / 0.01);
        last = cmd.steering;
        if (reached == 0.0 && cmd.steering == 0.4) reached = t;
    }
    CHECK(fastest == Catch::Approx(ev1sim::Scenario::kHandSpeedPerS));
    CHECK(reached == Catch::Approx(1.0 + 0.4 / ev1sim::Scenario::kHandSpeedPerS).margin(0.011));
    CHECK(cmd.steering == -0.1);
}

TEST_CASE("Scenario: lane_hold value2 1 hands the wheel to the split-stop "
          "test driver: sharper, lagged like hands, clamped at the R13-H "
          "120 deg budget", "[Scenario][LaneHold]") {
    using ev1sim::Scenario;
    // Drive straight along +x, `off` metres left of the line, for `secs`
    // in 10 ms ticks; returns the last steering command.
    auto drive = [](Scenario& s, double t0, double off, double secs) {
        CountingHooks hooks;
        DriverCommand cmd{};
        VehicleState st{};
        st.pos_y = off;
        const int n = static_cast<int>(secs / 0.01);
        for (int i = 0; i <= n; ++i) {
            st.pos_x = 0.2 * i;   // 20 m/s
            s.Tick(t0 + 0.01 * i, st, hooks, cmd);
        }
        return cmd.steering;
    };
    auto fresh = [](double value2) {
        auto s = std::make_unique<Scenario>();
        s->set_events({{1.00, "lane_hold", 0.0, value2}});
        return s;
    };

    // 0.3 m left of the line, settled: both steer right, the test driver
    // harder (6 m look-ahead and three times the course gain against 15 m / 1x).
    const double settle = drive(*fresh(0.0), 1.0, 0.3, 2.0);
    const double test   = drive(*fresh(1.0), 1.0, 0.3, 2.0);
    CHECK(settle < 0.0);
    CHECK(test < settle);

    // Hands, not a servo: one 10 ms tick into a step demand the test
    // driver has moved dt / (0.2 + dt) of the way; the settle driver is
    // there at once.
    const double test_1tick   = drive(*fresh(1.0), 1.0, 0.3, 0.01);
    const double settle_1tick = drive(*fresh(0.0), 1.0, 0.3, 0.01);
    CHECK(settle_1tick == Catch::Approx(settle));
    CHECK(std::abs(test_1tick) < 0.1 * std::abs(test));

    // A gross error clamps each driver at its own limit once settled: the
    // settle driver at 0.3, the test driver at 120 deg of steering wheel.
    const double budget = 120.0 / ev1sim::kHandwheelDegPerSteeringUnit;
    CHECK(drive(*fresh(0.0), 1.0, 100.0, 2.0) == Catch::Approx(-0.3));
    CHECK(drive(*fresh(1.0), 1.0, 100.0, 3.0) == Catch::Approx(-budget).margin(1e-3));

    // The 120 deg is ROTATION from where the test driver takes the wheel:
    // handed over at the settle driver's -0.3, a demand the other way stops
    // at -0.3 + the budget.
    Scenario h;
    h.set_events({
        {1.00, "lane_hold", 0.0, 0.0},
        {3.00, "lane_hold", 0.0, 1.0},
    });
    CHECK(drive(h, 1.0, 100.0, 1.5) == Catch::Approx(-0.3));
    CHECK(drive(h, 3.0, -100.0, 3.0) == Catch::Approx(-0.3 + budget).margin(1e-3));

    // ...and a demand the same way at -0.3 - the budget.
    Scenario hs;
    hs.set_events({
        {1.00, "lane_hold", 0.0, 0.0},
        {3.00, "lane_hold", 0.0, 1.0},
    });
    CHECK(drive(hs, 1.0, 100.0, 1.5) == Catch::Approx(-0.3));
    CHECK(drive(hs, 3.0, 100.0, 3.0) == Catch::Approx(-0.3 - budget).margin(1e-3));

    // lane_release centres the wheel and drops the profile: a later plain
    // lane_hold is the unlagged settle driver again.
    Scenario s;
    s.set_events({
        {1.00, "lane_hold",    0.0, 1.0},
        {5.00, "lane_release", 0.0, 0.0},
        {6.00, "lane_hold",    0.0, 0.0},
    });
    CHECK(drive(s, 1.0, 100.0, 3.0) == Catch::Approx(-budget).margin(1e-3));
    CHECK(drive(s, 5.0, 100.0, 0.5) == 0.0);
    CHECK(drive(s, 6.0, 100.0, 0.02) == Catch::Approx(-0.3));
}

TEST_CASE("Scenario: the shipped split-mu scenario holds the lane for the "
          "whole coast and releases on the brake tick", "[Scenario][LaneHold]") {
    const std::filesystem::path source_root(EV1SIM_SOURCE_DIR);
    auto loaded = ev1sim::Scenario::LoadFromFile(
        (source_root / "config/scenarios/abs_split_mu.json").string());
    REQUIRE(loaded.has_value());

    double hold_at = -1.0, release_at = -1.0, brake_at = -1.0, throttle_off_at = -1.0;
    for (const auto& e : loaded->events()) {
        if (e.action == "lane_hold")    hold_at = e.at_time_s;
        if (e.action == "lane_release") release_at = e.at_time_s;
        if (e.action == "set_brake" && e.value > 0.0 && brake_at < 0.0)
            brake_at = e.at_time_s;
        if (e.action == "set_throttle" && e.value == 0.0) throttle_off_at = e.at_time_s;
    }
    REQUIRE(hold_at >= 0.0);
    REQUIRE(release_at >= 0.0);
    REQUIRE(brake_at >= 0.0);
    // Engaged from the first tick: the case spawns rolling (spawn.speed_mps
    // in config/abs_split_mu.json), so the whole coast is held ...
    (void)throttle_off_at;
    CHECK(hold_at == 0.0);
    // ... and released ON the brake tick, not before it (a gap would let
    // the coast-drag asymmetry walk the car off the seam again) and not
    // after it (steering into the stop would write the yaw answer).
    CHECK(release_at == brake_at);
    // The surface columns the acceptance rule reads must be logged.
    const auto& f = loaded->stats().fields;
    for (const char* col : {"wheel_mu_fl", "wheel_mu_fr", "applied_steering", "pos_y"})
        CHECK(std::find(f.begin(), f.end(), col) != f.end());
}

TEST_CASE("Scenario: assert_speed_within passes when within tolerance",
          "[Scenario]") {
    using ev1sim::Scenario;
    Scenario s;
    s.set_events({
        {0.10, "assert_speed_within", 25.0, 1.0},
    });

    CountingHooks hooks;
    DriverCommand cmd{};
    VehicleState st{};
    st.speed_mps = 25.4;  // |err|=0.4, tol=1.0 → pass

    CHECK_FALSE(s.IsScenarioFailed());
    s.Tick(0.20, st, hooks, cmd);
    CHECK(s.PassedAssertions() == 1);
    CHECK(s.FailedAssertions() == 0);
    CHECK_FALSE(s.IsScenarioFailed());
}

TEST_CASE("Scenario: assert_speed_within fails when outside tolerance",
          "[Scenario]") {
    using ev1sim::Scenario;
    Scenario s;
    s.set_events({
        {0.10, "assert_speed_within", 25.0, 0.5},
    });

    CountingHooks hooks;
    DriverCommand cmd{};
    VehicleState st{};
    st.speed_mps = 23.0;  // |err|=2.0, tol=0.5 → fail

    s.Tick(0.20, st, hooks, cmd);
    CHECK(s.FailedAssertions() == 1);
    CHECK(s.IsScenarioFailed());
}

TEST_CASE("Scenario: IsDone() respects max_time_s",
          "[Scenario]") {
    using ev1sim::Scenario;
    Scenario s;
    s.set_max_time_s(2.0);

    CHECK_FALSE(s.IsDone(0.0));
    CHECK_FALSE(s.IsDone(1.99));
    CHECK(s.IsDone(2.0));
    CHECK(s.IsDone(3.5));

    Scenario s_no_limit;
    CHECK_FALSE(s_no_limit.IsDone(0.0));
    CHECK_FALSE(s_no_limit.IsDone(1e6));
}

TEST_CASE("Scenario: LoadFromFile parses events + stats + driver_mode",
          "[Scenario]") {
    using ev1sim::Scenario;
    auto tmp = std::filesystem::temp_directory_path() /
               "ev1sim_scenario_test.json";
    {
        std::ofstream f(tmp);
        f << R"({
            "name": "test",
            "driver_mode": "electronics",
            "max_time_s": 5.0,
            "events": [
                {"at_time_s": 1.0, "action": "set_throttle", "value": 0.5},
                {"at_time_s": 0.1, "action": "key_on_cycle"}
            ],
            "stats": {
                "output_csv": "/tmp/ev1sim_scenario_test_stats.csv",
                "sample_period_s": 0.1,
                "fields": ["sim_time_s", "speed_mps", "throttle_cmd_q8"]
            }
        })";
    }

    auto loaded = Scenario::LoadFromFile(tmp.string());
    REQUIRE(loaded.has_value());
    CHECK(loaded->name() == "test");
    CHECK(loaded->driver_mode() == "electronics");
    CHECK(loaded->max_time_s() == 5.0);
    CHECK(loaded->event_count() == 2);
    CHECK(loaded->has_stats());
    CHECK(loaded->stats().sample_period_s == 0.1);
    REQUIRE(loaded->stats().fields.size() == 3);

    std::filesystem::remove(tmp);
}

TEST_CASE("Scenario: LoadFromFile reads requires_external_sim",
          "[Scenario]") {
    using ev1sim::Scenario;
    auto write_tmp = [](const std::string& body) {
        auto tmp = std::filesystem::temp_directory_path() /
                   "ev1sim_scenario_reqext_test.json";
        { std::ofstream f(tmp); f << body; }
        return tmp;
    };

    SECTION("defaults to false when the key is absent") {
        auto tmp = write_tmp(R"({"name": "no_flag", "max_time_s": 1.0})");
        auto loaded = Scenario::LoadFromFile(tmp.string());
        REQUIRE(loaded.has_value());
        CHECK_FALSE(loaded->requires_external_sim());
        std::filesystem::remove(tmp);
    }

    SECTION("parses true") {
        auto tmp = write_tmp(
            R"({"name": "needs_sim", "max_time_s": 1.0, "requires_external_sim": true})");
        auto loaded = Scenario::LoadFromFile(tmp.string());
        REQUIRE(loaded.has_value());
        CHECK(loaded->requires_external_sim());
        std::filesystem::remove(tmp);
    }
}

TEST_CASE("Scenario: LoadFromFile sorts events by at_time_s",
          "[Scenario]") {
    using ev1sim::Scenario;
    auto tmp = std::filesystem::temp_directory_path() /
               "ev1sim_scenario_sort_test.json";
    {
        std::ofstream f(tmp);
        f << R"({
            "name": "sort",
            "events": [
                {"at_time_s": 2.0, "action": "cruise_set"},
                {"at_time_s": 0.5, "action": "set_throttle", "value": 0.5},
                {"at_time_s": 1.0, "action": "key_on_cycle"}
            ]
        })";
    }
    auto loaded = Scenario::LoadFromFile(tmp.string());
    REQUIRE(loaded.has_value());

    CountingHooks hooks;
    DriverCommand cmd{};
    // At t=0.6, only the first event (set_throttle, originally listed second)
    // should have fired.
    loaded->Tick(0.6, VehicleState{}, hooks, cmd);
    CHECK(cmd.throttle == 0.5);
    CHECK(hooks.key_on_cycle == 0);
    CHECK(hooks.cruise_set == 0);

    // At t=1.5, key_on_cycle has fired.
    loaded->Tick(1.5, VehicleState{}, hooks, cmd);
    CHECK(hooks.key_on_cycle == 1);
    CHECK(hooks.cruise_set == 0);

    // At t=2.5, cruise_set has fired.
    loaded->Tick(2.5, VehicleState{}, hooks, cmd);
    CHECK(hooks.cruise_set == 1);

    std::filesystem::remove(tmp);
}

TEST_CASE("Scenario: shipped scenario JSON files parse cleanly",
          "[Scenario][Smoke]") {
    // EV1SIM_SOURCE_DIR is set by CMake at build time (already used by the
    // level-file test).  Resolve relative to that so this test runs from
    // any cwd.
    const std::filesystem::path source_root(EV1SIM_SOURCE_DIR);

    struct Expected {
        const char* path;
        const char* driver_mode;
        std::size_t min_events;
    };

    // min_events counts only real events — comment-only entries
    // (action == "") are dropped during load.
    const Expected shipped[] = {
        {"config/scenarios/accel_brake_local.json",       "local",       8},
        {"config/scenarios/cruise_demo_electronics.json", "electronics", 9},
        {"config/scenarios/coastdown.json",               "local",       7},
        {"config/scenarios/abs_hard_brake.json",          "local",       9},
        // The six VAT ABS stops start rolling in Drive (spawn.speed_mps,
        // spawn.prnd), so they carry no launch and no shift: key on, brake,
        // release (+ lane hold/steer).
        {"config/scenarios/abs_high_mu_stop.json",        "local",       4},
        {"config/scenarios/abs_low_mu_stop.json",         "local",       4},
        {"config/scenarios/abs_mu_jump.json",             "local",       4},
        {"config/scenarios/abs_split_mu.json",            "local",       6},
        {"config/scenarios/abs_brake_and_steer.json",     "local",       5},
        {"config/scenarios/abs_diagonal_mu.json",         "local",       5},
    };

    for (const auto& exp : shipped) {
        const auto full = source_root / exp.path;
        INFO("loading " << full.string());
        auto loaded = ev1sim::Scenario::LoadFromFile(full.string());
        REQUIRE(loaded.has_value());
        CHECK(loaded->driver_mode() == exp.driver_mode);
        CHECK(loaded->event_count() >= exp.min_events);
        CHECK(loaded->max_time_s() > 0.0);
        CHECK(loaded->has_stats());
    }
}

TEST_CASE("Scenario: stats CSV writes header + sampled rows at the configured period",
          "[Scenario]") {
    using ev1sim::Scenario;
    using ev1sim::ScenarioStats;

    auto tmp_csv = std::filesystem::temp_directory_path() /
                   "ev1sim_scenario_stats_test.csv";
    Scenario s;
    ScenarioStats st{tmp_csv.string(),
                     {"sim_time_s", "speed_mps", "applied_throttle"},
                     0.10};
    s.set_stats(st);
    s.OpenStats();

    ExternalSimConnector bus;

    ev1sim::PhysicalWorld phys;
    DriverCommand cmd{};
    cmd.throttle = 0.4;

    VehicleState state{};
    state.speed_mps = 10.0;

    s.MaybeSampleStats(0.0,  state, phys, bus, cmd);
    // Within the period — should NOT sample again.
    state.speed_mps = 11.0;
    s.MaybeSampleStats(0.05, state, phys, bus, cmd);
    // Crossed the period — sample.
    state.speed_mps = 12.0;
    s.MaybeSampleStats(0.15, state, phys, bus, cmd);

    s.Close();

    std::ifstream f(tmp_csv);
    REQUIRE(f.is_open());
    std::string header;
    std::getline(f, header);
    CHECK(header == "sim_time_s,speed_mps,applied_throttle");

    std::string row1, row2, row3;
    std::getline(f, row1);
    std::getline(f, row2);
    bool got_extra = static_cast<bool>(std::getline(f, row3));
    // Expect exactly 2 rows: t=0.0 and t=0.15.
    CHECK_FALSE(got_extra);
    CHECK(row1.find("10") != std::string::npos);   // first sample at speed=10
    CHECK(row2.find("12") != std::string::npos);   // third call after period
    f.close();
    std::filesystem::remove(tmp_csv);
}

TEST_CASE("Scenario: accel_vert stats field reads the vehicle state",
          "[Scenario]") {
    using ev1sim::Scenario;
    using ev1sim::ScenarioStats;

    auto tmp_csv = std::filesystem::temp_directory_path() /
                   "ev1sim_scenario_stats_accel_vert_test.csv";
    Scenario s;
    ScenarioStats st{tmp_csv.string(), {"sim_time_s", "accel_vert"}, 0.10};
    s.set_stats(st);
    s.OpenStats();

    ExternalSimConnector bus;
    ev1sim::PhysicalWorld phys;
    DriverCommand cmd{};
    VehicleState state{};
    state.accel_vert = -7.5;   // the body dropping off a bump

    s.MaybeSampleStats(0.0, state, phys, bus, cmd);
    s.Close();

    std::ifstream f(tmp_csv);
    REQUIRE(f.is_open());
    std::string header, row;
    std::getline(f, header);
    std::getline(f, row);
    CHECK(header == "sim_time_s,accel_vert");
    CHECK(row == "0,-7.5");
    f.close();
    std::filesystem::remove(tmp_csv);
}

TEST_CASE("Scenario: prnd_position stats field reads the lever, locked or free",
          "[Scenario]") {
    using ev1sim::PrndSelector;
    using ev1sim::Scenario;
    using ev1sim::ScenarioStats;

    auto tmp_csv = std::filesystem::temp_directory_path() /
                   "ev1sim_scenario_stats_prnd_test.csv";
    Scenario s;
    ScenarioStats st{tmp_csv.string(), {"prnd_position"}, 0.10};
    s.set_stats(st);
    s.OpenStats();

    ExternalSimConnector bus;
    ev1sim::PhysicalWorld phys;
    DriverCommand cmd{};
    VehicleState state{};

    phys.prnd_selector().set_park_lock(true);
    phys.prnd_selector().cycle_up();                                  // held in P
    s.MaybeSampleStats(0.0, state, phys, bus, cmd);
    phys.prnd_selector().set_park_lock(false);
    phys.prnd_selector().cycle_up();                                  // R
    s.MaybeSampleStats(0.2, state, phys, bus, cmd);
    phys.prnd_selector().set_position(PrndSelector::Position::D);
    s.MaybeSampleStats(0.4, state, phys, bus, cmd);
    s.Close();

    std::ifstream f(tmp_csv);
    REQUIRE(f.is_open());
    std::string header, p, r, d;
    std::getline(f, header);
    std::getline(f, p);
    std::getline(f, r);
    std::getline(f, d);
    CHECK(header == "prnd_position");
    CHECK(p == "0");
    CHECK(r == "1");
    CHECK(d == "3");
    f.close();
    std::filesystem::remove(tmp_csv);
}

TEST_CASE("Scenario: pitch/grade stats fields read the vehicle state",
          "[Scenario]") {
    using ev1sim::Scenario;
    using ev1sim::ScenarioStats;

    auto tmp_csv = std::filesystem::temp_directory_path() /
                   "ev1sim_scenario_stats_grade_test.csv";
    Scenario s;
    ScenarioStats st{tmp_csv.string(),
                     {"sim_time_s", "pitch_deg", "road_grade_pct"},
                     0.10};
    s.set_stats(st);
    s.OpenStats();

    ExternalSimConnector bus;

    ev1sim::PhysicalWorld phys;
    DriverCommand cmd{};
    VehicleState state{};
    state.pitch_deg      = -1.25;   // nose down (braking squat)
    state.road_grade_pct = 6.0;     // 6% uphill

    s.MaybeSampleStats(0.0, state, phys, bus, cmd);
    s.Close();

    std::ifstream f(tmp_csv);
    REQUIRE(f.is_open());
    std::string header, row;
    std::getline(f, header);
    std::getline(f, row);
    CHECK(header == "sim_time_s,pitch_deg,road_grade_pct");
    CHECK(row == "0,-1.25,6");
    f.close();
    std::filesystem::remove(tmp_csv);
}

TEST_CASE("Scenario: AD / bulb / horn stats fields read the bus mirrors",
          "[Scenario]") {
    using ev1sim::Scenario;
    using ev1sim::ScenarioStats;

    auto tmp_csv = std::filesystem::temp_directory_path() /
                   "ev1sim_scenario_stats_hv_lighting_test.csv";
    Scenario s;
    ScenarioStats st{tmp_csv.string(),
                     {"sim_time_s", "ad_main_contactor_closed",
                      "ad_precharge_relay_closed", "ad_state_enum",
                      "lrsl_bulb_feed_line", "horn_low_cmd",
                      "nope_bulb_feed_line"},
                     0.10};
    s.set_stats(st);
    s.OpenStats();

    ExternalSimConnector bus;

    ev1sim::PhysicalWorld phys;
    DriverCommand cmd{};
    VehicleState state{};

    // Row 1: nothing received — AD fields 0, bulb 0, horn 0, unknown blank.
    s.MaybeSampleStats(0.0, state, phys, bus, cmd);

    // Row 2: precharge in progress + stop lamp lit + low horn sounding.
    bus.DebugInjectDelta(5225, true);   // precharge relay closed
    bus.DebugInjectU32(5230, 6u);       // state: precharging
    bus.DebugInjectDelta(4014, true);   // LRSL (left rear stop lamp) feed
    bus.DebugInjectDelta(4020, true);   // horn low command
    s.MaybeSampleStats(0.15, state, phys, bus, cmd);

    s.Close();

    std::ifstream f(tmp_csv);
    REQUIRE(f.is_open());
    std::string header, row1, row2;
    std::getline(f, header);
    CHECK(header == "sim_time_s,ad_main_contactor_closed,"
                    "ad_precharge_relay_closed,ad_state_enum,"
                    "lrsl_bulb_feed_line,horn_low_cmd,nope_bulb_feed_line");
    std::getline(f, row1);
    std::getline(f, row2);
    CHECK(row1 == "0,0,0,0,0,0,");        // defaults; unknown bulb blank
    CHECK(row2 == "0.15,0,1,6,1,1,");     // precharge phase mirrored
    f.close();
    std::filesystem::remove(tmp_csv);
}

TEST_CASE("Scenario: pim_coast_drag_nm stats field reads the PIM's drag",
          "[Scenario]") {
    using ev1sim::Scenario;
    using ev1sim::ScenarioStats;

    auto tmp_csv = std::filesystem::temp_directory_path() /
                   "ev1sim_scenario_stats_coast_drag_test.csv";
    Scenario s;
    ScenarioStats st{tmp_csv.string(), {"sim_time_s", "pim_coast_drag_nm"},
                     0.10};
    s.set_stats(st);
    s.OpenStats();

    ExternalSimConnector bus;
    ev1sim::PhysicalWorld phys;
    DriverCommand cmd{};
    VehicleState state{};

    // Row 1: the PIM has not written the cell yet.
    s.MaybeSampleStats(0.0, state, phys, bus, cmd);
    // Row 2: the PIM publishes 12 Nm of coast-down drag.
    bus.DebugInjectPimCoastDragNm(12.0f);
    s.MaybeSampleStats(0.15, state, phys, bus, cmd);

    s.Close();

    std::ifstream f(tmp_csv);
    REQUIRE(f.is_open());
    std::string header, row1, row2;
    std::getline(f, header);
    std::getline(f, row1);
    std::getline(f, row2);
    CHECK(header == "sim_time_s,pim_coast_drag_nm");
    CHECK(row1 == "0,-1");
    CHECK(row2 == "0.15,12");
    f.close();
    std::filesystem::remove(tmp_csv);
}

TEST_CASE("Scenario: interior lamp stats fields read the connector",
          "[Scenario]") {
    using ev1sim::Scenario;
    using ev1sim::ScenarioStats;

    auto tmp_csv = std::filesystem::temp_directory_path() /
                   "ev1sim_scenario_stats_interior_lamps_test.csv";
    Scenario s;
    ScenarioStats st{tmp_csv.string(),
                     {"sim_time_s", "four_bar_lamp", "mirror_map_lamp", "dilm_level"},
                     0.10};
    s.set_stats(st);
    s.OpenStats();

    ExternalSimConnector bus;
    ev1sim::PhysicalWorld phys;
    DriverCommand cmd{};
    VehicleState state{};

    // Row 1: nothing received. Row 2: the RHJB's dimming level mid-fade
    // (the lamps' lit state arrives only from their conductor cells).
    s.MaybeSampleStats(0.0, state, phys, bus, cmd);
    bus.DebugInjectU8(4186, 128u);
    s.MaybeSampleStats(0.15, state, phys, bus, cmd);
    s.Close();

    std::ifstream f(tmp_csv);
    REQUIRE(f.is_open());
    std::string header, row1, row2;
    std::getline(f, header);
    std::getline(f, row1);
    std::getline(f, row2);
    CHECK(header == "sim_time_s,four_bar_lamp,mirror_map_lamp,dilm_level");
    CHECK(row1 == "0,0,0,0");
    CHECK(row2 == "0.15,0,0,128");
    f.close();
    std::filesystem::remove(tmp_csv);
}

TEST_CASE("Scenario: climate load columns read 0 until the solver writes them",
          "[Scenario]") {
    using ev1sim::Scenario;
    using ev1sim::ScenarioStats;

    auto tmp_csv = std::filesystem::temp_directory_path() /
                   "ev1sim_scenario_stats_climate_loads_test.csv";
    Scenario s;
    ScenarioStats st{tmp_csv.string(),
                     {"sim_time_s", "compressor_energised", "rear_defog_secondary_energised"},
                     0.10};
    s.set_stats(st);
    s.OpenStats();

    ExternalSimConnector bus;
    ev1sim::PhysicalWorld phys;
    DriverCommand cmd{};
    VehicleState state{};
    s.MaybeSampleStats(0.0, state, phys, bus, cmd);
    s.Close();

    std::ifstream f(tmp_csv);
    REQUIRE(f.is_open());
    std::string header, row1;
    std::getline(f, header);
    std::getline(f, row1);
    CHECK(header == "sim_time_s,compressor_energised,rear_defog_secondary_energised");
    CHECK(row1 == "0,0,0");   // known columns, not blank like an unknown one
    f.close();
    std::filesystem::remove(tmp_csv);
}

TEST_CASE("Scenario: charger columns are blank until the charger writes them",
          "[Scenario]") {
    using ev1sim::Scenario;
    using ev1sim::ScenarioStats;

    auto tmp_csv = std::filesystem::temp_directory_path() /
                   "ev1sim_scenario_stats_charger_test.csv";
    Scenario s;
    ScenarioStats st{tmp_csv.string(),
                     {"sim_time_s", "charger_state", "charger_current_a", "charger_coupler_temp_c",
                      "charger_nope"},
                     0.10};
    s.set_stats(st);
    s.OpenStats();

    ExternalSimConnector bus;
    ev1sim::PhysicalWorld phys;
    DriverCommand cmd{};
    VehicleState state{};
    s.MaybeSampleStats(0.0, state, phys, bus, cmd);
    s.Close();

    std::ifstream f(tmp_csv);
    REQUIRE(f.is_open());
    std::string header, row1;
    std::getline(f, header);
    std::getline(f, row1);
    CHECK(header == "sim_time_s,charger_state,charger_current_a,charger_coupler_temp_c,"
                    "charger_nope");
    CHECK(row1 == "0,,,,");   // no charger yet; never -1, a real temperature
    f.close();
    std::filesystem::remove(tmp_csv);
}


TEST_CASE("Scenario: climate readout columns are blank until written",
          "[Scenario]") {
    using ev1sim::Scenario;
    using ev1sim::ScenarioStats;

    auto tmp_csv = std::filesystem::temp_directory_path() /
                   "ev1sim_scenario_stats_climate_readout_test.csv";
    Scenario s;
    ScenarioStats st{tmp_csv.string(),
                     {"sim_time_s", "climate_refrig_high_kpa", "climate_outside_air_temp_c"},
                     0.10};
    s.set_stats(st);
    s.OpenStats();

    ExternalSimConnector bus;
    ev1sim::PhysicalWorld phys;
    DriverCommand cmd{};
    VehicleState state{};
    s.MaybeSampleStats(0.0, state, phys, bus, cmd);
    s.Close();

    std::ifstream f(tmp_csv);
    REQUIRE(f.is_open());
    std::string header, row1;
    std::getline(f, header);
    std::getline(f, row1);
    CHECK(header == "sim_time_s,climate_refrig_high_kpa,climate_outside_air_temp_c");
    CHECK(row1 == "0,,");
    f.close();
    std::filesystem::remove(tmp_csv);
}

TEST_CASE("Scenario: drive readout columns are blank until written",
          "[Scenario]") {
    using ev1sim::Scenario;
    using ev1sim::ScenarioStats;

    auto tmp_csv = std::filesystem::temp_directory_path() /
                   "ev1sim_scenario_stats_drive_readout_test.csv";
    Scenario s;
    ScenarioStats st{tmp_csv.string(),
                     {"sim_time_s", "drive_pack_v", "drive_wheel_speed_lf_rad_s",
                      "climate_pack_temp_c"},
                     0.10};
    s.set_stats(st);
    s.OpenStats();

    ExternalSimConnector bus;
    ev1sim::PhysicalWorld phys;
    DriverCommand cmd{};
    VehicleState state{};
    s.MaybeSampleStats(0.0, state, phys, bus, cmd);
    s.Close();

    std::ifstream f(tmp_csv);
    REQUIRE(f.is_open());
    std::string header, row1;
    std::getline(f, header);
    std::getline(f, row1);
    CHECK(header == "sim_time_s,drive_pack_v,drive_wheel_speed_lf_rad_s,climate_pack_temp_c");
    CHECK(row1 == "0,,,");
    f.close();
    std::filesystem::remove(tmp_csv);
}

TEST_CASE("Scenario: IPC air-bag telltale stats field reads the bus mirror",
          "[Scenario]") {
    using ev1sim::Scenario;
    using ev1sim::ScenarioStats;

    auto tmp_csv = std::filesystem::temp_directory_path() /
                   "ev1sim_scenario_stats_airbag_test.csv";
    Scenario s;
    ScenarioStats st{tmp_csv.string(),
                     {"sim_time_s", "ipc_air_bag_telltale"},
                     0.10};
    s.set_stats(st);
    s.OpenStats();

    ExternalSimConnector bus;

    ev1sim::PhysicalWorld phys;
    DriverCommand cmd{};
    VehicleState state{};

    // Row 1: nothing received — telltale defaults off (latched false).
    s.MaybeSampleStats(0.0, state, phys, bus, cmd);

    // Row 2: SIR/SDM air-bag telltale lit (chassis 4138 = 1).
    bus.DebugInjectU8(4138, 1u);  // 4138 = kSigChassisIpcAirBagTelltale
    s.MaybeSampleStats(0.15, state, phys, bus, cmd);

    s.Close();

    std::ifstream f(tmp_csv);
    REQUIRE(f.is_open());
    std::string header, row1, row2;
    std::getline(f, header);
    CHECK(header == "sim_time_s,ipc_air_bag_telltale");
    std::getline(f, row1);
    std::getline(f, row2);
    CHECK(row1 == "0,0");        // default off
    CHECK(row2 == "0.15,1");     // air-bag telltale mirrored
    f.close();
    std::filesystem::remove(tmp_csv);
}

TEST_CASE("Scenario: HVAC blower level stats field reads the bus mirror as int",
          "[Scenario]") {
    using ev1sim::Scenario;
    using ev1sim::ScenarioStats;

    auto tmp_csv = std::filesystem::temp_directory_path() /
                   "ev1sim_scenario_stats_blower_test.csv";
    Scenario s;
    ScenarioStats st{tmp_csv.string(),
                     {"sim_time_s", "hvac_blower_level"},
                     0.10};
    s.set_stats(st);
    s.OpenStats();

    ExternalSimConnector bus;

    ev1sim::PhysicalWorld phys;
    DriverCommand cmd{};
    VehicleState state{};

    // Row 1: nothing received yet — must read OFF (0).
    s.MaybeSampleStats(0.0, state, phys, bus, cmd);

    // Row 2: blower commanded HIGH (chassis 4082 = 3). Must print as an int.
    bus.DebugInjectU8(4082, 3u);  // 4082 = HVAC blower level enum
    s.MaybeSampleStats(0.15, state, phys, bus, cmd);

    // Row 3: a real OFF command reads 0 too — for a COMMAND, "none issued
    // yet" and "commanded off" are the same physical claim.
    bus.DebugInjectU8(4082, 0u);
    s.MaybeSampleStats(0.30, state, phys, bus, cmd);

    s.Close();

    std::ifstream f(tmp_csv);
    REQUIRE(f.is_open());
    std::string header, row1, row2, row3;
    std::getline(f, header);
    CHECK(header == "sim_time_s,hvac_blower_level");
    std::getline(f, row1);
    std::getline(f, row2);
    std::getline(f, row3);
    // This row asserted "0,255" until 2026-07-31 — the not-received marker was
    // FROZEN here as expected output, so the leak was blessed rather than
    // missed. 255 is outside this field's own declared 0..3 enum, and on the
    // 2026-07-31 electricsim nightly it turned the actuator-range rule
    // max(hvac_blower_level) <= 3 red on a value no module ever commanded (the
    // HTCM clamps its own setpoint to 3).
    CHECK(row1 == "0,0");
    CHECK(row1.find("255") == std::string::npos);
    CHECK(row2 == "0.15,3");     // blower level mirrored as an int...
    // ...and as an int, not the CHAR 3 (ETX). That was this test's original
    // purpose and it still holds: a mis-cast uint8_t would not render "3".
    CHECK(row2.substr(row2.find(',') + 1) == "3");
    CHECK(row3 == "0.3,0");
    f.close();
    std::filesystem::remove(tmp_csv);
}

TEST_CASE("Scenario: door-lock motor leg drives read the bus mirror",
          "[Scenario]") {
    using ev1sim::Scenario;
    using ev1sim::ScenarioStats;

    auto tmp_csv = std::filesystem::temp_directory_path() /
                   "ev1sim_scenario_stats_doorlock_test.csv";
    Scenario s;
    ScenarioStats st{tmp_csv.string(),
                     {"sim_time_s",
                      "door_lock_motor_lh_lock_drive",
                      "door_lock_motor_lh_unlock_drive",
                      "door_lock_motor_rh_lock_drive",
                      "door_lock_motor_rh_unlock_drive"},
                     0.10};
    s.set_stats(st);
    s.OpenStats();

    ExternalSimConnector bus;

    ev1sim::PhysicalWorld phys;
    DriverCommand cmd{};
    VehicleState state{};

    // Row 1: nothing received — all four legs default off.
    s.MaybeSampleStats(0.0, state, phys, bus, cmd);

    // Row 2: energise the two LOCK legs (4182 LH lock, 4184 RH lock).
    bus.DebugInjectDelta(4182, true);   // LH lock drive
    bus.DebugInjectDelta(4184, true);   // RH lock drive
    s.MaybeSampleStats(0.15, state, phys, bus, cmd);

    s.Close();

    std::ifstream f(tmp_csv);
    REQUIRE(f.is_open());
    std::string header, row1, row2;
    std::getline(f, header);
    CHECK(header == "sim_time_s,door_lock_motor_lh_lock_drive,"
                    "door_lock_motor_lh_unlock_drive,"
                    "door_lock_motor_rh_lock_drive,"
                    "door_lock_motor_rh_unlock_drive");
    std::getline(f, row1);
    std::getline(f, row2);
    CHECK(row1 == "0,0,0,0,0");        // all legs default off
    CHECK(row2 == "0.15,1,0,1,0");     // both LOCK legs energised
    f.close();
    std::filesystem::remove(tmp_csv);
}

TEST_CASE("Scenario: the leg columns stay visible when BOTH relays close",
          "[Scenario]") {
    // The acceptance rules score door_lock_motor_*, and their interlock rule is
    // "a LOCK press must never energise the UNLOCK leg" — a rule whose entire
    // purpose is catching both relays closed at once.  So those columns carry
    // the RAW LEGS.  The winding columns carry the derived electrical state,
    // where both-closed means no differential and no torque; row 4 is where the
    // two answers separate, and is why they are not the same column.
    using ev1sim::Scenario;
    using ev1sim::ScenarioStats;

    auto tmp_csv = std::filesystem::temp_directory_path() /
                   "ev1sim_scenario_stats_doorlock_motor_test.csv";
    Scenario s;
    ScenarioStats st{tmp_csv.string(),
                     {"sim_time_s",
                      "door_lock_motor_lh_lock",
                      "door_lock_motor_lh_unlock",
                      "door_lock_winding_lh_lock",
                      "door_lock_winding_lh_unlock",
                      "door_lock_stroke_lh",
                      "door_lock_motor_lh_stalled",
                      "door_lock_state_driver"},
                     0.10};
    s.set_stats(st);
    s.OpenStats();

    ExternalSimConnector bus;

    ev1sim::PhysicalWorld phys;
    DriverCommand cmd{};
    VehicleState state{};

    // Row 1: quiescent — no leg, no winding, pawl at the unlocked stop.
    phys.StepDoorLockPlant(0.05, false, false, false, false);
    s.MaybeSampleStats(0.0, state, phys, bus, cmd);

    // Row 2: the LOCK leg is live and the pawl is halfway across.
    bus.DebugInjectDelta(4182, true);
    phys.StepDoorLockPlant(0.25, true, false, false, false);
    s.MaybeSampleStats(0.15, state, phys, bus, cmd);

    // Row 3: still driven, now against the locked stop — stalled, and the
    // latched door state has followed on its own.
    phys.StepDoorLockPlant(0.40, true, false, false, false);
    s.MaybeSampleStats(0.30, state, phys, bus, cmd);

    // Row 4: BOTH relays closed.  The leg columns read 1,1 — the relays really
    // are closed, and the rule that hunts this can see it.  The winding columns
    // read 0,0 — both brushes on one rail, no differential — and the pawl does
    // not move.  Serving the winding to the interlock rule would print 0 here
    // and the rule could never fail on the fault it names.
    bus.DebugInjectDelta(4183, true);
    phys.StepDoorLockPlant(0.20, true, true, false, false);
    s.MaybeSampleStats(0.45, state, phys, bus, cmd);

    s.Close();

    std::ifstream f(tmp_csv);
    REQUIRE(f.is_open());
    std::string header, r1, r2, r3, r4;
    std::getline(f, header);
    std::getline(f, r1);
    std::getline(f, r2);
    std::getline(f, r3);
    std::getline(f, r4);
    CHECK(header == "sim_time_s,door_lock_motor_lh_lock,door_lock_motor_lh_unlock,"
                    "door_lock_winding_lh_lock,door_lock_winding_lh_unlock,"
                    "door_lock_stroke_lh,door_lock_motor_lh_stalled,"
                    "door_lock_state_driver");
    CHECK(r1 == "0,0,0,0,0,0,0,0");
    CHECK(r2 == "0.15,1,0,1,0,0.5,0,0");   // driving, mid-stroke, not stalled
    CHECK(r3 == "0.3,1,0,1,0,1,1,1");      // home: stalled, door latched LOCKED
    CHECK(r4 == "0.45,1,1,0,0,1,0,1");     // both legs visible; no winding, no stall
    f.close();
    std::filesystem::remove(tmp_csv);
}

TEST_CASE("Scenario: door_lock_motor_* and its _drive synonym are the same column",
          "[Scenario]") {
    // The acceptance criteria upstream name these columns without the suffix;
    // ev1sim's own earlier spelling carried `_drive`.  Both must resolve to the
    // same leg, or a scenario written against one spelling silently measures
    // something else.
    using ev1sim::Scenario;
    using ev1sim::ScenarioStats;

    auto tmp_csv = std::filesystem::temp_directory_path() /
                   "ev1sim_scenario_stats_doorlock_alias_test.csv";
    Scenario s;
    ScenarioStats st{tmp_csv.string(),
                     {"door_lock_motor_lh_lock",   "door_lock_motor_lh_lock_drive",
                      "door_lock_motor_lh_unlock", "door_lock_motor_lh_unlock_drive",
                      "door_lock_motor_rh_lock",   "door_lock_motor_rh_lock_drive",
                      "door_lock_motor_rh_unlock", "door_lock_motor_rh_unlock_drive"},
                     0.10};
    s.set_stats(st);
    s.OpenStats();

    ExternalSimConnector bus;

    ev1sim::PhysicalWorld phys;
    DriverCommand cmd{};
    VehicleState state{};

    // A distinct value per leg, so a pair that resolved to the wrong leg shows.
    bus.DebugInjectDelta(4182, true);    // LH lock
    bus.DebugInjectDelta(4183, false);   // LH unlock
    bus.DebugInjectDelta(4184, false);   // RH lock
    bus.DebugInjectDelta(4185, true);    // RH unlock
    s.MaybeSampleStats(0.0, state, phys, bus, cmd);
    s.Close();

    std::ifstream f(tmp_csv);
    REQUIRE(f.is_open());
    std::string header, row;
    std::getline(f, header);
    std::getline(f, row);
    CHECK(row == "1,1,0,0,0,0,1,1");
    f.close();
    std::filesystem::remove(tmp_csv);
}

TEST_CASE("Scenario: door_lock_switch presses the driver rocker, not the lock state",
          "[Scenario]") {
    using ev1sim::Scenario;
    using ev1sim::ScenarioEvent;

    Scenario s;
    s.set_events({{1.0, "door_lock_switch", 1.0, 0.0},
                  {2.0, "door_lock_switch", 0.0, 0.0},
                  {3.0, "door_lock_switch", 1.0, 1.0}});   // value2 -> RH rocker

    CountingHooks hooks;
    DriverCommand cmd{};
    VehicleState state{};

    s.Tick(0.5, state, hooks, cmd);
    CHECK(hooks.door_lock_sw_lock   == 0);
    CHECK(hooks.door_lock_sw_unlock == 0);

    s.Tick(1.0, state, hooks, cmd);     // value != 0 -> LOCK press
    CHECK(hooks.door_lock_sw_lock   == 1);
    CHECK(hooks.door_lock_sw_unlock == 0);

    s.Tick(2.0, state, hooks, cmd);     // value == 0 -> UNLOCK press
    CHECK(hooks.door_lock_sw_lock   == 1);
    CHECK(hooks.door_lock_sw_unlock == 1);

    // Both presses so far defaulted to the driver's rocker (value2 absent).
    CHECK(hooks.door_lock_sw_lh == 2);
    CHECK(hooks.door_lock_sw_rh == 0);

    // value2 != 0 selects the passenger rocker, so both doors' contacts — all
    // four of the cells ev1sim solely produces — are reachable from a scenario.
    s.Tick(3.0, state, hooks, cmd);
    CHECK(hooks.door_lock_sw_lh == 2);
    CHECK(hooks.door_lock_sw_rh == 1);
    CHECK(hooks.door_lock_sw_lock == 2);

    // The action never touches the lock state directly — that is the junction
    // block's job, and a scenario that set it here would be asserting its own
    // answer.
    CHECK(hooks.door_lock_all   == 0);
    CHECK(hooks.door_unlock_all == 0);
}

TEST_CASE("Scenario: ad_precharge_participated latches once the relay closes",
          "[Scenario]") {
    using ev1sim::Scenario;
    using ev1sim::ScenarioStats;

    auto tmp_csv = std::filesystem::temp_directory_path() /
                   "ev1sim_scenario_stats_precharge_latch_test.csv";
    Scenario s;
    ScenarioStats st{tmp_csv.string(),
                     {"sim_time_s", "ad_precharge_participated"},
                     0.10};
    s.set_stats(st);
    s.OpenStats();

    ExternalSimConnector bus;

    ev1sim::PhysicalWorld phys;
    DriverCommand cmd{};
    VehicleState state{};

    // Row 1: nothing received — participation latch defaults off.
    s.MaybeSampleStats(0.0, state, phys, bus, cmd);

    // Row 2: precharge relay closes (chassis 5225 = 1) — latch sets.
    bus.DebugInjectDelta(5225, true);
    s.MaybeSampleStats(0.15, state, phys, bus, cmd);

    // Row 3: relay re-opens (5225 = 0) BEFORE the next sample — the
    // instantaneous state is now false, but the latch must remain 1.
    bus.DebugInjectDelta(5225, false);
    s.MaybeSampleStats(0.30, state, phys, bus, cmd);

    s.Close();

    std::ifstream f(tmp_csv);
    REQUIRE(f.is_open());
    std::string header, row1, row2, row3;
    std::getline(f, header);
    CHECK(header == "sim_time_s,ad_precharge_participated");
    std::getline(f, row1);
    std::getline(f, row2);
    std::getline(f, row3);
    CHECK(row1 == "0,0");        // default off
    CHECK(row2 == "0.15,1");     // latched on relay close
    CHECK(row3 == "0.3,1");      // stays latched after relay re-opens
    f.close();
    std::filesystem::remove(tmp_csv);
}

TEST_CASE("Scenario: abs-phase / rear-EMB stats columns stay live across a "
          "sub-3s gap between $91 frames",
          "[Scenario][ABS]") {
    // Regression: the stats-CSV observer used to read the BTCM-sourced ABS
    // phase (and rear-EMB command) with a 200 ms freshness window while the
    // control path used 3000 ms.  Liveness is gated on the BTCM's 120 ms
    // $91 Data Response, so a gap between frames of between 200 ms and
    // 3000 ms made the observer declare the BTCM dead and write the -1
    // no-data sentinel for a phase that was still live.  The observer now
    // uses the same 3000 ms window as the control path, so a gap in that band
    // must still read the live phase.
    //
    // The gap is now made in sim time.  It used to be made with sleep_for,
    // because the windows aged on the wall clock — the same coupling that
    // later turned a host stall into a change in vehicle speed and was fixed
    // by moving every window onto the sim clock (SetSimTime).  The seam this
    // case documents is unchanged; only the clock the gap is measured on is.
    using ev1sim::Scenario;
    using ev1sim::ScenarioStats;

    auto tmp_csv = std::filesystem::temp_directory_path() /
                   "ev1sim_scenario_stats_abs_freshness_test.csv";
    Scenario s;
    ScenarioStats st{tmp_csv.string(),
                     {"sim_time_s", "abs_phase_fl", "abs_fresh_fl",
                      "emb_cmd_lr", "emb_fresh_lr"},
                     0.10};
    s.set_stats(st);
    s.OpenStats();

    ExternalSimConnector bus;

    ev1sim::PhysicalWorld phys;
    DriverCommand cmd{};
    VehicleState state{};

    // Inject a $91, an FL HOLD phase (iso=1, dump=0 -> phase 1),
    // and a rear-EMB LR command.  All timestamps are stamped "now".
    const std::uint8_t p91[11] = {};
    bus.DebugInjectBusFrame(0x91u, p91, 11u);  // a $91 BTCM Data Response
    bus.DebugInjectDelta(4147, true);          // FL iso_close, leads idle -> HOLD
    bus.DebugInjectBtcmMotorLeads(ExternalSimConnector::BrakeMotor::RearLeft,
                                  1.0f, 0.0f);  // LR apply lead = full apply

    // Advance the gap since the $91 to exactly 260 ms of sim time: past the old
    // 200 ms window, well within the corrected 3000 ms window.
    bus.SetSimTime(0.260);

    // Document the seam directly on the production symbol: at this gap the old
    // 200 ms window reads stale, the corrected 3000 ms window reads live.
    CHECK_FALSE(bus.GetAbsPhaseFront(std::chrono::milliseconds(200)).fl_fresh);
    CHECK(bus.GetAbsPhaseFront(std::chrono::milliseconds(3000)).fl_fresh);

    s.MaybeSampleStats(0.0, state, phys, bus, cmd);
    s.Close();

    std::ifstream f(tmp_csv);
    REQUIRE(f.is_open());
    std::string header, row1;
    std::getline(f, header);
    CHECK(header == "sim_time_s,abs_phase_fl,abs_fresh_fl,"
                    "emb_cmd_lr,emb_fresh_lr");
    std::getline(f, row1);
    // With the corrected window the phase is live: abs_phase_fl = 1 (HOLD),
    // NOT the -1 no-data sentinel; abs_fresh_fl = 1; the rear-EMB command
    // mirrors through fresh too.
    CHECK(row1 == "0,1,1,1,1");
    f.close();
    std::filesystem::remove(tmp_csv);
}

TEST_CASE("Scenario: btcm91_* stats columns read the decoded $91, blank before one",
          "[Scenario][stats]") {
    using ev1sim::Scenario;
    using ev1sim::ScenarioStats;

    auto tmp_csv = std::filesystem::temp_directory_path() /
                   "ev1sim_scenario_stats_btcm91_test.csv";
    Scenario s;
    ScenarioStats st{tmp_csv.string(),
                     {"sim_time_s", "btcm91_abs_tcs_active", "btcm91_wheel_tau_rr",
                      "btcm91_braking_retard_nm"},
                     0.10};
    s.set_stats(st);
    s.OpenStats();

    ExternalSimConnector bus;
    ev1sim::PhysicalWorld phys;
    DriverCommand cmd{};
    VehicleState state{};

    s.MaybeSampleStats(0.0, state, phys, bus, cmd);  // no $91 yet: blank cells
    // ABS/TCS Active (b5); count 56 = 10 braking counts; RR TAU 0x0200.
    const std::uint8_t p91[11] = {0x20u, 56u, 0u, 0u, 0u, 0u, 0u, 0u, 0x02u, 0x00u, 0u};
    bus.SetSimTime(0.1);
    bus.DebugInjectBusFrame(0x91u, p91, 11u);
    s.MaybeSampleStats(0.1, state, phys, bus, cmd);
    s.Close();

    std::ifstream f(tmp_csv);
    REQUIRE(f.is_open());
    std::string header, row0, row1;
    std::getline(f, header);
    std::getline(f, row0);
    std::getline(f, row1);
    CHECK(header == "sim_time_s,btcm91_abs_tcs_active,btcm91_wheel_tau_rr,"
                    "btcm91_braking_retard_nm");
    CHECK(row0 == "0,,,");
    CHECK(row1 == "0.1,1,512,108.75");
    f.close();
    std::filesystem::remove(tmp_csv);
}

TEST_CASE("Scenario: door_lock_all / door_unlock_all dispatch to the hooks",
          "[Scenario]") {
    using ev1sim::Scenario;

    Scenario s;
    s.set_events({
        {0.10, "door_lock_all",   0.0},
        {0.30, "door_unlock_all", 0.0},
    });

    CountingHooks hooks;
    DriverCommand cmd{};

    // Before t=0.10 nothing has fired.
    s.Tick(0.05, VehicleState{}, hooks, cmd);
    CHECK(hooks.door_lock_all == 0);
    CHECK(hooks.door_unlock_all == 0);

    // Lock-all fires.
    s.Tick(0.20, VehicleState{}, hooks, cmd);
    CHECK(hooks.door_lock_all == 1);
    CHECK(hooks.door_unlock_all == 0);

    // Unlock-all fires.
    s.Tick(0.40, VehicleState{}, hooks, cmd);
    CHECK(hooks.door_lock_all == 1);
    CHECK(hooks.door_unlock_all == 1);
}

TEST_CASE("Scenario: fail_throttle_input dispatches with fail/restore value",
          "[Scenario]") {
    using ev1sim::Scenario;

    Scenario s;
    s.set_events({
        {0.10, "fail_throttle_input", 1.0},
        {0.50, "fail_throttle_input", 0.0},
    });

    CountingHooks hooks;
    DriverCommand cmd{};

    s.Tick(0.20, VehicleState{}, hooks, cmd);
    CHECK(hooks.fail_throttle == 1);
    CHECK(hooks.restore_throttle == 0);

    s.Tick(0.60, VehicleState{}, hooks, cmd);
    CHECK(hooks.fail_throttle == 1);
    CHECK(hooks.restore_throttle == 1);
}


TEST_CASE("Scenario: hv_isolation_fault dispatches lead + leak, and clears",
          "[Scenario]") {
    using ev1sim::Scenario;

    Scenario s;
    s.set_events({
        {1.00, "hv_isolation_fault", 100.0, 1.0},   // 100 kOhm, HV+ lead
        {2.00, "hv_isolation_fault", 0.0,   2.0},   // dead short, HV- lead
        {3.00, "hv_isolation_fault", -1.0,  1.0},   // negative value clears
    });

    CountingHooks hooks;
    DriverCommand cmd{};

    s.Tick(0.50, VehicleState{}, hooks, cmd);
    CHECK(hooks.hv_iso_calls == 0);

    s.Tick(1.10, VehicleState{}, hooks, cmd);
    CHECK(hooks.hv_iso_calls == 1);
    CHECK(hooks.hv_iso_lead == 1);
    CHECK(hooks.hv_iso_kohm == 100.0);

    s.Tick(2.10, VehicleState{}, hooks, cmd);
    CHECK(hooks.hv_iso_lead == 2);
    CHECK(hooks.hv_iso_kohm == 0.0);

    s.Tick(3.10, VehicleState{}, hooks, cmd);
    CHECK(hooks.hv_iso_calls == 3);
    CHECK(hooks.hv_iso_lead == 0);
}

TEST_CASE("Scenario: bpm_memory_fault dispatches the failed-memory mask",
          "[Scenario]") {
    using ev1sim::Scenario;

    Scenario s;
    s.set_events({
        {1.00, "bpm_memory_fault", 5.0, 0.0},   // RAM + EEPROM
        {2.00, "bpm_memory_fault", 0.0, 0.0},   // cleared
    });

    CountingHooks hooks;
    DriverCommand cmd{};

    s.Tick(0.50, VehicleState{}, hooks, cmd);
    CHECK(hooks.bpm_fault_calls == 0);
    s.Tick(1.10, VehicleState{}, hooks, cmd);
    CHECK(hooks.bpm_fault_calls == 1);
    CHECK(hooks.bpm_fault_mask == 0x05);
    s.Tick(2.10, VehicleState{}, hooks, cmd);
    CHECK(hooks.bpm_fault_calls == 2);
    CHECK(hooks.bpm_fault_mask == 0);
}

TEST_CASE("Scenario: sdm_velocity_exceed and sdm_arming_sensor dispatch the crash pulse",
          "[Scenario]") {
    using ev1sim::Scenario;

    Scenario s;
    s.set_events({
        {1.00, "sdm_velocity_exceed", 0.0, 0.0},   // no count: one exceedance
        {1.00, "sdm_velocity_exceed", 2.0, 0.0},
        {2.00, "sdm_arming_sensor",   1.0, 0.0},
        {2.05, "sdm_arming_sensor",   0.0, 0.0},
    });

    CountingHooks hooks;
    DriverCommand cmd{};

    s.Tick(0.50, VehicleState{}, hooks, cmd);
    CHECK(hooks.sdm_exceed_calls == 0);
    s.Tick(1.10, VehicleState{}, hooks, cmd);
    CHECK(hooks.sdm_exceed_calls == 2);
    CHECK(hooks.sdm_exceeds == 3u);
    s.Tick(2.01, VehicleState{}, hooks, cmd);
    CHECK(hooks.sdm_arming_closed == 1);
    CHECK(hooks.sdm_arming_open == 0);
    s.Tick(2.10, VehicleState{}, hooks, cmd);
    CHECK(hooks.sdm_arming_open == 1);
}

TEST_CASE("Scenario: coast_down_switch sets and clears the shifter button",
          "[Scenario]") {
    using ev1sim::Scenario;

    Scenario s;
    s.set_events({
        {1.00, "coast_down_switch", 1.0},
        {2.00, "coast_down_switch", 0.0},
    });

    CountingHooks hooks;
    DriverCommand cmd{};

    s.Tick(0.50, VehicleState{}, hooks, cmd);
    CHECK(hooks.coast_down_on == 0);
    s.Tick(1.10, VehicleState{}, hooks, cmd);
    CHECK(hooks.coast_down_on == 1);
    CHECK(hooks.coast_down_off == 0);
    s.Tick(2.10, VehicleState{}, hooks, cmd);
    CHECK(hooks.coast_down_off == 1);
}

// ---------------------------------------------------------------------------
// The brake has to fire AFTER the car has settled, not on the barrier tick.
// ---------------------------------------------------------------------------
// wait_for_speed is a barrier (src/Scenario.cpp:106-120): it does not advance
// the event index, so every later event whose at_time_s has already passed
// fires on the tick the barrier releases.  A set_brake scheduled at 6.0 s
// behind a barrier that releases at 7.7 s therefore does not brake at 6.0 s —
// it applies full brake at the exact instant the throttle drops to zero, with
// the drivetrain still loaded and launch slip still in the tyres.  That is the
// difference between testing a brake event and testing a brake-after-a-launch,
// and it is invisible in the scenario file: 6.0 < 7.7 is the whole defect.
//
// This is the half of the 2026-08-11 runway fix that geometry assertions
// cannot see.  tests/test_level_file.cpp pins how far the runway is; nothing
// there notices if the brake is moved back on top of the barrier, which would
// undo the settle while every level assertion stayed green.
//
// The barrier release times are MEASUREMENTS, not reads of the JSON.  They
// move when the powertrain, the tyre, the mass or the throttle ramp moves —
// the motor corner point correction on 2026-08-11 shifted every one of them
// later by ~3 %.
//
// THE TABLE IS NO LONGER HERE.  It lives in
// config/scenarios/measured_settle.json, and this file reads it.  Until
// 2026-08-12 it was a C++ array, so nothing outside the test binary could see
// it: re-deriving the numbers meant a human running
// scripts/scenario_runway_report.py and eyeballing seven pairs, which is not a
// thing that happens on a schedule, and the array carried a phantom 12.011 s
// for abs_brake_and_steer that no tool had ever produced.  Moving it to a data
// file lets that script RE-DERIVE the measured fields from a run and fail on
// disagreement — the check these cases could never be.  A copy of the table in
// the script would have been the same defect one file over, so there is
// exactly one copy and both sides read it.
//
// What these cases still do, and it is not nothing: the C++ suite needs no
// Chrono, no built app and no minutes of scenario runs, so a brake moved back
// on top of its barrier goes red on the cheap job.  What they cannot see is
// the plant moving under a table that still says what it always said.  That is
// scenario_runway_report.py's half, and it is why the two halves exist.
namespace {

struct BarrierCase {
    std::string path;
    double      measured_release_s;   // when wait_for_speed actually releases
    double      min_settle_s;         // required gap before the brake applies
    // When the car crosses onto the surface under test.  Absent when there is
    // no boundary (the three uniform-surface stops) or when the crossing
    // happens UNDER braking by design — abs_mu_jump, where the transition is
    // the subject of the test and so belongs inside the brake event.
    bool        has_crossing = false;
    double      measured_crossing_s = -1.0;
    double      min_on_surface_s = 0.0;  // required settle AFTER that crossing
};

// Read the one copy.  A parse failure or an empty table is a hard REQUIRE:
// a [Runway] case that silently checks nothing is the failure mode this whole
// area keeps producing.
std::vector<BarrierCase> LoadSettleTable() {
    const std::filesystem::path source_root(EV1SIM_SOURCE_DIR);
    const auto path = source_root / "config" / "scenarios" / "measured_settle.json";
    std::ifstream f(path);
    REQUIRE(f.is_open());
    nlohmann::json j = nlohmann::json::parse(f);

    std::vector<BarrierCase> out;
    REQUIRE(j.contains("cases"));
    for (const auto& c : j["cases"]) {
        BarrierCase bc;
        bc.path = c.at("scenario").get<std::string>();
        bc.measured_release_s = c.at("measured_release_s").get<double>();
        bc.min_settle_s = c.at("min_settle_s").get<double>();
        // min_on_surface_s and measured_crossing_s are null together or set
        // together, and both directions are enforced.  Half a pair is how a
        // recorded crossing quietly stops being checked (min null, crossing
        // set) or a requirement gets checked against nothing (the reverse).
        const bool want = !c.at("min_on_surface_s").is_null();
        const bool have = !c.at("measured_crossing_s").is_null();
        REQUIRE(want == have);
        if (want) {
            bc.has_crossing = true;
            bc.measured_crossing_s = c.at("measured_crossing_s").get<double>();
            bc.min_on_surface_s = c.at("min_on_surface_s").get<double>();
        }
        out.push_back(std::move(bc));
    }
    // Non-vacuous, but the COUNT is not asserted here: the coverage guard
    // below enumerates config/scenarios/ and fails for every barrier-gated
    // scenario missing from this table, which is the same check without a
    // second hard-coded 7 to fall out of date.
    REQUIRE_FALSE(out.empty());
    return out;
}

}  // namespace

TEST_CASE("Scenario: the shipped transition scenarios brake after a settle, "
          "not on the wait_for_speed barrier", "[Scenario][Runway]") {
    const std::filesystem::path source_root(EV1SIM_SOURCE_DIR);
    const auto settled = LoadSettleTable();

    for (const auto& c : settled) {
        INFO("scenario " << c.path);
        auto loaded = ev1sim::Scenario::LoadFromFile((source_root / c.path).string());
        REQUIRE(loaded.has_value());

        double barrier_at = -1.0;
        double brake_at   = -1.0;
        for (const auto& e : loaded->events()) {
            if (e.action == "wait_for_speed" && barrier_at < 0.0)
                barrier_at = e.at_time_s;
            if (e.action == "set_brake" && e.value > 0.0 && brake_at < 0.0)
                brake_at = e.at_time_s;
        }
        // A barrier must exist, or "measured release time" means nothing.
        REQUIRE(barrier_at >= 0.0);
        REQUIRE(brake_at   >= 0.0);

        // The brake must be scheduled past the barrier's real release, by the
        // settle.  Scheduling it before the release is the defect: it fires on
        // the release tick however large its at_time_s looks next to the
        // barrier's own at_time_s.
        CHECK(brake_at >= c.measured_release_s + c.min_settle_s);

        // ...and for the three that cross onto their surface BEFORE braking,
        // the brake must also clear the crossing, or the car is still finding
        // the new surface when the pedal goes down.  Settling before the
        // crossing and settling after it are different requirements, and
        // abs_split_mu is why both are here: its pre-2026-08-11 brake at 12.0 s
        // cleared the barrier by 2.3 s and would satisfy the check above, while
        // arriving 0.3 s before the car even reached the split.
        if (c.has_crossing)
            CHECK(brake_at >= c.measured_crossing_s + c.min_on_surface_s);
    }
}

// This slot used to hold "the uniform-surface stops still brake on the barrier
// tick (known, recorded)", which asserted that abs_high_mu_stop, abs_hard_brake
// and abs_brake_and_steer were STILL defective — deliberately, so that fixing
// one went red instead of silent.  On 2026-08-12 they were fixed, so it went
// red as designed and has served its purpose.  It is not deleted: the three
// rows moved up into the settled table, and the case is replaced by the guard
// below, which is the property the old one was a hard-coded sample of.
//
// The replacement is strictly stronger.  The retired case could only fail for
// the three scenarios named in it; a NEW abs scenario written with a brake
// behind its barrier would have sailed past both cases — the exact hole that
// let this defect ship seven times.  This one enumerates the directory.
TEST_CASE("Scenario: every shipped ABS scenario with a barrier is covered by "
          "the settle table", "[Scenario][Runway]") {
    const std::filesystem::path source_root(EV1SIM_SOURCE_DIR);
    const std::filesystem::path dir = source_root / "config" / "scenarios";

    // The settle table is the record of what has been MEASURED.  Any
    // abs_*.json that gates a brake behind a wait_for_speed barrier has to be
    // in it, because its at_time_s alone cannot tell you when the brake fires.
    //
    // DERIVED from the table, never re-typed: a second hand-kept list would
    // let somebody add a name here and satisfy this guard while nothing had
    // actually measured that scenario's release — which is the same
    // second-copy failure the 12.011 came from.
    const auto settled = LoadSettleTable();
    std::set<std::string> covered;
    for (const auto& c : settled)
        covered.insert(std::filesystem::path(c.path).filename().string());
    REQUIRE(covered.size() == settled.size());

    int barrier_scenarios = 0;
    for (const auto& entry : std::filesystem::directory_iterator(dir)) {
        const std::string name = entry.path().filename().string();
        if (name.rfind("abs_", 0) != 0 || entry.path().extension() != ".json")
            continue;

        auto loaded = ev1sim::Scenario::LoadFromFile(entry.path().string());
        REQUIRE(loaded.has_value());

        bool has_barrier = false, has_brake = false;
        for (const auto& e : loaded->events()) {
            if (e.action == "wait_for_speed") has_barrier = true;
            if (e.action == "set_brake" && e.value > 0.0) has_brake = true;
        }
        if (!has_barrier || !has_brake) continue;

        ++barrier_scenarios;
        INFO("scenario " << name << " gates a brake behind a wait_for_speed "
             "barrier, so its brake time is only meaningful against the "
             "MEASURED release time — add it to "
             "config/scenarios/measured_settle.json (measure it with "
             "scripts/scenario_runway_report.py --update)");
        CHECK(covered.count(name) == 1);
    }

    // ...and the enumeration actually saw the directory.  Without this the
    // whole case passes vacuously if the glob or the path is ever wrong.  Not
    // an exact count: scenarios come and go, and a count would block every
    // correct addition (owner ruling 2026-10-08, ev1-canon:ci-checks).  The
    // rolling-start VAT stops have no barrier; the next case guards them.
    CHECK(barrier_scenarios >= 1);
}

// A rolling-start ABS scenario (no wait_for_speed barrier: its config sets
// spawn.speed_mps) has a different settle to respect: the electronics boot.
// The car spawns key-off in Drive (spawn.prnd) and coasts while the scenario
// keys on; the RSA reports RUN about 2.2 s after the last key_on_cycle, and a
// brake before RUN is braked by nothing but passthrough.  So every such
// scenario must key on, and must brake at least 2.4 s after its last key-on.
TEST_CASE("Scenario: every rolling-start ABS scenario brakes after the "
          "electronics boot", "[Scenario][Runway]") {
    const std::filesystem::path source_root(EV1SIM_SOURCE_DIR);
    const std::filesystem::path dir = source_root / "config" / "scenarios";

    int rolling = 0;
    for (const auto& entry : std::filesystem::directory_iterator(dir)) {
        const std::string name = entry.path().filename().string();
        if (name.rfind("abs_", 0) != 0 || entry.path().extension() != ".json")
            continue;
        auto loaded = ev1sim::Scenario::LoadFromFile(entry.path().string());
        REQUIRE(loaded.has_value());

        bool has_barrier = false;
        double brake_at = -1.0, last_key_on = -1.0;
        for (const auto& e : loaded->events()) {
            if (e.action == "wait_for_speed") has_barrier = true;
            if (e.action == "set_brake" && e.value > 0.0 && brake_at < 0.0)
                brake_at = e.at_time_s;
            if (e.action == "key_on_cycle") last_key_on = std::max(last_key_on, e.at_time_s);
        }
        if (has_barrier || brake_at < 0.0) continue;

        ++rolling;
        INFO("scenario " << name);
        REQUIRE(last_key_on >= 0.0);
        CHECK(brake_at >= last_key_on + 2.4);
    }
    // At least one, so the case cannot pass vacuously; not an exact count.
    CHECK(rolling >= 1);
}

TEST_CASE("Scenario: set_charge_coupler mates and pulls the charge paddle",
          "[Scenario]") {
    using ev1sim::Scenario;

    Scenario s;
    s.set_events({
        {1.00, "set_charge_coupler", 1.0},
        {2.00, "set_charge_coupler", 0.0},
    });

    CountingHooks hooks;
    DriverCommand cmd{};

    s.Tick(0.50, VehicleState{}, hooks, cmd);
    CHECK(hooks.coupler_mated == 0);
    s.Tick(1.10, VehicleState{}, hooks, cmd);
    CHECK(hooks.coupler_mated == 1);
    CHECK(hooks.coupler_pulled == 0);
    s.Tick(2.10, VehicleState{}, hooks, cmd);
    CHECK(hooks.coupler_pulled == 1);
}

TEST_CASE("Scenario: charge_coupler_present stats field reads the paddle",
          "[Scenario]") {
    using ev1sim::Scenario;
    using ev1sim::ScenarioStats;

    auto tmp_csv = std::filesystem::temp_directory_path() /
                   "ev1sim_scenario_stats_charge_coupler_test.csv";
    Scenario s;
    ScenarioStats st{tmp_csv.string(), {"sim_time_s", "charge_coupler_present"},
                     0.10};
    s.set_stats(st);
    s.OpenStats();

    ExternalSimConnector bus;
    ev1sim::PhysicalWorld phys;
    DriverCommand cmd{};
    VehicleState state{};

    // Row 1: paddle out. Row 2: mated. Row 3: pulled again.
    s.MaybeSampleStats(0.0, state, phys, bus, cmd);
    phys.charge_coupler().set_present(true);
    s.MaybeSampleStats(0.15, state, phys, bus, cmd);
    phys.charge_coupler().set_present(false);
    s.MaybeSampleStats(0.30, state, phys, bus, cmd);

    s.Close();

    std::ifstream f(tmp_csv);
    REQUIRE(f.is_open());
    std::string header, row1, row2, row3;
    std::getline(f, header);
    std::getline(f, row1);
    std::getline(f, row2);
    std::getline(f, row3);
    CHECK(header == "sim_time_s,charge_coupler_present");
    CHECK(row1 == "0,0");
    CHECK(row2 == "0.15,1");
    CHECK(row3 == "0.3,0");
    f.close();
    std::filesystem::remove(tmp_csv);
}

namespace {
// Closes the braking driver's loop on a toy car whose deceleration is
// `gain` m/s^2 per unit of pedal travel, ticked at the 60 Hz the scenario
// sees.  Returns the pedal travel after `seconds`.
double SettledDecelHoldTravel(double gain, double target, double seconds) {
    ev1sim::Scenario s;
    s.set_events({{0.0, "decel_hold", target, 0.0}});
    CountingHooks hooks;
    VehicleState st{};
    st.speed_mps = 25.0;
    DriverCommand cmd{};
    for (int i = 0; i <= static_cast<int>(seconds * 60.0); ++i) {
        cmd = DriverCommand{};
        s.Tick(i / 60.0, st, hooks, cmd);
        st.accel_long = -gain * cmd.front_brake;
    }
    return cmd.front_brake;
}
}  // namespace

TEST_CASE("Scenario: decel_hold settles where the car needs the pedal, and a "
          "weaker car needs more travel", "[Scenario][DecelHold]") {
    const double healthy = SettledDecelHoldTravel(9.0, 3.0, 8.0);
    const double weak    = SettledDecelHoldTravel(4.5, 3.0, 8.0);
    CHECK(healthy == Catch::Approx(3.0 / 9.0).margin(0.01));
    CHECK(weak    == Catch::Approx(3.0 / 4.5).margin(0.01));
    // A car that cannot reach the target gets the whole pedal, no more.
    CHECK(SettledDecelHoldTravel(2.0, 3.0, 8.0) == Catch::Approx(1.0));
}

TEST_CASE("Scenario: decel_hold drives both pedal fields, logs its target, and "
          "yields to set_brake and decel_release", "[Scenario][DecelHold]") {
    using ev1sim::Scenario;
    Scenario s;
    s.set_events({
        {1.0, "decel_hold",    3.0, 0.0},
        {3.0, "set_brake",     0.2, 0.0},
        {4.0, "decel_hold",    3.0, 0.0},
        {5.0, "decel_release", 0.0, 0.0},
    });
    CountingHooks hooks;
    VehicleState st{};
    st.speed_mps = 20.0;
    DriverCommand cmd{};

    s.Tick(0.5, st, hooks, cmd);
    CHECK_FALSE(s.decel_hold_engaged());
    CHECK(s.decel_target_mps2() == 0.0);

    // Coasting (no deceleration) while asked for 3 m/s^2: the foot goes down
    // on every tick, and both pedal fields carry it.
    s.Tick(1.0, st, hooks, cmd);
    double prev = cmd.front_brake;
    for (double t = 1.1; t < 1.5; t += 0.1) {
        cmd = DriverCommand{};
        s.Tick(t, st, hooks, cmd);
        CHECK(cmd.front_brake > prev);
        CHECK(cmd.rear_brake == cmd.front_brake);
        prev = cmd.front_brake;
    }
    CHECK(s.decel_hold_engaged());
    CHECK(s.decel_target_mps2() == 3.0);

    // Over-braking (6 m/s^2 against 3): the foot comes back up.
    st.accel_long = -6.0;
    cmd = DriverCommand{};
    s.Tick(1.6, st, hooks, cmd);
    const double before = cmd.front_brake;
    cmd = DriverCommand{};
    s.Tick(1.8, st, hooks, cmd);
    CHECK(cmd.front_brake < before);

    // Stopped: the pedal stays where it is, however the reading goes.
    st.speed_mps = 0.1;
    st.accel_long = 0.0;
    cmd = DriverCommand{};
    s.Tick(2.0, st, hooks, cmd);
    const double held = cmd.front_brake;
    cmd = DriverCommand{};
    s.Tick(2.5, st, hooks, cmd);
    CHECK(cmd.front_brake == held);

    // set_brake takes the pedal back and disengages the driver.
    cmd = DriverCommand{};
    s.Tick(3.0, st, hooks, cmd);
    CHECK_FALSE(s.decel_hold_engaged());
    CHECK(cmd.front_brake == 0.2);

    // decel_release lifts the pedal.
    st.speed_mps = 20.0;
    cmd = DriverCommand{};
    s.Tick(4.5, st, hooks, cmd);
    CHECK(s.decel_hold_engaged());
    cmd = DriverCommand{};
    s.Tick(5.0, st, hooks, cmd);
    CHECK_FALSE(s.decel_hold_engaged());
    CHECK(cmd.front_brake == 0.0);
    CHECK(cmd.rear_brake == 0.0);
}

TEST_CASE("Scenario: pim_dtc_NNN_active names a PIM code in the published range",
          "[scenario]") {
    REQUIRE(ev1sim::PimDtcActiveFieldCode("pim_dtc_053_active") == 53u);
    REQUIRE(ev1sim::PimDtcActiveFieldCode("pim_dtc_027_active") == 27u);
    REQUIRE(ev1sim::PimDtcActiveFieldCode("pim_dtc_128_active") == 128u);
    REQUIRE(ev1sim::PimDtcActiveFieldCode("pim_dtc_000_active") == 0u);
    REQUIRE(ev1sim::PimDtcActiveFieldCode("pim_dtc_129_active") == 0u);
    REQUIRE(ev1sim::PimDtcActiveFieldCode("pim_dtc_27_active") == 0u);
    REQUIRE(ev1sim::PimDtcActiveFieldCode("pim_dtc_0a7_active") == 0u);
    REQUIRE(ev1sim::PimDtcActiveFieldCode("bpm_dtc_279_active") == 0u);
}
