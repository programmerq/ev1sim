// Tests for RearEmbClamp: the clamp force one EMB rear brake holds under the
// BTCM's signed apply motor command (+1 apply, -1 release, 0 undriven) and its
// park latch motor (+1 latch, -1 unlatch, 0 undriven).
//
// The mechanism under test (RearEmbClamp.h): a driven apply motor holds the
// clamp its current supports; the shoe return spring backdrives an undriven
// motor until the shoes leave the drum; only the park latch holds a clamp with
// no current, and it holds through a dead BTCM.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "BrakeDrum.h"
#include "RearEmbClamp.h"
#include "RearEmbFaults.h"

#include <cstring>

using Catch::Matchers::WithinAbs;
using ev1sim::BrakeDrum;
using ev1sim::RearEmbClamp;

namespace {

constexpr double kStep = 0.002;  // the sim's default 2 ms physics step

// Drive `cmd` and `latch` for `seconds` at kStep; return the force after the
// last step.
double drive(RearEmbClamp& c, float cmd, double seconds,
             const BrakeDrum::Params& p, bool fresh = true, int latch = 0) {
    const int n = static_cast<int>(seconds / kStep + 0.5);
    double f = c.ForceN();
    for (int i = 0; i < n; ++i) f = c.Update(cmd, latch, fresh, p, kStep);
    return f;
}

}  // namespace

// ---------------------------------------------------------------------------
// Settled map (no step size): every move completes within the call.
// ---------------------------------------------------------------------------

TEST_CASE("RearEmbClamp: an undriven apply motor lets the clamp go",
          "[RearEmbClamp]") {
    // US5366281 rehome Mode 1: the return spring backdrives the motor.
    BrakeDrum::Params p;
    RearEmbClamp c;
    CHECK_THAT(c.Update(+1.0f, 0, true, p), WithinAbs(p.max_shoe_force_n, 1e-9));
    CHECK(c.Update(0.0f, 0, true, p) == 0.0);
    // ...to the running clearance, not to home: inside it nothing pushes.
    CHECK_FALSE(c.InContact());
    CHECK_FALSE(c.AtHome());
    CHECK_THAT(c.TravelS(), WithinAbs(c.TravelParams().clearance_s, 1e-12));
}

TEST_CASE("RearEmbClamp: a part command holds a part clamp", "[RearEmbClamp]") {
    // Current-controlled apply (US5366281 Fig 10): the clamp follows the
    // effort, so a hold needs current and a lower current holds less.
    BrakeDrum::Params p;
    RearEmbClamp c;
    CHECK_THAT(c.Update(0.6f, 0, true, p), WithinAbs(0.6 * p.max_shoe_force_n, 1e-3));
    for (int i = 0; i < 10; ++i) {
        CHECK_THAT(c.Update(0.6f, 0, true, p), WithinAbs(0.6 * p.max_shoe_force_n, 1e-3));
    }
    CHECK_THAT(c.Update(0.25f, 0, true, p), WithinAbs(0.25 * p.max_shoe_force_n, 1e-3));
}

TEST_CASE("RearEmbClamp: RELEASE drives the actuator home", "[RearEmbClamp]") {
    BrakeDrum::Params p;
    RearEmbClamp c;
    c.Update(+1.0f, 0, true, p);
    CHECK(c.Update(-1.0f, 0, true, p) == 0.0);
    CHECK(c.AtHome());
    CHECK(c.Update(0.0f, 0, true, p) == 0.0);
    CHECK(c.AtHome());  // the spring does not push a home actuator anywhere
}

TEST_CASE("RearEmbClamp: a stale BTCM lets an unlatched clamp go",
          "[RearEmbClamp]") {
    // No hydraulic backup on the EV1 rear, and a dead BTCM drives nothing.
    BrakeDrum::Params p;
    RearEmbClamp c;
    c.Update(+1.0f, 0, true, p);
    CHECK(c.Update(+1.0f, 0, false, p) == 0.0);
}

TEST_CASE("RearEmbClamp: a set park latch holds the clamp with no power",
          "[RearEmbClamp][Latch]") {
    // US5366281 Fig 18a/18b: the latch is its own motor, and a set latch
    // stays set undriven, so the park brake holds through total power loss.
    BrakeDrum::Params p;
    RearEmbClamp c;
    c.Update(+1.0f, 0, true, p);
    c.Update(+1.0f, +1, true, p);
    CHECK(c.Latched());
    CHECK_THAT(c.Update(0.0f, 0, true, p), WithinAbs(p.max_shoe_force_n, 1e-9));
    CHECK_THAT(c.Update(0.0f, 0, false, p), WithinAbs(p.max_shoe_force_n, 1e-9));
    // A release drive against the latch moves nothing.
    CHECK_THAT(c.Update(-1.0f, 0, true, p), WithinAbs(p.max_shoe_force_n, 1e-9));
    CHECK(c.Latched());
    // Clearing the latch lets the spring take the clamp off.
    c.Update(0.0f, -1, true, p);
    CHECK_FALSE(c.Latched());
    CHECK(c.Update(0.0f, 0, true, p) == 0.0);
}

// ---------------------------------------------------------------------------
// With a step size.
// ---------------------------------------------------------------------------

TEST_CASE("RearEmbClamp: APPLY takes up the clearance before any force",
          "[RearEmbClamp][Travel]") {
    BrakeDrum::Params p;
    RearEmbClamp c;
    const auto& t = c.TravelParams();
    CHECK(drive(c, +1.0f, t.clearance_s - 2 * kStep, p) == 0.0);
    CHECK(c.TravelS() > 0.0);
    CHECK_FALSE(c.InContact());
    CHECK(drive(c, +1.0f, 4 * kStep, p) > 0.0);
    CHECK(c.InContact());
}

TEST_CASE("RearEmbClamp: full apply from home takes clearance plus rise",
          "[RearEmbClamp][Travel]") {
    BrakeDrum::Params p;
    RearEmbClamp c;
    const auto& t = c.TravelParams();
    const double total = t.clearance_s + t.rise_s;
    CHECK(drive(c, +1.0f, total - 4 * kStep, p) < p.max_shoe_force_n);
    CHECK_THAT(drive(c, +1.0f, 4 * kStep, p), WithinAbs(p.max_shoe_force_n, 1e-6));
    // A stalled motor goes no further however long it is driven.
    const double travel_at_stall = c.TravelS();
    drive(c, +1.0f, 1.0, p);
    CHECK(c.TravelS() == travel_at_stall);
}

TEST_CASE("RearEmbClamp: the release is as fast as the patent's program needs",
          "[RearEmbClamp][Travel]") {
    // US5366281: a motor driven in reverse releases faster than the 2,000
    // ft-lb/s a falling command gets (cols. 13-14).
    BrakeDrum::Params p;
    constexpr double kNmPerFtLb = 1.3558;
    const double full_ftlb = ev1sim::kRearBrakeMaxTorqueNm / kNmPerFtLb;
    RearEmbClamp motor;
    motor.Update(+1.0f, 0, true, p);
    CHECK(drive(motor, -1.0f, full_ftlb / 2000.0, p) == 0.0);

    // A normal release gives the return spring 72 ms alone, then slows it for
    // 64 ms (rehome Modes 1 and 2); undriven all through, the shoes are off.
    RearEmbClamp spring;
    spring.Update(+1.0f, 0, true, p);
    CHECK(drive(spring, 0.0f, 0.072 + 0.064, p) == 0.0);
    CHECK_FALSE(spring.InContact());
}

TEST_CASE("RearEmbClamp: a part command rises at its speed to its clamp",
          "[RearEmbClamp][Travel]") {
    BrakeDrum::Params p;
    RearEmbClamp c;
    const auto& t = c.TravelParams();
    // Half speed for twice the clearance time: only just at contact.
    CHECK_THAT(drive(c, 0.5f, 2.0 * t.clearance_s, p), WithinAbs(0.0, 1e-6));
    // Then on to half the maximum, and no further.
    drive(c, 0.5f, 2.0, p);
    CHECK_THAT(c.ForceN(), WithinAbs(0.5 * p.max_shoe_force_n, 1e-6));
}

TEST_CASE("RearEmbClamp: the spring takes the clamp off over its travel",
          "[RearEmbClamp][Travel]") {
    BrakeDrum::Params p;
    RearEmbClamp c;
    const auto& t = c.TravelParams();
    drive(c, +1.0f, 1.0, p);
    // Undriven for 40 % of the spring's time: 40 % of the force gone.
    const double part = drive(c, 0.0f, 0.4 * t.rise_s / t.spring_speed, p);
    CHECK_THAT(part, WithinAbs(0.6 * p.max_shoe_force_n, 1e-6 * p.max_shoe_force_n));
    // Then all of it, stopping at the clearance.
    CHECK(drive(c, 0.0f, 1.0, p) == 0.0);
    CHECK_THAT(c.TravelS(), WithinAbs(t.clearance_s, 1e-9));
}

TEST_CASE("RearEmbClamp: an anti-lock DUMP then HOLD keeps the dumped clamp",
          "[RearEmbClamp][Travel]") {
    // The BTCM's anti-lock HOLD keeps the apply lead driven at its walked-down
    // level, so the clamp it holds is the one the dump left.
    BrakeDrum::Params p;
    RearEmbClamp c;
    drive(c, 0.8f, 1.0, p);
    const double dumped = drive(c, -1.0f, 0.020, p);
    CHECK(dumped < 0.8 * p.max_shoe_force_n);
    const float hold = static_cast<float>(dumped / p.max_shoe_force_n);
    CHECK_THAT(drive(c, hold, 0.100, p), WithinAbs(dumped, 1e-6 * p.max_shoe_force_n));
}

TEST_CASE("RearEmbClamp: a latch drive shorter than its stroke changes nothing",
          "[RearEmbClamp][Latch]") {
    BrakeDrum::Params p;
    RearEmbClamp c;
    const auto& t = c.TravelParams();
    drive(c, +1.0f, 1.0, p);
    drive(c, +1.0f, t.latch_stroke_s / 2.0, p, true, +1);
    CHECK_FALSE(c.Latched());
    drive(c, +1.0f, t.latch_stroke_s, p, true, +1);
    CHECK(c.Latched());
    drive(c, 0.0f, t.latch_stroke_s / 2.0, p, true, -1);
    CHECK(c.Latched());
    CHECK_THAT(drive(c, 0.0f, 1.0, p), WithinAbs(p.max_shoe_force_n, 1e-9));
}

TEST_CASE("RearEmbClamp: travel times are configurable", "[RearEmbClamp][Travel]") {
    BrakeDrum::Params p;
    RearEmbClamp::Travel tr;
    tr.clearance_s = 0.0;
    tr.rise_s = 0.100;
    RearEmbClamp c(tr);
    CHECK(c.Update(+1.0f, 0, true, p, kStep) > 0.0);  // no clearance: force at once
    CHECK_THAT(drive(c, +1.0f, 0.100, p), WithinAbs(p.max_shoe_force_n, 1e-9));
}

// ---------------------------------------------------------------------------
// Mechanism faults (RearEmbClamp::Faults, Seize, ShakeLatch): the same
// mechanism the BTCM's travel model carries, so the car brakes the way the
// BTCM's motor current says it does.
// ---------------------------------------------------------------------------

TEST_CASE("RearEmbClamp: a broken return spring leaves the shoes dragging",
          "[RearEmbClamp][Faults]") {
    BrakeDrum::Params p;
    RearEmbClamp healthy, weak, broken;
    RearEmbClamp::Faults f;
    f.spring_loss = 0.5;
    weak.SetFaults(f);
    f.spring_loss = 1.0;
    broken.SetFaults(f);
    for (RearEmbClamp* c : {&healthy, &weak, &broken}) drive(*c, +1.0f, 1.0, p);
    // Undriven a little longer than the healthy spring needs: it has the
    // shoes off, a weak one only part way, a broken one not at all.
    const double undriven_s = 1.2 * healthy.TravelParams().rise_s;
    CHECK(drive(healthy, 0.0f, undriven_s, p) == 0.0);
    const double half = drive(weak, 0.0f, undriven_s, p);
    CHECK(half > 0.0);
    CHECK(half < p.max_shoe_force_n);
    CHECK_THAT(drive(broken, 0.0f, undriven_s, p), WithinAbs(p.max_shoe_force_n, 1e-9));
    // The motor still drives a broken-spring corner home.
    CHECK(drive(broken, -1.0f, 1.0, p) == 0.0);
    CHECK(broken.AtHome());
}

TEST_CASE("RearEmbClamp: a seized gear train holds the clamp it had",
          "[RearEmbClamp][Faults]") {
    BrakeDrum::Params p;
    RearEmbClamp c;
    const double held = drive(c, 0.5f, 1.0, p);
    c.Seize();
    CHECK(c.Seized());
    CHECK_THAT(drive(c, -1.0f, 0.5, p), WithinAbs(held, 1e-9));
    CHECK_THAT(drive(c, 0.0f, 0.5, p), WithinAbs(held, 1e-9));
    CHECK_THAT(drive(c, +1.0f, 0.5, p), WithinAbs(held, 1e-9));

    // Seized at home: no brake on that corner at all.
    RearEmbClamp home;
    home.Seize();
    CHECK(drive(home, +1.0f, 1.0, p) == 0.0);
}

TEST_CASE("RearEmbClamp: a rust bond holds until the release breaks it",
          "[RearEmbClamp][Faults]") {
    BrakeDrum::Params p;
    const auto park = [&](RearEmbClamp& c) {
        drive(c, +1.0f, 1.0, p);
        drive(c, +1.0f, c.TravelParams().latch_stroke_s, p, true, +1);
        REQUIRE(c.Latched());
        drive(c, 0.0f, c.TravelParams().latch_stroke_s, p, true, -1);
        REQUIRE_FALSE(c.Latched());
    };
    RearEmbClamp::Faults f;

    // A bond full drive can break: held through the spring, gone after the
    // break time at full release.
    f.bond_effort = 0.5;
    RearEmbClamp breaks;
    breaks.SetFaults(f);
    park(breaks);
    CHECK(breaks.Bonded());
    CHECK_THAT(drive(breaks, 0.0f, 0.5, p), WithinAbs(p.max_shoe_force_n, 1e-9));
    CHECK_THAT(drive(breaks, -0.25f, 0.5, p), WithinAbs(p.max_shoe_force_n, 1e-9));
    drive(breaks, -1.0f, RearEmbClamp::kBondBreakS + kStep, p);
    CHECK_FALSE(breaks.Bonded());
    CHECK(drive(breaks, -1.0f, 1.0, p) == 0.0);

    // A bond the motor cannot break: the corner keeps its full clamp.
    f.bond_effort = 1.25;
    RearEmbClamp stuck;
    stuck.SetFaults(f);
    park(stuck);
    CHECK_THAT(drive(stuck, -1.0f, 1.0, p), WithinAbs(p.max_shoe_force_n, 1e-9));

    // The bond takes hold only when the latch sets with the shoes on the drum.
    f.bond_effort = 1.25;
    RearEmbClamp off_drum;
    off_drum.SetFaults(f);
    drive(off_drum, 0.0f, off_drum.TravelParams().latch_stroke_s, p, true, +1);
    CHECK_FALSE(off_drum.Bonded());
}

TEST_CASE("RearEmbClamp: a slipping or shaken latch lets the clamp go",
          "[RearEmbClamp][Faults]") {
    BrakeDrum::Params p;
    RearEmbClamp::Faults f;
    f.latch_slips = true;
    RearEmbClamp slips;
    slips.SetFaults(f);
    drive(slips, +1.0f, 1.0, p);
    drive(slips, +1.0f, slips.TravelParams().latch_stroke_s, p, true, +1);
    CHECK(slips.Latched());
    CHECK(drive(slips, 0.0f, 1.0, p) == 0.0);

    RearEmbClamp shaken;
    drive(shaken, +1.0f, 1.0, p);
    drive(shaken, +1.0f, shaken.TravelParams().latch_stroke_s, p, true, +1);
    CHECK_THAT(drive(shaken, 0.0f, 0.5, p), WithinAbs(p.max_shoe_force_n, 1e-9));
    shaken.ShakeLatch();
    CHECK_FALSE(shaken.Latched());
    CHECK(drive(shaken, 0.0f, 1.0, p) == 0.0);
}

TEST_CASE("RearEmbFaultPlan: reads the BTCM's variables and lands timed faults",
          "[RearEmbClamp][Faults]") {
    struct Kv { const char* k; const char* v; };
    const Kv env[] = {
        {"BTCM_REAR_SPRING_LOSS_PCT", "100,40"},
        {"BTCM_REAR_RUST_BOND_PCT", "0,500"},
        {"BTCM_REAR_LATCH_SLIP", "1"},
        {"BTCM_REAR_GEAR_SEIZE", "2"},
        {"BTCM_REAR_GEAR_SEIZE_AT_MS", "1500"},
        {"BTCM_REAR_LATCH_SHAKE", "3"},
    };
    auto plan = ev1sim::RearEmbFaultPlan::Read([&](const char* name) -> const char* {
        for (const auto& e : env)
            if (std::strcmp(e.k, name) == 0) return e.v;
        return nullptr;
    });
    CHECK(plan.Any());
    CHECK_THAT(plan.corner[0].spring_loss, WithinAbs(1.0, 1e-12));
    CHECK_THAT(plan.corner[1].spring_loss, WithinAbs(0.4, 1e-12));
    CHECK(plan.corner[0].bond_effort == 0.0);
    CHECK_THAT(plan.corner[1].bond_effort, WithinAbs(4.0, 1e-12));  // clamped at 400 %
    CHECK(plan.corner[0].latch_slips);
    CHECK_FALSE(plan.corner[1].latch_slips);

    RearEmbClamp lr, rr;
    plan.ApplyStanding(lr, rr);
    CHECK_THAT(rr.FaultsSet().spring_loss, WithinAbs(0.4, 1e-12));
    plan.Step(1.0, lr, rr);
    CHECK_FALSE(rr.Seized());
    plan.Step(1.5, lr, rr);
    CHECK(rr.Seized());
    CHECK_FALSE(lr.Seized());

    auto none = ev1sim::RearEmbFaultPlan::Read([](const char*) -> const char* {
        return nullptr;
    });
    CHECK_FALSE(none.Any());
}
