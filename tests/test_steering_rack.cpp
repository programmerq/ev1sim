// SteeringRack: the road-wheel command from the driver's hands and the PSCM
// steering gear's cells (SteeringRack.h).

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "SteeringRack.h"

using Catch::Matchers::WithinAbs;
using ev1sim::SteeringRack;

namespace {
constexpr double kDt = 1.0 / 60.0;

double Run(SteeringRack& r, double driver, std::optional<double> f,
           std::optional<bool> link, double seconds) {
    double out = 0.0;
    for (int i = 0; i < static_cast<int>(seconds / kDt); ++i)
        out = r.Update(driver, f, link, kDt);
    return out;
}
}  // namespace

TEST_CASE("No PSCM cell seen: the rack is the fixed ratio", "[SteeringRack]") {
    SteeringRack r;
    for (double d : {0.0, 0.3, -0.7, 1.0})
        CHECK(r.Update(d, std::nullopt, std::nullopt, kDt) == d);
}

TEST_CASE("Healthy gear: zero force leaves the driver's command", "[SteeringRack]") {
    SteeringRack r;
    CHECK_THAT(Run(r, 0.25, 0.0, true, 2.0), WithinAbs(0.25, 1e-12));
}

TEST_CASE("Stuck spool: unrequested assist steers the wheels", "[SteeringRack]") {
    SteeringRack r;
    const double f = 600.0;  // left
    const double out = Run(r, 0.0, f, true, 2.0);
    CHECK_THAT(out, WithinAbs(f / SteeringRack::kForcePerUnitSteeringN, 1e-3));
    // The force adds to what the driver asks for.
    CHECK_THAT(Run(r, 0.1, f, true, 2.0),
               WithinAbs(0.1 + f / SteeringRack::kForcePerUnitSteeringN, 1e-3));
    SteeringRack right;
    CHECK(Run(right, 0.0, -f, true, 2.0) < -0.05);
}

TEST_CASE("Lost linkage: the handwheel no longer steers", "[SteeringRack]") {
    SteeringRack r;
    CHECK_THAT(Run(r, 0.4, 0.0, true, 1.0), WithinAbs(0.4, 1e-12));
    // The linkage parts with the wheels at 0.4: they settle back to centre
    // whatever the driver does.
    const double out = Run(r, 0.8, 0.0, false, 2.0);
    CHECK_THAT(out, WithinAbs(0.0, 1e-3));
    CHECK_THAT(Run(r, -0.8, 0.0, false, 1.0), WithinAbs(0.0, 1e-3));
    // The first pass after the break starts from where the wheels were.
    SteeringRack s;
    Run(s, 0.4, 0.0, true, 1.0);
    const double first = s.Update(0.8, 0.0, false, kDt);
    CHECK(first < 0.4);
    CHECK(first > 0.3);
}
