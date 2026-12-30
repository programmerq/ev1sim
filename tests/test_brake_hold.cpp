// A stopped car with its brakes on stands still, and so does its motor shaft.
//
// The motor shaft turns with the front wheels, and its speed sensor tells the
// electronics which way: three reversals in a second set DTC 079 and disable
// propulsion (propulsion manual p338).  A brake that only pushes against a
// wheel's motion, with no hold at zero, throws a stopped wheel back and forth
// every step and hands the car that fault while the driver waits on the
// pedal.  Also checked: a brake too weak for the car slips, so the hold has
// the commanded torque as its limit.

#include <catch2/catch_test_macros.hpp>

#include "EV1Vehicle.h"

#include "chrono/core/ChGlobal.h"
#include "chrono_vehicle/ChVehicleModelData.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"

#include <algorithm>
#include <cmath>

using namespace chrono;
using namespace chrono::vehicle;

namespace {

constexpr double kStep = 1e-3;   // the app's step

struct Hold {
    double max_wheel = 0.0;   // [rad/s] fastest any wheel turned
    double max_shaft = 0.0;   // [rad/s] fastest the motor shaft turned
    double moved = 0.0;       // [m] chassis travel
};

// Settle the car, then stand on every brake at `braking` of its Maximum Torque
// for 2 s with `throttle` on the motor.
Hold Stand(double braking, double throttle) {
    SetChronoDataPath(CHRONO_DATA_DIR);
    vehicle::SetDataPath(EV1SIM_VEHICLE_DATA_DIR);
    auto ev1 = ev1sim::BuildEV1Vehicle(ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT), kStep);

    RigidTerrain terrain(ev1->GetSystem());
    auto mat = chrono_types::make_shared<ChContactMaterialSMC>();
    mat->SetFriction(0.9f);
    mat->SetRestitution(0.01f);
    terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), 200.0, 100.0);
    terrain.Initialize();
    REQUIRE(ev1sim::SettleAtRest(*ev1, terrain, kStep) > 0.0);

    const double x0 = ev1->GetChassis()->GetPos().x();
    Hold h;
    DriverInputs in{};
    in.m_braking = braking;
    in.m_throttle = throttle;
    while (ev1->GetSystem()->GetChTime() < 2.0) {
        const double t = ev1->GetSystem()->GetChTime();
        terrain.Synchronize(t);
        ev1->Synchronize(t, in, terrain);
        terrain.Advance(kStep);
        ev1->Advance(kStep);
        for (int a = 0; a < 2; ++a)
            for (auto side : {LEFT, RIGHT})
                h.max_wheel = std::max(h.max_wheel, std::abs(ev1->GetSpindleOmega(a, side)));
        h.max_shaft = std::max(h.max_shaft, std::abs(ev1sim::SignedMotorShaftSpeed(*ev1)));
    }
    h.moved = ev1->GetChassis()->GetPos().x() - x0;
    return h;
}

}  // namespace

TEST_CASE("Brake hold: a stopped car with the brakes on stands still", "[plant][brake]") {
    const Hold h = Stand(/*braking=*/0.4, /*throttle=*/0.0);
    INFO("wheels up to " << h.max_wheel << " rad/s, motor shaft up to " << h.max_shaft
         << " rad/s, moved " << h.moved << " m");
    CHECK(h.max_wheel < 0.01);
    CHECK(h.max_shaft < 0.1);
    CHECK(std::abs(h.moved) < 0.005);
}

TEST_CASE("Brake hold: the motor drives through a brake weaker than it", "[plant][brake]") {
    const Hold h = Stand(/*braking=*/0.02, /*throttle=*/0.5);
    INFO("moved " << h.moved << " m");
    CHECK(h.moved > 1.0);
}
