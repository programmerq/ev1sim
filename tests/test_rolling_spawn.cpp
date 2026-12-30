// A car spawned rolling is a car already at speed, not one being launched.
//
// WHY THIS TEST EXISTS
// --------------------
// spawn.speed_mps lets a VAT case that is about braking or cruising start at
// its test speed instead of spending ~15 s of sim time accelerating there.
// That is only honest if the plant really starts at speed: chassis moving AND
// every wheel already spinning to match, so the first second is a coast, not a
// skid (wheels at rest under a moving car) or a launch (car at rest).
//
// The app settles the car on its tyres first (SettleAtRest) and then sets it
// rolling (StartRolling), and the second case checks why: on a road that is
// ice under one side and asphalt under the other, a car dropped at speed yaws
// off its line from the landing alone.

#include <catch2/catch_test_macros.hpp>

#include "EV1Vehicle.h"

#include "chrono/core/ChGlobal.h"
#include "chrono_vehicle/ChVehicleModelData.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_vehicle/wheeled_vehicle/ChTire.h"

#include <algorithm>
#include <cmath>
#include <utility>

using namespace chrono;
using namespace chrono::vehicle;

namespace {

constexpr double kStep = 1e-3;          // the app's step
constexpr double kTireRadius = 0.2915;  // EV1_TMeasyTire.json "Unloaded Radius [m]"
constexpr double kSpawnSpeed = 30.0;    // [m/s] the ABS high-mu entry speed
constexpr double kSettle = 1.0;         // [s] past the landing
constexpr double kEnd = 2.0;            // [s]

}  // namespace

TEST_CASE("Rolling spawn: the car starts at speed with its wheels already turning",
          "[plant][spawn]") {
    SetChronoDataPath(CHRONO_DATA_DIR);
    vehicle::SetDataPath(EV1SIM_VEHICLE_DATA_DIR);

    auto ev1 = ev1sim::BuildEV1Vehicle(ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT),
                                       kStep);
    ev1sim::StartRolling(*ev1, kSpawnSpeed);

    // Every wheel is spun up at creation, before the first step.
    for (int a = 0; a < 2; ++a)
        for (auto side : {LEFT, RIGHT}) {
            const double omega = ev1->GetSpindleOmega(a, side);
            INFO("axle " << a << " side " << side << " omega at t=0 = " << omega);
            CHECK(std::abs(std::abs(omega) * kTireRadius - kSpawnSpeed) < 0.05 * kSpawnSpeed);
        }

    RigidTerrain terrain(ev1->GetSystem());
    auto mat = chrono_types::make_shared<ChContactMaterialSMC>();
    mat->SetFriction(0.9f);
    mat->SetRestitution(0.01f);
    terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(200, 0, 0), QUNIT), 600.0, 100.0);
    terrain.Initialize();

    DriverInputs in{};  // coasting: no throttle, no brake
    double max_slip = 0.0;
    double speed_at_settle = 0.0;
    while (ev1->GetSystem()->GetChTime() < kEnd) {
        const double t = ev1->GetSystem()->GetChTime();
        terrain.Synchronize(t);
        ev1->Synchronize(t, in, terrain);
        terrain.Advance(kStep);
        ev1->Advance(kStep);
        if (t >= kSettle) {
            if (speed_at_settle == 0.0)
                speed_at_settle = ev1->GetSpeed();
            for (int a = 0; a < 2; ++a)
                for (auto side : {LEFT, RIGHT})
                    max_slip = std::max(max_slip, std::abs(
                        ev1->GetAxle(a)->GetWheel(side)->GetTire()->GetLongitudinalSlip()));
        }
    }

    INFO("speed at " << kSettle << " s = " << speed_at_settle
         << ", at " << kEnd << " s = " << ev1->GetSpeed());
    INFO("max |slip| after settle = " << max_slip);
    // Still at (nearly) the spawn speed: a coast loses well under 1 m/s here.
    CHECK(speed_at_settle > kSpawnSpeed - 1.0);
    CHECK(speed_at_settle <= kSpawnSpeed + 0.1);
    // And moving forward along +x, not skidding: free-rolling wheels.  The
    // slip is the tyre model's own, taken against its loaded rolling radius.
    // Omega times the unloaded radius reads 1-3 % "slip" on a free-rolling
    // wheel that swings with the tyre's deflection while the body is still
    // pitching from the drop, which says nothing about skidding.
    CHECK(ev1->GetChassis()->GetPos().x() > 0.9 * kSpawnSpeed * kEnd);
    CHECK(max_slip < 0.02);
}

namespace {

// Coast 2 s at 17.7 m/s along the seam between asphalt (left, mu 0.9) and
// ice (right, mu 0.08), hands off the wheel.  Returns the largest heading
// change on the way, in degrees.
double CoastOnSeam(bool settle_first) {
    SetChronoDataPath(CHRONO_DATA_DIR);
    vehicle::SetDataPath(EV1SIM_VEHICLE_DATA_DIR);
    auto ev1 = ev1sim::BuildEV1Vehicle(ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT), kStep);

    RigidTerrain terrain(ev1->GetSystem());
    for (const auto& [mu, y] : {std::pair{0.9f, 25.0}, std::pair{0.08f, -25.0}}) {
        auto mat = chrono_types::make_shared<ChContactMaterialSMC>();
        mat->SetFriction(mu);
        mat->SetRestitution(0.01f);
        terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(50, y, 0), QUNIT), 200.0, 50.0);
    }
    terrain.Initialize();

    if (settle_first) REQUIRE(ev1sim::SettleAtRest(*ev1, terrain, kStep) > 0.0);
    ev1sim::StartRolling(*ev1, 17.7);

    double max_yaw = 0.0;
    const DriverInputs in{};
    while (ev1->GetSystem()->GetChTime() < 2.0) {
        const double t = ev1->GetSystem()->GetChTime();
        terrain.Synchronize(t);
        ev1->Synchronize(t, in, terrain);
        terrain.Advance(kStep);
        ev1->Advance(kStep);
        max_yaw = std::max(max_yaw, std::abs(ev1->GetRot().GetCardanAnglesZYX().x()));
    }
    return max_yaw * CH_RAD_TO_DEG;
}

}  // namespace

TEST_CASE("Rolling spawn: settled first, the car runs straight on a split surface",
          "[plant][spawn]") {
    const double settled = CoastOnSeam(true);
    const double dropped = CoastOnSeam(false);
    INFO("largest heading change: settled first " << settled << " deg, dropped "
         << dropped << " deg");
    CHECK(settled < 0.5);
    CHECK(dropped > 1.5);
}
