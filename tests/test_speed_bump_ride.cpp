// Driving the EV1 plant over a speed bump shakes the body.
//
// The vertical body acceleration ev1sim publishes (4114, the shake the pack and
// the connectors feel) comes from this: the chassis' acceleration in its own
// frame, z up, gravity excluded.  On a level road it stays near zero; over the
// bump the wheels are thrown up and the body follows through the suspension.
// The bump is a 6 in (152 mm), 0.6 m parking-lot bump taken at about 15 mph,
// loaded through the same mesh the app writes (src/SpeedBump.h).

#include <catch2/catch_test_macros.hpp>

#include "EV1Vehicle.h"
#include "SpeedBump.h"

#include "chrono/core/ChGlobal.h"
#include "chrono_vehicle/ChVehicleModelData.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"

#include <algorithm>
#include <cmath>
#include <filesystem>

using namespace chrono;
using namespace chrono::vehicle;

namespace {

constexpr double kStep = 1e-3;    // the app's step
constexpr double kSpeed = 6.7;    // [m/s] about 15 mph, coasting
constexpr double kBumpX = 30.0;   // [m] where the rise begins
constexpr double kEnd = 8.0;       // [s]
constexpr double kG = 9.807;

double BodyVerticalAccel(ChWheeledVehicle& v) {
    const ChVector3d a = v.GetChassisBody()->GetPosDt2();
    const ChMatrix33<> A(v.GetRot());
    return (A.transpose() * a).z();
}

}  // namespace

TEST_CASE("Speed bump: the body's vertical acceleration answers it, and only it",
          "[plant][bump]") {
    SetChronoDataPath(CHRONO_DATA_DIR);
    vehicle::SetDataPath(EV1SIM_VEHICLE_DATA_DIR);

    auto ev1 = ev1sim::BuildEV1Vehicle(ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT),
                                       kStep);
    ev1sim::StartRolling(*ev1, kSpeed);
    RigidTerrain terrain(ev1->GetSystem());
    auto mat = chrono_types::make_shared<ChContactMaterialSMC>();
    mat->SetFriction(0.9f);
    mat->SetRestitution(0.01f);
    terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(50, 0, 0), QUNIT), 200.0, 20.0);
    ev1sim::SpeedBumpSpec bump;
    bump.x_start = kBumpX;
    bump.height = 0.152;  // a 6 in parking-lot bump, 0.6 m long
    const auto obj = std::filesystem::temp_directory_path() / "ev1sim_test_bump_ride.obj";
    REQUIRE(ev1sim::WriteSpeedBumpObj(bump, obj.string()));
    terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), obj.string(), true, 0.0, false);
    terrain.Initialize();
    std::filesystem::remove(obj);

    DriverInputs in{};
    double peak_flat = 0.0, peak_bump = 0.0;
    double x_front_at_peak = 0.0;
    while (ev1->GetSystem()->GetChTime() < kEnd) {
        const double t = ev1->GetSystem()->GetChTime();
        terrain.Synchronize(t);
        ev1->Synchronize(t, in, terrain);
        terrain.Advance(kStep);
        ev1->Advance(kStep);
        const double az = std::abs(BodyVerticalAccel(*ev1));
        const double x_front = ev1->GetSpindlePos(0, LEFT).x();
        if (t > 3.0 && x_front < kBumpX - 1.0) peak_flat = std::max(peak_flat, az);
        if (x_front >= kBumpX - 0.5) {
            if (az > peak_bump) x_front_at_peak = x_front;
            peak_bump = std::max(peak_bump, az);
        }
    }
    INFO("peak |a_z| on the flat after landing = " << peak_flat / kG << " g");
    INFO("peak |a_z| from the bump on = " << peak_bump / kG << " g, front wheel at x = "
         << x_front_at_peak);
    CHECK(ev1->GetSpindlePos(1, LEFT).x() > kBumpX + bump.length);  // both axles crossed it
    CHECK(peak_flat < 0.05 * kG);
    CHECK(peak_bump > 0.5 * kG);  // over what a barely held contact holds (road_shock.h)
}
