// What the road wheels do under a steering input and under a road load,
// measured on the plant: the whole car settled on a surface with no grip, so
// nothing but the test turns the wheels.
//
// With the steering wheel held still, a torque on the two front wheels turns
// them by the give of the steering.  A measured car with a hydraulic rack
// twists 1 degree at the steering wheel per 1.18 Nm of the driver's own effort,
// and its assist adds as much again at 3 Nm (source: the rack file's "Flex").

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <cmath>

#include "EV1Vehicle.h"
#include "SteeringRack.h"

#include "chrono/core/ChGlobal.h"
#include "chrono_vehicle/ChDriver.h"
#include "chrono_vehicle/ChVehicleModelData.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"

using namespace chrono;
using namespace chrono::vehicle;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

TEST_CASE("Steering: the wheels follow the input and give under road load",
          "[plant][steering]") {
    SetChronoDataPath(CHRONO_DATA_DIR);
    vehicle::SetDataPath(EV1SIM_VEHICLE_DATA_DIR);
    constexpr double kStep = 1e-3;
    auto ev1 = ev1sim::BuildEV1Vehicle(ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT), kStep);
    RigidTerrain terrain(ev1->GetSystem());
    auto mat = chrono_types::make_shared<ChContactMaterialSMC>();
    mat->SetFriction(0.0f);
    terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), 50.0, 20.0);
    terrain.Initialize();
    REQUIRE(ev1sim::SettleAtRest(*ev1, terrain, kStep) > 0.0);

    auto front = ev1->GetAxle(0)->m_suspension;
    // Mean road-wheel angle from the body's own heading, degrees, positive left.
    auto wheels_deg = [&] {
        double sum = 0.0;
        for (auto side : {LEFT, RIGHT}) {
            const ChVector3d axle = ev1->GetChassisBody()->TransformDirectionParentToLocal(
                front->GetSpindle(side)->GetRot().GetAxisY());
            sum += std::atan2(-axle.x(), axle.y());
        }
        return 0.5 * sum * 180.0 / CH_PI;
    };
    // Hold the steering input and a torque on each front wheel until still.
    auto hold = [&](double steering, double torque_nm) {
        DriverInputs in{};
        in.m_steering = steering;
        for (int i = 0; i < 1500; ++i) {
            const double t = ev1->GetSystem()->GetChTime();
            for (auto side : {LEFT, RIGHT})
                front->GetSpindle(side)->EmptyAccumulators();
            terrain.Synchronize(t);
            ev1->Synchronize(t, in, terrain);  // adds the tyre loads
            for (auto side : {LEFT, RIGHT})
                front->GetSpindle(side)->AccumulateTorque(ChVector3d(0, 0, torque_nm), false);
            terrain.Advance(kStep);
            ev1->Advance(kStep);
        }
        return wheels_deg();
    };

    const double straight = hold(0.0, 0.0);
    CHECK_THAT(straight, WithinAbs(0.0, 0.05));
    CHECK_THAT((hold(0.1, 0.0) - straight) / 0.1,
               WithinRel(ev1sim::kRoadWheelDegPerSteeringUnit, 0.02));

    constexpr double kTorqueNm = 100.0;
    const double left = hold(0.0, kTorqueNm) - straight;
    const double right = hold(0.0, -kTorqueNm) - straight;
    // What the turn says the driver's hands hold, and with the assist that
    // effort calls up, the torque on the road wheels.
    const double hands_nm = 1.18 * 0.5 * (left - right) * ev1sim::kOverallSteeringRatio;
    const double held_nm = hands_nm * (1.0 + hands_nm / 3.0) * ev1sim::kOverallSteeringRatio;
    INFO("left " << left << " deg, right " << right << " deg, hands " << hands_nm << " Nm");
    CHECK(left > 0.0);
    CHECK(right < 0.0);
    CHECK_THAT(held_nm, WithinRel(2.0 * kTorqueNm, 0.10));
}
