// How high the whole car's mass centre sits, and how hard the car is to roll,
// pitch and turn, measured on the plant.
//
// No EV1 manual prints either, so the estimates are held to what measured cars
// do.  Sum every body in the assembled vehicle (chassis, wheels, tires,
// suspension, axle, steering), settled on its springs, and compare with the
// fits to 18 measured battery-electric cars in World Electric Vehicle Journal
// 2024, 15(6), 266.  Figure 2: the mass centre is 0.329 of the roof height
// above the road, within 20 mm on 70 % of those cars.  Equations (1)-(3) and
// Table 8, about the mass centre:
//     Jxx = 0.719 m (w^2 + h^2) / 12
//     Jyy = 0.743 m (l^2 + h^2) / 12
//     Jzz = 0.769 m (l^2 + w^2) / 12
// whose largest error on those cars was below 15 %.  Length, width, height and
// curb weight are the EV1 chassis manual's, printed page 62.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "EV1Vehicle.h"

#include "chrono/core/ChGlobal.h"
#include "chrono_vehicle/ChVehicleModelData.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"

using namespace chrono;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

TEST_CASE("Mass: centre height and moments of inertia are those of measured electric cars",
          "[plant][mass]") {
    SetChronoDataPath(CHRONO_DATA_DIR);
    vehicle::SetDataPath(EV1SIM_VEHICLE_DATA_DIR);
    constexpr double kStep = 1e-3;
    auto ev1 = ev1sim::BuildEV1Vehicle(ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT), kStep);
    vehicle::RigidTerrain terrain(ev1->GetSystem());
    auto mat = chrono_types::make_shared<ChContactMaterialSMC>();
    mat->SetFriction(0.9f);
    terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), 50.0, 20.0);
    terrain.Initialize();
    REQUIRE(ev1sim::SettleAtRest(*ev1, terrain, kStep) > 0.0);

    double m = 0.0;
    ChVector3d com(0, 0, 0);
    for (const auto& b : ev1->GetSystem()->GetBodies()) {
        if (b->IsFixed()) continue;
        m += b->GetMass();
        com += b->GetPos() * b->GetMass();
    }
    com /= m;
    ChVector3d j(0, 0, 0);
    for (const auto& b : ev1->GetSystem()->GetBodies()) {
        if (b->IsFixed()) continue;
        const ChMatrix33<> own = b->GetRotMat() * b->GetInertia() * b->GetRotMat().transpose();
        const ChVector3d d = b->GetPos() - com;
        j.x() += own(0, 0) + b->GetMass() * (d.y() * d.y() + d.z() * d.z());
        j.y() += own(1, 1) + b->GetMass() * (d.x() * d.x() + d.z() * d.z());
        j.z() += own(2, 2) + b->GetMass() * (d.x() * d.x() + d.y() * d.y());
    }

    constexpr double kCurb = 1350.0, kL = 4.309, kW = 1.766, kH = 1.281;
    const ChVector3d fit(0.719 * kCurb * (kW * kW + kH * kH) / 12.0,
                         0.743 * kCurb * (kL * kL + kH * kH) / 12.0,
                         0.769 * kCurb * (kL * kL + kW * kW) / 12.0);
    INFO("mass " << m << " kg, centre " << com << "; roll/pitch/turn " << j << " kg m^2, fit " << fit);
    CHECK_THAT(m, WithinRel(kCurb, 0.01));
    CHECK_THAT(com.z(), WithinAbs(0.329 * kH, 0.020));
    CHECK_THAT(j.x(), WithinRel(fit.x(), 0.15));
    CHECK_THAT(j.y(), WithinRel(fit.y(), 0.15));
    CHECK_THAT(j.z(), WithinRel(fit.z(), 0.15));
}
