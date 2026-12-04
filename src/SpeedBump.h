#pragma once
// A speed bump across the road: a raised mound with a smooth (1 - cos) profile
// along the direction of travel, flat across it. Built as a triangle mesh so
// Chrono's RigidTerrain can carry it as one more patch on top of a flat level
// (level JSON patch "type": "bump"; VehicleWorld::CreateTerrain).
//
// Pure geometry, no Chrono: the profile and the OBJ it writes are unit-tested
// in tests/test_speed_bump.cpp; tests/test_speed_bump_ride.cpp drives the EV1
// plant over one.

#include <string>

namespace ev1sim {

struct SpeedBumpSpec {
    double x_start  = 0.0;   // [m] where the rise begins, along +X
    double y_center = 0.0;   // [m] centre of the bump across the road
    double length   = 0.6;   // [m] along the direction of travel
    double width    = 10.0;  // [m] across the road
    double height   = 0.076; // [m] at the crest
    int    segments = 24;    // facets along the profile
};

// Height of the bump's surface above the road at `x` (0 off the bump).
double SpeedBumpHeightAt(const SpeedBumpSpec& b, double x);

// Writes the bump's top surface as a Wavefront OBJ in world coordinates,
// normals up. The profile meets the road at both ends, so it needs no walls.
// False if the file cannot be written or the spec is degenerate.
bool WriteSpeedBumpObj(const SpeedBumpSpec& b, const std::string& path);

}  // namespace ev1sim
