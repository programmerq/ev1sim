// The speed bump's geometry (src/SpeedBump.h): its profile, and the mesh the
// terrain loads from it.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "SpeedBump.h"

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

using Catch::Matchers::WithinAbs;
using ev1sim::SpeedBumpSpec;

TEST_CASE("Speed bump: a smooth mound, flat road either side", "[SpeedBump]") {
    SpeedBumpSpec b;
    b.x_start = 10.0;
    b.length = 0.6;
    b.height = 0.076;
    CHECK(ev1sim::SpeedBumpHeightAt(b, 9.99) == 0.0);
    CHECK(ev1sim::SpeedBumpHeightAt(b, 10.0) == 0.0);
    CHECK_THAT(ev1sim::SpeedBumpHeightAt(b, 10.3), WithinAbs(0.076, 1e-12));
    CHECK_THAT(ev1sim::SpeedBumpHeightAt(b, 10.15), WithinAbs(0.038, 1e-12));
    CHECK(ev1sim::SpeedBumpHeightAt(b, 10.6) == 0.0);
}

TEST_CASE("Speed bump: the OBJ carries the profile, faces up", "[SpeedBump]") {
    SpeedBumpSpec b;
    b.x_start = 2.0;
    b.y_center = 1.0;
    b.length = 1.0;
    b.width = 4.0;
    b.height = 0.1;
    b.segments = 4;
    const auto path = std::filesystem::temp_directory_path() / "ev1sim_test_speed_bump.obj";
    REQUIRE(ev1sim::WriteSpeedBumpObj(b, path.string()));

    std::ifstream f(path);
    std::string line;
    int verts = 0, faces = 0;
    double top = 0.0, y_min = 1e9, y_max = -1e9;
    while (std::getline(f, line)) {
        std::istringstream in(line);
        std::string tag;
        in >> tag;
        if (tag == "v") {
            double x, y, z;
            in >> x >> y >> z;
            ++verts;
            top = std::max(top, z);
            y_min = std::min(y_min, y);
            y_max = std::max(y_max, y);
        } else if (tag == "f") {
            ++faces;
        }
    }
    f.close();
    std::filesystem::remove(path);
    CHECK(verts == 10);   // five stations, both edges
    CHECK(faces == 8);    // two triangles per facet
    CHECK_THAT(top, WithinAbs(0.1, 1e-9));
    CHECK_THAT(y_min, WithinAbs(-1.0, 1e-9));
    CHECK_THAT(y_max, WithinAbs(3.0, 1e-9));

    SpeedBumpSpec flat = b;
    flat.height = 0.0;
    CHECK_FALSE(ev1sim::WriteSpeedBumpObj(flat, path.string()));
}
