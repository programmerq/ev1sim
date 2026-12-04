#include "SpeedBump.h"

#include <cmath>
#include <fstream>

namespace ev1sim {

namespace {
constexpr double kTwoPi = 6.283185307179586;
}

double SpeedBumpHeightAt(const SpeedBumpSpec& b, double x) {
    if (b.length <= 0.0) return 0.0;
    const double u = (x - b.x_start) / b.length;
    if (u <= 0.0 || u >= 1.0) return 0.0;
    return 0.5 * b.height * (1.0 - std::cos(kTwoPi * u));
}

bool WriteSpeedBumpObj(const SpeedBumpSpec& b, const std::string& path) {
    if (b.length <= 0.0 || b.width <= 0.0 || b.height <= 0.0 || b.segments < 2) return false;
    std::ofstream f(path);
    if (!f) return false;
    const double y0 = b.y_center - 0.5 * b.width;
    const double y1 = b.y_center + 0.5 * b.width;
    // Vertices: one pair (left, right) per profile station, top surface.
    f << "# speed bump: length " << b.length << " m, height " << b.height << " m\n";
    for (int i = 0; i <= b.segments; ++i) {
        const double x = b.x_start + b.length * i / b.segments;
        const double z = SpeedBumpHeightAt(b, x);
        f << "v " << x << ' ' << y0 << ' ' << z << '\n';
        f << "v " << x << ' ' << y1 << ' ' << z << '\n';
    }
    // Faces, counter-clockwise seen from above so the normals point up.
    for (int i = 0; i < b.segments; ++i) {
        const int l0 = 2 * i + 1, r0 = l0 + 1, l1 = l0 + 2, r1 = l0 + 3;
        f << "f " << l0 << ' ' << l1 << ' ' << r1 << '\n';
        f << "f " << l0 << ' ' << r1 << ' ' << r0 << '\n';
    }
    return static_cast<bool>(f);
}

}  // namespace ev1sim
