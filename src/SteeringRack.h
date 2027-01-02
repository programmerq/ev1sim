#pragma once
// SteeringRack.h — the road-wheel steering command from the driver's hands and
// electricsim's PSCM steering gear.
//
// DriverCommand.steering (-1..1, positive left) asks the Chrono rack for a
// road-wheel angle through a fixed ratio; the rack file's "Flex" spring lets
// road load push the wheels off it. electricsim's PSCM host
// solves the hydraulic gear and publishes two chassis cells:
//   CHASSIS_PSCM_RACK_ASSIST_FORCE_N      (4206, float32 N, positive left)
//   CHASSIS_PSCM_STEERING_LINKAGE_INTACT  (4207, bit)
// The force is the hydraulic push nobody asked for (0 with a centred valve),
// so it adds to the driver's command: total rack force = the driver's steering
// input + the assist. With the linkage intact the extra force moves the wheels
// by force / stiffness against the road's self-aligning load; with the linkage
// lost the wheels no longer follow the handwheel and settle where the assist
// alone leaves them (centre, when it is zero).
//
// Until either cell is first seen the output is the driver's command exactly,
// through the fixed ratio.

#include <algorithm>
#include <cmath>
#include <optional>

namespace ev1sim {

// Road-wheel angle per unit of DriverCommand.steering, near centre, with no
// load on the wheels: what the front suspension makes of the rack's travel.
// tests/test_steering_flex.cpp holds the plant to it.
inline constexpr double kRoadWheelDegPerSteeringUnit = 26.6;
// Overall steering ratio, chassis manual p. 63: "16.38:1".
inline constexpr double kOverallSteeringRatio = 16.38;
// Steering-wheel rotation per unit of DriverCommand.steering.
inline constexpr double kHandwheelDegPerSteeringUnit =
    kRoadWheelDegPerSteeringUnit * kOverallSteeringRatio;

class SteeringRack {
public:
    // @inferred — the rack force per unit of DriverCommand.steering that the
    // road's self-aligning load and the driver's held hands resist: a highway
    // corner loads the rack ~800 N (electricsim kRackLoadHighwayN) at ~2 deg
    // of road wheel.
    static constexpr double kForcePerUnitSteeringN =
        800.0 / 2.0 * kRoadWheelDegPerSteeringUnit;
    // @inferred — the rack's settling time constant under a step of force:
    // tyre relaxation plus the car answering the turn, a few tenths of a second.
    static constexpr double kSettleTauS = 0.2;

    // `driver_steering` is the driver's command, `assist_force_n` and
    // `linkage_intact` the cells as last seen (nullopt = never written),
    // `dt_s` the time since the last call. Returns the road-wheel command.
    double Update(double driver_steering, std::optional<double> assist_force_n,
                  std::optional<bool> linkage_intact, double dt_s) {
        if (!assist_force_n && !linkage_intact) {
            m_last = driver_steering;
            return m_last;
        }
        const double push = assist_force_n.value_or(0.0) / kForcePerUnitSteeringN;
        const double alpha = dt_s > 0.0 ? 1.0 - std::exp(-dt_s / kSettleTauS) : 0.0;
        const bool intact = linkage_intact.value_or(true);
        if (intact) {
            m_offset += (push - m_offset) * alpha;
            m_free_engaged = false;
            m_last = std::clamp(driver_steering + m_offset, -1.0, 1.0);
        } else {
            if (!m_free_engaged) {
                m_free = m_last;  // the wheels start from where they were
                m_free_engaged = true;
            }
            m_free += (push - m_free) * alpha;
            m_last = std::clamp(m_free, -1.0, 1.0);
        }
        return m_last;
    }

private:
    double m_offset = 0.0;       // the assist's share, linkage intact
    double m_free = 0.0;         // the rack's own position, linkage lost
    bool   m_free_engaged = false;
    double m_last = 0.0;
};

}  // namespace ev1sim
