#pragma once

#include "chrono/core/ChCoordsys.h"
#include "chrono/physics/ChShaft.h"
#include "chrono_vehicle/ChTerrain.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

#include <memory>
#include <optional>

namespace ev1sim {

/// Assemble the EV1 plant from its JSON tree: chassis/suspension/driveline,
/// body aerodynamics, the motor + single-speed powertrain, and the EV1 tire on
/// every wheel (tire step = step_size_s).  The one place the plant is put
/// together, so the sim app (VehicleWorld) and the plant tests run the same
/// car.  vehicle::SetDataPath() must already point at the EV1 data root.
/// The car is at rest; StartRolling sets it moving.
std::unique_ptr<chrono::vehicle::WheeledVehicle> BuildEV1Vehicle(
    const chrono::ChCoordsys<>& pose, double step_size_s);

/// Set the car rolling along its heading at fwd_speed_mps, with every wheel
/// and shaft already turning to match.  The car keeps its pose, so on a
/// settled car (SettleAtRest) the first contact is a coast on level springs.
void StartRolling(chrono::vehicle::WheeledVehicle& ev1, double fwd_speed_mps);

/// The drive unit's park pawl locks the final-drive gear (the differential
/// carrier) to the case.  This returns the carrier's shaft, which the pawl
/// fixes while engaged.  @design — a rigid pawl; the manual prints no rating.
std::shared_ptr<chrono::ChShaft> ParkPawlCarrier(chrono::vehicle::WheeledVehicle& ev1);

/// Drop the pawl in (engaged: the carrier stops and is held fixed) or lift it
/// out.  ParkPawlLatch (PhysicalWorld.h) decides which from the lever and the
/// car's speed.
void SetParkPawlEngaged(chrono::ChShaft& carrier, bool engaged);

/// Which way the drive motor turns its torque.  @source:manual propulsion
/// p250: "When shifted to reverse the motor torque direction is, counter
/// clockwise, causing the drive shafts to rotate in the reverse direction."
enum class MotorDirection { kForward, kReverse };

/// Point the motor's torque the way `dir` says.  The EV1 has no gearbox, so
/// this is the plant's only reversing element: Chrono's single-speed
/// transmission in its reverse gear (ratio -1).  No-op on a vehicle whose
/// transmission is not automatic.
void SetMotorDirection(chrono::vehicle::ChWheeledVehicle& vehicle, MotorDirection dir);

class EV1DriveMotor;

/// The vehicle's drive motor (EV1DriveMotor.h), or nullptr on a vehicle built
/// some other way.
EV1DriveMotor* DriveMotor(chrono::vehicle::ChWheeledVehicle& vehicle);

/// Below this shaft speed the coast drag is withheld: a regen drag opposes
/// rotation and cannot start a shaft turning.  The PIM's own drag is zero
/// below the p.209 regen cutoff (~996 rpm), far above this.
inline constexpr double kCoastDragDeadbandRadS = 1.0;

/// Give the PIM's coast-down drag (`drag_nm`, Nm at the shaft, >= 0) to the
/// drive motor as torque opposing the shaft's current rotation, or hand the
/// zero-pedal torque back to the motor map (nullopt).  Call once per step
/// before Synchronize.  No-op on a vehicle without an EV1DriveMotor.
void SetCoastDrag(chrono::vehicle::ChWheeledVehicle& vehicle,
                  std::optional<double> drag_nm);

/// The zero-pedal drag when no PIM owns it: the coast map (nullopt) with the
/// coast-down button on, else none (0 Nm).  @source:manual propulsion p57: with
/// the pedal released in D the car "will coast freely like an automatic
/// transmission in neutral"; coast down is the selected feature.
inline std::optional<double> CoastDragWithoutPim(bool coast_down_on) {
    if (coast_down_on) return std::nullopt;
    return 0.0;
}

/// Whether the PIM's published drag (`pim_drag_nm`, fresh or nullopt) owns the
/// zero-pedal torque.  It does whenever the PIM is feeding it, whoever moves
/// the pedal: the motor is the PIM's, and the regen it reports to the brake
/// controller as achieved is what the brake controller takes out of the front
/// friction (electricsim ev1/btcm/btcm_front_regen_blend.h), so a motor that
/// left it out would brake the car less than the electronics believe.  In
/// electronics mode the PIM's throttle command must also be fresh, so a
/// stale-command fallback to the local pedal hands the drag back too.
inline std::optional<double> PimCoastDrag(bool electronics_mode,
                                          bool throttle_bus_fresh,
                                          std::optional<float> pim_drag_nm) {
    if (!pim_drag_nm) return std::nullopt;
    if (electronics_mode && !throttle_bus_fresh) return std::nullopt;
    return static_cast<double>(*pim_drag_nm);
}

/// Motor shaft speed in rad/s, signed: positive turning the car forward,
/// negative turning it backward, whichever way the torque points.  The
/// magnitude is the transmission's output-motorshaft speed (unclamped, unlike
/// the engine's); the sign is the driveshaft's direction of rotation, which
/// Chrono's simple-map transmission discards (std::abs).
double SignedMotorShaftSpeed(const chrono::vehicle::ChWheeledVehicle& vehicle);

/// What SettleAtRest calls "at rest": chassis speed, vertical speed and pitch
/// rate all under these, held for kSettleHoldS.
inline constexpr double kSettleSpeedMps   = 0.002;
inline constexpr double kSettlePitchRadS  = 0.002;
inline constexpr double kSettleHoldS      = 0.2;
inline constexpr double kSettleMaxS       = 10.0;

/// Let a newly built car drop onto its tyres and stop moving before anything
/// watches it: step it, unbraked, until it is at rest (above), then
/// stop every part and put the system clock back to 0.  A car spawned above its ride
/// height otherwise lands and pitches fore-aft for ~2 s, turning the motor
/// shaft back and forth while the electronics are already reading it.
/// Returns the sim time the settle took, or a negative value when the car was
/// still moving at kSettleMaxS (the clock is reset either way).
double SettleAtRest(chrono::vehicle::ChWheeledVehicle& vehicle,
                    chrono::vehicle::ChTerrain& terrain, double step_size_s);

}  // namespace ev1sim
