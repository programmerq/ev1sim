#include "EV1Vehicle.h"

#include "Aerodynamics.h"
#include "EV1DriveMotor.h"
#include "EV1TMeasyTire.h"

#include "chrono/functions/ChFunction.h"
#include "chrono/physics/ChLinkLockLinActuator.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChShaft.h"
#include "chrono_vehicle/ChDriver.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/ChTransmission.h"
#include "chrono_vehicle/ChVehicleModelData.h"
#include "chrono_vehicle/utils/ChUtilsJSON.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace chrono;
using namespace chrono::vehicle;

namespace ev1sim {

namespace {

// The open-differential driveline's two shafts and the ratio between them.
struct DrivelineShafts {
    std::shared_ptr<ChShaft> driveshaft;
    std::shared_ptr<ChShaft> differential_box;
    double conical_ratio;
};

// The two shafts private to ChShaftsDriveline2WD, found among the system's
// shafts (the suspensions' axle shafts excluded) by the inertias the driveline
// JSON gives them; a JSON that made them indistinguishable fails loudly.
DrivelineShafts FindDrivelineShafts(WheeledVehicle& ev1, const std::string& driveline_json) {
    std::vector<ChShaft*> axle_shafts;
    for (auto& axle : ev1.GetAxles())
        for (auto side : {LEFT, RIGHT})
            axle_shafts.push_back(axle->m_suspension->GetAxle(side).get());

    std::ifstream f(driveline_json);
    const auto j = nlohmann::json::parse(f, nullptr, true, true);
    const double j_drive = j.at("Shaft Inertia").at("Driveshaft").get<double>();
    const double j_diff  = j.at("Shaft Inertia").at("Differential Box").get<double>();
    DrivelineShafts d{nullptr, nullptr, j.at("Gear Ratio").at("Conical Gear").get<double>()};
    if (j_drive == j_diff)
        throw std::runtime_error("driveline: driveshaft and differential box share an "
                                 "inertia in " + driveline_json +
                                 "; cannot tell them apart");

    int found = 0;
    for (auto& shaft : ev1.GetSystem()->GetShafts()) {
        if (std::find(axle_shafts.begin(), axle_shafts.end(), shaft.get()) != axle_shafts.end())
            continue;
        if (shaft->GetInertia() == j_drive) {
            d.driveshaft = shaft;
            ++found;
        } else if (shaft->GetInertia() == j_diff) {
            d.differential_box = shaft;
            ++found;
        }
    }
    if (found != 2)
        throw std::runtime_error("driveline: expected the driveshaft and differential box "
                                 "among the system's shafts, matched " +
                                 std::to_string(found));
    return d;
}

// The force that holds the rack where the steering wheel asks for it: a spring
// on how far the rack is from there (the torsion bar and column), the power
// assist that the torsion bar's twist calls up, and a damper on the rack's own
// speed.  The assist grows with the square of the spring's force, equals it at
// `assist_equal_n` and stops at the pump's relief pressure.
class RackHoldForce : public ChLinkTSDA::ForceFunctor {
public:
    RackHoldForce(std::shared_ptr<ChFunction> asked, double stiffness, double damping,
                  double assist_equal_n, double assist_limit_n)
        : m_asked(std::move(asked)), m_k(stiffness), m_c(damping),
          m_assist_equal_n(assist_equal_n), m_assist_limit_n(assist_limit_n) {}
    double evaluate(double time, double rest_length, double length, double vel,
                    const ChLinkTSDA&) override {
        const double off = length - rest_length - m_asked->GetVal(time);
        const double column = -m_k * off;
        const double assist =
            std::copysign(std::min(column * column / m_assist_equal_n, m_assist_limit_n), column);
        return column + assist - m_c * vel;
    }

private:
    std::shared_ptr<ChFunction> m_asked;  // the rack travel the steering input asks for
    double m_k;
    double m_c;
    double m_assist_equal_n;
    double m_assist_limit_n;
};

// Chrono's rack is driven by a rigid actuator: no road load can move it.  Hold
// it with the rack file's "Flex" spring, assist and damper instead.  The actuator is
// switched off but stays in place, because Chrono writes the steering input
// into its function every step and the spring reads it back from there.
void AddSteeringFlex(WheeledVehicle& ev1, const std::string& steering_json) {
    std::ifstream f(steering_json);
    const auto j = nlohmann::json::parse(f, nullptr, true, true);
    const auto& flex = j.at("Flex");
    const std::string name = j.at("Name").get<std::string>();
    auto* sys = ev1.GetSystem();
    auto actuator = std::dynamic_pointer_cast<ChLinkLockLinActuator>(
        sys->SearchLink(name + "_actuator"));
    auto rack = ev1.GetSteering(0)->GetSteeringLink();
    if (!actuator)
        throw std::runtime_error("steering: no rack actuator named " + name + "_actuator");

    // Chrono moves the rack toward -Y for a positive (left) input, so the
    // spring stands on the +Y side and lengthens with it.  The reach keeps its
    // ends apart at any rack travel.
    constexpr double kReachM = 2.0;
    const ChVector3d on_rack = rack->GetPos();
    const ChVector3d on_body = on_rack + rack->GetRot().GetAxisY() * kReachM;
    auto spring = chrono_types::make_shared<ChLinkTSDA>();
    spring->SetName(name + "_flex");
    spring->Initialize(ev1.GetChassisBody(), rack, false, on_body, on_rack);
    spring->SetRestLength(kReachM);
    spring->RegisterForceFunctor(chrono_types::make_shared<RackHoldForce>(
        actuator->GetActuatorFunction(), flex.at("Stiffness").get<double>(),
        flex.at("Damping").get<double>(), flex.at("Assist Equal Force").get<double>(),
        flex.at("Assist Limit").get<double>()));
    sys->AddLink(spring);
    actuator->SetDisabled(true);
}

}  // namespace

std::unique_ptr<WheeledVehicle> BuildEV1Vehicle(const ChCoordsys<>& pose,
                                                double step_size_s) {
    const std::string vehicle_json = GetDataFile("ev1/vehicle/EV1_Vehicle.json");
    const std::string engine_json  = GetDataFile("ev1/powertrain/EV1_EngineSimpleMap.json");
    const std::string trans_json   = GetDataFile("ev1/powertrain/EV1_AutomaticTransmissionSimpleMap.json");
    const std::string tire_json    = GetDataFile("ev1/tire/EV1_TMeasyTire.json");
    const std::string driveline_json = GetDataFile("ev1/driveline/EV1_Driveline2WD.json");

    // Create the vehicle from JSON (without powertrain/tires — attached below).
    auto ev1 = std::make_unique<WheeledVehicle>(vehicle_json, ChContactMethod::SMC, false, false);
    ev1->SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    ev1->Initialize(pose);
    AddSteeringFlex(*ev1, GetDataFile("ev1/steering/EV1_RackPinion.json"));

    // --- Body aerodynamics (Round 4) -------------------------------------
    // The EV1's signature 0.19 Cd was previously lumped into tire dissipation;
    // apply it explicitly to the chassis instead.  ChChassis::SetAerodynamicDrag
    // applies F = 0.5·rho·Cd·A·v² at the COM opposing chassis velocity each
    // Synchronize.  The constants (and the matching formula the unit tests pin)
    // live in Aerodynamics.h.  NOTE: now that drag is no longer baked into the
    // tire model, tire rolling/slip dissipation may want a small downward
    // recalibration to keep top speed / coastdown honest.
    ev1->GetChassis()->SetAerodynamicDrag(Aerodynamics::kEV1DragCoefficient,
                                          Aerodynamics::kEV1FrontalAreaM2,
                                          Aerodynamics::kAirDensityIsaSeaLevel);

    // Powertrain: engine + single-speed transmission.
    auto engine       = chrono_types::make_shared<EV1DriveMotor>(engine_json);
    auto transmission = ReadTransmissionJSON(trans_json);
    ev1->InitializePowertrain(
        chrono_types::make_shared<ChPowertrainAssembly>(engine, transmission));

    // Tires on all wheels: TMeasy plus first-order longitudinal tire dynamics
    // (EV1TMeasyTire.h says why the plain Chrono 9 TMeasy rings at 1 ms).
    for (auto& axle : ev1->GetAxles()) {
        for (auto& wheel : axle->GetWheels()) {
            auto tire = ReadEV1TireJSON(tire_json);
            ev1->InitializeTire(tire, wheel, VisualizationType::MESH);
            tire->SetStepsize(step_size_s);
        }
    }

    return ev1;
}

// Chrono 9's WheeledVehicle::Initialize(pose, fwd_vel) moves the chassis body
// only: the other bodies and every wheel and shaft start at rest, so the first
// constraint solve and a four-wheel skid take ~5 of 30 m/s off the car.  Hence
// every moving body gets the forward velocity here, and the spin follows the
// sign conventions of a normal forward launch of this build:
//   spindle body:    +w about its local y (the axle)
//   axle shafts:     -w (each suspension's ChShaft, both axles)
//   differential box:-w (open differential, both driven axles at -w)
//   driveshaft:      +w / conical ratio (motor side of the 10.95:1 reduction)
void StartRolling(WheeledVehicle& ev1, double fwd_speed_mps) {
    const double w =
        fwd_speed_mps / ev1.GetAxle(0)->GetWheel(LEFT)->GetTire()->GetRadius();

    const ChVector3d fwd = ev1.GetChassisBody()->GetRot().GetAxisX() * fwd_speed_mps;
    for (auto& body : ev1.GetSystem()->GetBodies())
        if (!body->IsFixed())
            body->SetPosDt(fwd);

    for (auto& axle : ev1.GetAxles())
        for (auto side : {LEFT, RIGHT}) {
            axle->m_suspension->GetSpindle(side)->SetAngVelLocal(ChVector3d(0, w, 0));
            axle->m_suspension->GetAxle(side)->SetPosDt(-w);
        }

    const DrivelineShafts d =
        FindDrivelineShafts(ev1, GetDataFile("ev1/driveline/EV1_Driveline2WD.json"));
    d.driveshaft->SetPosDt(w / d.conical_ratio);
    d.differential_box->SetPosDt(-w);
}

std::shared_ptr<ChShaft> ParkPawlCarrier(WheeledVehicle& ev1) {
    return FindDrivelineShafts(ev1, GetDataFile("ev1/driveline/EV1_Driveline2WD.json"))
        .differential_box;
}

void SetParkPawlEngaged(ChShaft& carrier, bool engaged) {
    if (engaged == carrier.IsFixed()) return;
    if (engaged) {
        carrier.SetPosDt(0.0);
        carrier.SetPosDt2(0.0);
    }
    carrier.SetFixed(engaged);
}

void SetMotorDirection(ChWheeledVehicle& vehicle, MotorDirection dir) {
    auto transmission =
        std::dynamic_pointer_cast<ChAutomaticTransmission>(vehicle.GetTransmission());
    if (!transmission) return;
    const auto mode = dir == MotorDirection::kReverse
                          ? ChAutomaticTransmission::DriveMode::REVERSE
                          : ChAutomaticTransmission::DriveMode::FORWARD;
    if (transmission->GetDriveMode() != mode) transmission->SetDriveMode(mode);
}

EV1DriveMotor* DriveMotor(ChWheeledVehicle& vehicle) {
    return dynamic_cast<EV1DriveMotor*>(vehicle.GetEngine().get());
}

void SetCoastDrag(ChWheeledVehicle& vehicle, std::optional<double> drag_nm) {
    auto* motor = DriveMotor(vehicle);
    if (!motor) return;
    if (!drag_nm) {
        motor->ClearCoastTorque();
        return;
    }
    // The motor's own frame: in reverse its positive torque drives the car
    // backward (SetMotorDirection), so its rotation sign flips with the gear.
    double omega = SignedMotorShaftSpeed(vehicle);
    const auto transmission =
        std::dynamic_pointer_cast<ChAutomaticTransmission>(vehicle.GetTransmission());
    if (transmission &&
        transmission->GetDriveMode() == ChAutomaticTransmission::DriveMode::REVERSE)
        omega = -omega;
    const double drag = std::max(0.0, *drag_nm);
    motor->SetCoastTorque(std::abs(omega) < kCoastDragDeadbandRadS
                              ? 0.0
                              : -std::copysign(drag, omega));
}

double SignedMotorShaftSpeed(const ChWheeledVehicle& vehicle) {
    const auto transmission = vehicle.GetTransmission();
    const auto driveline    = vehicle.GetDriveline();
    if (!transmission || !driveline) return 0.0;
    return std::copysign(std::abs(transmission->GetOutputMotorshaftSpeed()),
                         driveline->GetOutputDriveshaftSpeed());
}

namespace {

// Kinetic energy of every moving part, in the units the peak test needs:
// translational m|v|^2 plus |w|^2 per body, and w^2 per shaft.
double MotionEnergy(ChSystem& sys) {
    double e = 0.0;
    for (const auto& b : sys.GetBodies()) {
        if (b->IsFixed()) continue;
        e += b->GetMass() * b->GetPosDt().Length2() + b->GetAngVelLocal().Length2();
    }
    for (const auto& sh : sys.GetShafts()) e += sh->GetPosDt() * sh->GetPosDt();
    return e;
}

void StopEverything(ChSystem& sys) {
    for (const auto& b : sys.GetBodies()) {
        if (b->IsFixed()) continue;
        b->SetPosDt(ChVector3d(0, 0, 0));
        b->SetAngVelLocal(ChVector3d(0, 0, 0));
        b->SetPosDt2(ChVector3d(0, 0, 0));
        b->SetAngAccLocal(ChVector3d(0, 0, 0));
    }
    for (const auto& sh : sys.GetShafts()) {
        sh->SetPosDt(0.0);
        sh->SetPosDt2(0.0);
    }
}

// The same ground with next to no grip.  A car dropping onto grippy tyres
// spreads them sideways as the arms swing, and the grip holds that spread:
// over 2 kN per front wheel, which props the body up and, through the toe
// angle, creeps the car forward.
class SlickGround : public ChTerrain {
  public:
    explicit SlickGround(const ChTerrain& ground) : m_ground(ground) {}
    double GetHeight(const ChVector3d& loc) const override { return m_ground.GetHeight(loc); }
    ChVector3d GetNormal(const ChVector3d& loc) const override { return m_ground.GetNormal(loc); }
    float GetCoefficientFriction(const ChVector3d&) const override { return 0.0f; }
    void GetProperties(const ChVector3d& loc, double& height, ChVector3d& normal,
                       float& friction) const override {
        m_ground.GetProperties(loc, height, normal, friction);
        friction = 0.0f;
    }

  private:
    const ChTerrain& m_ground;
};

}  // namespace

double SettleAtRest(ChWheeledVehicle& vehicle, ChTerrain& terrain,
                    double step_size_s) {
    // Kinetic damping: let the car fall and spring freely, and each time the
    // motion energy passes a peak, stop every part where it is.  Each stop
    // lands nearer the rest pose, so the swings shrink to nothing in a few
    // cycles.  The car is never braked or pushed, and its tyres stand on slick
    // ground (Chrono's tyre model floors its grip at 0.1), so it ends where it
    // would sit with little wound up.
    ChSystem& sys = *vehicle.GetSystem();
    const DriverInputs coast{};
    const SlickGround slick(terrain);
    double prev = 0.0;
    bool rising = false;
    double quiet_since = 0.0;
    double settled_at = -1.0;
    while (sys.GetChTime() < kSettleMaxS) {
        const double t = sys.GetChTime();
        terrain.Synchronize(t);
        vehicle.Synchronize(t, coast, slick);
        terrain.Advance(step_size_s);
        vehicle.Advance(step_size_s);

        const double e = MotionEnergy(sys);
        if (e < prev && rising) {
            StopEverything(sys);
            prev = 0.0;
            rising = false;
            continue;
        }
        rising = e > prev;
        prev = e;

        const auto chassis = vehicle.GetChassisBody();
        const bool still =
            std::abs(vehicle.GetSpeed()) < kSettleSpeedMps &&
            std::abs(chassis->GetPosDt().z()) < kSettleSpeedMps &&
            std::abs(chassis->GetAngVelLocal().y()) < kSettlePitchRadS;
        if (!still) {
            quiet_since = sys.GetChTime();
        } else if (sys.GetChTime() - quiet_since >= kSettleHoldS) {
            settled_at = sys.GetChTime();
            break;
        }
    }
    StopEverything(sys);
    sys.SetChTime(0.0);
    return settled_at;
}

}  // namespace ev1sim
