#include "VehicleWorld.h"
#include "EV1Vehicle.h"
#include "SlipRatio.h"
#include "SpeedBump.h"

#include "chrono/core/ChGlobal.h"
#include "chrono/core/ChRotation.h"
#include "chrono_vehicle/ChVehicleModelData.h"
#include "chrono_vehicle/ChSubsysDefs.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/utils/ChUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"
#include "chrono_models/vehicle/sedan/Sedan.h"
#include "chrono_models/vehicle/hmmwv/HMMWV.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <random>
#include <iostream>
#include <stdexcept>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

using namespace chrono;
using namespace chrono::vehicle;

// ---------------------------------------------------------------------------
// Construction
// ---------------------------------------------------------------------------

VehicleWorld::VehicleWorld(const Config& config_in) {
    // Mutable copy — the level file may override spawn position.
    Config config = config_in;

    // If a level file is specified, load it first (overrides spawn + terrain).
    // LoadLevelFile throws on open/parse failure — callers see a fatal exit
    // rather than a silent rigid-plane fallback that hides the mistake.
    const bool level_requested =
        config.terrain.type == "level" && !config.terrain.level_file.empty();
    if (level_requested) {
        LoadLevelFile(config.terrain.level_file, config);
        auto slash = config.terrain.level_file.find_last_of("/\\");
        auto dot   = config.terrain.level_file.find_last_of('.');
        auto start = (slash == std::string::npos) ? 0 : slash + 1;
        auto end   = (dot != std::string::npos && dot > start)
                         ? dot : config.terrain.level_file.size();
        m_terrain_label = "level: " + config.terrain.level_file.substr(start, end - start);
    } else {
        m_terrain_label = config.terrain.surface;
    }

    // Compute spawn pose.
    double yaw_rad = config.spawn.yaw_deg * M_PI / 180.0;
    m_spawn_pos = ChVector3d(config.spawn.x, config.spawn.y, config.spawn.z);
    m_spawn_rot = QuatFromAngleZ(yaw_rad);

    // Set Chrono data paths so vehicle JSON definitions and meshes are found.
    // Core assets (shaders, fonts) come from the Chrono install; vehicle assets
    // come from the build-tree root CMake assembles, which carries the EV1 tree
    // alongside symlinks to Chrono's stock vehicle models.  Both are read-only
    // to us — nothing writes into the Chrono install.
    SetChronoDataPath(CHRONO_DATA_DIR);
    vehicle::SetDataPath(EV1SIM_VEHICLE_DATA_DIR);

    // Build vehicle.
    if (config.vehicle_model == "ev1")
        CreateEV1(config);
    else if (config.vehicle_model == "hmmwv")
        CreateHMMWV(config);
    else
        CreateSedan(config);

    // Driver bridge.
    m_driver = std::make_unique<CommandDriver>(*m_vehicle);

    // Terrain.
    CreateTerrain(config);

    // The car lands and stops before sim time 0, so nothing that reads the
    // plant sees the drop.  A rolling spawn is settled the same way and then
    // set moving: dropped at speed, it lands unevenly where the grip differs
    // side to side and yaws before the driver has done anything.
    if (config.spawn.settle) {
        const double took = ev1sim::SettleAtRest(*m_vehicle, *m_terrain,
                                                 config.simulation.step_size_s);
        if (took >= 0.0) {
            std::cout << "[VehicleWorld] Settled at rest in " << took << " s\n";
            // Reset (R) puts the car back at ride height, not up in the air.
            m_spawn_pos.z() = m_vehicle->GetChassisBody()->GetPos().z();
        } else {
            std::cout << "[VehicleWorld] WARNING: still moving after "
                      << ev1sim::kSettleMaxS << " s of settling\n";
        }
    }
    if (m_ev1 && config.spawn.speed_mps != 0.0)
        ev1sim::StartRolling(*m_ev1, config.spawn.speed_mps);

    std::cout << "[VehicleWorld] Initialised: model=" << config.vehicle_model
              << "  terrain=" << config.terrain.type;
    if (config.terrain.type == "level")
        std::cout << "  level=" << config.terrain.level_file;
    else
        std::cout << "  surface=" << config.terrain.surface
                  << "  friction=" << config.terrain.friction;
    std::cout << "\n";
}

VehicleWorld::~VehicleWorld() = default;

// ---------------------------------------------------------------------------
// Vehicle creation helpers
// ---------------------------------------------------------------------------

void VehicleWorld::CreateEV1(const Config& cfg) {
    // Chassis, driveline, aero, powertrain and tires: one builder shared
    // with the plant tests (EV1Vehicle.cpp), so both run the same car.
    m_ev1 = ev1sim::BuildEV1Vehicle(ChCoordsys<>(m_spawn_pos, m_spawn_rot),
                                    cfg.simulation.step_size_s);

    m_vehicle = m_ev1.get();
    m_system  = m_ev1->GetSystem();
    m_park_pawl = ev1sim::ParkPawlCarrier(*m_ev1);

    m_vehicle->SetChassisVisualizationType(VisualizationType::MESH);
    m_vehicle->SetSuspensionVisualizationType(VisualizationType::PRIMITIVES);
    m_vehicle->SetSteeringVisualizationType(VisualizationType::PRIMITIVES);
    m_vehicle->SetWheelVisualizationType(VisualizationType::MESH);
    m_vehicle->SetTireVisualizationType(VisualizationType::MESH);

    // --- Debug: dump suspension geometry after init ---
    std::cout << "[EV1] Chassis init pos: ("
              << m_spawn_pos.x() << ", " << m_spawn_pos.y() << ", " << m_spawn_pos.z() << ")\n" << std::flush;

    for (int a = 0; a < static_cast<int>(m_vehicle->GetNumberAxles()); ++a) {
        auto posL = m_vehicle->GetSpindlePos(a, vehicle::LEFT);
        auto posR = m_vehicle->GetSpindlePos(a, vehicle::RIGHT);
        std::cout << "[EV1] Axle " << a << " spindle L: ("
                  << posL.x() << ", " << posL.y() << ", " << posL.z() << ")\n";
        std::cout << "[EV1] Axle " << a << " spindle R: ("
                  << posR.x() << ", " << posR.y() << ", " << posR.z() << ")\n";
    }

    // --- Debug: dump chassis visual model materials ---
    auto chassis_body = m_vehicle->GetChassisBody();
    if (auto vis_model = chassis_body->GetVisualModel()) {
        std::cout << "[EV1] Chassis visual model: " << vis_model->GetNumShapes() << " shape(s)\n";
        for (unsigned s = 0; s < vis_model->GetNumShapes(); ++s) {
            auto shape = vis_model->GetShape(s);
            std::cout << "[EV1]   Shape " << s << ": " << shape->GetNumMaterials()
                      << " material(s), type=" << typeid(*shape).name() << "\n";
        }
    }
    std::cout << std::flush;
}

void VehicleWorld::CreateSedan(const Config& cfg) {
    using namespace chrono::vehicle::sedan;

    m_sedan = std::make_unique<Sedan>();
    m_sedan->SetContactMethod(ChContactMethod::SMC);
    m_sedan->SetChassisFixed(false);
    m_sedan->SetInitPosition(ChCoordsys<>(m_spawn_pos, m_spawn_rot));
    m_sedan->SetTireType(TireModelType::TMEASY);
    m_sedan->SetTireStepSize(cfg.simulation.step_size_s);
    m_sedan->Initialize();

    m_vehicle = &m_sedan->GetVehicle();
    m_system  = m_sedan->GetSystem();

    m_vehicle->SetChassisVisualizationType(VisualizationType::MESH);
    m_vehicle->SetSuspensionVisualizationType(VisualizationType::PRIMITIVES);
    m_vehicle->SetSteeringVisualizationType(VisualizationType::PRIMITIVES);
    m_vehicle->SetWheelVisualizationType(VisualizationType::MESH);
    m_vehicle->SetTireVisualizationType(VisualizationType::MESH);
}

void VehicleWorld::CreateHMMWV(const Config& cfg) {
    using namespace chrono::vehicle::hmmwv;

    m_hmmwv = std::make_unique<HMMWV_Full>();
    m_hmmwv->SetContactMethod(ChContactMethod::SMC);
    m_hmmwv->SetChassisFixed(false);
    m_hmmwv->SetInitPosition(ChCoordsys<>(m_spawn_pos, m_spawn_rot));
    m_hmmwv->SetEngineType(EngineModelType::SHAFTS);
    m_hmmwv->SetTransmissionType(TransmissionModelType::AUTOMATIC_SHAFTS);
    m_hmmwv->SetDriveType(DrivelineTypeWV::AWD);
    m_hmmwv->SetTireType(TireModelType::TMEASY);
    m_hmmwv->SetTireStepSize(cfg.simulation.step_size_s);
    m_hmmwv->Initialize();

    m_vehicle = &m_hmmwv->GetVehicle();
    m_system  = m_hmmwv->GetSystem();

    m_vehicle->SetChassisVisualizationType(VisualizationType::MESH);
    m_vehicle->SetSuspensionVisualizationType(VisualizationType::PRIMITIVES);
    m_vehicle->SetSteeringVisualizationType(VisualizationType::PRIMITIVES);
    m_vehicle->SetWheelVisualizationType(VisualizationType::MESH);
    m_vehicle->SetTireVisualizationType(VisualizationType::MESH);
}

void VehicleWorld::CreateTerrain(const Config& cfg) {
    m_terrain = std::make_unique<RigidTerrain>(m_system);
    std::vector<std::string> bump_meshes;  // loaded into memory, removed once built

    if (cfg.terrain.type == "level" && !m_level_patches.empty()) {
        // ── Level terrain (mesh and/or flat plane patches) ──
        // Resolve asset paths relative to the level file's directory.
        std::string level_dir;
        auto slash = cfg.terrain.level_file.find_last_of("/\\");
        if (slash != std::string::npos)
            level_dir = cfg.terrain.level_file.substr(0, slash + 1);

        for (auto& lp : m_level_patches) {
            auto mat = chrono_types::make_shared<ChContactMaterialSMC>();
            mat->SetFriction(static_cast<float>(lp.friction));
            mat->SetRestitution(0.01f);

            std::shared_ptr<RigidTerrain::Patch> patch;
            if (lp.kind == LevelPatch::Kind::Bump) {
                // RigidTerrain takes a mesh only from a file: write the
                // bump's mesh to the temp directory and load it from there.
                const std::string obj =
                    (std::filesystem::temp_directory_path() /
                     ("ev1sim_bump_" + std::to_string(std::random_device{}()) + "_" +
                      std::to_string(&lp - &m_level_patches[0]) + ".obj"))
                        .string();
                if (!ev1sim::WriteSpeedBumpObj(lp.bump, obj))
                    throw std::runtime_error("cannot write the speed bump mesh to " + obj);
                bump_meshes.push_back(obj);
                std::cout << "[VehicleWorld] Loading patch: " << lp.surface
                          << "  bump x=" << lp.bump.x_start << ".."
                          << lp.bump.x_start + lp.bump.length
                          << "  height=" << lp.bump.height
                          << "  friction=" << lp.friction << "\n";
                patch = m_terrain->AddPatch(mat, ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT),
                                            obj, true, 0.0, true);
            } else if (lp.kind == LevelPatch::Kind::Plane) {
                std::cout << "[VehicleWorld] Loading patch: " << lp.surface
                          << "  plane center=(" << lp.center_x << ", "
                          << lp.center_y << ", " << lp.center_z << ")"
                          << "  size=(" << lp.size_l << " x " << lp.size_w << ")"
                          << "  friction=" << lp.friction << "\n";
                patch = m_terrain->AddPatch(
                    mat,
                    ChCoordsys<>(ChVector3d(lp.center_x, lp.center_y, lp.center_z), QUNIT),
                    lp.size_l, lp.size_w);
            } else {
                std::string mesh_path = level_dir + lp.mesh_file;
                std::cout << "[VehicleWorld] Loading patch: " << lp.surface
                          << "  mesh=" << mesh_path
                          << "  friction=" << lp.friction << "\n";
                patch = m_terrain->AddPatch(
                    mat,
                    ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT),
                    mesh_path,
                    true,   // connected mesh (better collision)
                    0.0,    // sweep sphere radius
                    true);  // visualization
            }

            // Apply texture if specified.  A "chrono:" prefix resolves via
            // the Chrono data directory (e.g. "chrono:textures/blue.png");
            // anything else is relative to the level JSON's directory.
            if (!lp.texture.empty()) {
                std::string tex_path;
                const std::string chrono_prefix = "chrono:";
                if (lp.texture.rfind(chrono_prefix, 0) == 0) {
                    tex_path = GetChronoDataFile(
                        lp.texture.substr(chrono_prefix.size()));
                } else {
                    tex_path = level_dir + lp.texture;
                }
                float scale = static_cast<float>(lp.texture_scale);
                patch->SetTexture(tex_path, scale, scale);
            }
        }
    } else {
        // ── Flat box terrain (original default) ──
        auto mat = chrono_types::make_shared<ChContactMaterialSMC>();
        mat->SetFriction(static_cast<float>(cfg.terrain.friction));
        mat->SetRestitution(0.01f);

        auto patch = m_terrain->AddPatch(
            mat,
            ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT),
            cfg.terrain.length_m,
            cfg.terrain.width_m);

        patch->SetTexture(GetDataFile("terrain/textures/tile4.jpg"), 200, 200);
    }

    m_terrain->Initialize();
    for (const auto& obj : bump_meshes) {
        std::error_code ec;
        std::filesystem::remove(obj, ec);
    }
}

// ---------------------------------------------------------------------------
// Level file loading
// ---------------------------------------------------------------------------

void VehicleWorld::LoadLevelFile(const std::string& level_file, Config& cfg) {
    std::ifstream f(level_file);
    if (!f.is_open()) {
        throw std::runtime_error(
            "Cannot open level file: " + level_file +
            " (check the path; --level also accepts a bare stem like "
            "'flat_ice_transition' that resolves to level/<stem>.json)");
    }

    nlohmann::json j;
    try {
        j = nlohmann::json::parse(f);
    } catch (const nlohmann::json::parse_error& e) {
        throw std::runtime_error(
            "Level JSON parse error in " + level_file + ": " + e.what());
    }

    // ── Spawn point (the level's default; a key the config set wins) ──
    if (j.contains("spawn")) {
        auto& sp = j["spawn"];
        if (sp.contains("x") && !cfg.spawn.has_x)           cfg.spawn.x       = sp["x"].get<double>();
        if (sp.contains("y") && !cfg.spawn.has_y)           cfg.spawn.y       = sp["y"].get<double>();
        if (sp.contains("z") && !cfg.spawn.has_z)           cfg.spawn.z       = sp["z"].get<double>();
        if (sp.contains("yaw_deg") && !cfg.spawn.has_yaw)   cfg.spawn.yaw_deg = sp["yaw_deg"].get<double>();
        std::cout << "[VehicleWorld] Level spawn: ("
                  << cfg.spawn.x << ", " << cfg.spawn.y << ", " << cfg.spawn.z
                  << ")  yaw=" << cfg.spawn.yaw_deg << " deg\n";
    }

    // ── Terrain patches ──
    if (j.contains("patches")) {
        for (auto& p : j["patches"]) {
            LevelPatch lp;
            lp.surface        = p.value("surface", "unknown");
            lp.friction       = p.value("friction", 0.9);
            lp.texture        = p.value("texture", "");
            lp.texture_scale  = p.value("texture_scale", 10.0);

            const std::string type = p.value("type", "mesh");
            if (type == "mesh") {
                lp.kind      = LevelPatch::Kind::Mesh;
                lp.mesh_file = p.value("mesh", "");
                if (lp.mesh_file.empty()) {
                    std::cerr << "[VehicleWorld] mesh patch missing 'mesh' field — skipped.\n";
                    continue;
                }
            } else if (type == "plane") {
                lp.kind = LevelPatch::Kind::Plane;
                if (!p.contains("size") || !p["size"].is_array() || p["size"].size() < 2) {
                    std::cerr << "[VehicleWorld] plane patch missing 'size': [L,W] — skipped.\n";
                    continue;
                }
                lp.size_l = p["size"][0].get<double>();
                lp.size_w = p["size"][1].get<double>();
                if (p.contains("center") && p["center"].is_array()) {
                    auto& c = p["center"];
                    if (c.size() >= 1) lp.center_x = c[0].get<double>();
                    if (c.size() >= 2) lp.center_y = c[1].get<double>();
                    if (c.size() >= 3) lp.center_z = c[2].get<double>();
                }
            } else if (type == "bump") {
                lp.kind = LevelPatch::Kind::Bump;
                lp.bump.x_start  = p.value("x_start", 0.0);
                lp.bump.y_center = p.value("y_center", 0.0);
                lp.bump.length   = p.value("length", lp.bump.length);
                lp.bump.width    = p.value("width", lp.bump.width);
                lp.bump.height   = p.value("height", lp.bump.height);
                if (lp.bump.length <= 0.0 || lp.bump.width <= 0.0 || lp.bump.height <= 0.0) {
                    std::cerr << "[VehicleWorld] bump patch needs positive length, width "
                                 "and height — skipped.\n";
                    continue;
                }
            } else {
                std::cerr << "[VehicleWorld] unknown patch type '" << type
                          << "' — skipped.\n";
                continue;
            }
            m_level_patches.push_back(std::move(lp));
        }
    }

    std::cout << "[VehicleWorld] Level loaded: " << m_level_patches.size()
              << " patches from " << level_file << "\n";
}

// ---------------------------------------------------------------------------
// Simulation stepping
// ---------------------------------------------------------------------------

void VehicleWorld::Synchronize(double time) {
    auto inputs = m_driver->GetInputs();
    m_driver->Synchronize(time);
    m_terrain->Synchronize(time);

    if (m_ev1) {
        m_ev1->Synchronize(time, inputs, *m_terrain);
    } else if (m_sedan) {
        m_sedan->Synchronize(time, inputs, *m_terrain);
    } else {
        m_hmmwv->Synchronize(time, inputs, *m_terrain);
    }

    // Override per-axle brakes with the actuated pressures/positions.
    // Must run after the vehicle Synchronize so we win over Chrono's
    // unified-m_braking pass (which we zeroed in driver Synchronize).
    m_driver->ApplyBrakes(time);
}

void VehicleWorld::SetParkPawl(bool engaged) {
    if (m_park_pawl) ev1sim::SetParkPawlEngaged(*m_park_pawl, engaged);
}

void VehicleWorld::ApplyFrontBrakePerWheel(double time, double brake_fl, double brake_fr) {
    if (static_cast<int>(m_vehicle->GetNumberAxles()) < 1) return;
    m_vehicle->GetBrake(0, vehicle::LEFT )->Synchronize(time, brake_fl);
    m_vehicle->GetBrake(0, vehicle::RIGHT)->Synchronize(time, brake_fr);
}

void VehicleWorld::ApplyRearBrakePerWheel(double time, double brake_rl, double brake_rr) {
    if (static_cast<int>(m_vehicle->GetNumberAxles()) < 2) return;
    m_vehicle->GetBrake(1, vehicle::LEFT )->Synchronize(time, brake_rl);
    m_vehicle->GetBrake(1, vehicle::RIGHT)->Synchronize(time, brake_rr);
}

void VehicleWorld::Advance(double step) {
    m_driver->Advance(step);
    m_terrain->Advance(step);

    if (m_ev1) {
        m_ev1->Advance(step);
    } else if (m_sedan) {
        m_sedan->Advance(step);
    } else {
        m_hmmwv->Advance(step);
    }
}

// ---------------------------------------------------------------------------
// Reset
// ---------------------------------------------------------------------------

void VehicleWorld::ResetVehicle() {
    // Teleport the entire vehicle (chassis + wheels + suspension + steering)
    // by computing the rigid transform from current pose to spawn pose and
    // applying it to every non-fixed body in the system.
    auto chassis = m_vehicle->GetChassisBody();
    ChVector3d    old_pos = chassis->GetPos();
    ChQuaterniond old_rot = chassis->GetRot();

    // Rotation from old orientation to spawn orientation.
    ChQuaterniond rot_delta = m_spawn_rot * old_rot.GetInverse();

    for (auto& body : m_system->GetBodies()) {
        if (body->IsFixed())
            continue;

        // Rotate each body's offset from the old chassis position,
        // then translate to spawn.
        ChVector3d rel = body->GetPos() - old_pos;
        body->SetPos(m_spawn_pos + rot_delta.Rotate(rel));
        body->SetRot(rot_delta * body->GetRot());

        // Zero all velocities so the car is at rest.
        body->SetPosDt(ChVector3d(0, 0, 0));
        body->SetAngVelLocal(ChVector3d(0, 0, 0));
        body->SetPosDt2(ChVector3d(0, 0, 0));
    }
}

// ---------------------------------------------------------------------------
// State queries
// ---------------------------------------------------------------------------

double VehicleWorld::GetSimTime() const {
    return m_system->GetChTime();
}

VehiclePose VehicleWorld::GetPose() const {
    auto pos = m_vehicle->GetPos();
    auto rot = m_vehicle->GetRot();

    // Extract forward (X) and up (Z) directions from quaternion.
    ChVector3d fwd = rot.GetAxisX();
    ChVector3d up  = rot.GetAxisZ();

    return VehiclePose{
        pos.x(), pos.y(), pos.z(),
        fwd.x(), fwd.y(), fwd.z(),
        up.x(),  up.y(),  up.z(),
    };
}

VehicleWorld::WheelFrictions VehicleWorld::GetWheelFrictions() const {
    WheelFrictions out{{-1.0, -1.0, -1.0, -1.0}};
    int n_axles = std::min(static_cast<int>(m_vehicle->GetNumberAxles()), 2);
    int idx = 0;
    for (int a = 0; a < n_axles && idx < 4; ++a) {
        auto pL = m_vehicle->GetSpindlePos(a, vehicle::LEFT);
        auto pR = m_vehicle->GetSpindlePos(a, vehicle::RIGHT);
        out.mu[idx++] = m_terrain->GetCoefficientFriction(pL);
        out.mu[idx++] = m_terrain->GetCoefficientFriction(pR);
    }
    return out;
}

VehicleState VehicleWorld::GetState() const {
    VehicleState s;
    s.sim_time = m_system->GetChTime();

    // Chassis motion
    s.speed_mps = m_vehicle->GetSpeed();
    s.yaw_rate  = m_vehicle->GetChassisBody()->GetAngVelLocal().z();
    s.roll_rate = m_vehicle->GetChassisBody()->GetAngVelLocal().x();

    // Pose
    auto pos = m_vehicle->GetPos();
    auto rot = m_vehicle->GetRot();
    s.pos_x   = pos.x();
    s.pos_y   = pos.y();
    s.pos_z   = pos.z();

    // Yaw from quaternion (rotation about Z).
    ChVector3d fwd = rot.GetAxisX();
    s.yaw_deg = std::atan2(fwd.y(), fwd.x()) * 180.0 / M_PI;

    // Body pitch from the same forward axis: climb of the chassis X axis vs
    // horizontal, positive = nose up. Includes suspension squat/dive (see
    // VehicleState.h — road_grade_pct below is the squat-free road slope).
    {
        const double fwd_h = std::sqrt(fwd.x() * fwd.x() + fwd.y() * fwd.y());
        s.pitch_deg = std::atan2(fwd.z(), fwd_h) * 180.0 / M_PI;
    }

    // Chassis-frame acceleration at the reference point.
    ChVector3d acc_global = m_vehicle->GetChassisBody()->GetPosDt2();
    ChMatrix33<> A(rot);
    ChVector3d acc_local = A.transpose() * acc_global;
    s.accel_long = acc_local.x();
    s.accel_lat  = acc_local.y();
    s.accel_vert = acc_local.z();

    // Wheel angular speeds and terrain friction (assumes 2 axles, 2 wheels each).
    int n_axles = std::min(static_cast<int>(m_vehicle->GetNumberAxles()), 2);
    int idx = 0;
    for (int a = 0; a < n_axles && idx < 4; ++a) {
        s.wheel_omega[idx++] = m_vehicle->GetSpindleOmega(a, vehicle::LEFT);
        s.wheel_omega[idx++] = m_vehicle->GetSpindleOmega(a, vehicle::RIGHT);
    }
    idx = 0;
    for (int a = 0; a < n_axles && idx < 4; ++a) {
        auto pL = m_vehicle->GetSpindlePos(a, vehicle::LEFT);
        auto pR = m_vehicle->GetSpindlePos(a, vehicle::RIGHT);
        s.wheel_mu[idx++] = m_terrain->GetCoefficientFriction(pL);
        s.wheel_mu[idx++] = m_terrain->GetCoefficientFriction(pR);
    }

    // Road grade under the wheelbase: rise/run between the rear- and
    // front-axle spindle midpoints. Spindles ride the terrain, so this is
    // the ROAD slope (squat/dive cancels), unlike pitch_deg above.
    if (n_axles >= 2) {
        auto fm = (m_vehicle->GetSpindlePos(0, vehicle::LEFT) +
                   m_vehicle->GetSpindlePos(0, vehicle::RIGHT)) * 0.5;
        auto rm = (m_vehicle->GetSpindlePos(1, vehicle::LEFT) +
                   m_vehicle->GetSpindlePos(1, vehicle::RIGHT)) * 0.5;
        const double run = std::hypot(fm.x() - rm.x(), fm.y() - rm.y());
        if (run > 0.5) {  // guard a degenerate pose; EV1 wheelbase ~2.5 m
            s.road_grade_pct = 100.0 * (fm.z() - rm.z()) / run;
        }
    }

    // Per-wheel longitudinal slip ratio (braking convention: 0=free, +1=locked).
    // Zero at/below SlipRatio::kSpeedFloorMps — the quotient is numerical-
    // validity-guarded, and the floor sits safely above the no-stiction
    // standstill creep band (~0.12 m/s measured) so a near-zero/near-zero
    // division can't rail the clamp on a stationary car.  Formula, floor
    // rationale, and the deliberate non-alignment with sensor cutoffs live in
    // SlipRatio.h (unit-tested there without booting Chrono).
    {
        constexpr double kTireRadius = 0.2915;  // EV1 TMeasy unloaded radius [m]
        for (int i = 0; i < 4; ++i) {
            s.slip_ratio[i] = ev1sim::SlipRatio::longitudinal(
                s.speed_mps, s.wheel_omega[i], kTireRadius);
        }
    }

    // Steering angle (first axle, left side).
    if (n_axles > 0)
        s.steering_angle = m_vehicle->GetSteeringAngle(0, vehicle::LEFT);

    // Steering reaction torque: sum of front-axle tire self-aligning moments
    // (Mz) reported in each tire's local contact-patch frame.  This is the
    // physically meaningful quantity that a force-feedback peer needs to
    // produce on-centre return and grip "feel"; the FFB peer maps it through
    // its own steering-ratio / direction / saturation curve.
    if (n_axles > 0) {
        double mz_sum = 0.0;
        for (auto side : {vehicle::LEFT, vehicle::RIGHT}) {
            if (auto tire = m_vehicle->GetTire(0, side)) {
                ChCoordsys<> tire_frame;
                vehicle::TerrainForce tf =
                    tire->ReportTireForceLocal(m_terrain.get(), tire_frame);
                mz_sum += tf.moment.z();
            }
        }
        s.steering_torque = mz_sum;
    }

    // Echo applied commands.
    auto& cmd = m_driver->GetCommand();
    s.applied_throttle    = cmd.throttle;
    s.applied_front_brake = cmd.front_brake;
    s.applied_rear_brake  = cmd.rear_brake;
    s.applied_steering    = cmd.steering;

    s.brake_cmd[0] = cmd.front_brake;  // FL
    s.brake_cmd[1] = cmd.front_brake;  // FR
    s.brake_cmd[2] = cmd.rear_brake;   // RL
    s.brake_cmd[3] = cmd.rear_brake;   // RR

    // Actual actuator states after dynamics (lag for front, rate-limit for rear).
    const auto& act = m_driver->GetActuatorState();
    s.front_brake_pressure = act.front_pressure;
    s.rear_brake_position  = act.rear_position;

    return s;
}
