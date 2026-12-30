#pragma once

#include <string>

#include "FeedbackChannel.h"       // FeedbackConfig
#include "ForceFeedback.h"         // FfbConfig
#include "RigSwitches.h"           // RigConfig
#include "WheelInputController.h"  // WheelConfig + axis/button bindings

struct Config {
    std::string vehicle_model = "ev1";  // "ev1", "sedan", or "hmmwv"

    struct Terrain {
        std::string type    = "rigid_plane";  // "rigid_plane" or "level"
        std::string surface = "asphalt";
        double length_m  = 400.0;
        double width_m   = 400.0;
        double friction  = 0.9;

        // When type == "level", path to a JSON level file that defines
        // mesh patches, surface types, friction, and spawn point.
        std::string level_file;
    } terrain;

    struct Simulation {
        // 1 ms physics step. The old 2 ms under-resolved the TMeasy standstill
        // contact force: a stopped/unbraked/undriven wheel limit-cycled at
        // +/-4-5 rad/s (physically impossible) and the launch phase carried the
        // same wobble. Halving collapses it ~31x (standstill wheel_omega rms
        // 2.88 -> 0.09 rad/s) and finer only plateaus — the 2 ms explicit
        // integration was unstable, not the model. steps_per_tick =
        // round(tick_dt/step) auto-doubles, so the 1/render_fps co-sim exchange
        // cadence is unchanged; only the physics integration is finer.
        // @design 2026-07-08 — external sim BL-0181; docs/ev1_chrono_audit.md 5.1.
        double step_size_s = 0.001;
        int    render_fps  = 60;
        bool   realtime    = true;

        // Headless run: skip Irrlicht window and rendering.  Physics, telemetry,
        // and the external-sim connector still run normally.  Intended for
        // CI-style scenario runs — see max_time_s for automatic termination.
        bool   headless    = false;

        // Exit after this many seconds of simulated time (0 = no limit).
        // Applies in both headless and interactive modes; in interactive mode
        // closing the window or pressing Esc still works.
        double max_time_s  = 0.0;
    } simulation;

    struct Spawn {
        double x       = 0.0;
        double y       = 0.0;
        double z       = 0.5;
        double yaw_deg = 0.0;
        // Forward speed the car is created at [m/s], along its own heading.
        // 0 = at rest (the default).  Every wheel and shaft starts turning to
        // match (ev1sim::StartRolling), so a case that tests braking or cruise
        // need not spend sim time launching.
        double speed_mps = 0.0;
        // The car is settled onto its tyres before sim time 0
        // (ev1sim::SettleAtRest), then set rolling if speed_mps asks for it.
        // false keeps the raw drop, for a run that measures the landing itself
        // (config/bounce_test.json).
        bool settle = true;
        // The PRND lever at spawn: "P", "R", "N" or "D" (PrndSelector::Parse).
        // A rolling start can begin in D instead of shifting through R at speed.
        std::string prnd = "P";
        // Which of x/y/z/yaw_deg the config file set itself.  A level file
        // supplies a default spawn; a key the case config sets explicitly
        // wins over it, so a rolling-start case can place the car where its
        // brake lands on the right patch without editing the shared level.
        bool has_x = false, has_y = false, has_z = false, has_yaw = false;
    } spawn;

    struct Camera {
        std::string default_mode = "chase";
        double chase_distance = 6.0;
        double chase_height   = 2.0;
    } camera;

    struct Input {
        double steer_rate        = 1.8;
        double steer_return_rate = 2.5;
        double throttle_rise_rate = 1.5;
        double brake_rise_rate   = 2.0;

        // SDL3 wheel + force-feedback bindings (see config/input_bindings.json).
        // Disabled by default; a bindings config enables and maps the device.
        ev1sim::WheelConfig wheel;
        ev1sim::FfbConfig   ffb;
        // Tactile feedback channels and the devices that play them.
        ev1sim::FeedbackConfig feedback;
        // Rig button boxes: momentary buttons and maintained switches.
        ev1sim::RigConfig rig;
    } input;

    struct Telemetry {
        double      log_rate_hz = 10.0;
        bool        log_to_file = false;
        std::string log_file    = "telemetry.csv";
        bool        show_hud    = true;
    } telemetry;

    // Ambient lighting preset for the Irrlicht scene.  Headless runs
    // ignore this block.  Presets set ambient RGB and sun elevation; the
    // explicit override fields (when not negative / empty) win over the
    // preset.  ambient_temp_c is a stub for future brake/tire thermal
    // hooks — no consumer reads it yet.
    struct Environment {
        std::string time_of_day      = "day";   // "day" | "dusk" | "night"
        // Hour of day the preset stands for, resolved once in Config.cpp
        // alongside the light colours so a new preset cannot set one and
        // silently keep the other's default.  Drives the ambient temperature
        // + humidity published on the chassis bus (see
        // AmbientTempSensor::hour_of_day) — sim time advances it from here.
        double      time_of_day_start_h = 12.0;
        double      ambient_r        = 0.8;
        double      ambient_g        = 0.8;
        double      ambient_b        = 0.8;
        double      sun_elevation_deg = 60.0;
        double      ambient_temp_c   = 20.0;    // stub — not yet consumed
        // The diurnal cycle AmbientTempSensor runs on.  Defaults are the
        // almanac's own; `environment.weather` replaces them, either inline
        // or as the path of a file scripts/fetch_weather.py wrote (relative
        // to the config file).  A missing or unreadable file keeps these.
        struct Weather {
            double mean_temp_c          = 18.0;
            double diurnal_amp_c        = 8.0;
            double mean_humidity_pct    = 55.0;
            double diurnal_humidity_amp = 15.0;
            double phase_offset_hours   = 14.0;  // hour of the daily peak temperature
        } weather;
    } environment;

    struct Lights {
        // Built-in demo pattern, for diagnostics independent of the
        // electrical sim:
        //   "off"   — all bulbs off (default; electric sim drives them)
        //   "blink" — every bulb blinks at a unique frequency
        //   "chase" — one bulb at a time, walking around the vehicle
        std::string demo_mode = "off";
    } lights;

    // Body / cabin initial state.
    struct Body {
        // Lock the doors at startup.  DoorLocks otherwise defaults UNLOCKED;
        // set true so interactive lock/keypad tests start from a locked cabin
        // without having to lock first.  (Applied once, at SimApp init.)
        bool door_locks_locked_at_start = false;
    } body;

    struct ExternalSim {
        bool enabled = false;
    } external_sim;

    // Vehicle dynamics authority — selects whether Chrono's powertrain is
    // driven from the local pedal (default; legacy behavior) or from the
    // electronics-side commanded throttle on the chassis bus.
    //
    //   "local"        — direct keyboard / scripted-driver pedal input.
    //   "electronics"  — subscribe to kSigChassisThrottleCmdQ8 (4073) from PIM
    //                    and override the local pedal when the bus value is
    //                    fresh (within throttle_freshness_window_ms).
    //
    // The freshness fallback is critical: when ev1sim runs in "electronics"
    // mode but PIM is not running (e.g. no controller spawned, or it crashes
    // mid-run), the local pedal still drives the car so the user can recover.
    struct VehicleDynamics {
        std::string driver = "local";
        double      throttle_freshness_window_ms = 200.0;

        // Standalone-test escape hatch: skip the RSA-broadcast propulsion
        // gate and start with propulsion enabled.  When false (default),
        // ev1sim waits for kSigRunModeBroadcast == RUN before unclamping
        // brakes / allowing throttle — required when running paired with
        // external sim.  When true, the brakes/throttle clamp is lifted at
        // startup so a scenario can drive the car without the controller
        // suite running.  Recommended only with external_sim.enabled=false.
        bool        start_propulsion_enabled = false;
    } vehicle_dynamics;

    // Built-in accel-hold-brake scripted scenario.  Only active when
    // enabled == true (usually paired with --headless for CI use).
    struct Scripted {
        bool   enabled            = false;
        double target_speed_kph   = 40.0;
        double hold_time_s        = 1.0;
        double stop_threshold_mps = 0.1;
    } scripted;

    // Data-driven scenario harness — load timed events + stats capture
    // from a JSON file.  When `path` is non-empty SimApp loads the file at
    // construction, applies driver_mode + max_time_s overrides, and runs
    // the scenario in place of (or alongside) the built-in scripted driver.
    // Mutually exclusive with `scripted.enabled` — if both are set the
    // scenario file wins and a warning is logged.
    struct Scenario {
        std::string path;
    } scenario;

    bool start_paused = false;

    // Load from JSON file.  Missing keys keep their defaults.
    //
    // NOTE an unreadable path is NOT an error here: it warns and returns
    // built-in defaults.  That is deliberate for the implicit
    // config/default.json and wrong for a path the user named — see
    // NamedConfigFault below, which callers consult first.
    static Config LoadFromFile(const std::string& path);

    // Empty when `path` may be loaded; otherwise the reason it must not be,
    // ready to print.
    //
    // `was_named` is whether the user passed --config, and the asymmetry is
    // the whole point.  An absent implicit default falling back to built-ins
    // is documented behaviour that has to keep working from any directory.  A
    // NAMED path that cannot be opened is a silent substitution of a
    // different experiment, and those hide precisely because the run still
    // succeeds: on 2026-08-12 the coastdown turned out to load the milford
    // level from directories where config/default.json resolved (car off the
    // level, solver to 370 m/s) and a rigid_plane fallback everywhere else (a
    // perfectly ordinary-looking coastdown) — one command line, either
    // outcome, only a stderr line to tell them apart.  Four months of numbers
    // came off a run condition nobody could identify afterwards.
    //
    // Lives here rather than in main.cpp so the unit suite pins it in every
    // build lane, including the ones that never link the app target.
    static std::string NamedConfigFault(const std::string& path, bool was_named);

    // Merge CLI arguments on top of current values.
    // Recognised flags: --config, --vehicle, --surface, --step-size, --realtime,
    // --headless, --max-time, ...
    void ApplyCliOverrides(int argc, char* argv[]);
};
