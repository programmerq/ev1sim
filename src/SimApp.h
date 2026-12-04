#pragma once

#include "CameraManager.h"
#include "Config.h"
#include "ControllerRumble.h"
#include "DashScreens3D.h"
#include "DriverCommand.h"
#include "ExternalSimConnector.h"
#include "FloatingUiPanel.h"
#include "PanelDriverOverride.h"
#include "CabinAudio.h"
#include "InstrumentClusterPanel.h"
#include "RsaConsoleInput.h"
#include "RsaConsolePanel.h"
#include "KeyboardInputController.h"
#include "PhysicalWorld.h"
#include "RigInputDevices.h"
#include "ReadoutPanel.h"
#include "RearEmbClamp.h"
#include "RearEmbFaults.h"
#include "SdlContext.h"
#include "Scenario.h"
#include "ScriptedDriver.h"
#include "SteeringRack.h"
#include "Telemetry.h"
#include "VehicleLights.h"
#include "VehiclePanels.h"
#include "VehicleWorld.h"
#include "WiperRenderer.h"
#include "InteriorLamps3D.h"
#include "TrunkLid3D.h"
#include "WiperBlades3D.h"

#include "chrono/core/ChRealtimeStep.h"
#include "chrono_vehicle/wheeled_vehicle/ChWheeledVehicleVisualSystemIrrlicht.h"

#include <memory>

class SimApp : public ev1sim::ScenarioHooks {
public:
    explicit SimApp(const Config& config);
    ~SimApp();

    // ScenarioHooks (public so the Scenario can invoke them; SimApp owns
    // both objects so the lifetime is fine).
    void KeyOnCycle()        override;
    void HeadlightCycle()    override;
    void PrndUp()            override;
    void PrndDown()          override;
    void TurnSignalLeft()    override;
    void TurnSignalRight()   override;
    void HazardToggle()      override;
    void IpcTripResetPress() override;
    void ParkBrakePress() override;
    void CruiseSet()         override;
    void CruiseResume()      override;
    void CruiseCancel()      override;
    void CruiseSpeedUp()     override;
    void CruiseSpeedDown()   override;
    void DoorLockAll()       override;
    void DoorUnlockAll()     override;
    void DoorLockSwitchPress(bool lock, bool driver_door) override;
    void ExteriorKeypadCode() override;
    void DoorHandleDriver()  override;
    void FlashToPass(bool held) override;
    void FailThrottleInput(bool fail) override;
    void HvIsolationFault(int lead, double leak_kohm) override;
    void BpmMemoryFault(std::uint8_t mask) override;
    void SdmVelocityExceed(std::uint32_t count) override;
    void SdmArmingSensor(bool closed) override;
    void CoastDownSwitch(bool on) override;
    void SetChargeCoupler(bool mated) override;

    // Dispatch a named input action (from a wheel button / Arduino contact) by
    // reusing the same handlers the keyboard drives.  Horn is a held input
    // folded into DriverCommand, so it is not routed here.
    void DispatchAction(ev1sim::InputAction action);

    // Exit codes returned from Run().  Chosen to be CI-friendly:
    //   0   — successful completion (scripted Done, user-closed window, or
    //          max_time with no scripted scenario active)
    //   2   — max_time_s expired while a scripted scenario was still running
    //   130 — SIGINT (conventional 128+SIGINT_number)
    //   64  — usage/config error (EX_USAGE)
    static constexpr int kExitSuccess           = 0;
    static constexpr int kExitTimeout           = 2;
    static constexpr int kExitScenarioAssertion = 3;  ///< scenario assert_* failed
    static constexpr int kExitInterrupted       = 130;
    static constexpr int kExitUsage             = 64;

    // Blocking.  In interactive mode, runs until the user closes the window,
    // presses Esc, or simulation.max_time_s elapses.  In headless mode, runs
    // until max_time_s elapses, the scripted scenario finishes, or SIGINT is
    // received.  Returns one of the kExit* codes.
    int Run();

private:
    void SetupVisualization();
    int  RunWithVisualization();
    int  RunHeadless();

    /// Apply the BTCM's per-wheel front caliper pressure for the current tick.
    /// Reads the cylinder pressures the BTCM publishes (4153/4154), turns
    /// each into a brake command (FrontCaliperBrake.h) and, while fresh,
    /// calls ApplyFrontBrakePerWheel().
    /// Also emits one INFO line per wheel on freshness transitions.
    /// @param time       current sim time (seconds), forwarded to Chrono brake API
    /// @param local_front_brake  this frame's post-override pedal travel (0..1),
    ///                   the master pressure a stale corner brakes on
    void ApplyAbsFrontBrake(double time, double local_front_brake);

    // Consume BTCM rear-motor commands (the rear apply motors' leads), compute
    // self-energizing drum torque per wheel using the current wheel omega,
    // and apply the resulting brake ratio to Chrono's rear axle.  When
    // BTCM data is stale or missing, falls back to the local rear-brake
    // pedal value (passed in the same way ApplyAbsFrontBrake takes it).
    // Logs freshness transitions on tick boundaries.
    void ApplyRearEmbBrake(double time, double local_rear_brake);

    // Override cmd.throttle in place with the bus throttle command from
    // PIM when m_driver_mode == "electronics" and the bus value is fresh.
    // No-op in "local" mode or when the bus is stale / never received.
    // Logs freshness transitions on tick boundaries.
    void ApplyElectronicsThrottle(DriverCommand& cmd);

    // Hand the drive motor's zero-pedal torque to the PIM's coast-down drag
    // (CHASSIS_PIM_COAST_DRAG_NM) while the PIM is driving the car — electronics
    // mode with its throttle command fresh — and otherwise to
    // ev1sim::CoastDragWithoutPim.  Call after ApplyElectronicsThrottle.
    void ApplyElectronicsCoastDrag();

    // Symmetric to ApplyElectronicsThrottle: override cmd.steering from the
    // chassis steering command (4076) when m_driver_mode == "electronics" and
    // the bus value is fresh; fall back to the local input otherwise.  No
    // external sim producer today — for closed-loop / physical-rig steering.
    void ApplyElectronicsSteering(DriverCommand& cmd);
    /// The command the plant gets: `cmd` with its steering passed through the
    /// rack and electricsim's PSCM steering gear (SteeringRack.h). `cmd` stays
    /// the driver's own, for the handwheel sensor and the stats.
    DriverCommand RackCommand(const DriverCommand& cmd, double dt_s);

    // Step the body peripherals that sit on the external electrical sim, both
    // directions, each tick:
    //   - power-steering pump motor   (chassis 4097 in / 4098 out, case
    //                                  temperature out once the pump is driven)
    //   - turn/hazard tick sounder    (chassis 4096 in, one tick per edge)
    //   - door-lock motors LH/RH      (chassis 4182-4185 in)
    //   - door-lock rockers LH/RH     (chassis 4170-4173 out)
    // Advances the PhysicalWorld plant models from the connector's latched
    // inputs, mirrors door-lock end-of-travel into DoorLocks, and publishes the
    // rocker contacts the RHJB's lock module edges on.  Both loops call this one
    // function so the stimulus can never be live in one and dead in the other.
    // Safe to call when m_external_sim is null (no-op).  dt is in seconds;
    // steering is the tick's normalized steering command (the pump's load).
    void ConsumeBodyActuatorPeripherals(double dt, double steering);

    // Step both power-window glasses from the junction blocks' window motor
    // legs (PhysicalWorld::StepPowerWindowPlant).  Both loops, once per tick.
    void StepPowerWindows(double dt);

    // Publish the motor operating point on the chassis bus: RPM (4070) and
    // shaft torque (4071).  DC pack current (4072) is the external PIM's to
    // derive from these — ev1sim publishes only the mechanical state.
    //
    // The RPM comes from the TRANSMISSION's output-motorshaft speed, not from
    // ChEngine::GetMotorSpeed().  The engine's reported speed is clamped to
    // "Maximal Engine Speed RPM" (ChEngineSimpleMap.cpp:39) because that clamp
    // exists to keep the torque LOOKUP inside the map's domain — it does not
    // limit the shaft.  Publishing it meant the bus saturated at the map's top
    // RPM no matter how fast the shaft actually turned, so PIM's sourced
    // over-speed fault (DTC 007 at 16 000 RPM, propulsion manual p328) could
    // never see an over-speed: a check that cannot fail.  The transmission's
    // GetOutputMotorshaftSpeed() is the unclamped shaft state.
    //
    // This is NOT a no-op below the ceiling, and the trade is deliberate.
    // ChPowertrainAssembly::Synchronize hands the engine the transmission's
    // speed from the PREVIOUS substep, so the engine's reported speed lags one
    // step behind.  Reading the transmission directly publishes the CURRENT
    // one, which shifts 4070 by one 1 ms step (~0.3-0.5 RPM under hard
    // acceleration, above the 0.01 publish epsilon, so bus traffic changes)
    // and leaves 4070 and 4071 describing instants one step apart.  PIM
    // derives DC pack current as torque x omega / (V_pack x eta) from that
    // pair, so the derived current inherits the same ~0.005 % skew — far below
    // anything it decides on.  The alternative is a speed channel that cannot
    // report the over-speed it exists to report.
    //
    // Both the rendered loop and the headless loop call this one function so
    // the bus can never report one thing in one loop and another in the other.
    // Safe to call when m_external_sim is null (no-op).
    void PublishMotorState();

    // Point the plant motor's torque the way the PRND lever says (R =
    // backward), and drop the park pawl in or lift it out with the lever.
    // Both loops call it once per tick.
    void ApplyMotorDirection();

    Config m_config;

    std::unique_ptr<VehicleWorld>           m_world;
    std::unique_ptr<KeyboardInputController> m_keyboard;
    std::unique_ptr<CameraManager>          m_camera;
    std::unique_ptr<Telemetry>              m_telemetry;
    std::unique_ptr<CabinAudio>             m_cabin_audio;
    std::unique_ptr<VehicleLights>          m_lights;
    std::unique_ptr<VehiclePanels>          m_panels;
    std::unique_ptr<ev1sim::PhysicalWorld>  m_physical;
    std::unique_ptr<ExternalSimConnector>   m_external_sim;
    std::unique_ptr<ScriptedDriver>         m_scripted;
    std::unique_ptr<ev1sim::Scenario>       m_scenario;
    /// Scenario clock origin in sim time (s); < 0 = not armed yet.  A
    /// `requires_external_sim` scenario arms only once both bus transports
    /// are up (ExternalSimConnector::BusesUp) — events that fired earlier
    /// would publish one-shot driver inputs onto a bus no peer has joined,
    /// and they are not retransmitted.  Armed immediately when the scenario
    /// does not need the bus (or it can never come up), and unconditionally
    /// at kScenarioArmFallbackS so a half-configured run still terminates.
    double m_scenario_t0 = -1.0;
    /// True when m_config.simulation.max_time_s was COPIED from the scenario's
    /// own max_time_s (vs. set explicitly in the config JSON).  The shared
    /// max-time exit is then compared against scenario-relative time, so a
    /// late clock arm (co-sim bus wait) can't terminate the run before the
    /// scenario's intended duration elapses — matching the scenario's own
    /// IsDone() check.  An explicit config cap stays a raw wall on sim time.
    bool m_max_time_from_scenario = false;
    /// Returns scenario-relative time, or a negative value while unarmed.
    double ScenarioTime(double sim_t);
    std::unique_ptr<WiperRenderer>          m_wiper;
    std::unique_ptr<ev1sim::WiperBlades3D>  m_wiper3d;
    std::unique_ptr<ev1sim::TrunkLid3D>     m_trunk_lid3d;
    std::unique_ptr<ev1sim::InteriorLamps3D> m_interior_lamps3d;
    double m_interior_lamp_brightness[ev1sim::kNumInteriorLamps] = {0.0, 0.0};
    std::unique_ptr<FloatingUiPanel>        m_floating_ui;
    PanelDriverOverride                     m_panel_override;  // floating-panel sliders
    /// IPC instrument cluster (docs/ipc_rsa_display_plan.md Phase 1): drawn
    /// bottom-centre from the connector's bus-snoop snapshot; external sim only.
    std::unique_ptr<ev1sim::InstrumentClusterPanel> m_cluster;
    std::unique_ptr<ev1sim::RsaConsolePanel> m_rsa_console;
    /// Clicks on the console, 2D panel or 3D screen (display plan Phase 4),
    /// in UI mode. Declared before m_vis, which holds it as an event receiver.
    std::unique_ptr<ev1sim::RsaConsoleMouse> m_console_mouse;
#ifdef EV1SIM_HAVE_WHEEL_IO
    std::unique_ptr<ev1sim::SdlContext>           m_sdl;
    std::unique_ptr<ev1sim::WheelInputController> m_wheel;
    std::unique_ptr<ev1sim::ForceFeedback>        m_ffb;
    std::unique_ptr<ev1sim::ControllerRumble>     m_controller_rumble;
    std::unique_ptr<ev1sim::RigInputDevices>      m_rig;
#endif
    ev1sim::AbsFeedback                           m_abs_feedback;

    std::shared_ptr<chrono::vehicle::ChWheeledVehicleVisualSystemIrrlicht> m_vis;
    /// Cluster + console as screens in the 3D scene (display plan Phase 3).
    /// Declared after m_vis so it is destroyed while the Irrlicht device lives.
    std::unique_ptr<ev1sim::DashScreens3D> m_dash3d;
    chrono::ChRealtimeStepTimer m_realtime_timer;
    bool m_paused = false;

    // Propulsion enable gate — false at startup so Chrono doesn't behave like
    // the vehicle is already running before the ECU pipeline is ready.
    // Brakes are clamped to 1.0 and throttle is forced to 0 while false.
    // Driven by RSA run-mode broadcast (kSigRunModeBroadcast, ID 5711).
    bool m_propulsion_enabled = false;
    // A rolling spawn (spawn.speed_mps != 0) is a car already being driven:
    // the KEY OFF brake clamp below stands in for a parked car, and applied
    // to one at speed it locks the wheels for the whole electronics boot.  So
    // a rolling start coasts instead until the RSA first reports RUN; after
    // that the gate behaves as it always has.
    bool m_rolling_start_coast = false;

    // Freshness-fallback logging state — emit one INFO line on transition.
    bool m_abs_fl_was_fresh = false;  ///< was FL fresh on the previous tick?
    bool m_abs_fr_was_fresh = false;  ///< was FR fresh on the previous tick?

    /// Push 3D-sim integration contract driver-side inputs to the
    /// external sim connector (6942-6946, 6966).  Pulls headlight switch
    /// + dim from CombinationSwitch; telltale test + key position are stubbed
    /// (no ev1sim UI source).  The park brake plays
    /// PhysicalWorld::park_brake_button()'s queued presses at sim_time_s.
    /// Safe to call when m_external_sim is null.
    void PushExtContractDriverInputs(double sim_time_s);

    /// Publish ambient temperature + humidity (chassis bus 4090-4091) for this
    /// sim instant.  One implementation for both run loops.
    void PublishAmbient(double sim_time_s);

    /// Play the RSA's faceplate button presses out as held contacts for this
    /// step: the K-key / console keypad and mode presses (RsaKeypadDriver)
    /// and the dimmer clicks go through PhysicalWorld::rsa_console_buttons(),
    /// whose held state is handed to the connector.  One implementation for
    /// both run loops.
    void PublishRsaConsoleButtons(double dt_s);

    // Freshness window for BTCM liveness.  See
    // ExternalSimConnector::GetAbsPhaseFront for the architecture: liveness
    // comes from the BTCM's $91 Data Response, decoded off its serial line
    // (120 ms cadence), and iso/dump pin states are persistent commanded
    // state — they don't have their own freshness check.  The 3-second window matches the
    // tightest peer-side BTCM-loss tolerance documented in the EV1
    // manual corpus (IPC DTC 015 "Loss of BTCM Eavesdrop", page 27
    // of the EV1 electrical service manual): a shorter window would
    // trip abs-phase-stale before that peer tolerance elapses, a
    // longer one would keep reporting a lost BTCM as live.
    //
    // 3 s of SIM time, not of host wall time — the manual's tolerance is a
    // property of the car.  ExternalSimConnector::SetSimTime carries the
    // reasoning and the run-to-run divergence that measuring it on the wall
    // clock caused.
    static constexpr std::chrono::milliseconds kAbsFreshnessWindow{3000};

    // Rear EMB drum brake state (BTCM rear-motor integration).
    // The ApplyRearEmbBrake helper consumes the rear apply motors' commands
    // and park latch drives, converts them to a shoe force (RearEmbClamp),
    // computes torque via the
    // BrakeDrum self-energizing model, and applies per-wheel rear brake
    // ratio against the BrakeSimple max torque.
    bool m_rear_lr_was_fresh = false;
    bool m_rear_rr_was_fresh = false;
    /// Per-corner clamp state: actuator travel and park latch.
    ev1sim::RearEmbClamp m_rear_clamp_rl;
    ev1sim::RearEmbClamp m_rear_clamp_rr;
    /// Injected rear mechanism faults, shared with the BTCM through the
    /// environment (RearEmbFaults.h).
    ev1sim::RearEmbFaultPlan m_rear_faults;
    /// Rear brake "Maximum Torque" (N·m) — converts the physical drum torque
    /// from the BrakeDrum model into the [0,1] ratio Chrono's brake takes.
    /// Defined in RearEmbClamp.h (Chrono-free, so tests/test_brake_bias.cpp
    /// can check EV1_BrakeSimple_Rear.json against it).
    static constexpr double kRearBrakeMaxTorqueNm = ev1sim::kRearBrakeMaxTorqueNm;

    // Throttle authority — when m_driver_mode == "electronics", subscribe
    // to PIM's commanded throttle (kSigChassisThrottleCmdQ8 = 4073) and
    // override cmd.throttle when the bus value is fresh.  Falls back to
    // the local pedal when stale or never received.  Logs freshness
    // transitions on tick boundaries.
    std::string m_driver_mode = "local";          ///< "local" | "electronics"
    bool        m_throttle_bus_was_fresh = false; ///< was bus fresh last tick?
    bool        m_coast_drag_from_pim    = false; ///< PIM owned zero-pedal torque last tick?
    std::chrono::milliseconds m_throttle_freshness_window{200};
    bool        m_steering_bus_was_fresh = false; ///< steering bus fresh last tick?
    ev1sim::SteeringRack m_steering_rack;          ///< road wheels vs handwheel
    std::chrono::milliseconds m_steering_freshness_window{200};

    // Help overlay — show keyboard controls in a translucent box.
    // Auto-show for the first 5 seconds, then toggle with '?'.
    bool   m_show_help    = true;   // shown at startup
    double m_help_hide_time = 5.0; // sim_time_s to auto-hide

    // Demo pattern for the bulbs — "off", "blink", or "chase".  Kept in the
    // codebase for diagnostics; defaults off now that the electrical sim
    // drives the lamps.
    std::string m_lights_demo = "off";

    // Physical-world snapshot overlay — toggled by Z key.
    bool m_show_snapshot = false;
    // Readout panel page — stepped by J.
    ev1sim::ReadoutPage m_readout_page = ev1sim::ReadoutPage::kNone;

    // UI mode — when true the cursor is shown and mouse clicks go to the
    // floating panel instead of the camera.  Toggled by TAB.
    bool m_ui_mode = false;

    // Running count of IPC trip-reset button presses (HUD display only; not on bus).
    int m_trip_reset_count = 0;

    // Last-applied driver command — updated each tick after all overrides
    // (propulsion gate, electronics throttle, scenario) are applied.
    // Read by the floating-UI throttle/brake display rows each frame.
    DriverCommand m_last_cmd;

    // Last-seen power window motor cmd — used to suppress repeated log lines.
    // 0xFF = never received.
    std::uint8_t m_last_pw_motor_cmd[2]  = {0xFFu, 0xFFu};  // [0]=driver,[1]=passenger
    ev1sim::ParkPawlLatch m_park_pawl;   // the drive unit's park pawl, worked by the lever

    // (Door-lock stroke edge-tracking moved into PhysicalWorld::StepDoorLockPlant
    //  so the leg → stroke → latch chain is reachable from a unit test.)
};
