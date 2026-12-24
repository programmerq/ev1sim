#pragma once

#include "ClimateLoads.h"
#include "ChargerStatus.h"
#include "ClimateReadout.h"
#include "DriveReadout.h"
#include "DashSnapshot.h"
#include "VehicleLights.h"
#include "VehiclePanels.h"
#include "VehicleState.h"

#include <chrono>
#include <cstdint>
#include <optional>
#include <memory>
#include <string>

/// Connects the vehicle simulator to an external electric simulator over the
/// external sim shared-memory I/O fabric.
///
/// The connection is non-blocking: Start() returns immediately, and the shared
/// WireTable is attached lazily inside Tick().  If the external sim library
/// is not available at build time the connector compiles as a stub that
/// reports "not available" and does nothing — callers can unconditionally
/// drive it.
///
/// Endpoints exposed (see Endpoints()):
///   - 19 bulb command inputs       (electric sim -> ev1sim), one per LightID
///   - 2  horn tone command inputs  (electric sim -> ev1sim), low + high
///   - 4  panel ajar switch outputs (ev1sim -> electric sim), hood/trunk/L/R door
///   - 15 vehicle dynamics outputs  (ev1sim -> electric sim), float32 each:
///        speed, accel (long/lat), yaw rate, throttle/brake commands,
///        per-wheel angular speeds (FL/FR/RL/RR), per-wheel slip ratios
///
/// Signal IDs live in the 4000-block so they don't collide with the harness
/// example's 3000-block.
///
/// Integration boundary
/// --------------------
/// This connector exposes ev1sim as a flat list of buttons, lights, switches,
/// and sensors on a dedicated chassis bus.  It is deliberately ignorant of
/// the external sim's module structure — there is no concept of BTCM, BPM, AD,
/// charger, or any other ECU here.  When adding new endpoints, name them in
/// vehicle terms (`vehicle.panel.*`, `vehicle.dynamics.*`, `avr0.lights.*`),
/// never in ECU/module terms.  Anything that needs to know "which ECU
/// consumes this signal" lives on the external sim side of the boundary.
class ExternalSimConnector {
public:
    struct Options {
        bool enabled = false;
    };

    enum class Status {
        Disabled,        // --external-sim is off
        Unavailable,     // built without external sim; always disconnected
        Connecting,      // enabled, WireTable not yet attached
        Connected,       // WireTable attached; cells read/written each Tick
    };

    /// Endpoints exposed (see Endpoints()):
    ///   - 19 bulb command inputs            (electric sim → ev1sim)
    ///   - 2  horn tone command inputs        (electric sim → ev1sim)
    ///   - 4  panel ajar switch outputs       (ev1sim → electric sim)
    ///   - 3  combination switch pin outputs  (ev1sim → electric sim)
    ///     4040 combination_switch.low_beam_out         (pin C, YEL 525B)
    ///     4041 combination_switch.flash_to_pass_out    (pin B, PPL 524B)
    ///     4042 combination_switch.park_headlamp_out    (pin F, LTBLU 74)
    ///   - 15 vehicle dynamics outputs        (ev1sim → electric sim)

    /// An externally-visible endpoint on the I/O fabric.
    struct Endpoint {
        std::uint32_t signal_id;
        const char*   qualified_name;   // e.g. "vehicle.body.lhbh.bulb_feed_line"
        const char*   short_name;       // e.g. "lhbh_bulb_feed_line"
        bool          input_to_sim;     // true: electric sim drives this; false: ev1sim publishes
    };

    ExternalSimConnector();
    explicit ExternalSimConnector(const Options& options);
    ~ExternalSimConnector();

    ExternalSimConnector(const ExternalSimConnector&) = delete;
    ExternalSimConnector& operator=(const ExternalSimConnector&) = delete;

    // ---------------------------------------------------------------------
    // Lifecycle
    // ---------------------------------------------------------------------
    /// Kick off the first connection attempt.  Safe to call on a disabled
    /// connector (does nothing).
    void Start();

    /// Overlay incoming wire cells onto local state and mirror outgoing state
    /// onto the WireTable.  Call once per render frame; sim_time_s drives the
    /// brake-state heartbeat re-publish.  Also advances the connector's sim
    /// clock (see SetSimTime).
    void Tick(double sim_time_s);

    /// Advance the connector's **sim clock** — the only clock any freshness
    /// window in this class is measured on.
    ///
    /// Every `freshness_window` argument below (BTCM liveness, throttle,
    /// steering) is an age limit in *vehicle* time: "3 s without a BTCM frame
    /// means the BTCM is gone" is a statement about the car, not about the
    /// host that is simulating it.  Measuring those ages on the wall clock
    /// made them depend on how fast the host happened to run, which under the
    /// co-sim tick barrier is decided by 17 other processes — so a plain
    /// scheduling hiccup could age out a peer that had, in sim terms, just
    /// spoken.  That is a physics input, because the ABS/EMB brake path
    /// consumes these gates every sub-step (SimApp::ApplyAbsFrontBrake /
    /// ApplyRearEmbBrake), so the same scenario produced different vehicle
    /// speeds run to run.  @design 2026-08-11.
    ///
    /// Call it whenever sim time advances and before reading a freshness-gated
    /// accessor; `Tick()` calls it for you.  Monotonic, never rewound, and
    /// frozen while the sim is paused — a paused sim must not manufacture a
    /// lost-peer fault.
    void SetSimTime(double sim_time_s);

    /// Release the WireTable handle; further Tick() calls become no-ops until Start().
    void Stop();

    Status      GetStatus()     const;
    bool        IsConnected()   const { return GetStatus() == Status::Connected; }
    /// True once the shared WireTable is attached (post-Phase-4 there is a
    /// single bus, so this tracks the same handle GetStatus() does).  This is
    /// the instant `requires_external_sim` scenarios anchor their clock to —
    /// driver-input one-shots written before this point would land on a table
    /// nobody has created/joined yet.
    bool        BusesUp()       const;
    const char* StatusString()  const;
    const Options& GetOptions() const { return m_opts; }

    // ---------------------------------------------------------------------
    // State accessors (valid regardless of connection status)
    // ---------------------------------------------------------------------
    /// Command most recently received from the electric sim for a given bulb.
    /// Returns false if the endpoint has never been written to (i.e. electric
    /// sim hasn't published it yet).
    bool GetBulbCmd(LightID id) const;

    /// Two-tone horn commands from the electric sim.
    bool GetHornLowCmd()  const;
    bool GetHornHighCmd() const;

    /// Whether we've ever received a command for any bulb.  SimApp uses this
    /// to decide whether the external sim is actively driving the lamps.
    bool HasReceivedBulbData() const;

    /// Outgoing panel ajar state — SimApp writes this every frame; the
    /// connector mirrors the cell onto the WireTable only when a value changes.
    void SetPanelSensor(PanelID panel, bool ajar);
    bool GetPanelSensor(PanelID panel) const;

    /// Outgoing vehicle dynamics snapshot — SimApp writes this every frame
    /// and Tick() mirrors each value onto its float32 WireTable cell so the
    /// electric sim can model BTCM, regen braking, ABS, etc.
    void SetVehicleState(const VehicleState& state);

    /// Outgoing combination switch pin states — three meaningful output pins
    /// (B, C, F) per the service manual for the 6-way blue 12084699 connector.
    /// Published as wire-level booleans on the chassis bus (IDs 4040-4042).
    void SetCombSwOutputs(bool low_beam, bool flash_to_pass, bool park_headlamp);

    /// Outgoing turn/hazard combination-switch (12092237) and wiper/washer
    /// switch (12092254) pin states — published wire-level on the chassis bus.
    /// Turn/hazard: right/left turn, hazard-active, single horn cmd (4043-4046).
    /// Wiper: delay/request/hi/washer (4054-4057).
    void SetTurnHazSwOutputs(bool right_turn, bool left_turn, bool hazard, bool horn);
    void SetWiperWasherSwOutputs(bool delay, bool request, bool hi, bool washer);

    /// Outgoing driver inputs. Brake (6900) and steering (6901) publish to
    /// the main harness segment; the throttle is written as pedal travel
    /// (DRIVER_ES_PEDAL_TRAVEL).
    /// q8 values: brake/throttle 0..255 (normalized × 256), steering signed
    /// degrees × 256.
    void SetDriverBrakePedalQ8(std::uint8_t q8);
    void SetDriverThrottleQ8(std::uint8_t q8);

    /// Fault injection (scenario action "fail_throttle_input"): open = the
    /// accelerator pedal sensor's connector comes open, so all three tracks
    /// read 0 at the PIM (DRIVER_ES_PEDAL_SENSOR_OPEN). Written every tick
    /// once first set; never written before, since unwritten reads connected.
    /// The pedal travel keeps publishing: the foot is still on the pedal.
    void SetPedalSensorOpen(bool open);

    /// Vehicle-plant fault injection (scenario action "hv_isolation_fault"):
    /// an insulation fault from ONE HV lead to chassis. lead 1 = HV+,
    /// 2 = HV-, 0 = no fault path (clears). leak_kohm is the fault path's
    /// resistance (0 = dead short). Published on the electricsim cells
    /// HV_ISOLATION_FAULT_LEAD / HV_ISOLATION_FAULT_KOHM every tick once set;
    /// the AD places the leak in parallel with that lead's insulation and its
    /// imbalance detector (batt-685, 30..70 % of pack voltage) does the rest.
    void SetHvIsolationFault(std::uint8_t lead, std::uint32_t leak_kohm);

    /// Vehicle-plant fault injection (scenario action "bpm_memory_fault"): the
    /// BPM's failed internal memories as a bitmask, written every tick on
    /// BPM_INTERNAL_MEMORY_FAULT once set.
    void SetBpmMemoryFault(std::uint8_t mask);

    /// A crash pulse at the SDM (scenario actions "sdm_velocity_exceed" and
    /// "sdm_arming_sensor"): adds to the running exceed total on
    /// SDM_VELOCITY_EXCEED_COUNT, and sets SDM_ARMING_SENSOR_CLOSED. Both are
    /// written every tick once either is set; until then both stay unwritten.
    void AddSdmVelocityExceeds(std::uint32_t count);
    void SetSdmArmingSensor(bool closed);

    /// The shifter's coast-down button position (scenario action
    /// "coast_down_switch"; 1 = coast down). Published on DRIVER_ES_COAST_DOWN_SWITCH
    /// every tick once set, for the RSA to report as $31 Coast Down Request.
    void SetCoastDownSwitch(bool on);

    /// The RSA's DIM UP / DIM DOWN buttons, held or not. Written every tick
    /// on DRIVER_ES_RSA_DIM_UP / _DOWN; the RSA steps once per press.
    void SetRsaDimmerButtons(bool up_held, bool down_held);

    /// The RSA HVAC head's HEAT / VENT / A/C buttons, held or not. Written
    /// every tick on DRIVER_ES_RSA_HVAC_*; the RSA latches the last press.
    void SetRsaHvacButtons(bool heat, bool vent, bool ac);

    /// The wiper stalk's PULSE delay rung in kOhm (0 = no rung). Written every
    /// tick on DRIVER_ES_WIPER_PULSE_LADDER_KOHM.
    void SetWiperPulseLadderKohm(std::uint16_t kohm);

    /// The battery recovery switch held. Written every tick on
    /// DRIVER_ES_BATTERY_RECOVERY_SWITCH.
    void SetBatteryRecoverySwitch(bool held);

    /// The RSA's RESET button held. Written every tick on
    /// DRIVER_ES_RSA_TRIP_RESET.
    void SetRsaTripReset(bool held);

    /// The SDM connector unplugged. Written every tick on
    /// DRIVER_ES_SDM_CONNECTOR_UNPLUGGED.
    void SetSdmConnectorUnplugged(bool unplugged);
    void SetDriverSteeringDegQ8(std::int16_t q8);

    /// Outgoing brake-switch state (ID 6904) — derived from brake travel
    /// hysteresis in PhysicalWorld::BrakeSwitch.  Encoded as 1-byte uint8
    /// (0=released, 1=applied).  Published on main harness segment.
    void SetDriverBrakeSwitch(bool pressed);

    /// Driver seat-belt buckle state; published as the belt switch (ID 6964),
    /// whose contact is closed while the belt is unbuckled.
    /// Driven by PhysicalWorld::Seatbelts.driver_buckled() each tick.
    void SetDriverSeatbeltBuckled(bool buckled);

    /// Outgoing turn-signal stalk position (IDs 6948, 6949).
    /// Encoded as 1-byte uint8 boolean each (0=inactive, 1=active).
    /// Published on the main harness segment in lockstep with
    /// the external sim's driver-input header kSigDriverTurnSignalLeft/Right.
    void SetDriverTurnSignalLeft(bool active);
    void SetDriverTurnSignalRight(bool active);

    /// Outgoing hazard switch request (ID 6944).
    /// Encoded as 1-byte uint8 boolean (0=off, 1=on).
    /// Published on the main harness segment in lockstep with
    /// the external sim's driver-input header kSigDriverHazardRequest.
    void SetDriverHazardRequest(bool on);

    /// Outgoing charge coupler presence — publishes delta on change on the
    /// chassis segment (ID 4060).  Stubbed false today; future floating-UI
    /// panel or charge-door animation will call set_present(true).
    void SetChargeCouplerPresent(bool present);

    /// Outgoing PRND selector wire-level pin states — four lines from the
    /// floor selector lever to the PIM (IDs 4050-4053, chassis segment).
    /// Encoding: Gray-coded with even parity per propulsion manual p. 343.
    ///   PARK:    a=0 b=1 c=1 d=0
    ///   REVERSE: a=0 b=0 c=1 d=1
    ///   NEUTRAL: a=1 b=0 c=1 d=0
    ///   DRIVE:   a=1 b=0 c=0 d=1
    /// SimApp calls this each tick with the PrndSelector's current pin outputs.
    void SetPrndSelector(bool a, bool b, bool c, bool d);

    /// RSA interior keypad buttons (IDs 6975-6979 → DRIVER_ES_RSA_KEYPAD_1..5):
    /// one held contact per button ("1/2", "3/4", "5/6", "7/8", "9/0"). The
    /// RSA reads a short hold as the lower digit and a long one as the higher.
    void SetDriverRsaKeypadButton1(bool held);
    void SetDriverRsaKeypadButton2(bool held);
    void SetDriverRsaKeypadButton3(bool held);
    void SetDriverRsaKeypadButton4(bool held);
    void SetDriverRsaKeypadButton5(bool held);

    /// RSA mode buttons held this tick (IDs 6972 LOCK, 6973 OFF/ACC, 6974 RUN →
    /// DRIVER_ES_RSA_MODE_*).  `mask` is RsaKeypadDriver::kModeSw* bits
    /// (0x01 LOCK, 0x02 OFF/ACC, 0x04 RUN); 0 = none held.  The RSA acts once
    /// per press, so a press must stay set across its reads.
    /// @source ESM electrical ELPD 441 (the three modes), ELPD 45-46 (the RSA's
    /// RUN / OFF/ACC / LOCK MODE SW inputs).
    void SetDriverRsaModeSwitches(std::uint8_t mask);

    /// Outgoing cruise-control switch RAW CONTACTS — chassis cavities
    /// kSigCruiseSw_{SetCoast,ResumeAccel,OnOff}Out (4047/4048/4049, circuits
    /// 84/87/397 at PIM J1).  Each is a 1-byte uint8 bool: 1 = contact closed.
    /// ev1sim does NOT pre-decode tap vs. hold — it only opens/closes the
    /// contacts; PIM's tap/hold decoder (pim_cruise_input) turns a brief
    /// SET/COAST close into SET and a sustained one into SPEED_DOWN (likewise
    /// RESUME/ACCEL → RESUME / SPEED_UP), and a falling edge of ON/OFF into
    /// CANCEL (while ON/OFF is open the other two sit electrically dead).
    void SetCruiseSetCoastContact(bool closed);
    void SetCruiseResumeAccelContact(bool closed);
    void SetCruiseOnOffContact(bool closed);

    /// 3D-sim integration contract — driver buttons and discrete sensors
    /// (main harness segment).  See the external sim's 3D-sim signal contract
    /// §1.3 (buttons) and §1.4 (discrete sensors).  All publish on change
    /// with -1 sentinel for first-publish.
    ///
    /// (Horn requests 6940/6941 removed — the driver horn is a single contact,
    ///  circuit 28, now published as the chassis horn cavity 4046 via
    ///  SetTurnHazSwOutputs.  The bulb-side horn drive lines 4020/4021 — the two
    ///  sounders — are unchanged and still flow electric→ev1sim for audio.)

    /// Headlight switch position (6942): 0=OFF, 1=PARK, 2=ON (low beam),
    /// 3=HI (high beam).  Mirror of CombinationSwitch::Position.
    void SetDriverHeadlightSwitch(std::uint8_t position);

    /// Headlight dim request (6943): momentary bool — the flash-to-pass
    /// lever held state from CombinationSwitch::flash_to_pass_held().
    void SetDriverHeadlightDimRequest(bool held);

    /// Telltale-test request (6945): momentary bool.  No ev1sim UI source
    /// yet — defaults to false.  Reserved for a future bulb-check button.
    void SetDriverTelltaleTestRequest(bool pressed);

    /// Park-brake push button (6946): held while PhysicalWorld's
    /// ParkBrakeButton is pushed; the BTCM toggles the brake on each push.
    void SetDriverParkBrakeSwitch(bool pushed);

    /// Key position (6966): 0=OFF, 1=ACC, 2=RUN, 3=START.  ev1sim does
    /// not model a key-cycle state machine — the simulator behaves as if
    /// the vehicle is always RUN.  Default value is 2 (RUN); the setter
    /// allows future host code to drive ACC/START transitions when key
    /// modeling lands.
    void SetSensorKeyPosition(std::uint8_t position);

    /// Outgoing power window switch states (IDs 6980-6983, main harness segment).
    /// Each is a 1-byte uint8 momentary bool (0=released, 1=held this tick).
    /// EV1 is a 2-seater: driver window (up/down) + passenger window (up/down).
    /// No keyboard binding — floating UI panel will drive press()/release() when
    /// its widget set expands.  consumer = RSA (window-motor logic), future round.
    void SetDriverPowerWindowDriverUp(bool held);
    void SetDriverPowerWindowDriverDown(bool held);
    void SetDriverPowerWindowPassengerUp(bool held);
    void SetDriverPowerWindowPassengerDown(bool held);

    /// RSA exterior pillar keypad buttons (IDs 6985-6989): one held contact
    /// per button, "1/2", "3/4", "5/6", "7/8", "9/0".  The RSA reads a release
    /// before its long-press time as the lower digit, a longer hold as the higher.
    void SetDriverRsaExteriorKeypad1(bool held);
    void SetDriverRsaExteriorKeypad2(bool held);
    void SetDriverRsaExteriorKeypad3(bool held);
    void SetDriverRsaExteriorKeypad4(bool held);
    void SetDriverRsaExteriorKeypad5(bool held);

    /// Outgoing motor RPM (ID 4070, chassis segment, float32 LE).
    /// Motor shaft speed in RPM (positive forward).
    void SetMotorRpm(float rpm);

    /// Outgoing motor torque (ID 4071, chassis segment, float32 LE).
    /// Motor shaft torque in Nm (signed; positive = driving torque).
    void SetMotorTorqueNm(float torque_nm);

    /// Outgoing ambient air temperature (ID 4090, chassis segment, float32 LE).
    /// Published by ev1sim's AmbientTempSensor on each tick (epsilon-gated).
    /// Intended consumers: HTCM (heat-pump model), BPM (battery thermal).
    void SetAmbientTempC(float temp_c);

    /// Outgoing ambient relative humidity (ID 4091, chassis segment, float32 LE).
    /// Range: 0..100%.  Published by ev1sim's AmbientTempSensor on each tick
    /// (epsilon-gated).  Inversely correlated with temperature by the diurnal model.
    void SetAmbientHumidityPct(float humidity_pct);

    /// Outgoing brake master cylinder pressure (ID 4074, chassis segment, float32 LE).
    /// Computed by BrakePedal from pedal travel; consumed by BTCM as the
    /// primary brake-effort input.  Units: kPa.
    void SetBrakeMasterPressureKpa(float pressure_kpa);

    /// Incoming RSA run-mode broadcast (ID 5711, main harness segment).
    /// uint8 enum: 0=OFF, 1=ACC, 2=RUN.  RSA publishes this on every tick.
    /// Returns the most recently received value, or 0xFF if never received.
    std::uint8_t GetRsaRunMode() const;

    /// Returns true if we have received at least one RSA run-mode broadcast.
    bool HasReceivedRunMode() const;

    /// The BTCM's four brake motors, each driven through two leads.
    enum class BrakeMotor { FrontLeft, FrontRight, RearLeft, RearRight };

    /// ABS phase decoded from the BTCM's front iso valve and modulator motor:
    /// iso_close FL/FR (4147/4148) and the front modulator motors' restore and
    /// release leads (BTCM_FRONT_MOD_{LF,RF}_{RESTORE,RELEASE}).
    ///
    /// Decoding table (iso=iso_close, dump=the release lead, motor = restore
    /// lead minus release lead):
    ///   iso=0, dump=0           → APPLY  (pedal pass-through, full local brake)
    ///   iso=1, dump=0, motor>0  → APPLY  (the modulator motor restoring the
    ///                                     sealed caliper toward the pedal)
    ///   iso=1, dump=0, motor<=0 → HOLD   (freeze previous brake torque)
    ///   iso=1, dump=1           → DUMP   (release toward zero)
    ///   iso=0, dump=1           → invalid; treated as APPLY
    /// The BTCM keeps the iso sealed for the whole anti-lock event, so its
    /// re-apply arrives as iso=1 with the restore lead driven (electricsim
    /// docs/3d_sim_contract.md §2.4).
    struct AbsPhaseFront {
        enum class Phase { APPLY, HOLD, DUMP };
        Phase fl       = Phase::APPLY;
        Phase fr       = Phase::APPLY;
        bool  fl_fresh = false;   ///< BTCM alive and FL actuator state ever seen
        bool  fr_fresh = false;   ///< BTCM alive and FR actuator state ever seen
    };

    /// Return the current per-wheel ABS phase for the front axle.
    /// "BTCM alive" means a valid $91 BTCM Data Response was decoded off
    /// GM8192_BTCM_TX within freshness_window. A wheel is APPLY and stale
    /// (!fresh) while the BTCM is not alive or its actuator state was never seen.
    AbsPhaseFront GetAbsPhaseFront(
        std::chrono::milliseconds freshness_window) const;

    /// Rear EMB motor commands from BTCM: the rear apply motors' apply and
    /// release leads (BTCM_REAR_EMB_{LR,RR}_{APPLY,RELEASE}), apply minus
    /// release. Float in [-1, +1]: +1=apply, 0=undriven, -1=release.
    /// fresh = true when the BTCM is alive (a valid $91 within
    /// freshness_window, as GetAbsPhaseFront) and the wheel's leads were seen.
    struct RearEmbCmd {
        float lr        = 0.0f;
        float rr        = 0.0f;
        bool  lr_fresh  = false;
        bool  rr_fresh  = false;
        /// Park latch motor drive per corner (BTCM_REAR_PARK_*): +1 latch
        /// lead, -1 unlatch lead, 0 undriven.
        std::int8_t lr_latch = 0;
        std::int8_t rr_latch = 0;
    };
    RearEmbCmd GetRearEmbCmd(
        std::chrono::milliseconds freshness_window) const;

    /// Per-front-wheel cylinder pressure published by BTCM on the chassis
    /// bus (IDs 4153 FL / 4154 FR, float32 LE, kPa).  This is the
    /// post-modulator pressure measured downstream of the iso/dump
    /// solenoid pair — distinct from the master-cylinder pressure
    /// (kSigChassisBrakeMasterPressureKpa = 4074) that ev1sim itself
    /// publishes upstream.  While fresh, each front caliper brakes on it
    /// (SimApp::ApplyAbsFrontBrake, FrontCaliperBrake.h).
    /// fresh = true when the BTCM is alive per the freshness_window AND its
    /// wheel-hydraulics pass wrote the cell within kBtcmHydraulicsFeedWindow.
    struct FrontWheelCylinderPressures {
        float fl_kpa  = 0.0f;
        float fr_kpa  = 0.0f;
        bool  fl_fresh = false;
        bool  fr_fresh = false;
    };
    FrontWheelCylinderPressures GetFrontWheelCylinderPressuresKpa(
        std::chrono::milliseconds freshness_window) const;

    /// How long a written cylinder pressure stays current with no new write:
    /// the stale-after threshold the producer's contract gives the ev1sim
    /// side for these cells (electricsim src/io/ev1_chassis_signals.hpp,
    /// 4153/4154). The BTCM writes them every pass (about 17 ms of sim time
    /// under the co-sim barrier), so this is many passes.
    static constexpr std::chrono::milliseconds kBtcmHydraulicsFeedWindow{200};

    // ---------------------------------------------------------------------
    // Endpoint registry (static — stable across instances)
    // ---------------------------------------------------------------------
    static const Endpoint* Endpoints();
    static int             EndpointCount();
    static const Endpoint* FindEndpoint(std::uint32_t signal_id);

    /// Incoming wiper motor command (ID 4080, chassis segment).
    /// Received from RHJB. uint8 enum: 0=OFF, 1=INT, 2=LOW, 3=HIGH.
    /// Returns 0xFF if never received.
    std::uint8_t GetWiperMotorCommand() const;
    bool         HasReceivedWiperMotorCommand() const;

    /// Throttle command from PIM (ID 4073, chassis segment) — q8 throttle.
    /// q8=0 → zero throttle, q8=255 → full throttle.
    /// fresh = true when the last update arrived strictly within freshness_window
    /// (so a zero-length window is always stale).
    /// ever_received = true after the first message; false on a cold start.
    /// Used by SimApp::ApplyElectronicsThrottle() to decide whether to
    /// override the local pedal in "electronics" drive mode.
    struct ThrottleCmd {
        std::uint8_t q8            = 0xFFu;
        bool         fresh         = false;
        bool         ever_received = false;
    };
    ThrottleCmd GetThrottleCmd(
        std::chrono::milliseconds freshness_window) const;

    /// Steering command (ID 4076, chassis segment) — float32 normalized -1..+1
    /// (positive = left, matching DriverCommand.steering).  Symmetric with the
    /// throttle path: used by SimApp::ApplyElectronicsSteering() to override the
    /// local steering in "electronics" drive mode when fresh.  Allocated
    /// ev1sim-side first (no external sim producer yet — a closed-loop / rig
    /// steering input, distinct from the PSCM power-steering pump peripheral).
    struct SteeringCmd {
        float value         = 0.0f;
        bool  fresh         = false;
        bool  ever_received = false;
    };
    SteeringCmd GetSteeringCmd(
        std::chrono::milliseconds freshness_window) const;

    /// Incoming washer pump command (ID 4081, chassis segment).
    /// Received from RHJB. true = pump active, false = idle.
    bool GetWasherPumpCommand() const;
    bool HasReceivedWasherPumpCommand() const;

    /// Door lock commands. The RSA no longer publishes them (the latches follow
    /// the lock-motor legs), so these return 0xFF / false; kept for the VAT
    /// CSV writer's door_lock_cmd_* columns.
    /// side: 0=driver, 1=passenger.
    std::uint8_t GetDoorLockCmd(int side) const;
    bool         HasReceivedDoorLockCmd(int side) const;

    /// Each window motor's command, decoded every tick from its UP / DOWN legs
    /// at the junction blocks (WireTruthChassis::window_motor_cmd).
    /// uint8: 0=stop, 1=up, 2=down.  Returns 0xFF if never received.
    /// side: 0=driver, 1=passenger.
    std::uint8_t GetPowerWindowMotor(int side) const;
    bool         HasReceivedPowerWindowMotor(int side) const;

    /// Interior lamps, read every tick from their conductor cells at the
    /// RHJB (WireTruthChassis::dilm_four_bar_lamp / dilm_mirror_lamp):
    /// true = lit. lamp: 0 = four-bar lamp, 1 = inside-mirror map lamp.
    /// false until received.
    bool GetInteriorLamp(int lamp) const;
    bool HasReceivedInteriorLamp(int lamp) const;

    /// The RHJB's interior-lamp dimming level (ID 4186, CHASSIS_RHJB_DILM_LEVEL):
    /// 0 = off .. 255 = full. 0 until received.
    std::uint8_t GetDilmLevel() const;
    bool         HasReceivedDilmLevel() const;

    /// Whether current flows through each climate load (compressor, heated
    /// windshield, both rear defog grids, radiator fan), read every tick from
    /// the solver's conductor cells (ClimateLoads.h). nullopt until received.
    std::optional<bool> GetClimateLoad(ev1sim::ClimateLoad load) const;
    /// What the off-board charger reports, read every tick from its
    /// CHASSIS_CHARGER_* cells (ChargerStatus.h). Each field nullopt until
    /// the charger has written it.
    const ev1sim::ChargerStatus& GetChargerStatus() const;

    /// The climate readout (ClimateReadout.h), read every tick; a reading
    /// keeps its last value until written again, nullopt until first written.
    const ev1sim::ClimateReadings& GetClimateReadings() const;
    /// The drive and power readout (DriveReadout.h), read every tick; a
    /// reading keeps its last value until written again, nullopt until first
    /// written.
    const ev1sim::DriveReadings& GetDriveReadings() const;

    /// Incoming HVAC blower level from HTCM (ID 4082, chassis segment).
    /// uint8: 0=OFF, 1=LOW, 2=MED, 3=HIGH.  Returns 0xFF if never received.
    std::uint8_t GetHvacBlowerLevel() const;
    bool         HasReceivedHvacBlowerLevel() const;

    /// Incoming defrost grid active flag from HTCM (ID 4083, chassis segment).
    /// bool: true = rear defrost grid energised.  Returns false if never received.
    bool GetDefrostGridActive() const;
    bool HasReceivedDefrostGridActive() const;

    /// Incoming RSA shift-blocked cue (ID 4088, chassis segment).
    /// Published by RSA when a P→non-P shift is refused (brake switch not pressed).
    /// Level signal: true while the driver holds a non-PARK request without brake.
    /// bool: true = shift blocked, false = no block.  Returns false if never received.
    bool GetRsaShiftBlocked() const;
    bool HasReceivedRsaShiftBlocked() const;

    /// The BTCM's retard-request duty as it reaches the PIM
    /// (PIM_RETARD_REQUEST_IN), Q8 percent 0..25600 — the BTCM asking the
    /// propulsion side for generator regen torque (@source:manual brakes-313).
    /// 0 until first received.
    std::uint16_t GetBtcmRetardRequestDutyQ8() const;
    bool          HasReceivedBtcmRetardRequestDuty() const;

    /// TJB rear-lamp branches, downstream of the trunk junction block's RUN1
    /// gate (chassis 4198/4199 tail L/R, 4203/4204 stop L/R).
    /// branch: 0=LR tail, 1=RR tail, 2=LR stop, 3=RR stop.
    bool GetTjbLampBranch(int branch) const;
    bool HasReceivedTjbLampBranch() const;

    /// Incoming door-lock motor leg drives from RHJB (IDs 4182-4185, chassis segment).
    /// RHJB's dual-H-bridge drives both door-lock motors in lockstep; each motor
    /// has a LOCK leg and an UNLOCK leg.  leg index: 0=LH lock, 1=LH unlock,
    /// 2=RH lock, 3=RH unlock.  bool: true = leg energised.  Out-of-range → false.
    /// Consumed by ev1sim::DoorLockMotor (×2).
    bool GetDoorLockMotorDrive(int leg) const;
    bool HasReceivedDoorLockMotorDrive(int leg) const;

    /// Outgoing door-lock switch contacts (IDs 4170-4173, chassis segment) →
    /// RHJB.  The door-mounted rockers modelled by ev1sim::DoorLockSwitch (×2);
    /// each contact is momentary and the DLM one-shots on the RISING edge, so
    /// these are the stimulus that makes the motor legs above move at all.
    /// Published on change each tick.  Contact index matches the leg index:
    /// 0=LH lock, 1=LH unlock, 2=RH lock, 3=RH unlock.
    void SetDoorLockSwitchContacts(bool lh_lock, bool lh_unlock,
                                   bool rh_lock, bool rh_unlock);
    /// Last value latched by SetDoorLockSwitchContacts.  Out-of-range → false.
    bool GetDoorLockSwitchContact(int contact) const;

    /// Incoming turn/hazard tick sounder drive (ID 4096; electricsim's
    /// TURN_TICK_SOUNDER_DRIVE, wire id 1741).  true while the LHJB drives the
    /// sounder X56 for the ON half of a flash.  Returns false if never
    /// received.  Consumed by ev1sim::Sounder.
    bool GetSounderPiezoDrive() const;
    bool HasReceivedSounderPiezoDrive() const;

    /// The PSCM steering gear's hydraulic force on the rack (ID 4206, chassis
    /// segment, float32 N, positive steers left) and whether the handwheel
    /// still reaches the pinion (ID 4207, bit). nullopt until first received.
    /// Consumed by ev1sim::SteeringRack.
    std::optional<double> GetPscmRackAssistForceN() const;
    std::optional<bool>   GetPscmSteeringLinkageIntact() const;

    /// Incoming power-steering pump speed command from PSCM (ID 4097, chassis segment).
    /// uint8 q8: 0=stopped, 255=full.  Returns 0xFF if never received.
    /// Consumed by ev1sim::PowerSteeringPumpMotor.
    std::uint8_t GetSteeringPumpSpeedCmdQ8() const;
    bool         HasReceivedSteeringPumpSpeedCmd() const;

    /// Outgoing power-steering pump HV interlock-closed (ID 4098, chassis segment).
    /// The pump motor body closes the molex.D/E HV interlock loop while present;
    /// PSCM senses this as interlock-closed.  Published on change; defaults true
    /// (motor present).  Set false for fault injection (motor unplugged).
    void SetSteeringPumpInterlockClosed(bool closed);

    /// Outgoing power-steering pump motor case temperature, uint16 Q8 °C
    /// (CHASSIS_PS_MOTOR_CASE_TEMP_Q8, the case sense the PSCM's 150 °C switch
    /// reads).  Unwritten until the first call — the PSCM reads unwritten as
    /// "no pump peripheral" and runs its own thermal model — then level-held
    /// every tick, so the PSCM's freshness window sees a live producer.
    void SetSteeringPumpCaseTempQ8(std::uint16_t q8);

    /// Outgoing HVAC driver-control requests (IDs 4124-4128, chassis segment) →
    /// HTCM.  Latched by these setters; published on change each tick.  Mirror of
    /// ev1sim::HvacControls.  Encodings: setpoint float32 °C; fan/mode
    /// uint8 enums (fan 0=OFF/1=LOW/2=MED/3=HIGH, mode 0=FACE/1=BILEVEL/2=FEET/
    /// 3=DEFROST); ac/defrost uint8 bool.
    void SetHvacTempSetpointC(float setpoint_c);
    void SetHvacFanRequest(std::uint8_t level);
    void SetHvacModeRequest(std::uint8_t mode);
    void SetHvacAcRequest(bool on);
    void SetHvacDefrostRequest(bool on);

    /// Outgoing door-lock STATE feedback (IDs 4165-4167, chassis segment) →
    /// external sim.  The resulting latched state of ev1sim::DoorLocks
    /// (driver/passenger/trunk; true = LOCKED), published on change each tick so
    /// an RSA/IPC central-locking consumer can confirm the actuated state.
    void SetDoorLockState(bool driver_locked, bool passenger_locked, bool trunk_locked);

    /// Incoming IPC seatbelt telltale — driver seat (ID 4130, chassis segment).
    /// Published by IPC when the driver seat is unbuckled AND speed > ~8 km/h.
    /// bool: true = lamp on (unbuckled at speed), false = lamp off.
    /// Returns false if never received.
    bool GetIpcSeatbeltTelltaleDriver() const;
    bool HasReceivedIpcSeatbeltTelltaleDriver() const;

    /// Incoming IPC trip distance (ID 4132, chassis segment).
    /// Published by IPC controller on change (epsilon ~0.5 m) after each supervisor tick.
    /// float32 LE, metres.
    /// Returns -1.0f (sentinel) if never received.
    float GetIpcTripDistanceM() const;
    bool  HasReceivedIpcTripDistance() const;

    /// Incoming IPC brake telltale (ID 4134, chassis segment).
    /// Published by IPC when the BTCM reports brake_ind (DTC 42).
    /// bool: true = lamp on, false = lamp off.  Returns false if never received.
    bool GetIpcBrakeTelltale() const;
    bool HasReceivedIpcBrakeTelltale() const;

    /// Incoming IPC park brake telltale (ID 4135, chassis segment).
    /// Published by IPC when the BTCM reports park_brake_ind (DTC 44).
    /// bool: true = lamp on, false = lamp off.  Returns false if never received.
    bool GetIpcParkBrakeTelltale() const;
    bool HasReceivedIpcParkBrakeTelltale() const;

    /// Incoming IPC antilock telltale (ID 4136, chassis segment).
    /// Published by IPC when the BTCM reports antilock_ind (DTC 41).
    /// bool: true = lamp on, false = lamp off.  Returns false if never received.
    bool GetIpcAntilockTelltale() const;
    bool HasReceivedIpcAntilockTelltale() const;

    /// Incoming IPC low-traction telltale (ID 4137, chassis segment).
    /// Published by IPC when the BTCM reports low_trac_ind (DTC 43).
    /// bool: true = lamp on, false = lamp off.  Returns false if never received.
    bool GetIpcLowTracTelltale() const;
    bool HasReceivedIpcLowTracTelltale() const;

    /// Incoming IPC airbag telltale (ID 4138, chassis segment).
    /// Published by IPC when ipc_supervisor_set_airbag_input(true) is active (DTC 40).
    /// bool: true = lamp on, false = lamp off.  Returns false if never received.
    bool GetIpcAirBagTelltale() const;
    bool HasReceivedIpcAirBagTelltale() const;

    /// Incoming IPC service-now telltale (ID 4140, chassis segment).
    /// Published by IPC when SERVICE_NOW DTC is active (DTCs 31/33/35 via HTCM/PCM/BPM).
    /// bool: true = lamp on, false = lamp off.  Returns false if never received.
    bool GetIpcServiceNowTelltale() const;
    bool HasReceivedIpcServiceNowTelltale() const;

    /// Incoming IPC check-messages telltale (ID 4141, chassis segment).
    /// Aggregate: any comm-loss DTC, any telltale-request DTC, or any BTCM indicator DTC.
    /// bool: true = lamp on, false = lamp off.  Returns false if never received.
    bool GetIpcCheckMessagesTelltale() const;
    bool HasReceivedIpcCheckMessagesTelltale() const;

    /// Incoming IPC temp telltale (ID 4142, chassis segment).
    /// Published by IPC when TEMP DTC is active (DTCs 32/34/36 via HTCM/PCM/BPM).
    /// bool: true = lamp on, false = lamp off.  Returns false if never received.
    bool GetIpcTempTelltale() const;
    bool HasReceivedIpcTempTelltale() const;

    /// Incoming IPC battery-life telltale (ID 4143, chassis segment).
    /// Published by IPC when DTC 38 is active via IPC_REQ_BATTERY_LIFE_FROM_BPM.
    /// bool: true = lamp on, false = lamp off.  Returns false if never received.
    bool GetIpcBatteryLifeTelltale() const;
    bool HasReceivedIpcBatteryLifeTelltale() const;

    /// Incoming IPC reduced-performance telltale (ID 4144, chassis segment).
    /// Published by IPC when DTC 37 is active via IPC_REQ_REDUCED_PERF_FROM_PCM.
    /// bool: true = lamp on, false = lamp off.  Returns false if never received.
    bool GetIpcReducedPerfTelltale() const;
    bool HasReceivedIpcReducedPerfTelltale() const;

    /// Incoming IPC check-tire-pressure telltale (ID 4145, chassis segment).
    /// Published by IPC when DTC 39 is active via IPC_REQ_CHECK_TIRE_PRESS_FROM_RSA.
    /// bool: true = lamp on, false = lamp off.  Returns false if never received.
    bool GetIpcCheckTirePressTelltale() const;
    bool HasReceivedIpcCheckTirePressTelltale() const;

    /// Incoming PIM cruise-control active flag (ID 5360, main harness segment).
    /// Published by PIM each tick on change.
    /// bool: true = cruise ACTIVE (engaged), false = STANDBY or OFF.
    /// Returns false if never received.
    /// The SDM's fire commands (SDM_DRIVER/PASSENGER_SQUIB_FIRE): false
    /// until first received.
    bool GetSdmDriverSquibFire() const;
    bool GetSdmPassengerSquibFire() const;
    bool HasReceivedSdmSquibFire() const;

    bool GetPimCruiseActive() const;
    bool HasReceivedPimCruiseActive() const;

    /// Incoming PIM cruise-control setpoint (ID 5361, main harness segment).
    /// float32 LE, target speed in m/s.  Non-zero while ACTIVE or STANDBY;
    /// zero only when state == OFF (setpoint fully cleared).
    /// Returns 0.0f if never received.
    float GetPimCruiseSetpointMps() const;
    bool  HasReceivedPimCruiseSetpointMps() const;

    /// The PIM's coast-down drag and braking regen (CHASSIS_PIM_COAST_DRAG_NM),
    /// Nm at the motor shaft, >= 0, opposing rotation. nullopt until the PIM
    /// has written it, and again once it has not written it for
    /// kPimCoastDragFeedWindow: the PIM writes it every powered pass, and a
    /// dark PIM's inverter makes no torque.
    std::optional<float> GetPimCoastDragNm() const;
    static constexpr std::chrono::milliseconds kPimCoastDragFeedWindow{200};

    /// The wiper blades' position from the RHJB's wiper-motor plant
    /// (CHASSIS_WIPER_SWEEP_POSITION): percent of one full sweep cycle, 0 =
    /// park, 50 = end of sweep. nullopt until the RHJB has written it.
    std::optional<std::uint8_t> GetWiperSweepPositionPct() const;

    /// What the instrument cluster shows (docs/ipc_rsa_display_plan.md Phase 1):
    /// the GM-8192 frames BusSnoop decoded off the module TX cells, fresh as of
    /// the current sim time, plus the IPC's own lamps (4130-4145) copied from
    /// the telltale cells this connector already consumes. A lamp whose cell
    /// was never written stays nullopt; frame groups are empty without the
    /// substrate or before their first frame.
    ev1sim::DashSnapshot GetDashSnapshot() const;

    /// The RSA's BTSI solenoid energised (the shift lever free to leave P),
    /// read off CHASSIS_RSA_BTSI_ENERGISED; nullopt until the wire carries it.
    std::optional<bool> GetRsaBtsiEnergised() const;

    /// Incoming Auto Disconnect main HV contactor state (ID 5224, main
    /// harness segment).  Published by the AD controller on change.
    /// bool: true = main contactor commanded closed (HV bus energized from
    /// the pack).  Returns false if never received.
    bool GetAdMainContactorClosed() const;
    bool HasReceivedAdMainContactor() const;

    /// Incoming Auto Disconnect precharge relay state (ID 5225, main
    /// harness segment).  Published by the AD controller on change.
    /// bool: true = precharge relay commanded closed (DC link charging
    /// through the precharge resistor).  Returns false if never received.
    bool GetAdPrechargeRelayClosed() const;
    bool HasReceivedAdPrechargeRelay() const;

    /// Latched precharge participation flag (derived from ID 5225, main
    /// harness segment).  Returns true once the precharge relay has ever
    /// been observed closed, and stays true thereafter — a sticky witness
    /// that alias-proofs a brief relay-closed transient the periodic stats
    /// sampler could otherwise step over.  Returns false if never received.
    bool GetAdPrechargeParticipated() const;

    /// Incoming Auto Disconnect state-machine state (ID 5230, main harness
    /// segment).  uint32 enum published by the AD controller on change:
    /// 0 = OK (main closed), 6 = capacitor precharge in progress,
    /// 7 = precharge failed (latched), others = fault/commanded-open states.
    /// Returns 0 if never received — gate with HasReceivedAdStateEnum().
    std::uint32_t GetAdStateEnum() const;
    bool          HasReceivedAdStateEnum() const;

    /// HV isolation-loss chain witnesses (BL-2026-07-18-hv-isolation-loss-vat).
    /// Each returns 0 / false until first received.
    ///  - AD isolation detector measurand: where chassis sits between the HV
    ///    leads, permille of pack voltage from HV+ (AD_ISOLATION_CHASSIS_REF_
    ///    PERMILLE; 500 = balanced; the printed trip is < 300 or > 700).
    std::uint32_t GetAdIsolationChassisRefPermille() const;
    bool          HasReceivedAdIsolationChassisRefPermille() const;
    ///  - AD active-DTC bitmap (CHASSIS_AD_ACTIVE_DTC_BITMAP, bit code-1);
    ///    DTC 003 = isolation loss.
    std::uint32_t GetAdActiveDtcBitmap() const;
    ///  - BPM AUTO DISCONNECT family bitmap (CHASSIS_BPM_AD_DTC_BITMAP, bit
    ///    code-272); DTC 279 = AD isolation fault (batt-714).
    std::uint16_t GetBpmAdDtcBitmap() const;

    /// HV rail sag witnesses (electricsim weak-pack HV sag VAT case). Each
    /// value is 0 until first received; HasReceived* says whether it has been.
    ///  - HV_BUS_VOLTAGE_MV: the DC-link rail at the PIM, mV.
    std::uint32_t GetHvBusVoltageMv() const;
    bool          HasReceivedHvBusVoltageMv() const;
    ///  - HV_BUS_PACK_CURRENT_MA: current leaving the pack through the AD
    ///    contactors, signed mA (discharge positive, regen/charge negative).
    std::int32_t  GetHvBusPackCurrentMa() const;
    bool          HasReceivedHvBusPackCurrentMa() const;
    ///  - BPM_PACK_VOLTAGE / BPM_PACK_CURRENT: the pack's own terminal voltage
    ///    (V) and shunt current (A, signed), decoded from Q8.
    float         GetBpmPackVoltageV() const;
    bool          HasReceivedBpmPackVoltageV() const;
    float         GetBpmPackCurrentA() const;
    bool          HasReceivedBpmPackCurrentA() const;
    ///  - CHASSIS_PIM_ACTIVE_DTC_BITMAP_LO/HI: whether PIM DTC `code`
    ///    (1..128) is active. false for any other code or before first receipt.
    bool          IsPimDtcActive(unsigned code) const;
    bool          HasReceivedPimActiveDtcBitmap() const;
    ///  - SERVICE SOON telltale (CHASSIS_IPC_SERVICE_SOON_TELLTALE, circuit
    ///    1885, PCM-grounded — elec-296).
    bool          GetIpcServiceSoonTelltale() const;
    ///  - WAIT telltale (CHASSIS_IPC_WAIT_TELLTALE, circuit 2029, IPC-grounded
    ///    while the AD is open — elec-488, prop-106).
    bool          GetIpcWaitTelltale() const;
    ///  - the IPC's command to ground circuit 2029 (IPC_ES_WAIT_TT_DRV).
    bool          GetIpcWaitDrive() const;
    // The APM's 12 V status code the HTCM reads (WireTruthChassis::apm_12v_status_code).
    std::uint8_t  GetApm12vStatusCode() const;
    bool          HasReceivedApm12vStatusCode() const;

    /// Current vehicle speed from the ev1sim physics model (m/s).
    /// Derived from the VehicleState snapshot set each tick via SetVehicleState().
    /// Returns -1.0f if SetVehicleState() has never been called.
    /// This is ev1sim's own output (ID 4100); no bus subscription required.
    float GetVehicleSpeedMps() const;
    bool  HasVehicleSpeed() const;

    /// Current front road-wheel steering angle from the ev1sim physics model
    /// (radians; positive = left, per Chrono's GetSteeringAngle convention).
    /// Derived from the VehicleState snapshot (SetVehicleState).  Returns 0 if
    /// SetVehicleState() has never been called — gate with HasVehicleState().
    float GetSteeringAngleRad() const;
    /// True once SetVehicleState() has been called at least once.
    bool  HasVehicleState() const;

    // ---------------------------------------------------------------------
    // Test hooks — feed the connector synthetic signal values as though a
    // producer had written them to the WireTable.  Used by unit tests; not
    // part of the runtime path.
    // ---------------------------------------------------------------------
    void DebugInjectDelta(std::uint32_t signal_id, bool value);

    /// Inject a uint8 signal value (e.g. wiper motor command).
    /// Used by unit tests; not part of the runtime path.
    void DebugInjectU8(std::uint32_t signal_id, std::uint8_t value);

    /// Inject a float signal value (rear EMB motor commands, cruise setpoint, etc.).
    /// Updates the corresponding state field + timestamp so freshness-window
    /// logic works correctly.  Used by unit tests.
    void DebugInjectFloat(std::uint32_t signal_id, float value);

    /// Inject a uint32 signal value (BPM pack voltage, etc.).
    /// Used by unit tests; not part of the runtime path.
    void DebugInjectU32(std::uint32_t signal_id, std::uint32_t value);

    /// Inject a uint16 signal value (BTCM retard-request duty, etc.).
    /// Used by unit tests; not part of the runtime path.
    void DebugInjectU16(std::uint32_t signal_id, std::uint16_t value);

    /// Inject the PIM's coast-down drag (CHASSIS_PIM_COAST_DRAG_NM has no
    /// signal id).  Used by unit tests; not part of the runtime path.
    void DebugInjectPimCoastDragNm(float drag_nm);

    /// Inject one BTCM brake motor's two lead levels, each a fraction of full
    /// drive 0..1 (drive = restore on a front modulator, apply on a rear
    /// motor), as Tick reads them off the wire.  Used by unit tests; not part
    /// of the runtime path.
    void DebugInjectBtcmMotorLeads(BrakeMotor motor, float drive, float release);
    /// Test hook: set a rear park latch motor's drive (+1 latch, -1 unlatch,
    /// 0 undriven), as the solver's BTCM_REAR_PARK_* leads would.
    void DebugInjectBtcmParkLatch(bool left, std::int8_t drive);

    /// Feed one already-framed GM-8192 frame (ID + payload, SumCheck verified)
    /// through the same BusSnoop decode Tick uses, at the current sim time. A
    /// valid $91 BTCM Data Response here is what makes the BTCM alive. Used by
    /// unit tests; not part of the runtime path.
    void DebugInjectBusFrame(std::uint8_t id, const std::uint8_t* payload, std::uint8_t n);

    /// Inject the wiper blade position (CHASSIS_WIPER_SWEEP_POSITION has no
    /// signal id).  Used by unit tests; not part of the runtime path.
    void DebugInjectWiperSweepPositionPct(std::uint8_t pct);

private:
    // A valid $91 BTCM Data Response decoded within freshness_window of now.
    bool BtcmAlive(std::chrono::milliseconds freshness_window) const;

    Options m_opts;

    struct State;
    std::unique_ptr<State> m_state;
};
