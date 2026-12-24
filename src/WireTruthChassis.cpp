// WireTruthChassis implementation. See WireTruthChassis.h for the contract.
//
// @design 2026-06-15 — wire-truth migration kickoff (proof-of-life batch).

#include "WireTruthChassis.h"

#if defined(EV1SIM_HAVE_WIRE_TRUTH)

// Real implementation: attach the external sim's shared WireTable. These headers
// come from the external sim's source tree (compiled into the wire-substrate library
// static lib); the include root is ${ELECTRICSIM_DIR}/src/io.
#include "topology/env_open.hpp"          // electricsim::topology::try_open_from_env
#include "topology/topology_generated.h"  // kTopologyHash, kWireHORN_DRIVE_LINE_*
#include "wire_table.hpp"                 // electricsim::io::WireTable
#include "WireTruthIds.h"                 // ProducerWireId

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <unordered_map>
#include <utility>

// Use the topology namespace for kWire* constants.
using namespace electricsim::topology;
using electricsim::io::WireId;
using electricsim::io::WireType;

// ---------------------------------------------------------------------------
// ReadOnlyWireId — the ONE way a ConductorId becomes a numeric id in ev1sim.
//
// The external sim's topology now emits conductor cells as a distinct type with no
// write overload, so that a module cannot state that its own feed is hot: a
// conductor's energisation is an OUTPUT of the solver, not a claim any peer makes
// about itself. ev1sim is downstream of that solver and CONSUMES conductor cells
// (lamp feeds, telltales, horn drive) — reading them is legitimate and is the
// whole reason ev1sim attaches at all.
//
// But ev1sim's read accessors take a plain numeric id, because at runtime the ids
// arrive from the consumer registry rather than as constants. So a conversion has
// to exist somewhere. This is it, and it is deliberately shaped so it cannot
// become a write:
//
//   * It is named for what it authorises. A future reader reaching for it to build
//     a write has to type "ReadOnly" to do it.
//   * It is the ONLY place in src/ that names the conductor type — enforced by
//     tests/check_conductor_discipline.sh, a ratchet that fails on != so a second
//     site cannot be introduced by netting one against a deleted legitimate use.
//   * The write path refuses conductor cells at runtime regardless (see
//     RefuseConductorWrite below), so even reaching a numeric conductor id does
//     not buy a write.
//
// The type-split's guarantee is preserved where it matters: there is no expression
// in ev1sim that writes a conductor cell.
static constexpr WireId ReadOnlyWireId(electricsim::io::ConductorId id) {
    return static_cast<WireId>(id);
}

// EffectWireId — the numeric id of a `class: effect` cell, for the same
// registry-driven read path. An effect (a lamp lit, a blower turning, a motor's
// current) is written by its load only while the load holds power; ev1sim reads
// the outcome. ev1sim's producer path never takes an effect id, so this
// conversion feeds reads only.
static constexpr WireId EffectWireId(electricsim::io::EffectId id) {
    return static_cast<WireId>(id);
}

namespace ev1sim {

// ---------------------------------------------------------------------------
// Producer registry — maps every ev1sim-produced ring signal_id to the
// corresponding external WireId + WireType.  Using the real kWire* constants from
// topology_generated.h is the drift guard: a renamed/removed constant fails
// to compile, forcing this table to be updated in lockstep with the topology.
// @design 2026-06-15 — table-driven dual-write (Phase C-b producer batch).
// ---------------------------------------------------------------------------
struct ProducerCell {
    template <typename Id>
    constexpr ProducerCell(Id id, WireType type) : wire_id(ProducerWireId(id)), wire_type(type) {}

    WireId   wire_id;
    WireType wire_type;
};

static const std::unordered_map<std::uint32_t, ProducerCell>& ProducerRegistry() {
    static const std::unordered_map<std::uint32_t, ProducerCell> kRegistry = {
        // The driver's switches are contacts (element_state cells, 1 = the
        // contact is closed): ev1sim closes them and the external sim's wiring
        // solver carries each one to the module pins it feeds. The signal ids
        // are ev1sim's handles for them, the same pairing the external sim's
        // combination-switch bridge uses (hardware/combo_switch/host/
        // bridge_channel_map.hpp).
        // Hood and trunk ajar switches (bit)
        {4030U, {kWirePANEL_AJAR_HOOD,              WireType::kBit}},
        {4031U, {kWirePANEL_AJAR_TRUNK,             WireType::kBit}},
        // Door jamb switches, closed while the door is open
        {4032U, {kWireDRIVER_ES_DOOR_JAMB_LH_SWITCH, WireType::kBit}},
        {4033U, {kWireDRIVER_ES_DOOR_JAMB_RH_SWITCH, WireType::kBit}},
        // Headlamp switch contacts
        {4040U, {kWireDRIVER_ES_LOW_BEAM_SWITCH,     WireType::kBit}},
        {4041U, {kWireDRIVER_ES_FLASH_TO_PASS_SWITCH, WireType::kBit}},
        {4042U, {kWireDRIVER_ES_PARK_LAMP_SWITCH,    WireType::kBit}},
        // Turn/hazard switch and horn pad contacts
        {4043U, {kWireDRIVER_ES_TURN_RIGHT_SWITCH,  WireType::kBit}},
        {4044U, {kWireDRIVER_ES_TURN_LEFT_SWITCH,   WireType::kBit}},
        {4045U, {kWireDRIVER_ES_HAZARD_SWITCH,      WireType::kBit}},
        {4046U, {kWireDRIVER_ES_HORN_SWITCH,        WireType::kBit}},
        // Cruise stalk contacts
        {4047U, {kWireDRIVER_ES_CRUISE_SET_COAST_SWITCH,   WireType::kBit}},
        {4048U, {kWireDRIVER_ES_CRUISE_RESUME_ACCEL_SWITCH, WireType::kBit}},
        {4049U, {kWireDRIVER_ES_CRUISE_ON_SWITCH,          WireType::kBit}},
        // PRND switch channels, 1 = the line reads high
        {4050U, {kWireDRIVER_ES_PRND_A,             WireType::kBit}},
        {4051U, {kWireDRIVER_ES_PRND_B,             WireType::kBit}},
        {4052U, {kWireDRIVER_ES_PRND_C,             WireType::kBit}},
        {4053U, {kWireDRIVER_ES_PRND_D,             WireType::kBit}},
        // PRND switch #2 PARK contact (circuit 275 to the BPM and RSA)
        {5142U, {kWireDRIVER_ES_PARK_SELECT_SWITCH, WireType::kBit}},
        // Wiper/washer stalk contacts
        {4054U, {kWireDRIVER_ES_WIPER_DELAY_SWITCH,   WireType::kBit}},
        {4055U, {kWireDRIVER_ES_WIPER_REQUEST_SWITCH, WireType::kBit}},
        {4056U, {kWireDRIVER_ES_WIPER_HI_SWITCH,      WireType::kBit}},
        {4057U, {kWireDRIVER_ES_WASHER_SWITCH,        WireType::kBit}},
        // Charge paddle fully inserted, closing the receptacle's coupler-present
        // and wake-up contacts
        {4060U, {kWireDRIVER_ES_CHARGE_COUPLER_MATED, WireType::kBit}},
        // Motor state (float32)
        {4070U, {kWireCHASSIS_MOTOR_RPM,            WireType::kFloat32}},
        {4071U, {kWireCHASSIS_MOTOR_TORQUE_NM,      WireType::kFloat32}},
        // Brake master pressure (float32)
        {4074U, {kWireCHASSIS_BRAKE_MASTER_PRESSURE_KPA, WireType::kFloat32}},
        // Sim-time master clock (uint64)
        {4075U, {kWireCHASSIS_SIM_TIME_NS,          WireType::kUint64}},
        // Ambient environment (float32)
        {4090U, {kWireCHASSIS_AMBIENT_TEMP_C,       WireType::kFloat32}},
        {4091U, {kWireCHASSIS_AMBIENT_HUMIDITY_PCT, WireType::kFloat32}},
        // Vehicle dynamics (float32)
        {4100U, {kWireCHASSIS_SPEED_MPS,            WireType::kFloat32}},
        {4101U, {kWireCHASSIS_ACCEL_LONG,           WireType::kFloat32}},
        {4102U, {kWireCHASSIS_ACCEL_LAT,            WireType::kFloat32}},
        {4114U, {kWireCHASSIS_ACCEL_VERT,           WireType::kFloat32}},
        {4103U, {kWireCHASSIS_YAW_RATE,             WireType::kFloat32}},
        {4104U, {kWireCHASSIS_APPLIED_THROTTLE,     WireType::kFloat32}},
        {4105U, {kWireCHASSIS_APPLIED_FRONT_BRAKE,  WireType::kFloat32}},
        {4106U, {kWireCHASSIS_APPLIED_REAR_BRAKE,   WireType::kFloat32}},
        {4107U, {kWireCHASSIS_FRONT_BRAKE_PRESSURE, WireType::kFloat32}},
        {4108U, {kWireCHASSIS_REAR_BRAKE_POSITION,  WireType::kFloat32}},
        {4109U, {kWireCHASSIS_STEERING_TORQUE,      WireType::kFloat32}},
        {4110U, {kWireCHASSIS_WHEEL_OMEGA_FL,       WireType::kFloat32}},
        {4111U, {kWireCHASSIS_WHEEL_OMEGA_FR,       WireType::kFloat32}},
        {4112U, {kWireCHASSIS_WHEEL_OMEGA_RL,       WireType::kFloat32}},
        {4113U, {kWireCHASSIS_WHEEL_OMEGA_RR,       WireType::kFloat32}},
        {4120U, {kWireCHASSIS_SLIP_RATIO_FL,        WireType::kFloat32}},
        {4121U, {kWireCHASSIS_SLIP_RATIO_FR,        WireType::kFloat32}},
        {4122U, {kWireCHASSIS_SLIP_RATIO_RL,        WireType::kFloat32}},
        {4123U, {kWireCHASSIS_SLIP_RATIO_RR,        WireType::kFloat32}},
        // NOTE: HV bus 4155-4157 and charge-wake 4187 are intentionally ABSENT.
        // They are externally-produced cells — topology.yaml gives them a
        // `driver:` (hv_bus_host / lhjb_ecu), not the omitted-producer form
        // ev1sim's own outputs use — and were migrated in an earlier external sim
        // step. ev1sim neither produces nor publishes them, so mirroring them
        // here would be a wrong-owner write onto a cell external sim drives.
        // Door lock state + road grade / pitch (bit / float32)
        {4165U, {kWireCHASSIS_DOOR_LOCK_STATE_DRIVER,    WireType::kBit}},
        {4166U, {kWireCHASSIS_DOOR_LOCK_STATE_PASSENGER, WireType::kBit}},
        {4167U, {kWireCHASSIS_DOOR_LOCK_STATE_TRUNK,     WireType::kBit}},
        {4168U, {kWireCHASSIS_ROAD_GRADE_PCT,            WireType::kFloat32}},
        {4169U, {kWireCHASSIS_PITCH_DEG,                 WireType::kFloat32}},
        // Door lock switch throws (bit)
        {4170U, {kWireDRIVER_ES_DOOR_LOCK_LH_LOCK_SWITCH,   WireType::kBit}},
        {4171U, {kWireDRIVER_ES_DOOR_LOCK_LH_UNLOCK_SWITCH, WireType::kBit}},
        {4172U, {kWireDRIVER_ES_DOOR_LOCK_RH_LOCK_SWITCH,   WireType::kBit}},
        {4173U, {kWireDRIVER_ES_DOOR_LOCK_RH_UNLOCK_SWITCH, WireType::kBit}},
        // (4187 LHJB_CHARGE_WAKE_PASSTHRU also excluded — see the HV-bus note
        //  above: it is lhjb_ecu-driven, not an ev1sim output.)
        // Driver inputs — main segment (byte / uint16 / bit / float32)
        {6900U, {kWireDRIVER_BRAKE_PEDAL_Q8,            WireType::kByte}},
        {6901U, {kWireDRIVER_STEERING_DEG_Q8,           WireType::kUint16}},
        // Brake pedal switch, 1 = pedal pressed
        {6904U, {kWireDRIVER_ES_BRAKE_SWITCH,           WireType::kBit}},
        // External wheel speed (float32)
        {6910U, {kWireEXT_WHEEL_SPEED_FL,               WireType::kFloat32}},
        {6911U, {kWireEXT_WHEEL_SPEED_FR,               WireType::kFloat32}},
        {6912U, {kWireEXT_WHEEL_SPEED_RL,               WireType::kFloat32}},
        {6913U, {kWireEXT_WHEEL_SPEED_RR,               WireType::kFloat32}},
        // Driver buttons (bit / byte)
        // Park brake switch, 1 while held pushed; the BTCM applies or
        // releases on each push.
        {6946U, {kWireDRIVER_ES_PARK_BRAKE_SWITCH,       WireType::kBit}},
        // Driver's buckle switch, closed while UNBUCKLED (elec-265).
        {6964U, {kWireDRIVER_ES_SEATBELT_SWITCH,         WireType::kBit}},
        // RSA faceplate buttons: one held contact each, read by the RSA.
        // @source ESM electrical ELPD 440-443 (buttons on the RSA itself).
        {6972U, {kWireDRIVER_ES_RSA_MODE_LOCK,         WireType::kBit}},
        {6973U, {kWireDRIVER_ES_RSA_MODE_OFF_ACC,      WireType::kBit}},
        {6974U, {kWireDRIVER_ES_RSA_MODE_RUN,          WireType::kBit}},
        {6975U, {kWireDRIVER_ES_RSA_KEYPAD_1,          WireType::kBit}},
        {6976U, {kWireDRIVER_ES_RSA_KEYPAD_2,          WireType::kBit}},
        {6977U, {kWireDRIVER_ES_RSA_KEYPAD_3,          WireType::kBit}},
        {6978U, {kWireDRIVER_ES_RSA_KEYPAD_4,          WireType::kBit}},
        {6979U, {kWireDRIVER_ES_RSA_KEYPAD_5,          WireType::kBit}},
        {6980U, {kWireDRIVER_ES_WINDOW_DRIVER_UP,      WireType::kBit}},
        {6981U, {kWireDRIVER_ES_WINDOW_DRIVER_DOWN,    WireType::kBit}},
        {6982U, {kWireDRIVER_ES_WINDOW_PASSENGER_UP,   WireType::kBit}},
        {6983U, {kWireDRIVER_ES_WINDOW_PASSENGER_DOWN, WireType::kBit}},
        // RSA exterior keypad buttons, 1 while held; the RSA times tap
        // against long press from the line.
        {6985U, {kWireDRIVER_ES_EXT_KEYPAD_1, WireType::kBit}},
        {6986U, {kWireDRIVER_ES_EXT_KEYPAD_2, WireType::kBit}},
        {6987U, {kWireDRIVER_ES_EXT_KEYPAD_3, WireType::kBit}},
        {6988U, {kWireDRIVER_ES_EXT_KEYPAD_4, WireType::kBit}},
        {6989U, {kWireDRIVER_ES_EXT_KEYPAD_5, WireType::kBit}},
    };
    return kRegistry;
}

struct WireTruthChassis::Impl {
    std::unique_ptr<electricsim::io::WireTable> table;
};

WireTruthChassis::WireTruthChassis() : impl_(std::make_unique<Impl>()) {}
WireTruthChassis::~WireTruthChassis() = default;

// Outcome of the most recent OpenFromEnv(). Process-wide because the attach is a
// once-per-process fleet event; the connector attaches exactly once and latches.
static WireTruthChassis::AttachOutcome g_last_attach_outcome =
    WireTruthChassis::AttachOutcome::kNotAttempted;

// Was wire truth REQUESTED? This is the distinction OpenFromEnv()'s nullptr
// cannot carry. It mirrors try_open_from_env's own gate exactly: an unset or
// empty ELECTRICSIM_WIRES_NAME is the documented "disabled" state, and anything
// else is a request. Read here rather than inferred from the failure so that
// "nobody asked" can never be reported for a run that did ask.
static bool WireTruthRequested() {
    const char* name = std::getenv("ELECTRICSIM_WIRES_NAME");
    return name != nullptr && name[0] != '\0';
}

std::unique_ptr<WireTruthChassis> WireTruthChassis::OpenFromEnv(
    const char* default_role) {
    const bool requested = WireTruthRequested();
    auto table = electricsim::topology::try_open_from_env(default_role);
    if (!table) {
        // The two nullptr cases are opposite facts — see AttachOutcome in the
        // header. Recording which one happened is the whole point: the caller
        // decides, and it can only decide if it is told.
        g_last_attach_outcome = requested ? AttachOutcome::kRequestedButUnavailable
                                          : AttachOutcome::kDisabled;
        return nullptr;
    }
    std::unique_ptr<WireTruthChassis> self(new WireTruthChassis());
    self->impl_->table = std::move(table);
    g_last_attach_outcome = AttachOutcome::kAttached;
    return self;
}

WireTruthChassis::AttachOutcome WireTruthChassis::LastAttachOutcome() {
    return g_last_attach_outcome;
}

const char* WireTruthChassis::AttachOutcomeName(AttachOutcome outcome) {
    switch (outcome) {
        case AttachOutcome::kNotAttempted:            return "NOT_ATTEMPTED";
        case AttachOutcome::kDisabled:                return "DISABLED";
        case AttachOutcome::kAttached:                return "ATTACHED";
        case AttachOutcome::kRequestedButUnavailable: return "REQUESTED_BUT_UNAVAILABLE";
    }
    return "UNKNOWN";
}

std::uint32_t WireTruthChassis::CompiledTopologyHash() {
    return electricsim::topology::kTopologyHash;
}

std::unique_ptr<WireTruthChassis> WireTruthChassis::Attach(
    const std::string& segment_name) {
    electricsim::io::WireTableOptions opts;
    opts.name = segment_name;
    opts.topology_hash = electricsim::topology::kTopologyHash;
    auto table = electricsim::io::WireTable::attach(opts);
    if (!table) return nullptr;
    std::unique_ptr<WireTruthChassis> self(new WireTruthChassis());
    self->impl_->table = std::move(table);
    return self;
}

bool WireTruthChassis::attached() const {
    return impl_ && impl_->table != nullptr;
}

std::optional<bool> WireTruthChassis::read_bit(std::uint32_t wire_id) const {
    if (!attached()) return std::nullopt;
    electricsim::io::WireTable::Sample<bool> sample;
    if (!impl_->table->read_bit_sample(wire_id, &sample)) return std::nullopt;
    if (!sample.written()) return std::nullopt;  // producer hasn't moved yet
    return sample.value;
}

std::optional<bool> WireTruthChassis::read_contact(electricsim::io::ElementStateId id) const {
    if (!attached()) return std::nullopt;
    electricsim::io::WireTable::Sample<bool> sample;
    if (!impl_->table->read_bit_sample(id, &sample)) return std::nullopt;
    if (!sample.written()) return std::nullopt;
    return sample.value;
}

// RefuseConductorWrite — the runtime half of the conductor discipline.
//
// The compile-time half (the ConductorId type) protects code that names a cell as
// a CONSTANT. ev1sim's write accessors take a runtime id, so the type is not in
// play at these call sites and a numeric conductor id could reach them — from the
// producer registry, from a ring signal_id mapping, or from a future caller that
// computes an id.
//
// ev1sim produces 85 cells and NONE of them is a conductor (measured against the
// migrated topology: every ProducerRegistry cell is semantic or element-state).
// So this refusal is not a policy choice about what ev1sim ought to write — it is
// a statement of what ev1sim already does, made enforceable. Correct operation
// never trips it, and it fires the moment that stops being true.
//
// Returns true if the write must be refused, having reported it.
static bool RefuseConductorWrite(std::uint32_t wire_id, const char* accessor) {
    if (cell_class_for(static_cast<WireId>(wire_id)) !=
        electricsim::io::CellClass::kConductor) {
        return false;
    }
    // Loud, once per (cell, accessor) pair — a wrong-owner write that repeats every
    // tick must not be able to bury the rest of the log, but it must also never be
    // silent. Keyed on the wire id and a hash of the FULL accessor name: every
    // write_* accessor name starts with 'w', so keying on just the first byte
    // (the prior form of this key) collapsed all six accessors onto the same slot
    // per wire_id — a second, genuinely different violation on the same cell (e.g.
    // write_bit fires, then write_byte hits the same wrongly-classified conductor)
    // was silently swallowed instead of getting its own report.
    static std::unordered_map<std::uint64_t, bool> reported;
    std::uint64_t accessor_hash = 1469598103934665603ULL;  // FNV-1a offset basis
    for (const char* p = accessor; *p != '\0'; ++p) {
        accessor_hash ^= static_cast<unsigned char>(*p);
        accessor_hash *= 1099511628211ULL;  // FNV-1a prime
    }
    const std::uint64_t key =
        (static_cast<std::uint64_t>(wire_id) << 32) ^ accessor_hash;
    if (!reported[key]) {
        reported[key] = true;
        std::cerr << "[ExternalSim] REFUSED " << accessor << " to conductor cell "
                  << wire_id << " (" << wire_name_for(static_cast<WireId>(wire_id))
                  << ")\n"
                     "    A conductor's energisation is solved from the circuit, not\n"
                     "    asserted by a peer. ev1sim consumes conductor cells and must\n"
                     "    never produce one. If ev1sim genuinely needs to drive this,\n"
                     "    it is an element-state or semantic cell in the topology, not\n"
                     "    a conductor — fix the classification, not this check.\n"
                  << std::flush;
    }
    return true;
}

bool WireTruthChassis::write_bit(std::uint32_t wire_id, bool value) {
    if (!attached()) return false;
    if (RefuseConductorWrite(wire_id, "write_bit")) return false;
    return impl_->table->write_bit(wire_id, value);
}

bool WireTruthChassis::write_byte(std::uint32_t wire_id, std::uint8_t value) {
    if (!attached()) return false;
    if (RefuseConductorWrite(wire_id, "write_byte")) return false;
    return impl_->table->write_byte(wire_id, value);
}

bool WireTruthChassis::write_uint16(std::uint32_t wire_id, std::uint16_t value) {
    if (!attached()) return false;
    if (RefuseConductorWrite(wire_id, "write_uint16")) return false;
    return impl_->table->write_uint16(wire_id, value);
}

bool WireTruthChassis::write_uint32(std::uint32_t wire_id, std::uint32_t value) {
    if (!attached()) return false;
    if (RefuseConductorWrite(wire_id, "write_uint32")) return false;
    return impl_->table->write_uint32(wire_id, value);
}

bool WireTruthChassis::write_uint64(std::uint32_t wire_id, std::uint64_t value) {
    if (!attached()) return false;
    if (RefuseConductorWrite(wire_id, "write_uint64")) return false;
    return impl_->table->write_uint64(wire_id, value);
}

bool WireTruthChassis::write_float32(std::uint32_t wire_id, float value) {
    if (!attached()) return false;
    if (RefuseConductorWrite(wire_id, "write_float32")) return false;
    return impl_->table->write_float32(wire_id, value);
}

// ── Co-sim tick barrier (primitive-4 B): leader-side forwarders ──────────────
// ev1sim is the barrier LEADER. These thin-forward to the external WireTable
// barrier primitive. No-ops when not attached so a wire-disabled run is inert.
void WireTruthChassis::BarrierArm() {
    if (attached()) impl_->table->barrier_arm();
}
void WireTruthChassis::BarrierPublishTick() {
    if (attached()) impl_->table->barrier_publish_tick();
}
bool WireTruthChassis::BarrierAwaitAcks(std::uint32_t consumer_count,
                                        int timeout_ms) {
    if (!attached()) return true;  // no barrier → nothing to wait for
    return impl_->table->barrier_await_acks(consumer_count, timeout_ms);
}

bool WireTruthChassis::mirror_signal(std::uint32_t signal_id,
                                     const std::uint8_t* payload, std::size_t n) {
    if (!attached()) return false;
    const auto& reg = ProducerRegistry();
    auto it = reg.find(signal_id);
    if (it == reg.end()) return false;
    const ProducerCell& cell = it->second;
    switch (cell.wire_type) {
        case WireType::kBit:
            if (n < 1u) return false;
            return impl_->table->write_bit(cell.wire_id, (payload[0] & 1u) != 0u);
        case WireType::kByte:
            if (n < 1u) return false;
            return impl_->table->write_byte(cell.wire_id, payload[0]);
        case WireType::kUint16: {
            if (n < 2u) return false;
            std::uint16_t v = static_cast<std::uint16_t>(payload[0]) |
                              (static_cast<std::uint16_t>(payload[1]) << 8u);
            return impl_->table->write_uint16(cell.wire_id, v);
        }
        case WireType::kUint32: {
            if (n < 4u) return false;
            std::uint32_t v = static_cast<std::uint32_t>(payload[0])        |
                              (static_cast<std::uint32_t>(payload[1]) << 8u) |
                              (static_cast<std::uint32_t>(payload[2]) << 16u)|
                              (static_cast<std::uint32_t>(payload[3]) << 24u);
            return impl_->table->write_uint32(cell.wire_id, v);
        }
        case WireType::kUint64: {
            if (n < 8u) return false;
            std::uint64_t v = 0;
            for (std::size_t i = 0u; i < 8u; ++i)
                v |= static_cast<std::uint64_t>(payload[i]) << (8u * i);
            return impl_->table->write_uint64(cell.wire_id, v);
        }
        case WireType::kFloat32: {
            if (n < 4u) return false;
            std::uint32_t bits = static_cast<std::uint32_t>(payload[0])        |
                                 (static_cast<std::uint32_t>(payload[1]) << 8u) |
                                 (static_cast<std::uint32_t>(payload[2]) << 16u)|
                                 (static_cast<std::uint32_t>(payload[3]) << 24u);
            float f;
            std::memcpy(&f, &bits, sizeof(f));
            return impl_->table->write_float32(cell.wire_id, f);
        }
        default:
            return false;
    }
}

std::optional<std::uint8_t> WireTruthChassis::read_byte(std::uint32_t wire_id) const {
    if (!attached()) return std::nullopt;
    electricsim::io::WireTable::Sample<std::uint8_t> sample;
    if (!impl_->table->read_byte_sample(wire_id, &sample)) return std::nullopt;
    if (!sample.written()) return std::nullopt;
    return sample.value;
}

std::optional<std::uint16_t> WireTruthChassis::read_uint16(std::uint32_t wire_id) const {
    if (!attached()) return std::nullopt;
    electricsim::io::WireTable::Sample<std::uint16_t> sample;
    if (!impl_->table->read_uint16_sample(wire_id, &sample)) return std::nullopt;
    if (!sample.written()) return std::nullopt;
    return sample.value;
}

std::optional<std::uint64_t> WireTruthChassis::read_uint64(std::uint32_t wire_id) const {
    if (!attached()) return std::nullopt;
    electricsim::io::WireTable::Sample<std::uint64_t> sample;
    if (!impl_->table->read_uint64_sample(wire_id, &sample)) return std::nullopt;
    if (!sample.written()) return std::nullopt;
    return sample.value;
}

std::optional<float> WireTruthChassis::read_float32(std::uint32_t wire_id) const {
    if (!attached()) return std::nullopt;
    electricsim::io::WireTable::Sample<float> sample;
    if (!impl_->table->read_float32_sample(wire_id, &sample)) return std::nullopt;
    if (!sample.written()) return std::nullopt;
    return sample.value;
}

std::optional<std::uint32_t> WireTruthChassis::float32_write_count(std::uint32_t wire_id) const {
    if (!attached()) return std::nullopt;
    electricsim::io::WireTable::Sample<float> sample;
    if (!impl_->table->read_float32_sample(wire_id, &sample)) return std::nullopt;
    if (!sample.written()) return std::nullopt;
    return sample.generation;
}

std::optional<std::uint32_t> WireTruthChassis::read_uint32(std::uint32_t wire_id) const {
    if (!attached()) return std::nullopt;
    electricsim::io::WireTable::Sample<std::uint32_t> sample;
    if (!impl_->table->read_uint32_sample(wire_id, &sample)) return std::nullopt;
    if (!sample.written()) return std::nullopt;
    return sample.value;
}

// ---------------------------------------------------------------------------
// Consumer registry — maps every ev1sim-CONSUMED ring signal_id to the
// corresponding external WireId + WireType.  Using the real kWire* constants
// from topology_generated.h is the drift guard: a renamed/removed constant
// fails to compile, forcing this table to be updated in lockstep with the
// topology.
// @design 2026-06-15 — consumer overlay batch.
// ---------------------------------------------------------------------------
struct ConsumerCell {
    WireId   wire_id;
    WireType wire_type;
};

static const std::unordered_map<std::uint32_t, ConsumerCell>& ConsumerRegistry() {
    static const std::unordered_map<std::uint32_t, ConsumerCell> kRegistry = {
        // Bulb feed lines (bit)
        {4000U, {ReadOnlyWireId(kWireBULB_FEED_LINE_LBL),              WireType::kBit}},
        {4001U, {ReadOnlyWireId(kWireBULB_FEED_LINE_RBL),              WireType::kBit}},
        {4002U, {ReadOnlyWireId(kWireBULB_FEED_LINE_LHBH),             WireType::kBit}},
        {4003U, {ReadOnlyWireId(kWireBULB_FEED_LINE_RHBH),             WireType::kBit}},
        {4004U, {ReadOnlyWireId(kWireBULB_FEED_LINE_LLBH),             WireType::kBit}},
        {4005U, {ReadOnlyWireId(kWireBULB_FEED_LINE_RLBH),             WireType::kBit}},
        {4006U, {ReadOnlyWireId(kWireBULB_FEED_LINE_LRSM),             WireType::kBit}},
        {4007U, {ReadOnlyWireId(kWireBULB_FEED_LINE_RRSM),             WireType::kBit}},
        {4008U, {ReadOnlyWireId(kWireBULB_FEED_LINE_LFML),             WireType::kBit}},
        {4009U, {ReadOnlyWireId(kWireBULB_FEED_LINE_RFML),             WireType::kBit}},
        {4010U, {ReadOnlyWireId(kWireBULB_FEED_LINE_LFTS),             WireType::kBit}},
        {4011U, {ReadOnlyWireId(kWireBULB_FEED_LINE_RFTS),             WireType::kBit}},
        {4012U, {ReadOnlyWireId(kWireBULB_FEED_LINE_LRTS),             WireType::kBit}},
        {4013U, {ReadOnlyWireId(kWireBULB_FEED_LINE_RRTS),             WireType::kBit}},
        {4014U, {ReadOnlyWireId(kWireBULB_FEED_LINE_LRSL),             WireType::kBit}},
        {4015U, {ReadOnlyWireId(kWireBULB_FEED_LINE_CHMSL),            WireType::kBit}},
        {4016U, {ReadOnlyWireId(kWireBULB_FEED_LINE_RRSL),             WireType::kBit}},
        // Horn drive lines (bit)
        {4020U, {ReadOnlyWireId(kWireHORN_DRIVE_LINE_LOW),              WireType::kBit}},
        {4021U, {ReadOnlyWireId(kWireHORN_DRIVE_LINE_HIGH),             WireType::kBit}},
        // Turn-signal / hazard tick sounder X56 on the LHJB board (bit). The
        // solver publishes it as a load; 1 while the LHJB drives the piezo for
        // the ON half of a flash. electricsim docs/3d_sim_contract.md 2.6.
        {4096U, {ReadOnlyWireId(kWireTURN_TICK_SOUNDER_DRIVE),          WireType::kBit}},
        // Motor current (float32)
        {4072U, {EffectWireId(kWireCHASSIS_MOTOR_CURRENT_A),          WireType::kFloat32}},
        // PIM commanded throttle (byte, PIM -> ev1sim). MISSING from the
        // original wire-truth consumer set: the ring used to deliver 4073 as a
        // 1-byte delta into DebugInjectU8, and the wire-truth migration ported the
        // sibling PIM output (motor current 4072, above) but not this one — so
        // after the wire-truth migration ev1sim never saw PIM's command at all. GetThrottleCmd()
        // stayed at its never-received default (q8=0xFF, fresh=false): the
        // electronics driver-mode plant silently fell back to the local pedal,
        // and the VAT stats columns (throttle_cmd_q8 / throttle_cmd_fresh)
        // recorded the 255/0 placeholder — exactly what the nightly's
        // safety_pps_triplet_fail / safety_brake_throttle_override /
        // cruise_hold failures were asserting against. Found 2026-07-04
        // triaging those. @design 2026-07-04 — restore the consumer mapping.
        {4073U, {kWireCHASSIS_THROTTLE_CMD_Q8,          WireType::kByte}},
        // Wiper motor command + washer pump command (byte / bit)
        {4080U, {kWireCHASSIS_WIPER_MOTOR_COMMAND,      WireType::kByte}},
        {4081U, {kWireCHASSIS_WASHER_PUMP_COMMAND,      WireType::kBit}},
        // HVAC blower level + defrost grid (byte / bit)
        {4082U, {EffectWireId(kWireCHASSIS_HVAC_BLOWER_LEVEL),        WireType::kByte}},
        {4083U, {EffectWireId(kWireCHASSIS_DEFROST_GRID_ACTIVE),      WireType::kBit}},
        // RSA shift-blocked cue (bit)
        {4088U, {kWireCHASSIS_RSA_SHIFT_BLOCKED,        WireType::kBit}},
        // IPC seatbelt telltale (bit)
        {4130U, {ReadOnlyWireId(kWireCHASSIS_IPC_SEATBELT_TELLTALE_DRIVER),    WireType::kBit}},
        // IPC trip distance (float32)
        {4132U, {kWireCHASSIS_IPC_TRIP_DISTANCE_M,      WireType::kFloat32}},
        // IPC BTCM / airbag telltales (bit)
        {4134U, {ReadOnlyWireId(kWireCHASSIS_IPC_BRAKE_TELLTALE),       WireType::kBit}},
        {4135U, {ReadOnlyWireId(kWireCHASSIS_IPC_PARK_BRAKE_TELLTALE),  WireType::kBit}},
        {4136U, {ReadOnlyWireId(kWireCHASSIS_IPC_ANTILOCK_TELLTALE),    WireType::kBit}},
        {4138U, {ReadOnlyWireId(kWireCHASSIS_IPC_AIR_BAG_TELLTALE),     WireType::kBit}},
        // IPC extra LCD telltales (bit)
        {4140U, {ReadOnlyWireId(kWireCHASSIS_IPC_SERVICE_NOW_TELLTALE),      WireType::kBit}},
        {4141U, {ReadOnlyWireId(kWireCHASSIS_IPC_CHECK_MESSAGES_TELLTALE),   WireType::kBit}},
        {4142U, {ReadOnlyWireId(kWireCHASSIS_IPC_TEMP_TELLTALE),             WireType::kBit}},
        {4143U, {ReadOnlyWireId(kWireCHASSIS_IPC_BATTERY_LIFE_TELLTALE),     WireType::kBit}},
        {4144U, {ReadOnlyWireId(kWireCHASSIS_IPC_REDUCED_PERF_TELLTALE),     WireType::kBit}},
        {4145U, {ReadOnlyWireId(kWireCHASSIS_IPC_CHECK_TIRE_PRESS_TELLTALE), WireType::kBit}},
        // BTCM actuator state — chassis bus (bit / float32)
        {4147U, {ReadOnlyWireId(kWireCHASSIS_BTCM_ISO_CLOSE_FL),        WireType::kBit}},
        {4148U, {ReadOnlyWireId(kWireCHASSIS_BTCM_ISO_CLOSE_FR),        WireType::kBit}},
        {4153U, {kWireCHASSIS_BTCM_CYL_PRESSURE_FL_K_PA, WireType::kFloat32}},
        {4154U, {kWireCHASSIS_BTCM_CYL_PRESSURE_FR_K_PA, WireType::kFloat32}},
        // The PSCM steering gear (float32 / bit) for SteeringRack.h.
        {4206U, {kWireCHASSIS_PSCM_RACK_ASSIST_FORCE_N,       WireType::kFloat32}},
        {4207U, {kWireCHASSIS_PSCM_STEERING_LINKAGE_INTACT,   WireType::kBit}},
        // IPC turn / high-beam / park-lamp / door-ajar telltales + dim duty (bit / byte)
        {4158U, {ReadOnlyWireId(kWireCHASSIS_IPC_LEFT_TURN_TELLTALE),   WireType::kBit}},
        {4159U, {ReadOnlyWireId(kWireCHASSIS_IPC_RIGHT_TURN_TELLTALE),  WireType::kBit}},
        {4160U, {ReadOnlyWireId(kWireCHASSIS_IPC_HIGH_BEAM_TELLTALE),   WireType::kBit}},
        {4161U, {ReadOnlyWireId(kWireCHASSIS_IPC_PARK_LAMP_TELLTALE),   WireType::kBit}},
        {4162U, {ReadOnlyWireId(kWireCHASSIS_IPC_DOOR_AJAR_TELLTALE),   WireType::kBit}},
        {4163U, {kWireCHASSIS_IPC_DIM_DUTY_PCT,         WireType::kByte}},
        // RHJB PMM run buses + DLM legs + DILM level (bit / byte)
        {4180U, {ReadOnlyWireId(kWireCHASSIS_RHJB_PMM_RUN1_BUS),        WireType::kBit}},
        {4181U, {ReadOnlyWireId(kWireCHASSIS_RHJB_PMM_RUN2_BUS),        WireType::kBit}},
        {4182U, {ReadOnlyWireId(kWireCHASSIS_RHJB_DLM_LH_LOCK),         WireType::kBit}},
        {4183U, {ReadOnlyWireId(kWireCHASSIS_RHJB_DLM_LH_UNLOCK),       WireType::kBit}},
        {4184U, {ReadOnlyWireId(kWireCHASSIS_RHJB_DLM_RH_LOCK),         WireType::kBit}},
        {4185U, {ReadOnlyWireId(kWireCHASSIS_RHJB_DLM_RH_UNLOCK),       WireType::kBit}},
        {4186U, {kWireCHASSIS_RHJB_DILM_LEVEL,          WireType::kByte}},
        // TJB rear-lamp branches (bit). The LHJB's BULB_FEED_LINE_LRSL/_RRSL
        // (4014/4016, already consumed above) are the feeds INTO the trunk
        // junction block; these two are what the TJB actually hands the rear
        // stop lamps, downstream of its RUN1 gate. Asserting on the LHJB feed
        // alone cannot tell a live TJB from an absent one.
        {4203U, {ReadOnlyWireId(kWireCHASSIS_TJB_LR_STOP_LAMP),         WireType::kBit}},
        {4204U, {ReadOnlyWireId(kWireCHASSIS_TJB_RR_STOP_LAMP),         WireType::kBit}},
        {4198U, {ReadOnlyWireId(kWireCHASSIS_TJB_LR_TAIL_LAMP),         WireType::kBit}},
        {4199U, {ReadOnlyWireId(kWireCHASSIS_TJB_RR_TAIL_LAMP),         WireType::kBit}},
        // Aux battery (uint32 / bit / byte). TERMINAL_MV and PRESENT are
        // CONDUCTOR cells: the external sim's battery model derives terminal
        // voltage and presence from the circuit and publishes the answer, so
        // they arrive through ReadOnlyWireId like every other conductor ev1sim
        // reads. They moved there from unclassified-legacy, not from semantic —
        // cell_class_for() in topology_generated.h is the record.
        //
        // SOC_PCT stays a plain WireId because upstream still declares it one;
        // it is still unclassified-legacy, i.e. not yet classified either way.
        // Wrapping it would claim a classification the topology has not made.
        {4192U, {ReadOnlyWireId(kWireCHASSIS_AUX_BATTERY_TERMINAL_MV), WireType::kUint32}},
        {4193U, {ReadOnlyWireId(kWireCHASSIS_AUX_BATTERY_PRESENT),     WireType::kBit}},
        {4194U, {kWireCHASSIS_AUX_BATTERY_SOC_PCT,                     WireType::kByte}},
        // NOTE: HV bus 4155-4157 and charge-wake 4187 are intentionally ABSENT.
        // They are externally-produced cells (topology `driver:`), not ev1sim
        // consumer cells. ev1sim does not read them from this class.
        // (See the same NOTE in ProducerRegistry above.)
    };
    return kRegistry;
}

int WireTruthChassis::apply_consumer_overlay(const ConsumerSinks& sinks) const {
    if (!attached()) return 0;
    int count = 0;
    for (const auto& [signal_id, cell] : ConsumerRegistry()) {
        switch (cell.wire_type) {
            case WireType::kBit: {
                if (!sinks.on_bit) break;
                if (auto v = read_bit(cell.wire_id)) {
                    sinks.on_bit(signal_id, *v);
                    ++count;
                }
                break;
            }
            case WireType::kByte: {
                if (!sinks.on_byte) break;
                if (auto v = read_byte(cell.wire_id)) {
                    sinks.on_byte(signal_id, *v);
                    ++count;
                }
                break;
            }
            case WireType::kFloat32: {
                if (!sinks.on_float) break;
                if (auto v = read_float32(cell.wire_id)) {
                    sinks.on_float(signal_id, *v);
                    ++count;
                }
                break;
            }
            case WireType::kUint32: {
                if (!sinks.on_uint32) break;
                if (auto v = read_uint32(cell.wire_id)) {
                    sinks.on_uint32(signal_id, *v);
                    ++count;
                }
                break;
            }
            case WireType::kUint16: {
                if (!sinks.on_uint16) break;
                if (auto v = read_uint16(cell.wire_id)) {
                    sinks.on_uint16(signal_id, *v);
                    ++count;
                }
                break;
            }
            default:
                break;
        }
    }
    return count;
}

std::optional<std::uint32_t> WireTruthChassis::btcm_cyl_pressure_fl_write_count() const {
    return float32_write_count(electricsim::topology::kWireCHASSIS_BTCM_CYL_PRESSURE_FL_K_PA);
}

std::optional<std::uint32_t> WireTruthChassis::btcm_cyl_pressure_fr_write_count() const {
    return float32_write_count(electricsim::topology::kWireCHASSIS_BTCM_CYL_PRESSURE_FR_K_PA);
}

std::optional<std::uint32_t> WireTruthChassis::pim_coast_drag_write_count() const {
    return float32_write_count(electricsim::topology::kWireCHASSIS_PIM_COAST_DRAG_NM);
}

std::optional<bool> WireTruthChassis::horn_low_drive() const {
    return read_bit(ReadOnlyWireId(electricsim::topology::kWireHORN_DRIVE_LINE_LOW));
}

std::optional<bool> WireTruthChassis::horn_high_drive() const {
    return read_bit(ReadOnlyWireId(electricsim::topology::kWireHORN_DRIVE_LINE_HIGH));
}

// ── ECU-bus semantic helpers (wire-truth Phase 4) ───────────────────────────
std::optional<bool> WireTruthChassis::rsa_run_active() const {
    // The power moding module's RUN 1 input: energised while the RSA grounds
    // circuit 819. RUN 2 tracks it; RUN 1 is the representative.
    return read_bit(ReadOnlyWireId(electricsim::topology::kWireRHJB_PMM_RUN1_CMD_IN));
}

std::optional<bool> WireTruthChassis::ad_main_contactor_closed() const {
    // The AD's own main-contactor command, as the HV bus plant reads it
    // (HV_ES_MAIN_CONTACTOR), not the APM's downstream echo.
    return read_contact(electricsim::topology::kWireHV_ES_MAIN_CONTACTOR);
}

std::optional<std::uint32_t> WireTruthChassis::ad_state_enum() const {
    // Reconstruct the AD state enum from the discrete state lines + power
    // supply, replicating the external sim's AD-state decode (ad_state_decode).
    // All four contributing cells must be written; otherwise a partial set
    // would decode to a wrong state, so we return nullopt (caller keeps its
    // "no data" path) until the AD has driven the full line set.
    const auto a     = read_bit(ReadOnlyWireId(electricsim::topology::kWireAD_STATE_A));
    const auto b     = read_bit(ReadOnlyWireId(electricsim::topology::kWireAD_STATE_B));
    const auto c     = read_bit(ReadOnlyWireId(electricsim::topology::kWireAD_STATE_C));
    const auto power = read_bit(ReadOnlyWireId(electricsim::topology::kWireAD_POWER_SUPPLY));
    if (!a || !b || !c || !power) return std::nullopt;

    // AD_STATE_POWER_LOST = 8 (ad_state.h). Power-lost dominates the lines.
    if (!*power) return std::uint32_t{8u};

    // idx = (A<<2)|(B<<1)|C → ad_state_t (see ad_state.c decode table). The
    // enum integer values below match the external sim's AD-state header exactly.
    const unsigned idx = (*a ? 4u : 0u) | (*b ? 2u : 0u) | (*c ? 1u : 0u);
    switch (idx) {
        case 0x0: return std::uint32_t{0u};  // AD_STATE_OK
        case 0x1: return std::uint32_t{7u};  // AD_STATE_CAPACITOR_PRECHARGE_FAIL
        case 0x2: return std::uint32_t{5u};  // AD_STATE_BPM_COMMANDED_OPEN
        case 0x3: return std::uint32_t{3u};  // AD_STATE_INTERLOCK
        case 0x4: return std::uint32_t{6u};  // AD_STATE_CAPACITOR_PRECHARGE
        case 0x5: return std::uint32_t{4u};  // AD_STATE_LOW_PACK_VOLTAGE
        case 0x6: return std::uint32_t{2u};  // AD_STATE_GROUND_LOSS
        case 0x7: return std::uint32_t{1u};  // AD_STATE_LOSS_OF_ISOLATION
        default:  return std::uint32_t{0u};  // unreachable (idx is 3-bit)
    }
}

std::optional<std::uint32_t> WireTruthChassis::ad_isolation_chassis_ref_permille() const {
    return read_uint32(electricsim::topology::kWireAD_ISOLATION_CHASSIS_REF_PERMILLE);
}
std::optional<std::uint32_t> WireTruthChassis::ad_active_dtc_bitmap() const {
    return read_uint32(electricsim::topology::kWireCHASSIS_AD_ACTIVE_DTC_BITMAP);
}
std::optional<std::uint16_t> WireTruthChassis::bpm_ad_dtc_bitmap() const {
    return read_uint16(electricsim::topology::kWireCHASSIS_BPM_AD_DTC_BITMAP);
}
std::optional<std::uint32_t> WireTruthChassis::hv_bus_voltage_mv() const {
    return read_uint32(electricsim::topology::kWireHV_BUS_VOLTAGE_MV);
}
std::optional<std::int32_t> WireTruthChassis::hv_bus_pack_current_ma() const {
    // Signed int32 riding a uint32 cell (both ends cast; parity_check.hpp).
    const auto raw = read_uint32(electricsim::topology::kWireHV_BUS_PACK_CURRENT_MA);
    if (!raw) return std::nullopt;
    return static_cast<std::int32_t>(*raw);
}
std::optional<float> WireTruthChassis::bpm_pack_voltage_v() const {
    const auto q8 = read_uint32(electricsim::topology::kWireBPM_PACK_VOLTAGE);
    if (!q8) return std::nullopt;
    return static_cast<float>(*q8) / 256.0f;
}
std::optional<float> WireTruthChassis::bpm_pack_current_a() const {
    const auto q8 = read_uint32(electricsim::topology::kWireBPM_PACK_CURRENT);
    if (!q8) return std::nullopt;
    return static_cast<float>(static_cast<std::int32_t>(*q8)) / 256.0f;
}
std::optional<std::uint64_t> WireTruthChassis::pim_active_dtc_bitmap_lo() const {
    return read_uint64(electricsim::topology::kWireCHASSIS_PIM_ACTIVE_DTC_BITMAP_LO);
}
std::optional<std::uint64_t> WireTruthChassis::pim_active_dtc_bitmap_hi() const {
    return read_uint64(electricsim::topology::kWireCHASSIS_PIM_ACTIVE_DTC_BITMAP_HI);
}
std::optional<bool> WireTruthChassis::ipc_service_soon_telltale() const {
    return read_bit(ReadOnlyWireId(
        electricsim::topology::kWireCHASSIS_IPC_SERVICE_SOON_TELLTALE));
}
std::optional<bool> WireTruthChassis::ipc_wait_telltale() const {
    return read_bit(ReadOnlyWireId(
        electricsim::topology::kWireCHASSIS_IPC_WAIT_TELLTALE));
}
ev1sim::DashRsaConsole WireTruthChassis::rsa_console() const {
    using namespace electricsim::topology;
    ev1sim::DashRsaConsole c;
    c.run           = rsa_run_active();
    // ACC: the RSA's ACC command out (grounding 1399, in ACC/RUN/START).
    {
        electricsim::io::WireTable::Sample<bool> acc;
        if (attached() && impl_->table->read_bit_sample(kWireRSA_ES_WSW_ENABLE_OUT, &acc) &&
            acc.written())
            c.acc = acc.value;
    }
    c.valid_code    = read_bit(kWireCHASSIS_RSA_VALID_CODE);
    c.security      = read_bit(ReadOnlyWireId(kWireCHASSIS_SECURITY_TELLTALE));
    c.shift_blocked = read_bit(kWireCHASSIS_RSA_SHIFT_BLOCKED);
    c.btsi_solenoid = rsa_btsi_energised();
    c.led_park      = read_bit(EffectWireId(kWireCHASSIS_RSA_SELECTOR_LED_PARK));
    c.led_reverse   = read_bit(EffectWireId(kWireCHASSIS_RSA_SELECTOR_LED_REVERSE));
    c.led_neutral   = read_bit(EffectWireId(kWireCHASSIS_RSA_SELECTOR_LED_NEUTRAL));
    c.led_drive     = read_bit(EffectWireId(kWireCHASSIS_RSA_SELECTOR_LED_DRIVE));
    {
        electricsim::io::WireTable::Sample<std::uint16_t> dim;
        if (attached() && impl_->table->read_uint16_sample(kWireRSA_ES_DIM_LEVEL_DRV, &dim) &&
            dim.written())
            c.dim_level_permille = dim.value;
    }
    return c;
}
std::optional<std::uint8_t> WireTruthChassis::apm_12v_status_code() const {
    using namespace electricsim::topology;
    const auto s0 = read_bit(ReadOnlyWireId(kWireHTCM_APM_12V_STATUS_0_IN));
    const auto s1 = read_bit(ReadOnlyWireId(kWireHTCM_APM_12V_STATUS_1_IN));
    const auto s2 = read_bit(ReadOnlyWireId(kWireHTCM_APM_12V_STATUS_2_IN));
    if (!s0 || !s1 || !s2) return std::nullopt;
    return static_cast<std::uint8_t>((*s0 ? 0u : 1u) | (*s1 ? 0u : 2u) | (*s2 ? 0u : 4u));
}
std::optional<bool> WireTruthChassis::ipc_wait_drive() const {
    if (!attached()) return std::nullopt;
    electricsim::io::WireTable::Sample<bool> s;
    if (!impl_->table->read_bit_sample(
            electricsim::topology::kWireIPC_ES_WAIT_TT_DRV, &s) ||
        !s.written()) {
        return std::nullopt;
    }
    return s.value;
}
bool WireTruthChassis::publish_hv_isolation_fault(std::uint8_t lead,
                                                  std::uint32_t kohm) {
    if (!attached()) return false;
    const bool a = write_byte(ProducerWireId(electricsim::topology::kWireHV_ISOLATION_FAULT_LEAD), lead);
    const bool b = write_uint32(ProducerWireId(electricsim::topology::kWireHV_ISOLATION_FAULT_KOHM), kohm);
    return a && b;
}
bool WireTruthChassis::publish_sdm_crash_pulse(std::uint32_t exceed_total,
                                               bool arming_closed) {
    if (!attached()) return false;
    const bool a = write_uint32(
        ProducerWireId(electricsim::topology::kWireSDM_VELOCITY_EXCEED_COUNT), exceed_total);
    const bool b = write_bit(
        ProducerWireId(electricsim::topology::kWireSDM_ARMING_SENSOR_CLOSED), arming_closed);
    return a && b;
}

std::optional<bool> WireTruthChassis::sdm_driver_squib_fire() const {
    return read_bit(electricsim::topology::kWireSDM_DRIVER_SQUIB_FIRE);
}

std::optional<bool> WireTruthChassis::sdm_passenger_squib_fire() const {
    return read_bit(electricsim::topology::kWireSDM_PASSENGER_SQUIB_FIRE);
}

bool WireTruthChassis::publish_bpm_memory_fault(std::uint8_t mask) {
    if (!attached()) return false;
    return write_byte(ProducerWireId(electricsim::topology::kWireBPM_INTERNAL_MEMORY_FAULT), mask);
}
bool WireTruthChassis::publish_ps_motor_case_temp_q8(std::uint16_t q8) {
    if (!attached()) return false;
    return write_uint16(ProducerWireId(electricsim::topology::kWireCHASSIS_PS_MOTOR_CASE_TEMP_Q8), q8);
}


electricsim::io::WireTable* WireTruthChassis::table() const {
    return impl_ ? impl_->table.get() : nullptr;
}

std::optional<bool> WireTruthChassis::pim_cruise_active() const {
    return read_bit(electricsim::topology::kWirePIM_CRUISE_ACTIVE);
}

std::optional<float> WireTruthChassis::pim_cruise_setpoint_mps() const {
    return read_float32(electricsim::topology::kWirePIM_CRUISE_SETPOINT_MPS);
}

std::optional<bool> WireTruthChassis::ad_precharge_relay() const {
    return read_contact(electricsim::topology::kWireHV_ES_PRECHARGE_CONTACTOR);
}

std::optional<float> WireTruthChassis::pim_coast_drag_nm() const {
    return read_float32(electricsim::topology::kWireCHASSIS_PIM_COAST_DRAG_NM);
}

std::optional<WireTruthChassis::BtcmMotorLeads> WireTruthChassis::btcm_motor_leads(
    BtcmBrakeMotor motor) const {
    using namespace electricsim::topology;
    const auto bit_leads = [&](WireId drive, WireId release)
        -> std::optional<BtcmMotorLeads> {
        const auto d = read_bit(drive);
        const auto r = read_bit(release);
        if (!d || !r) return std::nullopt;
        return BtcmMotorLeads{*d ? 1.0f : 0.0f, *r ? 1.0f : 0.0f};
    };
    const auto duty_leads = [&](WireId drive, WireId release)
        -> std::optional<BtcmMotorLeads> {
        const auto d = read_uint16(drive);
        const auto r = read_uint16(release);
        if (!d || !r) return std::nullopt;
        const auto frac = [](std::uint16_t permille) {
            return static_cast<float>(std::min<std::uint16_t>(permille, 1000u)) / 1000.0f;
        };
        return BtcmMotorLeads{frac(*d), frac(*r)};
    };
    switch (motor) {
        case BtcmBrakeMotor::FrontLeft:
            return bit_leads(ReadOnlyWireId(kWireBTCM_FRONT_MOD_LF_RESTORE),
                             ReadOnlyWireId(kWireBTCM_FRONT_MOD_LF_RELEASE));
        case BtcmBrakeMotor::FrontRight:
            return bit_leads(ReadOnlyWireId(kWireBTCM_FRONT_MOD_RF_RESTORE),
                             ReadOnlyWireId(kWireBTCM_FRONT_MOD_RF_RELEASE));
        case BtcmBrakeMotor::RearLeft:
            return duty_leads(ReadOnlyWireId(kWireBTCM_REAR_EMB_LR_APPLY),
                              ReadOnlyWireId(kWireBTCM_REAR_EMB_LR_RELEASE));
        case BtcmBrakeMotor::RearRight:
            return duty_leads(ReadOnlyWireId(kWireBTCM_REAR_EMB_RR_APPLY),
                              ReadOnlyWireId(kWireBTCM_REAR_EMB_RR_RELEASE));
    }
    return std::nullopt;
}

std::optional<std::int8_t> WireTruthChassis::btcm_park_latch_drive(bool left) const {
    using namespace electricsim::topology;
    const auto latch = read_bit(ReadOnlyWireId(left ? kWireBTCM_REAR_PARK_LR_LATCH
                                                    : kWireBTCM_REAR_PARK_RR_LATCH));
    const auto unlatch = read_bit(ReadOnlyWireId(left ? kWireBTCM_REAR_PARK_LR_UNLATCH
                                                      : kWireBTCM_REAR_PARK_RR_UNLATCH));
    if (!latch || !unlatch) return std::nullopt;
    if (*latch == *unlatch) return std::int8_t{0};
    return std::int8_t{static_cast<std::int8_t>(*latch ? 1 : -1)};
}

std::optional<std::uint16_t> WireTruthChassis::pim_retard_request_permille() const {
    return read_uint16(ReadOnlyWireId(electricsim::topology::kWirePIM_RETARD_REQUEST_IN));
}

std::optional<std::uint8_t> WireTruthChassis::wiper_sweep_position_pct() const {
    return read_byte(electricsim::topology::kWireCHASSIS_WIPER_SWEEP_POSITION);
}

std::optional<std::uint8_t> WireTruthChassis::window_motor_cmd(int side) const {
    using namespace electricsim::topology;
    const auto up = read_bit(ReadOnlyWireId(side == 0 ? kWireCHASSIS_LH_WINDOW_UP_DRIVE
                                                       : kWireCHASSIS_RH_WINDOW_UP_DRIVE));
    const auto down = read_bit(ReadOnlyWireId(side == 0 ? kWireCHASSIS_LH_WINDOW_DOWN_DRIVE
                                                         : kWireCHASSIS_RH_WINDOW_DOWN_DRIVE));
    if (!up || !down) return std::nullopt;
    if (*up == *down) return std::uint8_t{0u};
    return std::uint8_t{*up ? 1u : 2u};
}

std::optional<bool> WireTruthChassis::dilm_four_bar_lamp() const {
    return read_bit(ReadOnlyWireId(electricsim::topology::kWireCHASSIS_RHJB_DILM_FOUR_BAR_LAMP));
}

std::optional<bool> WireTruthChassis::dilm_mirror_lamp() const {
    return read_bit(ReadOnlyWireId(electricsim::topology::kWireCHASSIS_RHJB_DILM_MIRROR_LAMP));
}

std::optional<bool> WireTruthChassis::climate_load_energised(ClimateLoad load) const {
    using namespace electricsim::topology;
    switch (load) {
        case ClimateLoad::kCompressor:
            return read_bit(ReadOnlyWireId(kWireCHASSIS_APM_CMC_MOTOR_ENERGISED));
        case ClimateLoad::kWindshieldHeat:
            return read_bit(ReadOnlyWireId(kWireCHASSIS_APM_HWS_GRID_ENERGISED));
        case ClimateLoad::kRearDefogPrimary:
            return read_bit(ReadOnlyWireId(kWireCHASSIS_TJB_PRI_DEFOG_LO));
        case ClimateLoad::kRearDefogSecondary:
            return read_bit(ReadOnlyWireId(kWireCHASSIS_TJB_SEC_DEFOG_LO));
        case ClimateLoad::kRadiatorFan:
            return read_bit(ReadOnlyWireId(kWireCHASSIS_HTCM_RADIATOR_FAN_FEED));
    }
    return std::nullopt;
}

ChargerStatus WireTruthChassis::charger_status() const {
    using namespace electricsim::topology;
    ChargerStatus s;
    s.state = read_uint32(kWireCHASSIS_CHARGER_SM_STATE);
    s.delivering = read_bit(kWireCHASSIS_CHARGER_ENABLED);
    if (auto v = read_uint32(kWireCHASSIS_CHARGER_ACTUAL_CURRENT_DA))
        s.current_a = SignedFromCell(*v) / 10.0;
    if (auto v = read_uint32(kWireCHASSIS_CHARGER_ACTUAL_VOLTAGE_DV)) s.voltage_v = *v / 10.0;
    if (auto v = read_uint32(kWireCHASSIS_CHARGER_TEMP_C)) s.charger_temp_c = SignedFromCell(*v);
    if (auto v = read_uint32(kWireCHASSIS_CHARGER_COUPLER_TEMP_C))
        s.coupler_temp_c = SignedFromCell(*v);
    if (auto v = read_uint32(kWireCHASSIS_CHARGER_AC_INPUT_MV)) s.ac_input_v = *v / 1000.0;
    s.fault_bits = read_uint32(kWireCHASSIS_CHARGER_FAULT_BITS);
    return s;
}

ClimateReadings WireTruthChassis::climate_readings() const {
    using namespace electricsim::topology;
    using R = ClimateReading;
    ClimateReadings out{};
    auto at = [&out](R r) -> std::optional<double>& { return out[static_cast<int>(r)]; };
    auto temp = [&](R r, std::uint32_t id) {
        if (auto v = read_uint16(id)) at(r) = DegCFromQ8Cell(*v);
    };
    auto u16 = [&](R r, std::uint32_t id, double scale) {
        if (auto v = read_uint16(id)) at(r) = *v * scale;
    };
    auto byte = [&](R r, std::uint32_t id) {
        if (auto v = read_byte(id)) at(r) = *v;
    };
    auto bit = [&](R r, std::uint32_t id) {
        if (auto v = read_bit(id)) at(r) = *v ? 1.0 : 0.0;
    };
    temp(R::kOutsideAirTemp, kWireCHASSIS_HTCM_OUTSIDE_AIR_TEMP_Q8);
    temp(R::kInletTemp, kWireCHASSIS_HTCM_INLET_TEMP_Q8);
    temp(R::kPackTemp, kWireCHASSIS_HTCM_PACK_TEMP_Q8);
    temp(R::kPimTemp, kWireCHASSIS_HTCM_PIM_TEMP_Q8);
    temp(R::kCoolantTemp, kWireCHASSIS_HTCM_COOLANT_TEMP_Q8);
    temp(R::kCoolantPumpTemp, kWireCHASSIS_HTCM_COOLANT_PUMP_TEMP_Q8);
    temp(R::kDriveMotorCoolantTemp, kWireCHASSIS_HTCM_DRIVE_MOTOR_COOLANT_TEMP_Q8);
    bit(R::kCoolantLevelLow, kWireCHASSIS_HTCM_COOLANT_LEVEL_LOW);
    u16(R::kRefrigLowKpa, kWireCHASSIS_HTCM_REFRIG_LOW_KPA, 1.0);
    u16(R::kRefrigHighKpa, kWireCHASSIS_HTCM_REFRIG_HIGH_KPA, 1.0);
    temp(R::kRefrigTemp, kWireCHASSIS_HTCM_REFRIG_TEMP_Q8);
    temp(R::kRefrigDischargeTemp, kWireCHASSIS_HTCM_REFRIG_DISCHARGE_TEMP_Q8);
    byte(R::kModeDoor, kWireCHASSIS_HTCM_MODE_DOOR_CMD);
    bit(R::kOutsideAirValve, kWireCHASSIS_HTCM_OUTSIDE_AIR_VALVE_CMD);
    bit(R::kReversingValve, kWireCHASSIS_HTCM_REVERSING_VALVE_CMD);
    bit(R::kThreeWayCoolantValve, kWireCHASSIS_HTCM_THREE_WAY_COOLANT_VALVE_CMD);
    bit(R::kCoolantRecoveryValve, kWireCHASSIS_HTCM_COOLANT_RECOVERY_VALVE_CMD);
    bit(R::kHeaterValveFeed, ReadOnlyWireId(kWireCHASSIS_HTCM_HEATER_VALVE_FEED));
    bit(R::kCoolantPumpFeed, ReadOnlyWireId(kWireCHASSIS_HTCM_COOLANT_PUMP_FEED));
    byte(R::kCompressorDutyPct, kWireCHASSIS_APM_CMC_PWM_DUTY_PCT);
    byte(R::kCompressorFreqHz, kWireCHASSIS_APM_CMC_TARGET_FREQ_HZ);
    bit(R::kCompressorDriveEnabled, kWireCHASSIS_APM_CMC_DRIVE_ENABLED);
    bit(R::kCompressorInterlockClosed, kWireCHASSIS_APM_CMC_MOTOR_INTERLOCK_CLOSED);
    bit(R::kCompressorInverterFault, kWireCHASSIS_APM_CMC_IGBT_FAULT_ACTIVE);
    bit(R::kWindshieldHeatCommanded, kWireCHASSIS_APM_HWS_COMMAND_ACTIVE);
    bit(R::kWindshieldHeatDriving, kWireCHASSIS_APM_HWS_DRIVE_ENABLED);
    u16(R::kWindshieldRailV, kWireCHASSIS_APM_HWS_47V_OUTPUT_MV, 0.001);
    return out;
}

DriveReadings WireTruthChassis::drive_readings() const {
    using namespace electricsim::topology;
    using R = DriveReading;
    DriveReadings out{};
    auto at = [&out](R r) -> std::optional<double>& { return out[static_cast<int>(r)]; };
    auto f32 = [&](R r, std::uint32_t id) {
        if (auto v = read_float32(id)) at(r) = *v;
    };
    auto u32 = [&](R r, std::uint32_t id, double scale) {
        if (auto v = read_uint32(id)) at(r) = *v * scale;
    };
    auto u16 = [&](R r, std::uint32_t id, double scale) {
        if (auto v = read_uint16(id)) at(r) = *v * scale;
    };
    auto byte = [&](R r, std::uint32_t id) {
        if (auto v = read_byte(id)) at(r) = *v;
    };
    auto bit = [&](R r, std::uint32_t id) {
        if (auto v = read_bit(id)) at(r) = *v ? 1.0 : 0.0;
    };
    f32(R::kWheelSpeedLf, kWireCHASSIS_BTCM_WHEEL_SPEED_FL);
    f32(R::kWheelSpeedRf, kWireCHASSIS_BTCM_WHEEL_SPEED_FR);
    f32(R::kWheelSpeedLr, kWireCHASSIS_BTCM_WHEEL_SPEED_RL);
    f32(R::kWheelSpeedRr, kWireCHASSIS_BTCM_WHEEL_SPEED_RR);
    f32(R::kReferenceSpeed, kWireCHASSIS_BTCM_VEHICLE_SPEED);
    bit(R::kAntilockLamp, kWireCHASSIS_BTCM_IND_ANTILOCK);
    bit(R::kBrakeLamp, kWireCHASSIS_BTCM_IND_BRAKE);
    bit(R::kLowTractionLamp, kWireCHASSIS_BTCM_IND_LOW_TRAC);
    bit(R::kParkBrakeLamp, kWireCHASSIS_BTCM_IND_PARK_BRAKE);
    u32(R::kPackVolts, kWireCHASSIS_AD_PACK_VOLTAGE_MV, 0.001);
    u32(R::kInverterCapVolts, kWireCHASSIS_AD_CAP_VOLTAGE_MV, 0.001);
    u32(R::kIsolationKohm, kWireCHASSIS_AD_ISOLATION_KOHM, 1.0);
    bit(R::kTractionInverterDelivering, ReadOnlyWireId(kWireCHASSIS_PIM_INVERTER_ENERGISED));
    bit(R::kApmKeyOn, kWireCHASSIS_APM_KEY_ON);
    byte(R::kApmRunMode, kWireCHASSIS_APM_RUN_MODE);
    // Signed hundredths of a degree carried as the uint32 bit pattern of an int32.
    if (auto v = read_uint32(kWireCHASSIS_APM_MODULE_TEMP_CDEG))
        at(R::kApmModuleTemp) = SignedFromCell(*v) / 100.0;
    bit(R::kApm12vInBand, kWireCHASSIS_APM_STATUS_12V_NOMINAL);
    bit(R::kApmSetpointHigh, kWireCHASSIS_APM_APS_COMMAND_QUALIFIED);
    bit(R::kApmSetpointStale, kWireCHASSIS_APM_APS_COMMAND_STALE);
    byte(R::kApmSubsystems, kWireCHASSIS_APM_SUBSYS_ENABLED_MASK);
    byte(R::kApmLampRequests, kWireCHASSIS_APM_LAMP_REQUEST_MASK);
    byte(R::kApmActiveFaults, kWireCHASSIS_APM_ACTIVE_DTC_COUNT);
    u16(R::kApmWindshieldFeedbackVolts, kWireCHASSIS_APM_HWS_FEEDBACK_MV, 0.001);
    u16(R::kApmLoadShedCount, kWireCHASSIS_APM_LOAD_SHED_ACTIVATION_COUNT, 1.0);
    bit(R::kHtcmWakeUp, kWireCHASSIS_HTCM_WAKE_UP);
    byte(R::kIpcActiveCodes, kWireCHASSIS_IPC_ACTIVE_DTC_COUNT);
    return out;
}

bool WireTruthChassis::publish_coast_down_switch(bool on) {
    if (!attached()) return false;
    return write_bit(ProducerWireId(electricsim::topology::kWireDRIVER_ES_COAST_DOWN_SWITCH), on);
}

bool WireTruthChassis::publish_pedal_travel(std::uint16_t permille) {
    if (!attached()) return false;
    return impl_->table->write_element_state_level(
        electricsim::topology::kWireDRIVER_ES_PEDAL_TRAVEL,
        std::min<std::uint16_t>(permille, 1000u));
}

bool WireTruthChassis::publish_outside_air_temp(float temp_c) {
    if (!attached()) return false;
    // Span @source: config/topology.yaml CHASSIS_ES_OUTSIDE_AIR_TEMP (-40..+80 C).
    constexpr float kMinC = -40.0f;
    constexpr float kSpanC = 120.0f;
    const float frac = std::clamp((temp_c - kMinC) / kSpanC, 0.0f, 1.0f);
    return impl_->table->write_element_state_level(
        electricsim::topology::kWireCHASSIS_ES_OUTSIDE_AIR_TEMP,
        static_cast<std::uint16_t>(std::lround(frac * 1000.0f)));
}

bool WireTruthChassis::publish_pedal_sensor_open(bool open) {
    if (!attached()) return false;
    return impl_->table->write_element_state(
        electricsim::topology::kWireDRIVER_ES_PEDAL_SENSOR_OPEN, open);
}

bool WireTruthChassis::publish_reverse_select_switch(bool closed) {
    if (!attached()) return false;
    return write_bit(ProducerWireId(electricsim::topology::kWireDRIVER_ES_REVERSE_SELECT_SWITCH),
                     closed);
}

bool WireTruthChassis::publish_rsa_dim_buttons(bool up_held, bool down_held) {
    if (!attached()) return false;
    const bool up = write_bit(ProducerWireId(electricsim::topology::kWireDRIVER_ES_RSA_DIM_UP),
                              up_held);
    const bool down = write_bit(ProducerWireId(electricsim::topology::kWireDRIVER_ES_RSA_DIM_DOWN),
                                down_held);
    return up && down;
}

bool WireTruthChassis::publish_rsa_hvac_buttons(bool heat, bool vent, bool ac) {
    if (!attached()) return false;
    namespace topo = electricsim::topology;
    const bool h = write_bit(ProducerWireId(topo::kWireDRIVER_ES_RSA_HVAC_HEAT), heat);
    const bool v = write_bit(ProducerWireId(topo::kWireDRIVER_ES_RSA_HVAC_VENT), vent);
    const bool a = write_bit(ProducerWireId(topo::kWireDRIVER_ES_RSA_HVAC_AC), ac);
    return h && v && a;
}

bool WireTruthChassis::publish_wiper_pulse_ladder_kohm(std::uint16_t kohm) {
    if (!attached()) return false;
    return impl_->table->write_element_state_level(
        electricsim::topology::kWireDRIVER_ES_WIPER_PULSE_LADDER_KOHM, kohm);
}

bool WireTruthChassis::publish_battery_recovery_switch(bool held) {
    if (!attached()) return false;
    return impl_->table->write_element_state(
        electricsim::topology::kWireDRIVER_ES_BATTERY_RECOVERY_SWITCH, held);
}

bool WireTruthChassis::publish_rsa_trip_reset(bool held) {
    if (!attached()) return false;
    return impl_->table->write_element_state(
        electricsim::topology::kWireDRIVER_ES_RSA_TRIP_RESET, held);
}

bool WireTruthChassis::publish_master_cyl_pressure_permille(std::uint16_t permille) {
    if (!attached()) return false;
    return impl_->table->write_element_state_level(
        electricsim::topology::kWireCHASSIS_ES_MASTER_CYL_PRESSURE, permille);
}

bool WireTruthChassis::publish_sdm_connector_unplugged(bool unplugged) {
    if (!attached()) return false;
    return impl_->table->write_element_state(
        electricsim::topology::kWireDRIVER_ES_SDM_CONNECTOR_UNPLUGGED, unplugged);
}

std::optional<bool> WireTruthChassis::rsa_btsi_energised() const {
    return read_bit(ReadOnlyWireId(kWireCHASSIS_RSA_BTSI_ENERGISED));
}

}  // namespace ev1sim

#else  // !EV1SIM_HAVE_WIRE_TRUTH

// Disabled stub: the external sim wire-truth substrate is not available at build
// time (e.g. the CI integrated-build against tests/electricsim_stub, which has
// no wire_table.cpp / topology_generated.h). Factories return nullptr so every
// caller's `if (wire)` guard takes the legacy-ring path; the accessors exist
// only to satisfy the linker and never run.

namespace ev1sim {

struct WireTruthChassis::Impl {};

WireTruthChassis::WireTruthChassis() = default;
WireTruthChassis::~WireTruthChassis() = default;

std::unique_ptr<WireTruthChassis> WireTruthChassis::OpenFromEnv(const char*) {
    return nullptr;
}
std::unique_ptr<WireTruthChassis> WireTruthChassis::Attach(const std::string&) {
    return nullptr;
}

// Compiled out: the substrate is absent from this binary, so wire truth cannot be
// "requested but unavailable" — there is nothing to request it of. kDisabled is
// the honest answer and it keeps the connector's fatal path from firing on a
// build that was never meant to have a substrate. The distinction is not lost:
// EV1SIM_HAVE_WIRE_TRUTH is a build-time fact a reader can check directly,
// whereas the runtime hash mismatch this enum exists for is not.
WireTruthChassis::AttachOutcome WireTruthChassis::LastAttachOutcome() {
    return AttachOutcome::kDisabled;
}
const char* WireTruthChassis::AttachOutcomeName(AttachOutcome outcome) {
    switch (outcome) {
        case AttachOutcome::kNotAttempted:            return "NOT_ATTEMPTED";
        case AttachOutcome::kDisabled:                return "DISABLED";
        case AttachOutcome::kAttached:                return "ATTACHED";
        case AttachOutcome::kRequestedButUnavailable: return "REQUESTED_BUT_UNAVAILABLE";
    }
    return "UNKNOWN";
}
std::uint32_t WireTruthChassis::CompiledTopologyHash() { return 0U; }

bool WireTruthChassis::attached() const { return false; }
std::optional<bool> WireTruthChassis::read_bit(std::uint32_t) const {
    return std::nullopt;
}
std::optional<bool> WireTruthChassis::read_contact(electricsim::io::ElementStateId) const {
    return std::nullopt;
}
std::optional<std::uint8_t> WireTruthChassis::read_byte(std::uint32_t) const {
    return std::nullopt;
}
std::optional<std::uint16_t> WireTruthChassis::read_uint16(std::uint32_t) const {
    return std::nullopt;
}
std::optional<std::uint64_t> WireTruthChassis::read_uint64(std::uint32_t) const {
    return std::nullopt;
}
std::optional<float> WireTruthChassis::read_float32(std::uint32_t) const {
    return std::nullopt;
}
std::optional<std::uint32_t> WireTruthChassis::float32_write_count(std::uint32_t) const {
    return std::nullopt;
}
std::optional<std::uint32_t> WireTruthChassis::read_uint32(std::uint32_t) const {
    return std::nullopt;
}
int WireTruthChassis::apply_consumer_overlay(const ConsumerSinks&) const {
    return 0;
}
bool WireTruthChassis::write_bit(std::uint32_t, bool)          { return false; }
bool WireTruthChassis::write_byte(std::uint32_t, std::uint8_t) { return false; }
bool WireTruthChassis::write_uint16(std::uint32_t, std::uint16_t) { return false; }
bool WireTruthChassis::write_uint32(std::uint32_t, std::uint32_t) { return false; }
bool WireTruthChassis::write_uint64(std::uint32_t, std::uint64_t) { return false; }
bool WireTruthChassis::write_float32(std::uint32_t, float)     { return false; }
bool WireTruthChassis::mirror_signal(std::uint32_t, const std::uint8_t*, std::size_t) {
    return false;
}
std::optional<std::uint32_t> WireTruthChassis::btcm_cyl_pressure_fl_write_count() const {
    return std::nullopt;
}
std::optional<std::uint32_t> WireTruthChassis::pim_coast_drag_write_count() const {
    return std::nullopt;
}
std::optional<std::uint32_t> WireTruthChassis::btcm_cyl_pressure_fr_write_count() const {
    return std::nullopt;
}
std::optional<bool> WireTruthChassis::horn_low_drive() const {
    return std::nullopt;
}
std::optional<bool> WireTruthChassis::horn_high_drive() const {
    return std::nullopt;
}
std::optional<bool> WireTruthChassis::rsa_run_active() const {
    return std::nullopt;
}
std::optional<bool> WireTruthChassis::ad_main_contactor_closed() const {
    return std::nullopt;
}
std::optional<std::uint32_t> WireTruthChassis::ad_state_enum() const {
    return std::nullopt;
}
std::optional<std::uint32_t> WireTruthChassis::ad_isolation_chassis_ref_permille() const {
    return std::nullopt;
}
std::optional<std::uint32_t> WireTruthChassis::ad_active_dtc_bitmap() const {
    return std::nullopt;
}
std::optional<std::uint16_t> WireTruthChassis::bpm_ad_dtc_bitmap() const {
    return std::nullopt;
}
std::optional<std::uint32_t> WireTruthChassis::hv_bus_voltage_mv() const {
    return std::nullopt;
}
std::optional<std::int32_t> WireTruthChassis::hv_bus_pack_current_ma() const {
    return std::nullopt;
}
std::optional<float> WireTruthChassis::bpm_pack_voltage_v() const {
    return std::nullopt;
}
std::optional<float> WireTruthChassis::bpm_pack_current_a() const {
    return std::nullopt;
}
std::optional<std::uint64_t> WireTruthChassis::pim_active_dtc_bitmap_lo() const {
    return std::nullopt;
}
std::optional<std::uint64_t> WireTruthChassis::pim_active_dtc_bitmap_hi() const {
    return std::nullopt;
}
std::optional<bool> WireTruthChassis::ipc_service_soon_telltale() const {
    return std::nullopt;
}
std::optional<bool> WireTruthChassis::ipc_wait_telltale() const {
    return std::nullopt;
}
ev1sim::DashRsaConsole WireTruthChassis::rsa_console() const { return {}; }
std::optional<bool> WireTruthChassis::ipc_wait_drive() const {
    return std::nullopt;
}
std::optional<std::uint8_t> WireTruthChassis::apm_12v_status_code() const {
    return std::nullopt;
}
bool WireTruthChassis::publish_bpm_memory_fault(std::uint8_t) { return false; }
bool WireTruthChassis::publish_sdm_crash_pulse(std::uint32_t, bool) { return false; }
std::optional<bool> WireTruthChassis::sdm_driver_squib_fire() const { return std::nullopt; }
std::optional<bool> WireTruthChassis::sdm_passenger_squib_fire() const { return std::nullopt; }
bool WireTruthChassis::publish_hv_isolation_fault(std::uint8_t, std::uint32_t) {
    return false;
}
bool WireTruthChassis::publish_ps_motor_case_temp_q8(std::uint16_t) { return false; }
electricsim::io::WireTable* WireTruthChassis::table() const { return nullptr; }
std::optional<bool> WireTruthChassis::pim_cruise_active() const {
    return std::nullopt;
}
std::optional<float> WireTruthChassis::pim_cruise_setpoint_mps() const {
    return std::nullopt;
}
std::optional<bool> WireTruthChassis::ad_precharge_relay() const {
    return std::nullopt;
}
std::optional<float> WireTruthChassis::pim_coast_drag_nm() const {
    return std::nullopt;
}
std::optional<WireTruthChassis::BtcmMotorLeads> WireTruthChassis::btcm_motor_leads(
    BtcmBrakeMotor) const {
    return std::nullopt;
}
std::optional<std::int8_t> WireTruthChassis::btcm_park_latch_drive(bool) const {
    return std::nullopt;
}
std::optional<std::uint16_t> WireTruthChassis::pim_retard_request_permille() const {
    return std::nullopt;
}
std::optional<std::uint8_t> WireTruthChassis::wiper_sweep_position_pct() const {
    return std::nullopt;
}
std::optional<std::uint8_t> WireTruthChassis::window_motor_cmd(int) const {
    return std::nullopt;
}
std::optional<bool> WireTruthChassis::dilm_four_bar_lamp() const { return std::nullopt; }
std::optional<bool> WireTruthChassis::dilm_mirror_lamp() const { return std::nullopt; }
std::optional<bool> WireTruthChassis::climate_load_energised(ClimateLoad) const {
    return std::nullopt;
}
ChargerStatus WireTruthChassis::charger_status() const { return {}; }
ClimateReadings WireTruthChassis::climate_readings() const { return {}; }
DriveReadings WireTruthChassis::drive_readings() const { return {}; }
bool WireTruthChassis::publish_coast_down_switch(bool) { return false; }
bool WireTruthChassis::publish_pedal_travel(std::uint16_t) { return false; }
bool WireTruthChassis::publish_outside_air_temp(float) { return false; }
bool WireTruthChassis::publish_pedal_sensor_open(bool) { return false; }
bool WireTruthChassis::publish_reverse_select_switch(bool) { return false; }
bool WireTruthChassis::publish_rsa_dim_buttons(bool, bool) { return false; }
bool WireTruthChassis::publish_rsa_hvac_buttons(bool, bool, bool) { return false; }
bool WireTruthChassis::publish_wiper_pulse_ladder_kohm(std::uint16_t) { return false; }
bool WireTruthChassis::publish_battery_recovery_switch(bool) { return false; }
bool WireTruthChassis::publish_rsa_trip_reset(bool) { return false; }
bool WireTruthChassis::publish_master_cyl_pressure_permille(std::uint16_t) { return false; }
bool WireTruthChassis::publish_sdm_connector_unplugged(bool) { return false; }
std::optional<bool> WireTruthChassis::rsa_btsi_energised() const { return std::nullopt; }

}  // namespace ev1sim

#endif  // EV1SIM_HAVE_WIRE_TRUTH
