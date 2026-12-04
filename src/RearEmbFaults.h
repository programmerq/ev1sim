#pragma once

#include <cstdlib>

#include "RearEmbClamp.h"

namespace ev1sim {

/// The rear brake mechanism faults of one run, read from the same environment
/// variables the electricsim BTCM controller reads (electricsim
/// ev1/btcm/btcm_rear_mechanism_inject.hpp and BTCM_REAR_LATCH_SLIP in
/// ev1/btcm/controller.cpp), so the car's clamp and the BTCM's motor current
/// come from one injected mechanism:
///
///   BTCM_REAR_SPRING_LOSS_PCT=<LR>,<RR>  return spring strength lost, percent
///   BTCM_REAR_RUST_BOND_PCT=<LR>,<RR>    release drive that breaks a rust
///                                        bond, percent (over 100: never)
///   BTCM_REAR_LATCH_SLIP=<bits>          latch sets but does not hold
///   BTCM_REAR_GEAR_SEIZE=<bits>          gear train seizes (bit 0 LR, 1 RR)
///     BTCM_REAR_GEAR_SEIZE_AT_MS=<ms>    from this sim time (default at once)
///   BTCM_REAR_LATCH_SHAKE=<bits>         a set latch knocked loose once
///     BTCM_REAR_LATCH_SHAKE_AT_MS=<ms>   at this sim time (default at once)
///
/// Every amount is inferred (RearEmbClamp.h).  SimApp applies the plan to
/// its two clamps; the times count from the start of the run.
struct RearEmbFaultPlan {
    RearEmbClamp::Faults corner[2];  // 0 LR, 1 RR
    unsigned seize_bits = 0;
    double seize_at_s = 0.0;
    unsigned shake_bits = 0;
    double shake_at_s = 0.0;
    bool seize_done = false;
    bool shake_done = false;

    bool Any() const {
        for (const auto& f : corner)
            if (f.spring_loss > 0.0 || f.bond_effort > 0.0 || f.latch_slips)
                return true;
        return seize_bits != 0 || shake_bits != 0;
    }

    /// Two comma-separated percents ("LR,RR"; a lone value sets LR) as
    /// fractions, clamped to 0..4.  Null or empty leaves both 0.
    static void ParsePctPair(const char* s, double out[2]) {
        out[0] = out[1] = 0.0;
        if (s == nullptr) return;
        const char* p = s;
        for (int c = 0; c < 2 && *p; ++c) {
            char* end = nullptr;
            unsigned long pct = std::strtoul(p, &end, 0);
            if (end == p) return;
            if (pct > 400ul) pct = 400ul;
            out[c] = static_cast<double>(pct) / 100.0;
            if (*end != ',') return;
            p = end + 1;
        }
    }

    /// Read the plan through `get` (std::getenv in the app, a table in tests).
    template <typename Getenv>
    static RearEmbFaultPlan Read(Getenv get) {
        RearEmbFaultPlan plan;
        double spring[2], bond[2];
        ParsePctPair(get("BTCM_REAR_SPRING_LOSS_PCT"), spring);
        ParsePctPair(get("BTCM_REAR_RUST_BOND_PCT"), bond);
        const unsigned slip = Bits(get("BTCM_REAR_LATCH_SLIP"));
        for (int c = 0; c < 2; ++c) {
            plan.corner[c].spring_loss = spring[c] > 1.0 ? 1.0 : spring[c];
            plan.corner[c].bond_effort = bond[c];
            plan.corner[c].latch_slips = ((slip >> c) & 1u) != 0u;
        }
        plan.seize_bits = Bits(get("BTCM_REAR_GEAR_SEIZE"));
        plan.seize_at_s = Ms(get("BTCM_REAR_GEAR_SEIZE_AT_MS"));
        plan.shake_bits = Bits(get("BTCM_REAR_LATCH_SHAKE"));
        plan.shake_at_s = Ms(get("BTCM_REAR_LATCH_SHAKE_AT_MS"));
        return plan;
    }

    /// The standing faults, once at the start.
    void ApplyStanding(RearEmbClamp& lr, RearEmbClamp& rr) const {
        lr.SetFaults(corner[0]);
        rr.SetFaults(corner[1]);
    }

    /// The timed faults, on the step their time has come.
    void Step(double time_s, RearEmbClamp& lr, RearEmbClamp& rr) {
        RearEmbClamp* clamps[2] = {&lr, &rr};
        if (!seize_done && seize_bits != 0 && time_s >= seize_at_s) {
            for (int c = 0; c < 2; ++c)
                if ((seize_bits >> c) & 1u) clamps[c]->Seize();
            seize_done = true;
        }
        if (!shake_done && shake_bits != 0 && time_s >= shake_at_s) {
            for (int c = 0; c < 2; ++c)
                if ((shake_bits >> c) & 1u) clamps[c]->ShakeLatch();
            shake_done = true;
        }
    }

private:
    static unsigned Bits(const char* v) {
        return (v && v[0]) ? static_cast<unsigned>(std::strtoul(v, nullptr, 0) & 0x3u)
                           : 0u;
    }
    static double Ms(const char* v) {
        return (v && v[0]) ? static_cast<double>(std::strtoul(v, nullptr, 0)) / 1000.0
                           : 0.0;
    }
};

}  // namespace ev1sim
