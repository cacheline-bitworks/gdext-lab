#include "engine_base.h"
#include <godot_cpp/core/math.hpp>
#include <cmath>
#include <godot_cpp/core/class_db.hpp>
#include "engine_phenomenological.h"

void EnginePhenomenological::_bind_methods() {
ClassDB::bind_method(D_METHOD("set_max_torque", "max_torque"), &EnginePhenomenological::set_max_torque);
ClassDB::bind_method(D_METHOD("get_max_torque"),&EnginePhenomenological::get_max_torque);
ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_torque" ), "set_max_torque", "get_max_torque");

ClassDB::bind_method(D_METHOD("set_idle_rpm", "rpm"), &EnginePhenomenological::set_idle_rpm);
ClassDB::bind_method(D_METHOD("get_idle_rpm"), &EnginePhenomenological::get_idle_rpm);
ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "idle_rpm"),"set_idle_rpm", "get_idle_rpm");

ClassDB::bind_method(D_METHOD("set_redline_rpm", "rpm"), &EnginePhenomenological::set_redline_rpm);
ClassDB::bind_method(D_METHOD("get_redline_rpm"), &EnginePhenomenological::get_redline_rpm);
ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "redline_rpm"), "set_redline_rpm", "get_redline_rpm");

ClassDB::bind_method(D_METHOD("set_friction_base", "base"), &EnginePhenomenological::set_friction_base);
ClassDB::bind_method(D_METHOD("get_friction_base"), &EnginePhenomenological::get_friction_base);
ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "friction_base"), "set_friction_base", "get_friction_base");

ClassDB::bind_method(D_METHOD("set_friction_coeff", "coeff"), &EnginePhenomenological::set_friction_coeff);
ClassDB::bind_method(D_METHOD("get_friction_coeff"), &EnginePhenomenological::get_friction_coeff);
ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "friction_coeff"), "set_friction_coeff", "get_friction_coeff");

ClassDB::bind_method(D_METHOD("set_redline_recover_rpm", "rpm"), &EnginePhenomenological::set_redline_recover_rpm);
ClassDB::bind_method(D_METHOD("get_redline_recover_rpm"), &EnginePhenomenological::get_redline_recover_rpm);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "redline_recover_rpm"), "set_redline_recover_rpm", "get_redline_recover_rpm");

ClassDB::bind_method(D_METHOD("set_max_turbo_rpm", "val"), &EnginePhenomenological::set_max_turbo_rpm);
ClassDB::bind_method(D_METHOD("get_max_turbo_rpm"), &EnginePhenomenological::get_max_turbo_rpm);
 ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_turbo_rpm"), "set_max_turbo_rpm", "get_max_turbo_rpm");

 ClassDB::bind_method(D_METHOD("set_max_boost_bar", "val"), &EnginePhenomenological::set_max_boost_bar);
 ClassDB::bind_method(D_METHOD("get_max_boost_bar"), &EnginePhenomenological::get_max_boost_bar);
  ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_boost_bar"), "set_max_boost_bar", "get_max_boost_bar");

    ClassDB::bind_method(D_METHOD("set_turbo_tau", "val"), &EnginePhenomenological::set_turbo_tau);
    ClassDB::bind_method(D_METHOD("get_turbo_tau"), &EnginePhenomenological::get_turbo_tau);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "turbo_tau"), "set_turbo_tau", "get_turbo_tau");

    ClassDB::bind_method(D_METHOD("set_boost_gain", "val"), &EnginePhenomenological::set_boost_gain);
    ClassDB::bind_method(D_METHOD("get_boost_gain"), &EnginePhenomenological::get_boost_gain);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "boost_gain"), "set_boost_gain", "get_boost_gain");

    ClassDB::bind_method(D_METHOD("get_turbo_rpm"), &EnginePhenomenological::get_turbo_rpm);

    // Overrun hysteresis
    ClassDB::bind_method(D_METHOD("set_overrun_enter_rpm", "rpm"), &EnginePhenomenological::set_overrun_enter_rpm);
    ClassDB::bind_method(D_METHOD("get_overrun_enter_rpm"), &EnginePhenomenological::get_overrun_enter_rpm);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "overrun_enter_rpm"), "set_overrun_enter_rpm", "get_overrun_enter_rpm");

    ClassDB::bind_method(D_METHOD("set_overrun_exit_rpm", "rpm"), &EnginePhenomenological::set_overrun_exit_rpm);
    ClassDB::bind_method(D_METHOD("get_overrun_exit_rpm"), &EnginePhenomenological::get_overrun_exit_rpm);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "overrun_exit_rpm"), "set_overrun_exit_rpm", "get_overrun_exit_rpm");

    // Torque curve shape
    ClassDB::bind_method(D_METHOD("set_torque_peak_rpm", "rpm"), &EnginePhenomenological::set_torque_peak_rpm);
    ClassDB::bind_method(D_METHOD("get_torque_peak_rpm"), &EnginePhenomenological::get_torque_peak_rpm);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "torque_peak_rpm"), "set_torque_peak_rpm", "get_torque_peak_rpm");

    ClassDB::bind_method(D_METHOD("set_torque_idle_mult", "mult"), &EnginePhenomenological::set_torque_idle_mult);
    ClassDB::bind_method(D_METHOD("get_torque_idle_mult"), &EnginePhenomenological::get_torque_idle_mult);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "torque_idle_mult"), "set_torque_idle_mult", "get_torque_idle_mult");

    ClassDB::bind_method(D_METHOD("set_torque_redline_mult", "mult"), &EnginePhenomenological::set_torque_redline_mult);
    ClassDB::bind_method(D_METHOD("get_torque_redline_mult"), &EnginePhenomenological::get_torque_redline_mult);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "torque_redline_mult"), "set_torque_redline_mult", "get_torque_redline_mult");
}

void EnginePhenomenological::set_max_torque(float p_val) {
    // Floor at 0. NaN falls through (NaN > 0 is false) → 0 — a dead
    // engine, but not NaN. No upper cap (same policy as EngineSimple).
    m_max_torque = p_val > 0.0f ? p_val : 0.0f;
}

float EnginePhenomenological::get_max_torque() const {
    return m_max_torque;
}

void EnginePhenomenological::set_idle_rpm(float p_val) {
    if (std::isnan(p_val)) return;
    // Enforce idle < redline. Without this, idle=9000 redline=8000 makes
    // CLAMP(rpm, 9000, 8000) return 9000 always, span goes negative,
    // and p_rpm >= m_redline_rpm is true → permanent RevLimitCut.
    const float max_idle = m_redline_rpm - 1.0f;
    if (p_val > max_idle) p_val = max_idle;
    if (p_val < 1.0f) p_val = 1.0f;
    m_idle_rpm = p_val;

    // Re-clamp downstream windows to the new idle.
    if (m_redline_recover_rpm < m_idle_rpm + 1.0f) {
        m_redline_recover_rpm = m_idle_rpm + 1.0f;
    }
    if (m_overrun_enter_rpm < m_idle_rpm + 100.0f) {
        m_overrun_enter_rpm = m_idle_rpm + 100.0f;
    }
    if (m_overrun_exit_rpm < m_idle_rpm) {
        m_overrun_exit_rpm = m_idle_rpm;
    }
}
float EnginePhenomenological::get_idle_rpm() const {
    return m_idle_rpm;
}
void EnginePhenomenological::set_redline_rpm(float p_val) {
    if (std::isnan(p_val)) return;
    m_redline_rpm = (p_val > m_idle_rpm + 1.0f) ? p_val : (m_idle_rpm + 1.0f);

    // Keep recover within the new redline. Floor at idle + 1 — if
    // redline drops below idle + 101, `redline - 100` would put recover
    // *below* idle, and `p_rpm < recover` would be false at every
    // clamped rpm (which is always >= idle) → RevLimitCut deadlock.
    if (m_redline_recover_rpm > m_redline_rpm - 100.0f) {
        m_redline_recover_rpm = m_redline_rpm - 100.0f;
    }
    if (m_redline_recover_rpm < m_idle_rpm + 1.0f) {
        m_redline_recover_rpm = m_idle_rpm + 1.0f;
    }
}
float EnginePhenomenological::get_redline_rpm() const {
    return m_redline_rpm;
}
void EnginePhenomenological::set_friction_base(float p_val) {
    m_friction_base = p_val > 0.0f ? p_val : 0.0f;
}
float EnginePhenomenological::get_friction_base() const {
    return m_friction_base;
}
void  EnginePhenomenological::set_friction_coeff(float p_val) {
    m_friction_coeff = p_val > 0.0f ? p_val : 0.0f;  

}
float EnginePhenomenological::get_friction_coeff() const {
    return m_friction_coeff;
}
void EnginePhenomenological::set_redline_recover_rpm(float p_val) {
    if (std::isnan(p_val)) return;
    m_redline_recover_rpm = CLAMP(p_val, m_idle_rpm, m_redline_rpm);
}
float EnginePhenomenological::get_redline_recover_rpm() const {
    return m_redline_recover_rpm;
}

void EnginePhenomenological::set_max_turbo_rpm(float p_val) {
    // Floor at 1 RPM — 0 would make boost_ratio = turbo_rpm / 0 = inf,
    // then boost_bar = inf, then torque = NaN. NaN falls through (NaN > 0
    // false) → 1.0, safe.
    m_max_turbo_rpm = p_val > 0.0f ? p_val : 1.0f;
}
float EnginePhenomenological::get_max_turbo_rpm() const {
    return m_max_turbo_rpm;
}

void EnginePhenomenological::set_max_boost_bar(float p_val) {
    if (!std::isfinite(p_val)) return;
    // 20 bar ceiling catches unit bugs (bar vs psi vs kPa) — no
    // road or race engine runs above this.
    if (p_val > 20.0f) p_val = 20.0f;
    m_max_boost_bar = p_val >= 0.0f ? p_val : 0.0f;
}
float EnginePhenomenological::get_max_boost_bar() const {
    return m_max_boost_bar;
}

void EnginePhenomenological::set_turbo_tau(float p_val) {
    // Guard against zero: tau=0 → alpha=1 → instant spool → no lag feel.
    // Clamping at 0.01s means "as fast as physically possible" without
    // breaking the math.
    m_turbo_tau = p_val > 0.01f ? p_val : 0.01f;
}
float EnginePhenomenological::get_turbo_tau() const {
    return m_turbo_tau;
}

void EnginePhenomenological::set_boost_gain(float p_val) {
    // 0 = NA (no boost applied). 0.5 = healthy turbo. 1.5+ = race turbo.
    // isfinite catches both NaN and ±inf — a `>= 0` ternary lets NaN
    // fall to 0 (safe) but lets inf through, and `boost_bar * inf`
    // at startup (boost_bar = 0) produces 0 × inf = NaN.
    if (!std::isfinite(p_val)) return;
    m_boost_gain = p_val >= 0.0f ? p_val : 0.0f;
}
float EnginePhenomenological::get_boost_gain() const {
    return m_boost_gain;
}

void EnginePhenomenological::set_overrun_enter_rpm(float p_val) {
    if (std::isnan(p_val)) return;
    // Must sit above idle (with margin) and below redline (with margin)
    m_overrun_enter_rpm = Math::clamp(p_val, m_idle_rpm + 100.0f, m_redline_rpm - 200.0f);
}

void EnginePhenomenological::set_overrun_exit_rpm(float p_val) {
    if (std::isnan(p_val)) return;
    // Must be below enter (hysteresis) and at/above idle
    m_overrun_exit_rpm = Math::clamp(p_val, m_idle_rpm, m_overrun_enter_rpm - 100.0f);
}

void EnginePhenomenological::set_torque_peak_rpm(float p_val) {
    if (std::isnan(p_val)) return;
    const float span = m_redline_rpm - m_idle_rpm;
    if (span < 1.0f) return;
    const float norm = (p_val - m_idle_rpm) / span;
    m_torque_peak_norm = Math::clamp(norm, 0.05f, 0.95f);
}

float EnginePhenomenological::get_torque_peak_rpm() const {
    return m_idle_rpm + m_torque_peak_norm * (m_redline_rpm - m_idle_rpm);
}

void EnginePhenomenological::set_torque_idle_mult(float p_val) {
    if (std::isnan(p_val)) return;
    // 0 = no torque at idle (won't idle), 1 = same as peak (flat low end)
    m_torque_idle_mult = Math::clamp(p_val, 0.1f, 1.0f);
}

void EnginePhenomenological::set_torque_redline_mult(float p_val) {
    if (std::isnan(p_val)) return;
    // 0 = engine dies at redline, 1 = holds peak all the way
    m_torque_redline_mult = Math::clamp(p_val, 0.1f, 1.0f);
}

float EnginePhenomenological::get_turbo_rpm() const {
    return m_turbo_rpm;
}

float EnginePhenomenological::torque_curve(float p_norm) const {
    // Piecewise linear curve peaking at m_torque_peak_norm.
    // Below peak: linear from m_torque_idle_mult up to 1.0
    // Above peak: linear from 1.0 down to m_torque_redline_mult
    //
    // Defaults (peak=0.4, idle=0.7, redline=0.6) give:
    //   norm=0    → 0.7
    //   norm=0.4  → 1.0  (peak)
    //   norm=1.0  → 0.6
    //
    // Example shapes:
    //   F1 engine:  peak=0.65, idle=0.5, redline=0.75 — peaky, pulls to redline
    //   Diesel van: peak=0.15, idle=0.75, redline=0.45 — flat then falls
    //   AMG V8:     peak=0.40, idle=0.65, redline=0.70 — broad plateau
    const float peak = Math::clamp(m_torque_peak_norm, 0.05f, 0.95f);

    if (p_norm <= peak) {
        // Rise from idle_mult to 1.0 over [0, peak]
        return m_torque_idle_mult + (1.0f - m_torque_idle_mult) * (p_norm / peak);
    } else {
        // Fall from 1.0 to redline_mult over [peak, 1]
        const float tail_span = 1.0f - peak;
        return 1.0f - (1.0f - m_torque_redline_mult) * ((p_norm - peak) / tail_span);
    }
}
EngineState EnginePhenomenological::next_state(float p_rpm, float p_throttle) const {
    // Priority order — first match wins.

    // 1. RevLimitCut — highest priority, can enter from any state.
    // Hysteresis: once here, must drop below recover_rpm to exit.
    if (m_state == EngineState::RevLimitCut) {
        if (p_rpm < m_redline_recover_rpm) return EngineState::Running;
        return EngineState::RevLimitCut;
    }
    if (p_rpm >= m_redline_rpm) return EngineState::RevLimitCut;

    // 2. OverrunCut — throttle lifted at speed (fuel cut for coasting).
    // Hysteresis: once here, must see throttle or drop below exit_rpm.
    if (m_state == EngineState::OverrunCut) {
        if (p_throttle > 0.05f || p_rpm < m_overrun_exit_rpm) return EngineState::Running;
        return EngineState::OverrunCut;
    }
    if (p_throttle < 0.02f && p_rpm > m_overrun_enter_rpm) return EngineState::OverrunCut;

    // 3. Idle — throttle off, RPM near idle.
    // No hysteresis on this one: state carries no torque difference
    // from Running, so flip-flop at the boundary is purely cosmetic.
    if (p_throttle < 0.02f && p_rpm < m_idle_rpm + 100.0f) return EngineState::Idle;

    return EngineState::Running;
}
EngineOutput EnginePhenomenological::step(float rpm, float throttle, float dt) {
    EngineOutput out{};

    // NaN guard. CLAMP(NaN, lo, hi) returns NaN (both comparisons are
    // false). A NaN rpm or throttle would poison torque → wheel spin →
    // velocity → position, permanently. Also guards dt because the
    // turbo integrator's exp(-dt/tau) would produce NaN if dt is NaN.
    // Matches EngineSimple's guard.
    if (std::isnan(rpm) || std::isnan(throttle) || std::isnan(dt)) {
        out.rpm    = m_idle_rpm;
        out.torque = 0.0f;
        out.load   = 0.0f;
        out.state  = m_state;
        return out;
    }

    // 1. Clamp inputs
    const float clamped_rpm = CLAMP(rpm, m_idle_rpm, m_redline_rpm);
    const float clamped_thr = CLAMP(throttle, 0.0f, 1.0f);
    
    // 2. Advanced state machine
    m_state = next_state(clamped_rpm, clamped_thr);

    // 3. Combustion torque (0 during fuel cut)
    float combustion_torque = 0.0f;
    if (m_state != EngineState::OverrunCut && m_state != EngineState::RevLimitCut) {
        const float span = m_redline_rpm - m_idle_rpm;
        const float norm = (span > 0.0f) ? ((clamped_rpm - m_idle_rpm)/ span) :  0.0f;
        combustion_torque = m_max_torque * torque_curve(norm) * clamped_thr;
    }

    // --- 3b. Turbo spool (Phase 2) ---
    // Flow proxy: rpm_norm × throttle. This is the simplification —
    // real turbos spin from exhaust enthalpy, which is roughly proportional
    // to (mass air flow × exhaust temp). Both terms scale with RPM and
    // throttle, so the product captures the important behavior: throttle
    // lift → flow drops → turbo decays; throttle in → flow rises → turbo spools.
    const float rpm_span = m_redline_rpm - m_idle_rpm;
    const float rpm_norm_flow = (rpm_span > 0.0f)
        ? ((clamped_rpm - m_idle_rpm) / rpm_span)
        : 0.0f;
    const float flow_norm = rpm_norm_flow * clamped_thr;
    const float target_turbo_rpm = m_max_turbo_rpm * flow_norm;

    // Exponential approach: unconditionally stable at any dt.
    // alpha = 1 - exp(-dt/tau): at dt=tau, alpha≈0.63 (63% of the way);
    // at dt=3*tau, alpha≈0.95 (95% there). Never exceeds 1, so no
    // overshoot, no divergence. Compare to explicit Euler which would
    // become unstable if dt/tau > 2 — at 5 Hz scheduler rate (dt=0.2s)
    // with tau=0.3s that's dt/tau=0.67, still OK, but if a designer set
    // tau=0.05s it would blow up. Exponential is safe for all inputs.
    if (dt > 0.0f && m_turbo_tau > 0.0f) {
        const float alpha = 1.0f - std::exp(-dt / m_turbo_tau);
        m_turbo_rpm += alpha * (target_turbo_rpm - m_turbo_rpm);
    }

    // Wastegate: hard cap on shaft speed. This models the "boost control"
    // solenoid opening once target boost is reached. It's a simplification
    // of the real behavior (which targets boost pressure, not shaft speed),
    // but for our purposes it produces the right feel: boost plateaus at
    // m_max_boost_bar, exhaust keeps flowing, everything stays stable.
    m_turbo_rpm = CLAMP(m_turbo_rpm, 0.0f, m_max_turbo_rpm);

    // Boost pressure from shaft speed (linear — monotone, easy to tune)
    const float boost_ratio = (m_max_turbo_rpm > 0.0f) ? (m_turbo_rpm / m_max_turbo_rpm) : 0.0f;
    const float boost_bar = m_max_boost_bar * boost_ratio;
    out.turbo_pressure = boost_bar;

    // Apply boost to combustion torque. Multiplicative because boost
    // adds air mass, which adds fuel, which adds torque — all proportional.
    // boost_gain=0 makes the entire expression (1 + 0 × x) = 1, so no
    // boost applied (identical to NA). Set from 0 to ~1.5 for realistic range.
    if (combustion_torque > 0.0f) {
        combustion_torque *= (1.0f + boost_bar * m_boost_gain);
    }

    // 4. Friction — always subtracted. During overrun/rev-cut combustion
    // is 0, so torque goes negative (engine braking). Friction is what
    // pulls RPM down when fuel is cut.
    const float friction = m_friction_base + m_friction_coeff * clamped_rpm;

    // 5. Net torque
    out.torque = combustion_torque - friction;

    // 6. load and overrun intensity
    out.load = (m_max_torque > 0.0f) ? CLAMP(combustion_torque / m_max_torque, 0.0f, 1.0f) : 0.0f; 
    if (m_state == EngineState::OverrunCut) {
        out.overrun_intensity = CLAMP((clamped_rpm - m_idle_rpm) / (m_redline_rpm - m_idle_rpm), 0.0f, 1.0f);

    } else {
        out.overrun_intensity = 0.0f;
    } 

    // 7. Remaining outputs
    out.rpm = clamped_rpm;
    // turbo pressure defaults zero..will be added at phase 2, same to fuel flow
    out.state = m_state;

    return out;
}
