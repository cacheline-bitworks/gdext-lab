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


}

void EnginePhenomenological::set_max_torque(float p_val) {
    m_max_torque = p_val > 0.0f ? p_val : 0.0f;

}

float EnginePhenomenological::get_max_torque() const {
    return m_max_torque;
}

void EnginePhenomenological::set_idle_rpm(float p_val) {
    m_idle_rpm = p_val > 0.0f ? p_val : 1.0f;
}
float EnginePhenomenological::get_idle_rpm() const {
    return m_idle_rpm;
}
void EnginePhenomenological::set_redline_rpm(float p_val) {
    m_redline_rpm = (p_val > m_idle_rpm + 1.0f) ? p_val : (m_idle_rpm + 1.0f);
    // Keep recover within the new redline. Otherwise the limiter's exit
    // threshold sits above its entry threshold and the state machine
    // deadlocks in RevLimitCut.
    if (m_redline_recover_rpm > m_redline_rpm - 100.0f) {
        m_redline_recover_rpm = m_redline_rpm - 100.0f;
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
m_redline_recover_rpm =  CLAMP(p_val, m_idle_rpm ,m_redline_rpm );
}
float EnginePhenomenological::get_redline_recover_rpm() const {
    return m_redline_recover_rpm;
}

void EnginePhenomenological::set_max_turbo_rpm(float p_val) {
    m_max_turbo_rpm = p_val > 0.0f ? p_val : 1.0f;
}
float EnginePhenomenological::get_max_turbo_rpm() const {
    return m_max_turbo_rpm;
}

void EnginePhenomenological::set_max_boost_bar(float p_val) {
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
    // Allow zero because "boost_gain = 0" is the documented way to turn
    // the turbo off entirely (same engine, just no torque multiplier).
    m_boost_gain = p_val >= 0.0f ? p_val : 0.0f;
}
float EnginePhenomenological::get_boost_gain() const {
    return m_boost_gain;
}

float EnginePhenomenological::get_turbo_rpm() const {
    return m_turbo_rpm;
}

float EnginePhenomenological::torque_curve(float p_norm) {
    // Peak at norm = 0.4(40% of usable rpm span).
    // falls to 0.7 at idle, 0.6 at redline. 
    // asymetric - slow rise fast fall --matches real world dyno curves
    if (p_norm <= 0.4f) {
        return 0.7f + 0.3f * (p_norm/ 0.4f);

    } else {
        return 1.0f - 0.4f * ((p_norm - 0.4f)/ 0.6f);
    }
}
EngineState EnginePhenomenological::next_state(float p_rpm, float p_throttle) const {
    // Priority matters

    //1. RevLimitCut -- highyerst priority - can enter from anywhere
    if (m_state == EngineState::RevLimitCut) {
        if (p_rpm < m_redline_recover_rpm) return EngineState::Running;
        return EngineState::RevLimitCut;
    }
    if (p_rpm >= m_redline_rpm) return EngineState::RevLimitCut;
    // 2. OverrunCut -- throttle lifted at speed
    if(m_state ==  EngineState::OverrunCut) {
        if (p_throttle > 0.05f || p_rpm < m_overrun_exit_rpm) return EngineState::Running;
        return EngineState::OverrunCut;
    }
    if (p_throttle < 0.02f && p_rpm > m_overrun_enter_rpm) return EngineState::OverrunCut;

    // 3. idle -- throttle off, RPM near idle
    if (p_throttle < 0.02f && p_rpm < m_idle_rpm + 100.0f) return EngineState::Idle;

    return EngineState::Running;
}
EngineOutput EnginePhenomenological::step(float rpm, float throttle, float dt) {
    EngineOutput out{};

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

    // 4. friction (always applied, positive or negative)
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
