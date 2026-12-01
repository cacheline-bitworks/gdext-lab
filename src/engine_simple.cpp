#include "engine_simple.h"

#include <cmath>

#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/core/math.hpp>

void EngineSimple::_bind_methods() {
    ClassDB::bind_method(D_METHOD("set_max_torque", "torque"), &EngineSimple::set_max_torque);
    ClassDB::bind_method(D_METHOD("get_max_torque" ), &EngineSimple::get_max_torque);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_torque"), "set_max_torque", "get_max_torque");

    ClassDB::bind_method(D_METHOD("set_idle_rpm", "rpm"), &EngineSimple::set_idle_rpm);
    ClassDB::bind_method(D_METHOD("get_idle_rpm"), &EngineSimple::get_idle_rpm);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "idle_rpm"), "set_idle_rpm", "get_idle_rpm");

    ClassDB::bind_method(D_METHOD("set_redline_rpm", "rpm"), &EngineSimple::set_redline_rpm);
    ClassDB::bind_method(D_METHOD("get_redline_rpm"), &EngineSimple::get_redline_rpm);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "redline_rpm"), "set_redline_rpm", "get_redline_rpm");

}
void EngineSimple::set_max_torque(float p_val) {
    m_max_torque = p_val > 0.0f ? p_val : 0.0f;
}
float EngineSimple::get_max_torque() const {
    return m_max_torque;
}

void EngineSimple::set_idle_rpm(float p_val) {
    m_idle_rpm = p_val > 0.0f ? p_val : 1.0f; 
}
float EngineSimple::get_idle_rpm() const {
    return m_idle_rpm;
}


void EngineSimple::set_redline_rpm(float p_val) {
    // Reject NaN — comparison-based fallback would take the (idle + 1)
    // branch, which is safe but accidental.
    if (std::isnan(p_val)) return;
    // Redline must exceed idle, AND must be capped to a physically sane
    // maximum. Without the cap, a frontend bug (wrong units, typo) can
    // set redline to 1,000,000 RPM, stretching the torque curve so thin
    // the car barely accelerates with no obvious error. 20,000 RPM is
    // above any production or racing engine.
    constexpr float MAX_REDLINE_RPM = 20000.0f;
    float target = (p_val > m_idle_rpm + 1.0f) ? p_val : (m_idle_rpm + 1.0f);
    if (target > MAX_REDLINE_RPM) target = MAX_REDLINE_RPM;
    m_redline_rpm = target;
}

float EngineSimple::get_redline_rpm() const {
    return m_redline_rpm;
}

EngineOutput EngineSimple::step(float rpm, float throttle, float /*dt*/) {
     EngineOutput out{};
    // NaN guard. CLAMP is a comparison-based macro — NaN compares false
    // to both (v < min and v > max), so the macro returns NaN unchanged.
    // A NaN rpm or throttle poisons the torque output, which then poisons
    // the wheel spin integrator, then velocity, then position. Report
    // idle / zero torque, matching the "no fuel" case; next step with
    // valid inputs produces correct force normally.
    if (std::isnan(rpm) || std::isnan(throttle)) {
        out.rpm    = m_idle_rpm;
        out.torque = 0.0f;
        out.load   = 0.0f;
        return out;
    }
    // Rev limiter: hard fuel cut at redline. No torque above redline —
     // the engine coasts down naturally. This is the simplest possible
     // limiter and is still "Simple": no hysteresis, no bounce, no states.
     // EnginePhenomenological will add the classic limiter-bounce feel.
     if (rpm >= m_redline_rpm) {
         out.rpm    = m_redline_rpm;
         out.torque = 0.0f;
         out.load   = 0.0f;
         return out;
     }
     // --- 1. Clamp inputs --
     const float clamped_rpm = CLAMP(rpm, m_idle_rpm, m_redline_rpm);
     const float clamped_thr = CLAMP(throttle, 0.0f, 1.0f);
     // --- 2. Normalize RPM across usable span --
     const float span = m_redline_rpm - m_idle_rpm;
     const float norm = (span > 0.0f) ? ((clamped_rpm - m_idle_rpm)/ span) : 0.0f;
     // --- 3 Symetric torque curve  ---
     //peak at mid RPM(0.5)
     const float centered = norm - 0.5f;
     const float curve = 1.0f - centered * centered;
     // -- 4. Torque output ---
     out.torque = m_max_torque * curve * clamped_thr;
     // -- 5. load: normalized actual output ---
     // audio and such wants it
     out.load = CLAMP(curve * clamped_thr, 0.0f, 1.0f);

     out.rpm = clamped_rpm;

     return out;

}