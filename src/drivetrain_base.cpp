#include "drivetrain_base.h"
#include <cmath>
#include <godot_cpp/core/math.hpp>
#include <godot_cpp/core/class_db.hpp>


void DrivetrainBase::_bind_methods() {
    ClassDB::bind_method(D_METHOD("set_gear", "gear"), &DrivetrainBase::set_gear);
    ClassDB::bind_method(D_METHOD("get_gear"), &DrivetrainBase::get_gear);
    ADD_PROPERTY(PropertyInfo(Variant::INT, "gear"), "set_gear", "get_gear");

    ClassDB::bind_method(D_METHOD("set_clutch", "clutch"), &DrivetrainBase::set_clutch);
    ClassDB::bind_method(D_METHOD("get_clutch"), &DrivetrainBase::get_clutch);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "clutch"), "set_clutch", "get_clutch");

    ClassDB::bind_method(D_METHOD("set_layout", "layout"), &DrivetrainBase::set_layout);
    ClassDB::bind_method(D_METHOD("set_diff_bias", "bias"), &DrivetrainBase::set_diff_bias);

    ClassDB::bind_method(D_METHOD("get_drive_fraction", "index"), &DrivetrainBase::get_drive_fraction);
    ClassDB::bind_method(D_METHOD("set_drive_fraction", "index", "fraction"), &DrivetrainBase::set_drive_fraction);

    ClassDB::bind_method(D_METHOD("get_engine_rpm"),     &DrivetrainBase::get_engine_rpm);
    ClassDB::bind_method(D_METHOD("get_engine_load"),    &DrivetrainBase::get_engine_load);
    ClassDB::bind_method(D_METHOD("get_engine_torque"),  &DrivetrainBase::get_engine_torque);
    ClassDB::bind_method(D_METHOD("get_turbo_pressure"), &DrivetrainBase::get_turbo_pressure);
    ClassDB::bind_method(D_METHOD("get_engine_state"),   &DrivetrainBase::get_engine_state);
    ClassDB::bind_method(D_METHOD("get_forward_gear_count"), &DrivetrainBase::get_forward_gear_count);
    ClassDB::bind_method(D_METHOD("get_wheel_torque", "index"), &DrivetrainBase::get_wheel_torque);
    // Read-only inspector exposure. Empty setter = no edit in Inspector.
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "engine_torque"), "", "get_engine_torque");

    // Capability queries — external code uses these to know what's installed.
    ClassDB::bind_method(D_METHOD("has_gearbox"), &DrivetrainBase::has_gearbox);
    ClassDB::bind_method(D_METHOD("has_engine"),  &DrivetrainBase::has_engine);
}

DrivetrainResult DrivetrainBase::step(const std::array<float, 4> &wheel_rpms,
                                       float throttle, float dt) {
    // do_step() does the work; cache for the get_* accessors.
    m_last_result = do_step(wheel_rpms, throttle, dt);
    return m_last_result;
}

void DrivetrainBase::set_clutch(float p_clutch) {
    if (std::isnan(p_clutch)) return;
    m_clutch = Math::clamp(p_clutch, 0.0f, 1.0f);
}

float DrivetrainBase::get_engine_rpm() const { return m_last_result.engine_rpm; }
float DrivetrainBase::get_engine_load() const { return m_last_result.engine_load; }
float DrivetrainBase::get_engine_torque() const { return m_last_result.engine_torque; }
float DrivetrainBase::get_turbo_pressure() const { return m_last_result.turbo_pressure; }
int   DrivetrainBase::get_engine_state() const { return (int)m_last_result.engine_state; }
float DrivetrainBase::get_wheel_torque(int p_index) const {
    return (p_index >= 0 && p_index < 4) ? m_last_result.wheel_torque[p_index] : 0.0f;
}

void DrivetrainBase::set_layout(int p_layout) {
    switch (p_layout) {
        case 0: // AWD
            m_drive_fraction[0] = m_drive_fraction[1] = m_drive_fraction[2] = m_drive_fraction[3] = 0.25f;
            break;
        case 1: // RWD
            m_drive_fraction[0] = m_drive_fraction[1] = 0.0f;
            m_drive_fraction[2] = m_drive_fraction[3] = 0.5f;
            break;
        case 2: // FWD
            m_drive_fraction[0] = m_drive_fraction[1] = 0.5f;
            m_drive_fraction[2] = m_drive_fraction[3] = 0.0f;
            break;
        default:
            // Invalid layout — fall back to AWD rather than leaving whatever
            // fractions were previously set. Silent stale-state was a footgun.
            m_drive_fraction[0] = m_drive_fraction[1] = m_drive_fraction[2] = m_drive_fraction[3] = 0.25f;
            break;
    }
}

void DrivetrainBase::set_drive_fraction(int p_index, float p_fraction) {
    if (p_index < 0 || p_index >= 4) return;
    // Clamp to [0, 1]. Fractions don't need to sum to 1 — the field is
    // a per-wheel share of total torque, so 0.25×4 (AWD), 0.5×2+0×2
    // (RWD/FWD), and 1.0 on a single wheel all behave sensibly.
    // Negative → reverses the wheel; > 1 exceeds the configured max.
    if (std::isnan(p_fraction)) return;
    if (p_fraction < 0.0f) p_fraction = 0.0f;
    if (p_fraction > 1.0f) p_fraction = 1.0f;
    m_drive_fraction[p_index] = p_fraction;
}

float DrivetrainBase::get_drive_fraction(int p_index) const {
    return (p_index >= 0 && p_index < 4) ? m_drive_fraction[p_index] : 0.0f;
}