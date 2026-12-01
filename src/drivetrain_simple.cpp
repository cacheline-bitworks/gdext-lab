#include "drivetrain_simple.h"
#include <cmath>
#include <godot_cpp/core/class_db.hpp>

void DrivetrainSimple::_bind_methods() {
    ClassDB::bind_method(D_METHOD("set_max_wheel_torque", "torque"), &DrivetrainSimple::set_max_wheel_torque);
    ClassDB::bind_method(D_METHOD("get_max_wheel_torque"), &DrivetrainSimple::get_max_wheel_torque);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_wheel_torque"), "set_max_wheel_torque", "get_max_wheel_torque");

     ClassDB::bind_method(D_METHOD("set_rpm_scale", "scale"), &DrivetrainSimple::set_rpm_scale);
    ClassDB::bind_method(D_METHOD("get_rpm_scale"), &DrivetrainSimple::get_rpm_scale);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "rpm_scale"), "set_rpm_scale", "get_rpm_scale");
    
}
float DrivetrainSimple::get_max_wheel_torque() const {
    return m_max_wheel_torque;
}

float DrivetrainSimple::get_rpm_scale() const {
    return m_rpm_scale;
}

void DrivetrainSimple::set_max_wheel_torque(float p_torque) {
    m_max_wheel_torque = p_torque > 0.0f ? p_torque : 0.0f;
}    

void DrivetrainSimple::set_rpm_scale(float p_scale) {
    m_rpm_scale = p_scale > 0.0f ? p_scale : 0.0f;
}

DrivetrainResult DrivetrainSimple::do_step(const std::array<float, 4> &wheel_rpms,
                                            float throttle, float /*dt*/) {
     DrivetrainResult r{};
     
     const float total_torque = throttle * m_max_wheel_torque;

    // Weighted-average wheel RPM across driven wheels only. A fixed
    // 4-wheel average reports the wrong RPM on RWD/FWD cars (e.g. RWD
    // burnout with fast rear wheels and slow front wheels reports an
    // average lower than actual driven-wheel RPM — engine produces
    // excess torque as a result and the burnout never settles). Matches
    // the pattern already used by DrivetrainMid.
    //
    // NaN guard: same rationale as DrivetrainMid::do_step — catch
    // poisoned RPM input at the boundary so a future engine swap can't
    // be silently poisoned.
    float weighted_sum = 0.0f;
    float fraction_sum = 0.0f;
    for (int i = 0; i < 4; i++) {
        r.wheel_torque[i] = total_torque * m_drive_fraction[i];
        if (std::isnan(wheel_rpms[i])) {
            // Report idle — safe default, matches the no-engine path in
            // DrivetrainMid.
            r.engine_rpm  = 800.0f;
            r.engine_load = 0.0f;
            return r;
        }
        weighted_sum += wheel_rpms[i] * m_drive_fraction[i];
        fraction_sum += m_drive_fraction[i];
    }
     const float avg_rpm = (fraction_sum > 0.0f) ? (weighted_sum / fraction_sum) : 0.0f;
     r.engine_rpm = avg_rpm * m_rpm_scale;
     r.engine_load = throttle;
     r.turbo_pressure = 0.0f; // Explicit, just for clarity
     
     return r;
    }
