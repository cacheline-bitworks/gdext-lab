#include "drivetrain_mid.h"
#include "engine_simple.h"

#include <cmath>

#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/core/math.hpp>

DrivetrainMid::DrivetrainMid() {
    Ref<EngineSimple> default_engine;
    default_engine.instantiate();
    m_engine = default_engine;
}

void DrivetrainMid::_bind_methods() {
    ClassDB::bind_method(D_METHOD("set_engine", "engine"), &DrivetrainMid::set_engine);
    ClassDB::bind_method(D_METHOD("get_engine"), &DrivetrainMid::get_engine);

    ClassDB::bind_method(D_METHOD("set_clutch", "clutch"), &DrivetrainMid::set_clutch);
    ClassDB::bind_method(D_METHOD("get_clutch"), &DrivetrainMid::get_clutch);
    ClassDB::bind_method(D_METHOD("set_gear", "gear"), &DrivetrainMid::set_gear);

    ClassDB::bind_method(D_METHOD("set_forward_ratio", "index", "ratio"), &DrivetrainMid::set_forward_ratio);
    ClassDB::bind_method(D_METHOD("get_forward_ratio", "index"), &DrivetrainMid::get_forward_ratio);
    ClassDB::bind_method(D_METHOD("set_reverse_ratio", "ratio"), &DrivetrainMid::set_reverse_ratio);
    ClassDB::bind_method(D_METHOD("get_reverse_ratio"), &DrivetrainMid::get_reverse_ratio);
    ClassDB::bind_method(D_METHOD("set_final_drive", "ratio"), &DrivetrainMid::set_final_drive);
    ClassDB::bind_method(D_METHOD("get_final_drive"), &DrivetrainMid::get_final_drive);
    ClassDB::bind_method(D_METHOD("set_efficiency", "eff"), &DrivetrainMid::set_efficiency);
    ClassDB::bind_method(D_METHOD("get_efficiency"), &DrivetrainMid::get_efficiency);
    
    ClassDB::bind_method(D_METHOD("set_diff_lock", "lock"), &DrivetrainMid::set_diff_lock);
    ClassDB::bind_method(D_METHOD("get_diff_lock"), &DrivetrainMid::get_diff_lock);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "diff_lock"), "set_diff_lock", "get_diff_lock");

    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "final_drive"), "set_final_drive", "get_final_drive");
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "efficiency"),  "set_efficiency",  "get_efficiency");

    ClassDB::bind_method(D_METHOD("set_engine_inertia", "val"), &DrivetrainMid::set_engine_inertia);
    ClassDB::bind_method(D_METHOD("get_engine_inertia"), &DrivetrainMid::get_engine_inertia);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "engine_inertia"), "set_engine_inertia", "get_engine_inertia");

    ClassDB::bind_method(D_METHOD("get_engine_rpm_free"), &DrivetrainMid::get_engine_rpm_free);

    // Launch control
    ClassDB::bind_method(D_METHOD("set_launch_control_enabled", "enabled"), &DrivetrainMid::set_launch_control_enabled);
    ClassDB::bind_method(D_METHOD("get_launch_control_enabled"), &DrivetrainMid::get_launch_control_enabled);
    ADD_PROPERTY(PropertyInfo(Variant::BOOL, "launch_control_enabled"),
        "set_launch_control_enabled", "get_launch_control_enabled");

    ClassDB::bind_method(D_METHOD("set_launch_target_rpm", "rpm"), &DrivetrainMid::set_launch_target_rpm);
    ClassDB::bind_method(D_METHOD("get_launch_target_rpm"), &DrivetrainMid::get_launch_target_rpm);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "launch_target_rpm"),
        "set_launch_target_rpm", "get_launch_target_rpm");

    ClassDB::bind_method(D_METHOD("set_launch_torque_fraction", "frac"), &DrivetrainMid::set_launch_torque_fraction);
    ClassDB::bind_method(D_METHOD("get_launch_torque_fraction"), &DrivetrainMid::get_launch_torque_fraction);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "launch_torque_fraction"),
        "set_launch_torque_fraction", "get_launch_torque_fraction");

    ClassDB::bind_method(D_METHOD("set_launch_exit_rpm", "rpm"), &DrivetrainMid::set_launch_exit_rpm);
    ClassDB::bind_method(D_METHOD("get_launch_exit_rpm"), &DrivetrainMid::get_launch_exit_rpm);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "launch_exit_rpm"),
        "set_launch_exit_rpm", "get_launch_exit_rpm");

    ClassDB::bind_method(D_METHOD("is_launch_control_active"), &DrivetrainMid::is_launch_control_active);
}

void DrivetrainMid::set_engine(const Ref<EngineBase> &p_engine) {
    if (p_engine.is_valid()) m_engine = p_engine;
}

Ref<EngineBase> DrivetrainMid::get_engine() const {
    return m_engine;
}

void DrivetrainMid::set_gear(int p_gear) {
    // Clamp to [-1, 6]: -1 reverse, 0 neutral, 1..6 forward.
    // Old version silently mapped out-of-range to 0 (neutral), which felt
    // like "the car died" when someone passed 7 or -2.
    if (p_gear < -1) p_gear = -1;
    if (p_gear >  6) p_gear =  6;
    DrivetrainBase::set_gear(p_gear);
}

void DrivetrainMid::set_clutch(float p_clutch) {
    // CLAMP is a comparison-based macro — NaN passes through unchanged
    // (both comparisons return false), then propagates into every wheel
    // torque via do_step's clutch_out multiply.
    if (std::isnan(p_clutch)) return;
    m_clutch = CLAMP(p_clutch, 0.0f, 1.0f);
}

float DrivetrainMid::get_clutch() const {
    return m_clutch;
}

float DrivetrainMid::get_current_ratio() const {
    if (m_gear == 0)  return 0.0f;
    if (m_gear == -1) return -m_reverse_ratio;
    return m_forward_ratios[m_gear - 1];
}

DrivetrainResult DrivetrainMid::do_step(const std::array<float, 4> &wheel_rpms,
                                         float throttle, float dt) {
    DrivetrainResult r{};

    if (!m_engine.is_valid()) {
        // Fail-safe: report idle RPM, not 0. A silent 0 makes the HUD look
        // dead and masks the real problem (missing EngineSimple registration).
        r.engine_rpm  = 800.0f;
        r.engine_load = 0.0f;
        return r;
    }

    // --- 1. Current gear ratio ---
    const float ratio = get_current_ratio();

    // --- 2. Weighted-average wheel RPM across driven wheels only ---
    // NaN guard: if any wheel RPM is NaN (poisoned vehicle state), the
    // weighted sum becomes NaN and would propagate into the engine. The
    // current EngineSimple guards against this (batch 3, Fix 7), but
    // future engines may not — fail safe here at the boundary. Return
    // idle matching the no-engine fallback path.
    float weighted_sum = 0.0f;
    float fraction_sum = 0.0f;
    for (int i = 0; i < 4; i++) {
        if (std::isnan(wheel_rpms[i])) {
            r.engine_rpm  = 800.0f;
            r.engine_load = 0.0f;
            return r;
        }
        weighted_sum += wheel_rpms[i] * m_drive_fraction[i];
        fraction_sum += m_drive_fraction[i];
    }
    const float avg_driven_rpm = (fraction_sum > 0.0f) ? (weighted_sum / fraction_sum) : 0.0f;

    // --- 3. Launch control state machine + engine RPM derivation ---
    const bool in_neutral = (m_gear == 0);
    const float natural_engine_rpm = std::fabs(avg_driven_rpm * ratio * m_final_drive);

    // Launch state machine — unchanged. Requires gear==1, so neutral never
    // enters launch (player revs manually in neutral, then shifts to 1st to
    // arm launch — that's the manual transmission workflow).
    if (m_launch_control_active) {
        if (!m_launch_control_enabled
                || throttle < 0.5f
                || m_gear != 1
                || natural_engine_rpm > m_launch_exit_rpm) {
            m_launch_control_active = false;
        }
    } else {
        if (m_launch_control_enabled
                && throttle > 0.5f
                && m_gear == 1
                && natural_engine_rpm < 300.0f) {
            m_launch_control_active = true;
        }
    }

    // --- 3a. Neutral: free-rev mode ---
    // In neutral the gearbox is decoupled from wheels, so wheel-derived RPM
    // is 0 (ratio = 0). Without a state variable, throttle does nothing.
    // Here we use m_engine_rpm_free as the true engine state — it integrates
    // torque/inertia after the engine step (see 4b below).
    float engine_rpm_input;

    if (in_neutral) {
        // Bypass filter — free state is already smooth (it's an integral
        // of torque). Feed current state directly to the engine.
        engine_rpm_input = m_engine_rpm_free;
        // Keep filter synced so a shift out of neutral is jump-free.
        m_engine_rpm_filtered = m_engine_rpm_free;
    } else {
        // Wheel-derived or launch target, then lag filter (breaks TCS hunt)
        float engine_rpm_raw;
        if (m_launch_control_active) {
            engine_rpm_raw = m_launch_target_rpm;
        } else {
            engine_rpm_raw = natural_engine_rpm;
        }

        if (dt > 0.0f && m_engine_rpm_filter_tau > 0.0f) {
            const float alpha = 1.0f - std::exp(-dt / m_engine_rpm_filter_tau);
            m_engine_rpm_filtered += alpha * (engine_rpm_raw - m_engine_rpm_filtered);
        } else {
            m_engine_rpm_filtered = engine_rpm_raw;
        }
        engine_rpm_input = m_engine_rpm_filtered;

        // Sync free-rev state to current effective RPM. Next time the player
        // shifts into neutral, engine continues from where it was instead
        // of dropping to idle then climbing again.
        m_engine_rpm_free = engine_rpm_input;
    }

    // --- 4. Engine step ---
    const EngineOutput eo = m_engine->step(engine_rpm_input, throttle, dt);

    // --- 4b. Free-rev integration (neutral only) ---
    // Engine RPM integrates from net torque / flywheel inertia. Torque
    // includes the engine's own friction (always negative) and combustion
    // (positive with throttle, zero at overrun or rev limiter). This gives
    // the classic behavior: throttle blips rev up, lift coasts down to
    // idle, rev limiter bounces near redline.
    if (in_neutral && dt > 0.0f && m_engine_inertia > 0.001f) {
        const float alpha_rad = eo.torque / m_engine_inertia;
        m_engine_rpm_free += alpha_rad * RPM_PER_RAD_S * dt;

        // Clamp to sensible bounds. Lower = idle floor (no stall model).
        // Upper = a touch above typical redline (8000) so the engine's own
        // RevLimitCut state machine drives the bounce — free state can
        // briefly over-read while the limiter catches up.
        constexpr float MIN_FREE_RPM = 800.0f;
        constexpr float MAX_FREE_RPM = 8200.0f;
        if (m_engine_rpm_free < MIN_FREE_RPM) m_engine_rpm_free = MIN_FREE_RPM;
        if (m_engine_rpm_free > MAX_FREE_RPM) m_engine_rpm_free = MAX_FREE_RPM;
    }

    // --- 5. Torque chain: engine -> clutch -> gearbox -> final drive -> wheels ---
    const float clutch_out  = eo.torque * m_clutch;
    const float axle_torque = clutch_out * ratio * m_final_drive * m_efficiency;

    // Launch torque cap: during launch, hold wheels below full engine
    // torque so the tires don't break traction instantly. 0.7 default
    // gives a strong launch; drop to 0.5 for low-grip situations.
    const float launch_torque_scale = m_launch_control_active ? m_launch_torque_fraction : 1.0f;
    const float effective_axle_torque = axle_torque * launch_torque_scale;

    // --- 6. Split to wheels via differential ---
    for (int i = 0; i < 4; i++) {
        r.wheel_torque[i] = effective_axle_torque * m_drive_fraction[i];
    }

    // Differential Logic: transfer torque from the faster-spinning wheel 
    // to the slower-spinning wheel if locked.
    if (m_diff_lock > 0.0f) {
        // Calculate left and right average driven RPMs
        float left_rpm = 0.0f, right_rpm = 0.0f;
        float left_frac = 0.0f, right_frac = 0.0f;

        for (int i = 0; i < 4; i++) {
            if (i % 2 == 0) { // Left wheels (0, 2)
                left_rpm += wheel_rpms[i] * m_drive_fraction[i];
                left_frac += m_drive_fraction[i];
            } else {          // Right wheels (1, 3)
                right_rpm += wheel_rpms[i] * m_drive_fraction[i];
                right_frac += m_drive_fraction[i];
            }
        }
        
        left_rpm = (left_frac > 0.0f) ? (left_rpm / left_frac) : 0.0f;
        right_rpm = (right_frac > 0.0f) ? (right_rpm / right_frac) : 0.0f;

        // RPM difference (positive means left is spinning faster)
        float rpm_diff = left_rpm - right_rpm;
        
        // Transfer factor: how much torque to move from fast to slow wheel
        float transfer_torque = rpm_diff * m_diff_lock * 0.5f;

        // Clamp transfer to half the axle torque. Without this, a
        // spinning wheel produced unbounded rpm_diff (thousands of RPM),
        // transfer_torque grew past the base axle torque, and one wheel
        // ended up with NEGATIVE torque (braking it) while the other
        // got double-loaded. On a RWD burnout this fed back into the
        // tire model as violent slip oscillation. A real LSD clutch pack
        // has finite preload — transfer can't exceed what the clutch
        // holds. Half the axle torque is a generous in-game bound that
        // still lets the diff act clearly without destabilizing.
        const float max_transfer = std::fabs(effective_axle_torque) * 0.5f;
        if (transfer_torque >  max_transfer) transfer_torque =  max_transfer;
        if (transfer_torque < -max_transfer) transfer_torque = -max_transfer;

        // Apply the transfer
        for (int i = 0; i < 4; i++) {
            if (i % 2 == 0 && left_frac > 0.0f) {
                r.wheel_torque[i] -= transfer_torque * m_drive_fraction[i] / left_frac;
            } else if (i % 2 != 0 && right_frac > 0.0f) {
                r.wheel_torque[i] += transfer_torque * m_drive_fraction[i] / right_frac;
            }
        }
    }

    // --- 7. Fill output ---
    r.engine_torque  = eo.torque;
    r.engine_rpm     = eo.rpm;
    r.engine_load    = eo.load;
    r.turbo_pressure = eo.turbo_pressure; // 0 for simple
    r.engine_state   = eo.state;

    return r;
}

// --- Tuning accessors (unchanged behaviour, no bugs found here) ---

void DrivetrainMid::set_forward_ratio(int p_index, float p_ratio) {
    if (p_index < 0 || p_index >= 6) return;
    m_forward_ratios[p_index] = p_ratio > 0.0f ? p_ratio : 0.0f;
}

float DrivetrainMid::get_forward_ratio(int p_index) const {
    return (p_index >= 0 && p_index < 6) ? m_forward_ratios[p_index] : 0.0f;
}

void DrivetrainMid::set_reverse_ratio(float p_ratio) {
    m_reverse_ratio = p_ratio > 0.0f ? p_ratio : 0.0f;
}

float DrivetrainMid::get_reverse_ratio() const { return m_reverse_ratio; }

void DrivetrainMid::set_final_drive(float p_ratio) {
    m_final_drive = p_ratio > 0.0f ? p_ratio : 0.0f;
}

float DrivetrainMid::get_final_drive() const { return m_final_drive; }

void DrivetrainMid::set_efficiency(float p_eff) {
    // Math::clamp does not handle NaN — reject before clamping.
    if (std::isnan(p_eff)) return;
    m_efficiency = Math::clamp(p_eff, 0.0f, 1.0f);
}

float DrivetrainMid::get_efficiency() const { return m_efficiency; }

void DrivetrainMid::set_engine_inertia(float p_val) {
    if (std::isnan(p_val)) return;
    // 0.02 = race flywheel (very snappy free-rev), 0.5 = heavy (truck).
    // Below 0.02 makes the integrator unstable at 60 Hz; above 1.0 feels
    // like a boat anchor.
    if (p_val < 0.02f) p_val = 0.02f;
    if (p_val > 1.0f)  p_val = 1.0f;
    m_engine_inertia = p_val;
}
void DrivetrainMid::set_launch_control_enabled(bool p_enabled) {
    m_launch_control_enabled = p_enabled;
    if (!p_enabled) m_launch_control_active = false;
}

void DrivetrainMid::set_launch_target_rpm(float p_rpm) {
    if (std::isnan(p_rpm)) return;
    m_launch_target_rpm = Math::clamp(p_rpm, 1000.0f, 8000.0f);
}

void DrivetrainMid::set_launch_torque_fraction(float p_frac) {
    if (std::isnan(p_frac)) return;
    m_launch_torque_fraction = Math::clamp(p_frac, 0.0f, 1.0f);
}

void DrivetrainMid::set_launch_exit_rpm(float p_rpm) {
    if (std::isnan(p_rpm)) return;
    m_launch_exit_rpm = Math::clamp(p_rpm, 1500.0f, 8000.0f);
}