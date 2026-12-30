#pragma once

#include "drivetrain_base.h"
#include "engine_base.h"

class DrivetrainMid : public DrivetrainBase {
    GDCLASS(DrivetrainMid, DrivetrainBase)

private:
    // Engine
    Ref<EngineBase> m_engine;

    // Gearbox
    float m_forward_ratios[6] = {3.5f, 2.1f, 1.4f, 1.0f, 0.75f, 0.6f};
    float m_reverse_ratio     = 3.5f;
    float m_final_drive       = 3.7f;
    float m_efficiency        = 0.9f;
    float m_diff_lock         = 0.0f; // 0.0 = Open Diff, 1.0 = Locked Spool

    // --- Launch control ---
    // Hold engine at target RPM while stationary in 1st gear, cap wheel
    // torque to prevent instant wheel spin. Releases on gear shift, throttle
    // lift, or when wheels naturally spin engine past exit_rpm.
    bool  m_launch_control_enabled  = false;
    bool  m_launch_control_active   = false;
    float m_launch_target_rpm       = 4000.0f;
    float m_launch_torque_fraction  = 0.7f;   // 0..1, cap on wheel torque
    float m_launch_exit_rpm         = 5000.0f;

    // --- Engine RPM smoothing ---
    // Rigid coupling of engine RPM to wheel speed turns TCS hunting into
    // RPM wobble. First-order lag on the RPM signal feeding the engine
    // breaks the loop and smooths launch entry.
    float m_engine_rpm_filtered   = 0.0f;
    float m_engine_rpm_filter_tau = 0.15f;

    // --- Free rev (neutral gear) ---
    // When gear == 0, the gearbox is decoupled from wheels — ratio is 0,
    // so wheel-derived RPM is 0. Without a state variable, neutral shows
    // idle forever and throttle does nothing (no launch staging possible).
    // Here RPM is a free state integrated from net torque / flywheel
    // inertia. This is essentially a simple drivetrain-dyno model.
    float m_engine_rpm_free  = 800.0f;   // persists across frames
    float m_engine_inertia   = 0.25f;    // kg·m² flywheel + rotating assembly
protected:
    static void _bind_methods();

    DrivetrainResult do_step(const std::array<float, 4> &wheel_rpms,
                              float throttle, float dt) override;

    // Ratio for the current gear. Local, computed per call — no field.
    float get_current_ratio() const;

public:
    DrivetrainMid();
    ~DrivetrainMid() override = default;

    // Engine (composition — public so frontend can tune or replace)
    void set_engine(const Ref<EngineBase> &p_engine);
    Ref<EngineBase> get_engine() const;

    void set_gear(int p_gear) override;
    void set_clutch(float p_clutch) override;
    float get_clutch() const;

    // --- Capability overrides ---
    // Mid actually has a gearbox and an engine. External systems query this
    // via drivetrain.has_gearbox() to decide whether to run shift logic.
    bool has_gearbox() const override { return true; }
    bool has_engine()  const override { return true; }
    	int get_forward_gear_count() const override {
		int count = 0;
		for (int i = 0; i < 6; i++)
			if (m_forward_ratios[i] > 0.0f) count++;
		return count;
	} 

    // Tuning accessors
    void set_forward_ratio(int p_index, float p_ratio);
    float get_forward_ratio(int p_index) const;
    void set_reverse_ratio(float p_ratio);
    float get_reverse_ratio() const;
    void set_final_drive(float p_ratio);
    float get_final_drive() const;
    void set_efficiency(float p_eff);
    float get_efficiency() const;

    // Free-rev tuning
    void  set_engine_inertia(float p_val);
    float get_engine_inertia() const { return m_engine_inertia; }
    float get_engine_rpm_free() const { return m_engine_rpm_free; }
    // RPM smoothing (breaks TCS hunting, smooths launch entry).
    // 0.05 = fast tracking (engine RPM feels rigid to wheel spin)
    // 0.30 = slow (noticeable lag on throttle/TCS events)
    void  set_engine_rpm_filter_tau(float p_val);
    float get_engine_rpm_filter_tau() const { return m_engine_rpm_filter_tau; }

    void set_diff_lock(float p_lock) {
    if (std::isnan(p_lock)) return;
    m_diff_lock = CLAMP(p_lock, 0.0f, 1.0f);
}
    float get_diff_lock() const { return m_diff_lock; }

    // Launch control
    void  set_launch_control_enabled(bool p_enabled);
    bool  get_launch_control_enabled() const { return m_launch_control_enabled; }
    void  set_launch_target_rpm(float p_rpm);
    float get_launch_target_rpm() const { return m_launch_target_rpm; }
    void  set_launch_torque_fraction(float p_frac);
    float get_launch_torque_fraction() const { return m_launch_torque_fraction; }
    void  set_launch_exit_rpm(float p_rpm);
    float get_launch_exit_rpm() const { return m_launch_exit_rpm; }
    bool  is_launch_control_active() const override { return m_launch_control_active; }
};