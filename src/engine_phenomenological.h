#pragma once

#include "engine_base.h"

class EnginePhenomenological : public EngineBase {
    GDCLASS(EnginePhenomenological, EngineBase)

private:
    // --- Configuration --
    float m_max_torque       = 300.0f;  // crank N·m at peak
    float m_idle_rpm         = 800.0f;  // RPM floor; left anchor of the torque curve
    float m_redline_rpm      = 8000.0f; // RPM ceiling; RevLimitCut triggers here
    float m_friction_base    = 15.0f;      // Nm — constant friction (bearings, accessories)
    float m_friction_coeff   = 0.006f;     // Nm per RPM — pumping losses scale with speed

    // --- Hysteresis windows --
    // Without these, the state flips every frame at the boundary.
    // The width IS the "bounce" you feel at the limiter.
    float m_redline_recover_rpm = 7700.0f;   // 300 RPM drop exits RevLimitCut
    float m_overrun_enter_rpm   = 1500.0f;   // overrun starts above this
    float m_overrun_exit_rpm    = 1200.0f;   // overrun ends below this

    // --- Turbo (Phase 2) --
    // Set m_boost_gain = 0 for an NA engine (no boost applied).
    // Set m_turbo_tau very small (0.05) for a small turbo that spools fast.
    // Set m_turbo_tau high (0.8) for a big turbo with noticeable lag.
    float m_max_turbo_rpm  = 150000.0f;  // shaft speed at wastegate
    float m_max_boost_bar  = 2.5f;  // boost pressure at full spool (bar)
    float m_turbo_tau      = 1.0f;  // spool time constant (s) — higher = laggier
    float m_boost_gain     = 2.0f;  // torque gain per bar of boost · 0 = NA
    
    // --- Torque curve shape --
    // Peak position as a normalized 0..1 fraction of the usable RPM span.
    // 0.4 = peak at 40% of (redline - idle) — current default. A high-rev
    // F1 engine sits closer to 0.7; a diesel van closer to 0.2.
    // Exposed via set_torque_peak_rpm() as an RPM value for tuner-friendly API.
    float m_torque_peak_norm   = 0.4f;
    // Torque multiplier at idle (relative to peak = 1.0). 0.7 = 70% of
    // peak torque available at idle. Big NA engines idle low; diesels
    // produce close to peak even at low RPM.
    float m_torque_idle_mult   = 0.7f;
    // Torque multiplier at redline. 0.6 = 60% of peak. Sports cars pull
    // hard to redline (0.7-0.8); economy engines fall off (0.4-0.5).
    float m_torque_redline_mult = 0.6f;

    // --- Runtime state (persists across frames) --
    // This is the ONLY mutable state on the class.
    EngineState m_state     = EngineState::Idle;
    float       m_turbo_rpm = 0.0f;  // Shaft speed (rpm), integrated across ticks

    

protected:
    static void _bind_methods();

    // Pure function of norm — non-static now (reads m_torque_* params).
    float torque_curve(float p_norm) const;

    // State transition logic — reads m_state and config, returns next state.
    // const, because it doesn't mutate — step() assigns the result.
    EngineState next_state(float p_rpm, float p_throttle) const;

public:
    EnginePhenomenological() = default;
    ~EnginePhenomenological() override = default;

        EngineOutput step(float rpm, float throttle, float dt) override;

    // Configuration accessors
    void set_max_torque(float p_val);
    float get_max_torque() const;

    void set_idle_rpm(float p_val);
    float get_idle_rpm() const;

    void set_redline_rpm(float p_val);
    float get_redline_rpm() const;

    void set_friction_base(float p_val);
    float get_friction_base() const;

    void set_friction_coeff(float p_val);
    float get_friction_coeff() const;

    void set_redline_recover_rpm(float p_val);
    float get_redline_recover_rpm() const;

    // Turbo tuning
    void set_max_turbo_rpm(float p_val);
    float get_max_turbo_rpm() const;
    void set_max_boost_bar(float p_val);
    float get_max_boost_bar() const;
    void set_turbo_tau(float p_val);
    float get_turbo_tau() const;
    void set_boost_gain(float p_val);
    float get_boost_gain() const;

        // Overrun hysteresis (throttle-lift coast behavior)
    void set_overrun_enter_rpm(float p_val);
    float get_overrun_enter_rpm() const { return m_overrun_enter_rpm; }
    void set_overrun_exit_rpm(float p_val);
    float get_overrun_exit_rpm() const { return m_overrun_exit_rpm; }

    // Torque curve shape
    void set_torque_peak_rpm(float p_val);
    float get_torque_peak_rpm() const;
    void set_torque_idle_mult(float p_val);
    float get_torque_idle_mult() const { return m_torque_idle_mult; }
    void set_torque_redline_mult(float p_val);
    float get_torque_redline_mult() const { return m_torque_redline_mult; }

    // Turbo runtime (read-only — spool state, not config)
    float get_turbo_rpm() const; 
};