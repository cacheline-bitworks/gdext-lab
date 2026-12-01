#pragma once

#include "engine_base.h"

class EnginePhenomenological : public EngineBase {
    GDCLASS(EnginePhenomenological, EngineBase)

private:
    // --- Configuration ---
    float m_max_torque       = 900.0f;     // crank Nm at peak
    float m_idle_rpm         = 800.0f;
    float m_redline_rpm      = 8000.0f;
    float m_friction_base    = 15.0f;      // Nm — constant friction (bearings, accessories)
    float m_friction_coeff   = 0.006f;     // Nm per RPM — pumping losses scale with speed

    // --- Hysteresis windows ---
    // Without these, the state flips every frame at the boundary.
    // The width IS the "bounce" you feel at the limiter.
    float m_redline_recover_rpm = 7700.0f;   // 300 RPM drop exits RevLimitCut
    float m_overrun_enter_rpm   = 1500.0f;   // overrun starts above this
    float m_overrun_exit_rpm    = 1200.0f;

    // --- Turbo (Phase 2) ---
    // Set m_boost_gain = 0 for an NA engine (no boost applied).
    // Set m_turbo_tau very small (0.05) for a small turbo that spools fast.
    // Set m_turbo_tau high (0.8) for a big turbo with noticeable lag.
    float m_max_turbo_rpm  = 150000.0f;  // shaft speed at wastegate
    float m_max_boost_bar  = 2.5f;       // boost above atmospheric at full spool
    float m_turbo_tau      = 1.0f;       // spool time constant (s)
    float m_boost_gain     = 3.0f;       // boost → torque multiplier (0 = NA)  
    

    // --- Runtime state (persists across frames) ---
    // This is the ONLY mutable state on the class.
    EngineState m_state   = EngineState::Idle;
    float       m_turbo_rpm = 0.0f;   // Phase 2 — turbo shaft speed, persists across frames

    

protected:
    static void _bind_methods();

    // Pure function of norm — static, no member access
    static float torque_curve(float p_norm);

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

    // Turbo runtime (read-only — spool state, not config)
    float get_turbo_rpm() const; 
};