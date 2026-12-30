#pragma once

#include <array>
#include <godot_cpp/classes/ref_counted.hpp>

#include "engine_base.h"

using namespace godot;

// Rad/s to RPM. Universal across all drivetrains and bodies.
constexpr float RPM_PER_RAD_S = 9.54929658f;

struct DrivetrainResult {
    float wheel_torque[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    float engine_torque   = 0.0f;   // crank Nm (after boost, before gearbox)
    float engine_rpm      = 0.0f;
    float engine_load     = 0.0f;
    float turbo_pressure  = 0.0f;
    EngineState engine_state = EngineState::Running;
};

class DrivetrainBase : public RefCounted {
    GDCLASS(DrivetrainBase, RefCounted)

protected:
    // Per-wheel share of engine torque. 0.25 × 4 = AWD (default).
    // set_layout() overwrites these for RWD/FWD.
    float m_drive_fraction[4] = {0.25f, 0.25f, 0.25f, 0.25f};
    int   m_gear   = 1;    // 1 = first gear (implementations vary: some use 0 for R, -1 for P)
    float m_clutch = 1.0f; // 0 = disengaged, 1 = fully engaged

    DrivetrainResult m_last_result{};
    virtual DrivetrainResult do_step(const std::array<float, 4> &wheel_rpms,
                                     float throttle, float dt) = 0;

    static void _bind_methods();

public:
    DrivetrainBase() = default;
    ~DrivetrainBase() override = default;
    // Wraps do_step() and caches the result into m_last_result. The
    // accessors below (get_engine_rpm, get_wheel_torque, …) read from
    // that cache so they're O(1) without re-running the sim.
    DrivetrainResult step(const std::array<float, 4> &wheel_rpms,
            float throttle, float dt);

    void set_layout(int p_layout);
    void set_drive_fraction(int p_index, float p_fraction);
    float get_drive_fraction(int p_index) const;

    virtual void set_gear(int p_gear) { m_gear = p_gear; }
    int get_gear() const { return m_gear; }

    virtual void set_clutch(float p_clutch);
    float get_clutch() const { return m_clutch; }

    // Number of usable forward gears. 0 = no gearbox (Simple tier), N = N-speed.
	// The shift controller asks this instead of hardcoding 6 — so a 5-speed
	// car can't shift into a ratio-0 6th and stall. Yeah, we learned that one
	// the hard way (four separate hardcoded `MaxGear = 6` lines between the
	// player path and the AI path).
	virtual int get_forward_gear_count() const { return 0; }

    // --- Launch control capability ---
    // DrivetrainMid overrides this. Other tiers return false so T2a/T2c
    // bodies can query uniformly without type-casting.
    virtual bool is_launch_control_active() const { return false; }

    // --- Capability flags ---
    // External systems (HUD, gearshift logic) must query these on the actual
    // installed drivetrain, not on a C# flag that just reflects "what I wanted".
    // DrivetrainSimple returns false for both; DrivetrainMid overrides.
    virtual bool has_gearbox() const { return false; }
    virtual bool has_engine()  const { return false; }

    float get_engine_rpm() const;
    float get_engine_load() const;
    float get_turbo_pressure() const;
    float get_engine_torque() const;
    int   get_engine_state() const;
    float get_wheel_torque(int p_index) const;

    // set_diff_bias stays as empty virtual (Mid doesn't use it, Advanced will)
    virtual void set_diff_bias(float p_bias) {}
};