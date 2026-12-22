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
    float m_drive_fraction[4] = {0.25f, 0.25f, 0.25f, 0.25f};
    int   m_gear   = 1;
    float m_clutch = 1.0f;

    DrivetrainResult m_last_result{};
    virtual DrivetrainResult do_step(const std::array<float, 4> &wheel_rpms,
                                     float throttle, float dt) = 0;

    static void _bind_methods();

public:
    DrivetrainBase() = default;
    ~DrivetrainBase() override = default;
    DrivetrainResult step(const std::array<float, 4> &wheel_rpms,
            float throttle, float dt);

    void set_layout(int p_layout);
    void set_drive_fraction(int p_index, float p_fraction);
    float get_drive_fraction(int p_index) const;

    virtual void set_gear(int p_gear) { m_gear = p_gear; }
    int get_gear() const { return m_gear; }

    virtual void set_clutch(float p_clutch);
    float get_clutch() const { return m_clutch; }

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