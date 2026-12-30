#pragma once
#include <cstdint>

#include <godot_cpp/classes/ref_counted.hpp>

using namespace godot;

enum class EngineState : uint8_t {
    Idle = 0,
    Running,
    OverrunCut,   // Throttle lifted at speed
    RevLimitCut,  // At redline — fuel cut
    Bogging,      // Stumbling under load at low RPM (Phase 3, reserved)
};
struct EngineOutput {
    float torque          = 0.0f; // crank N·m (negative = engine braking)
    float load            = 0.0f; // 0..1 normalized output (audio/HUD)
    float rpm             = 0.0f;
    float turbo_pressure  = 0.0f; // bar · 0 = no turbo
    float fuel_flow       = 0.0f; // kg/s · 0 = no fuel / electric
    float overrun_intensity = 0.0f; // 0..1 · meaningful only in OverrunCut
    EngineState state       = EngineState::Running;
    // Every tier fills what it knows and leaves the rest at default.
    // Layout matters — cache locality on every step().
};

class EngineBase : public RefCounted {
    GDCLASS(EngineBase, RefCounted)
    protected:
    static void _bind_methods();
    public:
    EngineBase() = default;
    ~EngineBase() override = default;

    virtual EngineOutput step(float rpm, float throttle, float dt) = 0;
};

