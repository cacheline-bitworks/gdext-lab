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
    float torque          = 0.0f; // crank Nm (negative = engine braking)
    float load            = 0.0f; // 0..1
    float rpm             = 0.0f;
    float turbo_pressure  = 0.0f; // bar 0 for non turbo
    float fuel_flow         = 0.0f; // Kg/s 0 for no fuel or electric engine
    float overrun_intensity = 0.0f; // 0..1, meaningful only in OverrunCut state
    EngineState state       = EngineState::Running;
// every engine tier fiils what it knows and leave the rest as default
// the struct layout matters because of cache locality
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

