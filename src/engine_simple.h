#pragma once

#include "engine_base.h"

class EngineSimple : public EngineBase {
    GDCLASS(EngineSimple, EngineBase)

    private:
    float m_max_torque = 300.0f;
    float m_idle_rpm   = 800.0f;
    float m_redline_rpm = 8000.0f;

    protected:
    static void _bind_methods();

    public:
    EngineSimple() = default;
    ~EngineSimple()  override = default;

    EngineOutput step(float rpm, float throttle, float dt) override;

    void set_max_torque(float p_val);
    float get_max_torque() const;
    void set_idle_rpm(float p_val);
    float get_idle_rpm() const;
    void set_redline_rpm(float p_val);
    float get_redline_rpm() const;
};