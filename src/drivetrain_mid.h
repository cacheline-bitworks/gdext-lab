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

    // Tuning accessors
    void set_forward_ratio(int p_index, float p_ratio);
    float get_forward_ratio(int p_index) const;
    void set_reverse_ratio(float p_ratio);
    float get_reverse_ratio() const;
    void set_final_drive(float p_ratio);
    float get_final_drive() const;
    void set_efficiency(float p_eff);
    float get_efficiency() const;

    void set_diff_lock(float p_lock) { m_diff_lock = CLAMP(p_lock, 0.0f, 1.0f); }
    float get_diff_lock() const { return m_diff_lock; }
};