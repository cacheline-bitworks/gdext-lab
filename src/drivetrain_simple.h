#pragma once
#include "drivetrain_base.h"

class DrivetrainSimple : public DrivetrainBase {
    GDCLASS(DrivetrainSimple, DrivetrainBase)

    private:
     float m_max_wheel_torque = 2000.0f;
     
     float m_rpm_scale = 3.7f;
    
    protected:
    static void _bind_methods();

    DrivetrainResult do_step(const std::array<float, 4> &wheel_rpms,
                              float throttle, float dt) override;
    public:
    DrivetrainSimple() = default;
    ~DrivetrainSimple() override = default;

    void set_max_wheel_torque(float p_torque);
    float get_max_wheel_torque() const;

    void set_rpm_scale(float p_scale);
    float get_rpm_scale() const;

    

  

   

    
};