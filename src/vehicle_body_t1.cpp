#include "vehicle_body_t1.h"

#include <cmath>
#include <godot_cpp/core/math.hpp>
namespace {
constexpr float GRAVITY = 9.81f;
}

VehicleBodyT1::VehicleBodyT1() {
	// Default tires: V1 (cheapest tier, matches T1's "traffic AI" role).
	// Use set_corner_tire() to swap at runtime.
	Ref<TireModelV1> front_v1;
	front_v1.instantiate();
	m_front_tire = front_v1;

	Ref<TireModelV1> rear_v1;
	rear_v1.instantiate();
	m_rear_tire = rear_v1;
}

void VehicleBodyT1::_bind_methods() {
	ClassDB::bind_method(D_METHOD("get_yaw"), &VehicleBodyT1::get_yaw);
	ClassDB::bind_method(D_METHOD("get_yaw_rate"), &VehicleBodyT1::get_yaw_rate);
	ClassDB::bind_method(D_METHOD("get_speed"), &VehicleBodyT1::get_speed);
	ClassDB::bind_method(D_METHOD("get_velocity"), &VehicleBodyT1::get_velocity);
	ClassDB::bind_method(D_METHOD("get_corner_count"), &VehicleBodyT1::get_corner_count);
	ClassDB::bind_method(D_METHOD("set_corner_tire", "index", "tire"), &VehicleBodyT1::set_corner_tire);
	ClassDB::bind_method(D_METHOD("get_corner_tire", "index"), &VehicleBodyT1::get_corner_tire);
}

float VehicleBodyT1::get_yaw() const { return m_yaw; }
float VehicleBodyT1::get_yaw_rate() const { return m_yaw_rate; }
float VehicleBodyT1::get_speed() const { return m_velocity.length(); }
Vector3 VehicleBodyT1::get_velocity() const { return m_velocity; }

void VehicleBodyT1::step(double p_delta) {
	const float dt = (float)p_delta;
	if (dt <= 0.0f) {
		return;
	}
	if (!m_front_tire.is_valid() || !m_rear_tire.is_valid()) {
		return;
	}
	if (!m_drivetrain.is_valid()) return;

	// --- Drivetrain step ---
	// Bicycle model: m_omega[0] is the front axle (both front wheels),
	// m_omega[1] is the rear axle (both rear wheels). Duplicate to four
	// wheel positions for the drivetrain, and sum pairs on the way back.
	// One-frame delay: m_omega is from the end of last frame, this frame's
	// torque is applied at the wheel-spin integrator below.
	std::array<float, 4> wheel_rpms = {
		m_omega[0] * RPM_PER_RAD_S,
		m_omega[0] * RPM_PER_RAD_S,
		m_omega[1] * RPM_PER_RAD_S,
		m_omega[1] * RPM_PER_RAD_S,
	};
	const DrivetrainResult dr = m_drivetrain->step(wheel_rpms, m_throttle, dt);

	const float front_drive = dr.wheel_torque[0] + dr.wheel_torque[1];
	const float rear_drive  = dr.wheel_torque[2] + dr.wheel_torque[3];

	// --- 1. World velocity -> body frame ---
	// Yaw convention: positive yaw rotates the body toward world -Z
	// (matching T2c's quaternion convention).
	// This is the inverse of the body->world transform below.
	const float cy = std::cos(m_yaw);
	const float sy = std::sin(m_yaw);
	const float vx_body = cy * m_velocity.x - sy * m_velocity.z;
	const float vz_body = sy * m_velocity.x + cy * m_velocity.z;

	// --- 2. Steering ---
	const float steer_angle = m_steer_input * m_max_steer_angle;

	// --- 3. Static loads ---
	const float total_load = m_mass * GRAVITY;
	const float front_load = total_load * (m_cg_to_rear / m_wheel_base);
	const float rear_load = total_load * (m_cg_to_front / m_wheel_base);

	// Drive comes from the drivetrain (computed above). Brakes are the body's
	// responsibility — the drivetrain has no concept of brakes.
	const float brake_front = m_brake_input * m_max_brake_torque * m_brake_bias;
	const float brake_rear  = m_brake_input * m_max_brake_torque * (1.0f - m_brake_bias);

	// --- 4. Wheel inputs ---
	    WheelInput front_input;
	front_input.steer_angle = steer_angle;
	front_input.angular_velocity = m_omega[0];
	front_input.torque = front_drive;
	front_input.brake_torque = brake_front;
	front_input.vertical_load = front_load;
	front_input.friction_coefficient = m_base_friction;
	front_input.wheel_radius = m_wheel_radius;
	front_input.velocity_longitudinal = vx_body;
	front_input.velocity_lateral = vz_body - m_yaw_rate * m_cg_to_front;
	front_input.dt = dt;

    	WheelInput rear_input;
	rear_input.steer_angle = 0.0f;
	rear_input.angular_velocity = m_omega[1];
	rear_input.torque = rear_drive;
	rear_input.brake_torque = brake_rear;
	rear_input.vertical_load = rear_load;
	rear_input.friction_coefficient = m_base_friction;
	rear_input.wheel_radius = m_wheel_radius;
	rear_input.velocity_longitudinal = vx_body;
	rear_input.velocity_lateral = vz_body + m_yaw_rate * m_cg_to_rear;
	rear_input.dt = dt;

	// --- 5. Tires ---
	const WheelOutput front_out = m_front_tire->step(front_input);
	m_wheel_outputs[0] = front_out;
	const WheelOutput rear_out = m_rear_tire->step(rear_input);
	m_wheel_outputs[1] = rear_out;

	// --- 6. Sum forces in body frame ---
	// Front wheel is steered: rotate its local force into body frame.
	// Local-to-body:  fx_b = fx*cos - fy*sin
	//                 fz_b = fx*sin + fy*cos
	const float cs = std::cos(steer_angle);
	const float ss = std::sin(steer_angle);

	const float fx_body = front_out.force_x * cs - front_out.force_y * ss
			+ rear_out.force_x;
	const float fy_body = front_out.force_x * ss + front_out.force_y * cs
			+ rear_out.force_y;
	const float mz_body = rear_out.force_y * m_cg_to_rear
			- (front_out.force_y * cs + front_out.force_x * ss) * m_cg_to_front;

	// --- 7. Body forces -> world frame ---
	const float cy_w = std::cos(m_yaw);
	const float sy_w = std::sin(m_yaw);
	const float fx_world = cy_w * fx_body + sy_w * fy_body;
	const float fz_world = -sy_w * fx_body + cy_w * fy_body;

	// --- 8. Resistance (from base) ---
	apply_resistance(dt);

	// --- 9. Linear integration ---
	m_velocity.x += (fx_world / m_mass) * dt;
	m_velocity.z += (fz_world / m_mass) * dt;

	// --- 10. Yaw integration ---
	const float yaw_inertia = m_yaw_inertia;
    const float yaw_damping = -m_yaw_rate * 30.0f;

	const float yaw_accel = (mz_body + yaw_damping) / yaw_inertia;
	m_yaw_rate += yaw_accel * dt;
	m_yaw += m_yaw_rate * dt;
	if (m_yaw_rate > 20.0f) m_yaw_rate = 20.0f;
	if (m_yaw_rate < -20.0f) m_yaw_rate = -20.0f;
	

	// --- 11. Position ---
	m_position.x += m_velocity.x * dt;
	m_position.z += m_velocity.z * dt;

	// --- 12. Wheel spin (from base) ---
	integrate_wheel_spin(0, front_out.force_x, front_drive, brake_front, dt, 2.0f);
	integrate_wheel_spin(1, rear_out.force_x, rear_drive, brake_rear, dt, 2.0f);

	// --- 13. Low-speed snap (the last word on velocity) ---
	// The snap in apply_resistance() fires BEFORE force integration, so tire
	// forces from the same frame re-add velocity and the car oscillates
	// forever. This snap fires AFTER integration — nothing overrides it.
	//
	// Condition: no meaningful throttle. Zero throttle = user isn't trying
	// to move. If they're at 5% throttle trying to creep, they CAN — the
	// 0.01 threshold respects that.
	//
	// Brake is NOT checked: at idle with brake held, the wheel is held by
	// the static lock in integrate_wheel_spin, and this snap holds the body.
	// Both work independently; both are needed.
	if (m_throttle < 0.01f) {
		const float h_speed = std::sqrt(m_velocity.x * m_velocity.x + m_velocity.z * m_velocity.z);
		if (h_speed < 0.2f) {
			m_velocity.x = 0.0f;
			m_velocity.z = 0.0f;
			m_omega[0] = 0.0f;
			m_omega[1] = 0.0f;
			m_yaw_rate = 0.0f;
		}
	}
}
	//
// Tire selection
//
void VehicleBodyT1::set_corner_tire(int p_index, const Ref<TireModel> &p_tire) {
	if (p_index == 0) {
		m_front_tire = p_tire;
	} else if (p_index == 1) {
		m_rear_tire = p_tire;
	} else {
		ERR_PRINT("VehicleBodyT1::set_corner_tire: index out of range (0-1)");
	}
}

Ref<TireModel> VehicleBodyT1::get_corner_tire(int p_index) const {
	if (p_index == 0) return m_front_tire;
	if (p_index == 1) return m_rear_tire;
	return Ref<TireModel>();
}