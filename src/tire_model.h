#pragma once

#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/dictionary.hpp>

using namespace godot;

// Shared simulation constant. Defined here so V1 and V2 can't drift.
// 0.5 m/s: the floor on the slip-ratio denominator. Below this speed,
// dividing by |vx| would be dominated by wheel-speed noise — the
// floor keeps the denominator stable at standstill.
namespace TireConstants {
inline constexpr float SLIP_EPSILON = 0.5f;
}

// 
// WheelInput - everything the tire model needs to know about the outside world
// 
struct WheelInput {
	float angular_velocity = 0.0f;       // rad/s
	float torque = 0.0f;                 // Nm
	float brake_torque = 0.0f;           // Nm
	float vertical_load = 0.0f;          // N
	float friction_coefficient = 1.0f;
	float wheel_radius = 0.33f;          // m
	float velocity_longitudinal = 0.0f;  // m/s
	float velocity_lateral = 0.0f;       // m/s
	float steer_angle = 0.0f;            // rad

	// Camber angle in the body frame (X forward, Y up, Z right).
	// Positive = top of wheel tilts toward +Z (right).
	float camber_angle = 0.0f;

	// Integration time step in seconds. V3 uses this for relaxation
	// length; V1/V2 ignore it. Default 0 = no state advancement.
	float dt = 0.0f;
};

// 
// WheelOutput - what the tire model returns each step
// 
struct WheelOutput {
	float force_x = 0.0f;
	float force_y = 0.0f;
	float moment_z = 0.0f;
	float slip_ratio = 0.0f;
	float slip_angle = 0.0f;
};

// 
// TireModel - abstract base for all tire model versions
// 
class TireModel : public RefCounted {
	GDCLASS(TireModel, RefCounted)

protected:
	static void _bind_methods();

public:
	TireModel() = default;
	~TireModel() override = default;

	virtual WheelOutput step(const WheelInput &p_input) = 0;

	// Called when the vehicle is at rest and no force computation is
	// needed, but stateful subclasses (V4 thermal, V3 relaxation) still
	// need to advance their internal state. Default is no-op; stateless
	// models (V1/V2) ignore this. V4 overrides to run thermal cooling.
	virtual void idle_step(float p_dt) {
		(void)p_dt;
	}
	
	virtual void reset() {}
};

// 
// TireModelV1 - pure Pacejka with falloff past peak
// 
class TireModelV1 : public TireModel {
	GDCLASS(TireModelV1, TireModel)

protected:
	// Pacejka coefficients. Protected so V2+ can reuse or override.
	// With these values, longitudinal peaks near slip 0.20 and lateral
	// near slip 0.15 — the falloff thresholds in compute_force_* are
	// tuned to start right after those peaks.
	float m_long_stiffness = 10.0f;
	float m_long_shape = 1.65f;
	float m_long_curvature = 0.5f;

	float m_lat_stiffness = 8.0f;
	float m_lat_shape = 1.3f;
	float m_lat_curvature = 0.97f;

	static void _bind_methods();

public:
	TireModelV1() = default;
	~TireModelV1() override = default;

	WheelOutput step(const WheelInput &p_input) override;

	Dictionary step_gd(float p_omega, float p_torque, float p_brake_torque,
			float p_vertical_load, float p_friction, float p_radius,
			float p_vel_long, float p_vel_lat, float p_steer_angle);

	virtual float compute_force_x(float p_slip_ratio, float p_vertical_load, float p_friction) const;
	virtual float compute_force_y(float p_slip_angle, float p_vertical_load, float p_friction) const;
};