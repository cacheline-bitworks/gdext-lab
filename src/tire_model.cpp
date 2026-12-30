

#include "tire_model.h"

#include <cmath>
                                                                                                                 
namespace {
using TireConstants::SLIP_EPSILON; // tire constants live in tire_model.h now
}

//
// TireModel (abstract base)
//
// Nothing to bind. The base class exists only to define the interface.
// But we still need to define this, because GDCLASS declares it as a static
// method that the registration machinery expects to exist.
//
void TireModel::_bind_methods() {
	// Intentionally empty.
}

// 
// TireModelV1
// 
void TireModelV1::_bind_methods() {
	ClassDB::bind_method(D_METHOD("step_gd", "omega", "torque", "brake_torque",
			"vertical_load", "friction", "radius", "vel_long", "vel_lat", "steer_angle"),
			&TireModelV1::step_gd);

	ClassDB::bind_method(D_METHOD("compute_force_x", "slip_ratio", "vertical_load", "friction"),
			&TireModelV1::compute_force_x);

	ClassDB::bind_method(D_METHOD("compute_force_y", "slip_angle", "vertical_load", "friction"),
			&TireModelV1::compute_force_y);
}

// 
// Pacejka Magic Formula
// 
//   F(x) = D * sin(C * atan(B*x - E * (B*x - atan(B*x))))
//
//   B: stiffness (how steeply the curve rises)
//   C: shape (overall curve shape)
//   D: peak factor (maximum force value)
//   E: curvature (shape near the peak)
//
// In v1, D = mu * Fz. The bare formula peaks at D near the natural
// peak slip — but it does NOT drop after that; it saturates. Each
// compute_force_* below adds an explicit decay term to give the tire
// the "greasy past the limit" feel real rubber has.
// 
float TireModelV1::compute_force_y(float p_slip_angle, float p_vertical_load, float p_friction) const {
	// Floor Fz at zero. A wheel lifts off, it doesn't pull — that's the
	// physical reality. But without this clamp, a negative Fz flips the
	// sign of D = mu·Fz, and suddenly a wheel that isn't touching anything
	// is shoving the car forward. It happens for real: raycast jitter at
	// the moment of lift-off can push the reported distance past wheel
	// radius for one frame. Clamp here, once, covers every caller.
	const float Fz = p_vertical_load > 0.0f ? p_vertical_load : 0.0f;
	const float D = p_friction * Fz;
	const float B = m_lat_stiffness;
	const float C = m_lat_shape;
	const float E = m_lat_curvature;
	const float x = p_slip_angle;

	const float Bx = B * x;
	const float inner = Bx - E * (Bx - std::atan(Bx));
	const float raw = D * std::sin(C * std::atan(inner));

	// Decay past the peak. Real tires go greasy past the limit — 50-70%
	// of lateral grip lost when fully sliding. This term is what gives
	// them that, and past-limit stability with it: without it, once you
	// crossed peak slip there was nothing to tell you to back off.
	const float ax = std::fabs(x);
	float falloff = 1.0f;
	if (ax > 0.15f) {
		falloff = 1.0f / (1.0f + 0.6f * (ax - 0.15f));
	}
	return raw * falloff;
}

float TireModelV1::compute_force_x(float p_slip_ratio, float p_vertical_load, float p_friction) const {
	// Negative Fz flips the sign of D — see the note in compute_force_y.
	const float Fz = p_vertical_load > 0.0f ? p_vertical_load : 0.0f;
	const float D = p_friction * Fz;
	const float B = m_long_stiffness;
	const float C = m_long_shape;
	const float E = m_long_curvature;
	const float x = p_slip_ratio;

	const float Bx = B * x;
	const float inner = Bx - E * (Bx - std::atan(Bx));
	const float raw = D * std::sin(C * std::atan(inner));

	// Decay past the peak. Longitudinal slip past ~0.20 loses force the
	// same way lateral does — this is what stops a launch from turning
	// into a runaway spin. Without it, full throttle at standstill was
	// an infinite wheelspin.
	const float ax = std::fabs(x);
	float falloff = 1.0f;
	if (ax > 0.2f) {
		falloff = 1.0f / (1.0f + 0.4f * (ax - 0.2f));
	}
	return raw * falloff;
}
// 
// The main step function
// 
WheelOutput TireModelV1::step(const WheelInput &p_input) {
	WheelOutput output;

	// NaN guard. One NaN input → NaN slip → NaN force → NaN velocity →
	// NaN position. Once m_position has it, there is no recovery — every
	// step from then on is NaN forever. Return zero force for this frame
	// instead; the next frame with valid inputs works fine.
	if (std::isnan(p_input.angular_velocity) ||
			std::isnan(p_input.vertical_load) ||
			std::isnan(p_input.friction_coefficient) ||
			std::isnan(p_input.wheel_radius) ||
			std::isnan(p_input.velocity_longitudinal) ||
			std::isnan(p_input.velocity_lateral) ||
			std::isnan(p_input.steer_angle)) {
		return output;
	}

		// 1. Slip ratio (longitudinal)
	//    kappa = (omega * R - vx) / max(|vx|, epsilon)
	//    At very low speed we use a softened denominator to avoid division
	//    by zero, and clamp the result to a sane range. This is the standard
	//    low-speed slip ratio handling used in racing sims.
	const float vx = p_input.velocity_longitudinal;
	const float omega_R = p_input.angular_velocity * p_input.wheel_radius;
	const float diff = omega_R - vx;
	const float denom = std::fmax(std::fabs(vx), SLIP_EPSILON);

	float slip = diff / denom;
	// Clamp to prevent extreme values on launch
	if (slip > 3.0f) slip = 3.0f;
	if (slip < -3.0f) slip = -3.0f;
	output.slip_ratio = slip;	
	// 2. Slip angle (lateral)
	//    alpha = atan2(vy, |vx|)
	//    Using max to keep the divisor away from zero.
	const float safe_vx = std::fmax(std::fabs(vx), SLIP_EPSILON);
	output.slip_angle = std::atan2(p_input.velocity_lateral, safe_vx) - p_input.steer_angle;

	// 3. Forces
	output.force_x = compute_force_x(output.slip_ratio, p_input.vertical_load, p_input.friction_coefficient);
	output.force_y = -compute_force_y(output.slip_angle, p_input.vertical_load, p_input.friction_coefficient);

	// 4. Aligning moment: not modeled in v1
	output.moment_z = 0.0f;

	return output;
}

// 
// GDScript-friendly wrapper
// 
Dictionary TireModelV1::step_gd(float p_omega, float p_torque, float p_brake_torque,
		float p_vertical_load, float p_friction, float p_radius,
		float p_vel_long, float p_vel_lat, float p_steer_angle) {
	WheelInput input;
	input.angular_velocity = p_omega;
	input.torque = p_torque;
	input.brake_torque = p_brake_torque;
	input.vertical_load = p_vertical_load;
	input.friction_coefficient = p_friction;
	input.wheel_radius = p_radius;
	input.velocity_longitudinal = p_vel_long;
	input.velocity_lateral = p_vel_lat;
	input.steer_angle = p_steer_angle;

	const WheelOutput out = step(input);


	Dictionary result;
	result["force_x"] = out.force_x;
	result["force_y"] = out.force_y;
	result["moment_z"] = out.moment_z;
	result["slip_ratio"] = out.slip_ratio;
	result["slip_angle"] = out.slip_angle;
	return result;
}