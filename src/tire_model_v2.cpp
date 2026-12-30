#include "tire_model_v2.h"

#include <cmath>

namespace {
using TireConstants::SLIP_EPSILON;
}

// 
// _bind_methods
// 
void TireModelV2::_bind_methods() {
	ClassDB::bind_method(D_METHOD("step_gd", "omega", "torque", "brake_torque",
	"vertical_load", "friction", "radius", "vel_long", "vel_lat", "steer_angle",
	"camber_angle"),
			&TireModelV2::step_gd);	

	ClassDB::bind_method(D_METHOD("compute_force_x", "slip_ratio", "vertical_load", "friction"),
	&TireModelV2::compute_force_x);
	ClassDB::bind_method(D_METHOD("compute_force_y", "slip_angle", "vertical_load", "friction"),
	&TireModelV2::compute_force_y);
    ClassDB::bind_method(D_METHOD("effective_mu", "load", "friction"),
	&TireModelV2::effective_mu);

	ClassDB::bind_method(D_METHOD("set_nominal_load", "load"), &TireModelV2::set_nominal_load);
	ClassDB::bind_method(D_METHOD("get_nominal_load"), &TireModelV2::get_nominal_load);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "nominal_load"), "set_nominal_load", "get_nominal_load");

	ClassDB::bind_method(D_METHOD("set_load_sensitivity", "k"), &TireModelV2::set_load_sensitivity);
	ClassDB::bind_method(D_METHOD("get_load_sensitivity"), &TireModelV2::get_load_sensitivity);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "load_sensitivity"), "set_load_sensitivity", "get_load_sensitivity");
    
	ClassDB::bind_method(D_METHOD("set_pneumatic_trail", "value"), &TireModelV2::set_pneumatic_trail);
	ClassDB::bind_method(D_METHOD("get_pneumatic_trail"), &TireModelV2::get_pneumatic_trail);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "pneumatic_trail"), "set_pneumatic_trail", "get_pneumatic_trail");
}

//
// Property accessors
//
void TireModelV2::set_nominal_load(float p_load) {
	// Floor at 1 N — effective_mu() divides by this on every force call.
	// (NaN > 1.0f is false → also lands on 1 N. Safe by accident.)
	m_nominal_load = p_load > 1.0f ? p_load : 1.0f;
}

float TireModelV2::get_nominal_load() const {
	return m_nominal_load;
}

void TireModelV2::set_load_sensitivity(float p_k) {
	// isfinite catches NaN (both ternaries false → NaN lands in field)
	// and ±inf (clamps, but through the wrong path).
	if (!std::isfinite(p_k)) return;
	// k_load typically ranges from 0.05 (very stiff) to 0.35 (very soft)
	m_load_sensitivity = p_k < 0.0f ? 0.0f : (p_k > 0.5f ? 0.5f : p_k);
}

float TireModelV2::get_load_sensitivity() const {
	return m_load_sensitivity;
}

// 
// Load sensitivity - the V2 signature effect
// 
// Friction coefficient is not constant with load. Real tires produce
// slightly less grip per unit load as load increases. This is why weight
// transfer costs total grip, and why soft cars corner better than stiff
// ones in the dry.
//
// Formula:
//   mu_eff = mu_0 * (1 - k_load * (Fz / Fz_nominal - 1))
//
// At nominal load, mu_eff = mu_0. Above nominal, mu_eff drops. Below
// nominal, mu_eff rises (a lightly-loaded tire grips more efficiently
// per unit load).
// 
float TireModelV2::effective_mu(float p_load, float p_friction) const {
	const float load_ratio = p_load / m_nominal_load;
	float mu = p_friction * (1.0f - m_load_sensitivity * (load_ratio - 1.0f));

	// Defensive clamps. Extreme loads could push mu below zero or
	// above what a real tire can do.
	if (mu < 0.1f) {
		mu = 0.1f;
	}
	if (mu > 1.8f) {
		mu = 1.8f;
	}
	return mu;
}

// 
// Longitudinal force (with load sensitivity + falloff)
// 
float TireModelV2::compute_force_x(float p_slip_ratio, float p_vertical_load, float p_friction) const {
	// Negative Fz flips the sign of D. See TireModelV1::compute_force_x.
	const float Fz = p_vertical_load > 0.0f ? p_vertical_load : 0.0f;
	// V2 signature effect — every force gain flows through effective_mu,
	// not raw p_friction. This is where load sensitivity lives.
	const float mu_eff = effective_mu(Fz, p_friction);
	const float D = mu_eff * Fz;

	const float B = m_long_stiffness;
	const float C = m_long_shape;
	const float E = m_long_curvature;
	const float x = p_slip_ratio;

	const float Bx = B * x;
	const float inner = Bx - E * (Bx - std::atan(Bx));
	const float raw = D * std::sin(C * std::atan(inner));

	// Falloff past the peak. 0.2 → 64% of peak at slip 3.0 — enough
	// bite for the tire to stop wheelspin once TCS cuts torque.
	// Steeper (0.4, V1's value) leaves only 47% at max slip, so the
	// wheels spin indefinitely against drive.
	const float ax = std::fabs(x);
	float falloff = 1.0f;
	if (ax > 0.2f) {
		falloff = 1.0f / (1.0f + 0.2f * (ax - 0.2f));
	}
	return raw * falloff;
}

// 
// Lateral force (with load sensitivity + falloff)
// 
float TireModelV2::compute_force_y(float p_slip_angle, float p_vertical_load, float p_friction) const {
	// Negative Fz flips the sign of D. See TireModelV1::compute_force_y.
	const float Fz = p_vertical_load > 0.0f ? p_vertical_load : 0.0f;
	const float mu_eff = effective_mu(Fz, p_friction);
	const float D = mu_eff * Fz;

	const float B = m_lat_stiffness;
	const float C = m_lat_shape;
	const float E = m_lat_curvature;
	const float x = p_slip_angle;

	const float Bx = B * x;
	const float inner = Bx - E * (Bx - std::atan(Bx));
	const float raw = D * std::sin(C * std::atan(inner));

	const float ax = std::fabs(x);
	float falloff = 1.0f;
	if (ax > 0.15f) {
		// 0.3 → 80% of peak at slip angle 1.0 rad. Steeper (0.6)
		// leaves 66% at the limit — too slippery to hold a drift.
		falloff = 1.0f / (1.0f + 0.3f * (ax - 0.15f));
	}
	return raw * falloff;
}

// 
// The step function - where the friction ellipse lives
// 
// 
WheelOutput TireModelV2::step(const WheelInput &p_input) {
	WheelOutput output;

	// NaN guard. Protects V2, V3 (inherits this step), and V4 (which
	// calls V3::step). Without this, V3's relaxation state becomes NaN
	// and is permanently stuck — a first-order lag cannot recover from
	// NaN. Includes dt because V3's filter hooks divide by it.
	if (std::isnan(p_input.angular_velocity) ||
			std::isnan(p_input.vertical_load) ||
			std::isnan(p_input.friction_coefficient) ||
			std::isnan(p_input.wheel_radius) ||
			std::isnan(p_input.velocity_longitudinal) ||
			std::isnan(p_input.velocity_lateral) ||
			std::isnan(p_input.steer_angle) ||
			std::isnan(p_input.camber_angle) ||
			std::isnan(p_input.dt)) {
		return output;
	}

	// 1. Slip ratio
	const float vx = p_input.velocity_longitudinal;
	const float omega_R = p_input.angular_velocity * p_input.wheel_radius;
	const float diff = omega_R - vx;
	const float denom = std::fmax(std::fabs(vx), SLIP_EPSILON);

	float slip = diff / denom;
	if (slip > 3.0f) slip = 3.0f;
	if (slip < -3.0f) slip = -3.0f;
	output.slip_ratio = filter_slip_ratio(slip, p_input);



	// 2. Slip angle
	const float safe_vx = std::fmax(std::fabs(vx), SLIP_EPSILON);
	const float raw_angle = std::atan2(p_input.velocity_lateral, safe_vx) - p_input.steer_angle;
	output.slip_angle = filter_slip_angle(raw_angle, p_input);
    


	float fx = compute_force_x(output.slip_ratio, p_input.vertical_load, p_input.friction_coefficient);
	float slip_fy = -compute_force_y(output.slip_angle, p_input.vertical_load, p_input.friction_coefficient);

	// Faked camber grip scaling.
	// Real tires gain peak lateral grip with negative camber up to about -3 deg,
	// then fall off. We approximate: +15% peak at 3 deg, floor at -10% past 6 deg.
	const float abs_camber = std::fabs(p_input.camber_angle);
	constexpr float OPTIMAL_CAMBER = 0.052f;  // 3 degrees in radians
	float camber_grip = 1.0f;
	if (abs_camber <= OPTIMAL_CAMBER) {
		camber_grip = 1.0f + 0.15f * (abs_camber / OPTIMAL_CAMBER);
	} else {
		camber_grip = 1.15f - 0.25f * ((abs_camber - OPTIMAL_CAMBER) / OPTIMAL_CAMBER);
		if (camber_grip < 0.90f) camber_grip = 0.90f;
	}
	slip_fy *= camber_grip;

	// Camber thrust: a cambered tire produces lateral force in the direction
	// of the tilt. Separate from the grip scaling above.
	constexpr float CAMBER_STIFFNESS = 0.8f;
	const float camber_thrust = CAMBER_STIFFNESS * p_input.camber_angle * p_input.vertical_load;

	float fy = slip_fy + camber_thrust;

	// 4. Friction ellipse constraint
	//    The tire has one friction budget. If Fx and Fy together exceed it,
	//    both must be scaled down. Peak force in either direction is
	//    mu_eff * Fz, so the ellipse is:
	//
	//      (Fx / (mu*Fz))^2 + (Fy / (mu*Fz))^2 <= 1
	//
	//    Which simplifies to:
	//
	//      (Fx^2 + Fy^2) <= (mu*Fz)^2
	//
	// Fz clamp — matches the force functions. Without it, negative Fz
	// makes the ellipse denominator negative, degenerates the ratio,
	// and lets unconstrained forces slip past the f_peak_x > 0.1 guard.
	const float Fz_clamped = p_input.vertical_load > 0.0f ? p_input.vertical_load : 0.0f;
	const float mu_eff = effective_mu(Fz_clamped, p_input.friction_coefficient);
    const float f_peak_x = mu_eff * Fz_clamped;                                  // longitudinal ceiling
    const float f_peak_y = mu_eff * Fz_clamped * camber_grip;                    // camber raises lateral peak

        // Safely handle low load (airborne or barely touching)
    if (f_peak_x > 0.1f) {
        const float nx = fx / f_peak_x;
        const float ny = fy / f_peak_y;
        const float ellipse = nx * nx + ny * ny;
        if (ellipse > 1.0f) {
            const float scale = 1.0f / std::sqrt(ellipse);
            fx *= scale;
            fy *= scale;
        }
    } else {
        // If load is less than 0.1N, the car is in the air.
        fx = 0.0f;
        fy = 0.0f;
    }
	// Self-aligning torque. Positive fy → negative moment (opposes the
	// turn). The trail sits behind the steering axis, so the force always
	// pulls the wheel back toward straight.
	output.moment_z = -fy * m_pneumatic_trail;

	output.force_x = fx;
	output.force_y = fy;





	return output;
}

// 
// GDScript-friendly wrapper
// 
Dictionary TireModelV2::step_gd(float p_omega, float p_torque, float p_brake_torque,
		float p_vertical_load, float p_friction, float p_radius,
		float p_vel_long, float p_vel_lat, float p_steer_angle,
		float p_camber_angle) {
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
	input.camber_angle = p_camber_angle;

	const WheelOutput out = step(input);



	Dictionary result;
	result["force_x"] = out.force_x;
	result["force_y"] = out.force_y;
	result["moment_z"] = out.moment_z;
	result["slip_ratio"] = out.slip_ratio;
	result["slip_angle"] = out.slip_angle;
	return result;
}
void TireModelV2::set_pneumatic_trail(float p_val) {
	if (!std::isfinite(p_val)) return;
	// Floor at 0 — negative trail inverts the self-aligning torque
	// (would turn the wheel INTO the turn instead of back to straight).
	m_pneumatic_trail = p_val < 0.0f ? 0.0f : p_val;
}

float TireModelV2::get_pneumatic_trail() const {
	return m_pneumatic_trail;
}