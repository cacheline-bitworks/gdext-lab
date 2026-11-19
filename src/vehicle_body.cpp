#include "vehicle_body.h"

#include <cmath>
#include <godot_cpp/core/math.hpp>

void VehicleBody::_bind_methods() {
	// Inputs
	ClassDB::bind_method(D_METHOD("set_throttle", "value"), &VehicleBody::set_throttle);
	ClassDB::bind_method(D_METHOD("get_throttle"), &VehicleBody::get_throttle);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "throttle"), "set_throttle", "get_throttle");

	ClassDB::bind_method(D_METHOD("set_brake", "value"), &VehicleBody::set_brake);
	ClassDB::bind_method(D_METHOD("get_brake"), &VehicleBody::get_brake);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "brake"), "set_brake", "get_brake");

	ClassDB::bind_method(D_METHOD("set_steer", "value"), &VehicleBody::set_steer);
	ClassDB::bind_method(D_METHOD("get_steer"), &VehicleBody::get_steer);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "steer"), "set_steer", "get_steer");

	ClassDB::bind_method(D_METHOD("set_aero_balance", "val"), &VehicleBody::set_aero_balance);
	ClassDB::bind_method(D_METHOD("get_aero_balance"), &VehicleBody::get_aero_balance);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "aero_balance"), "set_aero_balance", "get_aero_balance");

	ClassDB::bind_method(D_METHOD("set_suspension_travel", "val"), &VehicleBody::set_suspension_travel);
    ClassDB::bind_method(D_METHOD("get_suspension_travel"), &VehicleBody::get_suspension_travel);
	
	// Tire Management
	ClassDB::bind_method(D_METHOD("set_all_tires", "tire"), &VehicleBody::set_all_tires);
	
	// Tuning Variables
	ClassDB::bind_method(D_METHOD("set_mass", "mass"), &VehicleBody::set_mass);
	ClassDB::bind_method(D_METHOD("get_mass"), &VehicleBody::get_mass);
	
	ClassDB::bind_method(D_METHOD("set_cg_to_front", "cg"), &VehicleBody::set_cg_to_front);
	ClassDB::bind_method(D_METHOD("get_cg_to_front"), &VehicleBody::get_cg_to_front);
	
	ClassDB::bind_method(D_METHOD("set_brake_bias", "bias"), &VehicleBody::set_brake_bias);
	ClassDB::bind_method(D_METHOD("get_brake_bias"), &VehicleBody::get_brake_bias);
	
	ClassDB::bind_method(D_METHOD("set_drive_layout", "layout"), &VehicleBody::set_drive_layout);
	ClassDB::bind_method(D_METHOD("get_drive_layout"), &VehicleBody::get_drive_layout);
	
	ClassDB::bind_method(D_METHOD("set_base_friction", "friction"), &VehicleBody::set_base_friction);
	ClassDB::bind_method(D_METHOD("get_base_friction"), &VehicleBody::get_base_friction);

   	ClassDB::bind_method(D_METHOD("set_wheel_base", "val"), &VehicleBody::set_wheel_base);
	ClassDB::bind_method(D_METHOD("get_wheel_base"), &VehicleBody::get_wheel_base);
	ClassDB::bind_method(D_METHOD("set_track_width", "val"), &VehicleBody::set_track_width);
	ClassDB::bind_method(D_METHOD("get_track_width"), &VehicleBody::get_track_width);
	ClassDB::bind_method(D_METHOD("set_wheel_radius", "val"), &VehicleBody::set_wheel_radius);
	ClassDB::bind_method(D_METHOD("get_wheel_radius"), &VehicleBody::get_wheel_radius);
	//rid
	ClassDB::bind_method(D_METHOD("set_space_rid", "rid"), &VehicleBody::set_space_rid);
	ClassDB::bind_method(D_METHOD("get_space_rid"), &VehicleBody::get_space_rid);

    ClassDB::bind_method(D_METHOD("set_chassis_rid", "rid"), &VehicleBody::set_chassis_rid);

	ClassDB::bind_method(D_METHOD("get_wheel_slip_ratio", "index"), &VehicleBody::get_wheel_slip_ratio);
	ClassDB::bind_method(D_METHOD("get_wheel_slip_angle", "index"), &VehicleBody::get_wheel_slip_angle);
	ClassDB::bind_method(D_METHOD("get_wheel_omega", "index"), &VehicleBody::get_wheel_omega);

	ClassDB::bind_method(D_METHOD("set_suspension_mount", "index", "pos"), &VehicleBody::set_suspension_mount);
    ClassDB::bind_method(D_METHOD("get_suspension_mount", "index"), &VehicleBody::get_suspension_mount);
}

// 
// Driver input accessors
// 
void VehicleBody::set_throttle(float p_val) {
	m_throttle = p_val < 0.0f ? 0.0f : (p_val > 1.0f ? 1.0f : p_val);
}
float VehicleBody::get_throttle() const { return m_throttle; }

void VehicleBody::set_brake(float p_val) {
	m_brake_input = p_val < 0.0f ? 0.0f : (p_val > 1.0f ? 1.0f : p_val);
}
float VehicleBody::get_brake() const { return m_brake_input; }

void VehicleBody::set_steer(float p_val) {
	m_steer_input = p_val < -1.0f ? -1.0f : (p_val > 1.0f ? 1.0f : p_val);
}
float VehicleBody::get_steer() const { return m_steer_input; }

// 
// Resistance: rolling + aero drag + low-speed damping
// 
void VehicleBody::apply_resistance(double p_dt) {
	const float dt = (float)p_dt;
	const float speed = m_velocity.length();

	if (speed > 0.001f) {
		const float rolling = 200.0f;
		const float drag = 0.4f * speed * speed;
		const float total_resist = rolling + drag;
		const float resist_decel = (total_resist / m_mass) * dt;
		if (resist_decel >= speed) {
			m_velocity = Vector3(0.0f, 0.0f, 0.0f);
		} else {
			const Vector3 dir = m_velocity / speed;
			m_velocity -= dir * resist_decel;
		}
	}

		// --- ANTI-CREEP FIX ---
	// Check ONLY horizontal speed (X and Z). Ignore the Y-axis bouncing.
	float horizontal_speed = Vector2(m_velocity.x, m_velocity.z).length();
	
	if (horizontal_speed < 3.0f && m_throttle < 0.01f) {
		const float damping = 10.0f; 
		
		// Apply damping only to X and Z
		float damp_factor = Math::exp(-damping * dt);
		m_velocity.x *= damp_factor;
		m_velocity.z *= damp_factor;
		
		// Snap to zero if it's practically stopped
		if (Vector2(m_velocity.x, m_velocity.z).length() < 0.2f) {
			m_velocity.x = 0.0f;
			m_velocity.z = 0.0f;
			
			// Kill the wheel spin so the tire model doesn't push us
			for (int i = 0; i < 4; i++) {
				m_omega[i] = 0.0f;
			}
		}
	}
}

// 
// Wheel spin integration
// 
void VehicleBody::integrate_wheel_spin(int p_index, float p_force_x,
		float p_drive_torque, float p_brake_torque, double p_dt,
		float p_wheel_multiplier) {
	if (p_index < 0 || p_index > 3) {
		return;
	}
	const float dt = (float)p_dt;

    const float reaction = -p_force_x * m_wheel_radius;
    const float effective_inertia = p_wheel_multiplier * m_wheel_inertia;

   // Static brake lock. When the wheel is at (or below) zero and the brake
   // can overcome drive + tire reaction, the wheel stays locked. Without
   // this, low-speed brake applications can spin the wheel up via tire
   // reaction even while brake is held — the source of the "launch forward
   // with brake" symptom. Only fires when omega is already non-positive,
   // so it never interferes with driving (omega > 0) or throttle-only
   // launches from standstill.
  if (p_brake_torque > 0.0f && m_omega[p_index] <= 0.0f) {
    const float net_accel_torque = p_drive_torque + reaction;
    if (net_accel_torque <= p_brake_torque) {
        m_omega[p_index] = 0.0f;
        return;
    }
 }

const float alpha = (p_drive_torque - p_brake_torque + reaction) / effective_inertia;
m_omega[p_index] += alpha * dt;

if (m_omega[p_index] < 0.0f) m_omega[p_index] = 0.0f;
if (m_omega[p_index] > 200.0f) m_omega[p_index] = 200.0f;  // was 500 — see earlier note	
}

// 
// Tire selection defaults
// 
void VehicleBody::set_corner_tire(int, const Ref<TireModel> &) {
	ERR_PRINT("VehicleBody::set_corner_tire not overridden by subclass.");
}

Ref<TireModel> VehicleBody::get_corner_tire(int) const {
	ERR_PRINT("VehicleBody::get_corner_tire not overridden by subclass.");
	return Ref<TireModel>();
}

void VehicleBody::set_all_tires(const Ref<TireModel> &p_tire) {
	// V3+ tires are stateful (relaxation length, V4 temperature). Passing
	// the same Ref to all corners makes every tire write its state into
	// the SAME variables — front tires share rear slip history, all four
	// share one temperature. Silent, wrong, and hard to diagnose.
	//
	// Per-corner instantiation is the only safe path for stateful tires:
	//     for (int i = 0; i < n; i++) set_corner_tire(i, new_instance);
	//
	// To use this convenience API in the future, add a virtual
	// Ref<TireModel> duplicate() const to TireModel and override it per
	// version to deep-copy state.
	ERR_PRINT("VehicleBody::set_all_tires() shares stateful tire instances "
			"across corners. Use set_corner_tire() per index with a fresh "
			"instance instead.");
}

// 
// Tuning Setters & Getters
// 
void VehicleBody::set_mass(float p_mass) { 
	m_mass = p_mass > 100.0f ? p_mass : 100.0f; 
}
float VehicleBody::get_mass() const { return m_mass; }

void VehicleBody::set_cg_to_front(float p_cg) {
	// Clamp CG so it doesn't go outside the wheelbase
	m_cg_to_front = Math::clamp(p_cg, 0.5f, m_wheel_base - 0.5f);
	// Crucial: keep the wheelbase math intact!
	m_cg_to_rear = m_wheel_base - m_cg_to_front; 
}
float VehicleBody::get_cg_to_front() const { return m_cg_to_front; }

void VehicleBody::set_brake_bias(float p_bias) { 
	m_brake_bias = Math::clamp(p_bias, 0.0f, 1.0f); 
}
float VehicleBody::get_brake_bias() const { return m_brake_bias; }

void VehicleBody::set_drive_layout(int p_layout) { m_drive_layout = p_layout; }
int VehicleBody::get_drive_layout() const { return m_drive_layout; }

void VehicleBody::set_base_friction(float p_friction) { 
	m_base_friction = Math::clamp(p_friction, 0.1f, 2.0f); 
}
float VehicleBody::get_base_friction() const { return m_base_friction; }

void VehicleBody::set_space_rid(const RID &p_rid) {
	m_space_rid = p_rid;
}

RID VehicleBody::get_space_rid() const {
	return m_space_rid;
}
void VehicleBody::set_chassis_rid(const RID &p_rid) {
	m_chassis_rid = p_rid;
}
float VehicleBody::get_wheel_slip_ratio(int p_index) const {
	if (p_index >= 0 && p_index < 4) return m_wheel_outputs[p_index].slip_ratio;
	return 0.0f;
}

float VehicleBody::get_wheel_slip_angle(int p_index) const {
	if (p_index >= 0 && p_index < 4) return m_wheel_outputs[p_index].slip_angle;
	return 0.0f;
}

float VehicleBody::get_wheel_omega(int p_index) const { // NEW
	if (p_index >= 0 && p_index < 4) return m_omega[p_index];
	return 0.0f;
}

void VehicleBody::set_suspension_mount(int p_index, const Vector3 &p_pos) {
    if (p_index >= 0 && p_index < 4) {
        m_suspension_mounts[p_index] = p_pos;
    }
}
Vector3 VehicleBody::get_suspension_mount(int p_index) const {
    if (p_index >= 0 && p_index < 4) return m_suspension_mounts[p_index];
    return Vector3(0,0,0);
}
void VehicleBody::set_suspension_travel(float p_val)
 { m_suspension_travel = Math::clamp(p_val, 0.05f, 1.0f); 
}
float VehicleBody::get_suspension_travel() const { return m_suspension_travel; }

void VehicleBody::set_aero_balance(float p_val) {
	m_aero_balance = Math::clamp(p_val, 0.0f, 1.0f);
}
float VehicleBody::get_aero_balance() const {
	return m_aero_balance;
}
