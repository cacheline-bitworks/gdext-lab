#include "vehicle_body.h"
#include "drivetrain_simple.h"

#include <cmath>
#include <godot_cpp/core/math.hpp>

VehicleBody::VehicleBody() {
	// Default drivetrain: AWD, torque matched to the body's limit.
	// Frontend can swap in a beefier one via set_drivetrain() anytime.
	Ref<DrivetrainSimple> default_dt;
	default_dt.instantiate();
	default_dt->set_max_wheel_torque(m_max_engine_torque);
	default_dt->set_layout(m_drive_layout);
	m_drivetrain = default_dt;
}

void VehicleBody::_bind_methods() {

	// Drivetrain
	ClassDB::bind_method(D_METHOD("set_drivetrain", "drivetrain"), &VehicleBody::set_drivetrain);
	ClassDB::bind_method(D_METHOD("get_drivetrain"), &VehicleBody::get_drivetrain);
	ClassDB::bind_method(D_METHOD("get_engine_rpm"), &VehicleBody::get_engine_rpm);
	ClassDB::bind_method(D_METHOD("get_engine_load"), &VehicleBody::get_engine_load);
	ClassDB::bind_method(D_METHOD("get_engine_torque"), &VehicleBody::get_engine_torque);
	ClassDB::bind_method(D_METHOD("get_turbo_pressure"), &VehicleBody::get_turbo_pressure);
	ClassDB::bind_method(D_METHOD("get_engine_state"), &VehicleBody::get_engine_state);
	// Read-only inspector exposure
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "engine_torque"), "", "get_engine_torque");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "engine_rpm"),    "", "get_engine_rpm");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "engine_load"),   "", "get_engine_load");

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

	// Brake torque readback
	ClassDB::bind_method(D_METHOD("get_brake_torque_total"), &VehicleBody::get_brake_torque_total);
	ClassDB::bind_method(D_METHOD("get_brake_torque_front"), &VehicleBody::get_brake_torque_front);
	ClassDB::bind_method(D_METHOD("get_brake_torque_rear"),  &VehicleBody::get_brake_torque_rear);
	// Read-only inspector exposure
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "brake_torque_total"), "", "get_brake_torque_total");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "brake_torque_front"), "", "get_brake_torque_front");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "brake_torque_rear"),  "", "get_brake_torque_rear");

	ClassDB::bind_method(D_METHOD("set_handbrake_input", "value"), &VehicleBody::set_handbrake_input);
	ClassDB::bind_method(D_METHOD("get_handbrake_input"), &VehicleBody::get_handbrake_input);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "handbrake_input"), "set_handbrake_input", "get_handbrake_input");

	ClassDB::bind_method(D_METHOD("set_max_handbrake_torque", "torque"), &VehicleBody::set_max_handbrake_torque);
	ClassDB::bind_method(D_METHOD("get_max_handbrake_torque"), &VehicleBody::get_max_handbrake_torque);

	ClassDB::bind_method(D_METHOD("set_aero_balance", "val"), &VehicleBody::set_aero_balance);
	ClassDB::bind_method(D_METHOD("get_aero_balance"), &VehicleBody::get_aero_balance);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "aero_balance"), "set_aero_balance", "get_aero_balance");

	ClassDB::bind_method(D_METHOD("set_suspension_travel", "val"), &VehicleBody::set_suspension_travel);
	ClassDB::bind_method(D_METHOD("get_suspension_travel"), &VehicleBody::get_suspension_travel);

	// Tire Management
	//ClassDB::bind_method(D_METHOD("set_all_tires", "tire"), &VehicleBody::set_all_tires);

	// Tuning Variables
	ClassDB::bind_method(D_METHOD("set_mass", "mass"), &VehicleBody::set_mass);
	ClassDB::bind_method(D_METHOD("get_mass"), &VehicleBody::get_mass);

	ClassDB::bind_method(D_METHOD("set_max_engine_torque", "torque"), &VehicleBody::set_max_engine_torque);
	ClassDB::bind_method(D_METHOD("get_max_engine_torque"), &VehicleBody::get_max_engine_torque);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_engine_torque"), "set_max_engine_torque", "get_max_engine_torque");

	ClassDB::bind_method(D_METHOD("set_max_brake_torque", "torque"), &VehicleBody::set_max_brake_torque);
	ClassDB::bind_method(D_METHOD("get_max_brake_torque"), &VehicleBody::get_max_brake_torque);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_brake_torque"), "set_max_brake_torque", "get_max_brake_torque");

	ClassDB::bind_method(D_METHOD("set_max_steer_angle", "angle"), &VehicleBody::set_max_steer_angle);
	ClassDB::bind_method(D_METHOD("get_max_steer_angle"), &VehicleBody::get_max_steer_angle);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_steer_angle"), "set_max_steer_angle", "get_max_steer_angle");

	ClassDB::bind_method(D_METHOD("set_cg_to_front", "cg"), &VehicleBody::set_cg_to_front);
	ClassDB::bind_method(D_METHOD("get_cg_to_front"), &VehicleBody::get_cg_to_front);

	ClassDB::bind_method(D_METHOD("set_brake_bias", "bias"), &VehicleBody::set_brake_bias);
	ClassDB::bind_method(D_METHOD("get_brake_bias"), &VehicleBody::get_brake_bias);

	ClassDB::bind_method(D_METHOD("set_drive_layout", "layout"), &VehicleBody::set_drive_layout);
	ClassDB::bind_method(D_METHOD("get_drive_layout"), &VehicleBody::get_drive_layout);

	ClassDB::bind_method(D_METHOD("set_base_friction", "friction"), &VehicleBody::set_base_friction);
	ClassDB::bind_method(D_METHOD("get_base_friction"), &VehicleBody::get_base_friction);

	ClassDB::bind_method(D_METHOD("set_cg_height", "height"), &VehicleBody::set_cg_height);
	ClassDB::bind_method(D_METHOD("get_cg_height"), &VehicleBody::get_cg_height);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cg_height"), "set_cg_height", "get_cg_height");

	ClassDB::bind_method(D_METHOD("set_pitch_feel_multiplier", "mult"), &VehicleBody::set_pitch_feel_multiplier);
	ClassDB::bind_method(D_METHOD("get_pitch_feel_multiplier"), &VehicleBody::get_pitch_feel_multiplier);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "pitch_feel_multiplier"),
		"set_pitch_feel_multiplier", "get_pitch_feel_multiplier");

	ClassDB::bind_method(D_METHOD("set_roll_feel_multiplier", "mult"), &VehicleBody::set_roll_feel_multiplier);
	ClassDB::bind_method(D_METHOD("get_roll_feel_multiplier"), &VehicleBody::get_roll_feel_multiplier);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "roll_feel_multiplier"),
		"set_roll_feel_multiplier", "get_roll_feel_multiplier");

	// ABS
	ClassDB::bind_method(D_METHOD("set_abs_enabled", "enabled"), &VehicleBody::set_abs_enabled);
	ClassDB::bind_method(D_METHOD("get_abs_enabled"), &VehicleBody::get_abs_enabled);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "abs_enabled"), "set_abs_enabled", "get_abs_enabled");

	ClassDB::bind_method(D_METHOD("set_abs_slip_threshold", "val"), &VehicleBody::set_abs_slip_threshold);
	ClassDB::bind_method(D_METHOD("get_abs_slip_threshold"), &VehicleBody::get_abs_slip_threshold);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "abs_slip_threshold"), "set_abs_slip_threshold", "get_abs_slip_threshold");

	// TCS
	ClassDB::bind_method(D_METHOD("set_tcs_enabled", "enabled"), &VehicleBody::set_tcs_enabled);
	ClassDB::bind_method(D_METHOD("get_tcs_enabled"), &VehicleBody::get_tcs_enabled);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "tcs_enabled"), "set_tcs_enabled", "get_tcs_enabled");

	ClassDB::bind_method(D_METHOD("set_tcs_slip_threshold", "val"), &VehicleBody::set_tcs_slip_threshold);
	ClassDB::bind_method(D_METHOD("get_tcs_slip_threshold"), &VehicleBody::get_tcs_slip_threshold);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "tcs_slip_threshold"), "set_tcs_slip_threshold", "get_tcs_slip_threshold");

	ClassDB::bind_method(D_METHOD("set_wheel_base", "val"), &VehicleBody::set_wheel_base);
	ClassDB::bind_method(D_METHOD("get_wheel_base"), &VehicleBody::get_wheel_base);
	ClassDB::bind_method(D_METHOD("set_track_width", "val"), &VehicleBody::set_track_width);
	ClassDB::bind_method(D_METHOD("get_track_width"), &VehicleBody::get_track_width);
	ClassDB::bind_method(D_METHOD("set_wheel_radius", "val"), &VehicleBody::set_wheel_radius);
	ClassDB::bind_method(D_METHOD("get_wheel_radius"), &VehicleBody::get_wheel_radius);

	ClassDB::bind_method(D_METHOD("set_yaw", "yaw"), &VehicleBody::set_yaw);
	ClassDB::bind_method(D_METHOD("get_measured_hz"), &VehicleBody::get_measured_hz);

	// RIDs
	ClassDB::bind_method(D_METHOD("set_space_rid", "rid"), &VehicleBody::set_space_rid);
	ClassDB::bind_method(D_METHOD("get_space_rid"), &VehicleBody::get_space_rid);

	ClassDB::bind_method(D_METHOD("set_chassis_rid", "rid"), &VehicleBody::set_chassis_rid);

	// Wheel telemetry
	ClassDB::bind_method(D_METHOD("get_wheel_slip_ratio", "index"), &VehicleBody::get_wheel_slip_ratio);
	ClassDB::bind_method(D_METHOD("get_wheel_slip_angle", "index"), &VehicleBody::get_wheel_slip_angle);
	ClassDB::bind_method(D_METHOD("get_wheel_omega", "index"), &VehicleBody::get_wheel_omega);

	// Suspension mounts (synced from frontend)
	ClassDB::bind_method(D_METHOD("set_suspension_mount", "index", "pos"), &VehicleBody::set_suspension_mount);
	ClassDB::bind_method(D_METHOD("get_suspension_mount", "index"), &VehicleBody::get_suspension_mount);

	ClassDB::bind_method(D_METHOD("reset"), &VehicleBody::reset);
}

//
// Drivetrain
//
void VehicleBody::set_drivetrain(const Ref<DrivetrainBase> &p_drivetrain) {
	if (p_drivetrain.is_valid()) {
		m_drivetrain = p_drivetrain;
	}
}

Ref<DrivetrainBase> VehicleBody::get_drivetrain() const {
	return m_drivetrain;
}


float VehicleBody::get_engine_rpm() const {
	return m_drivetrain.is_valid() ? m_drivetrain->get_engine_rpm() : 0.0f;
}

float VehicleBody::get_engine_load() const {
	return m_drivetrain.is_valid() ? m_drivetrain->get_engine_load() : 0.0f;
}

float VehicleBody::get_engine_torque() const {
	return m_drivetrain.is_valid() ? m_drivetrain->get_engine_torque() : 0.0f;
}

float VehicleBody::get_turbo_pressure() const {
	return m_drivetrain.is_valid() ? m_drivetrain->get_turbo_pressure() : 0.0f;
}

int VehicleBody::get_engine_state() const {
	return m_drivetrain.is_valid() ? m_drivetrain->get_engine_state() : 0;
}

//
// Driver input accessors
//
void VehicleBody::set_throttle(float p_val) {
	// NaN blows through the ternary: NaN < 0 is false, NaN > 1 is false,
	// so it lands in the "else" branch and passes through unchanged.
	// Checked explicitly first — a NaN throttle poisons slip, force, and
	// velocity permanently. Same pattern below in every setter.
	if (std::isnan(p_val)) return;
	m_throttle = p_val < 0.0f ? 0.0f : (p_val > 1.0f ? 1.0f : p_val);
}
float VehicleBody::get_throttle() const { return m_throttle; }

void VehicleBody::set_brake(float p_val) {
	if (std::isnan(p_val)) return;
	m_brake_input = p_val < 0.0f ? 0.0f : (p_val > 1.0f ? 1.0f : p_val);
}
float VehicleBody::get_brake() const { return m_brake_input; }

void VehicleBody::set_steer(float p_val) {
	if (std::isnan(p_val)) return;
	m_steer_input = p_val < -1.0f ? -1.0f : (p_val > 1.0f ? 1.0f : p_val);
}
float VehicleBody::get_steer() const { return m_steer_input; }

void VehicleBody::set_handbrake_input(float p_val) {
	if (std::isnan(p_val)) return;
	m_handbrake_input = p_val < 0.0f ? 0.0f : (p_val > 1.0f ? 1.0f : p_val);
}
float VehicleBody::get_handbrake_input() const { return m_handbrake_input; }

void VehicleBody::set_max_handbrake_torque(float p_val) {
	if (std::isnan(p_val)) return;
	if (p_val < 0.0f) p_val = 0.0f;
	if (p_val > 50000.0f) p_val = 50000.0f;
	m_max_handbrake_torque = p_val;
}
float VehicleBody::get_max_handbrake_torque() const { return m_max_handbrake_torque; }

//
// Reset to a clean stop.
//
void VehicleBody::reset() {
	m_velocity = Vector3(0.0f, 0.0f, 0.0f);
	for (int i = 0; i < 4; i++) {
		m_omega[i] = 0.0f;
		// Clear per-wheel telemetry — otherwise a respawned car reports the
		// last slip values from before respawn until the first new step()
		// writes over them. Visible as a frozen HUD readout for one frame.
		m_wheel_outputs[i] = WheelOutput();
	}

	// V3/V4 tires carry state (slip lag, temperature) that survives a
	// teleport. Ask each corner to reset itself. V1/V2 will no-op.
	const int n = get_corner_count();
	for (int i = 0; i < n; i++) {
		Ref<TireModel> t = get_corner_tire(i);
		if (t.is_valid()) {
			t->reset();
		}
	}
}

//
// Resistance: rolling + aero drag + low-speed damping
//
void VehicleBody::apply_resistance(double p_dt) {
	const float dt = (float)p_dt;

	// Resist horizontal motion only. Vertical velocity (falling down a ramp)
	// must not be touched, otherwise a car coasting down a slope at low
	// total speed stops mid-air.
	Vector2 v_h(m_velocity.x, m_velocity.z);
	const float speed = v_h.length();

	if (speed > 0.001f) {
		// Body-level rolling. The wheel integrator adds its own per-wheel
		// rolling torque, so this one is deliberately small (60 N).
		const float rolling = 60.0f;
		// Skip the base drag if the tier runs its own aero (T2c does).
		// Running both roughly doubles the drag at speed.
		const float drag = has_custom_drag() ? 0.0f : (0.4f * speed * speed);
		const float resist_decel = ((rolling + drag) / m_mass) * dt;
		if (resist_decel >= speed) {
			m_velocity.x = 0.0f;
			m_velocity.z = 0.0f;
		} else {
			v_h -= (v_h / speed) * resist_decel;
			m_velocity.x = v_h.x;
			m_velocity.z = v_h.y;
		}
	}

	// --- ANTI-CREEP --
	// Horizontal speed only. Y is the suspension bouncing, not creep.
	float horizontal_speed = Vector2(m_velocity.x, m_velocity.z).length();

	// Coast-only. If the brake is pressed, let the brake do the stopping —
	// anti-creep firing alongside it would skew the brake balance and
	// decelerate faster than intended. Same for handbrake: it stops the
	// car via rear torque; anti-creep would zero the un-braked fronts too,
	// causing a visible low-speed lock jerk.
	//
	// Decel is crr·g — mass-independent, so a light hatch and a heavy bus
	// coast to a stop the same way. Entry threshold 1.0 m/s: walking pace,
	// not a brick wall.
	if (horizontal_speed < 1.0f && m_throttle < 0.01f
			&& m_brake_input < 0.01f && m_handbrake_input < 0.01f) {
		// Rolling-resistance coefficient, dimensionless. 0.015 is
		// realistic for road tires on asphalt.
		const float crr = 0.015f;
		const float decel = crr * 9.81f * dt;
		if (decel >= horizontal_speed) {
			m_velocity.x = 0.0f;
			m_velocity.z = 0.0f;
			for (int i = 0; i < 4; i++) {
				m_omega[i] = 0.0f;
			}
		} else {
			const float new_speed = horizontal_speed - decel;
			const float scale = new_speed / horizontal_speed;
			m_velocity.x *= scale;
			m_velocity.z *= scale;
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
	// A zero multiplier divides by zero (alpha = inf, omega becomes NaN
	// permanently). NaN dt poisons every subsequent step. NaN checks are
	// explicit because NaN <= 0 is false in C++ — the `<=` alone would
	// let NaN through.
	if (std::isnan(p_dt) || p_dt <= 0.0) return;
	if (std::isnan(p_wheel_multiplier) || p_wheel_multiplier <= 0.0f) return;
	const float dt = (float)p_dt;

	const float reaction = -p_force_x * m_wheel_radius;
	const float effective_inertia = p_wheel_multiplier * m_wheel_inertia;

	// represents two physical wheels).
	// Rolling resistance ramps from zero at rest to full at 0.5 rad/s.
	// No sign flip at zero, so the wheel settles instead of chattering.
	const float omega_abs = std::fabs(m_omega[p_index]);
	const float roll_mag = 40.0f * p_wheel_multiplier *
							(omega_abs < 0.5f ? omega_abs / 0.5f : 1.0f);
	const float roll_torque = -std::copysign(roll_mag, m_omega[p_index]);

	// Static brake lock. At or below zero omega, if brake beats drive +
	// tire reaction, the wheel stays locked at zero. Without this, low-speed
	// brake can spin the wheel up via tire reaction — the "launches forward
	// with brake held" bug. Only fires at non-positive omega, so it never
	// interferes with driving or throttle-only launches.
	// its not a hell cat, its a hell bug
	// |net|, not net: `net <= brake` is asymmetric. Forward drive is held
	// correctly, but reverse drive (negative torque) is also held, so
	// reverse can never overcome brake. Abs treats both the same.
	if (p_brake_torque > 0.0f && m_omega[p_index] <= 0.0f) {
		const float net_accel_torque = p_drive_torque + reaction;
		if (std::fabs(net_accel_torque) <= p_brake_torque) {
			m_omega[p_index] = 0.0f;
			return;
		}
	}

	const float alpha = (p_drive_torque - p_brake_torque + reaction + roll_torque) / effective_inertia;
	m_omega[p_index] += alpha * dt;

	// Symmetric omega clamp. 500 rad/s = ~720 km/h at zero slip on a
	// 0.4 m wheel — well above any realistic speed, but finite so a
	// runaway drive can't produce infinite omega.
	//
	// no its somehow 490 km/h not 750
	//
	// Symmetric, not `if < 0 -> 0`: the drivetrain can deliver negative
	// torque (reverse). A one-sided clamp makes reverse physically
	// impossible — the wheel never spins backward. Low-speed stability
	// is the rolling-resistance ramp's job, not the clamp's.
	constexpr float MAX_OMEGA = 500.0f;
	if (m_omega[p_index] > MAX_OMEGA) m_omega[p_index] = MAX_OMEGA;
	if (m_omega[p_index] < -MAX_OMEGA) m_omega[p_index] = -MAX_OMEGA;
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

//
// Tuning Setters & Getters
//
void VehicleBody::set_mass(float p_mass) {
	// NaN's comparisons all return false, so the ternary lands on 100 kg.
	// Technically valid — but a 100 kg "car" is not what anyone meant.
	if (std::isnan(p_mass)) return;
	m_mass = p_mass > 100.0f ? p_mass : 100.0f;
	update_derived_inertias();
}

void VehicleBody::set_max_engine_torque(float p_val) {
	// 20000 Nm ceiling catches unit bugs (Nm vs mNm vs something).
	// Negative torque is nonsensical — reverse uses gear ratio, not
	// a negative torque.
	if (std::isnan(p_val)) return;
	if (p_val < 0.0f) p_val = 0.0f;
	if (p_val > 20000.0f) p_val = 20000.0f;
	m_max_engine_torque = p_val;
}

float VehicleBody::get_max_engine_torque() const {
	return m_max_engine_torque;
}

void VehicleBody::set_max_brake_torque(float p_val) {
	if (std::isnan(p_val)) return;
	if (p_val < 0.0f) p_val = 0.0f;
	if (p_val > 50000.0f) p_val = 50000.0f;
	m_max_brake_torque = p_val;
}
float VehicleBody::get_max_brake_torque() const { return m_max_brake_torque; }

void VehicleBody::set_max_steer_angle(float p_val) {
	if (std::isnan(p_val)) return;
	// 0.25 rad ≈ 14° (typical passenger car), 0.5 rad ≈ 29° (sporty),
	// 1.0 rad ≈ 57° (kart). Above ~1.0 breaks Ackermann geometry.
	if (p_val < 0.0f) p_val = 0.0f;
	if (p_val > 1.0f) p_val = 1.0f;
	m_max_steer_angle = p_val;
}
float VehicleBody::get_max_steer_angle() const { return m_max_steer_angle; }

float VehicleBody::get_mass() const { return m_mass; }

void VehicleBody::set_cg_to_front(float p_cg) {
	// Math::clamp doesn't catch NaN (both bounds comparisons are false).
	// Reject explicitly first — NaN would propagate into load split.
	if (std::isnan(p_cg)) return;
	// Keep the CG between the axles, at least 0.5 m from either one.
	m_cg_to_front = Math::clamp(p_cg, 0.5f, m_wheel_base - 0.5f);
	// Rear arm is derived — recompute so the two stay in sync.
	m_cg_to_rear = m_wheel_base - m_cg_to_front;
}
float VehicleBody::get_cg_to_front() const { return m_cg_to_front; }

void VehicleBody::set_brake_bias(float p_bias) {
	// Math::clamp does not handle NaN — reject before clamping.
	if (std::isnan(p_bias)) return;
	m_brake_bias = Math::clamp(p_bias, 0.0f, 1.0f);
}
float VehicleBody::get_brake_bias() const { return m_brake_bias; }

void VehicleBody::set_drive_layout(int p_layout) {
	m_drive_layout = p_layout;
	// Forward to the drivetrain too. Otherwise the body field updates
	// but a swapped drivetrain never hears about it — silent no-op.
	if (m_drivetrain.is_valid()) {
		m_drivetrain->set_layout(p_layout);
	}
}
int VehicleBody::get_drive_layout() const { return m_drive_layout; }

void VehicleBody::set_base_friction(float p_friction) {
	// Math::clamp does not handle NaN — reject before clamping.
	if (std::isnan(p_friction)) return;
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

float VehicleBody::get_wheel_omega(int p_index) const {
	if (p_index >= 0 && p_index < 4) return m_omega[p_index];
	return 0.0f;
}

void VehicleBody::set_suspension_mount(int p_index, const Vector3 &p_pos) {
	if (p_index >= 0 && p_index < 4) {
		// NaN mount poisons the raycast origin and every corner force.
		if (std::isnan(p_pos.x) || std::isnan(p_pos.y) || std::isnan(p_pos.z)) return;
		m_suspension_mounts[p_index] = p_pos;
	}
}

Vector3 VehicleBody::get_suspension_mount(int p_index) const {
	if (p_index >= 0 && p_index < 4) return m_suspension_mounts[p_index];
	return Vector3(0, 0, 0);
}

void VehicleBody::set_suspension_travel(float p_val) {
	// Math::clamp does not handle NaN — reject before clamping.
	if (std::isnan(p_val)) return;
	m_suspension_travel = Math::clamp(p_val, 0.05f, 1.0f);
}
float VehicleBody::get_suspension_travel() const { return m_suspension_travel; }

void VehicleBody::set_aero_balance(float p_val) {
	// Math::clamp does not handle NaN — reject before clamping.
	if (std::isnan(p_val)) return;
	m_aero_balance = Math::clamp(p_val, 0.0f, 1.0f);
}
float VehicleBody::get_aero_balance() const {
	return m_aero_balance;
}

void VehicleBody::set_cg_height(float p_val) {
	if (std::isnan(p_val)) return;
	// 0 = auto (measured from suspension). 3 m ceiling = semi-truck scale;
	// anything above is tuning nonsense.
	m_cg_height = Math::clamp(p_val, 0.0f, 3.0f);
}
float VehicleBody::get_cg_height() const { return m_cg_height; }

void VehicleBody::set_pitch_feel_multiplier(float p_val) {
	if (std::isnan(p_val)) return;
	m_pitch_feel_multiplier = Math::clamp(p_val, 0.0f, 4.0f);
}
float VehicleBody::get_pitch_feel_multiplier() const { return m_pitch_feel_multiplier; }

void VehicleBody::set_roll_feel_multiplier(float p_val) {
	if (std::isnan(p_val)) return;
	m_roll_feel_multiplier = Math::clamp(p_val, 0.0f, 4.0f);
}
float VehicleBody::get_roll_feel_multiplier() const { return m_roll_feel_multiplier; }

void VehicleBody::set_yaw(float) {}