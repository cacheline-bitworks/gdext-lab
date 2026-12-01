#include "vehicle_body_t2b.h"

#include <cmath>

namespace {
constexpr float GRAVITY = 9.81f;
}

// Body-frame corner position: (x_offset, z_offset)
// Order: 0=FL, 1=FR, 2=RL, 3=RR
static void get_corner_position(int idx, float cg_front, float cg_rear,
		float track_width, float &out_x, float &out_z) {
	switch (idx) {
		case 0: out_x = cg_front; out_z = -track_width * 0.5f; break;
		case 1: out_x = cg_front; out_z = track_width * 0.5f; break;
		case 2: out_x = -cg_rear; out_z = -track_width * 0.5f; break;
		default: out_x = -cg_rear; out_z = track_width * 0.5f; break;
	}
}

VehicleBodyT2b::VehicleBodyT2b() {
	// Default tires: V2 at all four corners.
	for (int i = 0; i < 4; i++) {
		Ref<TireModelV2> v2;
		v2.instantiate();
		m_tires[i] = v2;
	}
}

void VehicleBodyT2b::_bind_methods() {
	ClassDB::bind_method(D_METHOD("get_yaw"), &VehicleBodyT2b::get_yaw);
	ClassDB::bind_method(D_METHOD("get_yaw_rate"), &VehicleBodyT2b::get_yaw_rate);
	ClassDB::bind_method(D_METHOD("get_speed"), &VehicleBodyT2b::get_speed);
	ClassDB::bind_method(D_METHOD("get_velocity"), &VehicleBodyT2b::get_velocity);
	ClassDB::bind_method(D_METHOD("get_heave"), &VehicleBodyT2b::get_heave);
	ClassDB::bind_method(D_METHOD("get_heave_velocity"), &VehicleBodyT2b::get_heave_velocity);
	ClassDB::bind_method(D_METHOD("get_pitch"), &VehicleBodyT2b::get_pitch);
	ClassDB::bind_method(D_METHOD("get_pitch_rate"), &VehicleBodyT2b::get_pitch_rate);
	ClassDB::bind_method(D_METHOD("get_roll"), &VehicleBodyT2b::get_roll);
	ClassDB::bind_method(D_METHOD("get_roll_rate"), &VehicleBodyT2b::get_roll_rate);
	ClassDB::bind_method(D_METHOD("get_corner_load", "index"), &VehicleBodyT2b::get_corner_load);
	ClassDB::bind_method(D_METHOD("get_corner_compression", "index"), &VehicleBodyT2b::get_corner_compression);
	ClassDB::bind_method(D_METHOD("get_corner_count"), &VehicleBodyT2b::get_corner_count);
	ClassDB::bind_method(D_METHOD("set_corner_tire", "index", "tire"), &VehicleBodyT2b::set_corner_tire);
	ClassDB::bind_method(D_METHOD("get_corner_tire", "index"), &VehicleBodyT2b::get_corner_tire);
}

float VehicleBodyT2b::get_yaw() const { return m_yaw; }
float VehicleBodyT2b::get_yaw_rate() const { return m_yaw_rate; }
float VehicleBodyT2b::get_speed() const { return m_velocity.length(); }
Vector3 VehicleBodyT2b::get_velocity() const { return m_velocity; }
float VehicleBodyT2b::get_heave() const { return m_heave; }
float VehicleBodyT2b::get_heave_velocity() const { return m_heave_velocity; }
float VehicleBodyT2b::get_pitch() const { return m_pitch; }
float VehicleBodyT2b::get_pitch_rate() const { return m_pitch_rate; }
float VehicleBodyT2b::get_roll() const { return m_roll; }
float VehicleBodyT2b::get_roll_rate() const { return m_roll_rate; }

void VehicleBodyT2b::reset() {
	VehicleBody::reset();
	m_yaw = 0.0f;
	m_yaw_rate = 0.0f;
	m_heave = 0.0f;
	m_heave_velocity = 0.0f;
	m_pitch = 0.0f;
	m_pitch_rate = 0.0f;
	m_roll = 0.0f;
	m_roll_rate = 0.0f;
}

float VehicleBodyT2b::get_corner_compression(int p_index) const {
	if (p_index < 0 || p_index > 3) return 0.0f;
	float x, z;
	get_corner_position(p_index, m_cg_to_front, m_cg_to_rear, m_track_width, x, z);
	const float compression = -m_heave - m_pitch * x + m_roll * z;
	return compression;  // meters — matches T2c/T3 so CarVisual or whatever we'll have in future is consistent
}

float VehicleBodyT2b::get_corner_load(int p_index) const {
	if (p_index < 0 || p_index > 3) return 0.0f;

	const CornerConfig *cfg = nullptr;
	switch (p_index) {
		case 0: cfg = &m_front_left; break;
		case 1: cfg = &m_front_right; break;
		case 2: cfg = &m_rear_left; break;
		default: cfg = &m_rear_right; break;
	}

	float x, z;
	get_corner_position(p_index, m_cg_to_front, m_cg_to_rear, m_track_width, x, z);

	const float total_weight = m_mass * GRAVITY;
	const float static_front = total_weight * (m_cg_to_rear / m_wheel_base) * 0.5f;
	const float static_rear = total_weight * (m_cg_to_front / m_wheel_base) * 0.5f;
	const float static_load = (p_index < 2) ? static_front : static_rear;

	const float compression = -m_heave - m_pitch * x + m_roll * z;
	const float corner_vel = m_heave_velocity + m_pitch_rate * x - m_roll_rate * z;
	const float spring_f = cfg->spring_rate * compression;
	const float damper_f = (corner_vel > 0.0f)
			? -cfg->damper_rebound * corner_vel
			: -cfg->damper_bump * corner_vel;

	float load = static_load + spring_f + damper_f;
	return load < 0.0f ? 0.0f : load;
}
void VehicleBodyT2b::step(double p_delta) {
	const float dt = (float)p_delta;
	if (dt <= 0.0f) return;

	for (int i = 0; i < 4; i++) {
		if (!m_tires[i].is_valid()) return;
	}

	// --- 1. World velocity -> body frame ---
	// Matches Godot's quaternion convention (T2c).
	const float cy_b = std::cos(m_yaw);
	const float sy_b = std::sin(m_yaw);
	const float vx_body = cy_b * m_velocity.x - sy_b * m_velocity.z;
	const float vz_body = sy_b * m_velocity.x + cy_b * m_velocity.z;

	// --- 2. Steering ---
	const float steer_angle = m_steer_input * m_max_steer_angle;

	// --- 3. Corner geometry ---
	float x_pos[4];
	float z_pos[4];
	for (int i = 0; i < 4; i++) {
		get_corner_position(i, m_cg_to_front, m_cg_to_rear, m_track_width,
				x_pos[i], z_pos[i]);
	}

	CornerConfig *configs[4] = { &m_front_left, &m_front_right, &m_rear_left, &m_rear_right };

	// --- 4. Static loads ---
	const float total_weight = m_mass * GRAVITY;
	const float static_front_each = total_weight * (m_cg_to_rear / m_wheel_base) * 0.5f;
	const float static_rear_each = total_weight * (m_cg_to_front / m_wheel_base) * 0.5f;

	// --- 5. Per-corner suspension ---
	float compression[4];
	float corner_vel[4];
	float spring_force[4];
	float damper_force[4];
	float corner_load[4];

	for (int i = 0; i < 4; i++) {
		compression[i] = -m_heave - m_pitch * x_pos[i] + m_roll * z_pos[i];
		corner_vel[i] = m_heave_velocity + m_pitch_rate * x_pos[i] - m_roll_rate * z_pos[i];

		spring_force[i] = configs[i]->spring_rate * compression[i];

		if (corner_vel[i] > 0.0f) {
			damper_force[i] = -configs[i]->damper_rebound * corner_vel[i];
		} else {
			damper_force[i] = -configs[i]->damper_bump * corner_vel[i];
		}

		const float static_load = (i < 2) ? static_front_each : static_rear_each;
		corner_load[i] = static_load + spring_force[i] + damper_force[i];
		if (corner_load[i] < 0.0f) corner_load[i] = 0.0f;
	}

	// --- 6. Tires ---
	float total_Fx_body = 0.0f;
	float total_Fz_body = 0.0f;
	float M_yaw = 0.0f;
	WheelOutput tire_out[4];

// Drive split. 0 = AWD (50/50), 1 = RWD (0/100), 2 = FWD (100/0).
// m_drive_layout is a base-class property; it's been ignored by the tier
// since T1. Fixed here so per-layout handling matches the property semantics.
float drive_front_frac, drive_rear_frac;
switch (m_drive_layout) {
    case 1: drive_front_frac = 0.0f; drive_rear_frac = 1.0f; break;  // RWD
    case 2: drive_front_frac = 1.0f; drive_rear_frac = 0.0f; break;  // FWD
    default: drive_front_frac = 0.5f; drive_rear_frac = 0.5f; break; // AWD
}

// Per-wheel drive: split axle fraction across its two wheels.
float drive_per_wheel[4];
drive_per_wheel[0] = m_throttle * m_max_engine_torque * drive_front_frac * 0.5f; // FL
drive_per_wheel[1] = m_throttle * m_max_engine_torque * drive_front_frac * 0.5f; // FR
drive_per_wheel[2] = m_throttle * m_max_engine_torque * drive_rear_frac  * 0.5f; // RL
drive_per_wheel[3] = m_throttle * m_max_engine_torque * drive_rear_frac  * 0.5f; // RR

// Per-wheel brake. m_brake_bias = fraction to FRONT axle (0.7 = 70% front).
const float brake_front_per_wheel = m_brake_input * m_max_brake_torque * m_brake_bias        * 0.5f;
const float brake_rear_per_wheel  = m_brake_input * m_max_brake_torque * (1.0f - m_brake_bias) * 0.5f;

float brake_per_wheel[4];
brake_per_wheel[0] = brake_front_per_wheel; // FL
brake_per_wheel[1] = brake_front_per_wheel; // FR
brake_per_wheel[2] = brake_rear_per_wheel;  // RL
brake_per_wheel[3] = brake_rear_per_wheel;  // RR

for (int i = 0; i < 4; i++) {
    const float corner_steer = (i < 2) ? steer_angle : 0.0f;

    // Full contact-patch velocity accounting for body rotation rates.
    // r = (x_pos, -cg_height, z_pos); ω = (roll, yaw, pitch) about (X, Y, Z).
    // vx = vx_body + yaw_rate·z + pitch_rate·h
    // vz = vz_body − yaw_rate·x − roll_rate·h
    const float vx_corner = vx_body + m_yaw_rate * z_pos[i] + m_pitch_rate * m_cg_height;
    const float vz_corner = vz_body - m_yaw_rate * x_pos[i] - m_roll_rate * m_cg_height;

    WheelInput in;
    in.dt = dt;
    in.steer_angle = corner_steer;
    in.angular_velocity = m_omega[i];
    in.torque = drive_per_wheel[i];
    in.brake_torque = brake_per_wheel[i];
    in.vertical_load = corner_load[i];
    in.friction_coefficient = m_base_friction;    
    in.wheel_radius = m_wheel_radius;
    in.velocity_longitudinal = vx_corner;
    in.velocity_lateral = vz_corner;

    const WheelOutput out = m_tires[i]->step(in);
	
    tire_out[i] = out;
    m_wheel_outputs[i] = out;

    const float cs = std::cos(corner_steer);
    const float ss = std::sin(corner_steer);
    const float Fx_body_i = out.force_x * cs - out.force_y * ss;
    const float Fz_body_i = out.force_x * ss + out.force_y * cs;

    total_Fx_body += Fx_body_i;
    total_Fz_body += Fz_body_i;
    // My = rz·Fx − rx·Fz. Previously only the −rx·Fz term was present 
    M_yaw += z_pos[i] * Fx_body_i - x_pos[i] * Fz_body_i;
}	

	// --- 7. Body forces -> world ---
	const float cy_w = std::cos(m_yaw);
	const float sy_w = std::sin(m_yaw);
	const float fx_world = cy_w * total_Fx_body + sy_w * total_Fz_body;
	const float fz_world = -sy_w * total_Fx_body + cy_w * total_Fz_body;

	// --- 8. Moments ---
	float M_pitch = 0.0f;
	for (int i = 0; i < 4; i++) {
		const float F_up = spring_force[i] + damper_force[i];
		M_pitch += F_up * x_pos[i];
	}
	M_pitch += total_Fx_body * m_cg_height;

	float M_roll = 0.0f;
	for (int i = 0; i < 4; i++) {
		const float F_up = spring_force[i] + damper_force[i];
		M_roll -= F_up * z_pos[i];
	}
	M_roll += -m_cg_height * total_Fz_body;

	// --- 9. Resistance (base) ---
	apply_resistance(dt);

	// --- 10. Linear ---
   m_velocity.x += (fx_world / m_mass) * dt;
   m_velocity.z += (fz_world / m_mass) * dt;

   // Post-integration low-speed snap (same rationale as T2c).
   if (m_throttle < 0.01f && m_velocity.length_squared() < 0.09f) {
    m_velocity.x = 0.0f;
    m_velocity.z = 0.0f;
    for (int i = 0; i < 4; i++) {
        m_omega[i] = 0.0f;
    }
    m_yaw_rate = 0.0f;
    }

	// --- 11. Yaw ---
	const float yaw_inertia = m_yaw_inertia;
	const float linear_speed = m_velocity.length();
	const float damping_scale = 1.0f + 15.0f / (1.0f + linear_speed);
	const float yaw_damping = -m_yaw_rate * 200.0f * damping_scale;
	const float yaw_accel = (M_yaw + yaw_damping) / yaw_inertia;
	m_yaw_rate += yaw_accel * dt;
	m_yaw += m_yaw_rate * dt;
	if (m_yaw_rate > 20.0f) m_yaw_rate = 20.0f;
	if (m_yaw_rate < -20.0f) m_yaw_rate = -20.0f;
	if (m_velocity.length() < 1.0f) m_yaw_rate = 0.0f;

	// --- 12. Heave ---
	float heave_force = 0.0f;
	for (int i = 0; i < 4; i++) {
		heave_force += spring_force[i] + damper_force[i];
	}
	m_heave_velocity += (heave_force / m_mass) * dt;
	m_heave += m_heave_velocity * dt;

	// --- 13. Pitch ---
	const float pitch_accel = M_pitch / m_pitch_inertia;
	m_pitch_rate += pitch_accel * dt;
	m_pitch += m_pitch_rate * dt;
	if (m_pitch > 0.44f) m_pitch = 0.44f;
	if (m_pitch < -0.44f) m_pitch = -0.44f;

	// --- 14. Roll ---
	const float roll_accel = M_roll / m_roll_inertia;
	m_roll_rate += roll_accel * dt;
	m_roll += m_roll_rate * dt;
	if (m_roll > 0.35f) m_roll = 0.35f;
	if (m_roll < -0.35f) m_roll = -0.35f;

	// --- 15. Position ---
		m_position.x += m_velocity.x * dt;
	m_position.z += m_velocity.z * dt;

	// --- 16. Wheel spin (base) ---
	for (int i = 0; i < 4; i++) {
    integrate_wheel_spin(i, tire_out[i].force_x, drive_per_wheel[i],
            brake_per_wheel[i], dt, 1.0f);
  }
}

//
// Tire selection
//
void VehicleBodyT2b::set_corner_tire(int p_index, const Ref<TireModel> &p_tire) {
	if (p_index >= 0 && p_index < 4) {
		m_tires[p_index] = p_tire;
	} else {
		ERR_PRINT("VehicleBodyT2b::set_corner_tire: index out of range (0-3)");
	}
}

Ref<TireModel> VehicleBodyT2b::get_corner_tire(int p_index) const {
	if (p_index >= 0 && p_index < 4) return m_tires[p_index];
	return Ref<TireModel>();
}