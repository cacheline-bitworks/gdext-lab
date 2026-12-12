#include "vehicle_body_t2b.h"

#include <array>
#include <cmath>
#include <algorithm>
#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/classes/physics_direct_space_state3d.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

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
	// 1. Instantiate and setup the Chassis Collider (Use Simple Mode for AI)
	m_chassis_collider.instantiate();
	Vector3 half_extents((m_wheel_base + 0.6f) * 0.5f, 0.4f, (m_track_width + 0.2f) * 0.5f);
	Vector3 box_offset((m_cg_to_front - m_cg_to_rear) * 0.5f, -0.1f, 0.0f);
	m_chassis_collider->setup_simple(half_extents, box_offset);

	// 2. Default tires: V2 at all four corners.
	for (int i = 0; i < 4; i++) {
		Ref<TireModelV2> v2;
		v2.instantiate();
		m_tires[i] = v2;
	}

	// 3. Raycast probes
	for (int i = 0; i < 4; i++) {
		m_ray_queries[i].instantiate();
		m_ray_queries[i]->set_collision_mask(0xFFFFFFFF); // Hit everything
		m_ray_queries[i]->set_collide_with_bodies(true);
		m_ray_queries[i]->set_collide_with_areas(false);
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
	
	ClassDB::bind_method(D_METHOD("set_chassis_box_extents", "extents"), &VehicleBodyT2b::set_chassis_box_extents);
	ClassDB::bind_method(D_METHOD("get_chassis_box_extents"), &VehicleBodyT2b::get_chassis_box_extents);
	ClassDB::bind_method(D_METHOD("set_chassis_box_offset", "offset"), &VehicleBodyT2b::set_chassis_box_offset);
	ClassDB::bind_method(D_METHOD("get_chassis_box_offset"), &VehicleBodyT2b::get_chassis_box_offset);
	ClassDB::bind_method(D_METHOD("get_dbg_ray_count"), &VehicleBodyT2b::get_dbg_ray_count);
	ClassDB::bind_method(D_METHOD("get_dbg_ray_start", "index"), &VehicleBodyT2b::get_dbg_ray_start);
	ClassDB::bind_method(D_METHOD("get_dbg_ray_end", "index"), &VehicleBodyT2b::get_dbg_ray_end);
	ClassDB::bind_method(D_METHOD("get_dbg_ray_hit", "index"), &VehicleBodyT2b::get_dbg_ray_hit);
	ClassDB::bind_method(D_METHOD("get_dbg_ray_normal", "index"), &VehicleBodyT2b::get_dbg_ray_normal);
	ClassDB::bind_method(D_METHOD("get_dbg_ray_found", "index"), &VehicleBodyT2b::get_dbg_ray_found);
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

	for (int i = 0; i < 4; i++) {
		m_contact_normal[i] = Vector3(0, 1, 0);
		m_prev_comp_state[i] = 0.0f;
		m_corner_loads[i] = 0.0f;
		m_prev_susp_force[i] = 0.0f;
		m_smoothed_normal[i] = Vector3(0, 1, 0);
		// No pre-charge. Car starts at full extension (comp = 0) and
		// settles to natural equilibrium inside the travel range.
		// Pre-charge forced equilibrium to the clamp boundary, which
		// was unstable — see the matching removal in step().
		m_comp_state[i] = 0.0f;
	}
	m_velocity.y = 0.0f;
}

float VehicleBodyT2b::get_corner_compression(int p_index) const {
	if (p_index < 0 || p_index > 3) return 0.0f;
	return m_comp_state[p_index]; // Return the actual raycast compression!
}

float VehicleBodyT2b::get_corner_load(int p_index) const {
	if (p_index < 0 || p_index > 3) return 0.0f;
	return m_corner_loads[p_index]; // Return the actual calculated load
}
void VehicleBodyT2b::step(double p_delta) {
	const float dt = (float)p_delta;
	if (dt <= 0.0f) return;

	// -- Build temporary quaternion/angular velocity for collision ---
	// T2b uses scalar Euler angles. The collider needs a Quaternion and Vector3.
		// Pitch about Z (lateral), roll about X (longitudinal) — matches the
	// velocity and moment formulas further down.
	Basis car_basis = Basis(Vector3(0, 1, 0), m_yaw)
	                * Basis(Vector3(0, 0, 1), m_pitch)
	                * Basis(Vector3(1, 0, 0), m_roll);
	Quaternion car_quat = car_basis.get_rotation_quaternion();
	Vector3 omega_world = car_basis.xform(Vector3(m_roll_rate, m_yaw_rate, m_pitch_rate));

	// --- Chassis Collision Query --
	m_chassis_collider->query_world(m_space_rid, m_chassis_rid, m_position, car_quat, m_velocity, dt, m_frame_contacts);

	for (int i = 0; i < 4; i++) {
		if (!m_tires[i].is_valid()) return;
	}
     	// --- Drivetrain Step --
	std::array<float, 4> wheel_rpms;
	for (int i = 0; i < 4; i++) {
		wheel_rpms[i] = m_omega[i] * RPM_PER_RAD_S;
	}
	const DrivetrainResult dr = m_drivetrain->step(wheel_rpms, m_throttle, dt);
	// --- 1. World velocity -> body frame --
	// Matches Godot's quaternion convention (T2c).
	const float cy_b = std::cos(m_yaw);
	const float sy_b = std::sin(m_yaw);
	const float vx_body = cy_b * m_velocity.x - sy_b * m_velocity.z;
	const float vz_body = sy_b * m_velocity.x + cy_b * m_velocity.z;

	// --- 2. Steering --
	const float steer_angle = m_steer_input * m_max_steer_angle;

	// --- 3. Corner geometry --
	float x_pos[4];
	float z_pos[4];
	for (int i = 0; i < 4; i++) {
		get_corner_position(i, m_cg_to_front, m_cg_to_rear, m_track_width,
				x_pos[i], z_pos[i]);
	}

	CornerConfig *configs[4] = { &m_front_left, &m_front_right, &m_rear_left, &m_rear_right };

	const Vector3 down_dir = car_basis.xform(Vector3(0, -1, 0));
	const Vector3 omega_world_pre = car_basis.xform(Vector3(m_roll_rate, m_yaw_rate, m_pitch_rate));

	// --- 4. Static loads + mass-scaled spring/damper constants --
	const float total_weight = m_mass * GRAVITY;
	const float static_front_each = total_weight * (m_cg_to_rear / m_wheel_base) * 0.5f;
	const float static_rear_each = total_weight * (m_cg_to_front / m_wheel_base) * 0.5f;

	// Mass scaling. Without it, a 5000 kg bus on a 35000 N/m spring
	// cannot support its own weight — equilibrium comp = 0.35 m
	// > travel 0.3 m — and it sinks to the chassis collider and cannot
	// drive. Scaling k and c by mass/800 makes equilibrium compression
	// and natural frequency mass-invariant: same spring/damper
	// constants work for F1, sedans, and buses.
	const float spring_scale = m_mass / 800.0f;
	const float damper_scale = m_mass / 800.0f;

	// Rest regime. Below walking pace with no throttle and no brake,
	// fade tire force to zero. Without this, residual pitch/roll rates
	// (from suspension oscillation, dampers fighting equilibrium) inject
	// phantom contact-patch velocities via omega × r. The tire model then
	// computes nonzero slip at what should be a stationary car, producing
	// force that re-excites the oscillation — a self-sustaining idle buzz.
	// Rest regime breaks the loop. Matches T2c's logic so both tiers
	// feel consistent.
	const float h_speed = std::sqrt(m_velocity.x * m_velocity.x + m_velocity.z * m_velocity.z);
	const bool coasting = (m_throttle < 0.01f && (m_brake_input < 0.01f || h_speed < 0.1f));
	const float rest_blend = coasting ? Math::clamp(h_speed / 1.4f, 0.0f, 1.0f) : 1.0f;

	
    // --- 5. Per-corner suspension (Pure Raycast) --
	float compression[4];
	float corner_vel[4];
	float spring_force[4];
	float damper_force[4];
	float corner_load[4];
	
	// Store contact points for the tire loop
	bool wc_hit[4] = {false, false, false, false};
	Vector3 wc_pos[4];

			for (int i = 0; i < 4; i++) {
		// THE H-ARCHITECTURE MOUNT
		// x_pos and z_pos define the 4 corners of the H. 
		// m_suspension_mounts[i].y is the exact ride height from C#.
		// H-Architecture mount
		const Vector3 local_mount = Vector3(x_pos[i], m_suspension_mounts[i].y, z_pos[i]);
		const Vector3 mount_world = m_position + car_basis.xform(local_mount);

		// ALWAYS CAST WORLD DOWN. This prevents rays from scattering when the car pitches on ramps.
		// 
		Vector3 world_down = Vector3(0, -1, 0);
		const Vector3 cast_origin = mount_world - world_down * 2.0f; // 2m above
		const Vector3 ray_end = mount_world + world_down * (m_wheel_radius + m_suspension_travel + 1.5f);
        
        //

		m_ray_queries[i]->set_from(cast_origin);
		m_ray_queries[i]->set_to(ray_end);

		bool hit = false;
		Vector3 hit_pos = mount_world;
		Vector3 hit_normal = Vector3(0, 1, 0);
		float raw_comp = 0.0f;

		if (m_space_rid.is_valid()) {
			TypedArray<RID> exclude;
			if (m_chassis_rid.is_valid()) exclude.append(m_chassis_rid);
			m_ray_queries[i]->set_exclude(exclude);

			const Dictionary result = PhysicsServer3D::get_singleton()
					->space_get_direct_state(m_space_rid)
					->intersect_ray(m_ray_queries[i]);

			if (result.size() > 0) {
				const Vector3 hp = result["position"];
				const Vector3 hn = ((Vector3)result["normal"]).normalized();
							if (hn.dot(Vector3(0, 1, 0)) >= 0.5736f) {
					hit = true;
					hit_pos = hp;
					hit_normal = hn;
					
					// Pure vertical distance from the mount to the ground.
					const float vertical_dist = mount_world.y - hit_pos.y;
					raw_comp = (m_wheel_radius + m_suspension_travel) - vertical_dist;
				}	
			}
		}

		m_dbg_ray_start[i] = cast_origin;
		m_dbg_ray_end[i] = hit ? hit_pos : ray_end;
		m_dbg_ray_found[i] = hit;

		wc_hit[i] = hit;
		wc_pos[i] = hit_pos;

		if (hit) {
			compression[i] = CLAMP(raw_comp, 0.0f, m_suspension_travel);
			m_comp_state[i] = compression[i];

			// TRUE CONTACT requires the wheel to actually be compressed,
			// not just that the ray hit some surface below. A wheel
			// hovering 0.4 m above the ground still gets hit=true from a
			// 4.2 m ray — but its compression is 0 and it should not fire
			// spring OR damper. Without this check, curbs, ramp lips, and
			// multi-collider seams produced phantom damper forces from
			// the raw cast velocity while the wheel was airborne.
			const bool touching = (compression[i] > 0.0f);

			if (touching) {
				// Smooth the contact normal at 120°/s. Ramp lips, curb
				// edges, and multi-collider seams can flip the raw normal
				// 30° in one frame, injecting a torque impulse the
				// chassis can't absorb. The slerp spreads that over
				// several frames — "stable mounting points" feeling.
				const float max_step = Math::deg_to_rad(120.0f) * dt;
				const float ang = m_smoothed_normal[i].angle_to(hit_normal);
				m_smoothed_normal[i] = (ang <= max_step || ang < 1e-5f)
						? hit_normal
						: m_smoothed_normal[i].slerp(hit_normal, max_step / ang).normalized();
				m_contact_normal[i] = m_smoothed_normal[i];

				const float k_scaled = configs[i]->spring_rate * spring_scale;
				const float static_load = (i < 2) ? static_front_each : static_rear_each;

				const Vector3 r = car_basis.xform(local_mount);
				const Vector3 corner_vel_world = m_velocity + omega_world_pre.cross(r);

				// Pure vertical velocity. Positive = compressing.
				corner_vel[i] = -corner_vel_world.y;

				spring_force[i] = k_scaled * compression[i];

				// Smooth damper blow-off
				const float c_coef = (corner_vel[i] > 0.0f)
						? configs[i]->damper_bump * damper_scale
						: configs[i]->damper_rebound * damper_scale;
				const float max_damper_force = static_load * 6.0f;

				damper_force[i] = max_damper_force * std::tanh((c_coef * corner_vel[i]) / max_damper_force);

				// Slew limit: bounds the per-frame force change to 3×
				// static per 60 Hz tick (scaled by dt for other rates).
				// THE phantom-force fix. At idle, compression measurement
				// noise (±1 mm) produces damper velocity noise (from
				// omega × r), which produced force spikes every frame.
				// With this limit, dF/dt is bounded so no single-frame
				// cast artifact can shove the chassis. On landings, force
				// ramps over 2-3 frames instead of spiking — no rebound.
				const float raw_total = spring_force[i] + damper_force[i];
				const float slew = 3.0f * static_load * 60.0f * dt;
				const float clamped_total = Math::clamp(raw_total,
						m_prev_susp_force[i] - slew,
						m_prev_susp_force[i] + slew);
				m_prev_susp_force[i] = clamped_total;

				// Scale spring and damper proportionally to hit the slew-
				// limited total. Preserves the spring/damper split for
				// diagnostics; applied force matches the limit exactly.
				if (raw_total != 0.0f) {
					const float scale = clamped_total / raw_total;
					spring_force[i] *= scale;
					damper_force[i] *= scale;
				} else {
					spring_force[i] = 0.0f;
					damper_force[i] = 0.0f;
				}

				corner_load[i] = std::max(0.0f, clamped_total);
			} else {
				// Ray hit a surface but wheel is above it — not contact.
				corner_vel[i] = 0.0f;
				spring_force[i] = 0.0f;
				damper_force[i] = 0.0f;
				corner_load[i] = 0.0f;
				m_contact_normal[i] = Vector3(0, 1, 0); // Or 0,0,0 if airborne
				m_prev_susp_force[i] = 0.0f;
			}
		} else {
			// Ray missed entirely — definitely airborne.
			compression[i] = 0.0f;
			m_comp_state[i] = 0.0f;
			corner_vel[i] = 0.0f;
			spring_force[i] = 0.0f;
			damper_force[i] = 0.0f;
			corner_load[i] = 0.0f;
			m_contact_normal[i] = Vector3(0, 1, 0); // Or 0,0,0 if airborne
			m_prev_susp_force[i] = 0.0f;
			m_smoothed_normal[i] = car_basis.xform(Vector3(0, 1, 0));
		}
		
		m_corner_loads[i] = corner_load[i];
	}	


	// --- 6. Tires --
	float total_Fx_body = 0.0f;
	float total_Fz_body = 0.0f;
	float M_yaw = 0.0f;
	WheelOutput tire_out[4];

// Drive comes directly from the drivetrain
float drive_per_wheel[4];
for (int i = 0; i < 4; i++) {
    drive_per_wheel[i] = dr.wheel_torque[i];
}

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

    // TRUE CONTACT VELOCITY: Calculate the actual 3D velocity at the point 
    // where the tire touches the ground. This prevents suspension bounce 
    // from injecting fake slip ratios.
    float vx_corner = vx_body;
    float vz_corner = vz_body;
    
    if (wc_hit[i] && corner_load[i] > 0.0f) {
        // Only use the contact velocity if the wheel is actually touching.
        // If it's hovering, use body velocity.
        const Vector3 r_contact = wc_pos[i] - m_position;
        const Vector3 contact_vel_world = m_velocity + omega_world_pre.cross(r_contact);
        const Vector3 contact_vel_body = car_basis.inverse().xform(contact_vel_world);
        vx_corner = contact_vel_body.x;
        vz_corner = contact_vel_body.z;
    }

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

    // Rest regime: skip tire step when coasting at low speed. See
    // rest_blend comment above the suspension loop. Without this the
    // tire model sees phantom velocity at idle and produces self-
    // sustaining slip oscillation.
    WheelOutput out;
    if (rest_blend < 0.02f) {
        out = WheelOutput();
    } else {
        out = m_tires[i]->step(in);
    }
	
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

	// --- 7. Body forces -> world --
	const float cy_w = std::cos(m_yaw);
	const float sy_w = std::sin(m_yaw);
	const float fx_world = cy_w * total_Fx_body + sy_w * total_Fz_body;
	const float fz_world = -sy_w * total_Fx_body + cy_w * total_Fz_body;

	float M_pitch = 0.0f;
	float M_roll = 0.0f;

	for (int i = 0; i < 4; i++) {
		const float F_up = spring_force[i] + damper_force[i];
		
		M_pitch += F_up * x_pos[i];
		M_roll -= F_up * z_pos[i];
	}
	M_pitch += total_Fx_body * m_cg_height;
	M_roll += -m_cg_height * total_Fz_body;

	// --- Collision Resolution --
	if (!m_frame_contacts.empty()) {
		Vector3 vel = m_velocity;
		Vector3 ang_vel = omega_world;
		
		m_chassis_collider->resolve_contacts(
			m_frame_contacts, vel, ang_vel,
			m_position, car_quat, m_mass,
			Vector3(1.0f/m_roll_inertia, 1.0f/m_yaw_inertia, 1.0f/m_pitch_inertia),
			0.4f
		);
		
		m_velocity = vel;
		// Convert the resolved angular velocity back to T2b's scalar rates
			Vector3 local_rates = car_basis.inverse().xform(ang_vel);
	    m_roll_rate  = local_rates.x;
	    m_yaw_rate   = local_rates.y;
	    m_pitch_rate = local_rates.z;

		// Position correction (once per frame)
		m_chassis_collider->apply_positional_correction(
			m_frame_contacts, m_position, car_quat, m_mass,
			Vector3(1.0f/m_roll_inertia, 1.0f/m_yaw_inertia, 1.0f/m_pitch_inertia),
			dt, 0.2f, 0.01f, 0.05f
		);
	}

	// --- 9. Resistance (base) --
	apply_resistance(dt);

	// --- 10. Linear --
   // Pure tire forces drive the car.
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

	// --- 11. Yaw --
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

	// --- 12. Heave (Real Vertical Physics) --
	float heave_force = -m_mass * GRAVITY;
	for (int i = 0; i < 4; i++) {
		heave_force += spring_force[i] + damper_force[i];
	}
	
	// Apply force to the Y velocity
	m_velocity.y += (heave_force / m_mass) * dt;

	// Keep these in sync for the HUD/compatibility, but the real movement is m_velocity.y
	m_heave_velocity = m_velocity.y;
	m_heave = m_position.y;

	// --- 13. Pitch --
	const float pitch_accel = M_pitch / m_pitch_inertia;
	m_pitch_rate += pitch_accel * dt;
	m_pitch += m_pitch_rate * dt;
	// Clamp pitch AND zero the rate in the clamped direction. Without
	// zeroing the rate, the clamp silently discards the position but the
	// rate keeps accumulating — the car then sticks at the clamp limit
	// while the physics engine believes it is still rotating.some log showed
	// pitch frozen at -0.44 for over a second while everything else was
	// settling. Classic Euler-angle clamp-vs-rate desync.
	if (m_pitch > 0.44f) {
			m_pitch = 0.44f;
		if (m_pitch_rate > 0.0f) m_pitch_rate = 0.0f;
	}
	if (m_pitch < -0.44f) {
		m_pitch = -0.44f;
		if (m_pitch_rate < 0.0f) m_pitch_rate = 0.0f;
	}

	// --- 14. Roll --
	const float roll_accel = M_roll / m_roll_inertia;
	m_roll_rate += roll_accel * dt;
	m_roll += m_roll_rate * dt;
	// Same clamp-vs-rate desync fix as pitch — see comment there.
	if (m_roll > 0.35f) {
		m_roll = 0.35f;
		if (m_roll_rate > 0.0f) m_roll_rate = 0.0f;
	}
	if (m_roll < -0.35f) {
		m_roll = -0.35f;
		if (m_roll_rate < 0.0f) m_roll_rate = 0.0f;
	}

	// --- 15. Position --
	m_position.x += m_velocity.x * dt;
	m_position.z += m_velocity.z * dt;
	m_position.y += m_velocity.y * dt; // 
	

	// --- 16. Wheel spin (base) --
	for (int i = 0; i < 4; i++) {
		integrate_wheel_spin(i, tire_out[i].force_x, drive_per_wheel[i],
				brake_per_wheel[i], dt, 1.0f);
	}

	// --- 17. Safety Net (Fall through map rescue) --
	if (m_position.y < -10.0f) {
		m_position.y = m_wheel_radius + 2.0f; // Snap to safe height
		m_velocity = Vector3(0.0f, 0.0f, 0.0f);
		m_yaw = 0.0f;
		m_yaw_rate = 0.0f;
		m_pitch = 0.0f;
		m_pitch_rate = 0.0f;
		m_roll = 0.0f;
		m_roll_rate = 0.0f;
		m_heave = 0.0f;
		m_heave_velocity = 0.0f;
		for (int i = 0; i < 4; i++) {
			m_omega[i] = 0.0f;
		}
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