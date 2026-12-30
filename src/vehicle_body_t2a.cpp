#include "vehicle_body_t2a.h"

#include <cmath>
#include <cstdio>
#include <godot_cpp/core/math.hpp>
#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/classes/physics_direct_space_state3d.hpp>

namespace {
constexpr float GRAVITY = 9.81f;
}

VehicleBodyT2a::VehicleBodyT2a() {
	// Default tires: V2 (load sensitivity + combined slip).
	Ref<TireModelV2> front_v2;
	front_v2.instantiate();
	m_front_tire = front_v2;

	Ref<TireModelV2> rear_v2;
	rear_v2.instantiate();
	m_rear_tire = rear_v2;

	// Chassis box. 0.12 m half-height, bottom at CG − 0.17 — clears the
	// ground through brake dive without firing every tick.
	m_chassis_collider.instantiate();
	Vector3 half_extents((m_wheel_base * 0.4f), 0.12f, (m_track_width * 0.35f));
	Vector3 box_offset((m_cg_to_front - m_cg_to_rear) * 0.5f, -0.05f, 0.0f);
	m_chassis_collider->setup_simple(half_extents, box_offset);

	// Initialize ray queries. Mask 1|2 = track + ramps (matches T2c).
	for (int i = 0; i < 2; i++) {
		m_ray_queries[i].instantiate();
		m_ray_queries[i]->set_collision_mask(1 | 2);
		m_ray_queries[i]->set_collide_with_bodies(true);
		m_ray_queries[i]->set_collide_with_areas(false);
	}

	// Initialize CG height so the car starts at zero compression, not
	// underground. Matches T2c: radius + travel - mount.y puts the wheel
	// bottom on the ground at zero compression; gravity then settles the
	// car to static equilibrium inside the travel range. Without this the
	// first tick reports max compression → ~4 G upward launch, car jumps
	// ~3 m on spawn.
	m_position.y = m_wheel_radius + m_suspension_travel - m_suspension_mounts[0].y;
}

void VehicleBodyT2a::_bind_methods() {
	ClassDB::bind_method(D_METHOD("get_yaw"), &VehicleBodyT2a::get_yaw);
	ClassDB::bind_method(D_METHOD("get_yaw_rate"), &VehicleBodyT2a::get_yaw_rate);
	ClassDB::bind_method(D_METHOD("get_speed"), &VehicleBodyT2a::get_speed);
	ClassDB::bind_method(D_METHOD("get_velocity"), &VehicleBodyT2a::get_velocity);

	ClassDB::bind_method(D_METHOD("get_heave"), &VehicleBodyT2a::get_heave);
	ClassDB::bind_method(D_METHOD("get_heave_velocity"), &VehicleBodyT2a::get_heave_velocity);
	ClassDB::bind_method(D_METHOD("get_pitch"), &VehicleBodyT2a::get_pitch);
	ClassDB::bind_method(D_METHOD("get_pitch_rate"), &VehicleBodyT2a::get_pitch_rate);

	ClassDB::bind_method(D_METHOD("get_front_compression"), &VehicleBodyT2a::get_front_compression);
	ClassDB::bind_method(D_METHOD("get_rear_compression"), &VehicleBodyT2a::get_rear_compression);
	//
	// Bind corner-indexed accessor. Without this, CarVisual's
	// HasMethod("get_corner_compression") check fails, wheel pivots
	// never shift, and the entire heave/pitch subsystem is invisible
	// — T2a looks like T1 even though suspension values are being
	// computed every frame. T2b/T2c both bind this; T2a missed it.
	ClassDB::bind_method(D_METHOD("get_corner_compression", "index"), &VehicleBodyT2a::get_corner_compression);
	ClassDB::bind_method(D_METHOD("get_front_load"), &VehicleBodyT2a::get_front_load);
	ClassDB::bind_method(D_METHOD("get_rear_load"), &VehicleBodyT2a::get_rear_load);
	ClassDB::bind_method(D_METHOD("get_steer_angle_for_corner", "index"), &VehicleBodyT2a::get_steer_angle_for_corner);

	ClassDB::bind_method(D_METHOD("get_corner_count"), &VehicleBodyT2a::get_corner_count);
	ClassDB::bind_method(D_METHOD("set_corner_tire", "index", "tire"), &VehicleBodyT2a::set_corner_tire);
	ClassDB::bind_method(D_METHOD("get_corner_tire", "index"), &VehicleBodyT2a::get_corner_tire);
	
	ClassDB::bind_method(D_METHOD("set_chassis_box_extents", "extents"), &VehicleBodyT2a::set_chassis_box_extents);
	ClassDB::bind_method(D_METHOD("get_chassis_box_extents"), &VehicleBodyT2a::get_chassis_box_extents);
	ClassDB::bind_method(D_METHOD("set_chassis_box_offset", "offset"), &VehicleBodyT2a::set_chassis_box_offset);
	ClassDB::bind_method(D_METHOD("get_chassis_box_offset"), &VehicleBodyT2a::get_chassis_box_offset);
	
	ClassDB::bind_method(D_METHOD("get_dbg_ray_count"), &VehicleBodyT2a::get_dbg_ray_count);
	ClassDB::bind_method(D_METHOD("get_dbg_ray_start", "index"), &VehicleBodyT2a::get_dbg_ray_start);
	ClassDB::bind_method(D_METHOD("get_dbg_ray_end", "index"), &VehicleBodyT2a::get_dbg_ray_end);
	ClassDB::bind_method(D_METHOD("get_dbg_ray_hit", "index"), &VehicleBodyT2a::get_dbg_ray_hit);
	ClassDB::bind_method(D_METHOD("get_dbg_ray_normal", "index"), &VehicleBodyT2a::get_dbg_ray_normal);
	ClassDB::bind_method(D_METHOD("get_dbg_ray_found", "index"), &VehicleBodyT2a::get_dbg_ray_found);

	ClassDB::bind_method(D_METHOD("set_suspension_front", "spring_rate", "damper_bump", "damper_rebound"),
	&VehicleBodyT2a::set_suspension_front);
	ClassDB::bind_method(D_METHOD("set_suspension_rear", "spring_rate", "damper_bump", "damper_rebound"),
	&VehicleBodyT2a::set_suspension_rear);
	ClassDB::bind_method(D_METHOD("get_spring_rate_front"), &VehicleBodyT2a::get_spring_rate_front);
	ClassDB::bind_method(D_METHOD("get_spring_rate_rear"), &VehicleBodyT2a::get_spring_rate_rear);
	ClassDB::bind_method(D_METHOD("get_damper_bump_front"), &VehicleBodyT2a::get_damper_bump_front);
	ClassDB::bind_method(D_METHOD("get_damper_rebound_front"), &VehicleBodyT2a::get_damper_rebound_front);
	ClassDB::bind_method(D_METHOD("get_damper_bump_rear"), &VehicleBodyT2a::get_damper_bump_rear);
	ClassDB::bind_method(D_METHOD("get_damper_rebound_rear"), &VehicleBodyT2a::get_damper_rebound_rear);
}

float VehicleBodyT2a::get_yaw() const { return m_yaw; }
float VehicleBodyT2a::get_yaw_rate() const { return m_yaw_rate; }
float VehicleBodyT2a::get_speed() const { return m_velocity.length(); }
Vector3 VehicleBodyT2a::get_velocity() const { return m_velocity; }

float VehicleBodyT2a::get_heave() const { return m_heave; }
float VehicleBodyT2a::get_heave_velocity() const { return m_heave_velocity; }
float VehicleBodyT2a::get_pitch() const { return m_pitch; }
float VehicleBodyT2a::get_pitch_rate() const { return m_pitch_rate; }

void VehicleBodyT2a::set_suspension_front(float p_sr, float p_db, float p_dr) {
	if (std::isnan(p_sr) || std::isnan(p_db) || std::isnan(p_dr)) return;
	m_suspension.spring_rate_front    = p_sr > 1.0f ? p_sr : 1.0f;
	m_suspension.damper_bump_front    = p_db > 0.0f ? p_db : 0.0f;
	m_suspension.damper_rebound_front = p_dr > 0.0f ? p_dr : 0.0f;
}

void VehicleBodyT2a::set_suspension_rear(float p_sr, float p_db, float p_dr) {
	if (std::isnan(p_sr) || std::isnan(p_db) || std::isnan(p_dr)) return;
	m_suspension.spring_rate_rear    = p_sr > 1.0f ? p_sr : 1.0f;
	m_suspension.damper_bump_rear    = p_db > 0.0f ? p_db : 0.0f;
	m_suspension.damper_rebound_rear = p_dr > 0.0f ? p_dr : 0.0f;
}

void VehicleBodyT2a::reset() {
	VehicleBody::reset();
	m_yaw = 0.0f;
	m_yaw_rate = 0.0f;
	m_heave = 0.0f;
	m_heave_velocity = 0.0f;
	m_pitch = 0.0f;
	m_pitch_rate = 0.0f;
	for (int i = 0; i < 4; i++) {
		m_prev_susp_force[i] = 0.0f;
	}
	for (int i = 0; i < 2; i++) {
		m_airborne[i] = true;
	}
	// Match constructor's launch height — see T2c for full rationale.
	m_position.y = m_wheel_radius + m_suspension_travel - m_suspension_mounts[0].y;
}



void VehicleBodyT2a::step(double p_delta) {
	_record_tick();
	const float dt = (float)p_delta;
	if (dt <= 0.0f) {
		return;
	}

	// Refresh derived inertias every step (cheap; immune to setter order).
	update_derived_inertias();

	if (!m_front_tire.is_valid() || !m_rear_tire.is_valid()) {
		return;
	}
     	// --- Drivetrain Step --
	std::array<float, 4> wheel_rpms = {
		m_omega[0] * RPM_PER_RAD_S,
		m_omega[0] * RPM_PER_RAD_S,
		m_omega[1] * RPM_PER_RAD_S,
		m_omega[1] * RPM_PER_RAD_S,
	};
	const DrivetrainResult dr = m_drivetrain->step(wheel_rpms, m_throttle, dt);

	const float drivetrain_front_torque = dr.wheel_torque[0] + dr.wheel_torque[1];
	const float drivetrain_rear_torque  = dr.wheel_torque[2] + dr.wheel_torque[3];
	// --- Chassis Collision Query --
	Basis car_quat_basis = Basis(Vector3(0, 1, 0), m_yaw) * Basis(Vector3(0, 0, 1), m_pitch);
	Quaternion car_quat = car_quat_basis.get_rotation_quaternion();
	Vector3 omega_world = car_quat_basis.xform(Vector3(0, m_yaw_rate, 0)) + car_quat_basis.xform(Vector3(0, 0, m_pitch_rate));
	m_chassis_collider->query_world(m_space_rid, m_chassis_rid, m_position, car_quat, m_velocity, dt, m_frame_contacts);

	// --- 1. World velocity -> body frame --
	// Yaw-only rotation. T2a carries no roll state, so this collapses to
	// the same result as T2c's quaternion path when roll = 0. Pitch
	// doesn't rotate body-X/Z in this model's convention.
	const float cy = std::cos(m_yaw);
	const float sy = std::sin(m_yaw);
	const float vx_body = cy * m_velocity.x - sy * m_velocity.z;
	const float vz_body = sy * m_velocity.x + cy * m_velocity.z;

	// --- 2. Steering --
	const float steer_angle = m_steer_input * m_max_steer_angle;

   	// --- 3. Suspension state (Raycast) --
	Basis car_basis = Basis(Vector3(0, 1, 0), m_yaw) * Basis(Vector3(0, 0, 1), m_pitch);
	Vector3 down_dir = car_basis.xform(Vector3(0, -1, 0));

	float front_load = 0.0f;
	float rear_load = 0.0f;
	float f_front_total = 0.0f;
	float f_rear_total = 0.0f;

	const float spring_scale = m_mass / 800.0f;
	const float damper_scale = m_mass / 800.0f;

	for (int i = 0; i < 2; i++) {
		float axle_x = (i == 0) ? m_cg_to_front : -m_cg_to_rear;
		Vector3 local_mount = Vector3(axle_x, m_suspension_mounts[i].y, 0);
		Vector3 mount_world = m_position + car_basis.xform(local_mount);

		Vector3 cast_origin = mount_world - down_dir * 2.0f;
		Vector3 ray_end = mount_world + down_dir * (m_wheel_radius + m_suspension_travel + 1.5f);

		m_ray_queries[i]->set_from(cast_origin);
		m_ray_queries[i]->set_to(ray_end);

		bool hit = false;
		float raw_comp = 0.0f;
		Vector3 hit_normal = Vector3(0, 1, 0);
		Vector3 hit_pos = mount_world;

		if (m_space_rid.is_valid()) {
			TypedArray<RID> exclude;
			if (m_chassis_rid.is_valid()) exclude.append(m_chassis_rid);
			m_ray_queries[i]->set_exclude(exclude);

			Dictionary result = PhysicsServer3D::get_singleton()
					->space_get_direct_state(m_space_rid)
					->intersect_ray(m_ray_queries[i]);

			if (result.size() > 0) {
				Vector3 hp = result["position"];
				Vector3 hn = ((Vector3)result["normal"]).normalized();
				// 0.5736 = cos(55°) — accept ground and ramps, reject
				// walls. Same threshold T2c uses.
				if (hn.dot(Vector3(0, 1, 0)) >= 0.5736f) {
					hit = true;
					hit_pos = hp;
					hit_normal = hn;
					float dist_along_down = (hit_pos - mount_world).dot(down_dir);
					raw_comp = (m_wheel_radius + m_suspension_travel) - dist_along_down;
				}
			}
		}

		m_dbg_ray_start[i] = cast_origin;
		m_dbg_ray_end[i] = hit ? hit_pos : ray_end;
		m_dbg_ray_hit[i] = hit_pos;
		m_dbg_ray_normal[i] = hit_normal;
		m_dbg_ray_found[i] = hit;

		float F_total = 0.0f;
		bool touching = false;

		if (hit) {
			float comp = CLAMP(raw_comp, 0.0f, m_suspension_travel);
			m_comp_state[i] = comp;
			m_contact_normal[i] = hit_normal;
			touching = comp > 0.0f;

			Vector3 r = car_basis.xform(local_mount);
			// Corner velocity at the mount. omega_world (built at the top
			// of step) carries pitch on Z and yaw on Y — the right axes
			// for a bicycle model. Wiring pitch into the Y slot leaves
			// the damper blind to pitch, and the wheels bounce up and
			// down without ever settling.
			Vector3 corner_vel_world = m_velocity + omega_world.cross(r);
			float corner_vel = corner_vel_world.dot(down_dir);

			float k = (i == 0) ? m_suspension.spring_rate_front : m_suspension.spring_rate_rear;
			float c = (i == 0)
				? ((corner_vel > 0) ? m_suspension.damper_bump_front : m_suspension.damper_rebound_front)
				: ((corner_vel > 0) ? m_suspension.damper_bump_rear : m_suspension.damper_rebound_rear);

			float spring_f = k * spring_scale * comp;
			float static_load = m_mass * GRAVITY * ((i == 0) ? (m_cg_to_rear / m_wheel_base) : (m_cg_to_front / m_wheel_base));
			float max_damper_force = static_load * 6.0f;

			float damper_f = max_damper_force * std::tanh((c * damper_scale * corner_vel) / max_damper_force);

			F_total = spring_f + damper_f;
			if (F_total < 0.0f) F_total = 0.0f;

			// Landing cap. One axle carries roughly half the vehicle.
			// On a true re-contact, the spring may only return enough
			// energy to stop the closing velocity, not the full energy
			// accumulated while the wheel was airborne.
			if (touching && m_airborne[i] && corner_vel > 2.0f) {
				const float corner_mass = m_mass * 0.5f;
				const float stop_force =
					(0.5f * corner_mass * corner_vel * corner_vel) /
					m_suspension_travel;
				if (F_total > stop_force) {
					F_total = stop_force;
				}
			}
		} else {
			m_comp_state[i] = 0.0f;
			m_contact_normal[i] = Vector3(0, 1, 0);
			m_prev_susp_force[i] = 0.0f;
		}

		m_airborne[i] = !touching;

		if (i == 0) { front_load = F_total; f_front_total = F_total; m_corner_loads[0] = F_total; }
		else        { rear_load = F_total; f_rear_total = F_total; m_corner_loads[1] = F_total; }
	}

	// Drive comes from the drivetrain (calculated at the top of step)
	const float front_drive = drivetrain_front_torque;
	const float rear_drive  = drivetrain_rear_torque;
	
	// Brakes from body input + handbrake on rear axle. Bicycle model has
	// one virtual rear wheel representing both physicals, so no 0.5 split
	// (drive torque is also summed across the 2 physical wheels).
	const float brake_front = m_brake_input * m_max_brake_torque * m_brake_bias;
	const float brake_rear  = m_brake_input * m_max_brake_torque * (1.0f - m_brake_bias)
	                        + m_handbrake_input * m_max_handbrake_torque;

	// --- 6. Wheel inputs --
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

	// --- 7. Tires --
	// Rest regime: below walking pace, while coasting, fade tire forces
	// to zero. Residual wheel omega and yaw_rate otherwise produce
	// phantom slip at idle — the car buzzes against itself forever.
	// idle_step lets stateful tires (V3 relaxation, V4 thermal) advance
	// instead of freezing.
	const float h_speed = std::sqrt(m_velocity.x * m_velocity.x + m_velocity.z * m_velocity.z);
	const bool coasting = (m_throttle < 0.01f && (m_brake_input < 0.01f || h_speed < 0.1f));
	const float rest_blend = coasting ? Math::clamp(h_speed / 1.4f, 0.0f, 1.0f) : 1.0f;

	// --- TCS/ABS modulation (per axle) ---
	float mod_front_drive = front_drive;
	float mod_rear_drive  = rear_drive;
	float mod_front_brake = brake_front;
	float mod_rear_brake  = brake_rear;

	constexpr float TCS_GAIN = 15.0f;
	constexpr float ABS_GAIN = 15.0f;

	float prev_front_slip = m_wheel_outputs[0].slip_ratio;
	float prev_rear_slip  = m_wheel_outputs[1].slip_ratio;
	if (vx_body < 0.0f) {
		prev_front_slip = -prev_front_slip;
		prev_rear_slip  = -prev_rear_slip;
	}

	if (m_tcs_enabled && prev_front_slip > m_tcs_slip_threshold) {
		const float se = prev_front_slip - m_tcs_slip_threshold;
		mod_front_drive *= Math::clamp(1.0f - se * TCS_GAIN, 0.1f, 1.0f);
	}
	if (m_tcs_enabled && prev_rear_slip > m_tcs_slip_threshold) {
		const float se = prev_rear_slip - m_tcs_slip_threshold;
		mod_rear_drive *= Math::clamp(1.0f - se * TCS_GAIN, 0.1f, 1.0f);
	}
	if (m_abs_enabled && prev_front_slip < -m_abs_slip_threshold) {
		const float se = -prev_front_slip - m_abs_slip_threshold;
		mod_front_brake *= Math::clamp(1.0f - se * ABS_GAIN, 0.1f, 1.0f);
	}
	if (m_abs_enabled && prev_rear_slip < -m_abs_slip_threshold) {
		const float se = -prev_rear_slip - m_abs_slip_threshold;
		mod_rear_brake *= Math::clamp(1.0f - se * ABS_GAIN, 0.1f, 1.0f);
	}

	// Replace wheel inputs' torque/brake with modded values.
	front_input.torque = mod_front_drive;
	front_input.brake_torque = mod_front_brake;
	rear_input.torque = mod_rear_drive;
	rear_input.brake_torque = mod_rear_brake;

	WheelOutput front_out, rear_out;
	if (rest_blend < 0.02f) {
		front_out = WheelOutput();
		rear_out  = WheelOutput();
		if (m_front_tire.is_valid()) m_front_tire->idle_step(dt);
		if (m_rear_tire.is_valid())  m_rear_tire->idle_step(dt);
	} else {
		front_out = m_front_tire->step(front_input);
		rear_out  = m_rear_tire->step(rear_input);
		if (rest_blend < 1.0f) {
			front_out.force_x  *= rest_blend;
			front_out.force_y  *= rest_blend;
			front_out.moment_z *= rest_blend;
			rear_out.force_x   *= rest_blend;
			rear_out.force_y   *= rest_blend;
			rear_out.moment_z  *= rest_blend;
		}
	}

	// Populate per-wheel telemetry. Slots 2 and 3 are unused in the bicycle
	// model (corner_count = 2) and stay default-zeroed; consumers reading
	// get_wheel_slip_ratio(2/3) on a T2a car correctly get 0.
	m_wheel_outputs[0] = front_out;
	m_wheel_outputs[1] = rear_out;

	// --- 8. Sum forces --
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

	// --- 9. Body -> world --
	const float cy_w = std::cos(m_yaw);
	const float sy_w = std::sin(m_yaw);
	const float fx_world = cy_w * fx_body + sy_w * fy_body;
	const float fz_world = -sy_w * fx_body + cy_w * fy_body;

	// --- 10. Resistance (base) --
	apply_resistance(dt);

	// --- 11. Linear --
	m_velocity.x += (fx_world / m_mass) * dt;
	m_velocity.z += (fz_world / m_mass) * dt;

    // --- 12. Yaw --
	const float yaw_inertia = m_yaw_inertia;
	const float linear_speed = m_velocity.length();
	// Damping scales with speed. Strong at low speed (kills residual
	// spin, no drift in 3-point turns), tapers at speed (natural
	// countersteer feel). 200 × (1..16) = 200–3200 N·m/(rad/s) —
	// settles a spin in a couple of seconds at any speed.
	const float damping_scale = 1.0f + 15.0f / (1.0f + linear_speed);
	const float yaw_damping = -m_yaw_rate * 200.0f * damping_scale;
	const float yaw_accel = (mz_body + yaw_damping) / yaw_inertia;
	m_yaw_rate += yaw_accel * dt;
	m_yaw += m_yaw_rate * dt;
	// 4 rad/s (~230°/s) — enough for handbrake spins and sharp
	// parking turns. Anything faster reads as a wig-out, not a slide.
	constexpr float MAX_YAW_RATE = 4.0f;
	if (m_yaw_rate > MAX_YAW_RATE) m_yaw_rate = MAX_YAW_RATE;
	if (m_yaw_rate < -MAX_YAW_RATE) m_yaw_rate = -MAX_YAW_RATE;
	// Kill yaw only when truly stopped AND no throttle. Old
	// `if (speed < 1.0f)` prevented parking, 3-point turns, and
	// low-speed drift — the car literally could not rotate under
	// 1 m/s even with the wheel turned.
	if (linear_speed < 0.3f && m_throttle < 0.01f) m_yaw_rate = 0.0f;

	// --- 13. Heave (Real Vertical Physics) --
	// Apply gravity and the suspension forces to the actual Y velocity
	float heave_force = (f_front_total + f_rear_total) - (m_mass * GRAVITY);
	m_velocity.y += (heave_force / m_mass) * dt;

	// Keep m_heave variables in sync for the HUD / compatibility
	m_heave_velocity = m_velocity.y;
	m_heave += m_heave_velocity * dt;
	
	// Clamp heave just in case
	constexpr float MAX_HEAVE = 1.0f;
	if (m_heave > MAX_HEAVE) { m_heave = MAX_HEAVE; if (m_heave_velocity > 0.0f) m_heave_velocity = 0.0f; }
	if (m_heave < -MAX_HEAVE) { m_heave = -MAX_HEAVE; if (m_heave_velocity < 0.0f) m_heave_velocity = 0.0f; }

	// --- 14. Pitch ---
	// CG height above ground, not world-Y. Using m_position.y directly
	// works on a track at y=0 and fails badly on an elevated one — y=20
	// multiplies pitch moment 27×. Measure from wheel geometry instead:
	// (wheel_radius + travel − comp) − mount.y, averaged over grounded
	// wheels. m_cg_height overrides this per-archetype.
	float cg_h_est = 0.0f;
	int cg_h_n = 0;
	for (int i = 0; i < 2; i++) {
		if (m_comp_state[i] > 0.0f) {
			cg_h_est += (m_wheel_radius + m_suspension_travel - m_comp_state[i])
				- m_suspension_mounts[i].y;
			cg_h_n++;
		}
	}
	const float actual_cg_h = (cg_h_n > 0)
		? (cg_h_est / (float)cg_h_n)
		: (m_wheel_radius + m_suspension_travel * 0.5f);
	const float effective_cg_h = (m_cg_height > 0.0f) ? m_cg_height : actual_cg_h;
	const float pitch_feel = m_pitch_feel_multiplier;

	// Note: existing suspension arm uses m_cg_to_front/rear (mount
	// positions from CG), which is correct — that's the lever arm, not
	// CG height. The tire-force moment below is the one that needed the
	// CG height correction.
	// Force is now applied along the same chassis-down axis used to
	// measure compression. The old normal.y scaling reduced the lever
	// arm on any slope while the heave term still used full F, which
	// injected energy and helped the bunny hop.
	const float pitch_moment_susp = f_front_total * m_cg_to_front
			- f_rear_total * m_cg_to_rear;
	const float pitch_moment_tire = fx_body * effective_cg_h * pitch_feel;
	const float pitch_moment_total = pitch_moment_susp + pitch_moment_tire;
	const float pitch_accel = pitch_moment_total / m_pitch_inertia;
	m_pitch_rate += pitch_accel * dt;
	//
	// Clamp rate BEFORE integration. Without this, a single hard-brake
	// frame can produce multi-rad/s pitch rate which then fights the
	// position clamp for seconds — pitch freezes at the limit while
	// the integrator thinks it's still rotating. 2 rad/s allows
	// realistic brake dive, bounds the worst case.
	constexpr float MAX_PITCH_RATE = 2.0f;
	if (m_pitch_rate > MAX_PITCH_RATE) m_pitch_rate = MAX_PITCH_RATE;
	if (m_pitch_rate < -MAX_PITCH_RATE) m_pitch_rate = -MAX_PITCH_RATE;
	m_pitch += m_pitch_rate * dt;
	// Clamp position AND zero rate in the clamped direction. The
	// clamp-vs-rate desync we fixed in T2b: without zeroing, rate
	// accumulates past the clamp and pitch sticks at the limit for
	// over a second until the rate bleeds off.
	// 0.44 rad = 25° — way past real car pitch and enough to bury the box
	// corner. 0.15 = 8.6°, generous for game feel and keeps box clear.
	if (m_pitch > 0.15f) {
		m_pitch = 0.15f;
		if (m_pitch_rate > 0.0f) m_pitch_rate = 0.0f;
	}
	if (m_pitch < -0.15f) {
		m_pitch = -0.15f;
		if (m_pitch_rate < 0.0f) m_pitch_rate = 0.0f;
	}

	// Post-integration low-speed snap. Fires when fully coasting
	// (throttle AND brake released) and speed² < 0.09 (< 0.3 m/s).
	// Brings car to a hard stop instead of creeping under anti-creep
	// deceleration for several seconds. Same pattern T2b uses.
	if (m_throttle < 0.01f && m_brake_input < 0.01f
			&& m_velocity.length_squared() < 0.09f) {
		m_velocity.x = 0.0f;
		m_velocity.z = 0.0f;
		m_omega[0] = 0.0f;
		m_omega[1] = 0.0f;
		m_yaw_rate = 0.0f;
	}

	// --- Chassis Collision Resolution --
	if (!m_frame_contacts.empty()) {
		Vector3 vel = m_velocity;
		Vector3 ang_vel = omega_world;
		
		// Bicycle-model inertia tensor. Roll axis uses 1.5·m as a
		// stand-in — T2a has no roll state, so nothing reads it. Yaw
		// and pitch use the real inertias.
		Vector3 inv_inertia(1.0f / (m_mass * 1.5f), 1.0f / m_yaw_inertia, 1.0f / m_pitch_inertia);
		
		m_chassis_collider->resolve_contacts(
			m_frame_contacts, vel, ang_vel,
			m_position, car_quat, m_mass, inv_inertia, 0.4f
		);
		
		m_velocity = vel;
		
		// Convert resolved angular velocity back to scalar rates
		Vector3 local_rates = car_quat_basis.inverse().xform(ang_vel);
		m_yaw_rate = local_rates.y;
		m_pitch_rate = local_rates.z;

		m_chassis_collider->apply_positional_correction(
			m_frame_contacts, m_position, car_quat, m_mass, inv_inertia,
			dt, 0.2f, 0.01f, 0.5f
		);
	}

	// --- 15. Position --
	m_position.x += m_velocity.x * dt;
	m_position.z += m_velocity.z * dt;
	m_position.y += m_velocity.y * dt;

	// --- 16. Wheel spin (base) — modded torques so TCS/ABS stick ---
	integrate_wheel_spin(0, front_out.force_x, mod_front_drive, mod_front_brake, dt, 2.0f);
	integrate_wheel_spin(1, rear_out.force_x, mod_rear_drive, mod_rear_brake, dt, 2.0f);

	// Static idle lock — AFTER integrate so residual tire reaction
	// cannot re-spin the wheel. Before integrate, reaction torque always
	// re-added the omega the lock had just zeroed.
	if (m_throttle < 0.01f && m_brake_input < 0.01f
			&& m_velocity.length_squared() < 0.09f) {
		m_omega[0] = 0.0f;
		m_omega[1] = 0.0f;
	}

	// --- 17. Safety Net (Fall through map rescue) --
	if (m_position.y < -10.0f) {
		m_position.y = m_wheel_radius + 2.0f;
		m_velocity = Vector3(0.0f, 0.0f, 0.0f);
		m_yaw = 0.0f;
		m_yaw_rate = 0.0f;
		m_pitch = 0.0f;
		m_pitch_rate = 0.0f;
		m_heave = 0.0f;
		m_heave_velocity = 0.0f;
		for (int i = 0; i < 4; i++) {
			m_omega[i] = 0.0f;
		}
	}

	// Upper bound — see T1 for rationale.
	if (m_position.y > 1000.0f) {
		m_position.y = m_wheel_radius + 2.0f;
		m_velocity.y = 0.0f;
	}

}
// 
// Tire selection
// 
void VehicleBodyT2a::set_corner_tire(int p_index, const Ref<TireModel> &p_tire) {
	// Reject invalid Ref. Otherwise an uninitialized tire from C# silently
	// freezes the car (step() early-returns on .is_valid() check, no
	// error, no movement).
	if (!p_tire.is_valid()) {
		ERR_PRINT("VehicleBodyT2a::set_corner_tire: invalid tire reference");
		return;
	}
	if (p_index == 0) {
		m_front_tire = p_tire;
	} else if (p_index == 1) {
		m_rear_tire = p_tire;
	} else {
		ERR_PRINT("VehicleBodyT2a::set_corner_tire: index out of range (0-1)");
	}
}

Ref<TireModel> VehicleBodyT2a::get_corner_tire(int p_index) const {
	if (p_index == 0) return m_front_tire;
	if (p_index == 1) return m_rear_tire;
	return Ref<TireModel>();
}