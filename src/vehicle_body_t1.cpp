#include "vehicle_body_t1.h"

#include <cmath>
#include <godot_cpp/core/math.hpp>
#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/classes/physics_direct_space_state3d.hpp>
namespace {
constexpr float GRAVITY = 9.81f;
}

VehicleBodyT1::VehicleBodyT1() {
	// Default tires: V1 (cheapest tier, matches T1's maybe "traffic AI" role).
	// Use set_corner_tire() to swap at runtime.
	Ref<TireModelV1> front_v1;
	front_v1.instantiate();
	m_front_tire = front_v1;

	Ref<TireModelV1> rear_v1;
	rear_v1.instantiate();
	m_rear_tire = rear_v1;

	// Chassis box. Its bottom must clear the ground at T1's CG height.
	// T1 CG is radius − mount.y = 0.39 above ground (set by the ray
	// snap). Box bottom at CG − 0.17 = 0.22 above — enough clearance
	// that the box never penetrates and fires every frame.
	m_chassis_collider.instantiate();
	Vector3 half_extents((m_wheel_base * 0.4f), 0.12f, (m_track_width * 0.35f));
	Vector3 box_offset((m_cg_to_front - m_cg_to_rear) * 0.5f, -0.05f, 0.0f);
	m_chassis_collider->setup_simple(half_extents, box_offset);

	// Initialize single center ray
	m_center_ray.instantiate();
	m_center_ray->set_collision_mask(0xFFFFFFFF);
	m_center_ray->set_collide_with_bodies(true);
	m_center_ray->set_collide_with_areas(false);
}

void VehicleBodyT1::_bind_methods() {
	ClassDB::bind_method(D_METHOD("get_yaw"), &VehicleBodyT1::get_yaw);
	ClassDB::bind_method(D_METHOD("get_yaw_rate"), &VehicleBodyT1::get_yaw_rate);
	ClassDB::bind_method(D_METHOD("get_speed"), &VehicleBodyT1::get_speed);
	ClassDB::bind_method(D_METHOD("get_velocity"), &VehicleBodyT1::get_velocity);
	ClassDB::bind_method(D_METHOD("get_corner_count"), &VehicleBodyT1::get_corner_count);
	ClassDB::bind_method(D_METHOD("set_corner_tire", "index", "tire"), &VehicleBodyT1::set_corner_tire);
	ClassDB::bind_method(D_METHOD("get_corner_tire", "index"), &VehicleBodyT1::get_corner_tire);
		ClassDB::bind_method(D_METHOD("get_steer_angle_for_corner", "index"), &VehicleBodyT1::get_steer_angle_for_corner);
	
	ClassDB::bind_method(D_METHOD("get_dbg_ray_count"), &VehicleBodyT1::get_dbg_ray_count);
	ClassDB::bind_method(D_METHOD("get_dbg_ray_start", "index"), &VehicleBodyT1::get_dbg_ray_start);
	ClassDB::bind_method(D_METHOD("get_dbg_ray_end", "index"), &VehicleBodyT1::get_dbg_ray_end);
	ClassDB::bind_method(D_METHOD("get_dbg_ray_hit", "index"), &VehicleBodyT1::get_dbg_ray_hit);
	ClassDB::bind_method(D_METHOD("get_dbg_ray_normal", "index"), &VehicleBodyT1::get_dbg_ray_normal);
	ClassDB::bind_method(D_METHOD("get_dbg_ray_found", "index"), &VehicleBodyT1::get_dbg_ray_found);

	ClassDB::bind_method(D_METHOD("set_chassis_box_extents", "extents"), &VehicleBodyT1::set_chassis_box_extents);
	ClassDB::bind_method(D_METHOD("get_chassis_box_extents"), &VehicleBodyT1::get_chassis_box_extents);
	ClassDB::bind_method(D_METHOD("set_chassis_box_offset", "offset"), &VehicleBodyT1::set_chassis_box_offset);
	ClassDB::bind_method(D_METHOD("get_chassis_box_offset"), &VehicleBodyT1::get_chassis_box_offset);
}

void VehicleBodyT1::reset() {
	VehicleBody::reset();
	// Base reset() doesn't know about yaw — clear it too, or a spun
	// car respawns still spinning.
	m_yaw = 0.0f;
	m_yaw_rate = 0.0f;
}

float VehicleBodyT1::get_yaw() const { return m_yaw; }
float VehicleBodyT1::get_yaw_rate() const { return m_yaw_rate; }
float VehicleBodyT1::get_speed() const { return m_velocity.length(); }
Vector3 VehicleBodyT1::get_velocity() const { return m_velocity; }
void VehicleBodyT1::step(double p_delta) {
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
	if (!m_drivetrain.is_valid()) return;

	// --- RAYCAST HOVER --
	Vector3 down_dir = Vector3(0, -1, 0);
	Vector3 cast_origin = m_position - down_dir * 2.0f; // 2m above CG
	Vector3 ray_end = m_position + down_dir * (m_wheel_radius + 2.0f); // Below wheels

	m_center_ray->set_from(cast_origin);
	m_center_ray->set_to(ray_end);
	
	m_dbg_ray_start = cast_origin;
	m_dbg_ray_end = ray_end;
	m_dbg_ray_found = false;

	if (m_space_rid.is_valid()) {
		TypedArray<RID> exclude;
		if (m_chassis_rid.is_valid()) exclude.append(m_chassis_rid);
		m_center_ray->set_exclude(exclude);

		Dictionary result = PhysicsServer3D::get_singleton()
				->space_get_direct_state(m_space_rid)
				->intersect_ray(m_center_ray);

		if (result.size() > 0) {
			Vector3 hit_pos = result["position"];
			Vector3 hit_normal = ((Vector3)result["normal"]).normalized();
			
			// Only accept ground/ramps, reject walls
			if (hit_normal.dot(Vector3(0, 1, 0)) >= 0.5736f) {
				m_dbg_ray_found = true;
				m_dbg_ray_end = hit_pos;
				m_dbg_ray_hit = hit_pos;
				m_dbg_ray_normal = hit_normal;

			// Snap to ground. The mount height — that H-architecture
			// RideHeight — is the exact chassis center. Using wheel_radius
			// alone would drive the box into the ground.
			float target_y = hit_pos.y - m_suspension_mounts[0].y + m_wheel_radius;

			// Lerp 50% so a harsh edge doesn't pop the car.
			m_position.y = Math::lerp(m_position.y, target_y, 0.5f);

			// Hovering — kill any leftover Y velocity.
			m_velocity.y = 0.0f;	
			}
		}
	}

	// --- Chassis Collision Query ---
	// Runs before the drivetrain so wheel omegas handed to the drivetrain
	// are last-frame's values — that's the one-frame delay the wheel-spin
	// integrator accounts for below.
	Basis car_quat_basis = Basis(Vector3(0, 1, 0), m_yaw);
	Quaternion car_quat = car_quat_basis.get_rotation_quaternion();
	Vector3 omega_world = car_quat_basis.xform(Vector3(0, m_yaw_rate, 0));
	m_chassis_collider->query_world(m_space_rid, m_chassis_rid, m_position, car_quat, m_velocity, dt, m_frame_contacts);

	// --- Drivetrain step ---
	// Bicycle model: m_omega[0] = front axle (both wheels), m_omega[1] =
	// rear. Duplicate to four wheel positions for the drivetrain, sum
	// pairs on the way back.
	std::array<float, 4> wheel_rpms = {
		m_omega[0] * RPM_PER_RAD_S,
		m_omega[0] * RPM_PER_RAD_S,
		m_omega[1] * RPM_PER_RAD_S,
		m_omega[1] * RPM_PER_RAD_S,
	};
	const DrivetrainResult dr = m_drivetrain->step(wheel_rpms, m_throttle, dt);

	const float front_drive = dr.wheel_torque[0] + dr.wheel_torque[1];
	const float rear_drive  = dr.wheel_torque[2] + dr.wheel_torque[3];

	// --- 1. World velocity -> body frame --
	// Yaw convention: positive yaw rotates the body toward world -Z
	// (matching T2c's quaternion convention).
	// This is the inverse of the body->world transform below.
	const float cy = std::cos(m_yaw);
	const float sy = std::sin(m_yaw);
	const float vx_body = cy * m_velocity.x - sy * m_velocity.z;
	const float vz_body = sy * m_velocity.x + cy * m_velocity.z;

	// --- 2. Steering --
	const float steer_angle = m_steer_input * m_max_steer_angle;

	// --- 3. Static loads --
	const float total_load = m_mass * GRAVITY;
	const float front_load = total_load * (m_cg_to_rear / m_wheel_base);
	const float rear_load = total_load * (m_cg_to_front / m_wheel_base);

	// Drive comes from the drivetrain (computed above). Brakes are the body's
	// responsibility — the drivetrain has no concept of brakes.
	const float brake_front = m_brake_input * m_max_brake_torque * m_brake_bias;
	const float brake_rear  = m_brake_input * m_max_brake_torque * (1.0f - m_brake_bias);

	// --- 4. Wheel inputs --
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

	// --- 5. Tires --
	// Rest regime: below walking pace, while coasting, fade tire force
	// to zero. Otherwise residual wheel omega and yaw_rate generate
	// phantom slip at idle — the car buzzes against itself forever.
	// idle_step lets stateful tires (V3 relaxation, V4 thermal) advance
	// instead of freezing at last-slip values.
	const float h_speed = std::sqrt(m_velocity.x * m_velocity.x + m_velocity.z * m_velocity.z);
	const bool coasting = (m_throttle < 0.01f && (m_brake_input < 0.01f || h_speed < 0.1f));
	const float rest_blend = coasting ? Math::clamp(h_speed / 1.4f, 0.0f, 1.0f) : 1.0f;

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

	m_wheel_outputs[0] = front_out;
	m_wheel_outputs[1] = rear_out;

	// --- 6. Sum forces in body frame --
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

	// --- 7. Body forces -> world frame --
	const float cy_w = std::cos(m_yaw);
	const float sy_w = std::sin(m_yaw);
	const float fx_world = cy_w * fx_body + sy_w * fy_body;
	const float fz_world = -sy_w * fx_body + cy_w * fy_body;

	// --- 8. Resistance (from base) --
	apply_resistance(dt);

	// --- 9. Linear integration --
	m_velocity.x += (fx_world / m_mass) * dt;
	m_velocity.z += (fz_world / m_mass) * dt;

	// --- Chassis Collision Resolution --
	// Skip the box on slopes. T1 has no pitch — the box stays level
	// while the ground tilts, so the front corner digs into any slope
	// past ~18°. The resolve impulse points partly backward along the
	// slope normal and kills forward momentum — "abrupt stop while
	// climbing."
	//
	// Detecting via the ray hit normal, not box contacts: the ray fires
	// world-down so it never sees walls. Walls stay handled by the box
	// on flat ground (ray ny ≈ 1 there).
	// issue still there
	bool on_slope = false;
	if (m_dbg_ray_found) {
		const float ny = std::fabs(m_dbg_ray_normal.y);
		// 0.25 = wall-ish (still slope-supportive enough to matter)
		// 0.95 = ~18° threshold, matches where box front starts clipping
		if (ny > 0.25f && ny < 0.95f) {
			on_slope = true;
		}
	}
	if (!on_slope && !m_frame_contacts.empty()) {
		Vector3 vel = m_velocity;
		Vector3 ang_vel = omega_world;
		
		// T1 has infinite roll/pitch inertia (doesn't rotate on those axes)
		Vector3 inv_inertia(0.0f, 1.0f / m_yaw_inertia, 0.0f);
		
		m_chassis_collider->resolve_contacts(
			m_frame_contacts, vel, ang_vel,
			m_position, car_quat, m_mass, inv_inertia, 0.4f
		);
		
		m_velocity = vel;
		
		// Convert resolved angular velocity back to yaw rate
		Vector3 local_rates = car_quat_basis.inverse().xform(ang_vel);
		m_yaw_rate = local_rates.y;

		m_chassis_collider->apply_positional_correction(
			m_frame_contacts, m_position, car_quat, m_mass, inv_inertia,
			dt, 0.2f, 0.01f, 0.5f
		);
	}

	// --- 10. Yaw integration --
	const float yaw_inertia = m_yaw_inertia;
	// Damping scales with speed. Strong at low speed (kills residual
	// spin, no 3-point-turn drift), tapers at speed (natural countersteer
	// feel). The 200 × (1..16) range gives 200–3200 N·m/(rad/s) — enough
	// to settle a spin in a few seconds at any speed.
	const float linear_speed = m_velocity.length();
	const float damping_scale = 1.0f + 15.0f / (1.0f + linear_speed);
	const float yaw_damping = -m_yaw_rate * 200.0f * damping_scale * (m_mass / 800.0f);

	const float yaw_accel = (mz_body + yaw_damping) / yaw_inertia;
	m_yaw_rate += yaw_accel * dt;
	m_yaw += m_yaw_rate * dt;
	// Clamp at 4 rad/s (~230°/s). Was 20 — allowed multi-spin-per-second
	// wig-outs when damping failed or the car got sideways. 4 still
	// allows handbrake spins and sharp parking turns.
	constexpr float MAX_YAW_RATE = 4.0f;
	if (m_yaw_rate > MAX_YAW_RATE) m_yaw_rate = MAX_YAW_RATE;
	if (m_yaw_rate < -MAX_YAW_RATE) m_yaw_rate = -MAX_YAW_RATE;
	

	// --- 11. Position --
	m_position.x += m_velocity.x * dt;
	m_position.z += m_velocity.z * dt;

	// --- 12. Wheel spin (from base) --
	integrate_wheel_spin(0, front_out.force_x, front_drive, brake_front, dt, 2.0f);
	integrate_wheel_spin(1, rear_out.force_x, rear_drive, brake_rear, dt, 2.0f);

    	// --- 13. Low-speed snap --
	if (m_throttle < 0.01f) {
		const float snap_speed = std::sqrt(m_velocity.x * m_velocity.x + m_velocity.z * m_velocity.z);
		if (snap_speed < 0.2f) {
			m_velocity.x = 0.0f;
			m_velocity.z = 0.0f;
			m_omega[0] = 0.0f;
			m_omega[1] = 0.0f;
			m_yaw_rate = 0.0f;
		}
	}

	// --- 14. Safety Net (Fall through map rescue) --
	if (m_position.y < -10.0f) {
		m_position.y = m_wheel_radius + 2.0f;
		m_velocity = Vector3(0.0f, 0.0f, 0.0f);
		m_yaw = 0.0f;
		m_yaw_rate = 0.0f;
		for (int i = 0; i < 4; i++) {
			m_omega[i] = 0.0f;
		}
	}

	// Upper bound — symmetric with the fall-through rescue. Without this,
	// a large upward impulse (bad collision, future heave bug) sends the
	// car to the moon and it stays there. 1000 m is far above any track.
	if (m_position.y > 1000.0f) {
		m_position.y = m_wheel_radius + 2.0f;
		m_velocity.y = 0.0f;
	}
}	
	//
// Tire selection
//
void VehicleBodyT1::set_corner_tire(int p_index, const Ref<TireModel> &p_tire) {
	// Reject invalid Ref. Otherwise an uninitialized tire from C# silently
	// freezes the car (step() early-returns on .is_valid() check, no
	// error, no movement) — same class of bug we fixed in T2a.
	if (!p_tire.is_valid()) {
		ERR_PRINT("VehicleBodyT1::set_corner_tire: invalid tire reference");
		return;
	}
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