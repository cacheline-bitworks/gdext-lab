#include "vehicle_body_t2c.h"

#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/classes/physics_direct_space_state3d.hpp>
#include <godot_cpp/classes/physics_ray_query_parameters3d.hpp>
#include <godot_cpp/classes/sphere_shape3d.hpp>
#include <godot_cpp/classes/physics_shape_query_parameters3d.hpp>



#include <cmath>

namespace {
constexpr float GRAVITY = 9.81f;
constexpr float AIR_DENSITY = 1.225f;
}

// Body frame: X forward, Y up, Z right

VehicleBodyT2c::VehicleBodyT2c() {
	m_chassis_collider.instantiate();
	Vector3 half_extents((m_wheel_base + 0.6f) * 0.5f, 0.4f, (m_track_width + 0.2f) * 0.5f);
	Vector3 box_offset((m_cg_to_front - m_cg_to_rear) * 0.5f, -0.1f, 0.0f);
	m_chassis_collider->setup(half_extents, box_offset);

	// Belly plate disabled — box (bottom at -0.5) handles all bottom
	// collisions. Depth threshold in chassis_collider.cpp marks deep
	// penetrations (> 5 cm) as stiff, so a belly landing clears in one
	// frame even without the dedicated shape.

	// Default tires: V2 at all four corners.
	for (int i = 0; i < 4; i++) {
		Ref<TireModelV2> v2;
		v2.instantiate();
		m_tires[i] = v2;
	}

	// One cached ray query per corner.
	for (int i = 0; i < 4; i++) {
		m_ray_queries[i].instantiate();
		m_ray_queries[i]->set_collision_mask(1 | 2); // Layer 1 = track, Layer 2 = ramps
		m_ray_queries[i]->set_collide_with_bodies(true);
		m_ray_queries[i]->set_collide_with_areas(false);
	}

	// Start at zero compression. wheel_bottom = mount.y - radius puts
	// the CG at wheel_radius + travel - mount.y. Without this the CG
	// sits at y=0 → every ray hits above the mount → max compression on
	// the first tick → 4 G upward launch.
	m_position.y = m_wheel_radius + m_suspension_travel - m_suspension_mounts[0].y;
}

void VehicleBodyT2c::_bind_methods() {
	ClassDB::bind_method(D_METHOD("get_yaw"), &VehicleBodyT2c::get_yaw);
	ClassDB::bind_method(D_METHOD("get_pitch"), &VehicleBodyT2c::get_pitch);
	ClassDB::bind_method(D_METHOD("get_roll"), &VehicleBodyT2c::get_roll);
	ClassDB::bind_method(D_METHOD("get_speed"), &VehicleBodyT2c::get_speed);
	ClassDB::bind_method(D_METHOD("get_velocity"), &VehicleBodyT2c::get_velocity);
	ClassDB::bind_method(D_METHOD("get_orientation"), &VehicleBodyT2c::get_orientation);
	ClassDB::bind_method(D_METHOD("get_angular_velocity"), &VehicleBodyT2c::get_angular_velocity);
	ClassDB::bind_method(D_METHOD("get_wheel_radius"), &VehicleBodyT2c::get_wheel_radius);
	ClassDB::bind_method(D_METHOD("get_wheel_world_position", "index"), &VehicleBodyT2c::get_wheel_world_position);
	ClassDB::bind_method(D_METHOD("get_suspension_travel"), &VehicleBodyT2c::get_suspension_travel);
	ClassDB::bind_method(D_METHOD("get_camber_angle_for_corner", "index"), &VehicleBodyT2c::get_camber_angle_for_corner);

	ClassDB::bind_method(D_METHOD("set_drag_coefficient", "value"), &VehicleBodyT2c::set_drag_coefficient);
	ClassDB::bind_method(D_METHOD("get_drag_coefficient"), &VehicleBodyT2c::get_drag_coefficient);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "drag_coefficient"), "set_drag_coefficient", "get_drag_coefficient");

	ClassDB::bind_method(D_METHOD("set_downforce_coefficient", "value"), &VehicleBodyT2c::set_downforce_coefficient);
	ClassDB::bind_method(D_METHOD("get_downforce_coefficient"), &VehicleBodyT2c::get_downforce_coefficient);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "downforce_coefficient"), "set_downforce_coefficient", "get_downforce_coefficient");

	ClassDB::bind_method(D_METHOD("set_frontal_area", "value"), &VehicleBodyT2c::set_frontal_area);
	ClassDB::bind_method(D_METHOD("get_frontal_area"), &VehicleBodyT2c::get_frontal_area);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "frontal_area"), "set_frontal_area", "get_frontal_area");

	ClassDB::bind_method(D_METHOD("get_corner_load", "index"), &VehicleBodyT2c::get_corner_load);
	ClassDB::bind_method(D_METHOD("get_corner_compression", "index"), &VehicleBodyT2c::get_corner_compression);
	ClassDB::bind_method(D_METHOD("get_steer_angle_for_corner", "index"), &VehicleBodyT2c::get_steer_angle_for_corner);

	ClassDB::bind_method(D_METHOD("get_corner_count"), &VehicleBodyT2c::get_corner_count);
	ClassDB::bind_method(D_METHOD("set_corner_tire", "index", "tire"), &VehicleBodyT2c::set_corner_tire);
	ClassDB::bind_method(D_METHOD("get_corner_tire", "index"), &VehicleBodyT2c::get_corner_tire);

	ClassDB::bind_method(D_METHOD("get_wheel_mount_position", "index"), &VehicleBodyT2c::get_wheel_mount_position);

	ClassDB::bind_method(D_METHOD("set_chassis_box_extents", "extents"), &VehicleBodyT2c::set_chassis_box_extents);
	ClassDB::bind_method(D_METHOD("get_chassis_box_extents"), &VehicleBodyT2c::get_chassis_box_extents);
	ClassDB::bind_method(D_METHOD("set_chassis_box_offset", "offset"), &VehicleBodyT2c::set_chassis_box_offset);
	ClassDB::bind_method(D_METHOD("get_chassis_box_offset"), &VehicleBodyT2c::get_chassis_box_offset);

	ClassDB::bind_method(D_METHOD("set_chassis_friction", "value"), &VehicleBodyT2c::set_chassis_friction);
	ClassDB::bind_method(D_METHOD("get_chassis_friction"), &VehicleBodyT2c::get_chassis_friction);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "chassis_friction"), "set_chassis_friction", "get_chassis_friction");

	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "chassis_box_extents"), "set_chassis_box_extents", "get_chassis_box_extents");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "chassis_box_offset"), "set_chassis_box_offset", "get_chassis_box_offset");

    ClassDB::bind_method(D_METHOD("get_dbg_ray_start", "index"), &VehicleBodyT2c::get_dbg_ray_start);
	ClassDB::bind_method(D_METHOD("get_dbg_ray_end", "index"), &VehicleBodyT2c::get_dbg_ray_end);
	ClassDB::bind_method(D_METHOD("get_dbg_ray_hit", "index"), &VehicleBodyT2c::get_dbg_ray_hit);
	ClassDB::bind_method(D_METHOD("get_dbg_ray_normal", "index"), &VehicleBodyT2c::get_dbg_ray_normal);
	ClassDB::bind_method(D_METHOD("get_dbg_ray_found", "index"), &VehicleBodyT2c::get_dbg_ray_found);
	ClassDB::bind_method(D_METHOD("get_physics_dt"), &VehicleBodyT2c::get_physics_dt);

	ClassDB::bind_method(D_METHOD("set_suspension_front", "spring_rate", "damper_bump", "damper_rebound"),
	&VehicleBodyT2c::set_suspension_front);
	ClassDB::bind_method(D_METHOD("set_suspension_rear", "spring_rate", "damper_bump", "damper_rebound"),
	&VehicleBodyT2c::set_suspension_rear);
	ClassDB::bind_method(D_METHOD("get_spring_rate_front"), &VehicleBodyT2c::get_spring_rate_front);
	ClassDB::bind_method(D_METHOD("get_spring_rate_rear"), &VehicleBodyT2c::get_spring_rate_rear);
	ClassDB::bind_method(D_METHOD("get_damper_bump_front"), &VehicleBodyT2c::get_damper_bump_front);
	ClassDB::bind_method(D_METHOD("get_damper_rebound_front"), &VehicleBodyT2c::get_damper_rebound_front);
	ClassDB::bind_method(D_METHOD("get_damper_bump_rear"), &VehicleBodyT2c::get_damper_bump_rear);
	ClassDB::bind_method(D_METHOD("get_damper_rebound_rear"), &VehicleBodyT2c::get_damper_rebound_rear);

}

// 
// State accessors
// 
float VehicleBodyT2c::get_speed() const { return m_velocity.length(); }
Vector3 VehicleBodyT2c::get_velocity() const { return m_velocity; }
Quaternion VehicleBodyT2c::get_orientation() const { return m_orientation; }

Vector3 VehicleBodyT2c::get_angular_velocity() const { return m_angular_velocity; }

float VehicleBodyT2c::get_yaw() const {
	Vector3 forward_body(1, 0, 0);
	Vector3 forward_world = m_orientation.xform(forward_body);
	return std::atan2(-forward_world.z, forward_world.x);
}

void VehicleBodyT2c::set_suspension_front(float p_sr, float p_db, float p_dr) {
	if (std::isnan(p_sr) || std::isnan(p_db) || std::isnan(p_dr)) return;
	m_front_left.spring_rate     = std::max(1.0f, p_sr);
	m_front_right.spring_rate    = std::max(1.0f, p_sr);
	m_front_left.damper_bump     = std::max(0.0f, p_db);
	m_front_right.damper_bump    = std::max(0.0f, p_db);
	m_front_left.damper_rebound  = std::max(0.0f, p_dr);
	m_front_right.damper_rebound = std::max(0.0f, p_dr);
}

void VehicleBodyT2c::set_suspension_rear(float p_sr, float p_db, float p_dr) {
	if (std::isnan(p_sr) || std::isnan(p_db) || std::isnan(p_dr)) return;
	m_rear_left.spring_rate     = std::max(1.0f, p_sr);
	m_rear_right.spring_rate    = std::max(1.0f, p_sr);
	m_rear_left.damper_bump     = std::max(0.0f, p_db);
	m_rear_right.damper_bump    = std::max(0.0f, p_db);
	m_rear_left.damper_rebound  = std::max(0.0f, p_dr);
	m_rear_right.damper_rebound = std::max(0.0f, p_dr);
}

float VehicleBodyT2c::get_pitch() const {
	Vector3 forward_world = m_orientation.xform(Vector3(1, 0, 0));
	return std::atan2(forward_world.y,
			std::sqrt(forward_world.x * forward_world.x + forward_world.z * forward_world.z));
}

float VehicleBodyT2c::get_roll() const {
	Vector3 up_world = m_orientation.xform(Vector3(0, 1, 0));
	return std::atan2(up_world.z, up_world.y);
}

// 
// Aero accessors
// 
void VehicleBodyT2c::set_drag_coefficient(float p_val) { m_drag_coefficient = p_val; }
float VehicleBodyT2c::get_drag_coefficient() const { return m_drag_coefficient; }
void VehicleBodyT2c::set_downforce_coefficient(float p_val) { m_downforce_coefficient = p_val; }
float VehicleBodyT2c::get_downforce_coefficient() const { return m_downforce_coefficient; }
void VehicleBodyT2c::set_frontal_area(float p_val) { m_frontal_area = p_val; }
float VehicleBodyT2c::get_frontal_area() const { return m_frontal_area; }




// Corner position helper — declared but not called anywhere in T2c
// (T2c's corners are computed inline). Kept for potential subclass use.
static Vector3 get_body_corner(int idx, float cg_front, float cg_rear,
        float track_width, float eq_height) {
    switch (idx) {
        case 0: return Vector3(cg_front, -eq_height, -track_width * 0.5f);
        case 1: return Vector3(cg_front, -eq_height, track_width * 0.5f);
        case 2: return Vector3(-cg_rear, -eq_height, -track_width * 0.5f);
        default: return Vector3(-cg_rear, -eq_height, track_width * 0.5f);
    }
}
float VehicleBodyT2c::get_corner_compression(int p_index) const {
	// m_corner_compressions is the value measured by PASS 1's raycast,
	// not the kinematically-evolved m_comp_state. T2b returns the latter.
	if (p_index >= 0 && p_index < 4) return m_corner_compressions[p_index];
	return 0.0f;
}


static float get_static_load(int idx, float mass, float cg_front, float cg_rear,
        float wheel_base) {
    const float weight = mass * GRAVITY;
    if (idx < 2) {
        return weight * (cg_rear / wheel_base) * 0.5f;
    }
    return weight * (cg_front / wheel_base) * 0.5f;
}

float VehicleBodyT2c::get_corner_load(int p_index) const {
	if (p_index >= 0 && p_index < 4) return m_corner_loads[p_index];
	return 0.0f;
}

    

float VehicleBodyT2c::get_steer_angle_for_corner(int p_index) const {
	const float base = m_steer_input * m_max_steer_angle;
	return corner_steer_angle(p_index, base);
}

// 
// Default hooks (overridden by subclasses)
// 
float VehicleBodyT2c::extra_corner_force(int, float, float) const {
	return 0.0f;
}

float VehicleBodyT2c::corner_steer_angle(int p_corner_index, float p_base_steer) const {
	return (p_corner_index < 2) ? p_base_steer : 0.0f;
}

float VehicleBodyT2c::corner_camber_angle(int) const {
	return 0.0f;
}
void VehicleBodyT2c::set_chassis_box_extents(const Vector3& p_extents) {
	Vector3 offset = m_chassis_collider->get_local_offset();
	m_chassis_collider->setup(p_extents, offset);
}
void VehicleBodyT2c::set_chassis_box_offset(const Vector3& p_offset) {
	Vector3 extents = m_chassis_collider->get_half_extents();
	m_chassis_collider->setup(extents, p_offset);
}
Vector3 VehicleBodyT2c::get_chassis_box_extents() const {
	return m_chassis_collider->get_half_extents();
}
Vector3 VehicleBodyT2c::get_chassis_box_offset() const {
	return m_chassis_collider->get_local_offset();
}

void VehicleBodyT2c::set_chassis_friction(float p_val) {
	if (std::isnan(p_val)) return;
	m_chassis_friction = CLAMP(p_val, 0.0f, 2.0f);
}
float VehicleBodyT2c::get_chassis_friction() const {
	return m_chassis_friction;
}

// 
// The physics step
// 
void VehicleBodyT2c::step(double p_delta) {
	_record_tick();
	const float dt = (float)p_delta;
	if (dt <= 0.0f) return;
	m_last_dt = dt;

	// Refresh derived inertias every step. Cheap (6 multiplies), and
	// immune to setter order — the frontend sets mounts and track AFTER
	// set_wheel_base, so any call-order-dependent refresh would be stale.
	update_derived_inertias();
	// --- NEAR-REST REGIME --
	// Below ~1.4 m/s (5 km/h) while coasting, fade tire forces to zero.
	// Otherwise: residual wheel omega and yaw_rate inject phantom slip at
	// idle — the tire model's slip denominator is SLIP_EPSILON and any
	// contact-patch noise reads as slip. Spring forces stay active, so
	// the car stays supported on its suspension.
	const float h_speed = std::sqrt(m_velocity.x * m_velocity.x + m_velocity.z * m_velocity.z);
	const bool coasting = (m_throttle < 0.01f && (m_brake_input < 0.01f || h_speed < 0.1f));
	const float rest_blend = coasting ? Math::clamp(h_speed / 1.4f, 0.0f, 1.0f) : 1.0f;

	for (int i = 0; i < 4; i++) {
		if (!m_tires[i].is_valid()) return;
	}

		const float max_travel = m_suspension_travel;

	// --- Drivetrain Step (Once per frame) --
	std::array<float, 4> wheel_rpms;
	for (int i = 0; i < 4; i++) {
		wheel_rpms[i] = m_omega[i] * RPM_PER_RAD_S;
	}
    const DrivetrainResult dr = m_drivetrain->step(wheel_rpms, m_throttle, dt);

	// --- Chassis Collision Query (Once per frame) --
	m_chassis_collider->query_world(m_space_rid, m_chassis_rid, m_position, m_orientation, m_velocity, dt, m_frame_contacts);

	// --- Aero forces (computed once per tick; applied per substep) --
	const float speed_sq = m_velocity.length_squared();
	Vector3 drag_force_world(0.0f, 0.0f, 0.0f);
	float downforce_front = 0.0f;
	float downforce_rear = 0.0f;

	if (speed_sq > 0.01f) {
		const float q = 0.5f * AIR_DENSITY * speed_sq;
		const float drag_mag = q * m_drag_coefficient * m_frontal_area;
		drag_force_world = -m_velocity.normalized() * drag_mag;

		const float total_downforce = q * m_downforce_coefficient * m_frontal_area;
		downforce_front = total_downforce * m_aero_balance;
		downforce_rear = total_downforce * (1.0f - m_aero_balance);
	}

	// --- Steering (once per tick; rest-blended) ---
	// rest_blend * the whole steer angle — at walking pace the wheels
	// don't turn full-lock just because input is on. Same blend as the
	// tire forces.
	const float steer_angle = m_steer_input * m_max_steer_angle;
	float corner_steer[4];
	for (int i = 0; i < 4; i++) {
		corner_steer[i] = corner_steer_angle(i, steer_angle) * rest_blend;
	}

	// Precompute per-wheel drive and brake torques once per tick.
	const float handbrake_per_rear_wheel = m_handbrake_input * m_max_handbrake_torque * 0.5f;
	float drive_per_wheel[4];
	float brake_per_wheel[4];
	for (int i = 0; i < 4; i++) {
		drive_per_wheel[i] = dr.wheel_torque[i];

		const float bias = (i < 2) ? m_brake_bias : (1.0f - m_brake_bias);
		brake_per_wheel[i] = m_brake_input * m_max_brake_torque * bias;
		if (i >= 2) {
			brake_per_wheel[i] += handbrake_per_rear_wheel;
		}
	}

	CornerConfigT2c *configs[4] = {
		&m_front_left, &m_front_right, &m_rear_left, &m_rear_right
	};

	// Per-corner constants for the force path.
	const float spring_scale = m_mass / 800.0f;
	const float damper_scale = m_mass / 800.0f;
	float static_corner_load[4];
	float c_bump[4];
	float c_rebound[4];
	for (int i = 0; i < 4; i++) {
		static_corner_load[i] = get_static_load(i, m_mass, m_cg_to_front, m_cg_to_rear, m_wheel_base);
		c_bump[i] = configs[i]->damper_bump * damper_scale;
		c_rebound[i] = configs[i]->damper_rebound * damper_scale;
	}
	   
	// --- 3-RAY SPEED-SCALED SUSPENSION --
	const Vector3 down_dir = m_orientation.xform(Vector3(0, -1, 0));
	const Vector3 fwd_dir = m_orientation.xform(Vector3(1, 0, 0));

	// Calculate look-ahead based on speed. At 36 m/s (130 km/h), it looks 1.44m ahead.
	// Capped at 2.0m so it doesn't see ramps in the next area code.
	const float h_speed_current = Vector2(m_velocity.x, m_velocity.z).length();
	float look_ahead = m_wheel_radius + (h_speed_current * 0.04f);
	if (look_ahead > 2.0f) look_ahead = 2.0f;

	const Vector3 omega_world_pre = m_orientation.xform(m_angular_velocity);

	struct CornerContact {
		bool    on_ground;
		bool    deep;
		Vector3 contact_world;
		Vector3 normal;
	};
	CornerContact cc[4];

	// Clear landing cap every tick — it's a one-tick budget that the
	// substep loop reads. Without this reset, the cap persists after
	// touchdown: gentle landings (v_close = 3.0, cap ~1875 N < static
	// corner load 1962 N) leave the car permanently sagging ~1.6 mm,
	// and harder landings leave the corner capped on bump forces for
	// the rest of the session.
	for (int i = 0; i < 4; i++) {
		m_landing_cap[i] = 0.0f;
	}

	for (int i = 0; i < 4; i++) {
		const Vector3 body_c = m_suspension_mounts[i];
		const float axle_x = (i < 2) ? m_cg_to_front : -m_cg_to_rear;
		const float axle_z = (i == 0 || i == 2) ? -m_track_width * 0.5f : m_track_width * 0.5f;
		const Vector3 cast_corner = m_position + m_orientation.xform(Vector3(axle_x, body_c.y, axle_z));

		cc[i].on_ground = false;
		cc[i].deep = false;
		cc[i].contact_world = cast_corner;
		cc[i].normal = m_orientation.xform(Vector3(0, 1, 0));

		float best_dist = 1000.0f;
		Vector3 best_hit_pos = cast_corner;
		Vector3 best_hit_normal = cc[i].normal;
		float best_raw_comp = -1000.0f;

		// Offsets: the front (look-ahead), Center (0), Rear (-wheel_radius)
		const float ray_offsets[3] = { look_ahead, 0.0f, -m_wheel_radius };

		for (int r = 0; r < 3; r++) {
			const Vector3 ray_origin = cast_corner + fwd_dir * ray_offsets[r];
			
			// TILTED RAY :
			// The center (r=1) and rear (r=2) rays cast straight down to keep the car planted.
			// The front ray (r=0) casts diagonally forward and down to detect steep ramps 
			// without this the bumper hits them.
			Vector3 ray_dir = down_dir;
			if (r == 0) {
				ray_dir = (down_dir + fwd_dir * 0.75f).normalized(); 
			}

			const Vector3 ray_start = ray_origin - down_dir * 2.0f;
			// Make the ray longer so the tilted front ray reaches the ground
			const Vector3 ray_end = ray_origin + ray_dir * (m_wheel_radius + max_travel + 4.0f);

			if (m_space_rid.is_valid()) {
				m_ray_queries[i]->set_from(ray_start);
				m_ray_queries[i]->set_to(ray_end);
				
				TypedArray<RID> exclude;
				exclude.append(m_chassis_rid);
				m_ray_queries[i]->set_exclude(exclude);

				const Dictionary hit = PhysicsServer3D::get_singleton()
						->space_get_direct_state(m_space_rid)
						->intersect_ray(m_ray_queries[i]);

				int dbg_idx = i * 3 + r;
				m_dbg_ray_start[dbg_idx] = ray_start;
				m_dbg_ray_end[dbg_idx] = ray_end;
				m_dbg_ray_found[dbg_idx] = false;

				if (hit.size() > 0) {
					Vector3 hit_normal = ((Vector3)hit["normal"]).normalized();
					
				// 0.1 = cos(84°) — accept any surface except a near-vertical
				// wall. Very steep ramps (~84°) still register, so the
				// raycast can climb them before the chassis box intervenes.
				if (hit_normal.dot(Vector3(0.0f, 1.0f, 0.0f)) >= 0.1f) {
						Vector3 hit_pos = hit["position"];
						
						m_dbg_ray_end[dbg_idx] = hit_pos;
						m_dbg_ray_found[dbg_idx] = true;
						m_dbg_ray_hit[dbg_idx] = hit_pos;
						m_dbg_ray_normal[dbg_idx] = hit_normal;

						// Distance from the WHEEL CENTER to the ground, along the down axis.
						float dist = (hit_pos - cast_corner).dot(down_dir);
						
						// We want the highest ground (smallest distance to the wheel).
						if (dist < best_dist) {
							best_dist = dist;
							best_hit_pos = hit_pos;
							best_hit_normal = hit_normal;
							best_raw_comp = (m_wheel_radius + max_travel) - dist;
						}
					}
				}
			}
		}

		// --- Commit --
		if (best_raw_comp >= -0.05f) {
			cc[i].on_ground = true;
			
			// Project the contact point back under the wheel. 
			// This prevents the car from spinning when the front ray hits a ramp far away.
			Vector3 projected_hit = best_hit_pos;
			projected_hit.x = cast_corner.x;
			projected_hit.z = cast_corner.z;
			
			cc[i].contact_world = projected_hit;
			cc[i].normal = best_hit_normal;
			cc[i].deep = (best_raw_comp > m_wheel_radius * 0.75f);

			m_comp_state[i] = CLAMP(best_raw_comp, 0.0f, max_travel);

			Vector3 n = best_hit_normal;
			if (n.dot(-down_dir) < 0.0f) n = -n;
			const float max_step = Math::deg_to_rad(120.0f) * dt;
			const float ang = m_smoothed_normal[i].angle_to(n);
			m_smoothed_normal[i] = (ang <= max_step || ang < 1e-5f)
					? n : m_smoothed_normal[i].slerp(n, max_step / ang).normalized();

			// Landing energy budget
			const Vector3 r_pre = m_orientation.xform(Vector3(axle_x, body_c.y, axle_z));
			const Vector3 cv_pre = m_velocity + omega_world_pre.cross(r_pre);
			const float v_close = -cv_pre.dot(m_smoothed_normal[i]);
			if (m_airborne[i] && v_close > 3.0f) {
				m_landing_cap[i] = (0.25f * m_mass * v_close * v_close) / (2.0f * 0.8f * max_travel);
			}
			m_airborne[i] = false;

		} else {
			m_airborne[i] = true;
			m_landing_cap[i] = 0.0f;
			m_prev_susp_force[i] = 0.0f;
			m_smoothed_normal[i] = m_orientation.xform(Vector3(0, 1, 0));
		}

		m_corner_compressions[i] = m_comp_state[i];
		m_wheel_world_positions[i] = cc[i].on_ground
				? cc[i].contact_world + cc[i].normal * m_wheel_radius
				: cast_corner;

		if (rest_blend < 0.02f && m_tires[i].is_valid()) {
			m_tires[i]->idle_step(dt);
		}
	}
	
	const Vector3 car_up = m_orientation.xform(Vector3(0, 1, 0));
	const bool is_flipped = car_up.y < 0.0f;

	// --- FIXED-RATE SUBSTEPS ---
	// Spring natural frequency ~15.8 rad/s (mass-invariant). Explicit
	// Euler is stable only for w·dt < 2, so the scheduler's 5 Hz LOD
	// floor (w·dt = 3.2) oscillates. Substepping the integrator at
	// 240 Hz makes T2c stable at any scheduler rate. Cap at 8 bounds
	// cost: dt = 0.2 s still gives 40 Hz, w·dt = 0.4 — stable.
	//
	// round(), not ceil(): 1/60 × 240 = 4.0000002, ceil gives 5
	// (300 Hz) instead of the intended 4 (240 Hz).
	int sub_count = (int)std::round(dt * 240.0f);
	sub_count = Math::clamp(sub_count, 1, 8);
	const float sub_dt = dt / (float)sub_count;

	for (int s = 0; s < sub_count; s++) {
		Vector3 total_force_world(0.0f, -m_mass * GRAVITY, 0.0f);
		total_force_world += drag_force_world;
		
		Vector3 total_torque_world(0.0f, 0.0f, 0.0f);

		const Vector3 omega_world = m_orientation.xform(m_angular_velocity);
		const Vector3 local_down = m_orientation.xform(Vector3(0.0f, -1.0f, 0.0f));

		// Snapshot compression at substep start so extra_corner_force
		// (ARB) sees consistent values for both sides of each axle.
		// Without this, the in-loop Gauss-Seidel update makes the second
		// corner read its opposite's post-update value — asymmetric ARB,
		// net vertical force on the axle (should be pure roll).
		float comp_snapshot[4];
		for (int i = 0; i < 4; i++) comp_snapshot[i] = m_comp_state[i];

		for (int i = 0; i < 4; i++) {
			const Vector3 body_c = m_suspension_mounts[i];
			const float axle_x = (i < 2) ? m_cg_to_front : -m_cg_to_rear;
			const float axle_z = (i == 0 || i == 2) ? -m_track_width * 0.5f : m_track_width * 0.5f;
			const int opposite = (i == 0) ? 1 : (i == 1) ? 0 : (i == 2) ? 3 : 2;

			// Moment arm from CG to the corner (axle position — unchanged).
			const Vector3 r = m_orientation.xform(Vector3(axle_x, body_c.y, axle_z));
			const Vector3 corner_vel_world = m_velocity + omega_world.cross(r);
			const float v_n = corner_vel_world.dot(cc[i].normal); // + = extending
			const float rate = -v_n;                            // + = compressing

			// --- Suspension force (from the compression STATE) --
			float suspension_f = 0.0f;
			float corner_downforce = 0.0f;
			if (cc[i].on_ground && !is_flipped) {
				const float k = configs[i]->spring_rate * spring_scale;
				const float comp = comp_snapshot[i];

				float F = k * comp; // static equilibrium lives in comp itself

				// Progressive bump stop (quadratic) — replaces the hard
				// cap cliff. The force rises smoothly through the stop, so a
				// bottom-out decelerates instead of kicking.
				const float bs_start = max_travel * 0.7f;
				if (comp > bs_start) {
					const float over = comp - bs_start;
					F += k * 8.0f * over * over / max_travel;
				}

				// Smooth damper blow-off (tanh) — same 6x static saturation
				// point as the genesis clamp, but no derivative wall.
				const float c = (rate > 0.0f) ? c_bump[i] : c_rebound[i];
                const float max_damper_force = static_corner_load[i] * 6.0f;
                // CORRECTED SIGN: damper adds force when compressing, subtracts when extending.
                F += max_damper_force * std::tanh((c * rate) / max_damper_force);

				F += extra_corner_force(i, comp, comp_snapshot[opposite]);

				// 12× static load ceiling. Unreachable in practice — the
				// progressive bump stop takes over well before. Runaway
				// guard only.
				F = Math::clamp(F, 0.0f, static_corner_load[i] * 12.0f);

				// Slew limit: 25% of ceiling per TICK, divided across
				// substeps so tick rate doesn't change the effective rate.
				// (The old `sub_dt * 240.0f` gave ~1.0 for any tick rate,
				// so at 60 Hz the total per-tick slew was 4 substeps ×
				// 0.25 = 100% of ceiling — no protection at all.)
				const float slew = 0.25f * static_corner_load[i] * 12.0f / (float)sub_count;
				F = Math::clamp(F, m_prev_susp_force[i] - slew, m_prev_susp_force[i] + slew);
				m_prev_susp_force[i] = F;

				// Landing budget: the physics-derived stopping force.
				// Below the natural spring force for gentle touchdowns —
				// only engages on real impacts.
				if (m_landing_cap[i] > 0.0f) {
					F = MIN(F, m_landing_cap[i]);
				}
				// Starting inside geometry (ramp lip under pitch): push out
				// gently instead of full travel + max force.
				if (cc[i].deep) {
					F = MIN(F, 2.0f * static_corner_load[i]);
				}

				suspension_f = F;
				corner_downforce = (i < 2) ? downforce_front * 0.5f : downforce_rear * 0.5f;
			} else {
				m_prev_susp_force[i] = 0.0f;
			}

			// Moment arm to the CONTACT PATCH, not the mount: on a slope the
			// patch sits forward of the axle, and mount-arm force
			// under-rotates the body into the hill 
			//
			const Vector3 r_contact = cc[i].contact_world - m_position;

			const Vector3 suspension_force_world = cc[i].normal * suspension_f;
			total_force_world += suspension_force_world;
			total_torque_world += r_contact.cross(suspension_force_world);

			if (corner_downforce > 0.0f) {
				const Vector3 downforce_world = local_down * corner_downforce;
				total_force_world += downforce_world;
				total_torque_world += r.cross(downforce_world);
			}

			const Vector3 contact_vel_world = m_velocity + omega_world.cross(r_contact);
			const Vector3 contact_vel_body = m_orientation.inverse().xform(contact_vel_world);

		   			// --- ABS & TCS MODULATION --
			float mod_drive_torque = drive_per_wheel[i];
			float mod_brake_torque = brake_per_wheel[i];

			// Signed slip: positive means wheel is spinning faster than
			// the vehicle IN THE DIRECTION OF TRAVEL. The tire model's
			// slip is forward-referenced, so in reverse (vx_body < 0)
			// the raw sign is inverted relative to drive direction.
			// Without this flip:
			//   reverse acceleration → negative slip → ABS fires (no
			//     effect, TCS misses → free wheelspin)
			//   reverse braking → positive slip → TCS fires (no effect,
			//     ABS misses → wheel lockup)
			// Flip so TCS always handles drive-slip and ABS always
			// handles brake-slip, regardless of travel direction.
			float prev_slip = m_wheel_outputs[i].slip_ratio;
			if (contact_vel_body.x < 0.0f) prev_slip = -prev_slip;

			// TCS gain. Equilibrium slip ≈ threshold + 1/gain — at 5 the
			// equilibrium sat at ~0.30 (past peak), at 15 it's ~0.19
			// (near peak). Higher gains track tighter but oscillate.
			// 15 is a reasonable compromise.
			constexpr float TCS_GAIN = 15.0f;
			constexpr float ABS_GAIN = 15.0f;

			// Skip TCS while launch control is active — drivetrain is
			// already capping torque to prevent spin. TCS here would
			// double-cut and stall the launch.
			const bool launch_active = m_drivetrain.is_valid()
					&& m_drivetrain->is_launch_control_active();

			if (m_tcs_enabled && !launch_active && prev_slip > m_tcs_slip_threshold) {
				const float slip_excess = prev_slip - m_tcs_slip_threshold;
				const float reduction = Math::clamp(1.0f - (slip_excess * TCS_GAIN), 0.1f, 1.0f);
				mod_drive_torque *= reduction;
			}

			if (m_abs_enabled && prev_slip < -m_abs_slip_threshold) {
				const float slip_excess = -prev_slip - m_abs_slip_threshold;
				const float reduction = Math::clamp(1.0f - (slip_excess * ABS_GAIN), 0.1f, 1.0f);
				mod_brake_torque *= reduction;
			}

			WheelInput in;
			in.dt = sub_dt;
			in.steer_angle = corner_steer[i];
			in.camber_angle = corner_camber_angle(i);
			in.angular_velocity = m_omega[i];
			in.friction_coefficient = m_base_friction;
			in.torque = mod_drive_torque;
			in.brake_torque = mod_brake_torque;
			in.vertical_load = suspension_f + corner_downforce;
			in.wheel_radius = m_wheel_radius;
			in.velocity_longitudinal = contact_vel_body.x;
			in.velocity_lateral = contact_vel_body.z;

			WheelOutput tire_out;
			if (rest_blend < 0.02f) {
				tire_out = WheelOutput();
			} else {
				tire_out = m_tires[i]->step(in);
			}
			m_wheel_outputs[i] = tire_out;

			// --- WHEEL SPIN INTEGRATION (Moved inside the loop for ABS/TCS) --
			if (!cc[i].on_ground) {
				m_omega[i] *= std::exp(-1.5f * sub_dt);
			}
			integrate_wheel_spin(i, tire_out.force_x, mod_drive_torque, mod_brake_torque, sub_dt, 1.0f);	

			const float cs = std::cos(corner_steer[i]);
			const float ss = std::sin(corner_steer[i]);
			const Vector3 tire_force_body(
				tire_out.force_x * cs - tire_out.force_y * ss,
				0.0f,
				tire_out.force_x * ss + tire_out.force_y * cs
			);
			const Vector3 tire_force_world = m_orientation.xform(tire_force_body);

			total_force_world += tire_force_world;
			total_torque_world += r_contact.cross(tire_force_world);

			// Self-aligning torque — a couple about body-up. Applied as a
			// pure torque (no lever arm) since moment_z is already
			// referenced to the contact patch.
			total_torque_world += m_orientation.xform(Vector3(0.0f, tire_out.moment_z, 0.0f));

			// Evolve the compression state kinematically (Bullet-style):
			// the wheel follows the corner; the spring sees a stable
			// integrator even when the scheduler rate is low.
			m_comp_state[i] = Math::clamp(m_comp_state[i] + rate * sub_dt, 0.0f, max_travel);
			m_corner_loads[i] = suspension_f + corner_downforce;
		}

		// --- Linear integration (per substep) --
		m_velocity += (total_force_world / m_mass) * sub_dt;

		// --- Chassis Collision Resolution (velocity impulses only, per substep) --
		if (!m_frame_contacts.empty()) {
			m_chassis_collider->resolve_contacts(
				m_frame_contacts, m_velocity, m_angular_velocity,
				m_position, m_orientation,
				m_mass, inverse_inertia(), m_chassis_friction
			);
		}

		m_position += m_velocity * sub_dt;

		// --- Angular integration (per substep) --
		const Vector3 torque_body_raw = m_orientation.inverse().xform(total_torque_world);
		// Mass-scaled yaw damping (matches T2b). m_inertia.y scales
		// with mass, so the damping coefficient must too, or damping
		// ratio falls ~2.5× on a 5000 kg bus → underdamped yaw, wobble.
		const float yaw_damping = -m_angular_velocity.y * 300.0f * (m_mass / 800.0f);
		const Vector3 damping_torque(0.0f, yaw_damping, 0.0f);
		const Vector3 torque_body = torque_body_raw + damping_torque;

		const Vector3 I_omega(
			m_inertia.x * m_angular_velocity.x,
			m_inertia.y * m_angular_velocity.y,
			m_inertia.z * m_angular_velocity.z
		);
		const Vector3 gyro = m_angular_velocity.cross(I_omega);
		const Vector3 inv_I = inverse_inertia();
		const Vector3 domega(
			(torque_body.x - gyro.x) * inv_I.x,
			(torque_body.y - gyro.y) * inv_I.y,
			(torque_body.z - gyro.z) * inv_I.z
		);
		m_angular_velocity += domega * sub_dt;

		// --- Quaternion integration (per substep) --
		const Vector3 delta_rot = m_angular_velocity * sub_dt;
		const float angle = delta_rot.length();
		if (angle > 1e-6f) {
			const Vector3 axis = delta_rot / angle;
			const Quaternion dq(axis, angle);
			m_orientation = (m_orientation * dq).normalized();
		}

		// Wheel spin integrates inside the corner loop above (TCS/ABS
		// already applied to mod_drive_torque / mod_brake_torque). Do
		// NOT integrate again here — a raw-torque second pass overwrites
		// the TCS cut and hides on AWD (where all four wheels have grip)
		// while RWD/FWD spin perpetually.
	}

	// --- Positional correction: ONCE per frame, never per substep ---
	// 0.5 m max push — a ramp sinking needs more than 5 cm to clear,
	// and 50 cm guarantees the pop-out in one frame instead of the
	// physics engine fighting it frame by frame.
	if (!m_frame_contacts.empty()) {
		m_chassis_collider->apply_positional_correction(
			m_frame_contacts, m_position, 0.2f, 0.01f, 0.5f
		);
	}

	apply_resistance(dt);

	// Post-integration low-speed snap. Same condition as the near-rest
	// regime above (coasting + h_speed < 0.1). Brings the car to a hard
	// stop instead of creeping under anti-creep damping.
	if (coasting && h_speed < 0.1f) {
		m_velocity.x = 0.0f;
		m_velocity.z = 0.0f;
		m_angular_velocity = Vector3(0.0f, 0.0f, 0.0f);
		for (int i = 0; i < 4; i++) {
			m_omega[i] = 0.0f;
		}
	}

	// Safety net: if car somehow falls below -10 m, snap back.
	if (m_position.y < -10.0f) {
		m_position.y = -m_suspension_mounts[0].y + m_wheel_radius + max_travel;
		m_velocity = Vector3(0.0f, 0.0f, 0.0f);
		m_angular_velocity = Vector3(0.0f, 0.0f, 0.0f);
		m_orientation = Quaternion();
		for (int i = 0; i < 4; i++) {
			m_omega[i] = 0.0f;
		}
	}

	// Upper bound — see T1 for rationale.
	if (m_position.y > 1000.0f) {
		m_position.y = -m_suspension_mounts[0].y + m_wheel_radius + max_travel;
		m_velocity.y = 0.0f;
	}
}

void VehicleBodyT2c::set_corner_tire(int p_index, const Ref<TireModel> &p_tire) {
	if (p_index >= 0 && p_index < 4) {
		m_tires[p_index] = p_tire;
	} else {
		ERR_PRINT("VehicleBodyT2c::set_corner_tire: index out of range (0-3)");
	}
}

Ref<TireModel> VehicleBodyT2c::get_corner_tire(int p_index) const {
	if (p_index >= 0 && p_index < 4) return m_tires[p_index];
	return Ref<TireModel>();
}

Vector3 VehicleBodyT2c::get_wheel_mount_position(int p_index) const {
	if (p_index >= 0 && p_index < 4) return m_suspension_mounts[p_index];
	return Vector3(0,0,0);
}

Vector3 VehicleBodyT2c::get_wheel_world_position(int p_index) const {
	if (p_index >= 0 && p_index < 4) return m_wheel_world_positions[p_index];
	return Vector3(0,0,0);
}
 void VehicleBodyT2c::reset() {
	VehicleBody::reset();
	m_angular_velocity = Vector3(0.0f, 0.0f, 0.0f);
	m_orientation = Quaternion();
	// Restore CG height to equilibrium — matches the constructor's
	// launch position. Without this, reset leaves m_position.y at
	// whatever it was when reset was called (may be mid-air or
	// underground). If the frontend sets position explicitly after
	// reset, this is redundant; if not, this is required.
	m_position.y = m_wheel_radius + m_suspension_travel - m_suspension_mounts[0].y;

	for (int i = 0; i < 4; i++) {
		m_comp_state[i] = 0.0f;
		m_prev_susp_force[i] = 0.0f;
		m_landing_cap[i] = 0.0f;
		m_airborne[i] = true;
		m_smoothed_normal[i] = Vector3(0, 1, 0);
	}
	m_prev_belly_dist = 1.0f;
}

float VehicleBodyT2c::get_wheel_radius() const {
	return m_wheel_radius;
}

float VehicleBodyT2c::get_suspension_travel() const {
	return m_suspension_travel;
}

float VehicleBodyT2c::get_camber_angle_for_corner(int p_index) const {
	return corner_camber_angle(p_index);
}