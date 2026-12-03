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
	// Default tires: V2 at all four corners.
	for (int i = 0; i < 4; i++) {
		Ref<TireModelV2> v2;
		v2.instantiate();
		m_tires[i] = v2;
	}

	// One cached ray query per corner — zero per-frame allocation.
	for (int i = 0; i < 4; i++) {
		m_ray_queries[i].instantiate();
		m_ray_queries[i]->set_collision_mask(1);
	}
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




// 
// 
// Corner helper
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

// 
// The physics step
// 
void VehicleBodyT2c::step(double p_delta) {
	const float dt = (float)p_delta;
	if (dt <= 0.0f) return;

	// Refresh derived inertias every step. Cheap (6 multiplies), and
	// immune to setter call order — the frontend sets mounts/track AFTER
	// set_wheel_base, which is what used to trigger this.
	update_derived_inertias();
    // --- NEAR-REST REGIME ---
	// Below 5 km/h (1.4 m/s) with no throttle (or fully stopped), fade all
	// dynamic forces to zero. This eliminates tire-model jitter, damper
	// flip-flop at zero crossing, and phantom steering forces from the
	// slip-angle formula's epsilon denominator. Spring forces stay active
	// so the car remains supported on its suspension.
	const float h_speed = std::sqrt(m_velocity.x * m_velocity.x + m_velocity.z * m_velocity.z);
	const bool coasting = (m_throttle < 0.01f && (m_brake_input < 0.01f || h_speed < 0.1f));
	const float rest_blend = coasting ? Math::clamp(h_speed / 1.4f, 0.0f, 1.0f) : 1.0f;

	for (int i = 0; i < 4; i++) {
		if (!m_tires[i].is_valid()) return;
	}

		const float max_travel = m_suspension_travel;

	// --- Drivetrain Step (Once per frame) ---
	std::array<float, 4> wheel_rpms;
	for (int i = 0; i < 4; i++) {
		wheel_rpms[i] = m_omega[i] * RPM_PER_RAD_S;
	}
	const DrivetrainResult dr = m_drivetrain->step(wheel_rpms, m_throttle, dt);



	// --- Aero forces (computed once per tick; applied per substep) ---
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
	const float steer_angle = m_steer_input * m_max_steer_angle;
	float corner_steer[4];
	for (int i = 0; i < 4; i++) {
		corner_steer[i] = corner_steer_angle(i, steer_angle) * rest_blend;
	}

	// Precompute per-wheel drive and brake torques once per tick.
	float drive_per_wheel[4];
	float brake_per_wheel[4];
	for (int i = 0; i < 4; i++) {
		drive_per_wheel[i] = dr.wheel_torque[i];

		const float bias = (i < 2) ? m_brake_bias : (1.0f - m_brake_bias);
		brake_per_wheel[i] = m_brake_input * m_max_brake_torque * bias;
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

	const float cast_start = 2.0f;
	const float cast_range = cast_start + m_wheel_radius + max_travel + 0.5f;
	const Vector3 down_dir = m_orientation.xform(Vector3(0, -1, 0));
	const float sweep_extra = Vector2(m_velocity.x, m_velocity.z).length() * dt;

	const Vector3 omega_world_pre = m_orientation.xform(m_angular_velocity);

	struct CornerContact {
		bool    on_ground;
		bool    deep;
		Vector3 contact_world;
		Vector3 normal;
	};
	CornerContact cc[4];
	WheelOutput tire_out[4];

	for (int i = 0; i < 4; i++) {
		const Vector3 body_c = m_suspension_mounts[i];
		// Cast at the AXLE position (geometry-derived), not the mount —
		// moments already use axles, so wheelbase/track changes now
		// propagate to the cast positions too.
		const float axle_x = (i < 2) ? m_cg_to_front : -m_cg_to_rear;
		const float axle_z = (i == 0 || i == 2) ? -m_track_width * 0.5f : m_track_width * 0.5f;
		const Vector3 cast_corner = m_position + m_orientation.xform(Vector3(axle_x, body_c.y, axle_z));

		cc[i].on_ground = false;
		cc[i].deep = false;
		cc[i].contact_world = cast_corner;
		cc[i].normal = m_orientation.xform(Vector3(0, 1, 0));

		if (m_space_rid.is_valid()) {
			m_ray_queries[i]->set_from(cast_corner - down_dir * cast_start);
			m_ray_queries[i]->set_to(cast_corner - down_dir * cast_start
					+ down_dir * (cast_range + sweep_extra));
			TypedArray<RID> exclude;
			exclude.append(m_chassis_rid);
			m_ray_queries[i]->set_exclude(exclude);

			const Dictionary hit = PhysicsServer3D::get_singleton()
					->space_get_direct_state(m_space_rid)
					->intersect_ray(m_ray_queries[i]);

			if (hit.size() > 0) {
				const Vector3 hit_pos = hit["position"];
				const Vector3 hit_normal = ((Vector3)hit["normal"]).normalized();
				const float d = down_dir.dot(hit_pos - (cast_corner - down_dir * cast_start));

				//  COMPRESSION MATH
				// The corner's height above the hit point is (d - cast_start).
				const float corner_above_ground = d - cast_start;
				
				// Suspension compression = (Max Extension) - (Current Extension)
				const float raw_comp = (m_wheel_radius + max_travel) - corner_above_ground;

				const float tol = max_travel * 0.05f; // was a fixed 0.01
				if (raw_comp >= -tol) {
					cc[i].on_ground = true;
					cc[i].contact_world = hit_pos;
					cc[i].normal = hit_normal;
					cc[i].deep = (d < m_wheel_radius * 0.5f);

					// Re-sync compression state (snap kills drift; kinematic
					// evolution between syncs happens per substep below).
					m_comp_state[i] = CLAMP(raw_comp, 0.0f, max_travel);

					// Rate-limited normal smoothing (120 deg/s) — kills
					// trimesh facet-boundary flicker without lagging real
					// slope changes.
					Vector3 n = hit_normal;
					if (n.dot(-down_dir) < 0.0f) n = -n;
					const float max_step = Math::deg_to_rad(120.0f) * dt;
					const float ang = m_smoothed_normal[i].angle_to(n);
					m_smoothed_normal[i] = (ang <= max_step || ang < 1e-5f)
							? n : m_smoothed_normal[i].slerp(n, max_step / ang).normalized();

					// Landing energy budget: constant force that dissipates
					// the corner's vertical KE over 0.8*travel. Physically
					// the right force — and it can never launch the car.
					const Vector3 r_pre = m_orientation.xform(Vector3(axle_x, body_c.y, axle_z));
					const Vector3 cv_pre = m_velocity + omega_world_pre.cross(r_pre);
					const float v_close = -cv_pre.dot(m_smoothed_normal[i]);
					if (m_airborne[i] && v_close > 3.0f) {
						m_landing_cap[i] = (0.25f * m_mass * v_close * v_close)
								/ (2.0f * 0.8f * max_travel);
					}
					m_airborne[i] = false;
				}
			}
		}
		if (!cc[i].on_ground) {
			m_airborne[i] = true;
			m_landing_cap[i] = 0.0f;
			m_prev_susp_force[i] = 0.0f;
			m_smoothed_normal[i] = m_orientation.xform(Vector3(0, 1, 0));
		}

		m_corner_compressions[i] = m_comp_state[i];
		m_wheel_world_positions[i] = cc[i].on_ground
				? cc[i].contact_world + cc[i].normal * m_wheel_radius
				: cast_corner + down_dir * max_travel;

		// Rest bypass: stateful tires (V4) still advance once per tick.
		if (rest_blend < 0.02f && m_tires[i].is_valid()) {
			m_tires[i]->idle_step(dt);
		}
	}	
		// --- BELLY RAY (Anti-Sinking), once per tick ---
	// Damped + mass-scaled (was a pure undamped constant-stiffness spring —
	// a second oscillator that injected energy on hard compression and
	// felt different for every vehicle mass).
	float belly_push = 0.0f;
	if (m_space_rid.is_valid()) {
		Vector3 ray_start = m_position;
		Vector3 ray_end = m_position + Vector3(0, -1.0f, 0);
		Ref<PhysicsRayQueryParameters3D> b_query = PhysicsRayQueryParameters3D::create(ray_start, ray_end);
		b_query->set_collision_mask(1);

		if (m_chassis_rid.is_valid()) {
			TypedArray<RID> exclude;
			exclude.append(m_chassis_rid);
			b_query->set_exclude(exclude);
		}

		Dictionary b_result = PhysicsServer3D::get_singleton()->space_get_direct_state(m_space_rid)->intersect_ray(b_query);
		if (b_result.size() > 0) {
			const Vector3 hit_pos = b_result["position"];
			const float prev_dist = m_prev_belly_dist; // read BEFORE overwrite
			const float dist = m_position.y - hit_pos.y;
			m_prev_belly_dist = dist;
			if (dist < 0.2f) {
				const float k_belly = 20000.0f * (m_mass / 800.0f);
				const float c_belly = 0.4f * std::sqrt(k_belly * m_mass);
				const float pen_rate = (prev_dist - dist) / dt; // + = separating
				const float max_push = m_mass * GRAVITY * 1.2f;
				belly_push = Math::clamp(k_belly * (0.2f - dist) - c_belly * pen_rate, 0.0f, max_push);
			}
		}
	}

	const Vector3 car_up = m_orientation.xform(Vector3(0, 1, 0));
	const bool is_flipped = car_up.y < 0.0f;

	// --- FIXED-RATE SUBSTEPS ---
	// Suspension natural frequency is ~15.8 rad/s (mass-invariant thanks
	// to the spring scaling). Semi-implicit Euler needs w*dt < 2, so the
	// scheduler's 5 Hz LOD floor was UNSTABLE (w*dt = 3.2 — growing
	// oscillation). Substepping the INTEGRATOR at up to 240 Hz makes T2c
	// stable at any scheduler frequency; the cast in PASS 1 still runs once
	// per tick (measurement rate), which is all it needs. Cap of 8 bounds
	// cost: worst case (dt = 0.2 s) still gives 40 Hz, w*dt = 0.4 — stable.
	int sub_count = (int)std::ceil(dt * 240.0f);
	sub_count = Math::clamp(sub_count, 1, 8);
	const float sub_dt = dt / (float)sub_count;

	for (int s = 0; s < sub_count; s++) {
		Vector3 total_force_world(0.0f, -m_mass * GRAVITY, 0.0f);
		total_force_world += drag_force_world;
		total_force_world.y += belly_push;
		Vector3 total_torque_world(0.0f, 0.0f, 0.0f);

		const Vector3 omega_world = m_orientation.xform(m_angular_velocity);
		const Vector3 local_down = m_orientation.xform(Vector3(0.0f, -1.0f, 0.0f));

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

			// --- Suspension force (from the compression STATE) ---
			float suspension_f = 0.0f;
			float corner_downforce = 0.0f;
			if (cc[i].on_ground && !is_flipped) {
				const float k = configs[i]->spring_rate * spring_scale;
				const float comp = m_comp_state[i];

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
				// point as the old hard clamp, but no derivative wall.
				const float c = (rate > 0.0f) ? c_bump[i] : c_rebound[i];
                const float max_damper_force = static_corner_load[i] * 6.0f;
                // CORRECTED SIGN: damper adds force when compressing, subtracts when extending.
                F += max_damper_force * std::tanh((c * rate) / max_damper_force);

				F += extra_corner_force(i, comp, m_comp_state[opposite]);

				// Ceiling 8x -> 12x, but unreachable behind the progressive
				// stop — a runaway guard, not a wall.
				F = Math::clamp(F, 0.0f, static_corner_load[i] * 12.0f);

				// Slew limit: dF/dt bounded at 25% of ceiling per 240 Hz
				// substep. THE global anti-explosion device: no cast
				// degeneracy, normal flip, or lip hit can inject force
				// faster than this, regardless of what PASS 1 reports.
				const float slew = 0.25f * static_corner_load[i] * 12.0f * (sub_dt * 240.0f);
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

			const Vector3 suspension_force_world = cc[i].normal * suspension_f;
			total_force_world += suspension_force_world;
			total_torque_world += r.cross(suspension_force_world);

			if (corner_downforce > 0.0f) {
				const Vector3 downforce_world = local_down * corner_downforce;
				total_force_world += downforce_world;
				total_torque_world += r.cross(downforce_world);
			}

			const Vector3 r_contact = cc[i].contact_world - m_position;
			const Vector3 contact_vel_world = m_velocity + omega_world.cross(r_contact);
			const Vector3 contact_vel_body = m_orientation.inverse().xform(contact_vel_world);

			WheelInput in;
			in.dt = sub_dt;
			in.steer_angle = corner_steer[i];
			in.camber_angle = corner_camber_angle(i);
			in.angular_velocity = m_omega[i];
			in.friction_coefficient = m_base_friction;
			in.torque = drive_per_wheel[i];
			in.brake_torque = brake_per_wheel[i];
			in.vertical_load = suspension_f + corner_downforce;
			in.wheel_radius = m_wheel_radius;
			in.velocity_longitudinal = contact_vel_body.x;
			in.velocity_lateral = contact_vel_body.z;

			WheelOutput tire_out;
			if (rest_blend < 0.02f) {
				tire_out = WheelOutput(); // idle_step already ran in PASS 1
			} else {
				tire_out = m_tires[i]->step(in);
			}
			m_wheel_outputs[i] = tire_out;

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

			// Self-aligning torque (moment_z) as a couple about body-up.
			// Every tier previously computed it and dropped it.
			total_torque_world += m_orientation.xform(Vector3(0.0f, tire_out.moment_z, 0.0f));

			// Evolve the compression state kinematically (Bullet-style):
			// the wheel follows the corner; the spring sees a stable
			// integrator even when the scheduler rate is low.
			m_comp_state[i] = Math::clamp(m_comp_state[i] + rate * sub_dt, 0.0f, max_travel);
			m_corner_loads[i] = suspension_f + corner_downforce;
		}

		// --- Linear integration (per substep) ---
		m_velocity += (total_force_world / m_mass) * sub_dt;
		m_position += m_velocity * sub_dt;

		// --- Angular integration (per substep) ---
		const Vector3 torque_body_raw = m_orientation.inverse().xform(total_torque_world);
		const float yaw_damping = -m_angular_velocity.y * 300.0f;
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

		// --- Quaternion integration (per substep) ---
		const Vector3 delta_rot = m_angular_velocity * sub_dt;
		const float angle = delta_rot.length();
		if (angle > 1e-6f) {
			const Vector3 axis = delta_rot / angle;
			const Quaternion dq(axis, angle);
			m_orientation = (m_orientation * dq).normalized();
		}

		// --- Wheel spin (per substep) ---
		for (int i = 0; i < 4; i++) {
			// Airborne wheel-speed decay: without it, wheels spun up in
			// mid-air land at full slip and spike the tire force on
			// touchdown (the tire half of ramp launches).
			if (!cc[i].on_ground) {
				m_omega[i] *= std::exp(-1.5f * sub_dt);
			}
			integrate_wheel_spin(i, m_wheel_outputs[i].force_x,
					drive_per_wheel[i], brake_per_wheel[i], sub_dt, 1.0f);
		}
	}

	apply_resistance(dt);

	// Post-integration low-speed snap (unchanged semantics).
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

// Just in case these were also cut off:
void VehicleBodyT2c::reset() {
	VehicleBody::reset();
	m_angular_velocity = Vector3(0.0f, 0.0f, 0.0f);
	m_orientation = Quaternion();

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