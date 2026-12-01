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

	// Spherecast query, instantiated once and reused every step().
	// Zero per-frame allocation — the old raycast allocated a new
	// PhysicsRayQueryParameters3D per wheel per step (4 allocs/frame).
	m_sphere_shape.instantiate();
	m_sphere_shape->set_radius(m_wheel_radius);
	m_cast_query.instantiate();
	m_cast_query->set_shape(m_sphere_shape);
	m_cast_query->set_collision_mask(1);
	if (m_chassis_rid.is_valid()) {
		TypedArray<RID> exclude;
		exclude.append(m_chassis_rid);
		m_cast_query->set_exclude(exclude);
	}
	float max_travel = 0.3f; // Matches the value in step()
	m_position.y = m_wheel_radius + max_travel - m_suspension_mounts[0].y;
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

	// ---  Force and torque accumulators ---
	Vector3 total_force_world(0.0f, -m_mass * GRAVITY, 0.0f);
	Vector3 total_torque_world(0.0f, 0.0f, 0.0f);

	// --- Aero forces ---
	const float speed_sq = m_velocity.length_squared();
	float downforce_front = 0.0f;
	float downforce_rear = 0.0f;

	if (speed_sq > 0.01f) {
		const float q = 0.5f * AIR_DENSITY * speed_sq;
		
		// 1. Drag (opposes motion)
		const float drag_mag = q * m_drag_coefficient * m_frontal_area;
		const Vector3 vel_dir = m_velocity.normalized();
		total_force_world += -vel_dir * drag_mag;

		// 2. Downforce (Applied at the axles later, not the center)
		const float total_downforce = q * m_downforce_coefficient * m_frontal_area;
		
		// 3. exposed aero
		float front_balance =  m_aero_balance;
	    	
		downforce_front = total_downforce * front_balance;
		downforce_rear = total_downforce * (1.0f - front_balance);
	}

	// ---  World-frame angular velocity ---
	Vector3 omega_world = m_orientation.xform(m_angular_velocity);

	// ---  Steering ---
	const float steer_angle = m_steer_input * m_max_steer_angle;

	// Precompute per-wheel drive and brake torques once. Both the tire input
	// (in.torque / in.brake_torque) and the wheel-spin integrator below
	// consume these; duplicating the calculation is a consistency hazard.
	float drive_per_wheel[4];
	float brake_per_wheel[4];
	for (int i = 0; i < 4; i++) {
		float drive_mult = 0.0f;
		if (m_drive_layout == 0) drive_mult = 0.25f;
		else if (m_drive_layout == 1 && i >= 2) drive_mult = 0.5f;
		else if (m_drive_layout == 2 && i < 2) drive_mult = 0.5f;
		drive_per_wheel[i] = m_throttle * m_max_engine_torque * drive_mult;

		const float bias = (i < 2) ? m_brake_bias : (1.0f - m_brake_bias);
		brake_per_wheel[i] = m_brake_input * m_max_brake_torque * bias;
	}

	CornerConfigT2c *configs[4] = {
		&m_front_left, &m_front_right, &m_rear_left, &m_rear_right
	};
 	const float max_suspension_travel = m_suspension_travel;
	
	struct CornerContact {
		bool    on_ground;
		float   compression;
		Vector3 contact_world;
		Vector3 contact_normal;
	};
	CornerContact cc[4];
	WheelOutput tire_out[4];

    	// --- PASS 1: SPHERECAST via cast_motion ---
	// intersect_shape does NOT sweep and returns no contact data (only
	// collider/rid/shape). cast_motion returns [safe, unsafe] fractions
	// of a motion vector — exactly "how far can this sphere travel along
	// the suspension axis before hitting ground."
	//
	// We cast from cast_top (2m above mount) down by cast_range. The
	// sphere center travels cast_range; contact happens when the sphere
	// surface touches ground. From the unsafe fraction we compute the
	// sphere center position at first contact, then derive compression.
	//
	// THREAD SAFETY: space_get_direct_state() queries are main-thread /
	// physics-thread only. If SimulationScheduler ever steps vehicles
	// from WorkerThreadPool, this must be pinned. See gotchas.md #8.
	const Vector3 down_dir = m_orientation.xform(Vector3(0, -1, 0));

	if (m_sphere_shape->get_radius() != m_wheel_radius) {
		m_sphere_shape->set_radius(m_wheel_radius);
	}

	if (m_chassis_rid.is_valid()) {
		TypedArray<RID> exclude;
		exclude.append(m_chassis_rid);
		m_cast_query->set_exclude(exclude);
	}

	const float cast_range = 2.0f + m_wheel_radius + max_suspension_travel + 0.5f;

	for (int i = 0; i < 4; i++) {
		const Vector3 body_c = m_suspension_mounts[i];
		const Vector3 corner_world = m_position + m_orientation.xform(body_c);

		cc[i].on_ground = false;
		cc[i].compression = 0.0f;
		cc[i].contact_world = corner_world;
		cc[i].contact_normal = Vector3(0.0f, 1.0f, 0.0f);

		if (m_space_rid.is_valid()) {
			// cast_motion: shape starts at cast_top, moves down by cast_range.
			// Returns [safe_fraction, unsafe_fraction] in [0, 1].
			// safe = max travel without collision; unsafe = min travel with collision.
			const Vector3 cast_top = corner_world - down_dir * 2.0f;

			Transform3D start_xform;
			start_xform.origin = cast_top;
			m_cast_query->set_transform(start_xform);
			m_cast_query->set_motion(down_dir * cast_range);

			PackedFloat32Array fractions = PhysicsServer3D::get_singleton()
					->space_get_direct_state(m_space_rid)
					->cast_motion(m_cast_query);

			if (fractions.size() >= 2) {
				const float safe_frac = fractions[0];
				const float unsafe_frac = fractions[1];

				// Sphere center at first contact:
				// traveled = unsafe_frac * cast_range from cast_top.
				const Vector3 contact_center = cast_top + down_dir * (unsafe_frac * cast_range);

				// Compression: how far the sphere center has risen past
				// the full-droop position, measured along suspension axis.
				// Full droop: center = corner_world + down_dir * (radius + travel)
				// Contact:     center = contact_center
				// compression = (radius + travel) - distance_along_axis(contact_center - corner_world)
				const float center_height = down_dir.dot(contact_center - corner_world);
				const float raw_comp = (m_wheel_radius + max_suspension_travel) - center_height;

				constexpr float CONTACT_TOLERANCE = 0.01f;
				if (raw_comp >= -CONTACT_TOLERANCE) {
					cc[i].on_ground = true;
					cc[i].compression = Math::clamp(raw_comp, 0.0f, max_suspension_travel);

					// Contact point on ground surface: sphere center pulled
					// back toward ground by radius along the ground normal.
					// We don't have the normal from cast_motion, so raycast
					// from the sphere center downward to get it.
					const Vector3 ray_start = contact_center;
					const Vector3 ray_end = contact_center + down_dir * (m_wheel_radius + 0.1f);
					Ref<PhysicsRayQueryParameters3D> nquery = PhysicsRayQueryParameters3D::create(ray_start, ray_end);
					nquery->set_collision_mask(1);
					if (m_chassis_rid.is_valid()) {
						TypedArray<RID> exclude;
						exclude.append(m_chassis_rid);
						nquery->set_exclude(exclude);
					}
					Dictionary nresult = PhysicsServer3D::get_singleton()
							->space_get_direct_state(m_space_rid)
							->intersect_ray(nquery);
					if (nresult.size() > 0) {
						cc[i].contact_world = nresult["position"];
						cc[i].contact_normal = nresult["normal"];
					} else {
						// Shouldn't happen (cast_motion hit but ray missed) —
						// fallback to straight-down normal.
						cc[i].contact_world = contact_center - down_dir * m_wheel_radius;
						cc[i].contact_normal = -down_dir;
					}
				}
			}
		}

		m_corner_compressions[i] = cc[i].compression;

		if (cc[i].on_ground) {
			m_wheel_world_positions[i] = cc[i].contact_world + (cc[i].contact_normal * m_wheel_radius);
		} else {
			m_wheel_world_positions[i] = corner_world + (down_dir * max_suspension_travel);
		}
	}
	// --- PASS 2: FORCES ---
	for (int i = 0; i < 4; i++) {
		const Vector3 body_c = m_suspension_mounts[i];
		const Vector3 corner_world = m_position + m_orientation.xform(body_c);
		
		const float compression = cc[i].compression;
		const bool on_ground = cc[i].on_ground;
		const Vector3 contact_normal = cc[i].contact_normal;
		
		const int opposite = (i == 0) ? 1 : (i == 1) ? 0 : (i == 2) ? 3 : 2;
		const float extra_force = extra_corner_force(i, compression, cc[opposite].compression);

		// Moment arm from CG to the corner. Use AXLE position (cg_front /
		// cg_rear) for the X component, not the mount position. The mount
		// is where the raycast originates, but the physics moment must
		// use the true axle location. If mounts are hardcoded at ±1.3
		// but wheelbase is 5.2 (cg_to_front = 2.6), using mount X would
		// halve the pitch moment — bus becomes pitch-unstable.
		const float axle_x = (i < 2) ? m_cg_to_front : -m_cg_to_rear;
		const float axle_z = (i == 0 || i == 2) ? -m_track_width * 0.5f : m_track_width * 0.5f;
		const Vector3 r = m_orientation.xform(Vector3(axle_x, body_c.y, axle_z));
		const Vector3 corner_vel_world = m_velocity + omega_world.cross(r);
		const float corner_vel_y = corner_vel_world.y;

		// Damper force clamp. Real dampers have valve blow-off: beyond a
		// threshold force the valve opens and force saturates. Without
		// this, the default damper_bump = 15,000 Ns/m × a 10 m/s impact
		// produces 150,000 N per corner, sending the chassis into orbit
		// after every landing.
		// Scale with static corner load so heavy vehicles (bus, truck)
		// don't ride the clamp as their primary spring. 6x static corner
		// load ≈ 12 kN for the default 800 kg car — same as before.
		const float static_corner_load = get_static_load(i, m_mass, m_cg_to_front, m_cg_to_rear, m_wheel_base);
		const float max_damper_force = static_corner_load * 6.0f;
		// Damper scale: keep the damping ratio constant as mass changes.
		// If you apply PATCH 3 (springs scale linearly with mass), use
		// LINEAR scaling here too — sqrt() would underdamp the bus, since
		// critical damping scales with mass when k does.
		//   linear:  damper_scale = m_mass / 800.0f      (with PATCH 3)
		//   sqrt:    damper_scale = std::sqrt(m_mass / 800.0f)  (without PATCH 3)
		const float damper_scale = m_mass / 800.0f;
		const float c_bump    = configs[i]->damper_bump    * damper_scale;
		const float c_rebound = configs[i]->damper_rebound * damper_scale;

		float damper_f;
		if (corner_vel_y > 0.0f) {
			damper_f = Math::clamp(-c_rebound * corner_vel_y,
					-max_damper_force, max_damper_force);
		} else {
			damper_f = Math::clamp(-c_bump * corner_vel_y,
					-max_damper_force, max_damper_force);
		}
		// --- Tire load + forces (suspension and downforce are separate) ---
		float suspension_f = 0.0f;
		float corner_downforce = 0.0f;
		
		Vector3 car_up = m_orientation.xform(Vector3(0, 1, 0));
		bool is_flipped = car_up.y < 0.0f;

		if (on_ground && !is_flipped) {
			// Spring scale: keep static ride height constant as mass
			// changes. Springs are tuned for 800 kg; a bus needs
			// proportionally stiffer springs to sit at the same height.
			const float spring_scale = m_mass / 800.0f;
			const float k = configs[i]->spring_rate * spring_scale;

			float static_comp = get_static_load(i, m_mass, m_cg_to_front, m_cg_to_rear, m_wheel_base) / k;
			float total_comp = compression + static_comp;
			suspension_f = k * total_comp + damper_f + extra_force;
			if (suspension_f < 0.0f) suspension_f = 0.0f;
			// Bump stop. Cap total suspension force (spring + damper + ARB)
			// so a hard landing can't launch the car. The damper clamp
			// above handles the damper term; this caps the total in case
			// spring + ARB also peak together. 8x static corner load
			// ≈ 16 kN for the default 800 kg car — same as before, but
			// scales so a bus doesn't live on the cap.
			const float max_suspension_force = static_corner_load * 8.0f;
			if (suspension_f > max_suspension_force) suspension_f = max_suspension_force;
			
			corner_downforce = (i < 2) ? (downforce_front * 0.5f) : (downforce_rear * 0.5f);
		}
		
		// Grip sees BOTH suspension and aero load
		float tire_load = suspension_f + corner_downforce;
		m_corner_loads[i] = tire_load;

		// 1. Suspension force (pushes chassis UP from the wheels)
		const Vector3 suspension_force_world = contact_normal * suspension_f;
		total_force_world  += suspension_force_world;
		total_torque_world += r.cross(suspension_force_world);

		// 2. Aero downforce (pushes chassis DOWN toward the ground)
		if (corner_downforce > 0.0f) {
			const Vector3 local_down = m_orientation.xform(Vector3(0.0f, -1.0f, 0.0f));
			const Vector3 downforce_world = local_down * corner_downforce;
			total_force_world  += downforce_world;
			total_torque_world += r.cross(downforce_world);
		}

		const Vector3 contact_world = cc[i].contact_world;
		const Vector3 r_contact = contact_world - m_position;
		const Vector3 contact_vel_world = m_velocity + omega_world.cross(r_contact);
		const Vector3 contact_vel_body = m_orientation.inverse().xform(contact_vel_world);

		// Fade steering at rest so the tire model never sees slip-angle from
		// a phantom steering input on a stopped car.
		const float corner_steer = corner_steer_angle(i, steer_angle) * rest_blend;

		// Wheel Inputs
		WheelInput in;
		in.dt = dt;
		in.steer_angle = corner_steer;
		in.camber_angle = corner_camber_angle(i);
		in.angular_velocity = m_omega[i];
		in.friction_coefficient = m_base_friction;
		in.torque = drive_per_wheel[i];
		in.brake_torque = brake_per_wheel[i];	
		in.vertical_load = tire_load;
		in.wheel_radius = m_wheel_radius;
		in.velocity_longitudinal = contact_vel_body.x;
		in.velocity_lateral = contact_vel_body.z;

		if (rest_blend < 0.02f) {
			// At rest. Bypass tire model's force computation — no force,
			// no telemetry noise. But still call idle_step so stateful
			// tires (V4 thermal) keep updating their internal state.
			// Without this, a hot tire at rest freezes at 150°C forever.
			tire_out[i] = WheelOutput();
			m_wheel_outputs[i] = WheelOutput();
			if (m_tires[i].is_valid()) m_tires[i]->idle_step(dt);
		} else {
			tire_out[i] = m_tires[i]->step(in);
			m_wheel_outputs[i] = tire_out[i];
		}

		const float cs = std::cos(corner_steer);
		const float ss = std::sin(corner_steer);
		const Vector3 tire_force_body(
			tire_out[i].force_x * cs - tire_out[i].force_y * ss,
			0.0f,
			tire_out[i].force_x * ss + tire_out[i].force_y * cs
		);
		const Vector3 tire_force_world = m_orientation.xform(tire_force_body);

		total_force_world += tire_force_world;
		total_torque_world += r_contact.cross(tire_force_world);
	} 
	
  			
		// --- BELLY RAY (Anti-Sinking) ---
	if (m_space_rid.is_valid()) {
		Vector3 ray_start = m_position;
		Vector3 ray_end = m_position + Vector3(0, -1.0f, 0);
		Ref<PhysicsRayQueryParameters3D> b_query =  PhysicsRayQueryParameters3D::create(ray_start, ray_end);
		b_query->set_collision_mask(1);

		// Exclude the chassis's own collider. Without this, if the chassis
		// has a collider on layer 1, the belly ray hits the car itself at
		// the CG height (a constant small distance), and the resulting
		// fixed upward force makes the car hover permanently. Matches the
		// suspension-ray exclusion pattern above.
		if (m_chassis_rid.is_valid()) {
			TypedArray<RID> exclude;
			exclude.append(m_chassis_rid);
			b_query->set_exclude(exclude);
		}

		Dictionary b_result = PhysicsServer3D::get_singleton()->space_get_direct_state(m_space_rid)->intersect_ray(b_query);
					if (b_result.size() > 0) {
				Vector3 hit_pos = b_result["position"];
				float dist = m_position.y - hit_pos.y;
				if (dist < 0.2f) {
					// Cap must exceed vehicle weight or a flipped car sinks
					// through the floor. 1.2x weight gives margin for the
					// spring-like approach without launching the car.
					float push_force = (0.2f - dist) * 20000.f;
					const float max_push = m_mass * GRAVITY * 1.2f;
					if (push_force > max_push) push_force = max_push;
					total_force_world.y += push_force;
				}
			}
	}
		// ---  Linear integration ---
	// (belly ray must run BEFORE this so its force acts this frame)
	m_velocity += (total_force_world / m_mass) * dt;
	apply_resistance(dt);
	m_position += m_velocity * dt;
	 
    // Post-integration low-speed snap. Narrow condition: fires ONLY when
// the driver is coasting (no throttle AND no brake) AND the car is
// essentially stopped (< 0.05 m/s, not the old 0.3 m/s). Previous
// threshold was too aggressive — during slow throttle ramp-up the
// car could briefly stay below 0.3 m/s and the snap would zero it
// every frame, producing a permanent stall. At 0.05 m/s, even one
// frame of tire force escapes the snap zone immediately.
//
// Three mechanisms now cover three cases with no overlap:
//   - Throttle pressed: no snap (car accelerates)
//   - Brake pressed: no snap; integrate_wheel_spin's static lock handles it
//   - Coasting to stop: snap fires at 0.05 m/s and holds
if (coasting && h_speed < 0.1f) {
    m_velocity.x = 0.0f;
    m_velocity.z = 0.0f;
    m_angular_velocity = Vector3(0.0f, 0.0f, 0.0f);
    for (int i = 0; i < 4; i++) {
        m_omega[i] = 0.0f;
    }
}


     

	// Safety net:  if ca somehow falls bellow - 10 m, it snaps back to equelibrium
    if (m_position.y < -10.0f) {
    m_position.y = -m_suspension_mounts[0].y + m_wheel_radius + max_suspension_travel;
    m_velocity = Vector3(0.0f, 0.0f, 0.0f);
    m_angular_velocity = Vector3(0.0f, 0.0f, 0.0f);
    m_orientation = Quaternion();       // identity
    for (int i = 0; i < 4; i++) {
        m_omega[i] = 0.0f;
    }
   
}
	// ---  Angular integration ---
	const Vector3 torque_body_raw = m_orientation.inverse().xform(total_torque_world);

	
	// Yaw-only damping. Roll and pitch are damped by the suspension's own
	// damper forces (which act at each corner and produce the correct
	// torques). Applying this damping to all three axes double-damps roll
	// and pitch, killing the natural oscillation that real cars have.
	const float linear_speed = m_velocity.length();
	const float yaw_damping = -m_angular_velocity.y * 300.0f;  // aero + bearing only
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
		m_angular_velocity += domega * dt;

	
	// ---  Quaternion integration ---
	const Vector3 delta_rot = m_angular_velocity * dt;
	const float angle = delta_rot.length();
	if (angle > 1e-6f) {
		const Vector3 axis = delta_rot / angle;
		const Quaternion dq(axis, angle);
		m_orientation = (m_orientation * dq).normalized();
    
	}
	// ---  Wheel spin (from base) ---
	for (int i = 0; i < 4; i++) {
		integrate_wheel_spin(i, tire_out[i].force_x,
				drive_per_wheel[i], brake_per_wheel[i], dt, 1.0f);
	}

			
}
	


// -
// Tire selection
// 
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