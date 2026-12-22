#include "vehicle_body_t2b.h"

#include <array>
#include <cmath>
#include <algorithm>
#include <cstdio>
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
	Vector3 half_extents((m_wheel_base * 0.3f), 0.12f, (m_track_width * 0.35f));
	// Shift box down so box bottom = -0.39 (max-compression wheel bottom),
	// not -0.17 (22 cm too high). Box now catches belly landings at the
	// correct height instead of letting wheels sink 22 cm underground.
	// -0.27 = -(max_comp_wheel_bottom) + box_half_y = 0.39 - 0.12.
	Vector3 box_offset((m_cg_to_front - m_cg_to_rear) * 0.5f, -0.27f, 0.0f);
	m_chassis_collider->setup_simple(half_extents, box_offset);

	// Belly plate disabled. Box bottom is at -0.39 (max-compression wheel
	// bottom), so the box now handles belly landings. Deep penetrations
	// (> 5 cm) get stiff resolve via the depth threshold in
	// chassis_collider.cpp — no separate belly shape needed.

	// 2. Default tires: V2 at all four corners.
	for (int i = 0; i < 4; i++) {
		Ref<TireModelV2> v2;
		v2.instantiate();
		m_tires[i] = v2;
	}

	// 3. Raycast probes
	// Mask 1|2: track surface (layer 1) + ramps (layer 2), matching T2c.
	// 0xFFFFFFFF was hitting invisible colliders on other layers (triggers,
	// hidden ramp shafts) → phantom ray hits → abrupt stops on straight.
	for (int i = 0; i < 4; i++) {
		m_ray_queries[i].instantiate();
		m_ray_queries[i]->set_collision_mask(1 | 2);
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
	ClassDB::bind_method(D_METHOD("set_debug_enabled", "enabled"), &VehicleBodyT2b::set_debug_enabled);
	ClassDB::bind_method(D_METHOD("get_debug_enabled"), &VehicleBodyT2b::get_debug_enabled);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "debug_enabled"), "set_debug_enabled", "get_debug_enabled");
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
		m_airborne[i] = true;
	}
		for (int i = 0; i < 4; i++) {
		m_tcs_blend[i] = 1.0f;
	}
	m_velocity.y = 0.0f;
	m_idle_blend = 0.0f;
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
	// T2a feeds duplicated axle RPMs (front, front, rear, rear) and the
	// engine RPM is stable. T2b was feeding per-wheel RPMs, and when TCS
	// cuts torque to one wheel but not the other, the drivetrain saw
	// inconsistent inputs → engine RPM hunting. Average per axle so the
	// drivetrain sees the same format T2a does.
	const float front_rpm = (m_omega[0] + m_omega[1]) * 0.5f * RPM_PER_RAD_S;
	const float rear_rpm  = (m_omega[2] + m_omega[3]) * 0.5f * RPM_PER_RAD_S;
	std::array<float, 4> wheel_rpms = { front_rpm, front_rpm, rear_rpm, rear_rpm };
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

	// Idle fade: when stopped with no input, blend suspension toward
	// static equilibrium and damp dynamic motion. This removes phantom
	// suspension forces from ray noise / limit cycles at idle without
	// affecting driving (blend drops to 0 as soon as throttle/speed rises).
	// Idle condition is only true when truly parked. 0.1 m/s threshold
	// (was 0.6) — at 0.5 m/s the blend was still active and damping
	// velocity while the wheels spun. Hard cut to 0 when leaving idle:
	// otherwise the velocity damping and compression lerp fight
	// acceleration for ~1 second after pressing throttle. That's the
	// shaking and the massive wheelspin.
	const bool idle_cond = (m_throttle < 0.01f && m_brake_input < 0.01f
		&& h_speed < 0.1f && std::fabs(m_velocity.y) < 0.5f);
	const float idle_target = idle_cond ? 1.0f : 0.0f;

	// Ramp OUT fast (20 Hz) but not instant — 0.05 s to fully clear.
	// Instant cut caused a one-frame force spike because compression
	// jumped from equilibrium to raycast in a single tick. Fast ramp
	// gives the lerp time to blend while still clearing before any
	// meaningful acceleration occurs.
	const float idle_rate = idle_cond ? 5.0f : 20.0f;
	m_idle_blend = Math::lerp(m_idle_blend, idle_target,
		1.0f - std::exp(-idle_rate * dt));

	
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

			// WORLD-DOWN ray (reverted from chassis-down). Chassis-down
		// rays in this tier created a positive feedback loop: landing
		// → pitch → tilted ray → over-read compression → more force →
		// more pitch → bunny. World-down is exact on flat ground and
		// approximate on slopes (under-reads compression by cos(slope))
		// — stable, which is what an AI tier needs.
		const Vector3 world_down = Vector3(0, -1, 0);
		const Vector3 cast_origin = mount_world - world_down * 2.0f;
		const Vector3 ray_end = mount_world + world_down * (m_wheel_radius + m_suspension_travel + 1.5f);
        
        //

		m_ray_queries[i]->set_from(cast_origin);
		m_ray_queries[i]->set_to(ray_end);

		bool hit = false;
		Vector3 hit_pos = mount_world;
		Vector3 hit_normal = Vector3(0, 1, 0);
		float vertical_dist = 0.0f;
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
				const Vector3 hn_raw = ((Vector3)result["normal"]).normalized();
				// Accept hits down to ~72° from vertical. The old 55°
				// threshold (0.5736) discarded hits on steep triangle
				// normals in the Suzuka scan mesh → ray "missed" →
				// compression 0 → wheel dropped → landing cap fired
				// next tick → 30 Hz contact/no-contact alternation at
				// the corner sitting over the seam (FL at idle).
				Vector3 hn = hn_raw;
				if (hn.y < 0.3f) {
					// Steeper than 72° — kerb face or scan artifact.
					// Don't drop contact: use the previous smoothed
					// normal so the spring keeps supporting the corner
					// with a stable direction. The hit position still
					// gives a valid vertical_dist.
					hn = m_smoothed_normal[i];
				}
				hit = true;
				hit_pos = hp;
				hit_normal = hn;
				vertical_dist = mount_world.y - hit_pos.y;
			}
		}

		m_dbg_ray_start[i] = cast_origin;
		m_dbg_ray_end[i] = hit ? hit_pos : ray_end;
		m_dbg_ray_found[i] = hit;

		wc_hit[i] = hit;
		wc_pos[i] = hit_pos;

				if (hit) {
			// Use PREVIOUS tick's smoothed normal for compression.
			// Raw normal jitters 1-2° per triangle edge; if compression
			// uses raw and force uses smoothed, compression jumps at
			// every edge → spring force jumps → vertical jitter. Using
			// the smoothed normal here keeps both consistent. The one-
			// tick lag is negligible at 60 Hz (16 ms).
			const float perp_dist = vertical_dist * m_smoothed_normal[i].y;
			raw_comp = (m_wheel_radius + m_suspension_travel) - perp_dist;

			compression[i] = CLAMP(raw_comp, 0.0f, m_suspension_travel);
			m_comp_state[i] = compression[i];

			// Reset miss counter on a valid hit.
			m_miss_ticks[i] = 0;

			// TRUE CONTACT requires the wheel to actually be compressed,
			// not just that the ray hit some surface below.
			const bool touching = (compression[i] > 0.0f);

			if (touching) {
				// Low-pass filter the contact normal with an exponential
				// blend (20 Hz cutoff). Replaces the old "snap if ang <=
				// 4°/tick, slerp otherwise" logic, which snapped ALL small
				// changes to the raw hit normal. On a triangle-mesh terrain
				// the ray pings between adjacent triangles as the car moves
				// — normals differ by 0.5-2° — so the old logic had NO
				// smoothing for jitter; only large ramp-lip jumps (30°+)
				// got slerped. Result: force direction jittered at 30 Hz,
				// torque jittered with it, and the car visibly shook even
				// at idle on "flat" terrain.
				//
				// Pure exponential filter:
				//   alpha = 1 - exp(-cutoff * dt)
				// At 60 Hz and 20 Hz cutoff, alpha = 0.283. So each frame
				// the normal moves 28% toward the target — small jitter
				// is damped to 28% (3.5× reduction), large ramp jumps
				// catch up in ~5 frames (83 ms).
				//
				// 20 Hz is a middle ground: enough filtering to remove
				// mesh jitter, fast enough that ramp lips don't feel
				// sluggish. Raise to 30 if ramp response feels laggy,
				// drop to 15 if any shake remains.
				const float ang = m_smoothed_normal[i].angle_to(hit_normal);
				if (ang > 1e-5f) {
					const float alpha = 1.0f - std::exp(-20.0f * dt);
					m_smoothed_normal[i] = m_smoothed_normal[i].slerp(hit_normal, alpha).normalized();
				}
				m_contact_normal[i] = m_smoothed_normal[i];

				const float k_scaled = configs[i]->spring_rate * spring_scale;
				const float static_load = (i < 2) ? static_front_each : static_rear_each;

				const Vector3 r = car_basis.xform(local_mount);
				const Vector3 corner_vel_world = m_velocity + omega_world_pre.cross(r);

				// Compression velocity along the surface normal. Was
				// `-corner_vel_world.y` (world-down), which was wrong on
				// slopes by the cos factor — a 20° slope damper was 6%
				// over-strong. Dotting with the smoothed normal matches
				// the perpendicular axis compression is measured along.
				// On flat ground this equals -V_y as before.
				corner_vel[i] = -corner_vel_world.dot(m_smoothed_normal[i]);

				// Idle fade: blend compression toward static equilibrium
				// and fade corner velocity (and thus damper force) to zero.
				// Equilibrium comp = static load / (k * normal.y) so the
				// normal force's vertical component supports the corner's
				// share of weight on slopes too.
				if (m_idle_blend > 0.001f) {
					const float normal_y = std::max(0.3f, m_smoothed_normal[i].y);
					const float equil_comp = Math::clamp(
						static_load / (k_scaled * normal_y),
						0.0f, m_suspension_travel);
					compression[i] = Math::lerp(compression[i], equil_comp, m_idle_blend);
					m_comp_state[i] = compression[i];
					corner_vel[i] *= (1.0f - m_idle_blend);
				}

				spring_force[i] = k_scaled * compression[i];

				// Progressive bump stop. Without it, at comp=0.300 (max),
				// spring is 6562 N but a fast rebound damper can be -5665 N,
				// netting only 897 N — less than static 1226, car keeps
				// sinking. Bump stop adds force nonlinearly as comp enters
				// the last 20% of travel, same pattern T2c uses.
				// Progressive bump stop. Was 15.0 — at comp=0.30 (full
				// compression) it added 3937 N on top of the 6562 N
				// spring. Combined with the slew limit (204 N/tick),
				// it took 19 ticks for the bump stop to fully apply;
				// during that window the car kept compressing and
				// building momentum, then the force caught up and
				// launched it. 5.0 → 1312 N added (total 7874 N
				// instead of 10500) which caps at ~6.4× static —
				// stronger than the spring but not explosive.
				const float bs_start = m_suspension_travel * 0.8f;
				if (compression[i] > bs_start) {
					const float over = compression[i] - bs_start;
					spring_force[i] += k_scaled * 5.0f * over * over / m_suspension_travel;
				}

				// Smooth damper blow-off
				const float c_coef = (corner_vel[i] > 0.0f)
						? configs[i]->damper_bump * damper_scale
						: configs[i]->damper_rebound * damper_scale;
				const float max_damper_force = static_load * 6.0f;

				damper_force[i] = max_damper_force * std::tanh((c_coef * corner_vel[i]) / max_damper_force);

				// Clamp rebound so net force never goes negative. A wheel
				// cannot pull the chassis down (normal force on ground
				// must be >= 0). Without this, rebound overpowered spring
				// (F_total = spring + damper < 0), the `if (F <= 0) continue`
				// downstream skipped the wheel entirely — 0 force, 0 grip.
				// Debug showed right side at F=-2594 while left at F=5074:
				// car was pushed up by half its wheels only → "stuck in
				// ground" / "struggles to put power down".
				if (damper_force[i] < -spring_force[i]) {
					damper_force[i] = -spring_force[i];
				}

				// Slew limit: cap upward force rise only, allow instant
				// drop toward 0. The previous symmetric clamp floored
				// force at `prev - slew_down`, which was often still
				// positive when prev was high — injected phantom upward
				// force every rebound tick and sustained the bunny hop.
				// New logic: clamp(raw_total, 0, prev + slew_up).
				// Downward change is unbounded so spring release on
				// rebound is instant; upward spikes are still filtered.
				// Slew limit: cap upward force rise only, allow instant
				// drop toward 0. Was 10× static per second = 204 N/tick
				// at 60 Hz. Force from static to bump-stop peak (10500)
				// took 19 ticks = 0.32s — huge lag, car sagged then
				// popped. 30× = 613 N/tick → 3937 N in 6.4 ticks (0.11 s).
				// With compression now using smoothed normal, phantom
				// forces are gone, so this is purely a safety net — it
				// only fires on catastrophic force spikes (box clipping,
				// normal flips on triangle edges), not real bumps.
				const float raw_total = spring_force[i] + damper_force[i];
				const float slew_up = 30.0f * static_load * dt;
				const float clamped_total = Math::clamp(raw_total, 0.0f,
						m_prev_susp_force[i] + slew_up);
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
			// Single-tick ray dropout (triangle seam, kerb edge) should not
			// instantly zero the corner. Hold the previous compression and
			// force for up to 2 ticks; only go fully airborne after that.
			m_miss_ticks[i]++;
			if (m_miss_ticks[i] <= 2) {
				// Keep previous values — compression, forces, normal,
				// and prev_susp_force stay as they were last tick.
				// corner_load stays too.
			} else {
				compression[i] = 0.0f;
				m_comp_state[i] = 0.0f;
				corner_vel[i] = 0.0f;
				spring_force[i] = 0.0f;
				damper_force[i] = 0.0f;
				corner_load[i] = 0.0f;
				m_contact_normal[i] = Vector3(0, 1, 0);
				m_prev_susp_force[i] = 0.0f;
				m_smoothed_normal[i] = car_basis.xform(Vector3(0, 1, 0));
			}
		}
		
		m_corner_loads[i] = corner_load[i];
	}

	// Landing cap: a wheel that was airborne last tick and has just
	// re-contacted may only apply enough force to stop its vertical
	// closing velocity. Without this, the spring returns the full
	// energy it accumulated during the fall as an upward impulse —
	// visible as a bunny hop after every bounce.
	for (int i = 0; i < 4; i++) {
		const bool touching = wc_hit[i] && compression[i] > 0.0f;

		if (touching && m_airborne[i]) {
			const Vector3 r = car_basis.xform(
				Vector3(x_pos[i], m_suspension_mounts[i].y, z_pos[i])
			);
			const Vector3 cv = m_velocity + omega_world_pre.cross(r);
			const float v_close = -cv.y; // positive = moving into ground

			if (v_close > 2.0f) {
				const float corner_mass = m_mass * 0.25f;
				const float stop_force =
					(0.5f * corner_mass * v_close * v_close) /
					m_suspension_travel;

				const float total_force = spring_force[i] + damper_force[i];
				if (total_force > stop_force && total_force > 0.0f) {
					const float scale = stop_force / total_force;
					spring_force[i] *= scale;
					damper_force[i] *= scale;
					corner_load[i] = stop_force;
					m_corner_loads[i] = stop_force;
					m_prev_susp_force[i] = stop_force;
				}
			}
		}

		m_airborne[i] = !touching;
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

// Handbrake adds strong brake torque to rear wheels only. Split across
// 2 wheels (max_handbrake_torque is per-axle total). The wheel-spin
// integrator's static lock kicks in when |drive + reaction| <= brake,
// so RL/RR stay at omega=0 while handbrake is held and drive torque
// is below handbrake capacity.
const float handbrake_per_rear_wheel = m_handbrake_input * m_max_handbrake_torque * 0.5f;

float brake_per_wheel[4];
brake_per_wheel[0] = brake_front_per_wheel; // FL
brake_per_wheel[1] = brake_front_per_wheel; // FR
brake_per_wheel[2] = brake_rear_per_wheel + handbrake_per_rear_wheel; // RL
brake_per_wheel[3] = brake_rear_per_wheel + handbrake_per_rear_wheel; // RR

for (int i = 0; i < 4; i++) {
	const float corner_steer = (i < 2) ? steer_angle : 0.0f;

	float vx_corner = vx_body;
	float vz_corner = vz_body;
	if (wc_hit[i] && corner_load[i] > 0.0f) {
		const Vector3 r_contact = wc_pos[i] - m_position;
		const Vector3 contact_vel_world = m_velocity + omega_world_pre.cross(r_contact);
		const Vector3 contact_vel_body = car_basis.inverse().xform(contact_vel_world);
		vx_corner = contact_vel_body.x;
		vz_corner = contact_vel_body.z;
	}

	// --- TCS / ABS modulation (matches T2c logic) ---
	float mod_drive_torque = drive_per_wheel[i];
	float mod_brake_torque = brake_per_wheel[i];

	// Signed slip: reverse travel reverses the tire's slip reference.
	float prev_slip = m_wheel_outputs[i].slip_ratio;
	if (vx_body < 0.0f) prev_slip = -prev_slip;

	
	// TCS gain + blend tuned to break the ~4 Hz hunt cycle. Original
	// gain 5.0 cut 75% at 15% slip → wheels slowed → slip fell → TCS
	// released → wheels spun up → cycle. Combined with a 50 ms engine
	// RPM filter, this produced visible RPM wobble at every TCS crossing.
	// Gain 3.0 cuts max 60% (less dramatic), slower blend averages the
	// cycle out instead of tracking it.
	constexpr float TCS_GAIN = 3.0f;
	constexpr float ABS_GAIN = 10.0f;

	// Compute target reduction, then smooth via first-order lag.
	// Direct application makes torque step abruptly each frame TCS
	// crosses threshold → RPM wobble. Smoothed output ramps in/out.
	//
	// Skip TCS during launch control — the drivetrain is already capping
	// torque to prevent wheelspin. TCS on top of that would double-cut
	// torque and stall the launch.
	const bool launch_active = m_drivetrain.is_valid()
			&& m_drivetrain->is_launch_control_active();

	float target_tcs = 1.0f;
	if (m_tcs_enabled && !launch_active && prev_slip > m_tcs_slip_threshold) {
		const float slip_excess = prev_slip - m_tcs_slip_threshold;
		// Floor was 0.3. For a 500 kg car with 300 Nm * 3.5 * 3.7 * 0.9
		// = ~3496 Nm per rear wheel drive torque, 30% = 1049 Nm still
		// exceeds the tire grip limit (~750 Nm at 1226 N load, friction
		// 1.8). Wheels spin at saturated slip (±3.0) no matter what TCS
		// does → "struggles to put power down" + persistent slip=3.00.
		// 0.1 floor (min 349 Nm) lets TCS actually break traction.
		target_tcs = Math::clamp(1.0f - (slip_excess * TCS_GAIN), 0.1f, 1.0f);
	}
	// Slower blend (was 8 Hz). The 4 Hz TCS hunt cycle is faster than
	// this can track — the blend effectively averages it, so torque to
	// the wheel is smooth instead of pulsing.
	// Was 3 Hz — TCS took ~0.8 s to reach full cut, allowing huge
	// wheelspin in the meantime. 8 Hz reaches near-floor in ~0.3 s,
	// which is fast enough to stop the initial spin before it
	// saturates but slow enough to avoid hunting.
	constexpr float TCS_BLEND_RATE = 8.0f;
	if (launch_active) {
		// Snap blend to 1.0 so full launch-capped torque reaches the wheel
		// immediately, rather than ramping up over ~100 ms.
		m_tcs_blend[i] = 1.0f;
	} else {
		m_tcs_blend[i] = Math::lerp(m_tcs_blend[i], target_tcs,
				1.0f - std::exp(-TCS_BLEND_RATE * dt));
	}
	mod_drive_torque *= m_tcs_blend[i];
	// ABS only above 5 m/s (18 km/h). Below that, slip ratio is dominated
	// by SLIP_EPSILON and falsely triggers ABS, cutting brake torque and
	// making the car feel like it's struggling to stop. Real ABS also
	// disables below a threshold because wheel lock is not a problem
	// at parking speeds.
	if (m_abs_enabled && h_speed > 5.0f && prev_slip < -m_abs_slip_threshold) {
		const float slip_excess = -prev_slip - m_abs_slip_threshold;
		const float reduction = Math::clamp(1.0f - (slip_excess * ABS_GAIN), 0.1f, 1.0f);
		mod_brake_torque *= reduction;
	}

	WheelInput in;
	in.dt = dt;
	in.steer_angle = corner_steer;
	in.angular_velocity = m_omega[i];
	in.torque = mod_drive_torque;
	in.brake_torque = mod_brake_torque;
	in.vertical_load = corner_load[i];
	in.friction_coefficient = m_base_friction;
	in.wheel_radius = m_wheel_radius;
	in.velocity_longitudinal = vx_corner;
	in.velocity_lateral = vz_corner;

	WheelOutput out;
	if (rest_blend < 0.02f) {
		out = WheelOutput();
	} else {
		out = m_tires[i]->step(in);
		// Scale tire forces by rest_blend (matches T2a). At h_speed = 0.5,
		// rest_blend = 0.36 → tire force is 36% of full. This attenuates
		// the noise in contact velocity that comes from ray jitter, which
		// was causing "slips easily" at low speed. Above h_speed = 1.4,
		// rest_blend = 1.0 and full force is applied.
		if (rest_blend < 1.0f) {
			out.force_x  *= rest_blend;
			out.force_y  *= rest_blend;
			out.moment_z *= rest_blend;
		}
	}
	tire_out[i] = out;
	m_wheel_outputs[i] = out;

	const float cs = std::cos(corner_steer);
	const float ss = std::sin(corner_steer);
	const float Fx_body_i = out.force_x * cs - out.force_y * ss;
	const float Fz_body_i = out.force_x * ss + out.force_y * cs;

	total_Fx_body += Fx_body_i;
	total_Fz_body += Fz_body_i;
	M_yaw += z_pos[i] * Fx_body_i - x_pos[i] * Fz_body_i;

	// Wheel spin integration. Static brake lock at idle: when the car is
	// truly coasting (no throttle, no brake, near-zero horizontal speed),
	// apply full brake torque. Otherwise phantom tire reaction torque from
	// suspension oscillation spins the wheel up at idle — debug showed
	// slip jumping from 0 to ±3.0 with no input. This lock is separate
	// from user brake (m_brake_input) so it doesn't interfere with normal
	// driving.
	if (!wc_hit[i]) {
		m_omega[i] *= std::exp(-1.5f * dt);
	}
	// Idle brake: only apply when truly almost stopped. Was 0.3 m/s — at
	// that speed the wheel locks and slip jumps to -1, tire braking force
	// spikes to ~2200 N/wheel, car stops in ~40 ms ("abrupt stop"). At
	// 0.1 m/s the stop is imperceptible. Also scales the brake torque with
	// the ramp so there's no hard lock even at 0.1.
	float idle_brake = 0.0f;
	if (m_throttle < 0.01f && m_brake_input < 0.01f && h_speed < 0.1f) {
		const float brake_frac = Math::clamp(1.0f - h_speed / 0.1f, 0.0f, 1.0f);
		idle_brake = m_max_brake_torque * brake_frac;
	}
	integrate_wheel_spin(i, out.force_x, mod_drive_torque, mod_brake_torque + idle_brake, dt, 1.0f);
}	

	// --- 7. Body forces -> world --
	const float cy_w = std::cos(m_yaw);
	const float sy_w = std::sin(m_yaw);
	const float fx_world = cy_w * total_Fx_body + sy_w * total_Fz_body;
	const float fz_world = -sy_w * total_Fx_body + cy_w * total_Fz_body;

	// --- 8. Moments ---
	// Effective CG height for tire-force moments. Auto = actual current
	// m_position.y (physically correct); override = fixed value for
	// tuning different vehicle archetypes (bus = 1.4, matatu = 2.0).
	// CG height above ground — see T2a for full explanation. World Y
	// multiplied tire pitch AND roll moments by ~27x. Roll slammed to
	// its 0.35 clamp on any lateral force, chassis box corner hit the
	// ground when rolled, chassis collider impulse launched the car
	// every tick. That is the T2b bunny hop.
	float cg_h_est = 0.0f;
	int cg_h_n = 0;
	for (int i = 0; i < 4; i++) {
		if (wc_hit[i] && compression[i] > 0.0f) {
			cg_h_est += (m_wheel_radius + m_suspension_travel - compression[i])
				- m_suspension_mounts[i].y;
			cg_h_n++;
		}
	}
	const float actual_cg_h = (cg_h_n > 0)
		? (cg_h_est / (float)cg_h_n)
		: (m_wheel_radius + m_suspension_travel * 0.5f);
	const float effective_cg_h = (m_cg_height > 0.0f) ? m_cg_height : actual_cg_h;
	const float pitch_feel = m_pitch_feel_multiplier;
	const float roll_feel  = m_roll_feel_multiplier;

	// Suspension forces applied along CONTACT NORMAL (not just vertical).
	// This is what makes ramps work: on a 30° slope the normal has a
	// horizontal component that resists sliding, and the car supports
	// itself rather than dropping onto the chassis collider.
	Vector3 susp_force_world(0.0f, 0.0f, 0.0f);

	float M_pitch = 0.0f;
	float M_roll = 0.0f;

	for (int i = 0; i < 4; i++) {
		const float F = spring_force[i] + damper_force[i];
		if (F <= 0.0f) continue;

		// Compression is measured vertically, so the spring must produce
		// exactly F newtons of vertical force. Applying F along a tilted
		// normal without compensation produces F / normal.y of vertical
		// force — extra energy that feeds back into pitch/roll and is the
		// bunny-hop engine.
		//
		// Bullet's clippedInvContactDotSuspension:
		//   F_normal = F_vertical / max(normal.y, floor)
		// The vertical component is then exactly F, while the horizontal
		// component still provides slope support.
		// No inv_vertical: compression is already measured perpendicular
		// to the slope (perp_dist = vertical_dist * hn.y in the ray
		// compensation above), so F = k*comp is a perpendicular force.
		// Multiplying by 1/cos(θ) here made the force 1/cos(θ) too high on
		// slopes — car rose then bounced. Apply perpendicular force, done.
		const Vector3 n = m_contact_normal[i];
		const Vector3 F_susp_world = n * F;
		susp_force_world += F_susp_world;

		// A spring applies its force at the mount, not at the contact
		// patch and not at the CG. Using the mount gives the correct
		// pitch/roll lever arm and avoids curb-strike torque spikes.
		const Vector3 F_body = car_basis.inverse().xform(F_susp_world);
		const Vector3 r_body = Vector3(x_pos[i], m_suspension_mounts[i].y, z_pos[i]);
		const Vector3 torque = r_body.cross(F_body);
		M_pitch += torque.z;
		M_roll  += torque.x;
	}

	// Tire-force-induced pitch/roll moments with feel multiplier.
	// Scaling only the applied moment (not suspension restoring) raises
	// equilibrium pitch and adds wobble — the "twerk" range for tuning.
	M_pitch += total_Fx_body * effective_cg_h * pitch_feel;
	M_roll  -= total_Fz_body * effective_cg_h * roll_feel;

	// Direct pitch/roll rate damping. The suspension dampers only
	// provide ~0.55 damping ratio on pitch (underdamped), so once a
	// slope tumble starts it takes many cycles to settle. These terms
	// add viscous damping directly on the angular velocity — time
	// constants 1800/5000 = 0.36 s for pitch, 400/5000 = 0.08 s for
	// roll. Combined with suspension damping, this gets the car to
	// critically damped.
	M_pitch -= m_pitch_rate * 5000.0f;
	M_roll  -= m_roll_rate  * 5000.0f;

	// --- Collision Resolution --
	// Skip box on slopes. T2b's box front corner clips slopes > ~18°
	// (pitch clamp at 0.30 rad = 17°). The resolve impulse has a
	// backward component along the slope normal — that's the jerk
	// and the braking weakness on hills. Walls still work because
	// the ray normal is near-vertical on flat ground.
	bool on_slope = false;
	for (int i = 0; i < 4; i++) {
		const float ny = std::fabs(m_contact_normal[i].y);
		if (ny > 0.25f && ny < 0.95f) {
			on_slope = true;
			break;
		}
	}
	if (!on_slope && !m_frame_contacts.empty()) {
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

   // Post-integration low-speed snap. Use horizontal speed only — the
   // previous length_squared() included vertical velocity, so while
   // the suspension was bouncing (|vy| ≈ 0.6 m/s) the snap never fired
   // and the car slid down the 1.6° slope, keeping tire forces active
   // and feeding roll/heave oscillation. Snap horizontal only; let
   // suspension damping settle vertical.
   // Snap at 0.1 m/s to match idle_brake threshold. Previously 0.3 —
   // car went from 0.3 m/s to 0 in one frame while idle_blend was still
   // ramping, giving a jarring halt. Now the snap only fires at 0.1 m/s
   // (already coasting to stop via rolling resistance).
   if (m_throttle < 0.01f && m_brake_input < 0.01f && h_speed < 0.1f) {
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

	// --- 12. Heave + suspension full-vector application ---
	// Gravity still vertical; suspension forces applied along normals
	// (includes horizontal slope-support component that the previous
	// vertical-only path discarded — the root of "ramp = abrupt stop").
	m_velocity.y -= GRAVITY * dt;
	m_velocity += (susp_force_world / m_mass) * dt;

	// Keep these in sync for the HUD/compatibility, but the real movement is m_velocity.y
	m_heave_velocity = m_velocity.y;
	m_heave = m_position.y;

	// --- 13. Pitch --
	const float pitch_accel = M_pitch / m_pitch_inertia;
	m_pitch_rate += pitch_accel * dt;
	// Rate clamp (matches T2a). Without it, one collision impulse can
	// set pitch_rate to 5+ rad/s and pin pitch at its ±0.44 limit for
	// several ticks — the chassis box corner stays in the ground the
	// whole time and the collider keeps firing.
	constexpr float MAX_PITCH_RATE = 3.0f;
	if (m_pitch_rate > MAX_PITCH_RATE) m_pitch_rate = MAX_PITCH_RATE;
	if (m_pitch_rate < -MAX_PITCH_RATE) m_pitch_rate = -MAX_PITCH_RATE;
	m_pitch += m_pitch_rate * dt;
	// Clamp pitch AND zero the rate in the clamped direction. Without
	// zeroing the rate, the clamp silently discards the position but the
	// rate keeps accumulating — the car then sticks at the clamp limit
	// while the physics engine believes it is still rotating.some log showed
	// pitch frozen at -0.44 for over a second while everything else was
	// settling. Classic Euler-angle clamp-vs-rate desync.
	// 0.15 rad = 8.6° was too tight — car can't align to slopes steeper
	// than that, forcing the front/rear compression into clamps. 0.5 rad
	// = 28.6° handles all normal game slopes. Chassis box is small
	// enough (Y half = 0.12) that it stays clear of ground even at 0.5 rad.
	// 0.50 rad = 28.6° allowed tumble (debug showed pitch diving to -20°).
	// 0.30 rad = 17° stays aligned with slopes up to 17° without reaching
	// a tumble state.
	if (m_pitch > 0.30f) {
		m_pitch = 0.30f;
		if (m_pitch_rate > 0.0f) m_pitch_rate = 0.0f;
	}
	if (m_pitch < -0.30f) {
		m_pitch = -0.30f;
		if (m_pitch_rate < 0.0f) m_pitch_rate = 0.0f;
	}

	// --- 14. Roll --
	const float roll_accel = M_roll / m_roll_inertia;
	m_roll_rate += roll_accel * dt;
	constexpr float MAX_ROLL_RATE = 2.5f;
	if (m_roll_rate > MAX_ROLL_RATE) m_roll_rate = MAX_ROLL_RATE;
	if (m_roll_rate < -MAX_ROLL_RATE) m_roll_rate = -MAX_ROLL_RATE;
	m_roll += m_roll_rate * dt;
	// Same clamp-vs-rate desync fix as pitch — see comment there.
	if (m_roll > 0.25f) {
		m_roll = 0.25f;
		if (m_roll_rate > 0.0f) m_roll_rate = 0.0f;
	}
	if (m_roll < -0.25f) {
		m_roll = -0.25f;
		if (m_roll_rate < 0.0f) m_roll_rate = 0.0f;
	}

	
	// --- 15. Position --
	m_position.x += m_velocity.x * dt;
	m_position.z += m_velocity.z * dt;
	m_position.y += m_velocity.y * dt; // 
	

	// Wheel spin already integrated inside tire loop above (modded
	// torques, TCS/ABS applied). No second pass.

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