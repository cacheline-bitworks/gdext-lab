#pragma once

#include <godot_cpp/variant/quaternion.hpp>
#include <godot_cpp/variant/vector3.hpp>
#include <godot_cpp/classes/physics_ray_query_parameters3d.hpp>


#include "vehicle_body.h"
#include "tire_model.h"
#include "tire_model_v2.h"
#include "chassis_collider.h"
#include <vector>



using namespace godot;

// 
// CornerConfigT2c - per-corner suspension parameters
// 
struct CornerConfigT2c {
	float spring_rate = 15000.0f;
	float damper_bump = 2000.0f;
	float damper_rebound = 5000.0f;
};

// 
// VehicleBodyT2c - full 6-DOF rigid body chassis
// 
// See docs/patterns/05-vehicle-body-t2.md for the tier design.
//

class VehicleBodyT2c : public VehicleBody {
	GDCLASS(VehicleBodyT2c, VehicleBody)

	// Chassis collision
	Ref<ChassisCollider> m_chassis_collider;
	std::vector<ChassisContact> m_frame_contacts;
	// Bodywork-on-world friction. NOT tire grip — m_base_friction is
	// that (1.1). Wall-vs-concrete is far slipperier; using tire grip
	// here makes wall hits grab and flip the car.
	float m_chassis_friction = 0.2f;
 

	// Chassis-specific
	float m_eq_height = 0.3f; // Reserved — never read. Don't wire to it.
	Vector3 m_angular_velocity; // Body-frame (rad/s)
	Quaternion m_orientation;

	// Inertia tensor (kg·m²), diagonal, body frame X/Y/Z = roll/yaw/pitch.
	// Auto-derived by update_derived_inertias() — the coefficients there
	// are intentionally ~2.5× physical (real cars feel twitchy in a game
	// at physical inertia). Defaults (400, 3000, 1800) are the 800 kg,
	// 2.6 m reference config.
	Vector3 m_inertia = Vector3(400.0f, 3000.0f, 1800.0f);

	// Inverse inertia is derived, not stored. Prevents desync between
	// m_inertia and m_inv_inertia if one is ever changed at runtime.
	inline Vector3 inverse_inertia() const {
		return Vector3(1.0f / m_inertia.x, 1.0f / m_inertia.y, 1.0f / m_inertia.z);
	}

	// Recompute m_inertia from mass and geometry. Body frame:
	// X = roll, Y = yaw, Z = pitch. Coefficients are calibrated to the
	// hand-tuned (400, 3000, 1800) at the 800 kg reference config, not
	// to physical formulas — deliberately 2–3× physical for stability.
	void update_derived_inertias() override {
		const float h = -m_suspension_mounts[0].y; // CG height proxy
		const float half_wb = m_wheel_base * 0.5f;
		m_inertia = Vector3(
			0.195f * m_mass * (m_track_width * m_track_width + h * h),
			0.555f * m_mass * m_wheel_base * m_wheel_base,
			1.32f  * m_mass * (h * h + half_wb * half_wb)
		);
	}

	// Aerodynamics
	float m_drag_coefficient = 0.30f;
	float m_downforce_coefficient = 0.00f;
	float m_frontal_area = 2.20f;

	

    	

  	// Tires (order: FL, FR, RL, RR). Abstract base for runtime selection.
	Ref<TireModel> m_tires[4];

protected:
	static void _bind_methods();

	
	// Suspension per corner. Protected (not private) so T3 can:
	//   - Cap ARB stiffness against the physical spring rate
	//   - Clamp ARB force against it in extra_corner_force()
	// T3 is a deliberate extension of T2c, not an outsider; these values
	// are the physical parameters a subclass needs to reason about.
	// Everything else in T2c stays private.
	CornerConfigT2c m_front_left;
	CornerConfigT2c m_front_right;
	CornerConfigT2c m_rear_left;
	CornerConfigT2c m_rear_right;

	// Subclass hooks
	virtual float extra_corner_force(int p_corner_index, float p_compression,
	float p_opposite_compression) const;
	virtual float corner_steer_angle(int p_corner_index, float p_base_steer) const;
	virtual float corner_camber_angle(int p_corner_index) const;

	// T2c runs its own proper aero drag (0.5*rho*Cd*A*v^2) in step().
	// Tell apply_resistance() to skip the base 0.4*v^2 drag term, otherwise
	// the two fire together and give ~2x the drag the tier intends.
	bool has_custom_drag() const override { return true; }

	Vector3 m_wheel_world_positions[4];

	// Cached ray queries — one per corner, reused every tick.
	Ref<PhysicsRayQueryParameters3D> m_ray_queries[4];
	// --- DEBUG DATA (12 rays: 4 wheels * 3 rays) ---
	Vector3 m_dbg_ray_start[12] = {};
	Vector3 m_dbg_ray_end[12] = {};
	Vector3 m_dbg_ray_hit[12] = {};
	Vector3 m_dbg_ray_normal[12] = {};
	bool m_dbg_ray_found[12] = {};

	// -- SUSPENSION STATE (integrator states, not measurements) --
	float m_comp_state[4] = {0.0f, 0.0f, 0.0f, 0.0f};
	Vector3 m_smoothed_normal[4] = {
		Vector3(0, 1, 0), Vector3(0, 1, 0), Vector3(0, 1, 0), Vector3(0, 1, 0)
	};
	float m_prev_susp_force[4] = {0.0f, 0.0f, 0.0f, 0.0f};
	float m_landing_cap[4] = {0.0f, 0.0f, 0.0f, 0.0f};
	bool m_airborne[4] = {true, true, true, true};
	float m_prev_belly_dist = 1.0f;

	// Stores the actual physics values for the frontend to read
	float m_corner_loads[4] = {0.0f, 0.0f, 0.0f, 0.0f};
	float m_corner_compressions[4] = {0.0f, 0.0f, 0.0f, 0.0f};

public:
	VehicleBodyT2c();
	~VehicleBodyT2c() override = default;

	// State accessors
	float get_yaw() const;
	float get_pitch() const;
	float get_roll() const;
	float get_speed() const;
	Vector3 get_velocity() const;
	Quaternion get_orientation() const;
	Vector3 get_angular_velocity() const;
	// Chassis Collider Box Tuning
	void set_chassis_box_extents(const Vector3& p_extents);
	void set_chassis_box_offset(const Vector3& p_offset);
	Vector3 get_chassis_box_extents() const;
	Vector3 get_chassis_box_offset() const;


	float get_camber_angle_for_corner(int p_index) const;

	Vector3 get_wheel_mount_position(int p_index) const;
	Vector3 get_wheel_world_position(int p_index) const;

	// Aero accessors
	void set_drag_coefficient(float p_val);
	float get_drag_coefficient() const;
	void set_downforce_coefficient(float p_val);
	float get_downforce_coefficient() const;
	void set_frontal_area(float p_val);
	float get_frontal_area() const;

	// Chassis Collision Accessors
	void set_chassis_friction(float p_val);
	float get_chassis_friction() const;

	void set_suspension_front(float p_spring_rate, float p_damper_bump, float p_damper_rebound);
	void set_suspension_rear(float p_spring_rate, float p_damper_bump, float p_damper_rebound);

	float get_spring_rate_front()    const { return m_front_left.spring_rate; }
	float get_spring_rate_rear()     const { return m_rear_left.spring_rate; }
	float get_damper_bump_front()    const { return m_front_left.damper_bump; }
	float get_damper_rebound_front() const { return m_front_left.damper_rebound; }
	float get_damper_bump_rear()     const { return m_rear_left.damper_bump; }
	float get_damper_rebound_rear()  const { return m_rear_left.damper_rebound; }

	// Debug Accessors for CarVisual.cs (12 rays)
	Vector3 get_dbg_ray_start(int p_index) const { return (p_index >= 0 && p_index < 12) ? m_dbg_ray_start[p_index] : Vector3(); }
	Vector3 get_dbg_ray_end(int p_index) const { return (p_index >= 0 && p_index < 12) ? m_dbg_ray_end[p_index] : Vector3(); }
	Vector3 get_dbg_ray_hit(int p_index) const { return (p_index >= 0 && p_index < 12) ? m_dbg_ray_hit[p_index] : Vector3(); }
	Vector3 get_dbg_ray_normal(int p_index) const { return (p_index >= 0 && p_index < 12) ? m_dbg_ray_normal[p_index] : Vector3(); }
	bool get_dbg_ray_found(int p_index) const { return (p_index >= 0 && p_index < 12) ? m_dbg_ray_found[p_index] : false; }
	
	float get_physics_dt() const { return m_last_dt; }
	float m_last_dt = 0.0f;

	float get_wheel_radius() const;
	float get_suspension_travel() const;

	void set_yaw(float p_yaw) override {
		// Also zero angular velocity — a teleport shouldn't leave the
		// car spinning about the old axis.
		m_orientation = Quaternion(Vector3(0, 1, 0), p_yaw);
		m_angular_velocity = Vector3(0.0f, 0.0f, 0.0f);
	}



	// Corner readbacks. Reset() zeroes these; first step() after
	// construction/reset reports the freshly-measured values.
	float get_corner_load(int p_index) const;
	float get_corner_compression(int p_index) const;
	float get_steer_angle_for_corner(int p_index) const;
	// Tire selection
	int get_corner_count() const override { return 4; }
	void set_corner_tire(int p_index, const Ref<TireModel> &p_tire) override;
	Ref<TireModel> get_corner_tire(int p_index) const override;

	void step(double p_delta) override;

	void reset() override;
};