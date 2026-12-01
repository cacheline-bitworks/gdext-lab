#pragma once

#include <godot_cpp/variant/quaternion.hpp>
#include <godot_cpp/variant/vector3.hpp>
#include <godot_cpp/classes/sphere_shape3d.hpp>
#include <godot_cpp/classes/physics_shape_query_parameters3d.hpp>


#include "vehicle_body.h"
#include "tire_model.h"
#include "tire_model_v2.h"


using namespace godot;

// 
// CornerConfigT2c - per-corner suspension parameters
// 
struct CornerConfigT2c {
	float spring_rate = 50000.0f;
	float damper_bump = 5000.0f;
	float damper_rebound = 10000.0f;
};

// 
// VehicleBodyT2c - full 6-DOF rigid body chassis
// 
// See docs/patterns/05-vehicle-body-t2.md for the tier design.
// 
class VehicleBodyT2c : public VehicleBody {
	GDCLASS(VehicleBodyT2c, VehicleBody)

	// Chassis-specific
	float m_eq_height = 0.3f;
	Vector3 m_angular_velocity;
	Quaternion m_orientation;

	Vector3 m_inertia = Vector3(400.0f, 3000.0f, 1800.0f);

	// Inverse inertia is derived, not stored. Prevents desync between
	// m_inertia and m_inv_inertia if one is ever changed at runtime.
	inline Vector3 inverse_inertia() const {
		return Vector3(1.0f / m_inertia.x, 1.0f / m_inertia.y, 1.0f / m_inertia.z);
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

    // -- CACHED SPHERE CAST DATA --
	Ref<SphereShape3D> m_sphere_shape;
	Ref<PhysicsShapeQueryParameters3D> m_cast_query;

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

	float get_wheel_radius() const;
	float get_suspension_travel() const;


// NOTE: get_corner_load() returns m_corner_loads, which step() populates
// from the spherecast contact data each frame. An airborne car reports
// its aero-only load (suspension_f = 0 + corner_downforce). Before the
// first step() after construction/reset, all values are 0.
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