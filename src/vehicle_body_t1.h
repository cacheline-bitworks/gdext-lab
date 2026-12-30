#pragma once

#include <godot_cpp/variant/vector3.hpp>
#include <godot_cpp/classes/physics_ray_query_parameters3d.hpp>

#include "vehicle_body.h"
#include "tire_model.h"
#include "chassis_collider.h"
#include <vector>


using namespace godot;

// 
// VehicleBodyT1 - bicycle model with V1 tires
// 
// Simplest tier. No suspension, no roll, no aero. Just yaw + planar motion.
// T1-specific state: yaw and yaw rate as scalars. Two virtual wheels
// (front/rear axle), each representing two physical wheels.
//
// All shared state (mass, geometry, inputs, limits, wheel omegas) lives in
// VehicleBody. See docs/patterns/05-vehicle-body-t2.md for tier design.
// 
class VehicleBodyT1 : public VehicleBody {
	GDCLASS(VehicleBodyT1, VehicleBody)

	// T1-specific orientation state (2D, yaw only)
	float m_yaw = 0.0f;
	float m_yaw_rate = 0.0f;

	
	// Tire slots: 0 = front axle, 1 = rear axle. Storage is the abstract
	// base so any concrete TireModel subclass can be installed at runtime.
	Ref<TireModel> m_front_tire;
	Ref<TireModel> m_rear_tire;

	// Chassis Collider
	Ref<ChassisCollider> m_chassis_collider;
	std::vector<ChassisContact> m_frame_contacts;

	// -- SINGLE RAYCAST HOVER --
	Ref<PhysicsRayQueryParameters3D> m_center_ray;
	
	// Debug Data
	Vector3 m_dbg_ray_start = Vector3();
	Vector3 m_dbg_ray_end = Vector3();
	Vector3 m_dbg_ray_hit = Vector3();
	Vector3 m_dbg_ray_normal = Vector3();
	bool m_dbg_ray_found = false;

protected:
	static void _bind_methods();

public:
	VehicleBodyT1();
	~VehicleBodyT1() override = default;
	float get_yaw() const;
	float get_yaw_rate() const;
	float get_speed() const;
	Vector3 get_velocity() const;
	float get_corner_compression(int p_index) const { return 0.0f; }

	void set_yaw(float p_yaw) override { m_yaw = p_yaw; m_yaw_rate = 0.0f; }

	// Chassis box setters. CarVisual.SetTarget calls these via HasMethod
	// to install the same small box the T2a/T2b tiers use. Without these
	// bindings, T1 keeps the constructor's tall box (bottom at CG - 0.5)
	// while its CG sits only 0.39 above ground — the box penetrates by
	// 11 cm, chassis collider fires every frame, friction eats tire
	// force, and T1 can't accelerate. Same bug fixed for T2a/T2b by
	// their smaller box; T1 never got the fix because it didn't bind
	// these setters.
	void set_chassis_box_extents(const Vector3& p_extents) {
		Vector3 offset = m_chassis_collider->get_local_offset();
		m_chassis_collider->setup_simple(p_extents, offset);
	}
	Vector3 get_chassis_box_extents() const { return m_chassis_collider->get_half_extents(); }

	void set_chassis_box_offset(const Vector3& p_offset) {
		Vector3 extents = m_chassis_collider->get_half_extents();
		m_chassis_collider->setup_simple(extents, p_offset);
	}
	Vector3 get_chassis_box_offset() const { return m_chassis_collider->get_local_offset(); }


	// Tire selection
	int get_corner_count() const override { return 2; }
	void set_corner_tire(int p_index, const Ref<TireModel> &p_tire) override;
	Ref<TireModel> get_corner_tire(int p_index) const override;

    float get_steer_angle_for_corner(int p_index) const {
		// Bicycle model: 0 = front axle (steered), 1 = rear (fixed).
		// Old `p_index < 2` steered both axles → all 4 visual wheels turned.
		return (p_index == 0) ? (m_steer_input * m_max_steer_angle) : 0.0f;
	}

	// Debug Accessors
	int get_dbg_ray_count() const { return 1; }
	Vector3 get_dbg_ray_start(int p_index) const { return (p_index == 0) ? m_dbg_ray_start : Vector3(); }
	Vector3 get_dbg_ray_end(int p_index) const { return (p_index == 0) ? m_dbg_ray_end : Vector3(); }
	Vector3 get_dbg_ray_hit(int p_index) const { return (p_index == 0) ? m_dbg_ray_hit : Vector3(); }
	Vector3 get_dbg_ray_normal(int p_index) const { return (p_index == 0) ? m_dbg_ray_normal : Vector3(); }
	bool get_dbg_ray_found(int p_index) const { return (p_index == 0) ? m_dbg_ray_found : false; }


	void step(double p_delta) override;

	// Base reset() clears velocity and wheel omegas but doesn't know
	// about tier-specific orientation state — override to also clear
	// yaw and yaw_rate, or a spun car respawns still spinning.
	void reset() override;
};