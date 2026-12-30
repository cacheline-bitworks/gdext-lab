#pragma once

#include <godot_cpp/variant/vector3.hpp>
#include <godot_cpp/classes/physics_ray_query_parameters3d.hpp>

#include "vehicle_body.h"
#include "tire_model.h"
#include "tire_model_v2.h"
#include "chassis_collider.h"
#include <vector>

using namespace godot;

// 
// SuspensionConfig - pure data struct
// 
struct SuspensionConfig {
	float spring_rate_front = 60000.0f;   // 60 N/mm
	float spring_rate_rear = 70000.0f;    // 70 N/mm
	float damper_bump_front = 4000.0f;
	float damper_rebound_front = 8000.0f;
	float damper_bump_rear = 4500.0f;
	float damper_rebound_rear = 9000.0f;
	
};

// 
// VehicleBodyT2a - heave + pitch on bicycle model
// 
// See docs/patterns/05-vehicle-body-t2.md for the tier design.
// 
class VehicleBodyT2a : public VehicleBody {
	GDCLASS(VehicleBodyT2a, VehicleBody)

	// T2a-specific state
	float m_yaw = 0.0f;
	float m_yaw_rate = 0.0f;
	float m_heave = 0.0f;
	float m_heave_velocity = 0.0f;
	float m_pitch = 0.0f;
	float m_pitch_rate = 0.0f;
	float m_pitch_inertia = 1800.0f;

	SuspensionConfig m_suspension;

	// Tire slots: 0 = front axle, 1 = rear axle. Abstract base for
	// runtime tire selection.
	Ref<TireModel> m_front_tire;
	Ref<TireModel> m_rear_tire;

	// Chassis Collider
	Ref<ChassisCollider> m_chassis_collider;
	std::vector<ChassisContact> m_frame_contacts;

	// -- RAYCAST SUSPENSION --
	// Raycast / suspension state
	Ref<PhysicsRayQueryParameters3D> m_ray_queries[2];
	float m_comp_state[2] = {0.0f, 0.0f};
	Vector3 m_contact_normal[2] = { Vector3(0,1,0), Vector3(0,1,0) };
	// Slew-limit memory for per-axle suspension force (see step()).
	// 4 entries so indexing is safe across bicycle/4-wheel styles; T2a
	// only uses indices 0 (front axle) and 1 (rear axle).
	float m_prev_susp_force[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
	float m_corner_loads[2] = {0.0f, 0.0f};

	// True when this axle was airborne on the previous tick.
	// Used by the landing-energy cap, same pattern as T2b.
	bool m_airborne[2] = { true, true };

	// Debug Data
	Vector3 m_dbg_ray_start[2] = {};
	Vector3 m_dbg_ray_end[2] = {};
	Vector3 m_dbg_ray_hit[2] = {};
	Vector3 m_dbg_ray_normal[2] = {};
	bool m_dbg_ray_found[2] = {false, false};

	// Mass-scaled pitch inertia. Matches T2b's pattern. Without it,
	// pitch response amplitude scales with mass (tire pitch moment
	// scales with mass but inertia doesn't), so a heavy vehicle slams
	// to the pitch clamp under any brake input while a light one
	// barely pitches. Spring/damper are also scaled in step()
	// (spring_scale = m_mass/800). Together they keep pitch natural
	// frequency and response amplitude mass-invariant across F1,
	// sedan, and bus.
	void update_derived_inertias() override {
		VehicleBody::update_derived_inertias();
		const float scale = m_mass / 800.0f;
		m_pitch_inertia = 1800.0f * scale;
	}

protected:
	static void _bind_methods();

public:
	VehicleBodyT2a();
	~VehicleBodyT2a() override = default;

	// State accessors
	float get_yaw() const;
	float get_yaw_rate() const;
	float get_speed() const;
	Vector3 get_velocity() const;

	float get_corner_compression(int p_index) const { 
		if (p_index == 0) return m_comp_state[0];
		if (p_index == 1) return m_comp_state[1];
		return 0.0f;
	}
	// Tire selection
	int get_corner_count() const override { return 2; }
	void set_corner_tire(int p_index, const Ref<TireModel> &p_tire) override;
	Ref<TireModel> get_corner_tire(int p_index) const override;

	// T2a-specific
	float get_heave() const;
	float get_heave_velocity() const;
	float get_pitch() const;
	float get_pitch_rate() const;

	float get_front_compression() const { return m_comp_state[0] * 1000.0f; }
	float get_rear_compression() const { return m_comp_state[1] * 1000.0f; }
	float get_front_load() const { return m_corner_loads[0]; }
	float get_rear_load() const { return m_corner_loads[1]; }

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

	void set_yaw(float p_yaw) override { m_yaw = p_yaw; m_yaw_rate = 0.0f; }

	float get_steer_angle_for_corner(int p_index) const {
		// Bicycle model: 0 = front axle (steered), 1 = rear (fixed).
		// Old `p_index < 2` steered both axles → all 4 visual wheels turned.
		return (p_index == 0) ? (m_steer_input * m_max_steer_angle) : 0.0f;
	}

	// Suspension tuning. Same shape as T2b — without these T2a silently
	// ignores its SuspensionPreset (VehicleAssembler's HasMethod check
	// skips the call). A T2a car with a preset would feel like the
	// hardcoded 60kN / 70kN springs. Which is fine for now (only Corvette
	// runs T2a in spirit, and its springs happen to be near those values)
	// but it's a "silently broken" class of bug — exactly the sort we've
	// already spent too much of this project chasing.
	void set_suspension_front(float p_spring_rate, float p_damper_bump, float p_damper_rebound);
	void set_suspension_rear(float p_spring_rate, float p_damper_bump, float p_damper_rebound);
	float get_spring_rate_front()    const { return m_suspension.spring_rate_front; }
	float get_spring_rate_rear()     const { return m_suspension.spring_rate_rear; }
	float get_damper_bump_front()    const { return m_suspension.damper_bump_front; }
	float get_damper_rebound_front() const { return m_suspension.damper_rebound_front; }
	float get_damper_bump_rear()     const { return m_suspension.damper_bump_rear; }
	float get_damper_rebound_rear()  const { return m_suspension.damper_rebound_rear; }

	// Debug Accessors
	int get_dbg_ray_count() const { return 2; }
	Vector3 get_dbg_ray_start(int p_index) const { return (p_index >= 0 && p_index < 2) ? m_dbg_ray_start[p_index] : Vector3(); }
	Vector3 get_dbg_ray_end(int p_index) const { return (p_index >= 0 && p_index < 2) ? m_dbg_ray_end[p_index] : Vector3(); }
	Vector3 get_dbg_ray_hit(int p_index) const { return (p_index >= 0 && p_index < 2) ? m_dbg_ray_hit[p_index] : Vector3(); }
	Vector3 get_dbg_ray_normal(int p_index) const { return (p_index >= 0 && p_index < 2) ? m_dbg_ray_normal[p_index] : Vector3(); }
	bool get_dbg_ray_found(int p_index) const { return (p_index >= 0 && p_index < 2) ? m_dbg_ray_found[p_index] : false; }

  	void step(double p_delta) override;

	void reset() override;
};