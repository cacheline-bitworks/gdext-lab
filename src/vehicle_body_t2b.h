#pragma once

#include <godot_cpp/variant/vector3.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/classes/physics_ray_query_parameters3d.hpp>

#include "vehicle_body.h"
#include "tire_model.h"
#include "tire_model_v2.h"
#include "chassis_collider.h"
#include <vector>

using namespace godot;

// 
// CornerConfig - per-corner suspension parameters
// 
struct CornerConfig {
	float spring_rate = 35000.0f; // Stiffer than T2c's 15k — raycast stability needs it
	float damper_bump = 2500.0f;
	float damper_rebound = 4000.0f;
};

// 
// VehicleBodyT2b - four wheels + roll on the bicycle pitch/heave model
// 
class VehicleBodyT2b : public VehicleBody {
	GDCLASS(VehicleBodyT2b, VehicleBody)

	// Chassis Collider
	Ref<ChassisCollider> m_chassis_collider;
	std::vector<ChassisContact> m_frame_contacts;

	// Chassis-specific
	float m_yaw = 0.0f;
	float m_yaw_rate = 0.0f;
	float m_heave = 0.0f;
	float m_heave_velocity = 0.0f;
	float m_pitch = 0.0f;
	float m_pitch_rate = 0.0f;
	float m_roll = 0.0f;
	float m_roll_rate = 0.0f;
	float m_pitch_inertia = 1800.0f;
	float m_roll_inertia = 400.0f;

	// Mass-scaled pitch/roll inertia. Spring and damper force already
	// scale with mass (spring_scale = m_mass/800 in step()), so the
	// moment of inertia must scale too — otherwise pitch/roll natural
	// frequency rises as sqrt(mass) and the axis becomes numerically
	// unstable at 60 Hz. 
	// 1800 and 400 are tuned for the 800 kg reference config (matching
	// T2c). Scaling by mass/800 makes the natural frequency mass-
	// invariant: same spring constants work for F1 and bus.
	void update_derived_inertias() override {
		VehicleBody::update_derived_inertias();
		const float scale = m_mass / 800.0f;
		m_pitch_inertia = 1800.0f * scale;
		m_roll_inertia  = 400.0f  * scale;
	}

	// Suspension per corner
	CornerConfig m_front_left;
	CornerConfig m_front_right;
	CornerConfig m_rear_left;
	CornerConfig m_rear_right;

	// -- PURE RAYCAST SUSPENSION --
	Ref<PhysicsRayQueryParameters3D> m_ray_queries[4];
	float m_comp_state[4] = {0.0f, 0.0f, 0.0f, 0.0f};
	float m_prev_comp_state[4] = {0.0f, 0.0f, 0.0f, 0.0f}; 
	float m_corner_loads[4] = {0.0f, 0.0f, 0.0f, 0.0f};
	Vector3 m_contact_normal[4] = { Vector3(0,1,0), Vector3(0,1,0), Vector3(0,1,0), Vector3(0,1,0) };

	// -- T2b stabilizers (AI tier: minimal, no substepping) -
	// Exponential low-pass on the contact normal (20 Hz cutoff). A
	// one-frame normal flip — flat → 30° ramp — otherwise injects a
	// torque impulse the chassis can't absorb ("unstable mount").
	Vector3 m_smoothed_normal[4] = {
		Vector3(0,1,0), Vector3(0,1,0), Vector3(0,1,0), Vector3(0,1,0)
	};
	// Previous frame's total suspension force per corner. Used for the
	// slew limit — bounds dF/dt so a single-frame raycast glitch cannot
	// inject an explosive force. THE phantom-force fix.
	float m_prev_susp_force[4] = {0.0f, 0.0f, 0.0f, 0.0f};

	// Persistent spring/damper force mirrors. step() locals are
	// initialized from these so single-tick ray dropouts (bridge ticks)
	// preserve the last valid forces instead of reading uninitialized
	// stack garbage (UB — the previous "keep previous values" comment
	// was false because the locals do not persist across calls).
	float m_prev_spring_force[4] = {0.0f, 0.0f, 0.0f, 0.0f};
	float m_prev_damper_force[4] = {0.0f, 0.0f, 0.0f, 0.0f};

	

	// True when this corner was airborne on the previous tick.
	// Used by the landing-energy cap: a wheel that has just re-contacted
	// may only apply enough force to stop its vertical closing velocity,
	// never the full spring energy it accumulated while airborne.
	bool m_airborne[4] = { true, true, true, true };
	// Ticks since last valid contact, per corner. Used to bridge
	// single-tick ray dropouts without resetting the landing cap.
	int m_miss_ticks[4] = { 0, 0, 0, 0 };

	// Debug Data
	Vector3 m_dbg_ray_start[4] = {};
	Vector3 m_dbg_ray_end[4] = {};
	Vector3 m_dbg_ray_hit[4] = {};
	Vector3 m_dbg_ray_normal[4] = {};
	bool m_dbg_ray_found[4] = {false, false, false, false};

	// Bridge-tick mirrors for ray hit state. Preserves the last valid
	// contact point across a one-tick dropout — without this, the tire
	// contact-velocity path and CG-height estimator see mount_world
	// (garbage) on the miss tick.
	bool m_wc_hit[4] = {false, false, false, false};
	Vector3 m_wc_pos[4] = { Vector3(), Vector3(), Vector3(), Vector3() };


	// Tires (order: FL, FR, RL, RR). Abstract base for runtime selection.
	Ref<TireModel> m_tires[4];
	
	// Per-wheel smoothed TCS torque multiplier. 1.0 = full torque,
	// lower = reduced. First-order lag at 8 Hz — smooths on/off so
	// TCS doesn't snap and wobble RPM.
	float m_tcs_blend[4] = { 1.0f, 1.0f, 1.0f, 1.0f };

	// Per-wheel smoothed ABS torque multiplier. Mirrors m_tcs_blend —
	// unsmoothed ABS on a single-tick slip spike was a visible brake
	// pulse.
	float m_abs_blend[4] = { 1.0f, 1.0f, 1.0f, 1.0f };

	
	// Idle suspension fade: 0 = normal driving, 1 = fully parked.
	// Blends compression toward static equilibrium and zeros dynamic
	// velocity/damper force so raycast noise cannot inject phantom
	// forces at idle.
	float m_idle_blend = 0.0f;

	// Diagnostic flag — toggle from C# via set_debug_enabled(true)
	bool m_debug_enabled = false;

protected:
	static void _bind_methods();

public:
	VehicleBodyT2b();
	~VehicleBodyT2b() override = default;

	float get_yaw() const;
	float get_yaw_rate() const;
	float get_speed() const;
	Vector3 get_velocity() const;
	float get_heave() const;
	float get_heave_velocity() const;
	float get_pitch() const;
	float get_pitch_rate() const;
	float get_roll() const;
	float get_roll_rate() const;

	// Suspension tuning. Front covers FL+FR (indices 0,1); rear covers
	// RL+RR (indices 2,3). spring_rate is in N/m at the 800 kg reference
	// — step() scales by (m_mass / 800). A 1800 kg van with the same
	// config value as a 500 kg Corvette gets 3.6× the actual spring
	// rate; to make a heavy car feel soft, use a LOW config value.
	void set_suspension_front(float p_spring_rate, float p_damper_bump, float p_damper_rebound);
	void set_suspension_rear(float p_spring_rate, float p_damper_bump, float p_damper_rebound);

	float get_spring_rate_front()    const { return m_front_left.spring_rate; }
	float get_spring_rate_rear()     const { return m_rear_left.spring_rate; }
	float get_damper_bump_front()    const { return m_front_left.damper_bump; }
	float get_damper_rebound_front() const { return m_front_left.damper_rebound; }
	float get_damper_bump_rear()     const { return m_rear_left.damper_bump; }
	float get_damper_rebound_rear()  const { return m_rear_left.damper_rebound; }



	void set_debug_enabled(bool p_enabled) { m_debug_enabled = p_enabled; }
	bool get_debug_enabled() const { return m_debug_enabled; }

	float get_corner_load(int p_index) const;
	float get_corner_compression(int p_index) const;

    void set_yaw(float p_yaw) override { m_yaw = p_yaw; m_yaw_rate = 0.0f; }

	// Debug Accessors
	int get_dbg_ray_count() const { return 4; }
	Vector3 get_dbg_ray_start(int p_index) const { return (p_index >= 0 && p_index < 4) ? m_dbg_ray_start[p_index] : Vector3(); }
	Vector3 get_dbg_ray_end(int p_index) const { return (p_index >= 0 && p_index < 4) ? m_dbg_ray_end[p_index] : Vector3(); }
	Vector3 get_dbg_ray_hit(int p_index) const { return (p_index >= 0 && p_index < 4) ? m_dbg_ray_hit[p_index] : Vector3(); }
	Vector3 get_dbg_ray_normal(int p_index) const { return (p_index >= 0 && p_index < 4) ? m_dbg_ray_normal[p_index] : Vector3(); }
	bool get_dbg_ray_found(int p_index) const { return (p_index >= 0 && p_index < 4) ? m_dbg_ray_found[p_index] : false; }
		// Tire selection
	int get_corner_count() const override { return 4; }
	void set_corner_tire(int p_index, const Ref<TireModel> &p_tire) override;
	Ref<TireModel> get_corner_tire(int p_index) const override;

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
  	void step(double p_delta) override;

	void reset() override;
	// Honestly i would recomend t2c(6DOF ) over building T2b, 
	// t2b looked humble untill the moment i introduced raycast
	// then shit turned real. Real bugs with real personalities.
};