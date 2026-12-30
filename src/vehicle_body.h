#pragma once

#include <cmath>

#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/vector3.hpp>
#include <godot_cpp/classes/time.hpp>
#include "simulated_entity.h"
#include "tire_model.h"
#include "drivetrain_base.h"

using namespace godot;

// 
// VehicleBody - shared base for all vehicle tiers
// 
// Owns state and helpers that every tier shares:
//   - Mass and geometry
//   - Driver inputs (throttle, brake, steer)
//   - Torque and angle limits
//   - Wheel angular velocities
//   - Resistance forces (rolling + drag + low-speed damping)
//   - Wheel spin integration helper
//   - ABS / TCS
// Subclasses own their orientation state (yaw scalar vs quaternion) and
// their per-tier step() logic.
//
// Registered as abstract — cannot be instantiated from GDScript.
// 
class VehicleBody : public SimulatedEntity {
	GDCLASS(VehicleBody, SimulatedEntity)

protected:
	// Optional override for tiers that supply their own aero drag model.
	// When true, apply_resistance() skips the 0.4*v^2 drag term but still
	// applies rolling resistance and anti-creep damping. T2c overrides this
	// — it runs a proper 0.5*rho*Cd*A*v^2 model in step() 
	// 
	virtual bool has_custom_drag() const { return false; }

   	// --- Mass and geometry ---
	float m_mass = 800.0f;
	float m_wheel_base = 2.6f;
	float m_track_width = 1.6f;
	float m_cg_to_front = 1.3f;
	float m_cg_to_rear = 1.3f;
	float m_wheel_radius = 0.4f;
	float m_wheel_inertia = 1.5f;

	// Where the weight sits above the wheels. 0 = measure it from the
	// suspension. Set 1.4 for a bus, 2.0 for a matatu, 0.3 for a low
	// sports car. T2c ignores this — it works from the real contact point.
	// its now exposed to frontend.
	float m_cg_height = 0.0f;

	// Scale only the applied tire moment — suspension restoring moment
	// stays physical. 1.0 = real, 2.0 = double (matatu twerk), 0.5 =
	// muted heavy-vehicle feel. T2a/T2b only; T2c tunes via inertia.
	float m_pitch_feel_multiplier = 1.0f;
	float m_roll_feel_multiplier = 1.0f;

	float m_suspension_travel = 0.3f;

	// Frequency measurement (for stress testing). Tiers call _record_tick()
	// at the start of step(); get_measured_hz() returns the average tick
	// rate over the last ~1-second window.
	double m_measure_start_usec = 0;
	int    m_tick_count = 0;
	float  m_measured_hz = 0.0f;

    	void _record_tick() {
		m_tick_count++;
		double now = ::godot::Time::get_singleton()->get_ticks_usec();
		if (m_measure_start_usec == 0.0) { m_measure_start_usec = now; return; }
		double elapsed = now - m_measure_start_usec;
		// Ghost transitions remove the body from the scheduler for
		// potentially many seconds. On re-add, `elapsed` would be huge
		// and `tick_count` tiny → measured_hz ≈ 0. Detect gaps > 2 s
		// and reset the window silently.
		if (elapsed > 2000000.0) {
			m_tick_count = 0;
			m_measure_start_usec = now;
			return;
		}
		if (elapsed >= 1000000.0) {
			m_measured_hz = m_tick_count / (float)(elapsed * 1e-6);
			m_tick_count = 0;
			m_measure_start_usec = now;
		}
	} 	
    Vector3 m_suspension_mounts[4] = {
        Vector3(1.3f, -0.1f, -0.8f), // FL
        Vector3(1.3f, -0.1f, 0.8f),  // FR
        Vector3(-1.3f, -0.1f, -0.8f),// RL
        Vector3(-1.3f, -0.1f, 0.8f)  // RR
	};
	// Tuning parameters
	float m_brake_bias = 0.6f;    // Fraction to front axle. 0.6 = 60/40.
	int m_drive_layout = 0;       // 0 = AWD, 1 = RWD, 2 = FWD
	float m_base_friction = 1.1f; // Tire grip. 1.0 = dry asphalt.
    
	// Stores the last output from each tire for telemetry/visuals
	WheelOutput m_wheel_outputs[4];

	// Physics space + chassis RIDs, used for suspension raycasts.
	RID m_space_rid;
	RID m_chassis_rid;

	// Yaw inertia (kg·m²). Used by scalar-yaw tiers (T1, T2a, T2b).
	// update_derived_inertias() recomputes it from mass × wheelbase²:
	//   800 kg, 2.6 m → 2974     (default)
	//   1200 kg, 2.8 m → 5174    (sedan)
	//   12000 kg, 6.0 m → 237600 (bus)
	// The coefficient (0.55) is roughly 2.5× the physical car value —
	// game inertia is oversized for stability with the tire models.
	// That's how you avoid bugs with personalties.
	float m_yaw_inertia = 3000.0f;

	// Recompute derived inertias from mass and geometry. Call from
	// set_mass() and set_wheel_base() after they change.
	// Base: m_yaw_inertia. T2c overrides for the full 6-DOF tensor.
	virtual void update_derived_inertias() {
		m_yaw_inertia = 0.55f * m_mass * m_wheel_base * m_wheel_base;
	}

	// --- Wheels (order: FL, FR, RL, RR). T1/T2a use slots 0 and 1 only. --
	float m_omega[4] = {0.0f, 0.0f, 0.0f, 0.0f};

	// --- Drivetrain (default installed in constructor) --
	// Every tier holds one. Swappable at runtime via set_drivetrain().
	Ref<DrivetrainBase> m_drivetrain;

	// --- Driver inputs --
	float m_throttle = 0.0f;
	float m_brake_input = 0.0f;
	float m_steer_input = 0.0f;

	// Handbrake: rear-only brake, separate from the service brake. Used
	// for launch staging (hold while engine revs) and drift initiation.
	float m_handbrake_input = 0.0f;
	// Torque at the rear axle. Split across the two rear wheels in
	// 4-wheel tiers, applied whole to the bicycle rear in T2a.
	// 12000 holds a boosted RWD launch (~4000 Nm/wheel drive torque).
	// 12000 is not enough though, try 35000 in frontend.
	float m_max_handbrake_torque = 12000.0f;

	// --- Limits ---
	// Wheel-side torque. No gearbox in this tier — DrivetrainSimple
	// returns this value directly.
	float m_max_engine_torque = 2000.0f;
	float m_max_brake_torque = 6000.0f;
	float m_max_steer_angle = 0.25f;

	// --- ABS & TCS --
	bool m_abs_enabled = true;
	bool m_tcs_enabled = true;
	float m_abs_slip_threshold = 0.10f; // Slip ratio at which ABS kicks in
	// Slip ratio at which TCS kicks in. Peak grip sits around 0.12–0.15,
	// so 0.15 means: let the tire reach peak, then catch it on the way down.
	float m_tcs_slip_threshold = 0.15f; 

	static void _bind_methods();

	// Apply rolling resistance, aero drag, and low-speed damping to
	// m_velocity. Call near the end of step(), after force accumulation.
	void apply_resistance(double p_dt);

	// Aero
	float m_aero_balance = 0.3f; // Fraction of downforce at FRONT axle (0.3 = 30% front, 70% rear)

	// Integrate one wheel's angular velocity. p_wheel_multiplier is 2.0 for
	// bicycle models (one virtual wheel = two physical wheels) and 1.0 for
	// per-wheel tiers (4-wheel vehicles).
	void integrate_wheel_spin(int p_index, float p_force_x,
		float p_drive_torque, float p_brake_torque, double p_dt,
		float p_wheel_multiplier);


public:
	VehicleBody();          // installs default DrivetrainSimple
	~VehicleBody() override = default;

	// Reset to a clean stop. Called by the frontend on respawn/teleport.
	// Base version clears linear velocity and wheel spin. Subclasses
	// override to also clear their tier-specific state (orientation,
	// angular velocity, suspension oscillation, etc.).
	virtual void reset();

	// --- Drivetrain --
	void set_drivetrain(const Ref<DrivetrainBase> &p_drivetrain);
	Ref<DrivetrainBase> get_drivetrain() const;

	// Convenience forwarding — reads from m_drivetrain->get_engine_rpm().
	// Returns 0 if no drivetrain is installed (defensive, shouldn't happen).
	float get_engine_rpm() const;
    float get_engine_load() const;
    float get_engine_torque() const;
    float get_turbo_pressure() const;
    int   get_engine_state() const;
	float get_measured_hz() const { return m_measured_hz; }

	// Driver inputs
	void set_throttle(float p_val);
	float get_throttle() const;

	void set_brake(float p_val);
	float get_brake() const;
	void set_steer(float p_val);
	float get_steer() const;

	

	// --- Brake torque readback (computed from inputs, for HUD/debug) ---
	float get_brake_torque_total() const { return m_brake_input * m_max_brake_torque; }
	float get_brake_torque_front() const { return m_brake_input * m_max_brake_torque * m_brake_bias; }
	float get_brake_torque_rear()  const { return m_brake_input * m_max_brake_torque * (1.0f - m_brake_bias); }

	void set_handbrake_input(float p_val);
	float get_handbrake_input() const;

	void set_max_handbrake_torque(float p_val);
	float get_max_handbrake_torque() const;

	float get_wheel_slip_ratio(int p_index) const;
	float get_wheel_slip_angle(int p_index) const;
	float get_wheel_omega(int p_index) const; // NEW
	void set_mass(float p_mass);
	float get_mass() const;

	// Maximum wheel-side torque. Used directly by T2a/T2b/T2c/T3.
	// T1's DrivetrainSimple has its own m_max_wheel_torque — set both
	// to keep them matched. Deliberately separate (no hidden coupling).
	void set_max_engine_torque(float p_val);
	float get_max_engine_torque() const;

	void set_max_brake_torque(float p_val);
	float get_max_brake_torque() const;

	void set_max_steer_angle(float p_val);
	float get_max_steer_angle() const;

	void set_cg_to_front(float p_cg);
	float get_cg_to_front() const;

	void set_brake_bias(float p_bias);
	float get_brake_bias() const;

	void set_drive_layout(int p_layout);
	int get_drive_layout() const;

	void set_aero_balance(float p_val);
	float get_aero_balance() const;

	void set_base_friction(float p_friction);
	float get_base_friction() const;

	// CG height override for pitch/roll moment (T2a/T2b tiers).
	// 0 = use actual m_position.y. Positive = fixed override.
	// Range: 0 .. 3.0 m (covers race car .. semi truck .. exaggerated).
	void set_cg_height(float p_val);
	float get_cg_height() const;

	// Pitch/roll feel multipliers (T2a/T2b tiers).
	// Scales ONLY applied tire-force moment; restoring suspension moment
	// unchanged. 1.0 = physical, >1 = exaggerated, <1 = muted.
	void set_pitch_feel_multiplier(float p_val);
	float get_pitch_feel_multiplier() const;
	void set_roll_feel_multiplier(float p_val);
	float get_roll_feel_multiplier() const;

	void set_abs_enabled(bool p_enabled) { m_abs_enabled = p_enabled; }
	bool get_abs_enabled() const { return m_abs_enabled; }
	void set_abs_slip_threshold(float p_val) { m_abs_slip_threshold = Math::clamp(p_val, 0.05f, 0.9f); }
	float get_abs_slip_threshold() const { return m_abs_slip_threshold; }

	void set_tcs_enabled(bool p_enabled) { m_tcs_enabled = p_enabled; }
	bool get_tcs_enabled() const { return m_tcs_enabled; }
	void set_tcs_slip_threshold(float p_val) { m_tcs_slip_threshold = Math::clamp(p_val, 0.05f, 0.9f); }
	float get_tcs_slip_threshold() const { return m_tcs_slip_threshold; }

    void set_wheel_base(float p_val) {
	if (std::isnan(p_val)) return;
	m_wheel_base = std::max(p_val, 0.5f);

	// CG can't sit closer than 0.5 m to either axle. Shrinking the
	// wheelbase can push it out — pull it back in.
	m_cg_to_front = Math::clamp(m_cg_to_front, 0.5f, m_wheel_base - 0.5f);

	// Rear arm is derived. Recompute so call order (wheelbase first,
	// CG first) doesn't matter.
	m_cg_to_rear = m_wheel_base - m_cg_to_front;
	update_derived_inertias();
	}
	float get_wheel_base() const { return m_wheel_base; }
	
	void set_track_width(float p_val) {
		//
		// Reject NaN — propagates into ackermann geometry and corner
		// positions in the 4-wheel tiers.
		if (std::isnan(p_val)) return;
		m_track_width = p_val;
	}
	float get_track_width() const { return m_track_width; }

	void set_wheel_radius(float p_val) {
		//
		// Reject NaN — m_wheel_radius feeds slip ratio, reaction torque,
		// and the raycast length in T2c. NaN would poison all three.
		if (std::isnan(p_val)) return;
		m_wheel_radius = p_val;
	}
	float get_wheel_radius() const { return m_wheel_radius; }

	//Set physics space for raycasting
	void set_space_rid(const RID &p_rid);
	RID get_space_rid() const;

	virtual void set_yaw(float p_yaw);

	void set_suspension_travel(float p_val);
	float get_suspension_travel() const;

	void set_chassis_rid(const RID &p_rid);

	// passed from C# to sync the visual nodes with the physics
    void set_suspension_mount(int index, const Vector3 &p_pos);
    Vector3 get_suspension_mount(int index) const;

	// --- Tire selection --
	
	virtual int get_corner_count() const = 0;

	virtual void set_corner_tire(int p_index, const Ref<TireModel> &p_tire);
	virtual Ref<TireModel> get_corner_tire(int p_index) const;

	// Convenience: install the same tire at every corner.
	//void set_all_tires(const Ref<TireModel> &p_tire);
};