#pragma once

#include <cmath>

#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/vector3.hpp>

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
//   -ABS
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

	// Effective CG height above ground for pitch/roll moment from tire
	// forces (T2a/T2b tiers). 0 = auto: use m_position.y (actual current
	// CG height above ground; physically correct on this chassis).
	// Positive value = fixed override in meters. Set to 1.4 for a bus,
	// 2.0 for an exaggerated "matatu" tilt, 0.3 for a low sports car.
	// T2c ignores this — it uses contact-point cross product directly.
	float m_cg_height = 0.0f;

	// Feel multipliers for tire-force-induced body motion. These scale
	// ONLY the applied moment from tire contact forces (accel pitch,
	// lateral roll), NOT the suspension's restoring moment. Result:
	//   1.0 = physical (default)
	//   2.0 = doubled pitch/roll response (matatu twerk)
	//   0.5 = muted, heavy-vehicle feel
	// T2a/T2b only. T2c uses real inertia tensor; tuning handled there
	// by mass/inertia geometry.
	float m_pitch_feel_multiplier = 1.0f;
	float m_roll_feel_multiplier = 1.0f; 

	float m_suspension_travel = 0.3f;

	
    Vector3 m_suspension_mounts[4] = {
        Vector3(1.3f, -0.1f, -0.8f), // FL
        Vector3(1.3f, -0.1f, 0.8f),  // FR
        Vector3(-1.3f, -0.1f, -0.8f),// RL
        Vector3(-1.3f, -0.1f, 0.8f)  // RR
	};
	// Tuning parameters
	float m_brake_bias = 0.6f; // Fraction to FRONT axle (0.6 = 60% front, 40% rear)
	int m_drive_layout = 0; // 0 =awd 1 RWD , 2 = FWD
	float m_base_friction = 1.1f; // Tire grip(1.0 = dry)
    
	// Stores the last output from each tire for telemetry/visuals
	WheelOutput m_wheel_outputs[4];

	//physics space RID, used for suspentsion raycast
	RID m_space_rid;
	RID m_chassis_rid;

	// Yaw inertia (kg·m²). Used by scalar-yaw tiers (T1, T2a, T2b).
	// Default 3000 matches an ~800 kg car with the default 2.6 m wheelbase.
	// Call update_derived_inertias() after changing mass or wheelbase —
	// the formula (0.15 * m * L²) tracks real cars across sizes:
	//   800 kg, 2.6 m → 811  (default, close to 3000 scale)
	//   1200 kg, 2.8 m → 1411 (sedan)
	//   12000 kg, 6.0 m → 64800 (bus)
	// The thin-rod formula (m*L²/12) underestimates by 4-5x because mass
	// concentrates near the center; 0.15 is the empirical car factor.
	float m_yaw_inertia = 3000.0f;

	// Recompute derived inertias from mass and geometry. Call from
	// set_mass() and set_wheel_base() after those values change.
	// Base version updates m_yaw_inertia (scalar-yaw tiers).
	// T2c overrides to also update m_inertia (full 6-DOF tensor).
	virtual void update_derived_inertias() {
		// Coefficient calibrated to reproduce the hand-tuned 3000 kg·m²
		// at the reference config (800 kg, 2.6 m wheelbase). The tuned
		// value is deliberately ~2.5x the physical sedan value (0.22) —
		// game inertia is oversized for stability with the tire models.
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

	// Handbrake: strong rear-only brake. Used for launch staging (hold car
	// still while engine revs) and drift initiation. Independent of the
	// service brake so it can hold when service brake torque isn't enough
	// for the launch torque (e.g. boosted RWD).
	float m_handbrake_input = 0.0f;
	// Total handbrake torque per rear axle (split across 2 wheels in 4-wheel
	// tiers via *0.5f, applied whole to bicycle rear in T2a). 12000 Nm is
	// enough to hold a boosted RWD launch (~4000 Nm per wheel drive torque).
	float m_max_handbrake_torque = 12000.0f;

	// --- Limits ---
	// Wheel-side torque. What DrivetrainSimple returns directly, no gearbox.
    // 
	float m_max_engine_torque = 2000.0f;
	float m_max_brake_torque = 6000.0f;
	float m_max_steer_angle = 0.25f;

	// --- ABS & TCS --
	bool m_abs_enabled = true;
	bool m_tcs_enabled = true;
	float m_abs_slip_threshold = 0.10f; // Slip ratio at which ABS kicks in
	// Raised from 0.10 → 0.15. Peak grip for V2 tires is around 0.12-0.15,
	// so threshold 0.10 was firing TCS before the tire reached peak —
	// keeping slip permanently below optimal and forcing the hunt cycle
	// to engage on every throttle application. 0.15 lets the tire reach
	// peak grip, then TCS catches any excursion past it.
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

	// Maximum engine/wheel torque. Used directly by T2a/T2b/T2c/T3 as
	// wheel-side torque. For T1, the installed DrivetrainSimple has its
	// own m_max_wheel_torque — call set_max_wheel_torque() on the
	// drivetrain separately to keep them matched. Both setters exist
	// deliberately to avoid hidden coupling between body and drivetrain.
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

	// --- Exposing dimensions to frontend --
	void set_wheel_base(float p_val) {
		//
		// Reject NaN — would propagate into m_cg_to_rear, then into load
		// split, weight transfer, and geometry offsets; every physics step
		// downstream would be wrong.
		if (std::isnan(p_val)) return;
		// Enforce the same 0.5 m minimum used by set_cg_to_front. Without
		// this, a wheelbase shorter than cg_to_front + 0.5 produces a
		// negative m_cg_to_rear (rear arm behind the CG) — physically
		// impossible and produces negative load split downstream.
		m_wheel_base = p_val > 0.5f ? p_val : 0.5f;
		//
		// Re-clamp cg_to_front to the (possibly smaller) wheelbase. The
		// only way cg_to_front can be out of range after this is if
		// set_wheel_base was called with a value smaller than the current
		// cg_to_front + 0.5 — a real frontend scenario met before(shrinking the car).
		if (m_cg_to_front < 0.5f) m_cg_to_front = 0.5f;
		if (m_cg_to_front > m_wheel_base - 0.5f) m_cg_to_front = m_wheel_base - 0.5f;
		//
		// Recompute rear CG so the order of set_wheel_base / set_cg_to_front
		// doesn't matter. Without this, calling set_cg_to_front before
		// set_wheel_base leaves m_cg_to_rear computed from the old wheelbase.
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