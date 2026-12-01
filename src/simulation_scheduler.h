#pragma once

#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/vector3.hpp>
#include <vector>

#include "simulated_entity.h"

using namespace godot;

class SimulationScheduler : public Node {
	GDCLASS(SimulationScheduler, Node)

	// --- Configuration ---
	float m_max_frequency = 100.0f;
	float m_min_frequency = 5.0f;
	float m_max_distance = 200.0f;
	Vector3 m_reference_position;

	// Max entity step() calls per scheduler tick. Prevents catch-up
	// spirals if an entity has fallen behind. Effective frequency cap is
	// m_max_steps_per_tick * physics_ticks_per_second — at 60 Hz physics,
	// 4 gives an effective max of 240 Hz. If m_max_frequency is set above
	// this, the cap silently limits the entity's real rate. Raise this
	// alongside m_max_frequency when using higher tick budgets.
	int m_max_steps_per_tick = 4;

	// --- Per-tick statistics, readable from GDScript ---
	int m_last_step_count = 0; // this tick: how much work did I just do?
	int m_total_steps = 0;     // since startup: total work
	int m_total_ticks = 0;     // since startup: how many ticks have I run?
	float m_cached_avg_freq = 0.0f; // recomputed each tick, O(1) read

	// --- Adaptive quality control ---
	// Current global quality multiplier applied to every entity's frequency.
	// 1.0 = full speed. Lower values degrade every entity proportionally.
	float m_quality = 1.0f;

	// Controller state
	//
	// NOTE on m_target_frame_time_ms: this is the budget for the
	// SCHEDULER'S own wall-clock time, not the full frame budget. The
	// scheduler runs inside _physics_process, which is one part of the
	// frame — rendering, input, and other _process logic also consume
	// the frame. If the true frame budget is 16.67 ms (60 FPS) and other
	// systems use 10 ms, only ~6 ms remain for the scheduler. The default
	// 16.67 = "scheduler sees the full budget" is too generous — degrade
	// fires late (only when scheduler alone is near-frame-budget, at which
	// point FPS is already tanking). Set to 40-50% of the true frame
	// budget for correct headroom. This is a tuning value; the code is
	// correct regardless of what you set it to.
	float m_target_frame_time_ms = 16.67f;   // scheduler budget, see above
	float m_degrade_threshold = 1.15f;
	float m_upgrade_threshold = 0.85f;
	float m_degrade_interval_s = 0.5f;
	float m_upgrade_interval_s = 2.0f;
	float m_degrade_step = 0.1f;
	float m_upgrade_step = 0.05f;
	float m_min_quality = 0.1f;
	float m_max_quality = 1.0f;

	// Wall-clock timestamp of the last _physics_process call. Used to
	// measure real elapsed time between ticks. p_delta is fixed by Godot
	// (1/physics_ticks_per_second) and cannot measure overload — during
	// overload the physics loop runs slower than its nominal rate, so
	// p_delta undercounts the time the controller needs to budget for.
	int64_t m_last_quality_tick_usec = 0;

	// Smoothed measurement of how long _physics_process actually takes.
	// Initialized below the target so the first few ticks of the EMA don't
	// trigger false degradation before real measurements arrive.
	float m_avg_frame_time_ms = 5.0f;
	float m_seconds_over_budget = 0.0f;
	float m_seconds_under_budget = 0.0f;

	// --- Managed entities ---
	std::vector<Ref<SimulatedEntity>> m_entities;

	// Iteration safety. If a step() call mutates m_entities (via add_entity,
	// remove_entity, or clear_entities), a range-for over m_entities is UB:
	// push_back can reallocate and invalidate iterators, erase shifts
	// elements and misaligns the loop pointer. Snapshot iteration + the
	// "was mutated" flag trigger a membership check on mutated ticks only
	// (fast path: no check, no cost).
	bool m_in_step = false;
	bool m_mutated_during_step = false;

protected:
	static void _bind_methods();

public:
	SimulationScheduler() = default;
	~SimulationScheduler() override = default;

	// --- Configuration accessors ---
	// Distance -> frequency mapping:
	//   t = clamp(dist / max_distance, 0, 1)
	//   freq = lerp(max_frequency, min_frequency, t)
	// An entity at distance 0 gets max_frequency.
	// An entity at distance >= max_distance gets min_frequency.
	void set_max_frequency(float p_freq);
	float get_max_frequency() const;

	void set_min_frequency(float p_freq);
	float get_min_frequency() const;

	// Maximum entity step() calls per scheduler tick. See m_max_steps_per_tick
	// comment above. Clamped to [1, 64] — 64 covers 3840 Hz at 60 Hz physics,
	// more than any reasonable game needs.
	void set_max_steps_per_tick(int p_val);
	int get_max_steps_per_tick() const;

	void set_max_distance(float p_dist);
	float get_max_distance() const;

	void set_reference_position(const Vector3 &p_pos);
	Vector3 get_reference_position() const;

		// --- Adaptive quality ---
	void set_target_frame_time_ms(float p_ms);
	float get_target_frame_time_ms() const;
	float get_quality() const;

	// Force a specific quality level. Clamped to [m_min_quality, m_max_quality].
	// Intended for debug overlays, headless tests, and admin tools — normal
	// operation updates m_quality via the adaptive controller. Emits
	// quality_changed if the value actually changes.
	void set_quality(float p_val);

	// Emitted when the quality level changes.
	// Argument: the new quality value (0.0 to 1.0).
	// (Signal declared below in _bind_methods as "quality_changed")

	// --- Entity management ---
	void add_entity(const Ref<SimulatedEntity> &p_entity);
	void remove_entity(const Ref<SimulatedEntity> &p_entity);
	void clear_entities();
	int get_entity_count() const;
	Array get_entities() const;

	// --- Statistics ---
	int get_last_step_count() const;
	int get_total_steps() const;
	int get_total_ticks() const;
	float get_average_frequency() const;

	// Each tick, for every entity:
	//   1. recompute target frequency from distance
	//   2. accumulator += p_delta
	//   3. while accumulator >= 1/freq: step(1/freq), accumulator -= 1/freq
	// p_delta is clamped to [0, kMaxFrameDelta] to prevent catch-up spirals.
	void _physics_process(double p_delta) override;
	
	// Pass the wall-clock duration of _physics_process in milliseconds.
	// p_real_dt is the real wall-clock time since the last tick (clamped),
	// not the fixed physics p_delta — see _physics_process comment.
	void _update_quality(float p_elapsed_ms, float p_real_dt);
};