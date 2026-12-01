#include "simulation_scheduler.h"

#include <algorithm>
#include <cmath>

#include <godot_cpp/classes/time.hpp>
#include <godot_cpp/core/math.hpp>

namespace {
constexpr float MIN_SAFE_FREQ = 0.01f;   // Hz, avoids 1/f = inf downstream
constexpr double MAX_FRAME_DELTA = 0.25; // s, clamps huge hitches
// MAX_STEPS_PER_TICK is now a member (m_max_steps_per_tick) so it can be
// tuned alongside m_max_frequency. The original hardcoded 4 worked at
// 100 Hz + 60 Hz physics but silently capped entities at 240 Hz — a
// footgun for anyone raising m_max_frequency above ~240.
}

void SimulationScheduler::_bind_methods() {
   
    ClassDB::bind_method(D_METHOD("set_max_frequency", "freq"), &SimulationScheduler::set_max_frequency);
    ClassDB::bind_method(D_METHOD("get_max_frequency"),        &SimulationScheduler::get_max_frequency);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_frequency"),
                 "set_max_frequency", "get_max_frequency");

    ClassDB::bind_method(D_METHOD("set_min_frequency", "freq"), &SimulationScheduler::set_min_frequency);
    ClassDB::bind_method(D_METHOD("get_min_frequency"),        &SimulationScheduler::get_min_frequency);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "min_frequency"),
                 "set_min_frequency", "get_min_frequency");

    ClassDB::bind_method(D_METHOD("set_max_steps_per_tick", "steps"), &SimulationScheduler::set_max_steps_per_tick);
    ClassDB::bind_method(D_METHOD("get_max_steps_per_tick"),          &SimulationScheduler::get_max_steps_per_tick);
    ADD_PROPERTY(PropertyInfo(Variant::INT, "max_steps_per_tick"),
                 "set_max_steps_per_tick", "get_max_steps_per_tick");

    ClassDB::bind_method(D_METHOD("set_max_distance", "dist"), &SimulationScheduler::set_max_distance);
    ClassDB::bind_method(D_METHOD("get_max_distance"),         &SimulationScheduler::get_max_distance);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_distance"),
                 "set_max_distance", "get_max_distance");

    ClassDB::bind_method(D_METHOD("set_reference_position", "pos"), &SimulationScheduler::set_reference_position);
    ClassDB::bind_method(D_METHOD("get_reference_position"),        &SimulationScheduler::get_reference_position);
    ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "reference_position"),
                 "set_reference_position", "get_reference_position");

    ClassDB::bind_method(D_METHOD("add_entity", "entity"),    &SimulationScheduler::add_entity);
    ClassDB::bind_method(D_METHOD("remove_entity", "entity"), &SimulationScheduler::remove_entity);
    ClassDB::bind_method(D_METHOD("clear_entities"),          &SimulationScheduler::clear_entities);
    ClassDB::bind_method(D_METHOD("get_entity_count"),        &SimulationScheduler::get_entity_count);
    ClassDB::bind_method(D_METHOD("get_entities"),            &SimulationScheduler::get_entities);

    ClassDB::bind_method(D_METHOD("get_last_step_count"),   &SimulationScheduler::get_last_step_count);
    ClassDB::bind_method(D_METHOD("get_total_steps"),       &SimulationScheduler::get_total_steps);
    ClassDB::bind_method(D_METHOD("get_total_ticks"),       &SimulationScheduler::get_total_ticks);
    ClassDB::bind_method(D_METHOD("get_average_frequency"), &SimulationScheduler::get_average_frequency);

    	ClassDB::bind_method(D_METHOD("set_target_frame_time_ms", "ms"), &SimulationScheduler::set_target_frame_time_ms);
	ClassDB::bind_method(D_METHOD("get_target_frame_time_ms"), &SimulationScheduler::get_target_frame_time_ms);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "target_frame_time_ms"), "set_target_frame_time_ms", "get_target_frame_time_ms");

	ClassDB::bind_method(D_METHOD("get_quality"), &SimulationScheduler::get_quality);
	ClassDB::bind_method(D_METHOD("set_quality", "quality"), &SimulationScheduler::set_quality);
    ADD_SIGNAL(MethodInfo("quality_changed", PropertyInfo(Variant::FLOAT, "quality")));
}

void SimulationScheduler::set_max_frequency(float p_freq) {
	if (p_freq < MIN_SAFE_FREQ) {
		p_freq = MIN_SAFE_FREQ;
	}
	m_max_frequency = p_freq;
	if (m_min_frequency > m_max_frequency) {
		m_min_frequency = m_max_frequency;
	}
}



float SimulationScheduler::get_max_frequency() const {
    return m_max_frequency;
}

void SimulationScheduler::set_min_frequency(float p_freq) {
	if (p_freq < MIN_SAFE_FREQ) {
		p_freq = MIN_SAFE_FREQ;
	}
	if (p_freq > m_max_frequency) {
		p_freq = m_max_frequency;
	}
	m_min_frequency = p_freq;
}

float SimulationScheduler::get_min_frequency() const {
    return m_min_frequency;
}

void SimulationScheduler::set_max_steps_per_tick(int p_val) {
    // Clamp to a sane range. 1 is the minimum (a scheduler tick that
    // produces zero steps is useless); 64 covers 3840 Hz at 60 Hz physics.
    if (p_val < 1) p_val = 1;
    if (p_val > 64) p_val = 64;
    m_max_steps_per_tick = p_val;
}

int SimulationScheduler::get_max_steps_per_tick() const {
    return m_max_steps_per_tick;
}

void SimulationScheduler::set_max_distance(float p_dist) {
    m_max_distance = p_dist > 0.0f ? p_dist : 0.0f;
}

float SimulationScheduler::get_max_distance() const {
    return m_max_distance;
}

void SimulationScheduler::set_reference_position(const Vector3 &p_pos) {
    // Reject non-finite. The reference position feeds the distance
    // calculation for EVERY entity each tick. A bad value here poisons
    // every entity's priority and frequency in one shot, corrupting the
    // whole simulation's LOD decisions. Silent reject matches the
    // SimulatedEntity setter policy.
    if (!std::isfinite(p_pos.x) || !std::isfinite(p_pos.y) || !std::isfinite(p_pos.z)) return;
    m_reference_position = p_pos;
}

Vector3 SimulationScheduler::get_reference_position() const {
    return m_reference_position;
}

void SimulationScheduler::add_entity(const Ref<SimulatedEntity> &p_entity) {
	if (!p_entity.is_valid()) {
		return;
	}
	// Reject duplicates. Adding the same entity twice would step it
	// 2x per tick, giving it an effective 2x frequency.
	for (const Ref<SimulatedEntity> &existing : m_entities) {
		if (existing == p_entity) {
			return;
		}
	}
	m_entities.push_back(p_entity);
	// Signal mutation so the outer loop knows to re-check membership.
	if (m_in_step) m_mutated_during_step = true;
}

void SimulationScheduler::remove_entity(const Ref<SimulatedEntity> &p_entity) {
    for (auto it = m_entities.begin(); it != m_entities.end(); ++it) {
        if (*it == p_entity) {
            m_entities.erase(it);
            if (m_in_step) m_mutated_during_step = true;
            return;
        }
    }
}

void SimulationScheduler::clear_entities() {
    m_entities.clear();
    if (m_in_step) m_mutated_during_step = true;
}

int SimulationScheduler::get_entity_count() const {
    return (int)m_entities.size();
}

Array SimulationScheduler::get_entities() const {
    Array out;
    for (const Ref<SimulatedEntity> &e : m_entities) {
        out.append(e);
    }
    return out;
}

int SimulationScheduler::get_last_step_count() const {
    return m_last_step_count;
}

int SimulationScheduler::get_total_steps() const {
    return m_total_steps;
}

int SimulationScheduler::get_total_ticks() const {
    return m_total_ticks;
}

	float SimulationScheduler::get_average_frequency() const {
    return m_cached_avg_freq;
}

void SimulationScheduler::_physics_process(double p_delta) {
	// Clamp huge deltas (scene loads, editor hitches). Without this, a
	// 2-second stall banks 2 seconds of accumulated time per entity.
	if (p_delta > MAX_FRAME_DELTA) {
		p_delta = MAX_FRAME_DELTA;
	}

	// Measure wall-clock time for this tick. p_delta is fixed by Godot
	// (1 / physics_ticks_per_second) and never changes, so it can't
	// measure load. We need our own timer.
	const int64_t start_usec = Time::get_singleton()->get_ticks_usec();

	// Real wall-clock delta since the previous tick, for the quality
	// controller. Unlike p_delta, this catches overload: when physics runs
	// slower than real time, real_dt > p_delta, and the controller's
	// budget counters accumulate at the true rate.
	float real_dt;
	if (m_last_quality_tick_usec == 0) {
		// First tick ever — no history, fall back to p_delta (better
		// than a bogus value from uninitialized state).
		real_dt = (float)p_delta;
	} else {
		real_dt = (float)(start_usec - m_last_quality_tick_usec) / 1000000.0f;
		// Guard against clock going backwards or resolution limit.
		if (real_dt < 0.001f) real_dt = (float)p_delta;
		// Clamp huge gaps (e.g., editor stall, debugger break) so a single
		// hitch doesn't dominate the counters. 1 s is enough to trigger
		// degradation on the next tick.
		if (real_dt > 1.0f) real_dt = 1.0f;
	}
	m_last_quality_tick_usec = start_usec;

	m_total_ticks++;
    m_last_step_count = 0;

    const float max_dist_sq = m_max_distance * m_max_distance;

    // Accumulate the average-frequency sum inside the main loop below.
    // The original code had a second loop after the main loop that
    // recomputed this, and the divisor was m_entities.size() (counting
    // invalid entries) while the sum only added valid entries — the
    // average was biased low. This inline accumulator divides by the
    // actual valid count.
    float freq_sum = 0.0f;
    int valid_count = 0;

    // Snapshot the list. If a step() call mutates m_entities, the range-for
    // over the live vector would be UB (reallocation, iterator invalidation).
    // The snapshot is immune; Ref copies are cheap (atomic refcount).
    // If mutation DID happen, we re-check membership per entity below.
    m_in_step = true;
    m_mutated_during_step = false;
    const std::vector<Ref<SimulatedEntity>> entity_snapshot = m_entities;

    for (const Ref<SimulatedEntity> &entity : entity_snapshot) {
        if (!entity.is_valid()) {
            continue;
        }

        // If a mutation occurred during this tick's iteration, verify the
        // entity is still in the live list before stepping it. A step()
        // that removed an entity shouldn't step it again.
        if (m_mutated_during_step) {
            bool still_present = false;
            for (const Ref<SimulatedEntity> &e : m_entities) {
                if (e == entity) { still_present = true; break; }
            }
            if (!still_present) continue;
        }

        // Feed the average-frequency accumulator. Done here (not in a
        // separate post-loop pass) so it's free.
        valid_count++;
        freq_sum += entity->get_current_frequency();

        // 1. Compute priority from distance and importance.
        Vector3 to_entity = entity->get_position() - m_reference_position;
        float dist_sq = to_entity.length_squared();

        float distance_factor;
        if (dist_sq < max_dist_sq) {
            distance_factor = 1.0f - Math::sqrt(dist_sq) / m_max_distance;
        } else {
            distance_factor = 0.0f;
        }

        float priority = distance_factor * 0.7f + entity->get_importance() * 0.3f;
        priority = priority < 0.0f ? 0.0f : (priority > 1.0f ? 1.0f : priority);
        entity->set_priority(priority);

	        // 2. Map priority to a frequency, then apply the adaptive quality
        //    multiplier. Quality scales every entity's frequency globally.
        float freq = m_min_frequency + priority * (m_max_frequency - m_min_frequency);
        freq *= m_quality;
        if (freq < 0.01f) {
            freq = 0.01f;
        }
        entity->set_current_frequency(freq);

        const float interval = 1.0f / freq;  //time between steps 

        // 3. Accumulate time.
        entity->set_accumulator(entity->get_accumulator() + (float)p_delta);

        // 4. Step as needed, capped to prevent spiral of death.
        int steps_this_entity = 0;
        while (entity->get_accumulator() >= interval &&
               steps_this_entity < m_max_steps_per_tick) {
            entity->step((double)interval);
            entity->set_accumulator(entity->get_accumulator() - interval);
            steps_this_entity++;
            m_total_steps++;
        }
        m_last_step_count += steps_this_entity;

        // Sanitize after step. A subclass step() that writes non-finite
        // state via direct accumulation (bypassing the guarded setters)
        // would otherwise be read by the frontend in the same frame and
        // crash Node3D.global_position. Runs once per entity per tick
        // regardless of whether this tick produced any steps, so stale
        // bad state from a previous tick is also cleared.
        entity->sanitize_finite();

        // If we hit the step cap, clamp the accumulator so it can't
        // grow unbounded and cause a spiral of death on the next tick.
               const float max_accumulated = interval * (float)m_max_steps_per_tick;
        if (entity->get_accumulator() > max_accumulated) {
            entity->set_accumulator(max_accumulated);
        }
    }

    m_in_step = false;

    // Cache the average frequency. Accumulated inside the main loop —
    // see freq_sum / valid_count above. Divider is valid_count (not
    // m_entities.size()) so invalid entries don't bias the average low.
    m_cached_avg_freq = (valid_count > 0) ? (freq_sum / (float)valid_count) : 0.0f;
    	// Measure elapsed wall-clock time and feed it to the controller.
	// Pass real_dt (real wall-clock since last tick), not p_delta (fixed
	// nominal timestep) — see Fix 1 in batch 5 for rationale.
	const int64_t end_usec = Time::get_singleton()->get_ticks_usec();
	const float elapsed_ms = (float)(end_usec - start_usec) / 1000.0f;
	_update_quality(elapsed_ms, real_dt);
}
void SimulationScheduler::set_target_frame_time_ms(float p_ms) {
	m_target_frame_time_ms = p_ms > 1.0f ? p_ms : 1.0f;
}

float SimulationScheduler::get_target_frame_time_ms() const {
	return m_target_frame_time_ms;
}

float SimulationScheduler::get_quality() const {
	return m_quality;
}

void SimulationScheduler::set_quality(float p_val) {
	if (std::isnan(p_val)) return;
	const float clamped = Math::clamp(p_val, m_min_quality, m_max_quality);
	if (clamped != m_quality) {
		m_quality = clamped;
		emit_signal("quality_changed", m_quality);
	}
}
//	
// Adaptive quality controller
//	
// Watches smoothed frame time and adjusts m_quality with hysteresis:
//
//   - STABLE   -> DEGRADING:  frame time > target * degrade_threshold
//                             sustained for degrade_interval_s
//   - STABLE   -> RECOVERING: frame time < target * upgrade_threshold
//                             sustained for upgrade_interval_s
//   - DEGRADING -> STABLE:    frame time back in the acceptable band
//   - RECOVERING -> STABLE:   frame time back in the acceptable band,
//                             quality stepped up by upgrade_step
//
// Quality changes emit the "quality_changed" signal.
//	
void SimulationScheduler::_update_quality(float p_elapsed_ms, float p_real_dt) {
	const float dt = p_real_dt;

	// Smooth the measured wall-clock time with an EMA. Raw values are
	// noisy tick to tick — react to the trend, not the jitter.
	m_avg_frame_time_ms = m_avg_frame_time_ms * 0.9f + p_elapsed_ms * 0.1f;

	const float over_threshold = m_target_frame_time_ms * m_degrade_threshold;
	const float under_threshold = m_target_frame_time_ms * m_upgrade_threshold;

	// Signed budget-bias counters. Over-budget ticks add dt to the over
	// counter AND subtract dt from the under counter; under-budget ticks
	// do the reverse; in-band ticks decay both toward zero.
	//
	// The original implementation reset the OPPOSITE counter on every
	// tick, so oscillating load never accumulated in either direction:
	// 60/40 over/under would silently never fire even though sustained
	// load was far from balanced. The signed form fixes that:
	//   - 100% over:  over += dt per tick, fires at degrade_interval_s.
	//   - 50/50 balanced: over oscillates around 0, never fires.
	//   - 60/40 biased: over drifts up at 0.2*dt per tick, fires eventually.
	//   - In-band:    both decay, controller sees "sustained healthy".
	if (m_avg_frame_time_ms > over_threshold) {
		m_seconds_over_budget += dt;
		m_seconds_under_budget -= dt;
	} else if (m_avg_frame_time_ms < under_threshold) {
		m_seconds_under_budget += dt;
		m_seconds_over_budget -= dt;
	} else {
		// In-band — decay both toward zero at 1x rate
		m_seconds_over_budget -= dt;
		m_seconds_under_budget -= dt;
	}

	// Floor clamp. A very long healthy period would push both counters
	// deeply negative; without this, the next overload burst would need
	// to climb back out of a huge debt before firing, which delays the
	// controller's response. -10 s is 20× the default degrade interval —
	// generous enough for any legitimate oscillation.
	if (m_seconds_over_budget  < -10.0f) m_seconds_over_budget  = -10.0f;
	if (m_seconds_under_budget < -10.0f) m_seconds_under_budget = -10.0f;

	if (m_seconds_over_budget >= m_degrade_interval_s) {
		m_seconds_over_budget = 0.0f;
		const float old = m_quality;
		m_quality = m_quality - m_degrade_step;
		if (m_quality < m_min_quality) m_quality = m_min_quality;
		if (m_quality != old) {
			emit_signal("quality_changed", m_quality);
		}
	} else if (m_seconds_under_budget >= m_upgrade_interval_s) {
		m_seconds_under_budget = 0.0f;
		const float old = m_quality;
		m_quality = m_quality + m_upgrade_step;
		if (m_quality > m_max_quality) m_quality = m_max_quality;
		if (m_quality != old) {
			emit_signal("quality_changed", m_quality);
		}
	}
}

