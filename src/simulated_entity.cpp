#include "simulated_entity.h"

#include <cmath>
void SimulatedEntity::_bind_methods() {
	// step() is deliberately NOT bound. It's scheduler-driven — the
	// accumulator is the only thing that decides when an entity steps.
	// Binding step() let frontend code call it directly, producing a
	// double-step in the same physics tick, which the tier physics
	// integrators (integrate_wheel_spin, apply_resistance, etc.) cannot
	// detect and which corrupts state nondeterministically.
	ClassDB::bind_method(D_METHOD("set_position", "position"), &SimulatedEntity::set_position);
	ClassDB::bind_method(D_METHOD("get_position"), &SimulatedEntity::get_position);
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "position"), "set_position", "get_position");

	ClassDB::bind_method(D_METHOD("set_velocity", "velocity"), &SimulatedEntity::set_velocity);
	ClassDB::bind_method(D_METHOD("get_velocity"), &SimulatedEntity::get_velocity);
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "velocity"), "set_velocity", "get_velocity");

	ClassDB::bind_method(D_METHOD("set_importance", "importance"), &SimulatedEntity::set_importance);
	ClassDB::bind_method(D_METHOD("get_importance"), &SimulatedEntity::get_importance);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "importance"), "set_importance", "get_importance");

	ClassDB::bind_method(D_METHOD("get_priority"), &SimulatedEntity::get_priority);
	ClassDB::bind_method(D_METHOD("get_current_frequency"), &SimulatedEntity::get_current_frequency);
	ClassDB::bind_method(D_METHOD("get_accumulator"), &SimulatedEntity::get_accumulator);
}

void SimulatedEntity::set_position(const Vector3 &p_pos) {
	// Reject any non-finite component (±inf as well as NaN). NaN pos makes
	// the next scheduler distance calculation produce a NaN dist_sq, which
	// silently drops the entity's priority to 0 for one tick (NaN < max is
	// false). Infinite pos passes isnan but is equally unrecoverable: it
	// produces inf - inf = NaN downstream, and reaches Node3D.global_position
	// where Godot asserts is_finite() and crashes the frontend. Both cases
	// are silently ignored — an invalid source is a bug to fix upstream, not
	// to spam the log every frame.
	if (!std::isfinite(p_pos.x) || !std::isfinite(p_pos.y) || !std::isfinite(p_pos.z)) return;
	m_position = p_pos;
}

Vector3 SimulatedEntity::get_position() const {
	return m_position;
}

void SimulatedEntity::set_velocity(const Vector3 &p_vel) {
	// Reject non-finite. NaN velocity becomes NaN position on the next
	// step() and the entity is permanently poisoned — no recovery path
	// exists. Infinite velocity has the same property and additionally
	// crashes Node3D.global_position.
	if (!std::isfinite(p_vel.x) || !std::isfinite(p_vel.y) || !std::isfinite(p_vel.z)) return;
	m_velocity = p_vel;
}

Vector3 SimulatedEntity::get_velocity() const {
	return m_velocity;
}

void SimulatedEntity::set_importance(float p_importance) {
	// Non-finite (NaN or ±inf) must not reach the clamp. The ternaries
	// (x < 0) and (x > 1) are both false for NaN, so NaN would pass
	// unchanged; ±inf clamps to 0 or 1, producing an extreme-urgency
	// entity that looks legitimate downstream. Neutral default (0.5)
	// rather than 0 or 1 — an invalid importance shouldn't make the
	// entity either invisible or maximally urgent.
	if (!std::isfinite(p_importance)) {
		p_importance = 0.5f;
	}
	m_importance = p_importance < 0.0f ? 0.0f : (p_importance > 1.0f ? 1.0f : p_importance);
}

float SimulatedEntity::get_importance() const {
	return m_importance;
}

float SimulatedEntity::get_priority() const {
	return m_priority;
}

void SimulatedEntity::set_priority(float p_priority) {
	// Non-finite input would violate strict weak ordering if the scheduler
	// ever sorts by priority. Reject both NaN and ±inf. Log the first of an
	// "outbreak" so upstream bugs aren't silently masked, but suppress
	// repeats so a persistent bad value doesn't flood the log at
	// physics-tick rate. The warned flag resets on the next valid input,
	// so a fixed-then-rebroken caller re-logs.
	static thread_local bool warned = false;
	if (!std::isfinite(p_priority)) {
		if (!warned) {
			ERR_PRINT("SimulatedEntity::set_priority received non-finite value — clamped to 1.0. "
				"This is an upstream bug; the source should not pass non-finite values.");
			warned = true;
		}
		p_priority = 1.0f;
	} else {
		warned = false;
	}
	m_priority = p_priority < 0.0f ? 0.0f : (p_priority > 1.0f ? 1.0f : p_priority);
}

float SimulatedEntity::get_current_frequency() const {
	return m_current_frequency;
}

void SimulatedEntity::set_current_frequency(float p_freq) {
	// 0 or negative frequency would produce 1/f = inf downstream.
	// +inf passes the current isnan guard AND survives the (< 0.01f)
	// check — it would give interval = 1/inf = 0 downstream, silently
	// killing the integration cadence for that entity. Guard on
	// isfinite so ±inf is caught the same way as NaN.
	static thread_local bool warned = false;
	if (!std::isfinite(p_freq)) {
		if (!warned) {
			ERR_PRINT("SimulatedEntity::set_current_frequency received non-finite value — clamped to 0.01 Hz. "
				"This is an upstream bug.");
			warned = true;
		}
		p_freq = 0.01f;
	} else {
		warned = false;
		if (p_freq < 0.01f) {
			p_freq = 0.01f;
		}
	}
	m_current_frequency = p_freq;
}

float SimulatedEntity::get_accumulator() const {
	return m_accumulator;
}

void SimulatedEntity::set_accumulator(float p_acc) {
	// Huge accumulators cause catch-up spirals on the next tick.
	// The scheduler clamps this too, but defense in depth is cheap.
	// Log the first of an outbreak — see set_priority. Guard on
	// isfinite: ±inf would otherwise fall to the (< 0.0f) and
	// (> 20.0f) clamps for the right result on the wrong path, and
	// the console message would lie about NaN.
	static thread_local bool warned = false;
	if (!std::isfinite(p_acc)) {
		if (!warned) {
			ERR_PRINT("SimulatedEntity::set_accumulator received non-finite value — clamped to 0. "
				"This is an upstream bug.");
			warned = true;
		}
		p_acc = 0.0f;
	} else {
		warned = false;
		if (p_acc < 0.0f) {
			p_acc = 0.0f;
		}
	}
	// 20 seconds is the absolute backstop. The scheduler caps accumulators
	// at interval * max_steps_per_tick (~0.4 s at 5 Hz) each tick, so this
	// clamp only fires if the entity is stepped outside the scheduler or
	// a bug bypasses the normal path. 20 s = 80 missed ticks at 4 Hz —
	// already catastrophic, but bounded so a runaway isn't unbounded.
	if (p_acc > 20.0f) {
		p_acc = 20.0f;
	}
	m_accumulator = p_acc;
}

bool SimulatedEntity::sanitize_finite() {
	bool sanitized = false;
	// Position: a non-finite m_position crashes Node3D.global_position
	// when the frontend assigns it. There is no meaningful "last good"
	// recovery without extra state, so reset to origin. The setter
	// guards reject non-finite *external* input; this catches non-finite
	// state produced by *internal* accumulation inside subclass step()
	// (e.g. `m_position.x += m_velocity.x * dt` when m_velocity went bad).
	if (!std::isfinite(m_position.x) || !std::isfinite(m_position.y) || !std::isfinite(m_position.z)) {
		m_position = Vector3();
		sanitized = true;
	}
	// Velocity: same reasoning. A non-finite velocity would re-poison
	// position on the very next step. Zero it.
	if (!std::isfinite(m_velocity.x) || !std::isfinite(m_velocity.y) || !std::isfinite(m_velocity.z)) {
		m_velocity = Vector3();
		sanitized = true;
	}
	// priority / frequency / accumulator are only written through their
	// guarded setters — no direct-write bypass exists, so they cannot
	// reach a non-finite state and are not touched here.
	return sanitized;
}

void SimulatedEntity::step(double p_delta) {
	// Default behavior: linear motion. Subclasses override for real simulation.
	m_position += m_velocity * (float)p_delta;
}