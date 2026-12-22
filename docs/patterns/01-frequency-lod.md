# 01 — Frequency LOD: Time as the Budget

## The problem

1000 vehicles. 60 Hz physics. 12 raycasts per wheel on the player's
car. That is 36,000 raycasts per tick if every car runs at full
fidelity. Not sustainable.

You want to simulate them all anyway. The trick is not "simulate
some." The trick is to **simulate each of them at the frequency its
distance and importance deserve**.

## The mechanism

`SimulationScheduler` advances each entity at its own rate:

    distance_factor = 1 - dist / max_distance        (clamp [0,1])
    priority        = distance_factor * 0.7 + importance * 0.3
    frequency       = lerp(min_frequency, max_frequency, priority)
                      * quality                       (global adaptive)
    interval        = 1 / frequency
    accumulator    += p_delta                         (fixed physics tick)
    while accumulator >= interval:
        entity.step(interval)
        accumulator -= interval

An entity near the player: `distance_factor ≈ 1`, `priority ≈ 1`,
`frequency ≈ max_frequency` (default 100 Hz). Ticks every 10 ms.

An entity at the far edge: `distance_factor ≈ 0`,
`priority ≈ 0.3 * importance`. With default `importance = 0.5`:
`priority = 0.15`, `frequency ≈ 19 Hz`. Ticks every 52 ms.

Same `step()`. Same physics. Different cadence.

## Tiers ARE simulation LOD

T1, T2a, T2b, T2c, T3 are not tiers of quality. They are tiers of
**fidelity**. Combine tier with frequency:

| Distance     | Tier | Frequency | Cost vs near T2c |
|--------------|------|-----------|------------------|
| 0–20 m       | T2c  | 60 Hz     | 100%             |
| 20–50 m      | T2b  | 30 Hz     | ~5%              |
| 50–100 m     | T2a  | 15 Hz     | ~1.5%            |
| 100–200 m    | T1   | 10 Hz     | ~0.25%           |
| 200+ m       | T1   | 5 Hz      | ~0.1%            |

1000 vehicles: 20 near you cost as much as 980 distant ones. **Total
raycasts: dominated by the 20 near.** This is the architecture's
largest single lever. Most engines do LOD at the rendering layer.
gdext-lab does it at the simulation layer.

## The subtlety: frequency is a physics parameter

Every stateful system uses `dt` from `step()`:

- **V3 relaxation** — first-order lag. `dt` sets the lag time
  constant. Slower ticks → tire snaps to target slip faster → drift
  dynamics change. Deliberate LOD — distant cars don't need accurate
  tire transient response.
- **V4 thermals** — heating/cooling integration uses `dt`. Frequency
  changes thermal numerical accuracy. Usually acceptable; distant
  cars don't need to overheat correctly.
- **T2c substepping** — the integrator already substeps to 240 Hz
  internally, so substep cadence is unchanged. Raycast cadence is
  per-tick, so that's what LODs.

The scheduler is not free LOD. It is **physics-parameter LOD**. Write
that in your tuning docs.

## The scheduler's other engines

Beyond frequency LOD, the scheduler also owns:

- **Adaptive quality** — a signed budget controller that degrades
  `m_quality` when the scheduler is over budget and recovers when
  under. See `06-adaptive-scheduler.md`.
- **Mutation safety** — entities added/removed during iteration are
  handled by snapshot + membership recheck. `step()` is allowed to
  call `add_entity()` / `remove_entity()` without corrupting the loop.
- **Finite sanitization** — `sanitize_finite()` is called on every
  entity every tick, after `step()`, before the frontend reads the
  position. Non-finite state from direct accumulation resets to zero
  instead of crashing `Node3D.global_position`.

## Doctrine

> **The scheduler owns `when`. Every entity owns `what`. Frequency is
> a physics parameter, not a rendering trick. Tier is fidelity.
> Distance is budget. Together they decide what is real.**

## Anti-patterns

- **Do not bind `step()` to GDScript.** The scheduler is the only
  clock. Binding `step()` lets frontend code double-step — corrupts
  stateful physics.
- **Do not change `dt` inside `step()`.** Substeps live *inside* the
  tier (see T2c at 240 Hz). Bending `dt` breaks V3/V4 assumptions.
- **Do not fight the scheduler with timers.** Use `importance` to bias
  frequency, not to override it.
- **Do not assume two entities at different frequencies stay in sync.**
  They are not supposed to. They are simulating different levels of
  reality.

## Code witness

- `src/simulation_scheduler.h` — config, controller state, entity list
- `src/simulation_scheduler.cpp` — `_physics_process()`,
  `_update_quality()`
- `src/simulated_entity.h/.cpp` — the interface every entity implements
- `src/vehicle_body_t2c.cpp` — reference tier that uses substeps to
  survive frequency LOD