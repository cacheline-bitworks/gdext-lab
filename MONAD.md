# The Monad

gdext-lab is not a vehicle physics library. It is a **simulation
architecture** that ships with a vehicle physics reference
implementation.

The Monad is the invariant everything derives from:

> **Time, force, and collision are three independent decisions.
> The scheduler owns time. The tier owns force. The collider owns
> collision. None of them are owned by a physics solver.**

That is it. Everything else is a proof of that sentence.

## Why this matters

Most engines fuse all three into one thing — a `RigidBody3D` and a
solver:

- Time: fixed by Godot's `physics_ticks_per_second`
- Force: computed inside the solver's contact loop
- Collision: resolved by the solver's impulse pass

You cannot change one without changing the others. LOD is a rendering
concern. Physics is always-on, always-at-the-same-rate, always-at-
the-same-cost.

In gdext-lab, the opposite holds:

- **`SimulationScheduler` owns *when* an entity advances.** Frequency
  is distance-and-importance-based. Simulation LOD is a first-class
  concept. Distant cars are cheaper because they tick less, not
  because they are simplified at render.
- **`VehicleBody` tiers own *what* happens per step.** T1 through T3
  share one base. A tier adds one physical truth — rays, roll, ARB —
  it does not replace the architecture.
- **`ChassisCollider` owns *collision*.** It is a `RefCounted` that
  issues physics queries (`get_rest_info`, `collide_shape`,
  `cast_motion`) against the world. There is no `RigidBody3D` in the
  chassis. The custom solver handles collision on the entity's own
  velocity/position — the same velocity/position its own step()
  integrates.

## The first consequence: frequency is a physics parameter

If you change how often an entity ticks, you change what it simulates.
The scheduler is not free. Stateful systems — V3 relaxation, V4
thermals, T2c substepping — all use the `dt` passed to `step()`.
Different cadence is different physics. That is **deliberate LOD**.
Distant cars do not need accurate tire transient response.

So the scheduler is a **physics-parameter LOD system**, not a timing
optimization. Treat it accordingly. See
`docs/patterns/01-frequency-lod.md`.

## The second consequence: tier is fidelity

T1, T2a, T2b, T2c, T3 are not "better cars" and "worse cars." They
are the same physics at different fidelities:

| Tier | Rays | Extra physics    | Relative cost |
|------|------|------------------|---------------|
| T1   | 1    | hover + planar   | ~10%          |
| T2a  | 2    | heave + pitch    | ~30%          |
| T2b  | 4    | + roll           | ~50%          |
| T2c  | 12   | full 6-DOF + sub | 100%          |
| T3   | 12   | T2c + ARB etc.   | 100%          |

Combine tier with frequency: a T1 car at 15 Hz costs roughly 0.25% of
a T2c at 60 Hz. That is how 1000 vehicles fit in a frame.

## The third consequence: collision is not the solver's job

The chassis is not a `RigidBody3D`. It is a `RefCounted` + a set of
shapes (box, bumpers, roof sphere, corner spheres) queried against
the world's direct space state. The entity's own velocity and
position are the source of truth. Collision produces impulses applied
to *that* velocity, and position corrections applied to *that*
position.

This is why you can have 12-ray suspension, custom tire integration,
and collision resolution all coherent. A `RigidBody3D` would be a
second solver fighting the first. See
`docs/patterns/13-chassis-collider.md`.

## The invariant

> **One tick. One decision. One scheduler. Every entity derives its
> reality from that decision. If you break that sentence, you have
> broken the engine.**

That is the Monad. It is not a claim of novelty. Accumulators, tiered
fidelity, sequential impulses, and Pacejka are all well-trodden. What
is unusual is the discipline of writing them all down and refusing to
let the seams contradict.