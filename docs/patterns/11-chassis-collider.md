# 13 — The Chassis Collider: Custom Collision Without RigidBody

## Why not RigidBody3D

The obvious choice for a vehicle chassis is a `RigidBody3D`. It has a
full collision solver, linear + angular integration, damping, sleeping,
contact callbacks, and scene tree integration.

The problem is that **the vehicle body already has all of those**, and
its integrator is *custom*:

- Tire forces come from `TireModel`, not from contacts.
- Suspension force comes from rays, not from shapes.
- Angular integration is a quaternion solve, not a solver impulse.
- Position integration is `p += v * dt`, not what `RigidBody3D` does.

If you drop a `RigidBody3D` in the same scene and try to use both:

- **Two integrators on the same transform.** Godot's RigidBody moves
  the chassis on its own. The custom integrator moves it separately.
  The visible transform fights the physics transform. Result: jitter.
- **Two solvers on the same velocity.** RigidBody applies contact
  impulses to *its* velocity. The custom integrator applies tire and
  suspension forces to *its* velocity. They are different velocities.
- **Two collision systems.** RigidBody contacts are resolved by Godot.
  If you also want ray-based suspension, you're raycasting against the
  RigidBody's shape — which is not what you mean.

> **Do not instantiate a RigidBody3D for the chassis. Use direct space
> state queries instead.**

## What the chassis collider does

`ChassisCollider` is a `RefCounted`. No physics body, no scene node. It
performs collision queries using Godot's low-level
`PhysicsDirectSpaceState3D` API:

- `get_rest_info` — overlap probe at current pose
- `collide_shape` — pairs of contact points, with penetration depth
- `cast_motion` — predictive sweep for collision

Two phases:

**Phase A — rest probe** at current pose. `cast_motion` is documented
to miss shapes the swept shape is *already inside of*. So if the
chassis is already penetrating, the sweep sees "fraction = 0" but not
*where*. The rest probe asks `get_rest_info` (deepest normal) and
`collide_shape` (penetration pairs) at the current transform.

**Phase B — predictive sweep.** `cast_motion` returns the fraction of
motion the shape can travel before collision. If fraction < 1.0,
re-pose at `pos + motion * fraction` and call `get_rest_info` again to
get the *actual normal at contact*. Critical for fast-moving bodies —
the sweep anticipates before tunneling, the rest pose gives the correct
resolution normal.

Compound shape (T2c/T3):

- **Box** — main body
- **Front + rear bumpers** — capsules along the car width
- **Roof sphere** — flips the car on rollover
- **Corner spheres** — wall scrubbing / kerb grazing

Simple tiers (T1, T2a, T2b) use a **single box** via `setup_simple`.
Complex tiers use the compound shape via `setup`.

## Why the compound shape

A single box has flat collision faces. Real vehicles don't. Consider
the nose of a car hitting a wall at an angle:

- Box: flat face hits flat wall. Contact is one big plane.
- Bumpers: capsule hits wall. Contact is a cylinder plane. The normal
  points naturally perpendicular, and the response resists rotation.

The bumpers make car-wall collision feel "car-shaped" instead of
"box-shaped." The roof sphere makes rollover feel physical. The corner
spheres make wall scrubbing stable.

## Resolution — sequential impulses

`resolve_contacts` is a 3-iteration sequential impulse solver:

For each contact, repeated 3 times:

1. Compute normal component of relative velocity at the contact point
2. If `vn < 0` (moving toward the collider):
   - `k_n = 1/m + (r × n)^T I⁻¹ (r × n)`
   - `j = -vn / k_n`
   - **accumulate** `j` in `m_accum[i]`
   - clamp `m_accum[i]` to `[0, ∞)` — never accumulate pull INTO the wall
   - apply incremental impulse
3. Compute tangential component of relative velocity
4. If `|vt| > ε`:
   - `k_t = 1/m + (r × t)^T I⁻¹ (r × t)`
   - `jt = -vt_len / k_t`
   - **clamp by accumulated normal**: `max_f = μ * m_accum[i]`
   - apply tangential impulse

The **accumulated normal** is what makes friction stable. Without
accumulation, friction can accumulate pull in the wrong direction.

## Positional correction — split impulse

`apply_positional_correction` uses **split impulse**, not position
clamping. It solves a pseudo-velocity system:

    pv = pseudo linear velocity
    pw = pseudo angular velocity

    for iter in 0..2:
        for each contact:
            vn = (pv + pw × r) · n
            target = (depth - slop) * baumgarte / dt
            j = (target - vn) / k_n
            accumulate j (≥ 0)
            pv += n * j * inv_mass
            pw += I⁻¹ (r × (n * j))

    dp = pv * dt
    clamp |dp| to max_push
    position += dp

Why split impulse: **two opposing contacts resolve through effective
mass instead of cancelling in an average**. The naive version
("average the corrections") deadlocks a wedged car: the nose wants to
move +X, the tail wants to move −X, average is 0, car never moves.
Split-impulse resolves each contact against the mass matrix, so a
wedged car can pivot and unwedge.

## The depth-based stiff resolve

Fast cars can tunnel deeply into thin trimesh colliders. The
suspension rays might miss (triangle gap, or too far one side). The
chassis collider catches the car 20+ cm underground.

The naive correction (`depth * baumgarte`, `baumgarte = 0.2`) takes
5 frames to dig out 20 cm — visible "stuck in ground."

The depth-based stiff rule:

> **Any contact with depth > 5 cm is treated as a belly landing:
> full baumgarte (1.0) and 4× max_push. One frame clears the
> penetration.**

Two behaviors from one code path:

- Shallow contacts (normal driving, curb taps): gentle correction,
  preserves fine-grained car-wall interaction.
- Deep contacts (belly landing, tunneling): aggressive correction,
  car rescued in one frame.

## Three settings that are non-obvious

1. **Exclude the chassis collider's RID.** If the chassis has a shape
   registered in the physics space (e.g., for raycasts to ignore the
   chassis), the collider's shape will hit itself. `m_query->set_exclude`
   is mandatory.
2. **Collision mask `1 | 2`** (track + ramps). Trigger volumes, sound
   triggers, player sensors on higher layers should not block the
   chassis. `0xFFFFFFFF` (all-layers) hits invisible ramps shafts and
   trigger colliders — phantom ray hits that crash the car to a stop
   on a flat straight.
3. **Friction: 0.4 default, × 2 for belly.** Asphalt-like for wall
   scraping. Belly contacts get double friction so the car stops
   sliding faster when sliding on its underside.

## Gotcha: never use a RigidBody3D in the vehicle tree

If you're integrating gdext-lab into an existing project that uses
RigidBody3D for other objects: **do not put the vehicle chassis in the
RigidBody3D hierarchy**. The custom solver is the chassis's solver.
Adding a RigidBody3D creates a second competing solver.

The scene tree should look like:

    VehicleRoot (Node3D)          ← CarVisual reads this
    ├── SimulationManager (Node3D)
    │   └── SimulationScheduler (Node)
    ├── CarVisual (Node3D, script)
    └── (no RigidBody, no StaticBody, no collision shapes as nodes)

Any physical collision the vehicle needs comes from `ChassisCollider`,
not from Godot's scene tree collision shapes. The world's collision
shapes are for *other* things (track walls, ramps). The vehicle
chassis is the *query side* of those, not a body in them.

## Code witness

- `src/chassis_collider.h` — `ChassisCollider`, `ChassisContact`
- `src/chassis_collider.cpp` — `query_world`, `resolve_contacts`,
  `apply_positional_correction`
- `src/vehicle_body_t2c.cpp` — full compound-shape query path
- `src/vehicle_body_t2b.cpp` — simple box path

## How to verify

- Scene: any tier (T1 through T3)
- Debug overlay: `CarVisual` with `DrawCollisionBox = true`
- Expected: red box outline shows the chassis footprint
- Test: drive the car into a wall. The car should stop with realistic
  rotation (nose dips, tail lifts), not bounce rigidly.
- Test: drive a T2c down a steep ramp at speed. The belly plate catches
  the landing — the car does not sink more than 5 cm before the stiff
  resolve clears it in one frame.