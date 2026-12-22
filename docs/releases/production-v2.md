# production-v2 — raycast suspension, chassis collision,
# TCS/ABS, modular drivetrain, and the Monad

The largest single leap since 0.1.0. Replaces the planar T1-only
physics with a full multi-tier vehicle architecture, adds a custom
collision system (no RigidBody), a proper drivetrain and engine tier,
and the rendering bridge that makes it all visible.

---

## The architecture, in one sentence

> **Time, force, and collision are three independent decisions. The
> scheduler owns time. The tier owns force. The collider owns
> collision. None of them are owned by a physics solver.**

That is the Monad. `MONAD.md` at repo root is the doctrine.

---

## Vehicle tiers — complete

Five tiers, T1 through T3. T2a is the bicycle + suspension shape that
already shipped in 0.2.0. New in this release: T2b, T2c, T3.

| Tier | Rays | Extra physics              | Relative cost |
|------|------|----------------------------|---------------|
| T1   | 1    | hover + planar             | ~10%          |
| T2a  | 2    | heave + pitch              | ~30%          |
| T2b  | 4    | + roll                     | ~50%          |
| T2c  | 12   | full 6-DOF + substepping   | 100%          |
| T3   | 12   | T2c + ARB/Ackermann/toe/camber | 100%      |

Each tier adds one physical truth. No tier rewrites the tier below it.

---

## ChassisCollider — collision without RigidBody3D

A `RefCounted` that issues physics queries against the world's direct
space state:

- `get_rest_info` — overlap probe (at current pose, deepest normal)
- `collide_shape` — contact pairs with penetration depth
- `cast_motion` — predictive sweep for collision (fast-moving bodies
  do not tunnel)

Sequential-impulse resolve (3 iterations) with **accumulated normal
impulse** — Coulomb friction clamped by accumulated normal, not by
current impulse. Split-impulse position correction so opposing
contacts resolve through effective mass instead of cancelling in an
average (unwedges nose-first cars).

Compound shape for T2c/T3: box + front/rear bumpers + roof sphere +
4 corner spheres. Simple box for T1/T2a/T2b.

**Anti-sink**: any contact with penetration > 5 cm is treated as a
belly landing — full baumgarte (1.0) and 4× `max_push`. One frame
clears the penetration.

The chassis collider is *the* custom collision system. There is no
`RigidBody3D` in the vehicle tree — Godot's solver and the custom
integrator would fight over the same transform. Gotcha #17.

---

## Raycast suspension — stable at 60 Hz

Suspension is driven by raycasts against the world's direct space
state (`intersect_ray` from the chassis mount down to the ground).
Per-tier configuration:

- **T2b**: 4 rays, one per wheel. **World-down** direction —
  chassis-down rays created a pitch feedback loop at 60 Hz without
  substepping (landing → pitch → tilted ray → over-read compression
  → more force → more pitch → bunny hop). World-down under-reads
  compression by `cos(slope)`; compensated via
  `perp_dist = vertical_dist × hn.y`. **Normal smoothing**: exponential
  low-pass at 20 Hz — filters mesh-triangle jitter, catches ramp lips
  in ~5 frames. Was "snap if angle change ≤ 4°/tick, slerp otherwise",
  which snapped all *small* changes to the raw normal — the wrong
  direction of filtering.
- **T2c**: 12 rays per wheel — **front (tilted forward, detects ramps
  early), center (vertical), rear (trailing)**. Chassis-down direction.
  Speed-scaled look-ahead (up to 2 m at 130 km/h).
- **T3**: same 12 rays as T2c.

Stability mechanisms (T2b-specific):
- Slew limit on suspension force (10× static per tick up, unlimited down)
- Landing energy cap on re-contact (energy budget from vertical closing
  velocity)
- **Idle fade**: below 0.6 m/s with no input, compression blends toward
  static equilibrium and velocities damp toward zero. Idle shake
  vanishes because ray noise no longer pumps the damper.

Stability mechanisms (T2c-specific):
- **240 Hz substepping of the integrator** — scheduler rate can be
  5 Hz, physics stays at 240 Hz
- Progressive bump stop (quadratic past 70% travel)
- Tanh damper blow-off
- Slew limit
- Landing energy cap
- Deep-contact cap (2× static)
- Smoothed contact normal

T2b has none of the substepping but compensates with slew, idle fade,
and the landing cap. Different tier, different safeguards.

---

## DrivetrainMid — modular engine + gearbox

`DrivetrainSimple` (base tier) is fixed-ratio, no gearbox.
`DrivetrainMid` is the full tier:

- Gear selection: 1–6 forward, 0 neutral, −1 reverse
- Final drive reduction (~3.7), efficiency (~0.9), clutch (0..1)
- **Launch control state machine**
  - Trigger: throttle > 0.5, gear 1, natural engine RPM < 300
  - Holds target RPM (4000 default) while active
  - Caps torque at `launch_torque_fraction` (0.7 default)
  - Exits at `launch_exit_rpm` (5500 default)
- **Differential lock**
  - `m_diff_lock` 0 = open, 1 = locked
  - Transfer **clamped to 0.5 × axle torque** — without the clamp,
    a spinning wheel produced unbounded RPM difference, transfer grew
    past base axle torque, one wheel got negative torque (braking it)
    while the other got double-loaded. On RWD burnout this fed back
    into the tire model as violent slip oscillation.
- **Neutral free-rev**
  - `m_engine_rpm_free` state integrates torque / `engine_inertia`
  - Throttle blips rev the engine in neutral, no wheel coupling
  - Shifts preserve RPM (no jump)
  - `engine_inertia` (kg·m²): 0.05 = race flywheel, 0.5 = heavy truck

---

## EnginePhenomenological — the full engine

`EngineSimple` (base tier) is torque × throttle. `EnginePhenomenological`:

- **4-state machine**: Idle, Running, OverrunCut, RevLimitCut
- **Hysteresis windows** on both limiters
  - RevLimitCut: enter 8000, exit 7700 — that 300 RPM band is the
    bounce you feel at the limiter
  - OverrunCut: enter throttle < 0.02 & RPM > 1500, exit throttle > 0.05
    or RPM < 1200
- **Asymmetric torque curve** — peak at 40% of usable RPM span, 70% at
  idle, 60% at redline. Rises gently, falls faster. Matches real dyno
  curves.
- **Friction always applied** — `friction_base + friction_coeff × rpm`,
  independent of throttle. That is why idle needs small combustion to
  not stall, and lifting throttle at 4000 RPM produces engine braking.
- **Turbo (Phase 2)**:
  - Shaft RPM integrates from exhaust flow proxy (rpm_norm × throttle)
  - **Exponential approach** (`1 − exp(−dt/tau)`) — unconditionally
    stable for any dt. Euler would explode at dt/tau > 2.
  - Wastegate clamps shaft at `max_turbo_rpm`
  - `boost_bar = max_boost_bar × (shaft / max_turbo_rpm)`
  - `torque × (1 + boost_bar × boost_gain)`
  - `boost_gain = 0` → NA (identical to no turbo — the same engine can
    be tuned from NA to race turbo)

---

## TCS / ABS — per-wheel, tier-side

The drivetrain delivers raw torque. The tier applies TCS/ABS as
per-wheel modification on top. This separation is deliberate:

- Drivetrain: "what torque does the engine want to make?"
- Tier: "what torque should reach the wheel given slip?"

Swap tiers → TCS rules change. Swap drivetrains → TCS path unchanged.

TCS logic:
- Per-wheel `prev_slip = m_wheel_outputs[i].slip_ratio`
- Reverse direction flip: if `vx_body < 0`, negate `prev_slip` — in
  reverse, the tire's slip is negative during acceleration and
  positive during braking; TCS/ABS sign logic flips so TCS always
  handles drive-slip regardless of travel direction
- If `prev_slip > threshold`: reduce drive torque, gain 3.0 (T2b)
  or 15.0 (T2c), floor 0.1
- Blend 3 Hz (T2b) or direct (T2c)
- **Launch control bypass**: TCS is skipped when launch control is
  active — the drivetrain already caps torque; TCS here would
  double-cut and stall the launch

ABS logic mirrors TCS on the braking side.

---

## Aero — T2c/T3

- Drag: `0.5 × ρ × Cd × A × v²` opposing velocity
- Downforce: `0.5 × ρ × Cl × A × v²` split by `aero_balance` to
  front/rear axles
- `has_custom_drag()` virtual override tells base `apply_resistance()`
  to skip its own drag term — no double-drag

---

## CarVisual — the rendering bridge

Visual layer decoupled from physics:

- **Custom interpolation**: the scheduler tick has one dt, the render
  frame has another. `CarVisual` snapshots physics state at
  `_PhysicsProcess`, interpolates at `_Process` using
  `Engine.GetPhysicsInterpolationFraction()`. Fixes speed-scaled
  jitter on the Compatibility renderer (Godot's built-in physics
  interpolation does not track custom RefCounted entities).
- **Wheel transforms** computed from physics state — compression,
  steering, camber, omega. No physics writes directly to visual.
- **Lights** — headlights (SpotLight + emissive bulb), tail (emissive
  bar, brightens on brake), reverse (emissive, on reverse gear),
  third brake (emissive, brake-only). All runtime-created under a
  `Lights` child node.
- **Debug overlays** — H-architecture (wheel axis cross), collision
  box wireframe, suspension rays (3 types), light positions + facings,
  wheel radius circles. All toggleable via `[Export]` flags.
- **Bump energy** exported for camera shake.
- **Scalar-yaw tier basis**: T2a/T2b now display full 3D basis —
  pitch and roll from `Basis(Y, yaw) × Basis(Z, pitch) × Basis(X, roll)`.
  Previously only yaw was applied; the car appeared flat on slopes
  even though physics was computing pitch and roll.

---

## CameraFollow — 6 modes

- **Chase** — heading-based (nose/travel blend at speed), fixed
  distance. No world-position smoothing — that lagged by `v/k` and
  made the car look like it was pulling away. HeadingFollowSpeed 7 Hz.
- **Drift** — wider FOV, further back, pure travel heading (drift
  angle visible), no bank.
- **Interior** — driver's seat, head bob (speed + bump), counter-roll
  (partial horizon stabilization), steer-look (head turns slightly
  into corner).
- **Cockpit** — hood-level exterior.
- **Trackside** — fallback when no `CameraDirector` is wired.
- **Orbit** — rotating view.

`CameraDirector` provides multi-camera trackside broadcasts —
cameras in the tree with `TriggerRadius`, scored by distance +
priority. Hysteresis prevents thrashing between cameras.

---

## Scheduler — production notes

- **Frequency locked to physics tick rate** —
  `set_max_frequency(tickHz)`. Prevents the 1,2,2 tick pattern which
  produced ~20 Hz speed pulsation visible with a stationary trackside
  camera.
- **Adaptive quality pinned to 1.0** —
  `set_target_frame_time_ms(1000.0f)` and `set_quality(1.0f)`. The
  controller exists as an API; the demo pins it so the scheduler
  frequency stays equal to physics. Quality drops create slower
  beats — visible as a lower-frequency pulsation.
- **`isfinite` guards** on reference_position, priority, frequency,
  accumulator.
- **`sanitize_finite()` on entities** — called after step, before
  frontend reads position. Non-finite state from direct accumulation
  resets to zero instead of crashing `Node3D.global_position`.

See `docs/patterns/01-frequency-lod.md` and `docs/patterns/06-adaptive-scheduler.md`.

---

## Fixes carried in this release

- T2b/T2c idle phantom suspension forces (idle fade + normal low-pass
  + slew)
- T2b abrupt stops on ramps (world-down rays + full normal force)
- T2a rear wheel idle spin (idle brake lock after integrate)
- T2a/T2b box offset (was 22 cm too high — belly landings caught
  underground)
- T1 chassis box binding (was not bound; box penetrated 11 cm;
  chassis collider fired every frame and friction ate tire force)
- `simulation_scheduler` reference_position NaN propagation
- Scheduler accumulator floor clamp (spiral of death prevention)

---

## Removed

- **Belly plate shape** — disabled. Depth-based stiff resolve in
  `ChassisCollider` handles belly landings instead: any contact with
  depth > 5 cm gets full baumgarte (1.0) and 4× max_push. One frame
  clears the penetration.
- T1/T2a duplicate box binding code — unified via
  `set_chassis_box_*` bindings that all tiers inherit.

---

## Code witness

- `src/vehicle_body_t1.cpp` — planar bicycle + raycast hover
- `src/vehicle_body_t2a.cpp` — 2-ray axle suspension + heave + pitch
- `src/vehicle_body_t2b.cpp` — 4-ray corner suspension + roll + TCS/ABS
- `src/vehicle_body_t2c.cpp` — 12-ray + substepping + quaternion 6-DOF
- `src/vehicle_body_t3.cpp` — T2c + ARB + Ackermann + toe + camber
- `src/chassis_collider.cpp` — `query_world`, `resolve_contacts`,
  `apply_positional_correction`
- `src/drivetrain_mid.cpp` — gearbox + launch control + diff + free-rev
- `src/engine_phenomenological.cpp` — state machine + turbo
- `demo/CarVisual.cs` — interpolation + lights + debug overlays
- `demo/CameraFollow.cs` — 6 camera modes
- `demo/CameraDirector.cs` — multi-camera director
- `docs/patterns/11-chassis-collider.md`
- `docs/patterns/12-engine-phenomenological.md`
- `docs/patterns/13-drivetrain-mid.md`
- `docs/patterns/14-tire-model-v4.md`
- `docs/patterns/15-vehicle-body-t3.md`
- `MONAD.md`