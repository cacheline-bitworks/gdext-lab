# Changelog

All notable changes to this project are documented here.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project uses [Semantic Versioning](https://semver.org/spec/v2.0.0.html)
loosely (pre-1.0, so the minor version reflects capability milestones).

---
## [Unreleased]

_Nothing in flight. The next version tag will be cut from the current
`main` — everything below the 0.4.0 line is already on `main` and
awaiting a version stamp._

---

## [0.6.0] — production-v2 — 2026-12-22

Full multi-tier vehicle architecture. Replaces the T1-only physics.
See `docs/releases/production-v2.md` for the complete release notes.

### Added

- **Vehicle tiers** T2b, T2c, T3 (T2a and T1 already shipped): 4-ray
  and 12-ray suspension, quaternion 6-DOF, ARB, Ackermann, toe, camber
- **`ChassisCollider`** — custom collision without RigidBody3D. Direct
  space state queries, sequential impulses, Coulomb friction,
  split-impulse position correction, depth-based stiff resolve.
- **`DrivetrainMid`** — 6-speed gearbox + final drive + efficiency +
  clutch + launch control + differential lock + neutral free-rev
- **`EnginePhenomenological`** — 4-state machine + hysteresis + torque
  curve + friction + turbo + wastegate
- **TCS / ABS** (per-wheel, tier-side), **handbrake**, **launch control**,
  **differential lock**
- **Aero** on T2c/T3: drag + downforce with `aero_balance` split
- **`CarVisual`** — custom interpolation (fixes speed-scaled jitter on
  Compatibility renderer), runtime lights, debug overlays, bump energy
- **`CameraFollow`** — 6 modes: Chase, Drift, Interior, Cockpit,
  Trackside, Orbit
- **`CameraDirector`** — multi-camera trackside broadcast
- **`HUD`** — telemetry redesign
- **Pattern docs** — 01 (frequency LOD rewrite), 11 (chassis collider),
  12 (engine), 13 (drivetrain), 14 (V4 thermals), 15 (T3 geometry)
- **`MONAD.md`** — the doctrine. Time, force, and collision are three
  independent decisions.
- **`docs/demo_setup.md`** — step-by-step scene construction
- **Screenshots** for docs

### Changed

- **T2b raycast**: world-down direction (was chassis-down — created a
  pitch feedback loop at 60 Hz without substepping)
- **T2b normal smoothing**: exponential low-pass at 20 Hz (replaces
  snap-under-4°-per-tick which snapped all small changes)
- **T2b idle fade**: below 0.6 m/s with no input, blend compression
  toward equilibrium and damp velocities
- **T2b slew limit**: asymmetric (10× static up, unlimited down)
- **`SimulationManager`**: scheduler frequency locked to physics tick
  rate (prevents 1,2,2 tick pattern — 20 Hz speed pulsation visible
  with stationary trackside camera)
- **`SimulationManager`**: adaptive quality pinned to 1.0 — the
  controller exists as an API; the demo pins it so scheduler
  frequency equals physics (quality drops create slower beats)
- **`CarVisual`**: scalar-yaw tiers (T2a/T2b) now display full 3D
  basis — pitch and roll from
  `Basis(Y, yaw) * Basis(Z, pitch) * Basis(X, roll)`. Previously
  only yaw was applied; the car appeared flat on slopes.

### Fixed

- T2b/T2c idle phantom suspension forces (idle fade + normal low-pass
  + slew)
- T2b abrupt stops on ramps (world-down rays + full normal force)
- T2a rear wheel idle spin (idle brake lock after integrate)
- T2a/T2b box offset (was 22 cm too high — belly landings caught
  underground)
- T1 chassis box binding (was not bound; box penetrated 11 cm)
- Scheduler `isfinite` guards on reference_position, priority,
  frequency, accumulator
- `sanitize_finite()` on entities prevents frontend crash from
  internal accumulation NaN

### Removed

- Belly plate shape — disabled; depth-based stiff resolve in
  `ChassisCollider` handles belly landings instead
- T1/T2a duplicate box binding code

---

## [0.5.0] — production-v1 — 2026-10-17

V4 thermal tier + docs sweep. First production-tagged milestone. See
`docs/releases/production-v1.md`.

### Added

- **TireModelV4** — thermals on top of V3:
  - Slip power → heat
  - Airflow cooling (scales with total vehicle speed, so drift at
    40 m/s has minimal longitudinal slip but maximal airflow)
  - Grip multiplier vs temperature (0.7 → 1.0 → 0.8 bell, floored
    at 0.3 — a tire must never produce zero grip)
  - `idle_step(dt)` — thermal cooling at rest (called by T2c's rest
    regime)
  - `effective_mu()` override — multiplies V2's load-sensitive mu
    by the grip multiplier
- **`docs/patterns/14-tire-model-v4.md`**

### Fixed

- `TireModelV3` low-speed snap
- `T2a` missing `WheelInput::dt` (uninitialized field caused
  relaxation filter bugs)
- Doc cleanup — V1/V2 pattern docs updated to match code reality

### Changed

- `TireModelV3::reset()` — clears `m_relaxed_slip_*`
- `TireModelV4::reset()` — clears thermal state (cools to ambient)

---

## [0.4.0] - 2026-10-11
Adaptive scheduling and runtime tire selection. The public library now
covers every subsystem the private game phase will build on.

### Added

- **Adaptive quality scheduler**
  - Global quality multiplier (0.0 to 1.0) scaling every entity's frequency
  - Wall-clock frame time measurement (not simulation timestep)
  - Hysteresis state machine: fast degrade, slow recover
  - `quality_changed(float)` signal for UI and logging
  - `set_target_frame_time_ms` / `get_quality` API
- **Runtime tire selection** across all vehicle tiers
  - `VehicleBody` interface: `get_corner_count`, `set_corner_tire`,
    `get_corner_tire`, `set_all_tires`
  - Tires stored as `Ref<TireModel>` — any concrete subclass can be
    installed at runtime
  - Demo shows V1, V2, V3 producing different handling on the same T2c
    vehicle with no rebuild
- `docs/patterns/10-tire-swapping.md`
- Implementation notes appended to `docs/patterns/06-adaptive-scheduler.md`

### Changed

- `SimulationScheduler` measures its own wall-clock tick duration and
  applies the quality multiplier to every entity's frequency
- `VehicleBody` no longer hides tire types behind concrete `Ref<>` storage

### Fixed

- Adaptive controller no longer degrades during idle (the original
  implementation fed `p_delta` — a fixed simulation timestep — to the
  frame-time controller, causing constant false-over-budget readings)
- Demo `tire_swap_test.tscn` runs three tire types on one vehicle

## [0.3.0] - 2026-9-15

The full physics tier. Relaxation-length tires, four-wheel vehicle bodies
with full 6-DOF rigid chassis, and race-grade handling features.

### Added

- **TireModelV3** — relaxation length and transient response
  - First-order lag on slip ratio and slip angle
  - Per-tire state (relaxed slip history), cleared via `reset()`
  - `WheelInput::dt` field for time-domain integration
  - `step_gd_with_dt()` test helper exposed to GDScript
- **VehicleBodyT2b** — roll and lateral load transfer
  - Four independent suspension corners
  - Roll degree of freedom (heave + pitch + roll)
- **VehicleBodyT2c** — full 6-DOF rigid body chassis
  - Quaternion orientation replacing scalar angles
  - Euler rigid body equations with gyroscopic coupling
  - Diagonal inertia tensor, quaternion integration
  - Anti-roll bars, aero drag, and downforce
  - Virtual hooks: `extra_corner_force`, `corner_steer_angle`,
    `corner_camber_angle`
- **VehicleBodyT3** — geometry and handling features
  - Anti-roll bars (front/rear independently tunable)
  - Ackermann steering geometry
  - Static toe per axle
  - Static camber per axle
- **VehicleBody** base class
  - Shared mass, geometry, inputs, limits, wheel omegas
  - `apply_resistance()` and `integrate_wheel_spin()` helpers
  - Eliminated ~500 lines of duplication across tiers
- **TireModelV2** now inherits from `TireModelV1` (delta-only override)
- **TireModelV3** now inherits from `TireModelV2`
- **Camber thrust and grip scaling** in V2
- `docs/patterns/07-vehicle-body-t2c.md`
- `docs/patterns/08-tire-model-v3.md`
- `docs/patterns/09-vehicle-base-class.md`
- Five new gotchas entries (12–16)

### Changed

- All vehicle tiers now use the Godot yaw convention (matching the
  quaternion-based T2c). T1/T2a/T2b previously used an inverted matrix.
- Scalar-yaw tiers (T1/T2a/T2b) share `m_yaw_inertia = 3000` from the base
  class. Thin-rod formula was underestimating by ~4.4x.
- Brake torque consolidated to 6000 Nm across all tiers.
- T2c angular damping is now torque-based, matching T1/T2a/T2b.

### Fixed

- N1: `integrate_wheel_spin` wheel inertia multiplier
- N2: Duplicate `filter_slip_angle` call in V2's step
- N3: Debug prints removed from tire hot paths
- S1: Missing `sin(steer)` cross terms in T1/T2a force summing
- C9: `get_corner_load` diagnostic now mirrors the actual tire load
- C10: `TireModelV1::step_gd` now takes `steer_angle`
- D4: `SimulatedEntity` setters sanitize NaN and clamp values
- D5: `TireModelV2::step_gd` now takes `camber_angle`
- D6: T2c angular damping brought in line with other tiers
- D13: `m_inv_inertia` derived from `m_inertia` instead of stored
- D14: Average frequency cached during the scheduler's tick
- D16/D17: `FrameData` time in double, wrapped at 2π
- N4: `TireModelV3::step_gd` fails loudly instead of silently no-op
- N9: Wheel omega zeroed when the vehicle comes to rest

### Removed

- Orphan `demo/main.tscn` (old 3D test scene)

## [0.2.0] - 2026-9-09

The tier where load transfer emerges from the physics.

### Added
- **TireModelV2** - load sensitivity and friction ellipse
  - Friction coefficient drops as vertical load rises
  - Fx and Fy share a single friction budget via the friction ellipse
  - `effective_mu()` exposed for testing and visualization
- **VehicleBodyT2a** - heave and pitch on the bicycle model
  - Two suspension corners with independent spring and damper
  - Tire loads derived from suspension force instead of analytic split
  - `SuspensionConfig` struct holds tunable parameters as pure data
- **Pattern docs** - `04-tire-model-v2.md`, `05-vehicle-body-t2.md`,
  `06-adaptive-scheduler.md`
- **Test scripts** - `tire_plot_v2.gd`, `tire_v2_debug.gd`, `t2a_debug.gd`

### Changed
- `vehicle_body_t1.cpp` - removed dead code, cleaned up comments
- `simulation_scheduler.h` - fixed `get_average_frequency` typo, moved to
  public section, added distance-to-frequency formula documentation
- `vehicle_body_t2a.cpp` - replaced placeholder ASCII comment with proper
  explanations of the yaw damping math

### Fixed
- Yaw damping at low speed - the car no longer spins in place after stopping
- Corrected sign convention in the front/rear velocity_lateral calculations

---

## [0.1.0] - 2026-9-09

First working milestone. The tire model moves a vehicle end-to-end.

### Added
- **TireModelV1** - Pacejka Magic Formula with explicit falloff past peak
- **VehicleBodyT1** - bicycle model with working tire physics
  - Full body-frame force transform
  - Wheel dynamics with drive torque, brake torque, and tire reaction
  - Yaw integration with speed-scaled damping
  - Rolling resistance and aero drag
- **SimulationScheduler** - priority-driven variable-rate entity stepping
  - Distance and importance based priority
  - Accumulator-based timing with spiral-of-death protection
  - Per-tick and cumulative statistics
- **SimulatedEntity** - base class for schedulable entities
- **ExampleClass** and **FrameData** - reference implementations of the
  method/property/signal pattern
- **Full GDExtension build pipeline** - `SConstruct`, `.gdextension` file,
  symlink workflow for the demo project
- **Pattern docs** - `01-frequency-lod.md`, `02-tire-physics.md`,
  `03-wheel-interface.md`
- **`docs/gotchas.md`** - reference of every debugging trap encountered
  (vtable errors, `.gdextension` format, threading rules, GPU compatibility)

### Infrastructure
- `godot-cpp` added as a git submodule pinned to branch 4.4
- Compatibility renderer setup for older Intel GPUs
- `.gitignore` covering build artifacts, Godot cache, .NET output, IDE files

---

## [0.0.1] - 2026-09-2

Initial project skeleton.

### Added
- Repository structure: `addons/`, `demo/`, `docs/`, `src/`, `tests/`
- `README.md`, `LICENSE` (MIT), `.gitignore`
- Initial pattern document structure

---

[Unreleased]: https://github.com/cacheline-bitworks/gdext-lab/compare/v0.2.0...HEAD
[0.2.0]: https://github.com/cacheline-bitworks/gdext-lab/compare/v0.1.0...v0.2.0
[0.1.0]: https://github.com/cacheline-bitworks/gdext-lab/releases/tag/v0.1.0
[0.0.1]: https://github.com/cacheline-bitworks/gdext-lab/commits/main
