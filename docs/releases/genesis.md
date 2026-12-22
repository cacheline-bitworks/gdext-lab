# genesis — the first spark

The first working vehicle in gdext-lab. Not a physics engine yet — the
proof that one could be built.

## What ships

- `TireModelV1` — Pacejka Magic Formula with explicit falloff past peak
- `VehicleBodyT1` — planar bicycle model with full body-frame force
  transform, wheel dynamics (drive torque + brake torque + tire
  reaction), yaw integration, rolling resistance, aero drag
- `SimulationScheduler` — priority-driven variable-rate entity stepping
  (distance × importance → frequency, accumulator-based)
- `SimulatedEntity` — base class for schedulable entities
- Full GDExtension build pipeline (`SConstruct`, `.gdextension`,
  symlink workflow for the demo project)
- `docs/patterns/01-frequency-lod.md`, `02-tire-physics.md`,
  `03-wheel-interface.md`
- `docs/gotchas.md` — first version of every debugging trap we hit

## What it is not

- No suspension. No roll. No 3D orientation. T1 is planar.
- No racing features. No drivetrain abstraction — T1 talks to one
  hard-coded wheel.
- No adaptive scheduler. `max_frequency` is fixed at 100 Hz.

## The lesson

A tire is a curve, not a force constant. The first lesson is that
Pacejka's `sin(C · atan(B·x − E·(B·x − atan(B·x))))` produces a force
that rises, peaks, and falls — which is what makes a car feel like a
car instead of a projectile.

## Code witness

Everything in this release is in `src/vehicle_body_t1.cpp` and
`src/tire_model.cpp`. Read them in that order.