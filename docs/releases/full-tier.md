# full-tier — the physics tier reaches its reference shape

The public library now covers every subsystem the private game phase
will build on: relaxation-length tires, full 6-DOF rigid chassis,
anti-roll bars, Ackermann, toe, camber, runtime tire selection, and
the adaptive quality controller.

## What ships (since genesis)

- **TireModelV2** — load sensitivity + friction ellipse + camber thrust
- **TireModelV3** — relaxation length + transient response (first
  stateful tire model; `WheelInput::dt` introduced)
- **VehicleBodyT2a** — 2-ray axle suspension, heave + pitch
- **VehicleBodyT2b** — 4-ray corner suspension, heave + pitch + roll
- **VehicleBodyT2c** — 12-ray suspension, quaternion 6-DOF, 240 Hz
  substepping, aero drag + downforce, virtual hooks
- **VehicleBodyT3** — T2c + ARB + Ackermann + toe + camber
- **VehicleBody** base class — shared mass, geometry, inputs, limits,
  wheel omegas, `apply_resistance`, `integrate_wheel_spin`
- **Adaptive quality scheduler** — signed budget controller, EMA of
  frame time, hysteresis (fast degrade, slow recover), `quality_changed`
  signal
- **Runtime tire selection** — `Ref<TireModel>` storage, any concrete
  subclass installable at runtime, no rebuild
- **Pattern docs 04–10** — tire physics, wheel interface, V2, T2b,
  adaptive scheduler, T2c, V3, base class, tire swapping
- **Gotchas 12–16** — SCons relink, Godot doesn't reload `.so`,
  signature changes, function-local static, `Nf` literal

## The design

Five tiers from a 2D bicycle to a 6-DOF rigid body. Each tier adds one
physical truth, not one new architecture. Every tier inherits from
`VehicleBody`, and `VehicleBody` owns what all tiers share.

This is the release where the tier progression becomes legible.

## Known limitations at this tag

- Adaptive scheduler not yet tuned — the demo pins `max_frequency`
  and `quality` to avoid jitter while the tiers stabilize
- No custom chassis collider yet (this is the last release before it)
- T1 is still analytic — raycast hover arrives in production-v2
- No engine or drivetrain abstraction — torque path is hardcoded

## Code witness

- `src/tire_model.cpp`, `tire_model_v2.cpp`, `tire_model_v3.cpp`
- `src/vehicle_body.cpp/.h` — shared base
- `src/vehicle_body_t1.cpp`, `t2a.cpp`, `t2b.cpp`, `t2c.cpp`, `t3.cpp`
- `src/simulation_scheduler.cpp` — adaptive controller
- `docs/patterns/04-10` — the full design