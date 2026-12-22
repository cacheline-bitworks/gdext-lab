# 14 — EnginePhenomenological: The Full Engine Tier

## What it is

A torque-producing engine that behaves like a real engine's
*observable outputs*: torque, RPM, load, state, turbo pressure. It
does not simulate cylinder pressure, valve timing, or fuel maps.

**Phenomenological**: the outputs behave correctly; the internals are
approximations chosen to match the feel.

## The state machine

Four states, priority-ordered:

| State         | Meaning                                          |
|---------------|--------------------------------------------------|
| RevLimitCut   | RPM ≥ redline → no fuel. Highest priority.       |
| OverrunCut    | Throttle off at speed → no fuel. Default.        |
| Idle          | Throttle off, RPM near idle. Some fuel.          |
| Running       | Normal power-making state.                       |

Each transition has a **hysteresis window**:

- `RevLimitCut`: enter at `redline_rpm`, exit at `redline_recover_rpm`
  (7700 vs 8000 by default). **That 300-RPM band IS the bounce you
  feel at the limiter.**
- `OverrunCut`: enter at throttle < 0.02 and RPM > `overrun_enter_rpm`
  (1500). Exit at throttle > 0.05 or RPM < `overrun_exit_rpm` (1200).

Without hysteresis, the state machine flips every frame at the
boundary and the engine chatters.

## The torque curve

    torque(norm) = 0.7 + 0.3 * (norm / 0.4)              if norm ≤ 0.4
    torque(norm) = 1.0 - 0.4 * ((norm - 0.4) / 0.6)      otherwise

Where `norm = (rpm - idle_rpm) / (redline_rpm - idle_rpm)`.

Peak torque at 40% of the usable RPM span. 70% at idle. 60% at
redline. **Asymmetric** — rises gently, falls faster. Matches real
dyno curves; the knee is closer to the top than the bottom.

`max_torque * torque(norm) * throttle` is combustion torque.

## Friction — always present

    friction_nm = friction_base + friction_coeff * rpm

- `friction_base` (15 Nm default) — bearings, accessories, oil pump.
  Present at any RPM.
- `friction_coeff * rpm` (0.006 Nm/RPM) — pumping losses through
  intake/exhaust. Rises with speed.

Friction is **always subtracted**, whether combustion is on or off.
That's why:

- Engine at idle with no throttle still needs small combustion to
  not stall.
- Lifting throttle at 4000 RPM → torque goes negative → engine braking.

## Turbo — phase 2

A shaft that spins up from exhaust flow:

    flow_norm    = rpm_norm * throttle        (proxy for mass air flow)
    target_shaft = max_turbo_rpm * flow_norm
    shaft       += alpha * (target_shaft - shaft)      // alpha = 1 - exp(-dt/tau)
    shaft        = clamp(shaft, 0, max_turbo_rpm)      // wastegate
    boost_bar    = max_boost_bar * (shaft / max_turbo_rpm)
    combustion  *= 1 + boost_bar * boost_gain

**Why exponential approach instead of Euler:**

- Unconditionally stable for any `dt`
- At `dt = tau`, alpha ≈ 63% — one time constant
- At `dt = 3*tau`, alpha ≈ 95% — converged
- Explicit Euler explodes at `dt/tau > 2`

**Why multiply torque by boost:**

- Boost adds air mass → more fuel → higher cylinder pressure → more
  torque. All proportional. Multiplicative is the correct form.
- `boost_gain = 0` makes `(1 + 0 × x) = 1` — identical to NA. The
  same engine can be tuned from NA to race turbo.

## Free-rev — the neutral gear mode

In neutral, the gearbox is disengaged. Wheel-derived RPM is 0. So
engine RPM has to be integrated from the engine itself:

    alpha_rad  = torque / engine_inertia          // rad/s²
    rpm_free  += alpha_rad * RPM_PER_RAD_S * dt

Where `torque` includes friction (always negative) and combustion
(positive with throttle). This gives:

- **Throttle blip** → RPM climbs quickly, plateaus at equilibrium
  (combustion = friction + load)
- **Lift throttle** → RPM coasts down (friction only) to idle floor
- **Rev limiter** → RPM bounces at redline: state machine cuts fuel,
  RPM drops to recover_rpm, state re-enters Running

`engine_inertia` (kg·m²) controls how snappy the rev:

- 0.05 → race flywheel (2000 RPM in ~0.2 s)
- 0.25 → stock car (~0.6 s)
- 0.5 → heavy truck (~1.2 s)

## Why phenomenological

The engine does not model cylinder pressure, combustion chemistry, or
intake resonance. It models **what the driver sees and feels**:

- Torque at any RPM
- RPM that responds to throttle realistically
- A rev limiter that bounces
- Turbo lag and boost
- Engine braking when throttle lifted
- Idle that doesn't stall

Every constant was tuned against a perceived behavior. That's
phenomenology: the phenomenon is correct, the mechanics underneath
are an approximation. A full engine simulator would be a larger
project with worse performance and no benefit for a game.

## Cooperation with drivetrain

`EnginePhenomenological` is a `RefCounted` composition of
`DrivetrainMid`. The drivetrain:

1. Computes `engine_rpm_input` from wheel speed (or launch target, or
   free-rev state)
2. Calls `m_engine->step(engine_rpm_input, throttle, dt)`
3. Receives `EngineOutput` — torque, rpm, load, state, turbo
4. Multiplies torque through clutch, gearbox, final drive, diff
5. Splits torque to four wheels

The engine knows nothing about wheels. The drivetrain knows nothing
about cylinders. Each is independently testable.

## Code witness

- `src/engine_phenomenological.h` — state enum, config, hysteresis
- `src/engine_phenomenological.cpp` — `step()`, `next_state()`,
  `torque_curve()`
- `src/drivetrain_mid.cpp` — calls `m_engine->step()`, uses
  `EngineOutput`