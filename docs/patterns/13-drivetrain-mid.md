# 15 — DrivetrainMid: The Geared Transmission Tier

## What it is

The advanced drivetrain. Sits between an `EngineBase` and the four
wheels. Handles:

- gear selection (1–6 forward, 0 neutral, −1 reverse)
- final drive reduction
- efficiency loss
- clutch coupling
- launch control state machine
- differential lock with clamped transfer
- neutral free-rev mode

`DrivetrainSimple` (the base tier) is much simpler: fixed gear ratio,
no gearbox, no launch control, direct `torque * throttle`. Use Simple
for T1. Use Mid for T2c/T3.

## The torque chain

    engine_output.torque         (Nm at the crank)
        * clutch                 (0..1, engagement)
        * gear_ratio[gear]       (3.5 in 1st → 0.7 in 6th by default)
        * final_drive            (fixed, ~3.7)
        * efficiency             (0.9)
        = axle_torque

Then split across four wheels by `m_drive_fraction`:

- AWD (layout 0): 0.25 per wheel
- RWD (layout 1): 0.5 per rear wheel, 0 front
- FWD (layout 2): 0.5 per front wheel, 0 rear

`set_layout(0|1|2)` sets the default; `set_drive_fraction(i, frac)`
overrides per-wheel.

## Wheel-RPM feedback

Engine RPM is derived from **wheel speed**, not an internal
tachometer:

    weighted_sum  = Σ (wheel_rpm[i] * drive_fraction[i])
    fraction_sum  = Σ drive_fraction[i]
    avg_driven_rpm = weighted_sum / fraction_sum

    engine_rpm = |avg_driven_rpm * gear_ratio * final_drive|

The absolute value matters — in reverse, the gear ratio is negative
but the engine still spins forward.

**Why weighted average:** AWD cars have 4 driven wheels at equal
fractions → average over all 4. RWD has 2 driven wheels at 0.5 each
→ average over the rear 2. The denominator is `fraction_sum`, not 4.
RWD/FWD get the correct average wheel speed, not diluted by the
undriven wheels.

## RPM filter — breaking the TCS hunt

Between `avg_driven_rpm` and the engine, there's a low-pass filter:

    alpha = 1 - exp(-dt / engine_rpm_filter_tau)
    engine_rpm_filtered += alpha * (engine_rpm_raw - engine_rpm_filtered)

Why: TCS cuts torque to a driven wheel. The weighted average RPM drops.
Engine sees lower RPM. Engine produces different torque. TCS cuts less.
Wheel speeds recover. Engine sees higher RPM. TCS cuts more. **This is
a ~4 Hz limit cycle** — the "TCS hunt" — visible as RPM wobble at every
TCS activation.

The filter (`tau ~ 30 ms`) damps the cycle. The engine torque
stabilizes; the TCS blend handles the wheels. Two controllers, one
filter, no limit cycle.

## Launch control state machine

States: `armed` (waiting) → `active` (launching) → `disarmed` (back to
normal).

**Activation conditions:**

- `launch_control_enabled == true`
- `throttle > 0.5` — pedal down
- `gear == 1`
- `natural_engine_rpm < 300` — car at rest

**Deactivation conditions:**

- `launch_control_enabled == false` — disabled mid-launch
- `throttle < 0.5` — pedal lifted
- `gear != 1` — shifted out of 1st
- `natural_engine_rpm > launch_exit_rpm` — wheels spun up, launch
  finished

While `active`:

- `engine_rpm_input = launch_target_rpm` (fixed RPM, ignoring wheel
  speed)
- `effective_axle_torque = axle_torque * launch_torque_fraction`
  (capped so tires don't break traction)

The effect: the car holds `launch_target_rpm` (default 4000) while the
player holds throttle + handbrake. On handbrake release, wheels get
`torque × 0.7` — strong but not tire-destroying. When wheels spin past
`launch_exit_rpm` (default 5500), launch ends and normal gearing takes
over.

## Neutral free-rev

In neutral (`gear == 0`), the gear ratio is 0. Wheel-derived RPM is 0.

`DrivetrainMid` maintains a separate `m_engine_rpm_free` state:

    if gear == 0:
        engine_rpm_input = m_engine_rpm_free
    else:
        engine_rpm_input = filtered wheel-derived RPM
        m_engine_rpm_free = engine_rpm_input    // sync for next shift

And in `do_step()`:

    if gear == 0 and dt > 0 and inertia > 0.001:
        alpha_rad = engine_output.torque / inertia
        m_engine_rpm_free += alpha_rad * RPM_PER_RAD_S * dt
        clamp to [800, 8200]

Result: throttle blips rev the engine in neutral. Lift throttle → RPM
coasts down to idle. Rev limiter bounces. Shift to 1st → RPM preserved,
no jump.

`engine_inertia` is exposed via `set_engine_inertia()`. 0.05 = race
flywheel, 0.5 = heavy truck.

## Differential lock

When `m_diff_lock > 0` (0 = open diff, 1 = locked spool):

1. Compute average RPM of left wheels and right wheels (weighted by
   drive fraction).
2. `rpm_diff = left_rpm - right_rpm`
3. `transfer_torque = rpm_diff * m_diff_lock * 0.5`
4. **Clamp** `transfer_torque` to `± 0.5 * |effective_axle_torque|`
5. Apply: left wheels get `-transfer_torque * fraction / left_frac`,
   right wheels get `+transfer_torque * fraction / right_frac`

The transfer moves torque from the faster-spinning side to the
slower-spinning side — the classic LSD behavior.

**The clamp is critical.** Without it, a spinning wheel produces
unbounded `rpm_diff`, `transfer_torque` grows past the base axle
torque, one wheel gets NEGATIVE torque (braking it) while the other
gets double-loaded. On RWD burnout, this fed back into the tire model
as violent slip oscillation. Real LSDs have finite preload — the
clamp models that.

## Cooperation with TCS/ABS

`DrivetrainMid` does not implement TCS or ABS. Those live in the tier:

- `VehicleBodyT2c` reads `m_wheel_outputs[i].slip_ratio`
- Computes TCS/ABS reduction per wheel
- Applies reduction to `drive_per_wheel` / `brake_per_wheel` before
  calling `integrate_wheel_spin`

The drivetrain delivers `r.wheel_torque[4]` (raw, no TCS). The tier
applies TCS/ABS as per-wheel modification. Drivetrain and TCS are
independent controllers on the same torque path — the tier is the
arbiter.

This separation is deliberate:

- Drivetrain: "what torque does the engine want to make?"
- Tier: "what torque should reach the wheel given slip?"

Swap tiers → TCS rules change. Swap drivetrains → TCS path unchanged.

## Code witness

- `src/drivetrain_mid.h` — config fields, state fields
- `src/drivetrain_mid.cpp` — `do_step()`, launch control, diff lock,
  neutral free-rev
- `src/engine_phenomenological.cpp` — engine side
- `src/vehicle_body_t2c.cpp` — TCS/ABS application on top