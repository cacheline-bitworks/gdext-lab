# 15 — VehicleBodyT3: Geometry and Anti-Roll

## What it is

T3 extends T2c with four static chassis properties that affect
handling but are not part of the base suspension model:

1. **Anti-roll bars** — torsion springs coupling left and right on
   each axle. Reduce body roll in corners at the cost of total grip.
2. **Ackermann steering** — inner wheel turns more than the outer
   wheel. Matches real steering geometry. Reduces scrub on tight
   turns.
3. **Static toe** — small steering offsets, per axle. Positive toe
   (toe-in) is more stable in a straight line. Negative toe (toe-out)
   is twitchier.
4. **Static camber** — wheel tilt, per axle. Negative camber
   (top-inward) adds lateral grip at the cost of longitudinal grip.

T3 is **not a new physics tier**. It is T2c plus four hooks that T2c
already declares but does not implement:

    // In VehicleBodyT2c (virtual):
    virtual float extra_corner_force(...)  const  // → ARB
    virtual float corner_steer_angle(...)  const  // → Ackermann + toe
    virtual float corner_camber_angle(...) const  // → camber

T2c's implementations return 0 / base steer / 0 (no effect). T3
overrides them. Same integrator, same 12-ray suspension, same
substepping. Only the force inputs differ.

## Anti-roll bars — the ARB hook

`extra_corner_force(i, comp_self, comp_opposite)` returns a **vertical
force applied at corner i** proportional to the difference in
compression between corner i and its opposite axle partner:

    arb_force = arb_stiffness * (comp_self - comp_opposite)

- `arb_stiffness` for corners 0,1 (front) = `m_arb_front`
- `arb_stiffness` for corners 2,3 (rear) = `m_arb_rear`

Opposite corners on the same axle:

    corner 0 (FL) ↔ corner 1 (FR)   — front axle
    corner 2 (RL) ↔ corner 3 (RR)   — rear axle

If the left wheel is compressed more than the right (body rolling
right in a left turn), the ARB pulls the left side up (negative force
on FL) and pushes the right side down (positive force on FR) —
proportional to the difference.

### The 20% ceiling

    max_arb = spring_rate * 0.2

The ARB is capped at 20% of the spring rate. **This is not a tuning
choice — it is a stability contract.**

The suspension's per-corner force is `spring + damper + ARB`. If ARB
could exceed the spring force, an ARB imbalance would drive the
opposite tire's total force negative (`F_total = spring + damper - ARB`
can go below zero). The downstream `if (F <= 0) continue` in T2c's
suspension loop would **skip the wheel entirely** — that wheel
produces no force, the car collapses on that corner, the ARB then
tries to correct and destabilizes further. Visible as the "ARB
jacking" bug: the car lifts and loses grip.

20% of spring rate is the largest ARB force that cannot drive any
tire's total load negative. Physically, real ARBs are 10-30% of
spring rate — the ceiling matches the real world.

The clamp fires twice: once in the setter (`set_arb_front`) and once
in `extra_corner_force()`. Both are needed:
- The setter clamp prevents out-of-range config from being stored.
- The runtime clamp prevents a runtime change from bypassing the
  setter (if a subclass ever writes `m_arb_front` directly).

## Ackermann steering — the steer hook

`corner_steer_angle(i, base_steer)` computes the per-corner steer
angle from the base steering input. For rear corners (`i >= 2`), it
returns **only toe**, never steering. For front corners, it applies
Ackermann plus front toe.

### The geometry

Given a base steer angle δ and the car's geometry:

    R_turn = wheel_base / tan(|δ|)           // turning radius
    R_inner = R_turn - track/2               // inner wheel's radius
    R_outer = R_turn + track/2               // outer wheel's radius
    δ_inner = sign(δ) * atan(wheel_base / R_inner)
    δ_outer = sign(δ) * atan(wheel_base / R_outer)

If the steering input is right (δ > 0), the **right** wheel is inner
(smaller turn radius), so `is_inner = (turn_sign > 0) && !is_left_wheel`.

The final angle is blended:

    final = base + ackermann_factor * (ackermann_angle - base)

- `ackermann_factor = 0.0` → no Ackermann (both front wheels turn the
  same angle — parallel steering, simpler but causes scrubbing on
  tight turns)
- `ackermann_factor = 1.0` → perfect Ackermann (no scrub)
- `ackermann_factor = 0.7` → realistic production car (some scrub,
  more forgiving)

**The clamp at 0.7 is not numerical** — 1.0 is numerically fine. The
clamp at 0.7 is a *driving* choice: perfect Ackermann produces
awkward steering feel (the outer wheel does not turn enough for
countersteer) even though it is geometrically correct. Most games use
0.6-0.8.

### The small-angle fallback

    if (abs_steer > 0.001f && ackermann_factor > 0.001f) {
        // do Ackermann
    }
    // else: base_steer + toe only

When the steering input is near zero, `R_turn = wheel_base / tan(ε)`
goes to infinity and `atan(wheel_base / ∞) ≈ 0`. That would produce
a 0/0 if computed naively. The `abs_steer > 0.001f` guard short-
circuits to base steering, which is exactly correct at small angles
(both wheels point nearly straight anyway).

## Toe — the small offset

Toe is applied to all four corners:

    front toe: left = +toe_front, right = −toe_front
    rear toe:  left = +toe_rear,  right = −toe_rear

Positive toe = toe-in (both wheels point toward the centerline). This
is the standard convention. The signs are flipped because "left" is
the −Z side (in Godot's right-hand coordinate), and turning a wheel
inward means turning it clockwise from above on the right side, CCW
on the left.

A small toe value (`0.0087 rad` ≈ 0.5°) is realistic. Larger values
produce visible wheel angle and scrub. The current default is
0.0087 rad, which is `F1ToeFront` from `SimulationManager.cs` — a
very small static toe-in, the "stable in a straight line" setting.

## Camber — the lateral tilt

    corner_camber_angle(i):
        camber = (i < 2) ? m_camber_front : m_camber_rear
        is_left = (i == 0 || i == 2)
        return is_left ? -camber : camber

**The sign flip between left and right** is because camber is
physically "top of wheel tilts inward toward the car centerline" but
`corner_camber_angle()` returns a body-frame rotation:

- Body frame: X forward, Y up, Z right.
- Positive rotation around Z (X axis for camber) — wheel top goes
  toward +Z (right).
- Left wheel (Z = −track/2) — inward = top toward +Z = positive camber.
- Right wheel (Z = +track/2) — inward = top toward −Z = negative camber.

So the "physical camber" (−1.5° for front, "top inward") maps to
**+1.5° for the left wheel** and **−1.5° for the right wheel** in the
body frame.

The default `F1CamberFront = -0.0262` (≈ −1.5°) is a race setup —
significant negative camber. The current test vehicle uses these
values; a road-car setup would be `-0.005` to `-0.01`.

## Why T3 does not change T2c's integrator

The integrator (substepping, quaternion integration, damping) is
inherited unchanged. T3's hooks feed **different force and angle
inputs** into the same T2c stepper. This means:

- T3 gets all of T2c's stability guarantees for free (substeps,
  slew limits, landing caps).
- A bug in T3's hook logic is exactly that — a bug in the hook — not
  a destabilized integrator. Debuggable in isolation.
- Tuning a T3 vehicle is tuning hooks. Tuning T2c is tuning the
  base — a much larger surface.

The line "T3 extends T2c" means: **T3 reuses T2c's differential
equation and changes the initial conditions**. That is a much
stronger design guarantee than "T3 is a full rewrite with new
physics."

## The 20% ARB ceiling, in numbers

For the F1 reference config:

    spring_rate = 55000 N/m
    max_arb    = 55000 * 0.2 = 11000 N/m
    m_arb_front = 3000 N/m   (well below ceiling)
    m_arb_rear  = 2000 N/m   (well below ceiling)

So the default F1 setup does not hit the ceiling. But if a designer
cranks `F1ArbFront = 30000` — trying to make the car roll less in
corners — the setter clamps it to 11000. Above 11000, the car can
start jacking in hard cornering. The clamp is the guardrail; the
tuning range is [0, 11000].

If a designer *needs* more roll control than 11000 N/m allows, the
correct fix is not to raise the ceiling. It is to raise `spring_rate`
on both axles (and re-tune every other parameter to compensate).
Physics has to be consistent across the whole car — one hook cannot
make up for a soft suspension everywhere else.

## Code witness

- `src/vehicle_body_t3.h` — config, hook declarations
- `src/vehicle_body_t3.cpp` — `extra_corner_force()`,
  `corner_steer_angle()`, `corner_camber_angle()`
- `src/vehicle_body_t2c.h` — hook contract (virtual)
- `src/vehicle_body_t2c.cpp` — calls `extra_corner_force()` in the
  substep loop, `corner_steer_angle()` in steering, `corner_camber_angle()`
  in tire input

## How to verify

- Scene: `T3` tier (`SwapTier(5)`)
- Test ARB: set `F1ArbFront = 3000`, drive a hard left turn. Body
  roll should be visibly less than with `F1ArbFront = 0`.
- Test Ackermann: `F1AckermannFactor = 1.0` vs `0.0`. At high steering
  angle, the inner front wheel should point visibly more into the
  turn with 1.0.
- Test toe: `F1ToeFront = 0.0087`. At rest, look at the front wheels —
  they should point very slightly inward. With `0.0`, parallel.
- Test camber: `F1CamberFront = -0.0262`. Wheel tops should be visibly
  tilted inward. `0.0` → vertical.
- Console: set `set_arb_front(100000)` — should clamp to the ceiling,
  no NaN, no crash.