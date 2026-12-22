# production-v1 — TireModelV4 thermals

The first production-tagged milestone. Adds V4 thermals on top of
full-tier. Every tire tier a game needs is now in place.

## What changed since full-tier

- **TireModelV4** — thermal modeling
  - Temperature rises from slip power (`|Fx|·slip_x + |Fy|·slip_y`)
  - Cooling proportional to `(temp − ambient) × cooling_rate ×
    (1 + speed × 0.1)` — airflow scales with total vehicle speed, so
    a car drifting at 40 m/s has near-zero forward slip velocity but
    maximal airflow; it does not overheat mid-drift
  - `get_grip_multiplier()` — 0.7 → 1.0 → 0.8 bell curve vs
    temperature, floored at 0.3 (a tire must never produce zero
    grip — real tires degrade to "greasy", not to zero)
  - `idle_step(dt)` — thermal cooling when the vehicle is parked
    (called by T2c's rest regime so a hot parked car cools over
    seconds, not freezes at 150 °C)
  - `effective_mu()` override — multiplies V2's load-sensitive mu
    by the grip multiplier; second clamp at 2.0 so a future tuning
    can't push mu past V2's ceiling
- **`TireModelV3` low-speed snap** — at very low speed the relaxation
  filter was holding stale state; now snaps to target below a
  threshold
- **`T2a` missing `WheelInput::dt`** — the field was declared but not
  assigned. V3's relaxation filter saw garbage dt on T2a. Fixed.
- **Doc sweep** — V1/V2 pattern docs updated to match code reality;
  obsolete gotcha #11 removed

## Why "production"

Because V4 completes the tire chain. `V4 : V3 : V2 : V1` — every tier
of physical fidelity a game tire needs. From here, no new tire
features are strictly necessary; the remaining work is on the
vehicle side (collision, drivetrain, rendering).

The name also marks the moment the API surface becomes stable. Tiers
get added; existing tiers do not change their signatures from here.

## CHANGELOG note

The CHANGELOG on this tag still shows 0.4.0 as the last version —
production-v1 was cut without bumping the changelog. Current `main`
has the updated CHANGELOG (`[0.5.0]`).

## Code witness

`src/tire_model_v4.cpp` — `step`, `idle_step`, `effective_mu`,
`get_grip_multiplier`
`docs/patterns/14-tire-model-v4.md`