# 14 — TireModelV4: Thermal State and Grip Decay

## What it is

V4 extends V3 (relaxation length + transient response) with a thermal
state. Tire temperature rises from slip, cools from airflow, and shifts
the effective friction coefficient via `get_grip_multiplier()`.

The class is small — ~60 lines of hot-path code — because every other
part of the physics is inherited. V4 does not change the Pacejka curve
or the relaxation filter. It overrides exactly one thing: how `mu` is
computed.

## The two subsystems

### 1. Thermal integration

    slip_power = |Fx| * slip_vel_x + |Fy| * slip_vel_y
    airflow    = 1 + total_speed * 0.1
    heat_gain  = slip_power * m_heating_rate * dt
    heat_loss  = (m_temperature - m_ambient_temp)
               * m_cooling_rate * airflow * dt
    temperature += heat_gain - heat_loss

- **`slip_vel_x`** — |ω·R − v_x|. Longitudinal slip velocity.
- **`slip_vel_y`** — |v_y|. Lateral slip velocity.
- **`airflow`** — grows with total vehicle speed. A car drifting at
  40 m/s has near-zero forward slip velocity but maximal airflow, so
  the tire does not overheat during sustained drifts. That is the
  intended behavior.
- **`m_heating_rate`** (~0.0008) — how fast slip heats the tire
- **`m_cooling_rate`** (~0.03) — how fast airflow pulls temperature
  toward ambient

### 2. Grip multiplier

    cold_temp        = optimal_temp - 40      (default 50 °C)
    cold_floor       = cold_temp - 30         (default 20 °C)
    overheat_temp    = optimal_temp + 20      (default 110 °C)
    overheated_floor = overheat_temp + 20     (default 130 °C)

    if temp < cold_temp:      grip = 0.7 → 1.0 (linear ramp)
    elif temp > overheat_temp: grip = 1.0 → 0.8 (linear ramp)
    else:                      grip = 1.0

    grip = clamp(grip, 0.3, 1.0)

The floor at 0.3 is deliberate. A tire must never produce zero grip
(that would let the car drift forever with no recovery). Real tires
degrade to "greasy" — roughly 30% of peak — not to zero.

## The override

One function:

    float TireModelV4::effective_mu(float load, float friction) const {
        float base = TireModelV2::effective_mu(load, friction);
        return clamp(base * get_grip_multiplier(), 0.05, 2.0);
    }

`TireModelV2::effective_mu` already applies load sensitivity and the
1.8 ceiling. V4 multiplies the result by `grip_multiplier` and clamps
again. **The second clamp is mandatory** — V2's ceiling was against
raw `mu`, and `raw_mu * 1.0` is safe, but if a future V4 tuning
raises `optimal_temp` past 100 °C, `grip_multiplier` can exceed 1.0
at the peak and push `mu` past 1.8.

## The idle_step() contract

T2c and T3 have a rest regime: when the car is parked, they stop
calling `m_tires[i]->step()` and call `m_tires[i]->idle_step(dt)`
instead. Without this, a hot tire at rest stays at 150 °C forever
because the heating/cooling term inside `step()` never fires.

V4's `idle_step` is exactly the cooling term:

    void TireModelV4::idle_step(float dt) {
        if (!isfinite(dt) || dt <= 0) return;
        float heat_lost = (m_temperature - m_ambient_temp)
                        * m_cooling_rate * dt;
        m_temperature = clamp(m_temperature - heat_lost, 0, 150);
    }

No airflow multiplier (at rest, `total_speed = 0`, so `airflow = 1.0`
anyway). No heating term (no slip). Just the exponential cool.

## The ambient temperature trap

Do **not** reset `m_temperature` inside `set_ambient_temperature()`.
The setter only stores the ambient. The temperature drifts toward it
naturally via the cooling term.

    // Bad — snaps tire to ambient in one frame
    void set_ambient_temperature(float val) {
        m_ambient_temp = val;
        m_temperature = val;   // ← WRONG
    }

    // Right — cooling term does the work
    void set_ambient_temperature(float val) {
        m_ambient_temp = val;
        // Temperature drifts toward ambient over the next seconds
    }

If `ambient = 50 °C` is set, the tire warms over the next ~10 seconds
(thermal time constant of `1 / m_cooling_rate * (temp - ambient)`).
Snap-to-ambient would teleport the tire state and break the mechanic.

## The compressed timescale

The thermal constants are compressed versus real tires — real tires
take minutes to heat, our tires take seconds. That is deliberate:
the thermal mechanic must matter on a game-length timescale, not a
race-length one.

Calibration targets (default constants):

| Scenario                    | Result                              |
|-----------------------------|-------------------------------------|
| Straight at 80 km/h (zero slip) | Cools to ambient in ~10 s       |
| Moderate corner (5 kW slip) | Warms to ~55 °C, plateaus           |
| Aggressive corner (30 kW)   | Reaches 90 °C in ~15 s              |
| Sustained drift (50 kW)     | Approaches 130 °C, overheats        |

If those timings do not match your vehicle, the constants are wrong —
but the *formula* is right. Tune `m_heating_rate` and `m_cooling_rate`
against those four scenarios.

## Why V4 comes after V3

V4 is orthogonal to V3. They could have been siblings:

    TireModelV2
    ├── TireModelV3 (relaxation)
    └── TireModelV4 (thermal)

But they are stacked (`V4 : V3 : V2`) for a reason. **Relaxation and
thermals both require `dt`.** V3 introduces the `WheelInput::dt` field
and the first-order-lag pattern. V4 reuses that same `dt` for thermal
integration. Making them siblings would require duplicating the `dt`
plumbing.

Also: `V4::step()` calls `V3::step()`. If V3 were not in the chain,
V4 would have to skip it — but the relaxation filter is essential for
realistic tire behavior, and V4 exists precisely so developers can use
relaxation + thermal together.

## Performance

V4's hot path is one `if` chain (grip multiplier), one `sqrt` (airflow
speed), and two multiplies. ~15 additional flops per tire per step.
Negligible — the suspension raycasts dominate.

`idle_step` is one multiply + one clamp. Called only at rest.

## Code witness

- `src/tire_model_v4.h` — config, state, thermal constants
- `src/tire_model_v4.cpp` — `step()`, `idle_step()`, `effective_mu()`,
  `get_grip_multiplier()`
- `src/vehicle_body_t2c.cpp` — calls `idle_step(dt)` in the rest regime

## How to verify

- Scene: any tier with V4 tires installed (`VehicleBodyT2c` default)
- Test: hold a sustained drift. HUD tire temperature should climb
  past 110 °C within ~20 s and the grip multiplier should visibly drop
  (car becomes harder to control).
- Test: park the car. Temperature should cool toward ambient over
  ~30 s. The HUD should show it dropping, not stuck.
- Test: set `ambient_temperature = 50` at runtime. Temperature should
  drift toward 50 over ~10 s, not snap.
- Console: no NaN warnings. `set_temperature(200)` should clamp to 150,
  not propagate.