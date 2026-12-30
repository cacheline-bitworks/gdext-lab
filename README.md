
# gdext-lab

A layered reference for vehicle simulation in Godot GDExtension — tire models,
vehicle tiers, scheduler, and the gotchas that come with them.

Each subsystem is built in **tiers**. A simple version exists, it works, and it
teaches a concept. The next tier adds one more physical effect on top. You can
read the tiers in order to understand how a simulation grows from "the car
moves" to "the car feels like a car."

This is a working reference, not a template. Every class in `src/` is designed
to be read. Every design decision is documented, including the ones that were
wrong the first time.

---

## What's Inside

### Tire models

| Version | Adds | Feels like | Status |
|---|---|---|---|
| **V1** | Pacejka Magic Formula, peak + falloff | Arcade | Done |
| **V2** | Load sensitivity + friction ellipse + camber thrust | Simcade | Done |
| **V3** | Relaxation length + transient response | Proper sim | Done |
| **V4** | Thermals | Enduarance, burmout + drift | Done |

### Vehicle bodies

| Tier | Adds | Wheels | Status |
|---|---|---|---|
| **T1** | Rigid body in a plane, analytic load split | 2 virtual | Done |
| **T2a** | Heave + pitch, real suspension, emergent load transfer | 2 | Done |
| **T2b** | Roll, left/right load split | 4 | Done |
| **T2c** | Full 6-DOF rigid body, quaternion orientation, aero | 4 | Done |
| **T3** | Anti-roll bars, Ackermann, toe, camber | 4 | Done |

### Powertrain & Drivetrain

| Component | Adds | Status |
|---|---|---|
| **EngineSimple** | Torque curve based on RPM and load | Done |
| **DrivetrainSimple** | Direct wheel torque (no gearbox) | Done |
| **DrivetrainMid** | 6-speed gearbox, clutch, final drive | Done |

### Simulation infrastructure

| Component | Purpose | Status |
|---|---|---|
| **SimulationScheduler** | Priority-driven variable-rate entity stepping | Done |
| **Adaptive scheduler** | Frame-time feedback, quality scaling | Done |
| **C# Frontend** | Input handling, HUD, Auto/Manual shifting | Done |

### Collisions
| Component | Purpose | Status |
|---|---|---|
| **ChassisCollider** | To shine where Godot Rigidbody fails | Done |
| **Adaptive ChassisCollider** | Gives lower tiers collisions at a fraction cost of highyer tiers | Done |

### Documentation

- [`docs/gotchas.md`](docs/gotchas.md) — every debugging trap hit while building this
- [`docs/myths-and-facts.md`](docs/myths-and-facts.md) — common GDExtension misconceptions, with code witnesses
- [`docs/patterns/01-frequency-lod.md`](docs/patterns/01-frequency-lod.md) — scheduler priority model
- [`docs/patterns/02-tire-physics.md`](docs/patterns/02-tire-physics.md) — tire physics background
- [`docs/patterns/03-wheel-interface.md`](docs/patterns/03-wheel-interface.md) — drivetrain/tire boundary
- [`docs/patterns/04-tire-model-v2.md`](docs/patterns/04-tire-model-v2.md) — load sensitivity + combined slip
- [`docs/patterns/05-vehicle-body-t2.md`](docs/patterns/05-vehicle-body-t2.md) — unsprung mass + real suspension
- [`docs/patterns/06-adaptive-scheduler.md`](docs/patterns/06-adaptive-scheduler.md) — frame-time feedback
- [`docs/patterns/07-vehicle-body-t2c.md`](docs/patterns/07-vehicle-body-t2c.md) — 6-DOF quaternion chassis
- [`docs/patterns/08-tire-model-v3.md`](docs/patterns/08-tire-model-v3.md) — relaxation length
- [`docs/patterns/09-vehicle-base-class.md`](docs/patterns/09-vehicle-base-class.md) — shared VehicleBody refactor

---

## Requirements

- **Godot** 4.4.x (.NET/Mono version required for the C# frontend)
- **Python** 3.8+
- **SCons** 4.5+ (`apt install scons` or `pip install scons`)
- **C++17 compiler** — Clang 14+, GCC 11+, or MSVC 2022+
---

## Quick Start

```bash
# 1. Clone with submodules
git clone --recursive https://github.com/cacheline-bitworks/gdext-lab.git
cd gdext-lab

# 2. Build the extension
rm -f addons/gdext_lab/bin/linux/*.so
scons

# 3. Link the extension into the demo project
cd demo
mkdir -p addons
ln -s ../../addons/gdext_lab addons/gdext_lab
cd ..

# 4. Open the demo in Godot (Mono version)
godot --editor --path demo --rendering-driver opengl3

```

> **Note on `--rendering-driver opengl3`** — Godot 4's Forward+ renderer
> requires Vulkan. On older Intel integrated GPUs (UHD 605 and similar), this
> crashes on launch. The Compatibility renderer uses OpenGL and works
> everywhere.

> **Note on `rm -f ... && scons`** — SCons occasionally skips relinking the
> `.so` when only `.cpp` files changed. Deleting the library first forces a
> clean link. See `docs/gotchas.md` entry 12.

### Windows Note

Symlinks behave differently on Windows. Either copy `addons/gdext_lab/` into
`demo/addons/` after each build, or modify `SConstruct` to output directly to
`demo/addons/gdext_lab/bin/`.


---

## Demo Scenes

Each scene in `demo/` exercises one subsystem. Open any of them and press F6.

| Scene | What it shows |
|---|---|
| `scheduler_demo.tscn` | 1000 entities at variable frequencies |
| `tire_plot.tscn` | The V1 Pacejka curve — rise, peak, falloff |
| `tire_plot_v2.tscn` | V1 vs V2 side by side — load sensitivity visible |
| `tire_test.tscn` | V1 force tables and step() calls |
| `tire_v2_debug.tscn` | Numeric verification of every V2 effect |
| `tire_v3_test.tscn` | V3 smoke test |
| `tire_v3_tick_test.tscn` | Tick-by-tick step response showing relaxation lag |
| `vehicle_demo.tscn` | T1 driving — accelerate, turn, brake, stop |
| `t2a_debug.tscn` | T2a suspension — squat, dive, settle |
| `t2b_debug.tscn` | T2b roll and lateral load transfer |
| `t2c_debug.tscn` | T2c 6-DOF — pitch, roll, yaw, aero |
| `t3_debug.tscn` | T3 with ARB, Ackermann, camber, toe |
| `t3_ackermann_test.tscn` | Per-wheel steer angles during a turn |
| `t3_camber_test.tscn` | A/B comparison of camber thrust |
| `t3_aero_test.tscn` | Downforce and drag at various speeds |
---

## Project Layout

```
gdext-lab/
├── addons/gdext_lab/       # The distributable extension package
│   ├── bin/<platform>/     # Compiled .so / .dll / .dylib (gitignored)
│   └── gdext_lab.gdextension
├── demo/                   # Test Godot project
│   ├── assets/             # Car models, textures (gitignored)
│   └── *.cs, *.tscn        # C# scripts and test scenes
├── doc_classes/            # Godot doctool XML output
├── docs/
│   ├── gotchas.md          # Debugging traps and fixes
│   └── patterns/           # Design documents per subsystem
├── src/                    # C++ source
├── godot-cpp/              # Submodule (Godot C++ bindings, branch 4.4)
└── SConstruct              # Build configuration
```

---

## Design Principles

**1. Data structs are pure numbers.** `SuspensionConfig`, `CornerConfigT2c`,
`WheelInput`, `WheelOutput` hold only values. No behavior, no dependencies.

**2. Behavior lives in classes that read data.** `TireModelV3` reads its
coefficients from members. `VehicleBodyT2c` reads suspension parameters from
its config.

**3. Tiers are a mix of siblings and chains.** 
- **Vehicles:** `T1`, `T2a`, `T2b`, and `T2c` are siblings (they inherit directly from `VehicleBody`). However, `T3` is an extension chain — it inherits directly from `T2c` to add racecar features (ARB, Ackermann). 
- **Tires:** `V1` → `V2` → `V3` → `V4` is a strict chain. Each version inherits from the previous, adding exactly one new physical layer (Load sensitivity → Relaxation → Thermals). 

This layered approach means you can plug any tire model into any vehicle body, but you can also read the chains in order to understand how a complex simulation is built one layer at a time.

**4. Shared behavior lives in the base class.** `VehicleBody` owns mass,
geometry, inputs, limits, wheel omegas, resistance, and wheel spin. Each tier
adds only what makes it distinct.

**5. Document the failures.** `docs/gotchas.md` documents what went wrong, not
just what went right.

---

## What This Is Not

- **Not a template** — templates tell you "put your code here." This tells you
  why each piece exists.
- **Not production-ready yet** — its mostly build to be learning friendly, not shipping.
- **Not complete yet** — they're things like TRFC planned for last production ready version but not yet build.

---

## Progression & Tags

The project is documented through a series of Git tags representing major
milestones:

| Tag | Milestone | Focus |
|---|---|---|
| `genesis` | Project start | The first working tire model (V1) and simple bicycle tier (T1). |
| `full-tier` | Complete reference | 6-DOF chassis (T2c/T3), V3 tires, adaptive scheduler. |
| `production-v1` | Stable release | Advanced Suspension V2, modular drivetrains, and stable substepping. |
| `production-v2` | Stable release | Engine, frontend visuals-physics mismatch,drive assist(TCS,ABS,LC),  light testing |
| `production-v3` | Stable release | Fleet simulation, AI + batch AI stress testing, learning-first comments. |

See [`CHANGELOG.md`](CHANGELOG.md) for the current state.

---

## License

MIT — see [LICENSE](./LICENSE).

---

## Why This Exists

Most GDExtension repos are either templates ("here's a skeleton, go build") or
single-purpose extensions ("here's a fast noise library"). Very few publish
the reasoning behind the code — the tradeoffs, the wrong turns, the concepts
the tiers are built to teach.

This one does. It is a learning artifact as much as a working library. If
you're building a racing game, a vehicle simulator, or just trying to
understand how C++ extensions work in Godot, this is meant to save you the
sessions it took to figure out.

---
<img width="1366" height="768" alt="Screenshot_2026-12-24_21-32-51" src="https://github.com/user-attachments/assets/d093db54-8c24-47a6-9bb5-612e703a2548" />
<img width="1366" height="768" alt="Screenshot_2026-12-30_12-51-31" src="https://github.com/user-attachments/assets/c2995596-8819-4b68-9da8-cfdf79e5c091" />
<img width="1366" height="768" alt="Screenshot_2026-12-30_13-00-45" src="https://github.com/user-attachments/assets/f1b1b511-3b0a-484a-973e-01f65e0c58c9" />

<br>

<p align="center">
  <span style="font-size: 24px; color: #888;">⊙</span>
</p>

<p align="center">
  <strong><span style="letter-spacing: 0.3em;">M O N A D</span></strong>
</p>

<p align="center">
  <i> Cacheline Bitworks.</i>
</p>

<p align="center">
  <span style="font-size: 12px; color: #666;">Godot community.</span>
</p>

<p align="center">
  <a href="https://t.me/Cachelinebitworks">Telegram</a>
</p>

<br>
