# Building a Vehicle Scene

A practical guide to wiring a car into the physics engine. You provide the
3D model; this guide covers everything else — the `PlayerCar` hierarchy,
the `CarVisual` measurements, the track collision, and the `SimulationManager`
setup.

The physics runs five interchangeable tiers behind one body. Press `1`–`5`
while driving to switch tiers — the car stays put, only the underlying
suspension model changes.

---

## Requirements

- **Godot 4.4.1-stable mono** — exact version (GDExtension binaries are
  ABI-tied to the Godot build)
- **SCons** + **g++** (Linux) or **MSVC** (Windows)

---

## 1. Build the extension

```bash
git submodule update --init --recursive
scons -j4
```

Produces `addons/gdext_lab/bin/linux/libgdext_lab.linux.template_debug.x86_64.so`.
Without this, no `VehicleBody*` classes register.

---

## 2. Link the addon into the demo project

`demo/addons/` is gitignored (symlink). Create it:

```bash
mkdir -p demo/addons
ln -s ../../addons/gdext_lab demo/addons/gdext_lab
```

Open `demo/project.godot` in Godot — the Output panel should show no
extension-load errors.

---

## 3. Input Map

Add these actions in **Project → Project Settings → Input Map** if they
aren't already defined:

| Action | Suggestion |
|---|---|
| `accelerate` | W |
| `brake` | S |
| `steer_left` | A |
| `steer_right` | D |

Keep the tier-swap and toggle keys (`1`–`5`, `R`, `M`, `T`, `A`?, `Y`, `C`,
`[`, `]`) free — some are used by `SimulationManager._Input`. Note that
`A` is a conflict: pick `accelerate`/`steer_left` bindings that don't collide
with the assist toggle, or move the toggle keys in `SimulationManager.cs`.

![Input map](screenshots/input-map.png)

---

## 4. Build the PlayerCar scene

New scene, root `Node3D`, named `PlayerCar`. Attach `CarVisual.cs`.

![PlayerCar scene tree](screenshots/player-car-tree.png)

For each corner (FL, FR, RL, RR), create a five-level chain. Every node
has one job.

```
PlayerCar (Node3D)  ← CarVisual.cs
├── Chassis (MeshInstance3D)         ← your car body, no wheels
├── FL_Pivot (Node3D)                ← at the front-left wheel rest position
│   └── FL_Steer (Node3D)            ← rotation (0, 0, 0)
│       └── FL_Camber (Node3D)       ← rotation (0, 0, 0)
│           └── FL_Spin (Node3D)     ← rotation (0, 0, 0)
│               └── Wheel_FL (MeshInstance3D)
├── FR_Pivot → FR_Steer → FR_Camber → FR_Spin → Wheel_FR
├── RL_Pivot → RL_Steer → RL_Camber → RL_Spin → Wheel_RL
└── RR_Pivot → RR_Steer → RR_Camber → RR_Spin → Wheel_RR
```

- **Pivot** — vertical position, moved by suspension compression
- **Steer** — Y-axis rotation for steering
- **Camber** — X-axis rotation for camber tilt
- **Spin** — Z-axis rotation for wheel rolling
- **Wheel** — the mesh

Place each `Pivot` at the wheel's rest position on the car. Leave the four
inner nodes at `(0, 0, 0)` rotation. Rotate the `Wheel` mesh itself to face
the right way — you'll tune this in a moment.

### Assign the nodes

Select `PlayerCar` → Inspector → **Wheel Nodes** group. Drag each of the
sixteen nodes into its slot (or leave them empty — `CarVisual` also finds
them by name via `FindChild`).

### Measure the model

Fill in **Chassis Dimensions** — measure from your 3D model:

| Field | How to measure |
|---|---|
| `WheelBase` | distance between front axle and rear axle (m) |
| `TrackWidth` | distance between left and right wheels (m) |
| `RideHeight` | chassis origin (0,0,0) down to wheel center — usually **negative** |
| `WheelRadius` | tire radius (m) |
| `SuspensionTravel` | total suspension travel (m), default 0.30 |
| `CgOffsetX` | offset of origin from wheelbase center, usually 0 |

![CarVisual inspector](screenshots/carvisual-inspector.png)

**The values above are model-specific.** If you swap cars, re-measure.

### Tune the wheel mesh rotation

`CarVisual` has four fields under **Transform Auto-Fix**:
`FL_WheelMeshEulerDeg`, `FR_...`, `RL_...`, `RR_...`. Defaults are
`(90, 180, 0)` for left wheels and `(90, 0, 0)` for right wheels. If wheels
look flat-on or rims face inward, flip these — try `(90, 0, 0)` for left
instead of `(90, 180, 0)`. The right rotation is the one where the wheel
looks identical before and after `ApplyCleanTransforms` runs.

### Verify with the H-architecture

Turn on **Show H Architecture** in the inspector. You should see:

- Cyan H-shape through the four wheel centers
- Yellow spine along the car's centerline
- Red / Green / Blue / Yellow crosses at each wheel

If the H doesn't line up with the wheels, your four measurements are wrong.
Adjust until it does.

Also enable **Draw Collision Box** — the red wireframe is the physical
collider (`BoxHalfExtents` + `BoxOffset`). It should sit inside the chassis,
slightly above the wheel bottoms so it doesn't scrape flat ground.

---

## 5. Build the track scene

Open or create the track scene. Add your track `.glb` as a child.

The track's `StaticBody3D` must be on **Collision Layer 1**. The chassis
collider only queries Layer 1 — if the track is on Layer 2 or higher, the
car falls through.

![Track collision](screenshots/track-collision.png)

Verify:

1. Select the track's `StaticBody3D`
2. **Collision → Layer** → check Layer 1 only
3. (Debug) **Debug → Visible Collision Shapes** — the collision mesh should
   overlay the visual mesh, using a **trimesh** (ConcavePolygonShape3D), not
   a convex hull

### Spawn marker

Add a `Marker3D` named `SpawnMarker` to the track:

- Position it on the starting straight, at track surface height
- Rotate so its **+X** axis points down the track (forward direction —
  `SimulationManager` reads `marker.GlobalBasis.X`)

Without a marker, the car spawns at `(1, 0, 2)`.

---

## 6. Wire the SimulationManager

Add these to the track scene:

```
VehicleRoot (Node3D)
├── SimulationManager (Node3D + SimulationManager.cs)
│   └── SimulationScheduler (Node, C++ class registered)
├── CarVisual (instance of PlayerCar.tscn)
├── Camera3D (Camera3D + CameraFollow.cs)
├── CanvasLayer (CanvasLayer + HUD.cs)
└── SpawnMarker (Marker3D)
```

![SimulationManager tree](screenshots/simulation-manager-tree.png)

- `SimulationScheduler` **must be a direct child** of `SimulationManager` —
  found by `GetNodeOrNull("SimulationScheduler")` or `FindChild`.
- `SimulationManager` auto-finds `CarVisual`, `Camera3D`, `HUD`, and
  `SpawnMarker` via `FindChild`, but you can wire them explicitly if you
  have multiple cars in the scene.

---

## 7. The HUD

![HUD](screenshots/hud.png)

Fields the HUD reads:

- Speed (km/h), Gear (R / N / 1–6), RPM with color-zone segment bar
- Throttle / Brake / Steer mini-bars
- Per-corner tire temperature and slip (V4 tire model)
- Assists: ABS / TCS / DIFF (green = on, red = off)
- Boost (only when using `EnginePhenomenological`)
- Current tier indicator (T1–T5)

---

## Controls

| Key | Action |
|---|---|
| W / S / A / D | Throttle / Brake / Steer |
| **R** | Respawn at SpawnMarker |
| **1** | Tier 1 — 1-ray hovercar (traffic LOD) |
| **2** | Tier 2 — 2-ray bicycle suspension |
| **3** | Tier 3 — 4-ray corner suspension |
| **4** | Tier 4 — 12-ray full suspension (default) |
| **5** | Tier 5 — 12-ray + camber / ARB / Ackermann |
| **M** | Cycle shift mode: Auto → Sequential → Manual |
| **[** / **]** | Downshift / Upshift |
| **T** | Toggle TCS |
| **A** | Toggle ABS *(conflicts with steer_left — see Input Map section)* |
| **Y** | Toggle differential lock |
| **C** | Cycle camera: Chase → Trackside → Orbit → Cockpit |

The tier switch (1–5) is the key demo feature: same car, same input, five
physics models. Press `4` for the player tier, `1` for the traffic tier.

---

## Tier reference (with debug lines)

Each tier with `ShowHArchitecture` and `ShowSuspensionDebug` on:

**Tier 1 (T1) — 1-ray hovercar**
![T1](screenshots/t1-debug.png)

One center ray. No pitch/roll — car hovers to ground height.

**Tier 2 (T2a) — 2-ray bicycle**
![T2a](screenshots/t2a-debug.png)

Two rays (front / rear axle). Heave and pitch derived from axle
compressions.

**Tier 3 (T2b) — 4-ray corner suspension**
![T2b](screenshots/t2b-debug.png)

Four rays, one per corner. Independent per-wheel suspension with
roll and pitch from the four compressions.

**Tier 4 (T2c) — 12-ray full suspension (default)**
![T2c](screenshots/t2c-debug.png)

Three rays per wheel:

- **Red** — look-ahead (tilted forward, hits ramps early)
- **Lime** — center (vertical)
- **Blue** — rear (trailing)

The look-ahead ray lets the suspension pre-load before the front wheel
reaches the ramp.

**Tier 5 (T3) — 12-ray + camber / ARB / Ackermann**

Same 12 rays as T2c, plus:

- Per-axle static camber
- Anti-roll bars coupling left/right on each axle
- Ackermann steering (inner wheel turns more than outer)
- Static toe on each axle

![T3 debug](screenshots/t3-debug.png)

---

## Verification checklist

After building your scene:

1. **Car spawns on the track, not floating or underground** — floating
   means `RideHeight` is too high (needs to be negative); underground means
   `RideHeight` is positive.
2. **H-architecture lines turn green** where the rays hit the track. If
   they stay cyan, the track isn't on Layer 1.
3. **Wheels spin** under throttle (press W).
4. **Front wheels steer** (press A / D).
5. **R respawns** the car upright at SpawnMarker, camera snaps back.
6. **1–5 switch tiers** — HUD tier updates, physics feel changes, position
   and heading stay continuous.

Steps 1–2 are usually the only failures, and they're almost always: track
collision layer ≠ 1, or CarVisual measurements wrong (check the H-architecture
alignment).

---

## Known issues

- **Tier 2 (T2a) and Tier 3 (T2b) show suspension jitter**, especially at
  high frame rates. This is a known bug in those tiers' suspension
  equilibrium — not a problem with your scene setup. Tiers 1, 4, and 5 are
  stable.
- **Tier switching at speed produces a one-frame visual pop** — the visual
  rig snaps to the new body. Switch at low speed or press R to respawn
  cleanly.
- **`demo/main.tscn` may show "missing resource" errors on first open** —
  it references assets in `demo/assets/` which is gitignored. Build your
  own scene per this guide.