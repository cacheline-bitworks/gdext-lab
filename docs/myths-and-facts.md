# Myths and Facts

Most GDExtension confusion comes from conflating three different things:

1. The **engine binary** — stock Godot
2. Your **native shared library** — the extension
3. The **boundary** between them — ClassDB, Variant, C#/GDScript wrappers

Each myth below is a sentence someone has said out loud. Each fact is
what actually happens. Each "where to look" is the code or doc in this
repo that witnesses it.

---

## Myth 1 — "GDExtension means recompiling Godot"

**Fact:** No. GDExtension is a shared library loaded at runtime by a
stock Godot binary. The engine is not recompiled.

That is the entire distinction between a GDExtension and a C++ module:
a module is statically compiled into the engine and requires shipping a
custom engine binary; a GDExtension is distributed as a `.so` / `.dll` /
`.dylib` against a stock engine.

Godot's own docs are explicit: godot-cpp and GDExtensions in general do
not require compiling the engine's source code, and unlike C++ modules,
you only compile your own library. A module requires recompiling the
engine every time it changes — even incremental builds are slower than
the GDExtension path.

**Where to look:** `SConstruct`, `.gdextension`, `src/register_types.cpp`.
`scons` builds only `src/*.cpp`. It never touches Godot's source and it's extremely fast builds,
only about 2-3s on a good PC

---

## Myth 2 — "Every C++ change needs a full editor restart"

**Fact:** Partly true, and the nuance matters.

- The `.so` is loaded into the editor process at startup. Rebuilding
  the `.so` on disk does not swap the already-loaded library — the
  editor keeps using the old code until it exits. This is **gotcha #13**.
- Hot reload **does exist**: `reloadable = true` in the `[configuration]`
  section of `.gdextension` reloads the extension when it is
  recompiled. It is supported for godot-cpp in Godot 4.2+ and is
  intended for development and debugging. It is **debug-build only** —
  release/export builds still need a fresh process.
- A second failure mode sits underneath: SCons sometimes recompiles a
  `.cpp` but does not relink the `.so`, so the binary on disk is stale
  even though the build succeeded. This is **gotcha #12**. The `.so`
  timestamp is your proof; delete the `.so` before `scons` if in doubt.

So: only your library rebuilds, not the engine; hot reload exists in
debug builds with `reloadable = true`; and two SCons/loader gotchas
make a naive workflow look like a restart is mandatory.

**Where to look:** `gotchas.md` #10, #12, #13. `.gdextension`
`[configuration]` `reloadable`.

---

## Myth 3 — "GDExtension can only be used from GDScript"

**Fact:** No. A GDExtension registers classes, methods, properties, and
signals in `ClassDB`. GDScript can call them directly. C# can call them
through generated bindings — but the mechanism matters:

- C# cannot inherit from a GDExtension class as a native C# base class.
  The generated wrappers are thin C# wrappers around a `GodotObject`
  handle, not `GodotObject` subclasses. You call through the wrapper /
  `GodotObject.Call()` / typed properties.
- The C# binding generator is a separate addon, not part of Godot's core
  C# module. It is generated from `ClassDB` and has its own caveats and
  TODOs. In practice it works for runtime calls; it is not a native C#
  inheritance path.
- C# support in Godot's roadmap has historically lagged behind the
  GDExtension C++ API surface — some APIs exposed to C++ were not exposed
  to C#. That gap is closing but still exists in places.

For this repo: `GDExtensionBindgen` wrappers are how C# talks to the
vehicle classes. The C# side calls `_car.Call("set_throttle", ...)`,
`_car.GetPosition()`, etc. That is the boundary. It works. It is not
"C# inherits VehicleBodyT2c".

**Where to look:** `demo/SimulationManager.cs`, `demo/CarVisual.cs`,
`demo/HUD.cs`. All C# ↔ extension traffic goes through the generated
wrapper layer.

---

## Myth 4 — "GDExtension will jitter"

**Fact:** Jitter is a time-domain bug, not a language bug. Any system
that mixes a fixed physics tick with a variable render frame will jitter
if transforms are applied in the wrong phase. GDExtension does not add
jitter by itself; it exposes the same time-domain contract as any other
Godot object.

Three things make jitter appear, and three things fix it:

**Cause 1 — interpolating outside the physics tick.** Godot's docs:
"If you attempt to set the transform of interpolated objects outside
the physics tick, the calculations for the interpolated position will
be incorrect, and you will get jitter."

**Cause 2 — built-in physics interpolation fighting custom
interpolation.** If you enable `physics/common/physics_interpolation`
*and* also drive transforms yourself from `_Process`, the two
interpolators disagree. Godot's docs say when using a custom
interpolation solution, disable `physics_jitter_fix` and do not enable
built-in physics interpolation at the same time.

**Cause 3 — custom RefCounted state that Godot's interpolation cannot
see.** `SimulatedEntity` is a `RefCounted`, not a `Node3D`. Godot's
built-in physics interpolation only tracks `Node3D` transforms. If
`CarVisual` reads the raw entity position every render frame, you get
the fixed-tick step visually.

The fix used in this repo:

- `CarVisual` snapshots physics state in `_PhysicsProcess` and
  interpolates in `_Process` using
  `Engine.GetPhysicsInterpolationFraction()`.
- Project settings: built-in physics interpolation is **off**,
  `physics_jitter_fix` is **0**.
- Transforms are written in `_Process` from the interpolated pose, not
  in `_PhysicsProcess` directly.
- `CarVisual` does not let the physics tick and render tick fight over
  the same `Node3D`.

**Where to look:** `demo/CarVisual.cs` — `_PhysicsProcess` (snapshot),
`_Process` (interpolate + write transform), `SnapInterpolation`,
`Engine.GetPhysicsInterpolationFraction()`. Also
`SimulationManager._Ready()` — scheduler frequency locked to physics
tick rate.

---

## Myth 5 — "Crossing Godot ↔ C++ has terrible performance"

**Fact:** A boundary crossing has a cost. A design that crosses the
boundary for every tiny operation pays that cost per operation. A
design that crosses for coarse-grained, data-oriented work amortizes it.

What the evidence says:

- A peer-reviewed comparative study of data-oriented design performance
  in Unity and Godot measured a **37.3× speedup in Godot for
  data-oriented design via GDExtension/C++** versus Godot OOP at 100,000
  entities. Both OOP configurations fell below 60 FPS at 50,000
  entities; both DOD configurations sustained playable frame rates at
  100,000.
- The Godot community's own guidance: GDScript and GDExtension are both
  fast when calling engine-native functions; GDExtension wins
  specifically when you **call your own functions a lot** or **do math
  in a huge loop**. The path from the engine core to a GDScript function
  is not so large that switching to C++ helps for one calculation.
- The expensive part is not "C++ vs GDScript" as a language; it is the
  **per-call boundary**, Variant marshalling, and whether the data layout
  is cache-friendly. Data-oriented layout in C++ inside the extension is
  what buys the headroom.

For this repo: the scheduler and entity layer are data-oriented (fixed
arrays, no Variant in hot paths, no scene-tree traffic during a tick).
The C# frontend calls into the extension for input and telemetry — a few
calls per frame, not one per entity per physics sub-step. That is the
correct side of the boundary.

**Where to look:** `src/simulation_scheduler.cpp` (per-tick loop, no
Variant, snapshot iteration), `src/vehicle_body_t2c.cpp` (fixed-shape
local arrays), `demo/SimulationManager.cs` (input once per physics
tick), `demo/HUD.cs` (telemetry read at 20 Hz, not per frame).

---

## Myth 6 — "GDExtension means rewriting the whole game in C++"

**Fact:** No. Mixed mode is the intended use. Godot's own docs:
"GDExtension is the best choice for performance. You don't need to use
it throughout an entire game." Write gameplay, UI, cameras, and editor
tools in GDScript or C#. Write the hot simulation loop, the custom
solver, the data-oriented batch, or the wrapper around a native library
in C++.

This repo is the proof: the physics and scheduler are C++; the frontend
is C#. The boundary is deliberately narrow: inputs in, telemetry out.

**Where to look:** `src/` (C++), `demo/` (C#). The C# is the game; the
C++ is the simulation.

---

## Myth 7 — "C++ is always faster than GDScript"

**Fact:** Only where the work is large enough and the data layout is
right.

- For one `sin()` or one `distance_squared_to()`, there is no meaningful
  difference — both call native engine code.
- For calling **your own** GDScript functions in a tight loop, GDScript
  has high call overhead; that is where C++ wins.
- For a large math loop over many entities, C++ with data-oriented
  layout wins by a large factor.
- For a small number of objects doing a small number of operations per
  frame, GDScript is often fast enough, and the development cost of C++
  is not repaid.

The right question is not "C++ or GDScript" — it is "what is the hot
loop, and what is the data layout?" The language matters second.

**Where to look:** `MONAD.md` (time, force, collision as independent
decisions); `docs/patterns/01-frequency-lod.md` (distance as budget);
`src/simulation_scheduler.cpp` (the scheduler is the hot path, not the
language).

---

## Myth 8 — "GDExtension can't replace Godot's physics"

**Fact:** It can augment or replace physics selectively. You do not have
to choose "use Godot physics" or "fork the engine."

- You can query the physics server directly without creating a
  `RigidBody3D`: `PhysicsServer3D::get_singleton()->space_get_direct_state(rid)->intersect_ray(...)`,
  `collide_shape(...)`, `cast_motion(...)`, `get_rest_info(...)`.
- This repo's `ChassisCollider` does exactly that: it queries the
  world's direct space state, resolves contacts with a sequential-impulse
  solver, and applies position correction — **no `RigidBody3D` in the
  vehicle tree**.
- The rule is: do not put a `RigidBody3D` on the same transform as the
  custom integrator. Two solvers on one transform fight over velocity
  and position. Use direct space state queries instead. This is
  **gotcha #17**.

So the myth is "custom physics means fighting the physics server." The
fact is: you can query the server without participating in it. The
server remains the collision world; your entity remains the integrator.

**Where to look:** `src/chassis_collider.cpp` (`query_world`,
`resolve_contacts`, `apply_positional_correction`),
`docs/patterns/11-chassis-collider.md`, `gotchas.md` #17.

---

## Myth 9 — "One GDExtension binary works across all Godot 4.x versions"

**Fact:** Compatibility is one-directional. A GDExtension targeting an
earlier Godot version should work in later minor versions, but not the
reverse. A GDExtension targeting 4.4 will not work in 4.3; one targeting
4.3 should work in 4.4. The exception is 4.0, which does not work in
4.1 and later. The build must select the API version via
`scons api_version=4.x`.

godot-cpp has also moved to independent versioning: starting with
v10.x, godot-cpp is versioned separately from Godot, and the
`api_version` parameter determines which Godot API it targets.

**Where to look:** `SConstruct` (`api_version`), `.gdextension`
(`compatibility_minimum`), `gotchas.md` #7 (version alignment).

---

## Myth 10 — "GDExtension is only for experts; it can't be used for tooling"

**Fact:** Partly true at first contact, false as a long-term constraint.

- First-time setup is demanding: version alignment, SCons, `.gdextension`
  feature tags, vtable emission, C# bindgen regeneration, and the SCons
  relink gotcha. This is real and documented in `gotchas.md`.
- Once the boundary is in place, the extension's API is callable from
  GDScript and C#. A custom editor/tuner can be a normal Godot editor
  tool (GDScript or C#) that drives the extension's properties and
  methods.
- C# editor plugins calling GDExtension have historically been fragile;
  GDScript editor plugins are the safer path for tooling. A planned
  custom editor should be a Godot editor tool around the extension, not
  a replacement for the Godot editor.
- The C# wrapper generator is a third-party addon with caveats; it works
  for runtime calls, but it is not a native C# inheritance system.
  Budget for regeneration after C++ changes and verify method signatures
  (gotcha #14).

So the myth is "GDExtension is all-or-nothing and expert-only." The fact
is: the first setup is the tax; the runtime API is scriptable; the
tooling layer is planned and feasible.

**Where to look:** `ROADMAP.md` (custom tuner/editor),
`docs/patterns/01-frequency-lod.md` (what the tooling will expose),
`gotchas.md` #7, #14.

---

## Myth 11 — "Custom physics needs a RigidBody3D for collision"

**Fact:** No. A `RigidBody3D` is a second solver. If your entity already
has a custom integrator, adding a `RigidBody3D` on the same transform
creates two integrators fighting over velocity and position. The correct
pattern is direct space state queries against the world's collision
shapes. This repo's `ChassisCollider` is the reference implementation.
See Myth 8 and gotcha #17.

**Where to look:** `src/chassis_collider.cpp`,
`docs/patterns/11-chassis-collider.md`.

---

## Myth 12 — "SCons is like CMake, it just works"

**Fact:** SCons has two failure modes that look like code bugs:

1. **Header change not noticed** — a `.h` edit does not always trigger
   recompilation of dependent `.cpp`. Fix: `rm -f src/*.os` then `scons`
   (gotcha #10).
2. **Relink skipped** — a `.cpp` recompiles but the `.so` is not
   relinked. Fix: `rm -f addons/gdext_lab/bin/linux/*.so` then `scons`;
   watch for "Linking Shared Library" (gotcha #12).

And the editor loads the `.so` at startup; rebuilding on disk does not
swap the loaded library until the editor restarts, unless
`reloadable = true` in a debug build (gotcha #13).

**Where to look:** `gotchas.md` #10, #12, #13.

---

## Version porting — the 4.5 Mono branch

"Cross-version compatibility" in this repo means **porting the extension
to other Godot versions**, not cross-tier drivetrain compatibility.

Recommended procedure:

1. **Branch from `main`**:
   `git checkout -b port/godot-4.5-mono`.

2. **Build against the lowest API version you need**:
   - For a binary that must run on both 4.4 and 4.5:
     `scons api_version=4.4`.
   - For 4.5-only: `scons api_version=4.5`.
   - Confirm `compatibility_minimum` in `.gdextension` matches the
     target.

3. **Regenerate C# bindings** against the 4.5 `ClassDB` / Mono
   assemblies. Do not reuse 4.4-generated wrappers.

4. **Re-read the 4.4 → 4.5 breaking-change list**. Some changes are
   source-compatible and some are not binary-compatible. Verify method
   signatures and property types that the C# wrapper calls.

5. **Test the C# boundary** — `_car.Call(...)`, property getters,
   signals. If a bound method signature changed, the C# wrapper will
   throw or return default.

6. **Do not merge to `main` until the port branch is green**. Keep
   `main` pinned to the lowest supported version (4.4) so the default
   build remains compatible with the widest range.

7. **check the matrix**:
   - `4.4 ↔ main` (api_version=4.4)
   - `4.5 ↔ port/godot-4.5-mono` (api_version=4.5 or 4.4 if it loads)
   - For each, record the `compatibility_minimum` and the C# bindings
     source.

The version rule is one-directional. Targeting 4.4 and running on 4.5
is the safe direction; targeting 4.5 and running on 4.4 is not.

---

## What this means for gdext-lab

- The engine is not forked. The extension is a shared library against
  stock Godot.
- The C++ is the simulation; the C# is the game. The boundary is input
  and telemetry.
- The physics is a custom integrator + direct space state queries, not a
  `RigidBody3D`.
- Jitter is a time-domain contract, not a language property.
  `CarVisual` is the witness.
- Performance headroom comes from data-oriented layout and coarse-grained
  crossing, not from C++ as a language.
- Porting is a branch per Godot API version, with `api_version` and
  regenerated C# bindings.

The one sentence:

> **The architecture owns time, force, and collision; the language is an
> implementation detail; the boundary is designed, not accidental.**