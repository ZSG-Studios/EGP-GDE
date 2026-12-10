# gde-box3d

Supported EGP runtime: the matching Godot 4.8 Mono editor and .NET 11 SDK on Windows x64 or Linux x86_64, using Vulkan and Forward+. GDScript is removed; use C# or native C++. Headless CPU fixtures use the dummy rendering method and driver. See the [workspace addon build contract](../README.md#configure-and-build).

High-performance 3D physics GDExtension for Godot 4.8+ powered by [Box3D](https://github.com/erincatto/box3d) (built on the `gde-box2d` architecture).

Registers `"Box3D"` with `PhysicsServer3DManager` as a drop-in `PhysicsServer3D` backend for `RigidBody3D`, `StaticBody3D`, `AnimatableBody3D`, `CharacterBody3D`, `Area3D`, and 3D joints. Beyond the engine API it exposes the Box3D-native features on `Box3DPhysicsServer3D` and `Box3DDirectSpaceState3D`, the `Box3DNative`, `Box3DDynamicTree` and `Box3DReplayPlayer` classes, and the typed C# wrappers `Gde.Box3DPhysics`, `Gde.Box3DNative`, `Gde.Box3DDynamicTree` and `Gde.Box3DReplayPlayer`.

## Supported Features

- **All 9 Godot 3D Shapes**: `SphereShape3D`, `BoxShape3D`, `CapsuleShape3D` (with degenerate sphere fallback), `CylinderShape3D` (centered convex hull), `ConvexPolygonShape3D` (up to 128 vertices), `ConcavePolygonShape3D` (`b3CreateMesh` with vertex welding, edge adjacency, clockwise winding and `backface_collision`), `HeightMapShape3D`, `WorldBoundaryShape3D`, and `SeparationRayShape3D`.
- **Transformed shapes**: a `CollisionShape3D` offset, rotation and non-uniform scale are applied to the shape (the live suite checks an offset, rotated, non-uniformly scaled box).
- **Height maps are meshes**: Box3D's native height field is placed only by its body's transform and starts at a corner, while `HeightMapShape3D` is centered and can carry any shape transform. So a height map is always built as a centered triangle mesh (offset, rotation, scale and NaN holes preserved). There is no native height field mode.
- **Bodies & Areas**: Static, Kinematic (`b3Body_SetTargetTransform`), Rigid, RigidLinear; exact 3x3 inertia tensor diagonalization (`get_principal_inertia_axes`, `get_inverse_inertia`, `get_inverse_inertia_tensor`); 6-axis locks (`b3Body_SetFixedRotation` + `b3CreateMotionLockJoint`); multi-manifold contact reporting; collision exceptions (`b3CreateFilterJoint`); static conveyor velocities (`b3SurfaceMaterial::tangentVelocity`); Area3D gravity (directional & point), damping, and 3D wind (`b3Shape_ApplyWind`).
- **Queries & Character Mover**: `intersect_ray` (with `face_index`), `intersect_point`, `intersect_shape`, `cast_motion`, `collide_shape`, `rest_info`, `body_test_motion`, plus `cast_shape`, `cast_shape_all`, `cast_mover`, `collide_mover`, and `solve_mover_planes`.
- **Box3D Extras**: `space_get_body_move_events` (high-throughput MultiMesh sync), `space_get_contact_hit_events`, `space_get_joint_events`, `space_explode`, `space_get_bounds`, `space_get_profile`, `space_get_counters`, and deterministic `space_start_recording` / `space_stop_recording` / `validate_replay`.

## Live rollback

`Box3DPhysicsServer3D` exposes `space_snapshot(space)`, `space_restore(space, snapshot)`, and `space_step(space, delta)`. Deactivate automatic space stepping before using these methods. Capture at a step boundary. Capture returns an opaque `Box3DSpaceSnapshot` reference or null. Restore accepts a checkpoint from the same live space with matching body, shape, and joint identities. Refused restores leave the live space in place. Recording and live restore are mutually exclusive.

The public Box3D recording API creates a separate replay world. Exact rollback restores solver and contact state into the existing world so the Godot RIDs and attached resources remain valid. The extension's `src/spaces/box3d_live_snapshot.c` is the only bridge that uses private Box3D headers. Recheck it when updating the Box3D revision.

The checkpoint uses Box3D's recording serializer to preserve the solver and sensor state. The live restore retains the Godot RID and user-data associations, refreshes direct body states, and reconciles Area3D overlaps. Area monitor callbacks can run during reconciliation and replay. Keep gameplay side effects tied to confirmed ticks. See `../gde-boxln-compat/README.md` for network integration and `egp-project/tests/test_boxln_3d.tscn` for the runtime checks.

## Joints

All 5 Godot 3D joints (`PinJoint3D`, `HingeJoint3D`, `SliderJoint3D`, `ConeTwistJoint3D`, `Generic6DOFJoint3D` including Godot 4.8 `angular_target_rotation`) and the 9 Box3D-native joints. A native joint is created on a joint RID with `joint_make_<name>(joint, body_a, frame_a, body_b, frame_b, options)`, where the frames are local to each body and the options are the snake_case names of the Box3D definition's fields (`box3d/include/box3d/types.h`).

| Joint | Constrains | Worth knowing |
|---|---|---|
| `distance` | two anchor points to a `length` | optional spring, limits and motor |
| `weld` | all relative motion | `linear_hertz` and `angular_hertz` of 0 (the default) are rigid |
| `motor` | the relative linear and angular velocity to two targets | optional position springs |
| `wheel` | a wheel on a suspension, with spin motor and steering | |
| `parallel` | body B's z-axis to stay parallel to body A's | spin about z stays free |
| `motion_lock` | body B to frame A on the locked axes | `lock_angular_xy` keeps B's z-axis parallel; spin about z stays free |
| `mover` | the relative velocity in the plane of frame B (its local X and Z) | frame B's Y axis is free, for a pogo or tire suspension |
| `pogo` | body B on a spring along `normal`, standing on body A | built for movers that recast every frame |
| `tire` | body B (the chassis) on the ground under one wheel, body A | does no collision: feed it the contact with `tire_joint_set_contact` every step. Frame B's x-axis is the suspension axis, its z-axis the axle |

Box3D initializes a motor's `max_velocity_force` and `max_velocity_torque`, a mover's `max_force`, and a pogo's spring (`hertz` and both force limits) to 0, so a joint created without them cannot move anything. The server prints a warning when that happens. Tire friction, braking included, is limited by the tire's grip (`lateral_friction` / `rolling_friction` times the normal force).

## Box3D-native classes

- `Box3DNative`: every function of the Box3D C API as a bound method, plus RID converters (`world_id_from_rid`, `body_id_from_rid`, `area_id_from_rid`, `shape_id_from_rid`, `joint_id_from_rid`) that give the ids of this server's own objects. Structs travel as Dictionaries with snake_case keys, listed in `doc_classes/Box3DNative.xml`.
- `Box3DDynamicTree`: a broad-phase tree independent of any world. `max_results` of 0, the default, means every hit.
- `Box3DReplayPlayer`: replays a recording frame by frame.

The layer is generated: `egp-tools\python\python\python.exe tools\gen_native_bindings.py` reads `src/native/box3d_native_core.h` and writes `src/native/box3d_native.gen.h`, `src/native/box3d_native.gen.cpp` and `csharp/Box3DNative.Generated.cs`; `tools\gen_docs.py` writes the class reference. Re-run them after editing the core and do not edit the generated files.

## Godot space parameters

`space_set_param` maps what Box3D has. `contact_recycle_radius` is Box3D's contact recycle distance, `body_linear_velocity_sleep_threshold` is its sleep threshold (one value, compared against a body's linear plus angular speed, and applied to bodies created afterwards as well), and `solver_iterations` is the substep count.

`contact_max_separation`, `contact_max_allowed_penetration`, `contact_default_bias`, `body_angular_velocity_sleep_threshold` and `body_time_to_sleep` have no Box3D equivalent: they are ignored with a one-time warning and read back as 0. Box3D soft contacts are tuned with the `physics/box_3d/solver/*` project settings, and a body sleeps half a second after it drops below the threshold.

## Collision layers and masks

Collision layers and masks follow Godot Physics and Jolt:

- **Two bodies** collide when either body's mask contains the other's layer. One side is enough.
- **Motion tests** (`body_test_motion`, `move_and_collide`, `move_and_slide`) are one-way: the moving body is stopped by another body when the mover's mask contains that body's layer. The other body's mask plays no part.
- **Areas** go by the area's mask: an `Area3D` detects a body when the area's mask contains the body's layer, and another area when its mask contains that area's layer and that area is monitorable. The detecting area's own layer and the other object's mask play no part.

Space-state queries (ray, point, shape and motion queries on `PhysicsDirectSpaceState3D`) use the collision mask you pass, against each object's layer.

The raw `Box3DNative` API does not go through the physics server. Worlds made with it have no layer and mask rule of this kind: shapes and queries there use the Box3D category and mask bits you set, with Box3D's own test, which needs both sides to match.

Box2D differs in 0.1: see "Collision layers and masks" in `gde-box2d/README.md`.

## Behaviour to know

- Overlaps are read after each step, so a body that starts inside an Area3D takes one tick of the world's gravity before the area's override applies.
- `_get_closest_point_to_object_volume` is implemented for the 4.8 extension API, but the current egp-engine editor build does not expose the method, so scripts cannot call it.

## Building & Testing

Build and run headless CPU/import tests on the build host: Linux targets on Linux, Windows targets on native Windows. Physical GPU checks run on the designated GPU host for each platform, with the assigned guards and immutable matching artifacts. The examples below do not qualify an untested platform, mode or package.

```sh
xmake f -p linux -a x86_64 -m debug --egp_graphics=vulkan --egp_editor=/absolute/verified/editor
xmake build -j32 egp-addon-box3d
xmake run egp-test-box3d-integration
xmake run egp-test-box3d-native
```

The two native targets cover the server-facing scenarios and b3n core. Select release explicitly and keep Windows qualification separate; no fresh compiler warning count is claimed by this guide change. Direct `egp-test-box3d-native` runs now use the target binary directory as their working directory, so the relative `native_test_heightfield` dump stays in owned generated output. It is not a fixture input. The aggregate runner uses its own evidence directory. Assertions and the dump filename are unchanged; this cwd change was checked statically, not by a new native run.

The live suite runs the qualified editor against a prepared isolated managed fixture. Copy
`<install-prefix>/addons/gde_box3d` and `gde_shared` into that fixture, build its C# project with
the matching .NET 11 SDK/runtime/feed, then run on the build host for that platform:

```sh
/absolute/qualified/editor --headless --rendering-method dummy --rendering-driver dummy --path /absolute/isolated/box3d-check
```

Use Forward+ and Vulkan for a separately scheduled visible editor/game check; the dummy fixture does not establish GPU acceptance.

It steps a scene for 90 physics ticks and makes 90 checks: every shape resting on what it should, the 5 Godot joints and the 7 native joints beyond distance and wheel, backface collision, a transformed `CollisionShape3D`, area point gravity and damping, the queries and the mover, the space parameters, the `Box3DNative`, `Box3DDynamicTree` and `Box3DReplayPlayer` classes, and recording with replay. The exit code is 0 only when every check passes. Two warnings are expected in its output: the fork has no built-in 2D physics server, and the suite asks for an unsupported space parameter on purpose.

Output is staged under `<install-prefix>/addons/gde_box3d/` (`bin/gde_box3d.gdextension`, platform libraries, and `csharp/`); the default prefix is `.egp-data/build/xmake/<plat>/<arch>/<mode>/install/project`. Live-game installation is a separate integration step. Set **Project Settings → Physics → 3D → Physics Engine** to `Box3D`.

## Project Settings

Box3D settings live under `physics/box_3d/`:

- `substeps`, `length_units_per_meter`
- `solver/contact_hertz`, `contact_damping_ratio`, `contact_speed`, `joint_hertz`, `joint_damping_ratio`, `restitution_threshold`, `restitution_iterations`, `enable_restitution_propagation`, `hit_event_threshold`, `maximum_linear_speed`, `isotropic_inertia_tolerance`, `friction_mixing_rule`, `restitution_mixing_rule`
- `shapes/cylinder_sides`, `world_boundary_size`, `enable_speculative_contact`
- `advanced/enable_sleep`, `enable_continuous`, `presolve_enabled`, `use_box3d_internal_threads`
