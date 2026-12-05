# References

Per the "research and save working examples first" rule.

## Box3D (official samples, used as the behaviour baseline)

- Repository: https://github.com/erincatto/box3d
- Commit vendored: `c49bcc6` (2026-11-30), cloned into `box3d/`
- Files inspected:
  - `include/box3d/box3d.h`, `types.h`, `collision.h`, `math_functions.h`, `constants.h`, `id.h`, `base.h` (the complete public C API)
  - `samples/sample_mesh.cpp` (`b3CreateGridMesh` + `b3CreateMeshShape`, `b3CreateCylinder` hull)
  - `samples/geometric_mover.cpp` (`b3World_CollideMover` + `b3SolvePlanes` character controller)
  - `samples/sample_joint.cpp` (distance joint with spring, limits and motor)
  - `src/height_field.c`, `src/hull.c`, `src/shape.c`, `src/revolute_joint.c`, `src/prismatic_joint.c` (geometry and frame conventions)
  - `docs/simulation.md` (the Tire Joint and Filter Joint sections: body A is the ground and body B the chassis, frame B's x-axis is the suspension axis and its z-axis the axle, the contact is fed in every step), read on 2026-12-02
  - `src/joint.c` (the default joint definitions: a motor's force limits, a mover's force limit and a pogo's spring are all initialized to 0), `src/mover_joint.c` (the mover constrains frame B's x and z axes only), `src/tire_joint.c` (friction and braking are limited by the friction coefficients times the normal impulse), `src/pogo_joint.c`, `test/test_joint.c` (`TestPogoJoint`: a box settling at the pogo's rest length, the baseline for the live pogo check), read on 2026-12-02
- Behaviour reproduced by `tests/box3d_integration_tests.cpp`: all shape types resting on a world boundary and a clockwise-wound mesh, native height field with a hole, sensor events, contact hit events, conveyor `tangentVelocity`, `b3Body_SetTargetTransform`, `b3Shape_ApplyWind`, `b3World_Explode`, every joint family, `b3World_CastMover`, `b3Body_GetClosestPoint`, counters, and recording + deterministic replay.
- Behaviour reproduced through Godot by `egp-tools/_test-projects/box3d-check`: the weld, motor, parallel, motion lock, mover, pogo and tire joints driven from `Box3DPhysics`, backface collision, a transformed `CollisionShape3D`, area point gravity and damping, the space parameters, the `Box3DNative`, `Box3DDynamicTree` and `Box3DReplayPlayer` classes.
- Observed locally: `gde-box3d-test` and `gde-box3d-native-test` PASSED and the live suite 90 of 90 on 2026-12-02, MSVC 19.51.36260, C17/C++17, debug and release.

## Godot 4.8 `PhysicsServer3DExtension` contract

- Repository: https://github.com/godotengine/godot (local fork `egp-engine/`), `servers/physics_3d/physics_server_3d_extension.h`, `_enums.h`, `_types.h`.
- `godot-cpp/gdextension/extension_api-4-8.json`: every one of the 253 virtuals (196 + 50 + 7) was checked for name, arity, `const`, `override` and scalar C++ type by script.

## Godot Jolt (reference implementation of the same extension interface)

- Repository: https://github.com/godotengine/godot (`modules/jolt_physics`, read from the engine's git history)
- Files inspected: `shapes/jolt_*_shape_3d.cpp` (Variant data layouts for every 3D shape), `joints/jolt_*_joint_3d.cpp` (hinge Z axis, slider X axis, cone twist X axis, 6DOF axis conventions), `objects/jolt_area_3d.cpp` (wind parameters).
- Observed only from the source: no Jolt build was run.

## godot-box2d (integration architecture, mirrored here in 3D)

- Repository: https://github.com/erincatto/godot-box2d, commit `c5f55cb`; original sources at `egp-tools/references/godot-box2d-original-src/`.
- The `bodies/`, `joints/`, `shapes/`, `spaces/` layout, the `BODY_MASK_BIT` / `AREA_MASK_BIT` filter scheme, the `space_get_body_move_events` and `cast_shape` extra APIs, and the `physics/box_*/` project settings all follow it.
