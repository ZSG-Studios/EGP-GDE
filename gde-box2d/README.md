# EGP Box2D

This extension integrates Box2D v3 with the matching EGP engine and SDK. It retains the original Godot Box2D server interface for existing rigid bodies, characters, areas, and joints, and adds EGP snapshot, restore, and rollback integration.

After building, the extension is installed automatically. If the EGP project does not already select Box2D, choose **Project Settings → Physics → 2D → Physics Engine → Box2D** and restart the editor.

## Building from source

Initialize EGP-GDE's nested submodules from the EGP workspace root and build the matching EGP editor first. This module uses [EGP-CPP](https://github.com/ZSG-Studios/EGP-CPP) at `godot-gdext/godot-cpp` and the pinned [upstream Box2D](https://github.com/erincatto/box2d) at `gde-box2d/box2d`.

Run `tools/build-gdext.bat box2d debug` from the workspace root, or run the Windows configure and build presets from this directory. The build installs the extension into `egodot-project/addons/gde_box2d`. Run the native tests with `ctest --test-dir .egp-data/build/gdext/gde-box2d/windows-debug --output-on-failure` from the workspace root. The project readiness checks are documented in the [game project guide](https://github.com/ZSG-Studios/EnhancedGodotProject/tree/master/egodot-project).

## Project settings

Box2D specific settings live under `physics/box_2d/` in Project Settings. They are read once at
startup, so **changing one requires a restart**. See [docs/settings.md](docs/settings.md) for the
full table.

## Additional APIs

These sit on top of the standard `PhysicsServer2D` interface and are reached through the
`Box2DPhysicsServer2D` singleton, which exists only while the Box2D engine is active.

### `space_get_body_move_events(space) -> Array`

Returns every body that moved during the last step, as a flat array of
`[user_data, transform, user_data, transform, ...]`. This syncs a large number of bodies without a
callback or a node per body. Bodies whose user data was never set come back empty, so skip those.
Fails if called while the space is stepping.

### `body_set_user_data(body, data)` / `body_get_user_data(body) -> Variant`

Attaches an arbitrary value to a body. It is the value handed back by
`space_get_body_move_events`, so it is usually the index you want to write the transform into.

Together they drive thousands of bodies from a single `MultiMesh`:

```gdscript
func _physics_process(_delta: float) -> void:
    var events := Box2DPhysicsServer2D.space_get_body_move_events(get_world_2d().space)
    for i in range(0, events.size(), 2):
        var index = events[i]
        if index == null:
            continue
        multimesh.set_instance_transform_2d(index, events[i + 1])
```

See `demo/scripts/rain_spawner_optimized.gd` for the whole pattern, including creating the bodies
through RIDs.

### `cast_shape(parameters) -> Dictionary`

On `get_world_2d().direct_space_state`. Takes a `PhysicsShapeQueryParameters2D` and returns the
nearest hit along its motion, or an empty dictionary if there is none. Godot's `cast_motion` returns
only safe and unsafe fractions, so this saves a second query to find out what was actually hit and
where the shape ended up:

| Key | Meaning |
|---|---|
| `point` | contact point |
| `destination` | where the cast shape's origin comes to rest |
| `normal` | contact normal |
| `shape` | index of the shape that was hit |
| `rid` | RID of the collider |
| `collider_id` | instance id of the collider |
| `collider` | the collider object, present only when the instance id is valid |

### `cast_shape_all(parameters, max_results = 32) -> Array[Dictionary]`

The same, but returns every hit along the motion sorted by distance rather than just the nearest.

## Unsupported Features / Limitations

Most of the Physics API has been implemented, but the following features do not have parity with Godot Physics:

- `WorldBoundaryShape2D` is a box 2 km on each side of the boundary's origin and 2 km deep, not an
  infinite plane. Bodies that travel past its ends fall around it.
- `SeparationRayShape2D` unsupported
- Space parameters (`space_set_param`) unsupported because Box2D v3 uses a different solver
- "Cast Ray" CCD mode (`CCDMode::CCD_MODE_CAST_RAY`) unsupported
- Contacts are not visible when `Visible Collision Shapes` is enabled
- Convex polygons cannot have more than 8 vertices (does not affect `CollisionPolygon2D`)
- `CharacterBody2D`: unstable movement on moving platforms
- One-way collision is decided from the contact normal, ignoring the one-way
  collision margin. A rigid body that ends up overlapping a one-way platform from above is pushed
  back out rather than allowed to continue through. Character movement (`CharacterBody2D`) still
  accounts for penetration depth and margin.
- The per-shape one-way collision direction Godot 4.7 supplies is ignored. The normal is still
  derived from the shape transform.
- Collision exceptions place the two bodies in the same simulation island, so they sleep and wake
  together, and adding one at runtime wakes both.
- Removing a collision exception between two bodies that are already overlapping and at rest does
  not push them apart. Collision resumes once either body moves.

## Planned Features

- [Cross-platform determinism](https://box2d.org/posts/2024/08/determinism/)

## Credits

Originally created by Andrew Song ([Pizzaandy](https://github.com/Pizzaandy)).
