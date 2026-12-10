# Box3D typed script contract

The fixture lives in the [validation overlay](../../../../egp-validation/project-overlay/tests/box3d_script_contract). Stage a validation project with the installed Box3D and LiteNet addons and the EGP test harness by following the [validation guide](../../../../egp-validation/README.md). The supplemental matrix case is `box3d-script-contract` and its scene is `res://tests/box3d_script_contract/test_box3d_script_contract.tscn`.

The fixture checks signed 64-bit mask preservation, reciprocal filtering, dynamic tree any/all masks, native plane solve and clipping, compound recovery, and recording save retry and handle ownership. Each role runs the same assertions. Keep this case in a scratch manifest until the matrix owner integrates it.

`PhysicsRuntime.cs`, `PhysicsRuntimeFixture.csproj`, `physics_runtime.tscn` and `project.godot` in this folder are a developer fixture, not a release gate: no validation runner builds or runs them.
