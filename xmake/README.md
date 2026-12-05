# GDE native xmake graph

The workspace root includes `egp-gde/xmake.lua`. Each first-party module owns a small `xmake.lua`; common EGP-CPP generation, native compilation, documentation generation and scratch installation are in this directory. These targets do not invoke first-party CMake or SCons. Vendor targets are supplied by the dependency lane and retain their own native build systems in disposable copies.

Configure using the isolated xmake executable selected by the workspace bootstrap. Set XMAKE_CONFIGDIR and XMAKE_GLOBALDIR beneath `.egp-data/cache/xmake`. Select an explicit matching `--egp_editor=<binary>` for engineering verification, or omit it to consume the current `egp-engine` target artifact. `--egp_api=<engine-only dump>` accepts an existing matching EGP 4.8 dump. API generation caches against the editor SHA-256, not a hardcoded artifact path.

Use `xmake f -p linux -a x86_64 -m debug -o <workspace>/.egp-data/build/xmake --egp_install_prefix=<workspace>/.egp-data/tests/xmake/addons-project`, then `xmake build -j2 egp-addon-opus`. Native graph outputs and generated bindings live beneath `.egp-data/build/xmake/<plat>/<arch>/<mode>/gde`. Select release explicitly for release ABI/manifest names. Windows requires its native compiler/SDK; Linux verification does not certify Windows or macOS.

Targets:

- `egp-cpp-generate`, `egp-cpp`: content-tracked API/profile/interface generators and direct native EGP-CPP static compilation.
- `egp-addon-<module>`: box2d, box3d, opus, limboai, litenet, friflo-ecs, boxln-compat, friflo-ln-compat, glaze, fastnoise2, gpui, duckdb. BoxLN stages authored C# sources; Friflo-LiteNet depends on the managed lane.
- `egp-box3d-snapshot`: EGP-owned bridge C source, compiled directly by xmake against the private pinned Box3D headers.
- `egp-base-native`: required native libraries and BoxLN source staging.
- `egp-base`: required native plus managed packaging. It must fail if any managed provenance or dependency prerequisite is unmet.
- `egp-addons-all`: base plus all optional addon targets. Unsupported platform/missing exact inputs must fail; this is not a best-effort aggregate.
- `egp-addon-bindings`: depends on base native addons, dumps the selected installed addon set in a scratch copy and builds/runs the C# wrapper generator with outputs beneath `.egp-data`. This target does not modify the live production project.

The shared default install project is `.egp-data/build/xmake/<plat>/<arch>/<mode>/install/project`, resolved by coordinator-owned `egp-tools/xmake/layout.lua`. Native, managed, and binding targets use that same project. Explicit `egp_install_prefix` values retain their previous semantics. A single `egp-gde-shared` prerequisite stages `GdeObject.cs`; module installers only validate it and stage their own sources. The shared install prefix is a project directory receiving `addons/gde_<name>`. Migration staging rejects prefixes outside this workspace's `.egp-data`. Friflo native host compilation is separate from verified managed payload packaging; native success alone is not a complete ECS addon. Required source cleanliness, hashes and package checks stay in the managed lane.

Generators run at build time and preserve unchanged output bytes/mtimes. EGP-CPP uses a union of the authored module build profiles and stable compilation shards, allowing generated source counts to change without configuration-time editor execution. The receipt hashes the actual API, Python generators, interface definition and profiles. No generated source belongs in the EGP-CPP checkout.

First-party legacy orchestration is retired under the bounded coordinator removal checkpoint. Unmodified vendor CMake stays behind dependency adapters; generic Python generators and .NET product interfaces remain.

## GPUI mixed native core

`egp-vendor-gpui` is a source/header qualification adapter only. The native GDE graph owns `egp-gpui-quickjs` (C11), `egp-gpui-core` (C++20 amalgam plus the two authored host/log seams), and `egp-addon-gpui` (Godot wrapper sources only). The core's no-exception/no-RTTI/platform flags stay private; external dependency include/link requirements propagate to consumers. Qualified immutable snapshot paths come from the dependency adapter's source_files plan and its source hash receipt. No first-party CMake is invoked.

`xmake build -j1 egp-gpui-check` compiles and runs the existing native headless GPUI fixture on Linux when required pkg-config development inputs are installed. Missing required inputs fail explicitly; no stub headers or silent feature removal are used. Windows fixture execution is guarded because its existing branch creates native windows, requiring separately scheduled runtime acceptance. Windows/macOS source contracts remain unverified until compiled there.

`xmake build -j1 egp-gpui-quickjs-check` is a lighter C11 consumer compile/link/runtime check for the exact static QuickJS library. It evaluates a constant expression in a fresh VM without networking or windows. This pass does not certify the full GPUI core/embedding fixture.

## Generated-data roots and optional fixtures

`egp_generated_root` selects an absolute `.egp-data` directory under an authorized isolated builder. Authored source/helper/vendor identities stay at the source workspace. The shared coordinator `layout.generated_root` validates the selection; the GDE load rule applies that validation before callbacks. Target libraries, objects, dependency files, generated API/docs/headers, scratch installs, binding caches and receipts use the selection. Python helpers independently accept `--data-root`; omitted values retain `<workspace>/.egp-data`. `layout.install_prefix(workspace,plat,arch,mode,explicit,generated_override)` uses the sixth argument for this selection and rejects prefixes escaping it. The override does not authorize writing to live game checkouts.

`egp-fastnoise2-check` builds/runs the existing standalone deterministic native fixture through `egp-test-fastnoise2`, consuming all qualified transitive vendor outputs. `egp-duckdb-check` builds/runs the existing database fixture through `egp-duckdb-core` and `egp-test-duckdb`; it requires the pinned Windows x64 SDK, single precision and standard threaded EGP. Both x64/x86_64 map to canonical x86_64 runtime manifest keys. DuckDB staging preserves its runtime DLL, upstream license and [dependencies] manifest entry. Linux syntax/staging checks cannot certify Windows compilation or execution.

## Profile-isolated CPP consumers

`egp-cpp-tutorial` produces `egp-cpp-tutorial-api`, a direct static EGP-CPP build with Sprite2D, Engine, OS and SceneTree plus generator-required parents/helpers. `egp-cpp-tests` compiles/links the integration fixture via `egp-cpp-tests-api` and `egp-cpp-test-extension`; it does not execute the GDScript suite. These explicit consumers require `egp_editor` pointing at a verified matching editor/SDK bundle, or an explicit matching `egp_api`; they do not build SDK/native targets implicitly.

Outputs live at `<data>/build/xmake/<plat>/<arch>/<mode>/gde/cpp-profiles/<tutorial|tests>/<content-key>`. The key covers profile, actual editor/API bytes, ABI configuration, CPP native sources/headers and generator/build-helper identities. Each target publishes `egp.cpp.profile.plan` at load and `egp.cpp.profile` after a successful build, with archive, generated, generated_include, source_include, key and receipt. Normal xmake consumers can depend directly on the static producer and inherit public includes/defines/archive linkage. External tutorial consumers need source_include and generated_include, C++17, single precision, THREADS_ENABLED/GDEXTENSION/HOT_RELOAD_ENABLED, DEBUG_ENABLED for debug, and platform defines (LINUX_ENABLED/UNIX_ENABLED or WINDOWS_ENABLED); use PIC on Linux and MT CRT on Windows. The tutorial `egp_example_cpp_generated` option takes `generated` (which contains gen/include), not generated_include itself.

The existing test profile's MultiplayerAPI/MultiplayerPeer entries are optional only when absent from the actual matching API. The fixture detects their generated headers with __has_include and guards only its RPC setup/state/methods/registration. Both available classes preserve the original guarded source behavior. No networking code is added to the engine; missing other required profile classes fails. Only the single-precision contract is currently qualified, with Windows/macOS compile gates separate. Profile receipts record class availability/exclusions; runtime execution remains explicitly false.
