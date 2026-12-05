# EGP-GDE build and integration

Use the integration workspace root `xmake.lua` for all first-party native, managed and binding orchestration. EGP-CPP is the pinned fork under `egp-gde/godot-cpp`; native vendor build systems remain behind the dependency adapters. Retired first-party CMake/SCons files are not supported entrypoints.

## Configure and build

Use xmake 3.1.3 or the qualified isolated tool documented by the workspace. Set a private `XMAKE_CONFIGDIR` and `XMAKE_GLOBALDIR` under `.egp-data/cache/xmake`; do not share mutable configurations between active builds.

```sh
xmake f -p linux -a x86_64 -m debug --egp_generated_root="$PWD/.egp-data/tests/addons/.egp-data" --egp_editor=/absolute/verified/editor
xmake build -j2 egp-base
xmake build -j2 egp-addon-bindings
```

On Windows use the same targets from the x64 compiler/SDK environment with `-p windows -a x64`. Linux evidence does not certify Windows/macOS. Without an explicit editor/API override, generators depend on the matching `egp-editor` bundle. An override is an engineering input; verify its exact native/API/SDK provenance. Never point migration output at a live game or DWP payload.

`egp-base-native` builds six required native addons and stages BoxLN source. `egp-base` adds the three managed libraries, retaining pristine Friflo and package checks. `egp-addons-all` includes Glaze, FastNoise2, GPUI and DuckDB and fails on unsupported/missing prerequisites; DuckDB is currently Windows x64 only. Build individual `egp-addon-<name>` targets for modular selection. No dependency acquisition or upgrades occur implicitly.

## Module layout and dependency rules

```
gde-<name>/
├── xmake.lua             first-party source/dependency declaration
├── build_profile.json    engine classes consumed by EGP-CPP
├── src/                  first-party native/managed implementation
├── tests/                fixture sources
├── csharp/               optional authored compatibility wrappers
├── doc_classes/          optional class reference XML
├── NOTICE.md             vendor pins/attribution where supplied
└── <vendor>/             pinned vendor tree, its build and license unchanged
```

`egp_gde_addon` in `xmake/addons.lua` provides shared compilation, docs and isolated installation. Vendor targets `egp-vendor-<id>` provide qualified include/library paths; native tool invocation is permitted only inside those vendor adapters. Keep the selected precision, compiler ABI and Windows MT CRT aligned. Create Godot values only after extension initialization. Generic Python API/profile/interface/docs/header generators and .NET product metadata are retained.

## Outputs and consumers

| Output | Default destination |
|---|---|
| Native libraries/objects/generated API/docs | `.egp-data/build/xmake/<plat>/<arch>/<mode>/gde/` |
| Installed native/managed/BoxLN/bindings payload | `.egp-data/build/xmake/<plat>/<arch>/<mode>/install/project/addons/` |
| Editor-hash keyed engine-only API cache | `.egp-data/cache/godot-api/<editor-sha256>/` |

`egp_generated_root` relocates all GDE callback output and `egp_install_prefix` overrides the isolated installation project. Shared `GdeObject.cs` has one producer, `egp-gde-shared`. Preserve runtime `.gdextension` manifests, authored build profiles, fixture data, managed csproj/props/targets/analyzers and licenses. These product interfaces are not obsolete build graphs.

`egp-addon-bindings` dumps the selected installed set in a scratch project with headless dummy renderer arguments and runs `egp-tools/gde-csgen`. It emits `addons/gde_shared/csharp/GdeGenerated.cs` in namespace `Gde.Generated`. Rebuild the managed consumer after changing extension API. Engine-only API/profile generation uses `egp-cpp-generate`; compiler-only SDK consumer targets are `egp-cpp-tutorial` and `egp-cpp-tests`.

## Modules

| Module | Wraps | Kind |
|---|---|---|
| `gde-glaze` | Glaze (JSON) | C++ GDExtension |
| `gde-fastnoise2` | FastNoise2 | C++ GDExtension (clang-cl) |
| `gde-opus` | libopus | C++ GDExtension |
| `gde-gpui` | gpui-kit-cpp | C++ GDExtension |
| `gde-limboai` | LimboAI v1.8.1 | C++ GDExtension |
| `gde-box2d` | Box2D v3.2.0 (godot-box2d) | C++ GDExtension, 2D physics server, with snapshot and restore for rollback |
| `gde-box3d` | Box3D (on a godot-box2d base) | C++ GDExtension, 3D physics server, with the Box3D-native API behind `Box3DNative` |
| `gde-duckdb` | DuckDB C API | Optional C++ GDExtension for Windows x64 MSVC |
| `gde-litenet` | LiteNetLib and LiteEntitySystem | Native extension and managed assemblies |
| `gde-friflo-ecs` | Friflo.Engine.ECS | Native Godot host and managed assemblies |
| `gde-friflo-ln-compat` | Friflo ECS entity replication over LiteNet | Managed bridge |
| `gde-boxln-compat` | Box2D and Box3D prediction and rollback over LiteEntitySystem | C# sources |


## Validation

```sh
xmake build -j2 egp-native-tests
xmake build -j2 egp-cpp-tests
```

Native fixture aggregation is socket-free; CPP tests compile/link the extension only and do not execute the unsupported GDScript suite. Optional targets `egp-fastnoise2-check`, `egp-gpui-check`, `egp-gpui-quickjs-check` and `egp-duckdb-check` retain their actual platform gates. Scene/game/GPU/network tests are separate scheduled acceptance and must use isolated payloads. Windows editor import remains gated because debugger/IDE initialization can open listeners.

GPUI requires a separately obtained `gpui-kit-cpp-dist` checkout under `gde-gpui/gpui-kit-cpp-dist`. The optional distribution is excluded from this repository pending redistribution review. Use the base build when it is absent.

See [xmake details](xmake/README.md) for target/receipt contracts and qualified consumer usage. Platform/source provenance and current acceptance evidence are recorded locally; retiring unused orchestration does not manufacture Windows, release, macOS or clean published build acceptance.
