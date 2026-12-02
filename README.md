# EGP GDExtension modules

The EGP workspace mounts this repository at `egp-gde/`, beside `egp-engine/` and `egp-project/`. From the workspace root, initialize the pinned source checkouts with `git submodule update --init --recursive egp-gde`. This includes EGP-CPP at `egp-gde/godot-cpp/` and the upstream libraries used by the modules.

## Naming

- Folder: `gde-<name>` (for example `gde-glaze`, `gde-box2d`).
- CMake project and library target: `gde-<name>`.
- Entry symbol: `gde_<name>_init`.
- Installed addon: `egp-project/addons/gde_<name>/`, manifest `bin/gde_<name>.gdextension`.

## Layout

```
gde-<name>/
├── CMakeLists.txt       uses ../cmake/gde.cmake; never configures godot-cpp itself
├── CMakePresets.json    inherits the shared presets for supported platforms
├── build_profile.json   engine classes used by the native extension
├── src/                 extension implementation and native registration
├── tests/               native tests and module-owned fixtures
├── csharp/              optional C# sources copied into the addon
├── doc_classes/         optional Godot class reference XML
├── NOTICE.md            upstream pins and attribution, where applicable
├── REFERENCES.md        implementation references, where applicable
└── <vendor>/            pinned upstream source with its licence intact
```

Managed modules use the same addon naming. `gde-boxln-compat` installs C# sources. `gde-friflo-ln-compat` builds a managed bridge from its `.csproj`. `gde-litenet` and `gde-friflo-ecs` install native and managed components.

## CMakeLists.txt

```cmake
cmake_minimum_required(VERSION 3.24)
project(gde-<name> LANGUAGES C CXX)

include(${CMAKE_CURRENT_LIST_DIR}/../cmake/gde.cmake)
gde_add_godot_cpp()              # binds the local godot-cpp and sets the MSVC runtime

# vendored library, linked statically into the extension
add_subdirectory(<vendor>)

gde_add_extension(<name>)        # target and library name match the addon manifest
target_sources(gde-<name> PRIVATE ...)          # only if sources live below src/
target_link_libraries(gde-<name> PRIVATE <vendor>::<vendor>)

gde_add_csharp(<name>)           # only if csharp/ exists
enable_testing()
gde_add_tests(<name> tests/test_<name>.cpp)
```

- Configure `gde_add_godot_cpp()` before adding vendor targets. Vendors linked into the addon must use the same MSVC runtime. `gde-opus` shows how to match it when the vendor has its own option.
- Create Godot types such as `String`, `Variant`, and `Array` after extension initialization. Static global constructors can call Godot too early and make the DLL fail to load with Windows error 1114.
- Use engine class names such as `OS` and `Texture2D` in `build_profile.json`. Generated bindings omit methods that mention an omitted class.

## Building

Run the Windows selectors from the workspace root with the matching EGP Mono editor and SDK built. The selectors configure Visual Studio, the Windows SDK, CMake, and Ninja for native modules. The module presets also define Linux and macOS configurations where supported by that module. Use each module's manifest and build notes for platform support. The Windows selector uses `clang-cl` for FastNoise2, and the DuckDB SDK package is Windows x64 MSVC.

```bat
egp-tools\build-gde.bat gde-box3d windows-debug
egp-tools\build-gdext.bat base debug
egp-tools\build-gdext.bat all release
egp-tools\build-gdext.bat friflo-ln-compat release
```

`base` installs the project-required addons and builds the Friflo bridge. `all` also installs Glaze, FastNoise2, GPUI, and DuckDB. To build the bridge directly, first install LiteNet and Friflo ECS in the same destination with the matching configuration.

## Build and install outputs

| Output | Workspace path |
| --- | --- |
| CMake build tree and native test binaries | `.egp-data/build/gdext/gde-<name>/<preset>/` |
| Linker and compiler PDBs and incremental link files for shared GDE targets | `symbols/` inside the native build tree |
| Native extension import libraries | `lib/` inside the native build tree |
| Managed build root used by the managed installers | `.egp-data/build/managed/gde-<name>/` with module and configuration-specific subpaths |
| Installed addon | `egp-project/addons/gde_<name>/` |

Set `EGP_GDE_BUILD_ROOT` to override `.egp-data/build` for the Windows selectors and `EGP_GDE_PROJECT_DIR` to choose the receiving Godot project. With CMake directly, use `-DGDE_PROJECT_DIR=<project>`. A custom `-B` uses its own managed output directory unless you set `-DGDE_MANAGED_BUILD_ROOT=<directory>`.

Stage the addon manifest, platform runtime libraries and their required dependencies, managed assemblies or C# sources used by the project, and any required assets, licences, and notices. Install-time `.props` and analyzers are inputs for the consuming project's C# build. The game export takes the runtime payload. Keep build intermediates, symbols, and test executables in their build trees.

## Engine and vendor caches

The first native configure uses the matching editor to create an engine-only API dump in `.egp-data/cache/godot-api/<editor-sha256>/`. Windows defaults to the EGP Mono editor. Set `EGP_GODOT_EDITOR_EXECUTABLE` to the matching editor path or pass `GODOTCPP_CUSTOM_API_FILE` with its existing engine-only dump.

Keep vendor revisions and licences in the module source. For downloads, use the module's pinned source or verified cache. FastNoise2 can reuse a clean FastSIMD checkout at `.egp-data/cache/fastsimd/<pinned-commit>/`. For offline DuckDB builds, pass `EGP_DUCKDB_ARCHIVE` with the pinned SDK archive. CMake verifies its SHA-256 before using it. Keep downloaded archives and generated evidence under `.egp-data/`.

## Shared C# helpers

`csharp/GdeObject.cs` is the base class for the C# wrappers. Godot generates no static C# bindings for GDExtension classes, so each wrapper owns a native object created through `ClassDB` and forwards typed calls to it. `gde_add_csharp(<name>)` copies it and the module's `csharp/*.cs` into the project.

`egp-tools\gen-csharp-bindings.bat` dumps the loaded project's extension API and runs `egp-tools\gde-csgen`. The generated wrappers use namespace `Gde.Generated` and land in `egp-project/addons/gde_shared/csharp/GdeGenerated.cs`. Regenerate the wrappers after changing the registered extension API, then rebuild the C# project.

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

Run native tests through CTest so their working files stay in the build tree.

```powershell
ctest --test-dir .egp-data/build/gdext/gde-box3d/windows-debug --output-on-failure
```

Godot validation scenes live in `egp-validation/project-overlay/`. Stage them on a disposable copy of the production project and pass its path to the runners.

```powershell
$validationProject = pwsh -File egp-tools/stage-validation-project.ps1
.\egp-tools\run-readiness.ps1 -ProjectPath $validationProject
.\egp-tools\run-test-matrix.ps1 -ProjectPath $validationProject
```

See `egp-validation/README.md` for the fixture index and the separate Signal Recovery smoke overlay.

GPUI requires a separately obtained `gpui-kit-cpp-dist` checkout under `gde-gpui/gpui-kit-cpp-dist`. The optional distribution is excluded from this repository pending redistribution review. Use the base build when it is absent.
