# gde-glaze

Supported EGP runtime: the matching Godot 4.8 Mono editor and .NET 11 SDK on Windows x64 or Linux x86_64, using Vulkan and Forward+. GDScript is removed; use C# or native C++. Headless CPU fixtures use the dummy rendering method and driver. See the [workspace addon build contract](../README.md#configure-and-build).

GDExtension `gde_glaze` wrapping [Glaze](https://github.com/stephenberry/glaze) (JSON + compile-time reflection, header-only, C++23).

- `GlazeJSON` exposes `stringify`, `parse`, `parse_utf8`, `validate` and `get_last_error`. Length-aware `parse_utf8` accepts raw file bytes and detects malformed UTF-8 and embedded NUL bytes.
- `GlazeJSON` also exposes JSON Pointer and Glaze JMESPath selection, JSON Patch, Merge Patch, and encoding and decoding for SQLite JSONB.
- `GlazeBEVE` exposes `encode`, `decode`, `encode_packed`, `decode_packed` and `get_last_error`. Each call processes one document. The typed path preserves packed byte, Int32, Int64, Float32 and Float64 arrays.
- Managed wrappers live under `csharp/` and are installed with the addon. See the [API coverage ledger](API_COVERAGE.md) for native-only and conditional capabilities.
- The library headers are exposed to other C++ modules through the xmake vendor target `egp-vendor-glaze` and its qualified adapter include prefix (struct (de)serialization with `glz::write_json` / `glz::read_json`).

## Build

All compilation and headless CPU/import tests run on `dev-server`: Fedora WSL2 ext4 for Linux and native NTFS for Windows. From this PC, source `dev-env.sh` to dispatch xmake remotely. Physical Linux GPU checks use this PC; physical Windows GPU checks use `dev-laptop-win`, with the assigned guards and immutable matching artifacts. The examples below do not qualify an untested platform, mode or package.

```
xmake build -j32 egp-addon-glaze
```

The builder stages the platform library and generated `.gdextension` under `<install-prefix>/addons/gde_glaze/bin`; the default prefix is `.egp-data/build/xmake/<plat>/<arch>/<mode>/install/project`. It does not mutate the live game project. Use the matching Godot editor to import the project and register the native extension.

Run `xmake run egp-test-glaze` and `xmake run egp-test-glaze-formats` for the two offline native suites. The Godot fixtures are `res://tests/glaze/test_glaze_codec.tscn` and `res://tests/glaze/test_glaze_query.tscn`. The separate benchmark scene is `res://tests/glaze/benchmark_glaze.tscn`.

## Notes

- Godot integers retain the full signed 64-bit range. Exact unsigned values decoded above `long.MaxValue` fail Variant conversion. See the coverage ledger for Glaze's floating-point fallback.
- Dictionaries become JSON objects (keys via their string form), Arrays and packed/vector/rect types become arrays, any other Variant is written as its text form.
- Glaze's reflection is a C++ compile-time feature. Use `gde::glaze` for native typed struct serialization.
- Only the module sources compile as C++23; godot-cpp stays C++17.

Files: `glaze/` is the unmodified upstream clone (MIT), see `NOTICE.md`.
