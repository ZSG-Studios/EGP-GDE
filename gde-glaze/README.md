# gde-glaze

GDExtension `gde_glaze` wrapping [Glaze](https://github.com/stephenberry/glaze) (JSON + compile-time reflection, header-only, C++23).

- `GlazeJSON` exposes `stringify`, `parse`, `parse_utf8`, `validate` and `get_last_error`. Length-aware `parse_utf8` accepts raw file bytes and detects malformed UTF-8 and embedded NUL bytes.
- `GlazeJSON` also exposes JSON Pointer and Glaze JMESPath selection, JSON Patch, Merge Patch, and encoding and decoding for SQLite JSONB.
- `GlazeBEVE` exposes `encode`, `decode`, `encode_packed`, `decode_packed` and `get_last_error`. Each call processes one document. The typed path preserves packed byte, Int32, Int64, Float32 and Float64 arrays.
- Managed wrappers live under `csharp/` and are installed with the addon. See the [API coverage ledger](API_COVERAGE.md) for native-only and conditional capabilities.
- The library headers are exposed to other C++ modules through the CMake target `gde::glaze` (struct (de)serialization with `glz::write_json` / `glz::read_json`).

## Build

```
egp-tools\build-gdext.bat glaze debug      (or: release)
```

The builder installs the DLL and generated `.gdextension` under `egp-project/addons/gde_glaze/bin`. Use the matching Godot editor to import the project and register the native extension.

Run `ctest --test-dir <module-build-dir> --output-on-failure` to exercise the two native suites. The Godot fixtures are `res://tests/glaze/test_glaze_codec.tscn` and `res://tests/glaze/test_glaze_query.tscn`. The separate benchmark scene is `res://tests/glaze/benchmark_glaze.tscn`.

## Notes

- Godot integers retain the full signed 64-bit range. Exact unsigned values decoded above `long.MaxValue` fail Variant conversion. See the coverage ledger for Glaze's floating-point fallback.
- Dictionary keys are encoded as strings. Arrays, packed arrays, and supported vectors and rectangles use array representations. Color retains its text representation. Unsupported Variant types set the codec error. The handwritten C# serializers throw FormatException.
- Glaze's reflection is a C++ compile-time feature. Use `gde::glaze` for native typed struct serialization.
- Only the module sources compile as C++23; godot-cpp stays C++17.

Files: `glaze/` is the unmodified upstream clone (MIT), see `NOTICE.md`.
