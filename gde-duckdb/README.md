# DuckDB for Enhanced Godot Project

This optional Windows x64 GDExtension embeds DuckDB through its C interface. It uses the official shared library from [DuckDB v2.0.1](https://github.com/duckdb/duckdb/releases/tag/v2.0.1), pinned to [commit 8d78114](https://github.com/duckdb/duckdb/commit/8d78114e90a53823803660bf821f6073ac87da8c) and verified by SHA-256 during CMake configuration. The [MIT license](licenses/DuckDB.txt) ships with the addon.

## Build and test

Select `duckdb` in the EGP GDE builder or configure the module with the shared `windows-debug` or `windows-release` preset. The selector accepts the `EGP_DUCKDB_ARCHIVE` environment variable for an offline build. When invoking CMake directly, set `-DEGP_DUCKDB_ARCHIVE=<absolute archive path>` instead. Both paths use the same checksum verification.

The addon uses `addons/gde_duckdb/bin/gde_duckdb.gdextension`. Keep the native extension and `duckdb.dll` together under `bin/windows`. Both build configurations use the same upstream `duckdb.dll`. Run CTest against the preset build directory for the native checks. The [standalone Godot fixture](tests/godot/README.md) exercises the managed boundary.

For a separate project on the matching EGP editor and SDK, copy the complete `egp-project/addons/gde_duckdb` directory into its `addons` directory. Copy `egp-project/addons/gde_shared/csharp/GdeObject.cs` to the same relative addon path if the target project does not already have the matching shared wrapper base. Then run a headless editor import. Keep both configuration builds when preparing a project that will export Release. The addon directory includes the C# wrapper and the upstream license.

## Database API

`DuckDBDatabase` owns one connection. Call `open()` or `open(":memory:")` for a private in-memory database. For disk databases, pass an absolute path, a writable `user://` path, or an unpacked `res://` path. Pass `true` as the second argument to open an existing disk database read-only. Live opens of the same file share an instance within the process and each use their own connection. Use the same access mode on simultaneous opens of a file.

Use `execute(sql, parameters)` for commands and `query(sql, parameters)` for materialized rows. Each accepts one SQL statement and binds positional parameters separately. The result returns `ok`, `error`, `columns`, `column_types`, `rows`, and `rows_changed`. Column names and uppercase SQL types follow the query order. Rows are arrays in that same order. Results own their values and survive closing the connection.

Parameters accept nil, Boolean, signed 64-bit integer, double, String, and PackedByteArray. Results map compatible SQL integers to signed 64-bit integers, FLOAT and DOUBLE to double, BOOLEAN to Boolean, VARCHAR to String, BLOB to PackedByteArray, and SQL NULL to nil. Cast other result types explicitly in SQL. Select `encode(column)` when SQL text can contain NUL and the original bytes are needed.

Use `begin_transaction()`, `commit()`, and `rollback()` on the owning object and inspect `get_last_error()` if a call fails. Closing or releasing the object ends its connection and rolls back uncommitted work. Serialize calls on each object. External access is disabled when opening the instance. Keep SQL text application-controlled and pass data as prepared parameters.
