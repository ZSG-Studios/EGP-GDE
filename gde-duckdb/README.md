# DuckDB for Enhanced Godot Project

The supported EGP renderer is Vulkan with Forward+ on Windows and Linux; this optional addon remains Windows x64 only because of its pinned vendor SDK. Use the matching EGP 4.8 Mono/.NET 11 cohort. Headless database checks use the dummy method/driver, not a renderer acceptance test.

This optional Windows x64 GDExtension embeds DuckDB through its C interface. It uses the official shared library from [DuckDB v2.0.1](https://github.com/duckdb/duckdb/releases/tag/v2.0.1), pinned to [commit 8d78114](https://github.com/duckdb/duckdb/commit/8d78114e90a53823803660bf821f6073ac87da8c) and verified by SHA-256 by the vendor xmake dependency adapter. The [MIT license](licenses/DuckDB.txt) ships with the addon.

## Build and test

All compilation and headless CPU/import tests run on `dev-server`: Fedora WSL2 ext4 for Linux and native NTFS for Windows. From this PC, source `dev-env.sh` to dispatch xmake remotely. Physical Linux GPU checks use this PC; physical Windows GPU checks use `dev-laptop-win`, with the assigned guards and immutable matching artifacts. The examples below do not qualify an untested platform, mode or package. DuckDB compilation and headless database execution use the Windows lane only.

From the integration workspace root configure `xmake f -p windows -a x64 -m debug --egp_graphics=vulkan`, then build `xmake build -j32 egp-addon-duckdb`. The dependency adapter consumes the exact checksum-qualified cached SDK; a missing cache fails without downloading. See `egp-tools/xmake/dependencies/inventory.json` for its pinned archive path/hash. The standalone fixture target is `egp-duckdb-check`; Linux is unsupported.

The addon uses `addons/gde_duckdb/bin/gde_duckdb.gdextension`. Keep the native extension and `duckdb.dll` together under `bin/windows`. Both build configurations use the same upstream `duckdb.dll`. Run `xmake build -j32 egp-duckdb-check` for the native checks; first-party CTest/preset entrypoints are retired. The [standalone Godot fixture](tests/godot/README.md) exercises the managed boundary.

## Database API

`DuckDBDatabase` owns one connection. Call `open()` or `open(":memory:")` for a private in-memory database. For disk databases, pass an absolute path, a writable `user://` path, or an unpacked `res://` path. Pass `true` as the second argument to open an existing disk database read-only. Live opens of the same file share an instance within the process and each use their own connection. Use the same access mode on simultaneous opens of a file.

Use `execute(sql, parameters)` for commands and `query(sql, parameters)` for materialized rows. Each accepts one SQL statement and binds positional parameters separately. The result returns `ok`, `error`, `columns`, `column_types`, `rows`, and `rows_changed`. Column names and uppercase SQL types follow the query order. Rows are arrays in that same order. Results own their values and survive closing the connection.

Parameters accept nil, Boolean, signed 64-bit integer, double, String, and PackedByteArray. Results map compatible SQL integers to signed 64-bit integers, FLOAT and DOUBLE to double, BOOLEAN to Boolean, VARCHAR to String, BLOB to PackedByteArray, and SQL NULL to nil. Cast other result types explicitly in SQL. Select `encode(column)` when SQL text can contain NUL and the original bytes are needed.

Use `begin_transaction()`, `commit()`, and `rollback()` on the owning object and inspect `get_last_error()` if a call fails. Closing or releasing the object ends its connection and rolls back uncommitted work. Serialize calls on each object. External access is disabled when opening the instance. Keep SQL text application-controlled and pass data as prepared parameters.
