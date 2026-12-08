# DuckDB Godot fixture

This standalone C# project exercises the installed `gde-duckdb` addon with the matching EGP editor and SDK. It uses transient databases and has no dependency on another project's data. The two-connection case keeps two transactions open, checks snapshot isolation, and verifies that an overlapping update to the same row returns a conflict. [DuckDB concurrency documentation](https://duckdb.org/docs/current/connect/concurrency)

## Run in an isolated project

Run these commands from the assigned native Windows NTFS workspace on dev-server in its x64 developer shell. Use the matching EGP 4.8 Mono editor, .NET 11 SDK/runtime and qualified Godot package feed. The fixture targets net11.0; the active baseline is SDK 11.0.100/runtime 11.0.0. All compilation, import and headless database execution stays on dev-server. Visible runs use Vulkan and Forward+; CPU fixture invocations use `--headless --rendering-method dummy --rendering-driver dummy`.

Configure the workspace with `xmake f -p windows -a x64 -m debug --egp_graphics=vulkan --egp_install_prefix=<absolute-workspace>/.egp-data/tests/duckdb-fixture`, then build `xmake build -j32 egp-addon-duckdb`. The adapter requires the exact pinned cached Windows SDK and fails when it is absent; no CMake selector or dependency download is used. Keep the matching SDK package source and copy the authored fixture into that isolated project before a managed consumer build.

The native database-only fixture is `xmake build -j32 egp-duckdb-check`. Godot fixture/import acceptance is a separate, exact-candidate Windows gate; a native fixture pass or this recipe does not establish it. Editor debugger/IDE startup can open listeners. Do not run it on the laptop as a purported socket-free check.

The completion marker is `[duckdb] N/N passed`. A failed assertion or a missing addon exits with code 1. The fixture covers typed parameters and results, explicit input and SQL errors, file persistence, read-only writes, detached result lifetime, and database and transaction ownership.
