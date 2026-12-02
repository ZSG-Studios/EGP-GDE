# DuckDB Godot fixture

This standalone C# project exercises the installed `gde-duckdb` addon with the matching EGP editor and SDK. It uses transient databases and has no dependency on another project's data. The two-connection case keeps two transactions open, checks snapshot isolation, and verifies that an overlapping update to the same row returns a conflict. [DuckDB concurrency documentation](https://duckdb.org/docs/current/connect/concurrency)

## Run in an isolated project

Run these commands from the workspace root in the x64 developer shell used for EGP builds. Use the normal EGP Windows SDK and .NET setup.

```powershell
$root = (Get-Location).Path
$module = Join-Path $root 'egp-gde/gde-duckdb'
$project = Join-Path $root '.egp-data/tests/duckdb-fixture'
$build = Join-Path $root '.egp-data/build/validation/duckdb-fixture'
$sdk = (Join-Path $root 'egp-engine/bin/GodotNuGetPackages').Replace('\', '/')
$editor = Join-Path $root 'egp-engine/bin/godot.windows.editor.x86_64.mono.console.exe'
New-Item -ItemType Directory -Path $project -Force | Out-Null
Copy-Item "$module/tests/godot/*" -Destination $project -Force
@"
<configuration>
  <packageSources>
    <clear />
    <add key="EGP SDK" value="$sdk" />
  </packageSources>
</configuration>
"@ | Set-Content -LiteralPath "$project/NuGet.Config"
cmake --preset windows-debug -S $module -B $build "-DGDE_PROJECT_DIR=$project"
cmake --build $build
dotnet build "$project/DuckDBFixture.csproj" --no-incremental
& $editor --headless --path $project --import
& $editor --headless --path $project res://test_duckdb.tscn
```

The CMake configure step installs the typed wrapper into the scratch addon. The native build installs the extension, its manifest, and the adjacent DuckDB runtime. For offline CMake configuration, pass the checksum-pinned archive through `-DEGP_DUCKDB_ARCHIVE=<absolute path>`.

The completion marker is `[duckdb] N/N passed`. A failed assertion or a missing addon exits with code 1. The fixture covers typed parameters and results, explicit input and SQL errors, file persistence, read-only writes, detached result lifetime, and database and transaction ownership.
