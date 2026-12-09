#nullable enable
using System;
using System.IO;
using System.Linq;
using Gde;
using Godot;

public partial class TestDuckDB : Node
{
    private int _passed, _failed;

    public override void _Ready()
    {
        if (!Check("the optional DuckDB ClassDB class is installed", DuckDBDatabase.IsAvailable))
        {
            Finish();
            return;
        }

        Run("in-memory values and errors", InMemory);
        Run("file persistence and ownership", () => Persistence());
        // Explicit source-mode coverage only: a packed res:// root is not writable.
        if (System.Environment.GetEnvironmentVariable("EGP_DUCKDB_TEST_UNPACKED_RES") == "1")
            Run("unpacked res:// persistence and ownership", () => Persistence(unpackedResource: true));
        Run("two-connection transactions", Transactions);
        Finish();
    }

    private void InMemory()
    {
        using var db = new DuckDBDatabase();
        Check("a new connection starts closed", !db.IsOpen);
        Check("the loaded library reports a version", !string.IsNullOrWhiteSpace(db.LibraryVersion));
        GD.Print($"[duckdb] native library {db.LibraryVersion}");
        ExpectError(db, db.Query("SELECT 1"), "closed connection rejects queries");
        Check("read-only in-memory open yields an explicit error",
            !db.Open(":memory:", readOnly: true) && !db.IsOpen && db.LastError.Length > 0);
        Require(db.Open() && db.IsOpen, $"opens a default in-memory connection ({db.LastError})");
        Check("opening an already open connection returns an explicit error", !db.Open() && db.LastError.Length > 0);

        Success(db.Execute("CREATE TABLE fixture (flag BOOLEAN, amount BIGINT, ratio DOUBLE, text VARCHAR, payload BLOB, missing BIGINT)"),
            "creates a typed table");
        const long amount = 9_007_199_254_740_993;
        const double ratio = 0.123456789012345;
        const string text = "雪と絵 'café' 🦆";
        byte[] bytes = { 0, 17, 128, 255, 0 };
        DuckDBResult inserted = Success(db.Execute("INSERT INTO fixture VALUES (?, ?, ?, ?, ?, ?)",
            true, amount, ratio, text, bytes, default), "binds all supported scalar parameter types");
        Check("INSERT reports an affected row and no result rows", inserted.RowsChanged == 1 && inserted.RowCount == 0);

        DuckDBResult result = Success(db.Query("SELECT flag, amount, ratio, text, payload, missing FROM fixture WHERE amount = ?", amount),
            "queries a row by a 64-bit prepared parameter");
        Require(result.RowCount == 1 && result.Columns.Count == 6, "materializes exactly one row and six columns");
        Check("column names match the query order", result.Columns.SequenceEqual(new[] { "flag", "amount", "ratio", "text", "payload", "missing" }));
        Check("column types reflect the SQL declaration", result.ColumnTypes.SequenceEqual(new[] { "BOOLEAN", "BIGINT", "DOUBLE", "VARCHAR", "BLOB", "BIGINT" }));
        Check("boolean, 64-bit integer and 64-bit float preserve Variant types and values",
            result[0, 0].VariantType == Variant.Type.Bool && result[0, 0].AsBool() &&
            result[0, 1].VariantType == Variant.Type.Int && result[0, 1].AsInt64() == amount &&
            result[0, 2].VariantType == Variant.Type.Float && result[0, 2].AsDouble() == ratio);
        Check("Unicode, binary data and SQL NULL round trip",
            result[0, 3].VariantType == Variant.Type.String && result[0, 3].AsString() == text &&
            result[0, 4].VariantType == Variant.Type.PackedByteArray && result[0, 4].AsByteArray().SequenceEqual(bytes) &&
            result[0, 5].VariantType == Variant.Type.Nil);

        DuckDBResult empty = Success(db.Query("SELECT amount FROM fixture WHERE FALSE"), "queries an empty result");
        Check("an empty result keeps its column metadata", empty.RowCount == 0 &&
            empty.Columns.SequenceEqual(new[] { "amount" }) && empty.ColumnTypes.SequenceEqual(new[] { "BIGINT" }));
        ExpectError(db, db.Query("SELECT CAST(? AS BIGINT)"), "missing parameter yields an explicit error");
        ExpectError(db, db.Query("SELECT CAST(? AS BIGINT)", 7, 8), "extra parameter yields an explicit error");
        ExpectError(db, db.Query("SELECT CAST(? AS BIGINT)", Vector2.One), "unsupported Variant parameter yields an explicit error");
        ExpectError(db, db.Query("SELECT [1, 2]"), "unsupported SQL result type yields an explicit error");
        ExpectError(db, db.Query("SELECT 18446744073709551615::UBIGINT"), "an unsigned result outside Int64 yields an explicit error");
        ExpectError(db, db.Query("SELEC 42"), "invalid SQL yields an explicit error");
        ExpectError(db, db.Execute("SELECT 1; SELECT 2"), "multiple statements yield an explicit error");
        Check("a valid statement still works after the errors", ReadLong(db, "SELECT COUNT(*) FROM fixture") == 1);

        db.Close();
        db.Close();
        Check("closing twice leaves the connection closed", !db.IsOpen);
        Check("the detached result remains readable after close", result[0, 3].AsString() == text &&
            result[0, 4].AsByteArray().SequenceEqual(bytes));
        Require(db.Open(":memory:"), $"reopens the wrapper as a fresh in-memory database ({db.LastError})");
        ExpectError(db, db.Query("SELECT * FROM fixture"), "a new in-memory database has no previous table");
        db.Dispose();
        bool disposed = false;
        try { db.Query("SELECT 1"); }
        catch (ObjectDisposedException) { disposed = true; }
        Check("querying a disposed wrapper raises ObjectDisposedException", disposed);
    }

    private void Persistence(bool unpackedResource = false)
    {
        string userRoot = $"user://duckdb-persistence-{Guid.NewGuid():N}/";
        string directory = ProjectSettings.GlobalizePath(userRoot);
        string invalidDirectory = Path.Combine(directory, "existing-directory-not-a-database");
        string resource = unpackedResource
            ? $"res://duckdb-persistence-{Guid.NewGuid():N}.duckdb"
            : userRoot + "persistent.duckdb";
        string absolute = ProjectSettings.GlobalizePath(resource);
        if (!Path.IsPathFullyQualified(directory) || !Path.IsPathFullyQualified(absolute))
            throw new InvalidOperationException("DuckDB persistence requires fully qualified writable filesystem paths");
        if (unpackedResource && !File.Exists(Path.Combine(ProjectSettings.GlobalizePath("res://"), "project.godot")))
            throw new InvalidOperationException("Explicit res:// coverage requires an unpacked source project");
        Directory.CreateDirectory(directory);
        try
        {
            Directory.CreateDirectory(invalidDirectory);
            DuckDBResult saved;
            using (var db = new DuckDBDatabase())
            {
                Check("an invalid filesystem path fails with an explicit error",
                    !db.Open(invalidDirectory) && !db.IsOpen && db.LastError.Length > 0);
                string scheme = unpackedResource ? "res:// (unpacked)" : "user://";
                Require(db.Open(resource), $"opens a database file through a {scheme} path ({db.LastError})");
                Require(db.BeginTransaction(), $"starts a persistent transaction ({db.LastError})");
                Success(db.Execute("CREATE TABLE durable_fixture (id BIGINT PRIMARY KEY, value VARCHAR)"), "creates a durable table");
                Success(db.Execute("INSERT INTO durable_fixture VALUES (?, ?)", 7, "persistent"), "inserts durable data");
                Require(db.Commit(), $"commits the persistent transaction ({db.LastError})");
                saved = Success(db.Query("SELECT value FROM durable_fixture"), "reads the committed value");
            }
            Check("disposal leaves the results readable", saved.RowCount == 1 && saved[0, 0].AsString() == "persistent");
            Check("a committed database file exists", File.Exists(absolute) && new FileInfo(absolute).Length > 0);

            using (var reader = new DuckDBDatabase())
            {
                Require(reader.Open(absolute, readOnly: true), $"reopens the file read-only using its absolute path ({reader.LastError})");
                Check("the reopened database reads the committed data", ReadLong(reader,
                    "SELECT id FROM durable_fixture WHERE value = 'persistent'") == 7);
                ExpectError(reader, reader.Execute("INSERT INTO durable_fixture VALUES (8, 'blocked')"),
                    "read-only connection reports attempted writes");
                Check("read-only rejection leaves the table unchanged", ReadLong(reader, "SELECT COUNT(*) FROM durable_fixture") == 1);
            }
            using (var file = new FileStream(absolute, FileMode.Open, System.IO.FileAccess.ReadWrite, FileShare.None))
            {
                Check("disposing the final connection releases the database file", file.Length > 0);
            }
        }
        finally
        {
            File.Delete(absolute + ".wal");
            File.Delete(absolute);
            if (Directory.Exists(invalidDirectory)) Directory.Delete(invalidDirectory);
            Directory.Delete(directory);
        }
    }

    private void Transactions()
    {
        string directory = ProjectSettings.GlobalizePath($"user://duckdb-conflict-{Guid.NewGuid():N}/");
        if (!Path.IsPathFullyQualified(directory))
            throw new InvalidOperationException("DuckDB transactions require a fully qualified writable filesystem path");
        string absolute = Path.Combine(directory, "conflict.duckdb");
        Directory.CreateDirectory(directory);
        try
        {
            using var writer = new DuckDBDatabase();
            using var peer = new DuckDBDatabase();
            Require(writer.Open(absolute), $"opens the first database connection ({writer.LastError})");
            Success(writer.Execute("CREATE TABLE txn_fixture (id BIGINT PRIMARY KEY, value BIGINT)"), "creates the transaction table");
            Success(writer.Execute("INSERT INTO txn_fixture VALUES (1, 10)"), "seeds committed data");
            Require(peer.Open(absolute), $"opens a second independent connection to the same file ({peer.LastError})");

            Require(writer.BeginTransaction() && peer.BeginTransaction(), "starts two overlapping transactions");
            Check("the peer observes the initial committed value", ReadLong(peer, "SELECT value FROM txn_fixture WHERE id = 1") == 10);
            Success(writer.Execute("UPDATE txn_fixture SET value = ? WHERE id = ?", 20, 1), "the first connection updates the row");
            Check("the first connection sees its own write", ReadLong(writer, "SELECT value FROM txn_fixture WHERE id = 1") == 20);
            Check("the peer cannot see uncommitted data", ReadLong(peer, "SELECT value FROM txn_fixture WHERE id = 1") == 10);
            DuckDBResult conflict = peer.Execute("UPDATE txn_fixture SET value = ? WHERE id = ?", 30, 1);
            ExpectError(peer, conflict, "a same-row overlapping update is rejected");
            Check("the second write reports a transaction conflict", conflict.Error.Contains("conflict", StringComparison.OrdinalIgnoreCase));
            Require(peer.Rollback(), $"rolls back the conflicting transaction ({peer.LastError})");
            Require(writer.Commit(), $"commits the winning transaction ({writer.LastError})");
            Check("the peer can read the committed winning value", ReadLong(peer, "SELECT value FROM txn_fixture WHERE id = 1") == 20);

            Require(writer.BeginTransaction(), $"begins another write transaction ({writer.LastError})");
            Success(writer.Execute("UPDATE txn_fixture SET value = 40 WHERE id = 1"), "updates a value before an explicit rollback");
            Require(writer.Rollback(), $"rolls back the uncommitted write ({writer.LastError})");
            Check("an explicit rollback leaves the winning value intact", ReadLong(peer, "SELECT value FROM txn_fixture WHERE id = 1") == 20);
            writer.Close();
            Check("closing one owner keeps the peer usable", peer.IsOpen && ReadLong(peer, "SELECT value FROM txn_fixture WHERE id = 1") == 20);
        }
        finally
        {
            File.Delete(absolute + ".wal");
            File.Delete(absolute);
            Directory.Delete(directory);
        }
    }

    private long ReadLong(DuckDBDatabase db, string sql)
    {
        DuckDBResult result = Success(db.Query(sql), "reads a scalar query");
        Require(result.RowCount == 1 && result.Columns.Count == 1, "scalar query returns one value");
        return result[0, 0].AsInt64();
    }

    private DuckDBResult Success(DuckDBResult result, string label)
    {
        Require(result.Ok && result.Error.Length == 0, $"{label} ({result.Error})");
        return result;
    }

    private void ExpectError(DuckDBDatabase db, DuckDBResult result, string label)
    {
        Check(label, !result.Ok && result.Error.Length > 0 && result.Error == db.LastError && result.RowCount == 0);
    }

    private void Run(string label, Action fixture)
    {
        try { fixture(); }
        catch (AssertionFailed) { }
        catch (Exception exception)
        {
            Check($"{label} completed without an exception ({exception})", false);
        }
    }

    private void Require(bool condition, string label)
    {
        if (!Check(label, condition)) throw new AssertionFailed();
    }

    private bool Check(string label, bool condition)
    {
        if (condition) _passed++;
        else _failed++;
        GD.Print($"[{(condition ? "PASS" : "FAIL")}] {label}");
        return condition;
    }

    private void Finish()
    {
        GD.Print($"[duckdb] {_passed}/{_passed + _failed} passed");
        GetTree().Quit(_failed == 0 ? 0 : 1);
    }

    private sealed class AssertionFailed : Exception;
}
