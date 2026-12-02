#nullable enable
using System;
using System.Collections.Generic;
using Godot;
using Godot.Collections;
using VariantArray = Godot.Collections.Array;

namespace Gde;

/// <summary>Owns a connection to the optional DuckDB GDExtension.</summary>
public sealed class DuckDBDatabase : GdeObject
{
    private const string ClassName = "DuckDBDatabase";

    public DuckDBDatabase() : base(CreateNative()) { }

    public static bool IsAvailable => ClassDB.ClassExists(ClassName) && ClassDB.CanInstantiate(ClassName);
    public bool IsOpen => Invoke("is_open").AsBool();
    public string LastError => Invoke("get_last_error").AsString();
    public string LibraryVersion => Invoke("get_library_version").AsString();

    /// <summary>Opens an in-memory database by default, or a database file at the supplied path.</summary>
    public bool Open(string path = "", bool readOnly = false) => Invoke("open", path, readOnly).AsBool();

    public void Close() => Invoke("close").Dispose();
    public bool BeginTransaction() => Invoke("begin_transaction").AsBool();
    public bool Commit() => Invoke("commit").AsBool();
    public bool Rollback() => Invoke("rollback").AsBool();

    /// <summary>Runs one statement with positional parameters and returns status and affected row count.</summary>
    public DuckDBResult Execute(string sql, params Variant[] parameters) => Run("execute", sql, parameters);

    /// <summary>Runs one statement with positional parameters and materializes its result.</summary>
    public DuckDBResult Query(string sql, params Variant[] parameters) => Run("query", sql, parameters);

    private DuckDBResult Run(string method, string sql, Variant[] parameters)
    {
        ArgumentNullException.ThrowIfNull(parameters);
        using var arguments = new VariantArray(parameters);
        using Variant result = Invoke(method, sql, arguments);
        using Dictionary fields = result.AsGodotDictionary();
        return new DuckDBResult(fields);
    }

    private Variant Invoke(string method, params Variant[] arguments)
    {
        ObjectDisposedException.ThrowIf(IsDisposed, this);
        return Call(method, arguments);
    }

    private static GodotObject CreateNative()
    {
        if (!IsAvailable)
        {
            throw new InvalidOperationException("DuckDBDatabase is unavailable. Install the gde-duckdb addon.");
        }
        // The Variant owns an additional native reference. Release it while the managed wrapper still owns its reference.
        using Variant instance = ClassDB.Instantiate(ClassName);
        return instance.As<GodotObject>() ?? throw new InvalidOperationException("Could not instantiate DuckDBDatabase.");
    }
}

/// <summary>Materialized DuckDB fields and rows, independent of the originating connection.</summary>
public sealed class DuckDBResult
{
    private readonly VariantArray _rows;

    internal DuckDBResult(Dictionary fields)
    {
        Ok = fields["ok"].AsBool();
        Error = fields["error"].AsString();
        Columns = ReadStrings(fields["columns"]);
        ColumnTypes = ReadStrings(fields["column_types"]);
        RowsChanged = fields["rows_changed"].AsInt64();
        _rows = fields["rows"].AsGodotArray();
    }

    public bool Ok { get; }
    public string Error { get; }
    public IReadOnlyList<string> Columns { get; }
    public IReadOnlyList<string> ColumnTypes { get; }
    public long RowsChanged { get; }
    public int RowCount => _rows.Count;

    public Variant this[int row, int column]
    {
        get
        {
            using VariantArray values = _rows[row].AsGodotArray();
            return values[column];
        }
    }

    private static string[] ReadStrings(Variant data)
    {
        using VariantArray values = data.AsGodotArray();
        var strings = new string[values.Count];
        for (int i = 0; i < strings.Length; i++)
            strings[i] = values[i].AsString();
        return strings;
    }
}
