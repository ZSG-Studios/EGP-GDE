#include "database.h"

#include <chrono>
#include <filesystem>
#include <iostream>
#include <limits>

using namespace gde::duckdb_core;

namespace {

int assertions = 0;
int failures = 0;

void check(const char *label, bool condition, const std::string &error = {}) {
	assertions++;
	if (condition) {
		return;
	}
	failures++;
	std::cerr << "FAIL: " << label << " " << error << '\n';
}

bool execute(Database &db, const std::string &sql, const Row &parameters = {}) {
	Result result = db.run(sql, parameters, false);
	check(sql.c_str(), result.ok() && result.rows.empty() && result.columns.empty(), result.error);
	return result.ok();
}

void expect_rows(Database &db, const std::string &sql, const std::vector<Row> &rows) {
	Result result = db.run(sql, {}, true);
	check(sql.c_str(), result.ok() && result.rows == rows, result.error);
}

void memory_test() {
	Database db;
	std::string error;
	check("new database is closed", !db.is_open());
	check("closed database reports error", !db.run("SELECT 1", {}, true).ok());
	check("cannot open read-only in memory", !db.open(":memory:", true, error) && !error.empty());
	if (!db.open("", false, error)) {
		check("open in memory", false, error);
		return;
	}
	check("open clears its error", error.empty() && db.is_open());
	check("runtime is the pinned release", std::string(Database::library_version()) == "v2.0.1");
	check("reject double open, preserving original", !db.open("", false, error) && db.is_open());
	if (!execute(db, "CREATE TABLE typed (active BOOLEAN, id BIGINT, amount DOUBLE, name VARCHAR, data BLOB, marker VARCHAR)")) {
		return;
	}

	const Row values = { true, std::numeric_limits<int64_t>::max(), 3.125,
		std::string("duck '\xE9\x9B\xAA'; -"), Bytes{ 0, 255, 0, 11 }, std::monostate{} };
	Result inserted = db.run("INSERT INTO typed VALUES (?, ?, ?, ?, ?, ?)", values, false);
	check("prepared insert reports one row changed", inserted.ok() && inserted.rows_changed == 1, inserted.error);
	Result selected = db.run("SELECT * FROM typed", {}, true);
	check("scalar values and SQL NULL round-trip", selected.ok() && selected.rows == std::vector<Row>{ values }, selected.error);
	check("column metadata is ordered and typed", selected.columns == std::vector<std::string>{ "active", "id", "amount", "name", "data", "marker" } &&
			selected.column_types == std::vector<std::string>{ "BOOLEAN", "BIGINT", "DOUBLE", "VARCHAR", "BLOB", "VARCHAR" });
	Result empty = db.run("SELECT id AS x, id AS x FROM typed WHERE FALSE", {}, true);
	check("empty result preserves duplicate column names and metadata", empty.ok() && empty.rows.empty() &&
			empty.columns == std::vector<std::string>{ "x", "x" } && empty.column_types.size() == 2, empty.error);
	Result bound = db.run("SELECT ?::VARCHAR, ?::BLOB, ?::VARCHAR", { std::string("a\0b", 3), Bytes{}, std::string{} }, true);
	check("text length, embedded NUL and empty blob round-trip",
			bound.ok() && bound.rows == std::vector<Row>{ { std::string("a\0b", 3), Bytes{}, std::string{} } }, bound.error);
	expect_rows(db, "SELECT NULL AS nothing", { { std::monostate{} } });
	expect_rows(db, "SELECT 1::TINYINT, -2::SMALLINT, 3::INTEGER, 4::UTINYINT, 5::USMALLINT, 6::UINTEGER, 7::UBIGINT, 1.5::FLOAT",
			{ { int64_t(1), int64_t(-2), int64_t(3), int64_t(4), int64_t(5), int64_t(6), int64_t(7), 1.5 } });
	check("unsigned integer overflow is reported", !db.run("SELECT 18446744073709551615::UBIGINT", {}, true).ok());
	check("unsupported type requires an explicit cast", !db.run("SELECT DATE '2026-12-02'", {}, true).ok());
	expect_rows(db, "SELECT CAST(DATE '2026-12-02' AS VARCHAR)", { { std::string("2026-12-02") } });
	check("reject extra parameters", !db.run("SELECT 1", { true }, true).ok());
	check("reject missing parameters", !db.run("SELECT ?", {}, true).ok());
	check("reject empty SQL", !db.run("  -- comment only", {}, true).ok());
	check("reject malformed SQL", !db.run("SELECT FROM", {}, true).ok());
	check("reject NUL in SQL", !db.run(std::string("SELECT 1\0SELECT 2", 17), {}, true).ok());
	check("reject multiple statements before any execute",
			!db.run("DELETE FROM typed; SELECT 1", {}, false).ok());
	expect_rows(db, "SELECT count(*) FROM typed", { { int64_t(1) } });
	expect_rows(db, "SELECT current_setting('enable_external_access')", { { false } });
	check("SQL cannot reenable external access", !db.run("SET enable_external_access = true", {}, false).ok());

	Result chunks = db.run("SELECT i, i * 2 AS doubled FROM range(0, 5000) tbl(i) ORDER BY i", {}, true);
	check("all chunks materialize in row order", chunks.ok() && chunks.rows.size() == 5000 &&
			chunks.rows.front() == Row{ int64_t(0), int64_t(0) } &&
			chunks.rows.back() == Row{ int64_t(4999), int64_t(9998) }, chunks.error);
	execute(db, "BEGIN TRANSACTION");
	execute(db, "DELETE FROM typed");
	expect_rows(db, "SELECT count(*) FROM typed", { { int64_t(0) } });
	execute(db, "ROLLBACK");
	expect_rows(db, "SELECT count(*) FROM typed", { { int64_t(1) } });
	execute(db, "BEGIN TRANSACTION");
	execute(db, "DELETE FROM typed");
	execute(db, "COMMIT");
	expect_rows(db, "SELECT count(*) FROM typed", { { int64_t(0) } });

	Database fresh;
	check("second in-memory connection opens", fresh.open(":memory:", false, error), error);
	check("an in-memory database is private to its object", !fresh.run("SELECT * FROM typed", {}, true).ok());
	db.close();
	db.close();
	check("close is idempotent", !db.is_open());
	check("a closed object can reopen", db.open("", false, error), error);
}

void disk_test(const std::filesystem::path &path) {
	Database writer;
	Database peer;
	std::string error;
	const std::string file = path.u8string();
	if (!writer.open(file, false, error)) {
		check("open file database", false, error);
		return;
	}
	if (!execute(writer, "CREATE TABLE items (id INTEGER, value VARCHAR)") ||
			!execute(writer, "INSERT INTO items VALUES (1, 'committed')")) {
		return;
	}
	if (!peer.open(file, false, error)) {
		check("second same-file connection opens", false, error);
		return;
	}
	execute(writer, "BEGIN TRANSACTION");
	execute(writer, "UPDATE items SET value = 'pending' WHERE id = 1");
	expect_rows(peer, "SELECT value FROM items", { { std::string("committed") } });
	Result conflict = peer.run("UPDATE items SET value = 'competing' WHERE id = 1", {}, false);
	check("same-file concurrent writers detect a transaction conflict", !conflict.ok() &&
			(conflict.error.find("onflict") != std::string::npos), conflict.error);
	execute(writer, "COMMIT");
	expect_rows(peer, "SELECT value FROM items", { { std::string("pending") } });
	writer.close();
	expect_rows(peer, "SELECT value FROM items", { { std::string("pending") } });
	execute(peer, "BEGIN TRANSACTION");
	execute(peer, "UPDATE items SET value = 'discarded' WHERE id = 1");
	peer.close();
	check("open persisted database read-only", writer.open(file, true, error), error);
	expect_rows(writer, "SELECT value FROM items", { { std::string("pending") } });
	check("read-only database rejects writes", !writer.run("DELETE FROM items", {}, false).ok());
	writer.close();
	check("open failure reports an error and leaves object closed",
			!writer.open((path / "missing" / "data.db").u8string(), true, error) && !error.empty() && !writer.is_open());
}

} // namespace

int main() {
	memory_test();
	const auto now = std::chrono::steady_clock::now().time_since_epoch().count();
	std::filesystem::path path = std::filesystem::current_path() / ("duckdb-test-" + std::to_string(now) + ".db");
	disk_test(path);
	std::error_code cleanup_error;
	bool removed = std::filesystem::remove(path, cleanup_error);
	check("database file is released after close", removed && !cleanup_error, cleanup_error.message());
	std::filesystem::remove(path.u8string() + ".wal", cleanup_error);
	std::cout << "DuckDB native checks: " << (assertions - failures) << "/" << assertions << " passed\n";
	return failures ? 1 : 0;
}
