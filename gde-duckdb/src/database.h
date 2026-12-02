#ifndef GDE_DUCKDB_DATABASE_H
#define GDE_DUCKDB_DATABASE_H

#include <cstdint>
#include <memory>
#include <string>
#include <variant>
#include <vector>

namespace gde::duckdb_core {

using Bytes = std::vector<uint8_t>;
using Value = std::variant<std::monostate, bool, int64_t, double, std::string, Bytes>;
using Row = std::vector<Value>;

struct Result {
	std::string error;
	std::vector<std::string> columns;
	std::vector<std::string> column_types;
	std::vector<Row> rows;
	int64_t rows_changed = 0;

	bool ok() const { return error.empty(); }
};

class Database {
	struct OpenConnection;
	std::unique_ptr<OpenConnection> connection;

public:
	Database();
	~Database();
	Database(const Database &) = delete;
	Database &operator=(const Database &) = delete;

	bool open(const std::string &path, bool read_only, std::string &error);
	void close();
	bool is_open() const;
	Result run(const std::string &sql, const Row &parameters, bool include_rows);
	static const char *library_version();
};

} // namespace gde::duckdb_core

#endif
