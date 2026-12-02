#include "database.h"

#include <duckdb.h>

#include <limits>
#include <type_traits>
#include <utility>

namespace gde::duckdb_core {
namespace {

template <typename T, void (*Destroy)(T *)>
struct Handle {
	T value{};
	Handle() = default;
	Handle(const Handle &) = delete;
	Handle &operator=(const Handle &) = delete;
	~Handle() { Destroy(&value); }
};

using Config = Handle<duckdb_config, duckdb_destroy_config>;
using Extracted = Handle<duckdb_extracted_statements, duckdb_destroy_extracted>;
using Prepared = Handle<duckdb_prepared_statement, duckdb_destroy_prepare>;
using QueryResult = Handle<duckdb_result, duckdb_destroy_result>;
using Chunk = Handle<duckdb_data_chunk, duckdb_destroy_data_chunk>;
using OwnedError = std::unique_ptr<char, decltype(&duckdb_free)>;

struct DiskCache : Handle<duckdb_instance_cache, duckdb_destroy_instance_cache> {
	DiskCache() { value = duckdb_create_instance_cache(); }
};

const char *message(const char *error, const char *fallback) {
	return error && *error ? error : fallback;
}

Result failure(std::string error) {
	Result result;
	result.error = std::move(error);
	return result;
}

duckdb_state bind_value(duckdb_prepared_statement statement, idx_t index, const Value &value) {
	return std::visit([&](const auto &item) -> duckdb_state {
		using T = std::decay_t<decltype(item)>;
		if constexpr (std::is_same_v<T, std::monostate>) {
			return duckdb_bind_null(statement, index);
		} else if constexpr (std::is_same_v<T, bool>) {
			return duckdb_bind_boolean(statement, index, item);
		} else if constexpr (std::is_same_v<T, int64_t>) {
			return duckdb_bind_int64(statement, index, item);
		} else if constexpr (std::is_same_v<T, double>) {
			return duckdb_bind_double(statement, index, item);
		} else if constexpr (std::is_same_v<T, std::string>) {
			return duckdb_bind_varchar_length(statement, index, item.data(), item.size());
		} else {
			const uint8_t empty = 0;
			const uint8_t *bytes = item.empty() ? &empty : item.data();
			return duckdb_bind_blob(statement, index, bytes, item.size());
		}
	}, value);
}

const char *type_name(duckdb_type type) {
	switch (type) {
		case DUCKDB_TYPE_BOOLEAN: return "BOOLEAN";
		case DUCKDB_TYPE_TINYINT: return "TINYINT";
		case DUCKDB_TYPE_SMALLINT: return "SMALLINT";
		case DUCKDB_TYPE_INTEGER: return "INTEGER";
		case DUCKDB_TYPE_BIGINT: return "BIGINT";
		case DUCKDB_TYPE_UTINYINT: return "UTINYINT";
		case DUCKDB_TYPE_USMALLINT: return "USMALLINT";
		case DUCKDB_TYPE_UINTEGER: return "UINTEGER";
		case DUCKDB_TYPE_UBIGINT: return "UBIGINT";
		case DUCKDB_TYPE_FLOAT: return "FLOAT";
		case DUCKDB_TYPE_DOUBLE: return "DOUBLE";
		case DUCKDB_TYPE_VARCHAR: return "VARCHAR";
		case DUCKDB_TYPE_BLOB: return "BLOB";
		case DUCKDB_TYPE_SQLNULL: return "NULL";
		default: return nullptr;
	}
}

template <typename T>
T read(const void *data, idx_t row) {
	return static_cast<const T *>(data)[row];
}

bool decode_cell(duckdb_type type, void *data, idx_t row, Value &value) {
	switch (type) {
		case DUCKDB_TYPE_BOOLEAN: value = read<bool>(data, row); return true;
		case DUCKDB_TYPE_TINYINT: value = int64_t(read<int8_t>(data, row)); return true;
		case DUCKDB_TYPE_SMALLINT: value = int64_t(read<int16_t>(data, row)); return true;
		case DUCKDB_TYPE_INTEGER: value = int64_t(read<int32_t>(data, row)); return true;
		case DUCKDB_TYPE_BIGINT: value = read<int64_t>(data, row); return true;
		case DUCKDB_TYPE_UTINYINT: value = int64_t(read<uint8_t>(data, row)); return true;
		case DUCKDB_TYPE_USMALLINT: value = int64_t(read<uint16_t>(data, row)); return true;
		case DUCKDB_TYPE_UINTEGER: value = int64_t(read<uint32_t>(data, row)); return true;
		case DUCKDB_TYPE_UBIGINT: {
			uint64_t number = read<uint64_t>(data, row);
			if (number > uint64_t(std::numeric_limits<int64_t>::max())) {
				return false;
			}
			value = int64_t(number);
			return true;
		}
		case DUCKDB_TYPE_FLOAT: value = double(read<float>(data, row)); return true;
		case DUCKDB_TYPE_DOUBLE: value = read<double>(data, row); return true;
		case DUCKDB_TYPE_VARCHAR:
		case DUCKDB_TYPE_BLOB: {
			auto &entry = static_cast<duckdb_string_t *>(data)[row];
			const char *bytes = duckdb_string_t_data(&entry);
			uint32_t size = duckdb_string_t_length(entry);
			if (type == DUCKDB_TYPE_VARCHAR) {
				value = std::string(bytes, size);
			} else {
				const auto *begin = reinterpret_cast<const uint8_t *>(bytes);
				value = Bytes(begin, begin + size);
			}
			return true;
		}
		default: return false;
	}
}

Result read_result(duckdb_result &native, bool include_rows) {
	Result result;
	result.rows_changed = static_cast<int64_t>(duckdb_rows_changed(&native));
	if (!include_rows || duckdb_result_return_type(native) != DUCKDB_RESULT_TYPE_QUERY_RESULT) {
		return result;
	}

	idx_t width = duckdb_column_count(&native);
	std::vector<duckdb_type> types;
	types.reserve(width);
	for (idx_t i = 0; i < width; i++) {
		std::string name = message(duckdb_column_name(&native, i), "");
		duckdb_type type = duckdb_column_type(&native, i);
		const char *type_label = type_name(type);
		if (!type_label) {
			return failure("Unsupported DuckDB type for column '" + name + "'. Cast it to a supported SQL type.");
		}
		types.push_back(type);
		result.columns.push_back(std::move(name));
		result.column_types.emplace_back(type_label);
	}

	for (;;) {
		Chunk chunk;
		chunk.value = duckdb_fetch_chunk(native);
		if (!chunk.value) {
			break;
		}
		idx_t height = duckdb_data_chunk_get_size(chunk.value);
		size_t offset = result.rows.size();
		result.rows.resize(offset + height, Row(width));
		for (idx_t column = 0; column < width; column++) {
			if (types[column] == DUCKDB_TYPE_SQLNULL) {
				continue;
			}
			duckdb_vector vector = duckdb_data_chunk_get_vector(chunk.value, column);
			uint64_t *validity = duckdb_vector_get_validity(vector);
			void *data = duckdb_vector_get_data(vector);
			for (idx_t row = 0; row < height; row++) {
				if (validity && !duckdb_validity_row_is_valid(validity, row)) {
					continue;
				}
				if (!decode_cell(types[column], data, row, result.rows[offset + row][column])) {
					return failure("Integer outside Godot's signed 64-bit range in column '" + result.columns[column] + "'.");
				}
			}
		}
	}
	const char *error = duckdb_result_error(&native);
	return error && *error ? failure(error) : std::move(result);
}

} // namespace

struct Database::OpenConnection {
	Handle<duckdb_database, duckdb_close> database;
	Handle<duckdb_connection, duckdb_disconnect> connection;
};

Database::Database() = default;
Database::~Database() = default;

bool Database::open(const std::string &path, bool read_only, std::string &error) {
	error.clear();
	if (connection) {
		error = "Database is already open.";
		return false;
	}
	bool memory = path.empty() || path == ":memory:";
	if (path.find('\0') != std::string::npos || (memory && read_only)) {
		error = "Invalid database path or read-only in-memory database.";
		return false;
	}
	Config config;
	if (duckdb_create_config(&config.value) != DuckDBSuccess ||
			duckdb_set_config(config.value, "enable_external_access", "false") != DuckDBSuccess ||
			(read_only && duckdb_set_config(config.value, "access_mode", "READ_ONLY") != DuckDBSuccess)) {
		error = "Could not configure DuckDB.";
		return false;
	}
	auto opened = std::make_unique<OpenConnection>();
	char *raw_error = nullptr;
	duckdb_state state;
	if (memory) {
		state = duckdb_open_ext(nullptr, &opened->database.value, config.value, &raw_error);
	} else {
		static DiskCache cache;
		if (!cache.value) {
			error = "Could not initialize the DuckDB instance cache.";
			return false;
		}
		state = duckdb_get_or_create_from_cache(cache.value, path.c_str(), &opened->database.value, config.value, &raw_error);
	}
	OwnedError owned_error(raw_error, duckdb_free);
	if (state != DuckDBSuccess) {
		error = message(owned_error.get(), "Could not open DuckDB.");
		return false;
	}
	if (duckdb_connect(opened->database.value, &opened->connection.value) != DuckDBSuccess) {
		error = "Could not create a DuckDB connection.";
		return false;
	}
	connection = std::move(opened);
	return true;
}

void Database::close() {
	connection.reset();
}

bool Database::is_open() const {
	return bool(connection);
}

Result Database::run(const std::string &sql, const Row &parameters, bool include_rows) {
	if (!connection) {
		return failure("Database is closed.");
	}
	if (sql.find('\0') != std::string::npos) {
		return failure("SQL contains a NUL character.");
	}
	duckdb_connection raw = connection->connection.value;
	Extracted statements;
	idx_t count = duckdb_extract_statements(raw, sql.c_str(), &statements.value);
	if (count != 1) {
		return failure(count == 0
						? message(duckdb_extract_statements_error(statements.value), "Exactly one SQL statement is required.")
						: "Exactly one SQL statement is required.");
	}
	Prepared prepared;
	if (duckdb_prepare_extracted_statement(raw, statements.value, 0, &prepared.value) != DuckDBSuccess) {
		return failure(message(duckdb_prepare_error(prepared.value), "Could not prepare statement."));
	}
	if (duckdb_nparams(prepared.value) != parameters.size()) {
		return failure("Parameter count does not match the prepared statement.");
	}
	for (size_t i = 0; i < parameters.size(); i++) {
		if (bind_value(prepared.value, i + 1, parameters[i]) != DuckDBSuccess) {
			return failure("Could not bind parameter " + std::to_string(i + 1) + ".");
		}
	}
	QueryResult result;
	if (duckdb_execute_prepared(prepared.value, &result.value) != DuckDBSuccess) {
		return failure(message(duckdb_result_error(&result.value), "Could not execute statement."));
	}
	return read_result(result.value, include_rows);
}

const char *Database::library_version() {
	return duckdb_library_version();
}

} // namespace gde::duckdb_core
