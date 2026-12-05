#ifndef GDE_DUCKDB_DUCKDB_DATABASE_H
#define GDE_DUCKDB_DUCKDB_DATABASE_H

#include "database.h"

#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/dictionary.hpp>

namespace godot {

class DuckDBDatabase : public RefCounted {
	GDCLASS(DuckDBDatabase, RefCounted);

	gde::duckdb_core::Database database;
	String last_error;

	Dictionary run(const String &sql, const Array &parameters, bool include_rows);
	Dictionary wrap_result(const gde::duckdb_core::Result &result);

protected:
	static void _bind_methods();

public:
	bool open(const String &path = String(), bool read_only = false);
	void close();
	bool is_open() const;
	String get_last_error() const;
	String get_library_version() const;
	Dictionary execute(const String &sql, const Array &parameters = Array());
	Dictionary query(const String &sql, const Array &parameters = Array());
	bool begin_transaction();
	bool commit();
	bool rollback();
};

} // namespace godot

#endif
