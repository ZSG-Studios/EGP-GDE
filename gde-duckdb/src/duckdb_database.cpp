#include "duckdb_database.h"

#include <godot_cpp/classes/project_settings.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/packed_byte_array.hpp>

#include <algorithm>
#include <filesystem>
#include <type_traits>

namespace godot {
namespace {

using namespace gde::duckdb_core;

std::string from_godot(const String &value) {
	CharString bytes = value.utf8();
	return std::string(bytes.get_data(), bytes.length());
}

String to_godot(const std::string &value) {
	if (value.compare(0, 3, "\xEF\xBB\xBF") == 0) {
		const std::string prefixed = " " + value;
		return String::utf8(prefixed.data(), prefixed.size()).substr(1);
	}
	return String::utf8(value.data(), value.size());
}

bool convert_parameter(const Variant &parameter, Value &value) {
	switch (parameter.get_type()) {
		case Variant::NIL: value = std::monostate{}; return true;
		case Variant::BOOL: value = bool(parameter); return true;
		case Variant::INT: value = int64_t(parameter); return true;
		case Variant::FLOAT: value = double(parameter); return true;
		case Variant::STRING: value = from_godot(String(parameter)); return true;
		case Variant::PACKED_BYTE_ARRAY: {
			PackedByteArray bytes = parameter;
			value = bytes.is_empty() ? Bytes{} : Bytes(bytes.ptr(), bytes.ptr() + bytes.size());
			return true;
		}
		default: return false;
	}
}

Variant convert_cell(const Value &value) {
	return std::visit([](const auto &item) -> Variant {
		using T = std::decay_t<decltype(item)>;
		if constexpr (std::is_same_v<T, std::monostate>) {
			return Variant();
		} else if constexpr (std::is_same_v<T, std::string>) {
			return to_godot(item);
		} else if constexpr (std::is_same_v<T, Bytes>) {
			PackedByteArray bytes;
			if (!item.empty()) {
				bytes.resize(item.size());
				std::copy(item.begin(), item.end(), bytes.ptrw());
			}
			return bytes;
		} else {
			return item;
		}
	}, value);
}

} // namespace

void DuckDBDatabase::_bind_methods() {
	ClassDB::bind_method(D_METHOD("open", "path", "read_only"), &DuckDBDatabase::open, DEFVAL(String()), DEFVAL(false));
	ClassDB::bind_method(D_METHOD("close"), &DuckDBDatabase::close);
	ClassDB::bind_method(D_METHOD("is_open"), &DuckDBDatabase::is_open);
	ClassDB::bind_method(D_METHOD("get_last_error"), &DuckDBDatabase::get_last_error);
	ClassDB::bind_method(D_METHOD("get_library_version"), &DuckDBDatabase::get_library_version);
	ClassDB::bind_method(D_METHOD("execute", "sql", "parameters"), &DuckDBDatabase::execute, DEFVAL(Array()));
	ClassDB::bind_method(D_METHOD("query", "sql", "parameters"), &DuckDBDatabase::query, DEFVAL(Array()));
	ClassDB::bind_method(D_METHOD("begin_transaction"), &DuckDBDatabase::begin_transaction);
	ClassDB::bind_method(D_METHOD("commit"), &DuckDBDatabase::commit);
	ClassDB::bind_method(D_METHOD("rollback"), &DuckDBDatabase::rollback);
}

bool DuckDBDatabase::open(const String &path, bool read_only) {
	std::string resolved;
	if (!path.is_empty() && path != ":memory:") {
		String global_path = path;
		if (path.begins_with("user://") || path.begins_with("res://")) {
			global_path = ProjectSettings::get_singleton()->globalize_path(path);
		}
		auto file_path = std::filesystem::u8path(from_godot(global_path));
		if (!file_path.is_absolute()) {
			last_error = "Use an absolute path, user://, res://, or :memory:.";
			return false;
		}
		resolved = file_path.lexically_normal().u8string();
	}
	std::string error;
	bool ok = database.open(resolved, read_only, error);
	last_error = to_godot(error);
	return ok;
}

void DuckDBDatabase::close() {
	database.close();
	last_error = String();
}

bool DuckDBDatabase::is_open() const {
	return database.is_open();
}

String DuckDBDatabase::get_last_error() const {
	return last_error;
}

String DuckDBDatabase::get_library_version() const {
	return String::utf8(Database::library_version());
}

Dictionary DuckDBDatabase::execute(const String &sql, const Array &parameters) {
	return run(sql, parameters, false);
}

Dictionary DuckDBDatabase::query(const String &sql, const Array &parameters) {
	return run(sql, parameters, true);
}

bool DuckDBDatabase::begin_transaction() {
	Result result = database.run("BEGIN TRANSACTION", {}, false);
	last_error = to_godot(result.error);
	return result.ok();
}

bool DuckDBDatabase::commit() {
	Result result = database.run("COMMIT", {}, false);
	last_error = to_godot(result.error);
	return result.ok();
}

bool DuckDBDatabase::rollback() {
	Result result = database.run("ROLLBACK", {}, false);
	last_error = to_godot(result.error);
	return result.ok();
}

Dictionary DuckDBDatabase::run(const String &sql, const Array &parameters, bool include_rows) {
	Row converted(parameters.size());
	for (int64_t i = 0; i < parameters.size(); i++) {
		if (!convert_parameter(parameters[i], converted[i])) {
			Result result;
			result.error = "Unsupported Godot Variant for parameter " + std::to_string(i + 1) + ".";
			return wrap_result(result);
		}
	}
	return wrap_result(database.run(from_godot(sql), converted, include_rows));
}

Dictionary DuckDBDatabase::wrap_result(const gde::duckdb_core::Result &result) {
	last_error = to_godot(result.error);
	Array columns;
	Array types;
	Array rows;
	for (const auto &column : result.columns) {
		columns.append(to_godot(column));
	}
	for (const auto &type : result.column_types) {
		types.append(to_godot(type));
	}
	for (const auto &native_row : result.rows) {
		Array row;
		for (const auto &value : native_row) {
			const auto *text = std::get_if<std::string>(&value);
			if (text && text->find('\0') != std::string::npos) {
				Result failure;
				failure.error = "Godot strings cannot receive SQL text containing NUL. Select encode(column) to receive the bytes.";
				return wrap_result(failure);
			}
			row.append(convert_cell(value));
		}
		rows.append(row);
	}
	Dictionary output;
	output["ok"] = result.ok();
	output["error"] = last_error;
	output["columns"] = columns;
	output["column_types"] = types;
	output["rows"] = rows;
	output["rows_changed"] = result.rows_changed;
	return output;
}

} // namespace godot
