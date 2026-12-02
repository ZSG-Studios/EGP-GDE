cmake_minimum_required(VERSION 3.24)
project(gde-duckdb LANGUAGES CXX)

include(${CMAKE_CURRENT_LIST_DIR}/../cmake/gde.cmake)
gde_add_godot_cpp()

get_target_property(duckdb_arch godot-cpp GODOTCPP_ARCH)
if(NOT WIN32 OR NOT MSVC OR NOT duckdb_arch STREQUAL "x86_64")
	message(FATAL_ERROR "gde-duckdb currently packages the official Windows x64 MSVC library.")
endif()
if(GODOTCPP_PRECISION STREQUAL "double" OR NOT GODOTCPP_THREADS)
	message(FATAL_ERROR "gde-duckdb packages the standard single-precision, threaded EGP build.")
endif()

include(FetchContent)
set(EGP_DUCKDB_ARCHIVE "" CACHE FILEPATH "Optional local copy of the pinned DuckDB Windows x64 SDK archive")
set(duckdb_archive "https://github.com/duckdb/duckdb/releases/download/v2.0.1/duckdb-shared-libs-windows-amd64.tar.gz")
if(EGP_DUCKDB_ARCHIVE)
	set(duckdb_archive "${EGP_DUCKDB_ARCHIVE}")
endif()
FetchContent_Declare(duckdb_sdk
	URL "${duckdb_archive}"
	URL_HASH SHA256=d51f23831423b82418ee1d5bae324484f9fbe4a2c2424fa5b6be3392453c62ce
	TLS_VERIFY ON
	DOWNLOAD_EXTRACT_TIMESTAMP FALSE
)
FetchContent_MakeAvailable(duckdb_sdk)

add_library(duckdb_sdk_binary SHARED IMPORTED)
set_target_properties(duckdb_sdk_binary PROPERTIES
	IMPORTED_IMPLIB "${duckdb_sdk_SOURCE_DIR}/duckdb.lib"
	IMPORTED_LOCATION "${duckdb_sdk_SOURCE_DIR}/duckdb.dll"
	INTERFACE_INCLUDE_DIRECTORIES "${duckdb_sdk_SOURCE_DIR}"
)

add_library(gde-duckdb-core STATIC src/core/database.cpp)
target_include_directories(gde-duckdb-core PRIVATE src)
target_link_libraries(gde-duckdb-core PRIVATE duckdb_sdk_binary)
set_target_properties(gde-duckdb-core PROPERTIES CXX_STANDARD 17 CXX_EXTENSIONS OFF)

gde_add_extension(duckdb)
gde_add_csharp(duckdb)
target_link_libraries(gde-duckdb PRIVATE gde-duckdb-core)

set(addon "${GDE_PROJECT_DIR}/addons/gde_duckdb")
configure_file(gde_duckdb.gdextension.in "${addon}/bin/gde_duckdb.gdextension" COPYONLY)
configure_file(licenses/DuckDB.txt "${addon}/licenses/DuckDB.txt" COPYONLY)
add_custom_target(gde-duckdb-runtime
	COMMAND ${CMAKE_COMMAND} -E make_directory "${addon}/bin/windows"
	COMMAND ${CMAKE_COMMAND} -E copy_if_different "$<TARGET_FILE:duckdb_sdk_binary>" "${addon}/bin/windows/duckdb.dll"
	VERBATIM
)
add_dependencies(gde-duckdb gde-duckdb-runtime)

include(CTest)
if(BUILD_TESTING)
	gde_add_tests(duckdb tests/test_database.cpp)
	target_link_libraries(gde-duckdb-test PRIVATE gde-duckdb-core)
	set_target_properties(gde-duckdb-test PROPERTIES CXX_STANDARD 17 CXX_EXTENSIONS OFF)
	add_custom_target(gde-duckdb-test-runtime
		COMMAND ${CMAKE_COMMAND} -E copy_if_different "$<TARGET_FILE:duckdb_sdk_binary>" "$<TARGET_FILE_DIR:gde-duckdb-test>/duckdb.dll"
		VERBATIM
	)
	add_dependencies(gde-duckdb-test gde-duckdb-test-runtime)
endif()
