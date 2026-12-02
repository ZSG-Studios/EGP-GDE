#[=======================================================================[.rst:
gde.cmake
---------

Shared plumbing for the `gde-*` GDExtensions under egp-gde/.

    include(../cmake/gde.cmake)
    gde_add_godot_cpp()          # the pinned godot-cpp source and matching EGP API
    gde_add_extension(<name>)    # target `gde-<name>` from src/*.cpp, named for the .gdextension file
    gde_add_tests(<name> [sources...])

Output goes to egp-project/addons/gde_<name>/bin/<platform>/, beside the module's .gdextension file.
]=======================================================================]

set(GDE_ROOT "${CMAKE_CURRENT_LIST_DIR}/..")
set(GDE_PROJECT_DIR "${GDE_ROOT}/../egp-project" CACHE PATH "Godot project receiving the installed addon")
set(GDE_MANAGED_BUILD_ROOT "" CACHE PATH "Override the managed build root")

# Standard preset trees share their build root with managed outputs. A custom -B
# directory stays self-contained unless the caller explicitly supplies a root.
function(gde_get_managed_build_dir name output)
	set(managed_root "${GDE_MANAGED_BUILD_ROOT}")
	if(NOT managed_root)
		get_filename_component(module_dir "${CMAKE_CURRENT_BINARY_DIR}" DIRECTORY)
		get_filename_component(native_root "${module_dir}" DIRECTORY)
		get_filename_component(module_name "${module_dir}" NAME)
		get_filename_component(native_name "${native_root}" NAME)
		if(native_name STREQUAL "gdext" AND module_name STREQUAL "gde-${name}")
			get_filename_component(build_root "${native_root}" DIRECTORY)
			set(managed_root "${build_root}/managed")
		endif()
	endif()
	if(managed_root)
		set(config "$<IF:$<CONFIG:Release>,release,debug>")
		set(${output} "${managed_root}/gde-${name}/${config}" PARENT_SCOPE)
	else()
		set(${output} "${CMAKE_CURRENT_BINARY_DIR}/managed" PARENT_SCOPE)
	endif()
endfunction()

function(gde_get_engine_api output)
	if(GODOTCPP_CUSTOM_API_FILE)
		set(${output} "${GODOTCPP_CUSTOM_API_FILE}" PARENT_SCOPE)
		return()
	endif()

	set(default_editor "")
	if(CMAKE_HOST_WIN32)
		set(default_editor "${GDE_ROOT}/../egp-engine/bin/godot.windows.editor.x86_64.mono.exe")
	endif()
	set(EGP_GODOT_EDITOR_EXECUTABLE "${default_editor}" CACHE FILEPATH "Matching EGP editor used to dump the engine API")
	if(NOT EXISTS "${EGP_GODOT_EDITOR_EXECUTABLE}")
		message(FATAL_ERROR
			"Build the matching EGP editor first, then set EGP_GODOT_EDITOR_EXECUTABLE to its path, "
			"or set GODOTCPP_CUSTOM_API_FILE to its engine-only API dump.")
	endif()

	file(SHA256 "${EGP_GODOT_EDITOR_EXECUTABLE}" editor_hash)
	set(api_dir "${GDE_ROOT}/../.egp-data/cache/godot-api/${editor_hash}")
	file(MAKE_DIRECTORY "${api_dir}")
	file(LOCK "${api_dir}/generate.lock" GUARD FUNCTION TIMEOUT 60)
	set(api_file "${api_dir}/extension_api.json")
	if(NOT EXISTS "${api_file}")
		set(dump_dir "${api_dir}/dump")
		file(MAKE_DIRECTORY "${dump_dir}")
		file(WRITE "${dump_dir}/project.godot"
			"config_version=5\n\n[physics]\n2d/physics_engine=\"Dummy\"\n3d/physics_engine=\"Dummy\"\n")
		execute_process(
			COMMAND "${EGP_GODOT_EDITOR_EXECUTABLE}" --headless --path "${dump_dir}"
				--log-file "${api_dir}/engine.log" --dump-extension-api
			WORKING_DIRECTORY "${dump_dir}"
			RESULT_VARIABLE dump_result
			OUTPUT_VARIABLE dump_output
			ERROR_VARIABLE dump_error
		)
		if(NOT dump_result STREQUAL "0" OR NOT EXISTS "${dump_dir}/extension_api.json")
			message(FATAL_ERROR "EGP engine API dump failed (${dump_result}). See ${api_dir}/engine.log.\n${dump_output}\n${dump_error}")
		endif()
		file(RENAME "${dump_dir}/extension_api.json" "${api_file}")
	endif()
	set(${output} "${api_file}" PARENT_SCOPE)
endfunction()

function(gde_add_godot_cpp)
	set(godot_cpp_dir "${GDE_ROOT}/godot-cpp")
	if(NOT EXISTS "${godot_cpp_dir}/CMakeLists.txt")
		message(FATAL_ERROR "Initialize the nested EGP-CPP checkout at egp-gde/godot-cpp before building the addon.")
	endif()
	gde_get_engine_api(GODOTCPP_CUSTOM_API_FILE)
	# Only the classes an extension touches get bindings generated; a class missing from the list
	# drops every method that mentions it.
	set(GODOTCPP_BUILD_PROFILE "${CMAKE_CURRENT_SOURCE_DIR}/build_profile.json" CACHE FILEPATH "godot-cpp build profile")
	set(BUILD_SHARED_LIBS OFF)
	set(CMAKE_POSITION_INDEPENDENT_CODE ON)
	# Before any third-party library: it caches the MSVC runtime (/MT) the others have to match.
	add_subdirectory("${godot_cpp_dir}" godot-cpp)
endfunction()

# Keep linker and compiler symbols next to the build, including when the DLL is
# written directly to the game addon's runtime directory.
function(gde_set_symbol_output target)
	set(symbols "${CMAKE_CURRENT_BINARY_DIR}/symbols")
	set_target_properties(${target} PROPERTIES
		PDB_OUTPUT_DIRECTORY "${symbols}"
		COMPILE_PDB_OUTPUT_DIRECTORY "${symbols}"
		COMPILE_PDB_NAME "${target}-compile"
	)
	get_filename_component(linker_name "${CMAKE_LINKER}" NAME_WE)
	string(TOLOWER "${linker_name}" linker_name)
	if(MSVC AND NOT linker_name STREQUAL "lld-link")
		file(MAKE_DIRECTORY "${symbols}")
		target_link_options(${target} PRIVATE "/ILK:${symbols}/${target}-$<CONFIG>.ilk")
	endif()
endfunction()

function(gde_add_extension name)
	file(GLOB GDE_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp)

	add_library(gde-${name} SHARED ${GDE_SOURCES})
	target_include_directories(gde-${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
	target_link_libraries(gde-${name} PRIVATE godot-cpp)
	set_property(TARGET gde-${name} PROPERTY CXX_VISIBILITY_PRESET ${GODOTCPP_SYMBOL_VISIBILITY})

	if(CMAKE_SYSTEM_NAME STREQUAL "Windows")
		set(platform windows)
	elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
		set(platform linux)
	elseif(CMAKE_SYSTEM_NAME STREQUAL "Darwin")
		set(platform macos)
	else()
		message(FATAL_ERROR "Unsupported platform: ${CMAKE_SYSTEM_NAME}")
	endif()

	# Must match the names in the module's .gdextension file, which nothing regenerates.
	get_target_property(arch godot-cpp GODOTCPP_ARCH)
	if(NOT arch)
		message(FATAL_ERROR "No target architecture detected, the library name would not match the manifest")
	endif()
	set(suffix ".${platform}.${GODOTCPP_TARGET}")
	if(GODOTCPP_PRECISION STREQUAL "double")
		string(APPEND suffix ".double")
	endif()
	if(NOT arch STREQUAL "universal")
		string(APPEND suffix ".${arch}")
	endif()
	if(NOT GODOTCPP_THREADS)
		string(APPEND suffix ".nothreads")
	endif()
	if(WIN32)
		set(prefix "")
	else()
		set(prefix "lib")
	endif()

	# The generator expression stops multi config generators from appending a config folder
	set(output_dir "$<1:${GDE_PROJECT_DIR}/addons/gde_${name}/bin/${platform}>")
	set_target_properties(gde-${name} PROPERTIES
		CXX_STANDARD 17
		CXX_EXTENSIONS OFF
		PREFIX "${prefix}"
		OUTPUT_NAME "gde-${name}${suffix}"
		LIBRARY_OUTPUT_DIRECTORY "${output_dir}"
		RUNTIME_OUTPUT_DIRECTORY "${output_dir}"
		ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/lib"
	)
	gde_set_symbol_output(gde-${name})

	# Class reference: doc_classes/*.xml are compiled into the DLL so the editor's help shows them.
	file(GLOB_RECURSE GDE_DOC_XML CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/doc_classes/*.xml")
	if(GDE_DOC_XML AND GODOTCPP_TARGET MATCHES "editor|template_debug")
		list(APPEND CMAKE_MODULE_PATH "${godot-cpp_SOURCE_DIR}/cmake")
		include(GodotCPPModule)
		target_doc_sources(gde-${name} "${GDE_DOC_XML}")
	endif()

	# The manifest names the libraries of every target, so it is written here where the names are known.
	# Manifests name macOS libraries per architecture; a universal build has no arch in its file name
	set(macos_key "${arch}")
	set(macos_arch ".${arch}")
	if(arch STREQUAL "universal")
		set(macos_arch "")
	endif()
	set(nothreads "")
	if(NOT GODOTCPP_THREADS)
		set(nothreads ".nothreads")
	endif()
	set(file_name "${prefix}gde-${name}")
	set(dir "${GDE_PROJECT_DIR}/addons/gde_${name}/bin")
	file(MAKE_DIRECTORY "${dir}")
	configure_file("${GDE_ROOT}/cmake/gdextension.in" "${dir}/gde_${name}.gdextension" @ONLY)
endfunction()

# Ships the module's hand-written C# wrappers (csharp/*.cs) into the addon folder, where the game project compiles them.
# Godot generates no static C# bindings for GDExtension classes, so these are the typed API C# code uses.
function(gde_add_csharp name)
	set(dir "${GDE_PROJECT_DIR}/addons/gde_${name}/csharp")
	# The shared base class lives once, outside any single module
	file(MAKE_DIRECTORY "${GDE_PROJECT_DIR}/addons/gde_shared/csharp" "${dir}")
	file(COPY "${GDE_ROOT}/csharp/GdeObject.cs" DESTINATION "${GDE_PROJECT_DIR}/addons/gde_shared/csharp")
	if(IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/csharp")
		file(COPY "${CMAKE_CURRENT_SOURCE_DIR}/csharp/" DESTINATION "${dir}" FILES_MATCHING PATTERN "*.cs")
	endif()
endfunction()

# A plain executable linked against the module's own sources and libraries, run through ctest.
function(gde_add_tests name)
	enable_testing()
	add_executable(gde-${name}-test ${ARGN})
	gde_set_symbol_output(gde-${name}-test)
	target_include_directories(gde-${name}-test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
	add_test(NAME ${name} COMMAND gde-${name}-test)
endfunction()
