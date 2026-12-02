cmake_minimum_required(VERSION 3.24)

project(gde-fastnoise2 LANGUAGES C CXX)

include(${CMAKE_CURRENT_LIST_DIR}/../cmake/gde.cmake)
gde_add_godot_cpp()

# FastNoise2 is linked statically into the extension; added after godot-cpp so its /MT runtime cache applies.
set(BUILD_SHARED_LIBS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(FASTNOISE2_TOOLS OFF CACHE BOOL "Build Node Editor executable" FORCE)
set(FASTNOISE2_TESTS OFF CACHE BOOL "Build FastNoise2 tests" FORCE)
set(FASTNOISE2_UTILITY OFF CACHE BOOL "Build FastNoise2 utility tools" FORCE)

# Keep the vendored CPM recipe as the source of the pin.
if(NOT DEFINED CPM_FastSIMD_SOURCE AND NOT FETCHCONTENT_SOURCE_DIR_FASTSIMD)
	file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/FastNoise2/src/CMakeLists.txt" fastsimd_pin_line
		REGEX "^[ \t]*GIT_TAG [0-9a-f]+[ \t]*$")
	if(fastsimd_pin_line MATCHES "^[ \t]*GIT_TAG ([0-9a-f]+)[ \t]*$")
		set(fastsimd_pin "${CMAKE_MATCH_1}")
		string(LENGTH "${fastsimd_pin}" fastsimd_pin_length)
		cmake_path(SET fastsimd_cache NORMALIZE "${GDE_ROOT}/../.egp-data/cache/fastsimd/${fastsimd_pin}")
		if(fastsimd_pin_length EQUAL 40 AND IS_DIRECTORY "${fastsimd_cache}")
			find_package(Git REQUIRED)
			# The workspace cache may have been populated by a different local account.
			set(fastsimd_git "${GIT_EXECUTABLE}" --no-optional-locks
				-c "safe.directory=${fastsimd_cache}" -c core.fsmonitor=false -C "${fastsimd_cache}")
			execute_process(COMMAND ${fastsimd_git} rev-parse HEAD
				RESULT_VARIABLE fastsimd_revision_result OUTPUT_VARIABLE fastsimd_revision OUTPUT_STRIP_TRAILING_WHITESPACE)
			execute_process(COMMAND ${fastsimd_git} status --porcelain --untracked-files=all
				RESULT_VARIABLE fastsimd_status_result OUTPUT_VARIABLE fastsimd_status OUTPUT_STRIP_TRAILING_WHITESPACE)
			if(NOT IS_DIRECTORY "${fastsimd_cache}/.git" OR NOT fastsimd_revision_result STREQUAL "0"
				OR NOT fastsimd_revision STREQUAL fastsimd_pin OR NOT fastsimd_status_result STREQUAL "0"
				OR NOT fastsimd_status STREQUAL "")
				message(FATAL_ERROR "FastSIMD cache must be a clean Git checkout at ${fastsimd_pin}: ${fastsimd_cache}")
			endif()
			set(CPM_FastSIMD_SOURCE "${fastsimd_cache}")
		endif()
	endif()
endif()
add_subdirectory(FastNoise2)

gde_add_extension(fastnoise2)
gde_add_csharp(fastnoise2)
target_link_libraries(gde-fastnoise2 PRIVATE FastNoise2)

enable_testing()
gde_add_tests(fastnoise2 tests/test_fastnoise2.cpp)
target_link_libraries(gde-fastnoise2-test PRIVATE FastNoise2)
set_target_properties(gde-fastnoise2-test PROPERTIES
	CXX_STANDARD 17
	CXX_EXTENSIONS OFF
)
