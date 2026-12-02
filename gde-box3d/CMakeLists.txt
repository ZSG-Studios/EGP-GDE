cmake_minimum_required(VERSION 3.24)

project(gde-box3d LANGUAGES C CXX)

include(${CMAKE_CURRENT_LIST_DIR}/../cmake/gde.cmake)
gde_add_godot_cpp()

# Box3D (erincatto/box3d, MIT), vendored in box3d/ and linked into the extension; never shipped beside it.
# Only the library target is built: samples, tests, benchmarks and docs are off.
set(BUILD_SHARED_LIBS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
foreach(_opt SAMPLES BENCHMARKS DOCS UNIT_TESTS BUILD_SHADERS)
	set(BOX3D_${_opt} OFF CACHE BOOL "" FORCE)
endforeach()
set(BOX3D_COMPILE_WARNING_AS_ERROR OFF CACHE BOOL "" FORCE)
# Match Box3D large-world precision to godot-cpp's real_t precision.
if(GODOTCPP_PRECISION STREQUAL "double")
	set(BOX3D_DOUBLE_PRECISION ON CACHE BOOL "" FORCE)
endif()
add_subdirectory(box3d)

# Live rollback uses private solver and recording layouts. Compile the bridge with the
# same C flags and definitions as Box3D without patching the vendored sources.
target_sources(box3d PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src/spaces/box3d_live_snapshot.c)

file(GLOB_RECURSE GDE_BOX3D_SOURCES CONFIGURE_DEPENDS src/*.cpp)

gde_add_extension(box3d)
target_sources(gde-box3d PRIVATE ${GDE_BOX3D_SOURCES})
target_include_directories(gde-box3d PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(gde-box3d PRIVATE box3d::box3d)

gde_add_csharp(box3d)

enable_testing()
gde_add_tests(box3d
		tests/box3d_integration_tests.cpp)
target_link_libraries(gde-box3d-test PRIVATE box3d::box3d)

# The native API tests run the Godot-free b3n core directly, so the core sources are compiled into this test too.
gde_add_tests(box3d-native
		tests/native_api_test.cpp
		src/native/box3d_native_core.cpp
		src/native/box3d_native_core_body_shape.cpp
		src/native/box3d_native_core_joints.cpp)
target_include_directories(gde-box3d-native-test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src/native)
target_link_libraries(gde-box3d-native-test PRIVATE box3d::box3d)
set_target_properties(gde-box3d-native-test PROPERTIES CXX_STANDARD 17)  # the core uses std::clamp
