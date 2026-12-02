cmake_minimum_required(VERSION 3.24)

project(gde-box2d LANGUAGES C CXX)

include(${CMAKE_CURRENT_LIST_DIR}/../cmake/gde.cmake)
gde_add_godot_cpp()

# Box2D main branch (erincatto/box2d, MIT), vendored in box2d/ and linked into the extension; never shipped beside it.
# Only the library target is built: samples, tests, benchmarks and docs are off.
set(BUILD_SHARED_LIBS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
foreach(_opt SAMPLES BENCHMARKS DOCS UNIT_TESTS BUILD_SHADERS)
	set(BOX2D_${_opt} OFF CACHE BOOL "" FORCE)
endforeach()
set(BOX2D_COMPILE_WARNING_AS_ERROR OFF CACHE BOOL "" FORCE)
# Match Box2D large-world precision to godot-cpp's real_t precision.
if(GODOTCPP_PRECISION STREQUAL "double")
	set(BOX2D_DOUBLE_PRECISION ON CACHE BOOL "" FORCE)
endif()
add_subdirectory(box2d)

file(GLOB_RECURSE GDE_BOX2D_SOURCES CONFIGURE_DEPENDS src/*.cpp)

gde_add_extension(box2d)
target_sources(gde-box2d PRIVATE ${GDE_BOX2D_SOURCES})
target_include_directories(gde-box2d PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(gde-box2d PRIVATE box2d::box2d)

gde_add_csharp(box2d)

enable_testing()
foreach(_test_pair
		"box2d-native-world;tests/native_world_test.cpp"
		"box2d-native-body;tests/native_body_test.cpp"
		"box2d-native-shape;tests/native_shape_test.cpp"
		"box2d-native-joints;tests/native_joints_test.cpp"
		"box2d-native-cast;tests/native_cast_test.cpp"
		"box2d-native-dynamictree;tests/native_dynamictree_test.cpp"
		"box2d-native-simulation;tests/native_simulation_regression_test.cpp")
	list(GET _test_pair 0 _test_name)
	list(GET _test_pair 1 _test_src)
	gde_add_tests(${_test_name} ${_test_src})
	target_link_libraries(gde-${_test_name}-test PRIVATE box2d::box2d)
	set_target_properties(gde-${_test_name}-test PROPERTIES
		CXX_STANDARD 17
		CXX_EXTENSIONS OFF
	)
endforeach()
