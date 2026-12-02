cmake_minimum_required(VERSION 3.24)

project(gde-limboai LANGUAGES CXX)

include(${CMAKE_CURRENT_LIST_DIR}/../cmake/gde.cmake)
gde_add_godot_cpp()

# Build the upstream Godot extension directly and keep its checkout read-only.
set(LIMBOAI_SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/limboai")
file(GLOB_RECURSE LIMBOAI_SOURCES CONFIGURE_DEPENDS
	"${LIMBOAI_SOURCE}/blackboard/*.cpp"
	"${LIMBOAI_SOURCE}/bt/*.cpp"
	"${LIMBOAI_SOURCE}/compat/*.cpp"
	"${LIMBOAI_SOURCE}/editor/*.cpp"
	"${LIMBOAI_SOURCE}/gdextension/*.cpp"
	"${LIMBOAI_SOURCE}/hsm/*.cpp"
	"${LIMBOAI_SOURCE}/util/*.cpp"
)

find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(Git REQUIRED)
set(LIMBOAI_GENERATED "${CMAKE_CURRENT_BINARY_DIR}/generated")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${LIMBOAI_SOURCE}/limboai_version.py")
execute_process(
	COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/generate_version.py"
		"${LIMBOAI_SOURCE}" "${LIMBOAI_GENERATED}" "${GIT_EXECUTABLE}"
	COMMAND_ERROR_IS_FATAL ANY
)

gde_add_extension(limboai)
target_sources(gde-limboai PRIVATE "${LIMBOAI_SOURCE}/register_types.cpp" ${LIMBOAI_SOURCES})
target_include_directories(gde-limboai PRIVATE "${LIMBOAI_SOURCE}" "${LIMBOAI_GENERATED}/util")
target_compile_definitions(gde-limboai PRIVATE LIMBOAI_GDEXTENSION)
# The shared Debug addon is loaded by the editor. LimboAI gates its editor classes on TOOLS_ENABLED.
if(GODOTCPP_TARGET MATCHES "^(editor|template_debug)$")
	target_compile_definitions(gde-limboai PRIVATE TOOLS_ENABLED)
	file(GLOB LIMBOAI_DOCS CONFIGURE_DEPENDS "${LIMBOAI_SOURCE}/doc_classes/*.xml")
	list(APPEND CMAKE_MODULE_PATH "${godot-cpp_SOURCE_DIR}/cmake")
	include(GodotCPPModule)
	target_doc_sources(gde-limboai ${LIMBOAI_DOCS})
endif()

# Match the path used by the upstream LimboUtility at runtime.
configure_file(gdextension/gde_limboai.gdextension "${GDE_PROJECT_DIR}/addons/gde_limboai/bin/gde_limboai.gdextension" @ONLY)
file(COPY "${LIMBOAI_SOURCE}/icons/" DESTINATION "${GDE_PROJECT_DIR}/addons/limboai/icons" FILES_MATCHING PATTERN "*.svg")
file(COPY "${CMAKE_CURRENT_SOURCE_DIR}/csharp/" DESTINATION "${GDE_PROJECT_DIR}/addons/gde_limboai/csharp" FILES_MATCHING PATTERN "*.cs")
