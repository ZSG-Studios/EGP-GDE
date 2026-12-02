cmake_minimum_required(VERSION 3.24)
project(gde-friflo-ecs LANGUAGES CXX)

include(../cmake/gde.cmake)
gde_add_godot_cpp()
gde_add_extension(friflo_ecs)
