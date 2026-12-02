#pragma once

#include "../box3d_globals.h"
#include "box3d_native_core.h"

#include <godot_cpp/variant/aabb.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/basis.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_byte_array.hpp>
#include <godot_cpp/variant/packed_float32_array.hpp>
#include <godot_cpp/variant/packed_int32_array.hpp>
#include <godot_cpp/variant/packed_int64_array.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>
#include <godot_cpp/variant/plane.hpp>
#include <godot_cpp/variant/quaternion.hpp>
#include <godot_cpp/variant/string.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/typed_array.hpp>
#include <godot_cpp/variant/vector2.hpp>
#include <godot_cpp/variant/vector3.hpp>

#include <string>
#include <vector>

namespace b3n_gd {

using namespace godot;

// Primitive vector/array helpers
inline Vector2 vec2_to_gd(b3Vec2 v) { return Vector2(v.x, v.y); }
inline b3Vec2 gd_to_vec2(const Vector2 &v) { return b3Vec2{ (float)v.x, (float)v.y }; }
inline Plane plane_to_gd(const b3Plane &p) { return Plane(to_godot(p.normal), p.offset); }
inline b3Plane gd_to_plane(const Plane &p) { return b3Plane{ to_box3d(p.normal), (float)p.d }; }

PackedInt32Array contact_id_to_gd(b3n::PackedContactId id);
b3n::PackedContactId gd_to_contact_id(const PackedInt32Array &arr);

std::vector<b3Vec3> gd_to_vec3_list(const PackedVector3Array &arr);
PackedVector3Array vec3_list_to_gd(const std::vector<b3Vec3> &list);
std::vector<int32_t> gd_to_int32_list(const PackedInt32Array &arr);
PackedInt32Array int32_list_to_gd(const std::vector<int32_t> &list);
std::vector<int64_t> gd_to_int64_list(const PackedInt64Array &arr);
PackedInt64Array int64_list_to_gd(const std::vector<int64_t> &list);
std::vector<float> gd_to_float_list(const PackedFloat32Array &arr);
PackedFloat32Array float_list_to_gd(const std::vector<float> &list);
std::vector<uint8_t> gd_to_byte_list(const PackedByteArray &arr);
PackedByteArray byte_list_to_gd(const std::vector<uint8_t> &list);

// Core structs <-> Dictionary
Dictionary version_to_dict(const b3Version &v);
Dictionary capacity_to_dict(const b3Capacity &c);
b3Capacity dict_to_capacity(const Dictionary &d);

Dictionary world_def_to_dict(const b3WorldDef &def);
b3WorldDef dict_to_world_def(const Dictionary &d);

Dictionary body_def_to_dict(const b3BodyDef &def);
b3BodyDef dict_to_body_def(const Dictionary &d, std::string &name_storage);

Dictionary filter_to_dict(const b3Filter &f);
b3Filter dict_to_filter(const Dictionary &d);

Dictionary query_filter_to_dict(const b3QueryFilter &f, const std::string *name_override = nullptr);
b3QueryFilter dict_to_query_filter(const Dictionary &d, std::string &name_storage);

Dictionary surface_material_to_dict(const b3SurfaceMaterial &m);
b3SurfaceMaterial dict_to_surface_material(const Dictionary &d);

Dictionary shape_def_to_dict(const b3ShapeDef &def);
b3ShapeDef dict_to_shape_def(const Dictionary &d, std::string &name_storage, std::vector<b3SurfaceMaterial> &mats_storage);

Dictionary explosion_def_to_dict(const b3ExplosionDef &e);
b3ExplosionDef dict_to_explosion_def(const Dictionary &d);

Dictionary debug_draw_to_dict(const b3DebugDraw &dd);
b3DebugDraw dict_to_debug_draw(const Dictionary &d);
Dictionary debug_draw_data_to_dict(const b3n::DebugDrawData &data);

Dictionary mass_data_to_dict(const b3MassData &m);
b3MassData dict_to_mass_data(const Dictionary &d);

Dictionary sphere_to_dict(const b3Sphere &s);
b3Sphere dict_to_sphere(const Dictionary &d);

Dictionary capsule_to_dict(const b3Capsule &c);
b3Capsule dict_to_capsule(const Dictionary &d);

Dictionary profile_to_dict(const b3Profile &p);
Dictionary counters_to_dict(const b3Counters &c);
Dictionary pull_step_result_to_dict(const b3n::PullStepResult &r);

Dictionary body_events_to_dict(const b3n::OwnedBodyEvents &ev);
Dictionary sensor_events_to_dict(const b3n::OwnedSensorEvents &ev);
Dictionary contact_events_to_dict(const b3n::OwnedContactEvents &ev);
Dictionary joint_events_to_dict(const b3n::OwnedJointEvents &ev);

Dictionary manifold_point_to_dict(const b3ManifoldPoint &p);
Dictionary manifold_to_dict(const b3Manifold &m);
Dictionary contact_data_to_dict(const b3n::OwnedContactData &c);
Dictionary local_manifold_to_dict(const b3n::OwnedLocalManifold &m);

Dictionary tree_stats_to_dict(const b3TreeStats &s);
Dictionary cast_output_to_dict(const b3CastOutput &o);
Dictionary world_cast_output_to_dict(const b3WorldCastOutput &o);
Dictionary ray_result_to_dict(const b3RayResult &r);
Dictionary body_cast_result_to_dict(const b3BodyCastResult &r);
Dictionary body_toi_result_to_dict(const b3BodyTOIResult &r);
Dictionary plane_result_to_dict(const b3PlaneResult &r);
Dictionary body_plane_result_to_dict(const b3BodyPlaneResult &r);
Dictionary world_mover_plane_to_dict(const b3n::WorldMoverPlane &p);
Dictionary collision_plane_to_dict(const b3CollisionPlane &p);
b3CollisionPlane dict_to_collision_plane(const Dictionary &d);
Dictionary plane_solver_result_to_dict(const b3PlaneSolverResult &r, const std::vector<b3CollisionPlane> &updated_planes);

Dictionary world_overlap_results_to_dict(const b3n::WorldOverlapResults &r);
Dictionary world_cast_results_to_dict(const b3n::WorldCastResults &r);
Dictionary query_triangle_to_dict(const b3n::QueryTriangle &t);

Dictionary sweep_to_dict(const b3Sweep &s);
b3Sweep dict_to_sweep(const Dictionary &d);
Dictionary toi_output_to_dict(const b3TOIOutput &o);
Dictionary shape_distance_result_to_dict(const b3n::ShapeDistanceResult &r);
Dictionary segment_distance_result_to_dict(const b3SegmentDistanceResult &r);
Dictionary scale_box_result_to_dict(const b3n::ScaleBoxResult &r);

Dictionary hull_info_to_dict(const b3n::HullInfo &i);
Dictionary mesh_info_to_dict(const b3n::MeshInfo &i);
Dictionary height_field_info_to_dict(const b3n::HeightFieldInfo &i);
Dictionary compound_info_to_dict(const b3n::CompoundInfo &i);
Dictionary compound_child_to_dict(const b3n::CompoundChildInfo &c);
Dictionary compound_capsule_to_dict(const b3CompoundCapsule &c, bool valid);
Dictionary compound_hull_to_dict(const b3n::CompoundHullEntry &h);
Dictionary compound_mesh_to_dict(const b3n::CompoundMeshEntry &m);
Dictionary compound_sphere_to_dict(const b3CompoundSphere &s, bool valid);
b3n::CompoundDefInput dict_to_compound_def(const Dictionary &d);

Dictionary tree_query_result_to_dict(const b3n::TreeQueryResult &r);
Dictionary tree_closest_result_to_dict(const b3n::TreeClosestResult &r);
Dictionary tree_cast_result_to_dict(const b3n::TreeCastResult &r);

Dictionary rec_player_info_to_dict(const b3RecPlayerInfo &i);
Dictionary rec_query_info_to_dict(const b3n::OwnedRecQueryInfo &q);
Dictionary rec_query_hit_to_dict(const b3RecQueryHit &h);

// Joint defs <-> Dictionary (all 13 joint types)
Dictionary joint_base_to_dict(const b3JointDef &b);
void dict_apply_joint_base(const Dictionary &d, b3JointDef &b);

Dictionary parallel_joint_def_to_dict(const b3ParallelJointDef &def);
b3ParallelJointDef dict_to_parallel_joint_def(const Dictionary &d);
Dictionary motion_lock_joint_def_to_dict(const b3MotionLockJointDef &def);
b3MotionLockJointDef dict_to_motion_lock_joint_def(const Dictionary &d);
Dictionary distance_joint_def_to_dict(const b3DistanceJointDef &def);
b3DistanceJointDef dict_to_distance_joint_def(const Dictionary &d);
Dictionary motor_joint_def_to_dict(const b3MotorJointDef &def);
b3MotorJointDef dict_to_motor_joint_def(const Dictionary &d);
Dictionary mover_joint_def_to_dict(const b3MoverJointDef &def);
b3MoverJointDef dict_to_mover_joint_def(const Dictionary &d);
Dictionary pogo_joint_def_to_dict(const b3PogoJointDef &def);
b3PogoJointDef dict_to_pogo_joint_def(const Dictionary &d);
Dictionary filter_joint_def_to_dict(const b3FilterJointDef &def);
b3FilterJointDef dict_to_filter_joint_def(const Dictionary &d);
Dictionary prismatic_joint_def_to_dict(const b3PrismaticJointDef &def);
b3PrismaticJointDef dict_to_prismatic_joint_def(const Dictionary &d);
Dictionary revolute_joint_def_to_dict(const b3RevoluteJointDef &def);
b3RevoluteJointDef dict_to_revolute_joint_def(const Dictionary &d);
Dictionary spherical_joint_def_to_dict(const b3SphericalJointDef &def);
b3SphericalJointDef dict_to_spherical_joint_def(const Dictionary &d);
Dictionary tire_joint_def_to_dict(const b3TireJointDef &def);
b3TireJointDef dict_to_tire_joint_def(const Dictionary &d);
Dictionary weld_joint_def_to_dict(const b3WeldJointDef &def);
b3WeldJointDef dict_to_weld_joint_def(const Dictionary &d);
Dictionary wheel_joint_def_to_dict(const b3WheelJointDef &def);
b3WheelJointDef dict_to_wheel_joint_def(const Dictionary &d);

} // namespace b3n_gd
