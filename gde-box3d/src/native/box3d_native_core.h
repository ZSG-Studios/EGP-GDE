#pragma once

#include "box3d/box3d.h"
#include "box3d/collision.h"
#include "box3d/constants.h"
#include "box3d/id.h"
#include "box3d/math_functions.h"
#include "box3d/types.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace b3n {

// -----------------------------------------------------------------------------
// ID bit-packing & validation helpers (exact match to box3d/id.h)
// -----------------------------------------------------------------------------

struct PackedContactId {
	int32_t v[3] = { 0, 0, 0 };
};

inline int64_t pack_world_id(b3WorldId id) {
	return static_cast<int64_t>(b3StoreWorldId(id));
}

inline b3WorldId unpack_world_id(int64_t packed) {
	return b3LoadWorldId(static_cast<uint32_t>(packed));
}

inline int64_t pack_body_id(b3BodyId id) {
	return static_cast<int64_t>(b3StoreBodyId(id));
}

inline b3BodyId unpack_body_id(int64_t packed) {
	return b3LoadBodyId(static_cast<uint64_t>(packed));
}

inline int64_t pack_shape_id(b3ShapeId id) {
	return static_cast<int64_t>(b3StoreShapeId(id));
}

inline b3ShapeId unpack_shape_id(int64_t packed) {
	return b3LoadShapeId(static_cast<uint64_t>(packed));
}

inline int64_t pack_joint_id(b3JointId id) {
	return static_cast<int64_t>(b3StoreJointId(id));
}

inline b3JointId unpack_joint_id(int64_t packed) {
	return b3LoadJointId(static_cast<uint64_t>(packed));
}

inline PackedContactId pack_contact_id(b3ContactId id) {
	uint32_t values[3] = { 0, 0, 0 };
	b3StoreContactId(id, values);
	PackedContactId out;
	out.v[0] = static_cast<int32_t>(values[0]);
	out.v[1] = static_cast<int32_t>(values[1]);
	out.v[2] = static_cast<int32_t>(values[2]);
	return out;
}

inline b3ContactId unpack_contact_id(PackedContactId packed) {
	uint32_t values[3] = {
		static_cast<uint32_t>(packed.v[0]),
		static_cast<uint32_t>(packed.v[1]),
		static_cast<uint32_t>(packed.v[2]),
	};
	return b3LoadContactId(values);
}

inline bool is_null_world_id(int64_t id) { return B3_IS_NULL(unpack_world_id(id)); }
inline bool is_null_body_id(int64_t id) { return B3_IS_NULL(unpack_body_id(id)); }
inline bool is_null_shape_id(int64_t id) { return B3_IS_NULL(unpack_shape_id(id)); }
inline bool is_null_joint_id(int64_t id) { return B3_IS_NULL(unpack_joint_id(id)); }
inline bool is_null_contact_id(PackedContactId id) { return B3_IS_NULL(unpack_contact_id(id)); }

// -----------------------------------------------------------------------------
// Mixing rules for friction / restitution callbacks
// -----------------------------------------------------------------------------

enum class MixingRule : int32_t {
	Default = 0,  // Box3D default (geometric mean for friction, max for restitution)
	Min = 1,
	Max = 2,
	Average = 3,
	Multiply = 4,
	Godot = 5,    // Godot convention: abs(min(a,b)) for friction, clamp(a+b,0,1) for restitution
};

// -----------------------------------------------------------------------------
// Managed native geometry & recording handle registry
// -----------------------------------------------------------------------------

int64_t register_hull_owned(b3HullData *ptr);
int64_t register_box_hull_owned(const b3BoxHull &box);
int64_t register_hull_borrowed(const b3HullData *ptr);
const b3HullData *resolve_hull(int64_t handle);
bool destroy_hull_handle(int64_t handle);

int64_t register_mesh_owned(b3MeshData *ptr);
int64_t register_mesh_borrowed(const b3MeshData *ptr);
const b3MeshData *resolve_mesh(int64_t handle);
bool destroy_mesh_handle(int64_t handle);

int64_t register_height_field_owned(b3HeightFieldData *ptr);
int64_t register_height_field_borrowed(const b3HeightFieldData *ptr);
const b3HeightFieldData *resolve_height_field(int64_t handle);
bool destroy_height_field_handle(int64_t handle);

int64_t register_compound_owned(b3CompoundData *ptr);
int64_t register_compound_from_bytes(const uint8_t *bytes, int byte_count);
int64_t register_compound_borrowed(const b3CompoundData *ptr);
const b3CompoundData *resolve_compound(int64_t handle);
bool destroy_compound_handle(int64_t handle);

int64_t register_recording_owned(b3Recording *ptr);
b3Recording *resolve_recording(int64_t handle);
bool destroy_recording_handle(int64_t handle);

void cleanup_all_handles();

// -----------------------------------------------------------------------------
// Result & collector structs
// -----------------------------------------------------------------------------

struct PullStepResult {
	int batch_count = 0;
	int task_count = 0;
	int join_count = 0;
	int tasks_by_type[b3_taskTypeCount] = {};
};

struct DebugSegment {
	b3Pos p1 = b3Pos_zero;
	b3Pos p2 = b3Pos_zero;
	uint32_t color = 0;
};

struct DebugPoint {
	b3Pos p = b3Pos_zero;
	float size = 0.0f;
	uint32_t color = 0;
};

struct DebugSphere {
	b3Pos p = b3Pos_zero;
	float radius = 0.0f;
	uint32_t color = 0;
	float alpha = 1.0f;
};

struct DebugCapsule {
	b3Pos p1 = b3Pos_zero;
	b3Pos p2 = b3Pos_zero;
	float radius = 0.0f;
	uint32_t color = 0;
	float alpha = 1.0f;
};

struct DebugBounds {
	b3AABB aabb = { b3Vec3_zero, b3Vec3_zero };
	uint32_t color = 0;
};

struct DebugBox {
	b3Vec3 extents = b3Vec3_zero;
	b3WorldTransform transform = b3WorldTransform_identity;
	uint32_t color = 0;
};

struct DebugString {
	b3Pos p = b3Pos_zero;
	std::string text;
	uint32_t color = 0;
};

struct DebugShapeDraw {
	int64_t shape_id = 0;
	int32_t shape_type = 0;
	b3WorldTransform transform = b3WorldTransform_identity;
	uint32_t color = 0;
};

struct DebugDrawData {
	std::vector<DebugSegment> segments;
	std::vector<DebugPoint> points;
	std::vector<DebugSphere> spheres;
	std::vector<DebugCapsule> capsules;
	std::vector<DebugBounds> bounds;
	std::vector<DebugBox> boxes;
	std::vector<DebugString> strings;
	std::vector<b3WorldTransform> transforms;
	std::vector<DebugShapeDraw> shapes;
};

struct OwnedContactData {
	PackedContactId contact_id;
	int64_t shape_id_a = 0;
	int64_t shape_id_b = 0;
	std::vector<b3Manifold> manifolds;
};

struct OwnedLocalManifold {
	b3Vec3 normal = b3Vec3_zero;
	b3Vec3 triangle_normal = b3Vec3_zero;
	std::vector<b3LocalManifoldPoint> points;
	int triangle_index = -1;
	b3TriangleFeature feature = b3_featureNone;
};

struct WorldCastHit {
	int64_t shape_id = 0;
	b3Pos point = b3Pos_zero;
	b3Vec3 normal = b3Vec3_zero;
	float fraction = 0.0f;
	uint64_t user_material_id = 0;
	int triangle_index = -1;
	int child_index = -1;
};

struct WorldCastResults {
	b3TreeStats stats = { 0, 0 };
	std::vector<WorldCastHit> hits;
};

struct WorldOverlapResults {
	b3TreeStats stats = { 0, 0 };
	std::vector<int64_t> shape_ids;
};

struct WorldMoverPlane {
	int64_t shape_id = 0;
	b3PlaneResult result = {};
};

struct QueryTriangle {
	b3Vec3 a = b3Vec3_zero;
	b3Vec3 b = b3Vec3_zero;
	b3Vec3 c = b3Vec3_zero;
	int triangle_index = -1;
};

struct HullInfo {
	bool valid = false;
	b3AABB aabb = { b3Vec3_zero, b3Vec3_zero };
	float surface_area = 0.0f;
	float volume = 0.0f;
	float inner_radius = 0.0f;
	b3Vec3 center = b3Vec3_zero;
	b3Matrix3 central_inertia = b3Mat3_zero;
	int vertex_count = 0;
	int edge_count = 0;
	int face_count = 0;
	int byte_count = 0;
	std::vector<b3Vec3> points;
	std::vector<b3Plane> planes;
};

struct MeshInfo {
	bool valid = false;
	b3AABB bounds = { b3Vec3_zero, b3Vec3_zero };
	float surface_area = 0.0f;
	int tree_height = 0;
	int degenerate_count = 0;
	int node_count = 0;
	int vertex_count = 0;
	int triangle_count = 0;
	int material_count = 0;
	int byte_count = 0;
	std::vector<b3Vec3> vertices;
	std::vector<int32_t> indices;
	std::vector<uint8_t> material_indices;
};

struct HeightFieldInfo {
	bool valid = false;
	b3AABB aabb = { b3Vec3_zero, b3Vec3_zero };
	float min_height = 0.0f;
	float max_height = 0.0f;
	float height_scale = 0.0f;
	b3Vec3 scale = b3Vec3_zero;
	int column_count = 0;
	int row_count = 0;
	bool clockwise = false;
	int byte_count = 0;
	std::vector<uint16_t> compressed_heights;
	std::vector<uint8_t> material_indices;
};

struct CompoundInfo {
	bool valid = false;
	b3AABB bounds = { b3Vec3_zero, b3Vec3_zero };
	int byte_count = 0;
	int tree_height = 0;
	int node_count = 0;
	int material_count = 0;
	int capsule_count = 0;
	int hull_count = 0;
	int shared_hull_count = 0;
	int mesh_count = 0;
	int shared_mesh_count = 0;
	int sphere_count = 0;
};

struct ScaleBoxResult {
	b3Vec3 half_widths = b3Vec3_zero;
	b3Transform transform = b3Transform_identity;
};

struct ClosestPointResult {
	float distance = 0.0f;
	b3Vec3 point = b3Vec3_zero;
	bool valid = false;
};

struct ShapeDistanceResult {
	b3DistanceOutput output = {};
	b3SimplexCache cache = {};
	std::vector<b3Simplex> simplexes;
};

struct TreeProxyHit {
	int proxy_id = -1;
	uint64_t user_data = 0;
};

struct TreeQueryResult {
	b3TreeStats stats = { 0, 0 };
	std::vector<TreeProxyHit> hits;
};

struct TreeClosestResult {
	b3TreeStats stats = { 0, 0 };
	int proxy_id = -1;
	uint64_t user_data = 0;
	float min_distance_sqr = 0.0f;
	bool found = false;
};

struct TreeCastHit {
	int proxy_id = -1;
	uint64_t user_data = 0;
	float max_fraction = 1.0f;
};

struct TreeCastResult {
	b3TreeStats stats = { 0, 0 };
	std::vector<TreeCastHit> hits;
};

// -----------------------------------------------------------------------------
// Library info, timing, math, defaults, recordings
// -----------------------------------------------------------------------------

b3Version get_version();
int64_t get_byte_count();
int get_world_count();
int get_max_world_count();
bool is_avx2_available();
bool is_double_precision();
int get_max_manifold_points();
void set_length_units_per_meter(float length_units);
float get_length_units_per_meter();
uint64_t get_ticks();
float get_milliseconds(uint64_t ticks);
float get_milliseconds_and_reset(uint64_t &ticks);
uint32_t get_graph_color(int index);

b3CosSin compute_cos_sin(float radians);
b3Quat make_quat_from_matrix(const b3Matrix3 &m);
b3Quat compute_quat_between_unit_vectors(b3Vec3 v1, b3Vec3 v2);
b3Matrix3 steiner(float mass, b3Vec3 origin);
b3Vec3 point_to_segment_distance(b3Vec3 a, b3Vec3 b, b3Vec3 q);
b3SegmentDistanceResult line_distance(b3Vec3 p1, b3Vec3 d1, b3Vec3 p2, b3Vec3 d2);
b3SegmentDistanceResult segment_distance(b3Vec3 p1, b3Vec3 q1, b3Vec3 p2, b3Vec3 q2);
ScaleBoxResult scale_box(b3Vec3 half_widths, b3Transform transform, b3Vec3 post_scale, float min_half_width);

b3WorldDef default_world_def();
b3BodyDef default_body_def();
b3ShapeDef default_shape_def();
b3Filter default_filter();
b3QueryFilter default_query_filter();
b3SurfaceMaterial default_surface_material();
b3ExplosionDef default_explosion_def();
b3DebugDraw default_debug_draw();
b3ParallelJointDef default_parallel_joint_def();
b3MotionLockJointDef default_motion_lock_joint_def();
b3DistanceJointDef default_distance_joint_def();
b3MotorJointDef default_motor_joint_def();
b3MoverJointDef default_mover_joint_def();
b3PogoJointDef default_pogo_joint_def();
b3FilterJointDef default_filter_joint_def();
b3PrismaticJointDef default_prismatic_joint_def();
b3RevoluteJointDef default_revolute_joint_def();
b3SphericalJointDef default_spherical_joint_def();
b3TireJointDef default_tire_joint_def();
b3WeldJointDef default_weld_joint_def();
b3WheelJointDef default_wheel_joint_def();

int64_t create_recording(int byte_capacity);
bool destroy_recording(int64_t recording_handle);
int recording_get_size(int64_t recording_handle);
std::vector<uint8_t> recording_get_data(int64_t recording_handle);
bool save_recording_to_file(int64_t recording_handle, const std::string &path);
int64_t load_recording_from_file(const std::string &path);
bool validate_replay(const uint8_t *data, int size, int worker_count);

// -----------------------------------------------------------------------------
// World API
// -----------------------------------------------------------------------------

int64_t create_world(const b3WorldDef &def);
void destroy_world(int64_t world_id);
bool world_is_valid(int64_t world_id);
void world_step(int64_t world_id, float time_step, int sub_step_count);
PullStepResult world_step_pull(int64_t world_id, float time_step, int sub_step_count);
DebugDrawData world_draw(int64_t world_id, const b3DebugDraw &options, uint64_t mask_bits);
b3AABB world_get_bounds(int64_t world_id);

struct OwnedBodyEvents {
	std::vector<b3BodyMoveEvent> move_events;
};
struct OwnedSensorEvents {
	std::vector<b3SensorBeginTouchEvent> begin_events;
	std::vector<b3SensorEndTouchEvent> end_events;
};
struct OwnedContactEvents {
	std::vector<b3ContactBeginTouchEvent> begin_events;
	std::vector<b3ContactEndTouchEvent> end_events;
	std::vector<b3ContactHitEvent> hit_events;
};
struct OwnedJointEvents {
	std::vector<b3JointEvent> joint_events;
};

OwnedBodyEvents world_get_body_events(int64_t world_id);
OwnedSensorEvents world_get_sensor_events(int64_t world_id);
OwnedContactEvents world_get_contact_events(int64_t world_id);
OwnedJointEvents world_get_joint_events(int64_t world_id);

void world_enable_sleeping(int64_t world_id, bool flag);
bool world_is_sleeping_enabled(int64_t world_id);
void world_enable_continuous(int64_t world_id, bool flag);
bool world_is_continuous_enabled(int64_t world_id);
void world_set_restitution_threshold(int64_t world_id, float value);
float world_get_restitution_threshold(int64_t world_id);
void world_set_restitution_iterations(int64_t world_id, int iterations);
int world_get_restitution_iterations(int64_t world_id);
void world_enable_restitution_propagation(int64_t world_id, bool flag);
bool world_is_restitution_propagation_enabled(int64_t world_id);
void world_set_hit_event_threshold(int64_t world_id, float value);
float world_get_hit_event_threshold(int64_t world_id);
void world_set_gravity(int64_t world_id, b3Vec3 gravity);
b3Vec3 world_get_gravity(int64_t world_id);
void world_explode(int64_t world_id, const b3ExplosionDef &def);
void world_set_contact_tuning(int64_t world_id, float hertz, float damping_ratio, float contact_speed);
void world_set_contact_recycle_distance(int64_t world_id, float recycle_distance);
float world_get_contact_recycle_distance(int64_t world_id);
void world_set_maximum_linear_speed(int64_t world_id, float maximum_linear_speed);
float world_get_maximum_linear_speed(int64_t world_id);
void world_set_isotropic_inertia_tolerance(int64_t world_id, float tolerance);
float world_get_isotropic_inertia_tolerance(int64_t world_id);
void world_enable_warm_starting(int64_t world_id, bool flag);
bool world_is_warm_starting_enabled(int64_t world_id);
void world_enable_sse2_fallback(int64_t world_id, bool flag);
void world_enable_speculative(int64_t world_id, bool flag);
int world_get_awake_body_count(int64_t world_id);
b3Profile world_get_profile(int64_t world_id);
b3Counters world_get_counters(int64_t world_id);
b3Capacity world_get_max_capacity(int64_t world_id);
void world_set_user_data(int64_t world_id, int64_t user_data);
int64_t world_get_user_data(int64_t world_id);
void world_set_friction_mixing_rule(int64_t world_id, MixingRule rule);
void world_set_restitution_mixing_rule(int64_t world_id, MixingRule rule);
void world_set_custom_filter_enabled(int64_t world_id, bool enabled);
void world_custom_filter_add_ignored_pair(int64_t world_id, int64_t shape_id_a, int64_t shape_id_b);
void world_custom_filter_remove_ignored_pair(int64_t world_id, int64_t shape_id_a, int64_t shape_id_b);
void world_custom_filter_clear(int64_t world_id);
void world_set_pre_solve_enabled(int64_t world_id, bool enabled);
void world_pre_solve_add_ignored_pair(int64_t world_id, int64_t shape_id_a, int64_t shape_id_b);
void world_pre_solve_remove_ignored_pair(int64_t world_id, int64_t shape_id_a, int64_t shape_id_b);
void world_pre_solve_clear(int64_t world_id);
void world_set_worker_count(int64_t world_id, int count);
int world_get_worker_count(int64_t world_id);
void world_dump_memory_stats(int64_t world_id);
bool world_start_recording(int64_t world_id, int64_t recording_handle);
void world_stop_recording(int64_t world_id);

// -----------------------------------------------------------------------------
// Body API
// -----------------------------------------------------------------------------

int64_t create_body(int64_t world_id, const b3BodyDef &def);
void destroy_body(int64_t body_id);
bool body_is_valid(int64_t body_id);
b3BodyType body_get_type(int64_t body_id);
void body_set_type(int64_t body_id, b3BodyType type);
void body_set_name(int64_t body_id, const std::string &name);
std::string body_get_name(int64_t body_id);
void body_set_user_data(int64_t body_id, int64_t user_data);
int64_t body_get_user_data(int64_t body_id);
b3Pos body_get_position(int64_t body_id);
b3Quat body_get_rotation(int64_t body_id);
b3WorldTransform body_get_transform(int64_t body_id);
void body_set_transform(int64_t body_id, b3Pos position, b3Quat rotation);
b3Vec3 body_get_local_point(int64_t body_id, b3Pos world_point);
b3Pos body_get_world_point(int64_t body_id, b3Vec3 local_point);
b3Vec3 body_get_local_vector(int64_t body_id, b3Vec3 world_vector);
b3Vec3 body_get_world_vector(int64_t body_id, b3Vec3 local_vector);
b3Vec3 body_get_linear_velocity(int64_t body_id);
b3Vec3 body_get_angular_velocity(int64_t body_id);
void body_set_linear_velocity(int64_t body_id, b3Vec3 linear_velocity);
void body_set_angular_velocity(int64_t body_id, b3Vec3 angular_velocity);
void body_set_target_transform(int64_t body_id, b3WorldTransform target, float time_step, bool wake);
b3Vec3 body_get_local_point_velocity(int64_t body_id, b3Vec3 local_point);
b3Vec3 body_get_world_point_velocity(int64_t body_id, b3Pos world_point);
void body_apply_force(int64_t body_id, b3Vec3 force, b3Pos point, bool wake);
void body_apply_force_to_center(int64_t body_id, b3Vec3 force, bool wake);
void body_apply_torque(int64_t body_id, b3Vec3 torque, bool wake);
void body_apply_linear_impulse(int64_t body_id, b3Vec3 impulse, b3Pos point, bool wake);
void body_apply_linear_impulse_to_center(int64_t body_id, b3Vec3 impulse, bool wake);
void body_apply_angular_impulse(int64_t body_id, b3Vec3 impulse, bool wake);
float body_get_mass(int64_t body_id);
b3Matrix3 body_get_local_rotational_inertia(int64_t body_id);
float body_get_inverse_mass(int64_t body_id);
b3Matrix3 body_get_world_inverse_rotational_inertia(int64_t body_id);
b3Vec3 body_get_local_center(int64_t body_id);
b3Pos body_get_world_center(int64_t body_id);
void body_set_mass_data(int64_t body_id, const b3MassData &mass_data);
b3MassData body_get_mass_data(int64_t body_id);
void body_apply_mass_from_shapes(int64_t body_id);
void body_set_linear_damping(int64_t body_id, float linear_damping);
float body_get_linear_damping(int64_t body_id);
void body_set_angular_damping(int64_t body_id, float angular_damping);
float body_get_angular_damping(int64_t body_id);
void body_set_gravity_scale(int64_t body_id, float gravity_scale);
float body_get_gravity_scale(int64_t body_id);
bool body_is_awake(int64_t body_id);
void body_set_awake(int64_t body_id, bool awake);
void body_enable_sleep(int64_t body_id, bool enable_sleep);
bool body_is_sleep_enabled(int64_t body_id);
void body_set_sleep_threshold(int64_t body_id, float sleep_threshold);
float body_get_sleep_threshold(int64_t body_id);
void body_set_safety_factor(int64_t body_id, float safety_factor);
float body_get_safety_factor(int64_t body_id);
bool body_is_enabled(int64_t body_id);
void body_disable(int64_t body_id);
void body_enable(int64_t body_id);
void body_set_fixed_rotation(int64_t body_id, bool flag);
bool body_is_fixed_rotation(int64_t body_id);
void body_set_bullet(int64_t body_id, bool flag);
bool body_is_bullet(int64_t body_id);
void body_allow_fast_rotation(int64_t body_id, bool flag);
bool body_is_fast_rotation_allowed(int64_t body_id);
void body_enable_contact_recycling(int64_t body_id, bool flag);
bool body_is_contact_recycling_enabled(int64_t body_id);
void body_enable_hit_events(int64_t body_id, bool flag);
int64_t body_get_world(int64_t body_id);
int body_get_shape_count(int64_t body_id);
std::vector<int64_t> body_get_shapes(int64_t body_id);
int body_get_joint_count(int64_t body_id);
std::vector<int64_t> body_get_joints(int64_t body_id);
int body_get_contact_capacity(int64_t body_id);
std::vector<OwnedContactData> body_get_contact_data(int64_t body_id);
b3AABB body_compute_aabb(int64_t body_id);
float body_get_min_extent(int64_t body_id);
b3Vec3 body_get_max_extent(int64_t body_id);
b3Vec3 body_get_max_extent_origin(int64_t body_id);
ClosestPointResult body_get_closest_point(int64_t body_id, b3Vec3 target);
b3BodyCastResult body_cast_ray(int64_t body_id, b3Pos origin, b3Vec3 translation, b3QueryFilter filter, float max_fraction, b3WorldTransform body_transform);
b3BodyCastResult body_cast_shape(int64_t body_id, b3Pos origin, const std::vector<b3Vec3> &proxy_points, float proxy_radius, b3Vec3 translation, b3QueryFilter filter, float max_fraction, bool can_encroach, b3WorldTransform body_transform);
bool body_overlap_shape(int64_t body_id, b3Pos origin, const std::vector<b3Vec3> &proxy_points, float proxy_radius, b3QueryFilter filter, b3WorldTransform body_transform);
std::vector<b3BodyPlaneResult> body_collide_mover(int64_t body_id, int max_planes, b3Pos origin, b3Capsule mover, b3QueryFilter filter, b3WorldTransform body_transform);
b3BodyTOIResult body_time_of_impact_mover(int64_t body_id, b3Pos origin, b3Capsule mover, b3Vec3 mover_translation, b3QueryFilter filter, b3WorldTransform body_transform_1, b3WorldTransform body_transform_2);

// -----------------------------------------------------------------------------
// Shape & Geometry API
// -----------------------------------------------------------------------------

int64_t create_sphere_shape(int64_t body_id, const b3ShapeDef &def, const b3Sphere &sphere);
int64_t create_capsule_shape(int64_t body_id, const b3ShapeDef &def, const b3Capsule &capsule);
int64_t create_hull_shape(int64_t body_id, const b3ShapeDef &def, int64_t hull_handle);
int64_t create_transformed_hull_shape(int64_t body_id, const b3ShapeDef &def, int64_t hull_handle, b3Transform transform, b3Vec3 scale);
int64_t create_mesh_shape(int64_t body_id, const b3ShapeDef &def, int64_t mesh_handle, b3Vec3 scale);
int64_t create_height_field_shape(int64_t body_id, const b3ShapeDef &def, int64_t height_field_handle);
int64_t create_baked_compound_shape(int64_t body_id, b3ShapeDef def, int64_t compound_handle);
void destroy_shape(int64_t shape_id, bool update_body_mass);

bool shape_is_valid(int64_t shape_id);
b3ShapeType shape_get_type(int64_t shape_id);
int64_t shape_get_body(int64_t shape_id);
int64_t shape_get_world(int64_t shape_id);
bool shape_is_sensor(int64_t shape_id);
void shape_set_name(int64_t shape_id, const std::string &name);
std::string shape_get_name(int64_t shape_id);
void shape_set_user_data(int64_t shape_id, int64_t user_data);
int64_t shape_get_user_data(int64_t shape_id);
void shape_set_density(int64_t shape_id, float density, bool update_body_mass);
float shape_get_density(int64_t shape_id);
void shape_set_friction(int64_t shape_id, float friction);
float shape_get_friction(int64_t shape_id);
void shape_set_restitution(int64_t shape_id, float restitution);
float shape_get_restitution(int64_t shape_id);
void shape_set_surface_material(int64_t shape_id, const b3SurfaceMaterial &material);
b3SurfaceMaterial shape_get_surface_material(int64_t shape_id);
int shape_get_mesh_material_count(int64_t shape_id);
void shape_set_mesh_material(int64_t shape_id, const b3SurfaceMaterial &material, int index);
b3SurfaceMaterial shape_get_mesh_surface_material(int64_t shape_id, int index);
b3Filter shape_get_filter(int64_t shape_id);
void shape_set_filter(int64_t shape_id, const b3Filter &filter, bool invoke_contacts);
void shape_enable_sensor_events(int64_t shape_id, bool flag);
bool shape_are_sensor_events_enabled(int64_t shape_id);
void shape_enable_contact_events(int64_t shape_id, bool flag);
bool shape_are_contact_events_enabled(int64_t shape_id);
void shape_enable_pre_solve_events(int64_t shape_id, bool flag);
bool shape_are_pre_solve_events_enabled(int64_t shape_id);
void shape_enable_hit_events(int64_t shape_id, bool flag);
bool shape_are_hit_events_enabled(int64_t shape_id);
b3WorldCastOutput shape_ray_cast(int64_t shape_id, b3Pos origin, b3Vec3 translation);
b3Sphere shape_get_sphere(int64_t shape_id);
b3Capsule shape_get_capsule(int64_t shape_id);
int64_t shape_get_hull(int64_t shape_id);
struct ShapeMeshInfo {
	int64_t mesh_handle = 0;
	b3Vec3 scale = b3Vec3_one;
	bool valid = false;
};
ShapeMeshInfo shape_get_mesh(int64_t shape_id);
int64_t shape_get_height_field(int64_t shape_id);
int64_t shape_get_compound(int64_t shape_id);
void shape_set_sphere(int64_t shape_id, const b3Sphere &sphere);
void shape_set_capsule(int64_t shape_id, const b3Capsule &capsule);
void shape_set_hull(int64_t shape_id, int64_t hull_handle);
void shape_set_mesh(int64_t shape_id, int64_t mesh_handle, b3Vec3 scale);
int shape_get_contact_capacity(int64_t shape_id);
std::vector<OwnedContactData> shape_get_contact_data(int64_t shape_id);
int shape_get_sensor_capacity(int64_t shape_id);
std::vector<int64_t> shape_get_sensor_data(int64_t shape_id);
b3AABB shape_get_aabb(int64_t shape_id);
b3MassData shape_compute_mass_data(int64_t shape_id);
b3Vec3 shape_get_closest_point(int64_t shape_id, b3Vec3 target);
void shape_apply_wind(int64_t shape_id, b3Vec3 wind, float drag, float lift, float max_speed, bool wake);

// Hull builders & inspectors
int64_t create_cylinder_hull(float height, float radius, float y_offset, int sides);
int64_t create_cone_hull(float height, float radius1, float radius2, int slices);
int64_t create_rock_hull(float radius);
int64_t create_complex_hull(float radius);
int64_t create_hull(const std::vector<b3Vec3> &points, int max_vertex_count);
int64_t clone_hull(int64_t hull_handle);
int64_t clone_and_transform_hull(int64_t hull_handle, b3Transform transform, b3Vec3 scale);
int64_t make_cube_hull(float half_width);
int64_t make_box_hull(float hx, float hy, float hz);
int64_t make_offset_box_hull(float hx, float hy, float hz, b3Vec3 offset);
int64_t make_transformed_box_hull(float hx, float hy, float hz, b3Transform transform);
int64_t make_scaled_box_hull(b3Vec3 half_widths, b3Transform transform, b3Vec3 post_scale);
HullInfo get_hull_info(int64_t hull_handle);

// Mesh builders & inspectors
int64_t create_grid_mesh(int x_count, int z_count, float cell_width, int material_count, bool identify_edges);
int64_t create_wave_mesh(int x_count, int z_count, float cell_width, float amplitude, float row_frequency, float column_frequency);
int64_t create_torus_mesh(int radial_resolution, int tubular_resolution, float radius, float thickness);
int64_t create_box_mesh(b3Vec3 center, b3Vec3 extent, bool identify_edges);
int64_t create_hollow_box_mesh(b3Vec3 center, b3Vec3 extent);
int64_t create_platform_mesh(b3Vec3 center, float height, float top_width, float bottom_width);
int64_t create_mesh(const std::vector<b3Vec3> &vertices, const std::vector<int32_t> &indices, const std::vector<uint8_t> &material_indices, float weld_tolerance, bool weld_vertices, bool use_median_split, bool identify_edges, bool clockwise_winding, std::vector<int> *out_degenerates = nullptr);
int mesh_get_height(int64_t mesh_handle);
MeshInfo get_mesh_info(int64_t mesh_handle);

// HeightField builders & inspectors
int64_t create_height_field(const std::vector<float> &heights, const std::vector<uint8_t> &material_indices, b3Vec3 scale, int count_x, int count_z, float global_min_height, float global_max_height, bool clockwise_winding);
int64_t create_grid_height_field(int row_count, int column_count, b3Vec3 scale, bool make_holes);
int64_t create_wave_height_field(int row_count, int column_count, b3Vec3 scale, float row_frequency, float column_frequency, bool make_holes);
bool dump_height_data(const std::vector<float> &heights, const std::vector<uint8_t> &material_indices, b3Vec3 scale, int count_x, int count_z, float global_min_height, float global_max_height, bool clockwise_winding, const std::string &file_name);
int64_t load_height_field(const std::string &file_name);
HeightFieldInfo get_height_field_info(int64_t height_field_handle);

// Compound builders & inspectors
struct CompoundHullInput {
	int64_t hull_handle = 0;
	b3Transform transform = b3Transform_identity;
	b3SurfaceMaterial material = {};
};
struct CompoundMeshInput {
	int64_t mesh_handle = 0;
	b3Transform transform = b3Transform_identity;
	b3Vec3 scale = b3Vec3_one;
	std::vector<b3SurfaceMaterial> materials;
};
struct CompoundDefInput {
	std::vector<b3CompoundCapsuleDef> capsules;
	std::vector<CompoundHullInput> hulls;
	std::vector<CompoundMeshInput> meshes;
	std::vector<b3CompoundSphereDef> spheres;
};
struct CompoundChildInfo {
	bool valid = false;
	b3ShapeType type = b3_shapeTypeCount;
	b3Transform transform = b3Transform_identity;
	b3Capsule capsule = {};
	b3Sphere sphere = {};
	int64_t hull_handle = 0;
	int64_t mesh_handle = 0;
	b3Vec3 mesh_scale = b3Vec3_one;
	std::vector<uint16_t> material_indices;
};
struct CompoundHullEntry {
	bool valid = false;
	int64_t hull_handle = 0;
	b3Transform transform = b3Transform_identity;
	uint16_t material_index = 0;
};
struct CompoundMeshEntry {
	bool valid = false;
	int64_t mesh_handle = 0;
	b3Transform transform = b3Transform_identity;
	b3Vec3 scale = b3Vec3_one;
	std::vector<uint16_t> material_indices;
};

int64_t create_compound(const CompoundDefInput &def);
int64_t validate_compound(const uint8_t *bytes, int byte_count);
std::vector<uint8_t> serialize_compound(int64_t compound_handle);
CompoundInfo get_compound_info(int64_t compound_handle);
CompoundChildInfo get_compound_child(int64_t compound_handle, int child_index);
b3CompoundCapsule get_compound_capsule(int64_t compound_handle, int index, bool *out_valid = nullptr);
CompoundHullEntry get_compound_hull(int64_t compound_handle, int index);
CompoundMeshEntry get_compound_mesh(int64_t compound_handle, int index);
b3CompoundSphere get_compound_sphere(int64_t compound_handle, int index, bool *out_valid = nullptr);
std::vector<b3SurfaceMaterial> get_compound_materials(int64_t compound_handle);

// Mass & AABB compute helpers
b3MassData compute_sphere_mass(const b3Sphere &sphere, float density);
b3MassData compute_capsule_mass(const b3Capsule &capsule, float density);
b3MassData compute_hull_mass(int64_t hull_handle, float density);
b3AABB compute_sphere_aabb(const b3Sphere &sphere, b3Transform transform);
b3AABB compute_capsule_aabb(const b3Capsule &capsule, b3Transform transform);
b3AABB compute_hull_aabb(int64_t hull_handle, b3Transform transform);
b3AABB compute_mesh_aabb(int64_t mesh_handle, b3Transform transform, b3Vec3 scale);
b3AABB compute_height_field_aabb(int64_t height_field_handle, b3Transform transform);
b3AABB compute_compound_aabb(int64_t compound_handle, b3Transform transform);

// -----------------------------------------------------------------------------
// Joints API (implemented in box3d_native_core_joints.cpp)
// -----------------------------------------------------------------------------

void destroy_joint(int64_t joint_id, bool wake_attached);
bool joint_is_valid(int64_t joint_id);
b3JointType joint_get_type(int64_t joint_id);
int64_t joint_get_body_a(int64_t joint_id);
int64_t joint_get_body_b(int64_t joint_id);
int64_t joint_get_world(int64_t joint_id);
void joint_set_local_frame_a(int64_t joint_id, b3Transform local_frame);
b3Transform joint_get_local_frame_a(int64_t joint_id);
void joint_set_local_frame_b(int64_t joint_id, b3Transform local_frame);
b3Transform joint_get_local_frame_b(int64_t joint_id);
void joint_set_collide_connected(int64_t joint_id, bool should_collide);
bool joint_get_collide_connected(int64_t joint_id);
void joint_set_user_data(int64_t joint_id, int64_t user_data);
int64_t joint_get_user_data(int64_t joint_id);
void joint_wake_bodies(int64_t joint_id);
bool joint_is_awake(int64_t joint_id);
b3Vec3 joint_get_constraint_force(int64_t joint_id);
b3Vec3 joint_get_constraint_torque(int64_t joint_id);
float joint_get_linear_separation(int64_t joint_id);
float joint_get_angular_separation(int64_t joint_id);
void joint_set_constraint_tuning(int64_t joint_id, float hertz, float damping_ratio);
b3Vec2 joint_get_constraint_tuning(int64_t joint_id);
void joint_set_force_threshold(int64_t joint_id, float threshold);
float joint_get_force_threshold(int64_t joint_id);
void joint_set_torque_threshold(int64_t joint_id, float threshold);
float joint_get_torque_threshold(int64_t joint_id);

// Parallel joint
int64_t create_parallel_joint(int64_t world_id, const b3ParallelJointDef &def);
void parallel_joint_set_spring_hertz(int64_t joint_id, float hertz);
float parallel_joint_get_spring_hertz(int64_t joint_id);
void parallel_joint_set_spring_damping_ratio(int64_t joint_id, float damping_ratio);
float parallel_joint_get_spring_damping_ratio(int64_t joint_id);
void parallel_joint_set_max_torque(int64_t joint_id, float max_torque);
float parallel_joint_get_max_torque(int64_t joint_id);

// Motion lock joint
int64_t create_motion_lock_joint(int64_t world_id, const b3MotionLockJointDef &def);
void motion_lock_joint_enable_linear_lock(int64_t joint_id, int axis, bool flag);
bool motion_lock_joint_is_linear_lock_enabled(int64_t joint_id, int axis);
void motion_lock_joint_enable_angular_lock(int64_t joint_id, bool flag);
bool motion_lock_joint_is_angular_lock_enabled(int64_t joint_id);

// Distance joint
int64_t create_distance_joint(int64_t world_id, const b3DistanceJointDef &def);
void distance_joint_set_length(int64_t joint_id, float length);
float distance_joint_get_length(int64_t joint_id);
void distance_joint_enable_spring(int64_t joint_id, bool enable_spring);
bool distance_joint_is_spring_enabled(int64_t joint_id);
void distance_joint_set_spring_force_range(int64_t joint_id, float lower_force, float upper_force);
b3Vec2 distance_joint_get_spring_force_range(int64_t joint_id);
void distance_joint_set_spring_hertz(int64_t joint_id, float hertz);
float distance_joint_get_spring_hertz(int64_t joint_id);
void distance_joint_set_spring_damping_ratio(int64_t joint_id, float damping_ratio);
float distance_joint_get_spring_damping_ratio(int64_t joint_id);
void distance_joint_enable_limit(int64_t joint_id, bool enable_limit);
bool distance_joint_is_limit_enabled(int64_t joint_id);
void distance_joint_set_length_range(int64_t joint_id, float min_length, float max_length);
float distance_joint_get_min_length(int64_t joint_id);
float distance_joint_get_max_length(int64_t joint_id);
float distance_joint_get_current_length(int64_t joint_id);
void distance_joint_enable_motor(int64_t joint_id, bool enable_motor);
bool distance_joint_is_motor_enabled(int64_t joint_id);
void distance_joint_set_motor_speed(int64_t joint_id, float motor_speed);
float distance_joint_get_motor_speed(int64_t joint_id);
void distance_joint_set_max_motor_force(int64_t joint_id, float force);
float distance_joint_get_max_motor_force(int64_t joint_id);
float distance_joint_get_motor_force(int64_t joint_id);

// Motor joint
int64_t create_motor_joint(int64_t world_id, const b3MotorJointDef &def);
void motor_joint_set_linear_velocity(int64_t joint_id, b3Vec3 velocity);
b3Vec3 motor_joint_get_linear_velocity(int64_t joint_id);
void motor_joint_set_angular_velocity(int64_t joint_id, b3Vec3 velocity);
b3Vec3 motor_joint_get_angular_velocity(int64_t joint_id);
void motor_joint_set_max_velocity_force(int64_t joint_id, float max_force);
float motor_joint_get_max_velocity_force(int64_t joint_id);
void motor_joint_set_max_velocity_torque(int64_t joint_id, float max_torque);
float motor_joint_get_max_velocity_torque(int64_t joint_id);
void motor_joint_set_linear_hertz(int64_t joint_id, float hertz);
float motor_joint_get_linear_hertz(int64_t joint_id);
void motor_joint_set_linear_damping_ratio(int64_t joint_id, float damping);
float motor_joint_get_linear_damping_ratio(int64_t joint_id);
void motor_joint_set_angular_hertz(int64_t joint_id, float hertz);
float motor_joint_get_angular_hertz(int64_t joint_id);
void motor_joint_set_angular_damping_ratio(int64_t joint_id, float damping);
float motor_joint_get_angular_damping_ratio(int64_t joint_id);
void motor_joint_set_max_spring_force(int64_t joint_id, float max_force);
float motor_joint_get_max_spring_force(int64_t joint_id);
void motor_joint_set_max_spring_torque(int64_t joint_id, float max_torque);
float motor_joint_get_max_spring_torque(int64_t joint_id);

// Mover joint
int64_t create_mover_joint(int64_t world_id, const b3MoverJointDef &def);
void mover_joint_set_linear_velocity(int64_t joint_id, b3Vec3 velocity);
b3Vec3 mover_joint_get_linear_velocity(int64_t joint_id);
void mover_joint_set_max_velocity_force(int64_t joint_id, float max_force);
float mover_joint_get_max_velocity_force(int64_t joint_id);

// Pogo joint
int64_t create_pogo_joint(int64_t world_id, const b3PogoJointDef &def);
void pogo_joint_set_rest_length(int64_t joint_id, float length);
float pogo_joint_get_rest_length(int64_t joint_id);
void pogo_joint_set_spring_hertz(int64_t joint_id, float hertz);
float pogo_joint_get_spring_hertz(int64_t joint_id);
void pogo_joint_set_spring_damping_ratio(int64_t joint_id, float damping_ratio);
float pogo_joint_get_spring_damping_ratio(int64_t joint_id);
void pogo_joint_set_max_tension_force(int64_t joint_id, float force);
float pogo_joint_get_max_tension_force(int64_t joint_id);
void pogo_joint_set_max_compression_force(int64_t joint_id, float force);
float pogo_joint_get_max_compression_force(int64_t joint_id);
void pogo_joint_set_normal(int64_t joint_id, b3Vec3 normal);
b3Vec3 pogo_joint_get_normal(int64_t joint_id);
float pogo_joint_get_current_length(int64_t joint_id);
float pogo_joint_get_current_speed(int64_t joint_id);
float pogo_joint_get_impulse(int64_t joint_id);

// Filter joint
int64_t create_filter_joint(int64_t world_id, const b3FilterJointDef &def);

// Prismatic joint
int64_t create_prismatic_joint(int64_t world_id, const b3PrismaticJointDef &def);
void prismatic_joint_enable_spring(int64_t joint_id, bool enable_spring);
bool prismatic_joint_is_spring_enabled(int64_t joint_id);
void prismatic_joint_set_spring_hertz(int64_t joint_id, float hertz);
float prismatic_joint_get_spring_hertz(int64_t joint_id);
void prismatic_joint_set_spring_damping_ratio(int64_t joint_id, float damping_ratio);
float prismatic_joint_get_spring_damping_ratio(int64_t joint_id);
void prismatic_joint_set_target_translation(int64_t joint_id, float target_translation);
float prismatic_joint_get_target_translation(int64_t joint_id);
void prismatic_joint_enable_limit(int64_t joint_id, bool enable_limit);
bool prismatic_joint_is_limit_enabled(int64_t joint_id);
float prismatic_joint_get_lower_limit(int64_t joint_id);
float prismatic_joint_get_upper_limit(int64_t joint_id);
void prismatic_joint_set_limits(int64_t joint_id, float lower, float upper);
void prismatic_joint_enable_motor(int64_t joint_id, bool enable_motor);
bool prismatic_joint_is_motor_enabled(int64_t joint_id);
void prismatic_joint_set_motor_speed(int64_t joint_id, float motor_speed);
float prismatic_joint_get_motor_speed(int64_t joint_id);
void prismatic_joint_set_max_motor_force(int64_t joint_id, float force);
float prismatic_joint_get_max_motor_force(int64_t joint_id);
float prismatic_joint_get_motor_force(int64_t joint_id);
float prismatic_joint_get_translation(int64_t joint_id);
float prismatic_joint_get_speed(int64_t joint_id);

// Revolute joint
int64_t create_revolute_joint(int64_t world_id, const b3RevoluteJointDef &def);
void revolute_joint_enable_spring(int64_t joint_id, bool enable_spring);
bool revolute_joint_is_spring_enabled(int64_t joint_id);
void revolute_joint_set_spring_hertz(int64_t joint_id, float hertz);
float revolute_joint_get_spring_hertz(int64_t joint_id);
void revolute_joint_set_spring_damping_ratio(int64_t joint_id, float damping_ratio);
float revolute_joint_get_spring_damping_ratio(int64_t joint_id);
void revolute_joint_set_max_spring_torque(int64_t joint_id, float torque);
float revolute_joint_get_max_spring_torque(int64_t joint_id);
void revolute_joint_set_target_angle(int64_t joint_id, float target_radians);
float revolute_joint_get_target_angle(int64_t joint_id);
float revolute_joint_get_angle(int64_t joint_id);
void revolute_joint_enable_limit(int64_t joint_id, bool enable_limit);
bool revolute_joint_is_limit_enabled(int64_t joint_id);
float revolute_joint_get_lower_limit(int64_t joint_id);
float revolute_joint_get_upper_limit(int64_t joint_id);
void revolute_joint_set_limits(int64_t joint_id, float lower_radians, float upper_radians);
void revolute_joint_enable_motor(int64_t joint_id, bool enable_motor);
bool revolute_joint_is_motor_enabled(int64_t joint_id);
void revolute_joint_set_motor_speed(int64_t joint_id, float motor_speed);
float revolute_joint_get_motor_speed(int64_t joint_id);
float revolute_joint_get_motor_torque(int64_t joint_id);
void revolute_joint_set_max_motor_torque(int64_t joint_id, float torque);
float revolute_joint_get_max_motor_torque(int64_t joint_id);

// Spherical joint
int64_t create_spherical_joint(int64_t world_id, const b3SphericalJointDef &def);
void spherical_joint_enable_cone_limit(int64_t joint_id, bool enable_limit);
bool spherical_joint_is_cone_limit_enabled(int64_t joint_id);
float spherical_joint_get_cone_limit(int64_t joint_id);
void spherical_joint_set_cone_limit(int64_t joint_id, float angle_radians);
float spherical_joint_get_cone_angle(int64_t joint_id);
void spherical_joint_enable_twist_limit(int64_t joint_id, bool enable_limit);
bool spherical_joint_is_twist_limit_enabled(int64_t joint_id);
float spherical_joint_get_lower_twist_limit(int64_t joint_id);
float spherical_joint_get_upper_twist_limit(int64_t joint_id);
void spherical_joint_set_twist_limits(int64_t joint_id, float lower_radians, float upper_radians);
float spherical_joint_get_twist_angle(int64_t joint_id);
void spherical_joint_enable_spring(int64_t joint_id, bool enable_spring);
bool spherical_joint_is_spring_enabled(int64_t joint_id);
void spherical_joint_set_spring_hertz(int64_t joint_id, float hertz);
float spherical_joint_get_spring_hertz(int64_t joint_id);
void spherical_joint_set_spring_damping_ratio(int64_t joint_id, float damping_ratio);
float spherical_joint_get_spring_damping_ratio(int64_t joint_id);
void spherical_joint_set_target_rotation(int64_t joint_id, b3Quat target_rotation);
b3Quat spherical_joint_get_target_rotation(int64_t joint_id);
void spherical_joint_enable_motor(int64_t joint_id, bool enable_motor);
bool spherical_joint_is_motor_enabled(int64_t joint_id);
void spherical_joint_set_motor_velocity(int64_t joint_id, b3Vec3 motor_velocity);
b3Vec3 spherical_joint_get_motor_velocity(int64_t joint_id);
b3Vec3 spherical_joint_get_motor_torque(int64_t joint_id);
void spherical_joint_set_max_motor_torque(int64_t joint_id, float torque);
float spherical_joint_get_max_motor_torque(int64_t joint_id);

// Tire joint
int64_t create_tire_joint(int64_t world_id, const b3TireJointDef &def);
void tire_joint_set_contact(int64_t joint_id, b3Vec3 local_point_a, b3Vec3 normal);
b3Vec3 tire_joint_get_normal(int64_t joint_id);
void tire_joint_set_brake_force(int64_t joint_id, float force);
float tire_joint_get_brake_force(int64_t joint_id);
float tire_joint_get_suspension_length(int64_t joint_id);
float tire_joint_get_normal_force(int64_t joint_id);
float tire_joint_get_lateral_force(int64_t joint_id);
float tire_joint_get_rolling_force(int64_t joint_id);
bool tire_joint_is_saturated(int64_t joint_id);
float tire_joint_get_suspension_impulse(int64_t joint_id);
float tire_joint_get_stop_impulse(int64_t joint_id);
float tire_joint_get_lateral_impulse(int64_t joint_id);
float tire_joint_get_rolling_impulse(int64_t joint_id);

// Weld joint
int64_t create_weld_joint(int64_t world_id, const b3WeldJointDef &def);
void weld_joint_set_linear_hertz(int64_t joint_id, float hertz);
float weld_joint_get_linear_hertz(int64_t joint_id);
void weld_joint_set_linear_damping_ratio(int64_t joint_id, float damping_ratio);
float weld_joint_get_linear_damping_ratio(int64_t joint_id);
void weld_joint_set_angular_hertz(int64_t joint_id, float hertz);
float weld_joint_get_angular_hertz(int64_t joint_id);
void weld_joint_set_angular_damping_ratio(int64_t joint_id, float damping_ratio);
float weld_joint_get_angular_damping_ratio(int64_t joint_id);

// Wheel joint
int64_t create_wheel_joint(int64_t world_id, const b3WheelJointDef &def);
void wheel_joint_enable_suspension(int64_t joint_id, bool flag);
bool wheel_joint_is_suspension_enabled(int64_t joint_id);
void wheel_joint_set_suspension_hertz(int64_t joint_id, float hertz);
float wheel_joint_get_suspension_hertz(int64_t joint_id);
void wheel_joint_set_suspension_damping_ratio(int64_t joint_id, float damping_ratio);
float wheel_joint_get_suspension_damping_ratio(int64_t joint_id);
void wheel_joint_enable_suspension_limit(int64_t joint_id, bool flag);
bool wheel_joint_is_suspension_limit_enabled(int64_t joint_id);
float wheel_joint_get_lower_suspension_limit(int64_t joint_id);
float wheel_joint_get_upper_suspension_limit(int64_t joint_id);
void wheel_joint_set_suspension_limits(int64_t joint_id, float lower, float upper);
void wheel_joint_enable_spin_motor(int64_t joint_id, bool flag);
bool wheel_joint_is_spin_motor_enabled(int64_t joint_id);
void wheel_joint_set_spin_motor_speed(int64_t joint_id, float speed);
float wheel_joint_get_spin_motor_speed(int64_t joint_id);
void wheel_joint_set_max_spin_torque(int64_t joint_id, float torque);
float wheel_joint_get_max_spin_torque(int64_t joint_id);
float wheel_joint_get_spin_speed(int64_t joint_id);
float wheel_joint_get_spin_torque(int64_t joint_id);
void wheel_joint_enable_steering(int64_t joint_id, bool flag);
bool wheel_joint_is_steering_enabled(int64_t joint_id);
void wheel_joint_set_steering_hertz(int64_t joint_id, float hertz);
float wheel_joint_get_steering_hertz(int64_t joint_id);
void wheel_joint_set_steering_damping_ratio(int64_t joint_id, float damping_ratio);
float wheel_joint_get_steering_damping_ratio(int64_t joint_id);
void wheel_joint_set_max_steering_torque(int64_t joint_id, float torque);
float wheel_joint_get_max_steering_torque(int64_t joint_id);
void wheel_joint_enable_steering_limit(int64_t joint_id, bool flag);
bool wheel_joint_is_steering_limit_enabled(int64_t joint_id);
float wheel_joint_get_lower_steering_limit(int64_t joint_id);
float wheel_joint_get_upper_steering_limit(int64_t joint_id);
void wheel_joint_set_steering_limits(int64_t joint_id, float lower_radians, float upper_radians);
void wheel_joint_set_target_steering_angle(int64_t joint_id, float radians);
float wheel_joint_get_target_steering_angle(int64_t joint_id);
float wheel_joint_get_steering_angle(int64_t joint_id);
float wheel_joint_get_steering_torque(int64_t joint_id);

// -----------------------------------------------------------------------------
// Casts, Queries, Collisions, Contacts & Mover API
// -----------------------------------------------------------------------------

WorldOverlapResults world_overlap_aabb(int64_t world_id, b3AABB aabb, b3QueryFilter filter, int max_results);
WorldOverlapResults world_overlap_shape(int64_t world_id, b3Pos origin, const std::vector<b3Vec3> &proxy_points, float proxy_radius, b3QueryFilter filter, int max_results);
WorldCastResults world_cast_ray(int64_t world_id, b3Pos origin, b3Vec3 translation, b3QueryFilter filter, int max_results, bool closest_only);
b3RayResult world_cast_ray_closest(int64_t world_id, b3Pos origin, b3Vec3 translation, b3QueryFilter filter);
WorldCastResults world_cast_shape(int64_t world_id, b3Pos origin, const std::vector<b3Vec3> &proxy_points, float proxy_radius, b3Vec3 translation, b3QueryFilter filter, int max_results, bool closest_only);

WorldOverlapResults world_overlap_aabb_static(int64_t world_id, b3AABB aabb, b3QueryFilter filter, int max_results);
WorldOverlapResults world_overlap_shape_static(int64_t world_id, b3Pos origin, const std::vector<b3Vec3> &proxy_points, float proxy_radius, b3QueryFilter filter, int max_results);
WorldCastResults world_cast_ray_static(int64_t world_id, b3Pos origin, b3Vec3 translation, b3QueryFilter filter, int max_results, bool closest_only);
WorldCastResults world_cast_shape_static(int64_t world_id, b3Pos origin, const std::vector<b3Vec3> &proxy_points, float proxy_radius, b3Vec3 translation, b3QueryFilter filter, int max_results, bool closest_only);

float world_cast_mover(int64_t world_id, b3Pos origin, b3Capsule mover, b3Vec3 translation, b3QueryFilter filter, const std::vector<int64_t> &exclude_shapes = {});
std::vector<WorldMoverPlane> world_collide_mover(int64_t world_id, b3Pos origin, b3Capsule mover, b3QueryFilter filter, int max_planes);

bool overlap_sphere(const b3Sphere &shape, b3Transform shape_transform, const std::vector<b3Vec3> &proxy_points, float proxy_radius);
bool overlap_capsule(const b3Capsule &shape, b3Transform shape_transform, const std::vector<b3Vec3> &proxy_points, float proxy_radius);
bool overlap_hull(int64_t hull_handle, b3Transform shape_transform, const std::vector<b3Vec3> &proxy_points, float proxy_radius);
bool overlap_mesh(int64_t mesh_handle, b3Vec3 scale, b3Transform shape_transform, const std::vector<b3Vec3> &proxy_points, float proxy_radius);
bool overlap_height_field(int64_t height_field_handle, b3Transform shape_transform, const std::vector<b3Vec3> &proxy_points, float proxy_radius);
bool overlap_compound(int64_t compound_handle, b3Transform shape_transform, const std::vector<b3Vec3> &proxy_points, float proxy_radius);

b3CastOutput ray_cast_sphere(const b3Sphere &shape, const b3RayCastInput &input);
b3CastOutput ray_cast_hollow_sphere(const b3Sphere &shape, const b3RayCastInput &input);
b3CastOutput ray_cast_capsule(const b3Capsule &shape, const b3RayCastInput &input);
b3CastOutput ray_cast_hull(int64_t hull_handle, const b3RayCastInput &input);
b3CastOutput ray_cast_mesh(int64_t mesh_handle, b3Vec3 scale, const b3RayCastInput &input);
b3CastOutput ray_cast_height_field(int64_t height_field_handle, const b3RayCastInput &input);
b3CastOutput ray_cast_compound(int64_t compound_handle, const b3RayCastInput &input);

b3CastOutput shape_cast_sphere(const b3Sphere &shape, const std::vector<b3Vec3> &proxy_points, float proxy_radius, b3Vec3 translation, float max_fraction, bool can_encroach);
b3CastOutput shape_cast_capsule(const b3Capsule &shape, const std::vector<b3Vec3> &proxy_points, float proxy_radius, b3Vec3 translation, float max_fraction, bool can_encroach);
b3CastOutput shape_cast_hull(int64_t hull_handle, const std::vector<b3Vec3> &proxy_points, float proxy_radius, b3Vec3 translation, float max_fraction, bool can_encroach);
b3CastOutput shape_cast_mesh(int64_t mesh_handle, b3Vec3 scale, const std::vector<b3Vec3> &proxy_points, float proxy_radius, b3Vec3 translation, float max_fraction, bool can_encroach);
b3CastOutput shape_cast_height_field(int64_t height_field_handle, const std::vector<b3Vec3> &proxy_points, float proxy_radius, b3Vec3 translation, float max_fraction, bool can_encroach);
b3CastOutput shape_cast_compound(int64_t compound_handle, const std::vector<b3Vec3> &proxy_points, float proxy_radius, b3Vec3 translation, float max_fraction, bool can_encroach);

std::vector<QueryTriangle> query_mesh(int64_t mesh_handle, b3Vec3 scale, b3AABB bounds, int max_triangles);
std::vector<QueryTriangle> query_height_field(int64_t height_field_handle, b3AABB bounds, int max_triangles);
std::vector<int> query_compound(int64_t compound_handle, b3AABB aabb, int max_results);

ShapeDistanceResult shape_distance(const std::vector<b3Vec3> &points_a, float radius_a, const std::vector<b3Vec3> &points_b, float radius_b, b3Transform transform, bool use_radii, bool collect_simplexes = false);
b3CastOutput shape_cast_pair(const std::vector<b3Vec3> &points_a, float radius_a, const std::vector<b3Vec3> &points_b, float radius_b, b3Transform transform, b3Vec3 translation_b, float max_fraction, bool can_encroach);
b3Transform get_sweep_transform(const b3Sweep &sweep, float time);
b3TOIOutput time_of_impact(const std::vector<b3Vec3> &points_a, float radius_a, const std::vector<b3Vec3> &points_b, float radius_b, const b3Sweep &sweep_a, const b3Sweep &sweep_b, float max_fraction);

OwnedLocalManifold collide_spheres(const b3Sphere &a, const b3Sphere &b, b3Transform transform_b_to_a);
OwnedLocalManifold collide_capsule_and_sphere(const b3Capsule &a, const b3Sphere &b, b3Transform transform_b_to_a);
OwnedLocalManifold collide_hull_and_sphere(int64_t hull_a, const b3Sphere &b, b3Transform transform_b_to_a);
OwnedLocalManifold collide_capsules(const b3Capsule &a, const b3Capsule &b, b3Transform transform_b_to_a);
OwnedLocalManifold collide_hull_and_capsule(int64_t hull_a, const b3Capsule &b, b3Transform transform_b_to_a);
OwnedLocalManifold collide_hulls(int64_t hull_a, int64_t hull_b, b3Transform transform_b_to_a);
OwnedLocalManifold collide_triangle_and_capsule(b3Vec3 v1, b3Vec3 v2, b3Vec3 v3, const b3Capsule &b);
OwnedLocalManifold collide_triangle_and_hull(b3Vec3 v1, b3Vec3 v2, b3Vec3 v3, int64_t hull_b, bool enable_speculative);
OwnedLocalManifold collide_triangle_and_sphere(b3Vec3 v1, b3Vec3 v2, b3Vec3 v3, const b3Sphere &b);
std::vector<b3Manifold> collide_mesh_and_hull(int64_t mesh_handle, b3Vec3 scale, int64_t hull_handle, b3Transform transform_b_to_a, bool enable_speculative, bool handle_ghosts, int capacity = 8);
std::vector<b3Manifold> collide_mesh_and_sphere(int64_t mesh_handle, b3Vec3 scale, const b3Sphere &sphere, b3Transform transform_b_to_a, bool enable_speculative, bool handle_ghosts, int capacity = 8);

b3PlaneSolverResult solve_planes(b3Vec3 target_delta, std::vector<b3CollisionPlane> &planes);
b3Vec3 clip_vector(b3Vec3 vector, const std::vector<b3CollisionPlane> &planes);

bool contact_is_valid(PackedContactId contact_id);
OwnedContactData contact_get_data(PackedContactId contact_id);

// -----------------------------------------------------------------------------
// Dynamic Tree wrapper class (RAII, safe on uninitialized/destroyed tree)
// -----------------------------------------------------------------------------

class DynamicTree {
public:
	DynamicTree() = default;
	~DynamicTree();
	DynamicTree(const DynamicTree &) = delete;
	DynamicTree &operator=(const DynamicTree &) = delete;

	bool create(int proxy_capacity = 16);
	void destroy();
	bool is_valid() const { return created; }

	int create_proxy(b3AABB aabb, uint64_t category_bits, uint64_t user_data);
	void destroy_proxy(int proxy_id);
	void move_proxy(int proxy_id, b3AABB aabb);
	void enlarge_proxy(int proxy_id, b3AABB aabb);
	void set_category_bits(int proxy_id, uint64_t category_bits);
	uint64_t get_category_bits(int proxy_id) const;
	uint64_t get_user_data(int proxy_id) const;
	b3AABB get_aabb(int proxy_id) const;

	TreeQueryResult query(b3AABB aabb, uint64_t mask_bits, bool require_all_bits, int max_results) const;
	TreeClosestResult query_closest(b3Vec3 point, uint64_t mask_bits, bool require_all_bits, float max_distance_sqr) const;
	TreeCastResult ray_cast(const b3RayCastInput &input, uint64_t mask_bits, bool require_all_bits, int max_results) const;
	TreeCastResult box_cast(const b3BoxCastInput &input, uint64_t mask_bits, bool require_all_bits, int max_results) const;

	int get_height() const;
	float get_area_ratio() const;
	b3AABB get_root_bounds() const;
	int get_proxy_count() const;
	int rebuild(bool full_build);
	int get_byte_count() const;
	bool validate() const;
	bool validate_no_moved() const;
	bool save(const std::string &file_name) const;
	bool load(const std::string &file_name, float scale = 1.0f);

private:
	bool is_proxy_valid(int proxy_id) const;
	b3DynamicTree tree = {};
	bool created = false;
};

// -----------------------------------------------------------------------------
// Recording Replay Player wrapper class (RAII, safe on null/destroyed player)
// -----------------------------------------------------------------------------

struct OwnedRecQueryInfo {
	bool valid = false;
	b3RecQueryType type = b3_recQueryOverlapAABB;
	b3QueryFilter filter = {};
	std::string filter_name;
	b3AABB aabb = { b3Vec3_zero, b3Vec3_zero };
	b3Pos origin = b3Pos_zero;
	b3Vec3 translation = b3Vec3_zero;
	int hit_count = 0;
	uint64_t key = 0;
	uint64_t id = 0;
	std::string name;
};

class RecPlayer {
public:
	RecPlayer() = default;
	~RecPlayer();
	RecPlayer(const RecPlayer &) = delete;
	RecPlayer &operator=(const RecPlayer &) = delete;

	bool create(const uint8_t *data, int size, int worker_count = 1);
	void destroy();
	bool is_valid() const { return player != nullptr; }

	bool step_frame();
	void sub_step_frame();
	void restart();
	void seek_frame(int target_frame);

	int64_t get_world_id() const;
	int get_frame() const;
	int get_frame_count() const;
	bool is_at_end() const;
	bool is_at_pre_step() const;
	bool has_diverged() const;
	b3RecPlayerInfo get_info() const;
	int get_diverge_frame() const;

	void set_worker_count(int count);
	void set_keyframe_policy(size_t budget_bytes, int min_interval_frames);
	size_t get_keyframe_budget() const;
	int get_keyframe_min_interval() const;
	int get_keyframe_interval() const;
	size_t get_keyframe_bytes() const;

	int get_body_count() const;
	int64_t get_body_id(int index) const;

	void enable_debug_shape_tracking();
	int get_tracked_debug_shape_count() const;
	DebugDrawData draw_frame_queries(const b3DebugDraw &options, int query_index = -1, int selected_index = -1);

	int get_frame_query_count() const;
	OwnedRecQueryInfo get_frame_query(int index) const;
	b3RecQueryHit get_frame_query_hit(int query_index, int hit_index) const;

private:
	struct TrackedDebugShape {
		int64_t shape_id = 0;
		b3ShapeType type = b3_shapeTypeCount;
	};
	static void *create_debug_shape_cb(const b3DebugShape *debug_shape, void *user_context);
	static void destroy_debug_shape_cb(void *user_shape, void *user_context);

	b3RecPlayer *player = nullptr;
	int tracked_shape_count = 0;
};

} // namespace b3n
