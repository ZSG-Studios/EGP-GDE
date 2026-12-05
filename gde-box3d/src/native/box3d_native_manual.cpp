// Hand-written part of the Box3D native API; see box3d_native_manual.h.
#include "native/box3d_native_manual.h"

#include "native/box3d_native_convert.h"
#include "native/box3d_native.gen.h"

#include "../box3d_globals.h"
#include "../box3d_physics_server_3d.h"
#include "../bodies/box3d_area_3d.h"
#include "../bodies/box3d_body_3d.h"
#include "../bodies/box3d_collision_object_3d.h"
#include "../joints/box3d_joint_3d.h"
#include "../shapes/box3d_shape_instance.h"
#include "../spaces/box3d_space_3d.h"

#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/plane.hpp>
#include <godot_cpp/variant/string.hpp>

#include <string>
#include <vector>

using namespace godot;

namespace {

const Box3DPhysicsServer3D *server() {
	return Box3DPhysicsServer3D::get_singleton();
}

std::vector<b3CollisionPlane> planes_from(const TypedArray<Dictionary> &p_planes) {
	std::vector<b3CollisionPlane> planes;
	for (int i = 0; i < p_planes.size(); i++) {
		planes.push_back(b3n_gd::dict_to_collision_plane(p_planes[i]));
	}
	return planes;
}

TypedArray<Dictionary> planes_to(const std::vector<b3CollisionPlane> &p_planes) {
	TypedArray<Dictionary> out;
	for (const b3CollisionPlane &plane : p_planes) {
		out.push_back(b3n_gd::collision_plane_to_dict(plane));
	}
	return out;
}

} // namespace

// --- RID converters -------------------------------------------------------------------------

int64_t Box3DNative::world_id_from_rid(const RID &p_space) const {
	const Box3DSpace3D *space = server() ? server()->get_space(p_space) : nullptr;
	return space ? b3n::pack_world_id(space->get_world_id()) : 0;
}

int64_t Box3DNative::body_id_from_rid(const RID &p_body) const {
	const Box3DBody3D *body = server() ? server()->get_body(p_body) : nullptr;
	return body ? b3n::pack_body_id(body->get_body_id()) : 0;
}

int64_t Box3DNative::area_id_from_rid(const RID &p_area) const {
	const Box3DArea3D *area = server() ? server()->get_area(p_area) : nullptr;
	return area ? b3n::pack_body_id(area->get_body_id()) : 0;
}

int64_t Box3DNative::shape_id_from_rid(const RID &p_body_or_area, int32_t p_index) const {
	const Box3DCollisionObject3D *object = server()->get_body(p_body_or_area);
	if (!object) {
		object = server()->get_area(p_body_or_area);
	}
	if (!object || p_index < 0 || p_index >= object->get_shape_count()) {
		return 0;
	}
	const LocalVector<b3ShapeId> &ids = object->get_shapes()[p_index]->get_shape_ids();
	return ids.size() > 0 ? b3n::pack_shape_id(ids[0]) : 0;
}

int64_t Box3DNative::joint_id_from_rid(const RID &p_joint) const {
	const Box3DJoint3D *joint = server() ? server()->get_joint(p_joint) : nullptr;
	return joint ? b3n::pack_joint_id(joint->get_joint_id()) : 0;
}

// --- Out-parameter functions ----------------------------------------------------------------

Vector2 Box3DNative::get_milliseconds_and_reset(int64_t p_ticks) {
	uint64_t ticks = static_cast<uint64_t>(p_ticks);
	const float ms = b3n::get_milliseconds_and_reset(ticks);
	return Vector2(ms, static_cast<float>(static_cast<double>(ticks)));
}

Vector2 Box3DNative::compute_cos_sin(float p_radians) {
	const b3CosSin cs = b3n::compute_cos_sin(p_radians);
	return Vector2(cs.cosine, cs.sine);
}

bool Box3DNative::validate_replay(const PackedByteArray &p_data, int p_worker_count) {
	return b3n::validate_replay(p_data.ptr(), static_cast<int>(p_data.size()), p_worker_count);
}

int64_t Box3DNative::compound_from_bytes(const PackedByteArray &p_bytes) {
	return b3n::register_compound_from_bytes(p_bytes.ptr(), static_cast<int>(p_bytes.size()));
}

int64_t Box3DNative::validate_compound(const PackedByteArray &p_bytes) {
	return b3n::validate_compound(p_bytes.ptr(), static_cast<int>(p_bytes.size()));
}

Dictionary Box3DNative::get_compound_capsule(int64_t p_compound_handle, int p_index) {
	bool valid = false;
	const b3CompoundCapsule capsule = b3n::get_compound_capsule(p_compound_handle, p_index, &valid);
	Dictionary out = b3n_gd::compound_capsule_to_dict(capsule, valid);
	out["valid"] = valid;
	return out;
}

Dictionary Box3DNative::get_compound_sphere(int64_t p_compound_handle, int p_index) {
	bool valid = false;
	const b3CompoundSphere sphere = b3n::get_compound_sphere(p_compound_handle, p_index, &valid);
	Dictionary out = b3n_gd::compound_sphere_to_dict(sphere, valid);
	out["valid"] = valid;
	return out;
}

bool Box3DNative::contact_is_valid(const PackedInt32Array &p_contact_id) {
	return b3n::contact_is_valid(b3n_gd::gd_to_contact_id(p_contact_id));
}

Dictionary Box3DNative::contact_get_data(const PackedInt32Array &p_contact_id) {
	return b3n_gd::contact_data_to_dict(b3n::contact_get_data(b3n_gd::gd_to_contact_id(p_contact_id)));
}

Dictionary Box3DNative::body_get_closest_point(int64_t p_body_id, Vector3 p_target) {
	const b3n::ClosestPointResult result = b3n::body_get_closest_point(p_body_id, to_box3d(p_target));
	Dictionary out;
	out["distance"] = result.distance;
	out["point"] = to_godot(result.point);
	out["valid"] = result.valid;
	return out;
}

Dictionary Box3DNative::shape_get_mesh(int64_t p_shape_id) {
	const b3n::ShapeMeshInfo info = b3n::shape_get_mesh(p_shape_id);
	Dictionary out;
	out["mesh_handle"] = info.mesh_handle;
	out["scale"] = to_godot(info.scale);
	out["valid"] = info.valid;
	return out;
}

void Box3DNative::world_dump_memory_stats(int64_t p_world_id) {
	b3n::world_dump_memory_stats(p_world_id);
}

bool Box3DNative::destroy_hull(int64_t p_hull_handle) {
	return b3n::destroy_hull_handle(p_hull_handle);
}

bool Box3DNative::destroy_mesh(int64_t p_mesh_handle) {
	return b3n::destroy_mesh_handle(p_mesh_handle);
}

bool Box3DNative::destroy_height_field(int64_t p_height_field_handle) {
	return b3n::destroy_height_field_handle(p_height_field_handle);
}

bool Box3DNative::destroy_compound(int64_t p_compound_handle) {
	return b3n::destroy_compound_handle(p_compound_handle);
}

bool Box3DNative::destroy_recording_handle(int64_t p_recording_handle) {
	return b3n::destroy_recording_handle(p_recording_handle);
}

void Box3DNative::cleanup_all_handles() {
	b3n::cleanup_all_handles();
}

Dictionary Box3DNative::solve_planes(Vector3 p_target_delta, TypedArray<Dictionary> p_planes) {
	std::vector<b3CollisionPlane> planes = planes_from(p_planes);
	const b3PlaneSolverResult result = b3n::solve_planes(to_box3d(p_target_delta), planes);
	Dictionary out = b3n_gd::plane_solver_result_to_dict(result, planes);
	out["planes"] = planes_to(planes);
	return out;
}

Vector3 Box3DNative::clip_vector(Vector3 p_vector, TypedArray<Dictionary> p_planes) {
	return to_godot(b3n::clip_vector(to_box3d(p_vector), planes_from(p_planes)));
}

void Box3DNative::_bind_manual_methods() {
	ClassDB::bind_method(D_METHOD("world_id_from_rid", "space"), &Box3DNative::world_id_from_rid);
	ClassDB::bind_method(D_METHOD("body_id_from_rid", "body"), &Box3DNative::body_id_from_rid);
	ClassDB::bind_method(D_METHOD("area_id_from_rid", "area"), &Box3DNative::area_id_from_rid);
	ClassDB::bind_method(D_METHOD("shape_id_from_rid", "body_or_area", "index"), &Box3DNative::shape_id_from_rid, DEFVAL(0));
	ClassDB::bind_method(D_METHOD("joint_id_from_rid", "joint"), &Box3DNative::joint_id_from_rid);

	ClassDB::bind_method(D_METHOD("get_milliseconds_and_reset", "ticks"), &Box3DNative::get_milliseconds_and_reset);
	ClassDB::bind_method(D_METHOD("compute_cos_sin", "radians"), &Box3DNative::compute_cos_sin);
	ClassDB::bind_method(D_METHOD("validate_replay", "data", "worker_count"), &Box3DNative::validate_replay, DEFVAL(1));
	ClassDB::bind_method(D_METHOD("compound_from_bytes", "bytes"), &Box3DNative::compound_from_bytes);
	ClassDB::bind_method(D_METHOD("validate_compound", "bytes"), &Box3DNative::validate_compound);
	ClassDB::bind_method(D_METHOD("get_compound_capsule", "compound_handle", "index"), &Box3DNative::get_compound_capsule);
	ClassDB::bind_method(D_METHOD("get_compound_sphere", "compound_handle", "index"), &Box3DNative::get_compound_sphere);
	ClassDB::bind_method(D_METHOD("contact_is_valid", "contact_id"), &Box3DNative::contact_is_valid);
	ClassDB::bind_method(D_METHOD("contact_get_data", "contact_id"), &Box3DNative::contact_get_data);
	ClassDB::bind_method(D_METHOD("body_get_closest_point", "body_id", "target"), &Box3DNative::body_get_closest_point);
	ClassDB::bind_method(D_METHOD("shape_get_mesh", "shape_id"), &Box3DNative::shape_get_mesh);
	ClassDB::bind_method(D_METHOD("world_dump_memory_stats", "world_id"), &Box3DNative::world_dump_memory_stats);
	ClassDB::bind_method(D_METHOD("destroy_hull", "hull_handle"), &Box3DNative::destroy_hull);
	ClassDB::bind_method(D_METHOD("destroy_mesh", "mesh_handle"), &Box3DNative::destroy_mesh);
	ClassDB::bind_method(D_METHOD("destroy_height_field", "height_field_handle"), &Box3DNative::destroy_height_field);
	ClassDB::bind_method(D_METHOD("destroy_compound", "compound_handle"), &Box3DNative::destroy_compound);
	ClassDB::bind_method(D_METHOD("destroy_recording_handle", "recording_handle"), &Box3DNative::destroy_recording_handle);
	ClassDB::bind_method(D_METHOD("cleanup_all_handles"), &Box3DNative::cleanup_all_handles);
	ClassDB::bind_method(D_METHOD("solve_planes", "target_delta", "planes"), &Box3DNative::solve_planes);
	ClassDB::bind_method(D_METHOD("clip_vector", "vector", "planes"), &Box3DNative::clip_vector);
}

// --- Box3DDynamicTree -----------------------------------------------------------------------

Box3DDynamicTree::~Box3DDynamicTree() {
	tree.destroy();
}

bool Box3DDynamicTree::create(int p_proxy_capacity) {
	return tree.create(p_proxy_capacity);
}

void Box3DDynamicTree::destroy() {
	tree.destroy();
}

bool Box3DDynamicTree::is_valid() const {
	return tree.is_valid();
}

int Box3DDynamicTree::create_proxy(AABB p_aabb, int64_t p_category_bits, int64_t p_user_data) {
	return tree.create_proxy(to_box3d(p_aabb), static_cast<uint64_t>(p_category_bits), static_cast<uint64_t>(p_user_data));
}

bool Box3DDynamicTree::destroy_proxy(int p_proxy_id) {
	tree.destroy_proxy(p_proxy_id);
	return true;
}

bool Box3DDynamicTree::move_proxy(int p_proxy_id, AABB p_aabb) {
	tree.move_proxy(p_proxy_id, to_box3d(p_aabb));
	return true;
}

bool Box3DDynamicTree::enlarge_proxy(int p_proxy_id, AABB p_aabb) {
	tree.enlarge_proxy(p_proxy_id, to_box3d(p_aabb));
	return true;
}

bool Box3DDynamicTree::set_category_bits(int p_proxy_id, int64_t p_category_bits) {
	tree.set_category_bits(p_proxy_id, static_cast<uint64_t>(p_category_bits));
	return true;
}

int64_t Box3DDynamicTree::get_category_bits(int p_proxy_id) const {
	return static_cast<int64_t>(tree.get_category_bits(p_proxy_id));
}

int64_t Box3DDynamicTree::get_user_data(int p_proxy_id) const {
	return static_cast<int64_t>(tree.get_user_data(p_proxy_id));
}

AABB Box3DDynamicTree::get_aabb(int p_proxy_id) const {
	return to_godot(tree.get_aabb(p_proxy_id));
}

Dictionary Box3DDynamicTree::query(AABB p_aabb, int64_t p_mask_bits, bool p_require_all_bits, int p_max_results) const {
	return b3n_gd::tree_query_result_to_dict(tree.query(to_box3d(p_aabb), static_cast<uint64_t>(p_mask_bits), p_require_all_bits, p_max_results));
}

Dictionary Box3DDynamicTree::query_closest(Vector3 p_point, int64_t p_mask_bits, bool p_require_all_bits, float p_max_distance_sqr) const {
	return b3n_gd::tree_closest_result_to_dict(tree.query_closest(to_box3d(p_point), static_cast<uint64_t>(p_mask_bits), p_require_all_bits, p_max_distance_sqr));
}

Dictionary Box3DDynamicTree::ray_cast(Vector3 p_origin, Vector3 p_translation, int64_t p_mask_bits, bool p_require_all_bits, int p_max_results, float p_max_fraction) const {
	b3RayCastInput input = {};
	input.origin = to_box3d(p_origin);
	input.translation = to_box3d(p_translation);
	input.maxFraction = p_max_fraction;
	return b3n_gd::tree_cast_result_to_dict(tree.ray_cast(input, static_cast<uint64_t>(p_mask_bits), p_require_all_bits, p_max_results));
}

Dictionary Box3DDynamicTree::box_cast(AABB p_box, Vector3 p_translation, int64_t p_mask_bits, bool p_require_all_bits, int p_max_results) const {
	b3BoxCastInput input = {};
	input.box = to_box3d(p_box);
	input.translation = to_box3d(p_translation);
	input.maxFraction = 1.0f;
	return b3n_gd::tree_cast_result_to_dict(tree.box_cast(input, static_cast<uint64_t>(p_mask_bits), p_require_all_bits, p_max_results));
}

int Box3DDynamicTree::get_height() const {
	return tree.get_height();
}

float Box3DDynamicTree::get_area_ratio() const {
	return tree.get_area_ratio();
}

AABB Box3DDynamicTree::get_root_bounds() const {
	return to_godot(tree.get_root_bounds());
}

int Box3DDynamicTree::get_proxy_count() const {
	return tree.get_proxy_count();
}

int Box3DDynamicTree::rebuild(bool p_full_build) {
	return tree.rebuild(p_full_build);
}

int Box3DDynamicTree::get_byte_count() const {
	return tree.get_byte_count();
}

bool Box3DDynamicTree::validate() const {
	return tree.validate();
}

bool Box3DDynamicTree::validate_no_moved() const {
	return tree.validate_no_moved();
}

bool Box3DDynamicTree::save(const String &p_file_name) const {
	return tree.save(std::string(p_file_name.utf8().get_data()));
}

bool Box3DDynamicTree::load(const String &p_file_name, float p_scale) {
	return tree.load(std::string(p_file_name.utf8().get_data()), p_scale);
}

void Box3DDynamicTree::_bind_methods() {
	ClassDB::bind_method(D_METHOD("create", "proxy_capacity"), &Box3DDynamicTree::create, DEFVAL(16));
	ClassDB::bind_method(D_METHOD("destroy"), &Box3DDynamicTree::destroy);
	ClassDB::bind_method(D_METHOD("is_valid"), &Box3DDynamicTree::is_valid);
	ClassDB::bind_method(D_METHOD("create_proxy", "aabb", "category_bits", "user_data"), &Box3DDynamicTree::create_proxy);
	ClassDB::bind_method(D_METHOD("destroy_proxy", "proxy_id"), &Box3DDynamicTree::destroy_proxy);
	ClassDB::bind_method(D_METHOD("move_proxy", "proxy_id", "aabb"), &Box3DDynamicTree::move_proxy);
	ClassDB::bind_method(D_METHOD("enlarge_proxy", "proxy_id", "aabb"), &Box3DDynamicTree::enlarge_proxy);
	ClassDB::bind_method(D_METHOD("set_category_bits", "proxy_id", "category_bits"), &Box3DDynamicTree::set_category_bits);
	ClassDB::bind_method(D_METHOD("get_category_bits", "proxy_id"), &Box3DDynamicTree::get_category_bits);
	ClassDB::bind_method(D_METHOD("get_user_data", "proxy_id"), &Box3DDynamicTree::get_user_data);
	ClassDB::bind_method(D_METHOD("get_aabb", "proxy_id"), &Box3DDynamicTree::get_aabb);
	ClassDB::bind_method(D_METHOD("query", "aabb", "mask_bits", "require_all_bits", "max_results"), &Box3DDynamicTree::query, DEFVAL(0));
	ClassDB::bind_method(D_METHOD("query_closest", "point", "mask_bits", "require_all_bits", "max_distance_sqr"), &Box3DDynamicTree::query_closest, DEFVAL(3.4e38f));
	ClassDB::bind_method(D_METHOD("ray_cast", "origin", "translation", "mask_bits", "require_all_bits", "max_results", "max_fraction"), &Box3DDynamicTree::ray_cast, DEFVAL(0), DEFVAL(1.0f));
	ClassDB::bind_method(D_METHOD("box_cast", "box", "translation", "mask_bits", "require_all_bits", "max_results"), &Box3DDynamicTree::box_cast, DEFVAL(0));
	ClassDB::bind_method(D_METHOD("get_height"), &Box3DDynamicTree::get_height);
	ClassDB::bind_method(D_METHOD("get_area_ratio"), &Box3DDynamicTree::get_area_ratio);
	ClassDB::bind_method(D_METHOD("get_root_bounds"), &Box3DDynamicTree::get_root_bounds);
	ClassDB::bind_method(D_METHOD("get_proxy_count"), &Box3DDynamicTree::get_proxy_count);
	ClassDB::bind_method(D_METHOD("rebuild", "full_build"), &Box3DDynamicTree::rebuild, DEFVAL(true));
	ClassDB::bind_method(D_METHOD("get_byte_count"), &Box3DDynamicTree::get_byte_count);
	ClassDB::bind_method(D_METHOD("validate"), &Box3DDynamicTree::validate);
	ClassDB::bind_method(D_METHOD("validate_no_moved"), &Box3DDynamicTree::validate_no_moved);
	ClassDB::bind_method(D_METHOD("save", "file_name"), &Box3DDynamicTree::save);
	ClassDB::bind_method(D_METHOD("load", "file_name", "scale"), &Box3DDynamicTree::load, DEFVAL(1.0f));
}

// --- Box3DReplayPlayer ----------------------------------------------------------------------

Box3DReplayPlayer::~Box3DReplayPlayer() {
	player.destroy();
}

bool Box3DReplayPlayer::create(const PackedByteArray &p_data, int p_worker_count) {
	return player.create(p_data.ptr(), static_cast<int>(p_data.size()), p_worker_count);
}

void Box3DReplayPlayer::destroy() {
	player.destroy();
}

bool Box3DReplayPlayer::is_valid() const {
	return player.is_valid();
}

bool Box3DReplayPlayer::step_frame() {
	return player.step_frame();
}

void Box3DReplayPlayer::sub_step_frame() {
	player.sub_step_frame();
}

void Box3DReplayPlayer::restart() {
	player.restart();
}

void Box3DReplayPlayer::seek_frame(int p_target_frame) {
	player.seek_frame(p_target_frame);
}

int64_t Box3DReplayPlayer::get_world_id() const {
	return player.get_world_id();
}

int Box3DReplayPlayer::get_frame() const {
	return player.get_frame();
}

int Box3DReplayPlayer::get_frame_count() const {
	return player.get_frame_count();
}

bool Box3DReplayPlayer::is_at_end() const {
	return player.is_at_end();
}

bool Box3DReplayPlayer::is_at_pre_step() const {
	return player.is_at_pre_step();
}

bool Box3DReplayPlayer::has_diverged() const {
	return player.has_diverged();
}

Dictionary Box3DReplayPlayer::get_info() const {
	return b3n_gd::rec_player_info_to_dict(player.get_info());
}

int Box3DReplayPlayer::get_diverge_frame() const {
	return player.get_diverge_frame();
}

void Box3DReplayPlayer::set_worker_count(int p_count) {
	player.set_worker_count(p_count);
}

void Box3DReplayPlayer::set_keyframe_policy(int64_t p_budget_bytes, int p_min_interval_frames) {
	player.set_keyframe_policy(static_cast<size_t>(p_budget_bytes), p_min_interval_frames);
}

int64_t Box3DReplayPlayer::get_keyframe_budget() const {
	return static_cast<int64_t>(player.get_keyframe_budget());
}

int Box3DReplayPlayer::get_keyframe_min_interval() const {
	return player.get_keyframe_min_interval();
}

int Box3DReplayPlayer::get_keyframe_interval() const {
	return player.get_keyframe_interval();
}

int64_t Box3DReplayPlayer::get_keyframe_bytes() const {
	return static_cast<int64_t>(player.get_keyframe_bytes());
}

int Box3DReplayPlayer::get_body_count() const {
	return player.get_body_count();
}

int64_t Box3DReplayPlayer::get_body_id(int p_index) const {
	return player.get_body_id(p_index);
}

void Box3DReplayPlayer::enable_debug_shape_tracking() {
	player.enable_debug_shape_tracking();
}

int Box3DReplayPlayer::get_tracked_debug_shape_count() const {
	return player.get_tracked_debug_shape_count();
}

Dictionary Box3DReplayPlayer::draw_frame_queries(Dictionary p_options, int p_query_index, int p_selected_index) {
	return b3n_gd::debug_draw_data_to_dict(player.draw_frame_queries(b3n_gd::dict_to_debug_draw(p_options), p_query_index, p_selected_index));
}

int Box3DReplayPlayer::get_frame_query_count() const {
	return player.get_frame_query_count();
}

Dictionary Box3DReplayPlayer::get_frame_query(int p_index) const {
	return b3n_gd::rec_query_info_to_dict(player.get_frame_query(p_index));
}

Dictionary Box3DReplayPlayer::get_frame_query_hit(int p_query_index, int p_hit_index) const {
	return b3n_gd::rec_query_hit_to_dict(player.get_frame_query_hit(p_query_index, p_hit_index));
}

void Box3DReplayPlayer::_bind_methods() {
	ClassDB::bind_method(D_METHOD("create", "data", "worker_count"), &Box3DReplayPlayer::create, DEFVAL(1));
	ClassDB::bind_method(D_METHOD("destroy"), &Box3DReplayPlayer::destroy);
	ClassDB::bind_method(D_METHOD("is_valid"), &Box3DReplayPlayer::is_valid);
	ClassDB::bind_method(D_METHOD("step_frame"), &Box3DReplayPlayer::step_frame);
	ClassDB::bind_method(D_METHOD("sub_step_frame"), &Box3DReplayPlayer::sub_step_frame);
	ClassDB::bind_method(D_METHOD("restart"), &Box3DReplayPlayer::restart);
	ClassDB::bind_method(D_METHOD("seek_frame", "target_frame"), &Box3DReplayPlayer::seek_frame);
	ClassDB::bind_method(D_METHOD("get_world_id"), &Box3DReplayPlayer::get_world_id);
	ClassDB::bind_method(D_METHOD("get_frame"), &Box3DReplayPlayer::get_frame);
	ClassDB::bind_method(D_METHOD("get_frame_count"), &Box3DReplayPlayer::get_frame_count);
	ClassDB::bind_method(D_METHOD("is_at_end"), &Box3DReplayPlayer::is_at_end);
	ClassDB::bind_method(D_METHOD("is_at_pre_step"), &Box3DReplayPlayer::is_at_pre_step);
	ClassDB::bind_method(D_METHOD("has_diverged"), &Box3DReplayPlayer::has_diverged);
	ClassDB::bind_method(D_METHOD("get_info"), &Box3DReplayPlayer::get_info);
	ClassDB::bind_method(D_METHOD("get_diverge_frame"), &Box3DReplayPlayer::get_diverge_frame);
	ClassDB::bind_method(D_METHOD("set_worker_count", "count"), &Box3DReplayPlayer::set_worker_count);
	ClassDB::bind_method(D_METHOD("set_keyframe_policy", "budget_bytes", "min_interval_frames"), &Box3DReplayPlayer::set_keyframe_policy);
	ClassDB::bind_method(D_METHOD("get_keyframe_budget"), &Box3DReplayPlayer::get_keyframe_budget);
	ClassDB::bind_method(D_METHOD("get_keyframe_min_interval"), &Box3DReplayPlayer::get_keyframe_min_interval);
	ClassDB::bind_method(D_METHOD("get_keyframe_interval"), &Box3DReplayPlayer::get_keyframe_interval);
	ClassDB::bind_method(D_METHOD("get_keyframe_bytes"), &Box3DReplayPlayer::get_keyframe_bytes);
	ClassDB::bind_method(D_METHOD("get_body_count"), &Box3DReplayPlayer::get_body_count);
	ClassDB::bind_method(D_METHOD("get_body_id", "index"), &Box3DReplayPlayer::get_body_id);
	ClassDB::bind_method(D_METHOD("enable_debug_shape_tracking"), &Box3DReplayPlayer::enable_debug_shape_tracking);
	ClassDB::bind_method(D_METHOD("get_tracked_debug_shape_count"), &Box3DReplayPlayer::get_tracked_debug_shape_count);
	ClassDB::bind_method(D_METHOD("draw_frame_queries", "options", "query_index", "selected_index"), &Box3DReplayPlayer::draw_frame_queries, DEFVAL(-1), DEFVAL(-1));
	ClassDB::bind_method(D_METHOD("get_frame_query_count"), &Box3DReplayPlayer::get_frame_query_count);
	ClassDB::bind_method(D_METHOD("get_frame_query", "index"), &Box3DReplayPlayer::get_frame_query);
	ClassDB::bind_method(D_METHOD("get_frame_query_hit", "query_index", "hit_index"), &Box3DReplayPlayer::get_frame_query_hit);
}
