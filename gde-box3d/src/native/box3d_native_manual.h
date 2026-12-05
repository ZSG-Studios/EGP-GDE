// Hand-written part of the Box3D native API: RID converters, functions with out-parameters, and the two
// stateful wrappers (dynamic tree, replay player). box3d_native.gen.h holds the generated rest.
#pragma once

#include "box3d_native_core.h"

#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/rid.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/vector3.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/aabb.hpp>
#include <godot_cpp/variant/plane.hpp>
#include <godot_cpp/variant/string.hpp>
#include <godot_cpp/variant/packed_float32_array.hpp>
#include <godot_cpp/variant/packed_byte_array.hpp>
#include <godot_cpp/variant/packed_int32_array.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>
#include <godot_cpp/variant/typed_array.hpp>
#include <godot_cpp/variant/vector2.hpp>
#include <godot_cpp/variant/vector3.hpp>

namespace b3n_gd {
// Builds a ray cast input from a Dictionary with "origin" (Vector3), "translation" (Vector3) and
// "max_fraction" (float, default 1).
inline b3RayCastInput dict_to_ray_cast_input(const godot::Dictionary &p_d) {
	b3RayCastInput input = {};
	const godot::Vector3 origin = p_d.get("origin", godot::Vector3());
	const godot::Vector3 translation = p_d.get("translation", godot::Vector3());
	input.origin = { (float)origin.x, (float)origin.y, (float)origin.z };
	input.translation = { (float)translation.x, (float)translation.y, (float)translation.z };
	input.maxFraction = (float)double(p_d.get("max_fraction", 1.0));
	return input;
}

} // namespace b3n_gd

namespace godot {

// Hand-written Box3DNative members are declared in box3d_native_manual_decl.inc and defined in
// box3d_native_manual.cpp; the two wrapper classes below live here.

// Standalone broad-phase tree (b3DynamicTree), independent of any world.
class Box3DDynamicTree : public RefCounted {
	GDCLASS(Box3DDynamicTree, RefCounted);
	b3n::DynamicTree tree;

public:
	bool create(int p_proxy_capacity = 16);
	void destroy();
	bool is_valid() const;

	int create_proxy(AABB p_aabb, int64_t p_category_bits, int64_t p_user_data);
	bool destroy_proxy(int p_proxy_id);
	bool move_proxy(int p_proxy_id, AABB p_aabb);
	bool enlarge_proxy(int p_proxy_id, AABB p_aabb);
	bool set_category_bits(int p_proxy_id, int64_t p_category_bits);
	int64_t get_category_bits(int p_proxy_id) const;
	int64_t get_user_data(int p_proxy_id) const;
	AABB get_aabb(int p_proxy_id) const;

	Dictionary query(AABB p_aabb, int64_t p_mask_bits, bool p_require_all_bits, int p_max_results = 0) const;
	Dictionary query_closest(Vector3 p_point, int64_t p_mask_bits, bool p_require_all_bits, float p_max_distance_sqr = 3.4e38f) const;
	Dictionary ray_cast(Vector3 p_origin, Vector3 p_translation, int64_t p_mask_bits, bool p_require_all_bits, int p_max_results = 0, float p_max_fraction = 1.0f) const;
	Dictionary box_cast(AABB p_box, Vector3 p_translation, int64_t p_mask_bits, bool p_require_all_bits, int p_max_results = 0) const;

	int get_height() const;
	float get_area_ratio() const;
	AABB get_root_bounds() const;
	int get_proxy_count() const;
	int rebuild(bool p_full_build = true);
	int get_byte_count() const;
	bool validate() const;
	bool validate_no_moved() const;
	bool save(const String &p_file_name) const;
	bool load(const String &p_file_name, float p_scale = 1.0f);

protected:
	static void _bind_methods();

	~Box3DDynamicTree() override;
};

// Replays a recording made with world_start_recording / world_stop_recording.
class Box3DReplayPlayer : public RefCounted {
	GDCLASS(Box3DReplayPlayer, RefCounted);
	b3n::RecPlayer player;

public:
	bool create(const PackedByteArray &p_data, int p_worker_count = 1);
	void destroy();
	bool is_valid() const;

	bool step_frame();
	void sub_step_frame();
	void restart();
	void seek_frame(int p_target_frame);

	int64_t get_world_id() const;
	int get_frame() const;
	int get_frame_count() const;
	bool is_at_end() const;
	bool is_at_pre_step() const;
	bool has_diverged() const;
	Dictionary get_info() const;
	int get_diverge_frame() const;

	void set_worker_count(int p_count);
	void set_keyframe_policy(int64_t p_budget_bytes, int p_min_interval_frames);
	int64_t get_keyframe_budget() const;
	int get_keyframe_min_interval() const;
	int get_keyframe_interval() const;
	int64_t get_keyframe_bytes() const;

	int get_body_count() const;
	int64_t get_body_id(int p_index) const;

	void enable_debug_shape_tracking();
	int get_tracked_debug_shape_count() const;
	Dictionary draw_frame_queries(Dictionary p_options, int p_query_index = -1, int p_selected_index = -1);

	int get_frame_query_count() const;
	Dictionary get_frame_query(int p_index) const;
	Dictionary get_frame_query_hit(int p_query_index, int p_hit_index) const;

protected:
	static void _bind_methods();

	~Box3DReplayPlayer() override;
};

} // namespace godot
