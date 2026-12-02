#pragma once

#include "box2d_native_convert.h"

#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/rid.hpp>

#include <unordered_map>

using namespace godot;

class Box2DNative : public RefCounted {
	GDCLASS(Box2DNative, RefCounted);

public:
	enum BodyType {
		BODY_STATIC = b2_staticBody,
		BODY_KINEMATIC = b2_kinematicBody,
		BODY_DYNAMIC = b2_dynamicBody,
	};

	enum ShapeType {
		SHAPE_CIRCLE = b2_circleShape,
		SHAPE_CAPSULE = b2_capsuleShape,
		SHAPE_SEGMENT = b2_segmentShape,
		SHAPE_POLYGON = b2_polygonShape,
		SHAPE_CHAIN_SEGMENT = b2_chainSegmentShape,
	};

	enum JointType {
		JOINT_DISTANCE = b2_distanceJoint,
		JOINT_FILTER = b2_filterJoint,
		JOINT_MOTOR = b2_motorJoint,
		JOINT_MOVER = b2_moverJoint,
		JOINT_POGO = b2_pogoJoint,
		JOINT_PRISMATIC = b2_prismaticJoint,
		JOINT_REVOLUTE = b2_revoluteJoint,
		JOINT_WELD = b2_weldJoint,
		JOINT_WHEEL = b2_wheelJoint,
		JOINT_MOTION_LOCK = b2_motionLockJoint,
	};

	enum TOIState {
		TOI_UNKNOWN = b2_toiStateUnknown,
		TOI_FAILED = b2_toiStateFailed,
		TOI_OVERLAPPED = b2_toiStateOverlapped,
		TOI_HIT = b2_toiStateHit,
		TOI_SEPARATED = b2_toiStateSeparated,
	};

	enum ChainStatus {
		CHAIN_SUCCESS = b2_chainStatusSuccess,
		CHAIN_CORNER_TOUCH = b2_chainStatusCornerTouch,
		CHAIN_OVERLAP = b2_chainStatusOverlap,
	};

	enum MotionLockAxis {
		AXIS_X = 0,
		AXIS_Y = 1,
	};

	Box2DNative() = default;
	~Box2DNative() override = default;

	// --- RID converters ---
	int64_t world_id(const RID &p_space);
	int64_t body_world_id(const RID &p_body);
	int64_t body_id(const RID &p_body) const;
	int64_t shape_id(const RID &p_body, int32_t p_shape_index = 0) const;
	PackedInt64Array body_shape_ids(const RID &p_body) const;
	int64_t joint_id(const RID &p_joint, const RID &p_body_hint = RID()) const;
	PackedInt64Array body_joint_ids(const RID &p_body) const;

	// --- Default definitions ---
	Dictionary default_world_def() const;
	Dictionary default_body_def() const;
	Dictionary default_filter() const;
	Dictionary default_query_filter() const;
	Dictionary default_surface_material() const;
	Dictionary default_shape_def() const;
	Dictionary default_chain_def() const;
	Dictionary default_distance_joint_def() const;
	Dictionary default_filter_joint_def() const;
	Dictionary default_motor_joint_def() const;
	Dictionary default_mover_joint_def() const;
	Dictionary default_pogo_joint_def() const;
	Dictionary default_prismatic_joint_def() const;
	Dictionary default_revolute_joint_def() const;
	Dictionary default_weld_joint_def() const;
	Dictionary default_motion_lock_joint_def() const;
	Dictionary default_wheel_joint_def() const;
	Dictionary default_explosion_def() const;

	// --- World API ---
	int64_t world_create(const Dictionary &p_def = Dictionary());
	void world_destroy(int64_t p_world_id);
	bool world_is_valid(int64_t p_world_id) const;
	void world_step(int64_t p_world_id, float p_time_step, int32_t p_sub_step_count = 4);
	Array world_draw(int64_t p_world_id, const Dictionary &p_options = Dictionary()) const;
	Rect2 world_get_bounds(int64_t p_world_id) const;
	Array world_get_body_events(int64_t p_world_id) const;
	Dictionary world_get_sensor_events(int64_t p_world_id) const;
	Dictionary world_get_contact_events(int64_t p_world_id) const;
	Array world_get_joint_events(int64_t p_world_id) const;
	Dictionary world_overlap_aabb(int64_t p_world_id, const Vector2 &p_origin, const Rect2 &p_aabb, const Dictionary &p_filter = Dictionary(), int32_t p_max_results = 64) const;
	Dictionary world_overlap_shape(int64_t p_world_id, const Vector2 &p_origin, const Dictionary &p_proxy, const Dictionary &p_filter = Dictionary(), int32_t p_max_results = 64) const;
	Dictionary world_cast_ray(int64_t p_world_id, const Vector2 &p_origin, const Vector2 &p_translation, const Dictionary &p_filter = Dictionary(), int32_t p_max_results = 64) const;
	Dictionary world_cast_ray_closest(int64_t p_world_id, const Vector2 &p_origin, const Vector2 &p_translation, const Dictionary &p_filter = Dictionary()) const;
	Dictionary world_cast_shape(int64_t p_world_id, const Vector2 &p_origin, const Dictionary &p_proxy, const Vector2 &p_translation, const Dictionary &p_filter = Dictionary(), int32_t p_max_results = 64) const;
	float world_cast_mover(int64_t p_world_id, const Vector2 &p_origin, const Dictionary &p_mover, const Vector2 &p_translation, const Dictionary &p_filter = Dictionary()) const;
	Array world_collide_mover(int64_t p_world_id, const Vector2 &p_origin, const Dictionary &p_mover, const Dictionary &p_filter = Dictionary(), int32_t p_max_planes = 32) const;
	void world_enable_sleeping(int64_t p_world_id, bool p_flag);
	bool world_is_sleeping_enabled(int64_t p_world_id) const;
	void world_enable_continuous(int64_t p_world_id, bool p_flag);
	bool world_is_continuous_enabled(int64_t p_world_id) const;
	void world_set_restitution_threshold(int64_t p_world_id, float p_value);
	float world_get_restitution_threshold(int64_t p_world_id) const;
	void world_set_restitution_iterations(int64_t p_world_id, int32_t p_iterations);
	int32_t world_get_restitution_iterations(int64_t p_world_id) const;
	void world_enable_restitution_propagation(int64_t p_world_id, bool p_flag);
	bool world_is_restitution_propagation_enabled(int64_t p_world_id) const;
	void world_set_hit_event_threshold(int64_t p_world_id, float p_value);
	float world_get_hit_event_threshold(int64_t p_world_id) const;
	void world_set_gravity(int64_t p_world_id, const Vector2 &p_gravity);
	Vector2 world_get_gravity(int64_t p_world_id) const;
	void world_explode(int64_t p_world_id, const Dictionary &p_explosion_def);
	void world_set_contact_tuning(int64_t p_world_id, float p_hertz, float p_damping_ratio, float p_push_speed);
	Dictionary world_get_contact_tuning(int64_t p_world_id) const;
	void world_set_contact_recycle_distance(int64_t p_world_id, float p_distance);
	float world_get_contact_recycle_distance(int64_t p_world_id) const;
	void world_set_max_linear_speed(int64_t p_world_id, float p_max_speed);
	float world_get_max_linear_speed(int64_t p_world_id) const;
	void world_enable_warm_starting(int64_t p_world_id, bool p_flag);
	bool world_is_warm_starting_enabled(int64_t p_world_id) const;
	void world_enable_sse2_fallback(int64_t p_world_id, bool p_flag);
	int32_t world_get_awake_body_count(int64_t p_world_id) const;
	Dictionary world_get_profile(int64_t p_world_id) const;
	Dictionary world_get_counters(int64_t p_world_id) const;
	Dictionary world_get_max_capacity(int64_t p_world_id) const;
	void world_set_user_data(int64_t p_world_id, int64_t p_user_data);
	int64_t world_get_user_data(int64_t p_world_id) const;
	void world_set_worker_count(int64_t p_world_id, int32_t p_count);
	int32_t world_get_worker_count(int64_t p_world_id) const;
	void world_dump_memory_stats(int64_t p_world_id) const;
	void world_rebuild_static_tree(int64_t p_world_id);
	int64_t world_get_state_hash(int64_t p_world_id) const;
	PackedByteArray world_get_snapshot(int64_t p_world_id) const;
	bool world_restore_from_snapshot(int64_t p_world_id, const PackedByteArray &p_image);
	int64_t world_create_from_snapshot(const PackedByteArray &p_image, int32_t p_worker_count = 1);

	// --- Body API ---
	int64_t body_create(int64_t p_world_id, const Dictionary &p_def = Dictionary());
	void body_destroy(int64_t p_body_id);
	bool body_is_valid(int64_t p_body_id) const;
	int32_t body_get_type(int64_t p_body_id) const;
	void body_set_type(int64_t p_body_id, int32_t p_type);
	void body_set_name(int64_t p_body_id, const String &p_name);
	String body_get_name(int64_t p_body_id) const;
	void body_set_user_data(int64_t p_body_id, int64_t p_user_data);
	int64_t body_get_user_data(int64_t p_body_id) const;
	Vector2 body_get_position(int64_t p_body_id) const;
	float body_get_rotation(int64_t p_body_id) const;
	Transform2D body_get_transform(int64_t p_body_id) const;
	void body_set_transform(int64_t p_body_id, const Vector2 &p_position, float p_rotation);
	Vector2 body_get_local_point(int64_t p_body_id, const Vector2 &p_world_point) const;
	Vector2 body_get_world_point(int64_t p_body_id, const Vector2 &p_local_point) const;
	Vector2 body_get_local_vector(int64_t p_body_id, const Vector2 &p_world_vector) const;
	Vector2 body_get_world_vector(int64_t p_body_id, const Vector2 &p_local_vector) const;
	Vector2 body_get_linear_velocity(int64_t p_body_id) const;
	float body_get_angular_velocity(int64_t p_body_id) const;
	void body_set_linear_velocity(int64_t p_body_id, const Vector2 &p_velocity);
	void body_set_angular_velocity(int64_t p_body_id, float p_velocity);
	void body_set_target_transform(int64_t p_body_id, const Transform2D &p_target, float p_time_step, bool p_wake = true);
	Vector2 body_get_local_point_velocity(int64_t p_body_id, const Vector2 &p_local_point) const;
	Vector2 body_get_world_point_velocity(int64_t p_body_id, const Vector2 &p_world_point) const;
	void body_apply_force(int64_t p_body_id, const Vector2 &p_force, const Vector2 &p_point, bool p_wake = true);
	void body_apply_force_to_center(int64_t p_body_id, const Vector2 &p_force, bool p_wake = true);
	void body_apply_torque(int64_t p_body_id, float p_torque, bool p_wake = true);
	void body_clear_forces(int64_t p_body_id);
	void body_apply_linear_impulse(int64_t p_body_id, const Vector2 &p_impulse, const Vector2 &p_point, bool p_wake = true);
	void body_apply_linear_impulse_to_center(int64_t p_body_id, const Vector2 &p_impulse, bool p_wake = true);
	void body_apply_angular_impulse(int64_t p_body_id, float p_impulse, bool p_wake = true);
	float body_get_mass(int64_t p_body_id) const;
	float body_get_rotational_inertia(int64_t p_body_id) const;
	Vector2 body_get_local_center(int64_t p_body_id) const;
	Vector2 body_get_world_center(int64_t p_body_id) const;
	void body_set_mass_data(int64_t p_body_id, const Dictionary &p_mass_data);
	Dictionary body_get_mass_data(int64_t p_body_id) const;
	void body_update_mass_from_shapes(int64_t p_body_id);
	void body_set_linear_damping(int64_t p_body_id, float p_damping);
	float body_get_linear_damping(int64_t p_body_id) const;
	void body_set_angular_damping(int64_t p_body_id, float p_damping);
	float body_get_angular_damping(int64_t p_body_id) const;
	void body_set_gravity_scale(int64_t p_body_id, float p_gravity_scale);
	float body_get_gravity_scale(int64_t p_body_id) const;
	bool body_is_awake(int64_t p_body_id) const;
	void body_set_awake(int64_t p_body_id, bool p_awake);
	void body_wake_touching(int64_t p_body_id);
	void body_enable_sleeping(int64_t p_body_id, bool p_enable);
	bool body_is_sleeping_enabled(int64_t p_body_id) const;
	void body_set_sleep_threshold(int64_t p_body_id, float p_threshold);
	float body_get_sleep_threshold(int64_t p_body_id) const;
	void body_set_safety_factor(int64_t p_body_id, float p_factor);
	float body_get_safety_factor(int64_t p_body_id) const;
	bool body_is_enabled(int64_t p_body_id) const;
	void body_disable(int64_t p_body_id);
	void body_enable(int64_t p_body_id);
	void body_set_fixed_rotation(int64_t p_body_id, bool p_flag);
	bool body_is_fixed_rotation(int64_t p_body_id) const;
	void body_set_bullet(int64_t p_body_id, bool p_flag);
	bool body_is_bullet(int64_t p_body_id) const;
	void body_enable_contact_recycling(int64_t p_body_id, bool p_flag);
	bool body_is_contact_recycling_enabled(int64_t p_body_id) const;
	void body_enable_contact_events(int64_t p_body_id, bool p_flag);
	void body_enable_hit_events(int64_t p_body_id, bool p_flag);
	int64_t body_get_world(int64_t p_body_id) const;
	int32_t body_get_shape_count(int64_t p_body_id) const;
	PackedInt64Array body_get_shapes(int64_t p_body_id) const;
	int32_t body_get_joint_count(int64_t p_body_id) const;
	PackedInt64Array body_get_joints(int64_t p_body_id) const;
	int32_t body_get_contact_capacity(int64_t p_body_id) const;
	Array body_get_contact_data(int64_t p_body_id) const;
	Rect2 body_compute_bounds(int64_t p_body_id) const;
	float body_get_min_extent(int64_t p_body_id) const;
	float body_get_max_extent(int64_t p_body_id) const;
	float body_get_max_extent_from_origin(int64_t p_body_id) const;

	// --- Shape API ---
	int64_t shape_create_circle(int64_t p_body_id, const Dictionary &p_def, const Dictionary &p_circle);
	int64_t shape_create_segment(int64_t p_body_id, const Dictionary &p_def, const Dictionary &p_segment);
	int64_t shape_create_chain_segment(int64_t p_body_id, const Dictionary &p_def, const Dictionary &p_chain_segment);
	int64_t shape_create_capsule(int64_t p_body_id, const Dictionary &p_def, const Dictionary &p_capsule);
	int64_t shape_create_polygon(int64_t p_body_id, const Dictionary &p_def, const Dictionary &p_polygon);
	void shape_destroy(int64_t p_shape_id, bool p_update_body_mass = true);
	bool shape_is_valid(int64_t p_shape_id) const;
	int32_t shape_get_type(int64_t p_shape_id) const;
	int64_t shape_get_body(int64_t p_shape_id) const;
	int64_t shape_get_world(int64_t p_shape_id) const;
	bool shape_is_sensor(int64_t p_shape_id) const;
	void shape_set_user_data(int64_t p_shape_id, int64_t p_user_data);
	int64_t shape_get_user_data(int64_t p_shape_id) const;
	void shape_set_density(int64_t p_shape_id, float p_density, bool p_update_body_mass = true);
	float shape_get_density(int64_t p_shape_id) const;
	void shape_set_friction(int64_t p_shape_id, float p_friction);
	float shape_get_friction(int64_t p_shape_id) const;
	void shape_set_restitution(int64_t p_shape_id, float p_restitution);
	float shape_get_restitution(int64_t p_shape_id) const;
	void shape_set_user_material(int64_t p_shape_id, int64_t p_material);
	int64_t shape_get_user_material(int64_t p_shape_id) const;
	void shape_set_surface_material(int64_t p_shape_id, const Dictionary &p_material);
	Dictionary shape_get_surface_material(int64_t p_shape_id) const;
	Dictionary shape_get_filter(int64_t p_shape_id) const;
	void shape_set_filter(int64_t p_shape_id, const Dictionary &p_filter);
	void shape_enable_sensor_events(int64_t p_shape_id, bool p_flag);
	bool shape_are_sensor_events_enabled(int64_t p_shape_id) const;
	void shape_enable_contact_events(int64_t p_shape_id, bool p_flag);
	bool shape_are_contact_events_enabled(int64_t p_shape_id) const;
	void shape_enable_pre_solve_events(int64_t p_shape_id, bool p_flag);
	bool shape_are_pre_solve_events_enabled(int64_t p_shape_id) const;
	void shape_enable_hit_events(int64_t p_shape_id, bool p_flag);
	bool shape_are_hit_events_enabled(int64_t p_shape_id) const;
	bool shape_test_point(int64_t p_shape_id, const Vector2 &p_point) const;
	Dictionary shape_cast_ray(int64_t p_shape_id, const Vector2 &p_origin, const Vector2 &p_translation) const;
	Dictionary shape_get_circle(int64_t p_shape_id) const;
	Dictionary shape_get_segment(int64_t p_shape_id) const;
	Dictionary shape_get_chain_segment(int64_t p_shape_id) const;
	Dictionary shape_get_capsule(int64_t p_shape_id) const;
	Dictionary shape_get_polygon(int64_t p_shape_id) const;
	void shape_set_circle(int64_t p_shape_id, const Dictionary &p_circle);
	void shape_set_capsule(int64_t p_shape_id, const Dictionary &p_capsule);
	void shape_set_segment(int64_t p_shape_id, const Dictionary &p_segment);
	void shape_set_polygon(int64_t p_shape_id, const Dictionary &p_polygon);
	void shape_set_chain_segment(int64_t p_shape_id, const Dictionary &p_chain_segment);
	int64_t shape_get_parent_chain(int64_t p_shape_id) const;
	int32_t shape_get_contact_capacity(int64_t p_shape_id) const;
	Array shape_get_contact_data(int64_t p_shape_id) const;
	int32_t shape_get_sensor_capacity(int64_t p_shape_id) const;
	PackedInt64Array shape_get_sensor_data(int64_t p_shape_id) const;
	Rect2 shape_get_bounds(int64_t p_shape_id) const;
	Dictionary shape_compute_mass_data(int64_t p_shape_id) const;
	Vector2 shape_get_closest_point(int64_t p_shape_id, const Vector2 &p_target) const;
	void shape_apply_wind(int64_t p_shape_id, const Vector2 &p_wind, float p_drag, float p_lift, bool p_wake = true);

	// --- Chain API ---
	int64_t chain_create(int64_t p_body_id, const Dictionary &p_def);
	void chain_destroy(int64_t p_chain_id);
	bool chain_is_valid(int64_t p_chain_id) const;
	int64_t chain_get_world(int64_t p_chain_id) const;
	int32_t chain_get_segment_count(int64_t p_chain_id) const;
	PackedInt64Array chain_get_segments(int64_t p_chain_id) const;
	void chain_set_all_surface_materials(int64_t p_chain_id, const Dictionary &p_material);
	void chain_set_surface_material(int64_t p_chain_id, const Dictionary &p_material, int32_t p_segment_index);
	Dictionary chain_get_surface_material(int64_t p_chain_id, int32_t p_segment_index) const;

	// --- Contact API ---
	bool contact_is_valid(const PackedInt32Array &p_contact_id) const;
	Dictionary contact_get_data(const PackedInt32Array &p_contact_id) const;

	// --- Base Joint API ---
	void joint_destroy(int64_t p_joint_id);
	bool joint_is_valid(int64_t p_joint_id) const;
	int32_t joint_get_type(int64_t p_joint_id) const;
	int64_t joint_get_body_a(int64_t p_joint_id) const;
	int64_t joint_get_body_b(int64_t p_joint_id) const;
	int64_t joint_get_world(int64_t p_joint_id) const;
	void joint_set_local_frame_a(int64_t p_joint_id, const Transform2D &p_local_frame);
	Transform2D joint_get_local_frame_a(int64_t p_joint_id) const;
	void joint_set_local_frame_b(int64_t p_joint_id, const Transform2D &p_local_frame);
	Transform2D joint_get_local_frame_b(int64_t p_joint_id) const;
	void joint_set_collide_connected(int64_t p_joint_id, bool p_should_collide);
	bool joint_get_collide_connected(int64_t p_joint_id) const;
	void joint_set_user_data(int64_t p_joint_id, int64_t p_user_data);
	int64_t joint_get_user_data(int64_t p_joint_id) const;
	void joint_wake_bodies(int64_t p_joint_id);
	Vector2 joint_get_constraint_force(int64_t p_joint_id) const;
	float joint_get_constraint_torque(int64_t p_joint_id) const;
	float joint_get_linear_separation(int64_t p_joint_id) const;
	float joint_get_angular_separation(int64_t p_joint_id) const;
	void joint_set_constraint_tuning(int64_t p_joint_id, float p_hertz, float p_damping_ratio);
	Vector2 joint_get_constraint_tuning(int64_t p_joint_id) const;
	void joint_set_force_threshold(int64_t p_joint_id, float p_threshold);
	float joint_get_force_threshold(int64_t p_joint_id) const;
	void joint_set_torque_threshold(int64_t p_joint_id, float p_threshold);
	float joint_get_torque_threshold(int64_t p_joint_id) const;

	// --- Distance Joint ---
	int64_t distance_joint_create(int64_t p_world_id, const Dictionary &p_def);
	void distance_joint_set_rest_length(int64_t p_joint_id, float p_length);
	float distance_joint_get_rest_length(int64_t p_joint_id) const;
	void distance_joint_enable_spring(int64_t p_joint_id, bool p_enable);
	bool distance_joint_is_spring_enabled(int64_t p_joint_id) const;
	void distance_joint_set_spring_force_range(int64_t p_joint_id, float p_lower_force, float p_upper_force);
	Vector2 distance_joint_get_spring_force_range(int64_t p_joint_id) const;
	void distance_joint_set_spring_hertz(int64_t p_joint_id, float p_hertz);
	float distance_joint_get_spring_hertz(int64_t p_joint_id) const;
	void distance_joint_set_spring_damping_ratio(int64_t p_joint_id, float p_damping_ratio);
	float distance_joint_get_spring_damping_ratio(int64_t p_joint_id) const;
	float distance_joint_get_spring_force(int64_t p_joint_id) const;
	void distance_joint_enable_limit(int64_t p_joint_id, bool p_enable);
	bool distance_joint_is_limit_enabled(int64_t p_joint_id) const;
	void distance_joint_set_limits(int64_t p_joint_id, float p_min_length, float p_max_length);
	float distance_joint_get_lower_limit(int64_t p_joint_id) const;
	float distance_joint_get_upper_limit(int64_t p_joint_id) const;
	float distance_joint_get_current_length(int64_t p_joint_id) const;
	void distance_joint_enable_motor(int64_t p_joint_id, bool p_enable);
	bool distance_joint_is_motor_enabled(int64_t p_joint_id) const;
	void distance_joint_set_target_motor_speed(int64_t p_joint_id, float p_speed);
	float distance_joint_get_target_motor_speed(int64_t p_joint_id) const;
	void distance_joint_set_max_motor_force(int64_t p_joint_id, float p_force);
	float distance_joint_get_max_motor_force(int64_t p_joint_id) const;
	float distance_joint_get_current_motor_force(int64_t p_joint_id) const;

	// --- Filter Joint ---
	int64_t filter_joint_create(int64_t p_world_id, const Dictionary &p_def);

	// --- Motor Joint ---
	int64_t motor_joint_create(int64_t p_world_id, const Dictionary &p_def);
	void motor_joint_set_linear_velocity(int64_t p_joint_id, const Vector2 &p_velocity);
	Vector2 motor_joint_get_linear_velocity(int64_t p_joint_id) const;
	void motor_joint_set_angular_velocity(int64_t p_joint_id, float p_velocity);
	float motor_joint_get_angular_velocity(int64_t p_joint_id) const;
	void motor_joint_set_max_velocity_force(int64_t p_joint_id, float p_max_force);
	float motor_joint_get_max_velocity_force(int64_t p_joint_id) const;
	void motor_joint_set_max_velocity_torque(int64_t p_joint_id, float p_max_torque);
	float motor_joint_get_max_velocity_torque(int64_t p_joint_id) const;
	void motor_joint_set_linear_hertz(int64_t p_joint_id, float p_hertz);
	float motor_joint_get_linear_hertz(int64_t p_joint_id) const;
	void motor_joint_set_linear_damping_ratio(int64_t p_joint_id, float p_damping);
	float motor_joint_get_linear_damping_ratio(int64_t p_joint_id) const;
	void motor_joint_set_angular_hertz(int64_t p_joint_id, float p_hertz);
	float motor_joint_get_angular_hertz(int64_t p_joint_id) const;
	void motor_joint_set_angular_damping_ratio(int64_t p_joint_id, float p_damping);
	float motor_joint_get_angular_damping_ratio(int64_t p_joint_id) const;
	void motor_joint_set_max_spring_force(int64_t p_joint_id, float p_max_force);
	float motor_joint_get_max_spring_force(int64_t p_joint_id) const;
	void motor_joint_set_max_spring_torque(int64_t p_joint_id, float p_max_torque);
	float motor_joint_get_max_spring_torque(int64_t p_joint_id) const;

	// --- Mover Joint ---
	int64_t mover_joint_create(int64_t p_world_id, const Dictionary &p_def);
	void mover_joint_set_linear_velocity(int64_t p_joint_id, const Vector2 &p_velocity);
	Vector2 mover_joint_get_linear_velocity(int64_t p_joint_id) const;
	void mover_joint_set_max_velocity_force(int64_t p_joint_id, const Vector2 &p_max_force);
	Vector2 mover_joint_get_max_velocity_force(int64_t p_joint_id) const;

	// --- Pogo Joint ---
	int64_t pogo_joint_create(int64_t p_world_id, const Dictionary &p_def);
	void pogo_joint_set_rest_length(int64_t p_joint_id, float p_length);
	float pogo_joint_get_rest_length(int64_t p_joint_id) const;
	void pogo_joint_set_spring_hertz(int64_t p_joint_id, float p_hertz);
	float pogo_joint_get_spring_hertz(int64_t p_joint_id) const;
	void pogo_joint_set_spring_damping_ratio(int64_t p_joint_id, float p_damping_ratio);
	float pogo_joint_get_spring_damping_ratio(int64_t p_joint_id) const;
	float pogo_joint_get_current_length(int64_t p_joint_id) const;
	float pogo_joint_get_current_speed(int64_t p_joint_id) const;
	float pogo_joint_get_impulse(int64_t p_joint_id) const;

	// --- Prismatic Joint ---
	int64_t prismatic_joint_create(int64_t p_world_id, const Dictionary &p_def);
	void prismatic_joint_enable_spring(int64_t p_joint_id, bool p_enable);
	bool prismatic_joint_is_spring_enabled(int64_t p_joint_id) const;
	void prismatic_joint_set_spring_hertz(int64_t p_joint_id, float p_hertz);
	float prismatic_joint_get_spring_hertz(int64_t p_joint_id) const;
	void prismatic_joint_set_spring_damping_ratio(int64_t p_joint_id, float p_damping_ratio);
	float prismatic_joint_get_spring_damping_ratio(int64_t p_joint_id) const;
	void prismatic_joint_set_target_translation(int64_t p_joint_id, float p_translation);
	float prismatic_joint_get_target_translation(int64_t p_joint_id) const;
	void prismatic_joint_enable_limit(int64_t p_joint_id, bool p_enable);
	bool prismatic_joint_is_limit_enabled(int64_t p_joint_id) const;
	float prismatic_joint_get_lower_limit(int64_t p_joint_id) const;
	float prismatic_joint_get_upper_limit(int64_t p_joint_id) const;
	void prismatic_joint_set_limits(int64_t p_joint_id, float p_lower, float p_upper);
	void prismatic_joint_enable_motor(int64_t p_joint_id, bool p_enable);
	bool prismatic_joint_is_motor_enabled(int64_t p_joint_id) const;
	void prismatic_joint_set_target_motor_speed(int64_t p_joint_id, float p_speed);
	float prismatic_joint_get_target_motor_speed(int64_t p_joint_id) const;
	void prismatic_joint_set_max_motor_force(int64_t p_joint_id, float p_force);
	float prismatic_joint_get_max_motor_force(int64_t p_joint_id) const;
	float prismatic_joint_get_current_translation(int64_t p_joint_id) const;
	float prismatic_joint_get_current_speed(int64_t p_joint_id) const;
	float prismatic_joint_get_current_motor_force(int64_t p_joint_id) const;

	// --- Revolute Joint ---
	int64_t revolute_joint_create(int64_t p_world_id, const Dictionary &p_def);
	void revolute_joint_enable_spring(int64_t p_joint_id, bool p_enable);
	bool revolute_joint_is_spring_enabled(int64_t p_joint_id) const;
	void revolute_joint_set_spring_hertz(int64_t p_joint_id, float p_hertz);
	float revolute_joint_get_spring_hertz(int64_t p_joint_id) const;
	void revolute_joint_set_spring_damping_ratio(int64_t p_joint_id, float p_damping_ratio);
	float revolute_joint_get_spring_damping_ratio(int64_t p_joint_id) const;
	void revolute_joint_set_target_angle(int64_t p_joint_id, float p_angle);
	float revolute_joint_get_target_angle(int64_t p_joint_id) const;
	void revolute_joint_enable_limit(int64_t p_joint_id, bool p_enable);
	bool revolute_joint_is_limit_enabled(int64_t p_joint_id) const;
	float revolute_joint_get_lower_limit(int64_t p_joint_id) const;
	float revolute_joint_get_upper_limit(int64_t p_joint_id) const;
	void revolute_joint_set_limits(int64_t p_joint_id, float p_lower, float p_upper);
	void revolute_joint_enable_motor(int64_t p_joint_id, bool p_enable);
	bool revolute_joint_is_motor_enabled(int64_t p_joint_id) const;
	void revolute_joint_set_target_motor_speed(int64_t p_joint_id, float p_speed);
	float revolute_joint_get_target_motor_speed(int64_t p_joint_id) const;
	void revolute_joint_set_max_motor_torque(int64_t p_joint_id, float p_torque);
	float revolute_joint_get_max_motor_torque(int64_t p_joint_id) const;
	float revolute_joint_get_current_angle(int64_t p_joint_id) const;
	float revolute_joint_get_current_speed(int64_t p_joint_id) const;
	float revolute_joint_get_current_motor_torque(int64_t p_joint_id) const;

	// --- Weld Joint ---
	int64_t weld_joint_create(int64_t p_world_id, const Dictionary &p_def);
	void weld_joint_set_linear_hertz(int64_t p_joint_id, float p_hertz);
	float weld_joint_get_linear_hertz(int64_t p_joint_id) const;
	void weld_joint_set_linear_damping_ratio(int64_t p_joint_id, float p_damping_ratio);
	float weld_joint_get_linear_damping_ratio(int64_t p_joint_id) const;
	void weld_joint_set_angular_hertz(int64_t p_joint_id, float p_hertz);
	float weld_joint_get_angular_hertz(int64_t p_joint_id) const;
	void weld_joint_set_angular_damping_ratio(int64_t p_joint_id, float p_damping_ratio);
	float weld_joint_get_angular_damping_ratio(int64_t p_joint_id) const;

	// --- Motion Lock Joint ---
	int64_t motion_lock_joint_create(int64_t p_world_id, const Dictionary &p_def);
	void motion_lock_joint_enable_linear_lock(int64_t p_joint_id, int32_t p_axis, bool p_flag);
	bool motion_lock_joint_is_linear_lock_enabled(int64_t p_joint_id, int32_t p_axis) const;

	// --- Wheel Joint ---
	int64_t wheel_joint_create(int64_t p_world_id, const Dictionary &p_def);
	void wheel_joint_enable_spring(int64_t p_joint_id, bool p_enable);
	bool wheel_joint_is_spring_enabled(int64_t p_joint_id) const;
	void wheel_joint_set_spring_hertz(int64_t p_joint_id, float p_hertz);
	float wheel_joint_get_spring_hertz(int64_t p_joint_id) const;
	void wheel_joint_set_spring_damping_ratio(int64_t p_joint_id, float p_damping_ratio);
	float wheel_joint_get_spring_damping_ratio(int64_t p_joint_id) const;
	void wheel_joint_enable_limit(int64_t p_joint_id, bool p_enable);
	bool wheel_joint_is_limit_enabled(int64_t p_joint_id) const;
	float wheel_joint_get_lower_limit(int64_t p_joint_id) const;
	float wheel_joint_get_upper_limit(int64_t p_joint_id) const;
	void wheel_joint_set_limits(int64_t p_joint_id, float p_lower, float p_upper);
	void wheel_joint_enable_motor(int64_t p_joint_id, bool p_enable);
	bool wheel_joint_is_motor_enabled(int64_t p_joint_id) const;
	void wheel_joint_set_target_motor_speed(int64_t p_joint_id, float p_speed);
	float wheel_joint_get_target_motor_speed(int64_t p_joint_id) const;
	void wheel_joint_set_max_motor_torque(int64_t p_joint_id, float p_torque);
	float wheel_joint_get_max_motor_torque(int64_t p_joint_id) const;
	float wheel_joint_get_current_motor_torque(int64_t p_joint_id) const;

	// --- Geometry, Polygons, Hulls, Chains ---
	Dictionary compute_hull(const PackedVector2Array &p_points) const;
	bool validate_hull(const Dictionary &p_hull) const;
	Dictionary make_polygon(const Dictionary &p_hull, float p_radius = 0.0f) const;
	Dictionary make_offset_polygon(const Dictionary &p_hull, const Vector2 &p_position, float p_rotation) const;
	Dictionary make_offset_rounded_polygon(const Dictionary &p_hull, const Vector2 &p_position, float p_rotation, float p_radius) const;
	Dictionary make_square(float p_half_width) const;
	Dictionary make_box(float p_half_width, float p_half_height) const;
	Dictionary make_rounded_box(float p_half_width, float p_half_height, float p_radius) const;
	Dictionary make_offset_box(float p_half_width, float p_half_height, const Vector2 &p_center, float p_rotation) const;
	Dictionary make_offset_rounded_box(float p_half_width, float p_half_height, const Vector2 &p_center, float p_rotation, float p_radius) const;
	Dictionary transform_polygon(const Transform2D &p_transform, const Dictionary &p_polygon) const;
	Dictionary compute_chains(const Array &p_polygons, float p_weld_tolerance = 0.005f) const;

	// --- Mass & Bounds ---
	Dictionary compute_circle_mass(const Dictionary &p_circle, float p_density) const;
	Dictionary compute_capsule_mass(const Dictionary &p_capsule, float p_density) const;
	Dictionary compute_polygon_mass(const Dictionary &p_polygon, float p_density) const;
	Rect2 compute_circle_bounds(const Dictionary &p_circle, const Transform2D &p_transform) const;
	Rect2 compute_capsule_bounds(const Dictionary &p_capsule, const Transform2D &p_transform) const;
	Rect2 compute_polygon_bounds(const Dictionary &p_polygon, const Transform2D &p_transform) const;
	Rect2 compute_segment_bounds(const Dictionary &p_segment, const Transform2D &p_transform) const;

	// --- Point Tests & Local Casts ---
	bool point_in_circle(const Dictionary &p_circle, const Vector2 &p_point) const;
	bool point_in_capsule(const Dictionary &p_capsule, const Vector2 &p_point) const;
	bool point_in_polygon(const Dictionary &p_polygon, const Vector2 &p_point) const;
	Dictionary cast_ray_circle(const Dictionary &p_circle, const Vector2 &p_origin, const Vector2 &p_translation, float p_max_fraction = 1.0f) const;
	Dictionary cast_ray_capsule(const Dictionary &p_capsule, const Vector2 &p_origin, const Vector2 &p_translation, float p_max_fraction = 1.0f) const;
	Dictionary cast_ray_segment(const Dictionary &p_segment, const Vector2 &p_origin, const Vector2 &p_translation, float p_max_fraction = 1.0f, bool p_one_sided = false) const;
	Dictionary cast_ray_polygon(const Dictionary &p_polygon, const Vector2 &p_origin, const Vector2 &p_translation, float p_max_fraction = 1.0f) const;
	Dictionary cast_shape_circle(const Dictionary &p_circle, const Dictionary &p_proxy, const Vector2 &p_translation, float p_max_fraction = 1.0f, bool p_can_encroach = false) const;
	Dictionary cast_shape_capsule(const Dictionary &p_capsule, const Dictionary &p_proxy, const Vector2 &p_translation, float p_max_fraction = 1.0f, bool p_can_encroach = false) const;
	Dictionary cast_shape_segment(const Dictionary &p_segment, const Dictionary &p_proxy, const Vector2 &p_translation, float p_max_fraction = 1.0f, bool p_can_encroach = false) const;
	Dictionary cast_shape_polygon(const Dictionary &p_polygon, const Dictionary &p_proxy, const Vector2 &p_translation, float p_max_fraction = 1.0f, bool p_can_encroach = false) const;
	Dictionary cast_shape_pair(const Dictionary &p_proxy_a, const Dictionary &p_proxy_b, const Transform2D &p_transform_b_in_a, const Vector2 &p_translation_b, float p_max_fraction = 1.0f, bool p_can_encroach = false) const;
	Dictionary make_proxy(const PackedVector2Array &p_points, float p_radius = 0.0f) const;
	Dictionary make_offset_proxy(const PackedVector2Array &p_points, float p_radius, const Vector2 &p_position, float p_rotation) const;

	// --- Distance, Sweep, TOI & Manifolds ---
	Dictionary compute_segment_distance(const Vector2 &p_p1, const Vector2 &p_q1, const Vector2 &p_p2, const Vector2 &p_q2) const;
	Dictionary compute_shape_distance(const Dictionary &p_proxy_a, const Dictionary &p_proxy_b, const Transform2D &p_transform_b_in_a, bool p_use_radii = true) const;
	Transform2D get_sweep_transform(const Dictionary &p_sweep, float p_time) const;
	Dictionary compute_time_of_impact(const Dictionary &p_proxy_a, const Dictionary &p_proxy_b, const Dictionary &p_sweep_a, const Dictionary &p_sweep_b, float p_max_fraction = 1.0f) const;
	Dictionary collide_circles(const Dictionary &p_circle_a, const Dictionary &p_circle_b, const Transform2D &p_xf) const;
	Dictionary collide_capsule_and_circle(const Dictionary &p_capsule_a, const Dictionary &p_circle_b, const Transform2D &p_xf) const;
	Dictionary collide_segment_and_circle(const Dictionary &p_segment_a, const Dictionary &p_circle_b, const Transform2D &p_xf) const;
	Dictionary collide_polygon_and_circle(const Dictionary &p_polygon_a, const Dictionary &p_circle_b, const Transform2D &p_xf) const;
	Dictionary collide_capsules(const Dictionary &p_capsule_a, const Dictionary &p_capsule_b, const Transform2D &p_xf) const;
	Dictionary collide_segment_and_capsule(const Dictionary &p_segment_a, const Dictionary &p_capsule_b, const Transform2D &p_xf) const;
	Dictionary collide_polygon_and_capsule(const Dictionary &p_polygon_a, const Dictionary &p_capsule_b, const Transform2D &p_xf) const;
	Dictionary collide_polygons(const Dictionary &p_polygon_a, const Dictionary &p_polygon_b, const Transform2D &p_xf) const;
	Dictionary collide_segment_and_polygon(const Dictionary &p_segment_a, const Dictionary &p_polygon_b, const Transform2D &p_xf) const;
	Dictionary collide_chain_segment_and_circle(const Dictionary &p_segment_a, const Dictionary &p_circle_b, const Transform2D &p_xf) const;
	Dictionary collide_chain_segment_and_capsule(const Dictionary &p_segment_a, const Dictionary &p_capsule_b, const Transform2D &p_xf) const;
	Dictionary collide_chain_segment_and_polygon(const Dictionary &p_segment_a, const Dictionary &p_polygon_b, const Transform2D &p_xf) const;

	// --- Character Mover Plane Solver ---
	Dictionary solve_planes(const Vector2 &p_target_delta, const Array &p_planes) const;
	Vector2 clip_vector(const Vector2 &p_vector, const Array &p_planes) const;

	// --- Math, Diagnostics, Timer & Library Info ---
	float atan2(float p_y, float p_x) const;
	float compute_rotation_between_unit_vectors(const Vector2 &p_v1, const Vector2 &p_v2) const;
	Dictionary get_version() const;
	int64_t get_byte_count() const;
	int32_t get_graph_color(int32_t p_index) const;
	int64_t get_ticks() const;
	float get_milliseconds(int64_t p_ticks) const;
	Dictionary get_milliseconds_and_reset(int64_t p_ticks) const;
	bool is_avx2_available() const;
	bool is_double_precision() const;
	void set_length_units_per_meter(float p_length_units);
	float get_length_units_per_meter() const;

protected:
	static void _bind_methods();

private:
	// Cache space RID raw id -> packed b2WorldId (pure STL, no godot-cpp globals)
	std::unordered_map<uint64_t, uint32_t> space_world_cache;
};

VARIANT_ENUM_CAST(Box2DNative::BodyType);
VARIANT_ENUM_CAST(Box2DNative::ShapeType);
VARIANT_ENUM_CAST(Box2DNative::JointType);
VARIANT_ENUM_CAST(Box2DNative::TOIState);
VARIANT_ENUM_CAST(Box2DNative::ChainStatus);
VARIANT_ENUM_CAST(Box2DNative::MotionLockAxis);

class Box2DNativeDynamicTree : public RefCounted {
	GDCLASS(Box2DNativeDynamicTree, RefCounted);

public:
	Box2DNativeDynamicTree() = default;
	~Box2DNativeDynamicTree() override;

	void create(int32_t p_proxy_capacity = 16);
	void destroy();
	bool is_valid() const;

	int32_t create_proxy(const Rect2 &p_aabb, int64_t p_category_bits, int64_t p_user_data);
	void destroy_proxy(int32_t p_proxy_id);
	void move_proxy(int32_t p_proxy_id, const Rect2 &p_aabb);
	void set_category_bits(int32_t p_proxy_id, int64_t p_category_bits);
	int64_t get_category_bits(int32_t p_proxy_id) const;
	int64_t get_user_data(int32_t p_proxy_id) const;
	Rect2 get_proxy_bounds(int32_t p_proxy_id) const;

	Dictionary overlap_aabb(const Rect2 &p_aabb, int64_t p_mask_bits = -1, int32_t p_max_results = 64) const;
	Dictionary overlap_aabb_all(const Rect2 &p_aabb, int32_t p_max_results = 64) const;
	Dictionary cast_ray(const Vector2 &p_origin, const Vector2 &p_translation, float p_max_fraction = 1.0f, int64_t p_mask_bits = -1, int32_t p_max_results = 64) const;
	Dictionary cast_box(const Rect2 &p_box, const Vector2 &p_translation, float p_max_fraction = 1.0f, int64_t p_mask_bits = -1, int32_t p_max_results = 64) const;

	int32_t get_height() const;
	float get_area_ratio() const;
	Rect2 get_root_bounds() const;
	int32_t get_proxy_count() const;
	int64_t get_byte_count() const;
	void validate() const;

protected:
	static void _bind_methods();

private:
	b2DynamicTree *tree = nullptr;
};
