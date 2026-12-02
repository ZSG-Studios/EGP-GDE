#include "box2d_native.h"

#include "../box2d_physics_server_2d.h"
#include <godot_cpp/core/class_db.hpp>

using namespace box2d_native;

// --- RID converters ---

int64_t Box2DNative::world_id(const RID &p_space) {
	if (!p_space.is_valid()) {
		return 0;
	}
	const uint64_t rid_key = p_space.get_id();
	auto it = space_world_cache.find(rid_key);
	if (it != space_world_cache.end()) {
		b2WorldId cached = b2LoadWorldId(it->second);
		if (B2_IS_NON_NULL(cached) && b2World_IsValid(cached)) {
			return static_cast<int64_t>(it->second);
		}
		space_world_cache.erase(it);
	}

	Box2DPhysicsServer2D *server = Box2DPhysicsServer2D::get_singleton();
	if (!server) {
		return 0;
	}
	// Verify this RID is a valid space owned by Box2DPhysicsServer2D.
	if (!server->_space_get_direct_state(p_space)) {
		return 0;
	}

	// Probe via a temporary body attached to the space (cached for subsequent calls).
	RID probe = server->_body_create();
	server->_body_set_space(probe, p_space);
	Box2DBody2D *body = server->get_body(probe);
	b2WorldId wid = b2_nullWorldId;
	if (body && body->get_space()) {
		wid = body->get_space()->get_world_id();
	}
	server->_free_rid(probe);

	if (B2_IS_NON_NULL(wid) && b2World_IsValid(wid)) {
		uint32_t packed = b2StoreWorldId(wid);
		space_world_cache[rid_key] = packed;
		return static_cast<int64_t>(packed);
	}
	return 0;
}

int64_t Box2DNative::body_world_id(const RID &p_body) {
	Box2DPhysicsServer2D *server = Box2DPhysicsServer2D::get_singleton();
	if (!server || !p_body.is_valid()) {
		return 0;
	}
	Box2DBody2D *body = server->get_body(p_body);
	if (!body || !body->get_space()) {
		return 0;
	}
	b2WorldId wid = body->get_space()->get_world_id();
	if (B2_IS_NON_NULL(wid) && b2World_IsValid(wid)) {
		uint32_t packed = b2StoreWorldId(wid);
		RID space_rid = body->get_space()->get_rid();
		if (space_rid.is_valid()) {
			space_world_cache[space_rid.get_id()] = packed;
		}
		return static_cast<int64_t>(packed);
	}
	return 0;
}

int64_t Box2DNative::body_id(const RID &p_body) const {
	Box2DPhysicsServer2D *server = Box2DPhysicsServer2D::get_singleton();
	if (!server || !p_body.is_valid()) {
		return 0;
	}
	Box2DBody2D *body = server->get_body(p_body);
	if (!body) {
		return 0;
	}
	b2BodyId bid = body->get_body_id();
	return (B2_IS_NON_NULL(bid) && b2Body_IsValid(bid)) ? pack_body_id(bid) : 0;
}

int64_t Box2DNative::shape_id(const RID &p_body, int32_t p_shape_index) const {
	Box2DPhysicsServer2D *server = Box2DPhysicsServer2D::get_singleton();
	if (!server || !p_body.is_valid() || p_shape_index < 0) {
		return 0;
	}
	Box2DBody2D *body = server->get_body(p_body);
	if (!body) {
		return 0;
	}
	b2BodyId bid = body->get_body_id();
	if (!B2_IS_NON_NULL(bid) || !b2Body_IsValid(bid)) {
		return 0;
	}
	int count = b2Body_GetShapeCount(bid);
	if (count <= 0) {
		return 0;
	}
	std::vector<b2ShapeId> shapes(static_cast<size_t>(count));
	int got = b2Body_GetShapes(bid, shapes.data(), count);
	// Prefer matching Box2DShapeInstance::get_index() == p_shape_index when present.
	for (int i = 0; i < got; ++i) {
		void *ud = b2Shape_GetUserData(shapes[static_cast<size_t>(i)]);
		if (ud) {
			const Box2DShapeInstance *inst = static_cast<const Box2DShapeInstance *>(ud);
			if (inst->get_index() == p_shape_index) {
				return pack_shape_id(shapes[static_cast<size_t>(i)]);
			}
		}
	}
	if (p_shape_index < got) {
		return pack_shape_id(shapes[static_cast<size_t>(p_shape_index)]);
	}
	return 0;
}

PackedInt64Array Box2DNative::body_shape_ids(const RID &p_body) const {
	int64_t bid = body_id(p_body);
	return bid != 0 ? body_get_shapes(bid) : PackedInt64Array();
}

int64_t Box2DNative::joint_id(const RID &p_joint, const RID &p_body_hint) const {
	Box2DPhysicsServer2D *server = Box2DPhysicsServer2D::get_singleton();
	if (!server || !p_joint.is_valid()) {
		return 0;
	}
	if (p_body_hint.is_valid()) {
		Box2DBody2D *body = server->get_body(p_body_hint);
		if (body && B2_IS_NON_NULL(body->get_body_id()) && b2Body_IsValid(body->get_body_id())) {
			b2BodyId bid = body->get_body_id();
			int count = b2Body_GetJointCount(bid);
			if (count > 0) {
				std::vector<b2JointId> joints(static_cast<size_t>(count));
				int got = b2Body_GetJoints(bid, joints.data(), count);
				for (int i = 0; i < got; ++i) {
					void *ud = b2Joint_GetUserData(joints[static_cast<size_t>(i)]);
					if (ud) {
						const Box2DJoint2D *j = static_cast<const Box2DJoint2D *>(ud);
						if (j->get_rid() == p_joint) {
							return pack_joint_id(joints[static_cast<size_t>(i)]);
						}
					}
				}
			}
		}
	}
	return 0;
}

PackedInt64Array Box2DNative::body_joint_ids(const RID &p_body) const {
	int64_t bid = body_id(p_body);
	return bid != 0 ? body_get_joints(bid) : PackedInt64Array();
}

// --- Default definitions ---

Dictionary Box2DNative::default_world_def() const {
	return world_def_to_dict(b2DefaultWorldDef());
}

Dictionary Box2DNative::default_body_def() const {
	return body_def_to_dict(b2DefaultBodyDef());
}

Dictionary Box2DNative::default_filter() const {
	return filter_to_dict(b2DefaultFilter());
}

Dictionary Box2DNative::default_query_filter() const {
	return query_filter_to_dict(b2DefaultQueryFilter());
}

Dictionary Box2DNative::default_surface_material() const {
	return surface_material_to_dict(b2DefaultSurfaceMaterial());
}

Dictionary Box2DNative::default_shape_def() const {
	return shape_def_to_dict(b2DefaultShapeDef());
}

Dictionary Box2DNative::default_chain_def() const {
	return chain_def_to_dict(b2DefaultChainDef());
}

Dictionary Box2DNative::default_distance_joint_def() const {
	return distance_joint_def_to_dict(b2DefaultDistanceJointDef());
}

Dictionary Box2DNative::default_filter_joint_def() const {
	return filter_joint_def_to_dict(b2DefaultFilterJointDef());
}

Dictionary Box2DNative::default_motor_joint_def() const {
	return motor_joint_def_to_dict(b2DefaultMotorJointDef());
}

Dictionary Box2DNative::default_mover_joint_def() const {
	return mover_joint_def_to_dict(b2DefaultMoverJointDef());
}

Dictionary Box2DNative::default_pogo_joint_def() const {
	return pogo_joint_def_to_dict(b2DefaultPogoJointDef());
}

Dictionary Box2DNative::default_prismatic_joint_def() const {
	return prismatic_joint_def_to_dict(b2DefaultPrismaticJointDef());
}

Dictionary Box2DNative::default_revolute_joint_def() const {
	return revolute_joint_def_to_dict(b2DefaultRevoluteJointDef());
}

Dictionary Box2DNative::default_weld_joint_def() const {
	return weld_joint_def_to_dict(b2DefaultWeldJointDef());
}

Dictionary Box2DNative::default_motion_lock_joint_def() const {
	return motion_lock_joint_def_to_dict(b2DefaultMotionLockJointDef());
}

Dictionary Box2DNative::default_wheel_joint_def() const {
	return wheel_joint_def_to_dict(b2DefaultWheelJointDef());
}

Dictionary Box2DNative::default_explosion_def() const {
	return explosion_def_to_dict(b2DefaultExplosionDef());
}

// --- ClassDB method & enum bindings ---

void Box2DNative::_bind_methods() {
	// Enums
	BIND_ENUM_CONSTANT(BODY_STATIC);
	BIND_ENUM_CONSTANT(BODY_KINEMATIC);
	BIND_ENUM_CONSTANT(BODY_DYNAMIC);

	BIND_ENUM_CONSTANT(SHAPE_CIRCLE);
	BIND_ENUM_CONSTANT(SHAPE_CAPSULE);
	BIND_ENUM_CONSTANT(SHAPE_SEGMENT);
	BIND_ENUM_CONSTANT(SHAPE_POLYGON);
	BIND_ENUM_CONSTANT(SHAPE_CHAIN_SEGMENT);

	BIND_ENUM_CONSTANT(JOINT_DISTANCE);
	BIND_ENUM_CONSTANT(JOINT_FILTER);
	BIND_ENUM_CONSTANT(JOINT_MOTOR);
	BIND_ENUM_CONSTANT(JOINT_MOVER);
	BIND_ENUM_CONSTANT(JOINT_POGO);
	BIND_ENUM_CONSTANT(JOINT_PRISMATIC);
	BIND_ENUM_CONSTANT(JOINT_REVOLUTE);
	BIND_ENUM_CONSTANT(JOINT_WELD);
	BIND_ENUM_CONSTANT(JOINT_WHEEL);
	BIND_ENUM_CONSTANT(JOINT_MOTION_LOCK);

	BIND_ENUM_CONSTANT(TOI_UNKNOWN);
	BIND_ENUM_CONSTANT(TOI_FAILED);
	BIND_ENUM_CONSTANT(TOI_OVERLAPPED);
	BIND_ENUM_CONSTANT(TOI_HIT);
	BIND_ENUM_CONSTANT(TOI_SEPARATED);

	BIND_ENUM_CONSTANT(CHAIN_SUCCESS);
	BIND_ENUM_CONSTANT(CHAIN_CORNER_TOUCH);
	BIND_ENUM_CONSTANT(CHAIN_OVERLAP);

	BIND_ENUM_CONSTANT(AXIS_X);
	BIND_ENUM_CONSTANT(AXIS_Y);

	// RID converters
	ClassDB::bind_method(D_METHOD("world_id", "space"), &Box2DNative::world_id);
	ClassDB::bind_method(D_METHOD("body_world_id", "body"), &Box2DNative::body_world_id);
	ClassDB::bind_method(D_METHOD("body_id", "body"), &Box2DNative::body_id);
	ClassDB::bind_method(D_METHOD("shape_id", "body", "shape_index"), &Box2DNative::shape_id, DEFVAL(0));
	ClassDB::bind_method(D_METHOD("body_shape_ids", "body"), &Box2DNative::body_shape_ids);
	ClassDB::bind_method(D_METHOD("joint_id", "joint", "body_hint"), &Box2DNative::joint_id, DEFVAL(RID()));
	ClassDB::bind_method(D_METHOD("body_joint_ids", "body"), &Box2DNative::body_joint_ids);

	// Default definitions
	ClassDB::bind_method(D_METHOD("default_world_def"), &Box2DNative::default_world_def);
	ClassDB::bind_method(D_METHOD("default_body_def"), &Box2DNative::default_body_def);
	ClassDB::bind_method(D_METHOD("default_filter"), &Box2DNative::default_filter);
	ClassDB::bind_method(D_METHOD("default_query_filter"), &Box2DNative::default_query_filter);
	ClassDB::bind_method(D_METHOD("default_surface_material"), &Box2DNative::default_surface_material);
	ClassDB::bind_method(D_METHOD("default_shape_def"), &Box2DNative::default_shape_def);
	ClassDB::bind_method(D_METHOD("default_chain_def"), &Box2DNative::default_chain_def);
	ClassDB::bind_method(D_METHOD("default_distance_joint_def"), &Box2DNative::default_distance_joint_def);
	ClassDB::bind_method(D_METHOD("default_filter_joint_def"), &Box2DNative::default_filter_joint_def);
	ClassDB::bind_method(D_METHOD("default_motor_joint_def"), &Box2DNative::default_motor_joint_def);
	ClassDB::bind_method(D_METHOD("default_mover_joint_def"), &Box2DNative::default_mover_joint_def);
	ClassDB::bind_method(D_METHOD("default_pogo_joint_def"), &Box2DNative::default_pogo_joint_def);
	ClassDB::bind_method(D_METHOD("default_prismatic_joint_def"), &Box2DNative::default_prismatic_joint_def);
	ClassDB::bind_method(D_METHOD("default_revolute_joint_def"), &Box2DNative::default_revolute_joint_def);
	ClassDB::bind_method(D_METHOD("default_weld_joint_def"), &Box2DNative::default_weld_joint_def);
	ClassDB::bind_method(D_METHOD("default_motion_lock_joint_def"), &Box2DNative::default_motion_lock_joint_def);
	ClassDB::bind_method(D_METHOD("default_wheel_joint_def"), &Box2DNative::default_wheel_joint_def);
	ClassDB::bind_method(D_METHOD("default_explosion_def"), &Box2DNative::default_explosion_def);

	// World API
	ClassDB::bind_method(D_METHOD("world_create", "def"), &Box2DNative::world_create, DEFVAL(Dictionary()));
	ClassDB::bind_method(D_METHOD("world_destroy", "world_id"), &Box2DNative::world_destroy);
	ClassDB::bind_method(D_METHOD("world_is_valid", "world_id"), &Box2DNative::world_is_valid);
	ClassDB::bind_method(D_METHOD("world_step", "world_id", "time_step", "sub_step_count"), &Box2DNative::world_step, DEFVAL(4));
	ClassDB::bind_method(D_METHOD("world_draw", "world_id", "options"), &Box2DNative::world_draw, DEFVAL(Dictionary()));
	ClassDB::bind_method(D_METHOD("world_get_bounds", "world_id"), &Box2DNative::world_get_bounds);
	ClassDB::bind_method(D_METHOD("world_get_body_events", "world_id"), &Box2DNative::world_get_body_events);
	ClassDB::bind_method(D_METHOD("world_get_sensor_events", "world_id"), &Box2DNative::world_get_sensor_events);
	ClassDB::bind_method(D_METHOD("world_get_contact_events", "world_id"), &Box2DNative::world_get_contact_events);
	ClassDB::bind_method(D_METHOD("world_get_joint_events", "world_id"), &Box2DNative::world_get_joint_events);
	ClassDB::bind_method(D_METHOD("world_overlap_aabb", "world_id", "origin", "aabb", "filter", "max_results"), &Box2DNative::world_overlap_aabb, DEFVAL(Dictionary()), DEFVAL(64));
	ClassDB::bind_method(D_METHOD("world_overlap_shape", "world_id", "origin", "proxy", "filter", "max_results"), &Box2DNative::world_overlap_shape, DEFVAL(Dictionary()), DEFVAL(64));
	ClassDB::bind_method(D_METHOD("world_cast_ray", "world_id", "origin", "translation", "filter", "max_results"), &Box2DNative::world_cast_ray, DEFVAL(Dictionary()), DEFVAL(64));
	ClassDB::bind_method(D_METHOD("world_cast_ray_closest", "world_id", "origin", "translation", "filter"), &Box2DNative::world_cast_ray_closest, DEFVAL(Dictionary()));
	ClassDB::bind_method(D_METHOD("world_cast_shape", "world_id", "origin", "proxy", "translation", "filter", "max_results"), &Box2DNative::world_cast_shape, DEFVAL(Dictionary()), DEFVAL(64));
	ClassDB::bind_method(D_METHOD("world_cast_mover", "world_id", "origin", "mover", "translation", "filter"), &Box2DNative::world_cast_mover, DEFVAL(Dictionary()));
	ClassDB::bind_method(D_METHOD("world_collide_mover", "world_id", "origin", "mover", "filter", "max_planes"), &Box2DNative::world_collide_mover, DEFVAL(Dictionary()), DEFVAL(32));
	ClassDB::bind_method(D_METHOD("world_enable_sleeping", "world_id", "flag"), &Box2DNative::world_enable_sleeping);
	ClassDB::bind_method(D_METHOD("world_is_sleeping_enabled", "world_id"), &Box2DNative::world_is_sleeping_enabled);
	ClassDB::bind_method(D_METHOD("world_enable_continuous", "world_id", "flag"), &Box2DNative::world_enable_continuous);
	ClassDB::bind_method(D_METHOD("world_is_continuous_enabled", "world_id"), &Box2DNative::world_is_continuous_enabled);
	ClassDB::bind_method(D_METHOD("world_set_restitution_threshold", "world_id", "value"), &Box2DNative::world_set_restitution_threshold);
	ClassDB::bind_method(D_METHOD("world_get_restitution_threshold", "world_id"), &Box2DNative::world_get_restitution_threshold);
	ClassDB::bind_method(D_METHOD("world_set_restitution_iterations", "world_id", "iterations"), &Box2DNative::world_set_restitution_iterations);
	ClassDB::bind_method(D_METHOD("world_get_restitution_iterations", "world_id"), &Box2DNative::world_get_restitution_iterations);
	ClassDB::bind_method(D_METHOD("world_enable_restitution_propagation", "world_id", "flag"), &Box2DNative::world_enable_restitution_propagation);
	ClassDB::bind_method(D_METHOD("world_is_restitution_propagation_enabled", "world_id"), &Box2DNative::world_is_restitution_propagation_enabled);
	ClassDB::bind_method(D_METHOD("world_set_hit_event_threshold", "world_id", "value"), &Box2DNative::world_set_hit_event_threshold);
	ClassDB::bind_method(D_METHOD("world_get_hit_event_threshold", "world_id"), &Box2DNative::world_get_hit_event_threshold);
	ClassDB::bind_method(D_METHOD("world_set_gravity", "world_id", "gravity"), &Box2DNative::world_set_gravity);
	ClassDB::bind_method(D_METHOD("world_get_gravity", "world_id"), &Box2DNative::world_get_gravity);
	ClassDB::bind_method(D_METHOD("world_explode", "world_id", "explosion_def"), &Box2DNative::world_explode);
	ClassDB::bind_method(D_METHOD("world_set_contact_tuning", "world_id", "hertz", "damping_ratio", "push_speed"), &Box2DNative::world_set_contact_tuning);
	ClassDB::bind_method(D_METHOD("world_get_contact_tuning", "world_id"), &Box2DNative::world_get_contact_tuning);
	ClassDB::bind_method(D_METHOD("world_set_contact_recycle_distance", "world_id", "distance"), &Box2DNative::world_set_contact_recycle_distance);
	ClassDB::bind_method(D_METHOD("world_get_contact_recycle_distance", "world_id"), &Box2DNative::world_get_contact_recycle_distance);
	ClassDB::bind_method(D_METHOD("world_set_max_linear_speed", "world_id", "max_speed"), &Box2DNative::world_set_max_linear_speed);
	ClassDB::bind_method(D_METHOD("world_get_max_linear_speed", "world_id"), &Box2DNative::world_get_max_linear_speed);
	ClassDB::bind_method(D_METHOD("world_enable_warm_starting", "world_id", "flag"), &Box2DNative::world_enable_warm_starting);
	ClassDB::bind_method(D_METHOD("world_is_warm_starting_enabled", "world_id"), &Box2DNative::world_is_warm_starting_enabled);
	ClassDB::bind_method(D_METHOD("world_enable_sse2_fallback", "world_id", "flag"), &Box2DNative::world_enable_sse2_fallback);
	ClassDB::bind_method(D_METHOD("world_get_awake_body_count", "world_id"), &Box2DNative::world_get_awake_body_count);
	ClassDB::bind_method(D_METHOD("world_get_profile", "world_id"), &Box2DNative::world_get_profile);
	ClassDB::bind_method(D_METHOD("world_get_counters", "world_id"), &Box2DNative::world_get_counters);
	ClassDB::bind_method(D_METHOD("world_get_max_capacity", "world_id"), &Box2DNative::world_get_max_capacity);
	ClassDB::bind_method(D_METHOD("world_set_user_data", "world_id", "user_data"), &Box2DNative::world_set_user_data);
	ClassDB::bind_method(D_METHOD("world_get_user_data", "world_id"), &Box2DNative::world_get_user_data);
	ClassDB::bind_method(D_METHOD("world_set_worker_count", "world_id", "count"), &Box2DNative::world_set_worker_count);
	ClassDB::bind_method(D_METHOD("world_get_worker_count", "world_id"), &Box2DNative::world_get_worker_count);
	ClassDB::bind_method(D_METHOD("world_dump_memory_stats", "world_id"), &Box2DNative::world_dump_memory_stats);
	ClassDB::bind_method(D_METHOD("world_rebuild_static_tree", "world_id"), &Box2DNative::world_rebuild_static_tree);
	ClassDB::bind_method(D_METHOD("world_get_state_hash", "world_id"), &Box2DNative::world_get_state_hash);
	ClassDB::bind_method(D_METHOD("world_get_snapshot", "world_id"), &Box2DNative::world_get_snapshot);
	ClassDB::bind_method(D_METHOD("world_restore_from_snapshot", "world_id", "image"), &Box2DNative::world_restore_from_snapshot);
	ClassDB::bind_method(D_METHOD("world_create_from_snapshot", "image", "worker_count"), &Box2DNative::world_create_from_snapshot, DEFVAL(1));

	// Body API
	ClassDB::bind_method(D_METHOD("body_create", "world_id", "def"), &Box2DNative::body_create, DEFVAL(Dictionary()));
	ClassDB::bind_method(D_METHOD("body_destroy", "body_id"), &Box2DNative::body_destroy);
	ClassDB::bind_method(D_METHOD("body_is_valid", "body_id"), &Box2DNative::body_is_valid);
	ClassDB::bind_method(D_METHOD("body_get_type", "body_id"), &Box2DNative::body_get_type);
	ClassDB::bind_method(D_METHOD("body_set_type", "body_id", "type"), &Box2DNative::body_set_type);
	ClassDB::bind_method(D_METHOD("body_set_name", "body_id", "name"), &Box2DNative::body_set_name);
	ClassDB::bind_method(D_METHOD("body_get_name", "body_id"), &Box2DNative::body_get_name);
	ClassDB::bind_method(D_METHOD("body_set_user_data", "body_id", "user_data"), &Box2DNative::body_set_user_data);
	ClassDB::bind_method(D_METHOD("body_get_user_data", "body_id"), &Box2DNative::body_get_user_data);
	ClassDB::bind_method(D_METHOD("body_get_position", "body_id"), &Box2DNative::body_get_position);
	ClassDB::bind_method(D_METHOD("body_get_rotation", "body_id"), &Box2DNative::body_get_rotation);
	ClassDB::bind_method(D_METHOD("body_get_transform", "body_id"), &Box2DNative::body_get_transform);
	ClassDB::bind_method(D_METHOD("body_set_transform", "body_id", "position", "rotation"), &Box2DNative::body_set_transform);
	ClassDB::bind_method(D_METHOD("body_get_local_point", "body_id", "world_point"), &Box2DNative::body_get_local_point);
	ClassDB::bind_method(D_METHOD("body_get_world_point", "body_id", "local_point"), &Box2DNative::body_get_world_point);
	ClassDB::bind_method(D_METHOD("body_get_local_vector", "body_id", "world_vector"), &Box2DNative::body_get_local_vector);
	ClassDB::bind_method(D_METHOD("body_get_world_vector", "body_id", "local_vector"), &Box2DNative::body_get_world_vector);
	ClassDB::bind_method(D_METHOD("body_get_linear_velocity", "body_id"), &Box2DNative::body_get_linear_velocity);
	ClassDB::bind_method(D_METHOD("body_get_angular_velocity", "body_id"), &Box2DNative::body_get_angular_velocity);
	ClassDB::bind_method(D_METHOD("body_set_linear_velocity", "body_id", "velocity"), &Box2DNative::body_set_linear_velocity);
	ClassDB::bind_method(D_METHOD("body_set_angular_velocity", "body_id", "velocity"), &Box2DNative::body_set_angular_velocity);
	ClassDB::bind_method(D_METHOD("body_set_target_transform", "body_id", "target", "time_step", "wake"), &Box2DNative::body_set_target_transform, DEFVAL(true));
	ClassDB::bind_method(D_METHOD("body_get_local_point_velocity", "body_id", "local_point"), &Box2DNative::body_get_local_point_velocity);
	ClassDB::bind_method(D_METHOD("body_get_world_point_velocity", "body_id", "world_point"), &Box2DNative::body_get_world_point_velocity);
	ClassDB::bind_method(D_METHOD("body_apply_force", "body_id", "force", "point", "wake"), &Box2DNative::body_apply_force, DEFVAL(true));
	ClassDB::bind_method(D_METHOD("body_apply_force_to_center", "body_id", "force", "wake"), &Box2DNative::body_apply_force_to_center, DEFVAL(true));
	ClassDB::bind_method(D_METHOD("body_apply_torque", "body_id", "torque", "wake"), &Box2DNative::body_apply_torque, DEFVAL(true));
	ClassDB::bind_method(D_METHOD("body_clear_forces", "body_id"), &Box2DNative::body_clear_forces);
	ClassDB::bind_method(D_METHOD("body_apply_linear_impulse", "body_id", "impulse", "point", "wake"), &Box2DNative::body_apply_linear_impulse, DEFVAL(true));
	ClassDB::bind_method(D_METHOD("body_apply_linear_impulse_to_center", "body_id", "impulse", "wake"), &Box2DNative::body_apply_linear_impulse_to_center, DEFVAL(true));
	ClassDB::bind_method(D_METHOD("body_apply_angular_impulse", "body_id", "impulse", "wake"), &Box2DNative::body_apply_angular_impulse, DEFVAL(true));
	ClassDB::bind_method(D_METHOD("body_get_mass", "body_id"), &Box2DNative::body_get_mass);
	ClassDB::bind_method(D_METHOD("body_get_rotational_inertia", "body_id"), &Box2DNative::body_get_rotational_inertia);
	ClassDB::bind_method(D_METHOD("body_get_local_center", "body_id"), &Box2DNative::body_get_local_center);
	ClassDB::bind_method(D_METHOD("body_get_world_center", "body_id"), &Box2DNative::body_get_world_center);
	ClassDB::bind_method(D_METHOD("body_set_mass_data", "body_id", "mass_data"), &Box2DNative::body_set_mass_data);
	ClassDB::bind_method(D_METHOD("body_get_mass_data", "body_id"), &Box2DNative::body_get_mass_data);
	ClassDB::bind_method(D_METHOD("body_update_mass_from_shapes", "body_id"), &Box2DNative::body_update_mass_from_shapes);
	ClassDB::bind_method(D_METHOD("body_set_linear_damping", "body_id", "damping"), &Box2DNative::body_set_linear_damping);
	ClassDB::bind_method(D_METHOD("body_get_linear_damping", "body_id"), &Box2DNative::body_get_linear_damping);
	ClassDB::bind_method(D_METHOD("body_set_angular_damping", "body_id", "damping"), &Box2DNative::body_set_angular_damping);
	ClassDB::bind_method(D_METHOD("body_get_angular_damping", "body_id"), &Box2DNative::body_get_angular_damping);
	ClassDB::bind_method(D_METHOD("body_set_gravity_scale", "body_id", "gravity_scale"), &Box2DNative::body_set_gravity_scale);
	ClassDB::bind_method(D_METHOD("body_get_gravity_scale", "body_id"), &Box2DNative::body_get_gravity_scale);
	ClassDB::bind_method(D_METHOD("body_is_awake", "body_id"), &Box2DNative::body_is_awake);
	ClassDB::bind_method(D_METHOD("body_set_awake", "body_id", "awake"), &Box2DNative::body_set_awake);
	ClassDB::bind_method(D_METHOD("body_wake_touching", "body_id"), &Box2DNative::body_wake_touching);
	ClassDB::bind_method(D_METHOD("body_enable_sleeping", "body_id", "enable"), &Box2DNative::body_enable_sleeping);
	ClassDB::bind_method(D_METHOD("body_is_sleeping_enabled", "body_id"), &Box2DNative::body_is_sleeping_enabled);
	ClassDB::bind_method(D_METHOD("body_set_sleep_threshold", "body_id", "threshold"), &Box2DNative::body_set_sleep_threshold);
	ClassDB::bind_method(D_METHOD("body_get_sleep_threshold", "body_id"), &Box2DNative::body_get_sleep_threshold);
	ClassDB::bind_method(D_METHOD("body_set_safety_factor", "body_id", "factor"), &Box2DNative::body_set_safety_factor);
	ClassDB::bind_method(D_METHOD("body_get_safety_factor", "body_id"), &Box2DNative::body_get_safety_factor);
	ClassDB::bind_method(D_METHOD("body_is_enabled", "body_id"), &Box2DNative::body_is_enabled);
	ClassDB::bind_method(D_METHOD("body_disable", "body_id"), &Box2DNative::body_disable);
	ClassDB::bind_method(D_METHOD("body_enable", "body_id"), &Box2DNative::body_enable);
	ClassDB::bind_method(D_METHOD("body_set_fixed_rotation", "body_id", "flag"), &Box2DNative::body_set_fixed_rotation);
	ClassDB::bind_method(D_METHOD("body_is_fixed_rotation", "body_id"), &Box2DNative::body_is_fixed_rotation);
	ClassDB::bind_method(D_METHOD("body_set_bullet", "body_id", "flag"), &Box2DNative::body_set_bullet);
	ClassDB::bind_method(D_METHOD("body_is_bullet", "body_id"), &Box2DNative::body_is_bullet);
	ClassDB::bind_method(D_METHOD("body_enable_contact_recycling", "body_id", "flag"), &Box2DNative::body_enable_contact_recycling);
	ClassDB::bind_method(D_METHOD("body_is_contact_recycling_enabled", "body_id"), &Box2DNative::body_is_contact_recycling_enabled);
	ClassDB::bind_method(D_METHOD("body_enable_contact_events", "body_id", "flag"), &Box2DNative::body_enable_contact_events);
	ClassDB::bind_method(D_METHOD("body_enable_hit_events", "body_id", "flag"), &Box2DNative::body_enable_hit_events);
	ClassDB::bind_method(D_METHOD("body_get_world", "body_id"), &Box2DNative::body_get_world);
	ClassDB::bind_method(D_METHOD("body_get_shape_count", "body_id"), &Box2DNative::body_get_shape_count);
	ClassDB::bind_method(D_METHOD("body_get_shapes", "body_id"), &Box2DNative::body_get_shapes);
	ClassDB::bind_method(D_METHOD("body_get_joint_count", "body_id"), &Box2DNative::body_get_joint_count);
	ClassDB::bind_method(D_METHOD("body_get_joints", "body_id"), &Box2DNative::body_get_joints);
	ClassDB::bind_method(D_METHOD("body_get_contact_capacity", "body_id"), &Box2DNative::body_get_contact_capacity);
	ClassDB::bind_method(D_METHOD("body_get_contact_data", "body_id"), &Box2DNative::body_get_contact_data);
	ClassDB::bind_method(D_METHOD("body_compute_bounds", "body_id"), &Box2DNative::body_compute_bounds);
	ClassDB::bind_method(D_METHOD("body_get_min_extent", "body_id"), &Box2DNative::body_get_min_extent);
	ClassDB::bind_method(D_METHOD("body_get_max_extent", "body_id"), &Box2DNative::body_get_max_extent);
	ClassDB::bind_method(D_METHOD("body_get_max_extent_from_origin", "body_id"), &Box2DNative::body_get_max_extent_from_origin);

	// Shape API
	ClassDB::bind_method(D_METHOD("shape_create_circle", "body_id", "def", "circle"), &Box2DNative::shape_create_circle);
	ClassDB::bind_method(D_METHOD("shape_create_segment", "body_id", "def", "segment"), &Box2DNative::shape_create_segment);
	ClassDB::bind_method(D_METHOD("shape_create_chain_segment", "body_id", "def", "chain_segment"), &Box2DNative::shape_create_chain_segment);
	ClassDB::bind_method(D_METHOD("shape_create_capsule", "body_id", "def", "capsule"), &Box2DNative::shape_create_capsule);
	ClassDB::bind_method(D_METHOD("shape_create_polygon", "body_id", "def", "polygon"), &Box2DNative::shape_create_polygon);
	ClassDB::bind_method(D_METHOD("shape_destroy", "shape_id", "update_body_mass"), &Box2DNative::shape_destroy, DEFVAL(true));
	ClassDB::bind_method(D_METHOD("shape_is_valid", "shape_id"), &Box2DNative::shape_is_valid);
	ClassDB::bind_method(D_METHOD("shape_get_type", "shape_id"), &Box2DNative::shape_get_type);
	ClassDB::bind_method(D_METHOD("shape_get_body", "shape_id"), &Box2DNative::shape_get_body);
	ClassDB::bind_method(D_METHOD("shape_get_world", "shape_id"), &Box2DNative::shape_get_world);
	ClassDB::bind_method(D_METHOD("shape_is_sensor", "shape_id"), &Box2DNative::shape_is_sensor);
	ClassDB::bind_method(D_METHOD("shape_set_user_data", "shape_id", "user_data"), &Box2DNative::shape_set_user_data);
	ClassDB::bind_method(D_METHOD("shape_get_user_data", "shape_id"), &Box2DNative::shape_get_user_data);
	ClassDB::bind_method(D_METHOD("shape_set_density", "shape_id", "density", "update_body_mass"), &Box2DNative::shape_set_density, DEFVAL(true));
	ClassDB::bind_method(D_METHOD("shape_get_density", "shape_id"), &Box2DNative::shape_get_density);
	ClassDB::bind_method(D_METHOD("shape_set_friction", "shape_id", "friction"), &Box2DNative::shape_set_friction);
	ClassDB::bind_method(D_METHOD("shape_get_friction", "shape_id"), &Box2DNative::shape_get_friction);
	ClassDB::bind_method(D_METHOD("shape_set_restitution", "shape_id", "restitution"), &Box2DNative::shape_set_restitution);
	ClassDB::bind_method(D_METHOD("shape_get_restitution", "shape_id"), &Box2DNative::shape_get_restitution);
	ClassDB::bind_method(D_METHOD("shape_set_user_material", "shape_id", "material"), &Box2DNative::shape_set_user_material);
	ClassDB::bind_method(D_METHOD("shape_get_user_material", "shape_id"), &Box2DNative::shape_get_user_material);
	ClassDB::bind_method(D_METHOD("shape_set_surface_material", "shape_id", "material"), &Box2DNative::shape_set_surface_material);
	ClassDB::bind_method(D_METHOD("shape_get_surface_material", "shape_id"), &Box2DNative::shape_get_surface_material);
	ClassDB::bind_method(D_METHOD("shape_get_filter", "shape_id"), &Box2DNative::shape_get_filter);
	ClassDB::bind_method(D_METHOD("shape_set_filter", "shape_id", "filter"), &Box2DNative::shape_set_filter);
	ClassDB::bind_method(D_METHOD("shape_enable_sensor_events", "shape_id", "flag"), &Box2DNative::shape_enable_sensor_events);
	ClassDB::bind_method(D_METHOD("shape_are_sensor_events_enabled", "shape_id"), &Box2DNative::shape_are_sensor_events_enabled);
	ClassDB::bind_method(D_METHOD("shape_enable_contact_events", "shape_id", "flag"), &Box2DNative::shape_enable_contact_events);
	ClassDB::bind_method(D_METHOD("shape_are_contact_events_enabled", "shape_id"), &Box2DNative::shape_are_contact_events_enabled);
	ClassDB::bind_method(D_METHOD("shape_enable_pre_solve_events", "shape_id", "flag"), &Box2DNative::shape_enable_pre_solve_events);
	ClassDB::bind_method(D_METHOD("shape_are_pre_solve_events_enabled", "shape_id"), &Box2DNative::shape_are_pre_solve_events_enabled);
	ClassDB::bind_method(D_METHOD("shape_enable_hit_events", "shape_id", "flag"), &Box2DNative::shape_enable_hit_events);
	ClassDB::bind_method(D_METHOD("shape_are_hit_events_enabled", "shape_id"), &Box2DNative::shape_are_hit_events_enabled);
	ClassDB::bind_method(D_METHOD("shape_test_point", "shape_id", "point"), &Box2DNative::shape_test_point);
	ClassDB::bind_method(D_METHOD("shape_cast_ray", "shape_id", "origin", "translation"), &Box2DNative::shape_cast_ray);
	ClassDB::bind_method(D_METHOD("shape_get_circle", "shape_id"), &Box2DNative::shape_get_circle);
	ClassDB::bind_method(D_METHOD("shape_get_segment", "shape_id"), &Box2DNative::shape_get_segment);
	ClassDB::bind_method(D_METHOD("shape_get_chain_segment", "shape_id"), &Box2DNative::shape_get_chain_segment);
	ClassDB::bind_method(D_METHOD("shape_get_capsule", "shape_id"), &Box2DNative::shape_get_capsule);
	ClassDB::bind_method(D_METHOD("shape_get_polygon", "shape_id"), &Box2DNative::shape_get_polygon);
	ClassDB::bind_method(D_METHOD("shape_set_circle", "shape_id", "circle"), &Box2DNative::shape_set_circle);
	ClassDB::bind_method(D_METHOD("shape_set_capsule", "shape_id", "capsule"), &Box2DNative::shape_set_capsule);
	ClassDB::bind_method(D_METHOD("shape_set_segment", "shape_id", "segment"), &Box2DNative::shape_set_segment);
	ClassDB::bind_method(D_METHOD("shape_set_polygon", "shape_id", "polygon"), &Box2DNative::shape_set_polygon);
	ClassDB::bind_method(D_METHOD("shape_set_chain_segment", "shape_id", "chain_segment"), &Box2DNative::shape_set_chain_segment);
	ClassDB::bind_method(D_METHOD("shape_get_parent_chain", "shape_id"), &Box2DNative::shape_get_parent_chain);
	ClassDB::bind_method(D_METHOD("shape_get_contact_capacity", "shape_id"), &Box2DNative::shape_get_contact_capacity);
	ClassDB::bind_method(D_METHOD("shape_get_contact_data", "shape_id"), &Box2DNative::shape_get_contact_data);
	ClassDB::bind_method(D_METHOD("shape_get_sensor_capacity", "shape_id"), &Box2DNative::shape_get_sensor_capacity);
	ClassDB::bind_method(D_METHOD("shape_get_sensor_data", "shape_id"), &Box2DNative::shape_get_sensor_data);
	ClassDB::bind_method(D_METHOD("shape_get_bounds", "shape_id"), &Box2DNative::shape_get_bounds);
	ClassDB::bind_method(D_METHOD("shape_compute_mass_data", "shape_id"), &Box2DNative::shape_compute_mass_data);
	ClassDB::bind_method(D_METHOD("shape_get_closest_point", "shape_id", "target"), &Box2DNative::shape_get_closest_point);
	ClassDB::bind_method(D_METHOD("shape_apply_wind", "shape_id", "wind", "drag", "lift", "wake"), &Box2DNative::shape_apply_wind, DEFVAL(true));

	// Chain API
	ClassDB::bind_method(D_METHOD("chain_create", "body_id", "def"), &Box2DNative::chain_create);
	ClassDB::bind_method(D_METHOD("chain_destroy", "chain_id"), &Box2DNative::chain_destroy);
	ClassDB::bind_method(D_METHOD("chain_is_valid", "chain_id"), &Box2DNative::chain_is_valid);
	ClassDB::bind_method(D_METHOD("chain_get_world", "chain_id"), &Box2DNative::chain_get_world);
	ClassDB::bind_method(D_METHOD("chain_get_segment_count", "chain_id"), &Box2DNative::chain_get_segment_count);
	ClassDB::bind_method(D_METHOD("chain_get_segments", "chain_id"), &Box2DNative::chain_get_segments);
	ClassDB::bind_method(D_METHOD("chain_set_all_surface_materials", "chain_id", "material"), &Box2DNative::chain_set_all_surface_materials);
	ClassDB::bind_method(D_METHOD("chain_set_surface_material", "chain_id", "material", "segment_index"), &Box2DNative::chain_set_surface_material);
	ClassDB::bind_method(D_METHOD("chain_get_surface_material", "chain_id", "segment_index"), &Box2DNative::chain_get_surface_material);

	// Contact API
	ClassDB::bind_method(D_METHOD("contact_is_valid", "contact_id"), &Box2DNative::contact_is_valid);
	ClassDB::bind_method(D_METHOD("contact_get_data", "contact_id"), &Box2DNative::contact_get_data);

	// Base Joint API
	ClassDB::bind_method(D_METHOD("joint_destroy", "joint_id"), &Box2DNative::joint_destroy);
	ClassDB::bind_method(D_METHOD("joint_is_valid", "joint_id"), &Box2DNative::joint_is_valid);
	ClassDB::bind_method(D_METHOD("joint_get_type", "joint_id"), &Box2DNative::joint_get_type);
	ClassDB::bind_method(D_METHOD("joint_get_body_a", "joint_id"), &Box2DNative::joint_get_body_a);
	ClassDB::bind_method(D_METHOD("joint_get_body_b", "joint_id"), &Box2DNative::joint_get_body_b);
	ClassDB::bind_method(D_METHOD("joint_get_world", "joint_id"), &Box2DNative::joint_get_world);
	ClassDB::bind_method(D_METHOD("joint_set_local_frame_a", "joint_id", "local_frame"), &Box2DNative::joint_set_local_frame_a);
	ClassDB::bind_method(D_METHOD("joint_get_local_frame_a", "joint_id"), &Box2DNative::joint_get_local_frame_a);
	ClassDB::bind_method(D_METHOD("joint_set_local_frame_b", "joint_id", "local_frame"), &Box2DNative::joint_set_local_frame_b);
	ClassDB::bind_method(D_METHOD("joint_get_local_frame_b", "joint_id"), &Box2DNative::joint_get_local_frame_b);
	ClassDB::bind_method(D_METHOD("joint_set_collide_connected", "joint_id", "should_collide"), &Box2DNative::joint_set_collide_connected);
	ClassDB::bind_method(D_METHOD("joint_get_collide_connected", "joint_id"), &Box2DNative::joint_get_collide_connected);
	ClassDB::bind_method(D_METHOD("joint_set_user_data", "joint_id", "user_data"), &Box2DNative::joint_set_user_data);
	ClassDB::bind_method(D_METHOD("joint_get_user_data", "joint_id"), &Box2DNative::joint_get_user_data);
	ClassDB::bind_method(D_METHOD("joint_wake_bodies", "joint_id"), &Box2DNative::joint_wake_bodies);
	ClassDB::bind_method(D_METHOD("joint_get_constraint_force", "joint_id"), &Box2DNative::joint_get_constraint_force);
	ClassDB::bind_method(D_METHOD("joint_get_constraint_torque", "joint_id"), &Box2DNative::joint_get_constraint_torque);
	ClassDB::bind_method(D_METHOD("joint_get_linear_separation", "joint_id"), &Box2DNative::joint_get_linear_separation);
	ClassDB::bind_method(D_METHOD("joint_get_angular_separation", "joint_id"), &Box2DNative::joint_get_angular_separation);
	ClassDB::bind_method(D_METHOD("joint_set_constraint_tuning", "joint_id", "hertz", "damping_ratio"), &Box2DNative::joint_set_constraint_tuning);
	ClassDB::bind_method(D_METHOD("joint_get_constraint_tuning", "joint_id"), &Box2DNative::joint_get_constraint_tuning);
	ClassDB::bind_method(D_METHOD("joint_set_force_threshold", "joint_id", "threshold"), &Box2DNative::joint_set_force_threshold);
	ClassDB::bind_method(D_METHOD("joint_get_force_threshold", "joint_id"), &Box2DNative::joint_get_force_threshold);
	ClassDB::bind_method(D_METHOD("joint_set_torque_threshold", "joint_id", "threshold"), &Box2DNative::joint_set_torque_threshold);
	ClassDB::bind_method(D_METHOD("joint_get_torque_threshold", "joint_id"), &Box2DNative::joint_get_torque_threshold);

	// Distance Joint
	ClassDB::bind_method(D_METHOD("distance_joint_create", "world_id", "def"), &Box2DNative::distance_joint_create);
	ClassDB::bind_method(D_METHOD("distance_joint_set_rest_length", "joint_id", "length"), &Box2DNative::distance_joint_set_rest_length);
	ClassDB::bind_method(D_METHOD("distance_joint_get_rest_length", "joint_id"), &Box2DNative::distance_joint_get_rest_length);
	ClassDB::bind_method(D_METHOD("distance_joint_enable_spring", "joint_id", "enable"), &Box2DNative::distance_joint_enable_spring);
	ClassDB::bind_method(D_METHOD("distance_joint_is_spring_enabled", "joint_id"), &Box2DNative::distance_joint_is_spring_enabled);
	ClassDB::bind_method(D_METHOD("distance_joint_set_spring_force_range", "joint_id", "lower_force", "upper_force"), &Box2DNative::distance_joint_set_spring_force_range);
	ClassDB::bind_method(D_METHOD("distance_joint_get_spring_force_range", "joint_id"), &Box2DNative::distance_joint_get_spring_force_range);
	ClassDB::bind_method(D_METHOD("distance_joint_set_spring_hertz", "joint_id", "hertz"), &Box2DNative::distance_joint_set_spring_hertz);
	ClassDB::bind_method(D_METHOD("distance_joint_get_spring_hertz", "joint_id"), &Box2DNative::distance_joint_get_spring_hertz);
	ClassDB::bind_method(D_METHOD("distance_joint_set_spring_damping_ratio", "joint_id", "damping_ratio"), &Box2DNative::distance_joint_set_spring_damping_ratio);
	ClassDB::bind_method(D_METHOD("distance_joint_get_spring_damping_ratio", "joint_id"), &Box2DNative::distance_joint_get_spring_damping_ratio);
	ClassDB::bind_method(D_METHOD("distance_joint_get_spring_force", "joint_id"), &Box2DNative::distance_joint_get_spring_force);
	ClassDB::bind_method(D_METHOD("distance_joint_enable_limit", "joint_id", "enable"), &Box2DNative::distance_joint_enable_limit);
	ClassDB::bind_method(D_METHOD("distance_joint_is_limit_enabled", "joint_id"), &Box2DNative::distance_joint_is_limit_enabled);
	ClassDB::bind_method(D_METHOD("distance_joint_set_limits", "joint_id", "min_length", "max_length"), &Box2DNative::distance_joint_set_limits);
	ClassDB::bind_method(D_METHOD("distance_joint_get_lower_limit", "joint_id"), &Box2DNative::distance_joint_get_lower_limit);
	ClassDB::bind_method(D_METHOD("distance_joint_get_upper_limit", "joint_id"), &Box2DNative::distance_joint_get_upper_limit);
	ClassDB::bind_method(D_METHOD("distance_joint_get_current_length", "joint_id"), &Box2DNative::distance_joint_get_current_length);
	ClassDB::bind_method(D_METHOD("distance_joint_enable_motor", "joint_id", "enable"), &Box2DNative::distance_joint_enable_motor);
	ClassDB::bind_method(D_METHOD("distance_joint_is_motor_enabled", "joint_id"), &Box2DNative::distance_joint_is_motor_enabled);
	ClassDB::bind_method(D_METHOD("distance_joint_set_target_motor_speed", "joint_id", "speed"), &Box2DNative::distance_joint_set_target_motor_speed);
	ClassDB::bind_method(D_METHOD("distance_joint_get_target_motor_speed", "joint_id"), &Box2DNative::distance_joint_get_target_motor_speed);
	ClassDB::bind_method(D_METHOD("distance_joint_set_max_motor_force", "joint_id", "force"), &Box2DNative::distance_joint_set_max_motor_force);
	ClassDB::bind_method(D_METHOD("distance_joint_get_max_motor_force", "joint_id"), &Box2DNative::distance_joint_get_max_motor_force);
	ClassDB::bind_method(D_METHOD("distance_joint_get_current_motor_force", "joint_id"), &Box2DNative::distance_joint_get_current_motor_force);

	// Filter Joint
	ClassDB::bind_method(D_METHOD("filter_joint_create", "world_id", "def"), &Box2DNative::filter_joint_create);

	// Motor Joint
	ClassDB::bind_method(D_METHOD("motor_joint_create", "world_id", "def"), &Box2DNative::motor_joint_create);
	ClassDB::bind_method(D_METHOD("motor_joint_set_linear_velocity", "joint_id", "velocity"), &Box2DNative::motor_joint_set_linear_velocity);
	ClassDB::bind_method(D_METHOD("motor_joint_get_linear_velocity", "joint_id"), &Box2DNative::motor_joint_get_linear_velocity);
	ClassDB::bind_method(D_METHOD("motor_joint_set_angular_velocity", "joint_id", "velocity"), &Box2DNative::motor_joint_set_angular_velocity);
	ClassDB::bind_method(D_METHOD("motor_joint_get_angular_velocity", "joint_id"), &Box2DNative::motor_joint_get_angular_velocity);
	ClassDB::bind_method(D_METHOD("motor_joint_set_max_velocity_force", "joint_id", "max_force"), &Box2DNative::motor_joint_set_max_velocity_force);
	ClassDB::bind_method(D_METHOD("motor_joint_get_max_velocity_force", "joint_id"), &Box2DNative::motor_joint_get_max_velocity_force);
	ClassDB::bind_method(D_METHOD("motor_joint_set_max_velocity_torque", "joint_id", "max_torque"), &Box2DNative::motor_joint_set_max_velocity_torque);
	ClassDB::bind_method(D_METHOD("motor_joint_get_max_velocity_torque", "joint_id"), &Box2DNative::motor_joint_get_max_velocity_torque);
	ClassDB::bind_method(D_METHOD("motor_joint_set_linear_hertz", "joint_id", "hertz"), &Box2DNative::motor_joint_set_linear_hertz);
	ClassDB::bind_method(D_METHOD("motor_joint_get_linear_hertz", "joint_id"), &Box2DNative::motor_joint_get_linear_hertz);
	ClassDB::bind_method(D_METHOD("motor_joint_set_linear_damping_ratio", "joint_id", "damping"), &Box2DNative::motor_joint_set_linear_damping_ratio);
	ClassDB::bind_method(D_METHOD("motor_joint_get_linear_damping_ratio", "joint_id"), &Box2DNative::motor_joint_get_linear_damping_ratio);
	ClassDB::bind_method(D_METHOD("motor_joint_set_angular_hertz", "joint_id", "hertz"), &Box2DNative::motor_joint_set_angular_hertz);
	ClassDB::bind_method(D_METHOD("motor_joint_get_angular_hertz", "joint_id"), &Box2DNative::motor_joint_get_angular_hertz);
	ClassDB::bind_method(D_METHOD("motor_joint_set_angular_damping_ratio", "joint_id", "damping"), &Box2DNative::motor_joint_set_angular_damping_ratio);
	ClassDB::bind_method(D_METHOD("motor_joint_get_angular_damping_ratio", "joint_id"), &Box2DNative::motor_joint_get_angular_damping_ratio);
	ClassDB::bind_method(D_METHOD("motor_joint_set_max_spring_force", "joint_id", "max_force"), &Box2DNative::motor_joint_set_max_spring_force);
	ClassDB::bind_method(D_METHOD("motor_joint_get_max_spring_force", "joint_id"), &Box2DNative::motor_joint_get_max_spring_force);
	ClassDB::bind_method(D_METHOD("motor_joint_set_max_spring_torque", "joint_id", "max_torque"), &Box2DNative::motor_joint_set_max_spring_torque);
	ClassDB::bind_method(D_METHOD("motor_joint_get_max_spring_torque", "joint_id"), &Box2DNative::motor_joint_get_max_spring_torque);

	// Mover Joint
	ClassDB::bind_method(D_METHOD("mover_joint_create", "world_id", "def"), &Box2DNative::mover_joint_create);
	ClassDB::bind_method(D_METHOD("mover_joint_set_linear_velocity", "joint_id", "velocity"), &Box2DNative::mover_joint_set_linear_velocity);
	ClassDB::bind_method(D_METHOD("mover_joint_get_linear_velocity", "joint_id"), &Box2DNative::mover_joint_get_linear_velocity);
	ClassDB::bind_method(D_METHOD("mover_joint_set_max_velocity_force", "joint_id", "max_force"), &Box2DNative::mover_joint_set_max_velocity_force);
	ClassDB::bind_method(D_METHOD("mover_joint_get_max_velocity_force", "joint_id"), &Box2DNative::mover_joint_get_max_velocity_force);

	// Pogo Joint
	ClassDB::bind_method(D_METHOD("pogo_joint_create", "world_id", "def"), &Box2DNative::pogo_joint_create);
	ClassDB::bind_method(D_METHOD("pogo_joint_set_rest_length", "joint_id", "length"), &Box2DNative::pogo_joint_set_rest_length);
	ClassDB::bind_method(D_METHOD("pogo_joint_get_rest_length", "joint_id"), &Box2DNative::pogo_joint_get_rest_length);
	ClassDB::bind_method(D_METHOD("pogo_joint_set_spring_hertz", "joint_id", "hertz"), &Box2DNative::pogo_joint_set_spring_hertz);
	ClassDB::bind_method(D_METHOD("pogo_joint_get_spring_hertz", "joint_id"), &Box2DNative::pogo_joint_get_spring_hertz);
	ClassDB::bind_method(D_METHOD("pogo_joint_set_spring_damping_ratio", "joint_id", "damping_ratio"), &Box2DNative::pogo_joint_set_spring_damping_ratio);
	ClassDB::bind_method(D_METHOD("pogo_joint_get_spring_damping_ratio", "joint_id"), &Box2DNative::pogo_joint_get_spring_damping_ratio);
	ClassDB::bind_method(D_METHOD("pogo_joint_get_current_length", "joint_id"), &Box2DNative::pogo_joint_get_current_length);
	ClassDB::bind_method(D_METHOD("pogo_joint_get_current_speed", "joint_id"), &Box2DNative::pogo_joint_get_current_speed);
	ClassDB::bind_method(D_METHOD("pogo_joint_get_impulse", "joint_id"), &Box2DNative::pogo_joint_get_impulse);

	// Prismatic Joint
	ClassDB::bind_method(D_METHOD("prismatic_joint_create", "world_id", "def"), &Box2DNative::prismatic_joint_create);
	ClassDB::bind_method(D_METHOD("prismatic_joint_enable_spring", "joint_id", "enable"), &Box2DNative::prismatic_joint_enable_spring);
	ClassDB::bind_method(D_METHOD("prismatic_joint_is_spring_enabled", "joint_id"), &Box2DNative::prismatic_joint_is_spring_enabled);
	ClassDB::bind_method(D_METHOD("prismatic_joint_set_spring_hertz", "joint_id", "hertz"), &Box2DNative::prismatic_joint_set_spring_hertz);
	ClassDB::bind_method(D_METHOD("prismatic_joint_get_spring_hertz", "joint_id"), &Box2DNative::prismatic_joint_get_spring_hertz);
	ClassDB::bind_method(D_METHOD("prismatic_joint_set_spring_damping_ratio", "joint_id", "damping_ratio"), &Box2DNative::prismatic_joint_set_spring_damping_ratio);
	ClassDB::bind_method(D_METHOD("prismatic_joint_get_spring_damping_ratio", "joint_id"), &Box2DNative::prismatic_joint_get_spring_damping_ratio);
	ClassDB::bind_method(D_METHOD("prismatic_joint_set_target_translation", "joint_id", "translation"), &Box2DNative::prismatic_joint_set_target_translation);
	ClassDB::bind_method(D_METHOD("prismatic_joint_get_target_translation", "joint_id"), &Box2DNative::prismatic_joint_get_target_translation);
	ClassDB::bind_method(D_METHOD("prismatic_joint_enable_limit", "joint_id", "enable"), &Box2DNative::prismatic_joint_enable_limit);
	ClassDB::bind_method(D_METHOD("prismatic_joint_is_limit_enabled", "joint_id"), &Box2DNative::prismatic_joint_is_limit_enabled);
	ClassDB::bind_method(D_METHOD("prismatic_joint_get_lower_limit", "joint_id"), &Box2DNative::prismatic_joint_get_lower_limit);
	ClassDB::bind_method(D_METHOD("prismatic_joint_get_upper_limit", "joint_id"), &Box2DNative::prismatic_joint_get_upper_limit);
	ClassDB::bind_method(D_METHOD("prismatic_joint_set_limits", "joint_id", "lower", "upper"), &Box2DNative::prismatic_joint_set_limits);
	ClassDB::bind_method(D_METHOD("prismatic_joint_enable_motor", "joint_id", "enable"), &Box2DNative::prismatic_joint_enable_motor);
	ClassDB::bind_method(D_METHOD("prismatic_joint_is_motor_enabled", "joint_id"), &Box2DNative::prismatic_joint_is_motor_enabled);
	ClassDB::bind_method(D_METHOD("prismatic_joint_set_target_motor_speed", "joint_id", "speed"), &Box2DNative::prismatic_joint_set_target_motor_speed);
	ClassDB::bind_method(D_METHOD("prismatic_joint_get_target_motor_speed", "joint_id"), &Box2DNative::prismatic_joint_get_target_motor_speed);
	ClassDB::bind_method(D_METHOD("prismatic_joint_set_max_motor_force", "joint_id", "force"), &Box2DNative::prismatic_joint_set_max_motor_force);
	ClassDB::bind_method(D_METHOD("prismatic_joint_get_max_motor_force", "joint_id"), &Box2DNative::prismatic_joint_get_max_motor_force);
	ClassDB::bind_method(D_METHOD("prismatic_joint_get_current_translation", "joint_id"), &Box2DNative::prismatic_joint_get_current_translation);
	ClassDB::bind_method(D_METHOD("prismatic_joint_get_current_speed", "joint_id"), &Box2DNative::prismatic_joint_get_current_speed);
	ClassDB::bind_method(D_METHOD("prismatic_joint_get_current_motor_force", "joint_id"), &Box2DNative::prismatic_joint_get_current_motor_force);

	// Revolute Joint
	ClassDB::bind_method(D_METHOD("revolute_joint_create", "world_id", "def"), &Box2DNative::revolute_joint_create);
	ClassDB::bind_method(D_METHOD("revolute_joint_enable_spring", "joint_id", "enable"), &Box2DNative::revolute_joint_enable_spring);
	ClassDB::bind_method(D_METHOD("revolute_joint_is_spring_enabled", "joint_id"), &Box2DNative::revolute_joint_is_spring_enabled);
	ClassDB::bind_method(D_METHOD("revolute_joint_set_spring_hertz", "joint_id", "hertz"), &Box2DNative::revolute_joint_set_spring_hertz);
	ClassDB::bind_method(D_METHOD("revolute_joint_get_spring_hertz", "joint_id"), &Box2DNative::revolute_joint_get_spring_hertz);
	ClassDB::bind_method(D_METHOD("revolute_joint_set_spring_damping_ratio", "joint_id", "damping_ratio"), &Box2DNative::revolute_joint_set_spring_damping_ratio);
	ClassDB::bind_method(D_METHOD("revolute_joint_get_spring_damping_ratio", "joint_id"), &Box2DNative::revolute_joint_get_spring_damping_ratio);
	ClassDB::bind_method(D_METHOD("revolute_joint_set_target_angle", "joint_id", "angle"), &Box2DNative::revolute_joint_set_target_angle);
	ClassDB::bind_method(D_METHOD("revolute_joint_get_target_angle", "joint_id"), &Box2DNative::revolute_joint_get_target_angle);
	ClassDB::bind_method(D_METHOD("revolute_joint_enable_limit", "joint_id", "enable"), &Box2DNative::revolute_joint_enable_limit);
	ClassDB::bind_method(D_METHOD("revolute_joint_is_limit_enabled", "joint_id"), &Box2DNative::revolute_joint_is_limit_enabled);
	ClassDB::bind_method(D_METHOD("revolute_joint_get_lower_limit", "joint_id"), &Box2DNative::revolute_joint_get_lower_limit);
	ClassDB::bind_method(D_METHOD("revolute_joint_get_upper_limit", "joint_id"), &Box2DNative::revolute_joint_get_upper_limit);
	ClassDB::bind_method(D_METHOD("revolute_joint_set_limits", "joint_id", "lower", "upper"), &Box2DNative::revolute_joint_set_limits);
	ClassDB::bind_method(D_METHOD("revolute_joint_enable_motor", "joint_id", "enable"), &Box2DNative::revolute_joint_enable_motor);
	ClassDB::bind_method(D_METHOD("revolute_joint_is_motor_enabled", "joint_id"), &Box2DNative::revolute_joint_is_motor_enabled);
	ClassDB::bind_method(D_METHOD("revolute_joint_set_target_motor_speed", "joint_id", "speed"), &Box2DNative::revolute_joint_set_target_motor_speed);
	ClassDB::bind_method(D_METHOD("revolute_joint_get_target_motor_speed", "joint_id"), &Box2DNative::revolute_joint_get_target_motor_speed);
	ClassDB::bind_method(D_METHOD("revolute_joint_set_max_motor_torque", "joint_id", "torque"), &Box2DNative::revolute_joint_set_max_motor_torque);
	ClassDB::bind_method(D_METHOD("revolute_joint_get_max_motor_torque", "joint_id"), &Box2DNative::revolute_joint_get_max_motor_torque);
	ClassDB::bind_method(D_METHOD("revolute_joint_get_current_angle", "joint_id"), &Box2DNative::revolute_joint_get_current_angle);
	ClassDB::bind_method(D_METHOD("revolute_joint_get_current_speed", "joint_id"), &Box2DNative::revolute_joint_get_current_speed);
	ClassDB::bind_method(D_METHOD("revolute_joint_get_current_motor_torque", "joint_id"), &Box2DNative::revolute_joint_get_current_motor_torque);

	// Weld Joint
	ClassDB::bind_method(D_METHOD("weld_joint_create", "world_id", "def"), &Box2DNative::weld_joint_create);
	ClassDB::bind_method(D_METHOD("weld_joint_set_linear_hertz", "joint_id", "hertz"), &Box2DNative::weld_joint_set_linear_hertz);
	ClassDB::bind_method(D_METHOD("weld_joint_get_linear_hertz", "joint_id"), &Box2DNative::weld_joint_get_linear_hertz);
	ClassDB::bind_method(D_METHOD("weld_joint_set_linear_damping_ratio", "joint_id", "damping_ratio"), &Box2DNative::weld_joint_set_linear_damping_ratio);
	ClassDB::bind_method(D_METHOD("weld_joint_get_linear_damping_ratio", "joint_id"), &Box2DNative::weld_joint_get_linear_damping_ratio);
	ClassDB::bind_method(D_METHOD("weld_joint_set_angular_hertz", "joint_id", "hertz"), &Box2DNative::weld_joint_set_angular_hertz);
	ClassDB::bind_method(D_METHOD("weld_joint_get_angular_hertz", "joint_id"), &Box2DNative::weld_joint_get_angular_hertz);
	ClassDB::bind_method(D_METHOD("weld_joint_set_angular_damping_ratio", "joint_id", "damping_ratio"), &Box2DNative::weld_joint_set_angular_damping_ratio);
	ClassDB::bind_method(D_METHOD("weld_joint_get_angular_damping_ratio", "joint_id"), &Box2DNative::weld_joint_get_angular_damping_ratio);

	// Motion Lock Joint
	ClassDB::bind_method(D_METHOD("motion_lock_joint_create", "world_id", "def"), &Box2DNative::motion_lock_joint_create);
	ClassDB::bind_method(D_METHOD("motion_lock_joint_enable_linear_lock", "joint_id", "axis", "flag"), &Box2DNative::motion_lock_joint_enable_linear_lock);
	ClassDB::bind_method(D_METHOD("motion_lock_joint_is_linear_lock_enabled", "joint_id", "axis"), &Box2DNative::motion_lock_joint_is_linear_lock_enabled);

	// Wheel Joint
	ClassDB::bind_method(D_METHOD("wheel_joint_create", "world_id", "def"), &Box2DNative::wheel_joint_create);
	ClassDB::bind_method(D_METHOD("wheel_joint_enable_spring", "joint_id", "enable"), &Box2DNative::wheel_joint_enable_spring);
	ClassDB::bind_method(D_METHOD("wheel_joint_is_spring_enabled", "joint_id"), &Box2DNative::wheel_joint_is_spring_enabled);
	ClassDB::bind_method(D_METHOD("wheel_joint_set_spring_hertz", "joint_id", "hertz"), &Box2DNative::wheel_joint_set_spring_hertz);
	ClassDB::bind_method(D_METHOD("wheel_joint_get_spring_hertz", "joint_id"), &Box2DNative::wheel_joint_get_spring_hertz);
	ClassDB::bind_method(D_METHOD("wheel_joint_set_spring_damping_ratio", "joint_id", "damping_ratio"), &Box2DNative::wheel_joint_set_spring_damping_ratio);
	ClassDB::bind_method(D_METHOD("wheel_joint_get_spring_damping_ratio", "joint_id"), &Box2DNative::wheel_joint_get_spring_damping_ratio);
	ClassDB::bind_method(D_METHOD("wheel_joint_enable_limit", "joint_id", "enable"), &Box2DNative::wheel_joint_enable_limit);
	ClassDB::bind_method(D_METHOD("wheel_joint_is_limit_enabled", "joint_id"), &Box2DNative::wheel_joint_is_limit_enabled);
	ClassDB::bind_method(D_METHOD("wheel_joint_get_lower_limit", "joint_id"), &Box2DNative::wheel_joint_get_lower_limit);
	ClassDB::bind_method(D_METHOD("wheel_joint_get_upper_limit", "joint_id"), &Box2DNative::wheel_joint_get_upper_limit);
	ClassDB::bind_method(D_METHOD("wheel_joint_set_limits", "joint_id", "lower", "upper"), &Box2DNative::wheel_joint_set_limits);
	ClassDB::bind_method(D_METHOD("wheel_joint_enable_motor", "joint_id", "enable"), &Box2DNative::wheel_joint_enable_motor);
	ClassDB::bind_method(D_METHOD("wheel_joint_is_motor_enabled", "joint_id"), &Box2DNative::wheel_joint_is_motor_enabled);
	ClassDB::bind_method(D_METHOD("wheel_joint_set_target_motor_speed", "joint_id", "speed"), &Box2DNative::wheel_joint_set_target_motor_speed);
	ClassDB::bind_method(D_METHOD("wheel_joint_get_target_motor_speed", "joint_id"), &Box2DNative::wheel_joint_get_target_motor_speed);
	ClassDB::bind_method(D_METHOD("wheel_joint_set_max_motor_torque", "joint_id", "torque"), &Box2DNative::wheel_joint_set_max_motor_torque);
	ClassDB::bind_method(D_METHOD("wheel_joint_get_max_motor_torque", "joint_id"), &Box2DNative::wheel_joint_get_max_motor_torque);
	ClassDB::bind_method(D_METHOD("wheel_joint_get_current_motor_torque", "joint_id"), &Box2DNative::wheel_joint_get_current_motor_torque);

	// Geometry, Polygons, Hulls, Chains
	ClassDB::bind_method(D_METHOD("compute_hull", "points"), &Box2DNative::compute_hull);
	ClassDB::bind_method(D_METHOD("validate_hull", "hull"), &Box2DNative::validate_hull);
	ClassDB::bind_method(D_METHOD("make_polygon", "hull", "radius"), &Box2DNative::make_polygon, DEFVAL(0.0f));
	ClassDB::bind_method(D_METHOD("make_offset_polygon", "hull", "position", "rotation"), &Box2DNative::make_offset_polygon);
	ClassDB::bind_method(D_METHOD("make_offset_rounded_polygon", "hull", "position", "rotation", "radius"), &Box2DNative::make_offset_rounded_polygon);
	ClassDB::bind_method(D_METHOD("make_square", "half_width"), &Box2DNative::make_square);
	ClassDB::bind_method(D_METHOD("make_box", "half_width", "half_height"), &Box2DNative::make_box);
	ClassDB::bind_method(D_METHOD("make_rounded_box", "half_width", "half_height", "radius"), &Box2DNative::make_rounded_box);
	ClassDB::bind_method(D_METHOD("make_offset_box", "half_width", "half_height", "center", "rotation"), &Box2DNative::make_offset_box);
	ClassDB::bind_method(D_METHOD("make_offset_rounded_box", "half_width", "half_height", "center", "rotation", "radius"), &Box2DNative::make_offset_rounded_box);
	ClassDB::bind_method(D_METHOD("transform_polygon", "transform", "polygon"), &Box2DNative::transform_polygon);
	ClassDB::bind_method(D_METHOD("compute_chains", "polygons", "weld_tolerance"), &Box2DNative::compute_chains, DEFVAL(0.005f));

	// Mass & Bounds
	ClassDB::bind_method(D_METHOD("compute_circle_mass", "circle", "density"), &Box2DNative::compute_circle_mass);
	ClassDB::bind_method(D_METHOD("compute_capsule_mass", "capsule", "density"), &Box2DNative::compute_capsule_mass);
	ClassDB::bind_method(D_METHOD("compute_polygon_mass", "polygon", "density"), &Box2DNative::compute_polygon_mass);
	ClassDB::bind_method(D_METHOD("compute_circle_bounds", "circle", "transform"), &Box2DNative::compute_circle_bounds);
	ClassDB::bind_method(D_METHOD("compute_capsule_bounds", "capsule", "transform"), &Box2DNative::compute_capsule_bounds);
	ClassDB::bind_method(D_METHOD("compute_polygon_bounds", "polygon", "transform"), &Box2DNative::compute_polygon_bounds);
	ClassDB::bind_method(D_METHOD("compute_segment_bounds", "segment", "transform"), &Box2DNative::compute_segment_bounds);

	// Point Tests & Local Casts
	ClassDB::bind_method(D_METHOD("point_in_circle", "circle", "point"), &Box2DNative::point_in_circle);
	ClassDB::bind_method(D_METHOD("point_in_capsule", "capsule", "point"), &Box2DNative::point_in_capsule);
	ClassDB::bind_method(D_METHOD("point_in_polygon", "polygon", "point"), &Box2DNative::point_in_polygon);
	ClassDB::bind_method(D_METHOD("cast_ray_circle", "circle", "origin", "translation", "max_fraction"), &Box2DNative::cast_ray_circle, DEFVAL(1.0f));
	ClassDB::bind_method(D_METHOD("cast_ray_capsule", "capsule", "origin", "translation", "max_fraction"), &Box2DNative::cast_ray_capsule, DEFVAL(1.0f));
	ClassDB::bind_method(D_METHOD("cast_ray_segment", "segment", "origin", "translation", "max_fraction", "one_sided"), &Box2DNative::cast_ray_segment, DEFVAL(1.0f), DEFVAL(false));
	ClassDB::bind_method(D_METHOD("cast_ray_polygon", "polygon", "origin", "translation", "max_fraction"), &Box2DNative::cast_ray_polygon, DEFVAL(1.0f));
	ClassDB::bind_method(D_METHOD("cast_shape_circle", "circle", "proxy", "translation", "max_fraction", "can_encroach"), &Box2DNative::cast_shape_circle, DEFVAL(1.0f), DEFVAL(false));
	ClassDB::bind_method(D_METHOD("cast_shape_capsule", "capsule", "proxy", "translation", "max_fraction", "can_encroach"), &Box2DNative::cast_shape_capsule, DEFVAL(1.0f), DEFVAL(false));
	ClassDB::bind_method(D_METHOD("cast_shape_segment", "segment", "proxy", "translation", "max_fraction", "can_encroach"), &Box2DNative::cast_shape_segment, DEFVAL(1.0f), DEFVAL(false));
	ClassDB::bind_method(D_METHOD("cast_shape_polygon", "polygon", "proxy", "translation", "max_fraction", "can_encroach"), &Box2DNative::cast_shape_polygon, DEFVAL(1.0f), DEFVAL(false));
	ClassDB::bind_method(D_METHOD("cast_shape_pair", "proxy_a", "proxy_b", "transform_b_in_a", "translation_b", "max_fraction", "can_encroach"), &Box2DNative::cast_shape_pair, DEFVAL(1.0f), DEFVAL(false));
	ClassDB::bind_method(D_METHOD("make_proxy", "points", "radius"), &Box2DNative::make_proxy, DEFVAL(0.0f));
	ClassDB::bind_method(D_METHOD("make_offset_proxy", "points", "radius", "position", "rotation"), &Box2DNative::make_offset_proxy);

	// Distance, Sweep, TOI & Manifolds
	ClassDB::bind_method(D_METHOD("compute_segment_distance", "p1", "q1", "p2", "q2"), &Box2DNative::compute_segment_distance);
	ClassDB::bind_method(D_METHOD("compute_shape_distance", "proxy_a", "proxy_b", "transform_b_in_a", "use_radii"), &Box2DNative::compute_shape_distance, DEFVAL(true));
	ClassDB::bind_method(D_METHOD("get_sweep_transform", "sweep", "time"), &Box2DNative::get_sweep_transform);
	ClassDB::bind_method(D_METHOD("compute_time_of_impact", "proxy_a", "proxy_b", "sweep_a", "sweep_b", "max_fraction"), &Box2DNative::compute_time_of_impact, DEFVAL(1.0f));
	ClassDB::bind_method(D_METHOD("collide_circles", "circle_a", "circle_b", "xf"), &Box2DNative::collide_circles);
	ClassDB::bind_method(D_METHOD("collide_capsule_and_circle", "capsule_a", "circle_b", "xf"), &Box2DNative::collide_capsule_and_circle);
	ClassDB::bind_method(D_METHOD("collide_segment_and_circle", "segment_a", "circle_b", "xf"), &Box2DNative::collide_segment_and_circle);
	ClassDB::bind_method(D_METHOD("collide_polygon_and_circle", "polygon_a", "circle_b", "xf"), &Box2DNative::collide_polygon_and_circle);
	ClassDB::bind_method(D_METHOD("collide_capsules", "capsule_a", "capsule_b", "xf"), &Box2DNative::collide_capsules);
	ClassDB::bind_method(D_METHOD("collide_segment_and_capsule", "segment_a", "capsule_b", "xf"), &Box2DNative::collide_segment_and_capsule);
	ClassDB::bind_method(D_METHOD("collide_polygon_and_capsule", "polygon_a", "capsule_b", "xf"), &Box2DNative::collide_polygon_and_capsule);
	ClassDB::bind_method(D_METHOD("collide_polygons", "polygon_a", "polygon_b", "xf"), &Box2DNative::collide_polygons);
	ClassDB::bind_method(D_METHOD("collide_segment_and_polygon", "segment_a", "polygon_b", "xf"), &Box2DNative::collide_segment_and_polygon);
	ClassDB::bind_method(D_METHOD("collide_chain_segment_and_circle", "segment_a", "circle_b", "xf"), &Box2DNative::collide_chain_segment_and_circle);
	ClassDB::bind_method(D_METHOD("collide_chain_segment_and_capsule", "segment_a", "capsule_b", "xf"), &Box2DNative::collide_chain_segment_and_capsule);
	ClassDB::bind_method(D_METHOD("collide_chain_segment_and_polygon", "segment_a", "polygon_b", "xf"), &Box2DNative::collide_chain_segment_and_polygon);

	// Character Mover Plane Solver
	ClassDB::bind_method(D_METHOD("solve_planes", "target_delta", "planes"), &Box2DNative::solve_planes);
	ClassDB::bind_method(D_METHOD("clip_vector", "vector", "planes"), &Box2DNative::clip_vector);

	// Math, Diagnostics, Timer & Library Info
	ClassDB::bind_method(D_METHOD("atan2", "y", "x"), &Box2DNative::atan2);
	ClassDB::bind_method(D_METHOD("compute_rotation_between_unit_vectors", "v1", "v2"), &Box2DNative::compute_rotation_between_unit_vectors);
	ClassDB::bind_method(D_METHOD("get_version"), &Box2DNative::get_version);
	ClassDB::bind_method(D_METHOD("get_byte_count"), &Box2DNative::get_byte_count);
	ClassDB::bind_method(D_METHOD("get_graph_color", "index"), &Box2DNative::get_graph_color);
	ClassDB::bind_method(D_METHOD("get_ticks"), &Box2DNative::get_ticks);
	ClassDB::bind_method(D_METHOD("get_milliseconds", "ticks"), &Box2DNative::get_milliseconds);
	ClassDB::bind_method(D_METHOD("get_milliseconds_and_reset", "ticks"), &Box2DNative::get_milliseconds_and_reset);
	ClassDB::bind_method(D_METHOD("is_avx2_available"), &Box2DNative::is_avx2_available);
	ClassDB::bind_method(D_METHOD("is_double_precision"), &Box2DNative::is_double_precision);
	ClassDB::bind_method(D_METHOD("set_length_units_per_meter", "length_units"), &Box2DNative::set_length_units_per_meter);
	ClassDB::bind_method(D_METHOD("get_length_units_per_meter"), &Box2DNative::get_length_units_per_meter);
}
