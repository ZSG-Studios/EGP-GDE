#pragma once

// Pure C++ / Box2D core helpers shared between Box2DNative (GDExtension) and
// the standalone ctest suites. Contains zero godot-cpp dependencies.

#include "box2d/box2d.h"
#include "box2d/collision.h"
#include "box2d/constants.h"
#include "box2d/math_functions.h"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace box2d_native {

// --- ID packing / unpacking (matches Box2D's b2Store*Id / b2Load*Id exactly) ---

inline int64_t pack_world_id(b2WorldId id) {
	return static_cast<int64_t>(b2StoreWorldId(id));
}

inline b2WorldId unpack_world_id(int64_t raw) {
	if (raw <= 0 || raw > static_cast<int64_t>(UINT32_MAX)) {
		return b2_nullWorldId;
	}
	return b2LoadWorldId(static_cast<uint32_t>(raw));
}

inline int64_t pack_body_id(b2BodyId id) {
	return static_cast<int64_t>(b2StoreBodyId(id));
}

inline b2BodyId unpack_body_id(int64_t raw) {
	if (raw == 0) {
		return b2_nullBodyId;
	}
	return b2LoadBodyId(static_cast<uint64_t>(raw));
}

inline int64_t pack_shape_id(b2ShapeId id) {
	return static_cast<int64_t>(b2StoreShapeId(id));
}

inline b2ShapeId unpack_shape_id(int64_t raw) {
	if (raw == 0) {
		return b2_nullShapeId;
	}
	return b2LoadShapeId(static_cast<uint64_t>(raw));
}

inline int64_t pack_chain_id(b2ChainId id) {
	return static_cast<int64_t>(b2StoreChainId(id));
}

inline b2ChainId unpack_chain_id(int64_t raw) {
	if (raw == 0) {
		return b2_nullChainId;
	}
	return b2LoadChainId(static_cast<uint64_t>(raw));
}

inline int64_t pack_joint_id(b2JointId id) {
	return static_cast<int64_t>(b2StoreJointId(id));
}

inline b2JointId unpack_joint_id(int64_t raw) {
	if (raw == 0) {
		return b2_nullJointId;
	}
	return b2LoadJointId(static_cast<uint64_t>(raw));
}

// --- Safe validation helpers ---

inline bool valid_world(int64_t raw, b2WorldId &out) {
	out = unpack_world_id(raw);
	return B2_IS_NON_NULL(out) && b2World_IsValid(out);
}

inline bool valid_body(int64_t raw, b2BodyId &out) {
	out = unpack_body_id(raw);
	return B2_IS_NON_NULL(out) && b2Body_IsValid(out);
}

inline bool valid_shape(int64_t raw, b2ShapeId &out) {
	out = unpack_shape_id(raw);
	return B2_IS_NON_NULL(out) && b2Shape_IsValid(out);
}

inline bool valid_shape_of_type(int64_t raw, b2ShapeType expected, b2ShapeId &out) {
	return valid_shape(raw, out) && b2Shape_GetType(out) == expected;
}

inline bool valid_chain(int64_t raw, b2ChainId &out) {
	out = unpack_chain_id(raw);
	return B2_IS_NON_NULL(out) && b2Chain_IsValid(out);
}

inline bool valid_joint(int64_t raw, b2JointId &out) {
	out = unpack_joint_id(raw);
	return B2_IS_NON_NULL(out) && b2Joint_IsValid(out);
}

inline bool valid_joint_of_type(int64_t raw, b2JointType expected, b2JointId &out) {
	return valid_joint(raw, out) && b2Joint_GetType(out) == expected;
}

// --- Godot PhysicsServer2D::BodyMode mapping (matches Box2DCollisionObject2D::set_mode) ---
// Kept in pure C++ so unit tests can verify the Box2D main port behavior without a Godot runtime:
//   0 = BODY_MODE_STATIC       -> b2_staticBody
//   1 = BODY_MODE_KINEMATIC    -> b2_kinematicBody, enableContactRecycling = false
//   2 = BODY_MODE_RIGID        -> b2_dynamicBody, fixedRotation = false, enableContactRecycling = true
//   3 = BODY_MODE_RIGID_LINEAR -> b2_dynamicBody, fixedRotation = true,  enableContactRecycling = true

enum GodotBodyMode : int {
	GODOT_BODY_MODE_STATIC = 0,
	GODOT_BODY_MODE_KINEMATIC = 1,
	GODOT_BODY_MODE_RIGID = 2,
	GODOT_BODY_MODE_RIGID_LINEAR = 3,
};

inline bool apply_godot_body_mode(b2BodyId body_id, int godot_mode) {
	if (!B2_IS_NON_NULL(body_id) || !b2Body_IsValid(body_id)) {
		return false;
	}
	const bool enable_recycling = (godot_mode != GODOT_BODY_MODE_KINEMATIC);
	b2Body_EnableContactRecycling(body_id, enable_recycling);
	switch (godot_mode) {
		case GODOT_BODY_MODE_STATIC:
			b2Body_SetType(body_id, b2_staticBody);
			return true;
		case GODOT_BODY_MODE_KINEMATIC:
			b2Body_SetType(body_id, b2_kinematicBody);
			return true;
		case GODOT_BODY_MODE_RIGID:
			b2Body_SetType(body_id, b2_dynamicBody);
			b2Body_SetFixedRotation(body_id, false);
			return true;
		case GODOT_BODY_MODE_RIGID_LINEAR:
			b2Body_SetType(body_id, b2_dynamicBody);
			b2Body_SetFixedRotation(body_id, true);
			return true;
		default:
			return false;
	}
}

// --- Guarded safe wrappers used by both GDExtension methods and standalone tests ---

inline bool safe_world_destroy(int64_t world_id) {
	b2WorldId id;
	if (!valid_world(world_id, id)) {
		return false;
	}
	b2DestroyWorld(id);
	return true;
}

inline bool safe_world_step(int64_t world_id, float time_step, int sub_step_count) {
	b2WorldId id;
	if (!valid_world(world_id, id) || time_step <= 0.0f) {
		return false;
	}
	b2World_Step(id, time_step, sub_step_count < 1 ? 1 : sub_step_count);
	return true;
}

inline b2AABB safe_world_get_bounds(int64_t world_id) {
	b2WorldId id;
	if (!valid_world(world_id, id)) {
		return b2AABB{ { 0.0f, 0.0f }, { 0.0f, 0.0f } };
	}
	return b2World_GetBounds(id);
}

inline b2Vec2 safe_world_get_gravity(int64_t world_id) {
	b2WorldId id;
	if (!valid_world(world_id, id)) {
		return b2Vec2_zero;
	}
	return b2World_GetGravity(id);
}

inline bool safe_world_is_sleeping_enabled(int64_t world_id) {
	b2WorldId id;
	return valid_world(world_id, id) ? b2World_IsSleepingEnabled(id) : false;
}

inline bool safe_world_is_continuous_enabled(int64_t world_id) {
	b2WorldId id;
	return valid_world(world_id, id) ? b2World_IsContinuousEnabled(id) : false;
}

inline float safe_world_get_restitution_threshold(int64_t world_id) {
	b2WorldId id;
	return valid_world(world_id, id) ? b2World_GetRestitutionThreshold(id) : 0.0f;
}

inline int safe_world_get_restitution_iterations(int64_t world_id) {
	b2WorldId id;
	return valid_world(world_id, id) ? b2World_GetRestitutionIterations(id) : 0;
}

inline bool safe_world_is_restitution_propagation_enabled(int64_t world_id) {
	b2WorldId id;
	return valid_world(world_id, id) ? b2World_IsRestitutionPropagationEnabled(id) : false;
}

inline float safe_world_get_hit_event_threshold(int64_t world_id) {
	b2WorldId id;
	return valid_world(world_id, id) ? b2World_GetHitEventThreshold(id) : 0.0f;
}

inline float safe_world_get_contact_recycle_distance(int64_t world_id) {
	b2WorldId id;
	return valid_world(world_id, id) ? b2World_GetContactRecycleDistance(id) : 0.0f;
}

inline float safe_world_get_max_linear_speed(int64_t world_id) {
	b2WorldId id;
	return valid_world(world_id, id) ? b2World_GetMaxLinearSpeed(id) : 0.0f;
}

inline bool safe_world_is_warm_starting_enabled(int64_t world_id) {
	b2WorldId id;
	return valid_world(world_id, id) ? b2World_IsWarmStartingEnabled(id) : false;
}

inline int safe_world_get_awake_body_count(int64_t world_id) {
	b2WorldId id;
	return valid_world(world_id, id) ? b2World_GetAwakeBodyCount(id) : 0;
}

inline int safe_world_get_worker_count(int64_t world_id) {
	b2WorldId id;
	return valid_world(world_id, id) ? b2World_GetWorkerCount(id) : 0;
}

inline uint64_t safe_world_get_state_hash(int64_t world_id) {
	b2WorldId id;
	return valid_world(world_id, id) ? b2World_GetStateHash(id) : 0;
}

inline int64_t safe_world_get_user_data(int64_t world_id) {
	b2WorldId id;
	if (!valid_world(world_id, id)) {
		return 0;
	}
	return static_cast<int64_t>(reinterpret_cast<intptr_t>(b2World_GetUserData(id)));
}

inline bool safe_world_set_user_data(int64_t world_id, int64_t tag) {
	b2WorldId id;
	if (!valid_world(world_id, id)) {
		return false;
	}
	b2World_SetUserData(id, reinterpret_cast<void *>(static_cast<intptr_t>(tag)));
	return true;
}

// --- Body safe getters ---

inline int safe_body_get_type(int64_t body_id) {
	b2BodyId id;
	return valid_body(body_id, id) ? static_cast<int>(b2Body_GetType(id)) : static_cast<int>(b2_staticBody);
}

inline float safe_body_get_mass(int64_t body_id) {
	b2BodyId id;
	return valid_body(body_id, id) ? b2Body_GetMass(id) : 0.0f;
}

inline float safe_body_get_rotational_inertia(int64_t body_id) {
	b2BodyId id;
	return valid_body(body_id, id) ? b2Body_GetRotationalInertia(id) : 0.0f;
}

inline float safe_body_get_linear_damping(int64_t body_id) {
	b2BodyId id;
	return valid_body(body_id, id) ? b2Body_GetLinearDamping(id) : 0.0f;
}

inline float safe_body_get_angular_damping(int64_t body_id) {
	b2BodyId id;
	return valid_body(body_id, id) ? b2Body_GetAngularDamping(id) : 0.0f;
}

inline float safe_body_get_gravity_scale(int64_t body_id) {
	b2BodyId id;
	return valid_body(body_id, id) ? b2Body_GetGravityScale(id) : 0.0f;
}

inline bool safe_body_is_awake(int64_t body_id) {
	b2BodyId id;
	return valid_body(body_id, id) ? b2Body_IsAwake(id) : false;
}

inline bool safe_body_is_sleeping_enabled(int64_t body_id) {
	b2BodyId id;
	return valid_body(body_id, id) ? b2Body_IsSleepingEnabled(id) : false;
}

inline float safe_body_get_sleep_threshold(int64_t body_id) {
	b2BodyId id;
	return valid_body(body_id, id) ? b2Body_GetSleepThreshold(id) : 0.0f;
}

inline float safe_body_get_safety_factor(int64_t body_id) {
	b2BodyId id;
	return valid_body(body_id, id) ? b2Body_GetSafetyFactor(id) : 0.0f;
}

inline bool safe_body_is_enabled(int64_t body_id) {
	b2BodyId id;
	return valid_body(body_id, id) ? b2Body_IsEnabled(id) : false;
}

inline bool safe_body_is_fixed_rotation(int64_t body_id) {
	b2BodyId id;
	return valid_body(body_id, id) ? b2Body_IsFixedRotation(id) : false;
}

inline bool safe_body_is_bullet(int64_t body_id) {
	b2BodyId id;
	return valid_body(body_id, id) ? b2Body_IsBullet(id) : false;
}

inline bool safe_body_is_contact_recycling_enabled(int64_t body_id) {
	b2BodyId id;
	return valid_body(body_id, id) ? b2Body_IsContactRecyclingEnabled(id) : false;
}

inline int64_t safe_body_get_world(int64_t body_id) {
	b2BodyId id;
	return valid_body(body_id, id) ? pack_world_id(b2Body_GetWorld(id)) : 0;
}

inline float safe_body_get_min_extent(int64_t body_id) {
	b2BodyId id;
	return valid_body(body_id, id) ? b2Body_GetMinExtent(id) : 0.0f;
}

inline float safe_body_get_max_extent(int64_t body_id) {
	b2BodyId id;
	return valid_body(body_id, id) ? b2Body_GetMaxExtent(id) : 0.0f;
}

inline float safe_body_get_max_extent_from_origin(int64_t body_id) {
	b2BodyId id;
	return valid_body(body_id, id) ? b2Body_GetMaxExtentFromOrigin(id) : 0.0f;
}

inline b2AABB safe_body_compute_bounds(int64_t body_id) {
	b2BodyId id;
	if (!valid_body(body_id, id)) {
		return b2AABB{ { 0.0f, 0.0f }, { 0.0f, 0.0f } };
	}
	return b2Body_ComputeBounds(id);
}

// --- Shape safe getters ---

inline int safe_shape_get_type(int64_t shape_id) {
	b2ShapeId id;
	return valid_shape(shape_id, id) ? static_cast<int>(b2Shape_GetType(id)) : -1;
}

inline int64_t safe_shape_get_body(int64_t shape_id) {
	b2ShapeId id;
	return valid_shape(shape_id, id) ? pack_body_id(b2Shape_GetBody(id)) : 0;
}

inline int64_t safe_shape_get_world(int64_t shape_id) {
	b2ShapeId id;
	return valid_shape(shape_id, id) ? pack_world_id(b2Shape_GetWorld(id)) : 0;
}

inline bool safe_shape_is_sensor(int64_t shape_id) {
	b2ShapeId id;
	return valid_shape(shape_id, id) ? b2Shape_IsSensor(id) : false;
}

inline float safe_shape_get_density(int64_t shape_id) {
	b2ShapeId id;
	return valid_shape(shape_id, id) ? b2Shape_GetDensity(id) : 0.0f;
}

inline float safe_shape_get_friction(int64_t shape_id) {
	b2ShapeId id;
	return valid_shape(shape_id, id) ? b2Shape_GetFriction(id) : 0.0f;
}

inline float safe_shape_get_restitution(int64_t shape_id) {
	b2ShapeId id;
	return valid_shape(shape_id, id) ? b2Shape_GetRestitution(id) : 0.0f;
}

inline uint64_t safe_shape_get_user_material(int64_t shape_id) {
	b2ShapeId id;
	return valid_shape(shape_id, id) ? b2Shape_GetUserMaterial(id) : 0;
}

inline int64_t safe_shape_get_parent_chain(int64_t shape_id) {
	b2ShapeId id;
	return valid_shape(shape_id, id) ? pack_chain_id(b2Shape_GetParentChain(id)) : 0;
}

// --- Joint safe getters ---

inline int safe_joint_get_type(int64_t joint_id) {
	b2JointId id;
	return valid_joint(joint_id, id) ? static_cast<int>(b2Joint_GetType(id)) : -1;
}

inline int64_t safe_joint_get_body_a(int64_t joint_id) {
	b2JointId id;
	return valid_joint(joint_id, id) ? pack_body_id(b2Joint_GetBodyA(id)) : 0;
}

inline int64_t safe_joint_get_body_b(int64_t joint_id) {
	b2JointId id;
	return valid_joint(joint_id, id) ? pack_body_id(b2Joint_GetBodyB(id)) : 0;
}

inline int64_t safe_joint_get_world(int64_t joint_id) {
	b2JointId id;
	return valid_joint(joint_id, id) ? pack_world_id(b2Joint_GetWorld(id)) : 0;
}

inline bool safe_joint_get_collide_connected(int64_t joint_id) {
	b2JointId id;
	return valid_joint(joint_id, id) ? b2Joint_GetCollideConnected(id) : false;
}

inline float safe_joint_get_linear_separation(int64_t joint_id) {
	b2JointId id;
	return valid_joint(joint_id, id) ? b2Joint_GetLinearSeparation(id) : 0.0f;
}

inline float safe_joint_get_angular_separation(int64_t joint_id) {
	b2JointId id;
	return valid_joint(joint_id, id) ? b2Joint_GetAngularSeparation(id) : 0.0f;
}

inline float safe_joint_get_force_threshold(int64_t joint_id) {
	b2JointId id;
	return valid_joint(joint_id, id) ? b2Joint_GetForceThreshold(id) : 0.0f;
}

inline float safe_joint_get_torque_threshold(int64_t joint_id) {
	b2JointId id;
	return valid_joint(joint_id, id) ? b2Joint_GetTorqueThreshold(id) : 0.0f;
}

} // namespace box2d_native
