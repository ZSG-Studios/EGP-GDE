#include "box2d_native.h"

using namespace box2d_native;

int64_t Box2DNative::body_create(int64_t p_world_id, const Dictionary &p_def) {
	b2WorldId wid;
	if (!valid_world(p_world_id, wid)) {
		return 0;
	}
	std::string name_buf;
	b2BodyDef def = dict_to_body_def(p_def, name_buf);
	b2BodyId bid = b2CreateBody(wid, &def);
	return pack_body_id(bid);
}

void Box2DNative::body_destroy(int64_t p_body_id) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2DestroyBody(id);
	}
}

bool Box2DNative::body_is_valid(int64_t p_body_id) const {
	b2BodyId id;
	return valid_body(p_body_id, id);
}

int32_t Box2DNative::body_get_type(int64_t p_body_id) const {
	return safe_body_get_type(p_body_id);
}

void Box2DNative::body_set_type(int64_t p_body_id, int32_t p_type) {
	b2BodyId id;
	if (valid_body(p_body_id, id) && p_type >= b2_staticBody && p_type < b2_bodyTypeCount) {
		b2Body_SetType(id, static_cast<b2BodyType>(p_type));
	}
}

void Box2DNative::body_set_name(int64_t p_body_id, const String &p_name) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		CharString utf8 = p_name.utf8();
		b2Body_SetName(id, utf8.get_data());
	}
}

String Box2DNative::body_get_name(int64_t p_body_id) const {
	b2BodyId id;
	if (!valid_body(p_body_id, id)) {
		return String();
	}
	const char *name = b2Body_GetName(id);
	return name ? String(name) : String();
}

void Box2DNative::body_set_user_data(int64_t p_body_id, int64_t p_user_data) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_SetUserData(id, reinterpret_cast<void *>(static_cast<intptr_t>(p_user_data)));
	}
}

int64_t Box2DNative::body_get_user_data(int64_t p_body_id) const {
	b2BodyId id;
	if (!valid_body(p_body_id, id)) {
		return 0;
	}
	return static_cast<int64_t>(reinterpret_cast<intptr_t>(b2Body_GetUserData(id)));
}

Vector2 Box2DNative::body_get_position(int64_t p_body_id) const {
	b2BodyId id;
	if (!valid_body(p_body_id, id)) {
		return Vector2();
	}
	return from_b2_pos(b2Body_GetPosition(id));
}

float Box2DNative::body_get_rotation(int64_t p_body_id) const {
	b2BodyId id;
	if (!valid_body(p_body_id, id)) {
		return 0.0f;
	}
	return from_b2_rot(b2Body_GetRotation(id));
}

Transform2D Box2DNative::body_get_transform(int64_t p_body_id) const {
	b2BodyId id;
	if (!valid_body(p_body_id, id)) {
		return Transform2D();
	}
	return from_b2_world_transform(b2Body_GetTransform(id));
}

void Box2DNative::body_set_transform(int64_t p_body_id, const Vector2 &p_position, float p_rotation) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_SetTransform(id, to_b2_pos(p_position), to_b2_rot(p_rotation));
	}
}

Vector2 Box2DNative::body_get_local_point(int64_t p_body_id, const Vector2 &p_world_point) const {
	b2BodyId id;
	if (!valid_body(p_body_id, id)) {
		return Vector2();
	}
	return from_b2_vec2(b2Body_GetLocalPoint(id, to_b2_pos(p_world_point)));
}

Vector2 Box2DNative::body_get_world_point(int64_t p_body_id, const Vector2 &p_local_point) const {
	b2BodyId id;
	if (!valid_body(p_body_id, id)) {
		return Vector2();
	}
	return from_b2_pos(b2Body_GetWorldPoint(id, to_b2_vec2(p_local_point)));
}

Vector2 Box2DNative::body_get_local_vector(int64_t p_body_id, const Vector2 &p_world_vector) const {
	b2BodyId id;
	if (!valid_body(p_body_id, id)) {
		return Vector2();
	}
	return from_b2_vec2(b2Body_GetLocalVector(id, to_b2_vec2(p_world_vector)));
}

Vector2 Box2DNative::body_get_world_vector(int64_t p_body_id, const Vector2 &p_local_vector) const {
	b2BodyId id;
	if (!valid_body(p_body_id, id)) {
		return Vector2();
	}
	return from_b2_vec2(b2Body_GetWorldVector(id, to_b2_vec2(p_local_vector)));
}

Vector2 Box2DNative::body_get_linear_velocity(int64_t p_body_id) const {
	b2BodyId id;
	if (!valid_body(p_body_id, id)) {
		return Vector2();
	}
	return from_b2_vec2(b2Body_GetLinearVelocity(id));
}

float Box2DNative::body_get_angular_velocity(int64_t p_body_id) const {
	b2BodyId id;
	if (!valid_body(p_body_id, id)) {
		return 0.0f;
	}
	return b2Body_GetAngularVelocity(id);
}

void Box2DNative::body_set_linear_velocity(int64_t p_body_id, const Vector2 &p_velocity) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_SetLinearVelocity(id, to_b2_vec2(p_velocity));
	}
}

void Box2DNative::body_set_angular_velocity(int64_t p_body_id, float p_velocity) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_SetAngularVelocity(id, p_velocity);
	}
}

void Box2DNative::body_set_target_transform(int64_t p_body_id, const Transform2D &p_target, float p_time_step, bool p_wake) {
	b2BodyId id;
	if (valid_body(p_body_id, id) && p_time_step > 0.0f) {
		b2Body_SetTargetTransform(id, to_b2_world_transform(p_target), p_time_step, p_wake);
	}
}

Vector2 Box2DNative::body_get_local_point_velocity(int64_t p_body_id, const Vector2 &p_local_point) const {
	b2BodyId id;
	if (!valid_body(p_body_id, id)) {
		return Vector2();
	}
	return from_b2_vec2(b2Body_GetLocalPointVelocity(id, to_b2_vec2(p_local_point)));
}

Vector2 Box2DNative::body_get_world_point_velocity(int64_t p_body_id, const Vector2 &p_world_point) const {
	b2BodyId id;
	if (!valid_body(p_body_id, id)) {
		return Vector2();
	}
	return from_b2_vec2(b2Body_GetWorldPointVelocity(id, to_b2_pos(p_world_point)));
}

void Box2DNative::body_apply_force(int64_t p_body_id, const Vector2 &p_force, const Vector2 &p_point, bool p_wake) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_ApplyForce(id, to_b2_vec2(p_force), to_b2_pos(p_point), p_wake);
	}
}

void Box2DNative::body_apply_force_to_center(int64_t p_body_id, const Vector2 &p_force, bool p_wake) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_ApplyForceToCenter(id, to_b2_vec2(p_force), p_wake);
	}
}

void Box2DNative::body_apply_torque(int64_t p_body_id, float p_torque, bool p_wake) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_ApplyTorque(id, p_torque, p_wake);
	}
}

void Box2DNative::body_clear_forces(int64_t p_body_id) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_ClearForces(id);
	}
}

void Box2DNative::body_apply_linear_impulse(int64_t p_body_id, const Vector2 &p_impulse, const Vector2 &p_point, bool p_wake) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_ApplyLinearImpulse(id, to_b2_vec2(p_impulse), to_b2_pos(p_point), p_wake);
	}
}

void Box2DNative::body_apply_linear_impulse_to_center(int64_t p_body_id, const Vector2 &p_impulse, bool p_wake) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_ApplyLinearImpulseToCenter(id, to_b2_vec2(p_impulse), p_wake);
	}
}

void Box2DNative::body_apply_angular_impulse(int64_t p_body_id, float p_impulse, bool p_wake) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_ApplyAngularImpulse(id, p_impulse, p_wake);
	}
}

float Box2DNative::body_get_mass(int64_t p_body_id) const {
	return safe_body_get_mass(p_body_id);
}

float Box2DNative::body_get_rotational_inertia(int64_t p_body_id) const {
	return safe_body_get_rotational_inertia(p_body_id);
}

Vector2 Box2DNative::body_get_local_center(int64_t p_body_id) const {
	b2BodyId id;
	if (!valid_body(p_body_id, id)) {
		return Vector2();
	}
	return from_b2_vec2(b2Body_GetLocalCenter(id));
}

Vector2 Box2DNative::body_get_world_center(int64_t p_body_id) const {
	b2BodyId id;
	if (!valid_body(p_body_id, id)) {
		return Vector2();
	}
	return from_b2_pos(b2Body_GetWorldCenter(id));
}

void Box2DNative::body_set_mass_data(int64_t p_body_id, const Dictionary &p_mass_data) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_SetMassData(id, dict_to_mass_data(p_mass_data));
	}
}

Dictionary Box2DNative::body_get_mass_data(int64_t p_body_id) const {
	b2BodyId id;
	if (!valid_body(p_body_id, id)) {
		b2MassData empty{};
		return mass_data_to_dict(empty);
	}
	return mass_data_to_dict(b2Body_GetMassData(id));
}

void Box2DNative::body_update_mass_from_shapes(int64_t p_body_id) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_UpdateMassFromShapes(id);
	}
}

void Box2DNative::body_set_linear_damping(int64_t p_body_id, float p_damping) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_SetLinearDamping(id, p_damping);
	}
}

float Box2DNative::body_get_linear_damping(int64_t p_body_id) const {
	return safe_body_get_linear_damping(p_body_id);
}

void Box2DNative::body_set_angular_damping(int64_t p_body_id, float p_damping) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_SetAngularDamping(id, p_damping);
	}
}

float Box2DNative::body_get_angular_damping(int64_t p_body_id) const {
	return safe_body_get_angular_damping(p_body_id);
}

void Box2DNative::body_set_gravity_scale(int64_t p_body_id, float p_gravity_scale) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_SetGravityScale(id, p_gravity_scale);
	}
}

float Box2DNative::body_get_gravity_scale(int64_t p_body_id) const {
	return safe_body_get_gravity_scale(p_body_id);
}

bool Box2DNative::body_is_awake(int64_t p_body_id) const {
	return safe_body_is_awake(p_body_id);
}

void Box2DNative::body_set_awake(int64_t p_body_id, bool p_awake) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_SetAwake(id, p_awake);
	}
}

void Box2DNative::body_wake_touching(int64_t p_body_id) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_WakeTouching(id);
	}
}

void Box2DNative::body_enable_sleeping(int64_t p_body_id, bool p_enable) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_EnableSleeping(id, p_enable);
	}
}

bool Box2DNative::body_is_sleeping_enabled(int64_t p_body_id) const {
	return safe_body_is_sleeping_enabled(p_body_id);
}

void Box2DNative::body_set_sleep_threshold(int64_t p_body_id, float p_threshold) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_SetSleepThreshold(id, p_threshold);
	}
}

float Box2DNative::body_get_sleep_threshold(int64_t p_body_id) const {
	return safe_body_get_sleep_threshold(p_body_id);
}

void Box2DNative::body_set_safety_factor(int64_t p_body_id, float p_factor) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_SetSafetyFactor(id, p_factor);
	}
}

float Box2DNative::body_get_safety_factor(int64_t p_body_id) const {
	return safe_body_get_safety_factor(p_body_id);
}

bool Box2DNative::body_is_enabled(int64_t p_body_id) const {
	return safe_body_is_enabled(p_body_id);
}

void Box2DNative::body_disable(int64_t p_body_id) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_Disable(id);
	}
}

void Box2DNative::body_enable(int64_t p_body_id) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_Enable(id);
	}
}

void Box2DNative::body_set_fixed_rotation(int64_t p_body_id, bool p_flag) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_SetFixedRotation(id, p_flag);
	}
}

bool Box2DNative::body_is_fixed_rotation(int64_t p_body_id) const {
	return safe_body_is_fixed_rotation(p_body_id);
}

void Box2DNative::body_set_bullet(int64_t p_body_id, bool p_flag) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_SetBullet(id, p_flag);
	}
}

bool Box2DNative::body_is_bullet(int64_t p_body_id) const {
	return safe_body_is_bullet(p_body_id);
}

void Box2DNative::body_enable_contact_recycling(int64_t p_body_id, bool p_flag) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_EnableContactRecycling(id, p_flag);
	}
}

bool Box2DNative::body_is_contact_recycling_enabled(int64_t p_body_id) const {
	return safe_body_is_contact_recycling_enabled(p_body_id);
}

void Box2DNative::body_enable_contact_events(int64_t p_body_id, bool p_flag) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_EnableContactEvents(id, p_flag);
	}
}

void Box2DNative::body_enable_hit_events(int64_t p_body_id, bool p_flag) {
	b2BodyId id;
	if (valid_body(p_body_id, id)) {
		b2Body_EnableHitEvents(id, p_flag);
	}
}

int64_t Box2DNative::body_get_world(int64_t p_body_id) const {
	return safe_body_get_world(p_body_id);
}

int32_t Box2DNative::body_get_shape_count(int64_t p_body_id) const {
	b2BodyId id;
	return valid_body(p_body_id, id) ? b2Body_GetShapeCount(id) : 0;
}

PackedInt64Array Box2DNative::body_get_shapes(int64_t p_body_id) const {
	PackedInt64Array out;
	b2BodyId id;
	if (!valid_body(p_body_id, id)) {
		return out;
	}
	int count = b2Body_GetShapeCount(id);
	if (count <= 0) {
		return out;
	}
	std::vector<b2ShapeId> shapes(static_cast<size_t>(count));
	int got = b2Body_GetShapes(id, shapes.data(), count);
	out.resize(got);
	for (int i = 0; i < got; ++i) {
		out.set(i, pack_shape_id(shapes[static_cast<size_t>(i)]));
	}
	return out;
}

int32_t Box2DNative::body_get_joint_count(int64_t p_body_id) const {
	b2BodyId id;
	return valid_body(p_body_id, id) ? b2Body_GetJointCount(id) : 0;
}

PackedInt64Array Box2DNative::body_get_joints(int64_t p_body_id) const {
	PackedInt64Array out;
	b2BodyId id;
	if (!valid_body(p_body_id, id)) {
		return out;
	}
	int count = b2Body_GetJointCount(id);
	if (count <= 0) {
		return out;
	}
	std::vector<b2JointId> joints(static_cast<size_t>(count));
	int got = b2Body_GetJoints(id, joints.data(), count);
	out.resize(got);
	for (int i = 0; i < got; ++i) {
		out.set(i, pack_joint_id(joints[static_cast<size_t>(i)]));
	}
	return out;
}

int32_t Box2DNative::body_get_contact_capacity(int64_t p_body_id) const {
	b2BodyId id;
	return valid_body(p_body_id, id) ? b2Body_GetContactCapacity(id) : 0;
}

Array Box2DNative::body_get_contact_data(int64_t p_body_id) const {
	Array out;
	b2BodyId id;
	if (!valid_body(p_body_id, id)) {
		return out;
	}
	int cap = b2Body_GetContactCapacity(id);
	if (cap <= 0) {
		return out;
	}
	std::vector<b2ContactData> contacts(static_cast<size_t>(cap));
	int count = b2Body_GetContactData(id, contacts.data(), cap);
	for (int i = 0; i < count; ++i) {
		out.push_back(contact_data_to_dict(contacts[static_cast<size_t>(i)]));
	}
	return out;
}

Rect2 Box2DNative::body_compute_bounds(int64_t p_body_id) const {
	return from_b2_aabb(safe_body_compute_bounds(p_body_id));
}

float Box2DNative::body_get_min_extent(int64_t p_body_id) const {
	return safe_body_get_min_extent(p_body_id);
}

float Box2DNative::body_get_max_extent(int64_t p_body_id) const {
	return safe_body_get_max_extent(p_body_id);
}

float Box2DNative::body_get_max_extent_from_origin(int64_t p_body_id) const {
	return safe_body_get_max_extent_from_origin(p_body_id);
}
