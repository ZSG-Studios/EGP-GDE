#include "box2d_native.h"

using namespace box2d_native;

namespace {

bool valid_joint_bodies(b2WorldId world_id, b2BodyId a, b2BodyId b) {
	if (!B2_IS_NON_NULL(a) || !B2_IS_NON_NULL(b)) {
		return false;
	}
	if (!b2Body_IsValid(a) || !b2Body_IsValid(b)) {
		return false;
	}
	b2WorldId wa = b2Body_GetWorld(a);
	b2WorldId wb = b2Body_GetWorld(b);
	return b2StoreWorldId(wa) == b2StoreWorldId(world_id) && b2StoreWorldId(wb) == b2StoreWorldId(world_id);
}

} // namespace

// --- Base Joint API ---

void Box2DNative::joint_destroy(int64_t p_joint_id) {
	b2JointId id;
	if (valid_joint(p_joint_id, id)) {
		b2DestroyJoint(id);
	}
}

bool Box2DNative::joint_is_valid(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint(p_joint_id, id);
}

int32_t Box2DNative::joint_get_type(int64_t p_joint_id) const {
	return safe_joint_get_type(p_joint_id);
}

int64_t Box2DNative::joint_get_body_a(int64_t p_joint_id) const {
	return safe_joint_get_body_a(p_joint_id);
}

int64_t Box2DNative::joint_get_body_b(int64_t p_joint_id) const {
	return safe_joint_get_body_b(p_joint_id);
}

int64_t Box2DNative::joint_get_world(int64_t p_joint_id) const {
	return safe_joint_get_world(p_joint_id);
}

void Box2DNative::joint_set_local_frame_a(int64_t p_joint_id, const Transform2D &p_local_frame) {
	b2JointId id;
	if (valid_joint(p_joint_id, id)) {
		b2Joint_SetLocalFrameA(id, to_b2_transform(p_local_frame));
	}
}

Transform2D Box2DNative::joint_get_local_frame_a(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint(p_joint_id, id) ? from_b2_transform(b2Joint_GetLocalFrameA(id)) : Transform2D();
}

void Box2DNative::joint_set_local_frame_b(int64_t p_joint_id, const Transform2D &p_local_frame) {
	b2JointId id;
	if (valid_joint(p_joint_id, id)) {
		b2Joint_SetLocalFrameB(id, to_b2_transform(p_local_frame));
	}
}

Transform2D Box2DNative::joint_get_local_frame_b(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint(p_joint_id, id) ? from_b2_transform(b2Joint_GetLocalFrameB(id)) : Transform2D();
}

void Box2DNative::joint_set_collide_connected(int64_t p_joint_id, bool p_should_collide) {
	b2JointId id;
	if (valid_joint(p_joint_id, id)) {
		b2Joint_SetCollideConnected(id, p_should_collide);
	}
}

bool Box2DNative::joint_get_collide_connected(int64_t p_joint_id) const {
	return safe_joint_get_collide_connected(p_joint_id);
}

void Box2DNative::joint_set_user_data(int64_t p_joint_id, int64_t p_user_data) {
	b2JointId id;
	if (valid_joint(p_joint_id, id)) {
		b2Joint_SetUserData(id, reinterpret_cast<void *>(static_cast<intptr_t>(p_user_data)));
	}
}

int64_t Box2DNative::joint_get_user_data(int64_t p_joint_id) const {
	b2JointId id;
	if (!valid_joint(p_joint_id, id)) {
		return 0;
	}
	return static_cast<int64_t>(reinterpret_cast<intptr_t>(b2Joint_GetUserData(id)));
}

void Box2DNative::joint_wake_bodies(int64_t p_joint_id) {
	b2JointId id;
	if (valid_joint(p_joint_id, id)) {
		b2Joint_WakeBodies(id);
	}
}

Vector2 Box2DNative::joint_get_constraint_force(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint(p_joint_id, id) ? from_b2_vec2(b2Joint_GetConstraintForce(id)) : Vector2();
}

float Box2DNative::joint_get_constraint_torque(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint(p_joint_id, id) ? b2Joint_GetConstraintTorque(id) : 0.0f;
}

float Box2DNative::joint_get_linear_separation(int64_t p_joint_id) const {
	return safe_joint_get_linear_separation(p_joint_id);
}

float Box2DNative::joint_get_angular_separation(int64_t p_joint_id) const {
	return safe_joint_get_angular_separation(p_joint_id);
}

void Box2DNative::joint_set_constraint_tuning(int64_t p_joint_id, float p_hertz, float p_damping_ratio) {
	b2JointId id;
	if (valid_joint(p_joint_id, id)) {
		b2Joint_SetConstraintTuning(id, p_hertz, p_damping_ratio);
	}
}

Vector2 Box2DNative::joint_get_constraint_tuning(int64_t p_joint_id) const {
	b2JointId id;
	float hertz = 0.0f;
	float damping = 0.0f;
	if (valid_joint(p_joint_id, id)) {
		b2Joint_GetConstraintTuning(id, &hertz, &damping);
	}
	return Vector2(hertz, damping);
}

void Box2DNative::joint_set_force_threshold(int64_t p_joint_id, float p_threshold) {
	b2JointId id;
	if (valid_joint(p_joint_id, id)) {
		b2Joint_SetForceThreshold(id, p_threshold);
	}
}

float Box2DNative::joint_get_force_threshold(int64_t p_joint_id) const {
	return safe_joint_get_force_threshold(p_joint_id);
}

void Box2DNative::joint_set_torque_threshold(int64_t p_joint_id, float p_threshold) {
	b2JointId id;
	if (valid_joint(p_joint_id, id)) {
		b2Joint_SetTorqueThreshold(id, p_threshold);
	}
}

float Box2DNative::joint_get_torque_threshold(int64_t p_joint_id) const {
	return safe_joint_get_torque_threshold(p_joint_id);
}

// --- Distance Joint ---

int64_t Box2DNative::distance_joint_create(int64_t p_world_id, const Dictionary &p_def) {
	b2WorldId wid;
	if (!valid_world(p_world_id, wid)) {
		return 0;
	}
	b2DistanceJointDef def = dict_to_distance_joint_def(p_def);
	if (!valid_joint_bodies(wid, def.base.bodyIdA, def.base.bodyIdB)) {
		return 0;
	}
	return pack_joint_id(b2CreateDistanceJoint(wid, &def));
}

void Box2DNative::distance_joint_set_rest_length(int64_t p_joint_id, float p_length) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_distanceJoint, id)) {
		b2DistanceJoint_SetRestLength(id, p_length);
	}
}

float Box2DNative::distance_joint_get_rest_length(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_distanceJoint, id) ? b2DistanceJoint_GetRestLength(id) : 0.0f;
}

void Box2DNative::distance_joint_enable_spring(int64_t p_joint_id, bool p_enable) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_distanceJoint, id)) {
		b2DistanceJoint_EnableSpring(id, p_enable);
	}
}

bool Box2DNative::distance_joint_is_spring_enabled(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_distanceJoint, id) ? b2DistanceJoint_IsSpringEnabled(id) : false;
}

void Box2DNative::distance_joint_set_spring_force_range(int64_t p_joint_id, float p_lower_force, float p_upper_force) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_distanceJoint, id)) {
		b2DistanceJoint_SetSpringForceRange(id, p_lower_force, p_upper_force);
	}
}

Vector2 Box2DNative::distance_joint_get_spring_force_range(int64_t p_joint_id) const {
	b2JointId id;
	float lower = 0.0f;
	float upper = 0.0f;
	if (valid_joint_of_type(p_joint_id, b2_distanceJoint, id)) {
		b2DistanceJoint_GetSpringForceRange(id, &lower, &upper);
	}
	return Vector2(lower, upper);
}

void Box2DNative::distance_joint_set_spring_hertz(int64_t p_joint_id, float p_hertz) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_distanceJoint, id)) {
		b2DistanceJoint_SetSpringHertz(id, p_hertz);
	}
}

float Box2DNative::distance_joint_get_spring_hertz(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_distanceJoint, id) ? b2DistanceJoint_GetSpringHertz(id) : 0.0f;
}

void Box2DNative::distance_joint_set_spring_damping_ratio(int64_t p_joint_id, float p_damping_ratio) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_distanceJoint, id)) {
		b2DistanceJoint_SetSpringDampingRatio(id, p_damping_ratio);
	}
}

float Box2DNative::distance_joint_get_spring_damping_ratio(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_distanceJoint, id) ? b2DistanceJoint_GetSpringDampingRatio(id) : 0.0f;
}

float Box2DNative::distance_joint_get_spring_force(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_distanceJoint, id) ? b2DistanceJoint_GetSpringForce(id) : 0.0f;
}

void Box2DNative::distance_joint_enable_limit(int64_t p_joint_id, bool p_enable) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_distanceJoint, id)) {
		b2DistanceJoint_EnableLimit(id, p_enable);
	}
}

bool Box2DNative::distance_joint_is_limit_enabled(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_distanceJoint, id) ? b2DistanceJoint_IsLimitEnabled(id) : false;
}

void Box2DNative::distance_joint_set_limits(int64_t p_joint_id, float p_min_length, float p_max_length) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_distanceJoint, id)) {
		b2DistanceJoint_SetLimits(id, p_min_length, p_max_length);
	}
}

float Box2DNative::distance_joint_get_lower_limit(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_distanceJoint, id) ? b2DistanceJoint_GetLowerLimit(id) : 0.0f;
}

float Box2DNative::distance_joint_get_upper_limit(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_distanceJoint, id) ? b2DistanceJoint_GetUpperLimit(id) : 0.0f;
}

float Box2DNative::distance_joint_get_current_length(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_distanceJoint, id) ? b2DistanceJoint_GetCurrentLength(id) : 0.0f;
}

void Box2DNative::distance_joint_enable_motor(int64_t p_joint_id, bool p_enable) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_distanceJoint, id)) {
		b2DistanceJoint_EnableMotor(id, p_enable);
	}
}

bool Box2DNative::distance_joint_is_motor_enabled(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_distanceJoint, id) ? b2DistanceJoint_IsMotorEnabled(id) : false;
}

void Box2DNative::distance_joint_set_target_motor_speed(int64_t p_joint_id, float p_speed) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_distanceJoint, id)) {
		b2DistanceJoint_SetTargetMotorSpeed(id, p_speed);
	}
}

float Box2DNative::distance_joint_get_target_motor_speed(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_distanceJoint, id) ? b2DistanceJoint_GetTargetMotorSpeed(id) : 0.0f;
}

void Box2DNative::distance_joint_set_max_motor_force(int64_t p_joint_id, float p_force) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_distanceJoint, id)) {
		b2DistanceJoint_SetMaxMotorForce(id, p_force);
	}
}

float Box2DNative::distance_joint_get_max_motor_force(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_distanceJoint, id) ? b2DistanceJoint_GetMaxMotorForce(id) : 0.0f;
}

float Box2DNative::distance_joint_get_current_motor_force(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_distanceJoint, id) ? b2DistanceJoint_GetCurrentMotorForce(id) : 0.0f;
}

// --- Filter Joint ---

int64_t Box2DNative::filter_joint_create(int64_t p_world_id, const Dictionary &p_def) {
	b2WorldId wid;
	if (!valid_world(p_world_id, wid)) {
		return 0;
	}
	b2FilterJointDef def = dict_to_filter_joint_def(p_def);
	if (!valid_joint_bodies(wid, def.base.bodyIdA, def.base.bodyIdB)) {
		return 0;
	}
	return pack_joint_id(b2CreateFilterJoint(wid, &def));
}

// --- Motor Joint ---

int64_t Box2DNative::motor_joint_create(int64_t p_world_id, const Dictionary &p_def) {
	b2WorldId wid;
	if (!valid_world(p_world_id, wid)) {
		return 0;
	}
	b2MotorJointDef def = dict_to_motor_joint_def(p_def);
	if (!valid_joint_bodies(wid, def.base.bodyIdA, def.base.bodyIdB)) {
		return 0;
	}
	return pack_joint_id(b2CreateMotorJoint(wid, &def));
}

void Box2DNative::motor_joint_set_linear_velocity(int64_t p_joint_id, const Vector2 &p_velocity) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_motorJoint, id)) {
		b2MotorJoint_SetLinearVelocity(id, to_b2_vec2(p_velocity));
	}
}

Vector2 Box2DNative::motor_joint_get_linear_velocity(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_motorJoint, id) ? from_b2_vec2(b2MotorJoint_GetLinearVelocity(id)) : Vector2();
}

void Box2DNative::motor_joint_set_angular_velocity(int64_t p_joint_id, float p_velocity) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_motorJoint, id)) {
		b2MotorJoint_SetAngularVelocity(id, p_velocity);
	}
}

float Box2DNative::motor_joint_get_angular_velocity(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_motorJoint, id) ? b2MotorJoint_GetAngularVelocity(id) : 0.0f;
}

void Box2DNative::motor_joint_set_max_velocity_force(int64_t p_joint_id, float p_max_force) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_motorJoint, id)) {
		b2MotorJoint_SetMaxVelocityForce(id, p_max_force);
	}
}

float Box2DNative::motor_joint_get_max_velocity_force(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_motorJoint, id) ? b2MotorJoint_GetMaxVelocityForce(id) : 0.0f;
}

void Box2DNative::motor_joint_set_max_velocity_torque(int64_t p_joint_id, float p_max_torque) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_motorJoint, id)) {
		b2MotorJoint_SetMaxVelocityTorque(id, p_max_torque);
	}
}

float Box2DNative::motor_joint_get_max_velocity_torque(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_motorJoint, id) ? b2MotorJoint_GetMaxVelocityTorque(id) : 0.0f;
}

void Box2DNative::motor_joint_set_linear_hertz(int64_t p_joint_id, float p_hertz) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_motorJoint, id)) {
		b2MotorJoint_SetLinearHertz(id, p_hertz);
	}
}

float Box2DNative::motor_joint_get_linear_hertz(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_motorJoint, id) ? b2MotorJoint_GetLinearHertz(id) : 0.0f;
}

void Box2DNative::motor_joint_set_linear_damping_ratio(int64_t p_joint_id, float p_damping) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_motorJoint, id)) {
		b2MotorJoint_SetLinearDampingRatio(id, p_damping);
	}
}

float Box2DNative::motor_joint_get_linear_damping_ratio(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_motorJoint, id) ? b2MotorJoint_GetLinearDampingRatio(id) : 0.0f;
}

void Box2DNative::motor_joint_set_angular_hertz(int64_t p_joint_id, float p_hertz) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_motorJoint, id)) {
		b2MotorJoint_SetAngularHertz(id, p_hertz);
	}
}

float Box2DNative::motor_joint_get_angular_hertz(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_motorJoint, id) ? b2MotorJoint_GetAngularHertz(id) : 0.0f;
}

void Box2DNative::motor_joint_set_angular_damping_ratio(int64_t p_joint_id, float p_damping) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_motorJoint, id)) {
		b2MotorJoint_SetAngularDampingRatio(id, p_damping);
	}
}

float Box2DNative::motor_joint_get_angular_damping_ratio(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_motorJoint, id) ? b2MotorJoint_GetAngularDampingRatio(id) : 0.0f;
}

void Box2DNative::motor_joint_set_max_spring_force(int64_t p_joint_id, float p_max_force) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_motorJoint, id)) {
		b2MotorJoint_SetMaxSpringForce(id, p_max_force);
	}
}

float Box2DNative::motor_joint_get_max_spring_force(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_motorJoint, id) ? b2MotorJoint_GetMaxSpringForce(id) : 0.0f;
}

void Box2DNative::motor_joint_set_max_spring_torque(int64_t p_joint_id, float p_max_torque) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_motorJoint, id)) {
		b2MotorJoint_SetMaxSpringTorque(id, p_max_torque);
	}
}

float Box2DNative::motor_joint_get_max_spring_torque(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_motorJoint, id) ? b2MotorJoint_GetMaxSpringTorque(id) : 0.0f;
}

// --- Mover Joint ---

int64_t Box2DNative::mover_joint_create(int64_t p_world_id, const Dictionary &p_def) {
	b2WorldId wid;
	if (!valid_world(p_world_id, wid)) {
		return 0;
	}
	b2MoverJointDef def = dict_to_mover_joint_def(p_def);
	if (!valid_joint_bodies(wid, def.base.bodyIdA, def.base.bodyIdB)) {
		return 0;
	}
	return pack_joint_id(b2CreateMoverJoint(wid, &def));
}

void Box2DNative::mover_joint_set_linear_velocity(int64_t p_joint_id, const Vector2 &p_velocity) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_moverJoint, id)) {
		b2MoverJoint_SetLinearVelocity(id, to_b2_vec2(p_velocity));
	}
}

Vector2 Box2DNative::mover_joint_get_linear_velocity(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_moverJoint, id) ? from_b2_vec2(b2MoverJoint_GetLinearVelocity(id)) : Vector2();
}

void Box2DNative::mover_joint_set_max_velocity_force(int64_t p_joint_id, const Vector2 &p_max_force) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_moverJoint, id)) {
		b2MoverJoint_SetMaxVelocityForce(id, to_b2_vec2(p_max_force));
	}
}

Vector2 Box2DNative::mover_joint_get_max_velocity_force(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_moverJoint, id) ? from_b2_vec2(b2MoverJoint_GetMaxVelocityForce(id)) : Vector2();
}

// --- Pogo Joint ---

int64_t Box2DNative::pogo_joint_create(int64_t p_world_id, const Dictionary &p_def) {
	b2WorldId wid;
	if (!valid_world(p_world_id, wid)) {
		return 0;
	}
	b2PogoJointDef def = dict_to_pogo_joint_def(p_def);
	if (!valid_joint_bodies(wid, def.base.bodyIdA, def.base.bodyIdB)) {
		return 0;
	}
	return pack_joint_id(b2CreatePogoJoint(wid, &def));
}

void Box2DNative::pogo_joint_set_rest_length(int64_t p_joint_id, float p_length) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_pogoJoint, id)) {
		b2PogoJoint_SetRestLength(id, p_length);
	}
}

float Box2DNative::pogo_joint_get_rest_length(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_pogoJoint, id) ? b2PogoJoint_GetRestLength(id) : 0.0f;
}

void Box2DNative::pogo_joint_set_spring_hertz(int64_t p_joint_id, float p_hertz) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_pogoJoint, id)) {
		b2PogoJoint_SetSpringHertz(id, p_hertz);
	}
}

float Box2DNative::pogo_joint_get_spring_hertz(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_pogoJoint, id) ? b2PogoJoint_GetSpringHertz(id) : 0.0f;
}

void Box2DNative::pogo_joint_set_spring_damping_ratio(int64_t p_joint_id, float p_damping_ratio) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_pogoJoint, id)) {
		b2PogoJoint_SetSpringDampingRatio(id, p_damping_ratio);
	}
}

float Box2DNative::pogo_joint_get_spring_damping_ratio(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_pogoJoint, id) ? b2PogoJoint_GetSpringDampingRatio(id) : 0.0f;
}

float Box2DNative::pogo_joint_get_current_length(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_pogoJoint, id) ? b2PogoJoint_GetCurrentLength(id) : 0.0f;
}

float Box2DNative::pogo_joint_get_current_speed(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_pogoJoint, id) ? b2PogoJoint_GetCurrentSpeed(id) : 0.0f;
}

float Box2DNative::pogo_joint_get_impulse(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_pogoJoint, id) ? b2PogoJoint_GetImpulse(id) : 0.0f;
}

// --- Prismatic Joint ---

int64_t Box2DNative::prismatic_joint_create(int64_t p_world_id, const Dictionary &p_def) {
	b2WorldId wid;
	if (!valid_world(p_world_id, wid)) {
		return 0;
	}
	b2PrismaticJointDef def = dict_to_prismatic_joint_def(p_def);
	if (!valid_joint_bodies(wid, def.base.bodyIdA, def.base.bodyIdB)) {
		return 0;
	}
	return pack_joint_id(b2CreatePrismaticJoint(wid, &def));
}

void Box2DNative::prismatic_joint_enable_spring(int64_t p_joint_id, bool p_enable) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_prismaticJoint, id)) {
		b2PrismaticJoint_EnableSpring(id, p_enable);
	}
}

bool Box2DNative::prismatic_joint_is_spring_enabled(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_prismaticJoint, id) ? b2PrismaticJoint_IsSpringEnabled(id) : false;
}

void Box2DNative::prismatic_joint_set_spring_hertz(int64_t p_joint_id, float p_hertz) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_prismaticJoint, id)) {
		b2PrismaticJoint_SetSpringHertz(id, p_hertz);
	}
}

float Box2DNative::prismatic_joint_get_spring_hertz(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_prismaticJoint, id) ? b2PrismaticJoint_GetSpringHertz(id) : 0.0f;
}

void Box2DNative::prismatic_joint_set_spring_damping_ratio(int64_t p_joint_id, float p_damping_ratio) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_prismaticJoint, id)) {
		b2PrismaticJoint_SetSpringDampingRatio(id, p_damping_ratio);
	}
}

float Box2DNative::prismatic_joint_get_spring_damping_ratio(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_prismaticJoint, id) ? b2PrismaticJoint_GetSpringDampingRatio(id) : 0.0f;
}

void Box2DNative::prismatic_joint_set_target_translation(int64_t p_joint_id, float p_translation) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_prismaticJoint, id)) {
		b2PrismaticJoint_SetTargetTranslation(id, p_translation);
	}
}

float Box2DNative::prismatic_joint_get_target_translation(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_prismaticJoint, id) ? b2PrismaticJoint_GetTargetTranslation(id) : 0.0f;
}

void Box2DNative::prismatic_joint_enable_limit(int64_t p_joint_id, bool p_enable) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_prismaticJoint, id)) {
		b2PrismaticJoint_EnableLimit(id, p_enable);
	}
}

bool Box2DNative::prismatic_joint_is_limit_enabled(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_prismaticJoint, id) ? b2PrismaticJoint_IsLimitEnabled(id) : false;
}

float Box2DNative::prismatic_joint_get_lower_limit(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_prismaticJoint, id) ? b2PrismaticJoint_GetLowerLimit(id) : 0.0f;
}

float Box2DNative::prismatic_joint_get_upper_limit(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_prismaticJoint, id) ? b2PrismaticJoint_GetUpperLimit(id) : 0.0f;
}

void Box2DNative::prismatic_joint_set_limits(int64_t p_joint_id, float p_lower, float p_upper) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_prismaticJoint, id)) {
		b2PrismaticJoint_SetLimits(id, p_lower, p_upper);
	}
}

void Box2DNative::prismatic_joint_enable_motor(int64_t p_joint_id, bool p_enable) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_prismaticJoint, id)) {
		b2PrismaticJoint_EnableMotor(id, p_enable);
	}
}

bool Box2DNative::prismatic_joint_is_motor_enabled(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_prismaticJoint, id) ? b2PrismaticJoint_IsMotorEnabled(id) : false;
}

void Box2DNative::prismatic_joint_set_target_motor_speed(int64_t p_joint_id, float p_speed) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_prismaticJoint, id)) {
		b2PrismaticJoint_SetTargetMotorSpeed(id, p_speed);
	}
}

float Box2DNative::prismatic_joint_get_target_motor_speed(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_prismaticJoint, id) ? b2PrismaticJoint_GetTargetMotorSpeed(id) : 0.0f;
}

void Box2DNative::prismatic_joint_set_max_motor_force(int64_t p_joint_id, float p_force) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_prismaticJoint, id)) {
		b2PrismaticJoint_SetMaxMotorForce(id, p_force);
	}
}

float Box2DNative::prismatic_joint_get_max_motor_force(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_prismaticJoint, id) ? b2PrismaticJoint_GetMaxMotorForce(id) : 0.0f;
}

float Box2DNative::prismatic_joint_get_current_translation(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_prismaticJoint, id) ? b2PrismaticJoint_GetCurrentTranslation(id) : 0.0f;
}

float Box2DNative::prismatic_joint_get_current_speed(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_prismaticJoint, id) ? b2PrismaticJoint_GetCurrentSpeed(id) : 0.0f;
}

float Box2DNative::prismatic_joint_get_current_motor_force(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_prismaticJoint, id) ? b2PrismaticJoint_GetCurrentMotorForce(id) : 0.0f;
}

// --- Revolute Joint ---

int64_t Box2DNative::revolute_joint_create(int64_t p_world_id, const Dictionary &p_def) {
	b2WorldId wid;
	if (!valid_world(p_world_id, wid)) {
		return 0;
	}
	b2RevoluteJointDef def = dict_to_revolute_joint_def(p_def);
	if (!valid_joint_bodies(wid, def.base.bodyIdA, def.base.bodyIdB)) {
		return 0;
	}
	return pack_joint_id(b2CreateRevoluteJoint(wid, &def));
}

void Box2DNative::revolute_joint_enable_spring(int64_t p_joint_id, bool p_enable) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_revoluteJoint, id)) {
		b2RevoluteJoint_EnableSpring(id, p_enable);
	}
}

bool Box2DNative::revolute_joint_is_spring_enabled(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_revoluteJoint, id) ? b2RevoluteJoint_IsSpringEnabled(id) : false;
}

void Box2DNative::revolute_joint_set_spring_hertz(int64_t p_joint_id, float p_hertz) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_revoluteJoint, id)) {
		b2RevoluteJoint_SetSpringHertz(id, p_hertz);
	}
}

float Box2DNative::revolute_joint_get_spring_hertz(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_revoluteJoint, id) ? b2RevoluteJoint_GetSpringHertz(id) : 0.0f;
}

void Box2DNative::revolute_joint_set_spring_damping_ratio(int64_t p_joint_id, float p_damping_ratio) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_revoluteJoint, id)) {
		b2RevoluteJoint_SetSpringDampingRatio(id, p_damping_ratio);
	}
}

float Box2DNative::revolute_joint_get_spring_damping_ratio(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_revoluteJoint, id) ? b2RevoluteJoint_GetSpringDampingRatio(id) : 0.0f;
}

void Box2DNative::revolute_joint_set_target_angle(int64_t p_joint_id, float p_angle) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_revoluteJoint, id)) {
		b2RevoluteJoint_SetTargetAngle(id, p_angle);
	}
}

float Box2DNative::revolute_joint_get_target_angle(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_revoluteJoint, id) ? b2RevoluteJoint_GetTargetAngle(id) : 0.0f;
}

void Box2DNative::revolute_joint_enable_limit(int64_t p_joint_id, bool p_enable) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_revoluteJoint, id)) {
		b2RevoluteJoint_EnableLimit(id, p_enable);
	}
}

bool Box2DNative::revolute_joint_is_limit_enabled(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_revoluteJoint, id) ? b2RevoluteJoint_IsLimitEnabled(id) : false;
}

float Box2DNative::revolute_joint_get_lower_limit(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_revoluteJoint, id) ? b2RevoluteJoint_GetLowerLimit(id) : 0.0f;
}

float Box2DNative::revolute_joint_get_upper_limit(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_revoluteJoint, id) ? b2RevoluteJoint_GetUpperLimit(id) : 0.0f;
}

void Box2DNative::revolute_joint_set_limits(int64_t p_joint_id, float p_lower, float p_upper) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_revoluteJoint, id)) {
		b2RevoluteJoint_SetLimits(id, p_lower, p_upper);
	}
}

void Box2DNative::revolute_joint_enable_motor(int64_t p_joint_id, bool p_enable) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_revoluteJoint, id)) {
		b2RevoluteJoint_EnableMotor(id, p_enable);
	}
}

bool Box2DNative::revolute_joint_is_motor_enabled(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_revoluteJoint, id) ? b2RevoluteJoint_IsMotorEnabled(id) : false;
}

void Box2DNative::revolute_joint_set_target_motor_speed(int64_t p_joint_id, float p_speed) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_revoluteJoint, id)) {
		b2RevoluteJoint_SetTargetMotorSpeed(id, p_speed);
	}
}

float Box2DNative::revolute_joint_get_target_motor_speed(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_revoluteJoint, id) ? b2RevoluteJoint_GetTargetMotorSpeed(id) : 0.0f;
}

void Box2DNative::revolute_joint_set_max_motor_torque(int64_t p_joint_id, float p_torque) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_revoluteJoint, id)) {
		b2RevoluteJoint_SetMaxMotorTorque(id, p_torque);
	}
}

float Box2DNative::revolute_joint_get_max_motor_torque(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_revoluteJoint, id) ? b2RevoluteJoint_GetMaxMotorTorque(id) : 0.0f;
}

float Box2DNative::revolute_joint_get_current_angle(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_revoluteJoint, id) ? b2RevoluteJoint_GetCurrentAngle(id) : 0.0f;
}

float Box2DNative::revolute_joint_get_current_speed(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_revoluteJoint, id) ? b2RevoluteJoint_GetCurrentSpeed(id) : 0.0f;
}

float Box2DNative::revolute_joint_get_current_motor_torque(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_revoluteJoint, id) ? b2RevoluteJoint_GetCurrentMotorTorque(id) : 0.0f;
}

// --- Weld Joint ---

int64_t Box2DNative::weld_joint_create(int64_t p_world_id, const Dictionary &p_def) {
	b2WorldId wid;
	if (!valid_world(p_world_id, wid)) {
		return 0;
	}
	b2WeldJointDef def = dict_to_weld_joint_def(p_def);
	if (!valid_joint_bodies(wid, def.base.bodyIdA, def.base.bodyIdB)) {
		return 0;
	}
	return pack_joint_id(b2CreateWeldJoint(wid, &def));
}

void Box2DNative::weld_joint_set_linear_hertz(int64_t p_joint_id, float p_hertz) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_weldJoint, id)) {
		b2WeldJoint_SetLinearHertz(id, p_hertz);
	}
}

float Box2DNative::weld_joint_get_linear_hertz(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_weldJoint, id) ? b2WeldJoint_GetLinearHertz(id) : 0.0f;
}

void Box2DNative::weld_joint_set_linear_damping_ratio(int64_t p_joint_id, float p_damping_ratio) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_weldJoint, id)) {
		b2WeldJoint_SetLinearDampingRatio(id, p_damping_ratio);
	}
}

float Box2DNative::weld_joint_get_linear_damping_ratio(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_weldJoint, id) ? b2WeldJoint_GetLinearDampingRatio(id) : 0.0f;
}

void Box2DNative::weld_joint_set_angular_hertz(int64_t p_joint_id, float p_hertz) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_weldJoint, id)) {
		b2WeldJoint_SetAngularHertz(id, p_hertz);
	}
}

float Box2DNative::weld_joint_get_angular_hertz(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_weldJoint, id) ? b2WeldJoint_GetAngularHertz(id) : 0.0f;
}

void Box2DNative::weld_joint_set_angular_damping_ratio(int64_t p_joint_id, float p_damping_ratio) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_weldJoint, id)) {
		b2WeldJoint_SetAngularDampingRatio(id, p_damping_ratio);
	}
}

float Box2DNative::weld_joint_get_angular_damping_ratio(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_weldJoint, id) ? b2WeldJoint_GetAngularDampingRatio(id) : 0.0f;
}

// --- Motion Lock Joint ---

int64_t Box2DNative::motion_lock_joint_create(int64_t p_world_id, const Dictionary &p_def) {
	b2WorldId wid;
	if (!valid_world(p_world_id, wid)) {
		return 0;
	}
	b2MotionLockJointDef def = dict_to_motion_lock_joint_def(p_def);
	if (!valid_joint_bodies(wid, def.base.bodyIdA, def.base.bodyIdB)) {
		return 0;
	}
	return pack_joint_id(b2CreateMotionLockJoint(wid, &def));
}

void Box2DNative::motion_lock_joint_enable_linear_lock(int64_t p_joint_id, int32_t p_axis, bool p_flag) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_motionLockJoint, id) && (p_axis == 0 || p_axis == 1)) {
		b2MotionLockJoint_EnableLinearLock(id, p_axis, p_flag);
	}
}

bool Box2DNative::motion_lock_joint_is_linear_lock_enabled(int64_t p_joint_id, int32_t p_axis) const {
	b2JointId id;
	if (!valid_joint_of_type(p_joint_id, b2_motionLockJoint, id) || (p_axis != 0 && p_axis != 1)) {
		return false;
	}
	return b2MotionLockJoint_IsLinearLockEnabled(id, p_axis);
}

// --- Wheel Joint ---

int64_t Box2DNative::wheel_joint_create(int64_t p_world_id, const Dictionary &p_def) {
	b2WorldId wid;
	if (!valid_world(p_world_id, wid)) {
		return 0;
	}
	b2WheelJointDef def = dict_to_wheel_joint_def(p_def);
	if (!valid_joint_bodies(wid, def.base.bodyIdA, def.base.bodyIdB)) {
		return 0;
	}
	return pack_joint_id(b2CreateWheelJoint(wid, &def));
}

void Box2DNative::wheel_joint_enable_spring(int64_t p_joint_id, bool p_enable) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_wheelJoint, id)) {
		b2WheelJoint_EnableSpring(id, p_enable);
	}
}

bool Box2DNative::wheel_joint_is_spring_enabled(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_wheelJoint, id) ? b2WheelJoint_IsSpringEnabled(id) : false;
}

void Box2DNative::wheel_joint_set_spring_hertz(int64_t p_joint_id, float p_hertz) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_wheelJoint, id)) {
		b2WheelJoint_SetSpringHertz(id, p_hertz);
	}
}

float Box2DNative::wheel_joint_get_spring_hertz(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_wheelJoint, id) ? b2WheelJoint_GetSpringHertz(id) : 0.0f;
}

void Box2DNative::wheel_joint_set_spring_damping_ratio(int64_t p_joint_id, float p_damping_ratio) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_wheelJoint, id)) {
		b2WheelJoint_SetSpringDampingRatio(id, p_damping_ratio);
	}
}

float Box2DNative::wheel_joint_get_spring_damping_ratio(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_wheelJoint, id) ? b2WheelJoint_GetSpringDampingRatio(id) : 0.0f;
}

void Box2DNative::wheel_joint_enable_limit(int64_t p_joint_id, bool p_enable) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_wheelJoint, id)) {
		b2WheelJoint_EnableLimit(id, p_enable);
	}
}

bool Box2DNative::wheel_joint_is_limit_enabled(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_wheelJoint, id) ? b2WheelJoint_IsLimitEnabled(id) : false;
}

float Box2DNative::wheel_joint_get_lower_limit(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_wheelJoint, id) ? b2WheelJoint_GetLowerLimit(id) : 0.0f;
}

float Box2DNative::wheel_joint_get_upper_limit(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_wheelJoint, id) ? b2WheelJoint_GetUpperLimit(id) : 0.0f;
}

void Box2DNative::wheel_joint_set_limits(int64_t p_joint_id, float p_lower, float p_upper) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_wheelJoint, id)) {
		b2WheelJoint_SetLimits(id, p_lower, p_upper);
	}
}

void Box2DNative::wheel_joint_enable_motor(int64_t p_joint_id, bool p_enable) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_wheelJoint, id)) {
		b2WheelJoint_EnableMotor(id, p_enable);
	}
}

bool Box2DNative::wheel_joint_is_motor_enabled(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_wheelJoint, id) ? b2WheelJoint_IsMotorEnabled(id) : false;
}

void Box2DNative::wheel_joint_set_target_motor_speed(int64_t p_joint_id, float p_speed) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_wheelJoint, id)) {
		b2WheelJoint_SetTargetMotorSpeed(id, p_speed);
	}
}

float Box2DNative::wheel_joint_get_target_motor_speed(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_wheelJoint, id) ? b2WheelJoint_GetTargetMotorSpeed(id) : 0.0f;
}

void Box2DNative::wheel_joint_set_max_motor_torque(int64_t p_joint_id, float p_torque) {
	b2JointId id;
	if (valid_joint_of_type(p_joint_id, b2_wheelJoint, id)) {
		b2WheelJoint_SetMaxMotorTorque(id, p_torque);
	}
}

float Box2DNative::wheel_joint_get_max_motor_torque(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_wheelJoint, id) ? b2WheelJoint_GetMaxMotorTorque(id) : 0.0f;
}

float Box2DNative::wheel_joint_get_current_motor_torque(int64_t p_joint_id) const {
	b2JointId id;
	return valid_joint_of_type(p_joint_id, b2_wheelJoint, id) ? b2WheelJoint_GetCurrentMotorTorque(id) : 0.0f;
}
