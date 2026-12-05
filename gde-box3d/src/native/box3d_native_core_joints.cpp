#include "box3d_native_core.h"

#include <algorithm>

#include <cmath>

namespace b3n {

namespace {

static bool check_joint(int64_t joint_id, b3JointType expected, b3JointId &out_id) {
	out_id = unpack_joint_id(joint_id);
	return b3Joint_IsValid(out_id) && b3Joint_GetType(out_id) == expected;
}

static bool check_joint_bodies(int64_t world_id, const b3JointDef &base, b3WorldId &out_world) {
	out_world = unpack_world_id(world_id);
	if (!b3World_IsValid(out_world)) return false;
	if (!b3Body_IsValid(base.bodyIdA) || !b3Body_IsValid(base.bodyIdB)) return false;
	if (B3_ID_EQUALS(base.bodyIdA, base.bodyIdB)) return false;
	if (b3StoreWorldId(b3Body_GetWorld(base.bodyIdA)) != b3StoreWorldId(out_world)) return false;
	if (b3StoreWorldId(b3Body_GetWorld(base.bodyIdB)) != b3StoreWorldId(out_world)) return false;
	return true;
}

static void normalize_joint_base(b3JointDef &base) {
	base.localFrameA.q = b3NormalizeQuat(base.localFrameA.q);
	base.localFrameB.q = b3NormalizeQuat(base.localFrameB.q);
}

} // namespace

// -----------------------------------------------------------------------------
// Generic Joint API
// -----------------------------------------------------------------------------

void destroy_joint(int64_t joint_id, bool wake_attached) {
	b3JointId id = unpack_joint_id(joint_id);
	if (b3Joint_IsValid(id)) b3DestroyJoint(id, wake_attached);
}

bool joint_is_valid(int64_t joint_id) { return b3Joint_IsValid(unpack_joint_id(joint_id)); }

b3JointType joint_get_type(int64_t joint_id) {
	b3JointId id = unpack_joint_id(joint_id);
	return b3Joint_IsValid(id) ? b3Joint_GetType(id) : b3_weldJoint;
}

int64_t joint_get_body_a(int64_t joint_id) {
	b3JointId id = unpack_joint_id(joint_id);
	return b3Joint_IsValid(id) ? pack_body_id(b3Joint_GetBodyA(id)) : 0;
}

int64_t joint_get_body_b(int64_t joint_id) {
	b3JointId id = unpack_joint_id(joint_id);
	return b3Joint_IsValid(id) ? pack_body_id(b3Joint_GetBodyB(id)) : 0;
}

int64_t joint_get_world(int64_t joint_id) {
	b3JointId id = unpack_joint_id(joint_id);
	return b3Joint_IsValid(id) ? pack_world_id(b3Joint_GetWorld(id)) : 0;
}

void joint_set_local_frame_a(int64_t joint_id, b3Transform local_frame) {
	b3JointId id = unpack_joint_id(joint_id);
	if (!b3Joint_IsValid(id)) return;
	local_frame.q = b3NormalizeQuat(local_frame.q);
	b3Joint_SetLocalFrameA(id, local_frame);
}

b3Transform joint_get_local_frame_a(int64_t joint_id) {
	b3JointId id = unpack_joint_id(joint_id);
	return b3Joint_IsValid(id) ? b3Joint_GetLocalFrameA(id) : b3Transform_identity;
}

void joint_set_local_frame_b(int64_t joint_id, b3Transform local_frame) {
	b3JointId id = unpack_joint_id(joint_id);
	if (!b3Joint_IsValid(id)) return;
	local_frame.q = b3NormalizeQuat(local_frame.q);
	b3Joint_SetLocalFrameB(id, local_frame);
}

b3Transform joint_get_local_frame_b(int64_t joint_id) {
	b3JointId id = unpack_joint_id(joint_id);
	return b3Joint_IsValid(id) ? b3Joint_GetLocalFrameB(id) : b3Transform_identity;
}

void joint_set_collide_connected(int64_t joint_id, bool should_collide) {
	b3JointId id = unpack_joint_id(joint_id);
	if (b3Joint_IsValid(id)) b3Joint_SetCollideConnected(id, should_collide);
}

bool joint_get_collide_connected(int64_t joint_id) {
	b3JointId id = unpack_joint_id(joint_id);
	return b3Joint_IsValid(id) ? b3Joint_GetCollideConnected(id) : false;
}

void joint_set_user_data(int64_t joint_id, int64_t user_data) {
	b3JointId id = unpack_joint_id(joint_id);
	if (b3Joint_IsValid(id)) b3Joint_SetUserData(id, reinterpret_cast<void *>(static_cast<uintptr_t>(user_data)));
}

int64_t joint_get_user_data(int64_t joint_id) {
	b3JointId id = unpack_joint_id(joint_id);
	return b3Joint_IsValid(id) ? static_cast<int64_t>(reinterpret_cast<uintptr_t>(b3Joint_GetUserData(id))) : 0;
}

void joint_wake_bodies(int64_t joint_id) {
	b3JointId id = unpack_joint_id(joint_id);
	if (b3Joint_IsValid(id)) b3Joint_WakeBodies(id);
}

bool joint_is_awake(int64_t joint_id) {
	b3JointId id = unpack_joint_id(joint_id);
	return b3Joint_IsValid(id) ? b3Joint_IsAwake(id) : false;
}

b3Vec3 joint_get_constraint_force(int64_t joint_id) {
	b3JointId id = unpack_joint_id(joint_id);
	return b3Joint_IsValid(id) ? b3Joint_GetConstraintForce(id) : b3Vec3_zero;
}

b3Vec3 joint_get_constraint_torque(int64_t joint_id) {
	b3JointId id = unpack_joint_id(joint_id);
	return b3Joint_IsValid(id) ? b3Joint_GetConstraintTorque(id) : b3Vec3_zero;
}

float joint_get_linear_separation(int64_t joint_id) {
	b3JointId id = unpack_joint_id(joint_id);
	return b3Joint_IsValid(id) ? b3Joint_GetLinearSeparation(id) : 0.0f;
}

float joint_get_angular_separation(int64_t joint_id) {
	b3JointId id = unpack_joint_id(joint_id);
	return b3Joint_IsValid(id) ? b3Joint_GetAngularSeparation(id) : 0.0f;
}

void joint_set_constraint_tuning(int64_t joint_id, float hertz, float damping_ratio) {
	b3JointId id = unpack_joint_id(joint_id);
	if (b3Joint_IsValid(id) && std::isfinite(hertz) && hertz >= 0.0f && std::isfinite(damping_ratio) && damping_ratio >= 0.0f) {
		b3Joint_SetConstraintTuning(id, hertz, damping_ratio);
	}
}

b3Vec2 joint_get_constraint_tuning(int64_t joint_id) {
	b3JointId id = unpack_joint_id(joint_id);
	if (!b3Joint_IsValid(id)) return b3Vec2{ 0.0f, 0.0f };
	float h = 0.0f, d = 0.0f;
	b3Joint_GetConstraintTuning(id, &h, &d);
	return b3Vec2{ h, d };
}

void joint_set_force_threshold(int64_t joint_id, float threshold) {
	b3JointId id = unpack_joint_id(joint_id);
	if (b3Joint_IsValid(id) && std::isfinite(threshold) && threshold >= 0.0f) b3Joint_SetForceThreshold(id, threshold);
}

float joint_get_force_threshold(int64_t joint_id) {
	b3JointId id = unpack_joint_id(joint_id);
	return b3Joint_IsValid(id) ? b3Joint_GetForceThreshold(id) : 0.0f;
}

void joint_set_torque_threshold(int64_t joint_id, float threshold) {
	b3JointId id = unpack_joint_id(joint_id);
	if (b3Joint_IsValid(id) && std::isfinite(threshold) && threshold >= 0.0f) b3Joint_SetTorqueThreshold(id, threshold);
}

float joint_get_torque_threshold(int64_t joint_id) {
	b3JointId id = unpack_joint_id(joint_id);
	return b3Joint_IsValid(id) ? b3Joint_GetTorqueThreshold(id) : 0.0f;
}

// -----------------------------------------------------------------------------
// Parallel Joint
// -----------------------------------------------------------------------------

int64_t create_parallel_joint(int64_t world_id, const b3ParallelJointDef &def) {
	b3WorldId wid;
	if (!check_joint_bodies(world_id, def.base, wid)) return 0;
	b3ParallelJointDef d = def;
	normalize_joint_base(d.base);
	return pack_joint_id(b3CreateParallelJoint(wid, &d));
}
void parallel_joint_set_spring_hertz(int64_t joint_id, float hertz) {
	b3JointId id;
	if (check_joint(joint_id, b3_parallelJoint, id) && hertz >= 0.0f) b3ParallelJoint_SetSpringHertz(id, hertz);
}
float parallel_joint_get_spring_hertz(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_parallelJoint, id) ? b3ParallelJoint_GetSpringHertz(id) : 0.0f;
}
void parallel_joint_set_spring_damping_ratio(int64_t joint_id, float damping_ratio) {
	b3JointId id;
	if (check_joint(joint_id, b3_parallelJoint, id) && damping_ratio >= 0.0f) b3ParallelJoint_SetSpringDampingRatio(id, damping_ratio);
}
float parallel_joint_get_spring_damping_ratio(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_parallelJoint, id) ? b3ParallelJoint_GetSpringDampingRatio(id) : 0.0f;
}
void parallel_joint_set_max_torque(int64_t joint_id, float max_torque) {
	b3JointId id;
	if (check_joint(joint_id, b3_parallelJoint, id) && max_torque >= 0.0f) b3ParallelJoint_SetMaxTorque(id, max_torque);
}
float parallel_joint_get_max_torque(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_parallelJoint, id) ? b3ParallelJoint_GetMaxTorque(id) : 0.0f;
}

// -----------------------------------------------------------------------------
// Motion Lock Joint
// -----------------------------------------------------------------------------

int64_t create_motion_lock_joint(int64_t world_id, const b3MotionLockJointDef &def) {
	b3WorldId wid;
	if (!check_joint_bodies(world_id, def.base, wid)) return 0;
	b3MotionLockJointDef d = def;
	normalize_joint_base(d.base);
	return pack_joint_id(b3CreateMotionLockJoint(wid, &d));
}
void motion_lock_joint_enable_linear_lock(int64_t joint_id, int axis, bool flag) {
	b3JointId id;
	if (check_joint(joint_id, b3_motionLockJoint, id) && axis >= 0 && axis < 3) b3MotionLockJoint_EnableLinearLock(id, axis, flag);
}
bool motion_lock_joint_is_linear_lock_enabled(int64_t joint_id, int axis) {
	b3JointId id;
	return (check_joint(joint_id, b3_motionLockJoint, id) && axis >= 0 && axis < 3) ? b3MotionLockJoint_IsLinearLockEnabled(id, axis) : false;
}
void motion_lock_joint_enable_angular_lock(int64_t joint_id, bool flag) {
	b3JointId id;
	if (check_joint(joint_id, b3_motionLockJoint, id)) b3MotionLockJoint_EnableAngularLock(id, flag);
}
bool motion_lock_joint_is_angular_lock_enabled(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_motionLockJoint, id) ? b3MotionLockJoint_IsAngularLockEnabled(id) : false;
}

// -----------------------------------------------------------------------------
// Distance Joint
// -----------------------------------------------------------------------------

int64_t create_distance_joint(int64_t world_id, const b3DistanceJointDef &def) {
	b3WorldId wid;
	if (!check_joint_bodies(world_id, def.base, wid)) return 0;
	b3DistanceJointDef d = def;
	normalize_joint_base(d.base);
	return pack_joint_id(b3CreateDistanceJoint(wid, &d));
}
void distance_joint_set_length(int64_t joint_id, float length) {
	b3JointId id;
	if (check_joint(joint_id, b3_distanceJoint, id) && length >= 0.0f) b3DistanceJoint_SetLength(id, length);
}
float distance_joint_get_length(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_distanceJoint, id) ? b3DistanceJoint_GetLength(id) : 0.0f;
}
void distance_joint_enable_spring(int64_t joint_id, bool enable_spring) {
	b3JointId id;
	if (check_joint(joint_id, b3_distanceJoint, id)) b3DistanceJoint_EnableSpring(id, enable_spring);
}
bool distance_joint_is_spring_enabled(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_distanceJoint, id) ? b3DistanceJoint_IsSpringEnabled(id) : false;
}
void distance_joint_set_spring_force_range(int64_t joint_id, float lower_force, float upper_force) {
	b3JointId id;
	if (check_joint(joint_id, b3_distanceJoint, id) && lower_force <= upper_force) b3DistanceJoint_SetSpringForceRange(id, lower_force, upper_force);
}
b3Vec2 distance_joint_get_spring_force_range(int64_t joint_id) {
	b3JointId id;
	if (!check_joint(joint_id, b3_distanceJoint, id)) return b3Vec2{ 0.0f, 0.0f };
	float lo = 0.0f, hi = 0.0f;
	b3DistanceJoint_GetSpringForceRange(id, &lo, &hi);
	return b3Vec2{ lo, hi };
}
void distance_joint_set_spring_hertz(int64_t joint_id, float hertz) {
	b3JointId id;
	if (check_joint(joint_id, b3_distanceJoint, id) && hertz >= 0.0f) b3DistanceJoint_SetSpringHertz(id, hertz);
}
float distance_joint_get_spring_hertz(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_distanceJoint, id) ? b3DistanceJoint_GetSpringHertz(id) : 0.0f;
}
void distance_joint_set_spring_damping_ratio(int64_t joint_id, float damping_ratio) {
	b3JointId id;
	if (check_joint(joint_id, b3_distanceJoint, id) && damping_ratio >= 0.0f) b3DistanceJoint_SetSpringDampingRatio(id, damping_ratio);
}
float distance_joint_get_spring_damping_ratio(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_distanceJoint, id) ? b3DistanceJoint_GetSpringDampingRatio(id) : 0.0f;
}
void distance_joint_enable_limit(int64_t joint_id, bool enable_limit) {
	b3JointId id;
	if (check_joint(joint_id, b3_distanceJoint, id)) b3DistanceJoint_EnableLimit(id, enable_limit);
}
bool distance_joint_is_limit_enabled(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_distanceJoint, id) ? b3DistanceJoint_IsLimitEnabled(id) : false;
}
void distance_joint_set_length_range(int64_t joint_id, float min_length, float max_length) {
	b3JointId id;
	if (check_joint(joint_id, b3_distanceJoint, id) && min_length >= 0.0f && max_length >= min_length) {
		b3DistanceJoint_SetLengthRange(id, min_length, max_length);
	}
}
float distance_joint_get_min_length(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_distanceJoint, id) ? b3DistanceJoint_GetMinLength(id) : 0.0f;
}
float distance_joint_get_max_length(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_distanceJoint, id) ? b3DistanceJoint_GetMaxLength(id) : 0.0f;
}
float distance_joint_get_current_length(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_distanceJoint, id) ? b3DistanceJoint_GetCurrentLength(id) : 0.0f;
}
void distance_joint_enable_motor(int64_t joint_id, bool enable_motor) {
	b3JointId id;
	if (check_joint(joint_id, b3_distanceJoint, id)) b3DistanceJoint_EnableMotor(id, enable_motor);
}
bool distance_joint_is_motor_enabled(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_distanceJoint, id) ? b3DistanceJoint_IsMotorEnabled(id) : false;
}
void distance_joint_set_motor_speed(int64_t joint_id, float motor_speed) {
	b3JointId id;
	if (check_joint(joint_id, b3_distanceJoint, id)) b3DistanceJoint_SetMotorSpeed(id, motor_speed);
}
float distance_joint_get_motor_speed(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_distanceJoint, id) ? b3DistanceJoint_GetMotorSpeed(id) : 0.0f;
}
void distance_joint_set_max_motor_force(int64_t joint_id, float force) {
	b3JointId id;
	if (check_joint(joint_id, b3_distanceJoint, id) && force >= 0.0f) b3DistanceJoint_SetMaxMotorForce(id, force);
}
float distance_joint_get_max_motor_force(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_distanceJoint, id) ? b3DistanceJoint_GetMaxMotorForce(id) : 0.0f;
}
float distance_joint_get_motor_force(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_distanceJoint, id) ? b3DistanceJoint_GetMotorForce(id) : 0.0f;
}

// -----------------------------------------------------------------------------
// Motor Joint
// -----------------------------------------------------------------------------

int64_t create_motor_joint(int64_t world_id, const b3MotorJointDef &def) {
	b3WorldId wid;
	if (!check_joint_bodies(world_id, def.base, wid)) return 0;
	b3MotorJointDef d = def;
	normalize_joint_base(d.base);
	return pack_joint_id(b3CreateMotorJoint(wid, &d));
}
void motor_joint_set_linear_velocity(int64_t joint_id, b3Vec3 velocity) {
	b3JointId id;
	if (check_joint(joint_id, b3_motorJoint, id)) b3MotorJoint_SetLinearVelocity(id, velocity);
}
b3Vec3 motor_joint_get_linear_velocity(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_motorJoint, id) ? b3MotorJoint_GetLinearVelocity(id) : b3Vec3_zero;
}
void motor_joint_set_angular_velocity(int64_t joint_id, b3Vec3 velocity) {
	b3JointId id;
	if (check_joint(joint_id, b3_motorJoint, id)) b3MotorJoint_SetAngularVelocity(id, velocity);
}
b3Vec3 motor_joint_get_angular_velocity(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_motorJoint, id) ? b3MotorJoint_GetAngularVelocity(id) : b3Vec3_zero;
}
void motor_joint_set_max_velocity_force(int64_t joint_id, float max_force) {
	b3JointId id;
	if (check_joint(joint_id, b3_motorJoint, id) && max_force >= 0.0f) b3MotorJoint_SetMaxVelocityForce(id, max_force);
}
float motor_joint_get_max_velocity_force(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_motorJoint, id) ? b3MotorJoint_GetMaxVelocityForce(id) : 0.0f;
}
void motor_joint_set_max_velocity_torque(int64_t joint_id, float max_torque) {
	b3JointId id;
	if (check_joint(joint_id, b3_motorJoint, id) && max_torque >= 0.0f) b3MotorJoint_SetMaxVelocityTorque(id, max_torque);
}
float motor_joint_get_max_velocity_torque(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_motorJoint, id) ? b3MotorJoint_GetMaxVelocityTorque(id) : 0.0f;
}
void motor_joint_set_linear_hertz(int64_t joint_id, float hertz) {
	b3JointId id;
	if (check_joint(joint_id, b3_motorJoint, id) && hertz >= 0.0f) b3MotorJoint_SetLinearHertz(id, hertz);
}
float motor_joint_get_linear_hertz(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_motorJoint, id) ? b3MotorJoint_GetLinearHertz(id) : 0.0f;
}
void motor_joint_set_linear_damping_ratio(int64_t joint_id, float damping) {
	b3JointId id;
	if (check_joint(joint_id, b3_motorJoint, id) && damping >= 0.0f) b3MotorJoint_SetLinearDampingRatio(id, damping);
}
float motor_joint_get_linear_damping_ratio(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_motorJoint, id) ? b3MotorJoint_GetLinearDampingRatio(id) : 0.0f;
}
void motor_joint_set_angular_hertz(int64_t joint_id, float hertz) {
	b3JointId id;
	if (check_joint(joint_id, b3_motorJoint, id) && hertz >= 0.0f) b3MotorJoint_SetAngularHertz(id, hertz);
}
float motor_joint_get_angular_hertz(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_motorJoint, id) ? b3MotorJoint_GetAngularHertz(id) : 0.0f;
}
void motor_joint_set_angular_damping_ratio(int64_t joint_id, float damping) {
	b3JointId id;
	if (check_joint(joint_id, b3_motorJoint, id) && damping >= 0.0f) b3MotorJoint_SetAngularDampingRatio(id, damping);
}
float motor_joint_get_angular_damping_ratio(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_motorJoint, id) ? b3MotorJoint_GetAngularDampingRatio(id) : 0.0f;
}
void motor_joint_set_max_spring_force(int64_t joint_id, float max_force) {
	b3JointId id;
	if (check_joint(joint_id, b3_motorJoint, id) && max_force >= 0.0f) b3MotorJoint_SetMaxSpringForce(id, max_force);
}
float motor_joint_get_max_spring_force(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_motorJoint, id) ? b3MotorJoint_GetMaxSpringForce(id) : 0.0f;
}
void motor_joint_set_max_spring_torque(int64_t joint_id, float max_torque) {
	b3JointId id;
	if (check_joint(joint_id, b3_motorJoint, id) && max_torque >= 0.0f) b3MotorJoint_SetMaxSpringTorque(id, max_torque);
}
float motor_joint_get_max_spring_torque(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_motorJoint, id) ? b3MotorJoint_GetMaxSpringTorque(id) : 0.0f;
}

// -----------------------------------------------------------------------------
// Mover Joint
// -----------------------------------------------------------------------------

int64_t create_mover_joint(int64_t world_id, const b3MoverJointDef &def) {
	b3WorldId wid;
	if (!check_joint_bodies(world_id, def.base, wid)) return 0;
	b3MoverJointDef d = def;
	normalize_joint_base(d.base);
	return pack_joint_id(b3CreateMoverJoint(wid, &d));
}
void mover_joint_set_linear_velocity(int64_t joint_id, b3Vec3 velocity) {
	b3JointId id;
	if (check_joint(joint_id, b3_moverJoint, id)) b3MoverJoint_SetLinearVelocity(id, velocity);
}
b3Vec3 mover_joint_get_linear_velocity(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_moverJoint, id) ? b3MoverJoint_GetLinearVelocity(id) : b3Vec3_zero;
}
void mover_joint_set_max_velocity_force(int64_t joint_id, float max_force) {
	b3JointId id;
	if (check_joint(joint_id, b3_moverJoint, id) && max_force >= 0.0f) b3MoverJoint_SetMaxVelocityForce(id, max_force);
}
float mover_joint_get_max_velocity_force(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_moverJoint, id) ? b3MoverJoint_GetMaxVelocityForce(id) : 0.0f;
}

// -----------------------------------------------------------------------------
// Pogo Joint
// -----------------------------------------------------------------------------

int64_t create_pogo_joint(int64_t world_id, const b3PogoJointDef &def) {
	b3WorldId wid;
	if (!check_joint_bodies(world_id, def.base, wid)) return 0;
	b3PogoJointDef d = def;
	normalize_joint_base(d.base);
	d.normal = b3Normalize(d.normal);
	if (b3LengthSquared(d.normal) < 0.5f) d.normal = b3Vec3_axisY;
	return pack_joint_id(b3CreatePogoJoint(wid, &d));
}
void pogo_joint_set_rest_length(int64_t joint_id, float length) {
	b3JointId id;
	if (check_joint(joint_id, b3_pogoJoint, id) && length >= 0.0f) b3PogoJoint_SetRestLength(id, length);
}
float pogo_joint_get_rest_length(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_pogoJoint, id) ? b3PogoJoint_GetRestLength(id) : 0.0f;
}
void pogo_joint_set_spring_hertz(int64_t joint_id, float hertz) {
	b3JointId id;
	if (check_joint(joint_id, b3_pogoJoint, id) && hertz >= 0.0f) b3PogoJoint_SetSpringHertz(id, hertz);
}
float pogo_joint_get_spring_hertz(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_pogoJoint, id) ? b3PogoJoint_GetSpringHertz(id) : 0.0f;
}
void pogo_joint_set_spring_damping_ratio(int64_t joint_id, float damping_ratio) {
	b3JointId id;
	if (check_joint(joint_id, b3_pogoJoint, id) && damping_ratio >= 0.0f) b3PogoJoint_SetSpringDampingRatio(id, damping_ratio);
}
float pogo_joint_get_spring_damping_ratio(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_pogoJoint, id) ? b3PogoJoint_GetSpringDampingRatio(id) : 0.0f;
}
void pogo_joint_set_max_tension_force(int64_t joint_id, float force) {
	b3JointId id;
	if (check_joint(joint_id, b3_pogoJoint, id) && force >= 0.0f) b3PogoJoint_SetMaxTensionForce(id, force);
}
float pogo_joint_get_max_tension_force(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_pogoJoint, id) ? b3PogoJoint_GetMaxTensionForce(id) : 0.0f;
}
void pogo_joint_set_max_compression_force(int64_t joint_id, float force) {
	b3JointId id;
	if (check_joint(joint_id, b3_pogoJoint, id) && force >= 0.0f) b3PogoJoint_SetMaxCompressionForce(id, force);
}
float pogo_joint_get_max_compression_force(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_pogoJoint, id) ? b3PogoJoint_GetMaxCompressionForce(id) : 0.0f;
}
void pogo_joint_set_normal(int64_t joint_id, b3Vec3 normal) {
	b3JointId id;
	b3Vec3 n = b3Normalize(normal);
	if (check_joint(joint_id, b3_pogoJoint, id) && b3LengthSquared(n) > 0.5f) b3PogoJoint_SetNormal(id, n);
}
b3Vec3 pogo_joint_get_normal(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_pogoJoint, id) ? b3PogoJoint_GetNormal(id) : b3Vec3_zero;
}
float pogo_joint_get_current_length(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_pogoJoint, id) ? b3PogoJoint_GetCurrentLength(id) : 0.0f;
}
float pogo_joint_get_current_speed(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_pogoJoint, id) ? b3PogoJoint_GetCurrentSpeed(id) : 0.0f;
}
float pogo_joint_get_impulse(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_pogoJoint, id) ? b3PogoJoint_GetImpulse(id) : 0.0f;
}

// -----------------------------------------------------------------------------
// Filter Joint
// -----------------------------------------------------------------------------

int64_t create_filter_joint(int64_t world_id, const b3FilterJointDef &def) {
	b3WorldId wid;
	if (!check_joint_bodies(world_id, def.base, wid)) return 0;
	b3FilterJointDef d = def;
	normalize_joint_base(d.base);
	return pack_joint_id(b3CreateFilterJoint(wid, &d));
}

// -----------------------------------------------------------------------------
// Prismatic Joint
// -----------------------------------------------------------------------------

int64_t create_prismatic_joint(int64_t world_id, const b3PrismaticJointDef &def) {
	b3WorldId wid;
	if (!check_joint_bodies(world_id, def.base, wid)) return 0;
	b3PrismaticJointDef d = def;
	normalize_joint_base(d.base);
	return pack_joint_id(b3CreatePrismaticJoint(wid, &d));
}
void prismatic_joint_enable_spring(int64_t joint_id, bool enable_spring) {
	b3JointId id;
	if (check_joint(joint_id, b3_prismaticJoint, id)) b3PrismaticJoint_EnableSpring(id, enable_spring);
}
bool prismatic_joint_is_spring_enabled(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_prismaticJoint, id) ? b3PrismaticJoint_IsSpringEnabled(id) : false;
}
void prismatic_joint_set_spring_hertz(int64_t joint_id, float hertz) {
	b3JointId id;
	if (check_joint(joint_id, b3_prismaticJoint, id) && hertz >= 0.0f) b3PrismaticJoint_SetSpringHertz(id, hertz);
}
float prismatic_joint_get_spring_hertz(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_prismaticJoint, id) ? b3PrismaticJoint_GetSpringHertz(id) : 0.0f;
}
void prismatic_joint_set_spring_damping_ratio(int64_t joint_id, float damping_ratio) {
	b3JointId id;
	if (check_joint(joint_id, b3_prismaticJoint, id) && damping_ratio >= 0.0f) b3PrismaticJoint_SetSpringDampingRatio(id, damping_ratio);
}
float prismatic_joint_get_spring_damping_ratio(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_prismaticJoint, id) ? b3PrismaticJoint_GetSpringDampingRatio(id) : 0.0f;
}
void prismatic_joint_set_target_translation(int64_t joint_id, float target_translation) {
	b3JointId id;
	if (check_joint(joint_id, b3_prismaticJoint, id)) b3PrismaticJoint_SetTargetTranslation(id, target_translation);
}
float prismatic_joint_get_target_translation(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_prismaticJoint, id) ? b3PrismaticJoint_GetTargetTranslation(id) : 0.0f;
}
void prismatic_joint_enable_limit(int64_t joint_id, bool enable_limit) {
	b3JointId id;
	if (check_joint(joint_id, b3_prismaticJoint, id)) b3PrismaticJoint_EnableLimit(id, enable_limit);
}
bool prismatic_joint_is_limit_enabled(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_prismaticJoint, id) ? b3PrismaticJoint_IsLimitEnabled(id) : false;
}
float prismatic_joint_get_lower_limit(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_prismaticJoint, id) ? b3PrismaticJoint_GetLowerLimit(id) : 0.0f;
}
float prismatic_joint_get_upper_limit(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_prismaticJoint, id) ? b3PrismaticJoint_GetUpperLimit(id) : 0.0f;
}
void prismatic_joint_set_limits(int64_t joint_id, float lower, float upper) {
	b3JointId id;
	if (check_joint(joint_id, b3_prismaticJoint, id) && lower <= upper) b3PrismaticJoint_SetLimits(id, lower, upper);
}
void prismatic_joint_enable_motor(int64_t joint_id, bool enable_motor) {
	b3JointId id;
	if (check_joint(joint_id, b3_prismaticJoint, id)) b3PrismaticJoint_EnableMotor(id, enable_motor);
}
bool prismatic_joint_is_motor_enabled(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_prismaticJoint, id) ? b3PrismaticJoint_IsMotorEnabled(id) : false;
}
void prismatic_joint_set_motor_speed(int64_t joint_id, float motor_speed) {
	b3JointId id;
	if (check_joint(joint_id, b3_prismaticJoint, id)) b3PrismaticJoint_SetMotorSpeed(id, motor_speed);
}
float prismatic_joint_get_motor_speed(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_prismaticJoint, id) ? b3PrismaticJoint_GetMotorSpeed(id) : 0.0f;
}
void prismatic_joint_set_max_motor_force(int64_t joint_id, float force) {
	b3JointId id;
	if (check_joint(joint_id, b3_prismaticJoint, id) && force >= 0.0f) b3PrismaticJoint_SetMaxMotorForce(id, force);
}
float prismatic_joint_get_max_motor_force(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_prismaticJoint, id) ? b3PrismaticJoint_GetMaxMotorForce(id) : 0.0f;
}
float prismatic_joint_get_motor_force(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_prismaticJoint, id) ? b3PrismaticJoint_GetMotorForce(id) : 0.0f;
}
float prismatic_joint_get_translation(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_prismaticJoint, id) ? b3PrismaticJoint_GetTranslation(id) : 0.0f;
}
float prismatic_joint_get_speed(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_prismaticJoint, id) ? b3PrismaticJoint_GetSpeed(id) : 0.0f;
}

// -----------------------------------------------------------------------------
// Revolute Joint
// -----------------------------------------------------------------------------

int64_t create_revolute_joint(int64_t world_id, const b3RevoluteJointDef &def) {
	b3WorldId wid;
	if (!check_joint_bodies(world_id, def.base, wid)) return 0;
	b3RevoluteJointDef d = def;
	normalize_joint_base(d.base);
	return pack_joint_id(b3CreateRevoluteJoint(wid, &d));
}
void revolute_joint_enable_spring(int64_t joint_id, bool enable_spring) {
	b3JointId id;
	if (check_joint(joint_id, b3_revoluteJoint, id)) b3RevoluteJoint_EnableSpring(id, enable_spring);
}
bool revolute_joint_is_spring_enabled(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_revoluteJoint, id) ? b3RevoluteJoint_IsSpringEnabled(id) : false;
}
void revolute_joint_set_spring_hertz(int64_t joint_id, float hertz) {
	b3JointId id;
	if (check_joint(joint_id, b3_revoluteJoint, id) && hertz >= 0.0f) b3RevoluteJoint_SetSpringHertz(id, hertz);
}
float revolute_joint_get_spring_hertz(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_revoluteJoint, id) ? b3RevoluteJoint_GetSpringHertz(id) : 0.0f;
}
void revolute_joint_set_spring_damping_ratio(int64_t joint_id, float damping_ratio) {
	b3JointId id;
	if (check_joint(joint_id, b3_revoluteJoint, id) && damping_ratio >= 0.0f) b3RevoluteJoint_SetSpringDampingRatio(id, damping_ratio);
}
float revolute_joint_get_spring_damping_ratio(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_revoluteJoint, id) ? b3RevoluteJoint_GetSpringDampingRatio(id) : 0.0f;
}
void revolute_joint_set_max_spring_torque(int64_t joint_id, float torque) {
	b3JointId id;
	if (check_joint(joint_id, b3_revoluteJoint, id) && torque >= 0.0f) b3RevoluteJoint_SetMaxSpringTorque(id, torque);
}
float revolute_joint_get_max_spring_torque(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_revoluteJoint, id) ? b3RevoluteJoint_GetMaxSpringTorque(id) : 0.0f;
}
void revolute_joint_set_target_angle(int64_t joint_id, float target_radians) {
	b3JointId id;
	if (check_joint(joint_id, b3_revoluteJoint, id)) b3RevoluteJoint_SetTargetAngle(id, target_radians);
}
float revolute_joint_get_target_angle(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_revoluteJoint, id) ? b3RevoluteJoint_GetTargetAngle(id) : 0.0f;
}
float revolute_joint_get_angle(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_revoluteJoint, id) ? b3RevoluteJoint_GetAngle(id) : 0.0f;
}
void revolute_joint_enable_limit(int64_t joint_id, bool enable_limit) {
	b3JointId id;
	if (check_joint(joint_id, b3_revoluteJoint, id)) b3RevoluteJoint_EnableLimit(id, enable_limit);
}
bool revolute_joint_is_limit_enabled(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_revoluteJoint, id) ? b3RevoluteJoint_IsLimitEnabled(id) : false;
}
float revolute_joint_get_lower_limit(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_revoluteJoint, id) ? b3RevoluteJoint_GetLowerLimit(id) : 0.0f;
}
float revolute_joint_get_upper_limit(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_revoluteJoint, id) ? b3RevoluteJoint_GetUpperLimit(id) : 0.0f;
}
void revolute_joint_set_limits(int64_t joint_id, float lower_radians, float upper_radians) {
	b3JointId id;
	if (check_joint(joint_id, b3_revoluteJoint, id) && lower_radians <= upper_radians) {
		b3RevoluteJoint_SetLimits(id, lower_radians, upper_radians);
	}
}
void revolute_joint_enable_motor(int64_t joint_id, bool enable_motor) {
	b3JointId id;
	if (check_joint(joint_id, b3_revoluteJoint, id)) b3RevoluteJoint_EnableMotor(id, enable_motor);
}
bool revolute_joint_is_motor_enabled(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_revoluteJoint, id) ? b3RevoluteJoint_IsMotorEnabled(id) : false;
}
void revolute_joint_set_motor_speed(int64_t joint_id, float motor_speed) {
	b3JointId id;
	if (check_joint(joint_id, b3_revoluteJoint, id)) b3RevoluteJoint_SetMotorSpeed(id, motor_speed);
}
float revolute_joint_get_motor_speed(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_revoluteJoint, id) ? b3RevoluteJoint_GetMotorSpeed(id) : 0.0f;
}
float revolute_joint_get_motor_torque(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_revoluteJoint, id) ? b3RevoluteJoint_GetMotorTorque(id) : 0.0f;
}
void revolute_joint_set_max_motor_torque(int64_t joint_id, float torque) {
	b3JointId id;
	if (check_joint(joint_id, b3_revoluteJoint, id) && torque >= 0.0f) b3RevoluteJoint_SetMaxMotorTorque(id, torque);
}
float revolute_joint_get_max_motor_torque(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_revoluteJoint, id) ? b3RevoluteJoint_GetMaxMotorTorque(id) : 0.0f;
}

// -----------------------------------------------------------------------------
// Spherical Joint
// -----------------------------------------------------------------------------

int64_t create_spherical_joint(int64_t world_id, const b3SphericalJointDef &def) {
	b3WorldId wid;
	if (!check_joint_bodies(world_id, def.base, wid)) return 0;
	b3SphericalJointDef d = def;
	normalize_joint_base(d.base);
	d.targetRotation = b3NormalizeQuat(d.targetRotation);
	return pack_joint_id(b3CreateSphericalJoint(wid, &d));
}
void spherical_joint_enable_cone_limit(int64_t joint_id, bool enable_limit) {
	b3JointId id;
	if (check_joint(joint_id, b3_sphericalJoint, id)) b3SphericalJoint_EnableConeLimit(id, enable_limit);
}
bool spherical_joint_is_cone_limit_enabled(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_sphericalJoint, id) ? b3SphericalJoint_IsConeLimitEnabled(id) : false;
}
float spherical_joint_get_cone_limit(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_sphericalJoint, id) ? b3SphericalJoint_GetConeLimit(id) : 0.0f;
}
void spherical_joint_set_cone_limit(int64_t joint_id, float angle_radians) {
	b3JointId id;
	if (check_joint(joint_id, b3_sphericalJoint, id) && angle_radians >= 0.0f && angle_radians <= B3_PI) {
		b3SphericalJoint_SetConeLimit(id, angle_radians);
	}
}
float spherical_joint_get_cone_angle(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_sphericalJoint, id) ? b3SphericalJoint_GetConeAngle(id) : 0.0f;
}
void spherical_joint_enable_twist_limit(int64_t joint_id, bool enable_limit) {
	b3JointId id;
	if (check_joint(joint_id, b3_sphericalJoint, id)) b3SphericalJoint_EnableTwistLimit(id, enable_limit);
}
bool spherical_joint_is_twist_limit_enabled(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_sphericalJoint, id) ? b3SphericalJoint_IsTwistLimitEnabled(id) : false;
}
float spherical_joint_get_lower_twist_limit(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_sphericalJoint, id) ? b3SphericalJoint_GetLowerTwistLimit(id) : 0.0f;
}
float spherical_joint_get_upper_twist_limit(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_sphericalJoint, id) ? b3SphericalJoint_GetUpperTwistLimit(id) : 0.0f;
}
void spherical_joint_set_twist_limits(int64_t joint_id, float lower_radians, float upper_radians) {
	b3JointId id;
	if (check_joint(joint_id, b3_sphericalJoint, id) && lower_radians <= upper_radians) {
		b3SphericalJoint_SetTwistLimits(id, lower_radians, upper_radians);
	}
}
float spherical_joint_get_twist_angle(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_sphericalJoint, id) ? b3SphericalJoint_GetTwistAngle(id) : 0.0f;
}
void spherical_joint_enable_spring(int64_t joint_id, bool enable_spring) {
	b3JointId id;
	if (check_joint(joint_id, b3_sphericalJoint, id)) b3SphericalJoint_EnableSpring(id, enable_spring);
}
bool spherical_joint_is_spring_enabled(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_sphericalJoint, id) ? b3SphericalJoint_IsSpringEnabled(id) : false;
}
void spherical_joint_set_spring_hertz(int64_t joint_id, float hertz) {
	b3JointId id;
	if (check_joint(joint_id, b3_sphericalJoint, id) && hertz >= 0.0f) b3SphericalJoint_SetSpringHertz(id, hertz);
}
float spherical_joint_get_spring_hertz(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_sphericalJoint, id) ? b3SphericalJoint_GetSpringHertz(id) : 0.0f;
}
void spherical_joint_set_spring_damping_ratio(int64_t joint_id, float damping_ratio) {
	b3JointId id;
	if (check_joint(joint_id, b3_sphericalJoint, id) && damping_ratio >= 0.0f) b3SphericalJoint_SetSpringDampingRatio(id, damping_ratio);
}
float spherical_joint_get_spring_damping_ratio(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_sphericalJoint, id) ? b3SphericalJoint_GetSpringDampingRatio(id) : 0.0f;
}
void spherical_joint_set_target_rotation(int64_t joint_id, b3Quat target_rotation) {
	b3JointId id;
	if (check_joint(joint_id, b3_sphericalJoint, id)) b3SphericalJoint_SetTargetRotation(id, b3NormalizeQuat(target_rotation));
}
b3Quat spherical_joint_get_target_rotation(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_sphericalJoint, id) ? b3SphericalJoint_GetTargetRotation(id) : b3Quat_identity;
}
void spherical_joint_enable_motor(int64_t joint_id, bool enable_motor) {
	b3JointId id;
	if (check_joint(joint_id, b3_sphericalJoint, id)) b3SphericalJoint_EnableMotor(id, enable_motor);
}
bool spherical_joint_is_motor_enabled(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_sphericalJoint, id) ? b3SphericalJoint_IsMotorEnabled(id) : false;
}
void spherical_joint_set_motor_velocity(int64_t joint_id, b3Vec3 motor_velocity) {
	b3JointId id;
	if (check_joint(joint_id, b3_sphericalJoint, id)) b3SphericalJoint_SetMotorVelocity(id, motor_velocity);
}
b3Vec3 spherical_joint_get_motor_velocity(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_sphericalJoint, id) ? b3SphericalJoint_GetMotorVelocity(id) : b3Vec3_zero;
}
b3Vec3 spherical_joint_get_motor_torque(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_sphericalJoint, id) ? b3SphericalJoint_GetMotorTorque(id) : b3Vec3_zero;
}
void spherical_joint_set_max_motor_torque(int64_t joint_id, float torque) {
	b3JointId id;
	if (check_joint(joint_id, b3_sphericalJoint, id) && torque >= 0.0f) b3SphericalJoint_SetMaxMotorTorque(id, torque);
}
float spherical_joint_get_max_motor_torque(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_sphericalJoint, id) ? b3SphericalJoint_GetMaxMotorTorque(id) : 0.0f;
}

// -----------------------------------------------------------------------------
// Tire Joint
// -----------------------------------------------------------------------------

int64_t create_tire_joint(int64_t world_id, const b3TireJointDef &def) {
	b3WorldId wid;
	if (!check_joint_bodies(world_id, def.base, wid)) return 0;
	b3TireJointDef d = def;
	normalize_joint_base(d.base);
	d.normal = b3Normalize(d.normal);
	if (b3LengthSquared(d.normal) < 0.5f) d.normal = b3Vec3_axisY;
	return pack_joint_id(b3CreateTireJoint(wid, &d));
}
void tire_joint_set_contact(int64_t joint_id, b3Vec3 local_point_a, b3Vec3 normal) {
	b3JointId id;
	b3Vec3 n = b3Normalize(normal);
	if (check_joint(joint_id, b3_tireJoint, id) && b3LengthSquared(n) > 0.5f) b3TireJoint_SetContact(id, local_point_a, n);
}
b3Vec3 tire_joint_get_normal(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_tireJoint, id) ? b3TireJoint_GetNormal(id) : b3Vec3_zero;
}
void tire_joint_set_brake_force(int64_t joint_id, float force) {
	b3JointId id;
	if (check_joint(joint_id, b3_tireJoint, id) && force >= 0.0f) b3TireJoint_SetBrakeForce(id, force);
}
float tire_joint_get_brake_force(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_tireJoint, id) ? b3TireJoint_GetBrakeForce(id) : 0.0f;
}
float tire_joint_get_suspension_length(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_tireJoint, id) ? b3TireJoint_GetSuspensionLength(id) : 0.0f;
}
float tire_joint_get_normal_force(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_tireJoint, id) ? b3TireJoint_GetNormalForce(id) : 0.0f;
}
float tire_joint_get_lateral_force(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_tireJoint, id) ? b3TireJoint_GetLateralForce(id) : 0.0f;
}
float tire_joint_get_rolling_force(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_tireJoint, id) ? b3TireJoint_GetRollingForce(id) : 0.0f;
}
bool tire_joint_is_saturated(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_tireJoint, id) ? b3TireJoint_IsSaturated(id) : false;
}
float tire_joint_get_suspension_impulse(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_tireJoint, id) ? b3TireJoint_GetSuspensionImpulse(id) : 0.0f;
}
float tire_joint_get_stop_impulse(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_tireJoint, id) ? b3TireJoint_GetStopImpulse(id) : 0.0f;
}
float tire_joint_get_lateral_impulse(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_tireJoint, id) ? b3TireJoint_GetLateralImpulse(id) : 0.0f;
}
float tire_joint_get_rolling_impulse(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_tireJoint, id) ? b3TireJoint_GetRollingImpulse(id) : 0.0f;
}

// -----------------------------------------------------------------------------
// Weld Joint
// -----------------------------------------------------------------------------

int64_t create_weld_joint(int64_t world_id, const b3WeldJointDef &def) {
	b3WorldId wid;
	if (!check_joint_bodies(world_id, def.base, wid)) return 0;
	b3WeldJointDef d = def;
	normalize_joint_base(d.base);
	return pack_joint_id(b3CreateWeldJoint(wid, &d));
}
void weld_joint_set_linear_hertz(int64_t joint_id, float hertz) {
	b3JointId id;
	if (check_joint(joint_id, b3_weldJoint, id) && hertz >= 0.0f) b3WeldJoint_SetLinearHertz(id, hertz);
}
float weld_joint_get_linear_hertz(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_weldJoint, id) ? b3WeldJoint_GetLinearHertz(id) : 0.0f;
}
void weld_joint_set_linear_damping_ratio(int64_t joint_id, float damping_ratio) {
	b3JointId id;
	if (check_joint(joint_id, b3_weldJoint, id) && damping_ratio >= 0.0f) b3WeldJoint_SetLinearDampingRatio(id, damping_ratio);
}
float weld_joint_get_linear_damping_ratio(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_weldJoint, id) ? b3WeldJoint_GetLinearDampingRatio(id) : 0.0f;
}
void weld_joint_set_angular_hertz(int64_t joint_id, float hertz) {
	b3JointId id;
	if (check_joint(joint_id, b3_weldJoint, id) && hertz >= 0.0f) b3WeldJoint_SetAngularHertz(id, hertz);
}
float weld_joint_get_angular_hertz(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_weldJoint, id) ? b3WeldJoint_GetAngularHertz(id) : 0.0f;
}
void weld_joint_set_angular_damping_ratio(int64_t joint_id, float damping_ratio) {
	b3JointId id;
	if (check_joint(joint_id, b3_weldJoint, id) && damping_ratio >= 0.0f) b3WeldJoint_SetAngularDampingRatio(id, damping_ratio);
}
float weld_joint_get_angular_damping_ratio(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_weldJoint, id) ? b3WeldJoint_GetAngularDampingRatio(id) : 0.0f;
}

// -----------------------------------------------------------------------------
// Wheel Joint
// -----------------------------------------------------------------------------

int64_t create_wheel_joint(int64_t world_id, const b3WheelJointDef &def) {
	b3WorldId wid;
	if (!check_joint_bodies(world_id, def.base, wid)) return 0;
	b3WheelJointDef d = def;
	normalize_joint_base(d.base);
	return pack_joint_id(b3CreateWheelJoint(wid, &d));
}
void wheel_joint_enable_suspension(int64_t joint_id, bool flag) {
	b3JointId id;
	if (check_joint(joint_id, b3_wheelJoint, id)) b3WheelJoint_EnableSuspension(id, flag);
}
bool wheel_joint_is_suspension_enabled(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_wheelJoint, id) ? b3WheelJoint_IsSuspensionEnabled(id) : false;
}
void wheel_joint_set_suspension_hertz(int64_t joint_id, float hertz) {
	b3JointId id;
	if (check_joint(joint_id, b3_wheelJoint, id) && hertz >= 0.0f) b3WheelJoint_SetSuspensionHertz(id, hertz);
}
float wheel_joint_get_suspension_hertz(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_wheelJoint, id) ? b3WheelJoint_GetSuspensionHertz(id) : 0.0f;
}
void wheel_joint_set_suspension_damping_ratio(int64_t joint_id, float damping_ratio) {
	b3JointId id;
	if (check_joint(joint_id, b3_wheelJoint, id) && damping_ratio >= 0.0f) b3WheelJoint_SetSuspensionDampingRatio(id, damping_ratio);
}
float wheel_joint_get_suspension_damping_ratio(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_wheelJoint, id) ? b3WheelJoint_GetSuspensionDampingRatio(id) : 0.0f;
}
void wheel_joint_enable_suspension_limit(int64_t joint_id, bool flag) {
	b3JointId id;
	if (check_joint(joint_id, b3_wheelJoint, id)) b3WheelJoint_EnableSuspensionLimit(id, flag);
}
bool wheel_joint_is_suspension_limit_enabled(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_wheelJoint, id) ? b3WheelJoint_IsSuspensionLimitEnabled(id) : false;
}
float wheel_joint_get_lower_suspension_limit(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_wheelJoint, id) ? b3WheelJoint_GetLowerSuspensionLimit(id) : 0.0f;
}
float wheel_joint_get_upper_suspension_limit(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_wheelJoint, id) ? b3WheelJoint_GetUpperSuspensionLimit(id) : 0.0f;
}
void wheel_joint_set_suspension_limits(int64_t joint_id, float lower, float upper) {
	b3JointId id;
	if (check_joint(joint_id, b3_wheelJoint, id) && lower <= upper) b3WheelJoint_SetSuspensionLimits(id, lower, upper);
}
void wheel_joint_enable_spin_motor(int64_t joint_id, bool flag) {
	b3JointId id;
	if (check_joint(joint_id, b3_wheelJoint, id)) b3WheelJoint_EnableSpinMotor(id, flag);
}
bool wheel_joint_is_spin_motor_enabled(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_wheelJoint, id) ? b3WheelJoint_IsSpinMotorEnabled(id) : false;
}
void wheel_joint_set_spin_motor_speed(int64_t joint_id, float speed) {
	b3JointId id;
	if (check_joint(joint_id, b3_wheelJoint, id)) b3WheelJoint_SetSpinMotorSpeed(id, speed);
}
float wheel_joint_get_spin_motor_speed(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_wheelJoint, id) ? b3WheelJoint_GetSpinMotorSpeed(id) : 0.0f;
}
void wheel_joint_set_max_spin_torque(int64_t joint_id, float torque) {
	b3JointId id;
	if (check_joint(joint_id, b3_wheelJoint, id) && torque >= 0.0f) b3WheelJoint_SetMaxSpinTorque(id, torque);
}
float wheel_joint_get_max_spin_torque(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_wheelJoint, id) ? b3WheelJoint_GetMaxSpinTorque(id) : 0.0f;
}
float wheel_joint_get_spin_speed(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_wheelJoint, id) ? b3WheelJoint_GetSpinSpeed(id) : 0.0f;
}
float wheel_joint_get_spin_torque(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_wheelJoint, id) ? b3WheelJoint_GetSpinTorque(id) : 0.0f;
}
void wheel_joint_enable_steering(int64_t joint_id, bool flag) {
	b3JointId id;
	if (check_joint(joint_id, b3_wheelJoint, id)) b3WheelJoint_EnableSteering(id, flag);
}
bool wheel_joint_is_steering_enabled(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_wheelJoint, id) ? b3WheelJoint_IsSteeringEnabled(id) : false;
}
void wheel_joint_set_steering_hertz(int64_t joint_id, float hertz) {
	b3JointId id;
	if (check_joint(joint_id, b3_wheelJoint, id) && hertz >= 0.0f) b3WheelJoint_SetSteeringHertz(id, hertz);
}
float wheel_joint_get_steering_hertz(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_wheelJoint, id) ? b3WheelJoint_GetSteeringHertz(id) : 0.0f;
}
void wheel_joint_set_steering_damping_ratio(int64_t joint_id, float damping_ratio) {
	b3JointId id;
	if (check_joint(joint_id, b3_wheelJoint, id) && damping_ratio >= 0.0f) b3WheelJoint_SetSteeringDampingRatio(id, damping_ratio);
}
float wheel_joint_get_steering_damping_ratio(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_wheelJoint, id) ? b3WheelJoint_GetSteeringDampingRatio(id) : 0.0f;
}
void wheel_joint_set_max_steering_torque(int64_t joint_id, float torque) {
	b3JointId id;
	if (check_joint(joint_id, b3_wheelJoint, id) && torque >= 0.0f) b3WheelJoint_SetMaxSteeringTorque(id, torque);
}
float wheel_joint_get_max_steering_torque(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_wheelJoint, id) ? b3WheelJoint_GetMaxSteeringTorque(id) : 0.0f;
}
void wheel_joint_enable_steering_limit(int64_t joint_id, bool flag) {
	b3JointId id;
	if (check_joint(joint_id, b3_wheelJoint, id)) b3WheelJoint_EnableSteeringLimit(id, flag);
}
bool wheel_joint_is_steering_limit_enabled(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_wheelJoint, id) ? b3WheelJoint_IsSteeringLimitEnabled(id) : false;
}
float wheel_joint_get_lower_steering_limit(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_wheelJoint, id) ? b3WheelJoint_GetLowerSteeringLimit(id) : 0.0f;
}
float wheel_joint_get_upper_steering_limit(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_wheelJoint, id) ? b3WheelJoint_GetUpperSteeringLimit(id) : 0.0f;
}
void wheel_joint_set_steering_limits(int64_t joint_id, float lower_radians, float upper_radians) {
	b3JointId id;
	if (check_joint(joint_id, b3_wheelJoint, id) && lower_radians <= upper_radians) {
		b3WheelJoint_SetSteeringLimits(id, lower_radians, upper_radians);
	}
}
void wheel_joint_set_target_steering_angle(int64_t joint_id, float radians) {
	b3JointId id;
	if (check_joint(joint_id, b3_wheelJoint, id)) b3WheelJoint_SetTargetSteeringAngle(id, radians);
}
float wheel_joint_get_target_steering_angle(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_wheelJoint, id) ? b3WheelJoint_GetTargetSteeringAngle(id) : 0.0f;
}
float wheel_joint_get_steering_angle(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_wheelJoint, id) ? b3WheelJoint_GetSteeringAngle(id) : 0.0f;
}
float wheel_joint_get_steering_torque(int64_t joint_id) {
	b3JointId id;
	return check_joint(joint_id, b3_wheelJoint, id) ? b3WheelJoint_GetSteeringTorque(id) : 0.0f;
}

} // namespace b3n
