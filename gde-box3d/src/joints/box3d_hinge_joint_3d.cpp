#include "box3d_hinge_joint_3d.h"
#include "../spaces/box3d_space_3d.h"
#include <godot_cpp/classes/engine.hpp>

static Transform3D frame_from_pivot_and_z_axis(const Vector3 &p_pivot, const Vector3 &p_axis) {
	Vector3 z = p_axis.is_zero_approx() ? Vector3(0.0, 0.0, 1.0) : p_axis.normalized();
	b3Quat q = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisZ, to_box3d(z));
	return Transform3D(Basis(to_godot(q)), p_pivot);
}

Box3DHingeJoint3D::Box3DHingeJoint3D(Box3DBody3D *p_body_a, const Transform3D &p_hinge_a, Box3DBody3D *p_body_b, const Transform3D &p_hinge_b) :
		Box3DJoint3D(PhysicsServer3D::JOINT_TYPE_HINGE, p_body_a, p_body_b) {
	create_revolute(p_hinge_a, p_hinge_b);
}

Box3DHingeJoint3D::Box3DHingeJoint3D(Box3DBody3D *p_body_a, const Vector3 &p_pivot_a, const Vector3 &p_axis_a, Box3DBody3D *p_body_b, const Vector3 &p_pivot_b, const Vector3 &p_axis_b) :
		Box3DJoint3D(PhysicsServer3D::JOINT_TYPE_HINGE, p_body_a, p_body_b) {
	create_revolute(
			frame_from_pivot_and_z_axis(p_pivot_a, p_axis_a),
			frame_from_pivot_and_z_axis(p_pivot_b, p_axis_b));
}

void Box3DHingeJoint3D::create_revolute(const Transform3D &p_frame_a, const Transform3D &p_frame_b) {
	b3BodyId id_a = b3_nullBodyId;
	b3BodyId id_b = b3_nullBodyId;
	if (!resolve_bodies(id_a, id_b)) {
		return;
	}

	revolute_def = b3DefaultRevoluteJointDef();
	revolute_def.base.bodyIdA = id_a;
	revolute_def.base.bodyIdB = id_b;
	// Godot HingeJoint3D rotates around local Z, matching Box3D b3RevoluteJoint directly.
	revolute_def.base.localFrameA = to_box3d(p_frame_a);
	revolute_def.base.localFrameB = to_box3d(p_frame_b);
	revolute_def.base.collideConnected = !disabled_collisions_between_bodies;
	revolute_def.base.userData = this;

	revolute_def.enableLimit = false;
	revolute_def.lowerAngle = Math::clamp(limit_lower, -0.99f * B3_PI, 0.99f * B3_PI);
	revolute_def.upperAngle = Math::clamp(limit_upper, -0.99f * B3_PI, 0.99f * B3_PI);
	revolute_def.enableMotor = false;
	revolute_def.motorSpeed = motor_target_velocity;
	revolute_def.maxMotorTorque = motor_max_impulse * 60.0f;

	joint_id = b3CreateRevoluteJoint(space->get_world_id(), &revolute_def);
	apply_constraint_tuning();
}

void Box3DHingeJoint3D::update_limits() {
	float lo = Math::clamp(limit_lower, -0.99f * B3_PI, 0.99f * B3_PI);
	float hi = Math::clamp(limit_upper, -0.99f * B3_PI, 0.99f * B3_PI);
	if (lo > hi) {
		float mid = 0.5f * (lo + hi);
		lo = mid;
		hi = mid;
	}
	revolute_def.lowerAngle = lo;
	revolute_def.upperAngle = hi;
	if (b3Joint_IsValid(joint_id)) {
		b3RevoluteJoint_SetLimits(joint_id, lo, hi);
		b3Joint_WakeBodies(joint_id);
	}
}

void Box3DHingeJoint3D::update_motor_torque() {
	int ticks = Engine::get_singleton()->get_physics_ticks_per_second();
	float dt = ticks > 0 ? (1.0f / (float)ticks) : (1.0f / 60.0f);
	revolute_def.maxMotorTorque = Math::max(motor_max_impulse / dt, 0.0f);
	if (b3Joint_IsValid(joint_id)) {
		b3RevoluteJoint_SetMaxMotorTorque(joint_id, revolute_def.maxMotorTorque);
		b3Joint_WakeBodies(joint_id);
	}
}

void Box3DHingeJoint3D::set_param(PhysicsServer3D::HingeJointParam p_param, float p_value) {
	switch (p_param) {
		case PhysicsServer3D::HINGE_JOINT_BIAS:
			bias = p_value;
			break;
		case PhysicsServer3D::HINGE_JOINT_LIMIT_UPPER:
			limit_upper = p_value;
			update_limits();
			break;
		case PhysicsServer3D::HINGE_JOINT_LIMIT_LOWER:
			limit_lower = p_value;
			update_limits();
			break;
		case PhysicsServer3D::HINGE_JOINT_LIMIT_BIAS:
			limit_bias = p_value;
			break;
		case PhysicsServer3D::HINGE_JOINT_LIMIT_SOFTNESS:
			limit_softness = p_value;
			break;
		case PhysicsServer3D::HINGE_JOINT_LIMIT_RELAXATION:
			limit_relaxation = p_value;
			break;
		case PhysicsServer3D::HINGE_JOINT_MOTOR_TARGET_VELOCITY:
			motor_target_velocity = p_value;
			revolute_def.motorSpeed = p_value;
			if (b3Joint_IsValid(joint_id)) {
				b3RevoluteJoint_SetMotorSpeed(joint_id, p_value);
				b3Joint_WakeBodies(joint_id);
			}
			break;
		case PhysicsServer3D::HINGE_JOINT_MOTOR_MAX_IMPULSE:
			motor_max_impulse = p_value;
			update_motor_torque();
			break;
		default:
			break;
	}
}

float Box3DHingeJoint3D::get_param(PhysicsServer3D::HingeJointParam p_param) const {
	switch (p_param) {
		case PhysicsServer3D::HINGE_JOINT_BIAS:
			return bias;
		case PhysicsServer3D::HINGE_JOINT_LIMIT_UPPER:
			return limit_upper;
		case PhysicsServer3D::HINGE_JOINT_LIMIT_LOWER:
			return limit_lower;
		case PhysicsServer3D::HINGE_JOINT_LIMIT_BIAS:
			return limit_bias;
		case PhysicsServer3D::HINGE_JOINT_LIMIT_SOFTNESS:
			return limit_softness;
		case PhysicsServer3D::HINGE_JOINT_LIMIT_RELAXATION:
			return limit_relaxation;
		case PhysicsServer3D::HINGE_JOINT_MOTOR_TARGET_VELOCITY:
			return motor_target_velocity;
		case PhysicsServer3D::HINGE_JOINT_MOTOR_MAX_IMPULSE:
			return motor_max_impulse;
		default:
			return 0.0f;
	}
}

void Box3DHingeJoint3D::set_flag(PhysicsServer3D::HingeJointFlag p_flag, bool p_enabled) {
	switch (p_flag) {
		case PhysicsServer3D::HINGE_JOINT_FLAG_USE_LIMIT:
			revolute_def.enableLimit = p_enabled;
			if (b3Joint_IsValid(joint_id)) {
				b3RevoluteJoint_EnableLimit(joint_id, p_enabled);
				b3Joint_WakeBodies(joint_id);
			}
			break;
		case PhysicsServer3D::HINGE_JOINT_FLAG_ENABLE_MOTOR:
			revolute_def.enableMotor = p_enabled;
			if (b3Joint_IsValid(joint_id)) {
				b3RevoluteJoint_EnableMotor(joint_id, p_enabled);
				b3Joint_WakeBodies(joint_id);
			}
			break;
		default:
			break;
	}
}

bool Box3DHingeJoint3D::get_flag(PhysicsServer3D::HingeJointFlag p_flag) const {
	switch (p_flag) {
		case PhysicsServer3D::HINGE_JOINT_FLAG_USE_LIMIT:
			return revolute_def.enableLimit;
		case PhysicsServer3D::HINGE_JOINT_FLAG_ENABLE_MOTOR:
			return revolute_def.enableMotor;
		default:
			return false;
	}
}
