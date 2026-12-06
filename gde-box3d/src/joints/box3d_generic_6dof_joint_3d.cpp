#include "box3d_generic_6dof_joint_3d.h"
#include "../spaces/box3d_space_3d.h"

#include <cfloat>

Box3DGeneric6DOFJoint3D::Box3DGeneric6DOFJoint3D(Box3DBody3D *p_body_a, const Transform3D &p_local_ref_a, Box3DBody3D *p_body_b, const Transform3D &p_local_ref_b) :
		Box3DJoint3D(PhysicsServer3D::JOINT_TYPE_6DOF, p_body_a, p_body_b),
		local_ref_a(p_local_ref_a),
		local_ref_b(p_local_ref_b) {
	for (int axis = 0; axis < 3; axis++) {
		params[axis][PhysicsServer3D::G6DOF_JOINT_LINEAR_LOWER_LIMIT] = 0.0f;
		params[axis][PhysicsServer3D::G6DOF_JOINT_LINEAR_UPPER_LIMIT] = 0.0f;
		params[axis][PhysicsServer3D::G6DOF_JOINT_LINEAR_LIMIT_SOFTNESS] = 0.7f;
		params[axis][PhysicsServer3D::G6DOF_JOINT_LINEAR_RESTITUTION] = 0.5f;
		params[axis][PhysicsServer3D::G6DOF_JOINT_LINEAR_DAMPING] = 1.0f;
		params[axis][PhysicsServer3D::G6DOF_JOINT_LINEAR_MOTOR_TARGET_VELOCITY] = 0.0f;
		params[axis][PhysicsServer3D::G6DOF_JOINT_LINEAR_MOTOR_FORCE_LIMIT] = 0.0f;
		params[axis][PhysicsServer3D::G6DOF_JOINT_LINEAR_SPRING_STIFFNESS] = 0.01f;
		params[axis][PhysicsServer3D::G6DOF_JOINT_LINEAR_SPRING_DAMPING] = 0.01f;
		params[axis][PhysicsServer3D::G6DOF_JOINT_LINEAR_SPRING_EQUILIBRIUM_POINT] = 0.0f;
		params[axis][PhysicsServer3D::G6DOF_JOINT_ANGULAR_LOWER_LIMIT] = 0.0f;
		params[axis][PhysicsServer3D::G6DOF_JOINT_ANGULAR_UPPER_LIMIT] = 0.0f;
		params[axis][PhysicsServer3D::G6DOF_JOINT_ANGULAR_LIMIT_SOFTNESS] = 0.5f;
		params[axis][PhysicsServer3D::G6DOF_JOINT_ANGULAR_DAMPING] = 1.0f;
		params[axis][PhysicsServer3D::G6DOF_JOINT_ANGULAR_RESTITUTION] = 0.0f;
		params[axis][PhysicsServer3D::G6DOF_JOINT_ANGULAR_FORCE_LIMIT] = 0.0f;
		params[axis][PhysicsServer3D::G6DOF_JOINT_ANGULAR_ERP] = 0.5f;
		params[axis][PhysicsServer3D::G6DOF_JOINT_ANGULAR_MOTOR_TARGET_VELOCITY] = 0.0f;
		params[axis][PhysicsServer3D::G6DOF_JOINT_ANGULAR_MOTOR_FORCE_LIMIT] = 300.0f;
		params[axis][PhysicsServer3D::G6DOF_JOINT_ANGULAR_SPRING_STIFFNESS] = 0.0f;
		params[axis][PhysicsServer3D::G6DOF_JOINT_ANGULAR_SPRING_DAMPING] = 0.0f;
		params[axis][PhysicsServer3D::G6DOF_JOINT_ANGULAR_SPRING_EQUILIBRIUM_POINT] = 0.0f;
		params[axis][PhysicsServer3D::G6DOF_JOINT_LINEAR_DRIVE_FORCE_LIMIT] = FLT_MAX;
		params[axis][PhysicsServer3D::G6DOF_JOINT_ANGULAR_DRIVE_TORQUE_LIMIT] = FLT_MAX;

		// Godot Generic6DOFJoint3D defaults: linear & angular limits enabled at [0, 0] (fully locked).
		flags[axis][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_LINEAR_LIMIT] = true;
		flags[axis][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_LIMIT] = true;
		flags[axis][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_SPRING] = false;
		flags[axis][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_LINEAR_SPRING] = false;
		flags[axis][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_MOTOR] = false;
		flags[axis][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_LINEAR_MOTOR] = false;
	}

	rebuild();
}

bool Box3DGeneric6DOFJoint3D::is_linear_locked(int p_axis) const {
	if (!flags[p_axis][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_LINEAR_LIMIT]) {
		return false;
	}
	float lo = params[p_axis][PhysicsServer3D::G6DOF_JOINT_LINEAR_LOWER_LIMIT];
	float hi = params[p_axis][PhysicsServer3D::G6DOF_JOINT_LINEAR_UPPER_LIMIT];
	return Math::is_equal_approx(lo, hi);
}

bool Box3DGeneric6DOFJoint3D::is_angular_locked(int p_axis) const {
	if (!flags[p_axis][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_LIMIT]) {
		return false;
	}
	float lo = params[p_axis][PhysicsServer3D::G6DOF_JOINT_ANGULAR_LOWER_LIMIT];
	float hi = params[p_axis][PhysicsServer3D::G6DOF_JOINT_ANGULAR_UPPER_LIMIT];
	return Math::is_equal_approx(lo, hi);
}

float Box3DGeneric6DOFJoint3D::compute_effective_mass() const {
	float ma = (body_a && body_a->is_dynamic()) ? body_a->get_mass() : 0.0f;
	float mb = (body_b && body_b->is_dynamic()) ? body_b->get_mass() : 0.0f;
	if (ma > 0.0f && mb > 0.0f) {
		return (ma * mb) / (ma + mb);
	}
	if (ma > 0.0f) {
		return ma;
	}
	if (mb > 0.0f) {
		return mb;
	}
	return 1.0f;
}

static float stiffness_to_hertz(float p_stiffness, float p_mass) {
	if (p_stiffness <= 0.0f || p_mass <= 0.0f) {
		return 0.0f;
	}
	return Math::sqrt(p_stiffness / p_mass) / (2.0f * B3_PI);
}

static b3Quat axis_to_local_z(int p_axis) {
	if (p_axis == 0) {
		return b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.5f * B3_PI);
	} else if (p_axis == 1) {
		return b3MakeQuatFromAxisAngle(b3Vec3_axisX, -0.5f * B3_PI);
	}
	return b3Quat_identity;
}

static b3Quat axis_to_local_x(int p_axis) {
	if (p_axis == 1) {
		return b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.5f * B3_PI);
	} else if (p_axis == 2) {
		return b3MakeQuatFromAxisAngle(b3Vec3_axisY, -0.5f * B3_PI);
	}
	return b3Quat_identity;
}

void Box3DGeneric6DOFJoint3D::rebuild() {
	destroy_joint();

	b3BodyId id_a = b3_nullBodyId;
	b3BodyId id_b = b3_nullBodyId;
	if (!resolve_bodies(id_a, id_b)) {
		return;
	}

	int lin_free_count = 0;
	int lin_free_axis = -1;
	int ang_free_count = 0;
	int ang_free_axis = -1;

	bool any_lin_spring = false;
	bool any_ang_spring = false;
	bool any_lin_motor = false;
	bool any_ang_motor = false;

	for (int axis = 0; axis < 3; axis++) {
		if (!is_linear_locked(axis)) {
			lin_free_count++;
			lin_free_axis = axis;
		}
		if (!is_angular_locked(axis)) {
			ang_free_count++;
			ang_free_axis = axis;
		}
		any_lin_spring |= flags[axis][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_LINEAR_SPRING];
		any_ang_spring |= flags[axis][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_SPRING];
		any_lin_motor |= flags[axis][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_LINEAR_MOTOR];
		any_ang_motor |= flags[axis][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_MOTOR];
	}

	b3Transform frame_a = to_box3d(local_ref_a);
	b3Transform frame_b = to_box3d(local_ref_b);
	float eff_mass = compute_effective_mass();

	// Case 1: Fully locked (or soft weld) -> b3WeldJoint
	if (lin_free_count == 0 && ang_free_count == 0) {
		b3WeldJointDef def = b3DefaultWeldJointDef();
		def.base.bodyIdA = id_a;
		def.base.bodyIdB = id_b;
		def.base.localFrameA = frame_a;
		def.base.localFrameB = frame_b;
		def.base.collideConnected = !disabled_collisions_between_bodies;
		def.base.userData = this;

		if (any_lin_spring) {
			float avg_k = (params[0][PhysicsServer3D::G6DOF_JOINT_LINEAR_SPRING_STIFFNESS] +
								  params[1][PhysicsServer3D::G6DOF_JOINT_LINEAR_SPRING_STIFFNESS] +
								  params[2][PhysicsServer3D::G6DOF_JOINT_LINEAR_SPRING_STIFFNESS]) /
					3.0f;
			def.linearHertz = stiffness_to_hertz(avg_k, eff_mass);
			def.linearDampingRatio = Math::max(params[0][PhysicsServer3D::G6DOF_JOINT_LINEAR_SPRING_DAMPING], 0.0f);
		}
		if (any_ang_spring) {
			float avg_k = (params[0][PhysicsServer3D::G6DOF_JOINT_ANGULAR_SPRING_STIFFNESS] +
								  params[1][PhysicsServer3D::G6DOF_JOINT_ANGULAR_SPRING_STIFFNESS] +
								  params[2][PhysicsServer3D::G6DOF_JOINT_ANGULAR_SPRING_STIFFNESS]) /
					3.0f;
			def.angularHertz = stiffness_to_hertz(avg_k, eff_mass);
			def.angularDampingRatio = Math::max(params[0][PhysicsServer3D::G6DOF_JOINT_ANGULAR_SPRING_DAMPING], 0.0f);
		}

		joint_id = b3CreateWeldJoint(space->get_world_id(), &def);
		apply_constraint_tuning();
		return;
	}

	// Case 2: 3 linear locked + 1 angular free -> b3RevoluteJoint
	if (lin_free_count == 0 && ang_free_count == 1) {
		b3Quat rot = axis_to_local_z(ang_free_axis);
		frame_a.q = b3MulQuat(frame_a.q, rot);
		frame_b.q = b3MulQuat(frame_b.q, rot);

		b3RevoluteJointDef def = b3DefaultRevoluteJointDef();
		def.base.bodyIdA = id_a;
		def.base.bodyIdB = id_b;
		def.base.localFrameA = frame_a;
		def.base.localFrameB = frame_b;
		def.base.collideConnected = !disabled_collisions_between_bodies;
		def.base.userData = this;

		if (flags[ang_free_axis][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_LIMIT]) {
			float lo = params[ang_free_axis][PhysicsServer3D::G6DOF_JOINT_ANGULAR_LOWER_LIMIT];
			float hi = params[ang_free_axis][PhysicsServer3D::G6DOF_JOINT_ANGULAR_UPPER_LIMIT];
			if (lo <= hi) {
				def.enableLimit = true;
				def.lowerAngle = Math::clamp(lo, -0.99f * B3_PI, 0.99f * B3_PI);
				def.upperAngle = Math::clamp(hi, -0.99f * B3_PI, 0.99f * B3_PI);
			}
		}
		if (flags[ang_free_axis][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_MOTOR]) {
			def.enableMotor = true;
			def.motorSpeed = params[ang_free_axis][PhysicsServer3D::G6DOF_JOINT_ANGULAR_MOTOR_TARGET_VELOCITY];
			def.maxMotorTorque = Math::max(params[ang_free_axis][PhysicsServer3D::G6DOF_JOINT_ANGULAR_MOTOR_FORCE_LIMIT], 0.0f);
		}
		if (flags[ang_free_axis][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_SPRING]) {
			def.enableSpring = true;
			def.hertz = stiffness_to_hertz(params[ang_free_axis][PhysicsServer3D::G6DOF_JOINT_ANGULAR_SPRING_STIFFNESS], eff_mass);
			def.dampingRatio = Math::max(params[ang_free_axis][PhysicsServer3D::G6DOF_JOINT_ANGULAR_SPRING_DAMPING], 0.0f);
			def.targetAngle = params[ang_free_axis][PhysicsServer3D::G6DOF_JOINT_ANGULAR_SPRING_EQUILIBRIUM_POINT];
			def.maxSpringTorque = Math::max(params[ang_free_axis][PhysicsServer3D::G6DOF_JOINT_ANGULAR_DRIVE_TORQUE_LIMIT], 0.0f);
		}

		joint_id = b3CreateRevoluteJoint(space->get_world_id(), &def);
		apply_constraint_tuning();
		return;
	}

	// Case 3: 3 linear locked + 2 or 3 angular free -> b3SphericalJoint (supports angular_target_rotation!)
	if (lin_free_count == 0 && ang_free_count >= 2) {
		b3SphericalJointDef def = b3DefaultSphericalJointDef();
		def.base.bodyIdA = id_a;
		def.base.bodyIdB = id_b;
		def.base.localFrameA = frame_a;
		def.base.localFrameB = frame_b;
		def.base.collideConnected = !disabled_collisions_between_bodies;
		def.base.userData = this;

		// Cone limit from X/Y angular span, twist limit from Z angular limits.
		if (flags[0][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_LIMIT] || flags[1][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_LIMIT]) {
			float sx = Math::max(Math::abs(params[0][PhysicsServer3D::G6DOF_JOINT_ANGULAR_LOWER_LIMIT]), Math::abs(params[0][PhysicsServer3D::G6DOF_JOINT_ANGULAR_UPPER_LIMIT]));
			float sy = Math::max(Math::abs(params[1][PhysicsServer3D::G6DOF_JOINT_ANGULAR_LOWER_LIMIT]), Math::abs(params[1][PhysicsServer3D::G6DOF_JOINT_ANGULAR_UPPER_LIMIT]));
			float cone = Math::max(sx, sy);
			if (cone >= 0.0f && cone <= B3_PI) {
				def.enableConeLimit = true;
				def.coneAngle = cone;
			}
		}
		if (flags[2][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_LIMIT]) {
			float lo = params[2][PhysicsServer3D::G6DOF_JOINT_ANGULAR_LOWER_LIMIT];
			float hi = params[2][PhysicsServer3D::G6DOF_JOINT_ANGULAR_UPPER_LIMIT];
			if (lo <= hi) {
				def.enableTwistLimit = true;
				def.lowerTwistAngle = Math::clamp(lo, -0.99f * B3_PI, 0.99f * B3_PI);
				def.upperTwistAngle = Math::clamp(hi, -0.99f * B3_PI, 0.99f * B3_PI);
			}
		}

		if (any_ang_spring) {
			float k = Math::max(params[0][PhysicsServer3D::G6DOF_JOINT_ANGULAR_SPRING_STIFFNESS],
					Math::max(params[1][PhysicsServer3D::G6DOF_JOINT_ANGULAR_SPRING_STIFFNESS],
							params[2][PhysicsServer3D::G6DOF_JOINT_ANGULAR_SPRING_STIFFNESS]));
			float d = Math::max(params[0][PhysicsServer3D::G6DOF_JOINT_ANGULAR_SPRING_DAMPING],
					Math::max(params[1][PhysicsServer3D::G6DOF_JOINT_ANGULAR_SPRING_DAMPING],
							params[2][PhysicsServer3D::G6DOF_JOINT_ANGULAR_SPRING_DAMPING]));
			def.enableSpring = true;
			def.hertz = stiffness_to_hertz(k, eff_mass);
			def.dampingRatio = Math::max(d, 0.0f);
			def.targetRotation = to_box3d(angular_target_rotation);
		}

		if (any_ang_motor) {
			def.enableMotor = true;
			def.motorVelocity = b3Vec3{
				flags[0][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_MOTOR] ? params[0][PhysicsServer3D::G6DOF_JOINT_ANGULAR_MOTOR_TARGET_VELOCITY] : 0.0f,
				flags[1][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_MOTOR] ? params[1][PhysicsServer3D::G6DOF_JOINT_ANGULAR_MOTOR_TARGET_VELOCITY] : 0.0f,
				flags[2][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_MOTOR] ? params[2][PhysicsServer3D::G6DOF_JOINT_ANGULAR_MOTOR_TARGET_VELOCITY] : 0.0f,
			};
			def.maxMotorTorque = Math::max(params[0][PhysicsServer3D::G6DOF_JOINT_ANGULAR_MOTOR_FORCE_LIMIT],
					Math::max(params[1][PhysicsServer3D::G6DOF_JOINT_ANGULAR_MOTOR_FORCE_LIMIT],
							params[2][PhysicsServer3D::G6DOF_JOINT_ANGULAR_MOTOR_FORCE_LIMIT]));
		}

		joint_id = b3CreateSphericalJoint(space->get_world_id(), &def);
		apply_constraint_tuning();
		return;
	}

	// Case 4: 1 linear free + 3 angular locked -> b3PrismaticJoint
	if (lin_free_count == 1 && ang_free_count == 0) {
		b3Quat rot = axis_to_local_x(lin_free_axis);
		frame_a.q = b3MulQuat(frame_a.q, rot);
		frame_b.q = b3MulQuat(frame_b.q, rot);

		b3PrismaticJointDef def = b3DefaultPrismaticJointDef();
		def.base.bodyIdA = id_a;
		def.base.bodyIdB = id_b;
		def.base.localFrameA = frame_a;
		def.base.localFrameB = frame_b;
		def.base.collideConnected = !disabled_collisions_between_bodies;
		def.base.userData = this;

		if (flags[lin_free_axis][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_LINEAR_LIMIT]) {
			float lo = params[lin_free_axis][PhysicsServer3D::G6DOF_JOINT_LINEAR_LOWER_LIMIT];
			float hi = params[lin_free_axis][PhysicsServer3D::G6DOF_JOINT_LINEAR_UPPER_LIMIT];
			if (lo <= hi) {
				def.enableLimit = true;
				def.lowerTranslation = lo;
				def.upperTranslation = hi;
			}
		}
		if (flags[lin_free_axis][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_LINEAR_MOTOR]) {
			def.enableMotor = true;
			def.motorSpeed = params[lin_free_axis][PhysicsServer3D::G6DOF_JOINT_LINEAR_MOTOR_TARGET_VELOCITY];
			def.maxMotorForce = Math::max(params[lin_free_axis][PhysicsServer3D::G6DOF_JOINT_LINEAR_MOTOR_FORCE_LIMIT], 0.0f);
		}
		if (flags[lin_free_axis][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_LINEAR_SPRING]) {
			def.enableSpring = true;
			def.hertz = stiffness_to_hertz(params[lin_free_axis][PhysicsServer3D::G6DOF_JOINT_LINEAR_SPRING_STIFFNESS], eff_mass);
			def.dampingRatio = Math::max(params[lin_free_axis][PhysicsServer3D::G6DOF_JOINT_LINEAR_SPRING_DAMPING], 0.0f);
			def.targetTranslation = params[lin_free_axis][PhysicsServer3D::G6DOF_JOINT_LINEAR_SPRING_EQUILIBRIUM_POINT];
		}

		joint_id = b3CreatePrismaticJoint(space->get_world_id(), &def);
		apply_constraint_tuning();
		return;
	}

	// Case 5: Planar/line motion lock (no springs/motors, 1-2 linear axes locked and angular locked or planar Z)
	if (!any_lin_spring && !any_ang_spring && !any_lin_motor && !any_ang_motor && (ang_free_count == 0 || ang_free_count == 1)) {
		b3MotionLockJointDef def = b3DefaultMotionLockJointDef();
		def.base.bodyIdA = id_a;
		def.base.bodyIdB = id_b;
		def.base.localFrameA = frame_a;
		def.base.localFrameB = frame_b;
		def.base.collideConnected = !disabled_collisions_between_bodies;
		def.base.userData = this;

		def.lockLinearX = is_linear_locked(0);
		def.lockLinearY = is_linear_locked(1);
		def.lockLinearZ = is_linear_locked(2);
		def.lockAngularXY = (ang_free_count == 1 && ang_free_axis == 2);

		joint_id = b3CreateMotionLockJoint(space->get_world_id(), &def);
		apply_constraint_tuning();
		return;
	}

	// Case 6: General 6DOF motor/spring drive -> b3MotorJoint
	b3MotorJointDef def = b3DefaultMotorJointDef();
	def.base.bodyIdA = id_a;
	def.base.bodyIdB = id_b;
	def.base.localFrameA = frame_a;
	def.base.localFrameB = frame_b;
	def.base.collideConnected = !disabled_collisions_between_bodies;
	def.base.userData = this;

	if (any_lin_motor) {
		def.linearVelocity = b3Vec3{
			flags[0][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_LINEAR_MOTOR] ? params[0][PhysicsServer3D::G6DOF_JOINT_LINEAR_MOTOR_TARGET_VELOCITY] : 0.0f,
			flags[1][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_LINEAR_MOTOR] ? params[1][PhysicsServer3D::G6DOF_JOINT_LINEAR_MOTOR_TARGET_VELOCITY] : 0.0f,
			flags[2][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_LINEAR_MOTOR] ? params[2][PhysicsServer3D::G6DOF_JOINT_LINEAR_MOTOR_TARGET_VELOCITY] : 0.0f,
		};
		def.maxVelocityForce = Math::max(params[0][PhysicsServer3D::G6DOF_JOINT_LINEAR_MOTOR_FORCE_LIMIT],
				Math::max(params[1][PhysicsServer3D::G6DOF_JOINT_LINEAR_MOTOR_FORCE_LIMIT],
						params[2][PhysicsServer3D::G6DOF_JOINT_LINEAR_MOTOR_FORCE_LIMIT]));
	}
	if (any_ang_motor) {
		def.angularVelocity = b3Vec3{
			flags[0][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_MOTOR] ? params[0][PhysicsServer3D::G6DOF_JOINT_ANGULAR_MOTOR_TARGET_VELOCITY] : 0.0f,
			flags[1][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_MOTOR] ? params[1][PhysicsServer3D::G6DOF_JOINT_ANGULAR_MOTOR_TARGET_VELOCITY] : 0.0f,
			flags[2][PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_MOTOR] ? params[2][PhysicsServer3D::G6DOF_JOINT_ANGULAR_MOTOR_TARGET_VELOCITY] : 0.0f,
		};
		def.maxVelocityTorque = Math::max(params[0][PhysicsServer3D::G6DOF_JOINT_ANGULAR_MOTOR_FORCE_LIMIT],
				Math::max(params[1][PhysicsServer3D::G6DOF_JOINT_ANGULAR_MOTOR_FORCE_LIMIT],
						params[2][PhysicsServer3D::G6DOF_JOINT_ANGULAR_MOTOR_FORCE_LIMIT]));
	}
	if (any_lin_spring) {
		float k = Math::max(params[0][PhysicsServer3D::G6DOF_JOINT_LINEAR_SPRING_STIFFNESS],
				Math::max(params[1][PhysicsServer3D::G6DOF_JOINT_LINEAR_SPRING_STIFFNESS],
						params[2][PhysicsServer3D::G6DOF_JOINT_LINEAR_SPRING_STIFFNESS]));
		def.linearHertz = stiffness_to_hertz(k, eff_mass);
		def.linearDampingRatio = Math::max(params[0][PhysicsServer3D::G6DOF_JOINT_LINEAR_SPRING_DAMPING], 0.0f);
		def.maxSpringForce = Math::max(params[0][PhysicsServer3D::G6DOF_JOINT_LINEAR_DRIVE_FORCE_LIMIT], 0.0f);
	}
	if (any_ang_spring) {
		float k = Math::max(params[0][PhysicsServer3D::G6DOF_JOINT_ANGULAR_SPRING_STIFFNESS],
				Math::max(params[1][PhysicsServer3D::G6DOF_JOINT_ANGULAR_SPRING_STIFFNESS],
						params[2][PhysicsServer3D::G6DOF_JOINT_ANGULAR_SPRING_STIFFNESS]));
		def.angularHertz = stiffness_to_hertz(k, eff_mass);
		def.angularDampingRatio = Math::max(params[0][PhysicsServer3D::G6DOF_JOINT_ANGULAR_SPRING_DAMPING], 0.0f);
		def.maxSpringTorque = Math::max(params[0][PhysicsServer3D::G6DOF_JOINT_ANGULAR_DRIVE_TORQUE_LIMIT], 0.0f);
	}

	joint_id = b3CreateMotorJoint(space->get_world_id(), &def);
	apply_constraint_tuning();
}

void Box3DGeneric6DOFJoint3D::set_param(Vector3::Axis p_axis, PhysicsServer3D::G6DOFJointAxisParam p_param, float p_value) {
	ERR_FAIL_INDEX((int)p_axis, 3);
	ERR_FAIL_INDEX((int)p_param, (int)PhysicsServer3D::G6DOF_JOINT_MAX);
	params[p_axis][p_param] = p_value;
	rebuild();
}

float Box3DGeneric6DOFJoint3D::get_param(Vector3::Axis p_axis, PhysicsServer3D::G6DOFJointAxisParam p_param) const {
	ERR_FAIL_INDEX_V((int)p_axis, 3, 0.0f);
	ERR_FAIL_INDEX_V((int)p_param, (int)PhysicsServer3D::G6DOF_JOINT_MAX, 0.0f);
	return params[p_axis][p_param];
}

void Box3DGeneric6DOFJoint3D::set_flag(Vector3::Axis p_axis, PhysicsServer3D::G6DOFJointAxisFlag p_flag, bool p_enable) {
	ERR_FAIL_INDEX((int)p_axis, 3);
	ERR_FAIL_INDEX((int)p_flag, (int)PhysicsServer3D::G6DOF_JOINT_FLAG_MAX);
	flags[p_axis][p_flag] = p_enable;
	rebuild();
}

bool Box3DGeneric6DOFJoint3D::get_flag(Vector3::Axis p_axis, PhysicsServer3D::G6DOFJointAxisFlag p_flag) const {
	ERR_FAIL_INDEX_V((int)p_axis, 3, false);
	ERR_FAIL_INDEX_V((int)p_flag, (int)PhysicsServer3D::G6DOF_JOINT_FLAG_MAX, false);
	return flags[p_axis][p_flag];
}

void Box3DGeneric6DOFJoint3D::set_angular_target_rotation(const Quaternion &p_target_rotation) {
	angular_target_rotation = p_target_rotation.normalized();
	if (b3Joint_IsValid(joint_id) && b3Joint_GetType(joint_id) == b3_sphericalJoint) {
		b3SphericalJoint_SetTargetRotation(joint_id, to_box3d(angular_target_rotation));
		b3Joint_WakeBodies(joint_id);
	}
}
