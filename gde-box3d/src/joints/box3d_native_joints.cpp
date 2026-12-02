#include "box3d_native_joints.h"
#include "../spaces/box3d_space_3d.h"

Box3DNativeJoint3D::Box3DNativeJoint3D(Box3DBody3D *p_body_a, Box3DBody3D *p_body_b, b3JointType p_native_type) :
		Box3DJoint3D(PhysicsServer3D::JOINT_TYPE_6DOF, p_body_a, p_body_b),
		native_type(p_native_type) {}

bool Box3DNativeJoint3D::create_distance(const Transform3D &p_frame_a, const Transform3D &p_frame_b, const Dictionary &p_options) {
	b3BodyId id_a = b3_nullBodyId;
	b3BodyId id_b = b3_nullBodyId;
	if (!resolve_bodies(id_a, id_b)) {
		return false;
	}

	b3DistanceJointDef def = b3DefaultDistanceJointDef();
	def.base.bodyIdA = id_a;
	def.base.bodyIdB = id_b;
	def.base.localFrameA = to_box3d(p_frame_a);
	def.base.localFrameB = to_box3d(p_frame_b);
	def.base.collideConnected = !disabled_collisions_between_bodies;
	def.base.userData = this;

	if (p_options.has("length")) {
		def.length = (float)p_options["length"];
	}
	if (p_options.has("enable_spring")) {
		def.enableSpring = (bool)p_options["enable_spring"];
	}
	if (p_options.has("hertz")) {
		def.hertz = (float)p_options["hertz"];
	}
	if (p_options.has("damping_ratio")) {
		def.dampingRatio = (float)p_options["damping_ratio"];
	}
	if (p_options.has("lower_spring_force")) {
		def.lowerSpringForce = (float)p_options["lower_spring_force"];
	}
	if (p_options.has("upper_spring_force")) {
		def.upperSpringForce = (float)p_options["upper_spring_force"];
	}
	if (p_options.has("enable_limit")) {
		def.enableLimit = (bool)p_options["enable_limit"];
	}
	if (p_options.has("min_length")) {
		def.minLength = (float)p_options["min_length"];
	}
	if (p_options.has("max_length")) {
		def.maxLength = (float)p_options["max_length"];
	}
	if (p_options.has("enable_motor")) {
		def.enableMotor = (bool)p_options["enable_motor"];
	}
	if (p_options.has("motor_speed")) {
		def.motorSpeed = (float)p_options["motor_speed"];
	}
	if (p_options.has("max_motor_force")) {
		def.maxMotorForce = (float)p_options["max_motor_force"];
	}

	joint_id = b3CreateDistanceJoint(space->get_world_id(), &def);
	apply_constraint_tuning();
	return b3Joint_IsValid(joint_id);
}

bool Box3DNativeJoint3D::create_weld(const Transform3D &p_frame_a, const Transform3D &p_frame_b, const Dictionary &p_options) {
	b3BodyId id_a = b3_nullBodyId;
	b3BodyId id_b = b3_nullBodyId;
	if (!resolve_bodies(id_a, id_b)) {
		return false;
	}

	b3WeldJointDef def = b3DefaultWeldJointDef();
	def.base.bodyIdA = id_a;
	def.base.bodyIdB = id_b;
	def.base.localFrameA = to_box3d(p_frame_a);
	def.base.localFrameB = to_box3d(p_frame_b);
	def.base.collideConnected = !disabled_collisions_between_bodies;
	def.base.userData = this;

	if (p_options.has("linear_hertz")) {
		def.linearHertz = (float)p_options["linear_hertz"];
	}
	if (p_options.has("linear_damping_ratio")) {
		def.linearDampingRatio = (float)p_options["linear_damping_ratio"];
	}
	if (p_options.has("angular_hertz")) {
		def.angularHertz = (float)p_options["angular_hertz"];
	}
	if (p_options.has("angular_damping_ratio")) {
		def.angularDampingRatio = (float)p_options["angular_damping_ratio"];
	}

	joint_id = b3CreateWeldJoint(space->get_world_id(), &def);
	apply_constraint_tuning();
	return b3Joint_IsValid(joint_id);
}

bool Box3DNativeJoint3D::create_motor(const Transform3D &p_frame_a, const Transform3D &p_frame_b, const Dictionary &p_options) {
	b3BodyId id_a = b3_nullBodyId;
	b3BodyId id_b = b3_nullBodyId;
	if (!resolve_bodies(id_a, id_b)) {
		return false;
	}

	b3MotorJointDef def = b3DefaultMotorJointDef();
	def.base.bodyIdA = id_a;
	def.base.bodyIdB = id_b;
	def.base.localFrameA = to_box3d(p_frame_a);
	def.base.localFrameB = to_box3d(p_frame_b);
	def.base.collideConnected = !disabled_collisions_between_bodies;
	def.base.userData = this;

	if (p_options.has("linear_velocity")) {
		def.linearVelocity = to_box3d((Vector3)p_options["linear_velocity"]);
	}
	if (p_options.has("max_velocity_force")) {
		def.maxVelocityForce = (float)p_options["max_velocity_force"];
	}
	if (p_options.has("angular_velocity")) {
		def.angularVelocity = to_box3d((Vector3)p_options["angular_velocity"]);
	}
	if (p_options.has("max_velocity_torque")) {
		def.maxVelocityTorque = (float)p_options["max_velocity_torque"];
	}
	if (p_options.has("linear_hertz")) {
		def.linearHertz = (float)p_options["linear_hertz"];
	}
	if (p_options.has("linear_damping_ratio")) {
		def.linearDampingRatio = (float)p_options["linear_damping_ratio"];
	}
	if (p_options.has("max_spring_force")) {
		def.maxSpringForce = (float)p_options["max_spring_force"];
	}
	if (p_options.has("angular_hertz")) {
		def.angularHertz = (float)p_options["angular_hertz"];
	}
	if (p_options.has("angular_damping_ratio")) {
		def.angularDampingRatio = (float)p_options["angular_damping_ratio"];
	}
	if (p_options.has("max_spring_torque")) {
		def.maxSpringTorque = (float)p_options["max_spring_torque"];
	}

	// Box3D zeroes both limits: a motor asked for a velocity it has no force or torque to reach would just sit there.
	if (b3Dot(def.linearVelocity, def.linearVelocity) > 0.0f && def.maxVelocityForce <= 0.0f && def.maxVelocityTorque <= 0.0f) {
		WARN_PRINT("Box3D: joint_make_motor has no max_velocity_force or max_velocity_torque, so it cannot apply any force or torque. Box3D initializes both to 0; set them in options.");
	}

	joint_id = b3CreateMotorJoint(space->get_world_id(), &def);
	apply_constraint_tuning();
	return b3Joint_IsValid(joint_id);
}

bool Box3DNativeJoint3D::create_wheel(const Transform3D &p_frame_a, const Transform3D &p_frame_b, const Dictionary &p_options) {
	b3BodyId id_a = b3_nullBodyId;
	b3BodyId id_b = b3_nullBodyId;
	if (!resolve_bodies(id_a, id_b)) {
		return false;
	}

	b3WheelJointDef def = b3DefaultWheelJointDef();
	def.base.bodyIdA = id_a;
	def.base.bodyIdB = id_b;
	def.base.localFrameA = to_box3d(p_frame_a);
	def.base.localFrameB = to_box3d(p_frame_b);
	def.base.collideConnected = !disabled_collisions_between_bodies;
	def.base.userData = this;

	if (p_options.has("enable_suspension_spring")) {
		def.enableSuspensionSpring = (bool)p_options["enable_suspension_spring"];
	}
	if (p_options.has("suspension_hertz")) {
		def.suspensionHertz = (float)p_options["suspension_hertz"];
	}
	if (p_options.has("suspension_damping_ratio")) {
		def.suspensionDampingRatio = (float)p_options["suspension_damping_ratio"];
	}
	if (p_options.has("enable_suspension_limit")) {
		def.enableSuspensionLimit = (bool)p_options["enable_suspension_limit"];
	}
	if (p_options.has("lower_suspension_limit")) {
		def.lowerSuspensionLimit = (float)p_options["lower_suspension_limit"];
	}
	if (p_options.has("upper_suspension_limit")) {
		def.upperSuspensionLimit = (float)p_options["upper_suspension_limit"];
	}
	if (p_options.has("enable_spin_motor")) {
		def.enableSpinMotor = (bool)p_options["enable_spin_motor"];
	}
	if (p_options.has("max_spin_torque")) {
		def.maxSpinTorque = (float)p_options["max_spin_torque"];
	}
	if (p_options.has("spin_speed")) {
		def.spinSpeed = (float)p_options["spin_speed"];
	}
	if (p_options.has("enable_steering")) {
		def.enableSteering = (bool)p_options["enable_steering"];
	}
	if (p_options.has("steering_hertz")) {
		def.steeringHertz = (float)p_options["steering_hertz"];
	}
	if (p_options.has("steering_damping_ratio")) {
		def.steeringDampingRatio = (float)p_options["steering_damping_ratio"];
	}
	if (p_options.has("target_steering_angle")) {
		def.targetSteeringAngle = (float)p_options["target_steering_angle"];
	}
	if (p_options.has("max_steering_torque")) {
		def.maxSteeringTorque = (float)p_options["max_steering_torque"];
	}
	if (p_options.has("enable_steering_limit")) {
		def.enableSteeringLimit = (bool)p_options["enable_steering_limit"];
	}
	if (p_options.has("lower_steering_limit")) {
		def.lowerSteeringLimit = (float)p_options["lower_steering_limit"];
	}
	if (p_options.has("upper_steering_limit")) {
		def.upperSteeringLimit = (float)p_options["upper_steering_limit"];
	}

	joint_id = b3CreateWheelJoint(space->get_world_id(), &def);
	apply_constraint_tuning();
	return b3Joint_IsValid(joint_id);
}

bool Box3DNativeJoint3D::create_parallel(const Transform3D &p_frame_a, const Transform3D &p_frame_b, const Dictionary &p_options) {
	b3BodyId id_a = b3_nullBodyId;
	b3BodyId id_b = b3_nullBodyId;
	if (!resolve_bodies(id_a, id_b)) {
		return false;
	}

	b3ParallelJointDef def = b3DefaultParallelJointDef();
	def.base.bodyIdA = id_a;
	def.base.bodyIdB = id_b;
	def.base.localFrameA = to_box3d(p_frame_a);
	def.base.localFrameB = to_box3d(p_frame_b);
	def.base.collideConnected = !disabled_collisions_between_bodies;
	def.base.userData = this;

	if (p_options.has("hertz")) {
		def.hertz = (float)p_options["hertz"];
	}
	if (p_options.has("damping_ratio")) {
		def.dampingRatio = (float)p_options["damping_ratio"];
	}
	if (p_options.has("max_torque")) {
		def.maxTorque = (float)p_options["max_torque"];
	}

	joint_id = b3CreateParallelJoint(space->get_world_id(), &def);
	apply_constraint_tuning();
	return b3Joint_IsValid(joint_id);
}

bool Box3DNativeJoint3D::create_motion_lock(const Transform3D &p_frame_a, const Transform3D &p_frame_b, const Dictionary &p_options) {
	b3BodyId id_a = b3_nullBodyId;
	b3BodyId id_b = b3_nullBodyId;
	if (!resolve_bodies(id_a, id_b)) {
		return false;
	}

	b3MotionLockJointDef def = b3DefaultMotionLockJointDef();
	def.base.bodyIdA = id_a;
	def.base.bodyIdB = id_b;
	def.base.localFrameA = to_box3d(p_frame_a);
	def.base.localFrameB = to_box3d(p_frame_b);
	def.base.collideConnected = !disabled_collisions_between_bodies;
	def.base.userData = this;

	if (p_options.has("lock_linear_x")) {
		def.lockLinearX = (bool)p_options["lock_linear_x"];
	}
	if (p_options.has("lock_linear_y")) {
		def.lockLinearY = (bool)p_options["lock_linear_y"];
	}
	if (p_options.has("lock_linear_z")) {
		def.lockLinearZ = (bool)p_options["lock_linear_z"];
	}
	if (p_options.has("lock_angular_xy")) {
		def.lockAngularXY = (bool)p_options["lock_angular_xy"];
	}

	joint_id = b3CreateMotionLockJoint(space->get_world_id(), &def);
	apply_constraint_tuning();
	return b3Joint_IsValid(joint_id);
}

bool Box3DNativeJoint3D::create_mover(const Transform3D &p_frame_a, const Transform3D &p_frame_b, const Dictionary &p_options) {
	b3BodyId id_a = b3_nullBodyId;
	b3BodyId id_b = b3_nullBodyId;
	if (!resolve_bodies(id_a, id_b)) {
		return false;
	}

	b3MoverJointDef def = b3DefaultMoverJointDef();
	def.base.bodyIdA = id_a;
	def.base.bodyIdB = id_b;
	def.base.localFrameA = to_box3d(p_frame_a);
	def.base.localFrameB = to_box3d(p_frame_b);
	def.base.collideConnected = !disabled_collisions_between_bodies;
	def.base.userData = this;

	if (p_options.has("linear_velocity")) {
		def.linearVelocity = to_box3d((Vector3)p_options["linear_velocity"]);
	}
	if (p_options.has("max_force")) {
		def.maxForce = (float)p_options["max_force"];
	}

	// Box3D zeroes the limit: a mover asked for a velocity it has no force to reach would just sit there.
	if (b3Dot(def.linearVelocity, def.linearVelocity) > 0.0f && def.maxForce <= 0.0f) {
		WARN_PRINT("Box3D: joint_make_mover has no max_force, so it cannot apply any force. Box3D initializes it to 0; set it in options.");
	}

	joint_id = b3CreateMoverJoint(space->get_world_id(), &def);
	apply_constraint_tuning();
	return b3Joint_IsValid(joint_id);
}

bool Box3DNativeJoint3D::create_pogo(const Transform3D &p_frame_a, const Transform3D &p_frame_b, const Dictionary &p_options) {
	b3BodyId id_a = b3_nullBodyId;
	b3BodyId id_b = b3_nullBodyId;
	if (!resolve_bodies(id_a, id_b)) {
		return false;
	}

	b3PogoJointDef def = b3DefaultPogoJointDef();
	def.base.bodyIdA = id_a;
	def.base.bodyIdB = id_b;
	def.base.localFrameA = to_box3d(p_frame_a);
	def.base.localFrameB = to_box3d(p_frame_b);
	def.base.collideConnected = !disabled_collisions_between_bodies;
	def.base.userData = this;

	if (p_options.has("normal")) {
		def.normal = to_box3d_normalized((Vector3)p_options["normal"]);
	}
	if (p_options.has("hertz")) {
		def.hertz = (float)p_options["hertz"];
	}
	if (p_options.has("damping_ratio")) {
		def.dampingRatio = (float)p_options["damping_ratio"];
	}
	if (p_options.has("rest_length")) {
		def.restLength = (float)p_options["rest_length"];
	}
	if (p_options.has("max_tension_force")) {
		def.maxTensionForce = (float)p_options["max_tension_force"];
	}
	if (p_options.has("max_compression_force")) {
		def.maxCompressionForce = (float)p_options["max_compression_force"];
	}
	// State carried over from the pogo joint this one replaces, so a pogo recreated every frame keeps its spring motion.
	if (p_options.has("impulse")) {
		def.impulse = (float)p_options["impulse"];
	}
	if (p_options.has("velocity")) {
		def.velocity = (float)p_options["velocity"];
	}

	// Box3D zeroes the spring: without stiffness or a force limit the pogo can neither push nor pull.
	if (def.hertz <= 0.0f && def.maxCompressionForce <= 0.0f && def.maxTensionForce <= 0.0f) {
		WARN_PRINT("Box3D: joint_make_pogo has no spring: Box3D initializes hertz and both force limits to 0. Set hertz, damping_ratio, rest_length and the force limits in options.");
	}

	joint_id = b3CreatePogoJoint(space->get_world_id(), &def);
	apply_constraint_tuning();
	return b3Joint_IsValid(joint_id);
}

bool Box3DNativeJoint3D::create_tire(const Transform3D &p_frame_a, const Transform3D &p_frame_b, const Dictionary &p_options) {
	b3BodyId id_a = b3_nullBodyId;
	b3BodyId id_b = b3_nullBodyId;
	if (!resolve_bodies(id_a, id_b)) {
		return false;
	}

	b3TireJointDef def = b3DefaultTireJointDef();
	def.base.bodyIdA = id_a;
	def.base.bodyIdB = id_b;
	def.base.localFrameA = to_box3d(p_frame_a);
	def.base.localFrameB = to_box3d(p_frame_b);
	def.base.collideConnected = !disabled_collisions_between_bodies;
	def.base.userData = this;

	if (p_options.has("normal")) {
		def.normal = to_box3d_normalized((Vector3)p_options["normal"]);
	}
	if (p_options.has("radius")) {
		def.radius = (float)p_options["radius"];
	}
	if (p_options.has("half_width")) {
		def.halfWidth = (float)p_options["half_width"];
	}
	if (p_options.has("max_suspension_length")) {
		def.maxSuspensionLength = (float)p_options["max_suspension_length"];
	}
	if (p_options.has("rest_length")) {
		def.restLength = (float)p_options["rest_length"];
	}
	if (p_options.has("suspension_hertz")) {
		def.suspensionHertz = (float)p_options["suspension_hertz"];
	}
	if (p_options.has("suspension_damping_ratio")) {
		def.suspensionDampingRatio = (float)p_options["suspension_damping_ratio"];
	}
	if (p_options.has("bump_damping_ratio")) {
		def.bumpDampingRatio = (float)p_options["bump_damping_ratio"];
	}
	if (p_options.has("max_suspension_force")) {
		def.maxSuspensionForce = (float)p_options["max_suspension_force"];
	}
	if (p_options.has("lateral_friction")) {
		def.lateralFriction = (float)p_options["lateral_friction"];
	}
	if (p_options.has("rolling_friction")) {
		def.rollingFriction = (float)p_options["rolling_friction"];
	}
	if (p_options.has("rolling_resistance")) {
		def.rollingResistance = (float)p_options["rolling_resistance"];
	}
	if (p_options.has("brake_force")) {
		def.brakeForce = (float)p_options["brake_force"];
	}
	if (p_options.has("bump_stop_hertz")) {
		def.bumpStopHertz = (float)p_options["bump_stop_hertz"];
	}
	if (p_options.has("bump_stop_damping_ratio")) {
		def.bumpStopDampingRatio = (float)p_options["bump_stop_damping_ratio"];
	}
	if (p_options.has("tire_force_height")) {
		def.tireForceHeight = (float)p_options["tire_force_height"];
	}
	// State carried over from the tire joint this one replaces, so the wheel does not drop when the ground body changes.
	if (p_options.has("suspension_impulse")) {
		def.suspensionImpulse = (float)p_options["suspension_impulse"];
	}
	if (p_options.has("stop_impulse")) {
		def.stopImpulse = (float)p_options["stop_impulse"];
	}
	if (p_options.has("lateral_impulse")) {
		def.lateralImpulse = (float)p_options["lateral_impulse"];
	}
	if (p_options.has("rolling_impulse")) {
		def.rollingImpulse = (float)p_options["rolling_impulse"];
	}

	joint_id = b3CreateTireJoint(space->get_world_id(), &def);
	apply_constraint_tuning();
	return b3Joint_IsValid(joint_id);
}
