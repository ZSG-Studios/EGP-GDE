#include "box3d_native_convert.h"

namespace b3n_gd {

namespace {

static float jf(const Dictionary &d, const char *k, float def_val) {
	return d.has(k) ? static_cast<float>(d[k]) : def_val;
}
static int64_t ji64(const Dictionary &d, const char *k, int64_t def_val) {
	return d.has(k) ? static_cast<int64_t>(d[k]) : def_val;
}
static bool jb(const Dictionary &d, const char *k, bool def_val) {
	return d.has(k) ? static_cast<bool>(d[k]) : def_val;
}
static b3Vec3 jv3(const Dictionary &d, const char *k, b3Vec3 def_val) {
	return d.has(k) ? to_box3d(static_cast<Vector3>(d[k])) : def_val;
}
static b3Quat jq(const Dictionary &d, const char *k, b3Quat def_val) {
	return d.has(k) ? to_box3d(static_cast<Quaternion>(d[k])) : def_val;
}
static b3Transform jxf(const Dictionary &d, const char *k, b3Transform def_val) {
	return d.has(k) ? to_box3d(static_cast<Transform3D>(d[k])) : def_val;
}

} // namespace

Dictionary joint_base_to_dict(const b3JointDef &b) {
	Dictionary d;
	d["user_data"] = static_cast<int64_t>(reinterpret_cast<uintptr_t>(b.userData));
	d["body_id_a"] = b3n::pack_body_id(b.bodyIdA);
	d["body_id_b"] = b3n::pack_body_id(b.bodyIdB);
	d["local_frame_a"] = to_godot(b.localFrameA);
	d["local_frame_b"] = to_godot(b.localFrameB);
	d["force_threshold"] = b.forceThreshold;
	d["torque_threshold"] = b.torqueThreshold;
	d["constraint_hertz"] = b.constraintHertz;
	d["constraint_damping_ratio"] = b.constraintDampingRatio;
	d["draw_scale"] = b.drawScale;
	d["collide_connected"] = b.collideConnected;
	return d;
}

void dict_apply_joint_base(const Dictionary &d, b3JointDef &b) {
	if (d.is_empty()) return;
	if (d.has("user_data")) b.userData = reinterpret_cast<void *>(static_cast<uintptr_t>(ji64(d, "user_data", 0)));
	if (d.has("body_id_a")) b.bodyIdA = b3n::unpack_body_id(ji64(d, "body_id_a", 0));
	if (d.has("body_id_b")) b.bodyIdB = b3n::unpack_body_id(ji64(d, "body_id_b", 0));
	b.localFrameA = jxf(d, "local_frame_a", b.localFrameA);
	b.localFrameB = jxf(d, "local_frame_b", b.localFrameB);
	b.forceThreshold = jf(d, "force_threshold", b.forceThreshold);
	b.torqueThreshold = jf(d, "torque_threshold", b.torqueThreshold);
	b.constraintHertz = jf(d, "constraint_hertz", b.constraintHertz);
	b.constraintDampingRatio = jf(d, "constraint_damping_ratio", b.constraintDampingRatio);
	b.drawScale = jf(d, "draw_scale", b.drawScale);
	b.collideConnected = jb(d, "collide_connected", b.collideConnected);
}

Dictionary parallel_joint_def_to_dict(const b3ParallelJointDef &def) {
	Dictionary d = joint_base_to_dict(def.base);
	d["hertz"] = def.hertz;
	d["damping_ratio"] = def.dampingRatio;
	d["max_torque"] = def.maxTorque;
	return d;
}
b3ParallelJointDef dict_to_parallel_joint_def(const Dictionary &d) {
	b3ParallelJointDef def = b3DefaultParallelJointDef();
	dict_apply_joint_base(d, def.base);
	def.hertz = jf(d, "hertz", def.hertz);
	def.dampingRatio = jf(d, "damping_ratio", def.dampingRatio);
	def.maxTorque = jf(d, "max_torque", def.maxTorque);
	return def;
}

Dictionary motion_lock_joint_def_to_dict(const b3MotionLockJointDef &def) {
	Dictionary d = joint_base_to_dict(def.base);
	d["lock_linear_x"] = def.lockLinearX;
	d["lock_linear_y"] = def.lockLinearY;
	d["lock_linear_z"] = def.lockLinearZ;
	d["lock_angular_xy"] = def.lockAngularXY;
	return d;
}
b3MotionLockJointDef dict_to_motion_lock_joint_def(const Dictionary &d) {
	b3MotionLockJointDef def = b3DefaultMotionLockJointDef();
	dict_apply_joint_base(d, def.base);
	def.lockLinearX = jb(d, "lock_linear_x", def.lockLinearX);
	def.lockLinearY = jb(d, "lock_linear_y", def.lockLinearY);
	def.lockLinearZ = jb(d, "lock_linear_z", def.lockLinearZ);
	def.lockAngularXY = jb(d, "lock_angular_xy", def.lockAngularXY);
	return def;
}

Dictionary distance_joint_def_to_dict(const b3DistanceJointDef &def) {
	Dictionary d = joint_base_to_dict(def.base);
	d["length"] = def.length;
	d["enable_spring"] = def.enableSpring;
	d["lower_spring_force"] = def.lowerSpringForce;
	d["upper_spring_force"] = def.upperSpringForce;
	d["hertz"] = def.hertz;
	d["damping_ratio"] = def.dampingRatio;
	d["enable_limit"] = def.enableLimit;
	d["min_length"] = def.minLength;
	d["max_length"] = def.maxLength;
	d["enable_motor"] = def.enableMotor;
	d["max_motor_force"] = def.maxMotorForce;
	d["motor_speed"] = def.motorSpeed;
	return d;
}
b3DistanceJointDef dict_to_distance_joint_def(const Dictionary &d) {
	b3DistanceJointDef def = b3DefaultDistanceJointDef();
	dict_apply_joint_base(d, def.base);
	def.length = jf(d, "length", def.length);
	def.enableSpring = jb(d, "enable_spring", def.enableSpring);
	def.lowerSpringForce = jf(d, "lower_spring_force", def.lowerSpringForce);
	def.upperSpringForce = jf(d, "upper_spring_force", def.upperSpringForce);
	def.hertz = jf(d, "hertz", def.hertz);
	def.dampingRatio = jf(d, "damping_ratio", def.dampingRatio);
	def.enableLimit = jb(d, "enable_limit", def.enableLimit);
	def.minLength = jf(d, "min_length", def.minLength);
	def.maxLength = jf(d, "max_length", def.maxLength);
	def.enableMotor = jb(d, "enable_motor", def.enableMotor);
	def.maxMotorForce = jf(d, "max_motor_force", def.maxMotorForce);
	def.motorSpeed = jf(d, "motor_speed", def.motorSpeed);
	return def;
}

Dictionary motor_joint_def_to_dict(const b3MotorJointDef &def) {
	Dictionary d = joint_base_to_dict(def.base);
	d["linear_velocity"] = to_godot(def.linearVelocity);
	d["max_velocity_force"] = def.maxVelocityForce;
	d["angular_velocity"] = to_godot(def.angularVelocity);
	d["max_velocity_torque"] = def.maxVelocityTorque;
	d["linear_hertz"] = def.linearHertz;
	d["linear_damping_ratio"] = def.linearDampingRatio;
	d["max_spring_force"] = def.maxSpringForce;
	d["angular_hertz"] = def.angularHertz;
	d["angular_damping_ratio"] = def.angularDampingRatio;
	d["max_spring_torque"] = def.maxSpringTorque;
	return d;
}
b3MotorJointDef dict_to_motor_joint_def(const Dictionary &d) {
	b3MotorJointDef def = b3DefaultMotorJointDef();
	dict_apply_joint_base(d, def.base);
	def.linearVelocity = jv3(d, "linear_velocity", def.linearVelocity);
	def.maxVelocityForce = jf(d, "max_velocity_force", def.maxVelocityForce);
	def.angularVelocity = jv3(d, "angular_velocity", def.angularVelocity);
	def.maxVelocityTorque = jf(d, "max_velocity_torque", def.maxVelocityTorque);
	def.linearHertz = jf(d, "linear_hertz", def.linearHertz);
	def.linearDampingRatio = jf(d, "linear_damping_ratio", def.linearDampingRatio);
	def.maxSpringForce = jf(d, "max_spring_force", def.maxSpringForce);
	def.angularHertz = jf(d, "angular_hertz", def.angularHertz);
	def.angularDampingRatio = jf(d, "angular_damping_ratio", def.angularDampingRatio);
	def.maxSpringTorque = jf(d, "max_spring_torque", def.maxSpringTorque);
	return def;
}

Dictionary mover_joint_def_to_dict(const b3MoverJointDef &def) {
	Dictionary d = joint_base_to_dict(def.base);
	d["linear_velocity"] = to_godot(def.linearVelocity);
	d["max_force"] = def.maxForce;
	return d;
}
b3MoverJointDef dict_to_mover_joint_def(const Dictionary &d) {
	b3MoverJointDef def = b3DefaultMoverJointDef();
	dict_apply_joint_base(d, def.base);
	def.linearVelocity = jv3(d, "linear_velocity", def.linearVelocity);
	def.maxForce = jf(d, "max_force", def.maxForce);
	return def;
}

Dictionary pogo_joint_def_to_dict(const b3PogoJointDef &def) {
	Dictionary d = joint_base_to_dict(def.base);
	d["normal"] = to_godot(def.normal);
	d["hertz"] = def.hertz;
	d["damping_ratio"] = def.dampingRatio;
	d["rest_length"] = def.restLength;
	d["max_tension_force"] = def.maxTensionForce;
	d["max_compression_force"] = def.maxCompressionForce;
	d["impulse"] = def.impulse;
	d["velocity"] = def.velocity;
	return d;
}
b3PogoJointDef dict_to_pogo_joint_def(const Dictionary &d) {
	b3PogoJointDef def = b3DefaultPogoJointDef();
	dict_apply_joint_base(d, def.base);
	def.normal = jv3(d, "normal", def.normal);
	def.hertz = jf(d, "hertz", def.hertz);
	def.dampingRatio = jf(d, "damping_ratio", def.dampingRatio);
	def.restLength = jf(d, "rest_length", def.restLength);
	def.maxTensionForce = jf(d, "max_tension_force", def.maxTensionForce);
	def.maxCompressionForce = jf(d, "max_compression_force", def.maxCompressionForce);
	def.impulse = jf(d, "impulse", def.impulse);
	def.velocity = jf(d, "velocity", def.velocity);
	return def;
}

Dictionary filter_joint_def_to_dict(const b3FilterJointDef &def) {
	return joint_base_to_dict(def.base);
}
b3FilterJointDef dict_to_filter_joint_def(const Dictionary &d) {
	b3FilterJointDef def = b3DefaultFilterJointDef();
	dict_apply_joint_base(d, def.base);
	return def;
}

Dictionary prismatic_joint_def_to_dict(const b3PrismaticJointDef &def) {
	Dictionary d = joint_base_to_dict(def.base);
	d["enable_spring"] = def.enableSpring;
	d["hertz"] = def.hertz;
	d["damping_ratio"] = def.dampingRatio;
	d["target_translation"] = def.targetTranslation;
	d["enable_limit"] = def.enableLimit;
	d["lower_translation"] = def.lowerTranslation;
	d["upper_translation"] = def.upperTranslation;
	d["enable_motor"] = def.enableMotor;
	d["max_motor_force"] = def.maxMotorForce;
	d["motor_speed"] = def.motorSpeed;
	return d;
}
b3PrismaticJointDef dict_to_prismatic_joint_def(const Dictionary &d) {
	b3PrismaticJointDef def = b3DefaultPrismaticJointDef();
	dict_apply_joint_base(d, def.base);
	def.enableSpring = jb(d, "enable_spring", def.enableSpring);
	def.hertz = jf(d, "hertz", def.hertz);
	def.dampingRatio = jf(d, "damping_ratio", def.dampingRatio);
	def.targetTranslation = jf(d, "target_translation", def.targetTranslation);
	def.enableLimit = jb(d, "enable_limit", def.enableLimit);
	def.lowerTranslation = jf(d, "lower_translation", def.lowerTranslation);
	def.upperTranslation = jf(d, "upper_translation", def.upperTranslation);
	def.enableMotor = jb(d, "enable_motor", def.enableMotor);
	def.maxMotorForce = jf(d, "max_motor_force", def.maxMotorForce);
	def.motorSpeed = jf(d, "motor_speed", def.motorSpeed);
	return def;
}

Dictionary revolute_joint_def_to_dict(const b3RevoluteJointDef &def) {
	Dictionary d = joint_base_to_dict(def.base);
	d["target_angle"] = def.targetAngle;
	d["enable_spring"] = def.enableSpring;
	d["hertz"] = def.hertz;
	d["damping_ratio"] = def.dampingRatio;
	d["max_spring_torque"] = def.maxSpringTorque;
	d["enable_limit"] = def.enableLimit;
	d["lower_angle"] = def.lowerAngle;
	d["upper_angle"] = def.upperAngle;
	d["enable_motor"] = def.enableMotor;
	d["max_motor_torque"] = def.maxMotorTorque;
	d["motor_speed"] = def.motorSpeed;
	return d;
}
b3RevoluteJointDef dict_to_revolute_joint_def(const Dictionary &d) {
	b3RevoluteJointDef def = b3DefaultRevoluteJointDef();
	dict_apply_joint_base(d, def.base);
	def.targetAngle = jf(d, "target_angle", def.targetAngle);
	def.enableSpring = jb(d, "enable_spring", def.enableSpring);
	def.hertz = jf(d, "hertz", def.hertz);
	def.dampingRatio = jf(d, "damping_ratio", def.dampingRatio);
	def.maxSpringTorque = jf(d, "max_spring_torque", def.maxSpringTorque);
	def.enableLimit = jb(d, "enable_limit", def.enableLimit);
	def.lowerAngle = jf(d, "lower_angle", def.lowerAngle);
	def.upperAngle = jf(d, "upper_angle", def.upperAngle);
	def.enableMotor = jb(d, "enable_motor", def.enableMotor);
	def.maxMotorTorque = jf(d, "max_motor_torque", def.maxMotorTorque);
	def.motorSpeed = jf(d, "motor_speed", def.motorSpeed);
	return def;
}

Dictionary spherical_joint_def_to_dict(const b3SphericalJointDef &def) {
	Dictionary d = joint_base_to_dict(def.base);
	d["enable_spring"] = def.enableSpring;
	d["hertz"] = def.hertz;
	d["damping_ratio"] = def.dampingRatio;
	d["target_rotation"] = to_godot(def.targetRotation);
	d["enable_cone_limit"] = def.enableConeLimit;
	d["cone_angle"] = def.coneAngle;
	d["enable_twist_limit"] = def.enableTwistLimit;
	d["lower_twist_angle"] = def.lowerTwistAngle;
	d["upper_twist_angle"] = def.upperTwistAngle;
	d["enable_motor"] = def.enableMotor;
	d["max_motor_torque"] = def.maxMotorTorque;
	d["motor_velocity"] = to_godot(def.motorVelocity);
	return d;
}
b3SphericalJointDef dict_to_spherical_joint_def(const Dictionary &d) {
	b3SphericalJointDef def = b3DefaultSphericalJointDef();
	dict_apply_joint_base(d, def.base);
	def.enableSpring = jb(d, "enable_spring", def.enableSpring);
	def.hertz = jf(d, "hertz", def.hertz);
	def.dampingRatio = jf(d, "damping_ratio", def.dampingRatio);
	def.targetRotation = jq(d, "target_rotation", def.targetRotation);
	def.enableConeLimit = jb(d, "enable_cone_limit", def.enableConeLimit);
	def.coneAngle = jf(d, "cone_angle", def.coneAngle);
	def.enableTwistLimit = jb(d, "enable_twist_limit", def.enableTwistLimit);
	def.lowerTwistAngle = jf(d, "lower_twist_angle", def.lowerTwistAngle);
	def.upperTwistAngle = jf(d, "upper_twist_angle", def.upperTwistAngle);
	def.enableMotor = jb(d, "enable_motor", def.enableMotor);
	def.maxMotorTorque = jf(d, "max_motor_torque", def.maxMotorTorque);
	def.motorVelocity = jv3(d, "motor_velocity", def.motorVelocity);
	return def;
}

Dictionary tire_joint_def_to_dict(const b3TireJointDef &def) {
	Dictionary d = joint_base_to_dict(def.base);
	d["normal"] = to_godot(def.normal);
	d["radius"] = def.radius;
	d["half_width"] = def.halfWidth;
	d["max_suspension_length"] = def.maxSuspensionLength;
	d["rest_length"] = def.restLength;
	d["suspension_hertz"] = def.suspensionHertz;
	d["suspension_damping_ratio"] = def.suspensionDampingRatio;
	d["bump_damping_ratio"] = def.bumpDampingRatio;
	d["max_suspension_force"] = def.maxSuspensionForce;
	d["bump_stop_hertz"] = def.bumpStopHertz;
	d["bump_stop_damping_ratio"] = def.bumpStopDampingRatio;
	d["lateral_friction"] = def.lateralFriction;
	d["rolling_friction"] = def.rollingFriction;
	d["rolling_resistance"] = def.rollingResistance;
	d["brake_force"] = def.brakeForce;
	d["tire_force_height"] = def.tireForceHeight;
	d["suspension_impulse"] = def.suspensionImpulse;
	d["stop_impulse"] = def.stopImpulse;
	d["lateral_impulse"] = def.lateralImpulse;
	d["rolling_impulse"] = def.rollingImpulse;
	return d;
}
b3TireJointDef dict_to_tire_joint_def(const Dictionary &d) {
	b3TireJointDef def = b3DefaultTireJointDef();
	dict_apply_joint_base(d, def.base);
	def.normal = jv3(d, "normal", def.normal);
	def.radius = jf(d, "radius", def.radius);
	def.halfWidth = jf(d, "half_width", def.halfWidth);
	def.maxSuspensionLength = jf(d, "max_suspension_length", def.maxSuspensionLength);
	def.restLength = jf(d, "rest_length", def.restLength);
	def.suspensionHertz = jf(d, "suspension_hertz", def.suspensionHertz);
	def.suspensionDampingRatio = jf(d, "suspension_damping_ratio", def.suspensionDampingRatio);
	def.bumpDampingRatio = jf(d, "bump_damping_ratio", def.bumpDampingRatio);
	def.maxSuspensionForce = jf(d, "max_suspension_force", def.maxSuspensionForce);
	def.bumpStopHertz = jf(d, "bump_stop_hertz", def.bumpStopHertz);
	def.bumpStopDampingRatio = jf(d, "bump_stop_damping_ratio", def.bumpStopDampingRatio);
	def.lateralFriction = jf(d, "lateral_friction", def.lateralFriction);
	def.rollingFriction = jf(d, "rolling_friction", def.rollingFriction);
	def.rollingResistance = jf(d, "rolling_resistance", def.rollingResistance);
	def.brakeForce = jf(d, "brake_force", def.brakeForce);
	def.tireForceHeight = jf(d, "tire_force_height", def.tireForceHeight);
	def.suspensionImpulse = jf(d, "suspension_impulse", def.suspensionImpulse);
	def.stopImpulse = jf(d, "stop_impulse", def.stopImpulse);
	def.lateralImpulse = jf(d, "lateral_impulse", def.lateralImpulse);
	def.rollingImpulse = jf(d, "rolling_impulse", def.rollingImpulse);
	return def;
}

Dictionary weld_joint_def_to_dict(const b3WeldJointDef &def) {
	Dictionary d = joint_base_to_dict(def.base);
	d["linear_hertz"] = def.linearHertz;
	d["angular_hertz"] = def.angularHertz;
	d["linear_damping_ratio"] = def.linearDampingRatio;
	d["angular_damping_ratio"] = def.angularDampingRatio;
	return d;
}
b3WeldJointDef dict_to_weld_joint_def(const Dictionary &d) {
	b3WeldJointDef def = b3DefaultWeldJointDef();
	dict_apply_joint_base(d, def.base);
	def.linearHertz = jf(d, "linear_hertz", def.linearHertz);
	def.angularHertz = jf(d, "angular_hertz", def.angularHertz);
	def.linearDampingRatio = jf(d, "linear_damping_ratio", def.linearDampingRatio);
	def.angularDampingRatio = jf(d, "angular_damping_ratio", def.angularDampingRatio);
	return def;
}

Dictionary wheel_joint_def_to_dict(const b3WheelJointDef &def) {
	Dictionary d = joint_base_to_dict(def.base);
	d["enable_suspension_spring"] = def.enableSuspensionSpring;
	d["suspension_hertz"] = def.suspensionHertz;
	d["suspension_damping_ratio"] = def.suspensionDampingRatio;
	d["enable_suspension_limit"] = def.enableSuspensionLimit;
	d["lower_suspension_limit"] = def.lowerSuspensionLimit;
	d["upper_suspension_limit"] = def.upperSuspensionLimit;
	d["enable_spin_motor"] = def.enableSpinMotor;
	d["max_spin_torque"] = def.maxSpinTorque;
	d["spin_speed"] = def.spinSpeed;
	d["enable_steering"] = def.enableSteering;
	d["steering_hertz"] = def.steeringHertz;
	d["steering_damping_ratio"] = def.steeringDampingRatio;
	d["target_steering_angle"] = def.targetSteeringAngle;
	d["max_steering_torque"] = def.maxSteeringTorque;
	d["enable_steering_limit"] = def.enableSteeringLimit;
	d["lower_steering_limit"] = def.lowerSteeringLimit;
	d["upper_steering_limit"] = def.upperSteeringLimit;
	return d;
}
b3WheelJointDef dict_to_wheel_joint_def(const Dictionary &d) {
	b3WheelJointDef def = b3DefaultWheelJointDef();
	dict_apply_joint_base(d, def.base);
	def.enableSuspensionSpring = jb(d, "enable_suspension_spring", def.enableSuspensionSpring);
	def.suspensionHertz = jf(d, "suspension_hertz", def.suspensionHertz);
	def.suspensionDampingRatio = jf(d, "suspension_damping_ratio", def.suspensionDampingRatio);
	def.enableSuspensionLimit = jb(d, "enable_suspension_limit", def.enableSuspensionLimit);
	def.lowerSuspensionLimit = jf(d, "lower_suspension_limit", def.lowerSuspensionLimit);
	def.upperSuspensionLimit = jf(d, "upper_suspension_limit", def.upperSuspensionLimit);
	def.enableSpinMotor = jb(d, "enable_spin_motor", def.enableSpinMotor);
	def.maxSpinTorque = jf(d, "max_spin_torque", def.maxSpinTorque);
	def.spinSpeed = jf(d, "spin_speed", def.spinSpeed);
	def.enableSteering = jb(d, "enable_steering", def.enableSteering);
	def.steeringHertz = jf(d, "steering_hertz", def.steeringHertz);
	def.steeringDampingRatio = jf(d, "steering_damping_ratio", def.steeringDampingRatio);
	def.targetSteeringAngle = jf(d, "target_steering_angle", def.targetSteeringAngle);
	def.maxSteeringTorque = jf(d, "max_steering_torque", def.maxSteeringTorque);
	def.enableSteeringLimit = jb(d, "enable_steering_limit", def.enableSteeringLimit);
	def.lowerSteeringLimit = jf(d, "lower_steering_limit", def.lowerSteeringLimit);
	def.upperSteeringLimit = jf(d, "upper_steering_limit", def.upperSteeringLimit);
	return def;
}

} // namespace b3n_gd
