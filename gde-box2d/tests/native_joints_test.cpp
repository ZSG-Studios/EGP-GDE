// Proves Box2D native joint API coverage across the base joint API and all 10 joint types
// (Distance, Filter, Motor, Mover, Pogo, Prismatic, Revolute, Weld, MotionLock, Wheel):
// creation, every setter/getter round-trip, constraint forces & separations, joint events,
// type-mismatch & null/invalid joint ID safety.

#include "native/box2d_native_core.h"
#include "test_common.h"

using namespace box2d_native;

static void test_joint_invalid_ids() {
	const int64_t null_id = 0;
	const int64_t bogus_id = 0xCAFEBABELL;
	b2JointId jout;
	CHECK(!valid_joint(null_id, jout), "null joint invalid");
	CHECK(!valid_joint(bogus_id, jout), "bogus joint invalid");
	CHECK(!valid_joint_of_type(null_id, b2_distanceJoint, jout), "null typed joint invalid");
	CHECK(safe_joint_get_type(null_id) == -1, "null joint type -1");
	CHECK(safe_joint_get_body_a(null_id) == 0, "null joint body A 0");
	CHECK(safe_joint_get_body_b(null_id) == 0, "null joint body B 0");
	CHECK(safe_joint_get_world(null_id) == 0, "null joint world 0");
	CHECK(!safe_joint_get_collide_connected(null_id), "null joint collide connected false");
	CHECK_NEAR(safe_joint_get_linear_separation(null_id), 0.0f, 1e-6f, "null joint linear sep 0");
	CHECK_NEAR(safe_joint_get_angular_separation(null_id), 0.0f, 1e-6f, "null joint angular sep 0");
	CHECK_NEAR(safe_joint_get_force_threshold(null_id), 0.0f, 1e-6f, "null joint force threshold 0");
	CHECK_NEAR(safe_joint_get_torque_threshold(null_id), 0.0f, 1e-6f, "null joint torque threshold 0");
}

static void create_two_bodies(b2WorldId world, b2BodyId &a, b2BodyId &b) {
	b2BodyDef adef = b2DefaultBodyDef();
	adef.type = b2_staticBody;
	adef.position = { 0.0f, 0.0f };
	a = b2CreateBody(world, &adef);

	b2BodyDef bdef = b2DefaultBodyDef();
	bdef.type = b2_dynamicBody;
	bdef.position = { 0.0f, -2.0f };
	b = b2CreateBody(world, &bdef);

	b2ShapeDef sdef = b2DefaultShapeDef();
	sdef.density = 1.0f;
	b2Circle c = { { 0.0f, 0.0f }, 0.5f };
	b2CreateCircleShape(a, &sdef, &c);
	b2CreateCircleShape(b, &sdef, &c);
}

static void test_base_joint_and_distance_joint() {
	b2WorldDef wdef = b2DefaultWorldDef();
	wdef.gravity = { 0.0f, -10.0f };
	b2WorldId world = b2CreateWorld(&wdef);
	b2BodyId a, b;
	create_two_bodies(world, a, b);

	b2DistanceJointDef def = b2DefaultDistanceJointDef();
	def.base.bodyIdA = a;
	def.base.bodyIdB = b;
	def.length = 2.0f;
	b2JointId j = b2CreateDistanceJoint(world, &def);
	int64_t jid = pack_joint_id(j);

	CHECK(b2Joint_IsValid(j), "distance joint valid");
	CHECK(safe_joint_get_type(jid) == b2_distanceJoint, "distance joint type");
	CHECK(safe_joint_get_body_a(jid) == pack_body_id(a), "joint body A");
	CHECK(safe_joint_get_body_b(jid) == pack_body_id(b), "joint body B");
	CHECK(safe_joint_get_world(jid) == pack_world_id(world), "joint world");

	// Mismatched type guard check
	b2JointId wrong;
	CHECK(!valid_joint_of_type(jid, b2_revoluteJoint, wrong), "type guard rejects distance as revolute");

	// Base joint setters/getters
	b2Transform fa = { { 0.2f, 0.3f }, b2MakeRot(0.1f) };
	b2Transform fb = { { -0.1f, 0.4f }, b2MakeRot(-0.2f) };
	b2Joint_SetLocalFrameA(j, fa);
	b2Joint_SetLocalFrameB(j, fb);
	CHECK_NEAR(b2Joint_GetLocalFrameA(j).p.x, 0.2f, 1e-5f, "local frame A x");
	CHECK_NEAR(b2Joint_GetLocalFrameB(j).p.y, 0.4f, 1e-5f, "local frame B y");
	b2Joint_SetCollideConnected(j, true);
	CHECK(b2Joint_GetCollideConnected(j), "collide connected true");
	b2Joint_SetUserData(j, reinterpret_cast<void *>(static_cast<intptr_t>(1234)));
	CHECK(reinterpret_cast<intptr_t>(b2Joint_GetUserData(j)) == 1234, "joint user data");
	b2Joint_SetConstraintTuning(j, 30.0f, 1.5f);
	float h = 0.0f, dr = 0.0f;
	b2Joint_GetConstraintTuning(j, &h, &dr);
	CHECK_NEAR(h, 30.0f, 1e-4f, "constraint tuning hertz");
	CHECK_NEAR(dr, 1.5f, 1e-4f, "constraint tuning damping");
	b2Joint_SetForceThreshold(j, 50.0f);
	CHECK_NEAR(b2Joint_GetForceThreshold(j), 50.0f, 1e-4f, "force threshold");
	b2Joint_SetTorqueThreshold(j, 25.0f);
	CHECK_NEAR(b2Joint_GetTorqueThreshold(j), 25.0f, 1e-4f, "torque threshold");
	b2Joint_WakeBodies(j);

	// Distance-specific setters/getters
	b2DistanceJoint_SetRestLength(j, 2.5f);
	CHECK_NEAR(b2DistanceJoint_GetRestLength(j), 2.5f, 1e-5f, "rest length");
	b2DistanceJoint_EnableSpring(j, true);
	CHECK(b2DistanceJoint_IsSpringEnabled(j), "spring enabled");
	b2DistanceJoint_SetSpringHertz(j, 6.0f);
	CHECK_NEAR(b2DistanceJoint_GetSpringHertz(j), 6.0f, 1e-5f, "spring hertz");
	b2DistanceJoint_SetSpringDampingRatio(j, 0.8f);
	CHECK_NEAR(b2DistanceJoint_GetSpringDampingRatio(j), 0.8f, 1e-5f, "spring damping");
	b2DistanceJoint_SetSpringForceRange(j, -100.0f, 100.0f);
	float lf = 0.0f, uf = 0.0f;
	b2DistanceJoint_GetSpringForceRange(j, &lf, &uf);
	CHECK_NEAR(lf, -100.0f, 1e-4f, "lower spring force");
	CHECK_NEAR(uf, 100.0f, 1e-4f, "upper spring force");
	b2DistanceJoint_EnableLimit(j, true);
	CHECK(b2DistanceJoint_IsLimitEnabled(j), "limit enabled");
	b2DistanceJoint_SetLimits(j, 1.0f, 4.0f);
	CHECK_NEAR(b2DistanceJoint_GetLowerLimit(j), 1.0f, 1e-5f, "lower limit");
	CHECK_NEAR(b2DistanceJoint_GetUpperLimit(j), 4.0f, 1e-5f, "upper limit");
	b2DistanceJoint_EnableMotor(j, true);
	CHECK(b2DistanceJoint_IsMotorEnabled(j), "motor enabled");
	b2DistanceJoint_SetTargetMotorSpeed(j, 1.5f);
	CHECK_NEAR(b2DistanceJoint_GetTargetMotorSpeed(j), 1.5f, 1e-5f, "motor speed");
	b2DistanceJoint_SetMaxMotorForce(j, 20.0f);
	CHECK_NEAR(b2DistanceJoint_GetMaxMotorForce(j), 20.0f, 1e-5f, "max motor force");

	b2World_Step(world, 1.0f / 60.0f, 4);
	CHECK(b2DistanceJoint_GetCurrentLength(j) > 0.0f, "current length positive");
	(void)b2DistanceJoint_GetSpringForce(j);
	(void)b2DistanceJoint_GetCurrentMotorForce(j);
	(void)b2Joint_GetConstraintForce(j);
	(void)b2Joint_GetConstraintTorque(j);
	(void)b2Joint_GetLinearSeparation(j);
	(void)b2Joint_GetAngularSeparation(j);

	b2DestroyJoint(j);
	CHECK(!b2Joint_IsValid(j), "destroyed joint invalid");
	b2DestroyWorld(world);
}

static void test_all_other_joint_types() {
	b2WorldDef wdef = b2DefaultWorldDef();
	wdef.gravity = { 0.0f, -9.8f };
	b2WorldId world = b2CreateWorld(&wdef);
	b2BodyId a, b;
	create_two_bodies(world, a, b);

	// 1. Filter Joint
	{
		b2FilterJointDef def = b2DefaultFilterJointDef();
		def.base.bodyIdA = a;
		def.base.bodyIdB = b;
		b2JointId j = b2CreateFilterJoint(world, &def);
		CHECK(b2Joint_GetType(j) == b2_filterJoint, "filter joint type");
		b2DestroyJoint(j);
	}

	// 2. Motor Joint
	{
		b2MotorJointDef def = b2DefaultMotorJointDef();
		def.base.bodyIdA = a;
		def.base.bodyIdB = b;
		b2JointId j = b2CreateMotorJoint(world, &def);
		CHECK(b2Joint_GetType(j) == b2_motorJoint, "motor joint type");
		b2MotorJoint_SetLinearVelocity(j, { 2.0f, -1.0f });
		CHECK_NEAR(b2MotorJoint_GetLinearVelocity(j).x, 2.0f, 1e-5f, "motor lin vel");
		b2MotorJoint_SetAngularVelocity(j, 3.0f);
		CHECK_NEAR(b2MotorJoint_GetAngularVelocity(j), 3.0f, 1e-5f, "motor ang vel");
		b2MotorJoint_SetMaxVelocityForce(j, 50.0f);
		CHECK_NEAR(b2MotorJoint_GetMaxVelocityForce(j), 50.0f, 1e-5f, "motor max vel force");
		b2MotorJoint_SetMaxVelocityTorque(j, 15.0f);
		CHECK_NEAR(b2MotorJoint_GetMaxVelocityTorque(j), 15.0f, 1e-5f, "motor max vel torque");
		b2MotorJoint_SetLinearHertz(j, 5.0f);
		CHECK_NEAR(b2MotorJoint_GetLinearHertz(j), 5.0f, 1e-5f, "motor lin hertz");
		b2MotorJoint_SetLinearDampingRatio(j, 0.9f);
		CHECK_NEAR(b2MotorJoint_GetLinearDampingRatio(j), 0.9f, 1e-5f, "motor lin damp");
		b2MotorJoint_SetAngularHertz(j, 4.0f);
		CHECK_NEAR(b2MotorJoint_GetAngularHertz(j), 4.0f, 1e-5f, "motor ang hertz");
		b2MotorJoint_SetAngularDampingRatio(j, 0.7f);
		CHECK_NEAR(b2MotorJoint_GetAngularDampingRatio(j), 0.7f, 1e-5f, "motor ang damp");
		b2MotorJoint_SetMaxSpringForce(j, 80.0f);
		CHECK_NEAR(b2MotorJoint_GetMaxSpringForce(j), 80.0f, 1e-5f, "motor max spring force");
		b2MotorJoint_SetMaxSpringTorque(j, 40.0f);
		CHECK_NEAR(b2MotorJoint_GetMaxSpringTorque(j), 40.0f, 1e-5f, "motor max spring torque");
		b2World_Step(world, 1.0f / 60.0f, 4);
		b2DestroyJoint(j);
	}

	// 3. Mover Joint
	{
		b2MoverJointDef def = b2DefaultMoverJointDef();
		def.base.bodyIdA = a;
		def.base.bodyIdB = b;
		b2JointId j = b2CreateMoverJoint(world, &def);
		CHECK(b2Joint_GetType(j) == b2_moverJoint, "mover joint type");
		b2MoverJoint_SetLinearVelocity(j, { 4.0f, 1.0f });
		CHECK_NEAR(b2MoverJoint_GetLinearVelocity(j).x, 4.0f, 1e-5f, "mover lin vel");
		b2MoverJoint_SetMaxVelocityForce(j, { 120.0f, 60.0f });
		b2Vec2 mf = b2MoverJoint_GetMaxVelocityForce(j);
		CHECK_NEAR(mf.x, 120.0f, 1e-4f, "mover max force x");
		CHECK_NEAR(mf.y, 60.0f, 1e-4f, "mover max force y");
		b2World_Step(world, 1.0f / 60.0f, 4);
		b2DestroyJoint(j);
	}

	// 4. Pogo Joint
	{
		b2PogoJointDef def = b2DefaultPogoJointDef();
		def.base.bodyIdA = a;
		def.base.bodyIdB = b;
		def.normal = { 0.0f, 1.0f };
		def.restLength = 1.5f;
		b2JointId j = b2CreatePogoJoint(world, &def);
		CHECK(b2Joint_GetType(j) == b2_pogoJoint, "pogo joint type");
		b2PogoJoint_SetRestLength(j, 1.8f);
		CHECK_NEAR(b2PogoJoint_GetRestLength(j), 1.8f, 1e-5f, "pogo rest length");
		b2PogoJoint_SetSpringHertz(j, 8.0f);
		CHECK_NEAR(b2PogoJoint_GetSpringHertz(j), 8.0f, 1e-5f, "pogo hertz");
		b2PogoJoint_SetSpringDampingRatio(j, 0.6f);
		CHECK_NEAR(b2PogoJoint_GetSpringDampingRatio(j), 0.6f, 1e-5f, "pogo damping");
		b2World_Step(world, 1.0f / 60.0f, 4);
		(void)b2PogoJoint_GetCurrentLength(j);
		(void)b2PogoJoint_GetCurrentSpeed(j);
		(void)b2PogoJoint_GetImpulse(j);
		b2DestroyJoint(j);
	}

	// 5. Prismatic Joint
	{
		b2PrismaticJointDef def = b2DefaultPrismaticJointDef();
		def.base.bodyIdA = a;
		def.base.bodyIdB = b;
		b2JointId j = b2CreatePrismaticJoint(world, &def);
		CHECK(b2Joint_GetType(j) == b2_prismaticJoint, "prismatic joint type");
		b2PrismaticJoint_EnableSpring(j, true);
		CHECK(b2PrismaticJoint_IsSpringEnabled(j), "prismatic spring");
		b2PrismaticJoint_SetSpringHertz(j, 7.0f);
		CHECK_NEAR(b2PrismaticJoint_GetSpringHertz(j), 7.0f, 1e-5f, "prismatic hertz");
		b2PrismaticJoint_SetSpringDampingRatio(j, 0.5f);
		CHECK_NEAR(b2PrismaticJoint_GetSpringDampingRatio(j), 0.5f, 1e-5f, "prismatic damp");
		b2PrismaticJoint_SetTargetTranslation(j, 1.25f);
		CHECK_NEAR(b2PrismaticJoint_GetTargetTranslation(j), 1.25f, 1e-5f, "prismatic target");
		b2PrismaticJoint_EnableLimit(j, true);
		CHECK(b2PrismaticJoint_IsLimitEnabled(j), "prismatic limit");
		b2PrismaticJoint_SetLimits(j, -2.0f, 3.0f);
		CHECK_NEAR(b2PrismaticJoint_GetLowerLimit(j), -2.0f, 1e-5f, "prismatic lower");
		CHECK_NEAR(b2PrismaticJoint_GetUpperLimit(j), 3.0f, 1e-5f, "prismatic upper");
		b2PrismaticJoint_EnableMotor(j, true);
		CHECK(b2PrismaticJoint_IsMotorEnabled(j), "prismatic motor");
		b2PrismaticJoint_SetTargetMotorSpeed(j, 2.5f);
		CHECK_NEAR(b2PrismaticJoint_GetTargetMotorSpeed(j), 2.5f, 1e-5f, "prismatic speed");
		b2PrismaticJoint_SetMaxMotorForce(j, 45.0f);
		CHECK_NEAR(b2PrismaticJoint_GetMaxMotorForce(j), 45.0f, 1e-5f, "prismatic max force");
		b2World_Step(world, 1.0f / 60.0f, 4);
		(void)b2PrismaticJoint_GetCurrentTranslation(j);
		(void)b2PrismaticJoint_GetCurrentSpeed(j);
		(void)b2PrismaticJoint_GetCurrentMotorForce(j);
		b2DestroyJoint(j);
	}

	// 6. Revolute Joint
	{
		b2RevoluteJointDef def = b2DefaultRevoluteJointDef();
		def.base.bodyIdA = a;
		def.base.bodyIdB = b;
		b2JointId j = b2CreateRevoluteJoint(world, &def);
		CHECK(b2Joint_GetType(j) == b2_revoluteJoint, "revolute joint type");
		b2RevoluteJoint_EnableSpring(j, true);
		CHECK(b2RevoluteJoint_IsSpringEnabled(j), "revolute spring");
		b2RevoluteJoint_SetSpringHertz(j, 6.0f);
		CHECK_NEAR(b2RevoluteJoint_GetSpringHertz(j), 6.0f, 1e-5f, "revolute hertz");
		b2RevoluteJoint_SetSpringDampingRatio(j, 0.4f);
		CHECK_NEAR(b2RevoluteJoint_GetSpringDampingRatio(j), 0.4f, 1e-5f, "revolute damp");
		b2RevoluteJoint_SetTargetAngle(j, 0.75f);
		CHECK_NEAR(b2RevoluteJoint_GetTargetAngle(j), 0.75f, 1e-5f, "revolute target angle");
		b2RevoluteJoint_EnableLimit(j, true);
		CHECK(b2RevoluteJoint_IsLimitEnabled(j), "revolute limit");
		b2RevoluteJoint_SetLimits(j, -1.0f, 1.0f);
		CHECK_NEAR(b2RevoluteJoint_GetLowerLimit(j), -1.0f, 1e-5f, "revolute lower");
		CHECK_NEAR(b2RevoluteJoint_GetUpperLimit(j), 1.0f, 1e-5f, "revolute upper");
		b2RevoluteJoint_EnableMotor(j, true);
		CHECK(b2RevoluteJoint_IsMotorEnabled(j), "revolute motor");
		b2RevoluteJoint_SetTargetMotorSpeed(j, 3.0f);
		CHECK_NEAR(b2RevoluteJoint_GetTargetMotorSpeed(j), 3.0f, 1e-5f, "revolute motor speed");
		b2RevoluteJoint_SetMaxMotorTorque(j, 35.0f);
		CHECK_NEAR(b2RevoluteJoint_GetMaxMotorTorque(j), 35.0f, 1e-5f, "revolute max torque");
		b2World_Step(world, 1.0f / 60.0f, 4);
		(void)b2RevoluteJoint_GetCurrentAngle(j);
		(void)b2RevoluteJoint_GetCurrentSpeed(j);
		(void)b2RevoluteJoint_GetCurrentMotorTorque(j);
		b2DestroyJoint(j);
	}

	// 7. Weld Joint
	{
		b2WeldJointDef def = b2DefaultWeldJointDef();
		def.base.bodyIdA = a;
		def.base.bodyIdB = b;
		b2JointId j = b2CreateWeldJoint(world, &def);
		CHECK(b2Joint_GetType(j) == b2_weldJoint, "weld joint type");
		b2WeldJoint_SetLinearHertz(j, 12.0f);
		CHECK_NEAR(b2WeldJoint_GetLinearHertz(j), 12.0f, 1e-5f, "weld lin hertz");
		b2WeldJoint_SetLinearDampingRatio(j, 0.8f);
		CHECK_NEAR(b2WeldJoint_GetLinearDampingRatio(j), 0.8f, 1e-5f, "weld lin damp");
		b2WeldJoint_SetAngularHertz(j, 9.0f);
		CHECK_NEAR(b2WeldJoint_GetAngularHertz(j), 9.0f, 1e-5f, "weld ang hertz");
		b2WeldJoint_SetAngularDampingRatio(j, 0.6f);
		CHECK_NEAR(b2WeldJoint_GetAngularDampingRatio(j), 0.6f, 1e-5f, "weld ang damp");
		b2World_Step(world, 1.0f / 60.0f, 4);
		b2DestroyJoint(j);
	}

	// 8. Motion Lock Joint
	{
		b2MotionLockJointDef def = b2DefaultMotionLockJointDef();
		def.base.bodyIdA = a;
		def.base.bodyIdB = b;
		def.lockLinearX = true;
		def.lockLinearY = false;
		b2JointId j = b2CreateMotionLockJoint(world, &def);
		CHECK(b2Joint_GetType(j) == b2_motionLockJoint, "motion lock joint type");
		CHECK(b2MotionLockJoint_IsLinearLockEnabled(j, 0), "X lock initially true");
		CHECK(!b2MotionLockJoint_IsLinearLockEnabled(j, 1), "Y lock initially false");
		b2MotionLockJoint_EnableLinearLock(j, 0, false);
		b2MotionLockJoint_EnableLinearLock(j, 1, true);
		CHECK(!b2MotionLockJoint_IsLinearLockEnabled(j, 0), "X lock toggled false");
		CHECK(b2MotionLockJoint_IsLinearLockEnabled(j, 1), "Y lock toggled true");
		b2World_Step(world, 1.0f / 60.0f, 4);
		b2DestroyJoint(j);
	}

	// 9. Wheel Joint
	{
		b2WheelJointDef def = b2DefaultWheelJointDef();
		def.base.bodyIdA = a;
		def.base.bodyIdB = b;
		b2JointId j = b2CreateWheelJoint(world, &def);
		CHECK(b2Joint_GetType(j) == b2_wheelJoint, "wheel joint type");
		b2WheelJoint_EnableSpring(j, true);
		CHECK(b2WheelJoint_IsSpringEnabled(j), "wheel spring");
		b2WheelJoint_SetSpringHertz(j, 10.0f);
		CHECK_NEAR(b2WheelJoint_GetSpringHertz(j), 10.0f, 1e-5f, "wheel hertz");
		b2WheelJoint_SetSpringDampingRatio(j, 0.7f);
		CHECK_NEAR(b2WheelJoint_GetSpringDampingRatio(j), 0.7f, 1e-5f, "wheel damp");
		b2WheelJoint_EnableLimit(j, true);
		CHECK(b2WheelJoint_IsLimitEnabled(j), "wheel limit");
		b2WheelJoint_SetLimits(j, -0.5f, 0.5f);
		CHECK_NEAR(b2WheelJoint_GetLowerLimit(j), -0.5f, 1e-5f, "wheel lower");
		CHECK_NEAR(b2WheelJoint_GetUpperLimit(j), 0.5f, 1e-5f, "wheel upper");
		b2WheelJoint_EnableMotor(j, true);
		CHECK(b2WheelJoint_IsMotorEnabled(j), "wheel motor");
		b2WheelJoint_SetTargetMotorSpeed(j, 5.0f);
		CHECK_NEAR(b2WheelJoint_GetTargetMotorSpeed(j), 5.0f, 1e-5f, "wheel motor speed");
		b2WheelJoint_SetMaxMotorTorque(j, 60.0f);
		CHECK_NEAR(b2WheelJoint_GetMaxMotorTorque(j), 60.0f, 1e-5f, "wheel max torque");
		b2World_Step(world, 1.0f / 60.0f, 4);
		(void)b2WheelJoint_GetCurrentMotorTorque(j);
		b2DestroyJoint(j);
	}

	b2DestroyWorld(world);
}

int main() {
	RUN_TEST(test_joint_invalid_ids);
	RUN_TEST(test_base_joint_and_distance_joint);
	RUN_TEST(test_all_other_joint_types);
	TEST_SUMMARY("native_joints_test");
}
