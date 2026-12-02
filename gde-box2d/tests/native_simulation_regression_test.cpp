// Proves end-to-end physics simulation behavior and Box2D main port regressions:
// 1) Simulation test: steps a world 60 frames and asserts a falling body moves under gravity,
//    a distance joint constrains two bodies within tolerance, a world ray cast hits the
//    expected simulated shape, and a dynamic tree synchronized to body bounds returns the
//    expected proxies.
// 2) Box2D main port regression test: verifies Godot BodyMode mapping (RIGID_LINEAR =>
//    fixedRotation true with zero angular motion under torque; RIGID => fixedRotation false
//    rotating freely under torque; KINEMATIC => contact recycling disabled; STATIC => static).

#include "native/box2d_native_core.h"
#include "test_common.h"

#include <cmath>
#include <vector>

using namespace box2d_native;

static void test_end_to_end_simulation() {
	b2WorldDef wdef = b2DefaultWorldDef();
	wdef.gravity = { 0.0f, -10.0f };
	b2WorldId world = b2CreateWorld(&wdef);

	// 1. Free-falling body
	b2BodyDef fall_def = b2DefaultBodyDef();
	fall_def.type = b2_dynamicBody;
	fall_def.position = { -10.0f, 20.0f };
	b2BodyId falling = b2CreateBody(world, &fall_def);
	b2ShapeDef sdef = b2DefaultShapeDef();
	sdef.density = 1.0f;
	b2Circle c = { { 0.0f, 0.0f }, 0.5f };
	b2ShapeId falling_shape = b2CreateCircleShape(falling, &sdef, &c);

	// 2. Pendulum: static anchor + dynamic bob constrained by a rigid distance joint (length = 3.0)
	b2BodyDef anchor_def = b2DefaultBodyDef();
	anchor_def.type = b2_staticBody;
	anchor_def.position = { 0.0f, 10.0f };
	b2BodyId anchor = b2CreateBody(world, &anchor_def);

	b2BodyDef bob_def = b2DefaultBodyDef();
	bob_def.type = b2_dynamicBody;
	bob_def.position = { 3.0f, 10.0f };
	b2BodyId bob = b2CreateBody(world, &bob_def);
	b2ShapeId bob_shape = b2CreateCircleShape(bob, &sdef, &c);

	b2DistanceJointDef jdef = b2DefaultDistanceJointDef();
	jdef.base.bodyIdA = anchor;
	jdef.base.bodyIdB = bob;
	jdef.length = 3.0f;
	b2JointId joint = b2CreateDistanceJoint(world, &jdef);

	// Step 60 frames (1.0 second)
	for (int i = 0; i < 60; ++i) {
		b2World_Step(world, 1.0f / 60.0f, 4);
	}

	// Assert falling body moved downward by ~0.5 * g * t^2 = 5.0m (y ~ 15.0)
	b2Pos fall_pos = b2Body_GetPosition(falling);
	CHECK(fall_pos.y < 16.0f && fall_pos.y > 14.0f, "falling body moved ~5m in 1s under -10 m/s^2 gravity");

	// Assert distance joint constrained bob to distance ~3.0 from anchor (within tolerance)
	b2Pos anchor_pos = b2Body_GetPosition(anchor);
	b2Pos bob_pos = b2Body_GetPosition(bob);
	float dx = static_cast<float>(bob_pos.x - anchor_pos.x);
	float dy = static_cast<float>(bob_pos.y - anchor_pos.y);
	float dist = std::sqrt(dx * dx + dy * dy);
	CHECK_NEAR(dist, 3.0f, 0.05f, "distance joint maintains bob distance ~3.0 from anchor");
	CHECK(bob_pos.y < 10.0f, "pendulum bob swung downward under gravity");
	CHECK_NEAR(b2DistanceJoint_GetCurrentLength(joint), dist, 0.02f, "joint current length matches Euclidean distance");

	// Assert world ray cast aimed at bob's simulated position hits bob_shape
	b2Pos ray_origin = { bob_pos.x - 5.0f, bob_pos.y };
	b2RayResult ray = b2World_CastRayClosest(world, ray_origin, { 10.0f, 0.0f }, b2DefaultQueryFilter());
	CHECK(ray.hit, "ray cast hits simulated pendulum bob");
	CHECK(B2_ID_EQUALS(ray.shapeId, bob_shape), "ray cast hits expected bob shape");

	// Assert dynamic tree indexed with both simulated bodies returns the expected proxy
	b2DynamicTree *tree = b2CreateDynamicTree(4);
	b2CreateTreeProxy(tree, b2Body_ComputeBounds(falling), 1, static_cast<uint64_t>(pack_shape_id(falling_shape)));
	b2CreateTreeProxy(tree, b2Body_ComputeBounds(bob), 1, static_cast<uint64_t>(pack_shape_id(bob_shape)));

	std::vector<uint64_t> hits;
	auto cb = [](int, uint64_t ud, void *ctx) -> bool {
		static_cast<std::vector<uint64_t> *>(ctx)->push_back(ud);
		return true;
	};
	b2AABB query = { { static_cast<float>(bob_pos.x) - 0.1f, static_cast<float>(bob_pos.y) - 0.1f },
		{ static_cast<float>(bob_pos.x) + 0.1f, static_cast<float>(bob_pos.y) + 0.1f } };
	b2DynamicTree_OverlapAABB(tree, query, 1, cb, &hits);
	CHECK(hits.size() == 1 && hits[0] == static_cast<uint64_t>(pack_shape_id(bob_shape)),
			"dynamic tree query at bob position returns only bob proxy");

	b2DestroyDynamicTree(tree);
	b2DestroyWorld(world);
}

static void test_box2d_main_port_rigid_linear_regression() {
	b2WorldDef wdef = b2DefaultWorldDef();
	wdef.gravity = { 0.0f, 0.0f };
	b2WorldId world = b2CreateWorld(&wdef);

	b2BodyDef bdef = b2DefaultBodyDef();
	bdef.type = b2_dynamicBody;
	b2BodyId body = b2CreateBody(world, &bdef);
	b2ShapeDef sdef = b2DefaultShapeDef();
	sdef.density = 1.0f;
	b2Polygon box = b2MakeBox(1.0f, 1.0f);
	b2CreatePolygonShape(body, &sdef, &box);

	// Invalid body mode / null body guard
	CHECK(!apply_godot_body_mode(b2_nullBodyId, GODOT_BODY_MODE_RIGID_LINEAR), "null body rejected");
	CHECK(!apply_godot_body_mode(body, 99), "invalid mode rejected");

	// BODY_MODE_RIGID_LINEAR => fixedRotation == true, contact recycling enabled
	CHECK(apply_godot_body_mode(body, GODOT_BODY_MODE_RIGID_LINEAR), "apply RIGID_LINEAR");
	CHECK(b2Body_GetType(body) == b2_dynamicBody, "RIGID_LINEAR is dynamic");
	CHECK(b2Body_IsFixedRotation(body) == true, "RIGID_LINEAR sets fixedRotation = true");
	CHECK(b2Body_IsContactRecyclingEnabled(body) == true, "RIGID_LINEAR keeps contact recycling enabled");

	// Apply strong torque and off-center impulse: body must translate but NOT rotate
	b2Body_ApplyTorque(body, 50.0f, true);
	b2Body_ApplyLinearImpulse(body, { 10.0f, 0.0f }, { 0.0f, 1.0f }, true);
	for (int i = 0; i < 20; ++i) {
		b2World_Step(world, 1.0f / 60.0f, 4);
	}
	CHECK_NEAR(b2Rot_GetAngle(b2Body_GetRotation(body)), 0.0f, 1e-5f, "RIGID_LINEAR angle stays 0 under torque");
	CHECK_NEAR(b2Body_GetAngularVelocity(body), 0.0f, 1e-5f, "RIGID_LINEAR angular velocity stays 0");
	CHECK(b2Body_GetPosition(body).x > 0.1f, "RIGID_LINEAR still translates linearly");

	// BODY_MODE_RIGID => fixedRotation == false, rotates freely under torque
	CHECK(apply_godot_body_mode(body, GODOT_BODY_MODE_RIGID), "apply RIGID");
	CHECK(b2Body_GetType(body) == b2_dynamicBody, "RIGID is dynamic");
	CHECK(b2Body_IsFixedRotation(body) == false, "RIGID sets fixedRotation = false");
	b2Body_ApplyAngularImpulse(body, 5.0f, true);
	for (int i = 0; i < 20; ++i) {
		b2World_Step(world, 1.0f / 60.0f, 4);
	}
	CHECK(std::fabs(b2Rot_GetAngle(b2Body_GetRotation(body))) > 0.1f, "RIGID rotates freely after fixedRotation cleared");

	// BODY_MODE_KINEMATIC => b2_kinematicBody & contact recycling disabled (prevents character ghost contacts)
	CHECK(apply_godot_body_mode(body, GODOT_BODY_MODE_KINEMATIC), "apply KINEMATIC");
	CHECK(b2Body_GetType(body) == b2_kinematicBody, "KINEMATIC type");
	CHECK(b2Body_IsContactRecyclingEnabled(body) == false, "KINEMATIC disables contact recycling");

	// BODY_MODE_STATIC => b2_staticBody
	CHECK(apply_godot_body_mode(body, GODOT_BODY_MODE_STATIC), "apply STATIC");
	CHECK(b2Body_GetType(body) == b2_staticBody, "STATIC type");

	b2DestroyWorld(world);
}

int main() {
	RUN_TEST(test_end_to_end_simulation);
	RUN_TEST(test_box2d_main_port_rigid_linear_regression);
	TEST_SUMMARY("native_simulation_regression_test");
}
