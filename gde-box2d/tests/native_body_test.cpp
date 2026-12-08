// Proves Box2D native body API coverage: creation/destruction, every body getter/setter
// round-trip (type, name, user data, transform/position/rotation, local/world point & vector,
// velocities, target transform, forces/torques/clear_forces/impulses, mass data, damping,
// gravity scale, sleep/wake/wake_touching, safety factor, enable/disable, fixed rotation,
// bullet, contact recycling, event toggles, bounds, extents), and null/invalid body ID safety.

#include "native/box2d_native_core.h"
#include "test_common.h"

#include <cstring>
#include <limits>

using namespace box2d_native;

static void test_near_assertion_boundaries() {
	const double nan = std::numeric_limits<double>::quiet_NaN();
	const double infinity = std::numeric_limits<double>::infinity();
	CHECK(test_is_near(3.0, 3.0, 0.0), "exact values accept zero tolerance");
	CHECK(test_is_near(3.25, 3.0, 0.5), "finite values inside tolerance pass");
	CHECK(test_is_near(3.5, 3.0, 0.5), "inclusive tolerance boundary passes");
	CHECK(!test_is_near(3.75, 3.0, 0.5), "finite values outside tolerance fail");
	CHECK(!test_is_near(nan, 3.0, 0.5), "NaN actual fails");
	CHECK(!test_is_near(3.0, nan, 0.5), "NaN expected fails");
	CHECK(!test_is_near(nan, nan, 0.5), "two NaN operands fail");
	CHECK(!test_is_near(infinity, 3.0, 0.5), "infinite actual fails");
	CHECK(!test_is_near(3.0, -infinity, 0.5), "infinite expected fails");
	CHECK(!test_is_near(infinity, infinity, 0.5), "matching infinities fail");
	CHECK(!test_is_near(3.0, 3.0, nan), "NaN tolerance fails");
	CHECK(!test_is_near(3.0, 3.0, infinity), "infinite tolerance fails");
	CHECK(!test_is_near(3.0, 3.0, -0.5), "negative tolerance fails");

	int actual_calls = 0, expected_calls = 0, tolerance_calls = 0;
	CHECK_NEAR((++actual_calls, 3.25), (++expected_calls, 3.0), (++tolerance_calls, 0.5),
			"macro uses the finite predicate");
	CHECK(actual_calls == 1 && expected_calls == 1 && tolerance_calls == 1,
			"macro evaluates each argument once");
}

static void test_body_invalid_ids() {
	const int64_t null_id = 0;
	const int64_t bogus_id = 0x123456789LL;

	b2BodyId out;
	CHECK(!valid_body(null_id, out), "null body id invalid");
	CHECK(!valid_body(bogus_id, out), "bogus body id invalid");
	CHECK(safe_body_get_type(null_id) == static_cast<int>(b2_staticBody), "null body type default");
	CHECK_NEAR(safe_body_get_mass(null_id), 0.0f, 1e-6f, "null body mass 0");
	CHECK_NEAR(safe_body_get_rotational_inertia(null_id), 0.0f, 1e-6f, "null body inertia 0");
	CHECK_NEAR(safe_body_get_linear_damping(null_id), 0.0f, 1e-6f, "null body linear damping 0");
	CHECK_NEAR(safe_body_get_angular_damping(null_id), 0.0f, 1e-6f, "null body angular damping 0");
	CHECK_NEAR(safe_body_get_gravity_scale(null_id), 0.0f, 1e-6f, "null body gravity scale 0");
	CHECK(!safe_body_is_awake(null_id), "null body awake false");
	CHECK(!safe_body_is_sleeping_enabled(null_id), "null body sleep enabled false");
	CHECK_NEAR(safe_body_get_sleep_threshold(null_id), 0.0f, 1e-6f, "null body sleep threshold 0");
	CHECK_NEAR(safe_body_get_safety_factor(null_id), 0.0f, 1e-6f, "null body safety factor 0");
	CHECK(!safe_body_is_enabled(null_id), "null body enabled false");
	CHECK(!safe_body_is_fixed_rotation(null_id), "null body fixed rotation false");
	CHECK(!safe_body_is_bullet(null_id), "null body bullet false");
	CHECK(!safe_body_is_contact_recycling_enabled(null_id), "null body contact recycling false");
	CHECK(safe_body_get_world(null_id) == 0, "null body world 0");
	CHECK_NEAR(safe_body_get_min_extent(null_id), 0.0f, 1e-6f, "null body min extent 0");
	CHECK_NEAR(safe_body_get_max_extent(null_id), 0.0f, 1e-6f, "null body max extent 0");
	CHECK_NEAR(safe_body_get_max_extent_from_origin(null_id), 0.0f, 1e-6f, "null body max extent from origin 0");
}

static void test_body_setters_getters_roundtrip() {
	b2WorldDef wdef = b2DefaultWorldDef();
	wdef.gravity = { 0.0f, 0.0f };
	b2WorldId world = b2CreateWorld(&wdef);

	b2BodyDef bdef = b2DefaultBodyDef();
	bdef.type = b2_dynamicBody;
	bdef.position = { 3.0f, 4.0f };
	bdef.rotation = b2MakeRot(0.5f);
	b2BodyId body = b2CreateBody(world, &bdef);
	int64_t bid = pack_body_id(body);
	CHECK(b2Body_IsValid(body), "body valid");
	CHECK(safe_body_get_world(bid) == pack_world_id(world), "body world matches");

	b2ShapeDef sdef = b2DefaultShapeDef();
	sdef.density = 2.0f;
	b2Polygon box = b2MakeBox(1.0f, 2.0f);
	b2CreatePolygonShape(body, &sdef, &box);

	// Type round-trip
	b2Body_SetType(body, b2_kinematicBody);
	CHECK(safe_body_get_type(bid) == b2_kinematicBody, "type kinematic");
	b2Body_SetType(body, b2_dynamicBody);
	CHECK(safe_body_get_type(bid) == b2_dynamicBody, "type dynamic");

	// Name & user data
	b2Body_SetName(body, "player01");
	CHECK(std::strcmp(b2Body_GetName(body), "player01") == 0, "name round-trip");
	b2Body_SetUserData(body, reinterpret_cast<void *>(static_cast<intptr_t>(777)));
	CHECK(reinterpret_cast<intptr_t>(b2Body_GetUserData(body)) == 777, "user data round-trip");

	// Transform / local & world points & vectors
	b2Body_SetTransform(body, { 10.0f, 20.0f }, b2MakeRot(0.0f));
	b2Pos pos = b2Body_GetPosition(body);
	CHECK_NEAR(pos.x, 10.0f, 1e-5f, "pos x");
	CHECK_NEAR(pos.y, 20.0f, 1e-5f, "pos y");
	CHECK_NEAR(b2Rot_GetAngle(b2Body_GetRotation(body)), 0.0f, 1e-5f, "rot 0");
	b2Pos wp = b2Body_GetWorldPoint(body, { 1.0f, 2.0f });
	CHECK_NEAR(wp.x, 11.0f, 1e-5f, "world point x");
	CHECK_NEAR(wp.y, 22.0f, 1e-5f, "world point y");
	b2Vec2 lp = b2Body_GetLocalPoint(body, wp);
	CHECK_NEAR(lp.x, 1.0f, 1e-5f, "local point x");
	CHECK_NEAR(lp.y, 2.0f, 1e-5f, "local point y");
	b2Vec2 wv = b2Body_GetWorldVector(body, { 0.0f, 1.0f });
	CHECK_NEAR(wv.y, 1.0f, 1e-5f, "world vector y");
	b2Vec2 lv = b2Body_GetLocalVector(body, wv);
	CHECK_NEAR(lv.y, 1.0f, 1e-5f, "local vector y");

	// Velocities & point velocities
	b2Body_SetLinearVelocity(body, { 5.0f, -3.0f });
	b2Body_SetAngularVelocity(body, 2.0f);
	b2Vec2 vel = b2Body_GetLinearVelocity(body);
	CHECK_NEAR(vel.x, 5.0f, 1e-5f, "linear vel x");
	CHECK_NEAR(vel.y, -3.0f, 1e-5f, "linear vel y");
	CHECK_NEAR(b2Body_GetAngularVelocity(body), 2.0f, 1e-5f, "angular vel");
	b2Vec2 lpv = b2Body_GetLocalPointVelocity(body, { 0.0f, 0.0f });
	CHECK_NEAR(lpv.x, 5.0f, 1e-5f, "local point vel x");
	b2Vec2 wpv = b2Body_GetWorldPointVelocity(body, { 10.0f, 20.0f });
	CHECK_NEAR(wpv.x, 5.0f, 1e-5f, "world point vel x");

	// Target transform (kinematic)
	b2Body_SetType(body, b2_kinematicBody);
	b2WorldTransform target = { { 11.0f, 20.0f }, b2MakeRot(0.0f) };
	b2Body_SetTargetTransform(body, target, 0.5f, true);
	CHECK_NEAR(b2Body_GetLinearVelocity(body).x, 2.0f, 1e-4f, "target transform sets vel");
	b2Body_SetType(body, b2_dynamicBody);

	// Forces, clear forces, impulses
	b2Body_SetLinearVelocity(body, b2Vec2_zero);
	b2Body_SetAngularVelocity(body, 0.0f);
	b2Body_ApplyForce(body, { 100.0f, 0.0f }, { 10.0f, 20.0f }, true);
	b2Body_ApplyForceToCenter(body, { 50.0f, 0.0f }, true);
	b2Body_ApplyTorque(body, 10.0f, true);
	b2Body_ClearForces(body);
	b2World_Step(world, 1.0f / 60.0f, 4);
	CHECK_NEAR(b2Body_GetLinearVelocity(body).x, 0.0f, 1e-4f, "ClearForces prevents acceleration");

	b2Body_ApplyLinearImpulseToCenter(body, { 16.0f, 0.0f }, true);
	CHECK(b2Body_GetLinearVelocity(body).x > 0.5f, "linear impulse changes velocity");
	b2Body_ApplyAngularImpulse(body, 4.0f, true);
	CHECK(b2Body_GetAngularVelocity(body) > 0.0f, "angular impulse changes angular velocity");

	// Mass data
	CHECK(safe_body_get_mass(bid) > 0.0f, "mass > 0");
	CHECK(safe_body_get_rotational_inertia(bid) > 0.0f, "inertia > 0");
	b2MassData custom_md = { 5.0f, { 0.1f, -0.2f }, 12.0f };
	b2Body_SetMassData(body, custom_md);
	CHECK_NEAR(safe_body_get_mass(bid), 5.0f, 1e-4f, "custom mass round-trip");
	CHECK_NEAR(safe_body_get_rotational_inertia(bid), 12.0f, 1e-4f, "custom inertia round-trip");
	CHECK_NEAR(b2Body_GetLocalCenter(body).x, 0.1f, 1e-4f, "local center x");
	b2Body_UpdateMassFromShapes(body);
	CHECK_NEAR(safe_body_get_mass(bid), 16.0f, 1e-2f, "UpdateMassFromShapes recomputes 2*4*2=16");

	// Damping, gravity scale, sleep, safety factor, enable/disable, flags
	b2Body_SetLinearDamping(body, 0.4f);
	CHECK_NEAR(safe_body_get_linear_damping(bid), 0.4f, 1e-5f, "linear damping");
	b2Body_SetAngularDamping(body, 0.7f);
	CHECK_NEAR(safe_body_get_angular_damping(bid), 0.7f, 1e-5f, "angular damping");
	b2Body_SetGravityScale(body, 2.5f);
	CHECK_NEAR(safe_body_get_gravity_scale(bid), 2.5f, 1e-5f, "gravity scale");

	b2Body_EnableSleeping(body, false);
	CHECK(!safe_body_is_sleeping_enabled(bid), "sleep disabled");
	b2Body_EnableSleeping(body, true);
	CHECK(safe_body_is_sleeping_enabled(bid), "sleep enabled");
	b2Body_SetSleepThreshold(body, 0.25f);
	CHECK_NEAR(safe_body_get_sleep_threshold(bid), 0.25f, 1e-5f, "sleep threshold");
	b2Body_SetAwake(body, false);
	CHECK(!safe_body_is_awake(bid), "body put to sleep");
	b2Body_SetAwake(body, true);
	CHECK(safe_body_is_awake(bid), "body woken");
	b2Body_WakeTouching(body);

	b2Body_SetSafetyFactor(body, 0.2f);
	CHECK_NEAR(safe_body_get_safety_factor(bid), 0.2f, 1e-5f, "safety factor");

	b2Body_Disable(body);
	CHECK(!safe_body_is_enabled(bid), "body disabled");
	b2Body_Enable(body);
	CHECK(safe_body_is_enabled(bid), "body re-enabled");

	b2Body_SetFixedRotation(body, true);
	CHECK(safe_body_is_fixed_rotation(bid), "fixed rotation true");
	b2Body_SetFixedRotation(body, false);
	CHECK(!safe_body_is_fixed_rotation(bid), "fixed rotation false");

	b2Body_SetBullet(body, true);
	CHECK(safe_body_is_bullet(bid), "bullet true");
	b2Body_SetBullet(body, false);
	CHECK(!safe_body_is_bullet(bid), "bullet false");

	b2Body_EnableContactRecycling(body, false);
	CHECK(!safe_body_is_contact_recycling_enabled(bid), "contact recycling false");
	b2Body_EnableContactRecycling(body, true);
	CHECK(safe_body_is_contact_recycling_enabled(bid), "contact recycling true");

	b2Body_EnableContactEvents(body, true);
	b2Body_EnableHitEvents(body, true);

	// Bounds & extents
	b2AABB bounds = safe_body_compute_bounds(bid);
	CHECK(bounds.upperBound.x - bounds.lowerBound.x >= 1.9f, "bounds width >= 2");
	CHECK(safe_body_get_min_extent(bid) > 0.0f, "min extent > 0");
	CHECK(safe_body_get_max_extent(bid) > safe_body_get_min_extent(bid), "max > min extent");
	CHECK(safe_body_get_max_extent_from_origin(bid) > 0.0f, "max extent from origin > 0");

	b2DestroyBody(body);
	CHECK(!b2Body_IsValid(body), "destroyed body invalid");
	b2DestroyWorld(world);
}

int main() {
	RUN_TEST(test_near_assertion_boundaries);
	RUN_TEST(test_body_invalid_ids);
	RUN_TEST(test_body_setters_getters_roundtrip);
	TEST_SUMMARY("native_body_test");
}
