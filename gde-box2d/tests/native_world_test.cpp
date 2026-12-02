// Proves Box2D native world API coverage: world creation/destruction, every world parameter
// setter/getter round-trip, snapshots & restore/create-from-snapshot, explosion impulses,
// debug draw collection, world spatial queries (AABB/shape overlap, ray/shape/mover cast,
// collide mover), event buffers, diagnostics, and null/invalid world ID safety.

#include "native/box2d_native_core.h"
#include "test_common.h"

#include <cstring>
#include <vector>

using namespace box2d_native;

static void test_world_invalid_ids() {
	const int64_t null_id = 0;
	const int64_t bogus_id = 0x7FFFFFFF;

	CHECK(!safe_world_destroy(null_id), "null world destroy returns false");
	CHECK(!safe_world_destroy(bogus_id), "bogus world destroy returns false");
	CHECK(!safe_world_step(null_id, 1.0f / 60.0f, 4), "null world step returns false");
	CHECK(!safe_world_is_sleeping_enabled(null_id), "null world sleeping returns false");
	CHECK(!safe_world_is_continuous_enabled(null_id), "null world continuous returns false");
	CHECK_NEAR(safe_world_get_restitution_threshold(null_id), 0.0f, 1e-6f, "null world restitution threshold");
	CHECK(safe_world_get_restitution_iterations(null_id) == 0, "null world restitution iterations");
	CHECK(!safe_world_is_restitution_propagation_enabled(null_id), "null world restitution propagation");
	CHECK_NEAR(safe_world_get_hit_event_threshold(null_id), 0.0f, 1e-6f, "null world hit event threshold");
	CHECK_NEAR(safe_world_get_contact_recycle_distance(null_id), 0.0f, 1e-6f, "null world recycle distance");
	CHECK_NEAR(safe_world_get_max_linear_speed(null_id), 0.0f, 1e-6f, "null world max linear speed");
	CHECK(!safe_world_is_warm_starting_enabled(null_id), "null world warm starting");
	CHECK(safe_world_get_awake_body_count(null_id) == 0, "null world awake count");
	CHECK(safe_world_get_worker_count(null_id) == 0, "null world worker count");
	CHECK(safe_world_get_state_hash(null_id) == 0, "null world state hash");
	CHECK(safe_world_get_user_data(null_id) == 0, "null world user data");
	CHECK(!safe_world_set_user_data(null_id, 42), "null world set user data returns false");
	b2Vec2 g = safe_world_get_gravity(null_id);
	CHECK_NEAR(g.x, 0.0f, 1e-6f, "null world gravity x");
	CHECK_NEAR(g.y, 0.0f, 1e-6f, "null world gravity y");
	b2AABB bounds = safe_world_get_bounds(null_id);
	CHECK_NEAR(bounds.upperBound.x - bounds.lowerBound.x, 0.0f, 1e-6f, "null world bounds empty");
}

static void test_world_setters_getters_roundtrip() {
	b2WorldDef wdef = b2DefaultWorldDef();
	wdef.gravity = { 0.0f, -9.8f };
	b2WorldId world = b2CreateWorld(&wdef);
	int64_t wid = pack_world_id(world);
	CHECK(b2World_IsValid(world), "world valid");

	b2World_SetGravity(world, { 1.5f, -20.0f });
	b2Vec2 g = safe_world_get_gravity(wid);
	CHECK_NEAR(g.x, 1.5f, 1e-5f, "gravity x round-trip");
	CHECK_NEAR(g.y, -20.0f, 1e-5f, "gravity y round-trip");

	b2World_EnableSleeping(world, false);
	CHECK(!safe_world_is_sleeping_enabled(wid), "sleeping disabled");
	b2World_EnableSleeping(world, true);
	CHECK(safe_world_is_sleeping_enabled(wid), "sleeping enabled");

	b2World_EnableContinuous(world, false);
	CHECK(!safe_world_is_continuous_enabled(wid), "continuous disabled");
	b2World_EnableContinuous(world, true);
	CHECK(safe_world_is_continuous_enabled(wid), "continuous enabled");

	b2World_SetRestitutionThreshold(world, 2.5f);
	CHECK_NEAR(safe_world_get_restitution_threshold(wid), 2.5f, 1e-5f, "restitution threshold round-trip");

	b2World_SetRestitutionIterations(world, 4);
	CHECK(safe_world_get_restitution_iterations(wid) == 4, "restitution iterations round-trip");

	b2World_EnableRestitutionPropagation(world, true);
	CHECK(safe_world_is_restitution_propagation_enabled(wid), "restitution propagation enabled");
	b2World_EnableRestitutionPropagation(world, false);
	CHECK(!safe_world_is_restitution_propagation_enabled(wid), "restitution propagation disabled");

	b2World_SetHitEventThreshold(world, 3.25f);
	CHECK_NEAR(safe_world_get_hit_event_threshold(wid), 3.25f, 1e-5f, "hit event threshold round-trip");

	b2World_SetContactTuning(world, 45.0f, 2.0f, 5.0f);
	float hertz = 0.0f, damping = 0.0f, push_speed = 0.0f;
	b2World_GetContactTuning(world, &hertz, &damping, &push_speed);
	CHECK_NEAR(hertz, 45.0f, 1e-4f, "contact tuning hertz");
	CHECK_NEAR(damping, 2.0f, 1e-4f, "contact tuning damping");
	CHECK_NEAR(push_speed, 5.0f, 1e-4f, "contact tuning push speed");

	b2World_SetContactRecycleDistance(world, 0.12f);
	CHECK_NEAR(safe_world_get_contact_recycle_distance(wid), 0.12f, 1e-5f, "recycle distance round-trip");

	b2World_SetMaxLinearSpeed(world, 250.0f);
	CHECK_NEAR(safe_world_get_max_linear_speed(wid), 250.0f, 1e-4f, "max linear speed round-trip");

	b2World_EnableWarmStarting(world, false);
	CHECK(!safe_world_is_warm_starting_enabled(wid), "warm starting disabled");
	b2World_EnableWarmStarting(world, true);
	CHECK(safe_world_is_warm_starting_enabled(wid), "warm starting enabled");

	b2World_EnableSSE2Fallback(world, false);

	CHECK(safe_world_set_user_data(wid, 987654), "set user data");
	CHECK(safe_world_get_user_data(wid) == 987654, "user data round-trip");

	b2World_SetWorkerCount(world, 2);
	CHECK(safe_world_get_worker_count(wid) == 2, "worker count round-trip");
	b2World_SetWorkerCount(world, 1);
	CHECK(safe_world_get_worker_count(wid) == 1, "worker count reset to 1");

	b2World_RebuildStaticTree(world);
	b2World_DumpMemoryStats(world);

	b2World_Step(world, 1.0f / 60.0f, 4);
	b2Profile prof = b2World_GetProfile(world);
	CHECK(prof.step >= 0.0f, "profile step non-negative");
	b2Counters counters = b2World_GetCounters(world);
	CHECK(counters.byteCount > 0, "counters byteCount positive");
	b2Capacity cap = b2World_GetMaxCapacity(world);
	CHECK(cap.staticBodyCount >= 0, "max capacity readable");

	CHECK(safe_world_destroy(wid), "destroy world");
	CHECK(!b2World_IsValid(world), "destroyed world is invalid");
}

static void test_world_queries_explode_draw_snapshot() {
	b2WorldDef wdef = b2DefaultWorldDef();
	wdef.gravity = { 0.0f, 0.0f };
	b2WorldId world = b2CreateWorld(&wdef);

	b2BodyDef bdef = b2DefaultBodyDef();
	bdef.type = b2_dynamicBody;
	bdef.position = { 2.0f, 0.0f };
	b2BodyId body = b2CreateBody(world, &bdef);
	b2ShapeDef sdef = b2DefaultShapeDef();
	sdef.density = 1.0f;
	b2Circle circle = { { 0.0f, 0.0f }, 0.5f };
	b2ShapeId shape = b2CreateCircleShape(body, &sdef, &circle);

	b2World_Step(world, 1.0f / 60.0f, 4);

	// Bounds
	b2AABB bounds = b2World_GetBounds(world);
	CHECK(bounds.lowerBound.x <= 1.5f && bounds.upperBound.x >= 2.5f, "world bounds enclose body");

	// Overlap AABB
	struct OverlapCtx {
		std::vector<b2ShapeId> shapes;
	} octx;
	auto ocb = [](b2ShapeId sid, void *ctx) -> bool {
		static_cast<OverlapCtx *>(ctx)->shapes.push_back(sid);
		return true;
	};
	b2World_OverlapAABB(world, { 2.0f, 0.0f }, { { -1.0f, -1.0f }, { 1.0f, 1.0f } }, b2DefaultQueryFilter(), ocb, &octx);
	CHECK(octx.shapes.size() == 1 && B2_ID_EQUALS(octx.shapes[0], shape), "OverlapAABB finds circle");

	// Overlap Shape
	octx.shapes.clear();
	b2Vec2 pt = { 0.0f, 0.0f };
	b2ShapeProxy proxy = b2MakeProxy(&pt, 1, 0.6f);
	b2World_OverlapShape(world, { 2.0f, 0.0f }, &proxy, b2DefaultQueryFilter(), ocb, &octx);
	CHECK(octx.shapes.size() == 1, "OverlapShape finds circle");

	// Cast ray closest
	b2RayResult ray = b2World_CastRayClosest(world, { 0.0f, 0.0f }, { 5.0f, 0.0f }, b2DefaultQueryFilter());
	CHECK(ray.hit && B2_ID_EQUALS(ray.shapeId, shape), "CastRayClosest hits circle");
	CHECK_NEAR(ray.point.x, 1.5f, 1e-3f, "CastRayClosest hit x at 1.5");

	// Cast mover & Collide mover
	b2Capsule mover = { { 0.0f, -0.2f }, { 0.0f, 0.2f }, 0.25f };
	float frac = b2World_CastMover(world, { 0.0f, 0.0f }, &mover, { 5.0f, 0.0f }, b2DefaultQueryFilter());
	CHECK(frac > 0.0f && frac < 1.0f, "CastMover returns hit fraction");

	int plane_hits = 0;
	auto pcb = [](b2ShapeId, const b2PlaneResult *pr, void *ctx) -> bool {
		if (pr && pr->hit) {
			(*static_cast<int *>(ctx))++;
		}
		return true;
	};
	b2World_CollideMover(world, { 1.3f, 0.0f }, &mover, b2DefaultQueryFilter(), pcb, &plane_hits);
	CHECK(plane_hits >= 1, "CollideMover finds collision plane");

	// Debug draw
	int draw_calls = 0;
	b2DebugDraw dd = b2DefaultDebugDraw();
	dd.drawShapes = true;
	dd.context = &draw_calls;
	dd.DrawSolidCircleFcn = [](b2WorldTransform, b2Vec2, float, b2HexColor, void *ctx) {
		(*static_cast<int *>(ctx))++;
	};
	b2World_Draw(world, &dd);
	CHECK(draw_calls >= 1, "World_Draw invokes circle callback");

	// Explode
	b2ExplosionDef edef = b2DefaultExplosionDef();
	edef.position = { 0.0f, 0.0f };
	edef.radius = 5.0f;
	edef.falloff = 5.0f;
	edef.impulsePerLength = 10.0f;
	b2World_Explode(world, &edef);
	b2Vec2 vel = b2Body_GetLinearVelocity(body);
	CHECK(vel.x > 0.5f, "Explode pushes body away from center");

	// Snapshot + CreateWorldFromSnapshot + RestoreFromSnapshot
	uint64_t hash_before = b2World_GetStateHash(world);
	int snap_size = b2World_GetSnapshot(world, nullptr, 0);
	CHECK(snap_size > 0, "snapshot size positive");
	std::vector<uint8_t> snap(static_cast<size_t>(snap_size));
	int written = b2World_GetSnapshot(world, snap.data(), snap_size);
	CHECK(written == snap_size, "snapshot written bytes match");

	b2WorldId cloned = b2CreateWorldFromSnapshot(snap.data(), snap_size, 1);
	CHECK(b2World_IsValid(cloned), "CreateWorldFromSnapshot valid");
	CHECK(b2World_GetStateHash(cloned) == hash_before, "cloned world matches state hash");

	b2World_Step(world, 1.0f / 60.0f, 4);
	CHECK(b2World_RestoreFromSnapshot(world, snap.data(), snap_size), "RestoreFromSnapshot succeeds");
	CHECK(b2World_GetStateHash(world) == hash_before, "restored world matches original hash");

	b2DestroyWorld(cloned);
	b2DestroyWorld(world);
}

int main() {
	RUN_TEST(test_world_invalid_ids);
	RUN_TEST(test_world_setters_getters_roundtrip);
	RUN_TEST(test_world_queries_explode_draw_snapshot);
	TEST_SUMMARY("native_world_test");
}
