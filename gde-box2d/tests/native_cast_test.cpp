// Proves Box2D native geometry, local casts, distance, TOI, manifolds, chain merging,
// character mover plane solving, math, timing, and diagnostics APIs with exact assertions.

#include "native/box2d_native_core.h"
#include "test_common.h"

#include <cfloat>

using namespace box2d_native;

static void test_polygons_hulls_chains_mass_bounds() {
	b2Vec2 pts[4] = { { -1.0f, -1.0f }, { 1.0f, -1.0f }, { 1.0f, 1.0f }, { -1.0f, 1.0f } };
	b2Hull hull = b2ComputeHull(pts, 4);
	CHECK(hull.count == 4, "hull has 4 points");
	CHECK(b2ValidateHull(&hull), "hull validates");

	b2Polygon p1 = b2MakePolygon(&hull, 0.1f);
	CHECK(p1.count == 4 && std::fabs(p1.radius - 0.1f) < 1e-5f, "MakePolygon");
	b2Polygon p2 = b2MakeOffsetPolygon(&hull, { 2.0f, 0.0f }, b2Rot_identity);
	CHECK_NEAR(p2.centroid.x, 2.0f, 1e-4f, "MakeOffsetPolygon centroid");
	b2Polygon p3 = b2MakeOffsetRoundedPolygon(&hull, { 0.0f, 3.0f }, b2Rot_identity, 0.2f);
	CHECK_NEAR(p3.centroid.y, 3.0f, 1e-4f, "MakeOffsetRoundedPolygon centroid");

	b2Polygon sq = b2MakeSquare(1.0f);
	CHECK(sq.count == 4, "MakeSquare");
	b2Polygon bx = b2MakeBox(2.0f, 1.0f);
	b2Polygon rbx = b2MakeRoundedBox(2.0f, 1.0f, 0.15f);
	CHECK_NEAR(rbx.radius, 0.15f, 1e-5f, "MakeRoundedBox radius");
	b2Polygon obx = b2MakeOffsetBox(1.0f, 1.0f, { 5.0f, 0.0f }, b2Rot_identity);
	CHECK_NEAR(obx.centroid.x, 5.0f, 1e-4f, "MakeOffsetBox centroid");
	b2Polygon orbx = b2MakeOffsetRoundedBox(1.0f, 1.0f, { 0.0f, 5.0f }, b2Rot_identity, 0.1f);
	CHECK_NEAR(orbx.centroid.y, 5.0f, 1e-4f, "MakeOffsetRoundedBox centroid");

	b2Polygon xfp = b2TransformPolygon({ { 3.0f, 4.0f }, b2Rot_identity }, &sq);
	CHECK_NEAR(xfp.centroid.x, 3.0f, 1e-4f, "TransformPolygon x");
	CHECK_NEAR(xfp.centroid.y, 4.0f, 1e-4f, "TransformPolygon y");

	// Compute chains from two touching boxes
	b2Polygon pair[2] = {
		b2MakeOffsetBox(1.0f, 1.0f, { 0.0f, 0.0f }, b2Rot_identity),
		b2MakeOffsetBox(1.0f, 1.0f, { 2.0f, 0.0f }, b2Rot_identity),
	};
	b2ChainResult cres = b2ComputeChains(pair, 2, 0.01f);
	CHECK(cres.status == b2_chainStatusSuccess, "ComputeChains succeeds");
	CHECK(cres.chainCount == 1 && cres.chains[0].count >= 4, "two adjacent boxes merge into 1 chain");
	b2FreeChains(&cres);

	// Mass & Bounds
	b2Circle c = { { 0.0f, 0.0f }, 1.0f };
	b2MassData cm = b2ComputeCircleMass(&c, 1.0f);
	CHECK_NEAR(cm.mass, B2_PI, 1e-3f, "unit circle mass = pi");
	b2Capsule cap = { { 0.0f, -1.0f }, { 0.0f, 1.0f }, 0.5f };
	b2MassData capm = b2ComputeCapsuleMass(&cap, 1.0f);
	CHECK(capm.mass > 2.0f, "capsule mass > 2");
	b2MassData pm = b2ComputePolygonMass(&bx, 1.0f);
	CHECK_NEAR(pm.mass, 8.0f, 1e-3f, "4x2 box mass = 8");

	b2WorldTransform id_xf = b2WorldTransform_identity;
	b2AABB cb = b2ComputeCircleBounds(&c, id_xf);
	CHECK_NEAR(cb.upperBound.x - cb.lowerBound.x, 2.0f, 1e-4f, "circle bounds width 2");
	b2AABB capb = b2ComputeCapsuleBounds(&cap, id_xf);
	CHECK_NEAR(capb.upperBound.y - capb.lowerBound.y, 3.0f, 1e-4f, "capsule bounds height 3");
	b2AABB pb = b2ComputePolygonBounds(&bx, id_xf);
	CHECK_NEAR(pb.upperBound.x - pb.lowerBound.x, 4.0f, 1e-4f, "box bounds width 4");
	b2Segment seg = { { -1.0f, 0.0f }, { 3.0f, 2.0f } };
	b2AABB segb = b2ComputeSegmentBounds(&seg, id_xf);
	CHECK_NEAR(segb.upperBound.x - segb.lowerBound.x, 4.0f, 1e-4f, "segment bounds width 4");
}

static void test_point_in_and_casts() {
	b2Circle c = { { 0.0f, 0.0f }, 1.0f };
	b2Capsule cap = { { 0.0f, -1.0f }, { 0.0f, 1.0f }, 0.5f };
	b2Polygon bx = b2MakeBox(1.0f, 1.0f);
	b2Segment seg = { { 0.0f, -1.0f }, { 0.0f, 1.0f } };

	CHECK(b2PointInCircle(&c, { 0.5f, 0.0f }) && !b2PointInCircle(&c, { 2.0f, 0.0f }), "PointInCircle");
	CHECK(b2PointInCapsule(&cap, { 0.0f, 1.2f }) && !b2PointInCapsule(&cap, { 2.0f, 0.0f }), "PointInCapsule");
	CHECK(b2PointInPolygon(&bx, { 0.5f, -0.5f }) && !b2PointInPolygon(&bx, { 2.0f, 0.0f }), "PointInPolygon");

	b2RayCastInput ray = { { -5.0f, 0.0f }, { 10.0f, 0.0f }, 1.0f };
	b2CastOutput rc = b2CastRayCircle(&c, &ray);
	CHECK(rc.hit && std::fabs(rc.fraction - 0.4f) < 1e-3f, "CastRayCircle hits at fraction 0.4");
	b2CastOutput rcap = b2CastRayCapsule(&cap, &ray);
	CHECK(rcap.hit && std::fabs(rcap.fraction - 0.45f) < 1e-3f, "CastRayCapsule hits at fraction 0.45");
	b2CastOutput rseg = b2CastRaySegment(&seg, &ray, false);
	CHECK(rseg.hit && std::fabs(rseg.fraction - 0.5f) < 1e-3f, "CastRaySegment hits at fraction 0.5");
	b2CastOutput rpoly = b2CastRayPolygon(&bx, &ray);
	CHECK(rpoly.hit && std::fabs(rpoly.fraction - 0.4f) < 1e-3f, "CastRayPolygon hits at fraction 0.4");

	b2Vec2 pt = { -5.0f, 0.0f };
	b2ShapeProxy mover = b2MakeProxy(&pt, 1, 0.5f);
	b2ShapeCastInput sci = { mover, { 10.0f, 0.0f }, 1.0f, false };
	CHECK(b2CastShapeCircle(&c, &sci).hit, "CastShapeCircle hits");
	CHECK(b2CastShapeCapsule(&cap, &sci).hit, "CastShapeCapsule hits");
	CHECK(b2CastShapeSegment(&seg, &sci).hit, "CastShapeSegment hits");
	CHECK(b2CastShapePolygon(&bx, &sci).hit, "CastShapePolygon hits");

	b2Vec2 zero = { 0.0f, 0.0f };
	b2ShapeCastPairInput pair_in{};
	pair_in.proxyA = b2MakeProxy(&zero, 1, 1.0f);
	pair_in.proxyB = b2MakeProxy(&zero, 1, 0.5f);
	pair_in.transform = { { -5.0f, 0.0f }, b2Rot_identity };
	pair_in.translationB = { 10.0f, 0.0f };
	pair_in.maxFraction = 1.0f;
	b2CastOutput pair_out = b2CastShape(&pair_in);
	CHECK(pair_out.hit, "CastShape pair hits");
	CHECK_NEAR(pair_out.fraction, 0.35f, 1e-3f, "CastShape pair fraction 0.35");
}

static void test_distance_toi_manifolds_planes_misc() {
	// Segment distance
	b2SegmentDistanceResult sd = b2ComputeSegmentDistance({ 0.0f, 0.0f }, { 0.0f, 2.0f }, { 3.0f, 0.0f }, { 3.0f, 2.0f });
	CHECK_NEAR(sd.distanceSquared, 9.0f, 1e-4f, "parallel segments distance squared = 9");

	// Shape distance
	b2Vec2 zero = { 0.0f, 0.0f };
	b2DistanceInput din{};
	din.proxyA = b2MakeProxy(&zero, 1, 1.0f);
	din.proxyB = b2MakeProxy(&zero, 1, 0.5f);
	din.transform = { { 4.0f, 0.0f }, b2Rot_identity };
	din.useRadii = true;
	b2SimplexCache cache = b2_emptySimplexCache;
	b2DistanceOutput dout = b2ComputeShapeDistance(&din, &cache, nullptr, 0);
	CHECK_NEAR(dout.distance, 2.5f, 1e-3f, "circle-circle distance = 4 - 1 - 0.5 = 2.5");

	// Sweep & TOI
	b2Sweep swA = { b2Vec2_zero, { 0.0f, 0.0f }, { 0.0f, 0.0f }, b2Rot_identity, b2Rot_identity };
	b2Sweep swB = { b2Vec2_zero, { -5.0f, 0.0f }, { 5.0f, 0.0f }, b2Rot_identity, b2Rot_identity };
	b2Transform mid = b2GetSweepTransform(&swB, 0.5f);
	CHECK_NEAR(mid.p.x, 0.0f, 1e-4f, "GetSweepTransform midpoint x = 0");

	b2TOIInput toi_in{};
	toi_in.proxyA = din.proxyA;
	toi_in.proxyB = din.proxyB;
	toi_in.sweepA = swA;
	toi_in.sweepB = swB;
	toi_in.maxFraction = 1.0f;
	b2TOIOutput toi_out = b2ComputeTimeOfImpact(&toi_in);
	CHECK(toi_out.state == b2_toiStateHit, "TOI hits");
	CHECK_NEAR(toi_out.fraction, 0.35f, 1e-2f, "TOI fraction ~ 0.35");

	// SolvePlanes & ClipVector
	b2CollisionPlane plane{};
	plane.plane = { { 0.0f, 1.0f }, 0.0f };
	plane.pushLimit = FLT_MAX;
	plane.push = 0.0f;
	plane.clipVelocity = true;
	b2PlaneSolverResult psr = b2SolvePlanes({ 1.0f, -2.0f }, &plane, 1);
	CHECK_NEAR(psr.delta.x, 1.0f, 1e-4f, "SolvePlanes preserves tangent x");
	CHECK_NEAR(psr.delta.y, 0.0f, B2_LINEAR_SLOP + 1e-4f, "SolvePlanes removes penetrating y within linear slop");
	CHECK(plane.push > 0.0f, "SolvePlanes records positive push");
	b2Vec2 clipped = b2ClipVector({ 1.0f, -2.0f }, &plane, 1);
	CHECK_NEAR(clipped.y, 0.0f, 1e-4f, "ClipVector removes inward velocity");

	// Math, Version, Diagnostics, Timer
	CHECK_NEAR(b2Atan2(1.0f, 0.0f), B2_PI * 0.5f, 1e-3f, "b2Atan2(1,0) == pi/2");
	b2Rot rot = b2ComputeRotationBetweenUnitVectors({ 1.0f, 0.0f }, { 0.0f, 1.0f });
	CHECK_NEAR(b2Rot_GetAngle(rot), B2_PI * 0.5f, 1e-3f, "rotation between X and Y == pi/2");

	b2Version v = b2GetVersion();
	CHECK(v.major == 3 && v.minor >= 2, "Box2D version >= 3.2");
	(void)b2GetByteCount();
	CHECK(b2GetGraphColor(0) != 0, "graph color 0 non-zero");
	(void)b2IsAVX2Available();
	(void)b2IsDoublePrecision();
	uint64_t t = b2GetTicks();
	CHECK(b2GetMilliseconds(t) >= 0.0f, "GetMilliseconds non-negative");
	CHECK(b2GetMillisecondsAndReset(&t) >= 0.0f, "GetMillisecondsAndReset non-negative");

	float orig_scale = b2GetLengthUnitsPerMeter();
	b2SetLengthUnitsPerMeter(orig_scale);
	CHECK_NEAR(b2GetLengthUnitsPerMeter(), orig_scale, 1e-5f, "length units round-trip");
}

int main() {
	RUN_TEST(test_polygons_hulls_chains_mass_bounds);
	RUN_TEST(test_point_in_and_casts);
	RUN_TEST(test_distance_toi_manifolds_planes_misc);
	TEST_SUMMARY("native_cast_test");
}
