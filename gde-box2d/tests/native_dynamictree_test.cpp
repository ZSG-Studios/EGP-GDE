// Proves Box2D native dynamic tree API coverage: tree lifecycle, proxy create/move/destroy,
// category bits & user data round-trip, AABB overlap (filtered and unfiltered), ray cast,
// box cast, tree diagnostics (height, area ratio, root bounds, proxy count, byte count,
// validate), asserting exact expected proxies on every query.

#include "native/box2d_native_core.h"
#include "test_common.h"

#include <algorithm>
#include <vector>

using namespace box2d_native;

static void test_dynamictree_crud_and_queries() {
	b2DynamicTree *tree = b2CreateDynamicTree(8);
	CHECK(tree != nullptr, "CreateDynamicTree succeeds");
	CHECK(b2DynamicTree_GetProxyCount(tree) == 0, "initial proxy count 0");

	int p1 = b2CreateTreeProxy(tree, { { 0.0f, 0.0f }, { 2.0f, 2.0f } }, 0x1, 101);
	int p2 = b2CreateTreeProxy(tree, { { 5.0f, 0.0f }, { 7.0f, 2.0f } }, 0x2, 202);
	int p3 = b2CreateTreeProxy(tree, { { 10.0f, 10.0f }, { 12.0f, 12.0f } }, 0x1, 303);

	CHECK(b2DynamicTree_GetProxyCount(tree) == 3, "proxy count == 3");
	CHECK(b2DynamicTree_GetUserData(tree, p1) == 101, "p1 user data == 101");
	CHECK(b2DynamicTree_GetCategoryBits(tree, p2) == 0x2, "p2 category bits == 0x2");

	// Category bits setter round-trip
	b2DynamicTree_SetCategoryBits(tree, p2, 0x4);
	CHECK(b2DynamicTree_GetCategoryBits(tree, p2) == 0x4, "p2 category bits updated to 0x4");

	// Bounds & diagnostics
	b2AABB b1 = b2DynamicTree_GetProxyBounds(tree, p1);
	CHECK(b1.lowerBound.x <= 0.0f && b1.upperBound.x >= 2.0f, "p1 bounds enclose [0,2]");
	b2AABB root = b2DynamicTree_GetRootBounds(tree);
	CHECK(root.lowerBound.x <= 0.0f && root.upperBound.x >= 12.0f, "root bounds enclose all proxies");
	CHECK(b2DynamicTree_GetHeight(tree) >= 1, "tree height >= 1");
	CHECK(b2DynamicTree_GetAreaRatio(tree) > 0.0f, "area ratio > 0");
	CHECK(b2DynamicTree_GetByteCount(tree) > 0, "byte count > 0");
	b2DynamicTree_Validate(tree);

	// OverlapAABB with mask filter (only category 0x1)
	std::vector<uint64_t> found;
	auto ocb = [](int, uint64_t ud, void *ctx) -> bool {
		static_cast<std::vector<uint64_t> *>(ctx)->push_back(ud);
		return true;
	};
	b2TreeStats s1 = b2DynamicTree_OverlapAABB(tree, { { -1.0f, -1.0f }, { 8.0f, 3.0f } }, 0x1, ocb, &found);
	CHECK(s1.leafVisits >= 1, "OverlapAABB visits leaves");
	CHECK(found.size() == 1 && found[0] == 101, "masked OverlapAABB returns only p1 (101)");

	// OverlapAABBAll (unfiltered: should return both p1 and p2)
	found.clear();
	b2DynamicTree_OverlapAABBAll(tree, { { -1.0f, -1.0f }, { 8.0f, 3.0f } }, ocb, &found);
	std::sort(found.begin(), found.end());
	CHECK(found.size() == 2 && found[0] == 101 && found[1] == 202, "OverlapAABBAll returns p1 and p2");

	// CastRay across x=[ -2 .. 10 ] at y=1 -> hits p1 and p2, not p3
	found.clear();
	b2RayCastInput ray = { { -2.0f, 1.0f }, { 12.0f, 0.0f }, 1.0f };
	auto rcb = [](const b2RayCastInput *in, int, uint64_t ud, void *ctx) -> float {
		static_cast<std::vector<uint64_t> *>(ctx)->push_back(ud);
		return in->maxFraction;
	};
	b2DynamicTree_CastRay(tree, &ray, UINT64_MAX, rcb, &found);
	std::sort(found.begin(), found.end());
	CHECK(found.size() == 2 && found[0] == 101 && found[1] == 202, "CastRay hits p1 and p2");

	// CastBox sweeping a 1x1 box from (-2, 0.5) along (+12, 0) -> hits p1 and p2
	found.clear();
	b2BoxCastInput bci = { { { -2.0f, 0.5f }, { -1.0f, 1.5f } }, { 12.0f, 0.0f }, 1.0f };
	auto bcb = [](const b2BoxCastInput *in, int, uint64_t ud, void *ctx) -> float {
		static_cast<std::vector<uint64_t> *>(ctx)->push_back(ud);
		return in->maxFraction;
	};
	b2DynamicTree_CastBox(tree, &bci, UINT64_MAX, bcb, &found);
	std::sort(found.begin(), found.end());
	CHECK(found.size() == 2 && found[0] == 101 && found[1] == 202, "CastBox hits p1 and p2");

	// Move p3 into the query region and verify it now overlaps
	b2DynamicTree_MoveProxy(tree, p3, { { 1.0f, 1.0f }, { 3.0f, 3.0f } });
	found.clear();
	b2DynamicTree_OverlapAABB(tree, { { 0.5f, 0.5f }, { 2.5f, 2.5f } }, 0x1, ocb, &found);
	std::sort(found.begin(), found.end());
	CHECK(found.size() == 2 && found[0] == 101 && found[1] == 303, "moved p3 overlaps query region");

	// Destroy proxy and verify count drops
	b2DestroyTreeProxy(tree, p2);
	CHECK(b2DynamicTree_GetProxyCount(tree) == 2, "proxy count == 2 after destroy");
	b2DynamicTree_Validate(tree);

	b2DestroyDynamicTree(tree);
}

int main() {
	RUN_TEST(test_dynamictree_crud_and_queries);
	TEST_SUMMARY("native_dynamictree_test");
}
