#include "box2d_native.h"

#include <godot_cpp/core/class_db.hpp>

using namespace box2d_native;

namespace {

struct TreeOverlapContext {
	Array proxies;
	int32_t max_results = 64;
};

bool tree_overlap_cb(int proxy_id, uint64_t user_data, void *context) {
	auto *ctx = static_cast<TreeOverlapContext *>(context);
	Dictionary d;
	d["proxy_id"] = proxy_id;
	d["user_data"] = static_cast<int64_t>(user_data);
	ctx->proxies.push_back(d);
	return ctx->max_results <= 0 || ctx->proxies.size() < ctx->max_results;
}

struct TreeRayContext {
	Array hits;
	int32_t max_results = 64;
};

float tree_ray_cb(const b2RayCastInput *input, int proxy_id, uint64_t user_data, void *context) {
	auto *ctx = static_cast<TreeRayContext *>(context);
	Dictionary d;
	d["proxy_id"] = proxy_id;
	d["user_data"] = static_cast<int64_t>(user_data);
	d["max_fraction"] = input->maxFraction;
	ctx->hits.push_back(d);
	if (ctx->max_results > 0 && ctx->hits.size() >= ctx->max_results) {
		return 0.0f;
	}
	return input->maxFraction;
}

float tree_box_cb(const b2BoxCastInput *input, int proxy_id, uint64_t user_data, void *context) {
	auto *ctx = static_cast<TreeRayContext *>(context);
	Dictionary d;
	d["proxy_id"] = proxy_id;
	d["user_data"] = static_cast<int64_t>(user_data);
	d["max_fraction"] = input->maxFraction;
	ctx->hits.push_back(d);
	if (ctx->max_results > 0 && ctx->hits.size() >= ctx->max_results) {
		return 0.0f;
	}
	return input->maxFraction;
}

} // namespace

Box2DNativeDynamicTree::~Box2DNativeDynamicTree() {
	destroy();
}

void Box2DNativeDynamicTree::create(int32_t p_proxy_capacity) {
	destroy();
	tree = b2CreateDynamicTree(p_proxy_capacity < 0 ? 0 : p_proxy_capacity);
}

void Box2DNativeDynamicTree::destroy() {
	if (tree) {
		b2DestroyDynamicTree(tree);
		tree = nullptr;
	}
}

bool Box2DNativeDynamicTree::is_valid() const {
	return tree != nullptr;
}

int32_t Box2DNativeDynamicTree::create_proxy(const Rect2 &p_aabb, int64_t p_category_bits, int64_t p_user_data) {
	if (!tree) {
		return B2_NULL_INDEX;
	}
	return b2CreateTreeProxy(tree, to_b2_aabb(p_aabb), static_cast<uint64_t>(p_category_bits), static_cast<uint64_t>(p_user_data));
}

void Box2DNativeDynamicTree::destroy_proxy(int32_t p_proxy_id) {
	if (tree && p_proxy_id >= 0) {
		b2DestroyTreeProxy(tree, p_proxy_id);
	}
}

void Box2DNativeDynamicTree::move_proxy(int32_t p_proxy_id, const Rect2 &p_aabb) {
	if (tree && p_proxy_id >= 0) {
		b2DynamicTree_MoveProxy(tree, p_proxy_id, to_b2_aabb(p_aabb));
	}
}

void Box2DNativeDynamicTree::set_category_bits(int32_t p_proxy_id, int64_t p_category_bits) {
	if (tree && p_proxy_id >= 0) {
		b2DynamicTree_SetCategoryBits(tree, p_proxy_id, static_cast<uint64_t>(p_category_bits));
	}
}

int64_t Box2DNativeDynamicTree::get_category_bits(int32_t p_proxy_id) const {
	if (!tree || p_proxy_id < 0) {
		return 0;
	}
	return static_cast<int64_t>(b2DynamicTree_GetCategoryBits(tree, p_proxy_id));
}

int64_t Box2DNativeDynamicTree::get_user_data(int32_t p_proxy_id) const {
	if (!tree || p_proxy_id < 0) {
		return 0;
	}
	return static_cast<int64_t>(b2DynamicTree_GetUserData(tree, p_proxy_id));
}

Rect2 Box2DNativeDynamicTree::get_proxy_bounds(int32_t p_proxy_id) const {
	if (!tree || p_proxy_id < 0) {
		return Rect2();
	}
	return from_b2_aabb(b2DynamicTree_GetProxyBounds(tree, p_proxy_id));
}

Dictionary Box2DNativeDynamicTree::overlap_aabb(const Rect2 &p_aabb, int64_t p_mask_bits, int32_t p_max_results) const {
	Dictionary out;
	if (!tree) {
		out["proxies"] = Array();
		out["node_visits"] = 0;
		out["leaf_visits"] = 0;
		return out;
	}
	TreeOverlapContext ctx;
	ctx.max_results = p_max_results;
	b2TreeStats stats = b2DynamicTree_OverlapAABB(tree, to_b2_aabb(p_aabb), static_cast<uint64_t>(p_mask_bits), tree_overlap_cb, &ctx);
	out["proxies"] = ctx.proxies;
	out["node_visits"] = stats.nodeVisits;
	out["leaf_visits"] = stats.leafVisits;
	return out;
}

Dictionary Box2DNativeDynamicTree::overlap_aabb_all(const Rect2 &p_aabb, int32_t p_max_results) const {
	Dictionary out;
	if (!tree) {
		out["proxies"] = Array();
		out["node_visits"] = 0;
		out["leaf_visits"] = 0;
		return out;
	}
	TreeOverlapContext ctx;
	ctx.max_results = p_max_results;
	b2TreeStats stats = b2DynamicTree_OverlapAABBAll(tree, to_b2_aabb(p_aabb), tree_overlap_cb, &ctx);
	out["proxies"] = ctx.proxies;
	out["node_visits"] = stats.nodeVisits;
	out["leaf_visits"] = stats.leafVisits;
	return out;
}

Dictionary Box2DNativeDynamicTree::cast_ray(const Vector2 &p_origin, const Vector2 &p_translation, float p_max_fraction, int64_t p_mask_bits, int32_t p_max_results) const {
	Dictionary out;
	if (!tree) {
		out["hits"] = Array();
		out["node_visits"] = 0;
		out["leaf_visits"] = 0;
		return out;
	}
	TreeRayContext ctx;
	ctx.max_results = p_max_results;
	b2RayCastInput input{ to_b2_vec2(p_origin), to_b2_vec2(p_translation), p_max_fraction };
	b2TreeStats stats = b2DynamicTree_CastRay(tree, &input, static_cast<uint64_t>(p_mask_bits), tree_ray_cb, &ctx);
	out["hits"] = ctx.hits;
	out["node_visits"] = stats.nodeVisits;
	out["leaf_visits"] = stats.leafVisits;
	return out;
}

Dictionary Box2DNativeDynamicTree::cast_box(const Rect2 &p_box, const Vector2 &p_translation, float p_max_fraction, int64_t p_mask_bits, int32_t p_max_results) const {
	Dictionary out;
	if (!tree) {
		out["hits"] = Array();
		out["node_visits"] = 0;
		out["leaf_visits"] = 0;
		return out;
	}
	TreeRayContext ctx;
	ctx.max_results = p_max_results;
	b2BoxCastInput input{ to_b2_aabb(p_box), to_b2_vec2(p_translation), p_max_fraction };
	b2TreeStats stats = b2DynamicTree_CastBox(tree, &input, static_cast<uint64_t>(p_mask_bits), tree_box_cb, &ctx);
	out["hits"] = ctx.hits;
	out["node_visits"] = stats.nodeVisits;
	out["leaf_visits"] = stats.leafVisits;
	return out;
}

int32_t Box2DNativeDynamicTree::get_height() const {
	return tree ? b2DynamicTree_GetHeight(tree) : 0;
}

float Box2DNativeDynamicTree::get_area_ratio() const {
	return tree ? b2DynamicTree_GetAreaRatio(tree) : 0.0f;
}

Rect2 Box2DNativeDynamicTree::get_root_bounds() const {
	return tree ? from_b2_aabb(b2DynamicTree_GetRootBounds(tree)) : Rect2();
}

int32_t Box2DNativeDynamicTree::get_proxy_count() const {
	return tree ? b2DynamicTree_GetProxyCount(tree) : 0;
}

int64_t Box2DNativeDynamicTree::get_byte_count() const {
	return tree ? static_cast<int64_t>(b2DynamicTree_GetByteCount(tree)) : 0;
}

void Box2DNativeDynamicTree::validate() const {
	if (tree) {
		b2DynamicTree_Validate(tree);
	}
}

void Box2DNativeDynamicTree::_bind_methods() {
	ClassDB::bind_method(D_METHOD("create", "proxy_capacity"), &Box2DNativeDynamicTree::create, DEFVAL(16));
	ClassDB::bind_method(D_METHOD("destroy"), &Box2DNativeDynamicTree::destroy);
	ClassDB::bind_method(D_METHOD("is_valid"), &Box2DNativeDynamicTree::is_valid);

	ClassDB::bind_method(D_METHOD("create_proxy", "aabb", "category_bits", "user_data"), &Box2DNativeDynamicTree::create_proxy);
	ClassDB::bind_method(D_METHOD("destroy_proxy", "proxy_id"), &Box2DNativeDynamicTree::destroy_proxy);
	ClassDB::bind_method(D_METHOD("move_proxy", "proxy_id", "aabb"), &Box2DNativeDynamicTree::move_proxy);
	ClassDB::bind_method(D_METHOD("set_category_bits", "proxy_id", "category_bits"), &Box2DNativeDynamicTree::set_category_bits);
	ClassDB::bind_method(D_METHOD("get_category_bits", "proxy_id"), &Box2DNativeDynamicTree::get_category_bits);
	ClassDB::bind_method(D_METHOD("get_user_data", "proxy_id"), &Box2DNativeDynamicTree::get_user_data);
	ClassDB::bind_method(D_METHOD("get_proxy_bounds", "proxy_id"), &Box2DNativeDynamicTree::get_proxy_bounds);

	ClassDB::bind_method(D_METHOD("overlap_aabb", "aabb", "mask_bits", "max_results"), &Box2DNativeDynamicTree::overlap_aabb, DEFVAL(-1), DEFVAL(64));
	ClassDB::bind_method(D_METHOD("overlap_aabb_all", "aabb", "max_results"), &Box2DNativeDynamicTree::overlap_aabb_all, DEFVAL(64));
	ClassDB::bind_method(D_METHOD("cast_ray", "origin", "translation", "max_fraction", "mask_bits", "max_results"), &Box2DNativeDynamicTree::cast_ray, DEFVAL(1.0f), DEFVAL(-1), DEFVAL(64));
	ClassDB::bind_method(D_METHOD("cast_box", "box", "translation", "max_fraction", "mask_bits", "max_results"), &Box2DNativeDynamicTree::cast_box, DEFVAL(1.0f), DEFVAL(-1), DEFVAL(64));

	ClassDB::bind_method(D_METHOD("get_height"), &Box2DNativeDynamicTree::get_height);
	ClassDB::bind_method(D_METHOD("get_area_ratio"), &Box2DNativeDynamicTree::get_area_ratio);
	ClassDB::bind_method(D_METHOD("get_root_bounds"), &Box2DNativeDynamicTree::get_root_bounds);
	ClassDB::bind_method(D_METHOD("get_proxy_count"), &Box2DNativeDynamicTree::get_proxy_count);
	ClassDB::bind_method(D_METHOD("get_byte_count"), &Box2DNativeDynamicTree::get_byte_count);
	ClassDB::bind_method(D_METHOD("validate"), &Box2DNativeDynamicTree::validate);
}
