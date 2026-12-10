#pragma once

#include "box3d/box3d.h"

#include <cstdint>

/// Category bit carried by every shape of a Godot body. It must equal BODY_MASK_BIT.
constexpr uint64_t BOX3D_PAIR_FILTER_BODY_BIT = 1ULL << 63;

/// Decides whether two shapes may touch, from their Box3D filters.
/// Every Godot body has the body bit in its category and its mask, so Box3D's own
/// category and mask test passes for any two bodies. This applies Godot's rule to
/// them: the pair interacts when either body's mask contains the other's layer.
/// A pair with a shape that is not a Godot body (an area, or a shape made through
/// the native API) is left to the Box3D test that has already passed.
inline bool box3d_godot_filters_interact(b3Filter p_filter_a, b3Filter p_filter_b) {
	if ((p_filter_a.categoryBits & p_filter_b.categoryBits & BOX3D_PAIR_FILTER_BODY_BIT) == 0) {
		return true;
	}

	const uint32_t layer_a = (uint32_t)p_filter_a.categoryBits;
	const uint32_t mask_a = (uint32_t)p_filter_a.maskBits;
	const uint32_t layer_b = (uint32_t)p_filter_b.categoryBits;
	const uint32_t mask_b = (uint32_t)p_filter_b.maskBits;
	return (mask_a & layer_b) != 0 || (mask_b & layer_a) != 0;
}

/// Custom filter callback for b3World_SetCustomFilterCallback. Box3D calls it from
/// worker threads, so it only reads the two shape filters.
inline bool box3d_godot_pair_filter(b3ShapeId p_shape_a, b3ShapeId p_shape_b, void *p_context) {
	(void)p_context;
	return box3d_godot_filters_interact(b3Shape_GetFilter(p_shape_a), b3Shape_GetFilter(p_shape_b));
}

/// Query filter for a body's own motion test (body_test_motion, move_and_collide,
/// move_and_slide). Godot's rule here is one-way: the moving body is stopped by
/// another body when the mover's mask contains that body's layer; the other body's
/// mask plays no part. Copying the mover's shape filter instead would carry the
/// body bit into the query mask, and it would match every body's category.
inline b3QueryFilter box3d_godot_motion_query_filter(b3Filter p_body_filter) {
	b3QueryFilter filter = b3DefaultQueryFilter();
	filter.categoryBits = BOX3D_PAIR_FILTER_BODY_BIT;
	filter.maskBits = (uint32_t)p_body_filter.maskBits;
	return filter;
}
