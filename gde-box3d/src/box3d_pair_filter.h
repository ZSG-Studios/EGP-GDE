#pragma once

#include "box3d/box3d.h"

#include <cstdint>

// How Godot collision layers and masks are carried in Box3D filters.
//
// The low 32 bits of a category are the Godot layer and the low 32 bits of a mask
// are the Godot mask. The high bits below say what kind of object a shape belongs
// to. They are placed so that Box3D's own category and mask test always passes for
// the pairs listed here, and box3d_godot_pair_filter then applies Godot's rule:
//
//   body and body   both carry the body bit in category and mask
//   area and body   the area's mask and the body's category share the body bit;
//                   the area's category and the body's mask share the area pair bit
//   area and area   both carry the area pair bit in category and mask
//
// Space queries select bodies and areas by the body bit and the area bit in a
// shape's mask. The area pair bit is in no query, so queries are not affected.

/// In the category and the mask of every body. It must equal BODY_MASK_BIT.
constexpr uint64_t BOX3D_FILTER_BODY_BIT = 1ULL << 63;
/// In the category of every area. It must equal AREA_MASK_BIT.
constexpr uint64_t BOX3D_FILTER_AREA_BIT = 1ULL << 62;
/// In the category of every monitorable area. It must equal AREA_MONITORABLE_MASK_BIT.
constexpr uint64_t BOX3D_FILTER_AREA_MONITORABLE_BIT = 1ULL << 61;
/// In the category and the mask of every area and in the mask of every body.
/// It must equal AREA_PAIR_MASK_BIT.
constexpr uint64_t BOX3D_FILTER_AREA_PAIR_BIT = 1ULL << 59;

inline uint64_t box3d_godot_body_category(uint32_t p_layer) {
	return (uint64_t)p_layer | BOX3D_FILTER_BODY_BIT;
}

inline uint64_t box3d_godot_body_mask(uint32_t p_mask) {
	return (uint64_t)p_mask | BOX3D_FILTER_BODY_BIT | BOX3D_FILTER_AREA_PAIR_BIT;
}

inline uint64_t box3d_godot_area_category(uint32_t p_layer, bool p_monitorable) {
	uint64_t bits = (uint64_t)p_layer | BOX3D_FILTER_AREA_BIT | BOX3D_FILTER_AREA_PAIR_BIT;
	if (p_monitorable) {
		bits |= BOX3D_FILTER_AREA_MONITORABLE_BIT;
	}
	return bits;
}

inline uint64_t box3d_godot_area_mask(uint32_t p_mask) {
	return (uint64_t)p_mask | BOX3D_FILTER_BODY_BIT | BOX3D_FILTER_AREA_MONITORABLE_BIT | BOX3D_FILTER_AREA_PAIR_BIT;
}

/// Godot's rule for an area: it detects a body when the area's mask contains the
/// body's layer, and another area when that area is also monitorable. The layer of
/// the detecting area and the mask of the other object play no part.
inline bool box3d_godot_area_detects(b3Filter p_area, b3Filter p_other) {
	if ((p_other.categoryBits & BOX3D_FILTER_AREA_BIT) != 0 && (p_other.categoryBits & BOX3D_FILTER_AREA_MONITORABLE_BIT) == 0) {
		return false;
	}
	return ((uint32_t)p_area.maskBits & (uint32_t)p_other.categoryBits) != 0;
}

/// Decides whether two shapes may interact, from their Box3D filters. For a sensor
/// overlap Box3D passes the sensor's filter first.
///
/// Two bodies interact when either body's mask contains the other's layer, as in
/// Godot Physics and Jolt. An area follows box3d_godot_area_detects. A pair with a
/// shape whose category has neither the body bit nor the area bit is left to the
/// Box3D test that has already passed.
inline bool box3d_godot_filters_interact(b3Filter p_filter_a, b3Filter p_filter_b) {
	const bool a_is_body = (p_filter_a.categoryBits & BOX3D_FILTER_BODY_BIT) != 0;
	const bool b_is_body = (p_filter_b.categoryBits & BOX3D_FILTER_BODY_BIT) != 0;
	const bool a_is_area = (p_filter_a.categoryBits & BOX3D_FILTER_AREA_BIT) != 0;
	const bool b_is_area = (p_filter_b.categoryBits & BOX3D_FILTER_AREA_BIT) != 0;

	if (a_is_body && b_is_body) {
		const uint32_t layer_a = (uint32_t)p_filter_a.categoryBits;
		const uint32_t mask_a = (uint32_t)p_filter_a.maskBits;
		const uint32_t layer_b = (uint32_t)p_filter_b.categoryBits;
		const uint32_t mask_b = (uint32_t)p_filter_b.maskBits;
		return (mask_a & layer_b) != 0 || (mask_b & layer_a) != 0;
	}
	if (a_is_area && (b_is_body || b_is_area)) {
		return box3d_godot_area_detects(p_filter_a, p_filter_b);
	}
	if (b_is_area && a_is_body) {
		return box3d_godot_area_detects(p_filter_b, p_filter_a);
	}
	return true;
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
	filter.categoryBits = BOX3D_FILTER_BODY_BIT;
	filter.maskBits = (uint32_t)p_body_filter.maskBits;
	return filter;
}
