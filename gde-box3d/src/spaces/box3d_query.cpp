#include "box3d_query.h"
#include "../bodies/box3d_collision_object_3d.h"
#include "box3d_physics_direct_space_state_3d.h"

bool BodyQueryFilter::is_excluded(const Box3DCollisionObject3D *p_object) const {
	return B3_ID_EQUALS(p_object->get_body_id(), body_id);
}

bool SpaceStateQueryFilter::is_excluded(const Box3DCollisionObject3D *p_object) const {
	if (pick_ray && !p_object->is_ray_pickable()) {
		return true;
	}
	return space_state->is_body_excluded_from_query(p_object->get_rid());
}

bool ArrayQueryFilter::is_excluded(const Box3DCollisionObject3D *p_object) const {
	return exclude.has(p_object->get_rid());
}

int box3d_cast_shape(const Box3DShapePrimitive &p_shape, const CastQuery &p_query, LocalVector<CastHit> &p_results) {
	ERR_FAIL_NULL_V(p_query.filter, 0);
	Box3DShapePrimitive shape = p_shape.inflated(p_query.margin);
	Box3DProxyStorage storage;
	if (!shape.build_proxy(storage)) {
		return 0;
	}
	b3ShapeProxy proxy = storage.proxy();
	CastQueryCollector collector(p_query, p_results, shape);
	b3World_CastShape(p_query.world, b3Pos_zero, &proxy, to_box3d(p_query.translation), p_query.filter->box3d_filter, cast_callback, &collector);
	return collector.count;
}

int box3d_overlap_shape(const Box3DShapePrimitive &p_shape, const OverlapQuery &p_query, LocalVector<ShapeOverlap> &p_results) {
	ERR_FAIL_NULL_V(p_query.filter, 0);
	Box3DShapePrimitive shape = p_shape.inflated(p_query.margin);
	Box3DProxyStorage storage;
	if (!shape.build_proxy(storage)) {
		return 0;
	}
	b3ShapeProxy proxy = storage.proxy();
	OverlapQueryCollector collector(p_query, p_results, shape);
	b3World_OverlapShape(p_query.world, b3Pos_zero, &proxy, p_query.filter->box3d_filter, overlap_callback, &collector);
	return collector.count;
}

/// context = OverlapQueryCollector
bool overlap_callback(b3ShapeId p_shape_id, void *p_context) {
	OverlapQueryCollector *collector = static_cast<OverlapQueryCollector *>(p_context);
	b3BodyId body_id = b3Shape_GetBody(p_shape_id);
	Box3DCollisionObject3D *object = static_cast<Box3DCollisionObject3D *>(b3Body_GetUserData(body_id));
	Box3DShapeInstance *shape = static_cast<Box3DShapeInstance *>(b3Shape_GetUserData(p_shape_id));

	if (!object || !shape) {
		return true;
	}

	if (!collector->filter || !collector->filter->is_excluded(object)) {
		collector->results.push_back(ShapeOverlap{ object, shape, p_shape_id, collector->shape });
		collector->count++;
	}

	return (int)collector->results.size() < collector->max_results;
}

/// context = CastQueryCollector
float cast_callback(
		b3ShapeId p_shape_id,
		b3Pos p_point,
		b3Vec3 p_normal,
		float p_fraction,
		uint64_t p_user_material_id,
		int p_triangle_index,
		int p_child_index,
		void *p_context) {
	(void)p_child_index;
	CastQueryCollector *collector = static_cast<CastQueryCollector *>(p_context);

	b3BodyId body_id = b3Shape_GetBody(p_shape_id);
	Box3DCollisionObject3D *object = static_cast<Box3DCollisionObject3D *>(b3Body_GetUserData(body_id));
	Box3DShapeInstance *shape = static_cast<Box3DShapeInstance *>(b3Shape_GetUserData(p_shape_id));

	if (!object || !shape) {
		return -1.0f;
	}

	if (collector->filter && collector->filter->is_excluded(object)) {
		return -1.0f;
	}

	Vector3 hit_point = to_godot_pos(p_point);
	Vector3 hit_normal = to_godot(p_normal);

	if (p_fraction <= 0.0f) {
		if (collector->ignore_initial_overlaps) {
			return -1.0f;
		}

		// An initial overlap comes back with a zero normal; collide the pair to recover normal & depth.
		ShapeCollideResult collision = box3d_collide_shapes(
				collector->shape,
				b3WorldTransform_identity,
				Box3DShapePrimitive(p_shape_id),
				b3Body_GetTransform(body_id));

		if (collision.point_count == 0) {
			return -1.0f;
		}

		hit_point = collision.get_deepest_point().point;
		hit_normal = collision.normal;
	}

	collector->results.push_back(CastHit{ object, shape, p_shape_id, hit_point, hit_normal, p_fraction, p_triangle_index, p_user_material_id });
	collector->count++;

	if (collector->find_nearest) {
		return p_fraction;
	} else if ((int)collector->results.size() >= collector->max_results) {
		return 0.0f;
	}

	return 1.0f;
}

int find_nearest_cast_hit(LocalVector<CastHit> &p_results) {
	ERR_FAIL_COND_V(p_results.size() == 0, -1);
	int nearest_index = 0;
	for (uint32_t i = 1; i < p_results.size(); i++) {
		if (p_results[i].fraction < p_results[nearest_index].fraction) {
			nearest_index = (int)i;
		}
	}
	return nearest_index;
}
