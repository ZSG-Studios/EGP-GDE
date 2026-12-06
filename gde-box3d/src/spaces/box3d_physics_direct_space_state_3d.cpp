#include "box3d_physics_direct_space_state_3d.h"
#include "../bodies/box3d_body_3d.h"
#include "../box3d_physics_server_3d.h"
#include "box3d_query.h"
#include "box3d_space_3d.h"

#include <cfloat>


void Box3DDirectSpaceState3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("cast_shape", "parameters"), &Box3DDirectSpaceState3D::cast_shape);
	ClassDB::bind_method(D_METHOD("cast_shape_all", "parameters", "max_results"), &Box3DDirectSpaceState3D::cast_shape_all, DEFVAL(32));
	ClassDB::bind_method(
			D_METHOD("cast_mover", "origin", "center1", "center2", "radius", "translation", "collision_mask", "exclude"),
			&Box3DDirectSpaceState3D::cast_mover,
			DEFVAL(UINT32_MAX),
			DEFVAL(TypedArray<RID>()));
	ClassDB::bind_method(
			D_METHOD("collide_mover", "origin", "center1", "center2", "radius", "collision_mask", "exclude", "max_planes"),
			&Box3DDirectSpaceState3D::collide_mover,
			DEFVAL(UINT32_MAX),
			DEFVAL(TypedArray<RID>()),
			DEFVAL(16));
	ClassDB::bind_method(D_METHOD("solve_mover_planes", "target_delta", "planes"), &Box3DDirectSpaceState3D::solve_mover_planes);
}

b3QueryFilter Box3DDirectSpaceState3D::make_filter(uint64_t p_collision_mask, bool p_collide_bodies, bool p_collide_areas) const {
	b3QueryFilter result = b3DefaultQueryFilter();
	result.categoryBits = 0;
	result.maskBits = p_collision_mask;
	if (p_collide_bodies) {
		result.categoryBits |= BODY_MASK_BIT;
	}
	if (p_collide_areas) {
		result.categoryBits |= AREA_MASK_BIT;
	}
	return result;
}

int32_t Box3DDirectSpaceState3D::_intersect_point(
		const Vector3 &p_position,
		uint32_t p_collision_mask,
		bool p_collide_with_bodies,
		bool p_collide_with_areas,
		PhysicsServer3DExtensionShapeResult *p_results,
		int32_t p_max_results) {
	ERR_FAIL_COND_V(!space, 0);

	if (p_max_results <= 0) {
		return 0;
	}

	b3Vec3 zero_pt = b3Vec3_zero;
	b3ShapeProxy proxy = { &zero_pt, 1, 0.0f };

	b3QueryFilter box3d_filter = make_filter(p_collision_mask, p_collide_with_bodies, p_collide_with_areas);
	SpaceStateQueryFilter query_filter(this, box3d_filter);

	LocalVector<ShapeOverlap> overlap_results;
	OverlapQueryCollector collector(p_max_results, &query_filter, overlap_results);
	b3World_OverlapShape(space->get_world_id(), to_box3d_pos(p_position), &proxy, box3d_filter, overlap_callback, &collector);

	for (const ShapeOverlap &overlap : collector.results) {
		ERR_FAIL_COND_V(overlap.shape->get_index() < 0, 0);

		PhysicsServer3DExtensionShapeResult &result = *p_results++;
		result.shape = overlap.shape->get_index();
		result.rid = overlap.object->get_rid();
		result.collider_id = overlap.object->get_instance_id();
		result.collider = result.collider_id.is_valid() ? get_collider(result.collider_id) : nullptr;
	}

	return collector.count;
}

bool Box3DDirectSpaceState3D::_intersect_ray(
		const Vector3 &p_from,
		const Vector3 &p_to,
		uint32_t p_collision_mask,
		bool p_collide_with_bodies,
		bool p_collide_with_areas,
		bool p_hit_from_inside,
		bool p_hit_back_faces,
		bool p_pick_ray,
		PhysicsServer3DExtensionRayResult *p_result) {
	(void)p_hit_back_faces;
	ERR_FAIL_COND_V(!space, false);
	ERR_FAIL_NULL_V(p_result, false);

	b3QueryFilter box3d_filter = make_filter(p_collision_mask, p_collide_with_bodies, p_collide_with_areas);
	SpaceStateQueryFilter query_filter(this, box3d_filter, p_pick_ray);

	if (p_hit_from_inside) {
		LocalVector<ShapeOverlap> overlap_results;

		b3Vec3 zero_pt = b3Vec3_zero;
		b3ShapeProxy proxy = { &zero_pt, 1, 0.0f };
		OverlapQueryCollector collector(1, &query_filter, overlap_results);
		b3World_OverlapShape(space->get_world_id(), to_box3d_pos(p_from), &proxy, box3d_filter, overlap_callback, &collector);

		if (collector.count > 0) {
			const ShapeOverlap &overlap = collector.results[0];
			ERR_FAIL_COND_V(overlap.shape->get_index() < 0, false);

			p_result->position = p_from;
			p_result->normal = Vector3();
			p_result->shape = overlap.shape->get_index();
			p_result->face_index = -1;
			p_result->rid = overlap.object->get_rid();
			p_result->collider_id = overlap.object->get_instance_id();
			p_result->collider = p_result->collider_id.is_valid() ? get_collider(p_result->collider_id) : nullptr;
			return true;
		}
	}

	Vector3 translation = p_to - p_from;
	if (translation.is_zero_approx()) {
		return false;
	}

	LocalVector<CastHit> cast_results;
	CastQueryCollector collector(1, &query_filter, true, cast_results);
	b3World_CastRay(space->get_world_id(), to_box3d_pos(p_from), to_box3d(translation), box3d_filter, cast_callback, &collector);

	if (collector.count == 0) {
		return false;
	}

	int index = find_nearest_cast_hit(cast_results);
	ERR_FAIL_COND_V(index == -1, false);

	CastHit &hit = cast_results[index];
	ERR_FAIL_COND_V(hit.shape->get_index() < 0, false);

	p_result->position = hit.point;
	p_result->normal = hit.normal;
	p_result->shape = hit.shape->get_index();
	p_result->face_index = hit.triangle_index;
	p_result->rid = hit.object->get_rid();
	p_result->collider_id = hit.object->get_instance_id();
	p_result->collider = p_result->collider_id.is_valid() ? get_collider(p_result->collider_id) : nullptr;

	return true;
}

int32_t Box3DDirectSpaceState3D::_intersect_shape(
		const RID &p_shape_rid,
		const Transform3D &p_transform,
		const Vector3 &p_motion,
		float p_margin,
		uint32_t p_collision_mask,
		bool p_collide_with_bodies,
		bool p_collide_with_areas,
		PhysicsServer3DExtensionShapeResult *p_results,
		int32_t p_max_results) {
	ERR_FAIL_COND_V(!space, 0);
	Box3DShape3D *shape = Box3DPhysicsServer3D::get_singleton()->get_shape(p_shape_rid);
	ERR_FAIL_COND_V(!shape, 0);

	if (p_max_results <= 0) {
		return 0;
	}

	b3QueryFilter box3d_filter = make_filter(p_collision_mask, p_collide_with_bodies, p_collide_with_areas);
	SpaceStateQueryFilter query_filter(this, box3d_filter);

	if (p_motion.is_zero_approx()) {
		OverlapQuery query;
		query.world = space->get_world_id();
		query.max_results = p_max_results;
		query.filter = &query_filter;
		query.margin = p_margin;

		LocalVector<ShapeOverlap> overlap_results;
		shape->overlap(query, p_transform, overlap_results);

		int count = 0;
		for (const ShapeOverlap &overlap : overlap_results) {
			ERR_FAIL_COND_V(overlap.shape->get_index() < 0, 0);
			PhysicsServer3DExtensionShapeResult &result = *p_results++;
			result.shape = overlap.shape->get_index();
			result.rid = overlap.object->get_rid();
			result.collider_id = overlap.object->get_instance_id();
			result.collider = result.collider_id.is_valid() ? get_collider(result.collider_id) : nullptr;
			count++;
		}
		return count;
	}

	CastQuery query;
	query.world = space->get_world_id();
	query.max_results = p_max_results;
	query.filter = &query_filter;
	query.translation = p_motion;
	query.find_nearest = false;
	query.margin = p_margin;
	query.ignore_initial_overlaps = false;

	LocalVector<CastHit> cast_results;
	shape->cast(query, p_transform, cast_results);

	int count = 0;
	for (const CastHit &hit : cast_results) {
		ERR_FAIL_COND_V(hit.shape->get_index() < 0, 0);

		PhysicsServer3DExtensionShapeResult &result = *p_results++;
		result.shape = hit.shape->get_index();
		result.rid = hit.object->get_rid();
		result.collider_id = hit.object->get_instance_id();
		result.collider = result.collider_id.is_valid() ? get_collider(result.collider_id) : nullptr;
		count++;
	}

	return count;
}

bool Box3DDirectSpaceState3D::_cast_motion(
		const RID &p_shape_rid,
		const Transform3D &p_transform,
		const Vector3 &p_motion,
		float p_margin,
		uint32_t p_collision_mask,
		bool p_collide_with_bodies,
		bool p_collide_with_areas,
		float *p_closest_safe,
		float *p_closest_unsafe,
		PhysicsServer3DExtensionShapeRestInfo *p_info) {
	ERR_FAIL_COND_V(!space, false);
	Box3DShape3D *shape = Box3DPhysicsServer3D::get_singleton()->get_shape(p_shape_rid);
	ERR_FAIL_NULL_V(shape, false);

	b3QueryFilter box3d_filter = make_filter(p_collision_mask, p_collide_with_bodies, p_collide_with_areas);
	SpaceStateQueryFilter query_filter(this, box3d_filter);

	CastQuery query;
	query.world = space->get_world_id();
	query.max_results = 1;
	query.filter = &query_filter;
	query.translation = p_motion;
	query.find_nearest = true;
	query.margin = p_margin;
	query.ignore_initial_overlaps = true;

	LocalVector<CastHit> cast_results;
	int count = shape->cast(query, p_transform, cast_results);

	if (count == 0) {
		*p_closest_safe = 1.0f;
		*p_closest_unsafe = 1.0f;
		return true;
	}

	int index = find_nearest_cast_hit(cast_results);
	ERR_FAIL_COND_V(index == -1, false);

	CastHit &hit = cast_results[index];
	ERR_FAIL_COND_V(hit.shape->get_index() < 0, false);

	*p_closest_safe = box3d_compute_safe_fraction(hit.fraction, p_motion.length());
	*p_closest_unsafe = hit.fraction;

	if (p_info) {
		p_info->point = hit.point;
		p_info->normal = hit.normal;
		p_info->rid = hit.object->get_rid();
		p_info->collider_id = hit.object->get_instance_id();
		p_info->shape = hit.shape->get_index();
		Box3DBody3D *body = hit.object->as_body();
		p_info->linear_velocity = body ? body->get_velocity_at_point(hit.point) : Vector3();
	}

	return true;
}

bool Box3DDirectSpaceState3D::_collide_shape(
		const RID &p_shape_rid,
		const Transform3D &p_transform,
		const Vector3 &p_motion,
		float p_margin,
		uint32_t p_collision_mask,
		bool p_collide_with_bodies,
		bool p_collide_with_areas,
		void *p_results,
		int32_t p_max_results,
		int32_t *p_result_count) {
	ERR_FAIL_COND_V(!space, false);
	Box3DShape3D *shape = Box3DPhysicsServer3D::get_singleton()->get_shape(p_shape_rid);
	ERR_FAIL_COND_V(!shape, false);

	if (p_max_results <= 0) {
		if (p_result_count) {
			*p_result_count = 0;
		}
		return false;
	}

	b3QueryFilter box3d_filter = make_filter(p_collision_mask, p_collide_with_bodies, p_collide_with_areas);
	SpaceStateQueryFilter query_filter(this, box3d_filter);

	Vector3 *points = static_cast<Vector3 *>(p_results);
	int index = 0;

	if (p_motion.is_zero_approx()) {
		OverlapQuery query;
		query.world = space->get_world_id();
		query.max_results = p_max_results;
		query.filter = &query_filter;
		query.margin = p_margin;

		LocalVector<ShapeOverlap> overlap_results;
		shape->overlap(query, p_transform, overlap_results);

		for (const ShapeOverlap &overlap : overlap_results) {
			ShapeCollideResult res = box3d_collide_shapes(
					overlap.source_shape,
					b3WorldTransform_identity,
					Box3DShapePrimitive(overlap.shape_id),
					b3Body_GetTransform(overlap.object->get_body_id()));
			if (res.point_count == 0) {
				continue;
			}
			ShapeCollidePoint deepest = res.get_deepest_point();
			points[index++] = deepest.point + (res.normal * deepest.depth);
			points[index++] = deepest.point;
			if (index / 2 >= p_max_results) {
				break;
			}
		}

		*p_result_count = index / 2;
		return *p_result_count > 0;
	}

	CastQuery query;
	query.world = space->get_world_id();
	query.max_results = p_max_results;
	query.filter = &query_filter;
	query.translation = p_motion;
	query.find_nearest = false;
	query.margin = p_margin;
	query.ignore_initial_overlaps = false;

	LocalVector<CastHit> cast_results;
	int count = shape->cast(query, p_transform, cast_results);
	cast_results.sort();

	if (count == 0) {
		*p_result_count = 0;
		return false;
	}

	for (int i = 0; i < count && (index / 2) < p_max_results; i++) {
		points[index++] = cast_results[i].point + (cast_results[i].normal * p_margin);
		points[index++] = cast_results[i].point;
	}

	*p_result_count = index / 2;
	return *p_result_count > 0;
}

bool Box3DDirectSpaceState3D::_rest_info(
		const RID &p_shape_rid,
		const Transform3D &p_transform,
		const Vector3 &p_motion,
		float p_margin,
		uint32_t p_collision_mask,
		bool p_collide_with_bodies,
		bool p_collide_with_areas,
		PhysicsServer3DExtensionShapeRestInfo *p_rest_info) {
	ERR_FAIL_COND_V(!space, false);
	ERR_FAIL_NULL_V(p_rest_info, false);
	Box3DShape3D *shape = Box3DPhysicsServer3D::get_singleton()->get_shape(p_shape_rid);
	ERR_FAIL_COND_V(!shape, false);

	b3QueryFilter box3d_filter = make_filter(p_collision_mask, p_collide_with_bodies, p_collide_with_areas);
	SpaceStateQueryFilter query_filter(this, box3d_filter);

	OverlapQuery overlap_query;
	overlap_query.world = space->get_world_id();
	overlap_query.max_results = 1;
	overlap_query.filter = &query_filter;
	overlap_query.margin = p_margin;

	LocalVector<ShapeOverlap> overlap_results;
	int overlap_count = shape->overlap(overlap_query, p_transform, overlap_results);

	if (overlap_count > 0) {
		const ShapeOverlap &overlap = overlap_results[0];

		ShapeCollideResult result = box3d_collide_shapes(
				overlap.source_shape,
				b3WorldTransform_identity,
				Box3DShapePrimitive(overlap.shape_id),
				b3Body_GetTransform(overlap.object->get_body_id()));

		if (result.point_count == 0) {
			return false;
		}

		ShapeCollidePoint point = result.get_deepest_point();

		p_rest_info->point = point.point;
		p_rest_info->normal = result.normal;
		p_rest_info->rid = overlap.object->get_rid();
		p_rest_info->collider_id = overlap.object->get_instance_id();
		p_rest_info->shape = overlap.shape->get_index();

		Box3DBody3D *body = overlap.object->as_body();
		p_rest_info->linear_velocity = body ? body->get_velocity_at_point(p_rest_info->point) : Vector3();

		return true;
	}

	if (p_motion.is_zero_approx()) {
		return false;
	}

	CastQuery query;
	query.world = space->get_world_id();
	query.max_results = 1;
	query.filter = &query_filter;
	query.translation = p_motion;
	query.find_nearest = true;
	query.margin = p_margin;

	LocalVector<CastHit> cast_results;
	int cast_count = shape->cast(query, p_transform, cast_results);

	if (cast_count > 0) {
		int index = find_nearest_cast_hit(cast_results);
		ERR_FAIL_COND_V(index == -1, false);
		CastHit &hit = cast_results[index];

		p_rest_info->point = hit.point;
		p_rest_info->normal = hit.normal;
		p_rest_info->rid = hit.object->get_rid();
		p_rest_info->collider_id = hit.object->get_instance_id();
		p_rest_info->shape = hit.shape->get_index();

		Box3DBody3D *body = hit.object->as_body();
		p_rest_info->linear_velocity = body ? body->get_velocity_at_point(p_rest_info->point) : Vector3();

		return true;
	}

	return false;
}

Vector3 Box3DDirectSpaceState3D::_get_closest_point_to_object_volume(const RID &p_object, const Vector3 &p_point) const {
	ERR_FAIL_COND_V(!space, Vector3());
	Box3DPhysicsServer3D *server = Box3DPhysicsServer3D::get_singleton();
	Box3DCollisionObject3D *object = server->get_body(p_object);
	if (!object) {
		object = server->get_area(p_object);
	}
	ERR_FAIL_NULL_V(object, Vector3());
	ERR_FAIL_COND_V(!object->in_space(), Vector3());

	b3Vec3 closest = b3Vec3_zero;
	b3Body_GetClosestPoint(object->get_body_id(), &closest, to_box3d(p_point));
	return to_godot(closest);
}

Dictionary Box3DDirectSpaceState3D::cast_shape(const Ref<PhysicsShapeQueryParameters3D> &p_parameters) {
	ERR_FAIL_COND_V(!space, {});
	ERR_FAIL_COND_V(p_parameters.is_null(), {});
	PhysicsShapeQueryParameters3D *params = p_parameters.ptr();
	Box3DShape3D *shape = Box3DPhysicsServer3D::get_singleton()->get_shape(params->get_shape_rid());
	ERR_FAIL_COND_V(!shape, {});

	b3QueryFilter box3d_filter = make_filter(
			params->get_collision_mask(),
			params->is_collide_with_bodies_enabled(),
			params->is_collide_with_areas_enabled());

	ArrayQueryFilter query_filter(params->get_exclude(), box3d_filter);

	Transform3D transform = params->get_transform();
	Vector3 motion = params->get_motion();

	CastQuery query;
	query.world = space->get_world_id();
	query.max_results = 1;
	query.filter = &query_filter;
	query.translation = motion;
	query.find_nearest = true;
	query.margin = params->get_margin();

	LocalVector<CastHit> cast_results;
	int count = shape->cast(query, transform, cast_results);

	if (count == 0) {
		return {};
	}

	int index = find_nearest_cast_hit(cast_results);
	ERR_FAIL_COND_V(index == -1, {});

	CastHit &hit = cast_results[index];
	ERR_FAIL_COND_V(hit.shape->get_index() < 0, {});

	Dictionary result;
	result["point"] = hit.point;
	result["destination"] = transform.origin + (hit.fraction * motion);
	result["normal"] = hit.normal;
	result["fraction"] = hit.fraction;
	result["shape"] = hit.shape->get_index();
	result["face_index"] = hit.triangle_index;
	result["user_material_id"] = (uint64_t)hit.user_material_id;
	result["rid"] = hit.object->get_rid();
	ObjectID id = hit.object->get_instance_id();
	result["collider_id"] = id;
	if (id.is_valid()) {
		result["collider"] = get_collider_variant(id);
	}

	return result;
}

TypedArray<Dictionary> Box3DDirectSpaceState3D::cast_shape_all(
		const Ref<PhysicsShapeQueryParameters3D> &p_parameters,
		int32_t p_max_results) {
	ERR_FAIL_COND_V(!space, {});
	ERR_FAIL_COND_V(p_parameters.is_null(), {});
	PhysicsShapeQueryParameters3D *params = p_parameters.ptr();
	Box3DShape3D *shape = Box3DPhysicsServer3D::get_singleton()->get_shape(params->get_shape_rid());
	ERR_FAIL_COND_V(!shape, {});

	if (p_max_results <= 0) {
		return {};
	}

	b3QueryFilter box3d_filter = make_filter(
			params->get_collision_mask(),
			params->is_collide_with_bodies_enabled(),
			params->is_collide_with_areas_enabled());

	ArrayQueryFilter query_filter(params->get_exclude(), box3d_filter);

	Transform3D transform = params->get_transform();
	Vector3 motion = params->get_motion();

	CastQuery query;
	query.world = space->get_world_id();
	query.max_results = p_max_results;
	query.filter = &query_filter;
	query.translation = motion;
	query.find_nearest = false;
	query.margin = params->get_margin();

	LocalVector<CastHit> cast_results;
	int count = shape->cast(query, transform, cast_results);
	cast_results.sort();

	if (count == 0) {
		return {};
	}

	TypedArray<Dictionary> hits;
	for (const CastHit &hit : cast_results) {
		Dictionary result;
		result["point"] = hit.point;
		result["destination"] = transform.origin + (hit.fraction * motion);
		result["normal"] = hit.normal;
		result["fraction"] = hit.fraction;
		result["shape"] = hit.shape->get_index();
		result["face_index"] = hit.triangle_index;
		result["user_material_id"] = (uint64_t)hit.user_material_id;
		result["rid"] = hit.object->get_rid();
		ObjectID id = hit.object->get_instance_id();
		result["collider_id"] = id;
		if (id.is_valid()) {
			result["collider"] = get_collider_variant(id);
		}
		hits.push_back(result);
	}

	return hits;
}

struct MoverFilterContext {
	const TypedArray<RID> *exclude = nullptr;
};

static bool mover_filter_callback(b3ShapeId p_shape_id, void *p_context) {
	MoverFilterContext *ctx = static_cast<MoverFilterContext *>(p_context);
	if (!ctx || !ctx->exclude || ctx->exclude->is_empty()) {
		return true;
	}
	b3BodyId body_id = b3Shape_GetBody(p_shape_id);
	Box3DCollisionObject3D *object = static_cast<Box3DCollisionObject3D *>(b3Body_GetUserData(body_id));
	if (!object) {
		return true;
	}
	return !ctx->exclude->has(object->get_rid());
}

float Box3DDirectSpaceState3D::cast_mover(
		const Vector3 &p_origin,
		const Vector3 &p_center1,
		const Vector3 &p_center2,
		float p_radius,
		const Vector3 &p_translation,
		uint32_t p_collision_mask,
		const TypedArray<RID> &p_exclude) {
	ERR_FAIL_COND_V(!space, 1.0f);

	b3Capsule capsule = { to_box3d(p_center1), to_box3d(p_center2), p_radius };
	b3QueryFilter filter = make_filter(p_collision_mask, true, false);
	MoverFilterContext ctx{ &p_exclude };

	return b3World_CastMover(space->get_world_id(), to_box3d_pos(p_origin), &capsule, to_box3d(p_translation), filter, mover_filter_callback, &ctx);
}

struct MoverCollideContext {
	const TypedArray<RID> *exclude = nullptr;
	b3Pos origin = b3Pos_zero;
	int max_planes = 16;
	TypedArray<Dictionary> results;
};

static bool mover_plane_callback(b3ShapeId p_shape_id, const b3PlaneResult *p_planes, int p_plane_count, void *p_context) {
	MoverCollideContext *ctx = static_cast<MoverCollideContext *>(p_context);
	b3BodyId body_id = b3Shape_GetBody(p_shape_id);
	Box3DCollisionObject3D *object = static_cast<Box3DCollisionObject3D *>(b3Body_GetUserData(body_id));
	Box3DShapeInstance *shape = static_cast<Box3DShapeInstance *>(b3Shape_GetUserData(p_shape_id));

	if (object && ctx->exclude && ctx->exclude->has(object->get_rid())) {
		return true;
	}

	for (int i = 0; i < p_plane_count && ctx->results.size() < ctx->max_planes; i++) {
		Dictionary entry;
		entry["normal"] = to_godot(p_planes[i].plane.normal);
		entry["offset"] = p_planes[i].plane.offset;
		entry["point"] = to_godot_pos(b3OffsetPos(ctx->origin, p_planes[i].point));
		entry["face_index"] = p_planes[i].triangleIndex;
		entry["push_limit"] = FLT_MAX;
		entry["clip_velocity"] = true;
		if (shape) {
			entry["shape"] = shape->get_index();
		}
		if (object) {
			entry["rid"] = object->get_rid();
			entry["collider_id"] = object->get_instance_id();
		}
		ctx->results.push_back(entry);
	}

	return ctx->results.size() < ctx->max_planes;
}

TypedArray<Dictionary> Box3DDirectSpaceState3D::collide_mover(
		const Vector3 &p_origin,
		const Vector3 &p_center1,
		const Vector3 &p_center2,
		float p_radius,
		uint32_t p_collision_mask,
		const TypedArray<RID> &p_exclude,
		int32_t p_max_planes) {
	ERR_FAIL_COND_V(!space, {});

	b3Capsule capsule = { to_box3d(p_center1), to_box3d(p_center2), p_radius };
	b3QueryFilter filter = make_filter(p_collision_mask, true, false);
	b3Pos origin = to_box3d_pos(p_origin);

	MoverCollideContext ctx;
	ctx.exclude = &p_exclude;
	ctx.origin = origin;
	ctx.max_planes = Math::max(p_max_planes, 1);

	b3World_CollideMover(space->get_world_id(), origin, &capsule, filter, mover_plane_callback, &ctx);
	return ctx.results;
}

Dictionary Box3DDirectSpaceState3D::solve_mover_planes(const Vector3 &p_target_delta, const TypedArray<Dictionary> &p_planes) const {
	int count = (int)p_planes.size();
	LocalVector<b3CollisionPlane> planes;
	planes.resize(count);

	for (int i = 0; i < count; i++) {
		Dictionary d = p_planes[i];
		Vector3 normal = d.get("normal", Vector3(0, 1, 0));
		planes[i].plane.normal = to_box3d(normal);
		planes[i].plane.offset = (float)d.get("offset", 0.0f);
		planes[i].pushLimit = (float)d.get("push_limit", FLT_MAX);
		planes[i].push = 0.0f;
		planes[i].clipVelocity = (bool)d.get("clip_velocity", true);
	}

	b3PlaneSolverResult solver = b3SolvePlanes(to_box3d(p_target_delta), planes.ptr(), count);
	b3Vec3 clipped = b3ClipVector(to_box3d(p_target_delta), planes.ptr(), count);

	Dictionary out;
	out["delta"] = to_godot(solver.delta);
	out["clipped_delta"] = to_godot(clipped);
	out["iteration_count"] = solver.iterationCount;
	return out;
}
