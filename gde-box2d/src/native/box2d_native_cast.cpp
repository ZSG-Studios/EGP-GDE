#include "box2d_native.h"

using namespace box2d_native;

// --- Geometry, Polygons, Hulls, Chains ---

Dictionary Box2DNative::compute_hull(const PackedVector2Array &p_points) const {
	int n = p_points.size();
	if (n < 3) {
		b2Hull empty{};
		return hull_to_dict(empty);
	}
	if (n > B2_MAX_POLYGON_VERTICES) {
		n = B2_MAX_POLYGON_VERTICES;
	}
	b2Vec2 buf[B2_MAX_POLYGON_VERTICES];
	for (int i = 0; i < n; ++i) {
		buf[i] = to_b2_vec2(p_points[i]);
	}
	return hull_to_dict(b2ComputeHull(buf, n));
}

bool Box2DNative::validate_hull(const Dictionary &p_hull) const {
	b2Hull hull = dict_to_hull(p_hull);
	if (hull.count < 3) {
		return false;
	}
	return b2ValidateHull(&hull);
}

Dictionary Box2DNative::make_polygon(const Dictionary &p_hull, float p_radius) const {
	b2Hull hull = dict_to_hull(p_hull);
	if (hull.count < 3) {
		return Dictionary();
	}
	return polygon_to_dict(b2MakePolygon(&hull, p_radius));
}

Dictionary Box2DNative::make_offset_polygon(const Dictionary &p_hull, const Vector2 &p_position, float p_rotation) const {
	b2Hull hull = dict_to_hull(p_hull);
	if (hull.count < 3) {
		return Dictionary();
	}
	return polygon_to_dict(b2MakeOffsetPolygon(&hull, to_b2_vec2(p_position), to_b2_rot(p_rotation)));
}

Dictionary Box2DNative::make_offset_rounded_polygon(const Dictionary &p_hull, const Vector2 &p_position, float p_rotation, float p_radius) const {
	b2Hull hull = dict_to_hull(p_hull);
	if (hull.count < 3) {
		return Dictionary();
	}
	return polygon_to_dict(b2MakeOffsetRoundedPolygon(&hull, to_b2_vec2(p_position), to_b2_rot(p_rotation), p_radius));
}

Dictionary Box2DNative::make_square(float p_half_width) const {
	if (p_half_width <= 0.0f) {
		return Dictionary();
	}
	return polygon_to_dict(b2MakeSquare(p_half_width));
}

Dictionary Box2DNative::make_box(float p_half_width, float p_half_height) const {
	if (p_half_width <= 0.0f || p_half_height <= 0.0f) {
		return Dictionary();
	}
	return polygon_to_dict(b2MakeBox(p_half_width, p_half_height));
}

Dictionary Box2DNative::make_rounded_box(float p_half_width, float p_half_height, float p_radius) const {
	if (p_half_width <= 0.0f || p_half_height <= 0.0f) {
		return Dictionary();
	}
	return polygon_to_dict(b2MakeRoundedBox(p_half_width, p_half_height, p_radius));
}

Dictionary Box2DNative::make_offset_box(float p_half_width, float p_half_height, const Vector2 &p_center, float p_rotation) const {
	if (p_half_width <= 0.0f || p_half_height <= 0.0f) {
		return Dictionary();
	}
	return polygon_to_dict(b2MakeOffsetBox(p_half_width, p_half_height, to_b2_vec2(p_center), to_b2_rot(p_rotation)));
}

Dictionary Box2DNative::make_offset_rounded_box(float p_half_width, float p_half_height, const Vector2 &p_center, float p_rotation, float p_radius) const {
	if (p_half_width <= 0.0f || p_half_height <= 0.0f) {
		return Dictionary();
	}
	return polygon_to_dict(b2MakeOffsetRoundedBox(p_half_width, p_half_height, to_b2_vec2(p_center), to_b2_rot(p_rotation), p_radius));
}

Dictionary Box2DNative::transform_polygon(const Transform2D &p_transform, const Dictionary &p_polygon) const {
	b2Polygon poly = dict_to_polygon(p_polygon);
	if (poly.count < 3) {
		return Dictionary();
	}
	return polygon_to_dict(b2TransformPolygon(to_b2_transform(p_transform), &poly));
}

Dictionary Box2DNative::compute_chains(const Array &p_polygons, float p_weld_tolerance) const {
	Dictionary out;
	Array chains_arr;
	std::vector<b2Polygon> polys;
	polys.reserve(static_cast<size_t>(p_polygons.size()));
	for (int i = 0; i < p_polygons.size(); ++i) {
		b2Polygon poly = dict_to_polygon(p_polygons[i]);
		if (poly.count >= 3) {
			polys.push_back(poly);
		}
	}
	if (polys.empty()) {
		out["chains"] = chains_arr;
		out["status"] = static_cast<int>(b2_chainStatusSuccess);
		return out;
	}
	b2ChainResult res = b2ComputeChains(polys.data(), static_cast<int>(polys.size()), p_weld_tolerance);
	for (int i = 0; i < res.chainCount; ++i) {
		PackedVector2Array pts;
		pts.resize(res.chains[i].count);
		for (int j = 0; j < res.chains[i].count; ++j) {
			pts.set(j, from_b2_vec2(res.chains[i].points[j]));
		}
		chains_arr.push_back(pts);
	}
	int status = static_cast<int>(res.status);
	b2FreeChains(&res);
	out["chains"] = chains_arr;
	out["status"] = status;
	return out;
}

// --- Mass & Bounds ---

Dictionary Box2DNative::compute_circle_mass(const Dictionary &p_circle, float p_density) const {
	b2Circle c = dict_to_circle(p_circle);
	return mass_data_to_dict(b2ComputeCircleMass(&c, p_density));
}

Dictionary Box2DNative::compute_capsule_mass(const Dictionary &p_capsule, float p_density) const {
	b2Capsule c = dict_to_capsule(p_capsule);
	return mass_data_to_dict(b2ComputeCapsuleMass(&c, p_density));
}

Dictionary Box2DNative::compute_polygon_mass(const Dictionary &p_polygon, float p_density) const {
	b2Polygon p = dict_to_polygon(p_polygon);
	if (p.count < 3) {
		b2MassData empty{};
		return mass_data_to_dict(empty);
	}
	return mass_data_to_dict(b2ComputePolygonMass(&p, p_density));
}

Rect2 Box2DNative::compute_circle_bounds(const Dictionary &p_circle, const Transform2D &p_transform) const {
	b2Circle c = dict_to_circle(p_circle);
	return from_b2_aabb(b2ComputeCircleBounds(&c, to_b2_world_transform(p_transform)));
}

Rect2 Box2DNative::compute_capsule_bounds(const Dictionary &p_capsule, const Transform2D &p_transform) const {
	b2Capsule c = dict_to_capsule(p_capsule);
	return from_b2_aabb(b2ComputeCapsuleBounds(&c, to_b2_world_transform(p_transform)));
}

Rect2 Box2DNative::compute_polygon_bounds(const Dictionary &p_polygon, const Transform2D &p_transform) const {
	b2Polygon p = dict_to_polygon(p_polygon);
	if (p.count < 3) {
		return Rect2();
	}
	return from_b2_aabb(b2ComputePolygonBounds(&p, to_b2_world_transform(p_transform)));
}

Rect2 Box2DNative::compute_segment_bounds(const Dictionary &p_segment, const Transform2D &p_transform) const {
	b2Segment s = dict_to_segment(p_segment);
	return from_b2_aabb(b2ComputeSegmentBounds(&s, to_b2_world_transform(p_transform)));
}

// --- Point Tests & Local Casts ---

bool Box2DNative::point_in_circle(const Dictionary &p_circle, const Vector2 &p_point) const {
	b2Circle c = dict_to_circle(p_circle);
	return b2PointInCircle(&c, to_b2_vec2(p_point));
}

bool Box2DNative::point_in_capsule(const Dictionary &p_capsule, const Vector2 &p_point) const {
	b2Capsule c = dict_to_capsule(p_capsule);
	return b2PointInCapsule(&c, to_b2_vec2(p_point));
}

bool Box2DNative::point_in_polygon(const Dictionary &p_polygon, const Vector2 &p_point) const {
	b2Polygon p = dict_to_polygon(p_polygon);
	if (p.count < 3) {
		return false;
	}
	return b2PointInPolygon(&p, to_b2_vec2(p_point));
}

Dictionary Box2DNative::cast_ray_circle(const Dictionary &p_circle, const Vector2 &p_origin, const Vector2 &p_translation, float p_max_fraction) const {
	b2Circle c = dict_to_circle(p_circle);
	b2RayCastInput input{ to_b2_vec2(p_origin), to_b2_vec2(p_translation), p_max_fraction };
	return cast_output_to_dict(b2CastRayCircle(&c, &input));
}

Dictionary Box2DNative::cast_ray_capsule(const Dictionary &p_capsule, const Vector2 &p_origin, const Vector2 &p_translation, float p_max_fraction) const {
	b2Capsule c = dict_to_capsule(p_capsule);
	b2RayCastInput input{ to_b2_vec2(p_origin), to_b2_vec2(p_translation), p_max_fraction };
	return cast_output_to_dict(b2CastRayCapsule(&c, &input));
}

Dictionary Box2DNative::cast_ray_segment(const Dictionary &p_segment, const Vector2 &p_origin, const Vector2 &p_translation, float p_max_fraction, bool p_one_sided) const {
	b2Segment s = dict_to_segment(p_segment);
	b2RayCastInput input{ to_b2_vec2(p_origin), to_b2_vec2(p_translation), p_max_fraction };
	return cast_output_to_dict(b2CastRaySegment(&s, &input, p_one_sided));
}

Dictionary Box2DNative::cast_ray_polygon(const Dictionary &p_polygon, const Vector2 &p_origin, const Vector2 &p_translation, float p_max_fraction) const {
	b2Polygon p = dict_to_polygon(p_polygon);
	if (p.count < 3) {
		b2CastOutput empty{};
		return cast_output_to_dict(empty);
	}
	b2RayCastInput input{ to_b2_vec2(p_origin), to_b2_vec2(p_translation), p_max_fraction };
	return cast_output_to_dict(b2CastRayPolygon(&p, &input));
}

Dictionary Box2DNative::cast_shape_circle(const Dictionary &p_circle, const Dictionary &p_proxy, const Vector2 &p_translation, float p_max_fraction, bool p_can_encroach) const {
	b2ShapeProxy proxy = dict_to_shape_proxy(p_proxy);
	if (proxy.count <= 0) {
		b2CastOutput empty{};
		return cast_output_to_dict(empty);
	}
	b2Circle c = dict_to_circle(p_circle);
	b2ShapeCastInput input{ proxy, to_b2_vec2(p_translation), p_max_fraction, p_can_encroach };
	return cast_output_to_dict(b2CastShapeCircle(&c, &input));
}

Dictionary Box2DNative::cast_shape_capsule(const Dictionary &p_capsule, const Dictionary &p_proxy, const Vector2 &p_translation, float p_max_fraction, bool p_can_encroach) const {
	b2ShapeProxy proxy = dict_to_shape_proxy(p_proxy);
	if (proxy.count <= 0) {
		b2CastOutput empty{};
		return cast_output_to_dict(empty);
	}
	b2Capsule c = dict_to_capsule(p_capsule);
	b2ShapeCastInput input{ proxy, to_b2_vec2(p_translation), p_max_fraction, p_can_encroach };
	return cast_output_to_dict(b2CastShapeCapsule(&c, &input));
}

Dictionary Box2DNative::cast_shape_segment(const Dictionary &p_segment, const Dictionary &p_proxy, const Vector2 &p_translation, float p_max_fraction, bool p_can_encroach) const {
	b2ShapeProxy proxy = dict_to_shape_proxy(p_proxy);
	if (proxy.count <= 0) {
		b2CastOutput empty{};
		return cast_output_to_dict(empty);
	}
	b2Segment s = dict_to_segment(p_segment);
	b2ShapeCastInput input{ proxy, to_b2_vec2(p_translation), p_max_fraction, p_can_encroach };
	return cast_output_to_dict(b2CastShapeSegment(&s, &input));
}

Dictionary Box2DNative::cast_shape_polygon(const Dictionary &p_polygon, const Dictionary &p_proxy, const Vector2 &p_translation, float p_max_fraction, bool p_can_encroach) const {
	b2Polygon p = dict_to_polygon(p_polygon);
	b2ShapeProxy proxy = dict_to_shape_proxy(p_proxy);
	if (p.count < 3 || proxy.count <= 0) {
		b2CastOutput empty{};
		return cast_output_to_dict(empty);
	}
	b2ShapeCastInput input{ proxy, to_b2_vec2(p_translation), p_max_fraction, p_can_encroach };
	return cast_output_to_dict(b2CastShapePolygon(&p, &input));
}

Dictionary Box2DNative::cast_shape_pair(const Dictionary &p_proxy_a, const Dictionary &p_proxy_b, const Transform2D &p_transform_b_in_a, const Vector2 &p_translation_b, float p_max_fraction, bool p_can_encroach) const {
	b2ShapeProxy pa = dict_to_shape_proxy(p_proxy_a);
	b2ShapeProxy pb = dict_to_shape_proxy(p_proxy_b);
	if (pa.count <= 0 || pb.count <= 0) {
		b2CastOutput empty{};
		return cast_output_to_dict(empty);
	}
	b2ShapeCastPairInput input{};
	input.proxyA = pa;
	input.proxyB = pb;
	input.transform = to_b2_transform(p_transform_b_in_a);
	input.translationB = to_b2_vec2(p_translation_b);
	input.maxFraction = p_max_fraction;
	input.canEncroach = p_can_encroach;
	return cast_output_to_dict(b2CastShape(&input));
}

Dictionary Box2DNative::make_proxy(const PackedVector2Array &p_points, float p_radius) const {
	int n = p_points.size();
	if (n <= 0) {
		b2ShapeProxy empty{};
		return shape_proxy_to_dict(empty);
	}
	if (n > B2_MAX_POLYGON_VERTICES) {
		n = B2_MAX_POLYGON_VERTICES;
	}
	b2Vec2 buf[B2_MAX_POLYGON_VERTICES];
	for (int i = 0; i < n; ++i) {
		buf[i] = to_b2_vec2(p_points[i]);
	}
	return shape_proxy_to_dict(b2MakeProxy(buf, n, p_radius));
}

Dictionary Box2DNative::make_offset_proxy(const PackedVector2Array &p_points, float p_radius, const Vector2 &p_position, float p_rotation) const {
	int n = p_points.size();
	if (n <= 0) {
		b2ShapeProxy empty{};
		return shape_proxy_to_dict(empty);
	}
	if (n > B2_MAX_POLYGON_VERTICES) {
		n = B2_MAX_POLYGON_VERTICES;
	}
	b2Vec2 buf[B2_MAX_POLYGON_VERTICES];
	for (int i = 0; i < n; ++i) {
		buf[i] = to_b2_vec2(p_points[i]);
	}
	return shape_proxy_to_dict(b2MakeOffsetProxy(buf, n, p_radius, to_b2_vec2(p_position), to_b2_rot(p_rotation)));
}

// --- Distance, Sweep, TOI & Manifolds ---

Dictionary Box2DNative::compute_segment_distance(const Vector2 &p_p1, const Vector2 &p_q1, const Vector2 &p_p2, const Vector2 &p_q2) const {
	b2SegmentDistanceResult res = b2ComputeSegmentDistance(to_b2_vec2(p_p1), to_b2_vec2(p_q1), to_b2_vec2(p_p2), to_b2_vec2(p_q2));
	Dictionary d;
	d["closest1"] = from_b2_vec2(res.closest1);
	d["closest2"] = from_b2_vec2(res.closest2);
	d["fraction1"] = res.fraction1;
	d["fraction2"] = res.fraction2;
	d["distance_squared"] = res.distanceSquared;
	return d;
}

Dictionary Box2DNative::compute_shape_distance(const Dictionary &p_proxy_a, const Dictionary &p_proxy_b, const Transform2D &p_transform_b_in_a, bool p_use_radii) const {
	b2ShapeProxy pa = dict_to_shape_proxy(p_proxy_a);
	b2ShapeProxy pb = dict_to_shape_proxy(p_proxy_b);
	Dictionary d;
	if (pa.count <= 0 || pb.count <= 0) {
		d["point_a"] = Vector2();
		d["point_b"] = Vector2();
		d["normal"] = Vector2();
		d["distance"] = 0.0f;
		d["iterations"] = 0;
		d["simplex_count"] = 0;
		return d;
	}
	b2DistanceInput input{};
	input.proxyA = pa;
	input.proxyB = pb;
	input.transform = to_b2_transform(p_transform_b_in_a);
	input.useRadii = p_use_radii;
	b2SimplexCache cache = b2_emptySimplexCache;
	b2DistanceOutput out = b2ComputeShapeDistance(&input, &cache, nullptr, 0);
	d["point_a"] = from_b2_vec2(out.pointA);
	d["point_b"] = from_b2_vec2(out.pointB);
	d["normal"] = from_b2_vec2(out.normal);
	d["distance"] = out.distance;
	d["iterations"] = out.iterations;
	d["simplex_count"] = out.simplexCount;
	return d;
}

Transform2D Box2DNative::get_sweep_transform(const Dictionary &p_sweep, float p_time) const {
	b2Sweep sweep = dict_to_sweep(p_sweep);
	return from_b2_transform(b2GetSweepTransform(&sweep, p_time));
}

Dictionary Box2DNative::compute_time_of_impact(const Dictionary &p_proxy_a, const Dictionary &p_proxy_b, const Dictionary &p_sweep_a, const Dictionary &p_sweep_b, float p_max_fraction) const {
	b2ShapeProxy pa = dict_to_shape_proxy(p_proxy_a);
	b2ShapeProxy pb = dict_to_shape_proxy(p_proxy_b);
	Dictionary d;
	if (pa.count <= 0 || pb.count <= 0) {
		d["state"] = static_cast<int>(b2_toiStateFailed);
		d["point"] = Vector2();
		d["normal"] = Vector2();
		d["fraction"] = 0.0f;
		return d;
	}
	b2TOIInput input{};
	input.proxyA = pa;
	input.proxyB = pb;
	input.sweepA = dict_to_sweep(p_sweep_a);
	input.sweepB = dict_to_sweep(p_sweep_b);
	input.maxFraction = p_max_fraction;
	b2TOIOutput out = b2ComputeTimeOfImpact(&input);
	d["state"] = static_cast<int>(out.state);
	d["point"] = from_b2_vec2(out.point);
	d["normal"] = from_b2_vec2(out.normal);
	d["fraction"] = out.fraction;
	return d;
}

Dictionary Box2DNative::collide_circles(const Dictionary &p_circle_a, const Dictionary &p_circle_b, const Transform2D &p_xf) const {
	b2Circle a = dict_to_circle(p_circle_a);
	b2Circle b = dict_to_circle(p_circle_b);
	return local_manifold_to_dict(b2CollideCircles(&a, &b, to_b2_transform(p_xf)));
}

Dictionary Box2DNative::collide_capsule_and_circle(const Dictionary &p_capsule_a, const Dictionary &p_circle_b, const Transform2D &p_xf) const {
	b2Capsule a = dict_to_capsule(p_capsule_a);
	b2Circle b = dict_to_circle(p_circle_b);
	return local_manifold_to_dict(b2CollideCapsuleAndCircle(&a, &b, to_b2_transform(p_xf)));
}

Dictionary Box2DNative::collide_segment_and_circle(const Dictionary &p_segment_a, const Dictionary &p_circle_b, const Transform2D &p_xf) const {
	b2Segment a = dict_to_segment(p_segment_a);
	b2Circle b = dict_to_circle(p_circle_b);
	return local_manifold_to_dict(b2CollideSegmentAndCircle(&a, &b, to_b2_transform(p_xf)));
}

Dictionary Box2DNative::collide_polygon_and_circle(const Dictionary &p_polygon_a, const Dictionary &p_circle_b, const Transform2D &p_xf) const {
	b2Polygon a = dict_to_polygon(p_polygon_a);
	if (a.count < 3) {
		b2LocalManifold empty{};
		return local_manifold_to_dict(empty);
	}
	b2Circle b = dict_to_circle(p_circle_b);
	return local_manifold_to_dict(b2CollidePolygonAndCircle(&a, &b, to_b2_transform(p_xf)));
}

Dictionary Box2DNative::collide_capsules(const Dictionary &p_capsule_a, const Dictionary &p_capsule_b, const Transform2D &p_xf) const {
	b2Capsule a = dict_to_capsule(p_capsule_a);
	b2Capsule b = dict_to_capsule(p_capsule_b);
	return local_manifold_to_dict(b2CollideCapsules(&a, &b, to_b2_transform(p_xf)));
}

Dictionary Box2DNative::collide_segment_and_capsule(const Dictionary &p_segment_a, const Dictionary &p_capsule_b, const Transform2D &p_xf) const {
	b2Segment a = dict_to_segment(p_segment_a);
	b2Capsule b = dict_to_capsule(p_capsule_b);
	return local_manifold_to_dict(b2CollideSegmentAndCapsule(&a, &b, to_b2_transform(p_xf)));
}

Dictionary Box2DNative::collide_polygon_and_capsule(const Dictionary &p_polygon_a, const Dictionary &p_capsule_b, const Transform2D &p_xf) const {
	b2Polygon a = dict_to_polygon(p_polygon_a);
	if (a.count < 3) {
		b2LocalManifold empty{};
		return local_manifold_to_dict(empty);
	}
	b2Capsule b = dict_to_capsule(p_capsule_b);
	return local_manifold_to_dict(b2CollidePolygonAndCapsule(&a, &b, to_b2_transform(p_xf)));
}

Dictionary Box2DNative::collide_polygons(const Dictionary &p_polygon_a, const Dictionary &p_polygon_b, const Transform2D &p_xf) const {
	b2Polygon a = dict_to_polygon(p_polygon_a);
	b2Polygon b = dict_to_polygon(p_polygon_b);
	if (a.count < 3 || b.count < 3) {
		b2LocalManifold empty{};
		return local_manifold_to_dict(empty);
	}
	return local_manifold_to_dict(b2CollidePolygons(&a, &b, to_b2_transform(p_xf)));
}

Dictionary Box2DNative::collide_segment_and_polygon(const Dictionary &p_segment_a, const Dictionary &p_polygon_b, const Transform2D &p_xf) const {
	b2Polygon b = dict_to_polygon(p_polygon_b);
	if (b.count < 3) {
		b2LocalManifold empty{};
		return local_manifold_to_dict(empty);
	}
	b2Segment a = dict_to_segment(p_segment_a);
	return local_manifold_to_dict(b2CollideSegmentAndPolygon(&a, &b, to_b2_transform(p_xf)));
}

Dictionary Box2DNative::collide_chain_segment_and_circle(const Dictionary &p_segment_a, const Dictionary &p_circle_b, const Transform2D &p_xf) const {
	b2ChainSegment a = dict_to_chain_segment(p_segment_a);
	b2Circle b = dict_to_circle(p_circle_b);
	return local_manifold_to_dict(b2CollideChainSegmentAndCircle(&a, &b, to_b2_transform(p_xf)));
}

Dictionary Box2DNative::collide_chain_segment_and_capsule(const Dictionary &p_segment_a, const Dictionary &p_capsule_b, const Transform2D &p_xf) const {
	b2ChainSegment a = dict_to_chain_segment(p_segment_a);
	b2Capsule b = dict_to_capsule(p_capsule_b);
	b2SimplexCache cache = b2_emptySimplexCache;
	return local_manifold_to_dict(b2CollideChainSegmentAndCapsule(&a, &b, to_b2_transform(p_xf), &cache));
}

Dictionary Box2DNative::collide_chain_segment_and_polygon(const Dictionary &p_segment_a, const Dictionary &p_polygon_b, const Transform2D &p_xf) const {
	b2Polygon b = dict_to_polygon(p_polygon_b);
	if (b.count < 3) {
		b2LocalManifold empty{};
		return local_manifold_to_dict(empty);
	}
	b2ChainSegment a = dict_to_chain_segment(p_segment_a);
	b2SimplexCache cache = b2_emptySimplexCache;
	return local_manifold_to_dict(b2CollideChainSegmentAndPolygon(&a, &b, to_b2_transform(p_xf), &cache));
}

// --- Character Mover Plane Solver ---

Dictionary Box2DNative::solve_planes(const Vector2 &p_target_delta, const Array &p_planes) const {
	std::vector<b2CollisionPlane> planes;
	planes.reserve(static_cast<size_t>(p_planes.size()));
	for (int i = 0; i < p_planes.size(); ++i) {
		planes.push_back(dict_to_collision_plane(p_planes[i]));
	}
	b2PlaneSolverResult res = b2SolvePlanes(to_b2_vec2(p_target_delta), planes.empty() ? nullptr : planes.data(), static_cast<int>(planes.size()));
	Array out_planes;
	for (const b2CollisionPlane &cp : planes) {
		out_planes.push_back(collision_plane_to_dict(cp));
	}
	Dictionary d;
	d["delta"] = from_b2_vec2(res.delta);
	d["iteration_count"] = res.iterationCount;
	d["planes"] = out_planes;
	return d;
}

Vector2 Box2DNative::clip_vector(const Vector2 &p_vector, const Array &p_planes) const {
	if (p_planes.is_empty()) {
		return p_vector;
	}
	std::vector<b2CollisionPlane> planes;
	planes.reserve(static_cast<size_t>(p_planes.size()));
	for (int i = 0; i < p_planes.size(); ++i) {
		planes.push_back(dict_to_collision_plane(p_planes[i]));
	}
	return from_b2_vec2(b2ClipVector(to_b2_vec2(p_vector), planes.data(), static_cast<int>(planes.size())));
}

// --- Math, Diagnostics, Timer & Library Info ---

float Box2DNative::atan2(float p_y, float p_x) const {
	return b2Atan2(p_y, p_x);
}

float Box2DNative::compute_rotation_between_unit_vectors(const Vector2 &p_v1, const Vector2 &p_v2) const {
	return from_b2_rot(b2ComputeRotationBetweenUnitVectors(to_b2_vec2(p_v1), to_b2_vec2(p_v2)));
}

Dictionary Box2DNative::get_version() const {
	b2Version v = b2GetVersion();
	Dictionary d;
	d["major"] = v.major;
	d["minor"] = v.minor;
	d["revision"] = v.revision;
	return d;
}

int64_t Box2DNative::get_byte_count() const {
	return static_cast<int64_t>(b2GetByteCount());
}

int32_t Box2DNative::get_graph_color(int32_t p_index) const {
	if (p_index < 0 || p_index >= B2_GRAPH_COLOR_COUNT) {
		return 0;
	}
	return static_cast<int32_t>(b2GetGraphColor(p_index));
}

int64_t Box2DNative::get_ticks() const {
	return static_cast<int64_t>(b2GetTicks());
}

float Box2DNative::get_milliseconds(int64_t p_ticks) const {
	return b2GetMilliseconds(static_cast<uint64_t>(p_ticks));
}

Dictionary Box2DNative::get_milliseconds_and_reset(int64_t p_ticks) const {
	uint64_t ticks = static_cast<uint64_t>(p_ticks);
	float ms = b2GetMillisecondsAndReset(&ticks);
	Dictionary d;
	d["milliseconds"] = ms;
	d["ticks"] = static_cast<int64_t>(ticks);
	return d;
}

bool Box2DNative::is_avx2_available() const {
	return b2IsAVX2Available();
}

bool Box2DNative::is_double_precision() const {
	return b2IsDoublePrecision();
}

void Box2DNative::set_length_units_per_meter(float p_length_units) {
	if (p_length_units > 0.0f) {
		b2SetLengthUnitsPerMeter(p_length_units);
	}
}

float Box2DNative::get_length_units_per_meter() const {
	return b2GetLengthUnitsPerMeter();
}
