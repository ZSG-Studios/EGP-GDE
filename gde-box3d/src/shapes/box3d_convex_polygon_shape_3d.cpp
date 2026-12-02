#include "box3d_convex_polygon_shape_3d.h"
#include "../bodies/box3d_collision_object_3d.h"
#include "box3d_shape_instance.h"

void Box3DConvexPolygonShape3D::add_to_body(Box3DShapeInstance *p_instance) const {
	SharedHullPtr hull = make_hull(p_instance->get_local_scaled_transform(), data);
	if (!hull) {
		return;
	}
	b3ShapeDef shape_def = p_instance->get_shape_def();
	b3ShapeId id = b3CreateHullShape(p_instance->get_collision_object()->get_body_id(), &shape_def, hull.get());
	p_instance->add_shape_id(id);
}

int Box3DConvexPolygonShape3D::cast(const CastQuery &p_query, const Transform3D &p_transform, LocalVector<CastHit> &p_results) const {
	SharedHullPtr hull = make_hull(p_transform, data);
	if (!hull) {
		return 0;
	}
	return box3d_cast_shape(Box3DShapePrimitive(hull), p_query, p_results);
}

int Box3DConvexPolygonShape3D::overlap(const OverlapQuery &p_query, const Transform3D &p_transform, LocalVector<ShapeOverlap> &p_results) const {
	SharedHullPtr hull = make_hull(p_transform, data);
	if (!hull) {
		return 0;
	}
	return box3d_overlap_shape(Box3DShapePrimitive(hull), p_query, p_results);
}

SharedHullPtr Box3DConvexPolygonShape3D::make_hull(const Transform3D &p_transform, const Variant &p_data) {
	ERR_FAIL_COND_V(p_data.get_type() != Variant::PACKED_VECTOR3_ARRAY, nullptr);

	PackedVector3Array arr = p_data;
	int point_count = (int)arr.size();
	if (point_count < 4) {
		return nullptr;
	}

	LocalVector<b3Vec3> points;
	points.resize(point_count);
	const Vector3 *src = arr.ptr();
	for (int i = 0; i < point_count; i++) {
		points[i] = to_box3d(p_transform.xform(src[i]));
	}

	b3HullData *hull = b3CreateHull(points.ptr(), point_count, B3_MAX_HULL_VERTICES);
	ERR_FAIL_NULL_V_MSG(hull, nullptr, "Box3D: Failed to compute convex hull from point cloud.");

	return box3d_make_shared_hull(hull);
}
