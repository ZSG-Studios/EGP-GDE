#include "box3d_box_shape_3d.h"
#include "../bodies/box3d_collision_object_3d.h"
#include "box3d_shape_instance.h"

void Box3DBoxShape3D::add_to_body(Box3DShapeInstance *p_instance) const {
	b3BoxHull box;
	if (!make_box(p_instance->get_local_scaled_transform(), data, box)) {
		return;
	}
	b3ShapeDef shape_def = p_instance->get_shape_def();
	b3ShapeId id = b3CreateHullShape(p_instance->get_collision_object()->get_body_id(), &shape_def, &box.base);
	p_instance->add_shape_id(id);
}

int Box3DBoxShape3D::cast(const CastQuery &p_query, const Transform3D &p_transform, LocalVector<CastHit> &p_results) const {
	b3BoxHull box;
	if (!make_box(p_transform, data, box)) {
		return 0;
	}
	return box3d_cast_shape(Box3DShapePrimitive(box), p_query, p_results);
}

int Box3DBoxShape3D::overlap(const OverlapQuery &p_query, const Transform3D &p_transform, LocalVector<ShapeOverlap> &p_results) const {
	b3BoxHull box;
	if (!make_box(p_transform, data, box)) {
		return 0;
	}
	return box3d_overlap_shape(Box3DShapePrimitive(box), p_query, p_results);
}

bool Box3DBoxShape3D::make_box(const Transform3D &p_transform, const Variant &p_data, b3BoxHull &r_box) {
	ERR_FAIL_COND_V(p_data.get_type() != Variant::VECTOR3, false);

	Vector3 half_extents = p_data;
	Vector3 scale = p_transform.basis.get_scale().abs();
	float min_half = B3_LINEAR_SLOP;

	float hx = Math::max((float)(Math::abs(half_extents.x) * scale.x), min_half);
	float hy = Math::max((float)(Math::abs(half_extents.y) * scale.y), min_half);
	float hz = Math::max((float)(Math::abs(half_extents.z) * scale.z), min_half);

	b3Transform xf = to_box3d(p_transform);
	r_box = b3MakeTransformedBoxHull(hx, hy, hz, xf);

	return true;
}
