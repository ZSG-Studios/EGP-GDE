#include "box3d_world_boundary_shape_3d.h"
#include "../bodies/box3d_collision_object_3d.h"
#include "../box3d_project_settings.h"
#include "box3d_shape_instance.h"

void Box3DWorldBoundaryShape3D::add_to_body(Box3DShapeInstance *p_instance) const {
	b3BoxHull box;
	if (!make_boundary(p_instance->get_local_scaled_transform(), data, box)) {
		return;
	}
	b3ShapeDef shape_def = p_instance->get_shape_def();
	b3ShapeId id = b3CreateHullShape(p_instance->get_collision_object()->get_body_id(), &shape_def, &box.base);
	p_instance->add_shape_id(id);
}

int Box3DWorldBoundaryShape3D::cast(const CastQuery &p_query, const Transform3D &p_transform, LocalVector<CastHit> &p_results) const {
	b3BoxHull box;
	if (!make_boundary(p_transform, data, box)) {
		return 0;
	}
	return box3d_cast_shape(Box3DShapePrimitive(box), p_query, p_results);
}

int Box3DWorldBoundaryShape3D::overlap(const OverlapQuery &p_query, const Transform3D &p_transform, LocalVector<ShapeOverlap> &p_results) const {
	b3BoxHull box;
	if (!make_boundary(p_transform, data, box)) {
		return 0;
	}
	return box3d_overlap_shape(Box3DShapePrimitive(box), p_query, p_results);
}

bool Box3DWorldBoundaryShape3D::make_boundary(const Transform3D &p_transform, const Variant &p_data, b3BoxHull &r_box) {
	ERR_FAIL_COND_V(p_data.get_type() != Variant::PLANE, false);

	Plane plane = p_data;
	ERR_FAIL_COND_V(plane.normal.is_zero_approx(), false);
	Vector3 local_normal = plane.normal.normalized();

	// Transform the plane into the shape's local/world frame.
	Vector3 world_point = p_transform.xform(local_normal * plane.d);
	Vector3 world_normal = p_transform.basis.xform(local_normal).normalized();
	ERR_FAIL_COND_V(world_normal.is_zero_approx(), false);

	float size = Box3DProjectSettings::get_world_boundary_size() * b3GetLengthUnitsPerMeter();
	float half_extent = 0.5f * size;

	// Build a quaternion aligning local +Y to the plane normal, with the top face (+Y) on the plane.
	b3Quat rot = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisY, to_box3d(world_normal));
	Vector3 box_center = world_point - world_normal * half_extent;

	b3Transform xf = { to_box3d(box_center), rot };
	r_box = b3MakeTransformedBoxHull(half_extent, half_extent, half_extent, xf);

	return true;
}
