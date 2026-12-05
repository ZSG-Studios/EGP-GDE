#include "box3d_sphere_shape_3d.h"
#include "../bodies/box3d_collision_object_3d.h"
#include "box3d_shape_instance.h"

void Box3DSphereShape3D::add_to_body(Box3DShapeInstance *p_instance) const {
	b3Sphere shape;
	if (!make_sphere(p_instance->get_local_scaled_transform(), data, shape)) {
		return;
	}
	b3ShapeDef shape_def = p_instance->get_shape_def();
	b3ShapeId id = b3CreateSphereShape(p_instance->get_collision_object()->get_body_id(), &shape_def, &shape);
	p_instance->add_shape_id(id);
}

int Box3DSphereShape3D::cast(const CastQuery &p_query, const Transform3D &p_transform, LocalVector<CastHit> &p_results) const {
	b3Sphere shape;
	if (!make_sphere(p_transform, data, shape)) {
		return 0;
	}
	return box3d_cast_shape(Box3DShapePrimitive(shape), p_query, p_results);
}

int Box3DSphereShape3D::overlap(const OverlapQuery &p_query, const Transform3D &p_transform, LocalVector<ShapeOverlap> &p_results) const {
	b3Sphere shape;
	if (!make_sphere(p_transform, data, shape)) {
		return 0;
	}
	return box3d_overlap_shape(Box3DShapePrimitive(shape), p_query, p_results);
}

bool Box3DSphereShape3D::make_sphere(const Transform3D &p_transform, const Variant &p_data, b3Sphere &r_sphere) {
	ERR_FAIL_COND_V(p_data.get_type() != Variant::FLOAT && p_data.get_type() != Variant::INT, false);

	float radius = p_data;
	Vector3 scale = p_transform.basis.get_scale().abs();
	float uniform_scale = Math::max(scale.x, Math::max(scale.y, scale.z));
	radius = Math::max(radius * uniform_scale, B3_LINEAR_SLOP);

	r_sphere.center = to_box3d(p_transform.origin);
	r_sphere.radius = to_box3d(radius);

	return true;
}
