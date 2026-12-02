#include "box3d_capsule_shape_3d.h"
#include "../bodies/box3d_collision_object_3d.h"
#include "box3d_shape_instance.h"

void Box3DCapsuleShape3D::add_to_body(Box3DShapeInstance *p_instance) const {
	b3Capsule capsule;
	b3Sphere sphere;
	bool is_sphere = false;
	if (!make_capsule(p_instance->get_local_scaled_transform(), data, capsule, sphere, is_sphere)) {
		return;
	}
	b3ShapeDef shape_def = p_instance->get_shape_def();
	b3ShapeId id = is_sphere
			? b3CreateSphereShape(p_instance->get_collision_object()->get_body_id(), &shape_def, &sphere)
			: b3CreateCapsuleShape(p_instance->get_collision_object()->get_body_id(), &shape_def, &capsule);
	p_instance->add_shape_id(id);
}

int Box3DCapsuleShape3D::cast(const CastQuery &p_query, const Transform3D &p_transform, LocalVector<CastHit> &p_results) const {
	b3Capsule capsule;
	b3Sphere sphere;
	bool is_sphere = false;
	if (!make_capsule(p_transform, data, capsule, sphere, is_sphere)) {
		return 0;
	}
	Box3DShapePrimitive prim = is_sphere ? Box3DShapePrimitive(sphere) : Box3DShapePrimitive(capsule);
	return box3d_cast_shape(prim, p_query, p_results);
}

int Box3DCapsuleShape3D::overlap(const OverlapQuery &p_query, const Transform3D &p_transform, LocalVector<ShapeOverlap> &p_results) const {
	b3Capsule capsule;
	b3Sphere sphere;
	bool is_sphere = false;
	if (!make_capsule(p_transform, data, capsule, sphere, is_sphere)) {
		return 0;
	}
	Box3DShapePrimitive prim = is_sphere ? Box3DShapePrimitive(sphere) : Box3DShapePrimitive(capsule);
	return box3d_overlap_shape(prim, p_query, p_results);
}

bool Box3DCapsuleShape3D::make_capsule(const Transform3D &p_transform, const Variant &p_data, b3Capsule &r_capsule, b3Sphere &r_sphere, bool &r_is_sphere) {
	ERR_FAIL_COND_V(p_data.get_type() != Variant::DICTIONARY, false);

	Dictionary dict = p_data;
	Variant v_height = dict.get("height", Variant());
	Variant v_radius = dict.get("radius", Variant());
	ERR_FAIL_COND_V(v_height.get_type() != Variant::FLOAT && v_height.get_type() != Variant::INT, false);
	ERR_FAIL_COND_V(v_radius.get_type() != Variant::FLOAT && v_radius.get_type() != Variant::INT, false);

	float height = v_height;
	float radius = v_radius;

	Vector3 scale = p_transform.basis.get_scale().abs();
	float radial_scale = Math::max(scale.x, scale.z);
	float axial_scale = scale.y;

	radius = Math::max(radius * radial_scale, B3_LINEAR_SLOP);
	height = height * axial_scale;

	float half_segment = 0.5f * height - radius;
	if (half_segment * 2.0f <= B3_MIN_CAPSULE_LENGTH) {
		r_is_sphere = true;
		r_sphere.center = to_box3d(p_transform.origin);
		r_sphere.radius = radius;
		return true;
	}

	r_is_sphere = false;
	Vector3 up = p_transform.basis.get_column(1).normalized();
	Vector3 center1 = p_transform.origin + up * half_segment;
	Vector3 center2 = p_transform.origin - up * half_segment;

	r_capsule.center1 = to_box3d(center1);
	r_capsule.center2 = to_box3d(center2);
	r_capsule.radius = radius;

	return true;
}
