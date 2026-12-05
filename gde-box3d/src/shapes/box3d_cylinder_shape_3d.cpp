#include "box3d_cylinder_shape_3d.h"
#include "../bodies/box3d_collision_object_3d.h"
#include "../box3d_project_settings.h"
#include "box3d_shape_instance.h"

void Box3DCylinderShape3D::add_to_body(Box3DShapeInstance *p_instance) const {
	SharedHullPtr hull = make_cylinder_hull(p_instance->get_local_scaled_transform(), data);
	if (!hull) {
		return;
	}
	b3ShapeDef shape_def = p_instance->get_shape_def();
	b3ShapeId id = b3CreateHullShape(p_instance->get_collision_object()->get_body_id(), &shape_def, hull.get());
	p_instance->add_shape_id(id);
}

int Box3DCylinderShape3D::cast(const CastQuery &p_query, const Transform3D &p_transform, LocalVector<CastHit> &p_results) const {
	SharedHullPtr hull = make_cylinder_hull(p_transform, data);
	if (!hull) {
		return 0;
	}
	return box3d_cast_shape(Box3DShapePrimitive(hull), p_query, p_results);
}

int Box3DCylinderShape3D::overlap(const OverlapQuery &p_query, const Transform3D &p_transform, LocalVector<ShapeOverlap> &p_results) const {
	SharedHullPtr hull = make_cylinder_hull(p_transform, data);
	if (!hull) {
		return 0;
	}
	return box3d_overlap_shape(Box3DShapePrimitive(hull), p_query, p_results);
}

SharedHullPtr Box3DCylinderShape3D::make_cylinder_hull(const Transform3D &p_transform, const Variant &p_data) {
	ERR_FAIL_COND_V(p_data.get_type() != Variant::DICTIONARY, nullptr);

	Dictionary dict = p_data;
	Variant v_height = dict.get("height", Variant());
	Variant v_radius = dict.get("radius", Variant());
	ERR_FAIL_COND_V(v_height.get_type() != Variant::FLOAT && v_height.get_type() != Variant::INT, nullptr);
	ERR_FAIL_COND_V(v_radius.get_type() != Variant::FLOAT && v_radius.get_type() != Variant::INT, nullptr);

	float height = Math::max((float)v_height, 2.0f * B3_LINEAR_SLOP);
	float radius = Math::max((float)v_radius, B3_LINEAR_SLOP);
	int sides = Box3DProjectSettings::get_cylinder_sides();

	// b3CreateCylinder spans [yOffset, yOffset + height], so center at origin with -0.5f * height.
	b3HullData *unit_hull = b3CreateCylinder(height, radius, -0.5f * height, sides);
	ERR_FAIL_NULL_V_MSG(unit_hull, nullptr, "Box3D: Failed to create cylinder hull.");

	Vector3 scale = p_transform.basis.get_scale();
	b3Vec3 safe_scale = b3SafeScale(to_box3d(scale));
	b3Transform xf = to_box3d(p_transform);

	b3HullData *transformed = b3CloneAndTransformHull(unit_hull, xf, safe_scale);
	b3DestroyHull(unit_hull);
	ERR_FAIL_NULL_V_MSG(transformed, nullptr, "Box3D: Failed to transform cylinder hull.");

	return box3d_make_shared_hull(transformed);
}
