#include "box3d_separation_ray_shape_3d.h"
#include "../bodies/box3d_collision_object_3d.h"
#include "box3d_shape_instance.h"

void Box3DSeparationRayShape3D::set_data(const Variant &p_data) {
	if (p_data.get_type() == Variant::DICTIONARY) {
		Dictionary dict = p_data;
		Variant v_len = dict.get("length", 1.0f);
		if (v_len.get_type() == Variant::FLOAT || v_len.get_type() == Variant::INT) {
			length = Math::max((float)v_len, B3_LINEAR_SLOP);
		}
		Variant v_slide = dict.get("slide_on_slope", false);
		if (v_slide.get_type() == Variant::BOOL) {
			slide_on_slope = v_slide;
		}
	} else if (p_data.get_type() == Variant::FLOAT || p_data.get_type() == Variant::INT) {
		length = Math::max((float)p_data, B3_LINEAR_SLOP);
	}

	Box3DShape3D::set_data(p_data);
}

void Box3DSeparationRayShape3D::add_to_body(Box3DShapeInstance *p_instance) const {
	// Separation rays are resolved via raycasts during body_test_motion and spring-arm queries
	// rather than adding solid collision geometry to the Box3D rigid body.
	(void)p_instance;
}

int Box3DSeparationRayShape3D::cast(const CastQuery &p_query, const Transform3D &p_transform, LocalVector<CastHit> &p_results) const {
	// Cast along the ray's +Z axis from origin to origin + length * Z.
	Vector3 ray_origin = p_transform.origin;
	Vector3 ray_vec = p_transform.basis.get_column(2) * length;

	CastQueryCollector collector(p_query.max_results, p_query.filter, p_query.find_nearest, p_results);
	b3World_CastRay(p_query.world, to_box3d_pos(ray_origin), to_box3d(ray_vec), p_query.filter->box3d_filter, cast_callback, &collector);
	return collector.count;
}
