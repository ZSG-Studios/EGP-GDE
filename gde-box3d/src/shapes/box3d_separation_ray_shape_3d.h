#pragma once

#include "box3d_shape_3d.h"

class Box3DSeparationRayShape3D final : public Box3DShape3D {
public:
	void add_to_body(Box3DShapeInstance *p_instance) const override;
	int cast(const CastQuery &p_query, const Transform3D &p_transform, LocalVector<CastHit> &p_results) const override;
	int overlap(const OverlapQuery &p_query, const Transform3D &p_transform, LocalVector<ShapeOverlap> &p_results) const override { return 0; }

	PhysicsServer3D::ShapeType get_type() const override { return PhysicsServer3D::SHAPE_SEPARATION_RAY; }

	void set_data(const Variant &p_data) override;

	float get_length() const { return length; }
	bool get_slide_on_slope() const { return slide_on_slope; }

private:
	float length = 1.0f;
	bool slide_on_slope = false;
};
