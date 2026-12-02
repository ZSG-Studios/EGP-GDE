#pragma once

#include "box3d_shape_3d.h"

class Box3DCapsuleShape3D final : public Box3DShape3D {
public:
	void add_to_body(Box3DShapeInstance *p_instance) const override;
	int cast(const CastQuery &p_query, const Transform3D &p_transform, LocalVector<CastHit> &p_results) const override;
	int overlap(const OverlapQuery &p_query, const Transform3D &p_transform, LocalVector<ShapeOverlap> &p_results) const override;

	PhysicsServer3D::ShapeType get_type() const override { return PhysicsServer3D::SHAPE_CAPSULE; }

	/// Returns true when the geometry is valid. When height <= 2 * radius + B3_MIN_CAPSULE_LENGTH,
	/// r_is_sphere is set to true and r_sphere is populated to avoid Box3D's degenerate capsule assert.
	static bool make_capsule(const Transform3D &p_transform, const Variant &p_data, b3Capsule &r_capsule, b3Sphere &r_sphere, bool &r_is_sphere);
};
