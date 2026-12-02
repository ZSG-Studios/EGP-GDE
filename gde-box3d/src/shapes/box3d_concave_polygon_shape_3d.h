#pragma once

#include "box3d_shape_3d.h"

class Box3DConcavePolygonShape3D final : public Box3DShape3D {
public:
	void add_to_body(Box3DShapeInstance *p_instance) const override;
	int cast(const CastQuery &p_query, const Transform3D &p_transform, LocalVector<CastHit> &p_results) const override { return 0; }
	int overlap(const OverlapQuery &p_query, const Transform3D &p_transform, LocalVector<ShapeOverlap> &p_results) const override { return 0; }

	PhysicsServer3D::ShapeType get_type() const override { return PhysicsServer3D::SHAPE_CONCAVE_POLYGON; }

	static b3MeshData *make_mesh(const Transform3D &p_transform, const Variant &p_data);
};
