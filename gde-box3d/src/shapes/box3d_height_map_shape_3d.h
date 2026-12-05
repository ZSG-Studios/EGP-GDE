#pragma once

#include "box3d_shape_3d.h"

class Box3DHeightMapShape3D final : public Box3DShape3D {
public:
	void add_to_body(Box3DShapeInstance *p_instance) const override;
	int cast(const CastQuery &p_query, const Transform3D &p_transform, LocalVector<CastHit> &p_results) const override { return 0; }
	int overlap(const OverlapQuery &p_query, const Transform3D &p_transform, LocalVector<ShapeOverlap> &p_results) const override { return 0; }

	PhysicsServer3D::ShapeType get_type() const override { return PhysicsServer3D::SHAPE_HEIGHTMAP; }

	/// Builds a centered grid b3MeshData supporting arbitrary Godot transforms, rotations, scales, and NaN holes.
	/// This is the only height map path: see the note in add_to_body for why Box3D's native
	/// b3HeightFieldData cannot represent a Godot HeightMapShape3D faithfully.
	static b3MeshData *make_heightmap_mesh(const Transform3D &p_transform, const Variant &p_data);
};
