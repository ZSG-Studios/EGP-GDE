#pragma once

#include "box3d_shape_3d.h"
#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/templates/local_vector.hpp>

class Box3DShape3D;
class Box3DCollisionObject3D;

class Box3DShapeInstance {
public:
	explicit Box3DShapeInstance(
			Box3DCollisionObject3D *p_object,
			Box3DShape3D *p_shape,
			const Transform3D &p_transform,
			bool p_disabled);

	~Box3DShapeInstance();

	Box3DShapeInstance(const Box3DShapeInstance &) = delete;
	Box3DShapeInstance &operator=(const Box3DShapeInstance &) = delete;

	void set_shape(Box3DShape3D *p_shape);
	Box3DShape3D *get_shape() const { return shape; }

	void set_index(int p_index) { index = p_index; }
	int get_index() const { return index; }

	void set_transform(const Transform3D &p_transform) { transform = p_transform; }
	Transform3D get_transform() const { return transform; }

	void set_disabled(bool p_disabled) { disabled = p_disabled; }
	bool get_disabled() const { return disabled; }

	/// Shape transform with parent body scale/shear applied (without parent rotation/translation).
	Transform3D get_local_scaled_transform() const;
	Transform3D get_local_scaled_transform_with_parent(const Transform3D &p_parent_transform) const;
	b3ShapeDef get_shape_def();

	void build();

	void add_shape_id(b3ShapeId p_id) { shape_ids.push_back(p_id); }
	const LocalVector<b3ShapeId> &get_shape_ids() const { return shape_ids; }
	void clear_shape_ids() { shape_ids.clear(); }

	/// Box3D mesh and heightfield shapes borrow pointers to their backing data for the shape's
	/// lifetime. Ownership is tied to this instance and freed only after b3DestroyShape runs.
	void set_owned_mesh(b3MeshData *p_mesh);
	void set_owned_height_field(b3HeightFieldData *p_hf);
	void set_owned_compound(b3CompoundData *p_compound);
	void clear_owned_geometry();

	bool is_separation_ray() const { return shape_type == PhysicsServer3D::SHAPE_SEPARATION_RAY; }
	PhysicsServer3D::ShapeType get_shape_type() const { return shape_type; }

	Box3DCollisionObject3D *get_collision_object() const { return object; }

private:
	Box3DCollisionObject3D *object = nullptr;
	Box3DShape3D *shape = nullptr;
	PhysicsServer3D::ShapeType shape_type = PhysicsServer3D::SHAPE_CUSTOM;

	LocalVector<b3ShapeId> shape_ids;
	b3MeshData *owned_mesh = nullptr;
	b3HeightFieldData *owned_height_field = nullptr;
	b3CompoundData *owned_compound = nullptr;

	int index = -1;
	Transform3D transform;
	bool disabled = false;
};
