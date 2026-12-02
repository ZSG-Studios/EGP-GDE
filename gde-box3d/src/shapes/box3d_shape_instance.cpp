#include "box3d_shape_instance.h"
#include "../bodies/box3d_collision_object_3d.h"

Box3DShapeInstance::Box3DShapeInstance(
		Box3DCollisionObject3D *p_object,
		Box3DShape3D *p_shape,
		const Transform3D &p_transform,
		bool p_disabled) :
		object(p_object),
		shape(p_shape),
		transform(p_transform),
		disabled(p_disabled) {
	ERR_FAIL_NULL(shape);
	shape->add_object_reference(object);
	shape_type = shape->get_type();
}

Box3DShapeInstance::~Box3DShapeInstance() {
	if (shape && object) {
		shape->remove_from_body(this);
		shape->remove_object_reference(object);
	} else {
		clear_owned_geometry();
	}
}

void Box3DShapeInstance::set_shape(Box3DShape3D *p_shape) {
	if (shape == p_shape) {
		return;
	}
	if (shape && object) {
		shape->remove_from_body(this);
		shape->remove_object_reference(object);
	}
	shape = p_shape;
	if (shape) {
		shape_type = shape->get_type();
		if (object) {
			shape->add_object_reference(object);
		}
	} else {
		shape_type = PhysicsServer3D::SHAPE_CUSTOM;
	}
}

void Box3DShapeInstance::build() {
	ERR_FAIL_COND(!shape);
	ERR_FAIL_COND(!object);

	shape->remove_from_body(this);

	if (disabled) {
		return;
	}

	shape->add_to_body(this);
}

Transform3D Box3DShapeInstance::get_local_scaled_transform() const {
	return get_local_scaled_transform_with_parent(object->get_transform());
}

Transform3D Box3DShapeInstance::get_local_scaled_transform_with_parent(const Transform3D &p_parent_transform) const {
	// Remove parent's orthonormal rotation so only scale/shear is baked into local shape geometry.
	Basis parent_rot(p_parent_transform.basis.get_rotation_quaternion());
	Basis parent_scale_shear = parent_rot.transposed() * p_parent_transform.basis;
	return Transform3D(parent_scale_shear, Vector3()) * transform;
}

b3ShapeDef Box3DShapeInstance::get_shape_def() {
	b3ShapeDef shape_def = object->get_shape_def();
	shape_def.userData = this;
	return shape_def;
}

void Box3DShapeInstance::set_owned_mesh(b3MeshData *p_mesh) {
	if (owned_mesh) {
		b3DestroyMesh(owned_mesh);
	}
	owned_mesh = p_mesh;
}

void Box3DShapeInstance::set_owned_height_field(b3HeightFieldData *p_hf) {
	if (owned_height_field) {
		b3DestroyHeightField(owned_height_field);
	}
	owned_height_field = p_hf;
}

void Box3DShapeInstance::set_owned_compound(b3CompoundData *p_compound) {
	if (owned_compound) {
		b3DestroyCompound(owned_compound);
	}
	owned_compound = p_compound;
}

void Box3DShapeInstance::clear_owned_geometry() {
	if (owned_mesh) {
		b3DestroyMesh(owned_mesh);
		owned_mesh = nullptr;
	}
	if (owned_height_field) {
		b3DestroyHeightField(owned_height_field);
		owned_height_field = nullptr;
	}
	if (owned_compound) {
		b3DestroyCompound(owned_compound);
		owned_compound = nullptr;
	}
}
