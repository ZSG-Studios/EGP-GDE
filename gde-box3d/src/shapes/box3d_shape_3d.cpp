#include "box3d_shape_3d.h"
#include "../bodies/box3d_collision_object_3d.h"
#include "box3d_shape_instance.h"

Box3DShape3D::~Box3DShape3D() {
	remove_from_all_objects();
}

void Box3DShape3D::remove_from_body(Box3DShapeInstance *p_instance) const {
	for (b3ShapeId shape_id : p_instance->get_shape_ids()) {
		if (b3Shape_IsValid(shape_id)) {
			b3DestroyShape(shape_id, false);
		}
	}
	p_instance->clear_shape_ids();
	p_instance->clear_owned_geometry();
}

void Box3DShape3D::set_data(const Variant &p_data) {
	data = p_data;
	update_instances();
}

void Box3DShape3D::set_margin(float p_margin) {
	if (Math::is_equal_approx(margin, p_margin)) {
		return;
	}
	margin = p_margin;
	update_instances();
}

void Box3DShape3D::update_instances() {
	for (const auto &[owner, ref_count] : ref_counts_by_object) {
		owner->shape_updated(this);
	}
}

void Box3DShape3D::add_object_reference(Box3DCollisionObject3D *p_owner) {
	ref_counts_by_object[p_owner]++;
}

void Box3DShape3D::remove_object_reference(Box3DCollisionObject3D *p_owner) {
	if (--ref_counts_by_object[p_owner] <= 0) {
		ref_counts_by_object.erase(p_owner);
	}
}

void Box3DShape3D::remove_from_all_objects() {
	// Iterate a snapshot, since dropping a shape reaches back in and erases the entry.
	const HashMap<Box3DCollisionObject3D *, int> ref_counts_by_owner_copy(ref_counts_by_object);
	for (const auto &[owner, ref_count] : ref_counts_by_owner_copy) {
		owner->remove_shape(this);
	}
}
