#include "box3d_joint_3d.h"

#include "../box3d_project_settings.h"
#include "../spaces/box3d_space_3d.h"

Box3DJoint3D::~Box3DJoint3D() {
	destroy_joint();
}

bool Box3DJoint3D::resolve_bodies(b3BodyId &r_id_a, b3BodyId &r_id_b) {
	if (!body_a || !body_a->in_space()) {
		return false;
	}
	space = body_a->get_space();
	r_id_a = body_a->get_body_id();

	if (body_b) {
		ERR_FAIL_COND_V(!body_b->in_space(), false);
		ERR_FAIL_COND_V(body_b->get_space() != space, false);
		r_id_b = body_b->get_body_id();
	} else {
		r_id_b = space->get_world_anchor_body();
	}

	return b3Body_IsValid(r_id_a) && b3Body_IsValid(r_id_b);
}

void Box3DJoint3D::apply_constraint_tuning() {
	if (!b3Joint_IsValid(joint_id)) {
		return;
	}

	b3Joint_SetConstraintTuning(
			joint_id,
			Box3DProjectSettings::get_joint_hertz(),
			Box3DProjectSettings::get_joint_damping_ratio());
}

void Box3DJoint3D::copy_settings_from(Box3DJoint3D *p_joint) {
	set_rid(p_joint->get_rid());
	set_solver_priority(p_joint->get_solver_priority());
	disable_collisions_between_bodies(p_joint->is_disabled_collisions_between_bodies());
}

void Box3DJoint3D::destroy_joint() {
	if (b3Joint_IsValid(joint_id)) {
		b3DestroyJoint(joint_id, true);
	}
	joint_id = b3_nullJointId;
}

void Box3DJoint3D::disable_collisions_between_bodies(bool p_disabled) {
	disabled_collisions_between_bodies = p_disabled;

	if (b3Joint_IsValid(joint_id)) {
		b3Joint_SetCollideConnected(joint_id, !disabled_collisions_between_bodies);
	}
}

void Box3DJoint3D::set_constraint_tuning(float p_hertz, float p_damping_ratio) {
	if (b3Joint_IsValid(joint_id)) {
		b3Joint_SetConstraintTuning(joint_id, p_hertz, p_damping_ratio);
	}
}

Vector2 Box3DJoint3D::get_constraint_tuning() const {
	if (!b3Joint_IsValid(joint_id)) {
		return Vector2();
	}
	float hertz = 0.0f;
	float damping = 0.0f;
	b3Joint_GetConstraintTuning(joint_id, &hertz, &damping);
	return Vector2(hertz, damping);
}

void Box3DJoint3D::set_force_threshold(float p_threshold) {
	if (b3Joint_IsValid(joint_id)) {
		b3Joint_SetForceThreshold(joint_id, p_threshold);
	}
}

float Box3DJoint3D::get_force_threshold() const {
	return b3Joint_IsValid(joint_id) ? b3Joint_GetForceThreshold(joint_id) : 0.0f;
}

void Box3DJoint3D::set_torque_threshold(float p_threshold) {
	if (b3Joint_IsValid(joint_id)) {
		b3Joint_SetTorqueThreshold(joint_id, p_threshold);
	}
}

float Box3DJoint3D::get_torque_threshold() const {
	return b3Joint_IsValid(joint_id) ? b3Joint_GetTorqueThreshold(joint_id) : 0.0f;
}

Vector3 Box3DJoint3D::get_constraint_force() const {
	return b3Joint_IsValid(joint_id) ? to_godot(b3Joint_GetConstraintForce(joint_id)) : Vector3();
}

Vector3 Box3DJoint3D::get_constraint_torque() const {
	return b3Joint_IsValid(joint_id) ? to_godot(b3Joint_GetConstraintTorque(joint_id)) : Vector3();
}

float Box3DJoint3D::get_linear_separation() const {
	return b3Joint_IsValid(joint_id) ? b3Joint_GetLinearSeparation(joint_id) : 0.0f;
}

float Box3DJoint3D::get_angular_separation() const {
	return b3Joint_IsValid(joint_id) ? b3Joint_GetAngularSeparation(joint_id) : 0.0f;
}

void Box3DJoint3D::wake_bodies() {
	if (b3Joint_IsValid(joint_id)) {
		b3Joint_WakeBodies(joint_id);
	}
}
