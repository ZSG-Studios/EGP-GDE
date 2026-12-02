#include "box3d_pin_joint_3d.h"
#include "../spaces/box3d_space_3d.h"

Box3DPinJoint3D::Box3DPinJoint3D(Box3DBody3D *p_body_a, const Vector3 &p_local_a, Box3DBody3D *p_body_b, const Vector3 &p_local_b) :
		Box3DJoint3D(PhysicsServer3D::JOINT_TYPE_PIN, p_body_a, p_body_b),
		local_a(p_local_a),
		local_b(p_local_b) {
	b3BodyId id_a = b3_nullBodyId;
	b3BodyId id_b = b3_nullBodyId;
	if (!resolve_bodies(id_a, id_b)) {
		return;
	}

	spherical_def = b3DefaultSphericalJointDef();
	spherical_def.base.bodyIdA = id_a;
	spherical_def.base.bodyIdB = id_b;
	spherical_def.base.localFrameA = { to_box3d(local_a), b3Quat_identity };
	spherical_def.base.localFrameB = { to_box3d(local_b), b3Quat_identity };
	spherical_def.base.collideConnected = !disabled_collisions_between_bodies;
	spherical_def.base.userData = this;

	joint_id = b3CreateSphericalJoint(space->get_world_id(), &spherical_def);
	apply_constraint_tuning();
}

void Box3DPinJoint3D::set_local_a(const Vector3 &p_local_a) {
	local_a = p_local_a;
	spherical_def.base.localFrameA.p = to_box3d(local_a);
	if (b3Joint_IsValid(joint_id)) {
		b3Joint_SetLocalFrameA(joint_id, spherical_def.base.localFrameA);
		b3Joint_WakeBodies(joint_id);
	}
}

void Box3DPinJoint3D::set_local_b(const Vector3 &p_local_b) {
	local_b = p_local_b;
	spherical_def.base.localFrameB.p = to_box3d(local_b);
	if (b3Joint_IsValid(joint_id)) {
		b3Joint_SetLocalFrameB(joint_id, spherical_def.base.localFrameB);
		b3Joint_WakeBodies(joint_id);
	}
}

void Box3DPinJoint3D::set_param(PhysicsServer3D::PinJointParam p_param, float p_value) {
	switch (p_param) {
		case PhysicsServer3D::PIN_JOINT_BIAS:
			bias = p_value;
			break;
		case PhysicsServer3D::PIN_JOINT_DAMPING:
			damping = p_value;
			break;
		case PhysicsServer3D::PIN_JOINT_IMPULSE_CLAMP:
			impulse_clamp = p_value;
			break;
		default:
			break;
	}
}

float Box3DPinJoint3D::get_param(PhysicsServer3D::PinJointParam p_param) const {
	switch (p_param) {
		case PhysicsServer3D::PIN_JOINT_BIAS:
			return bias;
		case PhysicsServer3D::PIN_JOINT_DAMPING:
			return damping;
		case PhysicsServer3D::PIN_JOINT_IMPULSE_CLAMP:
			return impulse_clamp;
		default:
			return 0.0f;
	}
}
