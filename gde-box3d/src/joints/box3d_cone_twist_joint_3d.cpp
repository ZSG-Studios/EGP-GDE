#include "box3d_cone_twist_joint_3d.h"
#include "../spaces/box3d_space_3d.h"

Box3DConeTwistJoint3D::Box3DConeTwistJoint3D(Box3DBody3D *p_body_a, const Transform3D &p_local_ref_a, Box3DBody3D *p_body_b, const Transform3D &p_local_ref_b) :
		Box3DJoint3D(PhysicsServer3D::JOINT_TYPE_CONE_TWIST, p_body_a, p_body_b) {
	b3BodyId id_a = b3_nullBodyId;
	b3BodyId id_b = b3_nullBodyId;
	if (!resolve_bodies(id_a, id_b)) {
		return;
	}

	// Godot ConeTwistJoint3D uses local X as its cone/twist axis, whereas Box3D b3SphericalJoint
	// centers both cone and twist on local Z. Rotate frames by +90 deg around Y (maps local Z -> X).
	b3Quat x_to_z = b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.5f * B3_PI);

	b3Transform frame_a = to_box3d(p_local_ref_a);
	b3Transform frame_b = to_box3d(p_local_ref_b);
	frame_a.q = b3MulQuat(frame_a.q, x_to_z);
	frame_b.q = b3MulQuat(frame_b.q, x_to_z);

	spherical_def = b3DefaultSphericalJointDef();
	spherical_def.base.bodyIdA = id_a;
	spherical_def.base.bodyIdB = id_b;
	spherical_def.base.localFrameA = frame_a;
	spherical_def.base.localFrameB = frame_b;
	spherical_def.base.collideConnected = !disabled_collisions_between_bodies;
	spherical_def.base.userData = this;

	joint_id = b3CreateSphericalJoint(space->get_world_id(), &spherical_def);
	apply_constraint_tuning();
	update_limits();
}

void Box3DConeTwistJoint3D::update_limits() {
	bool enable_cone = (swing_span >= 0.0f && swing_span <= B3_PI);
	bool enable_twist = (twist_span >= 0.0f && twist_span <= B3_PI);

	spherical_def.enableConeLimit = enable_cone;
	spherical_def.coneAngle = enable_cone ? Math::clamp(swing_span, 0.0f, B3_PI) : B3_PI;

	spherical_def.enableTwistLimit = enable_twist;
	float clamped_twist = Math::clamp(twist_span, 0.0f, 0.99f * B3_PI);
	spherical_def.lowerTwistAngle = -clamped_twist;
	spherical_def.upperTwistAngle = clamped_twist;

	if (b3Joint_IsValid(joint_id)) {
		b3SphericalJoint_EnableConeLimit(joint_id, enable_cone);
		if (enable_cone) {
			b3SphericalJoint_SetConeLimit(joint_id, spherical_def.coneAngle);
		}
		b3SphericalJoint_EnableTwistLimit(joint_id, enable_twist);
		if (enable_twist) {
			b3SphericalJoint_SetTwistLimits(joint_id, spherical_def.lowerTwistAngle, spherical_def.upperTwistAngle);
		}
		b3Joint_WakeBodies(joint_id);
	}
}

void Box3DConeTwistJoint3D::set_param(PhysicsServer3D::ConeTwistJointParam p_param, float p_value) {
	switch (p_param) {
		case PhysicsServer3D::CONE_TWIST_JOINT_SWING_SPAN:
			swing_span = p_value;
			update_limits();
			break;
		case PhysicsServer3D::CONE_TWIST_JOINT_TWIST_SPAN:
			twist_span = p_value;
			update_limits();
			break;
		case PhysicsServer3D::CONE_TWIST_JOINT_BIAS:
			bias = p_value;
			break;
		case PhysicsServer3D::CONE_TWIST_JOINT_SOFTNESS:
			softness = p_value;
			break;
		case PhysicsServer3D::CONE_TWIST_JOINT_RELAXATION:
			relaxation = p_value;
			break;
		default:
			break;
	}
}

float Box3DConeTwistJoint3D::get_param(PhysicsServer3D::ConeTwistJointParam p_param) const {
	switch (p_param) {
		case PhysicsServer3D::CONE_TWIST_JOINT_SWING_SPAN:
			return swing_span;
		case PhysicsServer3D::CONE_TWIST_JOINT_TWIST_SPAN:
			return twist_span;
		case PhysicsServer3D::CONE_TWIST_JOINT_BIAS:
			return bias;
		case PhysicsServer3D::CONE_TWIST_JOINT_SOFTNESS:
			return softness;
		case PhysicsServer3D::CONE_TWIST_JOINT_RELAXATION:
			return relaxation;
		default:
			return 0.0f;
	}
}
