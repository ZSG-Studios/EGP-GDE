#include "box3d_slider_joint_3d.h"
#include "../spaces/box3d_space_3d.h"

Box3DSliderJoint3D::Box3DSliderJoint3D(Box3DBody3D *p_body_a, const Transform3D &p_local_ref_a, Box3DBody3D *p_body_b, const Transform3D &p_local_ref_b) :
		Box3DJoint3D(PhysicsServer3D::JOINT_TYPE_SLIDER, p_body_a, p_body_b) {
	params[PhysicsServer3D::SLIDER_JOINT_LINEAR_LIMIT_UPPER] = 1.0f;
	params[PhysicsServer3D::SLIDER_JOINT_LINEAR_LIMIT_LOWER] = -1.0f;
	params[PhysicsServer3D::SLIDER_JOINT_LINEAR_LIMIT_SOFTNESS] = 1.0f;
	params[PhysicsServer3D::SLIDER_JOINT_LINEAR_LIMIT_RESTITUTION] = 0.7f;
	params[PhysicsServer3D::SLIDER_JOINT_LINEAR_LIMIT_DAMPING] = 1.0f;
	params[PhysicsServer3D::SLIDER_JOINT_LINEAR_MOTION_SOFTNESS] = 1.0f;
	params[PhysicsServer3D::SLIDER_JOINT_LINEAR_MOTION_RESTITUTION] = 0.7f;
	params[PhysicsServer3D::SLIDER_JOINT_LINEAR_MOTION_DAMPING] = 0.0f;
	params[PhysicsServer3D::SLIDER_JOINT_LINEAR_ORTHOGONAL_SOFTNESS] = 1.0f;
	params[PhysicsServer3D::SLIDER_JOINT_LINEAR_ORTHOGONAL_RESTITUTION] = 0.7f;
	params[PhysicsServer3D::SLIDER_JOINT_LINEAR_ORTHOGONAL_DAMPING] = 1.0f;
	params[PhysicsServer3D::SLIDER_JOINT_ANGULAR_LIMIT_UPPER] = 0.0f;
	params[PhysicsServer3D::SLIDER_JOINT_ANGULAR_LIMIT_LOWER] = 0.0f;
	params[PhysicsServer3D::SLIDER_JOINT_ANGULAR_LIMIT_SOFTNESS] = 1.0f;
	params[PhysicsServer3D::SLIDER_JOINT_ANGULAR_LIMIT_RESTITUTION] = 0.7f;
	params[PhysicsServer3D::SLIDER_JOINT_ANGULAR_LIMIT_DAMPING] = 0.0f;
	params[PhysicsServer3D::SLIDER_JOINT_ANGULAR_MOTION_SOFTNESS] = 1.0f;
	params[PhysicsServer3D::SLIDER_JOINT_ANGULAR_MOTION_RESTITUTION] = 0.7f;
	params[PhysicsServer3D::SLIDER_JOINT_ANGULAR_MOTION_DAMPING] = 1.0f;
	params[PhysicsServer3D::SLIDER_JOINT_ANGULAR_ORTHOGONAL_SOFTNESS] = 1.0f;
	params[PhysicsServer3D::SLIDER_JOINT_ANGULAR_ORTHOGONAL_RESTITUTION] = 0.7f;
	params[PhysicsServer3D::SLIDER_JOINT_ANGULAR_ORTHOGONAL_DAMPING] = 1.0f;

	b3BodyId id_a = b3_nullBodyId;
	b3BodyId id_b = b3_nullBodyId;
	if (!resolve_bodies(id_a, id_b)) {
		return;
	}

	prismatic_def = b3DefaultPrismaticJointDef();
	prismatic_def.base.bodyIdA = id_a;
	prismatic_def.base.bodyIdB = id_b;
	// Godot SliderJoint3D slides along local X, matching Box3D b3PrismaticJoint directly.
	prismatic_def.base.localFrameA = to_box3d(p_local_ref_a);
	prismatic_def.base.localFrameB = to_box3d(p_local_ref_b);
	prismatic_def.base.collideConnected = !disabled_collisions_between_bodies;
	prismatic_def.base.userData = this;

	prismatic_def.enableLimit = true;
	prismatic_def.lowerTranslation = params[PhysicsServer3D::SLIDER_JOINT_LINEAR_LIMIT_LOWER];
	prismatic_def.upperTranslation = params[PhysicsServer3D::SLIDER_JOINT_LINEAR_LIMIT_UPPER];

	joint_id = b3CreatePrismaticJoint(space->get_world_id(), &prismatic_def);
	apply_constraint_tuning();
}

void Box3DSliderJoint3D::update_limits() {
	float lo = params[PhysicsServer3D::SLIDER_JOINT_LINEAR_LIMIT_LOWER];
	float hi = params[PhysicsServer3D::SLIDER_JOINT_LINEAR_LIMIT_UPPER];
	// Godot convention: limit is disabled when lower > upper.
	bool enabled = lo <= hi;
	prismatic_def.enableLimit = enabled;
	if (enabled) {
		prismatic_def.lowerTranslation = lo;
		prismatic_def.upperTranslation = hi;
	}
	if (b3Joint_IsValid(joint_id)) {
		b3PrismaticJoint_EnableLimit(joint_id, enabled);
		if (enabled) {
			b3PrismaticJoint_SetLimits(joint_id, lo, hi);
		}
		b3Joint_WakeBodies(joint_id);
	}
}

void Box3DSliderJoint3D::set_param(PhysicsServer3D::SliderJointParam p_param, float p_value) {
	ERR_FAIL_INDEX((int)p_param, (int)PhysicsServer3D::SLIDER_JOINT_MAX);
	params[p_param] = p_value;

	if (p_param == PhysicsServer3D::SLIDER_JOINT_LINEAR_LIMIT_LOWER || p_param == PhysicsServer3D::SLIDER_JOINT_LINEAR_LIMIT_UPPER) {
		update_limits();
	}
}

float Box3DSliderJoint3D::get_param(PhysicsServer3D::SliderJointParam p_param) const {
	ERR_FAIL_INDEX_V((int)p_param, (int)PhysicsServer3D::SLIDER_JOINT_MAX, 0.0f);
	return params[p_param];
}
