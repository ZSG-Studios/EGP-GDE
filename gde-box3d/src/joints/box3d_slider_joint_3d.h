#pragma once

#include "box3d_joint_3d.h"

class Box3DSliderJoint3D final : public Box3DJoint3D {
public:
	Box3DSliderJoint3D(Box3DBody3D *p_body_a, const Transform3D &p_local_ref_a, Box3DBody3D *p_body_b, const Transform3D &p_local_ref_b);

	void set_param(PhysicsServer3D::SliderJointParam p_param, float p_value);
	float get_param(PhysicsServer3D::SliderJointParam p_param) const;

private:
	void update_limits();

	b3PrismaticJointDef prismatic_def = b3DefaultPrismaticJointDef();
	float params[PhysicsServer3D::SLIDER_JOINT_MAX] = {};
};
