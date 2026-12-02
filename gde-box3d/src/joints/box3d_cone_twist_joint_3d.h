#pragma once

#include "box3d_joint_3d.h"

class Box3DConeTwistJoint3D final : public Box3DJoint3D {
public:
	Box3DConeTwistJoint3D(Box3DBody3D *p_body_a, const Transform3D &p_local_ref_a, Box3DBody3D *p_body_b, const Transform3D &p_local_ref_b);

	void set_param(PhysicsServer3D::ConeTwistJointParam p_param, float p_value);
	float get_param(PhysicsServer3D::ConeTwistJointParam p_param) const;

private:
	void update_limits();

	b3SphericalJointDef spherical_def = b3DefaultSphericalJointDef();
	float swing_span = 0.25f * B3_PI;
	float twist_span = B3_PI;
	float bias = 0.3f;
	float softness = 0.8f;
	float relaxation = 1.0f;
};
