#pragma once

#include "box3d_joint_3d.h"

class Box3DHingeJoint3D final : public Box3DJoint3D {
public:
	Box3DHingeJoint3D(Box3DBody3D *p_body_a, const Transform3D &p_hinge_a, Box3DBody3D *p_body_b, const Transform3D &p_hinge_b);
	Box3DHingeJoint3D(Box3DBody3D *p_body_a, const Vector3 &p_pivot_a, const Vector3 &p_axis_a, Box3DBody3D *p_body_b, const Vector3 &p_pivot_b, const Vector3 &p_axis_b);

	void set_param(PhysicsServer3D::HingeJointParam p_param, float p_value);
	float get_param(PhysicsServer3D::HingeJointParam p_param) const;

	void set_flag(PhysicsServer3D::HingeJointFlag p_flag, bool p_enabled);
	bool get_flag(PhysicsServer3D::HingeJointFlag p_flag) const;

private:
	void create_revolute(const Transform3D &p_frame_a, const Transform3D &p_frame_b);
	void update_limits();
	void update_motor_torque();

	b3RevoluteJointDef revolute_def = b3DefaultRevoluteJointDef();
	float bias = 0.3f;
	float limit_lower = -0.5f * B3_PI;
	float limit_upper = 0.5f * B3_PI;
	float limit_bias = 0.3f;
	float limit_softness = 0.9f;
	float limit_relaxation = 1.0f;
	float motor_target_velocity = 1.0f;
	float motor_max_impulse = 1.0f;
};
