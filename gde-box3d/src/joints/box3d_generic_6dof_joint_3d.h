#pragma once

#include "box3d_joint_3d.h"

class Box3DGeneric6DOFJoint3D final : public Box3DJoint3D {
public:
	Box3DGeneric6DOFJoint3D(Box3DBody3D *p_body_a, const Transform3D &p_local_ref_a, Box3DBody3D *p_body_b, const Transform3D &p_local_ref_b);

	void set_param(Vector3::Axis p_axis, PhysicsServer3D::G6DOFJointAxisParam p_param, float p_value);
	float get_param(Vector3::Axis p_axis, PhysicsServer3D::G6DOFJointAxisParam p_param) const;

	void set_flag(Vector3::Axis p_axis, PhysicsServer3D::G6DOFJointAxisFlag p_flag, bool p_enable);
	bool get_flag(Vector3::Axis p_axis, PhysicsServer3D::G6DOFJointAxisFlag p_flag) const;

	void set_angular_target_rotation(const Quaternion &p_target_rotation);
	Quaternion get_angular_target_rotation() const { return angular_target_rotation; }

private:
	void rebuild();
	bool is_linear_locked(int p_axis) const;
	bool is_angular_locked(int p_axis) const;
	float compute_effective_mass() const;

	Transform3D local_ref_a;
	Transform3D local_ref_b;
	Quaternion angular_target_rotation = Quaternion();

	float params[3][PhysicsServer3D::G6DOF_JOINT_MAX] = {};
	bool flags[3][PhysicsServer3D::G6DOF_JOINT_FLAG_MAX] = {};
};
