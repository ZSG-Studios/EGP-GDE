#pragma once

#include "box3d_joint_3d.h"

class Box3DPinJoint3D final : public Box3DJoint3D {
public:
	Box3DPinJoint3D(Box3DBody3D *p_body_a, const Vector3 &p_local_a, Box3DBody3D *p_body_b, const Vector3 &p_local_b);

	void set_local_a(const Vector3 &p_local_a);
	Vector3 get_local_a() const { return local_a; }

	void set_local_b(const Vector3 &p_local_b);
	Vector3 get_local_b() const { return local_b; }

	void set_param(PhysicsServer3D::PinJointParam p_param, float p_value);
	float get_param(PhysicsServer3D::PinJointParam p_param) const;

private:
	b3SphericalJointDef spherical_def = b3DefaultSphericalJointDef();
	Vector3 local_a = Vector3();
	Vector3 local_b = Vector3();
	float bias = 0.3f;
	float damping = 1.0f;
	float impulse_clamp = 0.0f;
};
