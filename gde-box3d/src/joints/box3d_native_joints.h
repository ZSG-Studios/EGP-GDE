#pragma once

#include "box3d_joint_3d.h"

/// Wrapper exposing all native Box3D joint types (Distance, Weld, Motor, Wheel, Parallel,
/// MotionLock, Mover, Pogo, Tire) via Box3DPhysicsServer3D additional APIs.
class Box3DNativeJoint3D final : public Box3DJoint3D {
public:
	Box3DNativeJoint3D(Box3DBody3D *p_body_a, Box3DBody3D *p_body_b, b3JointType p_native_type);

	b3JointType get_native_type() const { return native_type; }

	bool create_distance(const Transform3D &p_frame_a, const Transform3D &p_frame_b, const Dictionary &p_options);
	bool create_weld(const Transform3D &p_frame_a, const Transform3D &p_frame_b, const Dictionary &p_options);
	bool create_motor(const Transform3D &p_frame_a, const Transform3D &p_frame_b, const Dictionary &p_options);
	bool create_wheel(const Transform3D &p_frame_a, const Transform3D &p_frame_b, const Dictionary &p_options);
	bool create_parallel(const Transform3D &p_frame_a, const Transform3D &p_frame_b, const Dictionary &p_options);
	bool create_motion_lock(const Transform3D &p_frame_a, const Transform3D &p_frame_b, const Dictionary &p_options);
	bool create_mover(const Transform3D &p_frame_a, const Transform3D &p_frame_b, const Dictionary &p_options);
	bool create_pogo(const Transform3D &p_frame_a, const Transform3D &p_frame_b, const Dictionary &p_options);
	bool create_tire(const Transform3D &p_frame_a, const Transform3D &p_frame_b, const Dictionary &p_options);

private:
	b3JointType native_type = b3_weldJoint;
};
