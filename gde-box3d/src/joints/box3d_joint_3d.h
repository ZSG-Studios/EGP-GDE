#pragma once

#include "../bodies/box3d_body_3d.h"

class Box3DJoint3D {
public:
	Box3DJoint3D() = default;
	explicit Box3DJoint3D(PhysicsServer3D::JointType p_type, Box3DBody3D *p_body_a, Box3DBody3D *p_body_b) :
			body_a(p_body_a), body_b(p_body_b), type(p_type) {}

	virtual ~Box3DJoint3D();

	PhysicsServer3D::JointType get_type() const { return type; }
	b3JointId get_joint_id() const { return joint_id; }

	void copy_settings_from(Box3DJoint3D *p_joint);

	void destroy_joint();

	void set_rid(const RID &p_rid) { rid = p_rid; }
	RID get_rid() const { return rid; }

	void set_solver_priority(int32_t p_priority) { solver_priority = p_priority; }
	int32_t get_solver_priority() const { return solver_priority; }

	void disable_collisions_between_bodies(bool p_disabled);
	bool is_disabled_collisions_between_bodies() const { return disabled_collisions_between_bodies; }

	// Box3D native joint inspection & tuning
	void set_constraint_tuning(float p_hertz, float p_damping_ratio);
	Vector2 get_constraint_tuning() const;
	void set_force_threshold(float p_threshold);
	float get_force_threshold() const;
	void set_torque_threshold(float p_threshold);
	float get_torque_threshold() const;
	Vector3 get_constraint_force() const;
	Vector3 get_constraint_torque() const;
	float get_linear_separation() const;
	float get_angular_separation() const;
	void wake_bodies();

protected:
	/// Resolves body A & B IDs (substituting the space's world anchor body when body_b is null)
	/// and returns true if both bodies are ready in the same space.
	bool resolve_bodies(b3BodyId &r_id_a, b3BodyId &r_id_b);

	void apply_constraint_tuning();

	Box3DBody3D *body_a = nullptr;
	Box3DBody3D *body_b = nullptr;
	PhysicsServer3D::JointType type = PhysicsServer3D::JOINT_TYPE_MAX;

	Box3DSpace3D *space = nullptr;
	b3JointId joint_id = b3_nullJointId;

	int32_t solver_priority = 1;
	bool disabled_collisions_between_bodies = true;
	RID rid;
};
