#pragma once

#include "box3d_collision_object_3d.h"
#include "box3d_direct_body_state_3d.h"
#include <godot_cpp/templates/hash_set.hpp>

class Box3DDirectBodyState3D;
class Box3DPhysicsServer3D;

class Box3DBody3D final : public Box3DCollisionObject3D {
public:
	struct Contact {
		Box3DBody3D *body = nullptr;
		float normal_impulse = 0.0f;
		Vector3 local_position = Vector3();
		Vector3 local_normal = Vector3();
		float depth = 0.0f;
		int local_shape = 0;
		Vector3 local_velocity = Vector3();
		Vector3 collider_position = Vector3();
		int collider_shape = 0;
		ObjectID collider_instance_id;
		RID collider;
		Vector3 collider_velocity = Vector3();
		Vector3 impulse = Vector3();
	};

	struct AreaOverrideAccumulator {
		Vector3 total_gravity = Vector3();
		bool skip_world_gravity = false;

		float total_linear_damp = 0.0f;
		float total_angular_damp = 0.0f;

		bool ignore_remaining_gravity = false;
		bool ignore_remaining_linear_damp = false;
		bool ignore_remaining_angular_damp = false;
	};

	Box3DBody3D();
	~Box3DBody3D() override;

	b3BodyId get_body_id() const { return body_id; }

	void set_bullet(bool p_bullet);
	bool get_bullet() const { return body_def.isBullet; }

	void set_allow_fast_rotation(bool p_allow);
	bool get_allow_fast_rotation() const { return body_def.allowFastRotation; }

	void set_safety_factor(float p_factor);
	float get_safety_factor() const { return body_def.safetyFactor; }

	void set_enable_contact_recycling(bool p_enable);
	bool get_enable_contact_recycling() const { return body_def.enableContactRecycling; }

	void set_enable_hit_events(bool p_enable);
	bool get_enable_hit_events() const { return shape_def.enableHitEvents; }

	void set_rolling_resistance(float p_resistance);
	float get_rolling_resistance() const { return shape_def.baseMaterial.rollingResistance; }

	void set_tangent_velocity(const Vector3 &p_velocity);
	Vector3 get_tangent_velocity() const { return to_godot(shape_def.baseMaterial.tangentVelocity); }

	void set_target_transform(const Transform3D &p_target, float p_time_step, bool p_wake);

	void apply_wind(const Vector3 &p_wind, float p_drag, float p_lift, float p_max_speed, bool p_wake);

	float get_bounce() const { return shape_def.baseMaterial.restitution; }
	void set_bounce(float p_bounce);
	float get_friction() const { return shape_def.baseMaterial.friction; }
	void set_friction(float p_friction);

	void reset_mass();
	float get_mass() const { return mass_data.mass; }
	float get_inverse_mass() const {
		return (is_dynamic() && mass_data.mass > 0.0f) ? (1.0f / mass_data.mass) : 0.0f;
	}
	void set_mass(float p_mass);

	Vector3 get_inertia() const { return cached_inertia_diagonal; }
	Vector3 get_inverse_inertia() const;
	Basis get_principal_inertia_axes() const { return cached_principal_axes; }
	Basis get_inverse_inertia_tensor() const;
	void set_inertia(const Vector3 &p_inertia);

	Vector3 get_center_of_mass() const { return to_godot(mass_data.center); }
	Vector3 get_center_of_mass_global() const;
	void set_center_of_mass(const Vector3 &p_center);

	float get_gravity_scale() const { return body_def.gravityScale; }
	void set_gravity_scale(float p_scale);

	float get_linear_damping() const { return linear_damping; }
	void set_linear_damping(float p_damping);
	float get_angular_damping() const { return angular_damping; }
	void set_angular_damping(float p_damping);

	void update_linear_damping();
	void update_angular_damping();

	void apply_impulse(const Vector3 &p_impulse, const Vector3 &p_position);
	void apply_impulse_global_point(const Vector3 &p_impulse, const Vector3 &p_position);
	void apply_impulse_center(const Vector3 &p_impulse);
	void apply_torque(const Vector3 &p_torque);
	void apply_torque_impulse(const Vector3 &p_impulse);
	void apply_force(const Vector3 &p_force, const Vector3 &p_position);
	void apply_central_force(const Vector3 &p_force);

	void set_linear_velocity(const Vector3 &p_velocity);
	Vector3 get_linear_velocity() const;
	Vector3 get_velocity_at_local_point(const Vector3 &p_point) const;
	Vector3 get_velocity_at_point(const Vector3 &p_point) const;
	void set_angular_velocity(const Vector3 &p_velocity);
	Vector3 get_angular_velocity() const;
	void set_axis_velocity(const Vector3 &p_axis_velocity);

	Vector3 get_static_linear_velocity() const { return static_linear_velocity; }
	Vector3 get_static_angular_velocity() const { return static_angular_velocity; }

	void set_axis_lock(PhysicsServer3D::BodyAxis p_axis, bool p_lock);
	bool is_axis_locked(PhysicsServer3D::BodyAxis p_axis) const;
	void rebuild_axis_lock_joint();
	void enforce_axis_locks_pre_step();
	void enforce_axis_locks_post_step();

	void set_sleep_state(bool p_sleeping);
	bool is_sleeping() const { return sleeping; }
	void set_sleep_enabled(bool p_can_sleep);
	bool can_sleep() const { return body_def.enableSleep; }

	void sync_state(const b3WorldTransform &p_transform, bool p_fell_asleep, bool p_notify = true);

	void update_contacts();
	void get_contacts(int p_max_count = -1);

	int32_t get_contact_count();
	void set_max_contacts_reported(int32_t p_max_count) { max_contact_count = p_max_count; }
	int32_t get_max_contacts_reported() const { return max_contact_count; }
	void set_contact_depth_threshold(float p_threshold) { contact_depth_threshold = p_threshold; }
	float get_contact_depth_threshold() const { return contact_depth_threshold; }

	Vector3 get_contact_local_position(int p_contact_idx);
	Vector3 get_contact_local_normal(int p_contact_idx);
	int get_contact_local_shape(int p_contact_idx);
	Vector3 get_contact_local_velocity_at_position(int p_contact_idx);
	RID get_contact_collider(int p_contact_idx);
	Vector3 get_contact_collider_position(int p_contact_idx);
	uint64_t get_contact_collider_id(int p_contact_idx);
	Object *get_contact_collider_object(int p_contact_idx);
	int get_contact_collider_shape(int p_contact_idx);
	Vector3 get_contact_impulse(int p_contact_idx);
	Vector3 get_contact_collider_velocity_at_position(int p_contact_idx);

	void add_collision_exception(RID p_rid);
	void remove_collision_exception(RID p_rid);
	TypedArray<RID> get_collision_exceptions() const;
	_FORCE_INLINE_ bool is_collision_exception(RID p_rid) const { return exceptions.has(p_rid); }
	_FORCE_INLINE_ bool has_collision_exceptions() const { return !exceptions.is_empty(); }

	void rebuild_exception_joints(const Box3DPhysicsServer3D *p_server);
	void destroy_exception_joints();

	float get_character_collision_priority() const { return character_collision_priority; }
	void set_character_collision_priority(float p_priority) { character_collision_priority = p_priority; }

	uint32_t get_user_flags() const { return user_flags; }
	void set_user_flags(uint32_t p_flags) { user_flags = p_flags; }

	void set_omit_force_integration(bool p_omit);
	bool is_omitting_force_integration() const { return omit_force_integration; }

	Box3DDirectBodyState3D *get_direct_state();

	void set_state_sync_callback(const Callable &p_callable);
	void set_force_integration_callback(const Callable &p_callable, const Variant &p_user_data);

	void set_linear_damp_mode(PhysicsServer3D::BodyDampMode p_mode);
	PhysicsServer3D::BodyDampMode get_linear_damp_mode() const { return linear_damp_mode; }

	void set_angular_damp_mode(PhysicsServer3D::BodyDampMode p_mode);
	PhysicsServer3D::BodyDampMode get_angular_damp_mode() const { return angular_damp_mode; }

	void add_constant_force(const Vector3 &p_force, const Vector3 &p_position);
	void add_constant_central_force(const Vector3 &p_force);
	void add_constant_torque(const Vector3 &p_torque);
	void set_constant_force(const Vector3 &p_force);
	void set_constant_torque(const Vector3 &p_torque);

	Vector3 get_constant_force() const { return constant_force; }
	Vector3 get_constant_torque() const { return constant_torque; }

	void update_constant_forces_list();
	void apply_constant_forces();

	bool has_constant_forces() const {
		return !constant_torque.is_zero_approx() || !constant_force.is_zero_approx();
	}
	bool has_static_velocity() const {
		return !static_angular_velocity.is_zero_approx() || !static_linear_velocity.is_zero_approx();
	}

	void update_force_integration_list();
	void call_force_integration_callback();

	void update_mass();

	void apply_area_overrides();

	void shapes_changed() override;

	AreaOverrideAccumulator area_overrides;

protected:
	void on_added_to_space() override;
	void on_remove_from_space() override;

	uint64_t modify_mask_bits(uint32_t p_mask) override;
	uint64_t modify_layer_bits(uint32_t p_layer) override;

	Box3DDirectBodyState3D *direct_state = nullptr;

	HashSet<RID> exceptions;
	LocalVector<b3JointId> exception_joints;
	b3JointId axis_lock_joint = b3_nullJointId;
	uint32_t locked_axes = 0;

	Vector3 constant_force = Vector3();
	Vector3 constant_torque = Vector3();

	PhysicsServer3D::BodyDampMode linear_damp_mode = PhysicsServer3D::BODY_DAMP_MODE_COMBINE;
	PhysicsServer3D::BodyDampMode angular_damp_mode = PhysicsServer3D::BODY_DAMP_MODE_COMBINE;

	bool in_constant_forces_list = false;
	bool in_force_integration_list = false;
	bool sleeping = false;
	bool omit_force_integration = false;
	Vector3 initial_linear_velocity = Vector3();
	Vector3 initial_angular_velocity = Vector3();

	Vector3 static_linear_velocity = Vector3();
	Vector3 static_angular_velocity = Vector3();

	bool body_state_callback_is_valid = false;
	Callable body_state_callback;
	Callable force_integration_callback;
	Variant force_integration_user_data;

	float linear_damping = 0.0f;
	float angular_damping = 0.0f;

	float mass = 1.0f;
	b3MassData mass_data = {};
	Basis cached_principal_axes;
	Vector3 cached_inertia_diagonal = Vector3();
	bool override_center_of_mass = false;
	Vector3 center_of_mass = Vector3();
	bool override_inertia = false;
	Vector3 inertia = Vector3();

	float character_collision_priority = 1.0f;
	uint32_t user_flags = 0;

	bool queried_contacts = false;
	int max_contact_count = 0;
	float contact_depth_threshold = -100.0f;
	bool contact_ignore_speculative = true;
	LocalVector<Contact> contacts;
};
