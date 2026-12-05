#pragma once

#include "box3d_collision_object_3d.h"
#include <godot_cpp/classes/physics_server3d_extension.hpp>

using namespace godot;

class Box3DBody3D;

template <typename T>
bool integrate_override(T &p_value, const T &p_override_value, PhysicsServer3D::AreaSpaceOverrideMode p_mode) {
	switch (p_mode) {
		case PhysicsServer3D::AREA_SPACE_OVERRIDE_DISABLED: {
			return false;
		}
		case PhysicsServer3D::AREA_SPACE_OVERRIDE_COMBINE: {
			p_value += p_override_value;
			return false;
		}
		case PhysicsServer3D::AREA_SPACE_OVERRIDE_COMBINE_REPLACE: {
			p_value += p_override_value;
			return true;
		}
		case PhysicsServer3D::AREA_SPACE_OVERRIDE_REPLACE: {
			p_value = p_override_value;
			return true;
		}
		case PhysicsServer3D::AREA_SPACE_OVERRIDE_REPLACE_COMBINE: {
			p_value = p_override_value;
			return false;
		}
		default:
			ERR_FAIL_V(false);
	}
}

class Box3DArea3D final : public Box3DCollisionObject3D {
public:
	struct ShapePair {
		Box3DShapeInstance *other_shape = nullptr;
		Box3DShapeInstance *self_shape = nullptr;

		static uint32_t hash(const ShapePair &p_pair) {
			uint32_t h = hash_murmur3_one_64((uint64_t)p_pair.other_shape);
			h = hash_murmur3_one_64((uint64_t)p_pair.self_shape, h);
			return hash_fmix32(h);
		}

		bool operator==(const ShapePair &p_other) const {
			return p_other.other_shape == other_shape && p_other.self_shape == self_shape;
		}
	};

	struct OverlapData {
		Box3DCollisionObject3D *object = nullptr;
		Type other_type = Type::RIGIDBODY;
		RID other_rid;
		ObjectID other_instance_id;
		int32_t other_shape_index = 0;
		int32_t self_shape_index = 0;
		int count = 0;
	};

	struct PendingOverlapEvent {
		Type other_type = Type::RIGIDBODY;
		RID other_rid;
		ObjectID other_instance_id;
		int32_t other_shape_index = 0;
		int32_t self_shape_index = 0;
	};

	Box3DArea3D();
	~Box3DArea3D() override;

	void apply_overrides();

	void update_area_step_list();

	bool has_overlaps() const { return !overlaps.is_empty(); }

	void add_overlap(Box3DShapeInstance *p_other_shape, Box3DShapeInstance *p_self_shape);
	void remove_overlap(Box3DShapeInstance *p_other_shape, Box3DShapeInstance *p_self_shape, bool p_refresh_overrides = true);
	void remove_overlaps_for_shape_instance(const Box3DShapeInstance *p_shape_instance, bool p_refresh_overrides = true);
	void remove_overlaps_for_object(Box3DCollisionObject3D *p_object, bool p_refresh_overrides = true);
	void update_overlaps(bool p_refresh_overrides = true);
	void refresh_restored_state();

	void report_event(
			Type p_type,
			PhysicsServer3D::AreaBodyStatus p_status,
			Box3DCollisionObject3D *p_other_object,
			int32_t p_other_shape_index,
			int32_t p_self_shape_index);
	void report_event(
			Type p_type,
			PhysicsServer3D::AreaBodyStatus p_status,
			const RID &p_other_rid,
			ObjectID p_other_instance_id,
			int32_t p_other_shape_index,
			int32_t p_self_shape_index);

	bool is_default_area() const;

	void set_gravity_override_mode(PhysicsServer3D::AreaSpaceOverrideMode p_mode);
	PhysicsServer3D::AreaSpaceOverrideMode get_gravity_override_mode() const { return override_gravity_mode; }

	void set_linear_damp_override_mode(PhysicsServer3D::AreaSpaceOverrideMode p_mode);
	PhysicsServer3D::AreaSpaceOverrideMode get_linear_damp_override_mode() const { return override_linear_damp_mode; }

	void set_angular_damp_override_mode(PhysicsServer3D::AreaSpaceOverrideMode p_mode);
	PhysicsServer3D::AreaSpaceOverrideMode get_angular_damp_override_mode() const { return override_angular_damp_mode; }

	void set_linear_damp(float p_damp);
	float get_linear_damp() const { return linear_damp; }

	void set_angular_damp(float p_damp);
	float get_angular_damp() const { return angular_damp; }

	void set_gravity_strength(float p_strength);
	float get_gravity_strength() const { return gravity_strength; }

	void set_gravity_direction(const Vector3 &p_direction);
	Vector3 get_gravity_direction() const { return gravity_direction; }

	void set_gravity_point_enabled(bool p_enabled);
	bool get_gravity_point_enabled() const { return gravity_point_enabled; }

	void set_gravity_point_unit_distance(float p_distance) { gravity_point_unit_distance = p_distance; }
	float get_gravity_point_unit_distance() const { return gravity_point_unit_distance; }

	// 3D Wind area parameters (driven natively by Box3D's b3Shape_ApplyWind!)
	void set_wind_force_magnitude(float p_magnitude);
	float get_wind_force_magnitude() const { return wind_force_magnitude; }

	void set_wind_source(const Vector3 &p_source) { wind_source = p_source; }
	Vector3 get_wind_source() const { return wind_source; }

	void set_wind_direction(const Vector3 &p_direction) { wind_direction = p_direction.normalized(); }
	Vector3 get_wind_direction() const { return wind_direction; }

	void set_wind_attenuation_factor(float p_factor) { wind_attenuation_factor = p_factor; }
	float get_wind_attenuation_factor() const { return wind_attenuation_factor; }

	Vector3 compute_gravity(const Vector3 &p_center_of_mass) const;
	Vector3 compute_wind_velocity(const Vector3 &p_position) const;

	void gravity_changed();

	void set_priority(int p_priority);
	int get_priority() const { return priority; }

	void set_monitorable(bool p_monitorable);
	bool get_monitorable() const { return monitorable; }

	void set_body_monitor_callback(const Callable &p_callback) { body_monitor_callback = p_callback; }
	void set_area_monitor_callback(const Callable &p_callback) { area_monitor_callback = p_callback; }

	void shapes_changed() override;

protected:
	void on_added_to_space() override;
	void on_remove_from_space() override;

	void remove_overlap_pair(const ShapePair &p_pair, int p_decrement = 1, bool p_refresh_overrides = true);

	HashMap<ShapePair, OverlapData, ShapePair> overlaps;
	HashMap<Box3DCollisionObject3D *, int> object_overlap_count;

	uint64_t modify_mask_bits(uint32_t p_mask) override;
	uint64_t modify_layer_bits(uint32_t p_layer) override;

	int priority = 0;
	bool monitorable = false;
	Callable body_monitor_callback;
	Callable area_monitor_callback;

	float gravity_strength = 9.8f;
	Vector3 gravity_direction = Vector3(0.0, -1.0, 0.0);
	float linear_damp = 0.1f;
	float angular_damp = 0.1f;

	bool gravity_point_enabled = false;
	float gravity_point_unit_distance = 0.0f;

	float wind_force_magnitude = 0.0f;
	Vector3 wind_source = Vector3();
	Vector3 wind_direction = Vector3(0.0, 0.0, -1.0);
	float wind_attenuation_factor = 0.0f;

	bool in_area_step_list = false;

	PhysicsServer3D::AreaSpaceOverrideMode override_gravity_mode = PhysicsServer3D::AREA_SPACE_OVERRIDE_DISABLED;
	PhysicsServer3D::AreaSpaceOverrideMode override_linear_damp_mode = PhysicsServer3D::AREA_SPACE_OVERRIDE_DISABLED;
	PhysicsServer3D::AreaSpaceOverrideMode override_angular_damp_mode = PhysicsServer3D::AREA_SPACE_OVERRIDE_DISABLED;
};
