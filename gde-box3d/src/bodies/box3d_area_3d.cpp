#include "box3d_area_3d.h"
#include "../spaces/box3d_space_3d.h"
#include "box3d_body_3d.h"
#include <godot_cpp/templates/local_vector.hpp>

Box3DArea3D::Box3DArea3D() :
		Box3DCollisionObject3D(Type::AREA) {
	body_def.type = b3_kinematicBody;
	mode = PhysicsServer3D::BODY_MODE_KINEMATIC;
	shape_def.isSensor = true;

	const uint32_t default_bitmask = 1u << 0;
	set_collision_layer(default_bitmask);
	set_collision_mask(default_bitmask);
}

Box3DArea3D::~Box3DArea3D() {
	if (is_default_area()) {
		get_space()->set_default_area(nullptr);
	}
}

void Box3DArea3D::on_added_to_space() {
	space->add_area(this);
	update_area_step_list();
}

void Box3DArea3D::on_remove_from_space() {
	space->remove_area(this);
	if (in_area_step_list) {
		space->remove_active_area(this);
		in_area_step_list = false;
	}

	for (const auto &[object, overlap_count] : object_overlap_count) {
		Box3DBody3D *body = object->as_body();
		if (body && body->in_space()) {
			body->apply_area_overrides();
		}
	}

	overlaps.clear();
	object_overlap_count.clear();
}

void Box3DArea3D::shapes_changed() {
	update_overlaps();
}

void Box3DArea3D::add_overlap(Box3DShapeInstance *p_other_shape, Box3DShapeInstance *p_self_shape) {
	Box3DCollisionObject3D *object = p_other_shape->get_collision_object();
	Box3DArea3D *area = object->as_area();
	if (area && !area->get_monitorable()) {
		return;
	}

	ShapePair pair{ p_other_shape, p_self_shape };

	if (++overlaps[pair].count == 1) {
		report_event(
				object->get_type(),
				PhysicsServer3D::AREA_BODY_ADDED,
				object,
				p_other_shape->get_index(),
				p_self_shape->get_index());

		object_overlap_count[object]++;
	}

	overlaps[pair].object = object;
}

void Box3DArea3D::remove_overlap(Box3DShapeInstance *p_other_shape, Box3DShapeInstance *p_self_shape, bool p_refresh_overrides) {
	Box3DCollisionObject3D *object = p_other_shape->get_collision_object();
	Box3DArea3D *area = object->as_area();
	if (area && !area->get_monitorable()) {
		return;
	}

	ShapePair pair{ p_other_shape, p_self_shape };

	if (--overlaps[pair].count <= 0) {
		overlaps.erase(pair);

		report_event(
				object->get_type(),
				PhysicsServer3D::AREA_BODY_REMOVED,
				object,
				p_other_shape->get_index(),
				p_self_shape->get_index());

		if (--object_overlap_count[object] <= 0) {
			object_overlap_count.erase(object);
			Box3DBody3D *body = object->as_body();
			if (body && p_refresh_overrides) {
				body->apply_area_overrides();
			}
		}
	}
}

void Box3DArea3D::refresh_restored_state() {
	const b3WorldTransform transform = b3Body_GetTransform(body_id);
	current_transform = Transform3D(Basis(to_godot(transform.q)).scaled_local(current_transform.basis.get_scale()),
			to_godot_pos(transform.p));
	// Reconcile Godot's overlap cache with the native sensor state without replacing restored forces.
	update_overlaps(false);
}

void Box3DArea3D::update_overlaps(bool p_refresh_overrides) {
	HashMap<ShapePair, int, ShapePair> new_overlaps;

	for (const auto &[shape_pair, data] : overlaps) {
		new_overlaps[shape_pair] = 0;
	}

	if (in_space()) {
		LocalVector<b3ShapeId> shape_overlaps;
		shape_overlaps.reserve(overlaps.size());

		BodyShapeRange range(body_id);
		for (b3ShapeId shape_id : range) {
			Box3DShapeInstance *self_shape = static_cast<Box3DShapeInstance *>(b3Shape_GetUserData(shape_id));
			int capacity = b3Shape_GetSensorCapacity(shape_id);
			if (capacity <= 0) {
				continue;
			}
			if ((int)shape_overlaps.size() < capacity) {
				shape_overlaps.resize(capacity);
			}

			int overlap_count = b3Shape_GetSensorData(shape_id, shape_overlaps.ptr(), capacity);
			for (int i = 0; i < overlap_count; i++) {
				if (!b3Shape_IsValid(shape_overlaps[i])) {
					continue;
				}
				Box3DShapeInstance *other_shape = static_cast<Box3DShapeInstance *>(b3Shape_GetUserData(shape_overlaps[i]));
				if (!other_shape) {
					continue;
				}
				ShapePair pair{ other_shape, self_shape };
				new_overlaps[pair]++;
			}
		}
	}

	for (const auto &[shape_pair, count] : new_overlaps) {
		auto it = overlaps.find(shape_pair);

		if (it == overlaps.end()) {
			for (int i = 0; i < count; i++) {
				add_overlap(shape_pair.other_shape, shape_pair.self_shape);
			}
			continue;
		}

		int difference = count - it->value.count;
		if (difference > 0) {
			for (int i = 0; i < difference; i++) {
				add_overlap(shape_pair.other_shape, shape_pair.self_shape);
			}
		} else if (difference < 0) {
			for (int i = 0; i < Math::abs(difference); i++) {
				remove_overlap(shape_pair.other_shape, shape_pair.self_shape, p_refresh_overrides);
			}
		}
	}
}

void Box3DArea3D::apply_overrides() {
	for (const auto &[object, overlap_count] : object_overlap_count) {
		Box3DBody3D *body = object->as_body();
		if (!body || !object->in_space()) {
			continue;
		}

		Box3DBody3D::AreaOverrideAccumulator &overrides = body->area_overrides;

		if (!overrides.ignore_remaining_gravity) {
			overrides.ignore_remaining_gravity = integrate_override(
					overrides.total_gravity,
					compute_gravity(body->get_center_of_mass_global()),
					override_gravity_mode);

			if (override_gravity_mode == PhysicsServer3D::AREA_SPACE_OVERRIDE_REPLACE ||
					override_gravity_mode == PhysicsServer3D::AREA_SPACE_OVERRIDE_REPLACE_COMBINE) {
				overrides.skip_world_gravity = true;
			}
		}

		if (!overrides.ignore_remaining_linear_damp) {
			overrides.ignore_remaining_linear_damp = integrate_override(
					overrides.total_linear_damp,
					linear_damp,
					override_linear_damp_mode);
		}

		if (!overrides.ignore_remaining_angular_damp) {
			overrides.ignore_remaining_angular_damp = integrate_override(
					overrides.total_angular_damp,
					angular_damp,
					override_angular_damp_mode);
		}

		// Native Box3D aerodynamic wind integration on overlapping dynamic bodies!
		if (!Math::is_zero_approx(wind_force_magnitude) && body->is_dynamic()) {
			Vector3 wind_vel = compute_wind_velocity(body->get_center_of_mass_global());
			if (!wind_vel.is_zero_approx()) {
				body->apply_wind(wind_vel, 1.0f, 0.0f, Math::max((float)wind_vel.length(), 10.0f), false);
			}
		}

		ERR_FAIL_NULL(space);
		space->add_body_with_overrides(body);
	}
}

void Box3DArea3D::update_area_step_list() {
	if (!in_space() || is_default_area()) {
		return;
	}

	ERR_FAIL_NULL(space);

	bool has_gravity = override_gravity_mode != PhysicsServer3D::AREA_SPACE_OVERRIDE_DISABLED;
	bool has_linear_damp = override_linear_damp_mode != PhysicsServer3D::AREA_SPACE_OVERRIDE_DISABLED;
	bool has_angular_damp = override_angular_damp_mode != PhysicsServer3D::AREA_SPACE_OVERRIDE_DISABLED;
	bool has_wind = !Math::is_zero_approx(wind_force_magnitude);

	bool has_overrides = has_gravity || has_linear_damp || has_angular_damp || has_wind;

	if (has_overrides) {
		if (!in_area_step_list) {
			space->add_active_area(this);
			in_area_step_list = true;
		}
	} else {
		if (in_area_step_list) {
			space->remove_active_area(this);
			in_area_step_list = false;
		}
	}
}

void Box3DArea3D::report_event(
		Type p_type,
		PhysicsServer3D::AreaBodyStatus p_status,
		Box3DCollisionObject3D *p_other_object,
		int32_t p_other_shape_index,
		int32_t p_self_shape_index) {
	Array arguments;
	arguments.resize(5);

	arguments[0] = p_status;
	arguments[1] = p_other_object->get_rid();
	arguments[2] = p_other_object->get_instance_id();
	arguments[3] = p_other_shape_index;
	arguments[4] = p_self_shape_index;

	if (p_type == Type::AREA) {
		if (area_monitor_callback.is_valid()) {
			area_monitor_callback.callv(arguments);
		}
	} else {
		if (body_monitor_callback.is_valid()) {
			body_monitor_callback.callv(arguments);
		}
	}
}

bool Box3DArea3D::is_default_area() const {
	return space && space->get_default_area() == this;
}

void Box3DArea3D::set_gravity_override_mode(PhysicsServer3D::AreaSpaceOverrideMode p_mode) {
	override_gravity_mode = p_mode;
	update_area_step_list();
}

void Box3DArea3D::set_linear_damp_override_mode(PhysicsServer3D::AreaSpaceOverrideMode p_mode) {
	override_linear_damp_mode = p_mode;
	update_area_step_list();
}

void Box3DArea3D::set_angular_damp_override_mode(PhysicsServer3D::AreaSpaceOverrideMode p_mode) {
	override_angular_damp_mode = p_mode;
	update_area_step_list();
}

void Box3DArea3D::set_linear_damp(float p_damp) {
	linear_damp = p_damp;
	if (is_default_area()) {
		space->default_area_linear_damp_changed();
	}
	update_area_step_list();
}

void Box3DArea3D::set_angular_damp(float p_damp) {
	angular_damp = p_damp;
	if (is_default_area()) {
		space->default_area_angular_damp_changed();
	}
	update_area_step_list();
}

void Box3DArea3D::set_gravity_strength(float p_strength) {
	gravity_strength = p_strength;
	update_area_step_list();
	gravity_changed();
}

void Box3DArea3D::set_gravity_direction(const Vector3 &p_direction) {
	gravity_direction = p_direction.is_zero_approx() ? Vector3() : p_direction.normalized();
	update_area_step_list();
	gravity_changed();
}

void Box3DArea3D::set_gravity_point_enabled(bool p_enabled) {
	gravity_point_enabled = p_enabled;
	update_area_step_list();
}

void Box3DArea3D::set_wind_force_magnitude(float p_magnitude) {
	wind_force_magnitude = p_magnitude;
	update_area_step_list();
}

Vector3 Box3DArea3D::compute_gravity(const Vector3 &p_position) const {
	if (gravity_point_enabled) {
		Vector3 displacement = get_transform().xform(gravity_direction) - p_position;

		if (gravity_point_unit_distance <= 0.0f) {
			return displacement.normalized() * gravity_strength;
		}

		float distance_sq = displacement.length_squared();
		if (distance_sq <= CMP_EPSILON) {
			return Vector3();
		}

		float adjusted_strength = gravity_strength * (gravity_point_unit_distance * gravity_point_unit_distance) / distance_sq;
		return displacement.normalized() * adjusted_strength;
	}

	return gravity_direction * gravity_strength;
}

Vector3 Box3DArea3D::compute_wind_velocity(const Vector3 &p_position) const {
	if (Math::is_zero_approx(wind_force_magnitude)) {
		return Vector3();
	}

	Vector3 world_dir = get_transform().basis.xform(wind_direction).normalized();
	Vector3 world_src = get_transform().xform(wind_source);
	float dist = Math::max((float)(p_position - world_src).dot(world_dir), 0.0f);
	float attenuation = (wind_attenuation_factor > 0.0f) ? Math::pow(dist + 1.0f, -wind_attenuation_factor) : 1.0f;
	return world_dir * (wind_force_magnitude * attenuation);
}

void Box3DArea3D::gravity_changed() {
	if (is_default_area()) {
		space->set_default_gravity(gravity_direction * gravity_strength);
	}
}

void Box3DArea3D::set_priority(int p_priority) {
	priority = p_priority;

	if (in_area_step_list) {
		ERR_FAIL_NULL(space);
		space->remove_active_area(this);
		space->add_active_area(this);
	}
}

void Box3DArea3D::set_monitorable(bool p_monitorable) {
	monitorable = p_monitorable;
	set_collision_layer((uint32_t)shape_def.filter.categoryBits);
}

uint64_t Box3DArea3D::modify_mask_bits(uint32_t p_mask) {
	return (uint64_t)p_mask | BODY_MASK_BIT | AREA_MONITORABLE_MASK_BIT;
}

uint64_t Box3DArea3D::modify_layer_bits(uint32_t p_layer) {
	uint64_t bits = (uint64_t)p_layer | AREA_MASK_BIT;
	if (monitorable) {
		bits |= AREA_MONITORABLE_MASK_BIT;
	}
	return bits;
}
