#include "box3d_area_3d.h"
#include "../box3d_pair_filter.h"
#include "../spaces/box3d_space_3d.h"
#include "box3d_body_3d.h"
#include <godot_cpp/templates/local_vector.hpp>

Box3DArea3D::Box3DArea3D() :
		Box3DCollisionObject3D(Type::AREA) {
	body_def.type = b3_kinematicBody;
	mode = PhysicsServer3D::BODY_MODE_KINEMATIC;
	shape_def.isSensor = true;
	// Area overlaps are decided by box3d_godot_pair_filter, which Box3D only calls for flagged shapes.
	shape_def.enableCustomFiltering = true;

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

	LocalVector<Box3DBody3D *> bodies_to_refresh;
	bodies_to_refresh.reserve(object_overlap_count.size());
	for (const auto &[object, overlap_count] : object_overlap_count) {
		Box3DBody3D *body = object ? object->as_body() : nullptr;
		if (body && body->in_space()) {
			bodies_to_refresh.push_back(body);
		}
	}

	overlaps.clear();
	object_overlap_count.clear();

	for (Box3DBody3D *body : bodies_to_refresh) {
		if (body->in_space()) {
			body->apply_area_overrides();
		}
	}
}

void Box3DArea3D::shapes_changed() {
	update_overlaps();
}

void Box3DArea3D::add_overlap(Box3DShapeInstance *p_other_shape, Box3DShapeInstance *p_self_shape) {
	if (!p_other_shape || !p_self_shape) {
		return;
	}

	Box3DCollisionObject3D *object = p_other_shape->get_collision_object();
	if (!object) {
		return;
	}

	Box3DArea3D *area = object->as_area();
	if (area && !area->get_monitorable()) {
		return;
	}

	ShapePair pair{ p_other_shape, p_self_shape };
	OverlapData &entry = overlaps[pair];
	entry.object = object;
	entry.other_type = object->get_type();
	entry.other_rid = object->get_rid();
	entry.other_instance_id = object->get_instance_id();
	entry.other_shape_index = p_other_shape->get_index();
	entry.self_shape_index = p_self_shape->get_index();

	if (++entry.count == 1) {
		object_overlap_count[object]++;

		report_event(
				entry.other_type,
				PhysicsServer3D::AREA_BODY_ADDED,
				entry.other_rid,
				entry.other_instance_id,
				entry.other_shape_index,
				entry.self_shape_index);
	}
}

void Box3DArea3D::remove_overlap_pair(const ShapePair &p_pair, int p_decrement, bool p_refresh_overrides) {
	if (p_decrement <= 0) {
		return;
	}

	auto it = overlaps.find(p_pair);
	if (it == overlaps.end()) {
		return;
	}

	it->value.count -= p_decrement;
	if (it->value.count > 0) {
		return;
	}

	const OverlapData data = it->value;
	overlaps.erase(p_pair);

	bool refresh_body_overrides = false;
	auto obj_it = object_overlap_count.find(data.object);
	if (obj_it != object_overlap_count.end()) {
		if (--obj_it->value <= 0) {
			object_overlap_count.erase(data.object);
			refresh_body_overrides = p_refresh_overrides;
		}
	}

	if (refresh_body_overrides && data.object && data.object->in_space()) {
		Box3DBody3D *body = data.object->as_body();
		if (body) {
			body->apply_area_overrides();
		}
	}

	report_event(
			data.other_type,
			PhysicsServer3D::AREA_BODY_REMOVED,
			data.other_rid,
			data.other_instance_id,
			data.other_shape_index,
			data.self_shape_index);
}

void Box3DArea3D::remove_overlap(Box3DShapeInstance *p_other_shape, Box3DShapeInstance *p_self_shape, bool p_refresh_overrides) {
	remove_overlap_pair(ShapePair{ p_other_shape, p_self_shape }, 1, p_refresh_overrides);
}

void Box3DArea3D::remove_overlaps_for_shape_instance(const Box3DShapeInstance *p_shape_instance, bool p_refresh_overrides) {
	if (!p_shape_instance || overlaps.is_empty()) {
		return;
	}

	LocalVector<ShapePair> pairs_to_remove;
	for (const auto &[shape_pair, data] : overlaps) {
		if (shape_pair.other_shape == p_shape_instance || shape_pair.self_shape == p_shape_instance) {
			pairs_to_remove.push_back(shape_pair);
		}
	}
	if (pairs_to_remove.is_empty()) {
		return;
	}

	LocalVector<PendingOverlapEvent> pending_events;
	LocalVector<Box3DBody3D *> bodies_to_refresh;
	pending_events.reserve(pairs_to_remove.size());

	for (const ShapePair &pair : pairs_to_remove) {
		auto it = overlaps.find(pair);
		if (it == overlaps.end()) {
			continue;
		}

		const OverlapData data = it->value;
		overlaps.erase(pair);

		auto obj_it = object_overlap_count.find(data.object);
		if (obj_it != object_overlap_count.end()) {
			if (--obj_it->value <= 0) {
				object_overlap_count.erase(data.object);
				if (p_refresh_overrides && data.object && data.object->in_space()) {
					Box3DBody3D *body = data.object->as_body();
					if (body) {
						bodies_to_refresh.push_back(body);
					}
				}
			}
		}

		pending_events.push_back(PendingOverlapEvent{
				data.other_type,
				data.other_rid,
				data.other_instance_id,
				data.other_shape_index,
				data.self_shape_index });
	}

	for (Box3DBody3D *body : bodies_to_refresh) {
		if (body->in_space()) {
			body->apply_area_overrides();
		}
	}

	for (const PendingOverlapEvent &ev : pending_events) {
		report_event(
				ev.other_type,
				PhysicsServer3D::AREA_BODY_REMOVED,
				ev.other_rid,
				ev.other_instance_id,
				ev.other_shape_index,
				ev.self_shape_index);
	}
}

void Box3DArea3D::remove_overlaps_for_object(Box3DCollisionObject3D *p_object, bool p_refresh_overrides) {
	if (!p_object || overlaps.is_empty()) {
		return;
	}

	LocalVector<ShapePair> pairs_to_remove;
	for (const auto &[shape_pair, data] : overlaps) {
		if (data.object == p_object) {
			pairs_to_remove.push_back(shape_pair);
		}
	}
	if (pairs_to_remove.is_empty()) {
		object_overlap_count.erase(p_object);
		return;
	}

	LocalVector<PendingOverlapEvent> pending_events;
	pending_events.reserve(pairs_to_remove.size());

	for (const ShapePair &pair : pairs_to_remove) {
		auto it = overlaps.find(pair);
		if (it == overlaps.end()) {
			continue;
		}
		const OverlapData data = it->value;
		overlaps.erase(pair);
		pending_events.push_back(PendingOverlapEvent{
				data.other_type,
				data.other_rid,
				data.other_instance_id,
				data.other_shape_index,
				data.self_shape_index });
	}

	const bool erased_object = object_overlap_count.erase(p_object);
	if (erased_object && p_refresh_overrides && p_object->in_space()) {
		Box3DBody3D *body = p_object->as_body();
		if (body) {
			body->apply_area_overrides();
		}
	}

	for (const PendingOverlapEvent &ev : pending_events) {
		report_event(
				ev.other_type,
				PhysicsServer3D::AREA_BODY_REMOVED,
				ev.other_rid,
				ev.other_instance_id,
				ev.other_shape_index,
				ev.self_shape_index);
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
			if (!self_shape) {
				continue;
			}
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
			remove_overlap_pair(shape_pair, Math::abs(difference), p_refresh_overrides);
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
	if (!p_other_object) {
		return;
	}
	report_event(
			p_type,
			p_status,
			p_other_object->get_rid(),
			p_other_object->get_instance_id(),
			p_other_shape_index,
			p_self_shape_index);
}

void Box3DArea3D::report_event(
		Type p_type,
		PhysicsServer3D::AreaBodyStatus p_status,
		const RID &p_other_rid,
		ObjectID p_other_instance_id,
		int32_t p_other_shape_index,
		int32_t p_self_shape_index) {
	Array arguments;
	arguments.resize(5);

	arguments[0] = p_status;
	arguments[1] = p_other_rid;
	arguments[2] = p_other_instance_id;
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
	return box3d_godot_area_mask(p_mask);
}

uint64_t Box3DArea3D::modify_layer_bits(uint32_t p_layer) {
	return box3d_godot_area_category(p_layer, monitorable);
}
