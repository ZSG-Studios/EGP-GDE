#pragma once

#include "../bodies/box3d_area_3d.h"
#include "../bodies/box3d_body_3d.h"
#include "../box3d_globals.h"
#include "box3d_physics_direct_space_state_3d.h"
#include <godot_cpp/classes/worker_thread_pool.hpp>
#include <godot_cpp/templates/hash_set.hpp>
#include <godot_cpp/templates/local_vector.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>
#include <godot_cpp/variant/rid.hpp>

using namespace godot;

struct Box3DTaskData {
	WorkerThreadPool::TaskID task_id;
	b3TaskCallback *task;
	void *task_context;
};

class Box3DDirectSpaceState3D;
class Box3DPhysicsServer3D;

class Box3DSpace3D {
public:
	Box3DSpace3D();
	~Box3DSpace3D();

	void step(float p_step);

	bool is_locked() const { return locked; }

	void sync_state();
	void refresh_restored_state();

	RID get_rid() const { return rid; }
	void set_rid(const RID &p_rid) { rid = p_rid; }

	Box3DDirectSpaceState3D *get_direct_state();

	b3WorldId get_world_id() const { return world_id; }

	/// Static world-origin anchor body used for single-body joints and axis-lock constraints.
	b3BodyId get_world_anchor_body() const { return world_anchor_body; }

	float get_last_step() const { return last_step; }

	int get_debug_contact_count() const { return debug_contact_count; }
	const PackedVector3Array &get_debug_contacts() const { return debug_contacts; }
	void set_max_debug_contacts(int p_count) { debug_contacts.resize(Math::max(p_count, 0)); }

	void add_debug_contact(const Vector3 &p_contact) {
		if (debug_contact_count < debug_contacts.size()) {
			debug_contacts.set(debug_contact_count++, p_contact);
		}
	}

	void set_default_area(Box3DArea3D *p_area) { default_area = p_area; }
	Box3DArea3D *get_default_area() const { return default_area; }

	void set_default_gravity(const Vector3 &p_gravity);
	Vector3 get_default_gravity() const { return default_gravity; }

	float get_linear_sleep_threshold() const { return body_linear_sleep_threshold; }

	void default_area_linear_damp_changed() { linear_damp_changed = true; }
	void default_area_angular_damp_changed() { angular_damp_changed = true; }

	void add_body(Box3DBody3D *p_body) { bodies.insert(p_body); }
	void remove_body(Box3DBody3D *p_body) {
		bodies.erase(p_body);
		bodies_with_overrides.erase(p_body);
	}

	void add_area(Box3DArea3D *p_area) { areas.insert(p_area); }
	void remove_area(Box3DArea3D *p_area) { areas.erase(p_area); }

	void on_shape_instance_removed(const Box3DShapeInstance *p_shape_instance);
	void on_object_removed(Box3DCollisionObject3D *p_object);

	/// Highest priority first, matching Godot Physics.
	void add_active_area(Box3DArea3D *p_area) {
		uint32_t index = 0;
		while (index < areas_to_step.size() && areas_to_step[index]->get_priority() >= p_area->get_priority()) {
			index++;
		}
		areas_to_step.insert(index, p_area);
	}
	void remove_active_area(Box3DArea3D *p_area) {
		areas_to_step.erase(p_area);
	}

	void add_constant_force_body(Box3DBody3D *p_body) {
		constant_force_list.push_back(p_body);
	}
	void remove_constant_force_body(Box3DBody3D *p_body) {
		constant_force_list.erase(p_body);
	}

	void add_force_integration_body(Box3DBody3D *p_body) {
		force_integration_list.push_back(p_body);
	}
	void remove_force_integration_body(Box3DBody3D *p_body) {
		force_integration_list.erase(p_body);
	}

	void add_axis_locked_body(Box3DBody3D *p_body) {
		axis_locked_bodies.insert(p_body);
	}
	void remove_axis_locked_body(Box3DBody3D *p_body) {
		axis_locked_bodies.erase(p_body);
	}

	void add_body_with_overrides(Box3DBody3D *p_body) {
		bodies_with_overrides.insert(p_body);
	}

	void add_body_with_exceptions(Box3DBody3D *p_body) {
		bodies_with_exceptions.insert(p_body);
	}
	void remove_body_with_exceptions(Box3DBody3D *p_body) {
		bodies_with_exceptions.erase(p_body);
	}

	void mark_exceptions_dirty() {
		if (!bodies_with_exceptions.is_empty()) {
			exceptions_dirty = true;
		}
	}

	void rebuild_exception_joints(const Box3DPhysicsServer3D *p_server);

	// Space parameters (maps supported parameters directly to Box3D world tuning)
	void set_param(PhysicsServer3D::SpaceParameter p_param, float p_value);
	float get_param(PhysicsServer3D::SpaceParameter p_param) const;

	// Recording & Replay
	bool start_recording(int p_initial_capacity = 0);
	bool stop_recording(const String &p_save_path = String());
	bool is_recording() const { return recording != nullptr; }

private:
	b3WorldDef world_def = b3DefaultWorldDef();
	HashSet<Box3DBody3D *> bodies;
	HashSet<Box3DArea3D *> areas;
	LocalVector<Box3DBody3D *> constant_force_list;
	LocalVector<Box3DBody3D *> force_integration_list;
	LocalVector<Box3DArea3D *> areas_to_step;
	HashSet<Box3DBody3D *> axis_locked_bodies;
	HashSet<Box3DBody3D *> bodies_with_overrides;
	HashSet<Box3DBody3D *> bodies_with_exceptions;

	Box3DArea3D *default_area = nullptr;
	Box3DDirectSpaceState3D *direct_state = nullptr;

	b3WorldId world_id = b3_nullWorldId;
	b3BodyId world_anchor_body = b3_nullBodyId;
	b3Recording *recording = nullptr;

	RID rid;
	float last_step = -1.0f;
	PackedVector3Array debug_contacts;
	int debug_contact_count = 0;
	int max_tasks = 1;
	int substeps = 4;
	Vector3 default_gravity = Vector3(0.0f, -9.8f, 0.0f);

	// The sleep threshold is the one sleep setting Box3D has: it compares a body's linear plus angular speed
	// against it, and bodies sleep a fixed half second later (B3_TIME_TO_SLEEP).
	float body_linear_sleep_threshold = 0.05f;

	bool linear_damp_changed = false;
	bool angular_damp_changed = false;
	bool exceptions_dirty = false;
	bool locked = false;
};
