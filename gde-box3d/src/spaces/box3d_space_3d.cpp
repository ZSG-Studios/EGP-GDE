#include "box3d_space_3d.h"

#include "../box3d_pair_filter.h"
#include "../box3d_project_settings.h"
#include <godot_cpp/classes/os.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

static void box3d_task_function(void *p_userdata) {
	Box3DTaskData *data = static_cast<Box3DTaskData *>(p_userdata);
	data->task(data->task_context);
}

static void *box3d_enqueue_task_callback(b3TaskCallback *p_task, void *p_task_context, void *p_user_context, b3TaskType p_task_type) {
	(void)p_user_context;
	(void)p_task_type;
	Box3DTaskData *task_data = new Box3DTaskData{ 0, p_task, p_task_context };
	task_data->task_id = WorkerThreadPool::get_singleton()->add_native_task(box3d_task_function, task_data, true, String("Box3D Task"));
	return task_data;
}

static void box3d_finish_task_callback(void *p_task_ptr, void *p_user_context) {
	(void)p_user_context;
	if (p_task_ptr) {
		Box3DTaskData *task_data = static_cast<Box3DTaskData *>(p_task_ptr);
		WorkerThreadPool::get_singleton()->wait_for_task_completion(task_data->task_id);
		delete task_data;
	}
}

static bool box3d_godot_presolve(b3ShapeId p_shape_a, b3ShapeId p_shape_b, b3Pos p_point, b3Vec3 p_normal, void *p_context) {
	(void)p_shape_a;
	(void)p_shape_b;
	(void)p_point;
	(void)p_normal;
	(void)p_context;
	return true;
}

static float box3d_godot_friction_callback(float p_friction_a, uint64_t p_material_a, float p_friction_b, uint64_t p_material_b) {
	(void)p_material_a;
	(void)p_material_b;
	return Math::abs(Math::min(p_friction_a, p_friction_b));
}

static float box3d_godot_restitution_callback(float p_restitution_a, uint64_t p_material_a, float p_restitution_b, uint64_t p_material_b) {
	(void)p_material_a;
	(void)p_material_b;
	return Math::clamp(p_restitution_a + p_restitution_b, 0.0f, 1.0f);
}

Box3DSpace3D::Box3DSpace3D() {
	substeps = Box3DProjectSettings::get_substeps();

	// Gravity is overwritten by the space's default area immediately.
	default_gravity = Vector3(0.0f, -9.8f, 0.0f);

	int hardware_thread_count = OS::get_singleton()->get_processor_count();
	int max_thread_count = Box3DProjectSettings::get_max_threads();

	if (max_thread_count < 1) {
		max_tasks = hardware_thread_count;
	} else {
		max_tasks = (max_thread_count < hardware_thread_count) ? max_thread_count : hardware_thread_count;
	}

	max_tasks = Math::clamp(max_tasks, 1, B3_MAX_WORKERS);

	world_def = b3DefaultWorldDef();
	world_def.gravity = to_box3d(default_gravity);
	world_def.contactHertz = Box3DProjectSettings::get_contact_hertz();
	world_def.contactDampingRatio = Box3DProjectSettings::get_contact_damping_ratio();
	world_def.contactSpeed = Box3DProjectSettings::get_contact_speed();
	world_def.restitutionThreshold = Box3DProjectSettings::get_restitution_threshold();
	world_def.restitutionIterations = Box3DProjectSettings::get_restitution_iterations();
	world_def.enableRestitutionPropagation = Box3DProjectSettings::get_enable_restitution_propagation();
	world_def.hitEventThreshold = Box3DProjectSettings::get_hit_event_threshold();
	world_def.maximumLinearSpeed = Box3DProjectSettings::get_maximum_linear_speed();
	world_def.isotropicInertiaTolerance = Box3DProjectSettings::get_isotropic_inertia_tolerance();
	world_def.enableSleep = Box3DProjectSettings::get_enable_sleep();
	world_def.enableContinuous = Box3DProjectSettings::get_enable_continuous();

	if (Box3DProjectSettings::get_friction_mixing_rule() == Box3DMixingRule::MIXING_RULE_GODOT) {
		world_def.frictionCallback = box3d_godot_friction_callback;
	}

	if (Box3DProjectSettings::get_restitution_mixing_rule() == Box3DMixingRule::MIXING_RULE_GODOT) {
		world_def.restitutionCallback = box3d_godot_restitution_callback;
	}

	world_def.workerCount = (uint32_t)max_tasks;
	world_def.userData = this;

	if (!Box3DProjectSettings::get_use_box3d_internal_threads()) {
		world_def.userTaskContext = this;
		world_def.enqueueTask = box3d_enqueue_task_callback;
		world_def.finishTask = box3d_finish_task_callback;
	}

	world_id = b3CreateWorld(&world_def);

	// The filter bits let every body pair and every area pair through Box3D's own test.
	// This callback applies the collision layer and mask to them.
	static_assert(BOX3D_FILTER_BODY_BIT == BODY_MASK_BIT && BOX3D_FILTER_AREA_BIT == AREA_MASK_BIT &&
					BOX3D_FILTER_AREA_MONITORABLE_BIT == AREA_MONITORABLE_MASK_BIT && BOX3D_FILTER_AREA_PAIR_BIT == AREA_PAIR_MASK_BIT,
			"The pair filter and box3d_globals.h must agree on the filter bits.");
	b3World_SetCustomFilterCallback(world_id, box3d_godot_pair_filter, nullptr);

	if (Box3DProjectSettings::get_presolve_enabled()) {
		b3World_SetPreSolveCallback(world_id, box3d_godot_presolve, this);
	}

	// Create a static anchor body at world origin for single-body joints and axis locks.
	b3BodyDef anchor_def = b3DefaultBodyDef();
	anchor_def.type = b3_staticBody;
	anchor_def.position = b3Pos_zero;
	anchor_def.rotation = b3Quat_identity;
	anchor_def.name = "Box3DWorldAnchor";
	world_anchor_body = b3CreateBody(world_id, &anchor_def);
}

Box3DSpace3D::~Box3DSpace3D() {
	if (recording) {
		if (b3World_IsValid(world_id)) {
			b3World_StopRecording(world_id);
		}
		b3DestroyRecording(recording);
		recording = nullptr;
	}

	if (direct_state) {
		memdelete(direct_state);
		direct_state = nullptr;
	}

	if (b3World_IsValid(world_id)) {
		b3DestroyWorld(world_id);
	}

	world_id = b3_nullWorldId;
	world_anchor_body = b3_nullBodyId;
}

void Box3DSpace3D::step(float p_step) {
	locked = true;

	if (linear_damp_changed || angular_damp_changed) {
		for (Box3DBody3D *body : bodies) {
			if (linear_damp_changed) {
				body->update_linear_damping();
			}
			if (angular_damp_changed) {
				body->update_angular_damping();
			}
		}
		linear_damp_changed = false;
		angular_damp_changed = false;
	}

	for (Box3DBody3D *body : constant_force_list) {
		body->apply_constant_forces();
	}

	for (Box3DArea3D *area : areas_to_step) {
		area->apply_overrides();
	}

	for (Box3DBody3D *body : bodies_with_overrides) {
		body->apply_area_overrides();
	}
	bodies_with_overrides.clear();

	for (Box3DBody3D *body : axis_locked_bodies) {
		body->enforce_axis_locks_pre_step();
	}

	b3World_Step(world_id, p_step, substeps);

	for (Box3DBody3D *body : axis_locked_bodies) {
		body->enforce_axis_locks_post_step();
	}

	// Collect debug contacts if requested.
	debug_contact_count = 0;
	if (debug_contacts.size() > 0) {
		LocalVector<b3ContactData> contact_buf;
		for (Box3DBody3D *body : bodies) {
			if (debug_contact_count >= debug_contacts.size()) {
				break;
			}
			if (!body->is_dynamic() || !b3Body_IsAwake(body->get_body_id())) {
				continue;
			}
			int cap = b3Body_GetContactCapacity(body->get_body_id());
			if (cap <= 0) {
				continue;
			}
			if ((int)contact_buf.size() < cap) {
				contact_buf.resize(cap);
			}
			int count = b3Body_GetContactData(body->get_body_id(), contact_buf.ptr(), cap);
			for (int c = 0; c < count && debug_contact_count < debug_contacts.size(); c++) {
				b3Pos center_a = b3Body_GetWorldCenter(b3Shape_GetBody(contact_buf[c].shapeIdA));
				for (int m = 0; m < contact_buf[c].manifoldCount && debug_contact_count < debug_contacts.size(); m++) {
					const b3Manifold &manifold = contact_buf[c].manifolds[m];
					for (int p = 0; p < manifold.pointCount && debug_contact_count < debug_contacts.size(); p++) {
						if (manifold.points[p].totalNormalImpulse > 0.0f) {
							add_debug_contact(to_godot_pos(b3OffsetPos(center_a, manifold.points[p].anchorA)));
						}
					}
				}
			}
		}
	}

	locked = false;
	last_step = p_step;
}

void Box3DSpace3D::rebuild_exception_joints(const Box3DPhysicsServer3D *p_server) {
	if (!exceptions_dirty) {
		return;
	}
	exceptions_dirty = false;

	LocalVector<Box3DBody3D *> emptied;

	for (Box3DBody3D *body : bodies_with_exceptions) {
		body->rebuild_exception_joints(p_server);
		if (!body->has_collision_exceptions()) {
			emptied.push_back(body);
		}
	}

	for (Box3DBody3D *body : emptied) {
		bodies_with_exceptions.erase(body);
	}
}

void Box3DSpace3D::refresh_restored_state() {
	debug_contact_count = 0;
	for (Box3DBody3D *body : bodies) {
		const b3BodyId id = body->get_body_id();
		body->sync_state(b3Body_GetTransform(id), !b3Body_IsAwake(id), false);
	}
	for (Box3DArea3D *area : areas) {
		area->refresh_restored_state();
	}
}

void Box3DSpace3D::sync_state() {
	for (Box3DBody3D *body : force_integration_list) {
		body->call_force_integration_callback();
	}

	b3BodyEvents body_events = b3World_GetBodyEvents(world_id);

	for (int i = 0; i < body_events.moveCount; ++i) {
		const b3BodyMoveEvent *event = body_events.moveEvents + i;
		if (!event->userData) {
			continue;
		}
		Box3DCollisionObject3D *object = static_cast<Box3DCollisionObject3D *>(event->userData);
		Box3DBody3D *body = object->as_body();
		if (!body) {
			continue;
		}
		body->sync_state(event->transform, event->fellAsleep);
	}

	b3SensorEvents sensor_events = b3World_GetSensorEvents(world_id);

	for (int i = 0; i < sensor_events.beginCount; ++i) {
		const b3SensorBeginTouchEvent *begin_event = sensor_events.beginEvents + i;

		if (!b3Shape_IsValid(begin_event->sensorShapeId) || !b3Shape_IsValid(begin_event->visitorShapeId)) {
			continue;
		}

		Box3DShapeInstance *self_shape = static_cast<Box3DShapeInstance *>(b3Shape_GetUserData(begin_event->sensorShapeId));
		Box3DCollisionObject3D *self_object = static_cast<Box3DCollisionObject3D *>(b3Body_GetUserData(b3Shape_GetBody(begin_event->sensorShapeId)));
		ERR_CONTINUE_MSG(!self_object || !self_object->is_area(), "Received a sensor event from a non-Area body.");

		Box3DArea3D *area = self_object->as_area();
		Box3DShapeInstance *other_shape = static_cast<Box3DShapeInstance *>(b3Shape_GetUserData(begin_event->visitorShapeId));
		if (!other_shape) {
			continue;
		}

		area->add_overlap(other_shape, self_shape);
	}

	HashSet<Box3DArea3D *> areas_with_destroyed_overlaps;

	for (int i = 0; i < sensor_events.endCount; ++i) {
		const b3SensorEndTouchEvent *end_event = sensor_events.endEvents + i;

		bool sensor_shape_exists = b3Shape_IsValid(end_event->sensorShapeId);
		bool other_shape_exists = b3Shape_IsValid(end_event->visitorShapeId);

		if (!sensor_shape_exists) {
			continue;
		}

		Box3DCollisionObject3D *self_object = static_cast<Box3DCollisionObject3D *>(b3Body_GetUserData(b3Shape_GetBody(end_event->sensorShapeId)));
		ERR_CONTINUE_MSG(!self_object || !self_object->is_area(), "Received a sensor end event from a non-Area body.");
		Box3DArea3D *area = self_object->as_area();

		if (!other_shape_exists) {
			areas_with_destroyed_overlaps.insert(area);
			continue;
		}

		Box3DShapeInstance *self_shape = static_cast<Box3DShapeInstance *>(b3Shape_GetUserData(end_event->sensorShapeId));
		Box3DShapeInstance *other_shape = static_cast<Box3DShapeInstance *>(b3Shape_GetUserData(end_event->visitorShapeId));
		if (!other_shape) {
			areas_with_destroyed_overlaps.insert(area);
			continue;
		}

		area->remove_overlap(other_shape, self_shape);
	}

	for (Box3DArea3D *area : areas_with_destroyed_overlaps) {
		area->update_overlaps();
	}
}

void Box3DSpace3D::on_shape_instance_removed(const Box3DShapeInstance *p_shape_instance) {
	if (!p_shape_instance || areas.is_empty()) {
		return;
	}

	LocalVector<Box3DArea3D *> overlap_areas;
	for (Box3DArea3D *area : areas) {
		if (area->has_overlaps()) {
			overlap_areas.push_back(area);
		}
	}

	for (Box3DArea3D *area : overlap_areas) {
		if (areas.has(area)) {
			area->remove_overlaps_for_shape_instance(p_shape_instance, true);
		}
	}
}

void Box3DSpace3D::on_object_removed(Box3DCollisionObject3D *p_object) {
	if (!p_object || areas.is_empty()) {
		return;
	}

	LocalVector<Box3DArea3D *> overlap_areas;
	for (Box3DArea3D *area : areas) {
		if (area != p_object && area->has_overlaps()) {
			overlap_areas.push_back(area);
		}
	}

	for (Box3DArea3D *area : overlap_areas) {
		if (areas.has(area)) {
			area->remove_overlaps_for_object(p_object, false);
		}
	}
}

Box3DDirectSpaceState3D *Box3DSpace3D::get_direct_state() {
	if (!direct_state) {
		direct_state = memnew(Box3DDirectSpaceState3D(this));
	}
	return direct_state;
}

void Box3DSpace3D::set_default_gravity(const Vector3 &p_gravity) {
	default_gravity = p_gravity;
	if (b3World_IsValid(world_id)) {
		b3World_SetGravity(world_id, to_box3d(default_gravity));
	}
}

// Godot space parameters Box3D has no equivalent for. Box3D soft contacts are tuned by the
// physics/box_3d/solver/* project settings instead of a separation, penetration or bias value, and its sleep
// test takes one threshold for linear plus angular speed with a fixed time to sleep.
#define BOX3D_UNSUPPORTED_SPACE_PARAMS                                                                                                                   \
	"Box3D: The Godot space parameters contact_max_separation, contact_max_allowed_penetration, contact_default_bias, "                                  \
	"body_angular_velocity_sleep_threshold and body_time_to_sleep have no Box3D equivalent and are ignored. Contacts are tuned by the "                   \
	"physics/box_3d/solver/* project settings; a body sleeps half a second after its linear and angular speed fall below "                               \
	"body_linear_velocity_sleep_threshold."

void Box3DSpace3D::set_param(PhysicsServer3D::SpaceParameter p_param, float p_value) {
	switch (p_param) {
		case PhysicsServer3D::SPACE_PARAM_CONTACT_RECYCLE_RADIUS:
			b3World_SetContactRecycleDistance(world_id, Math::max(p_value, 0.0f));
			break;
		case PhysicsServer3D::SPACE_PARAM_CONTACT_MAX_SEPARATION:
		case PhysicsServer3D::SPACE_PARAM_CONTACT_MAX_ALLOWED_PENETRATION:
		case PhysicsServer3D::SPACE_PARAM_CONTACT_DEFAULT_BIAS:
		case PhysicsServer3D::SPACE_PARAM_BODY_ANGULAR_VELOCITY_SLEEP_THRESHOLD:
		case PhysicsServer3D::SPACE_PARAM_BODY_TIME_TO_SLEEP:
			WARN_PRINT_ONCE(BOX3D_UNSUPPORTED_SPACE_PARAMS);
			break;
		case PhysicsServer3D::SPACE_PARAM_BODY_LINEAR_VELOCITY_SLEEP_THRESHOLD:
			body_linear_sleep_threshold = Math::max(p_value, 0.0f);
			for (Box3DBody3D *body : bodies) {
				b3Body_SetSleepThreshold(body->get_body_id(), body_linear_sleep_threshold);
			}
			break;
		case PhysicsServer3D::SPACE_PARAM_SOLVER_ITERATIONS:
			substeps = Math::clamp((int)p_value, 1, 32);
			break;
		default:
			break;
	}
}

float Box3DSpace3D::get_param(PhysicsServer3D::SpaceParameter p_param) const {
	switch (p_param) {
		case PhysicsServer3D::SPACE_PARAM_CONTACT_RECYCLE_RADIUS:
			return b3World_GetContactRecycleDistance(world_id);
		case PhysicsServer3D::SPACE_PARAM_CONTACT_MAX_SEPARATION:
		case PhysicsServer3D::SPACE_PARAM_CONTACT_MAX_ALLOWED_PENETRATION:
		case PhysicsServer3D::SPACE_PARAM_CONTACT_DEFAULT_BIAS:
		case PhysicsServer3D::SPACE_PARAM_BODY_ANGULAR_VELOCITY_SLEEP_THRESHOLD:
		case PhysicsServer3D::SPACE_PARAM_BODY_TIME_TO_SLEEP:
			WARN_PRINT_ONCE(BOX3D_UNSUPPORTED_SPACE_PARAMS);
			return 0.0f;
		case PhysicsServer3D::SPACE_PARAM_BODY_LINEAR_VELOCITY_SLEEP_THRESHOLD:
			return body_linear_sleep_threshold;
		case PhysicsServer3D::SPACE_PARAM_SOLVER_ITERATIONS:
			return (float)substeps;
		default:
			return 0.0f;
	}
}

bool Box3DSpace3D::start_recording(int p_initial_capacity) {
	ERR_FAIL_COND_V(!b3World_IsValid(world_id), false);
	if (!recording) {
		recording = b3CreateRecording(p_initial_capacity);
		ERR_FAIL_NULL_V(recording, false);
	}
	b3World_StartRecording(world_id, recording);
	return true;
}

bool Box3DSpace3D::stop_recording(const String &p_save_path) {
	ERR_FAIL_COND_V(!recording, false);
	if (b3World_IsValid(world_id)) {
		b3World_StopRecording(world_id);
	}
	bool ok = true;
	if (!p_save_path.is_empty()) {
		CharString utf8 = p_save_path.utf8();
		ok = b3SaveRecordingToFile(recording, utf8.get_data());
	}
	b3DestroyRecording(recording);
	recording = nullptr;
	return ok;
}
