#include "box3d_collision_object_3d.h"

#include "../box3d_physics_server_3d.h"
#include "../shapes/box3d_separation_ray_shape_3d.h"
#include "../spaces/box3d_space_3d.h"
#include "box3d_body_3d.h"
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

Box3DCollisionObject3D::Box3DCollisionObject3D(Type p_type) :
		type(p_type) {
	shape_def.enableSensorEvents = true;
	shape_def.enableSpeculativeContact = Box3DProjectSettings::get_enable_speculative_contact();
}

Box3DCollisionObject3D::~Box3DCollisionObject3D() {
	clear_shapes();
}

void Box3DCollisionObject3D::free() {
	_is_freed = true;
	set_space(nullptr);
}

void Box3DCollisionObject3D::set_space(Box3DSpace3D *p_space) {
	if (space == p_space) {
		return;
	}

	if (b3Body_IsValid(body_id)) {
		b3DestroyBody(body_id);
	}
	body_id = b3_nullBodyId;

	for (Box3DShapeInstance *shape : shapes) {
		shape->clear_shape_ids();
		shape->clear_owned_geometry();
	}

	if (space) {
		space->on_object_removed(this);
		on_remove_from_space();
	}

	space = p_space;
	if (!space) {
		return;
	}

	ERR_FAIL_COND(space->is_locked());

	body_def.position = to_box3d_pos(current_transform.origin);
	body_def.rotation = to_box3d(current_transform.basis.get_rotation_quaternion());
	body_def.userData = this;
	// Bodies take the space's sleep threshold, so one set before they exist applies to them too.
	body_def.sleepThreshold = space->get_linear_sleep_threshold();

	body_id = b3CreateBody(space->get_world_id(), &body_def);

	rebuild_all_shapes();

	on_added_to_space();
}

void Box3DCollisionObject3D::set_mode(PhysicsServer3D::BodyMode p_mode) {
	if (mode == p_mode) {
		return;
	}

	mode = p_mode;

	// Disabling contact recycling on kinematic character bodies avoids ghost collisions.
	body_def.enableContactRecycling = p_mode != PhysicsServer3D::BODY_MODE_KINEMATIC;
	if (in_space()) {
		b3Body_EnableContactRecycling(body_id, body_def.enableContactRecycling);
	}

	switch (p_mode) {
		case PhysicsServer3D::BODY_MODE_STATIC:
			body_def.type = b3_staticBody;
			body_def.fixedRotation = false;
			if (in_space()) {
				b3Body_SetType(body_id, b3_staticBody);
			}
			break;
		case PhysicsServer3D::BODY_MODE_KINEMATIC:
			body_def.type = b3_kinematicBody;
			body_def.fixedRotation = false;
			if (in_space()) {
				b3Body_SetType(body_id, b3_kinematicBody);
			}
			break;
		case PhysicsServer3D::BODY_MODE_RIGID:
			body_def.type = b3_dynamicBody;
			body_def.fixedRotation = false;
			if (in_space()) {
				b3Body_SetType(body_id, b3_dynamicBody);
				b3Body_SetFixedRotation(body_id, false);
			}
			break;
		case PhysicsServer3D::BODY_MODE_RIGID_LINEAR:
			body_def.type = b3_dynamicBody;
			body_def.fixedRotation = true;
			if (in_space()) {
				b3Body_SetType(body_id, b3_dynamicBody);
				b3Body_SetFixedRotation(body_id, true);
			}
			break;
		default:
			return;
	}

	shapes_changed();
}

void Box3DCollisionObject3D::set_collision_layer(uint32_t p_layer) {
	shape_def.filter.categoryBits = modify_layer_bits(p_layer);

	if (!in_space()) {
		return;
	}

	BodyShapeRange range(body_id);
	for (b3ShapeId id : range) {
		b3Shape_SetFilter(id, shape_def.filter, true);
	}
}

void Box3DCollisionObject3D::set_collision_mask(uint32_t p_mask) {
	shape_def.filter.maskBits = modify_mask_bits(p_mask);

	if (!in_space()) {
		return;
	}

	BodyShapeRange range(body_id);
	for (b3ShapeId id : range) {
		b3Shape_SetFilter(id, shape_def.filter, true);
	}
}

void Box3DCollisionObject3D::set_transform(const Transform3D &p_transform, bool p_move_kinematic) {
	if (!in_space()) {
		current_transform = p_transform;
		return;
	}

	if (p_transform == current_transform) {
		return;
	}

	b3Pos position = to_box3d_pos(p_transform.origin);
	b3Quat rotation = to_box3d(p_transform.basis.get_rotation_quaternion());
	float last_step = space->get_last_step();

	if (mode == PhysicsServer3D::BODY_MODE_KINEMATIC && (p_move_kinematic || is_animatable_body)) {
		if (last_step <= 0.0f) {
			b3Body_SetTransform(body_id, position, rotation);
			current_transform = p_transform;
			return;
		}
		b3WorldTransform target = { position, rotation };
		b3Body_SetTargetTransform(body_id, target, last_step, true);
	} else {
		b3Body_SetTransform(body_id, position, rotation);
	}

	Vector3 old_scale = current_transform.basis.get_scale();
	Vector3 new_scale = p_transform.basis.get_scale();
	bool scale_changed = !old_scale.is_equal_approx(new_scale);

	current_transform = p_transform;

	if (!b3Body_IsAwake(body_id) && mode != PhysicsServer3D::BODY_MODE_STATIC) {
		b3Body_SetAwake(body_id, true);
	}

	if (scale_changed) {
		rebuild_all_shapes();
	}
}

RID Box3DCollisionObject3D::get_shape_rid(int p_index) const {
	ERR_FAIL_INDEX_V(p_index, (int)shapes.size(), RID());
	Box3DShape3D *inst = shapes[p_index]->get_shape();
	ERR_FAIL_COND_V(!inst, RID());
	return inst->get_rid();
}

void Box3DCollisionObject3D::set_shape_disabled(int p_index, bool p_disabled) {
	ERR_FAIL_INDEX(p_index, (int)shapes.size());
	Box3DShapeInstance *shape = shapes[p_index];
	if (shape->get_disabled() == p_disabled) {
		return;
	}
	shape->set_disabled(p_disabled);
	build_shape(shape, true);
}

void Box3DCollisionObject3D::build_shape(Box3DShapeInstance *p_shape, bool p_shapes_changed) {
	if (!in_space()) {
		return;
	}

	ERR_FAIL_COND(space->is_locked());

	p_shape->build();

	if (p_shapes_changed) {
		shapes_changed();
	}
}

void Box3DCollisionObject3D::rebuild_all_shapes() {
	for (Box3DShapeInstance *shape : shapes) {
		build_shape(shape, false);
	}

	shapes_changed();
}

void Box3DCollisionObject3D::add_shape(Box3DShape3D *p_shape, const Transform3D &p_transform, bool p_disabled) {
	Box3DShapeInstance *instance = memnew(Box3DShapeInstance(this, p_shape, p_transform, p_disabled));
	shapes.push_back(instance);
	reindex_all_shapes();
	build_shape(instance, true);
}

void Box3DCollisionObject3D::set_shape(int p_index, Box3DShape3D *p_shape) {
	ERR_FAIL_INDEX(p_index, (int)shapes.size());
	Box3DShapeInstance *shape = shapes[p_index];
	shape->set_shape(p_shape);
	build_shape(shape, true);
}

void Box3DCollisionObject3D::shape_updated(Box3DShape3D *p_shape) {
	ERR_FAIL_NULL(p_shape);

	for (Box3DShapeInstance *shape : shapes) {
		if (shape->get_shape() == p_shape) {
			build_shape(shape, false);
		}
	}

	shapes_changed();
}

void Box3DCollisionObject3D::remove_shape(int p_index) {
	ERR_FAIL_INDEX(p_index, (int)shapes.size());

	Box3DShapeInstance *instance = shapes[p_index];
	shapes.remove_at(p_index);
	reindex_all_shapes();

	if (space) {
		space->on_shape_instance_removed(instance);
	}
	memdelete(instance);
	shapes_changed();
}

void Box3DCollisionObject3D::remove_shape(Box3DShape3D *p_shape) {
	ERR_FAIL_NULL(p_shape);

	LocalVector<Box3DShapeInstance *> removed;
	for (int i = 0; i < (int)shapes.size(); i++) {
		if (shapes[i]->get_shape() == p_shape) {
			removed.push_back(shapes[i]);
			shapes.remove_at(i);
			i--;
		}
	}

	if (removed.is_empty()) {
		return;
	}

	reindex_all_shapes();
	for (Box3DShapeInstance *instance : removed) {
		if (space) {
			space->on_shape_instance_removed(instance);
		}
		memdelete(instance);
	}
	shapes_changed();
}

void Box3DCollisionObject3D::clear_shapes() {
	if (shapes.is_empty()) {
		return;
	}

	LocalVector<Box3DShapeInstance *> removed;
	removed.reserve(shapes.size());
	for (Box3DShapeInstance *instance : shapes) {
		removed.push_back(instance);
	}
	shapes.clear();

	for (Box3DShapeInstance *instance : removed) {
		if (space) {
			space->on_shape_instance_removed(instance);
		}
		memdelete(instance);
	}
	shapes_changed();
}

void Box3DCollisionObject3D::reindex_all_shapes() {
	int index = 0;
	for (Box3DShapeInstance *shape : shapes) {
		shape->set_index(index);
		index++;
	}
}

void Box3DCollisionObject3D::set_shape_transform(int p_index, const Transform3D &p_transform) {
	ERR_FAIL_INDEX(p_index, (int)shapes.size());
	Box3DShapeInstance *shape = shapes[p_index];
	if (shape->get_transform() == p_transform) {
		return;
	}
	shape->set_transform(p_transform);
	build_shape(shape, true);
}

Transform3D Box3DCollisionObject3D::get_shape_transform(int p_index) const {
	ERR_FAIL_INDEX_V(p_index, (int)shapes.size(), Transform3D());
	return shapes[p_index]->get_transform();
}

bool Box3DCollisionObject3D::is_excluded_in_motion_test(const Box3DCollisionObject3D *p_other, const Box3DPhysicsServer3D *p_server) const {
	if (!p_other || p_other == this) {
		return true;
	}
	if (p_other->is_area()) {
		return true;
	}
	if (p_server) {
		if (p_server->body_test_motion_is_excluding_body(p_other->get_rid())) {
			return true;
		}
		if (p_other->get_instance_id().is_valid() && p_server->body_test_motion_is_excluding_object(p_other->get_instance_id())) {
			return true;
		}
	}
	const Box3DBody3D *self_body = as_body();
	const Box3DBody3D *other_body = p_other->as_body();
	if (self_body && other_body) {
		if (self_body->is_collision_exception(other_body->get_rid()) || other_body->is_collision_exception(self_body->get_rid())) {
			return true;
		}
	}
	return false;
}

static bool character_overlap_callback(b3ShapeId p_shape_id, void *p_context) {
	auto *ctx = static_cast<Box3DCollisionObject3D::CharacterCollideContext *>(p_context);

	b3BodyId other_body_id = b3Shape_GetBody(p_shape_id);
	Box3DCollisionObject3D *other_obj = static_cast<Box3DCollisionObject3D *>(b3Body_GetUserData(other_body_id));
	if (ctx->self->is_excluded_in_motion_test(other_obj, ctx->server)) {
		return true;
	}

	Box3DShapeInstance *this_shape = static_cast<Box3DShapeInstance *>(b3Shape_GetUserData(ctx->shape_id));
	Box3DShapeInstance *other_shape = static_cast<Box3DShapeInstance *>(b3Shape_GetUserData(p_shape_id));
	if (!this_shape || !other_shape) {
		return true;
	}

	ShapeCollideResult result = box3d_collide_shapes(
			ctx->shape,
			ctx->transform,
			Box3DShapePrimitive(p_shape_id),
			b3Body_GetTransform(other_body_id));

	if (result.point_count == 0) {
		return true;
	}

	ShapeCollidePoint deepest = result.get_deepest_point();
	ctx->results.push_back(CharacterCollideResult{
			deepest.point,
			result.normal,
			deepest.depth,
			ctx->shape_id,
			this_shape,
			p_shape_id,
			other_shape });

	return true;
}

int Box3DCollisionObject3D::character_collide(
		const Transform3D &p_from,
		float p_margin,
		LocalVector<CharacterCollideResult> &p_results,
		const Box3DPhysicsServer3D *p_server) const {
	ERR_FAIL_COND_V(!in_space(), 0);

	p_results.clear();

	b3QueryFilter filter = b3DefaultQueryFilter();
	filter.categoryBits = shape_def.filter.categoryBits;
	filter.maskBits = shape_def.filter.maskBits;

	b3WorldTransform world_xf = to_box3d_world(p_from);
	b3Transform rel_rot = { b3Vec3_zero, world_xf.q };

	BodyShapeRange range(body_id);
	for (b3ShapeId shape_id : range) {
		Box3DShapePrimitive shape(shape_id);
		if (!shape.is_convex()) {
			continue;
		}
		shape = shape.inflated(p_margin);

		Box3DProxyStorage storage;
		if (!shape.build_proxy(storage, rel_rot)) {
			continue;
		}
		b3ShapeProxy proxy = storage.proxy();

		CharacterCollideContext context{ this, p_server, shape_id, world_xf, shape, p_results };
		b3World_OverlapShape(space->get_world_id(), world_xf.p, &proxy, filter, character_overlap_callback, &context);
	}

	return (int)p_results.size();
}

static float character_cast_callback(
		b3ShapeId p_shape_id,
		b3Pos p_point,
		b3Vec3 p_normal,
		float p_fraction,
		uint64_t p_user_material_id,
		int p_triangle_index,
		int p_child_index,
		void *p_context) {
	(void)p_user_material_id;
	(void)p_triangle_index;
	(void)p_child_index;

	auto *ctx = static_cast<Box3DCollisionObject3D::CharacterCastContext *>(p_context);

	b3BodyId other_body_id = b3Shape_GetBody(p_shape_id);
	Box3DCollisionObject3D *other_obj = static_cast<Box3DCollisionObject3D *>(b3Body_GetUserData(other_body_id));
	if (ctx->self->is_excluded_in_motion_test(other_obj, ctx->server)) {
		return -1.0f;
	}

	Box3DShapeInstance *this_shape = static_cast<Box3DShapeInstance *>(b3Shape_GetUserData(ctx->shape_id));
	Box3DShapeInstance *other_shape = static_cast<Box3DShapeInstance *>(b3Shape_GetUserData(p_shape_id));
	if (!this_shape || !other_shape) {
		return -1.0f;
	}

	if (p_fraction >= ctx->result.unsafe_fraction) {
		return -1.0f;
	}

	Vector3 godot_point = to_godot_pos(p_point);
	Vector3 godot_normal = to_godot_normalized(p_normal);
	float depth = 0.0f;

	if (p_fraction <= 0.0f) {
		b3WorldTransform other_transform = b3Body_GetTransform(other_body_id);

		ShapeCollideResult current = box3d_collide_shapes(ctx->shape, ctx->transform, Box3DShapePrimitive(p_shape_id), other_transform);
		if (current.point_count == 0) {
			return -1.0f;
		}

		b3WorldTransform xfa = ctx->transform;
		xfa.p = b3OffsetPos(xfa.p, to_box3d(ctx->motion));

		ShapeCollideResult after_move = box3d_collide_shapes(ctx->shape, xfa, Box3DShapePrimitive(p_shape_id), other_transform);
		if (after_move.point_count == 0) {
			return -1.0f;
		}

		ShapeCollidePoint deepest = current.get_deepest_point();
		godot_point = deepest.point;
		godot_normal = current.normal;
		depth = deepest.depth;
	}

	// Ignore non-blocking hits (moving away from the surface normal).
	if (ctx->motion.length_squared() > 0.0f && ctx->motion.normalized().dot(godot_normal) >= -CMP_EPSILON) {
		return -1.0f;
	}

	ctx->result.hit = true;
	ctx->result.point = godot_point;
	ctx->result.normal = godot_normal;
	ctx->result.unsafe_fraction = p_fraction;
	ctx->result.depth = depth;
	ctx->result.shape_id = ctx->shape_id;
	ctx->result.shape = this_shape;
	ctx->result.other_shape_id = p_shape_id;
	ctx->result.other_shape = other_shape;

	return p_fraction;
}

struct SeparationRayCastContext {
	const Box3DCollisionObject3D *self = nullptr;
	const Box3DPhysicsServer3D *server = nullptr;
	Box3DShapeInstance *ray_shape = nullptr;
	bool slide_on_slope = false;
	Vector3 ray_dir = Vector3();
	float ray_length = 0.0f;
	bool hit = false;
	float best_fraction = 1.0f;
	Vector3 point = Vector3();
	Vector3 normal = Vector3();
	b3ShapeId other_shape_id = b3_nullShapeId;
	Box3DShapeInstance *other_shape = nullptr;
};

static float separation_ray_callback(
		b3ShapeId p_shape_id,
		b3Pos p_point,
		b3Vec3 p_normal,
		float p_fraction,
		uint64_t p_user_material_id,
		int p_triangle_index,
		int p_child_index,
		void *p_context) {
	(void)p_user_material_id;
	(void)p_triangle_index;
	(void)p_child_index;

	auto *ctx = static_cast<SeparationRayCastContext *>(p_context);
	b3BodyId other_body_id = b3Shape_GetBody(p_shape_id);
	Box3DCollisionObject3D *other_obj = static_cast<Box3DCollisionObject3D *>(b3Body_GetUserData(other_body_id));
	if (ctx->self->is_excluded_in_motion_test(other_obj, ctx->server)) {
		return -1.0f;
	}

	Box3DShapeInstance *other_shape = static_cast<Box3DShapeInstance *>(b3Shape_GetUserData(p_shape_id));
	if (!other_shape || p_fraction >= ctx->best_fraction) {
		return -1.0f;
	}

	ctx->hit = true;
	ctx->best_fraction = p_fraction;
	ctx->point = to_godot_pos(p_point);
	ctx->normal = ctx->slide_on_slope ? to_godot_normalized(p_normal) : -ctx->ray_dir;
	ctx->other_shape_id = p_shape_id;
	ctx->other_shape = other_shape;

	return p_fraction;
}

CharacterCastResult Box3DCollisionObject3D::character_cast(
		const Transform3D &p_from,
		float p_margin,
		const Vector3 &p_motion,
		bool p_collide_separation_ray,
		const Box3DPhysicsServer3D *p_server) const {
	ERR_FAIL_COND_V(!in_space(), {});

	b3QueryFilter filter = b3DefaultQueryFilter();
	filter.categoryBits = shape_def.filter.categoryBits;
	filter.maskBits = shape_def.filter.maskBits;

	CharacterCastResult result;
	float motion_len = p_motion.length();
	Vector3 motion = motion_len > CMP_EPSILON ? p_motion.normalized() * (motion_len + p_margin) : Vector3();

	b3WorldTransform world_xf = to_box3d_world(p_from);
	b3Transform rel_rot = { b3Vec3_zero, world_xf.q };

	if (!motion.is_zero_approx()) {
		BodyShapeRange range(body_id);
		for (b3ShapeId shape_id : range) {
			Box3DShapePrimitive shape(shape_id);
			if (!shape.is_convex()) {
				continue;
			}

			Box3DProxyStorage storage;
			if (!shape.build_proxy(storage, rel_rot)) {
				continue;
			}
			b3ShapeProxy proxy = storage.proxy();

			CharacterCastContext context{ this, p_server, shape_id, world_xf, shape, result, motion, p_margin };
			b3World_CastShape(space->get_world_id(), world_xf.p, &proxy, to_box3d(motion), filter, character_cast_callback, &context);
		}
	}

	// Separation ray shape support
	if (p_collide_separation_ray) {
		Transform3D dest_from = p_from;
		dest_from.origin += p_motion * result.unsafe_fraction;

		for (Box3DShapeInstance *shape_inst : shapes) {
			if (shape_inst->get_disabled() || !shape_inst->is_separation_ray()) {
				continue;
			}
			const Box3DSeparationRayShape3D *ray_shape = static_cast<const Box3DSeparationRayShape3D *>(shape_inst->get_shape());
			if (!ray_shape) {
				continue;
			}

			Transform3D ray_world_xf = dest_from * shape_inst->get_transform();
			Vector3 ray_dir = ray_world_xf.basis.get_column(2).normalized();
			float ray_len = ray_shape->get_length() * ray_world_xf.basis.get_column(2).length();

			SeparationRayCastContext ray_ctx;
			ray_ctx.self = this;
			ray_ctx.server = p_server;
			ray_ctx.ray_shape = shape_inst;
			ray_ctx.slide_on_slope = ray_shape->get_slide_on_slope();
			ray_ctx.ray_dir = ray_dir;
			ray_ctx.ray_length = ray_len;

			b3World_CastRay(space->get_world_id(), to_box3d_pos(ray_world_xf.origin), to_box3d(ray_dir * ray_len), filter, separation_ray_callback, &ray_ctx);
			if (ray_ctx.hit) {
				float penetration = ray_len * (1.0f - ray_ctx.best_fraction);
				if (!result.hit || penetration > result.depth) {
					result.hit = true;
					result.point = ray_ctx.point;
					result.normal = ray_ctx.normal;
					result.depth = penetration;
					result.shape = shape_inst;
					result.other_shape_id = ray_ctx.other_shape_id;
					result.other_shape = ray_ctx.other_shape;
				}
			}
		}
	}

	return result;
}
