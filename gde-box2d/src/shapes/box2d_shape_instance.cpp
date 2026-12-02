#include "box2d_shape_instance.h"
#include "../bodies/box2d_collision_object_2d.h"

Box2DShapeInstance::Box2DShapeInstance(
		Box2DCollisionObject2D *p_object,
		Box2DShape2D *p_shape,
		const Transform2D &p_transform,
		bool p_disabled) :
		object(p_object),
		shape(p_shape),
		transform(p_transform),
		disabled(p_disabled) {
	ERR_FAIL_NULL(shape);
	shape->add_object_reference(object);
	shape_type = shape->get_type();
}

Box2DShapeInstance::~Box2DShapeInstance() {
	_release();
}

Box2DShapeInstance::Box2DShapeInstance(Box2DShapeInstance &&p_other) noexcept {
	*this = std::move(p_other);
}

Box2DShapeInstance &Box2DShapeInstance::operator=(Box2DShapeInstance &&p_other) noexcept {
	if (this != &p_other) {
		_release();
		object = p_other.object;
		shape = p_other.shape;
		shape_type = p_other.shape_type;
		shape_ids = std::move(p_other.shape_ids);
		index = p_other.index;
		transform = p_other.transform;
		disabled = p_other.disabled;
		one_way_collision = p_other.one_way_collision;
		one_way_collision_margin = p_other.one_way_collision_margin;
		p_other.object = nullptr;
		p_other.shape = nullptr;
	}
	return *this;
}

void Box2DShapeInstance::_release() {
	if (shape && object) {
		shape->remove_from_body(this);
		shape->remove_object_reference(object);
	}
	object = nullptr;
	shape = nullptr;
}

void Box2DShapeInstance::set_shape(Box2DShape2D *p_shape) {
	// The new shape has to know about this instance, for the day it is freed while still in use.
	if (object && shape != p_shape) {
		if (shape) {
			shape->remove_object_reference(object);
		}
		p_shape->add_object_reference(object);
	}
	shape = p_shape;
	shape_type = shape->get_type();
}

void Box2DShapeInstance::build() {
	ERR_FAIL_COND(!shape);
	ERR_FAIL_COND(!object);

	shape->remove_from_body(this);

	if (disabled) {
		return;
	}

	shape->add_to_body(this);
}

Transform2D Box2DShapeInstance::get_global_transform() const {
	Transform2D parent_transform = object->get_transform();
	return get_global_transform_with_parent_transform(parent_transform);
}

Transform2D Box2DShapeInstance::get_global_transform_with_parent_transform(const Transform2D &p_parent_transform) const {
	Transform2D parent_scale_and_skew = Transform2D(0.0, p_parent_transform.get_scale(), p_parent_transform.get_skew(), Vector2());
	return parent_scale_and_skew * transform;
}

b2ShapeDef Box2DShapeInstance::get_shape_def() {
	b2ShapeDef shape_def = object->get_shape_def();
	shape_def.userData = this;
	return shape_def;
}

Vector2 Box2DShapeInstance::get_one_way_normal() const {
	return -(get_transform() * get_collision_object()->get_transform()).columns[1].normalized();
}

bool Box2DShapeInstance::should_filter_one_way_collision(const Vector2 &p_motion, const Vector2 &p_normal, float p_depth) const {
	ERR_FAIL_COND_V(!shape, false);
	ERR_FAIL_COND_V(!object, false);

	if (!has_one_way_collision()) {
		return false;
	}

	Vector2 one_way_normal = get_one_way_normal();
	float max_allowed_depth = p_motion.length() * Math::max(p_motion.normalized().dot(one_way_normal), real_t(0.0f)) + get_one_way_collision_margin();
	if (p_normal.dot(one_way_normal) <= 0.0f || p_depth > max_allowed_depth) {
		return true;
	}

	return false;
}

/// Filters on normal alignment alone, for the simulation paths. Time of impact carries no depth.
/// The discrete manifold does, but the depth escape is deliberately left off there because the
/// one-way margin has never applied during simulation and wiring it up would change behavior.
bool Box2DShapeInstance::should_filter_one_way_collision(const Vector2 &p_normal) const {
	ERR_FAIL_COND_V(!shape, false);
	ERR_FAIL_COND_V(!object, false);

	if (!has_one_way_collision()) {
		return false;
	}

	return p_normal.dot(get_one_way_normal()) <= 0.0f;
}