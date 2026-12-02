#pragma once

#include "../box3d_globals.h"
#include "../box3d_project_settings.h"
#include "../shapes/box3d_shape_3d.h"
#include "../shapes/box3d_shape_instance.h"
#include "../spaces/box3d_query.h"
#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/templates/local_vector.hpp>

class Box3DSpace3D;
class Box3DArea3D;
class Box3DBody3D;
class Box3DPhysicsServer3D;

class Box3DCollisionObject3D {
public:
	enum Type {
		RIGIDBODY,
		AREA,
	};

	explicit Box3DCollisionObject3D(Type p_type);
	virtual ~Box3DCollisionObject3D();

	Type get_type() const { return type; }

	bool is_area() const { return type == Type::AREA; }
	bool is_body() const { return type == Type::RIGIDBODY; }

	Box3DArea3D *as_area() { return is_area() ? reinterpret_cast<Box3DArea3D *>(this) : nullptr; }
	Box3DBody3D *as_body() { return is_body() ? reinterpret_cast<Box3DBody3D *>(this) : nullptr; }

	const Box3DArea3D *as_area() const { return is_area() ? reinterpret_cast<const Box3DArea3D *>(this) : nullptr; }
	const Box3DBody3D *as_body() const { return is_body() ? reinterpret_cast<const Box3DBody3D *>(this) : nullptr; }

	void free();

	RID get_rid() const { return rid; }
	void set_rid(const RID &p_rid) { rid = p_rid; }

	void set_space(Box3DSpace3D *p_space);
	Box3DSpace3D *get_space() const { return space; }
	_FORCE_INLINE_ bool in_space() const { return space != nullptr; }

	void set_mode(PhysicsServer3D::BodyMode p_mode);
	PhysicsServer3D::BodyMode get_mode() const { return mode; }
	bool is_dynamic() const { return mode > PhysicsServer3D::BODY_MODE_KINEMATIC; }
	bool is_static() const { return mode == PhysicsServer3D::BODY_MODE_STATIC; }

	void set_collision_layer(uint32_t p_layer);
	uint32_t get_collision_layer() const { return (uint32_t)shape_def.filter.categoryBits; }
	void set_collision_mask(uint32_t p_mask);
	uint32_t get_collision_mask() const { return (uint32_t)shape_def.filter.maskBits; }

	void set_ray_pickable(bool p_pickable) { ray_pickable = p_pickable; }
	bool is_ray_pickable() const { return ray_pickable; }

	void set_transform(const Transform3D &p_transform, bool p_move_kinematic = false);
	Transform3D get_transform() const { return current_transform; }

	b3BodyId get_body_id() const { return body_id; }
	b3ShapeDef get_shape_def() const { return shape_def; }

	void add_shape(Box3DShape3D *p_shape, const Transform3D &p_transform, bool p_disabled);
	void set_shape(int p_index, Box3DShape3D *p_shape);
	void shape_updated(Box3DShape3D *p_shape);
	void remove_shape(int p_index);
	void remove_shape(Box3DShape3D *p_shape);
	void clear_shapes();
	void reindex_all_shapes();

	int32_t get_shape_count() const { return (int32_t)shapes.size(); }
	const LocalVector<Box3DShapeInstance *> &get_shapes() const { return shapes; }
	void set_shape_transform(int p_index, const Transform3D &p_transform);
	Transform3D get_shape_transform(int p_index) const;
	RID get_shape_rid(int p_index) const;
	void set_shape_disabled(int p_index, bool p_disabled);

	void set_instance_id(const ObjectID &p_instance_id) { instance_id = p_instance_id; }
	ObjectID get_instance_id() const { return instance_id; }

	void set_user_data(const Variant &p_data) { user_data = p_data; }
	Variant get_user_data() const { return user_data; }

	virtual void shapes_changed() {}

	struct CharacterCollideContext {
		const Box3DCollisionObject3D *self = nullptr;
		const Box3DPhysicsServer3D *server = nullptr;
		b3ShapeId shape_id = b3_nullShapeId;
		b3WorldTransform transform = b3WorldTransform_identity;
		Box3DShapePrimitive shape;
		LocalVector<CharacterCollideResult> &results;
	};

	struct CharacterCastContext {
		const Box3DCollisionObject3D *self = nullptr;
		const Box3DPhysicsServer3D *server = nullptr;
		b3ShapeId shape_id = b3_nullShapeId;
		b3WorldTransform transform = b3WorldTransform_identity;
		Box3DShapePrimitive shape;
		CharacterCastResult &result;
		Vector3 motion;
		float margin = 0.0f;
	};

	int character_collide(
			const Transform3D &p_from,
			float p_margin,
			LocalVector<CharacterCollideResult> &p_results,
			const Box3DPhysicsServer3D *p_server = nullptr) const;

	CharacterCastResult character_cast(
			const Transform3D &p_from,
			float p_margin,
			const Vector3 &p_motion,
			bool p_collide_separation_ray = false,
			const Box3DPhysicsServer3D *p_server = nullptr) const;

	bool is_excluded_in_motion_test(const Box3DCollisionObject3D *p_other, const Box3DPhysicsServer3D *p_server) const;

protected:
	void build_shape(Box3DShapeInstance *p_shape, bool p_shapes_changed = true);
	void rebuild_all_shapes();

	virtual uint64_t modify_mask_bits(uint32_t p_mask) { return p_mask; }
	virtual uint64_t modify_layer_bits(uint32_t p_layer) { return p_layer; }

	virtual void on_added_to_space() {}
	virtual void on_remove_from_space() {}

	Type type = Type::RIGIDBODY;
	Variant user_data = Variant();
	bool is_animatable_body = false;
	bool ray_pickable = true;

	Box3DSpace3D *space = nullptr;
	RID rid;
	ObjectID instance_id;
	Transform3D current_transform;
	LocalVector<Box3DShapeInstance *> shapes;
	PhysicsServer3D::BodyMode mode = PhysicsServer3D::BODY_MODE_STATIC;

	b3BodyDef body_def = b3DefaultBodyDef();
	b3ShapeDef shape_def = b3DefaultShapeDef();
	b3BodyId body_id = b3_nullBodyId;

	bool _is_freed = false;
};
