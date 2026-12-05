#pragma once

#include "../box3d_globals.h"

#include <godot_cpp/classes/physics_direct_space_state3d_extension.hpp>
#include <godot_cpp/classes/physics_shape_query_parameters3d.hpp>
#include <godot_cpp/templates/local_vector.hpp>

using namespace godot;

class Box3DSpace3D;
struct CastHit;
struct ShapeOverlap;

class Box3DDirectSpaceState3D : public PhysicsDirectSpaceState3DExtension {
	GDCLASS(Box3DDirectSpaceState3D, PhysicsDirectSpaceState3DExtension);

public:
	Box3DDirectSpaceState3D() = default;
	explicit Box3DDirectSpaceState3D(Box3DSpace3D *p_space) :
			space(p_space) {}

	bool _intersect_ray(
			const Vector3 &p_from,
			const Vector3 &p_to,
			uint32_t p_collision_mask,
			bool p_collide_with_bodies,
			bool p_collide_with_areas,
			bool p_hit_from_inside,
			bool p_hit_back_faces,
			bool p_pick_ray,
			PhysicsServer3DExtensionRayResult *p_result) override;

	int32_t _intersect_point(
			const Vector3 &p_position,
			uint32_t p_collision_mask,
			bool p_collide_with_bodies,
			bool p_collide_with_areas,
			PhysicsServer3DExtensionShapeResult *p_results,
			int32_t p_max_results) override;

	int32_t _intersect_shape(
			const RID &p_shape_rid,
			const Transform3D &p_transform,
			const Vector3 &p_motion,
			float p_margin,
			uint32_t p_collision_mask,
			bool p_collide_with_bodies,
			bool p_collide_with_areas,
			PhysicsServer3DExtensionShapeResult *p_results,
			int32_t p_max_results) override;

	bool _cast_motion(
			const RID &p_shape_rid,
			const Transform3D &p_transform,
			const Vector3 &p_motion,
			float p_margin,
			uint32_t p_collision_mask,
			bool p_collide_with_bodies,
			bool p_collide_with_areas,
			float *p_closest_safe,
			float *p_closest_unsafe,
			PhysicsServer3DExtensionShapeRestInfo *p_info) override;

	bool _collide_shape(
			const RID &p_shape_rid,
			const Transform3D &p_transform,
			const Vector3 &p_motion,
			float p_margin,
			uint32_t p_collision_mask,
			bool p_collide_with_bodies,
			bool p_collide_with_areas,
			void *p_results,
			int32_t p_max_results,
			int32_t *p_result_count) override;

	bool _rest_info(
			const RID &p_shape_rid,
			const Transform3D &p_transform,
			const Vector3 &p_motion,
			float p_margin,
			uint32_t p_collision_mask,
			bool p_collide_with_bodies,
			bool p_collide_with_areas,
			PhysicsServer3DExtensionShapeRestInfo *p_rest_info) override;

	Vector3 _get_closest_point_to_object_volume(const RID &p_object, const Vector3 &p_point) const override;

	// Additional Box3D direct space query APIs
	Dictionary cast_shape(const Ref<PhysicsShapeQueryParameters3D> &p_parameters);
	TypedArray<Dictionary> cast_shape_all(const Ref<PhysicsShapeQueryParameters3D> &p_parameters, int32_t p_max_results = 32);

	// Box3D native character mover APIs (b3World_CastMover, b3World_CollideMover, b3SolvePlanes, b3ClipVector)
	float cast_mover(
			const Vector3 &p_origin,
			const Vector3 &p_center1,
			const Vector3 &p_center2,
			float p_radius,
			const Vector3 &p_translation,
			uint32_t p_collision_mask = UINT32_MAX,
			const TypedArray<RID> &p_exclude = TypedArray<RID>());

	TypedArray<Dictionary> collide_mover(
			const Vector3 &p_origin,
			const Vector3 &p_center1,
			const Vector3 &p_center2,
			float p_radius,
			uint32_t p_collision_mask = UINT32_MAX,
			const TypedArray<RID> &p_exclude = TypedArray<RID>(),
			int32_t p_max_planes = 16);

	Dictionary solve_mover_planes(const Vector3 &p_target_delta, const TypedArray<Dictionary> &p_planes) const;

	/// Hands the engine side pointer straight back to Godot without minting a godot-cpp binding.
	static Object *get_collider(uint64_t p_object_id) {
		return reinterpret_cast<Object *>(gdextension_interface::object_get_instance_from_id(p_object_id));
	}

	static Variant get_collider_variant(uint64_t p_object_id) {
		static GDExtensionVariantFromTypeConstructorFunc from_object =
				gdextension_interface::get_variant_from_type_constructor(GDEXTENSION_VARIANT_TYPE_OBJECT);
		GodotObject *object = gdextension_interface::object_get_instance_from_id(p_object_id);
		Variant result;
		from_object(result._native_ptr(), &object);
		return result;
	}

	b3QueryFilter make_filter(uint64_t p_collision_mask, bool p_collide_bodies, bool p_collide_areas) const;

private:
	static void _bind_methods();

	Box3DSpace3D *space = nullptr;
};
