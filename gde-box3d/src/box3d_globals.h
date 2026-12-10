#pragma once

#include "box3d/box3d.h"
#include "box3d/constants.h"
#include <godot_cpp/templates/local_vector.hpp>
#include <godot_cpp/templates/vector.hpp>
#include <godot_cpp/variant/utility_functions.hpp>
#include <memory>

using namespace godot;

/// Box3D bases all length units on meters. Set at application startup before creating worlds or defs.
void box3d_set_length_units_per_meter(float p_value);

/// Mask bit used by all bodies.
const uint64_t BODY_MASK_BIT = (1ULL << 63);

/// Mask bit used by all areas.
const uint64_t AREA_MASK_BIT = (1ULL << 62);

/// Mask bit used by all monitorable areas.
const uint64_t AREA_MONITORABLE_MASK_BIT = (1ULL << 61);

/// Mask bit used by shapes that are ray-pickable.
const uint64_t RAY_PICKABLE_MASK_BIT = (1ULL << 60);

/// Mask bit that lets an area and any body or area reach the pair filter (see box3d_pair_filter.h).
const uint64_t AREA_PAIR_MASK_BIT = (1ULL << 59);

_FORCE_INLINE_ Vector3 to_godot(const b3Vec3 p_vec) {
	return Vector3(p_vec.x, p_vec.y, p_vec.z);
}

_FORCE_INLINE_ Vector3 to_godot_normalized(const b3Vec3 p_vec) {
	return Vector3(p_vec.x, p_vec.y, p_vec.z).normalized();
}

_FORCE_INLINE_ b3Vec3 to_box3d(const Vector3 p_vec) {
	return b3Vec3{ (float)p_vec.x, (float)p_vec.y, (float)p_vec.z };
}

_FORCE_INLINE_ b3Vec3 to_box3d_normalized(const Vector3 p_vec) {
	return b3Normalize(b3Vec3{ (float)p_vec.x, (float)p_vec.y, (float)p_vec.z });
}

_FORCE_INLINE_ b3Pos to_box3d_pos(const Vector3 p_vec) {
#if defined(BOX3D_DOUBLE_PRECISION)
	return b3Pos{ (double)p_vec.x, (double)p_vec.y, (double)p_vec.z };
#else
	return b3Vec3{ (float)p_vec.x, (float)p_vec.y, (float)p_vec.z };
#endif
}

_FORCE_INLINE_ Vector3 to_godot_pos(const b3Pos p_pos) {
	return Vector3((real_t)p_pos.x, (real_t)p_pos.y, (real_t)p_pos.z);
}

_FORCE_INLINE_ Quaternion to_godot(const b3Quat p_quat) {
	return Quaternion(p_quat.v.x, p_quat.v.y, p_quat.v.z, p_quat.s);
}

_FORCE_INLINE_ b3Quat to_box3d(const Quaternion p_quat) {
	return b3NormalizeQuat(b3Quat{ { (float)p_quat.x, (float)p_quat.y, (float)p_quat.z }, (float)p_quat.w });
}

_FORCE_INLINE_ Basis to_godot(const b3Matrix3 p_mat) {
	return Basis(
			Vector3(p_mat.cx.x, p_mat.cy.x, p_mat.cz.x),
			Vector3(p_mat.cx.y, p_mat.cy.y, p_mat.cz.y),
			Vector3(p_mat.cx.z, p_mat.cy.z, p_mat.cz.z));
}

_FORCE_INLINE_ b3Matrix3 to_box3d(const Basis &p_basis) {
	return b3Matrix3{
		to_box3d(p_basis.get_column(0)),
		to_box3d(p_basis.get_column(1)),
		to_box3d(p_basis.get_column(2)),
	};
}

_FORCE_INLINE_ AABB to_godot(const b3AABB &p_aabb) {
	Vector3 lower = to_godot(p_aabb.lowerBound);
	Vector3 upper = to_godot(p_aabb.upperBound);
	return AABB(lower, upper - lower);
}

_FORCE_INLINE_ b3AABB to_box3d(const AABB &p_aabb) {
	return b3AABB{ to_box3d(p_aabb.position), to_box3d(p_aabb.position + p_aabb.size) };
}

_FORCE_INLINE_ float to_box3d(float p_value) {
	return p_value;
}

_FORCE_INLINE_ float to_godot(float p_value) {
	return p_value;
}

_FORCE_INLINE_ b3Transform to_box3d(const Transform3D &p_transform) {
	return b3Transform{ to_box3d(p_transform.origin), to_box3d(p_transform.basis.get_rotation_quaternion()) };
}

_FORCE_INLINE_ b3WorldTransform to_box3d_world(const Transform3D &p_transform) {
	return b3WorldTransform{ to_box3d_pos(p_transform.origin), to_box3d(p_transform.basis.get_rotation_quaternion()) };
}

_FORCE_INLINE_ Transform3D to_godot(const b3Transform &p_transform) {
	return Transform3D(Basis(to_godot(p_transform.q)), to_godot(p_transform.p));
}

_FORCE_INLINE_ Transform3D to_godot_world(const b3WorldTransform &p_transform) {
	return Transform3D(Basis(to_godot(p_transform.q)), to_godot_pos(p_transform.p));
}

/// Extract clean positive/signed scale from a Basis while preserving handedness.
_FORCE_INLINE_ Vector3 box3d_get_basis_scale(const Basis &p_basis) {
	return p_basis.get_scale();
}

/// Range for iterating body shapes.
class BodyShapeRange {
public:
	explicit BodyShapeRange(b3BodyId p_body_id) :
			body_id(p_body_id), shape_ids(nullptr) {
		shape_count = b3Body_GetShapeCount(body_id);
		if (shape_count == 0) {
			return;
		}
		shape_ids = new b3ShapeId[shape_count];
		b3Body_GetShapes(body_id, shape_ids, shape_count);
	}

	~BodyShapeRange() {
		delete[] shape_ids;
	}

	BodyShapeRange(const BodyShapeRange &) = delete;
	BodyShapeRange &operator=(const BodyShapeRange &) = delete;

	class Iterator {
	public:
		Iterator(b3ShapeId *p_ids, int p_index) :
				shape_ids(p_ids), index(p_index) {}

		b3ShapeId operator*() const {
			return shape_ids[index];
		}

		Iterator &operator++() {
			++index;
			return *this;
		}

		bool operator!=(const Iterator &p_other) const {
			return index != p_other.index;
		}

	private:
		b3ShapeId *shape_ids;
		int index;
	};

	Iterator begin() const {
		return Iterator(shape_ids, 0);
	}

	Iterator end() const {
		return Iterator(shape_ids, shape_count);
	}

private:
	b3BodyId body_id;
	b3ShapeId *shape_ids;
	int shape_count = 0;
};

/// Range for iterating body joints.
class BodyJointRange {
public:
	explicit BodyJointRange(b3BodyId p_body_id) :
			body_id(p_body_id), joint_ids(nullptr) {
		joint_count = b3Body_GetJointCount(body_id);
		if (joint_count == 0) {
			return;
		}
		joint_ids = new b3JointId[joint_count];
		b3Body_GetJoints(body_id, joint_ids, joint_count);
	}

	~BodyJointRange() {
		delete[] joint_ids;
	}

	BodyJointRange(const BodyJointRange &) = delete;
	BodyJointRange &operator=(const BodyJointRange &) = delete;

	class Iterator {
	public:
		Iterator(b3JointId *p_ids, int p_index) :
				joint_ids(p_ids), index(p_index) {}

		b3JointId operator*() const {
			return joint_ids[index];
		}

		Iterator &operator++() {
			++index;
			return *this;
		}

		bool operator!=(const Iterator &p_other) const {
			return index != p_other.index;
		}

	private:
		b3JointId *joint_ids;
		int index;
	};

	Iterator begin() const {
		return Iterator(joint_ids, 0);
	}

	Iterator end() const {
		return Iterator(joint_ids, joint_count);
	}

private:
	b3BodyId body_id;
	b3JointId *joint_ids;
	int joint_count = 0;
};

struct ShapeCollidePoint {
	Vector3 point = Vector3();
	/// Positive if penetrating
	float depth = 0.0f;
};

struct ShapeCollideResult {
	ShapeCollidePoint points[B3_MAX_MANIFOLD_POINTS];
	Vector3 normal = Vector3();
	int32_t point_count = 0;

	ShapeCollidePoint get_deepest_point() const {
		ERR_FAIL_COND_V(point_count == 0, {});
		int deepest = 0;
		for (int i = 1; i < point_count; i++) {
			if (points[i].depth > points[deepest].depth) {
				deepest = i;
			}
		}
		return points[deepest];
	}
};

/// Backing storage for a transformed b3ShapeProxy point cloud.
struct Box3DProxyStorage {
	b3Vec3 points[B3_MAX_SHAPE_CAST_POINTS];
	int count = 0;
	float radius = 0.0f;

	b3ShapeProxy proxy() const {
		return b3ShapeProxy{ points, count, radius };
	}
};

struct Box3DHullDeleter {
	void operator()(b3HullData *p_hull) const {
		if (p_hull) {
			b3DestroyHull(p_hull);
		}
	}
};

using SharedHullPtr = std::shared_ptr<b3HullData>;

_FORCE_INLINE_ SharedHullPtr box3d_make_shared_hull(b3HullData *p_hull) {
	return SharedHullPtr(p_hull, Box3DHullDeleter());
}

struct Box3DShapePrimitive {
	b3ShapeType type = b3ShapeType::b3_shapeTypeCount;

	b3Sphere sphere = {};
	b3Capsule capsule = {};
	b3BoxHull box_hull = {};
	bool uses_box_hull = false;
	SharedHullPtr owned_hull;
	const b3HullData *hull = nullptr;
	b3Mesh mesh = {};
	const b3HeightFieldData *height_field = nullptr;
	const b3CompoundData *compound = nullptr;
	float extra_radius = 0.0f;

	Box3DShapePrimitive() = default;

	Box3DShapePrimitive(const b3Sphere &p_shape) :
			type(b3_sphereShape), sphere(p_shape) {}

	Box3DShapePrimitive(const b3Capsule &p_shape) :
			type(b3_capsuleShape), capsule(p_shape) {}

	Box3DShapePrimitive(const b3BoxHull &p_box) :
			type(b3_hullShape), box_hull(p_box), uses_box_hull(true) {}

	Box3DShapePrimitive(const SharedHullPtr &p_hull) :
			type(b3_hullShape), owned_hull(p_hull), hull(p_hull.get()) {}

	Box3DShapePrimitive(const b3HullData *p_hull) :
			type(b3_hullShape), hull(p_hull) {}

	Box3DShapePrimitive(const b3Mesh &p_mesh) :
			type(b3_meshShape), mesh(p_mesh) {}

	Box3DShapePrimitive(const b3HeightFieldData *p_hf) :
			type(b3_heightShape), height_field(p_hf) {}

	Box3DShapePrimitive(const b3CompoundData *p_compound) :
			type(b3_compoundShape), compound(p_compound) {}

	Box3DShapePrimitive(const b3ShapeId &p_shape_id) {
		type = b3Shape_GetType(p_shape_id);
		switch (type) {
			case b3_sphereShape:
				sphere = b3Shape_GetSphere(p_shape_id);
				break;
			case b3_capsuleShape:
				capsule = b3Shape_GetCapsule(p_shape_id);
				break;
			case b3_hullShape:
				hull = b3Shape_GetHull(p_shape_id);
				break;
			case b3_meshShape:
				mesh = b3Shape_GetMesh(p_shape_id);
				break;
			case b3_heightShape:
				height_field = b3Shape_GetHeightField(p_shape_id);
				break;
			case b3_compoundShape:
				compound = b3Shape_GetCompound(p_shape_id);
				break;
			default:
				ERR_FAIL_MSG("Invalid Box3D shape type");
				break;
		}
	}

	const b3HullData *get_hull_ptr() const {
		if (uses_box_hull) {
			return &box_hull.base;
		}
		return hull;
	}

	bool is_convex() const {
		return type == b3_sphereShape || type == b3_capsuleShape || type == b3_hullShape;
	}

	bool build_proxy(Box3DProxyStorage &r_storage, const b3Transform &p_transform = b3Transform_identity, float p_extra_radius = 0.0f) const;

	b3AABB compute_aabb(const b3Transform &p_transform = b3Transform_identity) const;

	Box3DShapePrimitive inflated(float p_radius) const;
};

float box3d_compute_safe_fraction(float p_unsafe_fraction, float p_total_distance, float p_amount = -1);

ShapeCollideResult box3d_collide_shapes(
		const Box3DShapePrimitive &p_shape_a,
		const b3WorldTransform &p_xfa,
		const Box3DShapePrimitive &p_shape_b,
		const b3WorldTransform &p_xfb,
		bool p_swapped = false);

/// Symmetric 3x3 eigendecomposition (Jacobi method) for inertia tensors.
void box3d_diagonalize_inertia(const b3Matrix3 &p_inertia, Basis &r_principal_axes, Vector3 &r_diagonal);
