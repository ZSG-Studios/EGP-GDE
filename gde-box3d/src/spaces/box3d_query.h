#pragma once

#include "../box3d_globals.h"
#include <godot_cpp/templates/local_vector.hpp>
#include <godot_cpp/variant/typed_array.hpp>

using namespace godot;

class Box3DShapeInstance;
class Box3DCollisionObject3D;
class Box3DDirectSpaceState3D;

class QueryFilter {
public:
	virtual ~QueryFilter() = default;
	b3QueryFilter box3d_filter = b3DefaultQueryFilter();
	bool pick_ray = false;

	virtual bool is_excluded(const Box3DCollisionObject3D *p_object) const { return false; }
};

class BodyQueryFilter final : public QueryFilter {
public:
	explicit BodyQueryFilter(b3BodyId p_body_id) :
			body_id(p_body_id) {}

	bool is_excluded(const Box3DCollisionObject3D *p_object) const override;

	b3BodyId body_id = b3_nullBodyId;
};

class SpaceStateQueryFilter final : public QueryFilter {
public:
	explicit SpaceStateQueryFilter(const Box3DDirectSpaceState3D *p_space_state, b3QueryFilter p_filter, bool p_pick_ray = false) {
		space_state = p_space_state;
		box3d_filter = p_filter;
		pick_ray = p_pick_ray;
	}

	bool is_excluded(const Box3DCollisionObject3D *p_object) const override;

	const Box3DDirectSpaceState3D *space_state = nullptr;
};

class ArrayQueryFilter final : public QueryFilter {
public:
	TypedArray<RID> exclude;

	explicit ArrayQueryFilter(const TypedArray<RID> &p_exclude, b3QueryFilter p_filter) {
		box3d_filter = p_filter;
		exclude = p_exclude;
	}

	bool is_excluded(const Box3DCollisionObject3D *p_object) const override;
};

struct OverlapQuery {
	b3WorldId world = b3_nullWorldId;
	const QueryFilter *filter = nullptr;
	int max_results = 0;
	float margin = 0.0f;
};

struct CastQuery {
	b3WorldId world = b3_nullWorldId;
	const QueryFilter *filter = nullptr;
	Vector3 translation = Vector3();
	int max_results = 0;
	bool find_nearest = false;
	bool ignore_initial_overlaps = false;
	float margin = 0.0f;
};

/// Overlap query result
struct ShapeOverlap {
	Box3DCollisionObject3D *object = nullptr;
	Box3DShapeInstance *shape = nullptr;
	b3ShapeId shape_id = b3_nullShapeId;
	Box3DShapePrimitive source_shape = {};

	bool operator==(const ShapeOverlap &p_other) const {
		return B3_ID_EQUALS(p_other.shape_id, shape_id);
	}
};

struct CharacterCollideResult {
	Vector3 point = Vector3();
	Vector3 normal = Vector3();
	float depth = 0.0f;
	b3ShapeId shape_id = b3_nullShapeId;
	Box3DShapeInstance *shape = nullptr;
	b3ShapeId other_shape_id = b3_nullShapeId;
	Box3DShapeInstance *other_shape = nullptr;

	bool operator<(const CharacterCollideResult &p_other) const {
		return depth > p_other.depth;
	}
};

struct CharacterCastResult {
	bool hit = false;
	Vector3 point = Vector3();
	Vector3 normal = Vector3();
	float unsafe_fraction = 1.0f;
	float depth = 0.0f;
	b3ShapeId shape_id = b3_nullShapeId;
	Box3DShapeInstance *shape = nullptr;
	b3ShapeId other_shape_id = b3_nullShapeId;
	Box3DShapeInstance *other_shape = nullptr;
};

/// Cast query result
struct CastHit {
	Box3DCollisionObject3D *object = nullptr;
	Box3DShapeInstance *shape = nullptr;
	b3ShapeId shape_id = b3_nullShapeId;
	Vector3 point = Vector3();
	Vector3 normal = Vector3();
	float fraction = 1.0f;
	int triangle_index = -1;
	uint64_t user_material_id = 0;

	bool operator<(const CastHit &p_other) const {
		return fraction < p_other.fraction;
	}

	bool operator==(const CastHit &p_other) const {
		return B3_ID_EQUALS(p_other.shape_id, shape_id);
	}
};

struct CastQueryCollector {
	int max_results = 0;
	int count = 0;
	bool find_nearest = false;
	bool ignore_initial_overlaps = false;
	const QueryFilter *filter = nullptr;
	LocalVector<CastHit> &results;
	/// The shape being cast, in world coordinates. Needed to recover a manifold from an initial
	/// overlap, which Box3D reports with a zero normal.
	Box3DShapePrimitive shape = {};

	explicit CastQueryCollector(const CastQuery &p_query, LocalVector<CastHit> &p_results, const Box3DShapePrimitive &p_shape) :
			max_results(p_query.max_results),
			find_nearest(p_query.find_nearest),
			ignore_initial_overlaps(p_query.ignore_initial_overlaps),
			filter(p_query.filter),
			results(p_results),
			shape(p_shape) {}

	/// Ray casts have no shape to build a manifold from, so they always drop initial overlaps.
	/// Godot reports a ray starting inside a shape through hit_from_inside instead.
	explicit CastQueryCollector(int p_max_results, const QueryFilter *p_filter, bool p_find_nearest, LocalVector<CastHit> &p_results) :
			max_results(p_max_results),
			find_nearest(p_find_nearest),
			ignore_initial_overlaps(true),
			filter(p_filter),
			results(p_results) {}
};

struct OverlapQueryCollector {
	int max_results = 0;
	int count = 0;
	const QueryFilter *filter = nullptr;
	LocalVector<ShapeOverlap> &results;
	Box3DShapePrimitive shape = {};

	explicit OverlapQueryCollector(const OverlapQuery &p_query, LocalVector<ShapeOverlap> &p_results, const Box3DShapePrimitive &p_shape) :
			max_results(p_query.max_results),
			filter(p_query.filter),
			results(p_results),
			shape(p_shape) {}

	explicit OverlapQueryCollector(int p_max_results, const QueryFilter *p_filter, LocalVector<ShapeOverlap> &p_results) :
			max_results(p_max_results),
			filter(p_filter),
			results(p_results) {}
};

bool overlap_callback(b3ShapeId p_shape_id, void *p_context);

float cast_callback(
		b3ShapeId p_shape_id,
		b3Pos p_point,
		b3Vec3 p_normal,
		float p_fraction,
		uint64_t p_user_material_id,
		int p_triangle_index,
		int p_child_index,
		void *p_context);

int find_nearest_cast_hit(LocalVector<CastHit> &p_results);

int box3d_cast_shape(const Box3DShapePrimitive &p_shape, const CastQuery &p_query, LocalVector<CastHit> &p_results);

int box3d_overlap_shape(const Box3DShapePrimitive &p_shape, const OverlapQuery &p_query, LocalVector<ShapeOverlap> &p_results);
