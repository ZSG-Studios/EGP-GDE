#pragma once

#include "box2d_native_core.h"

#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_byte_array.hpp>
#include <godot_cpp/variant/packed_float32_array.hpp>
#include <godot_cpp/variant/packed_int32_array.hpp>
#include <godot_cpp/variant/packed_int64_array.hpp>
#include <godot_cpp/variant/packed_vector2_array.hpp>
#include <godot_cpp/variant/rect2.hpp>
#include <godot_cpp/variant/string.hpp>
#include <godot_cpp/variant/transform2d.hpp>
#include <godot_cpp/variant/typed_array.hpp>
#include <godot_cpp/variant/vector2.hpp>

#include <cfloat>
#include <cstring>
#include <string>
#include <vector>

namespace box2d_native {

using namespace godot;

// --- Basic math conversions ---

inline b2Vec2 to_b2_vec2(const Vector2 &v) {
	return b2Vec2{ static_cast<float>(v.x), static_cast<float>(v.y) };
}

inline Vector2 from_b2_vec2(const b2Vec2 &v) {
	return Vector2(v.x, v.y);
}

inline b2Pos to_b2_pos(const Vector2 &v) {
#if defined(BOX2D_DOUBLE_PRECISION)
	return b2Pos{ static_cast<double>(v.x), static_cast<double>(v.y) };
#else
	return b2Pos{ static_cast<float>(v.x), static_cast<float>(v.y) };
#endif
}

inline Vector2 from_b2_pos(const b2Pos &p) {
	return Vector2(static_cast<real_t>(p.x), static_cast<real_t>(p.y));
}

inline b2Rot to_b2_rot(float radians) {
	return b2MakeRot(radians);
}

inline float from_b2_rot(const b2Rot &q) {
	return b2Rot_GetAngle(q);
}

inline b2Transform to_b2_transform(const Transform2D &xf) {
	return b2Transform{ to_b2_vec2(xf.get_origin()), b2MakeRot(static_cast<float>(xf.get_rotation())) };
}

inline Transform2D from_b2_transform(const b2Transform &xf) {
	return Transform2D(b2Rot_GetAngle(xf.q), from_b2_vec2(xf.p));
}

inline b2WorldTransform to_b2_world_transform(const Transform2D &xf) {
	return b2WorldTransform{ to_b2_pos(xf.get_origin()), b2MakeRot(static_cast<float>(xf.get_rotation())) };
}

inline Transform2D from_b2_world_transform(const b2WorldTransform &xf) {
	return Transform2D(b2Rot_GetAngle(xf.q), from_b2_pos(xf.p));
}

inline b2AABB to_b2_aabb(const Rect2 &r) {
	b2AABB aabb;
	aabb.lowerBound = to_b2_vec2(r.position);
	aabb.upperBound = to_b2_vec2(r.position + r.size);
	return aabb;
}

inline Rect2 from_b2_aabb(const b2AABB &aabb) {
	return Rect2(
			aabb.lowerBound.x,
			aabb.lowerBound.y,
			aabb.upperBound.x - aabb.lowerBound.x,
			aabb.upperBound.y - aabb.lowerBound.y);
}

// --- ContactId <-> PackedInt32Array (3 elements: index1, world0, generation) ---

inline PackedInt32Array pack_contact_id(b2ContactId id) {
	uint32_t vals[3];
	b2StoreContactId(id, vals);
	PackedInt32Array arr;
	arr.resize(3);
	arr.set(0, static_cast<int32_t>(vals[0]));
	arr.set(1, static_cast<int32_t>(vals[1]));
	arr.set(2, static_cast<int32_t>(vals[2]));
	return arr;
}

inline b2ContactId unpack_contact_id(const PackedInt32Array &arr) {
	if (arr.size() != 3) {
		return b2_nullContactId;
	}
	uint32_t vals[3] = {
		static_cast<uint32_t>(arr[0]),
		static_cast<uint32_t>(arr[1]),
		static_cast<uint32_t>(arr[2])
	};
	return b2LoadContactId(vals);
}

// --- Dictionary field helpers ---

inline float dict_float(const Dictionary &d, const char *key, float fallback) {
	if (d.has(key)) {
		return static_cast<float>(d[key]);
	}
	return fallback;
}

inline int dict_int(const Dictionary &d, const char *key, int fallback) {
	if (d.has(key)) {
		return static_cast<int>(d[key]);
	}
	return fallback;
}

inline int64_t dict_int64(const Dictionary &d, const char *key, int64_t fallback) {
	if (d.has(key)) {
		return static_cast<int64_t>(d[key]);
	}
	return fallback;
}

inline uint64_t dict_uint64(const Dictionary &d, const char *key, uint64_t fallback) {
	if (d.has(key)) {
		return static_cast<uint64_t>(static_cast<int64_t>(d[key]));
	}
	return fallback;
}

inline uint32_t dict_uint32(const Dictionary &d, const char *key, uint32_t fallback) {
	if (d.has(key)) {
		return static_cast<uint32_t>(static_cast<int64_t>(d[key]));
	}
	return fallback;
}

inline bool dict_bool(const Dictionary &d, const char *key, bool fallback) {
	if (d.has(key)) {
		return static_cast<bool>(d[key]);
	}
	return fallback;
}

inline Vector2 dict_vec2(const Dictionary &d, const char *key, const Vector2 &fallback) {
	if (d.has(key)) {
		return static_cast<Vector2>(d[key]);
	}
	return fallback;
}

inline Transform2D dict_xform(const Dictionary &d, const char *key, const Transform2D &fallback) {
	if (d.has(key)) {
		return static_cast<Transform2D>(d[key]);
	}
	return fallback;
}

// --- Struct converters ---

inline Dictionary filter_to_dict(const b2Filter &f) {
	Dictionary d;
	d["category_bits"] = static_cast<int64_t>(f.categoryBits);
	d["mask_bits"] = static_cast<int64_t>(f.maskBits);
	d["group_index"] = f.groupIndex;
	return d;
}

inline b2Filter dict_to_filter(const Dictionary &d) {
	b2Filter f = b2DefaultFilter();
	f.categoryBits = dict_uint64(d, "category_bits", f.categoryBits);
	f.maskBits = dict_uint64(d, "mask_bits", f.maskBits);
	f.groupIndex = dict_int(d, "group_index", f.groupIndex);
	return f;
}

inline Dictionary query_filter_to_dict(const b2QueryFilter &f) {
	Dictionary d;
	d["category_bits"] = static_cast<int64_t>(f.categoryBits);
	d["mask_bits"] = static_cast<int64_t>(f.maskBits);
	return d;
}

inline b2QueryFilter dict_to_query_filter(const Dictionary &d) {
	b2QueryFilter f = b2DefaultQueryFilter();
	f.categoryBits = dict_uint64(d, "category_bits", f.categoryBits);
	f.maskBits = dict_uint64(d, "mask_bits", f.maskBits);
	return f;
}

inline Dictionary surface_material_to_dict(const b2SurfaceMaterial &m) {
	Dictionary d;
	d["friction"] = m.friction;
	d["restitution"] = m.restitution;
	d["rolling_resistance"] = m.rollingResistance;
	d["tangent_speed"] = m.tangentSpeed;
	d["user_material_id"] = static_cast<int64_t>(m.userMaterialId);
	d["custom_color"] = static_cast<int64_t>(m.customColor);
	return d;
}

inline b2SurfaceMaterial dict_to_surface_material(const Dictionary &d) {
	b2SurfaceMaterial m = b2DefaultSurfaceMaterial();
	m.friction = dict_float(d, "friction", m.friction);
	m.restitution = dict_float(d, "restitution", m.restitution);
	m.rollingResistance = dict_float(d, "rolling_resistance", m.rollingResistance);
	m.tangentSpeed = dict_float(d, "tangent_speed", m.tangentSpeed);
	m.userMaterialId = dict_uint64(d, "user_material_id", m.userMaterialId);
	m.customColor = dict_uint32(d, "custom_color", m.customColor);
	return m;
}

inline Dictionary mass_data_to_dict(const b2MassData &md) {
	Dictionary d;
	d["mass"] = md.mass;
	d["center"] = from_b2_vec2(md.center);
	d["rotational_inertia"] = md.rotationalInertia;
	return d;
}

inline b2MassData dict_to_mass_data(const Dictionary &d) {
	b2MassData md{};
	md.mass = dict_float(d, "mass", 0.0f);
	md.center = to_b2_vec2(dict_vec2(d, "center", Vector2()));
	md.rotationalInertia = dict_float(d, "rotational_inertia", 0.0f);
	return md;
}

inline Dictionary circle_to_dict(const b2Circle &c) {
	Dictionary d;
	d["center"] = from_b2_vec2(c.center);
	d["radius"] = c.radius;
	return d;
}

inline b2Circle dict_to_circle(const Dictionary &d) {
	b2Circle c{};
	c.center = to_b2_vec2(dict_vec2(d, "center", Vector2()));
	c.radius = dict_float(d, "radius", 0.5f);
	return c;
}

inline Dictionary capsule_to_dict(const b2Capsule &c) {
	Dictionary d;
	d["center1"] = from_b2_vec2(c.center1);
	d["center2"] = from_b2_vec2(c.center2);
	d["radius"] = c.radius;
	return d;
}

inline b2Capsule dict_to_capsule(const Dictionary &d) {
	b2Capsule c{};
	c.center1 = to_b2_vec2(dict_vec2(d, "center1", Vector2()));
	c.center2 = to_b2_vec2(dict_vec2(d, "center2", Vector2(0.0f, 1.0f)));
	c.radius = dict_float(d, "radius", 0.5f);
	return c;
}

inline Dictionary segment_to_dict(const b2Segment &s) {
	Dictionary d;
	d["point1"] = from_b2_vec2(s.point1);
	d["point2"] = from_b2_vec2(s.point2);
	return d;
}

inline b2Segment dict_to_segment(const Dictionary &d) {
	b2Segment s{};
	s.point1 = to_b2_vec2(dict_vec2(d, "point1", Vector2()));
	s.point2 = to_b2_vec2(dict_vec2(d, "point2", Vector2(1.0f, 0.0f)));
	return s;
}

inline Dictionary chain_segment_to_dict(const b2ChainSegment &cs) {
	Dictionary d;
	d["ghost1"] = from_b2_vec2(cs.ghost1);
	d["point1"] = from_b2_vec2(cs.segment.point1);
	d["point2"] = from_b2_vec2(cs.segment.point2);
	d["ghost2"] = from_b2_vec2(cs.ghost2);
	d["chain_id"] = cs.chainId;
	return d;
}

inline b2ChainSegment dict_to_chain_segment(const Dictionary &d) {
	b2ChainSegment cs{};
	cs.ghost1 = to_b2_vec2(dict_vec2(d, "ghost1", Vector2()));
	cs.segment.point1 = to_b2_vec2(dict_vec2(d, "point1", Vector2()));
	cs.segment.point2 = to_b2_vec2(dict_vec2(d, "point2", Vector2(1.0f, 0.0f)));
	cs.ghost2 = to_b2_vec2(dict_vec2(d, "ghost2", Vector2(2.0f, 0.0f)));
	cs.chainId = dict_int(d, "chain_id", B2_NULL_INDEX);
	return cs;
}

inline Dictionary hull_to_dict(const b2Hull &h) {
	PackedVector2Array pts;
	pts.resize(h.count);
	for (int i = 0; i < h.count; ++i) {
		pts.set(i, from_b2_vec2(h.points[i]));
	}
	Dictionary d;
	d["points"] = pts;
	d["count"] = h.count;
	return d;
}

inline b2Hull dict_to_hull(const Dictionary &d) {
	b2Hull h{};
	if (d.has("points")) {
		PackedVector2Array pts = d["points"];
		int n = pts.size();
		if (n > B2_MAX_POLYGON_VERTICES) {
			n = B2_MAX_POLYGON_VERTICES;
		}
		h.count = n;
		for (int i = 0; i < n; ++i) {
			h.points[i] = to_b2_vec2(pts[i]);
		}
	}
	return h;
}

inline Dictionary polygon_to_dict(const b2Polygon &p) {
	PackedVector2Array verts;
	PackedVector2Array norms;
	verts.resize(p.count);
	norms.resize(p.count);
	for (int i = 0; i < p.count; ++i) {
		verts.set(i, from_b2_vec2(p.vertices[i]));
		norms.set(i, from_b2_vec2(p.normals[i]));
	}
	Dictionary d;
	d["vertices"] = verts;
	d["normals"] = norms;
	d["centroid"] = from_b2_vec2(p.centroid);
	d["radius"] = p.radius;
	d["count"] = p.count;
	return d;
}

inline b2Polygon dict_to_polygon(const Dictionary &d) {
	b2Polygon p{};
	if (!d.has("vertices")) {
		return p;
	}
	PackedVector2Array verts = d["vertices"];
	int n = verts.size();
	if (n < 3) {
		return p;
	}
	if (n > B2_MAX_POLYGON_VERTICES) {
		n = B2_MAX_POLYGON_VERTICES;
	}
	float radius = dict_float(d, "radius", 0.0f);
	if (d.has("normals") && d.has("centroid")) {
		PackedVector2Array norms = d["normals"];
		if (norms.size() >= n) {
			p.count = n;
			p.radius = radius;
			p.centroid = to_b2_vec2(dict_vec2(d, "centroid", Vector2()));
			for (int i = 0; i < n; ++i) {
				p.vertices[i] = to_b2_vec2(verts[i]);
				p.normals[i] = to_b2_vec2(norms[i]);
			}
			return p;
		}
	}
	b2Vec2 pts[B2_MAX_POLYGON_VERTICES];
	for (int i = 0; i < n; ++i) {
		pts[i] = to_b2_vec2(verts[i]);
	}
	b2Hull hull = b2ComputeHull(pts, n);
	if (hull.count < 3) {
		return p;
	}
	return b2MakePolygon(&hull, radius);
}

inline Dictionary shape_proxy_to_dict(const b2ShapeProxy &sp) {
	PackedVector2Array pts;
	pts.resize(sp.count);
	for (int i = 0; i < sp.count; ++i) {
		pts.set(i, from_b2_vec2(sp.points[i]));
	}
	Dictionary d;
	d["points"] = pts;
	d["radius"] = sp.radius;
	return d;
}

inline b2ShapeProxy dict_to_shape_proxy(const Dictionary &d) {
	b2ShapeProxy sp{};
	if (!d.has("points")) {
		return sp;
	}
	PackedVector2Array pts = d["points"];
	int n = pts.size();
	if (n <= 0) {
		return sp;
	}
	if (n > B2_MAX_POLYGON_VERTICES) {
		n = B2_MAX_POLYGON_VERTICES;
	}
	b2Vec2 buf[B2_MAX_POLYGON_VERTICES];
	for (int i = 0; i < n; ++i) {
		buf[i] = to_b2_vec2(pts[i]);
	}
	float radius = dict_float(d, "radius", 0.0f);
	return b2MakeProxy(buf, n, radius);
}

inline Dictionary cast_output_to_dict(const b2CastOutput &out) {
	Dictionary d;
	d["normal"] = from_b2_vec2(out.normal);
	d["point"] = from_b2_vec2(out.point);
	d["fraction"] = out.fraction;
	d["iterations"] = out.iterations;
	d["hit"] = out.hit;
	return d;
}

#if defined(BOX2D_DOUBLE_PRECISION)
inline Dictionary world_cast_output_to_dict(const b2WorldCastOutput &out) {
	Dictionary d;
	d["normal"] = from_b2_vec2(out.normal);
	d["point"] = from_b2_pos(out.point);
	d["fraction"] = out.fraction;
	d["iterations"] = out.iterations;
	d["hit"] = out.hit;
	return d;
}
#else
inline Dictionary world_cast_output_to_dict(const b2WorldCastOutput &out) {
	return cast_output_to_dict(out);
}
#endif

inline Dictionary ray_result_to_dict(const b2RayResult &r) {
	Dictionary d;
	d["shape_id"] = pack_shape_id(r.shapeId);
	d["point"] = from_b2_pos(r.point);
	d["normal"] = from_b2_vec2(r.normal);
	d["fraction"] = r.fraction;
	d["node_visits"] = r.nodeVisits;
	d["leaf_visits"] = r.leafVisits;
	d["hit"] = r.hit;
	return d;
}

inline Dictionary manifold_to_dict(const b2Manifold &m) {
	Dictionary d;
	d["normal"] = from_b2_vec2(m.normal);
	d["rolling_impulse"] = m.rollingImpulse;
	d["point_count"] = m.pointCount;
	Array pts;
	for (int i = 0; i < m.pointCount; ++i) {
		const b2ManifoldPoint &mp = m.points[i];
		Dictionary pd;
		pd["anchor_a"] = from_b2_vec2(mp.anchorA);
		pd["anchor_b"] = from_b2_vec2(mp.anchorB);
		pd["separation"] = mp.separation;
		pd["normal_impulse"] = mp.normalImpulse;
		pd["tangent_impulse"] = mp.tangentImpulse;
		pd["total_normal_impulse"] = mp.totalNormalImpulse;
		pd["normal_velocity"] = mp.normalVelocity;
		pd["base_separation"] = mp.baseSeparation;
		pd["id"] = static_cast<int>(mp.id);
		pd["persisted"] = mp.persisted;
		pts.push_back(pd);
	}
	d["points"] = pts;
	return d;
}

inline Dictionary local_manifold_to_dict(const b2LocalManifold &m) {
	Dictionary d;
	d["normal"] = from_b2_vec2(m.normal);
	d["point_count"] = m.pointCount;
	Array pts;
	for (int i = 0; i < m.pointCount; ++i) {
		Dictionary pd;
		pd["point"] = from_b2_vec2(m.points[i].point);
		pd["separation"] = m.points[i].separation;
		pd["id"] = static_cast<int>(m.points[i].id);
		pts.push_back(pd);
	}
	d["points"] = pts;
	return d;
}

inline Dictionary contact_data_to_dict(const b2ContactData &cd) {
	Dictionary d;
	d["contact_id"] = pack_contact_id(cd.contactId);
	d["shape_id_a"] = pack_shape_id(cd.shapeIdA);
	d["shape_id_b"] = pack_shape_id(cd.shapeIdB);
	d["manifold"] = manifold_to_dict(cd.manifold);
	return d;
}

inline Dictionary capacity_to_dict(const b2Capacity &c) {
	Dictionary d;
	d["static_shape_count"] = c.staticShapeCount;
	d["dynamic_shape_count"] = c.dynamicShapeCount;
	d["static_body_count"] = c.staticBodyCount;
	d["dynamic_body_count"] = c.dynamicBodyCount;
	d["contact_count"] = c.contactCount;
	d["arena_byte_count"] = c.arenaByteCount;
	return d;
}

inline b2Capacity dict_to_capacity(const Dictionary &d) {
	b2Capacity c{};
	c.staticShapeCount = dict_int(d, "static_shape_count", 0);
	c.dynamicShapeCount = dict_int(d, "dynamic_shape_count", 0);
	c.staticBodyCount = dict_int(d, "static_body_count", 0);
	c.dynamicBodyCount = dict_int(d, "dynamic_body_count", 0);
	c.contactCount = dict_int(d, "contact_count", 0);
	c.arenaByteCount = dict_int(d, "arena_byte_count", 0);
	return c;
}

inline Dictionary profile_to_dict(const b2Profile &p) {
	Dictionary d;
	d["step"] = p.step;
	d["pairs"] = p.pairs;
	d["collide"] = p.collide;
	d["solve"] = p.solve;
	d["solver_setup"] = p.solverSetup;
	d["constraints"] = p.constraints;
	d["prepare_constraints"] = p.prepareConstraints;
	d["integrate_velocities"] = p.integrateVelocities;
	d["warm_start"] = p.warmStart;
	d["solve_impulses"] = p.solveImpulses;
	d["integrate_positions"] = p.integratePositions;
	d["relax_impulses"] = p.relaxImpulses;
	d["restitution"] = p.restitution;
	d["store_impulses"] = p.storeImpulses;
	d["split_islands"] = p.splitIslands;
	d["transforms"] = p.transforms;
	d["sensor_hits"] = p.sensorHits;
	d["joint_events"] = p.jointEvents;
	d["hit_events"] = p.hitEvents;
	d["refit"] = p.refit;
	d["bullets"] = p.bullets;
	d["sleep_islands"] = p.sleepIslands;
	d["sensors"] = p.sensors;
	return d;
}

inline Dictionary counters_to_dict(const b2Counters &c) {
	Dictionary d;
	d["byte_count"] = static_cast<int64_t>(c.byteCount);
	d["body_count"] = c.bodyCount;
	d["shape_count"] = c.shapeCount;
	d["contact_count"] = c.contactCount;
	d["joint_count"] = c.jointCount;
	d["island_count"] = c.islandCount;
	d["stack_used"] = c.stackUsed;
	d["static_tree_height"] = c.staticTreeHeight;
	d["tree_height"] = c.treeHeight;
	d["task_count"] = c.taskCount;
	d["enqueue_count"] = c.enqueueCount;
	PackedInt32Array colors;
	colors.resize(B2_GRAPH_COLOR_COUNT);
	for (int i = 0; i < B2_GRAPH_COLOR_COUNT; ++i) {
		colors.set(i, c.colorCounts[i]);
	}
	d["color_counts"] = colors;
	d["awake_contact_count"] = c.awakeContactCount;
	d["recycled_contact_count"] = c.recycledContactCount;
	return d;
}

inline Dictionary explosion_def_to_dict(const b2ExplosionDef &e) {
	Dictionary d;
	d["mask_bits"] = static_cast<int64_t>(e.maskBits);
	d["position"] = from_b2_pos(e.position);
	d["radius"] = e.radius;
	d["falloff"] = e.falloff;
	d["impulse_per_length"] = e.impulsePerLength;
	return d;
}

inline b2ExplosionDef dict_to_explosion_def(const Dictionary &d) {
	b2ExplosionDef e = b2DefaultExplosionDef();
	e.maskBits = dict_uint64(d, "mask_bits", e.maskBits);
	e.position = to_b2_pos(dict_vec2(d, "position", from_b2_pos(e.position)));
	e.radius = dict_float(d, "radius", e.radius);
	e.falloff = dict_float(d, "falloff", e.falloff);
	e.impulsePerLength = dict_float(d, "impulse_per_length", e.impulsePerLength);
	return e;
}

inline Dictionary world_def_to_dict(const b2WorldDef &w) {
	Dictionary d;
	d["gravity"] = from_b2_vec2(w.gravity);
	d["restitution_threshold"] = w.restitutionThreshold;
	d["restitution_iterations"] = w.restitutionIterations;
	d["enable_restitution_propagation"] = w.enableRestitutionPropagation;
	d["hit_event_threshold"] = w.hitEventThreshold;
	d["contact_hertz"] = w.contactHertz;
	d["contact_damping_ratio"] = w.contactDampingRatio;
	d["contact_speed"] = w.contactSpeed;
	d["maximum_linear_speed"] = w.maximumLinearSpeed;
	d["enable_sleep"] = w.enableSleep;
	d["enable_continuous"] = w.enableContinuous;
	d["worker_count"] = w.workerCount;
	d["user_data"] = static_cast<int64_t>(reinterpret_cast<intptr_t>(w.userData));
	d["capacity"] = capacity_to_dict(w.capacity);
	return d;
}

inline b2WorldDef dict_to_world_def(const Dictionary &d) {
	b2WorldDef w = b2DefaultWorldDef();
	w.gravity = to_b2_vec2(dict_vec2(d, "gravity", from_b2_vec2(w.gravity)));
	w.restitutionThreshold = dict_float(d, "restitution_threshold", w.restitutionThreshold);
	w.restitutionIterations = dict_int(d, "restitution_iterations", w.restitutionIterations);
	w.enableRestitutionPropagation = dict_bool(d, "enable_restitution_propagation", w.enableRestitutionPropagation);
	w.hitEventThreshold = dict_float(d, "hit_event_threshold", w.hitEventThreshold);
	w.contactHertz = dict_float(d, "contact_hertz", w.contactHertz);
	w.contactDampingRatio = dict_float(d, "contact_damping_ratio", w.contactDampingRatio);
	w.contactSpeed = dict_float(d, "contact_speed", w.contactSpeed);
	w.maximumLinearSpeed = dict_float(d, "maximum_linear_speed", w.maximumLinearSpeed);
	w.enableSleep = dict_bool(d, "enable_sleep", w.enableSleep);
	w.enableContinuous = dict_bool(d, "enable_continuous", w.enableContinuous);
	w.workerCount = dict_int(d, "worker_count", w.workerCount);
	w.userData = reinterpret_cast<void *>(static_cast<intptr_t>(dict_int64(d, "user_data", 0)));
	if (d.has("capacity")) {
		w.capacity = dict_to_capacity(d["capacity"]);
	}
	return w;
}

inline Dictionary body_def_to_dict(const b2BodyDef &b) {
	Dictionary d;
	d["type"] = static_cast<int>(b.type);
	d["position"] = from_b2_pos(b.position);
	d["rotation"] = from_b2_rot(b.rotation);
	d["linear_velocity"] = from_b2_vec2(b.linearVelocity);
	d["angular_velocity"] = b.angularVelocity;
	d["linear_damping"] = b.linearDamping;
	d["angular_damping"] = b.angularDamping;
	d["gravity_scale"] = b.gravityScale;
	d["sleep_threshold"] = b.sleepThreshold;
	d["safety_factor"] = b.safetyFactor;
	d["name"] = b.name ? String(b.name) : String();
	d["user_data"] = static_cast<int64_t>(reinterpret_cast<intptr_t>(b.userData));
	d["fixed_rotation"] = b.fixedRotation;
	d["enable_sleep"] = b.enableSleep;
	d["is_awake"] = b.isAwake;
	d["is_bullet"] = b.isBullet;
	d["is_enabled"] = b.isEnabled;
	d["allow_fast_rotation"] = b.allowFastRotation;
	d["enable_contact_recycling"] = b.enableContactRecycling;
	return d;
}

inline b2BodyDef dict_to_body_def(const Dictionary &d, std::string &name_storage) {
	b2BodyDef b = b2DefaultBodyDef();
	b.type = static_cast<b2BodyType>(dict_int(d, "type", static_cast<int>(b.type)));
	b.position = to_b2_pos(dict_vec2(d, "position", from_b2_pos(b.position)));
	b.rotation = to_b2_rot(dict_float(d, "rotation", from_b2_rot(b.rotation)));
	b.linearVelocity = to_b2_vec2(dict_vec2(d, "linear_velocity", from_b2_vec2(b.linearVelocity)));
	b.angularVelocity = dict_float(d, "angular_velocity", b.angularVelocity);
	b.linearDamping = dict_float(d, "linear_damping", b.linearDamping);
	b.angularDamping = dict_float(d, "angular_damping", b.angularDamping);
	b.gravityScale = dict_float(d, "gravity_scale", b.gravityScale);
	b.sleepThreshold = dict_float(d, "sleep_threshold", b.sleepThreshold);
	b.safetyFactor = dict_float(d, "safety_factor", b.safetyFactor);
	if (d.has("name")) {
		String s = d["name"];
		CharString utf8 = s.utf8();
		name_storage.assign(utf8.get_data(), utf8.length());
		b.name = name_storage.empty() ? nullptr : name_storage.c_str();
	}
	b.userData = reinterpret_cast<void *>(static_cast<intptr_t>(dict_int64(d, "user_data", 0)));
	b.fixedRotation = dict_bool(d, "fixed_rotation", b.fixedRotation);
	b.enableSleep = dict_bool(d, "enable_sleep", b.enableSleep);
	b.isAwake = dict_bool(d, "is_awake", b.isAwake);
	b.isBullet = dict_bool(d, "is_bullet", b.isBullet);
	b.isEnabled = dict_bool(d, "is_enabled", b.isEnabled);
	b.allowFastRotation = dict_bool(d, "allow_fast_rotation", b.allowFastRotation);
	b.enableContactRecycling = dict_bool(d, "enable_contact_recycling", b.enableContactRecycling);
	return b;
}

inline Dictionary shape_def_to_dict(const b2ShapeDef &s) {
	Dictionary d;
	d["user_data"] = static_cast<int64_t>(reinterpret_cast<intptr_t>(s.userData));
	d["material"] = surface_material_to_dict(s.material);
	d["density"] = s.density;
	d["filter"] = filter_to_dict(s.filter);
	d["enable_custom_filtering"] = s.enableCustomFiltering;
	d["is_sensor"] = s.isSensor;
	d["enable_sensor_events"] = s.enableSensorEvents;
	d["enable_contact_events"] = s.enableContactEvents;
	d["enable_hit_events"] = s.enableHitEvents;
	d["enable_pre_solve_events"] = s.enablePreSolveEvents;
	d["invoke_contact_creation"] = s.invokeContactCreation;
	d["update_body_mass"] = s.updateBodyMass;
	return d;
}

inline b2ShapeDef dict_to_shape_def(const Dictionary &d) {
	b2ShapeDef s = b2DefaultShapeDef();
	s.userData = reinterpret_cast<void *>(static_cast<intptr_t>(dict_int64(d, "user_data", 0)));
	if (d.has("material")) {
		s.material = dict_to_surface_material(d["material"]);
	}
	s.density = dict_float(d, "density", s.density);
	if (d.has("filter")) {
		s.filter = dict_to_filter(d["filter"]);
	}
	s.enableCustomFiltering = dict_bool(d, "enable_custom_filtering", s.enableCustomFiltering);
	s.isSensor = dict_bool(d, "is_sensor", s.isSensor);
	s.enableSensorEvents = dict_bool(d, "enable_sensor_events", s.enableSensorEvents);
	s.enableContactEvents = dict_bool(d, "enable_contact_events", s.enableContactEvents);
	s.enableHitEvents = dict_bool(d, "enable_hit_events", s.enableHitEvents);
	s.enablePreSolveEvents = dict_bool(d, "enable_pre_solve_events", s.enablePreSolveEvents);
	s.invokeContactCreation = dict_bool(d, "invoke_contact_creation", s.invokeContactCreation);
	s.updateBodyMass = dict_bool(d, "update_body_mass", s.updateBodyMass);
	return s;
}

inline Dictionary chain_def_to_dict(const b2ChainDef &c) {
	Dictionary d;
	d["user_data"] = static_cast<int64_t>(reinterpret_cast<intptr_t>(c.userData));
	d["points"] = PackedVector2Array();
	d["ghost1"] = from_b2_vec2(c.ghost1);
	d["ghost2"] = from_b2_vec2(c.ghost2);
	Array mats;
	if (c.materials && c.materialCount > 0) {
		for (int i = 0; i < c.materialCount; ++i) {
			mats.push_back(surface_material_to_dict(c.materials[i]));
		}
	} else {
		mats.push_back(surface_material_to_dict(b2DefaultSurfaceMaterial()));
	}
	d["materials"] = mats;
	d["filter"] = filter_to_dict(c.filter);
	d["is_loop"] = c.isLoop;
	d["enable_sensor_events"] = c.enableSensorEvents;
	return d;
}

// --- Joint base & derived def converters ---

inline void joint_base_to_dict(const b2JointDef &b, Dictionary &d) {
	d["user_data"] = static_cast<int64_t>(reinterpret_cast<intptr_t>(b.userData));
	d["body_id_a"] = pack_body_id(b.bodyIdA);
	d["body_id_b"] = pack_body_id(b.bodyIdB);
	d["local_frame_a"] = from_b2_transform(b.localFrameA);
	d["local_frame_b"] = from_b2_transform(b.localFrameB);
	d["force_threshold"] = b.forceThreshold;
	d["torque_threshold"] = b.torqueThreshold;
	d["constraint_hertz"] = b.constraintHertz;
	d["constraint_damping_ratio"] = b.constraintDampingRatio;
	d["draw_scale"] = b.drawScale;
	d["collide_connected"] = b.collideConnected;
}

inline void dict_to_joint_base(const Dictionary &d, b2JointDef &b) {
	b.userData = reinterpret_cast<void *>(static_cast<intptr_t>(dict_int64(d, "user_data", 0)));
	b.bodyIdA = unpack_body_id(dict_int64(d, "body_id_a", 0));
	b.bodyIdB = unpack_body_id(dict_int64(d, "body_id_b", 0));
	b.localFrameA = to_b2_transform(dict_xform(d, "local_frame_a", from_b2_transform(b.localFrameA)));
	b.localFrameB = to_b2_transform(dict_xform(d, "local_frame_b", from_b2_transform(b.localFrameB)));
	b.forceThreshold = dict_float(d, "force_threshold", b.forceThreshold);
	b.torqueThreshold = dict_float(d, "torque_threshold", b.torqueThreshold);
	b.constraintHertz = dict_float(d, "constraint_hertz", b.constraintHertz);
	b.constraintDampingRatio = dict_float(d, "constraint_damping_ratio", b.constraintDampingRatio);
	b.drawScale = dict_float(d, "draw_scale", b.drawScale);
	b.collideConnected = dict_bool(d, "collide_connected", b.collideConnected);
}

inline Dictionary distance_joint_def_to_dict(const b2DistanceJointDef &j) {
	Dictionary d;
	joint_base_to_dict(j.base, d);
	d["length"] = j.length;
	d["enable_spring"] = j.enableSpring;
	d["lower_spring_force"] = j.lowerSpringForce;
	d["upper_spring_force"] = j.upperSpringForce;
	d["hertz"] = j.hertz;
	d["damping_ratio"] = j.dampingRatio;
	d["enable_limit"] = j.enableLimit;
	d["min_length"] = j.minLength;
	d["max_length"] = j.maxLength;
	d["enable_motor"] = j.enableMotor;
	d["max_motor_force"] = j.maxMotorForce;
	d["motor_speed"] = j.motorSpeed;
	return d;
}

inline b2DistanceJointDef dict_to_distance_joint_def(const Dictionary &d) {
	b2DistanceJointDef j = b2DefaultDistanceJointDef();
	dict_to_joint_base(d, j.base);
	j.length = dict_float(d, "length", j.length);
	j.enableSpring = dict_bool(d, "enable_spring", j.enableSpring);
	j.lowerSpringForce = dict_float(d, "lower_spring_force", j.lowerSpringForce);
	j.upperSpringForce = dict_float(d, "upper_spring_force", j.upperSpringForce);
	j.hertz = dict_float(d, "hertz", j.hertz);
	j.dampingRatio = dict_float(d, "damping_ratio", j.dampingRatio);
	j.enableLimit = dict_bool(d, "enable_limit", j.enableLimit);
	j.minLength = dict_float(d, "min_length", j.minLength);
	j.maxLength = dict_float(d, "max_length", j.maxLength);
	j.enableMotor = dict_bool(d, "enable_motor", j.enableMotor);
	j.maxMotorForce = dict_float(d, "max_motor_force", j.maxMotorForce);
	j.motorSpeed = dict_float(d, "motor_speed", j.motorSpeed);
	return j;
}

inline Dictionary filter_joint_def_to_dict(const b2FilterJointDef &j) {
	Dictionary d;
	joint_base_to_dict(j.base, d);
	return d;
}

inline b2FilterJointDef dict_to_filter_joint_def(const Dictionary &d) {
	b2FilterJointDef j = b2DefaultFilterJointDef();
	dict_to_joint_base(d, j.base);
	return j;
}

inline Dictionary motor_joint_def_to_dict(const b2MotorJointDef &j) {
	Dictionary d;
	joint_base_to_dict(j.base, d);
	d["linear_velocity"] = from_b2_vec2(j.linearVelocity);
	d["max_velocity_force"] = j.maxVelocityForce;
	d["angular_velocity"] = j.angularVelocity;
	d["max_velocity_torque"] = j.maxVelocityTorque;
	d["linear_hertz"] = j.linearHertz;
	d["linear_damping_ratio"] = j.linearDampingRatio;
	d["max_spring_force"] = j.maxSpringForce;
	d["angular_hertz"] = j.angularHertz;
	d["angular_damping_ratio"] = j.angularDampingRatio;
	d["max_spring_torque"] = j.maxSpringTorque;
	return d;
}

inline b2MotorJointDef dict_to_motor_joint_def(const Dictionary &d) {
	b2MotorJointDef j = b2DefaultMotorJointDef();
	dict_to_joint_base(d, j.base);
	j.linearVelocity = to_b2_vec2(dict_vec2(d, "linear_velocity", from_b2_vec2(j.linearVelocity)));
	j.maxVelocityForce = dict_float(d, "max_velocity_force", j.maxVelocityForce);
	j.angularVelocity = dict_float(d, "angular_velocity", j.angularVelocity);
	j.maxVelocityTorque = dict_float(d, "max_velocity_torque", j.maxVelocityTorque);
	j.linearHertz = dict_float(d, "linear_hertz", j.linearHertz);
	j.linearDampingRatio = dict_float(d, "linear_damping_ratio", j.linearDampingRatio);
	j.maxSpringForce = dict_float(d, "max_spring_force", j.maxSpringForce);
	j.angularHertz = dict_float(d, "angular_hertz", j.angularHertz);
	j.angularDampingRatio = dict_float(d, "angular_damping_ratio", j.angularDampingRatio);
	j.maxSpringTorque = dict_float(d, "max_spring_torque", j.maxSpringTorque);
	return j;
}

inline Dictionary mover_joint_def_to_dict(const b2MoverJointDef &j) {
	Dictionary d;
	joint_base_to_dict(j.base, d);
	d["linear_velocity"] = from_b2_vec2(j.linearVelocity);
	d["max_velocity_force"] = from_b2_vec2(j.maxVelocityForce);
	return d;
}

inline b2MoverJointDef dict_to_mover_joint_def(const Dictionary &d) {
	b2MoverJointDef j = b2DefaultMoverJointDef();
	dict_to_joint_base(d, j.base);
	j.linearVelocity = to_b2_vec2(dict_vec2(d, "linear_velocity", from_b2_vec2(j.linearVelocity)));
	j.maxVelocityForce = to_b2_vec2(dict_vec2(d, "max_velocity_force", from_b2_vec2(j.maxVelocityForce)));
	return j;
}

inline Dictionary pogo_joint_def_to_dict(const b2PogoJointDef &j) {
	Dictionary d;
	joint_base_to_dict(j.base, d);
	d["normal"] = from_b2_vec2(j.normal);
	d["hertz"] = j.hertz;
	d["damping_ratio"] = j.dampingRatio;
	d["rest_length"] = j.restLength;
	d["max_tension_force"] = j.maxTensionForce;
	d["max_compression_force"] = j.maxCompressionForce;
	d["impulse"] = j.impulse;
	d["velocity"] = j.velocity;
	return d;
}

inline b2PogoJointDef dict_to_pogo_joint_def(const Dictionary &d) {
	b2PogoJointDef j = b2DefaultPogoJointDef();
	dict_to_joint_base(d, j.base);
	j.normal = to_b2_vec2(dict_vec2(d, "normal", from_b2_vec2(j.normal)));
	j.hertz = dict_float(d, "hertz", j.hertz);
	j.dampingRatio = dict_float(d, "damping_ratio", j.dampingRatio);
	j.restLength = dict_float(d, "rest_length", j.restLength);
	j.maxTensionForce = dict_float(d, "max_tension_force", j.maxTensionForce);
	j.maxCompressionForce = dict_float(d, "max_compression_force", j.maxCompressionForce);
	j.impulse = dict_float(d, "impulse", j.impulse);
	j.velocity = dict_float(d, "velocity", j.velocity);
	return j;
}

inline Dictionary prismatic_joint_def_to_dict(const b2PrismaticJointDef &j) {
	Dictionary d;
	joint_base_to_dict(j.base, d);
	d["enable_spring"] = j.enableSpring;
	d["hertz"] = j.hertz;
	d["damping_ratio"] = j.dampingRatio;
	d["target_translation"] = j.targetTranslation;
	d["enable_limit"] = j.enableLimit;
	d["lower_translation"] = j.lowerTranslation;
	d["upper_translation"] = j.upperTranslation;
	d["enable_motor"] = j.enableMotor;
	d["max_motor_force"] = j.maxMotorForce;
	d["motor_speed"] = j.motorSpeed;
	return d;
}

inline b2PrismaticJointDef dict_to_prismatic_joint_def(const Dictionary &d) {
	b2PrismaticJointDef j = b2DefaultPrismaticJointDef();
	dict_to_joint_base(d, j.base);
	j.enableSpring = dict_bool(d, "enable_spring", j.enableSpring);
	j.hertz = dict_float(d, "hertz", j.hertz);
	j.dampingRatio = dict_float(d, "damping_ratio", j.dampingRatio);
	j.targetTranslation = dict_float(d, "target_translation", j.targetTranslation);
	j.enableLimit = dict_bool(d, "enable_limit", j.enableLimit);
	j.lowerTranslation = dict_float(d, "lower_translation", j.lowerTranslation);
	j.upperTranslation = dict_float(d, "upper_translation", j.upperTranslation);
	j.enableMotor = dict_bool(d, "enable_motor", j.enableMotor);
	j.maxMotorForce = dict_float(d, "max_motor_force", j.maxMotorForce);
	j.motorSpeed = dict_float(d, "motor_speed", j.motorSpeed);
	return j;
}

inline Dictionary revolute_joint_def_to_dict(const b2RevoluteJointDef &j) {
	Dictionary d;
	joint_base_to_dict(j.base, d);
	d["target_angle"] = j.targetAngle;
	d["enable_spring"] = j.enableSpring;
	d["hertz"] = j.hertz;
	d["damping_ratio"] = j.dampingRatio;
	d["enable_limit"] = j.enableLimit;
	d["lower_angle"] = j.lowerAngle;
	d["upper_angle"] = j.upperAngle;
	d["enable_motor"] = j.enableMotor;
	d["max_motor_torque"] = j.maxMotorTorque;
	d["motor_speed"] = j.motorSpeed;
	return d;
}

inline b2RevoluteJointDef dict_to_revolute_joint_def(const Dictionary &d) {
	b2RevoluteJointDef j = b2DefaultRevoluteJointDef();
	dict_to_joint_base(d, j.base);
	j.targetAngle = dict_float(d, "target_angle", j.targetAngle);
	j.enableSpring = dict_bool(d, "enable_spring", j.enableSpring);
	j.hertz = dict_float(d, "hertz", j.hertz);
	j.dampingRatio = dict_float(d, "damping_ratio", j.dampingRatio);
	j.enableLimit = dict_bool(d, "enable_limit", j.enableLimit);
	j.lowerAngle = dict_float(d, "lower_angle", j.lowerAngle);
	j.upperAngle = dict_float(d, "upper_angle", j.upperAngle);
	j.enableMotor = dict_bool(d, "enable_motor", j.enableMotor);
	j.maxMotorTorque = dict_float(d, "max_motor_torque", j.maxMotorTorque);
	j.motorSpeed = dict_float(d, "motor_speed", j.motorSpeed);
	return j;
}

inline Dictionary weld_joint_def_to_dict(const b2WeldJointDef &j) {
	Dictionary d;
	joint_base_to_dict(j.base, d);
	d["linear_hertz"] = j.linearHertz;
	d["angular_hertz"] = j.angularHertz;
	d["linear_damping_ratio"] = j.linearDampingRatio;
	d["angular_damping_ratio"] = j.angularDampingRatio;
	return d;
}

inline b2WeldJointDef dict_to_weld_joint_def(const Dictionary &d) {
	b2WeldJointDef j = b2DefaultWeldJointDef();
	dict_to_joint_base(d, j.base);
	j.linearHertz = dict_float(d, "linear_hertz", j.linearHertz);
	j.angularHertz = dict_float(d, "angular_hertz", j.angularHertz);
	j.linearDampingRatio = dict_float(d, "linear_damping_ratio", j.linearDampingRatio);
	j.angularDampingRatio = dict_float(d, "angular_damping_ratio", j.angularDampingRatio);
	return j;
}

inline Dictionary motion_lock_joint_def_to_dict(const b2MotionLockJointDef &j) {
	Dictionary d;
	joint_base_to_dict(j.base, d);
	d["lock_linear_x"] = j.lockLinearX;
	d["lock_linear_y"] = j.lockLinearY;
	return d;
}

inline b2MotionLockJointDef dict_to_motion_lock_joint_def(const Dictionary &d) {
	b2MotionLockJointDef j = b2DefaultMotionLockJointDef();
	dict_to_joint_base(d, j.base);
	j.lockLinearX = dict_bool(d, "lock_linear_x", j.lockLinearX);
	j.lockLinearY = dict_bool(d, "lock_linear_y", j.lockLinearY);
	return j;
}

inline Dictionary wheel_joint_def_to_dict(const b2WheelJointDef &j) {
	Dictionary d;
	joint_base_to_dict(j.base, d);
	d["enable_spring"] = j.enableSpring;
	d["hertz"] = j.hertz;
	d["damping_ratio"] = j.dampingRatio;
	d["enable_limit"] = j.enableLimit;
	d["lower_translation"] = j.lowerTranslation;
	d["upper_translation"] = j.upperTranslation;
	d["enable_motor"] = j.enableMotor;
	d["max_motor_torque"] = j.maxMotorTorque;
	d["motor_speed"] = j.motorSpeed;
	return d;
}

inline b2WheelJointDef dict_to_wheel_joint_def(const Dictionary &d) {
	b2WheelJointDef j = b2DefaultWheelJointDef();
	dict_to_joint_base(d, j.base);
	j.enableSpring = dict_bool(d, "enable_spring", j.enableSpring);
	j.hertz = dict_float(d, "hertz", j.hertz);
	j.dampingRatio = dict_float(d, "damping_ratio", j.dampingRatio);
	j.enableLimit = dict_bool(d, "enable_limit", j.enableLimit);
	j.lowerTranslation = dict_float(d, "lower_translation", j.lowerTranslation);
	j.upperTranslation = dict_float(d, "upper_translation", j.upperTranslation);
	j.enableMotor = dict_bool(d, "enable_motor", j.enableMotor);
	j.maxMotorTorque = dict_float(d, "max_motor_torque", j.maxMotorTorque);
	j.motorSpeed = dict_float(d, "motor_speed", j.motorSpeed);
	return j;
}

inline b2Sweep dict_to_sweep(const Dictionary &d) {
	b2Sweep s{};
	s.localCenter = to_b2_vec2(dict_vec2(d, "local_center", Vector2()));
	s.c1 = to_b2_vec2(dict_vec2(d, "c1", Vector2()));
	s.c2 = to_b2_vec2(dict_vec2(d, "c2", Vector2()));
	s.q1 = to_b2_rot(dict_float(d, "angle1", 0.0f));
	s.q2 = to_b2_rot(dict_float(d, "angle2", 0.0f));
	return s;
}

inline b2CollisionPlane dict_to_collision_plane(const Dictionary &d) {
	b2CollisionPlane cp{};
	cp.plane.normal = to_b2_vec2(dict_vec2(d, "normal", Vector2(0.0f, 1.0f)));
	cp.plane.offset = dict_float(d, "offset", 0.0f);
	cp.pushLimit = dict_float(d, "push_limit", FLT_MAX);
	cp.push = dict_float(d, "push", 0.0f);
	cp.clipVelocity = dict_bool(d, "clip_velocity", true);
	return cp;
}

inline Dictionary collision_plane_to_dict(const b2CollisionPlane &cp) {
	Dictionary d;
	d["normal"] = from_b2_vec2(cp.plane.normal);
	d["offset"] = cp.plane.offset;
	d["push_limit"] = cp.pushLimit;
	d["push"] = cp.push;
	d["clip_velocity"] = cp.clipVelocity;
	return d;
}

} // namespace box2d_native
