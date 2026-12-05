#include "box2d_native.h"

using namespace box2d_native;

namespace {

struct OverlapCollectContext {
	PackedInt64Array shape_ids;
	int32_t max_results = 64;
};

bool overlap_collect_cb(b2ShapeId shape_id, void *context) {
	auto *ctx = static_cast<OverlapCollectContext *>(context);
	ctx->shape_ids.push_back(pack_shape_id(shape_id));
	return ctx->max_results <= 0 || ctx->shape_ids.size() < ctx->max_results;
}

struct CastCollectContext {
	Array hits;
	int32_t max_results = 64;
};

float cast_collect_cb(b2ShapeId shape_id, b2Pos point, b2Vec2 normal, float fraction, void *context) {
	auto *ctx = static_cast<CastCollectContext *>(context);
	Dictionary hit;
	hit["shape_id"] = pack_shape_id(shape_id);
	hit["point"] = from_b2_pos(point);
	hit["normal"] = from_b2_vec2(normal);
	hit["fraction"] = fraction;
	ctx->hits.push_back(hit);
	if (ctx->max_results > 0 && ctx->hits.size() >= ctx->max_results) {
		return 0.0f;
	}
	return 1.0f;
}

struct MoverPlaneCollectContext {
	Array planes;
	int32_t max_planes = 32;
};

bool mover_plane_collect_cb(b2ShapeId shape_id, const b2PlaneResult *plane, void *context) {
	auto *ctx = static_cast<MoverPlaneCollectContext *>(context);
	if (!plane) {
		return true;
	}
	Dictionary d;
	d["shape_id"] = pack_shape_id(shape_id);
	d["normal"] = from_b2_vec2(plane->plane.normal);
	d["offset"] = plane->plane.offset;
	d["point"] = from_b2_vec2(plane->point);
	d["hit"] = plane->hit;
	ctx->planes.push_back(d);
	return ctx->max_planes <= 0 || ctx->planes.size() < ctx->max_planes;
}

struct DebugDrawCollector {
	Array commands;
};

void dd_draw_polygon(b2WorldTransform xf, const b2Vec2 *vertices, int count, b2HexColor color, void *context) {
	auto *c = static_cast<DebugDrawCollector *>(context);
	PackedVector2Array pts;
	pts.resize(count);
	for (int i = 0; i < count; ++i) {
		pts.set(i, from_b2_vec2(vertices[i]));
	}
	Dictionary cmd;
	cmd["type"] = "polygon";
	cmd["transform"] = from_b2_world_transform(xf);
	cmd["vertices"] = pts;
	cmd["color"] = static_cast<int32_t>(color);
	c->commands.push_back(cmd);
}

void dd_draw_solid_polygon(b2WorldTransform xf, const b2Vec2 *vertices, int count, float radius, b2HexColor color, void *context) {
	auto *c = static_cast<DebugDrawCollector *>(context);
	PackedVector2Array pts;
	pts.resize(count);
	for (int i = 0; i < count; ++i) {
		pts.set(i, from_b2_vec2(vertices[i]));
	}
	Dictionary cmd;
	cmd["type"] = "solid_polygon";
	cmd["transform"] = from_b2_world_transform(xf);
	cmd["vertices"] = pts;
	cmd["radius"] = radius;
	cmd["color"] = static_cast<int32_t>(color);
	c->commands.push_back(cmd);
}

void dd_draw_circle(b2Pos center, float radius, b2HexColor color, void *context) {
	auto *c = static_cast<DebugDrawCollector *>(context);
	Dictionary cmd;
	cmd["type"] = "circle";
	cmd["center"] = from_b2_pos(center);
	cmd["radius"] = radius;
	cmd["color"] = static_cast<int32_t>(color);
	c->commands.push_back(cmd);
}

void dd_draw_solid_circle(b2WorldTransform xf, b2Vec2 center, float radius, b2HexColor color, void *context) {
	auto *c = static_cast<DebugDrawCollector *>(context);
	Dictionary cmd;
	cmd["type"] = "solid_circle";
	cmd["transform"] = from_b2_world_transform(xf);
	cmd["center"] = from_b2_vec2(center);
	cmd["radius"] = radius;
	cmd["color"] = static_cast<int32_t>(color);
	c->commands.push_back(cmd);
}

void dd_draw_solid_capsule(b2Pos p1, b2Pos p2, float radius, b2HexColor color, void *context) {
	auto *c = static_cast<DebugDrawCollector *>(context);
	Dictionary cmd;
	cmd["type"] = "solid_capsule";
	cmd["p1"] = from_b2_pos(p1);
	cmd["p2"] = from_b2_pos(p2);
	cmd["radius"] = radius;
	cmd["color"] = static_cast<int32_t>(color);
	c->commands.push_back(cmd);
}

void dd_draw_line(b2Pos p1, b2Pos p2, b2HexColor color, void *context) {
	auto *c = static_cast<DebugDrawCollector *>(context);
	Dictionary cmd;
	cmd["type"] = "line";
	cmd["p1"] = from_b2_pos(p1);
	cmd["p2"] = from_b2_pos(p2);
	cmd["color"] = static_cast<int32_t>(color);
	c->commands.push_back(cmd);
}

void dd_draw_transform(b2WorldTransform xf, void *context) {
	auto *c = static_cast<DebugDrawCollector *>(context);
	Dictionary cmd;
	cmd["type"] = "transform";
	cmd["transform"] = from_b2_world_transform(xf);
	c->commands.push_back(cmd);
}

void dd_draw_point(b2Pos p, float size, b2HexColor color, void *context) {
	auto *c = static_cast<DebugDrawCollector *>(context);
	Dictionary cmd;
	cmd["type"] = "point";
	cmd["point"] = from_b2_pos(p);
	cmd["size"] = size;
	cmd["color"] = static_cast<int32_t>(color);
	c->commands.push_back(cmd);
}

void dd_draw_string(b2Pos p, const char *s, b2HexColor color, void *context) {
	auto *c = static_cast<DebugDrawCollector *>(context);
	Dictionary cmd;
	cmd["type"] = "string";
	cmd["point"] = from_b2_pos(p);
	cmd["text"] = s ? String(s) : String();
	cmd["color"] = static_cast<int32_t>(color);
	c->commands.push_back(cmd);
}

void dd_draw_bounds(b2AABB aabb, b2HexColor color, void *context) {
	auto *c = static_cast<DebugDrawCollector *>(context);
	Dictionary cmd;
	cmd["type"] = "bounds";
	cmd["aabb"] = from_b2_aabb(aabb);
	cmd["color"] = static_cast<int32_t>(color);
	c->commands.push_back(cmd);
}

} // namespace

int64_t Box2DNative::world_create(const Dictionary &p_def) {
	b2WorldDef def = dict_to_world_def(p_def);
	b2WorldId id = b2CreateWorld(&def);
	return pack_world_id(id);
}

void Box2DNative::world_destroy(int64_t p_world_id) {
	safe_world_destroy(p_world_id);
}

bool Box2DNative::world_is_valid(int64_t p_world_id) const {
	b2WorldId id;
	return valid_world(p_world_id, id);
}

void Box2DNative::world_step(int64_t p_world_id, float p_time_step, int32_t p_sub_step_count) {
	safe_world_step(p_world_id, p_time_step, p_sub_step_count);
}

Array Box2DNative::world_draw(int64_t p_world_id, const Dictionary &p_options) const {
	b2WorldId id;
	if (!valid_world(p_world_id, id)) {
		return Array();
	}
	DebugDrawCollector collector;
	b2DebugDraw draw = b2DefaultDebugDraw();
	draw.DrawPolygonFcn = dd_draw_polygon;
	draw.DrawSolidPolygonFcn = dd_draw_solid_polygon;
	draw.DrawCircleFcn = dd_draw_circle;
	draw.DrawSolidCircleFcn = dd_draw_solid_circle;
	draw.DrawSolidCapsuleFcn = dd_draw_solid_capsule;
	draw.DrawLineFcn = dd_draw_line;
	draw.DrawTransformFcn = dd_draw_transform;
	draw.DrawPointFcn = dd_draw_point;
	draw.DrawStringFcn = dd_draw_string;
	draw.DrawBoundsFcn = dd_draw_bounds;
	draw.context = &collector;

	if (p_options.has("drawing_bounds")) {
		draw.drawingBounds = to_b2_aabb(static_cast<Rect2>(p_options["drawing_bounds"]));
	}
	draw.forceScale = dict_float(p_options, "force_scale", draw.forceScale);
	draw.jointScale = dict_float(p_options, "joint_scale", draw.jointScale);
	draw.drawShapes = dict_bool(p_options, "draw_shapes", true);
	draw.drawJoints = dict_bool(p_options, "draw_joints", draw.drawJoints);
	draw.drawJointExtras = dict_bool(p_options, "draw_joint_extras", draw.drawJointExtras);
	draw.drawBounds = dict_bool(p_options, "draw_bounds", draw.drawBounds);
	draw.drawMass = dict_bool(p_options, "draw_mass", draw.drawMass);
	draw.drawBodyNames = dict_bool(p_options, "draw_body_names", draw.drawBodyNames);
	draw.drawContacts = dict_bool(p_options, "draw_contacts", draw.drawContacts);
	draw.drawAnchorA = dict_bool(p_options, "draw_anchor_a", draw.drawAnchorA);
	draw.drawChainNormals = dict_bool(p_options, "draw_chain_normals", draw.drawChainNormals);
	draw.drawGraphColors = dict_bool(p_options, "draw_graph_colors", draw.drawGraphColors);
	draw.drawContactFeatures = dict_bool(p_options, "draw_contact_features", draw.drawContactFeatures);
	draw.drawContactNormals = dict_bool(p_options, "draw_contact_normals", draw.drawContactNormals);
	draw.drawContactForces = dict_bool(p_options, "draw_contact_forces", draw.drawContactForces);
	draw.drawFrictionForces = dict_bool(p_options, "draw_friction_forces", draw.drawFrictionForces);
	draw.drawIslands = dict_bool(p_options, "draw_islands", draw.drawIslands);

	b2World_Draw(id, &draw);
	return collector.commands;
}

Rect2 Box2DNative::world_get_bounds(int64_t p_world_id) const {
	return from_b2_aabb(safe_world_get_bounds(p_world_id));
}

Array Box2DNative::world_get_body_events(int64_t p_world_id) const {
	b2WorldId id;
	if (!valid_world(p_world_id, id)) {
		return Array();
	}
	b2BodyEvents events = b2World_GetBodyEvents(id);
	Array out;
	for (int i = 0; i < events.moveCount; ++i) {
		const b2BodyMoveEvent &ev = events.moveEvents[i];
		Dictionary d;
		d["body_id"] = pack_body_id(ev.bodyId);
		d["transform"] = from_b2_world_transform(ev.transform);
		d["fell_asleep"] = ev.fellAsleep;
		d["user_data"] = static_cast<int64_t>(reinterpret_cast<intptr_t>(ev.userData));
		out.push_back(d);
	}
	return out;
}

Dictionary Box2DNative::world_get_sensor_events(int64_t p_world_id) const {
	Dictionary out;
	Array begin_arr;
	Array end_arr;
	b2WorldId id;
	if (valid_world(p_world_id, id)) {
		b2SensorEvents events = b2World_GetSensorEvents(id);
		for (int i = 0; i < events.beginCount; ++i) {
			Dictionary d;
			d["sensor_shape_id"] = pack_shape_id(events.beginEvents[i].sensorShapeId);
			d["visitor_shape_id"] = pack_shape_id(events.beginEvents[i].visitorShapeId);
			begin_arr.push_back(d);
		}
		for (int i = 0; i < events.endCount; ++i) {
			Dictionary d;
			d["sensor_shape_id"] = pack_shape_id(events.endEvents[i].sensorShapeId);
			d["visitor_shape_id"] = pack_shape_id(events.endEvents[i].visitorShapeId);
			end_arr.push_back(d);
		}
	}
	out["begin_events"] = begin_arr;
	out["end_events"] = end_arr;
	return out;
}

Dictionary Box2DNative::world_get_contact_events(int64_t p_world_id) const {
	Dictionary out;
	Array begin_arr;
	Array end_arr;
	Array hit_arr;
	b2WorldId id;
	if (valid_world(p_world_id, id)) {
		b2ContactEvents events = b2World_GetContactEvents(id);
		for (int i = 0; i < events.beginCount; ++i) {
			Dictionary d;
			d["shape_id_a"] = pack_shape_id(events.beginEvents[i].shapeIdA);
			d["shape_id_b"] = pack_shape_id(events.beginEvents[i].shapeIdB);
			d["contact_id"] = pack_contact_id(events.beginEvents[i].contactId);
			begin_arr.push_back(d);
		}
		for (int i = 0; i < events.endCount; ++i) {
			Dictionary d;
			d["shape_id_a"] = pack_shape_id(events.endEvents[i].shapeIdA);
			d["shape_id_b"] = pack_shape_id(events.endEvents[i].shapeIdB);
			d["contact_id"] = pack_contact_id(events.endEvents[i].contactId);
			end_arr.push_back(d);
		}
		for (int i = 0; i < events.hitCount; ++i) {
			Dictionary d;
			d["shape_id_a"] = pack_shape_id(events.hitEvents[i].shapeIdA);
			d["shape_id_b"] = pack_shape_id(events.hitEvents[i].shapeIdB);
			d["contact_id"] = pack_contact_id(events.hitEvents[i].contactId);
			d["point"] = from_b2_pos(events.hitEvents[i].point);
			d["normal"] = from_b2_vec2(events.hitEvents[i].normal);
			d["approach_speed"] = events.hitEvents[i].approachSpeed;
			hit_arr.push_back(d);
		}
	}
	out["begin_events"] = begin_arr;
	out["end_events"] = end_arr;
	out["hit_events"] = hit_arr;
	return out;
}

Array Box2DNative::world_get_joint_events(int64_t p_world_id) const {
	b2WorldId id;
	if (!valid_world(p_world_id, id)) {
		return Array();
	}
	b2JointEvents events = b2World_GetJointEvents(id);
	Array out;
	for (int i = 0; i < events.count; ++i) {
		Dictionary d;
		d["joint_id"] = pack_joint_id(events.jointEvents[i].jointId);
		d["user_data"] = static_cast<int64_t>(reinterpret_cast<intptr_t>(events.jointEvents[i].userData));
		out.push_back(d);
	}
	return out;
}

Dictionary Box2DNative::world_overlap_aabb(int64_t p_world_id, const Vector2 &p_origin, const Rect2 &p_aabb, const Dictionary &p_filter, int32_t p_max_results) const {
	Dictionary out;
	b2WorldId id;
	if (!valid_world(p_world_id, id)) {
		out["shape_ids"] = PackedInt64Array();
		out["node_visits"] = 0;
		out["leaf_visits"] = 0;
		return out;
	}
	OverlapCollectContext ctx;
	ctx.max_results = p_max_results;
	b2QueryFilter filter = dict_to_query_filter(p_filter);
	b2TreeStats stats = b2World_OverlapAABB(id, to_b2_pos(p_origin), to_b2_aabb(p_aabb), filter, overlap_collect_cb, &ctx);
	out["shape_ids"] = ctx.shape_ids;
	out["node_visits"] = stats.nodeVisits;
	out["leaf_visits"] = stats.leafVisits;
	return out;
}

Dictionary Box2DNative::world_overlap_shape(int64_t p_world_id, const Vector2 &p_origin, const Dictionary &p_proxy, const Dictionary &p_filter, int32_t p_max_results) const {
	Dictionary out;
	b2WorldId id;
	b2ShapeProxy proxy = dict_to_shape_proxy(p_proxy);
	if (!valid_world(p_world_id, id) || proxy.count <= 0) {
		out["shape_ids"] = PackedInt64Array();
		out["node_visits"] = 0;
		out["leaf_visits"] = 0;
		return out;
	}
	OverlapCollectContext ctx;
	ctx.max_results = p_max_results;
	b2QueryFilter filter = dict_to_query_filter(p_filter);
	b2TreeStats stats = b2World_OverlapShape(id, to_b2_pos(p_origin), &proxy, filter, overlap_collect_cb, &ctx);
	out["shape_ids"] = ctx.shape_ids;
	out["node_visits"] = stats.nodeVisits;
	out["leaf_visits"] = stats.leafVisits;
	return out;
}

Dictionary Box2DNative::world_cast_ray(int64_t p_world_id, const Vector2 &p_origin, const Vector2 &p_translation, const Dictionary &p_filter, int32_t p_max_results) const {
	Dictionary out;
	b2WorldId id;
	if (!valid_world(p_world_id, id)) {
		out["hits"] = Array();
		out["node_visits"] = 0;
		out["leaf_visits"] = 0;
		return out;
	}
	CastCollectContext ctx;
	ctx.max_results = p_max_results;
	b2QueryFilter filter = dict_to_query_filter(p_filter);
	b2TreeStats stats = b2World_CastRay(id, to_b2_pos(p_origin), to_b2_vec2(p_translation), filter, cast_collect_cb, &ctx);
	out["hits"] = ctx.hits;
	out["node_visits"] = stats.nodeVisits;
	out["leaf_visits"] = stats.leafVisits;
	return out;
}

Dictionary Box2DNative::world_cast_ray_closest(int64_t p_world_id, const Vector2 &p_origin, const Vector2 &p_translation, const Dictionary &p_filter) const {
	b2WorldId id;
	if (!valid_world(p_world_id, id)) {
		b2RayResult empty{};
		return ray_result_to_dict(empty);
	}
	b2QueryFilter filter = dict_to_query_filter(p_filter);
	b2RayResult res = b2World_CastRayClosest(id, to_b2_pos(p_origin), to_b2_vec2(p_translation), filter);
	return ray_result_to_dict(res);
}

Dictionary Box2DNative::world_cast_shape(int64_t p_world_id, const Vector2 &p_origin, const Dictionary &p_proxy, const Vector2 &p_translation, const Dictionary &p_filter, int32_t p_max_results) const {
	Dictionary out;
	b2WorldId id;
	b2ShapeProxy proxy = dict_to_shape_proxy(p_proxy);
	if (!valid_world(p_world_id, id) || proxy.count <= 0) {
		out["hits"] = Array();
		out["node_visits"] = 0;
		out["leaf_visits"] = 0;
		return out;
	}
	CastCollectContext ctx;
	ctx.max_results = p_max_results;
	b2QueryFilter filter = dict_to_query_filter(p_filter);
	b2TreeStats stats = b2World_CastShape(id, to_b2_pos(p_origin), &proxy, to_b2_vec2(p_translation), filter, cast_collect_cb, &ctx);
	out["hits"] = ctx.hits;
	out["node_visits"] = stats.nodeVisits;
	out["leaf_visits"] = stats.leafVisits;
	return out;
}

float Box2DNative::world_cast_mover(int64_t p_world_id, const Vector2 &p_origin, const Dictionary &p_mover, const Vector2 &p_translation, const Dictionary &p_filter) const {
	b2WorldId id;
	if (!valid_world(p_world_id, id)) {
		return 1.0f;
	}
	b2Capsule mover = dict_to_capsule(p_mover);
	b2QueryFilter filter = dict_to_query_filter(p_filter);
	return b2World_CastMover(id, to_b2_pos(p_origin), &mover, to_b2_vec2(p_translation), filter);
}

Array Box2DNative::world_collide_mover(int64_t p_world_id, const Vector2 &p_origin, const Dictionary &p_mover, const Dictionary &p_filter, int32_t p_max_planes) const {
	b2WorldId id;
	if (!valid_world(p_world_id, id)) {
		return Array();
	}
	b2Capsule mover = dict_to_capsule(p_mover);
	b2QueryFilter filter = dict_to_query_filter(p_filter);
	MoverPlaneCollectContext ctx;
	ctx.max_planes = p_max_planes;
	b2World_CollideMover(id, to_b2_pos(p_origin), &mover, filter, mover_plane_collect_cb, &ctx);
	return ctx.planes;
}

void Box2DNative::world_enable_sleeping(int64_t p_world_id, bool p_flag) {
	b2WorldId id;
	if (valid_world(p_world_id, id)) {
		b2World_EnableSleeping(id, p_flag);
	}
}

bool Box2DNative::world_is_sleeping_enabled(int64_t p_world_id) const {
	return safe_world_is_sleeping_enabled(p_world_id);
}

void Box2DNative::world_enable_continuous(int64_t p_world_id, bool p_flag) {
	b2WorldId id;
	if (valid_world(p_world_id, id)) {
		b2World_EnableContinuous(id, p_flag);
	}
}

bool Box2DNative::world_is_continuous_enabled(int64_t p_world_id) const {
	return safe_world_is_continuous_enabled(p_world_id);
}

void Box2DNative::world_set_restitution_threshold(int64_t p_world_id, float p_value) {
	b2WorldId id;
	if (valid_world(p_world_id, id)) {
		b2World_SetRestitutionThreshold(id, p_value);
	}
}

float Box2DNative::world_get_restitution_threshold(int64_t p_world_id) const {
	return safe_world_get_restitution_threshold(p_world_id);
}

void Box2DNative::world_set_restitution_iterations(int64_t p_world_id, int32_t p_iterations) {
	b2WorldId id;
	if (valid_world(p_world_id, id)) {
		b2World_SetRestitutionIterations(id, p_iterations);
	}
}

int32_t Box2DNative::world_get_restitution_iterations(int64_t p_world_id) const {
	return safe_world_get_restitution_iterations(p_world_id);
}

void Box2DNative::world_enable_restitution_propagation(int64_t p_world_id, bool p_flag) {
	b2WorldId id;
	if (valid_world(p_world_id, id)) {
		b2World_EnableRestitutionPropagation(id, p_flag);
	}
}

bool Box2DNative::world_is_restitution_propagation_enabled(int64_t p_world_id) const {
	return safe_world_is_restitution_propagation_enabled(p_world_id);
}

void Box2DNative::world_set_hit_event_threshold(int64_t p_world_id, float p_value) {
	b2WorldId id;
	if (valid_world(p_world_id, id)) {
		b2World_SetHitEventThreshold(id, p_value);
	}
}

float Box2DNative::world_get_hit_event_threshold(int64_t p_world_id) const {
	return safe_world_get_hit_event_threshold(p_world_id);
}

void Box2DNative::world_set_gravity(int64_t p_world_id, const Vector2 &p_gravity) {
	b2WorldId id;
	if (valid_world(p_world_id, id)) {
		b2World_SetGravity(id, to_b2_vec2(p_gravity));
	}
}

Vector2 Box2DNative::world_get_gravity(int64_t p_world_id) const {
	return from_b2_vec2(safe_world_get_gravity(p_world_id));
}

void Box2DNative::world_explode(int64_t p_world_id, const Dictionary &p_explosion_def) {
	b2WorldId id;
	if (valid_world(p_world_id, id)) {
		b2ExplosionDef def = dict_to_explosion_def(p_explosion_def);
		b2World_Explode(id, &def);
	}
}

void Box2DNative::world_set_contact_tuning(int64_t p_world_id, float p_hertz, float p_damping_ratio, float p_push_speed) {
	b2WorldId id;
	if (valid_world(p_world_id, id)) {
		b2World_SetContactTuning(id, p_hertz, p_damping_ratio, p_push_speed);
	}
}

Dictionary Box2DNative::world_get_contact_tuning(int64_t p_world_id) const {
	Dictionary d;
	float hertz = 0.0f;
	float damping = 0.0f;
	float push_speed = 0.0f;
	b2WorldId id;
	if (valid_world(p_world_id, id)) {
		b2World_GetContactTuning(id, &hertz, &damping, &push_speed);
	}
	d["hertz"] = hertz;
	d["damping_ratio"] = damping;
	d["push_speed"] = push_speed;
	return d;
}

void Box2DNative::world_set_contact_recycle_distance(int64_t p_world_id, float p_distance) {
	b2WorldId id;
	if (valid_world(p_world_id, id)) {
		b2World_SetContactRecycleDistance(id, p_distance);
	}
}

float Box2DNative::world_get_contact_recycle_distance(int64_t p_world_id) const {
	return safe_world_get_contact_recycle_distance(p_world_id);
}

void Box2DNative::world_set_max_linear_speed(int64_t p_world_id, float p_max_speed) {
	b2WorldId id;
	if (valid_world(p_world_id, id)) {
		b2World_SetMaxLinearSpeed(id, p_max_speed);
	}
}

float Box2DNative::world_get_max_linear_speed(int64_t p_world_id) const {
	return safe_world_get_max_linear_speed(p_world_id);
}

void Box2DNative::world_enable_warm_starting(int64_t p_world_id, bool p_flag) {
	b2WorldId id;
	if (valid_world(p_world_id, id)) {
		b2World_EnableWarmStarting(id, p_flag);
	}
}

bool Box2DNative::world_is_warm_starting_enabled(int64_t p_world_id) const {
	return safe_world_is_warm_starting_enabled(p_world_id);
}

void Box2DNative::world_enable_sse2_fallback(int64_t p_world_id, bool p_flag) {
	b2WorldId id;
	if (valid_world(p_world_id, id)) {
		b2World_EnableSSE2Fallback(id, p_flag);
	}
}

int32_t Box2DNative::world_get_awake_body_count(int64_t p_world_id) const {
	return safe_world_get_awake_body_count(p_world_id);
}

Dictionary Box2DNative::world_get_profile(int64_t p_world_id) const {
	b2WorldId id;
	if (!valid_world(p_world_id, id)) {
		b2Profile empty{};
		return profile_to_dict(empty);
	}
	return profile_to_dict(b2World_GetProfile(id));
}

Dictionary Box2DNative::world_get_counters(int64_t p_world_id) const {
	b2WorldId id;
	if (!valid_world(p_world_id, id)) {
		b2Counters empty{};
		return counters_to_dict(empty);
	}
	return counters_to_dict(b2World_GetCounters(id));
}

Dictionary Box2DNative::world_get_max_capacity(int64_t p_world_id) const {
	b2WorldId id;
	if (!valid_world(p_world_id, id)) {
		b2Capacity empty{};
		return capacity_to_dict(empty);
	}
	return capacity_to_dict(b2World_GetMaxCapacity(id));
}

void Box2DNative::world_set_user_data(int64_t p_world_id, int64_t p_user_data) {
	safe_world_set_user_data(p_world_id, p_user_data);
}

int64_t Box2DNative::world_get_user_data(int64_t p_world_id) const {
	return safe_world_get_user_data(p_world_id);
}

void Box2DNative::world_set_worker_count(int64_t p_world_id, int32_t p_count) {
	b2WorldId id;
	if (valid_world(p_world_id, id)) {
		b2World_SetWorkerCount(id, p_count < 1 ? 1 : p_count);
	}
}

int32_t Box2DNative::world_get_worker_count(int64_t p_world_id) const {
	return safe_world_get_worker_count(p_world_id);
}

void Box2DNative::world_dump_memory_stats(int64_t p_world_id) const {
	b2WorldId id;
	if (valid_world(p_world_id, id)) {
		b2World_DumpMemoryStats(id);
	}
}

void Box2DNative::world_rebuild_static_tree(int64_t p_world_id) {
	b2WorldId id;
	if (valid_world(p_world_id, id)) {
		b2World_RebuildStaticTree(id);
	}
}

int64_t Box2DNative::world_get_state_hash(int64_t p_world_id) const {
	return static_cast<int64_t>(safe_world_get_state_hash(p_world_id));
}

PackedByteArray Box2DNative::world_get_snapshot(int64_t p_world_id) const {
	b2WorldId id;
	if (!valid_world(p_world_id, id)) {
		return PackedByteArray();
	}
	int size = b2World_GetSnapshot(id, nullptr, 0);
	if (size <= 0) {
		return PackedByteArray();
	}
	PackedByteArray buf;
	buf.resize(size);
	int written = b2World_GetSnapshot(id, buf.ptrw(), size);
	if (written <= 0) {
		return PackedByteArray();
	}
	buf.resize(written);
	return buf;
}

bool Box2DNative::world_restore_from_snapshot(int64_t p_world_id, const PackedByteArray &p_image) {
	b2WorldId id;
	if (!valid_world(p_world_id, id) || p_image.is_empty()) {
		return false;
	}
	return b2World_RestoreFromSnapshot(id, p_image.ptr(), static_cast<int>(p_image.size()));
}

int64_t Box2DNative::world_create_from_snapshot(const PackedByteArray &p_image, int32_t p_worker_count) {
	if (p_image.is_empty()) {
		return 0;
	}
	b2WorldId id = b2CreateWorldFromSnapshot(p_image.ptr(), static_cast<int>(p_image.size()), p_worker_count < 1 ? 1 : p_worker_count);
	return pack_world_id(id);
}
