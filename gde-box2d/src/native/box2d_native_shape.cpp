#include "box2d_native.h"

using namespace box2d_native;

// --- Shape API ---

int64_t Box2DNative::shape_create_circle(int64_t p_body_id, const Dictionary &p_def, const Dictionary &p_circle) {
	b2BodyId bid;
	if (!valid_body(p_body_id, bid)) {
		return 0;
	}
	b2ShapeDef def = dict_to_shape_def(p_def);
	b2Circle circle = dict_to_circle(p_circle);
	return pack_shape_id(b2CreateCircleShape(bid, &def, &circle));
}

int64_t Box2DNative::shape_create_segment(int64_t p_body_id, const Dictionary &p_def, const Dictionary &p_segment) {
	b2BodyId bid;
	if (!valid_body(p_body_id, bid)) {
		return 0;
	}
	b2ShapeDef def = dict_to_shape_def(p_def);
	b2Segment seg = dict_to_segment(p_segment);
	return pack_shape_id(b2CreateSegmentShape(bid, &def, &seg));
}

int64_t Box2DNative::shape_create_chain_segment(int64_t p_body_id, const Dictionary &p_def, const Dictionary &p_chain_segment) {
	b2BodyId bid;
	if (!valid_body(p_body_id, bid)) {
		return 0;
	}
	b2ShapeDef def = dict_to_shape_def(p_def);
	b2ChainSegment seg = dict_to_chain_segment(p_chain_segment);
	return pack_shape_id(b2CreateChainSegmentShape(bid, &def, &seg));
}

int64_t Box2DNative::shape_create_capsule(int64_t p_body_id, const Dictionary &p_def, const Dictionary &p_capsule) {
	b2BodyId bid;
	if (!valid_body(p_body_id, bid)) {
		return 0;
	}
	b2ShapeDef def = dict_to_shape_def(p_def);
	b2Capsule cap = dict_to_capsule(p_capsule);
	return pack_shape_id(b2CreateCapsuleShape(bid, &def, &cap));
}

int64_t Box2DNative::shape_create_polygon(int64_t p_body_id, const Dictionary &p_def, const Dictionary &p_polygon) {
	b2BodyId bid;
	if (!valid_body(p_body_id, bid)) {
		return 0;
	}
	b2Polygon poly = dict_to_polygon(p_polygon);
	if (poly.count < 3 || poly.count > B2_MAX_POLYGON_VERTICES) {
		return 0;
	}
	b2ShapeDef def = dict_to_shape_def(p_def);
	return pack_shape_id(b2CreatePolygonShape(bid, &def, &poly));
}

void Box2DNative::shape_destroy(int64_t p_shape_id, bool p_update_body_mass) {
	b2ShapeId id;
	if (valid_shape(p_shape_id, id)) {
		b2DestroyShape(id, p_update_body_mass);
	}
}

bool Box2DNative::shape_is_valid(int64_t p_shape_id) const {
	b2ShapeId id;
	return valid_shape(p_shape_id, id);
}

int32_t Box2DNative::shape_get_type(int64_t p_shape_id) const {
	return safe_shape_get_type(p_shape_id);
}

int64_t Box2DNative::shape_get_body(int64_t p_shape_id) const {
	return safe_shape_get_body(p_shape_id);
}

int64_t Box2DNative::shape_get_world(int64_t p_shape_id) const {
	return safe_shape_get_world(p_shape_id);
}

bool Box2DNative::shape_is_sensor(int64_t p_shape_id) const {
	return safe_shape_is_sensor(p_shape_id);
}

void Box2DNative::shape_set_user_data(int64_t p_shape_id, int64_t p_user_data) {
	b2ShapeId id;
	if (valid_shape(p_shape_id, id)) {
		b2Shape_SetUserData(id, reinterpret_cast<void *>(static_cast<intptr_t>(p_user_data)));
	}
}

int64_t Box2DNative::shape_get_user_data(int64_t p_shape_id) const {
	b2ShapeId id;
	if (!valid_shape(p_shape_id, id)) {
		return 0;
	}
	return static_cast<int64_t>(reinterpret_cast<intptr_t>(b2Shape_GetUserData(id)));
}

void Box2DNative::shape_set_density(int64_t p_shape_id, float p_density, bool p_update_body_mass) {
	b2ShapeId id;
	if (valid_shape(p_shape_id, id)) {
		b2Shape_SetDensity(id, p_density, p_update_body_mass);
	}
}

float Box2DNative::shape_get_density(int64_t p_shape_id) const {
	return safe_shape_get_density(p_shape_id);
}

void Box2DNative::shape_set_friction(int64_t p_shape_id, float p_friction) {
	b2ShapeId id;
	if (valid_shape(p_shape_id, id)) {
		b2Shape_SetFriction(id, p_friction);
	}
}

float Box2DNative::shape_get_friction(int64_t p_shape_id) const {
	return safe_shape_get_friction(p_shape_id);
}

void Box2DNative::shape_set_restitution(int64_t p_shape_id, float p_restitution) {
	b2ShapeId id;
	if (valid_shape(p_shape_id, id)) {
		b2Shape_SetRestitution(id, p_restitution);
	}
}

float Box2DNative::shape_get_restitution(int64_t p_shape_id) const {
	return safe_shape_get_restitution(p_shape_id);
}

void Box2DNative::shape_set_user_material(int64_t p_shape_id, int64_t p_material) {
	b2ShapeId id;
	if (valid_shape(p_shape_id, id)) {
		b2Shape_SetUserMaterial(id, static_cast<uint64_t>(p_material));
	}
}

int64_t Box2DNative::shape_get_user_material(int64_t p_shape_id) const {
	return static_cast<int64_t>(safe_shape_get_user_material(p_shape_id));
}

void Box2DNative::shape_set_surface_material(int64_t p_shape_id, const Dictionary &p_material) {
	b2ShapeId id;
	if (valid_shape(p_shape_id, id)) {
		b2SurfaceMaterial mat = dict_to_surface_material(p_material);
		b2Shape_SetSurfaceMaterial(id, &mat);
	}
}

Dictionary Box2DNative::shape_get_surface_material(int64_t p_shape_id) const {
	b2ShapeId id;
	if (!valid_shape(p_shape_id, id)) {
		return surface_material_to_dict(b2DefaultSurfaceMaterial());
	}
	return surface_material_to_dict(b2Shape_GetSurfaceMaterial(id));
}

Dictionary Box2DNative::shape_get_filter(int64_t p_shape_id) const {
	b2ShapeId id;
	if (!valid_shape(p_shape_id, id)) {
		return filter_to_dict(b2DefaultFilter());
	}
	return filter_to_dict(b2Shape_GetFilter(id));
}

void Box2DNative::shape_set_filter(int64_t p_shape_id, const Dictionary &p_filter) {
	b2ShapeId id;
	if (valid_shape(p_shape_id, id)) {
		b2Shape_SetFilter(id, dict_to_filter(p_filter));
	}
}

void Box2DNative::shape_enable_sensor_events(int64_t p_shape_id, bool p_flag) {
	b2ShapeId id;
	if (valid_shape(p_shape_id, id)) {
		b2Shape_EnableSensorEvents(id, p_flag);
	}
}

bool Box2DNative::shape_are_sensor_events_enabled(int64_t p_shape_id) const {
	b2ShapeId id;
	return valid_shape(p_shape_id, id) ? b2Shape_AreSensorEventsEnabled(id) : false;
}

void Box2DNative::shape_enable_contact_events(int64_t p_shape_id, bool p_flag) {
	b2ShapeId id;
	if (valid_shape(p_shape_id, id)) {
		b2Shape_EnableContactEvents(id, p_flag);
	}
}

bool Box2DNative::shape_are_contact_events_enabled(int64_t p_shape_id) const {
	b2ShapeId id;
	return valid_shape(p_shape_id, id) ? b2Shape_AreContactEventsEnabled(id) : false;
}

void Box2DNative::shape_enable_pre_solve_events(int64_t p_shape_id, bool p_flag) {
	b2ShapeId id;
	if (valid_shape(p_shape_id, id)) {
		b2Shape_EnablePreSolveEvents(id, p_flag);
	}
}

bool Box2DNative::shape_are_pre_solve_events_enabled(int64_t p_shape_id) const {
	b2ShapeId id;
	return valid_shape(p_shape_id, id) ? b2Shape_ArePreSolveEventsEnabled(id) : false;
}

void Box2DNative::shape_enable_hit_events(int64_t p_shape_id, bool p_flag) {
	b2ShapeId id;
	if (valid_shape(p_shape_id, id)) {
		b2Shape_EnableHitEvents(id, p_flag);
	}
}

bool Box2DNative::shape_are_hit_events_enabled(int64_t p_shape_id) const {
	b2ShapeId id;
	return valid_shape(p_shape_id, id) ? b2Shape_AreHitEventsEnabled(id) : false;
}

bool Box2DNative::shape_test_point(int64_t p_shape_id, const Vector2 &p_point) const {
	b2ShapeId id;
	return valid_shape(p_shape_id, id) ? b2Shape_TestPoint(id, to_b2_pos(p_point)) : false;
}

Dictionary Box2DNative::shape_cast_ray(int64_t p_shape_id, const Vector2 &p_origin, const Vector2 &p_translation) const {
	b2ShapeId id;
	if (!valid_shape(p_shape_id, id)) {
		b2WorldCastOutput empty{};
		return world_cast_output_to_dict(empty);
	}
	return world_cast_output_to_dict(b2Shape_CastRay(id, to_b2_pos(p_origin), to_b2_vec2(p_translation)));
}

Dictionary Box2DNative::shape_get_circle(int64_t p_shape_id) const {
	b2ShapeId id;
	if (!valid_shape_of_type(p_shape_id, b2_circleShape, id)) {
		return Dictionary();
	}
	return circle_to_dict(b2Shape_GetCircle(id));
}

Dictionary Box2DNative::shape_get_segment(int64_t p_shape_id) const {
	b2ShapeId id;
	if (!valid_shape_of_type(p_shape_id, b2_segmentShape, id)) {
		return Dictionary();
	}
	return segment_to_dict(b2Shape_GetSegment(id));
}

Dictionary Box2DNative::shape_get_chain_segment(int64_t p_shape_id) const {
	b2ShapeId id;
	if (!valid_shape_of_type(p_shape_id, b2_chainSegmentShape, id)) {
		return Dictionary();
	}
	return chain_segment_to_dict(b2Shape_GetChainSegment(id));
}

Dictionary Box2DNative::shape_get_capsule(int64_t p_shape_id) const {
	b2ShapeId id;
	if (!valid_shape_of_type(p_shape_id, b2_capsuleShape, id)) {
		return Dictionary();
	}
	return capsule_to_dict(b2Shape_GetCapsule(id));
}

Dictionary Box2DNative::shape_get_polygon(int64_t p_shape_id) const {
	b2ShapeId id;
	if (!valid_shape_of_type(p_shape_id, b2_polygonShape, id)) {
		return Dictionary();
	}
	return polygon_to_dict(b2Shape_GetPolygon(id));
}

void Box2DNative::shape_set_circle(int64_t p_shape_id, const Dictionary &p_circle) {
	b2ShapeId id;
	if (valid_shape_of_type(p_shape_id, b2_circleShape, id)) {
		b2Circle c = dict_to_circle(p_circle);
		b2Shape_SetCircle(id, &c);
	}
}

void Box2DNative::shape_set_capsule(int64_t p_shape_id, const Dictionary &p_capsule) {
	b2ShapeId id;
	if (valid_shape_of_type(p_shape_id, b2_capsuleShape, id)) {
		b2Capsule c = dict_to_capsule(p_capsule);
		b2Shape_SetCapsule(id, &c);
	}
}

void Box2DNative::shape_set_segment(int64_t p_shape_id, const Dictionary &p_segment) {
	b2ShapeId id;
	if (valid_shape_of_type(p_shape_id, b2_segmentShape, id)) {
		b2Segment s = dict_to_segment(p_segment);
		b2Shape_SetSegment(id, &s);
	}
}

void Box2DNative::shape_set_polygon(int64_t p_shape_id, const Dictionary &p_polygon) {
	b2ShapeId id;
	if (valid_shape_of_type(p_shape_id, b2_polygonShape, id)) {
		b2Polygon p = dict_to_polygon(p_polygon);
		if (p.count >= 3 && p.count <= B2_MAX_POLYGON_VERTICES) {
			b2Shape_SetPolygon(id, &p);
		}
	}
}

void Box2DNative::shape_set_chain_segment(int64_t p_shape_id, const Dictionary &p_chain_segment) {
	b2ShapeId id;
	if (valid_shape_of_type(p_shape_id, b2_chainSegmentShape, id)) {
		b2ChainSegment cs = dict_to_chain_segment(p_chain_segment);
		b2Shape_SetChainSegment(id, &cs);
	}
}

int64_t Box2DNative::shape_get_parent_chain(int64_t p_shape_id) const {
	return safe_shape_get_parent_chain(p_shape_id);
}

int32_t Box2DNative::shape_get_contact_capacity(int64_t p_shape_id) const {
	b2ShapeId id;
	return valid_shape(p_shape_id, id) ? b2Shape_GetContactCapacity(id) : 0;
}

Array Box2DNative::shape_get_contact_data(int64_t p_shape_id) const {
	Array out;
	b2ShapeId id;
	if (!valid_shape(p_shape_id, id)) {
		return out;
	}
	int cap = b2Shape_GetContactCapacity(id);
	if (cap <= 0) {
		return out;
	}
	std::vector<b2ContactData> contacts(static_cast<size_t>(cap));
	int count = b2Shape_GetContactData(id, contacts.data(), cap);
	for (int i = 0; i < count; ++i) {
		out.push_back(contact_data_to_dict(contacts[static_cast<size_t>(i)]));
	}
	return out;
}

int32_t Box2DNative::shape_get_sensor_capacity(int64_t p_shape_id) const {
	b2ShapeId id;
	return valid_shape(p_shape_id, id) ? b2Shape_GetSensorCapacity(id) : 0;
}

PackedInt64Array Box2DNative::shape_get_sensor_data(int64_t p_shape_id) const {
	PackedInt64Array out;
	b2ShapeId id;
	if (!valid_shape(p_shape_id, id)) {
		return out;
	}
	int cap = b2Shape_GetSensorCapacity(id);
	if (cap <= 0) {
		return out;
	}
	std::vector<b2ShapeId> visitors(static_cast<size_t>(cap));
	int count = b2Shape_GetSensorData(id, visitors.data(), cap);
	out.resize(count);
	for (int i = 0; i < count; ++i) {
		out.set(i, pack_shape_id(visitors[static_cast<size_t>(i)]));
	}
	return out;
}

Rect2 Box2DNative::shape_get_bounds(int64_t p_shape_id) const {
	b2ShapeId id;
	if (!valid_shape(p_shape_id, id)) {
		return Rect2();
	}
	return from_b2_aabb(b2Shape_GetBounds(id));
}

Dictionary Box2DNative::shape_compute_mass_data(int64_t p_shape_id) const {
	b2ShapeId id;
	if (!valid_shape(p_shape_id, id)) {
		b2MassData empty{};
		return mass_data_to_dict(empty);
	}
	return mass_data_to_dict(b2Shape_ComputeMassData(id));
}

Vector2 Box2DNative::shape_get_closest_point(int64_t p_shape_id, const Vector2 &p_target) const {
	b2ShapeId id;
	if (!valid_shape(p_shape_id, id)) {
		return Vector2();
	}
	return from_b2_pos(b2Shape_GetClosestPoint(id, to_b2_pos(p_target)));
}

void Box2DNative::shape_apply_wind(int64_t p_shape_id, const Vector2 &p_wind, float p_drag, float p_lift, bool p_wake) {
	b2ShapeId id;
	if (valid_shape(p_shape_id, id)) {
		b2Shape_ApplyWind(id, to_b2_vec2(p_wind), p_drag, p_lift, p_wake);
	}
}

// --- Chain API ---

int64_t Box2DNative::chain_create(int64_t p_body_id, const Dictionary &p_def) {
	b2BodyId bid;
	if (!valid_body(p_body_id, bid) || !p_def.has("points")) {
		return 0;
	}
	PackedVector2Array pts = p_def["points"];
	bool is_loop = dict_bool(p_def, "is_loop", false);
	int min_pts = is_loop ? 3 : 2;
	if (pts.size() < min_pts) {
		return 0;
	}
	std::vector<b2Vec2> b2pts(static_cast<size_t>(pts.size()));
	for (int i = 0; i < pts.size(); ++i) {
		b2pts[static_cast<size_t>(i)] = to_b2_vec2(pts[i]);
	}

	b2ChainDef def = b2DefaultChainDef();
	def.userData = reinterpret_cast<void *>(static_cast<intptr_t>(dict_int64(p_def, "user_data", 0)));
	def.points = b2pts.data();
	def.pointCount = static_cast<int>(b2pts.size());
	def.ghost1 = to_b2_vec2(dict_vec2(p_def, "ghost1", Vector2()));
	def.ghost2 = to_b2_vec2(dict_vec2(p_def, "ghost2", Vector2()));
	def.isLoop = is_loop;
	def.enableSensorEvents = dict_bool(p_def, "enable_sensor_events", def.enableSensorEvents);
	if (p_def.has("filter")) {
		def.filter = dict_to_filter(p_def["filter"]);
	}

	std::vector<b2SurfaceMaterial> mats;
	if (p_def.has("materials")) {
		Array arr = p_def["materials"];
		if (arr.size() > 0) {
			mats.reserve(static_cast<size_t>(arr.size()));
			for (int i = 0; i < arr.size(); ++i) {
				mats.push_back(dict_to_surface_material(arr[i]));
			}
		}
	}
	if (!mats.empty()) {
		int expected_segs = is_loop ? static_cast<int>(b2pts.size()) : static_cast<int>(b2pts.size()) - 1;
		if (static_cast<int>(mats.size()) == 1 || static_cast<int>(mats.size()) == expected_segs) {
			def.materials = mats.data();
			def.materialCount = static_cast<int>(mats.size());
		}
	}

	return pack_chain_id(b2CreateChain(bid, &def));
}

void Box2DNative::chain_destroy(int64_t p_chain_id) {
	b2ChainId id;
	if (valid_chain(p_chain_id, id)) {
		b2DestroyChain(id);
	}
}

bool Box2DNative::chain_is_valid(int64_t p_chain_id) const {
	b2ChainId id;
	return valid_chain(p_chain_id, id);
}

int64_t Box2DNative::chain_get_world(int64_t p_chain_id) const {
	b2ChainId id;
	return valid_chain(p_chain_id, id) ? pack_world_id(b2Chain_GetWorld(id)) : 0;
}

int32_t Box2DNative::chain_get_segment_count(int64_t p_chain_id) const {
	b2ChainId id;
	return valid_chain(p_chain_id, id) ? b2Chain_GetSegmentCount(id) : 0;
}

PackedInt64Array Box2DNative::chain_get_segments(int64_t p_chain_id) const {
	PackedInt64Array out;
	b2ChainId id;
	if (!valid_chain(p_chain_id, id)) {
		return out;
	}
	int count = b2Chain_GetSegmentCount(id);
	if (count <= 0) {
		return out;
	}
	std::vector<b2ShapeId> segs(static_cast<size_t>(count));
	int got = b2Chain_GetSegments(id, segs.data(), count);
	out.resize(got);
	for (int i = 0; i < got; ++i) {
		out.set(i, pack_shape_id(segs[static_cast<size_t>(i)]));
	}
	return out;
}

void Box2DNative::chain_set_all_surface_materials(int64_t p_chain_id, const Dictionary &p_material) {
	b2ChainId id;
	if (valid_chain(p_chain_id, id)) {
		b2SurfaceMaterial mat = dict_to_surface_material(p_material);
		b2Chain_SetAllSurfaceMaterials(id, &mat);
	}
}

void Box2DNative::chain_set_surface_material(int64_t p_chain_id, const Dictionary &p_material, int32_t p_segment_index) {
	b2ChainId id;
	if (valid_chain(p_chain_id, id) && p_segment_index >= 0 && p_segment_index < b2Chain_GetSegmentCount(id)) {
		b2SurfaceMaterial mat = dict_to_surface_material(p_material);
		b2Chain_SetSurfaceMaterial(id, &mat, p_segment_index);
	}
}

Dictionary Box2DNative::chain_get_surface_material(int64_t p_chain_id, int32_t p_segment_index) const {
	b2ChainId id;
	if (!valid_chain(p_chain_id, id) || p_segment_index < 0 || p_segment_index >= b2Chain_GetSegmentCount(id)) {
		return surface_material_to_dict(b2DefaultSurfaceMaterial());
	}
	return surface_material_to_dict(b2Chain_GetSurfaceMaterial(id, p_segment_index));
}

// --- Contact API ---

bool Box2DNative::contact_is_valid(const PackedInt32Array &p_contact_id) const {
	b2ContactId id = unpack_contact_id(p_contact_id);
	return B2_IS_NON_NULL(id) && b2Contact_IsValid(id);
}

Dictionary Box2DNative::contact_get_data(const PackedInt32Array &p_contact_id) const {
	b2ContactId id = unpack_contact_id(p_contact_id);
	if (!B2_IS_NON_NULL(id) || !b2Contact_IsValid(id)) {
		return Dictionary();
	}
	return contact_data_to_dict(b2Contact_GetData(id));
}
