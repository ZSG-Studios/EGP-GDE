#include "box3d_native_convert.h"

#include <cstring>

namespace b3n_gd {

namespace {

static float get_f(const Dictionary &d, const char *k, float def_val) {
	return d.has(k) ? static_cast<float>(d[k]) : def_val;
}
static int get_i(const Dictionary &d, const char *k, int def_val) {
	return d.has(k) ? static_cast<int>(d[k]) : def_val;
}
static int64_t get_i64(const Dictionary &d, const char *k, int64_t def_val) {
	return d.has(k) ? static_cast<int64_t>(d[k]) : def_val;
}
static uint64_t get_u64(const Dictionary &d, const char *k, uint64_t def_val) {
	return d.has(k) ? static_cast<uint64_t>(static_cast<int64_t>(d[k])) : def_val;
}
static uint32_t get_u32(const Dictionary &d, const char *k, uint32_t def_val) {
	return d.has(k) ? static_cast<uint32_t>(static_cast<int64_t>(d[k])) : def_val;
}
static bool get_b(const Dictionary &d, const char *k, bool def_val) {
	return d.has(k) ? static_cast<bool>(d[k]) : def_val;
}
static b3Vec3 get_v3(const Dictionary &d, const char *k, b3Vec3 def_val) {
	return d.has(k) ? to_box3d(static_cast<Vector3>(d[k])) : def_val;
}
static b3Pos get_pos(const Dictionary &d, const char *k, b3Pos def_val) {
	return d.has(k) ? to_box3d_pos(static_cast<Vector3>(d[k])) : def_val;
}
static b3Quat get_quat(const Dictionary &d, const char *k, b3Quat def_val) {
	return d.has(k) ? to_box3d(static_cast<Quaternion>(d[k])) : def_val;
}
static b3Transform get_xf(const Dictionary &d, const char *k, b3Transform def_val) {
	return d.has(k) ? to_box3d(static_cast<Transform3D>(d[k])) : def_val;
}
static b3AABB get_aabb(const Dictionary &d, const char *k, b3AABB def_val) {
	return d.has(k) ? to_box3d(static_cast<AABB>(d[k])) : def_val;
}
static b3Matrix3 get_mat3(const Dictionary &d, const char *k, b3Matrix3 def_val) {
	return d.has(k) ? to_box3d(static_cast<Basis>(d[k])) : def_val;
}
static std::string get_str(const Dictionary &d, const char *k) {
	if (!d.has(k)) return {};
	CharString cs = static_cast<String>(d[k]).utf8();
	return std::string(cs.get_data(), static_cast<size_t>(cs.length()));
}

} // namespace

PackedInt32Array contact_id_to_gd(b3n::PackedContactId id) {
	PackedInt32Array arr;
	arr.resize(3);
	arr.set(0, id.v[0]);
	arr.set(1, id.v[1]);
	arr.set(2, id.v[2]);
	return arr;
}

b3n::PackedContactId gd_to_contact_id(const PackedInt32Array &arr) {
	b3n::PackedContactId out;
	if (arr.size() >= 3) {
		out.v[0] = arr[0];
		out.v[1] = arr[1];
		out.v[2] = arr[2];
	}
	return out;
}

std::vector<b3Vec3> gd_to_vec3_list(const PackedVector3Array &arr) {
	std::vector<b3Vec3> out;
	int n = static_cast<int>(arr.size());
	out.reserve(static_cast<size_t>(n));
	for (int i = 0; i < n; ++i) out.push_back(to_box3d(arr[i]));
	return out;
}

PackedVector3Array vec3_list_to_gd(const std::vector<b3Vec3> &list) {
	PackedVector3Array out;
	out.resize(static_cast<int64_t>(list.size()));
	for (size_t i = 0; i < list.size(); ++i) out.set(static_cast<int64_t>(i), to_godot(list[i]));
	return out;
}

std::vector<int32_t> gd_to_int32_list(const PackedInt32Array &arr) {
	std::vector<int32_t> out;
	int n = static_cast<int>(arr.size());
	out.resize(static_cast<size_t>(n));
	if (n > 0) std::memcpy(out.data(), arr.ptr(), static_cast<size_t>(n) * sizeof(int32_t));
	return out;
}

PackedInt32Array int32_list_to_gd(const std::vector<int32_t> &list) {
	PackedInt32Array out;
	out.resize(static_cast<int64_t>(list.size()));
	if (!list.empty()) std::memcpy(out.ptrw(), list.data(), list.size() * sizeof(int32_t));
	return out;
}

std::vector<int64_t> gd_to_int64_list(const PackedInt64Array &arr) {
	std::vector<int64_t> out;
	int n = static_cast<int>(arr.size());
	out.resize(static_cast<size_t>(n));
	if (n > 0) std::memcpy(out.data(), arr.ptr(), static_cast<size_t>(n) * sizeof(int64_t));
	return out;
}

PackedInt64Array int64_list_to_gd(const std::vector<int64_t> &list) {
	PackedInt64Array out;
	out.resize(static_cast<int64_t>(list.size()));
	if (!list.empty()) std::memcpy(out.ptrw(), list.data(), list.size() * sizeof(int64_t));
	return out;
}

std::vector<float> gd_to_float_list(const PackedFloat32Array &arr) {
	std::vector<float> out;
	int n = static_cast<int>(arr.size());
	out.resize(static_cast<size_t>(n));
	if (n > 0) std::memcpy(out.data(), arr.ptr(), static_cast<size_t>(n) * sizeof(float));
	return out;
}

PackedFloat32Array float_list_to_gd(const std::vector<float> &list) {
	PackedFloat32Array out;
	out.resize(static_cast<int64_t>(list.size()));
	if (!list.empty()) std::memcpy(out.ptrw(), list.data(), list.size() * sizeof(float));
	return out;
}

std::vector<uint8_t> gd_to_byte_list(const PackedByteArray &arr) {
	std::vector<uint8_t> out;
	int n = static_cast<int>(arr.size());
	out.resize(static_cast<size_t>(n));
	if (n > 0) std::memcpy(out.data(), arr.ptr(), static_cast<size_t>(n));
	return out;
}

PackedByteArray byte_list_to_gd(const std::vector<uint8_t> &list) {
	PackedByteArray out;
	out.resize(static_cast<int64_t>(list.size()));
	if (!list.empty()) std::memcpy(out.ptrw(), list.data(), list.size());
	return out;
}

Dictionary version_to_dict(const b3Version &v) {
	Dictionary d;
	d["major"] = v.major;
	d["minor"] = v.minor;
	d["revision"] = v.revision;
	return d;
}

Dictionary capacity_to_dict(const b3Capacity &c) {
	Dictionary d;
	d["static_shape_count"] = c.staticShapeCount;
	d["dynamic_shape_count"] = c.dynamicShapeCount;
	d["static_body_count"] = c.staticBodyCount;
	d["dynamic_body_count"] = c.dynamicBodyCount;
	d["contact_count"] = c.contactCount;
	return d;
}

b3Capacity dict_to_capacity(const Dictionary &d) {
	b3Capacity c = {};
	c.staticShapeCount = get_i(d, "static_shape_count", 0);
	c.dynamicShapeCount = get_i(d, "dynamic_shape_count", 0);
	c.staticBodyCount = get_i(d, "static_body_count", 0);
	c.dynamicBodyCount = get_i(d, "dynamic_body_count", 0);
	c.contactCount = get_i(d, "contact_count", 0);
	return c;
}

Dictionary world_def_to_dict(const b3WorldDef &def) {
	Dictionary d;
	d["gravity"] = to_godot(def.gravity);
	d["restitution_threshold"] = def.restitutionThreshold;
	d["restitution_iterations"] = def.restitutionIterations;
	d["enable_restitution_propagation"] = def.enableRestitutionPropagation;
	d["hit_event_threshold"] = def.hitEventThreshold;
	d["contact_hertz"] = def.contactHertz;
	d["contact_damping_ratio"] = def.contactDampingRatio;
	d["contact_speed"] = def.contactSpeed;
	d["maximum_linear_speed"] = def.maximumLinearSpeed;
	d["isotropic_inertia_tolerance"] = def.isotropicInertiaTolerance;
	d["enable_sleep"] = def.enableSleep;
	d["enable_continuous"] = def.enableContinuous;
	d["worker_count"] = static_cast<int32_t>(def.workerCount);
	d["user_data"] = static_cast<int64_t>(reinterpret_cast<uintptr_t>(def.userData));
	d["capacity"] = capacity_to_dict(def.capacity);
	return d;
}

b3WorldDef dict_to_world_def(const Dictionary &d) {
	b3WorldDef def = b3DefaultWorldDef();
	if (d.is_empty()) return def;
	def.gravity = get_v3(d, "gravity", def.gravity);
	def.restitutionThreshold = get_f(d, "restitution_threshold", def.restitutionThreshold);
	def.restitutionIterations = get_i(d, "restitution_iterations", def.restitutionIterations);
	def.enableRestitutionPropagation = get_b(d, "enable_restitution_propagation", def.enableRestitutionPropagation);
	def.hitEventThreshold = get_f(d, "hit_event_threshold", def.hitEventThreshold);
	def.contactHertz = get_f(d, "contact_hertz", def.contactHertz);
	def.contactDampingRatio = get_f(d, "contact_damping_ratio", def.contactDampingRatio);
	def.contactSpeed = get_f(d, "contact_speed", def.contactSpeed);
	def.maximumLinearSpeed = get_f(d, "maximum_linear_speed", def.maximumLinearSpeed);
	def.isotropicInertiaTolerance = get_f(d, "isotropic_inertia_tolerance", def.isotropicInertiaTolerance);
	def.enableSleep = get_b(d, "enable_sleep", def.enableSleep);
	def.enableContinuous = get_b(d, "enable_continuous", def.enableContinuous);
	int wc = get_i(d, "worker_count", static_cast<int>(def.workerCount));
	def.workerCount = static_cast<uint32_t>(wc < 1 ? 1 : (wc > B3_MAX_WORKERS ? B3_MAX_WORKERS : wc));
	if (d.has("user_data")) {
		def.userData = reinterpret_cast<void *>(static_cast<uintptr_t>(get_i64(d, "user_data", 0)));
	}
	if (d.has("capacity") && d["capacity"].get_type() == Variant::DICTIONARY) {
		def.capacity = dict_to_capacity(static_cast<Dictionary>(d["capacity"]));
	}
	return def;
}

Dictionary body_def_to_dict(const b3BodyDef &def) {
	Dictionary d;
	d["type"] = static_cast<int32_t>(def.type);
	d["position"] = to_godot_pos(def.position);
	d["rotation"] = to_godot(def.rotation);
	d["linear_velocity"] = to_godot(def.linearVelocity);
	d["angular_velocity"] = to_godot(def.angularVelocity);
	d["linear_damping"] = def.linearDamping;
	d["angular_damping"] = def.angularDamping;
	d["gravity_scale"] = def.gravityScale;
	d["sleep_threshold"] = def.sleepThreshold;
	d["safety_factor"] = def.safetyFactor;
	d["name"] = def.name ? String::utf8(def.name) : String();
	d["user_data"] = static_cast<int64_t>(reinterpret_cast<uintptr_t>(def.userData));
	d["fixed_rotation"] = def.fixedRotation;
	d["enable_sleep"] = def.enableSleep;
	d["is_awake"] = def.isAwake;
	d["is_bullet"] = def.isBullet;
	d["is_enabled"] = def.isEnabled;
	d["allow_fast_rotation"] = def.allowFastRotation;
	d["enable_contact_recycling"] = def.enableContactRecycling;
	return d;
}

b3BodyDef dict_to_body_def(const Dictionary &d, std::string &name_storage) {
	b3BodyDef def = b3DefaultBodyDef();
	if (d.is_empty()) return def;
	int t = get_i(d, "type", static_cast<int>(def.type));
	if (t >= b3_staticBody && t < b3_bodyTypeCount) def.type = static_cast<b3BodyType>(t);
	def.position = get_pos(d, "position", def.position);
	def.rotation = get_quat(d, "rotation", def.rotation);
	def.linearVelocity = get_v3(d, "linear_velocity", def.linearVelocity);
	def.angularVelocity = get_v3(d, "angular_velocity", def.angularVelocity);
	def.linearDamping = get_f(d, "linear_damping", def.linearDamping);
	def.angularDamping = get_f(d, "angular_damping", def.angularDamping);
	def.gravityScale = get_f(d, "gravity_scale", def.gravityScale);
	def.sleepThreshold = get_f(d, "sleep_threshold", def.sleepThreshold);
	def.safetyFactor = get_f(d, "safety_factor", def.safetyFactor);
	name_storage = get_str(d, "name");
	if (!name_storage.empty()) def.name = name_storage.c_str();
	if (d.has("user_data")) {
		def.userData = reinterpret_cast<void *>(static_cast<uintptr_t>(get_i64(d, "user_data", 0)));
	}
	def.fixedRotation = get_b(d, "fixed_rotation", def.fixedRotation);
	def.enableSleep = get_b(d, "enable_sleep", def.enableSleep);
	def.isAwake = get_b(d, "is_awake", def.isAwake);
	def.isBullet = get_b(d, "is_bullet", def.isBullet);
	def.isEnabled = get_b(d, "is_enabled", def.isEnabled);
	def.allowFastRotation = get_b(d, "allow_fast_rotation", def.allowFastRotation);
	def.enableContactRecycling = get_b(d, "enable_contact_recycling", def.enableContactRecycling);
	return def;
}

Dictionary filter_to_dict(const b3Filter &f) {
	Dictionary d;
	d["category_bits"] = static_cast<int64_t>(f.categoryBits);
	d["mask_bits"] = static_cast<int64_t>(f.maskBits);
	d["group_index"] = f.groupIndex;
	return d;
}

b3Filter dict_to_filter(const Dictionary &d) {
	b3Filter f = b3DefaultFilter();
	if (d.is_empty()) return f;
	f.categoryBits = get_u64(d, "category_bits", f.categoryBits);
	f.maskBits = get_u64(d, "mask_bits", f.maskBits);
	f.groupIndex = get_i(d, "group_index", f.groupIndex);
	return f;
}

Dictionary query_filter_to_dict(const b3QueryFilter &f, const std::string *name_override) {
	Dictionary d;
	d["category_bits"] = static_cast<int64_t>(f.categoryBits);
	d["mask_bits"] = static_cast<int64_t>(f.maskBits);
	d["id"] = static_cast<int64_t>(f.id);
	if (name_override) {
		d["name"] = String::utf8(name_override->c_str());
	} else {
		d["name"] = f.name ? String::utf8(f.name) : String();
	}
	return d;
}

b3QueryFilter dict_to_query_filter(const Dictionary &d, std::string &name_storage) {
	b3QueryFilter f = b3DefaultQueryFilter();
	if (d.is_empty()) return f;
	f.categoryBits = get_u64(d, "category_bits", f.categoryBits);
	f.maskBits = get_u64(d, "mask_bits", f.maskBits);
	f.id = get_u64(d, "id", f.id);
	name_storage = get_str(d, "name");
	f.name = name_storage.empty() ? nullptr : name_storage.c_str();
	return f;
}

Dictionary surface_material_to_dict(const b3SurfaceMaterial &m) {
	Dictionary d;
	d["friction"] = m.friction;
	d["restitution"] = m.restitution;
	d["rolling_resistance"] = m.rollingResistance;
	d["tangent_velocity"] = to_godot(m.tangentVelocity);
	d["user_material_id"] = static_cast<int64_t>(m.userMaterialId);
	d["custom_color"] = static_cast<int64_t>(m.customColor);
	return d;
}

b3SurfaceMaterial dict_to_surface_material(const Dictionary &d) {
	b3SurfaceMaterial m = b3DefaultSurfaceMaterial();
	if (d.is_empty()) return m;
	m.friction = get_f(d, "friction", m.friction);
	m.restitution = get_f(d, "restitution", m.restitution);
	m.rollingResistance = get_f(d, "rolling_resistance", m.rollingResistance);
	m.tangentVelocity = get_v3(d, "tangent_velocity", m.tangentVelocity);
	m.userMaterialId = get_u64(d, "user_material_id", m.userMaterialId);
	m.customColor = get_u32(d, "custom_color", m.customColor);
	m.padding = 0;
	return m;
}

Dictionary shape_def_to_dict(const b3ShapeDef &def) {
	Dictionary d;
	d["name"] = def.name ? String::utf8(def.name) : String();
	d["user_data"] = static_cast<int64_t>(reinterpret_cast<uintptr_t>(def.userData));
	d["base_material"] = surface_material_to_dict(def.baseMaterial);
	d["materials"] = Array();
	d["density"] = def.density;
	d["explosion_scale"] = def.explosionScale;
	d["filter"] = filter_to_dict(def.filter);
	d["enable_custom_filtering"] = def.enableCustomFiltering;
	d["is_sensor"] = def.isSensor;
	d["enable_sensor_events"] = def.enableSensorEvents;
	d["enable_contact_events"] = def.enableContactEvents;
	d["enable_hit_events"] = def.enableHitEvents;
	d["enable_pre_solve_events"] = def.enablePreSolveEvents;
	d["invoke_contact_creation"] = def.invokeContactCreation;
	d["update_body_mass"] = def.updateBodyMass;
	d["enable_speculative_contact"] = def.enableSpeculativeContact;
	return d;
}

b3ShapeDef dict_to_shape_def(const Dictionary &d, std::string &name_storage, std::vector<b3SurfaceMaterial> &mats_storage) {
	b3ShapeDef def = b3DefaultShapeDef();
	if (d.is_empty()) return def;
	name_storage = get_str(d, "name");
	if (!name_storage.empty()) def.name = name_storage.c_str();
	if (d.has("user_data")) {
		def.userData = reinterpret_cast<void *>(static_cast<uintptr_t>(get_i64(d, "user_data", 0)));
	}
	if (d.has("base_material") && d["base_material"].get_type() == Variant::DICTIONARY) {
		def.baseMaterial = dict_to_surface_material(static_cast<Dictionary>(d["base_material"]));
	}
	if (d.has("materials") && d["materials"].get_type() == Variant::ARRAY) {
		Array arr = static_cast<Array>(d["materials"]);
		mats_storage.reserve(static_cast<size_t>(arr.size()));
		for (int i = 0; i < arr.size(); ++i) {
			if (arr[i].get_type() == Variant::DICTIONARY) {
				mats_storage.push_back(dict_to_surface_material(static_cast<Dictionary>(arr[i])));
			}
		}
		if (!mats_storage.empty()) {
			def.materials = mats_storage.data();
			def.materialCount = static_cast<int>(mats_storage.size());
		}
	}
	def.density = get_f(d, "density", def.density);
	def.explosionScale = get_f(d, "explosion_scale", def.explosionScale);
	if (d.has("filter") && d["filter"].get_type() == Variant::DICTIONARY) {
		def.filter = dict_to_filter(static_cast<Dictionary>(d["filter"]));
	}
	def.enableCustomFiltering = get_b(d, "enable_custom_filtering", def.enableCustomFiltering);
	def.isSensor = get_b(d, "is_sensor", def.isSensor);
	def.enableSensorEvents = get_b(d, "enable_sensor_events", def.enableSensorEvents);
	def.enableContactEvents = get_b(d, "enable_contact_events", def.enableContactEvents);
	def.enableHitEvents = get_b(d, "enable_hit_events", def.enableHitEvents);
	def.enablePreSolveEvents = get_b(d, "enable_pre_solve_events", def.enablePreSolveEvents);
	def.invokeContactCreation = get_b(d, "invoke_contact_creation", def.invokeContactCreation);
	def.updateBodyMass = get_b(d, "update_body_mass", def.updateBodyMass);
	def.enableSpeculativeContact = get_b(d, "enable_speculative_contact", def.enableSpeculativeContact);
	return def;
}

Dictionary explosion_def_to_dict(const b3ExplosionDef &e) {
	Dictionary d;
	d["mask_bits"] = static_cast<int64_t>(e.maskBits);
	d["position"] = to_godot_pos(e.position);
	d["radius"] = e.radius;
	d["falloff"] = e.falloff;
	d["impulse_per_area"] = e.impulsePerArea;
	return d;
}

b3ExplosionDef dict_to_explosion_def(const Dictionary &d) {
	b3ExplosionDef e = b3DefaultExplosionDef();
	if (d.is_empty()) return e;
	e.maskBits = get_u64(d, "mask_bits", e.maskBits);
	e.position = get_pos(d, "position", e.position);
	e.radius = get_f(d, "radius", e.radius);
	e.falloff = get_f(d, "falloff", e.falloff);
	e.impulsePerArea = get_f(d, "impulse_per_area", e.impulsePerArea);
	return e;
}

Dictionary debug_draw_to_dict(const b3DebugDraw &dd) {
	Dictionary d;
	d["drawing_bounds"] = to_godot(dd.drawingBounds);
	d["force_scale"] = dd.forceScale;
	d["joint_scale"] = dd.jointScale;
	d["draw_shapes"] = dd.drawShapes;
	d["draw_joints"] = dd.drawJoints;
	d["draw_joint_extras"] = dd.drawJointExtras;
	d["draw_bounds"] = dd.drawBounds;
	d["draw_mass"] = dd.drawMass;
	d["draw_sleep"] = dd.drawSleep;
	d["draw_body_names"] = dd.drawBodyNames;
	d["draw_contacts"] = dd.drawContacts;
	d["draw_anchor_a"] = dd.drawAnchorA;
	d["draw_graph_colors"] = dd.drawGraphColors;
	d["draw_contact_features"] = dd.drawContactFeatures;
	d["draw_contact_normals"] = dd.drawContactNormals;
	d["draw_contact_forces"] = dd.drawContactForces;
	d["draw_islands"] = dd.drawIslands;
	return d;
}

b3DebugDraw dict_to_debug_draw(const Dictionary &d) {
	b3DebugDraw dd = b3DefaultDebugDraw();
	if (d.is_empty()) return dd;
	dd.drawingBounds = get_aabb(d, "drawing_bounds", dd.drawingBounds);
	dd.forceScale = get_f(d, "force_scale", dd.forceScale);
	dd.jointScale = get_f(d, "joint_scale", dd.jointScale);
	dd.drawShapes = get_b(d, "draw_shapes", dd.drawShapes);
	dd.drawJoints = get_b(d, "draw_joints", dd.drawJoints);
	dd.drawJointExtras = get_b(d, "draw_joint_extras", dd.drawJointExtras);
	dd.drawBounds = get_b(d, "draw_bounds", dd.drawBounds);
	dd.drawMass = get_b(d, "draw_mass", dd.drawMass);
	dd.drawSleep = get_b(d, "draw_sleep", dd.drawSleep);
	dd.drawBodyNames = get_b(d, "draw_body_names", dd.drawBodyNames);
	dd.drawContacts = get_b(d, "draw_contacts", dd.drawContacts);
	dd.drawAnchorA = get_b(d, "draw_anchor_a", dd.drawAnchorA);
	dd.drawGraphColors = get_b(d, "draw_graph_colors", dd.drawGraphColors);
	dd.drawContactFeatures = get_b(d, "draw_contact_features", dd.drawContactFeatures);
	dd.drawContactNormals = get_b(d, "draw_contact_normals", dd.drawContactNormals);
	dd.drawContactForces = get_b(d, "draw_contact_forces", dd.drawContactForces);
	dd.drawIslands = get_b(d, "draw_islands", dd.drawIslands);
	return dd;
}

Dictionary debug_draw_data_to_dict(const b3n::DebugDrawData &data) {
	TypedArray<Dictionary> segments;
	for (const auto &s : data.segments) {
		Dictionary item;
		item["p1"] = to_godot_pos(s.p1);
		item["p2"] = to_godot_pos(s.p2);
		item["color"] = static_cast<int64_t>(s.color);
		segments.push_back(item);
	}
	TypedArray<Dictionary> points;
	for (const auto &p : data.points) {
		Dictionary item;
		item["p"] = to_godot_pos(p.p);
		item["size"] = p.size;
		item["color"] = static_cast<int64_t>(p.color);
		points.push_back(item);
	}
	TypedArray<Dictionary> spheres;
	for (const auto &s : data.spheres) {
		Dictionary item;
		item["p"] = to_godot_pos(s.p);
		item["radius"] = s.radius;
		item["color"] = static_cast<int64_t>(s.color);
		item["alpha"] = s.alpha;
		spheres.push_back(item);
	}
	TypedArray<Dictionary> capsules;
	for (const auto &c : data.capsules) {
		Dictionary item;
		item["p1"] = to_godot_pos(c.p1);
		item["p2"] = to_godot_pos(c.p2);
		item["radius"] = c.radius;
		item["color"] = static_cast<int64_t>(c.color);
		item["alpha"] = c.alpha;
		capsules.push_back(item);
	}
	TypedArray<Dictionary> bounds;
	for (const auto &b : data.bounds) {
		Dictionary item;
		item["aabb"] = to_godot(b.aabb);
		item["color"] = static_cast<int64_t>(b.color);
		bounds.push_back(item);
	}
	TypedArray<Dictionary> boxes;
	for (const auto &b : data.boxes) {
		Dictionary item;
		item["extents"] = to_godot(b.extents);
		item["transform"] = to_godot_world(b.transform);
		item["color"] = static_cast<int64_t>(b.color);
		boxes.push_back(item);
	}
	TypedArray<Dictionary> strings;
	for (const auto &s : data.strings) {
		Dictionary item;
		item["p"] = to_godot_pos(s.p);
		item["text"] = String::utf8(s.text.c_str());
		item["color"] = static_cast<int64_t>(s.color);
		strings.push_back(item);
	}
	Array transforms;
	for (const auto &xf : data.transforms) {
		transforms.push_back(to_godot_world(xf));
	}
	TypedArray<Dictionary> shapes;
	for (const auto &sh : data.shapes) {
		Dictionary item;
		item["shape_id"] = sh.shape_id;
		item["shape_type"] = sh.shape_type;
		item["transform"] = to_godot_world(sh.transform);
		item["color"] = static_cast<int64_t>(sh.color);
		shapes.push_back(item);
	}
	Dictionary out;
	out["segments"] = segments;
	out["points"] = points;
	out["spheres"] = spheres;
	out["capsules"] = capsules;
	out["bounds"] = bounds;
	out["boxes"] = boxes;
	out["strings"] = strings;
	out["transforms"] = transforms;
	out["shapes"] = shapes;
	return out;
}

Dictionary mass_data_to_dict(const b3MassData &m) {
	Dictionary d;
	d["mass"] = m.mass;
	d["center"] = to_godot(m.center);
	d["inertia"] = to_godot(m.inertia);
	return d;
}

b3MassData dict_to_mass_data(const Dictionary &d) {
	b3MassData m = {};
	m.mass = get_f(d, "mass", 0.0f);
	m.center = get_v3(d, "center", b3Vec3_zero);
	m.inertia = get_mat3(d, "inertia", b3Mat3_zero);
	return m;
}

Dictionary sphere_to_dict(const b3Sphere &s) {
	Dictionary d;
	d["center"] = to_godot(s.center);
	d["radius"] = s.radius;
	return d;
}

b3Sphere dict_to_sphere(const Dictionary &d) {
	return b3Sphere{ get_v3(d, "center", b3Vec3_zero), get_f(d, "radius", 0.0f) };
}

Dictionary capsule_to_dict(const b3Capsule &c) {
	Dictionary d;
	d["center1"] = to_godot(c.center1);
	d["center2"] = to_godot(c.center2);
	d["radius"] = c.radius;
	return d;
}

b3Capsule dict_to_capsule(const Dictionary &d) {
	return b3Capsule{ get_v3(d, "center1", b3Vec3_zero), get_v3(d, "center2", b3Vec3_zero), get_f(d, "radius", 0.0f) };
}

Dictionary profile_to_dict(const b3Profile &p) {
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

Dictionary counters_to_dict(const b3Counters &c) {
	Dictionary d;
	d["byte_count"] = c.byteCount;
	d["body_count"] = c.bodyCount;
	d["shape_count"] = c.shapeCount;
	d["contact_count"] = c.contactCount;
	d["joint_count"] = c.jointCount;
	d["island_count"] = c.islandCount;
	d["stack_used"] = c.stackUsed;
	d["arena_capacity"] = c.arenaCapacity;
	d["static_tree_height"] = c.staticTreeHeight;
	d["tree_height"] = c.treeHeight;
	d["sat_call_count"] = c.satCallCount;
	d["sat_cache_hit_count"] = c.satCacheHitCount;
	d["task_count"] = c.taskCount;
	d["enqueue_count"] = c.enqueueCount;
	PackedInt32Array colors;
	colors.resize(24);
	for (int i = 0; i < 24; ++i) colors.set(i, c.colorCounts[i]);
	d["color_counts"] = colors;
	PackedInt32Array manifolds;
	manifolds.resize(B3_MAX_MANIFOLDS);
	for (int i = 0; i < B3_MAX_MANIFOLDS; ++i) manifolds.set(i, c.manifoldCounts[i]);
	d["manifold_counts"] = manifolds;
	d["awake_contact_count"] = c.awakeContactCount;
	d["recycled_contact_count"] = c.recycledContactCount;
	d["distance_iterations"] = c.distanceIterations;
	d["push_back_iterations"] = c.pushBackIterations;
	d["root_iterations"] = c.rootIterations;
	return d;
}

Dictionary pull_step_result_to_dict(const b3n::PullStepResult &r) {
	Dictionary d;
	d["batch_count"] = r.batch_count;
	d["task_count"] = r.task_count;
	d["join_count"] = r.join_count;
	PackedInt32Array by_type;
	by_type.resize(b3_taskTypeCount);
	for (int i = 0; i < b3_taskTypeCount; ++i) by_type.set(i, r.tasks_by_type[i]);
	d["tasks_by_type"] = by_type;
	return d;
}

Dictionary body_events_to_dict(const b3n::OwnedBodyEvents &ev) {
	TypedArray<Dictionary> moves;
	for (const auto &m : ev.move_events) {
		Dictionary item;
		item["body_id"] = b3n::pack_body_id(m.bodyId);
		item["transform"] = to_godot_world(m.transform);
		item["user_data"] = static_cast<int64_t>(reinterpret_cast<uintptr_t>(m.userData));
		item["fell_asleep"] = m.fellAsleep;
		moves.push_back(item);
	}
	Dictionary d;
	d["move_events"] = moves;
	return d;
}

Dictionary sensor_events_to_dict(const b3n::OwnedSensorEvents &ev) {
	TypedArray<Dictionary> begins;
	for (const auto &b : ev.begin_events) {
		Dictionary item;
		item["sensor_shape_id"] = b3n::pack_shape_id(b.sensorShapeId);
		item["visitor_shape_id"] = b3n::pack_shape_id(b.visitorShapeId);
		begins.push_back(item);
	}
	TypedArray<Dictionary> ends;
	for (const auto &e : ev.end_events) {
		Dictionary item;
		item["sensor_shape_id"] = b3n::pack_shape_id(e.sensorShapeId);
		item["visitor_shape_id"] = b3n::pack_shape_id(e.visitorShapeId);
		ends.push_back(item);
	}
	Dictionary d;
	d["begin_events"] = begins;
	d["end_events"] = ends;
	return d;
}

Dictionary contact_events_to_dict(const b3n::OwnedContactEvents &ev) {
	TypedArray<Dictionary> begins;
	for (const auto &b : ev.begin_events) {
		Dictionary item;
		item["shape_id_a"] = b3n::pack_shape_id(b.shapeIdA);
		item["shape_id_b"] = b3n::pack_shape_id(b.shapeIdB);
		item["contact_id"] = contact_id_to_gd(b3n::pack_contact_id(b.contactId));
		begins.push_back(item);
	}
	TypedArray<Dictionary> ends;
	for (const auto &e : ev.end_events) {
		Dictionary item;
		item["shape_id_a"] = b3n::pack_shape_id(e.shapeIdA);
		item["shape_id_b"] = b3n::pack_shape_id(e.shapeIdB);
		item["contact_id"] = contact_id_to_gd(b3n::pack_contact_id(e.contactId));
		ends.push_back(item);
	}
	TypedArray<Dictionary> hits;
	for (const auto &h : ev.hit_events) {
		Dictionary item;
		item["shape_id_a"] = b3n::pack_shape_id(h.shapeIdA);
		item["shape_id_b"] = b3n::pack_shape_id(h.shapeIdB);
		item["contact_id"] = contact_id_to_gd(b3n::pack_contact_id(h.contactId));
		item["point"] = to_godot_pos(h.point);
		item["normal"] = to_godot(h.normal);
		item["approach_speed"] = h.approachSpeed;
		item["user_material_id_a"] = static_cast<int64_t>(h.userMaterialIdA);
		item["user_material_id_b"] = static_cast<int64_t>(h.userMaterialIdB);
		hits.push_back(item);
	}
	Dictionary d;
	d["begin_events"] = begins;
	d["end_events"] = ends;
	d["hit_events"] = hits;
	return d;
}

Dictionary joint_events_to_dict(const b3n::OwnedJointEvents &ev) {
	TypedArray<Dictionary> joints;
	for (const auto &j : ev.joint_events) {
		Dictionary item;
		item["joint_id"] = b3n::pack_joint_id(j.jointId);
		item["user_data"] = static_cast<int64_t>(reinterpret_cast<uintptr_t>(j.userData));
		joints.push_back(item);
	}
	Dictionary d;
	d["joint_events"] = joints;
	return d;
}

Dictionary manifold_point_to_dict(const b3ManifoldPoint &p) {
	Dictionary d;
	d["anchor_a"] = to_godot(p.anchorA);
	d["anchor_b"] = to_godot(p.anchorB);
	d["separation"] = p.separation;
	d["normal_impulse"] = p.normalImpulse;
	d["total_normal_impulse"] = p.totalNormalImpulse;
	d["normal_velocity"] = p.normalVelocity;
	d["base_separation"] = p.baseSeparation;
	d["feature_id"] = static_cast<int64_t>(p.featureId);
	d["triangle_index"] = p.triangleIndex;
	d["persisted"] = p.persisted;
	d["triangle_feature"] = static_cast<int32_t>(p.triangleFeature);
	d["mesh_flags"] = static_cast<int32_t>(p.meshFlags);
	return d;
}

Dictionary manifold_to_dict(const b3Manifold &m) {
	Dictionary d;
	TypedArray<Dictionary> pts;
	for (int i = 0; i < m.pointCount && i < B3_MAX_MANIFOLD_POINTS; ++i) {
		pts.push_back(manifold_point_to_dict(m.points[i]));
	}
	d["points"] = pts;
	d["normal"] = to_godot(m.normal);
	d["twist_impulse"] = m.twistImpulse;
	d["friction_impulse"] = to_godot(m.frictionImpulse);
	d["rolling_impulse"] = to_godot(m.rollingImpulse);
	d["point_count"] = m.pointCount;
	return d;
}

Dictionary contact_data_to_dict(const b3n::OwnedContactData &c) {
	Dictionary d;
	d["contact_id"] = contact_id_to_gd(c.contact_id);
	d["shape_id_a"] = c.shape_id_a;
	d["shape_id_b"] = c.shape_id_b;
	TypedArray<Dictionary> ms;
	for (const auto &m : c.manifolds) ms.push_back(manifold_to_dict(m));
	d["manifolds"] = ms;
	return d;
}

Dictionary local_manifold_to_dict(const b3n::OwnedLocalManifold &m) {
	Dictionary d;
	d["normal"] = to_godot(m.normal);
	d["triangle_normal"] = to_godot(m.triangle_normal);
	d["triangle_index"] = m.triangle_index;
	d["feature"] = static_cast<int32_t>(m.feature);
	TypedArray<Dictionary> pts;
	for (const auto &p : m.points) {
		Dictionary pt;
		pt["point"] = to_godot(p.point);
		pt["separation"] = p.separation;
		pt["triangle_index"] = p.triangleIndex;
		pt["triangle_feature"] = static_cast<int32_t>(p.triangleFeature);
		pt["mesh_flags"] = static_cast<int32_t>(p.meshFlags);
		pts.push_back(pt);
	}
	d["points"] = pts;
	d["point_count"] = static_cast<int32_t>(m.points.size());
	return d;
}

Dictionary tree_stats_to_dict(const b3TreeStats &s) {
	Dictionary d;
	d["node_visits"] = s.nodeVisits;
	d["leaf_visits"] = s.leafVisits;
	return d;
}

Dictionary cast_output_to_dict(const b3CastOutput &o) {
	Dictionary d;
	d["normal"] = to_godot(o.normal);
	d["point"] = to_godot(o.point);
	d["fraction"] = o.fraction;
	d["iterations"] = o.iterations;
	d["triangle_index"] = o.triangleIndex;
	d["child_index"] = o.childIndex;
	d["material_index"] = o.materialIndex;
	d["hit"] = o.hit;
	return d;
}

Dictionary world_cast_output_to_dict(const b3WorldCastOutput &o) {
	Dictionary d;
	d["normal"] = to_godot(o.normal);
	d["point"] = to_godot_pos(o.point);
	d["fraction"] = o.fraction;
	d["iterations"] = o.iterations;
	d["triangle_index"] = o.triangleIndex;
	d["child_index"] = o.childIndex;
	d["material_index"] = o.materialIndex;
	d["hit"] = o.hit;
	return d;
}

Dictionary ray_result_to_dict(const b3RayResult &r) {
	Dictionary d;
	d["shape_id"] = b3n::pack_shape_id(r.shapeId);
	d["point"] = to_godot_pos(r.point);
	d["normal"] = to_godot(r.normal);
	d["user_material_id"] = static_cast<int64_t>(r.userMaterialId);
	d["fraction"] = r.fraction;
	d["triangle_index"] = r.triangleIndex;
	d["child_index"] = r.childIndex;
	d["node_visits"] = r.nodeVisits;
	d["leaf_visits"] = r.leafVisits;
	d["hit"] = r.hit;
	return d;
}

Dictionary body_cast_result_to_dict(const b3BodyCastResult &r) {
	Dictionary d;
	d["shape_id"] = b3n::pack_shape_id(r.shapeId);
	d["point"] = to_godot_pos(r.point);
	d["normal"] = to_godot(r.normal);
	d["fraction"] = r.fraction;
	d["triangle_index"] = r.triangleIndex;
	d["user_material_id"] = static_cast<int64_t>(r.userMaterialId);
	d["iterations"] = r.iterations;
	d["hit"] = r.hit;
	return d;
}

Dictionary body_toi_result_to_dict(const b3BodyTOIResult &r) {
	Dictionary d;
	d["point"] = to_godot_pos(r.point);
	d["normal"] = to_godot(r.normal);
	d["fraction"] = r.fraction;
	d["shape_id"] = b3n::pack_shape_id(r.shapeId);
	return d;
}

Dictionary plane_result_to_dict(const b3PlaneResult &r) {
	Dictionary d;
	d["plane"] = plane_to_gd(r.plane);
	d["normal"] = to_godot(r.plane.normal);
	d["offset"] = r.plane.offset;
	d["point"] = to_godot(r.point);
	d["triangle_index"] = r.triangleIndex;
	d["child_index"] = r.childIndex;
	d["material_index"] = r.materialIndex;
	return d;
}

Dictionary body_plane_result_to_dict(const b3BodyPlaneResult &r) {
	Dictionary d = plane_result_to_dict(r.result);
	d["shape_id"] = b3n::pack_shape_id(r.shapeId);
	return d;
}

Dictionary world_mover_plane_to_dict(const b3n::WorldMoverPlane &p) {
	Dictionary d = plane_result_to_dict(p.result);
	d["shape_id"] = p.shape_id;
	return d;
}

Dictionary collision_plane_to_dict(const b3CollisionPlane &p) {
	Dictionary d;
	d["plane"] = plane_to_gd(p.plane);
	d["normal"] = to_godot(p.plane.normal);
	d["offset"] = p.plane.offset;
	d["push_limit"] = p.pushLimit;
	d["push"] = p.push;
	d["clip_velocity"] = p.clipVelocity;
	return d;
}

b3CollisionPlane dict_to_collision_plane(const Dictionary &d) {
	b3CollisionPlane p = {};
	if (d.has("plane") && d["plane"].get_type() == Variant::PLANE) {
		p.plane = gd_to_plane(static_cast<Plane>(d["plane"]));
	} else {
		p.plane.normal = get_v3(d, "normal", b3Vec3_axisY);
		p.plane.offset = get_f(d, "offset", 0.0f);
	}
	p.pushLimit = get_f(d, "push_limit", FLT_MAX);
	p.push = get_f(d, "push", 0.0f);
	p.clipVelocity = get_b(d, "clip_velocity", true);
	return p;
}

Dictionary plane_solver_result_to_dict(const b3PlaneSolverResult &r, const std::vector<b3CollisionPlane> &updated_planes) {
	Dictionary d;
	d["delta"] = to_godot(r.delta);
	d["iteration_count"] = r.iterationCount;
	TypedArray<Dictionary> arr;
	for (const auto &p : updated_planes) arr.push_back(collision_plane_to_dict(p));
	d["planes"] = arr;
	return d;
}

Dictionary world_overlap_results_to_dict(const b3n::WorldOverlapResults &r) {
	Dictionary d;
	d["stats"] = tree_stats_to_dict(r.stats);
	d["shape_ids"] = int64_list_to_gd(r.shape_ids);
	return d;
}

Dictionary world_cast_results_to_dict(const b3n::WorldCastResults &r) {
	Dictionary d;
	d["stats"] = tree_stats_to_dict(r.stats);
	TypedArray<Dictionary> hits;
	for (const auto &h : r.hits) {
		Dictionary item;
		item["shape_id"] = h.shape_id;
		item["point"] = to_godot_pos(h.point);
		item["normal"] = to_godot(h.normal);
		item["fraction"] = h.fraction;
		item["user_material_id"] = static_cast<int64_t>(h.user_material_id);
		item["triangle_index"] = h.triangle_index;
		item["child_index"] = h.child_index;
		hits.push_back(item);
	}
	d["hits"] = hits;
	return d;
}

Dictionary query_triangle_to_dict(const b3n::QueryTriangle &t) {
	Dictionary d;
	d["a"] = to_godot(t.a);
	d["b"] = to_godot(t.b);
	d["c"] = to_godot(t.c);
	d["triangle_index"] = t.triangle_index;
	return d;
}

Dictionary sweep_to_dict(const b3Sweep &s) {
	Dictionary d;
	d["local_center"] = to_godot(s.localCenter);
	d["c1"] = to_godot(s.c1);
	d["c2"] = to_godot(s.c2);
	d["q1"] = to_godot(s.q1);
	d["q2"] = to_godot(s.q2);
	return d;
}

b3Sweep dict_to_sweep(const Dictionary &d) {
	b3Sweep s = {};
	s.localCenter = get_v3(d, "local_center", b3Vec3_zero);
	s.c1 = get_v3(d, "c1", b3Vec3_zero);
	s.c2 = get_v3(d, "c2", b3Vec3_zero);
	s.q1 = get_quat(d, "q1", b3Quat_identity);
	s.q2 = get_quat(d, "q2", b3Quat_identity);
	return s;
}

Dictionary toi_output_to_dict(const b3TOIOutput &o) {
	Dictionary d;
	d["state"] = static_cast<int32_t>(o.state);
	d["point"] = to_godot(o.point);
	d["normal"] = to_godot(o.normal);
	d["fraction"] = o.fraction;
	d["distance"] = o.distance;
	d["distance_iterations"] = o.distanceIterations;
	d["push_back_iterations"] = o.pushBackIterations;
	d["root_iterations"] = o.rootIterations;
	d["used_fallback"] = o.usedFallback;
	return d;
}

Dictionary shape_distance_result_to_dict(const b3n::ShapeDistanceResult &r) {
	Dictionary d;
	d["point_a"] = to_godot(r.output.pointA);
	d["point_b"] = to_godot(r.output.pointB);
	d["normal"] = to_godot(r.output.normal);
	d["distance"] = r.output.distance;
	d["iterations"] = r.output.iterations;
	d["simplex_count"] = r.output.simplexCount;
	return d;
}

Dictionary segment_distance_result_to_dict(const b3SegmentDistanceResult &r) {
	Dictionary d;
	d["point1"] = to_godot(r.point1);
	d["fraction1"] = r.fraction1;
	d["point2"] = to_godot(r.point2);
	d["fraction2"] = r.fraction2;
	return d;
}

Dictionary scale_box_result_to_dict(const b3n::ScaleBoxResult &r) {
	Dictionary d;
	d["half_widths"] = to_godot(r.half_widths);
	d["transform"] = to_godot(r.transform);
	return d;
}

Dictionary hull_info_to_dict(const b3n::HullInfo &i) {
	Dictionary d;
	d["valid"] = i.valid;
	d["aabb"] = to_godot(i.aabb);
	d["surface_area"] = i.surface_area;
	d["volume"] = i.volume;
	d["inner_radius"] = i.inner_radius;
	d["center"] = to_godot(i.center);
	d["central_inertia"] = to_godot(i.central_inertia);
	d["vertex_count"] = i.vertex_count;
	d["edge_count"] = i.edge_count;
	d["face_count"] = i.face_count;
	d["byte_count"] = i.byte_count;
	d["points"] = vec3_list_to_gd(i.points);
	Array planes;
	for (const auto &p : i.planes) planes.push_back(plane_to_gd(p));
	d["planes"] = planes;
	return d;
}

Dictionary mesh_info_to_dict(const b3n::MeshInfo &i) {
	Dictionary d;
	d["valid"] = i.valid;
	d["bounds"] = to_godot(i.bounds);
	d["surface_area"] = i.surface_area;
	d["tree_height"] = i.tree_height;
	d["degenerate_count"] = i.degenerate_count;
	d["node_count"] = i.node_count;
	d["vertex_count"] = i.vertex_count;
	d["triangle_count"] = i.triangle_count;
	d["material_count"] = i.material_count;
	d["byte_count"] = i.byte_count;
	d["vertices"] = vec3_list_to_gd(i.vertices);
	d["indices"] = int32_list_to_gd(i.indices);
	d["material_indices"] = byte_list_to_gd(i.material_indices);
	return d;
}

Dictionary height_field_info_to_dict(const b3n::HeightFieldInfo &i) {
	Dictionary d;
	d["valid"] = i.valid;
	d["aabb"] = to_godot(i.aabb);
	d["min_height"] = i.min_height;
	d["max_height"] = i.max_height;
	d["height_scale"] = i.height_scale;
	d["scale"] = to_godot(i.scale);
	d["column_count"] = i.column_count;
	d["row_count"] = i.row_count;
	d["clockwise"] = i.clockwise;
	d["byte_count"] = i.byte_count;
	PackedInt32Array ch;
	ch.resize(static_cast<int64_t>(i.compressed_heights.size()));
	for (size_t k = 0; k < i.compressed_heights.size(); ++k) ch.set(static_cast<int64_t>(k), static_cast<int32_t>(i.compressed_heights[k]));
	d["compressed_heights"] = ch;
	d["material_indices"] = byte_list_to_gd(i.material_indices);
	return d;
}

Dictionary compound_info_to_dict(const b3n::CompoundInfo &i) {
	Dictionary d;
	d["valid"] = i.valid;
	d["bounds"] = to_godot(i.bounds);
	d["byte_count"] = i.byte_count;
	d["tree_height"] = i.tree_height;
	d["node_count"] = i.node_count;
	d["material_count"] = i.material_count;
	d["capsule_count"] = i.capsule_count;
	d["hull_count"] = i.hull_count;
	d["shared_hull_count"] = i.shared_hull_count;
	d["mesh_count"] = i.mesh_count;
	d["shared_mesh_count"] = i.shared_mesh_count;
	d["sphere_count"] = i.sphere_count;
	return d;
}

Dictionary compound_child_to_dict(const b3n::CompoundChildInfo &c) {
	Dictionary d;
	d["valid"] = c.valid;
	d["type"] = static_cast<int32_t>(c.type);
	d["transform"] = to_godot(c.transform);
	PackedInt32Array mats;
	mats.resize(static_cast<int64_t>(c.material_indices.size()));
	for (size_t i = 0; i < c.material_indices.size(); ++i) mats.set(static_cast<int64_t>(i), static_cast<int32_t>(c.material_indices[i]));
	d["material_indices"] = mats;
	switch (c.type) {
		case b3_capsuleShape: d["capsule"] = capsule_to_dict(c.capsule); break;
		case b3_sphereShape: d["sphere"] = sphere_to_dict(c.sphere); break;
		case b3_hullShape: d["hull_handle"] = c.hull_handle; break;
		case b3_meshShape:
			d["mesh_handle"] = c.mesh_handle;
			d["mesh_scale"] = to_godot(c.mesh_scale);
			break;
		default: break;
	}
	return d;
}

Dictionary compound_capsule_to_dict(const b3CompoundCapsule &c, bool valid) {
	Dictionary d;
	d["valid"] = valid;
	d["capsule"] = capsule_to_dict(c.capsule);
	d["material_index"] = static_cast<int32_t>(c.materialIndex);
	return d;
}

Dictionary compound_hull_to_dict(const b3n::CompoundHullEntry &h) {
	Dictionary d;
	d["valid"] = h.valid;
	d["hull_handle"] = h.hull_handle;
	d["transform"] = to_godot(h.transform);
	d["material_index"] = static_cast<int32_t>(h.material_index);
	return d;
}

Dictionary compound_mesh_to_dict(const b3n::CompoundMeshEntry &m) {
	Dictionary d;
	d["valid"] = m.valid;
	d["mesh_handle"] = m.mesh_handle;
	d["transform"] = to_godot(m.transform);
	d["scale"] = to_godot(m.scale);
	PackedInt32Array mats;
	mats.resize(static_cast<int64_t>(m.material_indices.size()));
	for (size_t i = 0; i < m.material_indices.size(); ++i) mats.set(static_cast<int64_t>(i), static_cast<int32_t>(m.material_indices[i]));
	d["material_indices"] = mats;
	return d;
}

Dictionary compound_sphere_to_dict(const b3CompoundSphere &s, bool valid) {
	Dictionary d;
	d["valid"] = valid;
	d["sphere"] = sphere_to_dict(s.sphere);
	d["material_index"] = static_cast<int32_t>(s.materialIndex);
	return d;
}

b3n::CompoundDefInput dict_to_compound_def(const Dictionary &d) {
	b3n::CompoundDefInput out;
	if (d.has("capsules") && d["capsules"].get_type() == Variant::ARRAY) {
		Array arr = static_cast<Array>(d["capsules"]);
		for (int i = 0; i < arr.size(); ++i) {
			if (arr[i].get_type() != Variant::DICTIONARY) continue;
			Dictionary item = static_cast<Dictionary>(arr[i]);
			b3CompoundCapsuleDef cd = {};
			cd.capsule = item.has("capsule") ? dict_to_capsule(static_cast<Dictionary>(item["capsule"])) : dict_to_capsule(item);
			cd.material = item.has("material") ? dict_to_surface_material(static_cast<Dictionary>(item["material"])) : b3DefaultSurfaceMaterial();
			out.capsules.push_back(cd);
		}
	}
	if (d.has("spheres") && d["spheres"].get_type() == Variant::ARRAY) {
		Array arr = static_cast<Array>(d["spheres"]);
		for (int i = 0; i < arr.size(); ++i) {
			if (arr[i].get_type() != Variant::DICTIONARY) continue;
			Dictionary item = static_cast<Dictionary>(arr[i]);
			b3CompoundSphereDef sd = {};
			sd.sphere = item.has("sphere") ? dict_to_sphere(static_cast<Dictionary>(item["sphere"])) : dict_to_sphere(item);
			sd.material = item.has("material") ? dict_to_surface_material(static_cast<Dictionary>(item["material"])) : b3DefaultSurfaceMaterial();
			out.spheres.push_back(sd);
		}
	}
	if (d.has("hulls") && d["hulls"].get_type() == Variant::ARRAY) {
		Array arr = static_cast<Array>(d["hulls"]);
		for (int i = 0; i < arr.size(); ++i) {
			if (arr[i].get_type() != Variant::DICTIONARY) continue;
			Dictionary item = static_cast<Dictionary>(arr[i]);
			b3n::CompoundHullInput hi;
			hi.hull_handle = get_i64(item, "hull_handle", get_i64(item, "hull", 0));
			hi.transform = get_xf(item, "transform", b3Transform_identity);
			hi.material = item.has("material") ? dict_to_surface_material(static_cast<Dictionary>(item["material"])) : b3DefaultSurfaceMaterial();
			out.hulls.push_back(hi);
		}
	}
	if (d.has("meshes") && d["meshes"].get_type() == Variant::ARRAY) {
		Array arr = static_cast<Array>(d["meshes"]);
		for (int i = 0; i < arr.size(); ++i) {
			if (arr[i].get_type() != Variant::DICTIONARY) continue;
			Dictionary item = static_cast<Dictionary>(arr[i]);
			b3n::CompoundMeshInput mi;
			mi.mesh_handle = get_i64(item, "mesh_handle", get_i64(item, "mesh", 0));
			mi.transform = get_xf(item, "transform", b3Transform_identity);
			mi.scale = get_v3(item, "scale", b3Vec3_one);
			if (item.has("materials") && item["materials"].get_type() == Variant::ARRAY) {
				Array mats = static_cast<Array>(item["materials"]);
				for (int m = 0; m < mats.size(); ++m) {
					if (mats[m].get_type() == Variant::DICTIONARY) {
						mi.materials.push_back(dict_to_surface_material(static_cast<Dictionary>(mats[m])));
					}
				}
			}
			out.meshes.push_back(mi);
		}
	}
	return out;
}

Dictionary tree_query_result_to_dict(const b3n::TreeQueryResult &r) {
	Dictionary d;
	d["stats"] = tree_stats_to_dict(r.stats);
	TypedArray<Dictionary> hits;
	for (const auto &h : r.hits) {
		Dictionary item;
		item["proxy_id"] = h.proxy_id;
		item["user_data"] = static_cast<int64_t>(h.user_data);
		hits.push_back(item);
	}
	d["hits"] = hits;
	return d;
}

Dictionary tree_closest_result_to_dict(const b3n::TreeClosestResult &r) {
	Dictionary d;
	d["stats"] = tree_stats_to_dict(r.stats);
	d["found"] = r.found;
	d["proxy_id"] = r.proxy_id;
	d["user_data"] = static_cast<int64_t>(r.user_data);
	d["min_distance_sqr"] = r.min_distance_sqr;
	return d;
}

Dictionary tree_cast_result_to_dict(const b3n::TreeCastResult &r) {
	Dictionary d;
	d["stats"] = tree_stats_to_dict(r.stats);
	TypedArray<Dictionary> hits;
	for (const auto &h : r.hits) {
		Dictionary item;
		item["proxy_id"] = h.proxy_id;
		item["user_data"] = static_cast<int64_t>(h.user_data);
		item["max_fraction"] = h.max_fraction;
		hits.push_back(item);
	}
	d["hits"] = hits;
	return d;
}

Dictionary rec_player_info_to_dict(const b3RecPlayerInfo &i) {
	Dictionary d;
	d["frame_count"] = i.frameCount;
	d["worker_count"] = i.workerCount;
	d["time_step"] = i.timeStep;
	d["sub_step_count"] = i.subStepCount;
	d["length_scale"] = i.lengthScale;
	d["bounds"] = to_godot(i.bounds);
	return d;
}

Dictionary rec_query_info_to_dict(const b3n::OwnedRecQueryInfo &q) {
	Dictionary d;
	d["valid"] = q.valid;
	d["type"] = static_cast<int32_t>(q.type);
	d["filter"] = query_filter_to_dict(q.filter, &q.filter_name);
	d["aabb"] = to_godot(q.aabb);
	d["origin"] = to_godot_pos(q.origin);
	d["translation"] = to_godot(q.translation);
	d["hit_count"] = q.hit_count;
	d["key"] = static_cast<int64_t>(q.key);
	d["id"] = static_cast<int64_t>(q.id);
	d["name"] = String::utf8(q.name.c_str());
	return d;
}

Dictionary rec_query_hit_to_dict(const b3RecQueryHit &h) {
	Dictionary d;
	d["shape_id"] = b3n::pack_shape_id(h.shape);
	d["point"] = to_godot_pos(h.point);
	d["normal"] = to_godot(h.normal);
	d["fraction"] = h.fraction;
	return d;
}

} // namespace b3n_gd
