#include "box3d_native_core.h"

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstring>
#include <limits>
#include <mutex>
#include <unordered_map>
#include <unordered_set>

namespace b3n {

namespace {

enum class HullKind {
	OwnedHeap,
	OwnedBox,
	Borrowed,
};

struct HullEntry {
	HullKind kind = HullKind::Borrowed;
	b3HullData *owned_ptr = nullptr;
	b3BoxHull *box_ptr = nullptr;
	const b3HullData *const_ptr = nullptr;
};

struct MeshEntry {
	bool owned = false;
	b3MeshData *owned_ptr = nullptr;
	const b3MeshData *const_ptr = nullptr;
};

struct HeightFieldEntry {
	bool owned = false;
	b3HeightFieldData *owned_ptr = nullptr;
	const b3HeightFieldData *const_ptr = nullptr;
};

enum class CompoundKind {
	OwnedBox3D,
	OwnedBuffer,
	Borrowed,
};

struct CompoundEntry {
	CompoundKind kind = CompoundKind::Borrowed;
	b3CompoundData *owned_ptr = nullptr;
	uint64_t *buffer = nullptr;
	const b3CompoundData *const_ptr = nullptr;
};

struct RecordingEntry {
	b3Recording *ptr = nullptr;
};

struct PairKey {
	uint64_t a;
	uint64_t b;
	bool operator==(const PairKey &o) const { return a == o.a && b == o.b; }
};

struct PairKeyHash {
	size_t operator()(const PairKey &k) const {
		uint64_t h = k.a * 11400714819323198485ULL ^ (k.b + 0x9e3779b97f4a7c15ULL);
		return static_cast<size_t>(h ^ (h >> 33));
	}
};

struct WorldFilterTable {
	std::mutex mutex;
	std::unordered_set<PairKey, PairKeyHash> ignored_pairs;
};

static PairKey make_canonical_pair(int64_t shape_a, int64_t shape_b) {
	uint64_t a = static_cast<uint64_t>(shape_a);
	uint64_t b = static_cast<uint64_t>(shape_b);
	if (a > b) std::swap(a, b);
	return PairKey{ a, b };
}

struct Registry {
	std::mutex mutex;
	int64_t next_handle = 1;
	std::unordered_map<int64_t, HullEntry> hulls;
	std::unordered_map<const b3HullData *, int64_t> borrowed_hulls;
	std::unordered_map<int64_t, MeshEntry> meshes;
	std::unordered_map<const b3MeshData *, int64_t> borrowed_meshes;
	std::unordered_map<int64_t, HeightFieldEntry> height_fields;
	std::unordered_map<const b3HeightFieldData *, int64_t> borrowed_height_fields;
	std::unordered_map<int64_t, CompoundEntry> compounds;
	std::unordered_map<const b3CompoundData *, int64_t> borrowed_compounds;
	std::unordered_map<int64_t, RecordingEntry> recordings;
	std::unordered_map<uint32_t, WorldFilterTable *> custom_filters;
	std::unordered_map<uint32_t, WorldFilterTable *> pre_solve_filters;

	~Registry() { clear_unlocked(); }

	void clear_unlocked() {
		for (auto &kv : hulls) {
			if (kv.second.kind == HullKind::OwnedHeap && kv.second.owned_ptr) {
				b3DestroyHull(kv.second.owned_ptr);
			} else if (kv.second.kind == HullKind::OwnedBox && kv.second.box_ptr) {
				delete kv.second.box_ptr;
			}
		}
		hulls.clear();
		borrowed_hulls.clear();

		for (auto &kv : meshes) {
			if (kv.second.owned && kv.second.owned_ptr) b3DestroyMesh(kv.second.owned_ptr);
		}
		meshes.clear();
		borrowed_meshes.clear();

		for (auto &kv : height_fields) {
			if (kv.second.owned && kv.second.owned_ptr) b3DestroyHeightField(kv.second.owned_ptr);
		}
		height_fields.clear();
		borrowed_height_fields.clear();

		for (auto &kv : compounds) {
			if (kv.second.kind == CompoundKind::OwnedBox3D && kv.second.owned_ptr) {
				b3DestroyCompound(kv.second.owned_ptr);
			} else if (kv.second.kind == CompoundKind::OwnedBuffer && kv.second.buffer) {
				delete[] kv.second.buffer;
			}
		}
		compounds.clear();
		borrowed_compounds.clear();

		for (auto &kv : recordings) {
			if (kv.second.ptr) b3DestroyRecording(kv.second.ptr);
		}
		recordings.clear();

		for (auto &kv : custom_filters) delete kv.second;
		custom_filters.clear();
		for (auto &kv : pre_solve_filters) delete kv.second;
		pre_solve_filters.clear();
	}
};

static Registry &registry() {
	static Registry instance;
	return instance;
}

static WorldFilterTable *get_or_create_filter_table(
		std::unordered_map<uint32_t, WorldFilterTable *> &map,
		uint32_t world_key) {
	Registry &reg = registry();
	std::lock_guard<std::mutex> lock(reg.mutex);
	auto it = map.find(world_key);
	if (it != map.end()) return it->second;
	WorldFilterTable *tbl = new WorldFilterTable();
	map[world_key] = tbl;
	return tbl;
}

static bool custom_filter_callback_fn(b3ShapeId shape_a, b3ShapeId shape_b, void *context) {
	if (!context) return true;
	auto *tbl = static_cast<WorldFilterTable *>(context);
	PairKey key = make_canonical_pair(pack_shape_id(shape_a), pack_shape_id(shape_b));
	std::lock_guard<std::mutex> lock(tbl->mutex);
	return tbl->ignored_pairs.find(key) == tbl->ignored_pairs.end();
}

static bool pre_solve_callback_fn(b3ShapeId shape_a, b3ShapeId shape_b, b3Pos, b3Vec3, void *context) {
	if (!context) return true;
	auto *tbl = static_cast<WorldFilterTable *>(context);
	PairKey key = make_canonical_pair(pack_shape_id(shape_a), pack_shape_id(shape_b));
	std::lock_guard<std::mutex> lock(tbl->mutex);
	return tbl->ignored_pairs.find(key) == tbl->ignored_pairs.end();
}

static float mix_min(float a, uint64_t, float b, uint64_t) { return a < b ? a : b; }
static float mix_max(float a, uint64_t, float b, uint64_t) { return a > b ? a : b; }
static float mix_avg(float a, uint64_t, float b, uint64_t) { return 0.5f * (a + b); }
static float mix_mul(float a, uint64_t, float b, uint64_t) { return a * b; }
static float mix_godot_friction(float a, uint64_t, float b, uint64_t) {
	float m = a < b ? a : b;
	return m < 0.0f ? -m : m;
}
static float mix_godot_restitution(float a, uint64_t, float b, uint64_t) {
	float s = a + b;
	return s < 0.0f ? 0.0f : (s > 1.0f ? 1.0f : s);
}

struct DebugDrawContext {
	DebugDrawData *data = nullptr;
	bool tracked_user_shapes = false;
};

struct TrackedShapeToken {
	uint64_t magic = 0xB3D3B654A9E01234ULL;
	int64_t shape_id = 0;
	int32_t shape_type = 0;
};

static void dd_draw_shape(void *user_shape, b3WorldTransform transform, b3HexColor color, void *context) {
	auto *ctx = static_cast<DebugDrawContext *>(context);
	DebugShapeDraw item;
	item.transform = transform;
	item.color = static_cast<uint32_t>(color);
	if (ctx->tracked_user_shapes && user_shape != nullptr) {
		auto *tok = static_cast<TrackedShapeToken *>(user_shape);
		if (tok->magic == 0xB3D3B654A9E01234ULL) {
			item.shape_id = tok->shape_id;
			item.shape_type = tok->shape_type;
		}
	}
	ctx->data->shapes.push_back(item);
}

static void dd_draw_segment(b3Pos p1, b3Pos p2, b3HexColor color, void *context) {
	static_cast<DebugDrawContext *>(context)->data->segments.push_back(DebugSegment{ p1, p2, static_cast<uint32_t>(color) });
}

static void dd_draw_transform(b3WorldTransform transform, void *context) {
	static_cast<DebugDrawContext *>(context)->data->transforms.push_back(transform);
}

static void dd_draw_point(b3Pos p, float size, b3HexColor color, void *context) {
	static_cast<DebugDrawContext *>(context)->data->points.push_back(DebugPoint{ p, size, static_cast<uint32_t>(color) });
}

static void dd_draw_sphere(b3Pos p, float radius, b3HexColor color, float alpha, void *context) {
	static_cast<DebugDrawContext *>(context)->data->spheres.push_back(DebugSphere{ p, radius, static_cast<uint32_t>(color), alpha });
}

static void dd_draw_capsule(b3Pos p1, b3Pos p2, float radius, b3HexColor color, float alpha, void *context) {
	static_cast<DebugDrawContext *>(context)->data->capsules.push_back(DebugCapsule{ p1, p2, radius, static_cast<uint32_t>(color), alpha });
}

static void dd_draw_bounds(b3AABB aabb, b3HexColor color, void *context) {
	static_cast<DebugDrawContext *>(context)->data->bounds.push_back(DebugBounds{ aabb, static_cast<uint32_t>(color) });
}

static void dd_draw_box(b3Vec3 extents, b3WorldTransform transform, b3HexColor color, void *context) {
	static_cast<DebugDrawContext *>(context)->data->boxes.push_back(DebugBox{ extents, transform, static_cast<uint32_t>(color) });
}

static void dd_draw_string(b3Pos p, const char *s, b3HexColor color, void *context) {
	static_cast<DebugDrawContext *>(context)->data->strings.push_back(DebugString{ p, s ? std::string(s) : std::string(), static_cast<uint32_t>(color) });
}

static b3DebugDraw make_collector_debug_draw(const b3DebugDraw &options, DebugDrawContext *ctx) {
	b3DebugDraw dd = options;
	dd.DrawShapeFcn = dd_draw_shape;
	dd.DrawSegmentFcn = dd_draw_segment;
	dd.DrawTransformFcn = dd_draw_transform;
	dd.DrawPointFcn = dd_draw_point;
	dd.DrawSphereFcn = dd_draw_sphere;
	dd.DrawCapsuleFcn = dd_draw_capsule;
	dd.DrawBoundsFcn = dd_draw_bounds;
	dd.DrawBoxFcn = dd_draw_box;
	dd.DrawStringFcn = dd_draw_string;
	dd.context = ctx;
	return dd;
}

} // namespace

// -----------------------------------------------------------------------------
// Registry API
// -----------------------------------------------------------------------------

int64_t register_hull_owned(b3HullData *ptr) {
	if (!ptr) return 0;
	Registry &reg = registry();
	std::lock_guard<std::mutex> lock(reg.mutex);
	int64_t h = reg.next_handle++;
	reg.hulls[h] = HullEntry{ HullKind::OwnedHeap, ptr, nullptr, ptr };
	return h;
}

int64_t register_box_hull_owned(const b3BoxHull &box) {
	b3BoxHull *copy = new b3BoxHull(box);
	Registry &reg = registry();
	std::lock_guard<std::mutex> lock(reg.mutex);
	int64_t h = reg.next_handle++;
	reg.hulls[h] = HullEntry{ HullKind::OwnedBox, nullptr, copy, &copy->base };
	return h;
}

int64_t register_hull_borrowed(const b3HullData *ptr) {
	if (!ptr) return 0;
	Registry &reg = registry();
	std::lock_guard<std::mutex> lock(reg.mutex);
	auto it = reg.borrowed_hulls.find(ptr);
	if (it != reg.borrowed_hulls.end()) return it->second;
	int64_t h = reg.next_handle++;
	reg.hulls[h] = HullEntry{ HullKind::Borrowed, nullptr, nullptr, ptr };
	reg.borrowed_hulls[ptr] = h;
	return h;
}

const b3HullData *resolve_hull(int64_t handle) {
	if (handle <= 0) return nullptr;
	Registry &reg = registry();
	std::lock_guard<std::mutex> lock(reg.mutex);
	auto it = reg.hulls.find(handle);
	return it != reg.hulls.end() ? it->second.const_ptr : nullptr;
}

bool destroy_hull_handle(int64_t handle) {
	if (handle <= 0) return false;
	Registry &reg = registry();
	std::lock_guard<std::mutex> lock(reg.mutex);
	auto it = reg.hulls.find(handle);
	if (it == reg.hulls.end()) return false;
	if (it->second.kind == HullKind::OwnedHeap && it->second.owned_ptr) {
		b3DestroyHull(it->second.owned_ptr);
	} else if (it->second.kind == HullKind::OwnedBox && it->second.box_ptr) {
		delete it->second.box_ptr;
	} else if (it->second.kind == HullKind::Borrowed) {
		reg.borrowed_hulls.erase(it->second.const_ptr);
	}
	reg.hulls.erase(it);
	return true;
}

int64_t register_mesh_owned(b3MeshData *ptr) {
	if (!ptr) return 0;
	Registry &reg = registry();
	std::lock_guard<std::mutex> lock(reg.mutex);
	int64_t h = reg.next_handle++;
	reg.meshes[h] = MeshEntry{ true, ptr, ptr };
	return h;
}

int64_t register_mesh_borrowed(const b3MeshData *ptr) {
	if (!ptr) return 0;
	Registry &reg = registry();
	std::lock_guard<std::mutex> lock(reg.mutex);
	auto it = reg.borrowed_meshes.find(ptr);
	if (it != reg.borrowed_meshes.end()) return it->second;
	int64_t h = reg.next_handle++;
	reg.meshes[h] = MeshEntry{ false, nullptr, ptr };
	reg.borrowed_meshes[ptr] = h;
	return h;
}

const b3MeshData *resolve_mesh(int64_t handle) {
	if (handle <= 0) return nullptr;
	Registry &reg = registry();
	std::lock_guard<std::mutex> lock(reg.mutex);
	auto it = reg.meshes.find(handle);
	return it != reg.meshes.end() ? it->second.const_ptr : nullptr;
}

bool destroy_mesh_handle(int64_t handle) {
	if (handle <= 0) return false;
	Registry &reg = registry();
	std::lock_guard<std::mutex> lock(reg.mutex);
	auto it = reg.meshes.find(handle);
	if (it == reg.meshes.end()) return false;
	if (it->second.owned && it->second.owned_ptr) {
		b3DestroyMesh(it->second.owned_ptr);
	} else if (!it->second.owned) {
		reg.borrowed_meshes.erase(it->second.const_ptr);
	}
	reg.meshes.erase(it);
	return true;
}

int64_t register_height_field_owned(b3HeightFieldData *ptr) {
	if (!ptr) return 0;
	Registry &reg = registry();
	std::lock_guard<std::mutex> lock(reg.mutex);
	int64_t h = reg.next_handle++;
	reg.height_fields[h] = HeightFieldEntry{ true, ptr, ptr };
	return h;
}

int64_t register_height_field_borrowed(const b3HeightFieldData *ptr) {
	if (!ptr) return 0;
	Registry &reg = registry();
	std::lock_guard<std::mutex> lock(reg.mutex);
	auto it = reg.borrowed_height_fields.find(ptr);
	if (it != reg.borrowed_height_fields.end()) return it->second;
	int64_t h = reg.next_handle++;
	reg.height_fields[h] = HeightFieldEntry{ false, nullptr, ptr };
	reg.borrowed_height_fields[ptr] = h;
	return h;
}

const b3HeightFieldData *resolve_height_field(int64_t handle) {
	if (handle <= 0) return nullptr;
	Registry &reg = registry();
	std::lock_guard<std::mutex> lock(reg.mutex);
	auto it = reg.height_fields.find(handle);
	return it != reg.height_fields.end() ? it->second.const_ptr : nullptr;
}

bool destroy_height_field_handle(int64_t handle) {
	if (handle <= 0) return false;
	Registry &reg = registry();
	std::lock_guard<std::mutex> lock(reg.mutex);
	auto it = reg.height_fields.find(handle);
	if (it == reg.height_fields.end()) return false;
	if (it->second.owned && it->second.owned_ptr) {
		b3DestroyHeightField(it->second.owned_ptr);
	} else if (!it->second.owned) {
		reg.borrowed_height_fields.erase(it->second.const_ptr);
	}
	reg.height_fields.erase(it);
	return true;
}

int64_t register_compound_owned(b3CompoundData *ptr) {
	if (!ptr) return 0;
	Registry &reg = registry();
	std::lock_guard<std::mutex> lock(reg.mutex);
	int64_t h = reg.next_handle++;
	reg.compounds[h] = CompoundEntry{ CompoundKind::OwnedBox3D, ptr, nullptr, ptr };
	return h;
}

int64_t register_compound_from_bytes(const uint8_t *bytes, int byte_count) {
	if (!bytes || byte_count < static_cast<int>(sizeof(b3CompoundData))) return 0;
	size_t qwords = static_cast<size_t>((byte_count + 7) / 8);
	uint64_t *buf = new uint64_t[qwords]();
	std::memcpy(buf, bytes, static_cast<size_t>(byte_count));
	const b3CompoundData *validated = b3ValidateCompound(reinterpret_cast<const uint8_t *>(buf), byte_count);
	if (!validated) {
		delete[] buf;
		return 0;
	}
	Registry &reg = registry();
	std::lock_guard<std::mutex> lock(reg.mutex);
	int64_t h = reg.next_handle++;
	reg.compounds[h] = CompoundEntry{ CompoundKind::OwnedBuffer, nullptr, buf, validated };
	return h;
}

int64_t register_compound_borrowed(const b3CompoundData *ptr) {
	if (!ptr) return 0;
	Registry &reg = registry();
	std::lock_guard<std::mutex> lock(reg.mutex);
	auto it = reg.borrowed_compounds.find(ptr);
	if (it != reg.borrowed_compounds.end()) return it->second;
	int64_t h = reg.next_handle++;
	reg.compounds[h] = CompoundEntry{ CompoundKind::Borrowed, nullptr, nullptr, ptr };
	reg.borrowed_compounds[ptr] = h;
	return h;
}

const b3CompoundData *resolve_compound(int64_t handle) {
	if (handle <= 0) return nullptr;
	Registry &reg = registry();
	std::lock_guard<std::mutex> lock(reg.mutex);
	auto it = reg.compounds.find(handle);
	return it != reg.compounds.end() ? it->second.const_ptr : nullptr;
}

bool destroy_compound_handle(int64_t handle) {
	if (handle <= 0) return false;
	Registry &reg = registry();
	std::lock_guard<std::mutex> lock(reg.mutex);
	auto it = reg.compounds.find(handle);
	if (it == reg.compounds.end()) return false;
	if (it->second.kind == CompoundKind::OwnedBox3D && it->second.owned_ptr) {
		b3DestroyCompound(it->second.owned_ptr);
	} else if (it->second.kind == CompoundKind::OwnedBuffer && it->second.buffer) {
		delete[] it->second.buffer;
	} else if (it->second.kind == CompoundKind::Borrowed) {
		reg.borrowed_compounds.erase(it->second.const_ptr);
	}
	reg.compounds.erase(it);
	return true;
}

int64_t register_recording_owned(b3Recording *ptr) {
	if (!ptr) return 0;
	Registry &reg = registry();
	std::lock_guard<std::mutex> lock(reg.mutex);
	int64_t h = reg.next_handle++;
	reg.recordings[h] = RecordingEntry{ ptr };
	return h;
}

b3Recording *resolve_recording(int64_t handle) {
	if (handle <= 0) return nullptr;
	Registry &reg = registry();
	std::lock_guard<std::mutex> lock(reg.mutex);
	auto it = reg.recordings.find(handle);
	return it != reg.recordings.end() ? it->second.ptr : nullptr;
}

bool destroy_recording_handle(int64_t handle) {
	if (handle <= 0) return false;
	Registry &reg = registry();
	std::lock_guard<std::mutex> lock(reg.mutex);
	auto it = reg.recordings.find(handle);
	if (it == reg.recordings.end()) return false;
	if (it->second.ptr) b3DestroyRecording(it->second.ptr);
	reg.recordings.erase(it);
	return true;
}

void cleanup_all_handles() {
	Registry &reg = registry();
	std::lock_guard<std::mutex> lock(reg.mutex);
	reg.clear_unlocked();
}

// -----------------------------------------------------------------------------
// Library info, timing, math, defaults, recordings
// -----------------------------------------------------------------------------

b3Version get_version() { return b3GetVersion(); }
int64_t get_byte_count() { return b3GetByteCount(); }
int get_world_count() { return b3GetWorldCount(); }
int get_max_world_count() { return b3GetMaxWorldCount(); }
bool is_avx2_available() { return b3IsAVX2Available(); }
bool is_double_precision() { return b3IsDoublePrecision(); }
int get_max_manifold_points() { return b3GetMaxManifoldPoints(); }

void set_length_units_per_meter(float length_units) {
	if (length_units > 0.0f && std::isfinite(length_units)) {
		b3SetLengthUnitsPerMeter(length_units);
	}
}

float get_length_units_per_meter() { return b3GetLengthUnitsPerMeter(); }
uint64_t get_ticks() { return b3GetTicks(); }
float get_milliseconds(uint64_t ticks) { return b3GetMilliseconds(ticks); }
float get_milliseconds_and_reset(uint64_t &ticks) { return b3GetMillisecondsAndReset(&ticks); }

uint32_t get_graph_color(int index) {
	if (index < 0 || index >= B3_GRAPH_COLOR_COUNT) return 0;
	return static_cast<uint32_t>(b3GetGraphColor(index));
}

b3CosSin compute_cos_sin(float radians) { return b3ComputeCosSin(radians); }
b3Quat make_quat_from_matrix(const b3Matrix3 &m) { return b3MakeQuatFromMatrix(&m); }
b3Quat compute_quat_between_unit_vectors(b3Vec3 v1, b3Vec3 v2) {
	return b3ComputeQuatBetweenUnitVectors(b3Normalize(v1), b3Normalize(v2));
}
b3Matrix3 steiner(float mass, b3Vec3 origin) { return b3Steiner(mass, origin); }
b3Vec3 point_to_segment_distance(b3Vec3 a, b3Vec3 b, b3Vec3 q) { return b3PointToSegmentDistance(a, b, q); }
b3SegmentDistanceResult line_distance(b3Vec3 p1, b3Vec3 d1, b3Vec3 p2, b3Vec3 d2) { return b3LineDistance(p1, d1, p2, d2); }
b3SegmentDistanceResult segment_distance(b3Vec3 p1, b3Vec3 q1, b3Vec3 p2, b3Vec3 q2) { return b3SegmentDistance(p1, q1, p2, q2); }

ScaleBoxResult scale_box(b3Vec3 half_widths, b3Transform transform, b3Vec3 post_scale, float min_half_width) {
	ScaleBoxResult out;
	out.half_widths = half_widths;
	out.transform = transform;
	out.transform.q = b3NormalizeQuat(out.transform.q);
	if (min_half_width <= 0.0f) min_half_width = 0.001f;
	b3ScaleBox(&out.half_widths, &out.transform, post_scale, min_half_width);
	return out;
}

b3WorldDef default_world_def() { return b3DefaultWorldDef(); }
b3BodyDef default_body_def() { return b3DefaultBodyDef(); }
b3ShapeDef default_shape_def() { return b3DefaultShapeDef(); }
b3Filter default_filter() { return b3DefaultFilter(); }
b3QueryFilter default_query_filter() { return b3DefaultQueryFilter(); }
b3SurfaceMaterial default_surface_material() { return b3DefaultSurfaceMaterial(); }
b3ExplosionDef default_explosion_def() { return b3DefaultExplosionDef(); }
b3DebugDraw default_debug_draw() { return b3DefaultDebugDraw(); }
b3ParallelJointDef default_parallel_joint_def() { return b3DefaultParallelJointDef(); }
b3MotionLockJointDef default_motion_lock_joint_def() { return b3DefaultMotionLockJointDef(); }
b3DistanceJointDef default_distance_joint_def() { return b3DefaultDistanceJointDef(); }
b3MotorJointDef default_motor_joint_def() { return b3DefaultMotorJointDef(); }
b3MoverJointDef default_mover_joint_def() { return b3DefaultMoverJointDef(); }
b3PogoJointDef default_pogo_joint_def() { return b3DefaultPogoJointDef(); }
b3FilterJointDef default_filter_joint_def() { return b3DefaultFilterJointDef(); }
b3PrismaticJointDef default_prismatic_joint_def() { return b3DefaultPrismaticJointDef(); }
b3RevoluteJointDef default_revolute_joint_def() { return b3DefaultRevoluteJointDef(); }
b3SphericalJointDef default_spherical_joint_def() { return b3DefaultSphericalJointDef(); }
b3TireJointDef default_tire_joint_def() { return b3DefaultTireJointDef(); }
b3WeldJointDef default_weld_joint_def() { return b3DefaultWeldJointDef(); }
b3WheelJointDef default_wheel_joint_def() { return b3DefaultWheelJointDef(); }

int64_t create_recording(int byte_capacity) {
	if (byte_capacity < 0) byte_capacity = 0;
	return register_recording_owned(b3CreateRecording(byte_capacity));
}

bool destroy_recording(int64_t recording_handle) { return destroy_recording_handle(recording_handle); }

int recording_get_size(int64_t recording_handle) {
	b3Recording *rec = resolve_recording(recording_handle);
	return rec ? b3Recording_GetSize(rec) : 0;
}

std::vector<uint8_t> recording_get_data(int64_t recording_handle) {
	b3Recording *rec = resolve_recording(recording_handle);
	if (!rec) return {};
	int size = b3Recording_GetSize(rec);
	const uint8_t *data = b3Recording_GetData(rec);
	if (!data || size <= 0) return {};
	return std::vector<uint8_t>(data, data + size);
}

bool save_recording_to_file(int64_t recording_handle, const std::string &path) {
	b3Recording *rec = resolve_recording(recording_handle);
	if (!rec || path.empty()) return false;
	return b3SaveRecordingToFile(rec, path.c_str());
}

int64_t load_recording_from_file(const std::string &path) {
	if (path.empty()) return 0;
	return register_recording_owned(b3LoadRecordingFromFile(path.c_str()));
}

bool validate_replay(const uint8_t *data, int size, int worker_count) {
	if (!data || size <= 0) return false;
	if (worker_count < 1) worker_count = 1;
	return b3ValidateReplay(data, size, worker_count);
}

// -----------------------------------------------------------------------------
// World API
// -----------------------------------------------------------------------------

int64_t create_world(const b3WorldDef &def) {
	b3WorldDef d = def;
	return pack_world_id(b3CreateWorld(&d));
}

void destroy_world(int64_t world_id) {
	b3WorldId id = unpack_world_id(world_id);
	if (!b3World_IsValid(id)) return;
	uint32_t key = b3StoreWorldId(id);
	{
		Registry &reg = registry();
		std::lock_guard<std::mutex> lock(reg.mutex);
		auto cf = reg.custom_filters.find(key);
		if (cf != reg.custom_filters.end()) {
			b3World_SetCustomFilterCallback(id, nullptr, nullptr);
			delete cf->second;
			reg.custom_filters.erase(cf);
		}
		auto ps = reg.pre_solve_filters.find(key);
		if (ps != reg.pre_solve_filters.end()) {
			b3World_SetPreSolveCallback(id, nullptr, nullptr);
			delete ps->second;
			reg.pre_solve_filters.erase(ps);
		}
	}
	b3DestroyWorld(id);
}

bool world_is_valid(int64_t world_id) { return b3World_IsValid(unpack_world_id(world_id)); }

void world_step(int64_t world_id, float time_step, int sub_step_count) {
	b3WorldId id = unpack_world_id(world_id);
	if (!b3World_IsValid(id)) return;
	if (sub_step_count < 1) sub_step_count = 1;
	b3World_Step(id, time_step, sub_step_count);
}

PullStepResult world_step_pull(int64_t world_id, float time_step, int sub_step_count) {
	PullStepResult out;
	b3WorldId id = unpack_world_id(world_id);
	if (!b3World_IsValid(id)) return out;
	if (sub_step_count < 1) sub_step_count = 1;

	b3TaskBatch batch = b3World_BeginStep(id, time_step, sub_step_count);
	std::vector<b3Task> deferred_tasks;
	while (batch.count > 0) {
		out.batch_count++;
		out.task_count += batch.count;
		out.join_count += batch.joinCount;
		for (int i = 0; i < batch.count; ++i) {
			const b3Task &t = batch.tasks[i];
			if (t.type >= 0 && t.type < b3_taskTypeCount) out.tasks_by_type[t.type]++;
			if (t.deferred) {
				deferred_tasks.push_back(t);
			} else if (t.fcn) {
				t.fcn(t.context);
			}
		}
		if (batch.joinCount > 0 && !deferred_tasks.empty()) {
			for (const b3Task &dt : deferred_tasks) {
				if (dt.fcn) dt.fcn(dt.context);
			}
			deferred_tasks.clear();
		}
		batch = b3World_ContinueStep(id);
	}
	for (const b3Task &dt : deferred_tasks) {
		if (dt.fcn) dt.fcn(dt.context);
	}
	return out;
}

DebugDrawData world_draw(int64_t world_id, const b3DebugDraw &options, uint64_t mask_bits) {
	DebugDrawData out;
	b3WorldId id = unpack_world_id(world_id);
	if (!b3World_IsValid(id)) return out;
	DebugDrawContext ctx{ &out, false };
	b3DebugDraw dd = make_collector_debug_draw(options, &ctx);
	b3World_Draw(id, &dd, mask_bits);
	return out;
}

b3AABB world_get_bounds(int64_t world_id) {
	b3WorldId id = unpack_world_id(world_id);
	return b3World_IsValid(id) ? b3World_GetBounds(id) : b3AABB{ b3Vec3_zero, b3Vec3_zero };
}

OwnedBodyEvents world_get_body_events(int64_t world_id) {
	OwnedBodyEvents out;
	b3WorldId id = unpack_world_id(world_id);
	if (!b3World_IsValid(id)) return out;
	b3BodyEvents ev = b3World_GetBodyEvents(id);
	if (ev.moveEvents && ev.moveCount > 0) out.move_events.assign(ev.moveEvents, ev.moveEvents + ev.moveCount);
	return out;
}

OwnedSensorEvents world_get_sensor_events(int64_t world_id) {
	OwnedSensorEvents out;
	b3WorldId id = unpack_world_id(world_id);
	if (!b3World_IsValid(id)) return out;
	b3SensorEvents ev = b3World_GetSensorEvents(id);
	if (ev.beginEvents && ev.beginCount > 0) out.begin_events.assign(ev.beginEvents, ev.beginEvents + ev.beginCount);
	if (ev.endEvents && ev.endCount > 0) out.end_events.assign(ev.endEvents, ev.endEvents + ev.endCount);
	return out;
}

OwnedContactEvents world_get_contact_events(int64_t world_id) {
	OwnedContactEvents out;
	b3WorldId id = unpack_world_id(world_id);
	if (!b3World_IsValid(id)) return out;
	b3ContactEvents ev = b3World_GetContactEvents(id);
	if (ev.beginEvents && ev.beginCount > 0) out.begin_events.assign(ev.beginEvents, ev.beginEvents + ev.beginCount);
	if (ev.endEvents && ev.endCount > 0) out.end_events.assign(ev.endEvents, ev.endEvents + ev.endCount);
	if (ev.hitEvents && ev.hitCount > 0) out.hit_events.assign(ev.hitEvents, ev.hitEvents + ev.hitCount);
	return out;
}

OwnedJointEvents world_get_joint_events(int64_t world_id) {
	OwnedJointEvents out;
	b3WorldId id = unpack_world_id(world_id);
	if (!b3World_IsValid(id)) return out;
	b3JointEvents ev = b3World_GetJointEvents(id);
	if (ev.jointEvents && ev.count > 0) out.joint_events.assign(ev.jointEvents, ev.jointEvents + ev.count);
	return out;
}

void world_enable_sleeping(int64_t world_id, bool flag) {
	b3WorldId id = unpack_world_id(world_id);
	if (b3World_IsValid(id)) b3World_EnableSleeping(id, flag);
}
bool world_is_sleeping_enabled(int64_t world_id) {
	b3WorldId id = unpack_world_id(world_id);
	return b3World_IsValid(id) ? b3World_IsSleepingEnabled(id) : false;
}
void world_enable_continuous(int64_t world_id, bool flag) {
	b3WorldId id = unpack_world_id(world_id);
	if (b3World_IsValid(id)) b3World_EnableContinuous(id, flag);
}
bool world_is_continuous_enabled(int64_t world_id) {
	b3WorldId id = unpack_world_id(world_id);
	return b3World_IsValid(id) ? b3World_IsContinuousEnabled(id) : false;
}
void world_set_restitution_threshold(int64_t world_id, float value) {
	b3WorldId id = unpack_world_id(world_id);
	if (b3World_IsValid(id) && std::isfinite(value) && value >= 0.0f) b3World_SetRestitutionThreshold(id, value);
}
float world_get_restitution_threshold(int64_t world_id) {
	b3WorldId id = unpack_world_id(world_id);
	return b3World_IsValid(id) ? b3World_GetRestitutionThreshold(id) : 0.0f;
}
void world_set_restitution_iterations(int64_t world_id, int iterations) {
	b3WorldId id = unpack_world_id(world_id);
	if (b3World_IsValid(id)) b3World_SetRestitutionIterations(id, std::clamp(iterations, 0, B3_MAX_RESTITUTION_ITERATIONS));
}
int world_get_restitution_iterations(int64_t world_id) {
	b3WorldId id = unpack_world_id(world_id);
	return b3World_IsValid(id) ? b3World_GetRestitutionIterations(id) : 0;
}
void world_enable_restitution_propagation(int64_t world_id, bool flag) {
	b3WorldId id = unpack_world_id(world_id);
	if (b3World_IsValid(id)) b3World_EnableRestitutionPropagation(id, flag);
}
bool world_is_restitution_propagation_enabled(int64_t world_id) {
	b3WorldId id = unpack_world_id(world_id);
	return b3World_IsValid(id) ? b3World_IsRestitutionPropagationEnabled(id) : false;
}
void world_set_hit_event_threshold(int64_t world_id, float value) {
	b3WorldId id = unpack_world_id(world_id);
	if (b3World_IsValid(id) && std::isfinite(value) && value >= 0.0f) b3World_SetHitEventThreshold(id, value);
}
float world_get_hit_event_threshold(int64_t world_id) {
	b3WorldId id = unpack_world_id(world_id);
	return b3World_IsValid(id) ? b3World_GetHitEventThreshold(id) : 0.0f;
}
void world_set_gravity(int64_t world_id, b3Vec3 gravity) {
	b3WorldId id = unpack_world_id(world_id);
	if (b3World_IsValid(id)) b3World_SetGravity(id, gravity);
}
b3Vec3 world_get_gravity(int64_t world_id) {
	b3WorldId id = unpack_world_id(world_id);
	return b3World_IsValid(id) ? b3World_GetGravity(id) : b3Vec3_zero;
}
void world_explode(int64_t world_id, const b3ExplosionDef &def) {
	b3WorldId id = unpack_world_id(world_id);
	if (b3World_IsValid(id)) b3World_Explode(id, &def);
}
void world_set_contact_tuning(int64_t world_id, float hertz, float damping_ratio, float contact_speed) {
	b3WorldId id = unpack_world_id(world_id);
	if (b3World_IsValid(id)) b3World_SetContactTuning(id, hertz, damping_ratio, contact_speed);
}
void world_set_contact_recycle_distance(int64_t world_id, float recycle_distance) {
	b3WorldId id = unpack_world_id(world_id);
	if (b3World_IsValid(id) && std::isfinite(recycle_distance) && recycle_distance >= 0.0f) b3World_SetContactRecycleDistance(id, recycle_distance);
}
float world_get_contact_recycle_distance(int64_t world_id) {
	b3WorldId id = unpack_world_id(world_id);
	return b3World_IsValid(id) ? b3World_GetContactRecycleDistance(id) : 0.0f;
}
void world_set_maximum_linear_speed(int64_t world_id, float maximum_linear_speed) {
	b3WorldId id = unpack_world_id(world_id);
	if (b3World_IsValid(id) && std::isfinite(maximum_linear_speed) && maximum_linear_speed > 0.0f) b3World_SetMaximumLinearSpeed(id, maximum_linear_speed);
}
float world_get_maximum_linear_speed(int64_t world_id) {
	b3WorldId id = unpack_world_id(world_id);
	return b3World_IsValid(id) ? b3World_GetMaximumLinearSpeed(id) : 0.0f;
}
void world_set_isotropic_inertia_tolerance(int64_t world_id, float tolerance) {
	b3WorldId id = unpack_world_id(world_id);
	if (b3World_IsValid(id) && std::isfinite(tolerance)) b3World_SetIsotropicInertiaTolerance(id, std::clamp(tolerance, 0.0f, 1.0f));
}
float world_get_isotropic_inertia_tolerance(int64_t world_id) {
	b3WorldId id = unpack_world_id(world_id);
	return b3World_IsValid(id) ? b3World_GetIsotropicInertiaTolerance(id) : 0.0f;
}
void world_enable_warm_starting(int64_t world_id, bool flag) {
	b3WorldId id = unpack_world_id(world_id);
	if (b3World_IsValid(id)) b3World_EnableWarmStarting(id, flag);
}
bool world_is_warm_starting_enabled(int64_t world_id) {
	b3WorldId id = unpack_world_id(world_id);
	return b3World_IsValid(id) ? b3World_IsWarmStartingEnabled(id) : false;
}
void world_enable_sse2_fallback(int64_t world_id, bool flag) {
	b3WorldId id = unpack_world_id(world_id);
	if (b3World_IsValid(id)) b3World_EnableSSE2Fallback(id, flag);
}
void world_enable_speculative(int64_t world_id, bool flag) {
	b3WorldId id = unpack_world_id(world_id);
	if (b3World_IsValid(id)) b3World_EnableSpeculative(id, flag);
}
int world_get_awake_body_count(int64_t world_id) {
	b3WorldId id = unpack_world_id(world_id);
	return b3World_IsValid(id) ? b3World_GetAwakeBodyCount(id) : 0;
}
b3Profile world_get_profile(int64_t world_id) {
	b3WorldId id = unpack_world_id(world_id);
	return b3World_IsValid(id) ? b3World_GetProfile(id) : b3Profile{};
}
b3Counters world_get_counters(int64_t world_id) {
	b3WorldId id = unpack_world_id(world_id);
	return b3World_IsValid(id) ? b3World_GetCounters(id) : b3Counters{};
}
b3Capacity world_get_max_capacity(int64_t world_id) {
	b3WorldId id = unpack_world_id(world_id);
	return b3World_IsValid(id) ? b3World_GetMaxCapacity(id) : b3Capacity{};
}
void world_set_user_data(int64_t world_id, int64_t user_data) {
	b3WorldId id = unpack_world_id(world_id);
	if (b3World_IsValid(id)) b3World_SetUserData(id, reinterpret_cast<void *>(static_cast<uintptr_t>(user_data)));
}
int64_t world_get_user_data(int64_t world_id) {
	b3WorldId id = unpack_world_id(world_id);
	return b3World_IsValid(id) ? static_cast<int64_t>(reinterpret_cast<uintptr_t>(b3World_GetUserData(id))) : 0;
}

void world_set_friction_mixing_rule(int64_t world_id, MixingRule rule) {
	b3WorldId id = unpack_world_id(world_id);
	if (!b3World_IsValid(id)) return;
	b3FrictionCallback *cb = nullptr;
	switch (rule) {
		case MixingRule::Default: cb = nullptr; break;
		case MixingRule::Min: cb = mix_min; break;
		case MixingRule::Max: cb = mix_max; break;
		case MixingRule::Average: cb = mix_avg; break;
		case MixingRule::Multiply: cb = mix_mul; break;
		case MixingRule::Godot: cb = mix_godot_friction; break;
	}
	b3World_SetFrictionCallback(id, cb);
}

void world_set_restitution_mixing_rule(int64_t world_id, MixingRule rule) {
	b3WorldId id = unpack_world_id(world_id);
	if (!b3World_IsValid(id)) return;
	b3RestitutionCallback *cb = nullptr;
	switch (rule) {
		case MixingRule::Default: cb = nullptr; break;
		case MixingRule::Min: cb = mix_min; break;
		case MixingRule::Max: cb = mix_max; break;
		case MixingRule::Average: cb = mix_avg; break;
		case MixingRule::Multiply: cb = mix_mul; break;
		case MixingRule::Godot: cb = mix_godot_restitution; break;
	}
	b3World_SetRestitutionCallback(id, cb);
}

void world_set_custom_filter_enabled(int64_t world_id, bool enabled) {
	b3WorldId id = unpack_world_id(world_id);
	if (!b3World_IsValid(id)) return;
	if (!enabled) {
		b3World_SetCustomFilterCallback(id, nullptr, nullptr);
		return;
	}
	WorldFilterTable *tbl = get_or_create_filter_table(registry().custom_filters, b3StoreWorldId(id));
	b3World_SetCustomFilterCallback(id, custom_filter_callback_fn, tbl);
}

void world_custom_filter_add_ignored_pair(int64_t world_id, int64_t shape_id_a, int64_t shape_id_b) {
	b3WorldId id = unpack_world_id(world_id);
	if (!b3World_IsValid(id)) return;
	WorldFilterTable *tbl = get_or_create_filter_table(registry().custom_filters, b3StoreWorldId(id));
	std::lock_guard<std::mutex> lock(tbl->mutex);
	tbl->ignored_pairs.insert(make_canonical_pair(shape_id_a, shape_id_b));
}

void world_custom_filter_remove_ignored_pair(int64_t world_id, int64_t shape_id_a, int64_t shape_id_b) {
	b3WorldId id = unpack_world_id(world_id);
	if (!b3World_IsValid(id)) return;
	WorldFilterTable *tbl = get_or_create_filter_table(registry().custom_filters, b3StoreWorldId(id));
	std::lock_guard<std::mutex> lock(tbl->mutex);
	tbl->ignored_pairs.erase(make_canonical_pair(shape_id_a, shape_id_b));
}

void world_custom_filter_clear(int64_t world_id) {
	b3WorldId id = unpack_world_id(world_id);
	if (!b3World_IsValid(id)) return;
	WorldFilterTable *tbl = get_or_create_filter_table(registry().custom_filters, b3StoreWorldId(id));
	std::lock_guard<std::mutex> lock(tbl->mutex);
	tbl->ignored_pairs.clear();
}

void world_set_pre_solve_enabled(int64_t world_id, bool enabled) {
	b3WorldId id = unpack_world_id(world_id);
	if (!b3World_IsValid(id)) return;
	if (!enabled) {
		b3World_SetPreSolveCallback(id, nullptr, nullptr);
		return;
	}
	WorldFilterTable *tbl = get_or_create_filter_table(registry().pre_solve_filters, b3StoreWorldId(id));
	b3World_SetPreSolveCallback(id, pre_solve_callback_fn, tbl);
}

void world_pre_solve_add_ignored_pair(int64_t world_id, int64_t shape_id_a, int64_t shape_id_b) {
	b3WorldId id = unpack_world_id(world_id);
	if (!b3World_IsValid(id)) return;
	WorldFilterTable *tbl = get_or_create_filter_table(registry().pre_solve_filters, b3StoreWorldId(id));
	std::lock_guard<std::mutex> lock(tbl->mutex);
	tbl->ignored_pairs.insert(make_canonical_pair(shape_id_a, shape_id_b));
}

void world_pre_solve_remove_ignored_pair(int64_t world_id, int64_t shape_id_a, int64_t shape_id_b) {
	b3WorldId id = unpack_world_id(world_id);
	if (!b3World_IsValid(id)) return;
	WorldFilterTable *tbl = get_or_create_filter_table(registry().pre_solve_filters, b3StoreWorldId(id));
	std::lock_guard<std::mutex> lock(tbl->mutex);
	tbl->ignored_pairs.erase(make_canonical_pair(shape_id_a, shape_id_b));
}

void world_pre_solve_clear(int64_t world_id) {
	b3WorldId id = unpack_world_id(world_id);
	if (!b3World_IsValid(id)) return;
	WorldFilterTable *tbl = get_or_create_filter_table(registry().pre_solve_filters, b3StoreWorldId(id));
	std::lock_guard<std::mutex> lock(tbl->mutex);
	tbl->ignored_pairs.clear();
}

void world_set_worker_count(int64_t world_id, int count) {
	b3WorldId id = unpack_world_id(world_id);
	if (b3World_IsValid(id)) b3World_SetWorkerCount(id, std::clamp(count, 1, B3_MAX_WORKERS));
}
int world_get_worker_count(int64_t world_id) {
	b3WorldId id = unpack_world_id(world_id);
	return b3World_IsValid(id) ? b3World_GetWorkerCount(id) : 0;
}
void world_dump_memory_stats(int64_t world_id) {
	b3WorldId id = unpack_world_id(world_id);
	if (b3World_IsValid(id)) b3World_DumpMemoryStats(id);
}
bool world_start_recording(int64_t world_id, int64_t recording_handle) {
	b3WorldId id = unpack_world_id(world_id);
	b3Recording *rec = resolve_recording(recording_handle);
	if (!b3World_IsValid(id) || !rec) return false;
	b3World_StartRecording(id, rec);
	return true;
}
void world_stop_recording(int64_t world_id) {
	b3WorldId id = unpack_world_id(world_id);
	if (b3World_IsValid(id)) b3World_StopRecording(id);
}

// -----------------------------------------------------------------------------
// DynamicTree implementation
// -----------------------------------------------------------------------------

DynamicTree::~DynamicTree() { destroy(); }

bool DynamicTree::create(int proxy_capacity) {
	destroy();
	if (proxy_capacity < 1) proxy_capacity = 1;
	tree = b3DynamicTree_Create(proxy_capacity);
	created = (tree.nodes != nullptr);
	return created;
}

void DynamicTree::destroy() {
	if (created) {
		b3DynamicTree_Destroy(&tree);
		tree = {};
		created = false;
	}
}

bool DynamicTree::is_proxy_valid(int proxy_id) const {
	if (!created || proxy_id < 0 || proxy_id >= tree.proxyCapacity) return false;
	return tree.proxies[proxy_id].node != B3_NULL_INDEX;
}

int DynamicTree::create_proxy(b3AABB aabb, uint64_t category_bits, uint64_t user_data) {
	return created ? b3DynamicTree_CreateProxy(&tree, aabb, category_bits, user_data) : -1;
}
void DynamicTree::destroy_proxy(int proxy_id) {
	if (is_proxy_valid(proxy_id)) b3DynamicTree_DestroyProxy(&tree, proxy_id);
}
void DynamicTree::move_proxy(int proxy_id, b3AABB aabb) {
	if (is_proxy_valid(proxy_id)) b3DynamicTree_MoveProxy(&tree, proxy_id, aabb);
}
void DynamicTree::enlarge_proxy(int proxy_id, b3AABB aabb) {
	if (is_proxy_valid(proxy_id)) b3DynamicTree_EnlargeProxy(&tree, proxy_id, aabb);
}
void DynamicTree::set_category_bits(int proxy_id, uint64_t category_bits) {
	if (is_proxy_valid(proxy_id)) b3DynamicTree_SetCategoryBits(&tree, proxy_id, category_bits);
}
uint64_t DynamicTree::get_category_bits(int proxy_id) const {
	// Read-only query; Box3D declares this one getter with a non-const tree, unlike its siblings.
	return is_proxy_valid(proxy_id) ? b3DynamicTree_GetCategoryBits(const_cast<b3DynamicTree *>(&tree), proxy_id) : 0;
}
uint64_t DynamicTree::get_user_data(int proxy_id) const {
	return is_proxy_valid(proxy_id) ? b3DynamicTree_GetUserData(&tree, proxy_id) : 0;
}
b3AABB DynamicTree::get_aabb(int proxy_id) const {
	return is_proxy_valid(proxy_id) ? b3DynamicTree_GetAABB(&tree, proxy_id) : b3AABB{ b3Vec3_zero, b3Vec3_zero };
}

TreeQueryResult DynamicTree::query(b3AABB aabb, uint64_t mask_bits, bool require_all_bits, int max_results) const {
	TreeQueryResult out;
	if (!created) return out;
	// The bound methods default max_results to 0: that has to mean every hit, not none
	max_results = max_results > 0 ? max_results : std::numeric_limits<int>::max();
	struct Ctx {
		std::vector<TreeProxyHit> *hits;
		int max_results;
	} ctx{ &out.hits, max_results };
	auto cb = [](int proxy_id, uint64_t user_data, void *context) -> bool {
		auto *c = static_cast<Ctx *>(context);
		c->hits->push_back(TreeProxyHit{ proxy_id, user_data });
		return static_cast<int>(c->hits->size()) < c->max_results;
	};
	out.stats = b3DynamicTree_Query(&tree, aabb, mask_bits, require_all_bits, cb, &ctx);
	return out;
}

TreeClosestResult DynamicTree::query_closest(b3Vec3 point, uint64_t mask_bits, bool require_all_bits, float max_distance_sqr) const {
	TreeClosestResult out;
	out.min_distance_sqr = max_distance_sqr;
	if (!created || max_distance_sqr < 0.0f) return out;
	struct Ctx {
		const b3DynamicTree *tree;
		b3Vec3 point;
		TreeClosestResult *out;
	} ctx{ &tree, point, &out };
	auto cb = [](float distance_sqr_min, int proxy_id, uint64_t user_data, void *context) -> float {
		auto *c = static_cast<Ctx *>(context);
		b3AABB aabb = b3DynamicTree_GetAABB(c->tree, proxy_id);
		b3Vec3 closest = b3ClosestPointToAABB(c->point, aabb);
		float d2 = b3DistanceSquared(c->point, closest);
		if (d2 <= distance_sqr_min) {
			c->out->proxy_id = proxy_id;
			c->out->user_data = user_data;
			c->out->min_distance_sqr = d2;
			c->out->found = true;
			return d2;
		}
		return distance_sqr_min;
	};
	float min_d2 = max_distance_sqr;
	out.stats = b3DynamicTree_QueryClosest(&tree, point, mask_bits, require_all_bits, cb, &ctx, &min_d2);
	if (out.found) out.min_distance_sqr = min_d2;
	return out;
}

TreeCastResult DynamicTree::ray_cast(const b3RayCastInput &input, uint64_t mask_bits, bool require_all_bits, int max_results) const {
	TreeCastResult out;
	if (!created) return out;
	max_results = max_results > 0 ? max_results : std::numeric_limits<int>::max(); // 0 is every hit, see query()
	struct Ctx {
		std::vector<TreeCastHit> *hits;
		int max_results;
	} ctx{ &out.hits, max_results };
	auto cb = [](const b3RayCastInput *in, int proxy_id, uint64_t user_data, void *context) -> float {
		auto *c = static_cast<Ctx *>(context);
		c->hits->push_back(TreeCastHit{ proxy_id, user_data, in->maxFraction });
		return static_cast<int>(c->hits->size()) >= c->max_results ? 0.0f : in->maxFraction;
	};
	out.stats = b3DynamicTree_RayCast(&tree, &input, mask_bits, require_all_bits, cb, &ctx);
	return out;
}

TreeCastResult DynamicTree::box_cast(const b3BoxCastInput &input, uint64_t mask_bits, bool require_all_bits, int max_results) const {
	TreeCastResult out;
	if (!created) return out;
	max_results = max_results > 0 ? max_results : std::numeric_limits<int>::max(); // 0 is every hit, see query()
	struct Ctx {
		std::vector<TreeCastHit> *hits;
		int max_results;
	} ctx{ &out.hits, max_results };
	auto cb = [](const b3BoxCastInput *in, int proxy_id, uint64_t user_data, void *context) -> float {
		auto *c = static_cast<Ctx *>(context);
		c->hits->push_back(TreeCastHit{ proxy_id, user_data, in->maxFraction });
		return static_cast<int>(c->hits->size()) >= c->max_results ? 0.0f : in->maxFraction;
	};
	out.stats = b3DynamicTree_BoxCast(&tree, &input, mask_bits, require_all_bits, cb, &ctx);
	return out;
}

int DynamicTree::get_height() const { return created ? b3DynamicTree_GetHeight(&tree) : 0; }
float DynamicTree::get_area_ratio() const { return created ? b3DynamicTree_GetAreaRatio(&tree) : 0.0f; }
b3AABB DynamicTree::get_root_bounds() const { return created ? b3DynamicTree_GetRootBounds(&tree) : b3AABB{ b3Vec3_zero, b3Vec3_zero }; }
int DynamicTree::get_proxy_count() const { return created ? b3DynamicTree_GetProxyCount(&tree) : 0; }
int DynamicTree::rebuild(bool full_build) { return created ? b3DynamicTree_Rebuild(&tree, full_build) : 0; }
int DynamicTree::get_byte_count() const { return created ? b3DynamicTree_GetByteCount(&tree) : 0; }
bool DynamicTree::validate() const {
	if (!created) return false;
	b3DynamicTree_Validate(&tree);
	return true;
}
bool DynamicTree::validate_no_moved() const {
	if (!created) return false;
	b3DynamicTree_ValidateNoMoved(&tree);
	return true;
}
bool DynamicTree::save(const std::string &file_name) const {
	if (!created || file_name.empty()) return false;
	b3DynamicTree_Save(&tree, file_name.c_str());
	return true;
}
bool DynamicTree::load(const std::string &file_name, float scale) {
	if (file_name.empty() || scale <= 0.0f) return false;
	b3DynamicTree loaded = b3DynamicTree_Load(file_name.c_str(), scale);
	if (loaded.version != B3_DYNAMIC_TREE_VERSION || loaded.nodes == nullptr) return false;
	destroy();
	tree = loaded;
	created = true;
	return true;
}

// -----------------------------------------------------------------------------
// RecPlayer implementation
// -----------------------------------------------------------------------------

RecPlayer::~RecPlayer() { destroy(); }

void *RecPlayer::create_debug_shape_cb(const b3DebugShape *debug_shape, void *user_context) {
	auto *self = static_cast<RecPlayer *>(user_context);
	auto *tok = new TrackedShapeToken();
	if (debug_shape) {
		tok->shape_id = pack_shape_id(debug_shape->shapeId);
		tok->shape_type = static_cast<int32_t>(debug_shape->type);
	}
	if (self) self->tracked_shape_count++;
	return tok;
}

void RecPlayer::destroy_debug_shape_cb(void *user_shape, void *user_context) {
	auto *self = static_cast<RecPlayer *>(user_context);
	if (user_shape) {
		delete static_cast<TrackedShapeToken *>(user_shape);
		if (self && self->tracked_shape_count > 0) self->tracked_shape_count--;
	}
}

bool RecPlayer::create(const uint8_t *data, int size, int worker_count) {
	destroy();
	if (!data || size <= 0) return false;
	if (worker_count < 1) worker_count = 1;
	player = b3CreatePlayer(data, size, worker_count);
	return player != nullptr;
}

void RecPlayer::destroy() {
	if (player) {
		b3DestroyPlayer(player);
		player = nullptr;
	}
	tracked_shape_count = 0;
}

bool RecPlayer::step_frame() { return player ? b3RecPlayer_StepFrame(player) : false; }
void RecPlayer::sub_step_frame() { if (player) b3RecPlayer_SubStepFrame(player); }
void RecPlayer::restart() { if (player) b3RecPlayer_Restart(player); }
void RecPlayer::seek_frame(int target_frame) {
	if (!player) return;
	int count = b3RecPlayer_GetFrameCount(player);
	b3RecPlayer_SeekFrame(player, std::clamp(target_frame, 0, std::max(0, count)));
}

int64_t RecPlayer::get_world_id() const { return player ? pack_world_id(b3RecPlayer_GetWorldId(player)) : 0; }
int RecPlayer::get_frame() const { return player ? b3RecPlayer_GetFrame(player) : 0; }
int RecPlayer::get_frame_count() const { return player ? b3RecPlayer_GetFrameCount(player) : 0; }
bool RecPlayer::is_at_end() const { return player ? b3RecPlayer_IsAtEnd(player) : true; }
bool RecPlayer::is_at_pre_step() const { return player ? b3RecPlayer_IsAtPreStep(player) : false; }
bool RecPlayer::has_diverged() const { return player ? b3RecPlayer_HasDiverged(player) : false; }
b3RecPlayerInfo RecPlayer::get_info() const { return player ? b3RecPlayer_GetInfo(player) : b3RecPlayerInfo{}; }
int RecPlayer::get_diverge_frame() const { return player ? b3RecPlayer_GetDivergeFrame(player) : -1; }
void RecPlayer::set_worker_count(int count) { if (player) b3RecPlayer_SetWorkerCount(player, std::clamp(count, 1, B3_MAX_WORKERS)); }
void RecPlayer::set_keyframe_policy(size_t budget_bytes, int min_interval_frames) { if (player) b3RecPlayer_SetKeyframePolicy(player, budget_bytes, min_interval_frames); }
size_t RecPlayer::get_keyframe_budget() const { return player ? b3RecPlayer_GetKeyframeBudget(player) : 0; }
int RecPlayer::get_keyframe_min_interval() const { return player ? b3RecPlayer_GetKeyframeMinInterval(player) : 0; }
int RecPlayer::get_keyframe_interval() const { return player ? b3RecPlayer_GetKeyframeInterval(player) : 0; }
size_t RecPlayer::get_keyframe_bytes() const { return player ? b3RecPlayer_GetKeyframeBytes(player) : 0; }
int RecPlayer::get_body_count() const { return player ? b3RecPlayer_GetBodyCount(player) : 0; }

int64_t RecPlayer::get_body_id(int index) const {
	if (!player || index < 0 || index >= b3RecPlayer_GetBodyCount(player)) return 0;
	return pack_body_id(b3RecPlayer_GetBodyId(player, index));
}

void RecPlayer::enable_debug_shape_tracking() {
	if (!player) return;
	b3RecPlayer_SetDebugShapeCallbacks(player, create_debug_shape_cb, destroy_debug_shape_cb, this);
}

int RecPlayer::get_tracked_debug_shape_count() const { return tracked_shape_count; }

DebugDrawData RecPlayer::draw_frame_queries(const b3DebugDraw &options, int query_index, int selected_index) {
	DebugDrawData out;
	if (!player) return out;
	DebugDrawContext ctx{ &out, true };
	b3DebugDraw dd = make_collector_debug_draw(options, &ctx);
	b3RecPlayer_DrawFrameQueries(player, &dd, query_index, selected_index);
	return out;
}

int RecPlayer::get_frame_query_count() const { return player ? b3RecPlayer_GetFrameQueryCount(player) : 0; }

OwnedRecQueryInfo RecPlayer::get_frame_query(int index) const {
	OwnedRecQueryInfo out;
	if (!player || index < 0 || index >= b3RecPlayer_GetFrameQueryCount(player)) return out;
	b3RecQueryInfo info = b3RecPlayer_GetFrameQuery(player, index);
	out.valid = true;
	out.type = info.type;
	out.filter = info.filter;
	if (info.filter.name) out.filter_name = info.filter.name;
	out.aabb = info.aabb;
	out.origin = info.origin;
	out.translation = info.translation;
	out.hit_count = info.hitCount;
	out.key = info.key;
	out.id = info.id;
	if (info.name) out.name = info.name;
	return out;
}

b3RecQueryHit RecPlayer::get_frame_query_hit(int query_index, int hit_index) const {
	if (!player) return b3RecQueryHit{};
	if (query_index < 0 || query_index >= b3RecPlayer_GetFrameQueryCount(player)) return b3RecQueryHit{};
	b3RecQueryInfo info = b3RecPlayer_GetFrameQuery(player, query_index);
	if (hit_index < 0 || hit_index >= info.hitCount) return b3RecQueryHit{};
	return b3RecPlayer_GetFrameQueryHit(player, query_index, hit_index);
}

} // namespace b3n
