#include "box3d_height_map_shape_3d.h"
#include "../bodies/box3d_collision_object_3d.h"
#include "box3d_shape_instance.h"

#include <cfloat>
#include <cmath>

static bool extract_heights(const Variant &p_heights, LocalVector<float> &r_out) {
	if (p_heights.get_type() == Variant::PACKED_FLOAT32_ARRAY) {
		PackedFloat32Array arr = p_heights;
		int count = (int)arr.size();
		r_out.resize((uint32_t)count);
		const float *ptr = arr.ptr();
		for (int i = 0; i < count; i++) {
			r_out[i] = ptr[i];
		}
		return true;
	}
	if (p_heights.get_type() == Variant::PACKED_FLOAT64_ARRAY) {
		PackedFloat64Array arr = p_heights;
		r_out.resize((uint32_t)arr.size());
		const double *ptr = arr.ptr();
		for (int i = 0; i < arr.size(); i++) {
			r_out[i] = (float)ptr[i];
		}
		return true;
	}
	return false;
}

void Box3DHeightMapShape3D::add_to_body(Box3DShapeInstance *p_instance) const {
	Box3DCollisionObject3D *object = p_instance->get_collision_object();
	ERR_FAIL_NULL(object);

	if (!object->is_static()) {
		WARN_PRINT_ONCE("Box3D: HeightMapShape3D only generates collision contacts on static bodies.");
	}

	Transform3D local_xf = p_instance->get_local_scaled_transform();
	b3ShapeDef shape_def = p_instance->get_shape_def();

	// Godot's HeightMapShape3D is centered on its origin and can carry an arbitrary CollisionShape3D
	// transform (offset, rotation, non-uniform scale). Box3D's native b3HeightFieldData cannot
	// represent that: the shape is placed only by its owning body's transform (b3ShapeDef has no
	// placement fields, and unlike hulls there is no transformed variant), and the grid starts at a
	// corner rather than the center. So the height map is always built as a centered triangle mesh,
	// which preserves exact placement, transforms, and holes.
	b3MeshData *mesh = make_heightmap_mesh(local_xf, data);
	if (!mesh) {
		return;
	}

	p_instance->set_owned_mesh(mesh);
	b3ShapeId id = b3CreateMeshShape(object->get_body_id(), &shape_def, mesh, b3Vec3_one);
	p_instance->add_shape_id(id);
}

b3MeshData *Box3DHeightMapShape3D::make_heightmap_mesh(const Transform3D &p_transform, const Variant &p_data) {
	ERR_FAIL_COND_V(p_data.get_type() != Variant::DICTIONARY, nullptr);

	Dictionary dict = p_data;
	int width = dict.get("width", 0);
	int depth = dict.get("depth", 0);
	if (width < 2 || depth < 2) {
		return nullptr;
	}

	LocalVector<float> heights;
	ERR_FAIL_COND_V(!extract_heights(dict.get("heights", Variant()), heights), nullptr);
	ERR_FAIL_COND_V((int)heights.size() != width * depth, nullptr);

	float offset_x = -0.5f * (float)(width - 1);
	float offset_z = -0.5f * (float)(depth - 1);

	LocalVector<b3Vec3> vertices;
	vertices.resize(width * depth);
	for (int z = 0; z < depth; z++) {
		for (int x = 0; x < width; x++) {
			int idx = z * width + x;
			float h = heights[idx];
			if (std::isnan(h) || h == FLT_MAX) {
				h = 0.0f;
			}
			Vector3 pt(offset_x + (float)x, h, offset_z + (float)z);
			vertices[idx] = to_box3d(p_transform.xform(pt));
		}
	}

	bool flip_winding = p_transform.basis.determinant() < 0.0f;
	LocalVector<int32_t> indices;
	indices.reserve((width - 1) * (depth - 1) * 6);

	auto is_hole = [&](int p_idx) {
		float h = heights[p_idx];
		return std::isnan(h) || h == FLT_MAX;
	};

	for (int z = 0; z < depth - 1; z++) {
		for (int x = 0; x < width - 1; x++) {
			int i00 = z * width + x;
			int i10 = i00 + 1;
			int i01 = (z + 1) * width + x;
			int i11 = i01 + 1;

			if (is_hole(i00) || is_hole(i10) || is_hole(i01) || is_hole(i11)) {
				continue;
			}

			// Emit CCW triangles (+Y normal): (i00, i01, i10) and (i10, i01, i11)
			if (flip_winding) {
				indices.push_back(i00);
				indices.push_back(i10);
				indices.push_back(i01);

				indices.push_back(i10);
				indices.push_back(i11);
				indices.push_back(i01);
			} else {
				indices.push_back(i00);
				indices.push_back(i01);
				indices.push_back(i10);

				indices.push_back(i10);
				indices.push_back(i01);
				indices.push_back(i11);
			}
		}
	}

	int tri_count = (int)indices.size() / 3;
	if (tri_count == 0) {
		return nullptr;
	}

	b3MeshDef def = {};
	def.vertices = vertices.ptr();
	def.stride = 0;
	def.indices = indices.ptr();
	def.materialIndices = nullptr;
	def.weldTolerance = 0.0f;
	def.vertexCount = (int)vertices.size();
	def.triangleCount = tri_count;
	def.weldVertices = false;
	def.useMedianSplit = true;
	def.identifyEdges = true;
	def.clockWiseWinding = false;

	b3MeshData *mesh = b3CreateMesh(&def, nullptr, 0);
	ERR_FAIL_NULL_V_MSG(mesh, nullptr, "Box3D: Failed to create heightmap mesh.");
	return mesh;
}
