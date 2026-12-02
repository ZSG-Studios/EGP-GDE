#include "box3d_concave_polygon_shape_3d.h"
#include "../bodies/box3d_collision_object_3d.h"
#include "box3d_shape_instance.h"

void Box3DConcavePolygonShape3D::add_to_body(Box3DShapeInstance *p_instance) const {
	Box3DCollisionObject3D *object = p_instance->get_collision_object();
	ERR_FAIL_NULL(object);

	if (!object->is_static()) {
		WARN_PRINT_ONCE("Box3D: ConcavePolygonShape3D only generates collision contacts on static bodies.");
	}

	b3MeshData *mesh_data = make_mesh(p_instance->get_local_scaled_transform(), data);
	if (!mesh_data) {
		return;
	}

	// Instance owns the b3MeshData and frees it after b3DestroyShape runs.
	p_instance->set_owned_mesh(mesh_data);

	b3ShapeDef shape_def = p_instance->get_shape_def();
	b3ShapeId id = b3CreateMeshShape(object->get_body_id(), &shape_def, mesh_data, b3Vec3_one);
	p_instance->add_shape_id(id);
}

b3MeshData *Box3DConcavePolygonShape3D::make_mesh(const Transform3D &p_transform, const Variant &p_data) {
	PackedVector3Array faces;
	bool backface_collision = false;

	if (p_data.get_type() == Variant::DICTIONARY) {
		Dictionary dict = p_data;
		Variant v_faces = dict.get("faces", Variant());
		ERR_FAIL_COND_V(v_faces.get_type() != Variant::PACKED_VECTOR3_ARRAY, nullptr);
		faces = v_faces;

		Variant v_backface = dict.get("backface_collision", false);
		if (v_backface.get_type() == Variant::BOOL) {
			backface_collision = v_backface;
		}
	} else if (p_data.get_type() == Variant::PACKED_VECTOR3_ARRAY) {
		faces = p_data;
	} else {
		ERR_FAIL_V_MSG(nullptr, "Box3D: Invalid data for ConcavePolygonShape3D.");
	}

	int vertex_count = (int)faces.size();
	if (vertex_count < 3) {
		return nullptr;
	}
	ERR_FAIL_COND_V(vertex_count % 3 != 0, nullptr);

	int tri_count = vertex_count / 3;
	bool flip_winding = p_transform.basis.determinant() < 0.0f;

	LocalVector<b3Vec3> vertices;
	vertices.resize(vertex_count);
	const Vector3 *src = faces.ptr();
	for (int i = 0; i < vertex_count; i++) {
		vertices[i] = to_box3d(p_transform.xform(src[i]));
	}

	int total_tris = backface_collision ? (tri_count * 2) : tri_count;
	LocalVector<int32_t> indices;
	indices.resize(total_tris * 3);

	for (int t = 0; t < tri_count; t++) {
		int i0 = t * 3 + 0;
		int i1 = t * 3 + 1;
		int i2 = t * 3 + 2;
		if (flip_winding) {
			indices[t * 3 + 0] = i0;
			indices[t * 3 + 1] = i2;
			indices[t * 3 + 2] = i1;
		} else {
			indices[t * 3 + 0] = i0;
			indices[t * 3 + 1] = i1;
			indices[t * 3 + 2] = i2;
		}
		if (backface_collision) {
			int bt = tri_count + t;
			indices[bt * 3 + 0] = indices[t * 3 + 0];
			indices[bt * 3 + 1] = indices[t * 3 + 2];
			indices[bt * 3 + 2] = indices[t * 3 + 1];
		}
	}

	b3MeshDef def = {};
	def.vertices = vertices.ptr();
	def.stride = 0;
	def.indices = indices.ptr();
	def.materialIndices = nullptr;
	def.weldTolerance = B3_LINEAR_SLOP;
	def.vertexCount = vertex_count;
	def.triangleCount = total_tris;
	def.weldVertices = true;
	def.useMedianSplit = false;
	def.identifyEdges = !backface_collision;
	// Godot ConcavePolygonShape3D uses clockwise front-face winding.
	def.clockWiseWinding = true;

	b3MeshData *mesh = b3CreateMesh(&def, nullptr, 0);
	ERR_FAIL_NULL_V_MSG(mesh, nullptr, "Box3D: Failed to create triangle mesh.");

	return mesh;
}
