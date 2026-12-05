#include "box3d_globals.h"

#include <cmath>
#include <cstring>

void box3d_set_length_units_per_meter(float p_value) {
	ERR_FAIL_COND_MSG(p_value <= 0.0f, "Length units per meter must be positive.");
	b3SetLengthUnitsPerMeter(p_value);
}

bool Box3DShapePrimitive::build_proxy(Box3DProxyStorage &r_storage, const b3Transform &p_transform, float p_extra_radius) const {
	float total_radius = extra_radius + p_extra_radius;
	switch (type) {
		case b3_sphereShape: {
			r_storage.points[0] = b3TransformPoint(p_transform, sphere.center);
			r_storage.count = 1;
			r_storage.radius = sphere.radius + total_radius;
			return true;
		}
		case b3_capsuleShape: {
			r_storage.points[0] = b3TransformPoint(p_transform, capsule.center1);
			r_storage.points[1] = b3TransformPoint(p_transform, capsule.center2);
			r_storage.count = 2;
			r_storage.radius = capsule.radius + total_radius;
			return true;
		}
		case b3_hullShape: {
			const b3HullData *h = get_hull_ptr();
			ERR_FAIL_NULL_V(h, false);
			const b3Vec3 *pts = b3GetHullPoints(h);
			ERR_FAIL_NULL_V(pts, false);
			int count = b3MinInt(h->vertexCount, B3_MAX_SHAPE_CAST_POINTS);
			for (int i = 0; i < count; i++) {
				r_storage.points[i] = b3TransformPoint(p_transform, pts[i]);
			}
			r_storage.count = count;
			r_storage.radius = total_radius;
			return count > 0;
		}
		default: {
			return false;
		}
	}
}

b3AABB Box3DShapePrimitive::compute_aabb(const b3Transform &p_transform) const {
	b3AABB aabb = { b3Vec3_zero, b3Vec3_zero };
	switch (type) {
		case b3_sphereShape:
			aabb = b3ComputeSphereAABB(&sphere, p_transform);
			break;
		case b3_capsuleShape:
			aabb = b3ComputeCapsuleAABB(&capsule, p_transform);
			break;
		case b3_hullShape: {
			const b3HullData *h = get_hull_ptr();
			if (h) {
				aabb = b3ComputeHullAABB(h, p_transform);
			}
			break;
		}
		case b3_meshShape:
			if (mesh.data) {
				aabb = b3ComputeMeshAABB(mesh.data, p_transform, mesh.scale);
			}
			break;
		case b3_heightShape:
			if (height_field) {
				aabb = b3ComputeHeightFieldAABB(height_field, p_transform);
			}
			break;
		case b3_compoundShape:
			if (compound) {
				aabb = b3ComputeCompoundAABB(compound, p_transform);
			}
			break;
		default:
			break;
	}
	if (extra_radius > 0.0f) {
		aabb = b3AABB_Inflate(aabb, extra_radius);
	}
	return aabb;
}

Box3DShapePrimitive Box3DShapePrimitive::inflated(float p_radius) const {
	if (p_radius <= 0.0f) {
		return *this;
	}

	Box3DShapePrimitive result = *this;
	switch (type) {
		case b3_sphereShape:
			result.sphere.radius += p_radius;
			break;
		case b3_capsuleShape:
			result.capsule.radius += p_radius;
			break;
		case b3_hullShape:
			result.extra_radius += p_radius;
			break;
		default:
			result.extra_radius += p_radius;
			break;
	}
	return result;
}

float box3d_compute_safe_fraction(float p_unsafe_fraction, float p_total_distance, float p_amount) {
	if (p_amount <= 0.0f) {
		p_amount = 2.0f * B3_LINEAR_SLOP;
	}

	if (p_total_distance <= 0.0f) {
		return 0.0f;
	}

	if (p_unsafe_fraction >= 1.0f) {
		return 1.0f;
	}

	float distance = p_unsafe_fraction * p_total_distance;
	float adjusted_distance = Math::max(0.0f, distance - p_amount);

	return adjusted_distance / p_total_distance;
}

struct TriangleCollideContext {
	const Box3DShapePrimitive *convex_shape = nullptr;
	b3Transform mesh_to_convex = b3Transform_identity;
	b3WorldTransform world_xf_convex = b3WorldTransform_identity;
	bool swapped = false;
	float deepest_depth = -FLT_MAX;
	ShapeCollideResult best_result;
};

static bool triangle_collide_callback(b3Vec3 p_a, b3Vec3 p_b, b3Vec3 p_c, int p_triangle_index, void *p_context) {
	(void)p_triangle_index;
	TriangleCollideContext *ctx = static_cast<TriangleCollideContext *>(p_context);

	b3Vec3 tri[3] = {
		b3TransformPoint(ctx->mesh_to_convex, p_a),
		b3TransformPoint(ctx->mesh_to_convex, p_b),
		b3TransformPoint(ctx->mesh_to_convex, p_c),
	};

	b3LocalManifoldPoint point_buffer[64];
	b3LocalManifold manifold = {};
	manifold.points = point_buffer;

	switch (ctx->convex_shape->type) {
		case b3_sphereShape: {
			b3CollideTriangleAndSphere(&manifold, 64, tri, &ctx->convex_shape->sphere);
			break;
		}
		case b3_capsuleShape: {
			b3SimplexCache cache = {};
			b3CollideTriangleAndCapsule(&manifold, 64, tri, &ctx->convex_shape->capsule, &cache);
			break;
		}
		case b3_hullShape: {
			const b3HullData *hull = ctx->convex_shape->get_hull_ptr();
			if (!hull) {
				return true;
			}
			b3SATCache cache = {};
			b3CollideTriangleAndHull(&manifold, 64, tri[0], tri[1], tri[2], hull, &cache, false);
			break;
		}
		default:
			return true;
	}

	if (manifold.pointCount == 0) {
		return true;
	}

	// Normal from b3CollideTriangleAnd* points from triangle (A) to convex shape (B), in B's frame.
	Vector3 world_normal = to_godot_normalized(b3RotateVector(ctx->world_xf_convex.q, manifold.normal));
	// Convention in godot-box2d/box3d: result.normal points from B toward A (or negated if swapped),
	// i.e. the recovery direction pushing shape A (the query shape) out of shape B.
	Vector3 godot_normal = ctx->swapped ? world_normal : -world_normal;

	float max_depth = -FLT_MAX;
	ShapeCollideResult candidate;
	candidate.normal = godot_normal;
	int count = b3MinInt(manifold.pointCount, B3_MAX_MANIFOLD_POINTS);
	candidate.point_count = count;

	for (int i = 0; i < count; i++) {
		float depth = -to_godot(manifold.points[i].separation);
		if (depth > max_depth) {
			max_depth = depth;
		}
		Vector3 world_pt = to_godot_pos(b3TransformWorldPoint(ctx->world_xf_convex, manifold.points[i].point));
		candidate.points[i].depth = depth;
		candidate.points[i].point = world_pt + (0.5f * depth * godot_normal);
	}

	if (max_depth > ctx->deepest_depth) {
		ctx->deepest_depth = max_depth;
		ctx->best_result = candidate;
	}

	return true;
}

struct CompoundCollideContext {
	const Box3DShapePrimitive *other_shape = nullptr;
	b3WorldTransform world_xf_compound = b3WorldTransform_identity;
	b3WorldTransform world_xf_other = b3WorldTransform_identity;
	bool swapped = false;
	float deepest_depth = -FLT_MAX;
	ShapeCollideResult best_result;
};

static bool compound_collide_callback(const b3CompoundData *p_compound, int p_child_index, void *p_context) {
	CompoundCollideContext *ctx = static_cast<CompoundCollideContext *>(p_context);
	b3ChildShape child = b3GetCompoundChild(p_compound, p_child_index);

	b3WorldTransform child_world_xf = b3MulWorldTransforms(ctx->world_xf_compound, child.transform);
	Box3DShapePrimitive child_prim;
	switch (child.type) {
		case b3_sphereShape:
			child_prim = Box3DShapePrimitive(child.sphere);
			break;
		case b3_capsuleShape:
			child_prim = Box3DShapePrimitive(child.capsule);
			break;
		case b3_hullShape:
			child_prim = Box3DShapePrimitive(child.hull);
			break;
		case b3_meshShape:
			child_prim = Box3DShapePrimitive(child.mesh);
			break;
		default:
			return true;
	}

	ShapeCollideResult res = ctx->swapped
			? box3d_collide_shapes(*ctx->other_shape, ctx->world_xf_other, child_prim, child_world_xf, false)
			: box3d_collide_shapes(child_prim, child_world_xf, *ctx->other_shape, ctx->world_xf_other, false);

	if (res.point_count > 0) {
		float depth = res.get_deepest_point().depth;
		if (depth > ctx->deepest_depth) {
			ctx->deepest_depth = depth;
			ctx->best_result = res;
		}
	}

	return true;
}

ShapeCollideResult box3d_collide_shapes(
		const Box3DShapePrimitive &p_shape_a,
		const b3WorldTransform &p_xfa,
		const Box3DShapePrimitive &p_shape_b,
		const b3WorldTransform &p_xfb,
		bool p_swapped) {
	b3ShapeType type_a = p_shape_a.type;
	b3ShapeType type_b = p_shape_b.type;

	// Compound shape dispatch
	if (type_a == b3_compoundShape && p_shape_a.compound) {
		b3Transform b_in_a = b3InvMulWorldTransforms(p_xfa, p_xfb);
		b3AABB local_bounds = p_shape_b.compute_aabb(b_in_a);
		CompoundCollideContext ctx;
		ctx.other_shape = &p_shape_b;
		ctx.world_xf_compound = p_xfa;
		ctx.world_xf_other = p_xfb;
		ctx.swapped = p_swapped;
		b3QueryCompound(p_shape_a.compound, local_bounds, compound_collide_callback, &ctx);
		return ctx.best_result;
	}
	if (type_b == b3_compoundShape && p_shape_b.compound) {
		b3Transform a_in_b = b3InvMulWorldTransforms(p_xfb, p_xfa);
		b3AABB local_bounds = p_shape_a.compute_aabb(a_in_b);
		CompoundCollideContext ctx;
		ctx.other_shape = &p_shape_a;
		ctx.world_xf_compound = p_xfb;
		ctx.world_xf_other = p_xfa;
		ctx.swapped = !p_swapped;
		b3QueryCompound(p_shape_b.compound, local_bounds, compound_collide_callback, &ctx);
		return ctx.best_result;
	}

	// Mesh & HeightField vs convex dispatch
	if ((type_a == b3_meshShape || type_a == b3_heightShape) && p_shape_b.is_convex()) {
		b3Transform b_in_a = b3InvMulWorldTransforms(p_xfa, p_xfb);
		b3AABB local_bounds = p_shape_b.compute_aabb(b_in_a);
		local_bounds = b3AABB_Inflate(local_bounds, 2.0f * B3_LINEAR_SLOP);

		TriangleCollideContext ctx;
		ctx.convex_shape = &p_shape_b;
		ctx.mesh_to_convex = b3InvMulWorldTransforms(p_xfb, p_xfa);
		ctx.world_xf_convex = p_xfb;
		ctx.swapped = p_swapped;

		if (type_a == b3_meshShape && p_shape_a.mesh.data) {
			b3QueryMesh(&p_shape_a.mesh, local_bounds, triangle_collide_callback, &ctx);
		} else if (type_a == b3_heightShape && p_shape_a.height_field) {
			b3QueryHeightField(p_shape_a.height_field, local_bounds, triangle_collide_callback, &ctx);
		}
		return ctx.best_result;
	}

	if ((type_b == b3_meshShape || type_b == b3_heightShape) && p_shape_a.is_convex()) {
		return box3d_collide_shapes(p_shape_b, p_xfb, p_shape_a, p_xfa, !p_swapped);
	}

	if (!p_shape_a.is_convex() || !p_shape_b.is_convex()) {
		return {};
	}

	// Convex vs convex: collide functions work in frame A and take B relative to A.
	b3Transform xf = b3InvMulWorldTransforms(p_xfa, p_xfb);
	b3LocalManifoldPoint point_buffer[64];
	b3LocalManifold manifold = {};
	manifold.points = point_buffer;

	switch (type_a) {
		case b3_sphereShape: {
			switch (type_b) {
				case b3_sphereShape: {
					b3CollideSpheres(&manifold, 64, &p_shape_a.sphere, &p_shape_b.sphere, xf);
					break;
				}
				case b3_capsuleShape:
				case b3_hullShape: {
					return box3d_collide_shapes(p_shape_b, p_xfb, p_shape_a, p_xfa, !p_swapped);
				}
				default:
					return {};
			}
			break;
		}
		case b3_capsuleShape: {
			switch (type_b) {
				case b3_sphereShape: {
					b3CollideCapsuleAndSphere(&manifold, 64, &p_shape_a.capsule, &p_shape_b.sphere, xf);
					break;
				}
				case b3_capsuleShape: {
					b3CollideCapsules(&manifold, 64, &p_shape_a.capsule, &p_shape_b.capsule, xf);
					break;
				}
				case b3_hullShape: {
					return box3d_collide_shapes(p_shape_b, p_xfb, p_shape_a, p_xfa, !p_swapped);
				}
				default:
					return {};
			}
			break;
		}
		case b3_hullShape: {
			const b3HullData *hull_a = p_shape_a.get_hull_ptr();
			ERR_FAIL_NULL_V(hull_a, {});
			switch (type_b) {
				case b3_sphereShape: {
					b3SimplexCache cache = {};
					b3CollideHullAndSphere(&manifold, 64, hull_a, &p_shape_b.sphere, xf, &cache);
					break;
				}
				case b3_capsuleShape: {
					b3SimplexCache cache = {};
					b3CollideHullAndCapsule(&manifold, 64, hull_a, &p_shape_b.capsule, xf, &cache);
					break;
				}
				case b3_hullShape: {
					const b3HullData *hull_b = p_shape_b.get_hull_ptr();
					ERR_FAIL_NULL_V(hull_b, {});
					b3SATCache cache = {};
					b3CollideHulls(&manifold, 64, hull_a, hull_b, xf, &cache);
					break;
				}
				default:
					return {};
			}
			break;
		}
		default:
			return {};
	}

	ShapeCollideResult result;
	int count = b3MinInt(manifold.pointCount, B3_MAX_MANIFOLD_POINTS);
	result.point_count = count;
	if (count == 0) {
		return result;
	}

	// Manifold normal points from A to B; flip so result.normal points from B toward A.
	result.normal = -to_godot_normalized(b3RotateVector(p_xfa.q, manifold.normal));
	if (p_swapped) {
		result.normal *= -1.0f;
	}

	for (int i = 0; i < count; i++) {
		result.points[i].depth = -to_godot(manifold.points[i].separation);
		Vector3 world_pt = to_godot_pos(b3TransformWorldPoint(p_xfa, manifold.points[i].point));
		result.points[i].point = world_pt + (0.5f * result.points[i].depth * result.normal);
	}

	return result;
}

void box3d_diagonalize_inertia(const b3Matrix3 &p_inertia, Basis &r_principal_axes, Vector3 &r_diagonal) {
	// Symmetric 3x3 Jacobi eigendecomposition.
	double a[3][3] = {
		{ p_inertia.cx.x, p_inertia.cy.x, p_inertia.cz.x },
		{ p_inertia.cx.y, p_inertia.cy.y, p_inertia.cz.y },
		{ p_inertia.cx.z, p_inertia.cy.z, p_inertia.cz.z },
	};

	double v[3][3] = {
		{ 1.0, 0.0, 0.0 },
		{ 0.0, 1.0, 0.0 },
		{ 0.0, 0.0, 1.0 },
	};

	for (int iter = 0; iter < 24; iter++) {
		// Find largest off-diagonal element.
		int p = 0;
		int q = 1;
		double max_off = std::abs(a[0][1]);
		if (std::abs(a[0][2]) > max_off) {
			p = 0;
			q = 2;
			max_off = std::abs(a[0][2]);
		}
		if (std::abs(a[1][2]) > max_off) {
			p = 1;
			q = 2;
			max_off = std::abs(a[1][2]);
		}

		if (max_off < 1e-10) {
			break;
		}

		double app = a[p][p];
		double aqq = a[q][q];
		double apq = a[p][q];

		double tau = (aqq - app) / (2.0 * apq);
		double t = (tau >= 0.0)
				? (1.0 / (tau + std::sqrt(1.0 + tau * tau)))
				: (-1.0 / (-tau + std::sqrt(1.0 + tau * tau)));
		double c = 1.0 / std::sqrt(1.0 + t * t);
		double s = t * c;

		a[p][p] = app - t * apq;
		a[q][q] = aqq + t * apq;
		a[p][q] = 0.0;
		a[q][p] = 0.0;

		int r = 3 - p - q;
		double arp = a[r][p];
		double arq = a[r][q];
		a[r][p] = a[p][r] = c * arp - s * arq;
		a[r][q] = a[q][r] = s * arp + c * arq;

		for (int i = 0; i < 3; i++) {
			double vip = v[i][p];
			double viq = v[i][q];
			v[i][p] = c * vip - s * viq;
			v[i][q] = s * vip + c * viq;
		}
	}

	r_diagonal = Vector3((real_t)a[0][0], (real_t)a[1][1], (real_t)a[2][2]);

	r_principal_axes = Basis(
			Vector3((real_t)v[0][0], (real_t)v[0][1], (real_t)v[0][2]),
			Vector3((real_t)v[1][0], (real_t)v[1][1], (real_t)v[1][2]),
			Vector3((real_t)v[2][0], (real_t)v[2][1], (real_t)v[2][2]));

	// Ensure right-handed basis (det = +1).
	if (r_principal_axes.determinant() < 0.0f) {
		r_principal_axes.set_column(2, -r_principal_axes.get_column(2));
	}
}
