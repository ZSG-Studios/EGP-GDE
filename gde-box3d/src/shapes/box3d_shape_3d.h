#pragma once

#include "../box3d_globals.h"
#include "../spaces/box3d_query.h"
#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/templates/hash_map.hpp>
#include <godot_cpp/templates/local_vector.hpp>

using namespace godot;

class Box3DShapeInstance;
class Box3DCollisionObject3D;

class Box3DShape3D {
public:
	virtual ~Box3DShape3D();

	/// Note: This does not validate data.
	virtual void add_to_body(Box3DShapeInstance *p_instance) const = 0;
	virtual void remove_from_body(Box3DShapeInstance *p_instance) const;

	virtual int cast(const CastQuery &p_query, const Transform3D &p_transform, LocalVector<CastHit> &p_results) const = 0;
	virtual int overlap(const OverlapQuery &p_query, const Transform3D &p_transform, LocalVector<ShapeOverlap> &p_results) const = 0;

	virtual PhysicsServer3D::ShapeType get_type() const = 0;

	void set_rid(const RID &p_rid) { rid = p_rid; }
	RID get_rid() const { return rid; }

	virtual void set_data(const Variant &p_data);
	Variant get_data() const { return data; }

	void set_margin(float p_margin);
	float get_margin() const { return margin; }

	void set_custom_solver_bias(float p_bias) { custom_solver_bias = p_bias; }
	float get_custom_solver_bias() const { return custom_solver_bias; }

	void add_object_reference(Box3DCollisionObject3D *p_owner);
	void remove_object_reference(Box3DCollisionObject3D *p_owner);
	void remove_from_all_objects();

protected:
	void update_instances();

	RID rid;
	Variant data;
	float margin = 0.0f;
	float custom_solver_bias = 0.0f;
	HashMap<Box3DCollisionObject3D *, int> ref_counts_by_object;
};
