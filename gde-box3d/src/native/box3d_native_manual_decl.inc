// Hand-written Box3DNative members, included into the class declaration by box3d_native.gen.h.
// Do not edit the generated file; edit this one and box3d_native_manual.cpp.
// Godot RID -> library id (int64). Returns 0 when the RID is not a live Box3D object.
    int64_t world_id_from_rid(const RID &p_space) const;
    int64_t body_id_from_rid(const RID &p_body) const;
    int64_t area_id_from_rid(const RID &p_area) const;
    int64_t shape_id_from_rid(const RID &p_body_or_area, int32_t p_index = 0) const;
    int64_t joint_id_from_rid(const RID &p_joint) const;

    Vector2 get_milliseconds_and_reset(int64_t p_ticks); // x = milliseconds since p_ticks, y = the new tick count
    Vector2 compute_cos_sin(float p_radians);

    bool validate_replay(const PackedByteArray &p_data, int p_worker_count = 1);
    int64_t compound_from_bytes(const PackedByteArray &p_bytes);
    int64_t validate_compound(const PackedByteArray &p_bytes);
    Dictionary get_compound_capsule(int64_t p_compound_handle, int p_index); // adds a "valid" key
    Dictionary get_compound_sphere(int64_t p_compound_handle, int p_index); // adds a "valid" key

    bool contact_is_valid(const PackedInt32Array &p_contact_id);
    Dictionary contact_get_data(const PackedInt32Array &p_contact_id);

    Dictionary body_get_closest_point(int64_t p_body_id, Vector3 p_target);
    Dictionary shape_get_mesh(int64_t p_shape_id); // mesh_handle, scale, valid
    void world_dump_memory_stats(int64_t p_world_id);

    bool destroy_hull(int64_t p_hull_handle);
    bool destroy_mesh(int64_t p_mesh_handle);
    bool destroy_height_field(int64_t p_height_field_handle);
    bool destroy_compound(int64_t p_compound_handle);
    bool destroy_recording_handle(int64_t p_recording_handle);
    void cleanup_all_handles();

    // Planes are Dictionaries (see collision_plane_to_dict); the solver updates them in place and the
    // returned Dictionary also carries the updated "planes" array.
    Dictionary solve_planes(Vector3 p_target_delta, TypedArray<Dictionary> p_planes);
    Vector3 clip_vector(Vector3 p_vector, TypedArray<Dictionary> p_planes);

    static void _bind_manual_methods();
