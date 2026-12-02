#pragma once

#include <godot_cpp/classes/project_settings.hpp>

using namespace godot;

enum Box3DMixingRule : int32_t {
	MIXING_RULE_GODOT,
	MIXING_RULE_BOX3D,
	MIXING_RULE_MAX,
};

class Box3DProjectSettings {
public:
	static void register_settings();

	static int32_t get_max_threads();

	static float get_length_units_per_meter();

	static int get_substeps();

	static float get_contact_hertz();

	static float get_contact_damping_ratio();

	static float get_contact_speed();

	static float get_joint_hertz();

	static float get_joint_damping_ratio();

	static float get_restitution_threshold();

	static int get_restitution_iterations();

	static bool get_enable_restitution_propagation();

	static float get_hit_event_threshold();

	static float get_maximum_linear_speed();

	static float get_isotropic_inertia_tolerance();

	static Box3DMixingRule get_friction_mixing_rule();

	static Box3DMixingRule get_restitution_mixing_rule();

	static int get_cylinder_sides();

	static float get_world_boundary_size();

	static bool get_enable_speculative_contact();

	static bool get_enable_sleep();

	static bool get_enable_continuous();

	static bool get_presolve_enabled();

	static bool get_use_box3d_internal_threads();
};
