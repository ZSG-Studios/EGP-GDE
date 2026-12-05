#include "box3d_project_settings.h"

constexpr char SUBSTEPS[] = "physics/box_3d/substeps";
constexpr char LENGTH_UNITS_PER_METER[] = "physics/box_3d/length_units_per_meter";

constexpr char CONTACT_HERTZ[] = "physics/box_3d/solver/contact_hertz";
constexpr char CONTACT_DAMPING_RATIO[] = "physics/box_3d/solver/contact_damping_ratio";
constexpr char CONTACT_SPEED[] = "physics/box_3d/solver/contact_speed";
constexpr char JOINT_HERTZ[] = "physics/box_3d/solver/joint_hertz";
constexpr char JOINT_DAMPING_RATIO[] = "physics/box_3d/solver/joint_damping_ratio";
constexpr char RESTITUTION_THRESHOLD[] = "physics/box_3d/solver/restitution_threshold";
constexpr char RESTITUTION_ITERATIONS[] = "physics/box_3d/solver/restitution_iterations";
constexpr char ENABLE_RESTITUTION_PROPAGATION[] = "physics/box_3d/solver/enable_restitution_propagation";
constexpr char HIT_EVENT_THRESHOLD[] = "physics/box_3d/solver/hit_event_threshold";
constexpr char MAXIMUM_LINEAR_SPEED[] = "physics/box_3d/solver/maximum_linear_speed";
constexpr char ISOTROPIC_INERTIA_TOLERANCE[] = "physics/box_3d/solver/isotropic_inertia_tolerance";
constexpr char FRICTION_MIXING_RULE[] = "physics/box_3d/solver/friction_mixing_rule";
constexpr char RESTITUTION_MIXING_RULE[] = "physics/box_3d/solver/restitution_mixing_rule";

constexpr char CYLINDER_SIDES[] = "physics/box_3d/shapes/cylinder_sides";
constexpr char WORLD_BOUNDARY_SIZE[] = "physics/box_3d/shapes/world_boundary_size";
constexpr char ENABLE_SPECULATIVE_CONTACT[] = "physics/box_3d/shapes/enable_speculative_contact";

constexpr char ENABLE_SLEEP[] = "physics/box_3d/advanced/enable_sleep";
constexpr char ENABLE_CONTINUOUS[] = "physics/box_3d/advanced/enable_continuous";
constexpr char PRESOLVE_ENABLED[] = "physics/box_3d/advanced/presolve_enabled";
constexpr char USE_BOX3D_INTERNAL_THREADS[] = "physics/box_3d/advanced/use_box3d_internal_threads";

constexpr char MAX_THREADS[] = "threading/worker_pool/max_threads";

template <typename TType>
TType get_setting(const char *p_setting) {
	const ProjectSettings *project_settings = ProjectSettings::get_singleton();
	const Variant setting_value = project_settings->get_setting_with_override(p_setting);
	const Variant::Type setting_type = setting_value.get_type();
	const Variant::Type expected_type = Variant(TType()).get_type();

	ERR_FAIL_COND_V_MSG(
			setting_type != expected_type,
			{},
			vformat("Unexpected type for setting '%s'. Expected type '%s' but found '%s'.", p_setting, Variant::get_type_name(expected_type), Variant::get_type_name(setting_type)));

	return setting_value;
}

void register_setting(
		const String &p_name,
		const Variant &p_value,
		bool p_needs_restart,
		PropertyHint p_hint,
		const String &p_hint_string) {
	ProjectSettings *project_settings = ProjectSettings::get_singleton();

	if (!project_settings->has_setting(p_name)) {
		project_settings->set(p_name, p_value);
	}

	Dictionary property_info;
	property_info["name"] = p_name;
	property_info["type"] = p_value.get_type();
	property_info["hint"] = p_hint;
	property_info["hint_string"] = p_hint_string;

	project_settings->add_property_info(property_info);
	project_settings->set_initial_value(p_name, p_value);
	project_settings->set_restart_if_changed(p_name, p_needs_restart);

	// HACK(mihe): We want our settings to appear in the order we register them in, but if we start
	// the order at 0 we end up moving the entire `physics/` group to the top of the tree view, so
	// instead we give it a hefty starting order and increment from there, which seems to give us
	// the desired effect.
	static int32_t order = 1000000;

	project_settings->set_order(p_name, order++);
}

void register_setting_plain(
		const String &p_name,
		const Variant &p_value,
		bool p_needs_restart = false) {
	register_setting(p_name, p_value, p_needs_restart, PROPERTY_HINT_NONE, {});
}

void register_setting_ranged(
		const String &p_name,
		const Variant &p_value,
		const String &p_hint_string,
		bool p_needs_restart = false) {
	register_setting(p_name, p_value, p_needs_restart, PROPERTY_HINT_RANGE, p_hint_string);
}

void register_setting_enum(
		const String &p_name,
		const Variant &p_value,
		const String &p_hint_string,
		bool p_needs_restart = false) {
	register_setting(p_name, p_value, p_needs_restart, PROPERTY_HINT_ENUM, p_hint_string);
}

void Box3DProjectSettings::register_settings() {
	register_setting_ranged(SUBSTEPS, 4, U"1,8,or_greater", true);
	register_setting_ranged(LENGTH_UNITS_PER_METER, 1.0, U"0.01,100.0,0.01,or_greater,suffix:units / m", true);

	// Solver settings
	register_setting_ranged(CONTACT_HERTZ, 30.0, U"1.0,120.0,0.5,or_greater,suffix:Hz", true);
	register_setting_ranged(CONTACT_DAMPING_RATIO, 10.0, U"0.0,20.0,0.1,or_greater", true);
	register_setting_ranged(CONTACT_SPEED, 3.0, U"0.1,50.0,0.1,or_greater,suffix:m/s", true);

	register_setting_ranged(JOINT_HERTZ, 60.0, U"1.0,240.0,0.5,or_greater,suffix:Hz", true);
	register_setting_ranged(JOINT_DAMPING_RATIO, 2.0, U"0.0,20.0,0.1,or_greater", true);

	register_setting_ranged(RESTITUTION_THRESHOLD, 1.0, U"0.0,20.0,0.1,or_greater,suffix:m/s", true);
	register_setting_ranged(RESTITUTION_ITERATIONS, 4, U"1,63", true);
	register_setting_plain(ENABLE_RESTITUTION_PROPAGATION, false, true);

	register_setting_ranged(HIT_EVENT_THRESHOLD, 1.0, U"0.0,20.0,0.1,or_greater,suffix:m/s", true);
	register_setting_ranged(MAXIMUM_LINEAR_SPEED, 400.0, U"1.0,10000.0,1.0,or_greater,suffix:m/s", true);
	register_setting_ranged(ISOTROPIC_INERTIA_TOLERANCE, 0.05, U"0.0,1.0,0.01", true);

	register_setting_enum(FRICTION_MIXING_RULE, MIXING_RULE_GODOT, "Minimum (Godot),Geometric Mean (Box3D)", true);
	register_setting_enum(RESTITUTION_MIXING_RULE, MIXING_RULE_GODOT, "Additive (Godot),Maximum (Box3D)", true);

	// Shape settings
	register_setting_ranged(CYLINDER_SIDES, 16, U"3,32", true);
	register_setting_ranged(WORLD_BOUNDARY_SIZE, 2000.0, U"10.0,100000.0,10.0,or_greater,suffix:m", true);
	register_setting_plain(ENABLE_SPECULATIVE_CONTACT, true, true);

	// Advanced settings
	register_setting_plain(ENABLE_SLEEP, true, true);
	register_setting_plain(ENABLE_CONTINUOUS, true, true);
	register_setting_plain(PRESOLVE_ENABLED, false, true);
	register_setting_plain(USE_BOX3D_INTERNAL_THREADS, false, true);
}

float Box3DProjectSettings::get_length_units_per_meter() {
	static const auto value = get_setting<float>(LENGTH_UNITS_PER_METER);
	return value;
}

int Box3DProjectSettings::get_substeps() {
	static const auto value = get_setting<int>(SUBSTEPS);
	return value;
}

float Box3DProjectSettings::get_contact_hertz() {
	static const auto value = get_setting<float>(CONTACT_HERTZ);
	return value;
}

float Box3DProjectSettings::get_contact_damping_ratio() {
	static const auto value = get_setting<float>(CONTACT_DAMPING_RATIO);
	return value;
}

float Box3DProjectSettings::get_contact_speed() {
	static const auto value = get_setting<float>(CONTACT_SPEED);
	return value;
}

float Box3DProjectSettings::get_joint_hertz() {
	static const auto value = get_setting<float>(JOINT_HERTZ);
	return value;
}

float Box3DProjectSettings::get_joint_damping_ratio() {
	static const auto value = get_setting<float>(JOINT_DAMPING_RATIO);
	return value;
}

float Box3DProjectSettings::get_restitution_threshold() {
	static const auto value = get_setting<float>(RESTITUTION_THRESHOLD);
	return value;
}

int Box3DProjectSettings::get_restitution_iterations() {
	static const auto value = get_setting<int>(RESTITUTION_ITERATIONS);
	return value;
}

bool Box3DProjectSettings::get_enable_restitution_propagation() {
	static const auto value = get_setting<bool>(ENABLE_RESTITUTION_PROPAGATION);
	return value;
}

float Box3DProjectSettings::get_hit_event_threshold() {
	static const auto value = get_setting<float>(HIT_EVENT_THRESHOLD);
	return value;
}

float Box3DProjectSettings::get_maximum_linear_speed() {
	static const auto value = get_setting<float>(MAXIMUM_LINEAR_SPEED);
	return value;
}

float Box3DProjectSettings::get_isotropic_inertia_tolerance() {
	static const auto value = get_setting<float>(ISOTROPIC_INERTIA_TOLERANCE);
	return value;
}

Box3DMixingRule Box3DProjectSettings::get_friction_mixing_rule() {
	static const auto value = get_setting<int32_t>(FRICTION_MIXING_RULE);
	ERR_FAIL_COND_V(value >= MIXING_RULE_MAX, MIXING_RULE_GODOT);
	return static_cast<Box3DMixingRule>(value);
}

Box3DMixingRule Box3DProjectSettings::get_restitution_mixing_rule() {
	static const auto value = get_setting<int32_t>(RESTITUTION_MIXING_RULE);
	ERR_FAIL_COND_V(value >= MIXING_RULE_MAX, MIXING_RULE_GODOT);
	return static_cast<Box3DMixingRule>(value);
}

int Box3DProjectSettings::get_cylinder_sides() {
	static const auto value = get_setting<int>(CYLINDER_SIDES);
	return Math::clamp(value, 3, 32);
}

float Box3DProjectSettings::get_world_boundary_size() {
	static const auto value = get_setting<float>(WORLD_BOUNDARY_SIZE);
	return value;
}

bool Box3DProjectSettings::get_enable_speculative_contact() {
	static const auto value = get_setting<bool>(ENABLE_SPECULATIVE_CONTACT);
	return value;
}

bool Box3DProjectSettings::get_enable_sleep() {
	static const auto value = get_setting<bool>(ENABLE_SLEEP);
	return value;
}

bool Box3DProjectSettings::get_enable_continuous() {
	static const auto value = get_setting<bool>(ENABLE_CONTINUOUS);
	return value;
}

bool Box3DProjectSettings::get_presolve_enabled() {
	static const auto value = get_setting<bool>(PRESOLVE_ENABLED);
	return value;
}

bool Box3DProjectSettings::get_use_box3d_internal_threads() {
	static const auto value = get_setting<bool>(USE_BOX3D_INTERNAL_THREADS);
	return value;
}

int32_t Box3DProjectSettings::get_max_threads() {
	static const auto value = get_setting<int32_t>(MAX_THREADS);
	return value;
}
