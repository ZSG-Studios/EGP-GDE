#include "box3d_direct_body_state_3d.h"
#include "../box3d_physics_server_3d.h"
#include "../spaces/box3d_physics_direct_space_state_3d.h"
#include "../spaces/box3d_space_3d.h"

Vector3 Box3DDirectBodyState3D::_get_total_gravity() const {
	ERR_FAIL_COND_V(!body || !body->in_space(), Vector3());
	Vector3 total = body->area_overrides.total_gravity;
	if (!body->area_overrides.skip_world_gravity) {
		total += body->get_space()->get_default_gravity();
	}
	return total * body->get_gravity_scale();
}

float Box3DDirectBodyState3D::_get_total_linear_damp() const {
	ERR_FAIL_COND_V(!body || !body->in_space(), 0.0f);
	return body->area_overrides.total_linear_damp;
}

float Box3DDirectBodyState3D::_get_total_angular_damp() const {
	ERR_FAIL_COND_V(!body || !body->in_space(), 0.0f);
	return body->area_overrides.total_angular_damp;
}

Vector3 Box3DDirectBodyState3D::_get_center_of_mass() const {
	return body->get_center_of_mass_global();
}

Vector3 Box3DDirectBodyState3D::_get_center_of_mass_local() const {
	return body->get_center_of_mass();
}

Basis Box3DDirectBodyState3D::_get_principal_inertia_axes() const {
	return body->get_principal_inertia_axes();
}

float Box3DDirectBodyState3D::_get_inverse_mass() const {
	return body->get_inverse_mass();
}

Vector3 Box3DDirectBodyState3D::_get_inverse_inertia() const {
	return body->get_inverse_inertia();
}

Basis Box3DDirectBodyState3D::_get_inverse_inertia_tensor() const {
	return body->get_inverse_inertia_tensor();
}

void Box3DDirectBodyState3D::_set_linear_velocity(const Vector3 &p_velocity) {
	body->set_linear_velocity(p_velocity);
}

Vector3 Box3DDirectBodyState3D::_get_linear_velocity() const {
	return body->get_linear_velocity();
}

void Box3DDirectBodyState3D::_set_angular_velocity(const Vector3 &p_velocity) {
	body->set_angular_velocity(p_velocity);
}

Vector3 Box3DDirectBodyState3D::_get_angular_velocity() const {
	return body->get_angular_velocity();
}

void Box3DDirectBodyState3D::_set_transform(const Transform3D &p_transform) {
	body->set_transform(p_transform);
}

Transform3D Box3DDirectBodyState3D::_get_transform() const {
	return body->get_transform();
}

Vector3 Box3DDirectBodyState3D::_get_velocity_at_local_position(const Vector3 &p_local_position) const {
	return body->get_velocity_at_local_point(p_local_position);
}

void Box3DDirectBodyState3D::_apply_central_impulse(const Vector3 &p_impulse) {
	body->apply_impulse_center(p_impulse);
}

void Box3DDirectBodyState3D::_apply_impulse(const Vector3 &p_impulse, const Vector3 &p_position) {
	body->apply_impulse(p_impulse, p_position);
}

void Box3DDirectBodyState3D::_apply_torque_impulse(const Vector3 &p_impulse) {
	body->apply_torque_impulse(p_impulse);
}

void Box3DDirectBodyState3D::_apply_central_force(const Vector3 &p_force) {
	body->apply_central_force(p_force);
}

void Box3DDirectBodyState3D::_apply_force(const Vector3 &p_force, const Vector3 &p_position) {
	body->apply_force(p_force, p_position);
}

void Box3DDirectBodyState3D::_apply_torque(const Vector3 &p_torque) {
	body->apply_torque(p_torque);
}

void Box3DDirectBodyState3D::_add_constant_central_force(const Vector3 &p_force) {
	body->add_constant_central_force(p_force);
}

void Box3DDirectBodyState3D::_add_constant_force(const Vector3 &p_force, const Vector3 &p_position) {
	body->add_constant_force(p_force, p_position);
}

void Box3DDirectBodyState3D::_add_constant_torque(const Vector3 &p_torque) {
	body->add_constant_torque(p_torque);
}

void Box3DDirectBodyState3D::_set_constant_force(const Vector3 &p_force) {
	body->set_constant_force(p_force);
}

Vector3 Box3DDirectBodyState3D::_get_constant_force() const {
	return body->get_constant_force();
}

void Box3DDirectBodyState3D::_set_constant_torque(const Vector3 &p_torque) {
	body->set_constant_torque(p_torque);
}

Vector3 Box3DDirectBodyState3D::_get_constant_torque() const {
	return body->get_constant_torque();
}

void Box3DDirectBodyState3D::_set_sleep_state(bool p_enabled) {
	body->set_sleep_state(p_enabled);
}

bool Box3DDirectBodyState3D::_is_sleeping() const {
	return body->is_sleeping();
}

void Box3DDirectBodyState3D::_set_collision_layer(uint32_t p_layer) {
	body->set_collision_layer(p_layer);
}

uint32_t Box3DDirectBodyState3D::_get_collision_layer() const {
	return body->get_collision_layer();
}

void Box3DDirectBodyState3D::_set_collision_mask(uint32_t p_mask) {
	body->set_collision_mask(p_mask);
}

uint32_t Box3DDirectBodyState3D::_get_collision_mask() const {
	return body->get_collision_mask();
}

int32_t Box3DDirectBodyState3D::_get_contact_count() const {
	return body->get_contact_count();
}

Vector3 Box3DDirectBodyState3D::_get_contact_local_position(int32_t p_contact_idx) const {
	return body->get_contact_local_position(p_contact_idx);
}

Vector3 Box3DDirectBodyState3D::_get_contact_local_normal(int32_t p_contact_idx) const {
	return body->get_contact_local_normal(p_contact_idx);
}

Vector3 Box3DDirectBodyState3D::_get_contact_impulse(int32_t p_contact_idx) const {
	return body->get_contact_impulse(p_contact_idx);
}

int32_t Box3DDirectBodyState3D::_get_contact_local_shape(int32_t p_contact_idx) const {
	return body->get_contact_local_shape(p_contact_idx);
}

Vector3 Box3DDirectBodyState3D::_get_contact_local_velocity_at_position(int32_t p_contact_idx) const {
	return body->get_contact_local_velocity_at_position(p_contact_idx);
}

RID Box3DDirectBodyState3D::_get_contact_collider(int32_t p_contact_idx) const {
	return body->get_contact_collider(p_contact_idx);
}

Vector3 Box3DDirectBodyState3D::_get_contact_collider_position(int32_t p_contact_idx) const {
	return body->get_contact_collider_position(p_contact_idx);
}

uint64_t Box3DDirectBodyState3D::_get_contact_collider_id(int32_t p_contact_idx) const {
	return body->get_contact_collider_id(p_contact_idx);
}

Object *Box3DDirectBodyState3D::_get_contact_collider_object(int32_t p_contact_idx) const {
	return body->get_contact_collider_object(p_contact_idx);
}

int32_t Box3DDirectBodyState3D::_get_contact_collider_shape(int32_t p_contact_idx) const {
	return body->get_contact_collider_shape(p_contact_idx);
}

Vector3 Box3DDirectBodyState3D::_get_contact_collider_velocity_at_position(int32_t p_contact_idx) const {
	return body->get_contact_collider_velocity_at_position(p_contact_idx);
}

float Box3DDirectBodyState3D::_get_step() const {
	ERR_FAIL_COND_V(!body || !body->in_space(), 0.0f);
	return body->get_space()->get_last_step();
}

void Box3DDirectBodyState3D::_integrate_forces() {
	if (!body || !body->in_space() || !body->is_dynamic()) {
		return;
	}

	float step = _get_step();
	if (step <= 0.0f) {
		return;
	}

	Vector3 linear = body->get_linear_velocity();
	Vector3 angular = body->get_angular_velocity();

	linear += _get_total_gravity() * step;

	float inv_mass = body->get_inverse_mass();
	if (inv_mass > 0.0f) {
		linear += body->get_constant_force() * (inv_mass * step);
	}
	Basis inv_inertia = body->get_inverse_inertia_tensor();
	angular += inv_inertia.xform(body->get_constant_torque()) * step;

	float linear_damp = Math::max(_get_total_linear_damp(), 0.0f);
	float angular_damp = Math::max(_get_total_angular_damp(), 0.0f);
	linear /= (1.0f + linear_damp * step);
	angular /= (1.0f + angular_damp * step);

	body->set_linear_velocity(linear);
	body->set_angular_velocity(angular);
}

PhysicsDirectSpaceState3D *Box3DDirectBodyState3D::_get_space_state() {
	ERR_FAIL_COND_V(!body || !body->in_space(), nullptr);
	return body->get_space()->get_direct_state();
}
