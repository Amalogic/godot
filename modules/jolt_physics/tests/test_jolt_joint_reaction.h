/**************************************************************************/
/*  test_jolt_joint_reaction.h                                            */
/**************************************************************************/
/*                         This file is part of:                          */
/*                             GODOT ENGINE                               */
/*                        https://godotengine.org                         */
/**************************************************************************/
/* Copyright (c) 2014-present Godot Engine contributors (see AUTHORS.md). */
/* Copyright (c) 2007-2014 Juan Linietsky, Ariel Manzur.                  */
/*                                                                        */
/* Permission is hereby granted, free of charge, to any person obtaining  */
/* a copy of this software and associated documentation files (the        */
/* "Software"), to deal in the Software without restriction, including    */
/* without limitation the rights to use, copy, modify, merge, publish,    */
/* distribute, sublicense, and/or sell copies of the Software, and to     */
/* permit persons to whom the Software is furnished to do so, subject to  */
/* the following conditions:                                              */
/*                                                                        */
/* The above copyright notice and this permission notice shall be         */
/* included in all copies or substantial portions of the Software.        */
/*                                                                        */
/* THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,        */
/* EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF     */
/* MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. */
/* IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY   */
/* CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,   */
/* TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE      */
/* SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.                 */
/**************************************************************************/

#pragma once

#include "../jolt_physics_server_3d.h"
#include "../jolt_project_settings.h"

#include "core/os/os.h"
#include "tests/test_macros.h"

namespace TestJoltJointReaction {

constexpr real_t STEP = 1.0 / 60.0;
constexpr int SETTLE_STEPS = 30;

// Where the bodies and the joint of the tests are: the anchor is 1 m away from the center of mass of
// both bodies, so a load on a body has a moment about the anchor.
const Vector3 POSITION_A = Vector3(0, 0, 0);
const Vector3 POSITION_B = Vector3(2, 0, 0);
const Vector3 ANCHOR = Vector3(1, 0, 0);

// The test runner only creates a physics server for `[SceneTree]` and `[Editor]` tests, so these tests
// own a Jolt server of their own for their whole duration.
class JoltTestWorld {
	LocalVector<RID> joints;
	LocalVector<RID> bodies;
	RID shape;
	JoltJointWorldNode world_node_before = JOLT_JOINT_WORLD_NODE_A;

public:
	JoltPhysicsServer3D *server = nullptr;
	RID space;

	JoltTestWorld() {
		REQUIRE_MESSAGE(PhysicsServer3D::get_singleton() == nullptr, "These tests need to own the physics server.");
		world_node_before = JoltProjectSettings::joint_world_node;
		server = memnew(JoltPhysicsServer3D(false));
		server->init();
		space = server->space_create();
		server->space_set_active(space, true);
		shape = server->box_shape_create();
		server->shape_set_data(shape, Vector3(0.25, 0.25, 0.25));
	}

	~JoltTestWorld() {
		// A worker thread releases a Jolt job after running it, which can be shortly after the step it
		// belongs to, and the job system only takes the released jobs back at the end of a step. They
		// wait in a list shared by every job system, so a job left there would be taken back by the
		// server of the next test, which does not own it. A step of no duration starts no job.
		OS::get_singleton()->delay_usec(20000);
		server->step(0.0);

		for (const RID &joint : joints) {
			server->free_rid(joint);
		}
		for (const RID &body : bodies) {
			server->free_rid(body);
		}
		server->free_rid(shape);
		server->free_rid(space);
		server->finish();
		memdelete(server);
		JoltProjectSettings::joint_world_node = world_node_before;
	}

	RID add_static_body(const Vector3 &p_position) {
		const RID body = server->body_create();
		server->body_set_mode(body, PhysicsServer3D::BODY_MODE_STATIC);
		server->body_add_shape(body, shape, Transform3D(), false);
		server->body_set_state(body, PhysicsServer3D::BODY_STATE_TRANSFORM, Transform3D(Basis(), p_position));
		server->body_set_space(body, space);
		bodies.push_back(body);
		return body;
	}

	// A body that only moves under the constant force it is given: no gravity, no damping, no sleep.
	RID add_dynamic_body(const Vector3 &p_position, real_t p_mass, const Vector3 &p_force) {
		const RID body = server->body_create();
		server->body_set_mode(body, PhysicsServer3D::BODY_MODE_RIGID);
		server->body_add_shape(body, shape, Transform3D(), false);
		server->body_set_param(body, PhysicsServer3D::BODY_PARAM_MASS, p_mass);
		server->body_set_param(body, PhysicsServer3D::BODY_PARAM_GRAVITY_SCALE, 0.0);
		server->body_set_param(body, PhysicsServer3D::BODY_PARAM_LINEAR_DAMP_MODE, PhysicsServer3D::BODY_DAMP_MODE_REPLACE);
		server->body_set_param(body, PhysicsServer3D::BODY_PARAM_LINEAR_DAMP, 0.0);
		server->body_set_param(body, PhysicsServer3D::BODY_PARAM_ANGULAR_DAMP_MODE, PhysicsServer3D::BODY_DAMP_MODE_REPLACE);
		server->body_set_param(body, PhysicsServer3D::BODY_PARAM_ANGULAR_DAMP, 0.0);
		server->body_set_state(body, PhysicsServer3D::BODY_STATE_TRANSFORM, Transform3D(Basis(), p_position));
		server->body_set_state(body, PhysicsServer3D::BODY_STATE_CAN_SLEEP, false);
		server->body_set_constant_force(body, p_force);
		server->body_set_space(body, space);
		bodies.push_back(body);
		return body;
	}

	Transform3D local_anchor(RID p_body) const {
		const Transform3D anchor = Transform3D(Basis(), ANCHOR);
		if (!p_body.is_valid()) {
			return anchor;
		}
		const Transform3D body_transform = server->body_get_state(p_body, PhysicsServer3D::BODY_STATE_TRANSFORM);
		return body_transform.affine_inverse() * anchor;
	}

	// A 6DOF joint at `ANCHOR` with its six limits enabled at 0, like the scene node makes by default.
	RID add_locked_joint(RID p_body_a, RID p_body_b) {
		const RID joint = server->joint_create();
		server->joint_make_generic_6dof(joint, p_body_a, local_anchor(p_body_a), p_body_b, local_anchor(p_body_b));
		for (const Vector3::Axis axis : { Vector3::AXIS_X, Vector3::AXIS_Y, Vector3::AXIS_Z }) {
			server->generic_6dof_joint_set_flag(joint, axis, PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_LINEAR_LIMIT, true);
			server->generic_6dof_joint_set_flag(joint, axis, PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_LIMIT, true);
		}
		server->joint_disable_collisions_between_bodies(joint, true);
		joints.push_back(joint);
		return joint;
	}

	RID add_hinge_joint(RID p_body_a, RID p_body_b) {
		const RID joint = server->joint_create();
		server->joint_make_hinge(joint, p_body_a, local_anchor(p_body_a), p_body_b, local_anchor(p_body_b));
		joints.push_back(joint);
		return joint;
	}

	void step(int p_steps = 1) {
		for (int i = 0; i < p_steps; i++) {
			server->step(STEP);
		}
	}
};

void check_vector(const Vector3 &p_value, const Vector3 &p_expected, real_t p_tolerance) {
	INFO("value ", p_value, ", expected ", p_expected);
	CHECK((p_value - p_expected).length() <= p_tolerance);
}

// The couple a joint at `ANCHOR` applies to a body at `POSITION_B` on top of the force `-p_load` at
// the anchor, to hold it against `p_load` applied at its center of mass.
Vector3 holding_torque(const Vector3 &p_load) {
	return -(POSITION_B - ANCHOR).cross(p_load);
}

TEST_CASE("[JoltPhysics] Joint reaction is the force and the couple holding the load of body B") {
	// Shear, compression (towards A), tension (away from A), and a mix of them.
	for (const Vector3 &load : { Vector3(0, -10, 0), Vector3(-10, 0, 0), Vector3(10, 0, 0), Vector3(3, -10, 4) }) {
		JoltTestWorld world;
		const RID body_a = world.add_static_body(POSITION_A);
		const RID body_b = world.add_dynamic_body(POSITION_B, 2.0, load);
		const RID joint = world.add_locked_joint(body_a, body_b);

		world.step(SETTLE_STEPS);

		INFO("load ", load);
		const real_t tolerance = 0.02 * load.length();
		check_vector(world.server->joint_get_reaction_force(joint), -load, tolerance);
		check_vector(world.server->joint_get_reaction_torque(joint), holding_torque(load), tolerance);
	}
}

TEST_CASE("[JoltPhysics] Joint reaction is stable from step to step") {
	const Vector3 load = Vector3(3, -10, 4);

	JoltTestWorld world;
	const RID body_a = world.add_static_body(POSITION_A);
	const RID body_b = world.add_dynamic_body(POSITION_B, 2.0, load);
	const RID joint = world.add_locked_joint(body_a, body_b);

	world.step(SETTLE_STEPS);

	const real_t tolerance = 0.02 * load.length();
	for (int i = 0; i < 10; i++) {
		world.step();
		INFO("step ", i);
		check_vector(world.server->joint_get_reaction_force(joint), -load, tolerance);
		check_vector(world.server->joint_get_reaction_torque(joint), holding_torque(load), tolerance);
	}
}

TEST_CASE("[JoltPhysics] Joint reaction is zero between bodies accelerating together") {
	const Vector3 acceleration = Vector3(0, -10, 0);

	JoltTestWorld world;
	const RID body_a = world.add_dynamic_body(POSITION_A, 1.0, acceleration * 1.0);
	const RID body_b = world.add_dynamic_body(POSITION_B, 3.0, acceleration * 3.0);
	const RID joint = world.add_locked_joint(body_a, body_b);

	world.step(SETTLE_STEPS);

	check_vector(world.server->joint_get_reaction_force(joint), Vector3(), 0.2);
	check_vector(world.server->joint_get_reaction_torque(joint), Vector3(), 0.2);
}

TEST_CASE("[JoltPhysics] Joint reaction is reported on body B, and body A receives the opposite") {
	const Vector3 load = Vector3(3, -10, 4);

	JoltTestWorld world;
	const RID static_body = world.add_static_body(POSITION_A);
	const RID dynamic_body = world.add_dynamic_body(POSITION_B, 2.0, load);
	// The loaded body is body A here.
	const RID joint = world.add_locked_joint(dynamic_body, static_body);

	world.step(SETTLE_STEPS);

	const real_t tolerance = 0.02 * load.length();
	check_vector(world.server->joint_get_reaction_force(joint), load, tolerance);
	check_vector(world.server->joint_get_reaction_torque(joint), -holding_torque(load), tolerance);
}

TEST_CASE("[JoltPhysics] Joint reaction of a joint with a single body is the one applied to the world") {
	const Vector3 load = Vector3(3, -10, 4);

	for (const JoltJointWorldNode world_node : { JOLT_JOINT_WORLD_NODE_A, JOLT_JOINT_WORLD_NODE_B }) {
		JoltTestWorld world;
		JoltProjectSettings::joint_world_node = world_node;
		const RID body = world.add_dynamic_body(POSITION_B, 2.0, load);
		const RID joint = world.add_locked_joint(body, RID());

		world.step(SETTLE_STEPS);

		INFO("world node ", (int)world_node);
		const real_t tolerance = 0.02 * load.length();
		check_vector(world.server->joint_get_reaction_force(joint), load, tolerance);
		check_vector(world.server->joint_get_reaction_torque(joint), -holding_torque(load), tolerance);
	}
}

TEST_CASE("[JoltPhysics] Joint reaction is only reported for the axes that are all locked") {
	// Along Y, with an anchor offset along X: the load neither slides the body along X nor turns it
	// around X, so the joint holds it with either of these axes unlocked.
	const Vector3 load = Vector3(0, -10, 0);
	const real_t tolerance = 0.02 * load.length();

	JoltTestWorld world;
	const RID body_a = world.add_static_body(POSITION_A);
	const RID body_b = world.add_dynamic_body(POSITION_B, 2.0, load);
	const RID joint = world.add_locked_joint(body_a, body_b);

	SUBCASE("A free linear axis") {
		world.server->generic_6dof_joint_set_flag(joint, Vector3::AXIS_X, PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_LINEAR_LIMIT, false);
		world.step(SETTLE_STEPS);

		CHECK(world.server->joint_get_reaction_force(joint) == Vector3());
		check_vector(world.server->joint_get_reaction_torque(joint), holding_torque(load), tolerance);
	}

	SUBCASE("A linear limit spring") {
		world.server->generic_6dof_joint_set_jolt_param(joint, Vector3::AXIS_X, JoltPhysicsServer3D::G6DOF_JOINT_LINEAR_LIMIT_SPRING_FREQUENCY, 5.0);
		world.server->generic_6dof_joint_set_jolt_flag(joint, Vector3::AXIS_X, JoltPhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_LINEAR_LIMIT_SPRING, true);
		world.step(SETTLE_STEPS);

		CHECK(world.server->joint_get_reaction_force(joint) == Vector3());
		check_vector(world.server->joint_get_reaction_torque(joint), holding_torque(load), tolerance);
	}

	SUBCASE("A free angular axis") {
		world.server->generic_6dof_joint_set_flag(joint, Vector3::AXIS_X, PhysicsServer3D::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_LIMIT, false);
		world.step(SETTLE_STEPS);

		check_vector(world.server->joint_get_reaction_force(joint), -load, tolerance);
		CHECK(world.server->joint_get_reaction_torque(joint) == Vector3());
	}
}

TEST_CASE("[JoltPhysics] Joint reaction is zero for the joints that do not report it") {
	const Vector3 load = Vector3(0, -10, 0);

	JoltTestWorld world;
	const RID body_a = world.add_static_body(POSITION_A);
	const RID body_b = world.add_dynamic_body(POSITION_B, 2.0, load);

	SUBCASE("A joint that was not made yet") {
		const RID joint = world.server->joint_create();
		world.step(SETTLE_STEPS);

		CHECK(world.server->joint_get_reaction_force(joint) == Vector3());
		CHECK(world.server->joint_get_reaction_torque(joint) == Vector3());

		world.server->free_rid(joint);
	}

	SUBCASE("Another type of joint") {
		const RID joint = world.add_hinge_joint(body_a, body_b);
		world.step(SETTLE_STEPS);

		CHECK(world.server->joint_get_reaction_force(joint) == Vector3());
		CHECK(world.server->joint_get_reaction_torque(joint) == Vector3());
	}

	SUBCASE("A disabled joint") {
		const RID joint = world.add_locked_joint(body_a, body_b);
		world.step(SETTLE_STEPS);
		CHECK(world.server->joint_get_reaction_force(joint) != Vector3());

		world.server->joint_set_enabled(joint, false);
		world.step();

		CHECK(world.server->joint_get_reaction_force(joint) == Vector3());
		CHECK(world.server->joint_get_reaction_torque(joint) == Vector3());
	}
}

} // namespace TestJoltJointReaction
