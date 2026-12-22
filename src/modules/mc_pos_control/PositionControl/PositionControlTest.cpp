/****************************************************************************
 *
 *   Copyright (C) 2019 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include <gtest/gtest.h>
#include <PositionControl.hpp>
#include <geo/geo.h>
#include <px4_defines.h>

using namespace matrix;

TEST(PositionControlTest, EmptySetpoint)
{
	PositionControl position_control;

	vehicle_local_position_setpoint_s output_setpoint{};
	position_control.getLocalPositionSetpoint(output_setpoint);
	EXPECT_FLOAT_EQ(output_setpoint.x, 0.f);
	EXPECT_FLOAT_EQ(output_setpoint.y, 0.f);
	EXPECT_FLOAT_EQ(output_setpoint.z, 0.f);
	EXPECT_FLOAT_EQ(output_setpoint.yaw, 0.f);
	EXPECT_FLOAT_EQ(output_setpoint.yawspeed, 0.f);
	EXPECT_FLOAT_EQ(output_setpoint.vx, 0.f);
	EXPECT_FLOAT_EQ(output_setpoint.vy, 0.f);
	EXPECT_FLOAT_EQ(output_setpoint.vz, 0.f);
	EXPECT_EQ(Vector3f(output_setpoint.acceleration), Vector3f(0.f, 0.f, 0.f));
	EXPECT_EQ(Vector3f(output_setpoint.thrust), Vector3f(0, 0, 0));

	vehicle_attitude_setpoint_s attitude{};
	position_control.getAttitudeSetpoint(attitude);
	Eulerf euler_att(Quatf(attitude.q_d));
	EXPECT_FLOAT_EQ(euler_att.phi(), 0.f);
	EXPECT_FLOAT_EQ(euler_att.theta(), 0.f);
	EXPECT_FLOAT_EQ(euler_att.psi(), 0.f);
	EXPECT_FLOAT_EQ(attitude.yaw_sp_move_rate, 0.f);
	EXPECT_EQ(Quatf(attitude.q_d), Quatf(1.f, 0.f, 0.f, 0.f));
	EXPECT_EQ(Vector3f(attitude.thrust_body), Vector3f(0.f, 0.f, 0.f));
}

class PositionControlBasicTest : public ::testing::Test
{
public:
	PositionControlBasicTest()
	{
		_position_control.setPositionGains(Vector3f(1.f, 1.f, 1.f));
		_position_control.setVelocityGains(Vector3f(20.f, 20.f, 20.f), Vector3f(20.f, 20.f, 20.f), Vector3f(20.f, 20.f, 20.f));
		_position_control.setVelocityLimits(1.f, 1.f, 1.f);
		_position_control.setThrustLimits(0.1f, MAXIMUM_THRUST);
		_position_control.setHorizontalThrustMargin(HORIZONTAL_THRUST_MARGIN);
		_position_control.setTiltLimit(1.f);
		_position_control.setHoverThrust(.5f);
	}

	bool runController(ControlMath::AttitudeConstruction::ManualInput manual_input =
				   ControlMath::AttitudeConstruction::ManualInput::Unavailable, bool manual_phase_control = false,
				   const Quatf &current_attitude = {})
	{
		_position_control.setInputSetpoint(_input_setpoint);
		const bool ret = _position_control.update(.1f);
		_position_control.getLocalPositionSetpoint(_output_setpoint);
		_position_control.getAttitudeSetpoint(_attitude, current_attitude, true, manual_input, manual_phase_control);
		return ret;
	}

	PositionControl _position_control;
	trajectory_setpoint_s _input_setpoint{PositionControl::empty_trajectory_setpoint};
	vehicle_local_position_setpoint_s _output_setpoint{};
	vehicle_attitude_setpoint_s _attitude{};

	static constexpr float MAXIMUM_THRUST = 0.9f;
	static constexpr float HORIZONTAL_THRUST_MARGIN = 0.3f;
};

class PositionControlBasicDirectionTest : public PositionControlBasicTest
{
public:
	void checkDirection()
	{
		Vector3f thrust(_output_setpoint.thrust);
		EXPECT_GT(thrust(0), 0.f);
		EXPECT_GT(thrust(1), 0.f);
		EXPECT_LT(thrust(2), 0.f);

		Vector3f body_z = Quatf(_attitude.q_d).dcm_z();
		EXPECT_LT(body_z(0), 0.f);
		EXPECT_LT(body_z(1), 0.f);
		EXPECT_GT(body_z(2), 0.f);
	}
};

TEST_F(PositionControlBasicTest, HeadingUsesTrajectoryVelocityBeforePositionFeedback)
{
	_position_control.setAttitudeConstruction(static_cast<int>(ControlMath::AttitudeConstruction::Method::Oblique),
			true, 0.f);
	Vector3f(.0f, 5.f, 0.f).copyTo(_input_setpoint.position);
	Vector3f().copyTo(_input_setpoint.velocity);
	_input_setpoint.yaw = .25f;
	_input_setpoint.yawspeed = .6f;

	ASSERT_TRUE(runController());
	EXPECT_GT(_output_setpoint.vy, .5f);
	EXPECT_NEAR(Eulerf(Quatf(_attitude.q_d)).psi(), _input_setpoint.yaw, 1e-5f);
	EXPECT_FLOAT_EQ(_attitude.yaw_sp_move_rate, _input_setpoint.yawspeed);

	_input_setpoint.velocity[1] = .4f;
	ASSERT_TRUE(runController());
	EXPECT_NEAR(Eulerf(Quatf(_attitude.q_d)).psi(), M_PI_2_F, 1e-5f);
	EXPECT_FLOAT_EQ(_attitude.yaw_sp_move_rate, _input_setpoint.yawspeed);
}

TEST_F(PositionControlBasicTest, PhfCanUseTrajectoryYawAsPhase)
{
	const int phf = static_cast<int>(ControlMath::AttitudeConstruction::Method::PrescribedPhase);
	const float phase = -.45f;
	PositionControlStates states{};
	states.yaw = .7f;
	_position_control.setState(states);
	Vector3f().copyTo(_input_setpoint.position);
	_input_setpoint.yaw = .25f;
	_input_setpoint.yawspeed = .6f;

	_position_control.setAttitudeConstruction(phf, false, phase);
	ASSERT_TRUE(runController());
	EXPECT_NEAR(Eulerf(Quatf(_attitude.q_d)).psi(), phase, 1e-6f);

	_position_control.setAttitudeConstruction(phf, false, phase, true);
	ASSERT_TRUE(runController());
	EXPECT_NEAR(Eulerf(Quatf(_attitude.q_d)).psi(), _input_setpoint.yaw, 1e-6f);
	EXPECT_FLOAT_EQ(_attitude.yaw_sp_move_rate, _input_setpoint.yawspeed);

	_input_setpoint.yaw = -1.f;
	ASSERT_TRUE(runController());
	EXPECT_NEAR(Eulerf(Quatf(_attitude.q_d)).psi(), _input_setpoint.yaw, 1e-6f);

	_input_setpoint.yaw = NAN;
	ASSERT_TRUE(runController());
	EXPECT_NEAR(Eulerf(Quatf(_attitude.q_d)).psi(), states.yaw, 1e-6f);
}

TEST_F(PositionControlBasicTest, IndependentManualPhfUsesPhaseRateAndHoldsMeasuredPhaseAfterRelease)
{
	using ManualInput = ControlMath::AttitudeConstruction::ManualInput;
	const int phf = static_cast<int>(ControlMath::AttitudeConstruction::Method::PrescribedPhase);
	_position_control.setAttitudeConstruction(phf, false, -.5f);
	PositionControlStates states{};
	states.yaw = -.5f;
	_position_control.setState(states);
	Vector3f().copyTo(_input_setpoint.position);
	_input_setpoint.yaw = NAN;
	_input_setpoint.yawspeed = .6f;
	const Quatf turning(Eulerf(0.f, 0.f, .4f));

	ASSERT_TRUE(runController(ManualInput::Yawing, true, turning));
	EXPECT_NEAR(Eulerf(Quatf(_attitude.q_d)).psi(), .4f, 1e-6f);
	EXPECT_FLOAT_EQ(_attitude.hopf_phase_rate, .6f);
	EXPECT_FLOAT_EQ(_attitude.yaw_sp_move_rate, 0.f);

	_input_setpoint.yawspeed = .2f;
	ASSERT_TRUE(runController(ManualInput::Centered, true, turning));
	EXPECT_NEAR(Eulerf(Quatf(_attitude.q_d)).psi(), .4f, 1e-6f);
	EXPECT_FLOAT_EQ(_attitude.hopf_phase_rate, .2f);
	EXPECT_FLOAT_EQ(_attitude.yaw_sp_move_rate, 0.f);

	_input_setpoint.yaw = .8f;
	_input_setpoint.yawspeed = 0.f;
	const Quatf stopped(Eulerf(0.f, 0.f, .65f));
	ASSERT_TRUE(runController(ManualInput::Centered, true, stopped));
	EXPECT_NEAR(Eulerf(Quatf(_attitude.q_d)).psi(), .65f, 1e-6f);
	EXPECT_FLOAT_EQ(_attitude.yaw_sp_move_rate, 0.f);
	EXPECT_FLOAT_EQ(_attitude.hopf_phase_rate, 0.f);
	ASSERT_TRUE(runController(ManualInput::Centered, true, turning));
	EXPECT_NEAR(Eulerf(Quatf(_attitude.q_d)).psi(), .65f, 1e-6f);

	_position_control.resetAttitudeConstruction(.2f);
	ASSERT_TRUE(runController(ManualInput::Centered, true));
	EXPECT_NEAR(Eulerf(Quatf(_attitude.q_d)).psi(), .85f, 1e-6f);
}

TEST_F(PositionControlBasicTest, ManualYawRateUsesEstimatedYawWithVelocityPlaneConstruction)
{
	using ManualInput = ControlMath::AttitudeConstruction::ManualInput;
	const int vpmr = static_cast<int>(ControlMath::AttitudeConstruction::Method::VelocityPlaneMinimumRotation);
	_position_control.setAttitudeConstruction(vpmr, false, 0.f);
	PositionControlStates states{};
	states.yaw = .5f;
	_position_control.setState(states);
	Vector3f(.6f, 0.f, 0.f).copyTo(_input_setpoint.velocity);
	_input_setpoint.yaw = NAN;
	_input_setpoint.yawspeed = .4f;

	ASSERT_TRUE(runController(ManualInput::Yawing));
	EXPECT_NEAR(Eulerf(Quatf(_attitude.q_d)).psi(), states.yaw, 1e-5f);
	EXPECT_FLOAT_EQ(_attitude.yaw_sp_move_rate, _input_setpoint.yawspeed);

	Vector3f().copyTo(_input_setpoint.velocity);
	_input_setpoint.yaw = .75f;
	_input_setpoint.yawspeed = 0.f;
	ASSERT_TRUE(runController(ManualInput::Centered));
	EXPECT_NEAR(Eulerf(Quatf(_attitude.q_d)).psi(), _input_setpoint.yaw, 1e-5f);
}

TEST_F(PositionControlBasicDirectionTest, PositionDirection)
{
	Vector3f(.1f, .1f, -.1f).copyTo(_input_setpoint.position);
	EXPECT_TRUE(runController());
	checkDirection();
}

TEST_F(PositionControlBasicDirectionTest, VelocityDirection)
{
	Vector3f(.1f, .1f, -.1f).copyTo(_input_setpoint.velocity);
	EXPECT_TRUE(runController());
	checkDirection();
}

TEST_F(PositionControlBasicTest, TiltLimit)
{
	Vector3f(10.f, 10.f, 0.f).copyTo(_input_setpoint.position);

	EXPECT_TRUE(runController());
	Vector3f body_z = Quatf(_attitude.q_d).dcm_z();
	float angle = acosf(body_z.dot(Vector3f(0.f, 0.f, 1.f)));
	EXPECT_GT(angle, 0.f);
	EXPECT_LE(angle, 1.f);

	_position_control.setTiltLimit(0.5f);
	EXPECT_TRUE(runController());
	body_z = Quatf(_attitude.q_d).dcm_z();
	angle = acosf(body_z.dot(Vector3f(0.f, 0.f, 1.f)));
	EXPECT_GT(angle, 0.f);
	EXPECT_LE(angle, .50001f);

	_position_control.setTiltLimit(1.f);  // restore original
}

TEST_F(PositionControlBasicTest, VelocityLimit)
{
	Vector3f(10.f, 10.f, -10.f).copyTo(_input_setpoint.position);

	EXPECT_TRUE(runController());
	Vector2f velocity_xy(_output_setpoint.vx, _output_setpoint.vy);
	EXPECT_LE(velocity_xy.norm(), 1.f);
	EXPECT_LE(abs(_output_setpoint.vz), 1.f);
}

TEST_F(PositionControlBasicTest, PositionControlMaxThrustLimit)
{
	// Given a setpoint that drives the controller into vertical and horizontal saturation
	Vector3f(10.f, 10.f, -10.f).copyTo(_input_setpoint.position);

	// When you run it for one iteration
	runController();
	Vector3f thrust(_output_setpoint.thrust);

	// Then the thrust vector length is limited by the maximum
	EXPECT_FLOAT_EQ(thrust.norm(), MAXIMUM_THRUST);

	// Then the horizontal thrust is limited by its margin
	EXPECT_FLOAT_EQ(thrust(0), HORIZONTAL_THRUST_MARGIN / sqrt(2.f));
	EXPECT_FLOAT_EQ(thrust(1), HORIZONTAL_THRUST_MARGIN / sqrt(2.f));
	EXPECT_FLOAT_EQ(thrust(2),
			-sqrt(MAXIMUM_THRUST * MAXIMUM_THRUST - HORIZONTAL_THRUST_MARGIN * HORIZONTAL_THRUST_MARGIN));
	thrust.print();

	// Then the collective thrust is limited by the maximum
	EXPECT_EQ(_attitude.thrust_body[0], 0.f);
	EXPECT_EQ(_attitude.thrust_body[1], 0.f);
	EXPECT_FLOAT_EQ(_attitude.thrust_body[2], -MAXIMUM_THRUST);

	// Then the horizontal margin results in a tilt with the ratio of: horizontal margin / maximum thrust
	Eulerf euler_att(Quatf(_attitude.q_d));
	EXPECT_FLOAT_EQ(euler_att.phi(), asin((HORIZONTAL_THRUST_MARGIN / sqrt(2.f)) / MAXIMUM_THRUST));
	// TODO: add this line back once attitude setpoint generation strategy does not align body yaw with heading all the time anymore
	// EXPECT_FLOAT_EQ(_attitude.pitch_body, -asin((HORIZONTAL_THRUST_MARGIN / sqrt(2.f)) / MAXIMUM_THRUST));
}

TEST_F(PositionControlBasicTest, PositionControlMinThrustLimit)
{
	Vector3f(10.f, 0.f, 10.f).copyTo(_input_setpoint.position);

	runController();
	Vector3f thrust(_output_setpoint.thrust);
	EXPECT_FLOAT_EQ(thrust.length(), 0.1f);

	EXPECT_FLOAT_EQ(_attitude.thrust_body[2], -0.1f);
	Eulerf euler_att(Quatf(_attitude.q_d));

	EXPECT_FLOAT_EQ(euler_att.phi(), 0.f);
	EXPECT_FLOAT_EQ(euler_att.theta(), -1.f);
}

TEST_F(PositionControlBasicTest, FailsafeInput)
{
	_input_setpoint.acceleration[0] = _input_setpoint.acceleration[1] = 0.f;
	_input_setpoint.velocity[2] = .1f;

	EXPECT_TRUE(runController());
	EXPECT_FLOAT_EQ(_attitude.thrust_body[0], 0.f);
	EXPECT_FLOAT_EQ(_attitude.thrust_body[1], 0.f);
	EXPECT_LT(_output_setpoint.thrust[2], -.1f);
	EXPECT_GT(_output_setpoint.thrust[2], -.5f);
	EXPECT_GT(_attitude.thrust_body[2], -.5f);
	EXPECT_LE(_attitude.thrust_body[2], -.1f);
}

TEST_F(PositionControlBasicTest, IdleThrustInput)
{
	// High downwards acceleration to make sure there's no thrust
	Vector3f(0.f, 0.f, 100.f).copyTo(_input_setpoint.acceleration);

	EXPECT_TRUE(runController());
	EXPECT_FLOAT_EQ(_output_setpoint.thrust[0], 0.f);
	EXPECT_FLOAT_EQ(_output_setpoint.thrust[1], 0.f);
	EXPECT_FLOAT_EQ(_output_setpoint.thrust[2], -.1f); // minimum thrust
}

TEST_F(PositionControlBasicTest, InputCombinationsPosition)
{
	Vector3f(.1f, .2f, .3f).copyTo(_input_setpoint.position);

	EXPECT_TRUE(runController());
	EXPECT_FLOAT_EQ(_output_setpoint.x, .1f);
	EXPECT_FLOAT_EQ(_output_setpoint.y, .2f);
	EXPECT_FLOAT_EQ(_output_setpoint.z, .3f);
	EXPECT_FALSE(isnan(_output_setpoint.vx));
	EXPECT_FALSE(isnan(_output_setpoint.vy));
	EXPECT_FALSE(isnan(_output_setpoint.vz));
	EXPECT_FALSE(isnan(_output_setpoint.thrust[0]));
	EXPECT_FALSE(isnan(_output_setpoint.thrust[1]));
	EXPECT_FALSE(isnan(_output_setpoint.thrust[2]));
}

TEST_F(PositionControlBasicTest, InputCombinationsPositionVelocity)
{
	_input_setpoint.velocity[0] = .1f;
	_input_setpoint.velocity[1] = .2f;
	_input_setpoint.position[2] = .3f; // altitude

	EXPECT_TRUE(runController());
	EXPECT_TRUE(isnan(_output_setpoint.x));
	EXPECT_TRUE(isnan(_output_setpoint.y));
	EXPECT_FLOAT_EQ(_output_setpoint.z, .3f);
	EXPECT_FLOAT_EQ(_output_setpoint.vx, .1f);
	EXPECT_FLOAT_EQ(_output_setpoint.vy, .2f);
	EXPECT_FALSE(isnan(_output_setpoint.vz));
	EXPECT_FALSE(isnan(_output_setpoint.thrust[0]));
	EXPECT_FALSE(isnan(_output_setpoint.thrust[1]));
	EXPECT_FALSE(isnan(_output_setpoint.thrust[2]));
}

TEST_F(PositionControlBasicTest, SetpointValiditySimple)
{
	EXPECT_FALSE(runController());
	_input_setpoint.position[0] = .1f;
	EXPECT_FALSE(runController());
	_input_setpoint.position[1] = .2f;
	EXPECT_FALSE(runController());
	_input_setpoint.acceleration[2] = .3f;
	EXPECT_TRUE(runController());
}

TEST_F(PositionControlBasicTest, SetpointValidityAllCombinations)
{
	// This test runs any combination of set and unset (NAN) setpoints and checks if it gets accepted or rejected correctly
	float *const setpoint_loop_access_map[] = {&_input_setpoint.position[0], &_input_setpoint.velocity[0], &_input_setpoint.acceleration[0],
						   &_input_setpoint.position[1], &_input_setpoint.velocity[1], &_input_setpoint.acceleration[1],
						   &_input_setpoint.position[2], &_input_setpoint.velocity[2], &_input_setpoint.acceleration[2]
						  };

	for (int combination = 0; combination < 512; combination++) {
		_input_setpoint = PositionControl::empty_trajectory_setpoint;

		for (int j = 0; j < 9; j++) {
			if (combination & (1 << j)) {
				// Set arbitrary finite value, some values clearly hit the limits to check these corner case combinations
				*(setpoint_loop_access_map[j]) = static_cast<float>(combination) / static_cast<float>(j + 1);
			}
		}

		// Expect at least one setpoint per axis
		const bool has_x_setpoint = ((combination & 7) != 0);
		const bool has_y_setpoint = (((combination >> 3) & 7) != 0);
		const bool has_z_setpoint = (((combination >> 6) & 7) != 0);
		// Expect xy setpoints to come in pairs
		const bool has_xy_pairs = (combination & 7) == ((combination >> 3) & 7);
		const bool expected_result = has_x_setpoint && has_y_setpoint && has_z_setpoint && has_xy_pairs;

		EXPECT_EQ(runController(), expected_result) << "combination " << combination << std::endl
				<< "input" << std::endl
				<< "position     " << _input_setpoint.position[0] << ", "
				<< _input_setpoint.position[1] << ", " << _input_setpoint.position[2] << std::endl
				<< "velocity     " << _input_setpoint.velocity[0] << ", "
				<< _input_setpoint.velocity[1] << ", " << _input_setpoint.velocity[2] << std::endl
				<< "acceleration " << _input_setpoint.acceleration[0] << ", "
				<< _input_setpoint.acceleration[1] << ", " << _input_setpoint.acceleration[2] << std::endl
				<< "output" << std::endl
				<< "position     " << _output_setpoint.x << ", " << _output_setpoint.y << ", " << _output_setpoint.z << std::endl
				<< "velocity     " << _output_setpoint.vx << ", " << _output_setpoint.vy << ", " << _output_setpoint.vz << std::endl
				<< "acceleration " << _output_setpoint.acceleration[0] << ", "
				<< _output_setpoint.acceleration[1] << ", " << _output_setpoint.acceleration[2] << std::endl;
	}
}

TEST_F(PositionControlBasicTest, PositionSetpointInvalidState)
{
	Vector3f(.1f, .2f, .3f).copyTo(_input_setpoint.position); // Position setpoint

	// All states valid - ok
	PositionControlStates states{};
	_position_control.setState(states);
	EXPECT_TRUE(runController());

	// Position invalid
	states.position(0) = NAN;
	_position_control.setState(states);
	EXPECT_FALSE(runController());

	// Position and velocity invalid
	states.velocity(0) = NAN;
	_position_control.setState(states);
	EXPECT_FALSE(runController());

	// Velocity invalid
	states.position(0) = 0.f;
	_position_control.setState(states);
	EXPECT_FALSE(runController());

	// Velocity derivative invalid
	states.velocity(0) = 0.f;
	states.acceleration(1) = NAN;
	_position_control.setState(states);
	EXPECT_FALSE(runController());
}

TEST_F(PositionControlBasicTest, VelocitySetpointInvalidState)
{
	Vector3f(.1f, .2f, .3f).copyTo(_input_setpoint.velocity); // Velocity setpoint

	// All states valid - ok
	PositionControlStates states{};
	_position_control.setState(states);
	EXPECT_TRUE(runController());

	// Position invalid - ok
	states.position(0) = NAN;
	_position_control.setState(states);
	EXPECT_TRUE(runController());

	// Position and velocity invalid
	states.velocity(0) = NAN;
	_position_control.setState(states);
	EXPECT_FALSE(runController());

	// Velocity invalid
	states.position(0) = 0.f;
	_position_control.setState(states);
	EXPECT_FALSE(runController());

	// Velocity derivative invalid
	states.velocity(0) = 0.f;
	states.acceleration(1) = NAN;
	_position_control.setState(states);
	EXPECT_FALSE(runController());
}


TEST_F(PositionControlBasicTest, UpdateHoverThrust)
{
	// GIVEN: some hover thrust and 0 velocity change
	const float hover_thrust = 0.6f;
	_position_control.setHoverThrust(hover_thrust);

	Vector3f(0.f, 0.f, 0.f).copyTo(_input_setpoint.velocity);

	// WHEN: we run the controller
	EXPECT_TRUE(runController());

	// THEN: the output thrust equals the hover thrust
	EXPECT_EQ(_output_setpoint.thrust[2], -hover_thrust);

	// HOWEVER WHEN: we set a new hover thrust through the update function
	const float hover_thrust_new = 0.7f;
	_position_control.updateHoverThrust(hover_thrust_new);
	EXPECT_TRUE(runController());

	// THEN: the integral is updated to avoid discontinuities and
	// the output is still the same
	EXPECT_EQ(_output_setpoint.thrust[2], -hover_thrust);
}

TEST_F(PositionControlBasicTest, IntegratorWindupWithInvalidSetpoint)
{
	// GIVEN: the controller was ran with an invalid setpoint containing some valid values
	_input_setpoint.position[0] = .1f;
	_input_setpoint.position[1] = .2f;
	// all z-axis setpoints stay NAN
	EXPECT_FALSE(runController());

	// WHEN: we run the controller with a valid setpoint
	_input_setpoint = PositionControl::empty_trajectory_setpoint;
	Vector3f(0.f, 0.f, 0.f).copyTo(_input_setpoint.velocity);
	EXPECT_TRUE(runController());

	// THEN: the integral did not wind up and produce unexpected deviation
	Eulerf euler_att(Quatf(_attitude.q_d));
	EXPECT_FLOAT_EQ(euler_att.phi(), 0.f);
	EXPECT_FLOAT_EQ(euler_att.theta(), 0.f);
}

TEST_F(PositionControlBasicTest, VelocityIntegralAndDerivativeAreExcludedFromAccelerationIndi)
{
	_position_control.setVelocityGains(Vector3f{}, Vector3f(1.f, 1.f, 1.f), Vector3f(2.f, 3.f, 4.f));
	Vector3f{}.copyTo(_input_setpoint.velocity);

	// First run the conventional PID with a velocity error to build a non-zero
	// hot-standby integrator state.
	PositionControlStates states{};
	states.velocity = Vector3f(-1.f, -1.f, -1.f);
	states.acceleration = Vector3f{};
	_position_control.setState(states);
	ASSERT_TRUE(runController());
	EXPECT_FALSE(_position_control.accelerationIndiActive());

	// INDI must use neither the accumulated I term nor the configured D term.
	states.velocity = Vector3f{};
	states.acceleration = Vector3f(1.f, 2.f, 3.f);
	states.allocated_thrust_acceleration = Vector3f(0.f, 0.f, -CONSTANTS_ONE_G);
	_position_control.setState(states);

	ASSERT_TRUE(runController());
	EXPECT_TRUE(_position_control.accelerationIndiActive());
	EXPECT_FLOAT_EQ(_output_setpoint.acceleration[0], -1.f);
	EXPECT_FLOAT_EQ(_output_setpoint.acceleration[1], -2.f);
	EXPECT_FLOAT_EQ(_output_setpoint.acceleration[2], -3.f);

	// Losing INDI feedback selects the hot-standby PID. Its integral state from
	// before the switch must still be present; entering INDI must not clear it.
	states.acceleration = Vector3f{};
	states.allocated_thrust_acceleration = Vector3f{NAN, NAN, NAN};
	_position_control.setState(states);
	ASSERT_TRUE(runController());
	EXPECT_FALSE(_position_control.accelerationIndiActive());
	EXPECT_NEAR(_output_setpoint.acceleration[0], 0.1f, 1e-6f);
	EXPECT_NEAR(_output_setpoint.acceleration[1], 0.1f, 1e-6f);
	EXPECT_NEAR(_output_setpoint.acceleration[2], 0.1f, 1e-6f);
}

TEST_F(PositionControlBasicTest, VelocityDerivativeGainIsRestoredWithoutAccelerationIndiFeedback)
{
	_position_control.setVelocityGains(Vector3f{}, Vector3f{}, Vector3f(2.f, 3.f, 4.f));
	Vector3f{}.copyTo(_input_setpoint.velocity);

	PositionControlStates states{};
	states.acceleration = Vector3f(1.f, 2.f, 3.f);
	_position_control.setState(states);

	ASSERT_TRUE(runController());
	EXPECT_FALSE(_position_control.accelerationIndiActive());
	EXPECT_FLOAT_EQ(_output_setpoint.acceleration[0], -2.f);
	EXPECT_FLOAT_EQ(_output_setpoint.acceleration[1], -6.f);
	EXPECT_FLOAT_EQ(_output_setpoint.acceleration[2], -12.f);
}

TEST_F(PositionControlBasicTest, AccelerationIndiControllerTransfersAreBumpless)
{
	_position_control.setVelocityGains(Vector3f{}, Vector3f{}, Vector3f{});
	_position_control.setAccelerationIndiTransitionTime(0.5f);
	Vector3f{}.copyTo(_input_setpoint.velocity);

	PositionControlStates states{};
	states.acceleration = Vector3f{};
	_position_control.setState(states);
	ASSERT_TRUE(runController());
	ASSERT_FALSE(_position_control.accelerationIndiActive());
	const Vector3f pid_thrust(_output_setpoint.thrust);

	// Select an intentionally different INDI equilibrium so an unprotected
	// controller switch would produce an obvious thrust step.
	states.allocated_thrust_acceleration = Vector3f(0.f, 0.f, -8.f);
	_position_control.setState(states);
	ASSERT_TRUE(runController());
	EXPECT_TRUE(_position_control.accelerationIndiActive());
	EXPECT_TRUE(_position_control.accelerationIndiTransitionActive());
	EXPECT_FLOAT_EQ(_position_control.getAccelerationIndiTransitionProgress(), 0.f);
	EXPECT_EQ(Vector3f(_output_setpoint.thrust), pid_thrust);
	const Vector3f indi_raw_thrust = _position_control.getAccelerationIndiRawThrustSetpoint();
	EXPECT_GT((indi_raw_thrust - pid_thrust).norm(), 0.05f);

	// After the configured transition the output is exactly the raw INDI law.
	for (int i = 0; i < 6; i++) {
		ASSERT_TRUE(runController());
	}

	EXPECT_FALSE(_position_control.accelerationIndiTransitionActive());
	EXPECT_FLOAT_EQ(_position_control.getAccelerationIndiTransitionProgress(), 1.f);
	EXPECT_NEAR(_output_setpoint.thrust[2], indi_raw_thrust(2), 1e-6f);
	const Vector3f indi_thrust(_output_setpoint.thrust);

	// Loss of feedback selects PID again and must be bumpless in that direction too.
	states.allocated_thrust_acceleration = Vector3f{NAN, NAN, NAN};
	_position_control.setState(states);
	ASSERT_TRUE(runController());
	EXPECT_FALSE(_position_control.accelerationIndiActive());
	EXPECT_TRUE(_position_control.accelerationIndiTransitionActive());
	EXPECT_FLOAT_EQ(_position_control.getAccelerationIndiTransitionProgress(), 0.f);
	EXPECT_EQ(Vector3f(_output_setpoint.thrust), indi_thrust);

	for (int i = 0; i < 6; i++) {
		ASSERT_TRUE(runController());
	}

	EXPECT_FALSE(_position_control.accelerationIndiTransitionActive());
	EXPECT_FLOAT_EQ(_position_control.getAccelerationIndiTransitionProgress(), 1.f);
	EXPECT_NEAR(_output_setpoint.thrust[2], pid_thrust(2), 1e-6f);
}
