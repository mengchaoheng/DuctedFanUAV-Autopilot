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

#include <cmath>

#include <gtest/gtest.h>
#include <AttitudeConstruction.hpp>
#include <ControlMath.hpp>
#include <px4_platform_common/defines.h>

using namespace matrix;
using namespace ControlMath;

TEST(AttitudeConstructionTest, AttitudeConstructionsProduceTheTableOneAttitudes)
{
	using Method = AttitudeConstruction::Method;
	const Vector3f down{0.f, 0.f, 1.f};
	const Vector3f body_z = Vector3f(.38f, .42f, -.82f).normalized();
	const Vector3f thrust = -.6f * body_z;
	const Vector3f velocity{1.f, 1.5f, -.7f};
	const float heading = .34f;
	const float phase = -.5f;
	const Vector3f hx{cosf(heading), sinf(heading), 0.f};
	const Vector3f hy = down.cross(hx);
	const Vector3f sp = hy.cross(body_z).normalized();
	const Vector3f ycm = (velocity - body_z * body_z.dot(velocity)).normalized();
	const Quatf current(Eulerf(.3f, .4f, 2.1f));
	const Quatf minimum_tilt = Quatf(current.dcm_z(), body_z) * current;
	const Vector3f middle_x = Dcmf(minimum_tilt).col(0);
	const Vector3f expected[] = {
		-sp,
		(hx - body_z * body_z.dot(hx)).normalized(),
		sp,
		Quatf(down, body_z).rotateVector(Vector3f(cosf(phase), sinf(phase), 0.f)),
		middle_x.dot(sp) >= 0.f ? sp : -sp,
		ycm,
		middle_x.dot(ycm) >= 0.f ? ycm : -ycm,
	};

	AttitudeConstruction construction;
	vehicle_attitude_setpoint_s setpoint{};

	for (int method = static_cast<int>(Method::Oblique);
	     method <= static_cast<int>(Method::VelocityPlaneMinimumRotation); ++method) {
		SCOPED_TRACE(method);
		construction.configure(method, false, phase);
		construction.update(thrust, heading, velocity, current, setpoint);
		const Quatf q(setpoint.q_d);
		EXPECT_NEAR(q.norm(), 1.f, 1e-6f);
		EXPECT_NEAR((q.dcm_z() - body_z).norm(), 0.f, 1e-5f);
		EXPECT_NEAR((Vector3f(Dcmf(q).col(0)) - expected[method]).norm(), 0.f, 1e-5f);
		EXPECT_FLOAT_EQ(setpoint.thrust_body[2], -thrust.norm());
	}

	vehicle_attitude_setpoint_s legacy{};
	thrustToAttitude(thrust, heading, legacy);
	construction.configure(static_cast<int>(Method::Oblique), false, phase);
	construction.update(thrust, heading, velocity, current, setpoint);
	EXPECT_EQ(Quatf(setpoint.q_d), Quatf(legacy.q_d));
}

TEST(AttitudeConstructionTest, HeadingAndPhaseModesHoldLastValidVelocityAngle)
{
	using Method = AttitudeConstruction::Method;
	const Vector3f thrust{0.f, 0.f, -.5f};
	const Vector3f tilted_thrust{.1f, -.2f, -.48f};
	const Quatf current(Eulerf(0.f, 0.f, .25f));
	const float heading = .24f;
	const float phase = -.45f;
	vehicle_attitude_setpoint_s setpoint{};

	for (int method = static_cast<int>(Method::Oblique);
	     method <= static_cast<int>(Method::HeadingPlaneMinimumRotation); ++method) {
		SCOPED_TRACE(method);
		AttitudeConstruction construction;
		construction.configure(method, true, phase);
		const float prescribed = method == static_cast<int>(Method::PrescribedPhase) ? phase : heading;
		const auto check_heading = [&](const Vector3f &velocity, float expected) {
			construction.update(thrust, heading, velocity, current, setpoint);
			EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), expected, 1e-5f);
		};

		check_heading({0.f, 0.f, 1.f}, prescribed);
		check_heading({.4f, .4f, NAN}, M_PI_4_F);
		check_heading({0.f, .4f, NAN}, M_PI_2_F);
		check_heading({.2f, 0.f, NAN}, M_PI_2_F);
		check_heading({}, M_PI_2_F);
		check_heading({.4f, -.4f, NAN}, -M_PI_4_F);
		check_heading({NAN, .6f, 0.f}, -M_PI_4_F);

		construction.update(tilted_thrust, heading, {}, current, setpoint);
		const Quatf held(setpoint.q_d);
		EXPECT_NEAR((held.dcm_z() + tilted_thrust.normalized()).norm(), 0.f, 1e-6f);
		construction.update(tilted_thrust, heading, {.4f, -.4f, NAN}, current, setpoint);
		EXPECT_EQ(held, Quatf(setpoint.q_d));

		construction.reset();
		check_heading({}, prescribed);
		construction.configure(method, true, phase, false, .5f);
		check_heading({0.f, .4f, -1.f}, prescribed);
		check_heading({0.f, .6f, -1.f}, M_PI_2_F);
		check_heading({.4f, 0.f, -1.f}, M_PI_2_F);
	}
}

TEST(AttitudeConstructionTest, HpmrSelectsBranchInPrescribedHeadingPlane)
{
	const int hpmr = static_cast<int>(AttitudeConstruction::Method::HeadingPlaneMinimumRotation);
	const Vector3f thrust{0.f, 0.f, -.5f};
	const Vector3f east_velocity{0.f, .4f, 0.f};
	const Quatf west(Eulerf(0.f, 0.f, -M_PI_2_F));
	const Quatf south(Eulerf(0.f, 0.f, M_PI_F));
	AttitudeConstruction construction;
	vehicle_attitude_setpoint_s setpoint{};

	for (bool velocity_heading : {false, true}) {
		construction.configure(hpmr, velocity_heading, 0.f);
		construction.update(thrust, 0.f, east_velocity, south, setpoint, false);
		EXPECT_NEAR(fabsf(Eulerf(Quatf(setpoint.q_d)).psi()), M_PI_F, 1e-5f);
	}

	construction.update(thrust, 0.f, {0.f, .25f, -1.f}, Quatf{}, setpoint);
	EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), 0.f, 1e-5f);
	construction.update(thrust, 0.f, east_velocity, west, setpoint);
	EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), -M_PI_2_F, 1e-5f);
	construction.configure(hpmr, true, 0.f, false, .5f);
	construction.update(thrust, 0.f, east_velocity, west, setpoint, false);
	construction.update(thrust, 0.f, east_velocity, west, setpoint);
	EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), 0.f, 1e-5f);
	construction.update(thrust, 0.f, {0.f, .6f, 0.f}, west, setpoint);
	EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), -M_PI_2_F, 1e-5f);
	construction.update(thrust, 0.f, east_velocity, west, setpoint, false);
	construction.update(thrust, 0.f, {}, Quatf{}, setpoint);
	EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), 0.f, 1e-5f);
}

TEST(AttitudeConstructionTest, ManualPhfContinuesLastCommandedPhaseWhenLeavingVelocityMode)
{
	using ManualInput = AttitudeConstruction::ManualInput;
	const int phf = static_cast<int>(AttitudeConstruction::Method::PrescribedPhase);
	const Vector3f thrust{.12f, -.18f, -.46f};
	const Vector3f velocity{0.f, 1.f, 0.f};
	const float heading = .31f;
	const float preset = -.5f;
	const Quatf current;
	vehicle_attitude_setpoint_s setpoint{};
	AttitudeConstruction construction;
	construction.configure(phf, true, preset);
	construction.update(thrust, heading, velocity, current, setpoint);
	construction.update(thrust, heading, velocity, current, setpoint, true, ManualInput::Yawing, .5f);
	const Quatf previous(setpoint.q_d);

	construction.configure(phf, false, preset);
	construction.update(thrust, heading, velocity, current, setpoint, true, ManualInput::Centered, 0.f, true);
	const Quatf command(setpoint.q_d);
	EXPECT_NEAR((command.rotateVector(Vector3f{1.f, 0.f, 0.f})
		     - previous.rotateVector(Vector3f{1.f, 0.f, 0.f})).norm(), 0.f, 1e-6f);
	EXPECT_NEAR((command.dcm_z() - previous.dcm_z()).norm(), 0.f, 1e-6f);
	EXPECT_FLOAT_EQ(setpoint.yaw_sp_move_rate, 0.f);
}

TEST(AttitudeConstructionTest, ManualPhfTracksTiltAlignedAttitudeDuringRateControl)
{
	using ManualInput = AttitudeConstruction::ManualInput;
	const int phf = static_cast<int>(AttitudeConstruction::Method::PrescribedPhase);
	const Quatf current(Eulerf(.21f, -.28f, 3.1f));
	const Quatf advanced = current * Quatf(Eulerf(0.f, 0.f, .2f));
	vehicle_attitude_setpoint_s setpoint{};

	for (const Vector3f &thrust : {Vector3f{.15f, -.2f, -.5f}, Vector3f{0.f, 0.f, .5f}}) {
		AttitudeConstruction construction;
		construction.configure(phf, false, .5f);
		const Quatf expected = Quatf(current.dcm_z(), -thrust.normalized()) * current;

		for (int i = 0; i < 80; ++i) {
			construction.update(thrust, 0.f, {}, current, setpoint, true, ManualInput::Yawing, 5.f, true);
			EXPECT_NEAR(fabsf(expected.dot(Quatf(setpoint.q_d))), 1.f, 1e-6f);
			EXPECT_FLOAT_EQ(setpoint.hopf_phase_rate, 5.f);
			EXPECT_FLOAT_EQ(setpoint.yaw_sp_move_rate, 0.f);
		}

		construction.update(thrust, 0.f, {}, advanced, setpoint, true, ManualInput::Centered, 0.f, true);
		const Quatf stopped = Quatf(advanced.dcm_z(), -thrust.normalized()) * advanced;
		EXPECT_NEAR(fabsf(stopped.dot(Quatf(setpoint.q_d))), 1.f, 1e-6f);
		EXPECT_FLOAT_EQ(setpoint.yaw_sp_move_rate, 0.f);
		EXPECT_FLOAT_EQ(setpoint.hopf_phase_rate, 0.f);
		construction.update(thrust, 0.f, {}, current, setpoint, true, ManualInput::Centered, 0.f, true);
		EXPECT_NEAR(fabsf(stopped.dot(Quatf(setpoint.q_d))), 1.f, 1e-6f);
	}
}

TEST(AttitudeConstructionTest, IndependentPhfUsesExplicitPhaseWithoutConsumingItAsYaw)
{
	const int phf = static_cast<int>(AttitudeConstruction::Method::PrescribedPhase);
	const Vector3f thrust{0.f, 0.f, -.5f};
	const Quatf current;
	vehicle_attitude_setpoint_s setpoint{};
	AttitudeConstruction construction;
	construction.configure(phf, false, -.5f);
	construction.update(thrust, .3f, {}, current, setpoint, true, AttitudeConstruction::ManualInput::Unavailable,
			    .5f, false, .7f);
	EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), .7f, 1e-6f);
	EXPECT_FLOAT_EQ(setpoint.yaw_sp_move_rate, 0.f);
	EXPECT_FLOAT_EQ(setpoint.hopf_phase_rate, 0.f);

	construction.update(thrust, .3f, {}, current, setpoint);
	EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), -.5f, 1e-6f);
}

TEST(AttitudeConstructionTest, PhfVelocityPhaseOverridesYawAndHoldsLastAngle)
{
	const int phf = static_cast<int>(AttitudeConstruction::Method::PrescribedPhase);
	const Vector3f thrust{0.f, 0.f, -.5f};
	const Vector3f east{0.f, 1.f, 0.f};
	const float phase = -.45f;
	const float heading = .25f;
	AttitudeConstruction construction;
	vehicle_attitude_setpoint_s setpoint{};

	construction.configure(phf, true, phase, true);
	construction.update(thrust, heading, {}, Quatf{}, setpoint);
	EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), phase, 1e-6f);
	construction.update(thrust, heading, east, Quatf{}, setpoint);
	EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), M_PI_2_F, 1e-6f);

	construction.configure(phf, true, phase - .3f, false);
	construction.update(thrust, heading, {}, Quatf{}, setpoint);
	EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), M_PI_2_F, 1e-6f);
}

TEST(AttitudeConstructionTest, VelocityPlaneMethodsTransportCommandedNoseOnInvalidProjection)
{
	using Method = AttitudeConstruction::Method;
	const Vector3f thrust{0.f, 0.f, -.5f};
	const Quatf east(Eulerf(0.f, 0.f, M_PI_2_F));
	const Quatf west(Eulerf(0.f, 0.f, -M_PI_2_F));
	const Vector3f tilted_thrust{.1f, -.2f, -.48f};
	const float heading = .25f;
	vehicle_attitude_setpoint_s setpoint{};

	for (Method method : {Method::YawCompensation, Method::VelocityPlaneMinimumRotation}) {
		SCOPED_TRACE(static_cast<int>(method));
		AttitudeConstruction construction;
		construction.configure(static_cast<int>(method), false, 0.f);
		construction.update(thrust, heading, {}, east, setpoint);
		EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), heading, 1e-5f);
		construction.update(tilted_thrust, heading, {}, west, setpoint);
		EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), heading, 1e-5f);
		EXPECT_NEAR((Quatf(setpoint.q_d).dcm_z() + tilted_thrust.normalized()).norm(), 0.f, 1e-6f);
		construction.update(thrust, heading, {0.f, .02f, -1.f}, west, setpoint);
		EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), heading, 1e-5f);

		construction.update(thrust, heading, {0.f, .4f, 0.f}, west, setpoint);
		const Quatf nominal(setpoint.q_d);
		const float expected_yaw = method == Method::YawCompensation ? M_PI_2_F : -M_PI_2_F;
		EXPECT_NEAR(Eulerf(nominal).psi(), expected_yaw, 1e-5f);
		construction.configure(static_cast<int>(method), true, 0.f);

		Quatf previous = nominal;
		const auto check_held_nose = [&](const Vector3f &commanded_thrust) {
			const Quatf command(setpoint.q_d);
			const Vector3f z = -commanded_thrust.normalized();
			const Quatf tilt(previous.dcm_z(), z);
			const Vector3f commanded_nose = Dcmf(command).col(0);
			EXPECT_NEAR((commanded_nose - tilt.rotateVector(Dcmf(previous).col(0))).norm(), 0.f, 1e-6f);
			EXPECT_NEAR((command.dcm_z() - z).norm(), 0.f, 1e-6f);
			previous = command;
		};

		for (const Vector3f &invalid : {Vector3f{}, Vector3f{NAN, NAN, NAN},
					       tilted_thrust * 8.f + Vector3f{.01f, 0.f, 0.f}}) {
			construction.update(tilted_thrust, -.3f, invalid, east, setpoint);
			check_held_nose(tilted_thrust);
			EXPECT_FLOAT_EQ(setpoint.thrust_body[2], -tilted_thrust.norm());
		}

		const Vector3f horizontal_thrust{0.f, -.5f, 0.f};
		construction.update(horizontal_thrust, heading, {}, east, setpoint);
		check_held_nose(horizontal_thrust);
		construction.update(thrust, heading, {}, east, setpoint);
		check_held_nose(thrust);

		construction.update(tilted_thrust, heading, {1.f, 0.f, 0.f}, Quatf{}, setpoint);
		const Quatf recovered(setpoint.q_d);
		const Vector3f recovered_axis = -tilted_thrust.normalized();
		const Vector3f expected_nose = (Vector3f{1.f, 0.f, 0.f} - recovered_axis * recovered_axis(0)).normalized();
		EXPECT_NEAR((expected_nose - Dcmf(recovered).col(0)).norm(), 0.f, 1e-6f);
		previous = recovered;
		construction.update(thrust, heading, {}, east, setpoint);
		check_held_nose(thrust);

		// A vertical commanded nose has no horizontal azimuth, but remains a valid direction.
		construction.update(horizontal_thrust, heading, {0.f, 0.f, 1.f}, Quatf{}, setpoint);
		previous = Quatf(setpoint.q_d);
		const Vector3f vertical_nose = Dcmf(previous).col(0);
		EXPECT_NEAR(vertical_nose.xy().norm(), 0.f, 1e-6f);
		construction.update(thrust, heading, {}, east, setpoint);
		check_held_nose(thrust);

		construction.reset();
		construction.update(thrust, heading, {}, east, setpoint);
		EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), heading, 1e-5f);

		construction.update(thrust, heading, {0.f, .4f, 0.f}, west, setpoint);
		construction.update(tilted_thrust, heading, {0.f, .4f, 0.f}, west, setpoint, false);
		EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), heading, 1e-5f);
		EXPECT_NEAR((Quatf(setpoint.q_d).dcm_z() + tilted_thrust.normalized()).norm(), 0.f, 1e-6f);
		construction.update(thrust, heading, {}, east, setpoint);
		EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), heading, 1e-5f);
	}
}

TEST(AttitudeConstructionTest, VelocityPlaneMinimumSpeedAppliesToProjectedReference)
{
	const int method = static_cast<int>(AttitudeConstruction::Method::VelocityPlaneMinimumRotation);
	const Vector3f thrust{0.f, 0.f, -.5f};
	const Quatf east(Eulerf(0.f, 0.f, M_PI_2_F));
	const Vector3f velocity{0.f, .4f, -1.f};
	const float heading = .25f;
	AttitudeConstruction construction;
	vehicle_attitude_setpoint_s setpoint{};

	construction.configure(method, true, 0.f, false, .5f);
	construction.update(thrust, heading, velocity, east, setpoint);
	EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), heading, 1e-5f);

	construction.configure(method, true, 0.f, false);
	construction.update(thrust, heading, velocity, east, setpoint);
	EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), M_PI_2_F, 1e-5f);

	construction.configure(method, true, 0.f, false, .5f);
	construction.update(thrust, heading, {.4f, 0.f, -1.f}, east, setpoint);
	EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), M_PI_2_F, 1e-5f);
}

TEST(AttitudeConstructionTest, VelocityPlaneConstructionSeparatesCollinearityFromMissingDirection)
{
	using Method = AttitudeConstruction::Method;
	const Vector3f down{0.f, 0.f, 1.f};
	const Vector3f tilted = Vector3f{.3f, -.4f, 1.f}.normalized();
	const Quatf current(Eulerf(.1f, -.2f, .7f));
	const float heading = -.3f;
	vehicle_attitude_setpoint_s setpoint{};

	for (Method method : {Method::YawCompensation, Method::VelocityPlaneMinimumRotation}) {
		SCOPED_TRACE(static_cast<int>(method));
		for (bool velocity_heading : {false, true}) {
			SCOPED_TRACE(velocity_heading);
			AttitudeConstruction construction;
			construction.configure(static_cast<int>(method), velocity_heading, 0.f);
			const Quatf reduced = Quatf(current.dcm_z(), tilted) * current;
			construction.update(-.5f * tilted, heading, 2.f * tilted, current, setpoint);
			EXPECT_NEAR(fabsf(reduced.dot(Quatf(setpoint.q_d))), 1.f, 1e-6f);

			// Collinearity alone does not establish a velocity history.
			construction.update(-.5f * down, heading, {}, current, setpoint);
			EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), heading, 1e-6f);

			construction.update(-.5f * down, heading, {1.f, 0.f, 0.f}, current, setpoint);
			const Quatf previous(setpoint.q_d);
			construction.update(-.5f * down, heading, {0.f, .01f, 1.f}, current, setpoint);
			EXPECT_NEAR(fabsf(previous.dot(Quatf(setpoint.q_d))), 1.f, 1e-6f);

			construction.update(-.5f * tilted, heading, -.02f * tilted, current, setpoint);
			EXPECT_NEAR(fabsf(reduced.dot(Quatf(setpoint.q_d))), 1.f, 1e-6f);
			construction.update(-.5f * down, heading, {}, current, setpoint);
			const Quatf transported = Quatf(tilted, down) * reduced;
			EXPECT_NEAR(fabsf(transported.dot(Quatf(setpoint.q_d))), 1.f, 1e-6f);

			const Vector3f current_z = current.dcm_z();
			construction.update(.5f * current_z, heading, current_z, current, setpoint);
			const Quatf flipped = current * Quatf(0.f, 1.f, 0.f, 0.f);
			EXPECT_NEAR(fabsf(flipped.dot(Quatf(setpoint.q_d))), 1.f, 1e-6f);
		}
	}
}

TEST(AttitudeConstructionTest, PilotYawOverridesVelocityDirectionUntilTranslationAfterYawDecays)
{
	using Method = AttitudeConstruction::Method;
	using ManualInput = AttitudeConstruction::ManualInput;
	const Vector3f thrust{0.f, 0.f, -.5f};
	const Vector3f tilted_thrust{.1f, -.2f, -.48f};
	const Vector3f moving{.8f, 0.f, 0.f};
	const Quatf current(Eulerf(0.f, 0.f, .5f));
	const float pilot_heading = .6f;
	vehicle_attitude_setpoint_s setpoint{};

	for (int method = static_cast<int>(Method::Oblique);
	     method <= static_cast<int>(Method::VelocityPlaneMinimumRotation); ++method) {
		SCOPED_TRACE(method);
		AttitudeConstruction construction;
		construction.configure(method, true, 0.f);
		construction.update(thrust, pilot_heading, moving, current, setpoint, true, ManualInput::Translating);
		EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), 0.f, 1e-5f);

		construction.update(tilted_thrust, .5f, moving, current, setpoint, true, ManualInput::Yawing, .7f);
		EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), .5f, 1e-5f);
		EXPECT_NEAR((Quatf(setpoint.q_d).dcm_z() + tilted_thrust.normalized()).norm(), 0.f, 1e-6f);

		// Keep manual yaw while StickYaw's filtered command remains active.
		construction.update(thrust, pilot_heading, moving, current, setpoint, true, ManualInput::Translating, .02f);
		EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), pilot_heading, 1e-5f);
		construction.update(thrust, pilot_heading, moving, current, setpoint, true, ManualInput::Translating);
		EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), 0.f, 1e-5f);

		// After a turn in place, keep the pilot's locked yaw until a valid translation.
		construction.update(thrust, pilot_heading, {}, current, setpoint, true, ManualInput::Yawing, .7f);
		construction.update(thrust, pilot_heading, moving, current, setpoint, true, ManualInput::Centered);
		EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), pilot_heading, 1e-5f);
		construction.update(thrust, pilot_heading, {}, current, setpoint, true, ManualInput::Translating);
		EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), pilot_heading, 1e-5f);
		construction.update(thrust, pilot_heading, moving, current, setpoint, true, ManualInput::Translating);
		EXPECT_NEAR(Eulerf(Quatf(setpoint.q_d)).psi(), 0.f, 1e-5f);
	}
}

TEST(AttitudeConstructionTest, MinimumRotationMethodsChoosePositiveBranchAtTie)
{
	using Method = AttitudeConstruction::Method;
	const Vector3f thrust{0.f, 0.f, -.5f};
	const Vector3f velocity{1.f, 0.f, 0.f};
	const Quatf tie(Eulerf(0.f, 0.f, M_PI_2_F));
	const Quatf nearer_negative(Eulerf(0.f, 0.f, M_PI_2_F + .2f));
	vehicle_attitude_setpoint_s setpoint{};

	for (Method method : {Method::HeadingPlaneMinimumRotation, Method::VelocityPlaneMinimumRotation}) {
		AttitudeConstruction construction;
		construction.configure(static_cast<int>(method), false, 0.f);
		construction.update(thrust, 0.f, velocity, tie, setpoint);
		EXPECT_NEAR(Dcmf(Quatf(setpoint.q_d))(0, 0), 1.f, 1e-5f);
		construction.update(thrust, 0.f, velocity, nearer_negative, setpoint);
		EXPECT_NEAR(Dcmf(Quatf(setpoint.q_d))(0, 0), -1.f, 1e-5f);

		const Vector3f body_z = -nearer_negative.dcm_z();
		const Vector3f positive_nose = method == Method::HeadingPlaneMinimumRotation
					       ? Vector3f{0.f, 1.f, 0.f}.cross(body_z) : velocity;
		construction.update(-.5f * body_z, 0.f, velocity, nearer_negative, setpoint);
		const Quatf command(setpoint.q_d);
		EXPECT_NEAR((command.dcm_z() - body_z).norm(), 0.f, 1e-6f);
		EXPECT_NEAR((positive_nose - Dcmf(command).col(0)).norm(), 0.f, 1e-6f);
		EXPECT_NEAR(nearer_negative.dot(command), 0.f, 1e-6f);
	}
}

TEST(AttitudeConstructionTest, YawCompensationHandlesPiPhaseAndSectionAntipode)
{
	const Vector3f velocity{-2.f, 0.f, 1.f};
	const Vector3f body_z_cases[] = {
		{0.f, 0.f, 1.f},
		{1e-4f, 2e-4f, -1.f},
		{0.f, 0.f, -1.f},
	};
	AttitudeConstruction construction;
	construction.configure(static_cast<int>(AttitudeConstruction::Method::YawCompensation), false, 0.f);
	vehicle_attitude_setpoint_s setpoint{};

	for (const Vector3f &direction : body_z_cases) {
		const Vector3f body_z = direction.normalized();
		const Vector3f expected_nose = (velocity - body_z * body_z.dot(velocity)).normalized();
		construction.update(-.5f * body_z, 0.f, velocity, Quatf{}, setpoint);

		const Quatf commanded(setpoint.q_d);
		EXPECT_NEAR(commanded.norm(), 1.f, 1e-6f);
		EXPECT_NEAR((commanded.dcm_z() - body_z).norm(), 0.f, 1e-6f);
		EXPECT_NEAR((Vector3f(Dcmf(commanded).col(0)) - expected_nose).norm(), 0.f, 1e-6f);
	}
}

TEST(AttitudeConstructionTest, AttitudeConstructionHandlesSingularDirections)
{
	using Method = AttitudeConstruction::Method;
	const Vector3f down{0.f, 0.f, 1.f};
	const Vector3f north{1.f, 0.f, 0.f};
	const Vector3f east{0.f, 1.f, 0.f};
	const Quatf current(Eulerf(.2f, -.3f, .8f));
	vehicle_attitude_setpoint_s setpoint{};

	for (Method method : {Method::Oblique, Method::Orthogonal, Method::SideAxis, Method::HeadingPlaneMinimumRotation}) {
		SCOPED_TRACE(static_cast<int>(method));
		for (bool velocity_heading : {false, true}) {
			SCOPED_TRACE(velocity_heading);
			AttitudeConstruction construction;
			construction.configure(static_cast<int>(method), velocity_heading, 0.f);
			construction.update(-.5f * down, 0.f, north, Quatf{}, setpoint);
			const Vector3f body_z = method == Method::Orthogonal ? north : east;
			const float heading = velocity_heading ? .5f : 0.f;
			construction.update(-.5f * body_z, heading, {}, current, setpoint);
			const Quatf expected = Quatf(current.dcm_z(), body_z) * current;
			EXPECT_NEAR(fabsf(expected.dot(Quatf(setpoint.q_d))), 1.f, 1e-6f);

			const Quatf horizontal(method == Method::Orthogonal ? Eulerf(0.f, -M_PI_2_F, 0.f)
					       : Eulerf(M_PI_2_F, 0.f, 0.f));
			const Quatf from = horizontal * Quatf(Eulerf(0.f, 0.f, .4f));
			construction.update(.5f * from.dcm_z(), heading, {}, from, setpoint);
			const Quatf flipped = from * Quatf(0.f, 1.f, 0.f, 0.f);
			EXPECT_NEAR(fabsf(flipped.dot(Quatf(setpoint.q_d))), 1.f, 1e-6f);
		}
	}
}

TEST(AttitudeConstructionTest, PhfUsesPrescribedPhaseAtTheSectionAntipode)
{
	const int phf = static_cast<int>(AttitudeConstruction::Method::PrescribedPhase);
	const Vector3f thrust{0.f, 0.f, .5f};
	const float preset = .4f;
	const float heading = -.7f;
	AttitudeConstruction construction;
	vehicle_attitude_setpoint_s setpoint{};

	for (bool follow_yaw : {false, true}) {
		construction.configure(phf, false, preset, follow_yaw);
		construction.update(thrust, heading, {}, Quatf{}, setpoint);
		const Quatf expected = Quatf(0.f, 1.f, 0.f, 0.f) * Quatf(Eulerf(0.f, 0.f, follow_yaw ? heading : preset));
		EXPECT_NEAR(fabsf(expected.dot(Quatf(setpoint.q_d))), 1.f, 1e-6f);
	}

	construction.configure(phf, true, preset);
	construction.update(-thrust, heading, {0.f, 1.f, 0.f}, Quatf{}, setpoint);
	construction.update(thrust, heading, {}, Quatf{}, setpoint);
	const Quatf inverted = Quatf(0.f, 1.f, 0.f, 0.f) * Quatf(Eulerf(0.f, 0.f, M_PI_2_F));
	EXPECT_NEAR(fabsf(inverted.dot(Quatf(setpoint.q_d))), 1.f, 1e-6f);

	construction.configure(phf, false, preset);
	construction.update(thrust, heading, {}, Quatf{}, setpoint, true,
			    AttitudeConstruction::ManualInput::Centered, 0.f, true);
	EXPECT_NEAR(fabsf(inverted.dot(Quatf(setpoint.q_d))), 1.f, 1e-6f);
}
