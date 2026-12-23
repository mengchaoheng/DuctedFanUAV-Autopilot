/****************************************************************************
 *
 *   Copyright (C) 2018 - 2019 PX4 Development Team. All rights reserved.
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

#pragma once

#include <matrix/matrix/math.hpp>
#include <uORB/topics/vehicle_attitude_setpoint.h>

namespace ControlMath
{
class AttitudeConstruction
{
public:
	enum class Method {
		Oblique = 0,
		Orthogonal = 1,
		SideAxis = 2,
		PrescribedPhase = 3,
		HeadingPlaneMinimumRotation = 4,
		YawCompensation = 5,
		VelocityPlaneMinimumRotation = 6,
	};

	enum class ManualInput { Unavailable, Centered, Translating, Yawing };

	static constexpr float DEFAULT_VELOCITY_DIRECTION_MIN_SPEED = 0.3f; // m/s

	void configure(int method, bool heading_from_velocity, float phase, bool phf_follow_yaw = false,
		       float velocity_direction_min_speed = DEFAULT_VELOCITY_DIRECTION_MIN_SPEED);
	void reset(float delta_heading = NAN);

	/** Construct q_d and collective thrust using the final NED thrust command. */
	void update(const matrix::Vector3f &thrust, float heading, const matrix::Vector3f &velocity_reference,
		    const matrix::Quatf &current_attitude, vehicle_attitude_setpoint_s &setpoint,
		    bool velocity_heading_enabled = true, ManualInput manual_input = ManualInput::Unavailable,
		    float yaw_rate = 0.f, bool manual_phase_control = false,
		    float explicit_phase = NAN);

private:
	void rememberPhfPhase(const matrix::Vector3f &body_z, const matrix::Vector3f &nose);

	Method _method{Method::Oblique};
	bool _pilot_yaw_override{false};
	bool _heading_from_velocity{false};
	bool _phf_follow_yaw{false};
	float _phase{0.f};
	float _manual_phase{NAN};
	bool _manual_phase_yawing{false};
	float _last_phf_phase{NAN};
	float _velocity_direction_min_speed{DEFAULT_VELOCITY_DIRECTION_MIN_SPEED};
	float _last_velocity_heading{NAN};
	matrix::Vector3f _last_velocity_plane_z{};
	matrix::Vector3f _last_velocity_plane_nose{};
};
}
