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

#include "AttitudeConstruction.hpp"
#include "ControlMath.hpp"

#include <float.h>
#include <mathlib/mathlib.h>
#include <px4_platform_common/defines.h>

using namespace matrix;

namespace ControlMath
{
namespace
{
constexpr float kMinDirectionNorm = 1e-6f;
constexpr float kMinVelocityNorm = 1e-8f;
const Vector3f kWorldDown{0.f, 0.f, 1.f};

Vector3f projectOntoPlane(const Vector3f &direction, const Vector3f &normal)
{
	return direction - normal * normal.dot(direction);
}

Vector3f minimumTiltNose(const Vector3f &from_z, const Vector3f &to_z, const Vector3f &from_x)
{
	const Vector3f axis = from_z.cross(to_z);
	const float axis_squared = axis.norm_squared();
	const float cosine = from_z.dot(to_z);

	if (axis_squared < kMinDirectionNorm * kMinDirectionNorm) {
		// At an antipode take the starting nose as the half-turn axis.
		return projectOntoPlane(from_x, to_z);
	}

	const float scalar = cosine >= 0.f ? 1.f + cosine : axis_squared / (1.f - cosine);
	Quatf swing(scalar, axis(0), axis(1), axis(2));
	swing.normalize();
	return swing.rotateVector(from_x);
}

bool phfSectionDefined(const Vector3f &body_z)
{
	return body_z(2) >= 0.f || body_z.xy().norm_squared() > kMinDirectionNorm * kMinDirectionNorm;
}

float phfPhase(const Vector3f &body_z, const Vector3f &nose)
{
	if (!phfSectionDefined(body_z)) {
		// Invert the Rx(pi) section used at the opposite pole.
		return atan2f(-nose(1), nose(0));
	}

	const Vector3f section_nose = minimumTiltNose(body_z, kWorldDown, nose);
	return atan2f(section_nose(1), section_nose(0));
}

Vector3f nearestNose(const Vector3f &positive_nose, const Vector3f &body_z, const Dcmf &current)
{
	// The two candidates share body z. The larger tr(R^T R_c) gives the
	// smaller rotation angle. Use the positive branch within the tie tolerance.
	const Vector3f positive_side = body_z.cross(positive_nose);
	const float score = positive_nose.dot(current.col(0)) + positive_side.dot(current.col(1));
	return score < -kMinDirectionNorm * positive_nose.norm() ? -positive_nose : positive_nose;
}
}

void AttitudeConstruction::configure(int method, bool heading_from_velocity, float phase, bool phf_follow_yaw,
				     float velocity_direction_min_speed)
{
	const Method selected = method >= static_cast<int>(Method::Oblique)
				&& method <= static_cast<int>(Method::VelocityPlaneMinimumRotation)
				? static_cast<Method>(method) : Method::Oblique;
	const float prescribed_phase = PX4_ISFINITE(phase) ? phase : 0.f;
	// YCM and VPMR keep using the 3D velocity in either heading-source mode.
	heading_from_velocity = heading_from_velocity && selected != Method::YawCompensation
				&& selected != Method::VelocityPlaneMinimumRotation;
	const bool follow_yaw = selected == Method::PrescribedPhase && !heading_from_velocity && phf_follow_yaw;
	const bool fixed_phase_active = selected == Method::PrescribedPhase && !heading_from_velocity && !follow_yaw;

	if (_method != selected || _heading_from_velocity != heading_from_velocity || _phf_follow_yaw != follow_yaw
	    || (fixed_phase_active && fabsf(_phase - prescribed_phase) > FLT_EPSILON)) {
		const float handover_phase = fixed_phase_active && _method == Method::PrescribedPhase && _heading_from_velocity
					     ? _last_phf_phase : NAN;
		reset();
		_manual_phase = handover_phase;
	}

	_method = selected;
	_heading_from_velocity = heading_from_velocity;
	_phf_follow_yaw = follow_yaw;
	_phase = prescribed_phase;
	_velocity_direction_min_speed = PX4_ISFINITE(velocity_direction_min_speed) ? math::max(0.f, velocity_direction_min_speed)
					: DEFAULT_VELOCITY_DIRECTION_MIN_SPEED;
}

void AttitudeConstruction::reset(float delta_heading)
{
	_pilot_yaw_override = false;
	_last_velocity_heading = NAN;
	_last_velocity_plane_z.zero();
	_last_velocity_plane_nose.zero();
	_last_phf_phase = NAN;
	_manual_phase_yawing = false;
	_manual_phase = PX4_ISFINITE(delta_heading) && PX4_ISFINITE(_manual_phase)
			? wrap_pi(_manual_phase + delta_heading) : NAN;
}

void AttitudeConstruction::rememberPhfPhase(const Vector3f &body_z, const Vector3f &nose)
{
	if (_method == Method::PrescribedPhase && _heading_from_velocity) {
		_last_phf_phase = phfPhase(body_z, nose);
	}
}

void AttitudeConstruction::update(const Vector3f &thrust, float heading, const Vector3f &velocity_reference,
				  const Quatf &current_attitude, vehicle_attitude_setpoint_s &setpoint,
				  bool velocity_heading_enabled, ManualInput manual_input, float yaw_rate,
				  bool manual_phase_control, float explicit_phase)
{
	const bool independent_phase = _method == Method::PrescribedPhase && !_heading_from_velocity && !_phf_follow_yaw;
	// Use the same filtered rate criterion as StickYaw's yaw lock.
	const bool yaw_rate_active = PX4_ISFINITE(yaw_rate) && fabsf(yaw_rate) > FLT_EPSILON;
	// A PHF phase-rate command is distinct from a world-z yaw-rate command.
	setpoint.yaw_sp_move_rate = independent_phase ? 0.f : yaw_rate;
	setpoint.hopf_phase_rate = 0.f;

	const float thrust_squared = thrust.norm_squared();

	if (_method == Method::Oblique && !_heading_from_velocity) {
		const bool horizontal_thrust = PX4_ISFINITE(thrust_squared) && thrust_squared >= FLT_EPSILON
					       && thrust(2) * thrust(2) <= kMinDirectionNorm * kMinDirectionNorm * thrust_squared;

		if (!horizontal_thrust) {
			thrustToAttitude(thrust, heading, setpoint);
			return;
		}
	}

	const float attitude_squared = current_attitude.norm_squared();
	const Quatf current = PX4_ISFINITE(attitude_squared) && attitude_squared >= FLT_EPSILON
			      ? Quatf(current_attitude.normalized()) : Quatf{};
	const Dcmf rotation(current);
	const float thrust_magnitude = sqrtf(thrust_squared);

	if (!velocity_heading_enabled) {
		_pilot_yaw_override = false;
		_last_velocity_heading = NAN;
		_last_velocity_plane_z.zero();
		_last_phf_phase = NAN;
	}

	const bool use_manual_phase = independent_phase && manual_phase_control && velocity_heading_enabled;

	if (!use_manual_phase) {
		_manual_phase = NAN;
		_manual_phase_yawing = false;
	}

	if (!PX4_ISFINITE(thrust_magnitude) || thrust_magnitude < 1e-9f) {
		current.copyTo(setpoint.q_d);
		setpoint.thrust_body[2] = 0.f;
		return;
	}

	setpoint.thrust_body[2] = -thrust_magnitude;
	const Vector3f body_z = -thrust / thrust_magnitude;
	const bool velocity_plane = _method == Method::YawCompensation || _method == Method::VelocityPlaneMinimumRotation;
	Vector3f projection;
	bool projection_valid = false;
	bool velocity_collinear = false;
	bool horizontal_heading_valid = false;

	if (velocity_plane && velocity_heading_enabled) {
		const float speed = velocity_reference.norm();

		if (PX4_ISFINITE(speed) && speed >= kMinVelocityNorm) {
			const Vector3f cross_velocity = body_z.cross(velocity_reference);
			const float projected_speed = cross_velocity.norm();
			// Collinearity of a defined direction is a construction degeneracy.
			velocity_collinear = projected_speed < 4.f * FLT_EPSILON * speed;
			projection_valid = !velocity_collinear
					   && projected_speed >= math::max(_velocity_direction_min_speed, kMinVelocityNorm);

			if (projection_valid) {
				projection = cross_velocity.cross(body_z);
			}
		}
	}

	if (_heading_from_velocity && velocity_heading_enabled) {
		const float horizontal_speed_squared = velocity_reference.xy().norm_squared();
		const float min_speed = math::max(_velocity_direction_min_speed, 1e-5f);
		horizontal_heading_valid = PX4_ISFINITE(horizontal_speed_squared)
					   && horizontal_speed_squared >= min_speed * min_speed;
	}

	const bool velocity_direction_valid = projection_valid || horizontal_heading_valid;

	if (manual_input == ManualInput::Unavailable) {
		_pilot_yaw_override = false;

	} else if (velocity_heading_enabled && manual_input == ManualInput::Yawing
		   && (velocity_plane || _heading_from_velocity)) {
		_pilot_yaw_override = true;
		_last_velocity_heading = NAN;
		_last_velocity_plane_z.zero();
	}

	if (_pilot_yaw_override) {
		// In hover keep the pilot's yaw. Resume when PX4 has locked yaw and the pilot commands a valid translation.
		if (manual_input == ManualInput::Translating && !yaw_rate_active && velocity_direction_valid) {
			_pilot_yaw_override = false;

		} else {
			thrustToAttitude(thrust, heading, setpoint);
			rememberPhfPhase(body_z, Dcmf(Quatf(setpoint.q_d)).col(0));
			return;
		}
	}

	const bool velocity_plane_fallback = velocity_plane && !projection_valid && !velocity_collinear;
	const bool have_velocity_plane_history = _last_velocity_plane_z.norm_squared() > 0.f;
	const bool hold_velocity_plane_nose = velocity_plane_fallback && have_velocity_plane_history;
	float phase_or_heading = (_method == Method::PrescribedPhase && !_phf_follow_yaw) ? _phase : heading;

	if (use_manual_phase) {
		if (!PX4_ISFINITE(_manual_phase)) {
			_manual_phase = _phase;
		}

		const bool turning = manual_input != ManualInput::Unavailable && yaw_rate_active;

		if (turning) {
			setpoint.hopf_phase_rate = yaw_rate;
		}

		if (turning || _manual_phase_yawing) {
			// During a turn and on the first stopped sample, follow measured attitude with only commanded tilt.
			const Vector3f aligned_nose = minimumTiltNose(current.dcm_z(), body_z, rotation.col(0));
			_manual_phase = phfPhase(body_z, aligned_nose);
		}

		_manual_phase_yawing = turning;
		phase_or_heading = _manual_phase;

	} else if (independent_phase && PX4_ISFINITE(explicit_phase)) {
		phase_or_heading = wrap_pi(explicit_phase);
	}

	if (_heading_from_velocity && velocity_heading_enabled) {
		// Hold the last resolved direction while horizontal speed is too low.
		if (horizontal_heading_valid) {
			_last_velocity_heading = atan2f(velocity_reference(1), velocity_reference(0));
		}

		if (PX4_ISFINITE(_last_velocity_heading)) {
			phase_or_heading = _last_velocity_heading;
		}
	}

	const float angle = PX4_ISFINITE(phase_or_heading) ? phase_or_heading : 0.f;
	const Vector3f heading_x{cosf(angle), sinf(angle), 0.f};
	const Vector3f heading_y = kWorldDown.cross(heading_x);
	Vector3f nose;

	// Initialize the velocity fallback with PX4 yaw until a valid projection has been used.
	switch (velocity_plane_fallback && !hold_velocity_plane_nose ? Method::Oblique : _method) {
	case Method::Orthogonal:
		nose = projectOntoPlane(heading_x, body_z);
		break;

	case Method::Oblique:
		if (fabsf(body_z(2)) > kMinDirectionNorm) {
			nose = heading_y.cross(body_z) * (body_z(2) < 0.f ? -1.f : 1.f);

		} else if (velocity_plane_fallback) {
			// A horizontal thrust axis can make the requested yaw infeasible.
			nose = minimumTiltNose(kWorldDown, body_z, heading_x);
		}

		break;

	case Method::SideAxis:
		nose = heading_y.cross(body_z);
		break;

	case Method::HeadingPlaneMinimumRotation:
		nose = nearestNose(heading_y.cross(body_z), body_z, rotation);
		break;

	case Method::PrescribedPhase:
		if (phfSectionDefined(body_z)) {
			nose = minimumTiltNose(kWorldDown, body_z, heading_x);

		} else {
			// First column of Rx(pi) Rz(phase).
			nose = Vector3f{heading_x(0), -heading_x(1), 0.f};
		}

		break;

	case Method::YawCompensation:
	case Method::VelocityPlaneMinimumRotation:
		if (hold_velocity_plane_nose) {
			nose = minimumTiltNose(_last_velocity_plane_z, body_z, _last_velocity_plane_nose);

		} else if (projection_valid) {
			nose = projection.normalized();

			if (_method == Method::VelocityPlaneMinimumRotation) {
				nose = nearestNose(nose, body_z, rotation);
			}
		}

		break;
	}

	Vector3f body_y = body_z.cross(nose);

	if (body_y.norm_squared() < kMinDirectionNorm * kMinDirectionNorm) {
		// Complete the commanded third axis with the closest attitude to the estimate.
		body_y = body_z.cross(minimumTiltNose(current.dcm_z(), body_z, rotation.col(0)));
	}

	body_y.normalize();
	const Vector3f body_x = body_y.cross(body_z);

	Dcmf command;
	command.setCol(0, body_x);
	command.setCol(1, body_y);
	command.setCol(2, body_z);
	const Quatf attitude(command);
	attitude.copyTo(setpoint.q_d);

	if (velocity_heading_enabled) {
		rememberPhfPhase(body_z, body_x);
	}

	if (projection_valid || (velocity_plane && have_velocity_plane_history)) {
		_last_velocity_plane_z = body_z;
		_last_velocity_plane_nose = body_x;
	}
}
}
