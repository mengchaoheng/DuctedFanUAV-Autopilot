/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/
#pragma once

// Translate VehicleAttitudeSetpoint v1 <--> v2
#include <px4_msgs_old/msg/vehicle_attitude_setpoint_v1.hpp>
#include <px4_msgs/msg/vehicle_attitude_setpoint.hpp>

class VehicleAttitudeSetpointV2Translation {
public:
	using MessageOlder = px4_msgs_old::msg::VehicleAttitudeSetpointV1;
	static_assert(MessageOlder::MESSAGE_VERSION == 1);

	using MessageNewer = px4_msgs::msg::VehicleAttitudeSetpoint;
	static_assert(MessageNewer::MESSAGE_VERSION == 2);

	static constexpr const char* kTopic = "fmu/in/vehicle_attitude_setpoint";

	static void fromOlder(const MessageOlder &older, MessageNewer &newer)
	{
		newer.timestamp = older.timestamp;
		newer.yaw_sp_move_rate = older.yaw_sp_move_rate;
		newer.hopf_phase_rate = 0.f;
		newer.q_d = older.q_d;
		newer.thrust_body = older.thrust_body;
	}

	static void toOlder(const MessageNewer &newer, MessageOlder &older)
	{
		older.timestamp = newer.timestamp;
		older.yaw_sp_move_rate = newer.yaw_sp_move_rate;
		older.q_d = newer.q_d;
		older.thrust_body = newer.thrust_body;
	}
};

REGISTER_TOPIC_TRANSLATION_DIRECT(VehicleAttitudeSetpointV2Translation);
