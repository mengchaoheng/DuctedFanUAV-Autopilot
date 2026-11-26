#!/usr/bin/env python3
"""Fly the PINDI DF4 SITL sweep, or analyze its ULog."""

import argparse
import csv
import math
from pathlib import Path
import re
import struct
import sys
import time


METHODS = {"INV": 3, "WLS": 7, "DIR": 4, "PCA": 6}
START = "PINDI yaw square started"
DONE = "PINDI yaw square done"
# Keep position and yaw. Ignore velocity, acceleration and yaw rate.
POSITION_AND_YAW_MASK = 0x9F8
DF4_AIRFRAMES = {"classic": 22002, "sih": 22018}


def disturbance_origin(directory):
    for name, pattern in (
        ("gazebo.log", r"PINDI preset enabled.*\(world time ([\d.]+) s\)"),
        ("px4.log", r"PINDI disturbance clock starts at ([\d.]+) s"),
    ):
        path = directory / name
        if path.is_file() and (match := re.search(pattern, path.read_text())):
            return float(match[1])
    raise ValueError(f"{directory}: simulator did not report the PINDI disturbance clock")


class Experiment:
    def __init__(self, port=14540, simulator="classic"):
        from pymavlink import mavutil

        self.link = mavutil.mavlink_connection(f"udpin:127.0.0.1:{port}", source_system=245)
        self.mav = mavutil.mavlink
        self.airframe = DF4_AIRFRAMES[simulator]
        self.system = 0
        self.position = None
        self.heartbeat = None
        self.target = None
        self.center_sticks = False
        self.params = {}
        self.last_heartbeat = 0
        self.last_setpoint = 0
        self.last_sticks = 0
        self.last_command = 0

    def tick(self):
        now = time.monotonic()
        if now - self.last_heartbeat >= 1:
            self.link.mav.heartbeat_send(
                self.mav.MAV_TYPE_GCS, self.mav.MAV_AUTOPILOT_INVALID, 0, 0, 0,
            )
            self.last_heartbeat = now
        if self.target is not None and now - self.last_setpoint >= 0.05:
            self.link.mav.set_position_target_local_ned_send(
                0, self.system, 1, self.mav.MAV_FRAME_LOCAL_NED,
                POSITION_AND_YAW_MASK, *self.target[:3], 0, 0, 0, 0, 0, 0, self.target[3], 0,
            )
            self.last_setpoint = now
        if self.center_sticks and self.system and now - self.last_sticks >= 0.025:
            self.link.mav.manual_control_send(self.system, 0, 0, 500, 0, 0)
            self.last_sticks = now
        msg = self.link.recv_match(blocking=True, timeout=0.04)
        if msg is None or msg.get_srcComponent() != 1:
            return
        kind = msg.get_type()
        if kind == "HEARTBEAT" and msg.autopilot == self.mav.MAV_AUTOPILOT_PX4:
            self.system = msg.get_srcSystem()
            self.heartbeat = msg
        if msg.get_srcSystem() != self.system:
            return
        if kind == "LOCAL_POSITION_NED" and all(math.isfinite(v) for v in (msg.x, msg.y, msg.z)):
            self.position = msg
        if kind == "PARAM_VALUE":
            if msg.param_type == self.mav.MAV_PARAM_TYPE_INT32:
                self.params[msg.param_id] = struct.unpack("<i", struct.pack("<f", msg.param_value))[0]
            else:
                self.params[msg.param_id] = msg.param_value

    def until(self, condition, description, timeout=35):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.tick()
            if condition():
                return
        raise RuntimeError(f"Timed out waiting for {description}")

    def wait(self, seconds):
        start = self.position.time_boot_ms
        self.until(lambda: self.position.time_boot_ms - start >= seconds * 1000,
                   f"{seconds:g} simulation seconds", timeout=max(30, seconds * 6))

    def hold_until(self, seconds, timeout=90):
        self.until(lambda: self.position.time_boot_ms >= seconds * 1000,
                   f"simulation clock {seconds:g} s", timeout)

    def command(self, name, *args):
        self.link.mav.command_long_send(self.system, 1, name, 0, *args, *([0] * (7 - len(args))))

    def request(self, command, *args):
        if time.monotonic() - self.last_command > 1:
            self.command(command, *args)
            self.last_command = time.monotonic()

    def armed(self):
        return bool(self.heartbeat.base_mode & self.mav.MAV_MODE_FLAG_SAFETY_ARMED)

    def mode(self, main, sub=0):
        def selected():
            if (self.heartbeat.custom_mode >> 16) == (main | sub << 8):
                return True
            self.request(self.mav.MAV_CMD_DO_SET_MODE, self.mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, main, sub)
            return False

        self.until(selected, f"PX4 mode {main}/{sub}")

    def param(self, name, value=None):
        self.params.pop(name, None)
        last_send = 0

        def acknowledged():
            nonlocal last_send
            if name in self.params and (value is None or math.isclose(self.params[name], value, abs_tol=1e-5)):
                return True
            if time.monotonic() - last_send > 0.7:
                if value is None:
                    self.link.mav.param_request_read_send(self.system, 1, name.encode(), -1)
                else:
                    kind = self.mav.MAV_PARAM_TYPE_REAL32
                    payload = value
                    if isinstance(value, int):
                        kind = self.mav.MAV_PARAM_TYPE_INT32
                        payload = struct.unpack("<f", struct.pack("<i", value))[0]
                    self.link.mav.param_set_send(self.system, 1, name.encode(), payload, kind)
                last_send = time.monotonic()
            return False

        self.until(acknowledged, name, timeout=12)
        return self.params[name]

    def prepare(self, parameters):
        self.until(lambda: self.system != 0, "local SITL heartbeat", timeout=90)
        if self.param("SYS_AUTOSTART") != self.airframe or self.armed():
            raise RuntimeError(f"Start with a disarmed DF4 SITL (SYS_AUTOSTART={self.airframe})")
        self.command(self.mav.MAV_CMD_SET_MESSAGE_INTERVAL, self.mav.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 50_000)
        self.until(lambda: self.position is not None, "local position")
        for name, value in parameters.items():
            self.param(name, value)

    def arm(self):
        def armed():
            if self.armed():
                return True
            self.request(self.mav.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            return False

        self.until(armed, "arming")

    def takeoff(self, parameters):
        self.prepare(parameters)
        x, y, ground = self.position.x, self.position.y, self.position.z
        self.target = (x, y, ground, 0)
        self.wait(2)
        self.mode(6)  # PX4 Offboard

        self.arm()
        self.target = (x, y, ground - 2.5, 0)
        self.until(lambda: abs(self.position.z - self.target[2]) < 0.25, "2.5 m takeoff")
        self.wait(5)

    def takeoff_to_hold(self, parameters):
        self.prepare(parameters | {"COM_RC_IN_MODE": 1})
        self.center_sticks = True
        self.mode(4, 2)  # PX4 Auto Takeoff, retaining the heading at liftoff.
        self.arm()
        # Navigator enters Auto Hold on reaching the takeoff target.
        self.until(lambda: (self.heartbeat.custom_mode >> 16) == (4 | 3 << 8), "Auto Hold after takeoff")

    def wait_for_hover(self):
        settled_since = None

        def settled():
            nonlocal settled_since
            position = self.position
            if not (math.hypot(position.vx, position.vy) <= 0.22 and abs(position.vz) <= 0.20):
                settled_since = None
                return False
            if settled_since is None:
                settled_since = position.time_boot_ms
            return position.time_boot_ms - settled_since >= 1500

        self.until(settled, "steady hover")

    def land(self):
        self.param("USER_ADD_REF", 0)
        self.param("USER_ADD_DIST", 0)
        self.mode(4, 6)  # PX4 Auto Land
        self.target = None
        self.until(lambda: not self.armed(), "landing and disarming", timeout=60)

    def fly(self, methods):
        self.takeoff(experiment_parameters(methods[0]))
        try:
            self.param("USER_ADD_DIST", 1)
            self.wait(6)
            for name in methods:
                self.param("CA_METHOD", METHODS[name])
                self.wait(4)
                print(f"{name}: triggering heading wave", flush=True)
                self.param("USER_ADD_REF", 1)
                self.wait(10)
                self.param("USER_ADD_REF", 0)
                self.wait(2)
        finally:
            self.land()


def experiment_parameters(method):
    return {
        "COM_RC_IN_MODE": 4, "USER_ADD_REF": 0, "USER_TEST_NUM": 1,
        "USER_ADD_DIST": 0, "USER_DIST_MAG": math.radians(8),
        "MPC_EN": 0, "MPC_INDI_ACC_EN": 0, "MC_INDI_RATE_EN": 1, "MC_YAW_WEIGHT": 1.0,
        "USER_PINDI_H1": 1,
        "IMU_DGYRO_CUTOFF": 10.0, "CA_TORQ_CUTOFF": 10.0, "CA_METHOD": METHODS[method],
    }


def analyze(path, methods):
    import numpy as np
    from pyulog import ULog

    log = ULog(str(path))
    marks = [item.timestamp for item in log.logged_messages if START in item.message]
    ends = [item for item in log.logged_messages if DONE in item.message]
    if len(marks) != len(methods) or len(ends) != len(methods):
        raise ValueError(f"Expected {len(methods)} complete waves, found {len(marks)} starts and {len(ends)} ends")
    pos = log.get_dataset("vehicle_local_position").data
    ref = log.get_dataset("vehicle_local_position_setpoint").data
    status = log.get_dataset("control_allocator_status", 1).data
    diagnostics = log.get_dataset("control_allocator_diagnostics", 1).data
    indi = log.get_dataset("rate_ctrl_status").data
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(("method", "yaw_rms_deg", "xy_max_m", "allocation_rms_norm",
                     "vane_bound_pct", "fallback_pct", "indi_pct"))

    def window(data, start, end):
        return (data["timestamp"] >= start) & (data["timestamp"] < end)

    for method, start in zip(methods, marks):
        begin, end = start + 2_000_000, start + 6_000_000
        path_window = window(pos, begin, end)
        ref_window = window(ref, begin, end)
        ca_window = window(status, begin, end)
        diagnostic_window = window(diagnostics, begin, end)
        indi_window = window(indi, begin, end)
        if not all(np.any(mask) for mask in (path_window, ref_window, ca_window, diagnostic_window, indi_window)):
            raise ValueError(f"{method}: incomplete logged topics")
        if not np.all(status["allocation_method"][ca_window] == METHODS[method]):
            raise ValueError(f"{method}: allocator method did not match the requested comparison")

        def plateau(from_us, to_us):
            samples = ref["yaw"][window(ref, start + from_us, start + to_us)]
            if not len(samples) or not np.all(np.isfinite(samples)):
                raise ValueError(f"{method}: missing heading plateau")
            return np.angle(np.mean(np.exp(1j * samples)))

        baseline = plateau(200_000, 1_800_000)
        for expected_deg, from_us in ((45, 2_000_000), (-45, 4_000_000)):
            offset_deg = np.degrees(np.angle(np.exp(1j * (plateau(from_us + 200_000, from_us + 1_800_000) - baseline))))
            if not np.isclose(offset_deg, expected_deg, atol=0.2):
                raise ValueError(f"{method}: expected {expected_deg:+}° yaw reference, logged {offset_deg:+.2f}°")

        yaw = np.interp(ref["timestamp"][ref_window], pos["timestamp"], np.unwrap(pos["heading"]))
        offset = yaw - ref["yaw"][ref_window]
        error = np.arctan2(np.sin(offset), np.cos(offset))
        # Use the position controller's hold target over the same scored period.
        xy_drift = np.hypot(*(pos[axis][path_window] - np.interp(
            pos["timestamp"][path_window], ref["timestamp"], ref[axis],
        ) for axis in ("x", "y")))
        ca_magnitude_squared = sum(status[f"unallocated_torque[{axis}]"][ca_window] ** 2 for axis in range(3))
        saturation = np.stack([status[f"actuator_saturation[{idx}]"][ca_window] for idx in range(4)])
        writer.writerow((method, f"{np.degrees(np.sqrt(np.mean(error ** 2))):.2f}",
                         f"{np.max(xy_drift):.3f}", f"{np.sqrt(np.mean(ca_magnitude_squared)):.4f}",
                         f"{100 * np.mean(np.any(np.abs(saturation) == 2, axis=0)):.1f}",
                         f"{100 * np.mean(diagnostics['fallback'][diagnostic_window]):.1f}",
                         f"{100 * np.mean(indi['rate_indi_active'][indi_window]):.1f}"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ulog", type=Path, help="Analyze an existing ULog instead of running the experiment")
    parser.add_argument("--simulator", choices=DF4_AIRFRAMES, default="classic")
    parser.add_argument("--methods", nargs="+", choices=METHODS, default=list(METHODS))
    args = parser.parse_args()
    if args.ulog:
        analyze(args.ulog, args.methods)
    else:
        Experiment(simulator=args.simulator).fly(args.methods)


if __name__ == "__main__":
    main()
