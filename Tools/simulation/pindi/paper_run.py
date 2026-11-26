#!/usr/bin/env python3
"""Run the PINDI paper profile in isolated headless DF4 Gazebo Classic instances."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

from experiment2 import Experiment, METHODS, experiment_parameters


REPO = Path(__file__).resolve().parents[3]
CLASSIC = REPO / "Tools/simulation/gazebo-classic/sitl_gazebo-classic"
STAGED_PROTOCOLS = ("exp1", "exp1-5hz", "exp1-corrected")
TRACKING_PROTOCOLS = ("exp2", "exp2-offboard")
TRACE_PROTOCOL = "exp2-traces"
CORRECTED_STAGE_CHANGES = (
    (38.30, "USER_PINDI_FB", 1),
    (51.44, "IMU_DGYRO_CUTOFF", 20.0),
    (60.59, "IMU_DGYRO_CUTOFF", 10.0),
    (74.40, "IMU_DGYRO_CUTOFF", 8.0),
    (84.34, "CA_TORQ_CUTOFF", 20.0),
    (96.40, "CA_TORQ_CUTOFF", 8.0),
    (109.16, "CA_TORQ_CUTOFF", 5.0),
    (116.48, "CA_TORQ_CUTOFF", 1.0),
    (128.63, "CA_TORQ_CUTOFF", 0.5),
    (143.28, "CA_TORQ_CUTOFF", 0.3),
    (156.76, "USER_PINDI_FB", 2),
    (179.46, "CA_TORQ_CUTOFF", 8.0),
    (183.15, "USER_PINDI_FB", 1),
)

# A zero interval records at the publication rate.
TOPICS = """vehicle_rates_setpoint 0 0
vehicle_angular_velocity 0 0
vehicle_attitude 0 0
vehicle_attitude_setpoint 0 0
vehicle_local_position 0 0
vehicle_local_position_setpoint 0 0
vehicle_torque_setpoint 0 1
actuator_servos 0 0
allocation_value 0 0
control_allocator_status 0 1
control_allocator_diagnostics 0 1
rate_ctrl_status 0 0
allocation_feedback_filter_status 0 0
vehicle_status 0 0
parameter_update 0 0
"""


def write_model(directory, instance, protocol, original_imu):
    generated = CLASSIC / "models/ductedfan4/ductedfan4.sdf"
    if not generated.exists():
        raise FileNotFoundError("Build gazebo-classic_ductedfan4 once with DONT_RUN=1 to generate its SDF")
    model = ET.parse(generated)

    def set_value(element, name, value):
        prop = element.find(name)
        if prop is None:
            prop = ET.SubElement(element, name)
        prop.text = str(value)

    body = model.find("model/link[@name='base_link']/inertial")
    set_value(body, "mass", 1.372)
    set_value(body, "pose", "0 0 0 0 0 0")
    for plugin in list(model.findall("model/plugin")):
        if plugin.find("linear_drag") is not None or plugin.find("angular_drag") is not None:
            model.find("model").remove(plugin)
        elif plugin.find("control_joint_name") is not None and plugin.findtext("control_joint_name").startswith("cs"):
            set_value(plugin, "constant_control_lift", 3)
            x, y, _ = plugin.findtext("cp").split()
            set_value(plugin, "cp", f"{x} {y} -0.167")
        elif plugin.find("motorConstant") is not None:
            set_value(plugin, "motorConstant", "8.96e-6")
            set_value(plugin, "maxRotVelocity", 2450)
        elif plugin.get("name") == "gazebo_imu_plugin" and original_imu:
            for key, value in {
                "gyroscopeNoiseDensity": 0.004, "gyroscopeRandomWalk": 3.8785e-4,
                "gyroscopeBiasCorrelationTime": 1000, "gyroscopeTurnOnBiasSigma": 0.0087,
                "accelerometerNoiseDensity": 0.00186, "accelerometerRandomWalk": 0.006,
                "accelerometerBiasCorrelationTime": 300, "accelerometerTurnOnBiasSigma": 0.196,
            }.items():
                set_value(plugin, key, value)
        elif plugin.get("name") == "torque_disturbance" and "=" in protocol:
            set_value(plugin, "start_time", 150)
            set_value(plugin, "pindi_running_time", 100)

    bridge = model.find("model/plugin[@name='mavlink_interface']")
    set_value(bridge, "mavlink_tcp_port", 4560 + instance)
    set_value(bridge, "mavlink_udp_port", 14560 + instance)
    channels = bridge.findall("control_channels/channel")
    set_value(channels[0], "input_scaling", 2450)
    for channel in channels[1:]:
        set_value(channel, "joint_control_type", "position_kinematic")
    path = directory / "ductedfan4.sdf"
    model.write(path)
    return path


def paper_parameters(method, exp1=False, tau=0.03, kc=3, h1_scale=None):
    params = experiment_parameters(method)
    params.update({
        "USER_PINDI_TAU": tau, "USER_PINDI_FB": 0 if exp1 else 1,
        "USER_PINDI_H1": int(h1_scale is None),
        "IMU_GYRO_CUTOFF": 0.0, "MC_INDI_T_DLY": 0.0,
        "MC_ROLL_P": 6.0, "MC_PITCH_P": 6.0, "MC_YAW_P": 5.0,
        "MC_INDI_R_P": 12.0, "MC_INDI_P_P": 12.0, "MC_INDI_Y_P": 12.0,
        "CA_WLS_GAM": 1000000.0, "CA_WLS_U_W": 1.0,
        "CA_WLS_R_W": 1.0, "CA_WLS_P_W": 1.0, "CA_WLS_Y_W": 1.0,
    })
    scales = (kc * 0.167 * math.radians(20), kc * 0.069 * math.radians(20))
    for vane, axis, sign in [(0, "R", -1), (1, "P", -1), (2, "R", 1), (3, "P", 1)]:
        params[f"CA_SV_CS{vane}_TRQ_{axis}"] = sign * scales[0]
        params[f"CA_SV_CS{vane}_TRQ_Y"] = scales[1]
    if exp1:
        params.update({"IMU_DGYRO_CUTOFF": 30.0, "CA_TORQ_CUTOFF": 0.0})
    if h1_scale is not None:
        params["IMU_DGYRO_CUTOFF"] *= h1_scale
    return params


def run_tracking_traces(flight):
    # Relative to the first USER_ADD_REF trigger in the paper's 12_02_42 ULog.
    changes = (
        (11.036, "USER_ADD_REF", 0),
        (14.576, "CA_METHOD", METHODS["WLS"]),
        (18.652, "USER_ADD_REF", 1),
        (29.228, "USER_ADD_REF", 0),
        (32.104, "CA_METHOD", METHODS["DIR"]),
        (35.396, "USER_ADD_REF", 1),
        (47.672, "USER_ADD_REF", 0),
        (50.780, "CA_METHOD", METHODS["PCA"]),
        (55.072, "USER_ADD_REF", 1),
        (68.236, "USER_ADD_REF", 0),
        (71.192, "USER_ADD_DIST", 0),
    )
    flight.param("USER_ADD_REF", 1)
    start = flight.position.time_boot_ms / 1000.0
    for offset, key, value in changes:
        flight.hold_until(start + offset)
        flight.param(key, value)


def fly_protocol(flight, protocol, method, count, gazebo_log, current_wls_weights, h1_scale):
    match = protocol.split("=")
    is_sweep = len(match) == 2
    is_staged = protocol in STAGED_PROTOCOLS
    tau = float(match[1]) if match[0] == "tau" else 0.03
    kc = float(match[1]) if match[0] == "kc" else 3
    params = paper_parameters(method, exp1=is_staged, h1_scale=h1_scale)
    single_flight = protocol == TRACE_PROTOCOL
    if (method == "WLS" or single_flight) and not current_wls_weights:
        vane_range = math.radians(20)
        roll_pitch_wrench = math.sqrt(2) * 3 * 0.167 * vane_range
        yaw_wrench = 4 * 3 * 0.069 * vane_range
        # Undo the DF4 torque normalization and divide by inertia to recover
        # the paper objective in rad/s², with vane commands weighted in radians.
        params.update({"CA_WLS_R_W": roll_pitch_wrench / 0.01149,
                       "CA_WLS_P_W": roll_pitch_wrench / 0.01153,
                       "CA_WLS_Y_W": yaw_wrench / 0.00487,
                       "CA_WLS_U_W": vane_range})
    tracking = protocol in TRACKING_PROTOCOLS or single_flight
    position_tracking = tracking and protocol != "exp2-offboard"
    if tracking:
        params["USER_TEST_NUM"] = 1 if single_flight else count
    try:
        # The staged protocols set their parameters in rcS before the
        # simulation clock advances toward the external-disturbance start.
        if position_tracking:
            flight.takeoff_to_hold(params)
        else:
            flight.takeoff({} if is_staged else params)
        origin = 0
        if not tracking:
            flight.mode(4, 3)  # PX4 Auto Hold, as in the archived Experiment 1 ULogs.
            flight.target = None
            match_time = re.search(r"PINDI preset enabled.*\(world time ([\d.]+) s\)", gazebo_log.read_text())
            if not match_time:
                raise RuntimeError("missing external disturbance activation and model-load time")
            origin = float(match_time[1])

        if tracking:
            if position_tracking:
                flight.wait_for_hover()
            flight.param("USER_ADD_DIST", 1)
            flight.wait(6 if single_flight else 8)
            if position_tracking:
                flight.wait_for_hover()
                flight.mode(3)  # PX4 Position, matching the archived yaw-wave log.
                flight.wait_for_hover()
            if single_flight:
                run_tracking_traces(flight)
                return
            flight.param("USER_ADD_REF", 1)
            start_ms = flight.position.time_boot_ms
            flight.until(lambda: not flight.armed() or flight.position.time_boot_ms - start_ms > (14 * count) * 1000,
                         "all heading trials", timeout=max(60, count * 20))
            if not flight.armed():
                raise RuntimeError("SITL disarmed before finishing the repeated waves")
        elif is_sweep:
            flight.hold_until(origin + 135, timeout=180)
            for name, value in paper_parameters(method, tau=tau, kc=kc, h1_scale=h1_scale).items():
                if value != params[name]:
                    flight.param(name, value)
            flight.hold_until(origin + 254, timeout=180)
        else:
            if flight.position.time_boot_ms >= (origin + 30) * 1000:
                raise RuntimeError("DF4 did not settle before the external disturbance started")
            changes = (
                (35.77, "USER_PINDI_FB", 1),
                (42.69, "IMU_DGYRO_CUTOFF", 20.0),
                (51.85, "IMU_DGYRO_CUTOFF", 10.0),
                (58.87, "IMU_DGYRO_CUTOFF", 8.0),
                (65.06, "CA_TORQ_CUTOFF", 20.0),
                (74.11, "CA_TORQ_CUTOFF", 8.0),
                (82.60, "CA_TORQ_CUTOFF", 5.0 if protocol == "exp1-5hz" else 1.0),
                (91.06, "USER_PINDI_FB", 2),
            )
            end_time = 105
            if protocol == "exp1-corrected":
                changes = CORRECTED_STAGE_CHANGES
                end_time = 200
            for at, param, value in changes:
                flight.hold_until(origin + at)
                if param == "IMU_DGYRO_CUTOFF" and h1_scale is not None:
                    value *= h1_scale
                flight.param(param, value)
            flight.hold_until(origin + end_time)
    finally:
        if flight.heartbeat is not None and flight.armed():
            flight.land()


def run_case(directory, build, instance, protocol, method, count, speed, seed, original_imu, current_wls_weights, h1_scale):
    directory.mkdir()
    model = write_model(directory, instance, protocol, original_imu)
    rootfs = directory / "rootfs"
    logging = rootfs / "etc/logging"
    # PX4 maps its readonly init scripts under rootfs/etc. The separate logger
    # override goes below the writable SITL storage prefix.
    rootfs.mkdir()
    env = os.environ.copy()
    env.update({
        "PX4_SIM_MODEL": "gazebo-classic_ductedfan4",
        "PX4_PINDI_EXTERNAL_DIST": "0" if protocol in (*TRACKING_PROTOCOLS, TRACE_PROTOCOL) else "1",
        "PX4_SIM_SPEED_FACTOR": str(speed),
        "GAZEBO_MASTER_URI": f"http://127.0.0.1:{11460 + instance}",
        "GAZEBO_IP": "127.0.0.1", "GAZEBO_MODEL_DATABASE_URI": "",
        "GAZEBO_MODEL_PATH": str(CLASSIC / "models"),
        "GAZEBO_PLUGIN_PATH": str(build / "build_gazebo-classic"),
        "PX4_PARAM_SDLOG_PROFILE": "0",
    })
    if protocol in STAGED_PROTOCOLS:
        env.update({f"PX4_PARAM_{name}": str(value)
                    for name, value in paper_parameters(method, exp1=True, h1_scale=h1_scale).items()})
    shutil.copytree(build / "etc", rootfs / "etc", symlinks=True)
    logging.mkdir(parents=True, exist_ok=True)
    (logging / "logger_topics.txt").write_text(TOPICS)
    bin_dir = Path(os.getenv("PINDI_GAZEBO_BIN", shutil.which("gzserver") or "gzserver")).parent
    gz = str(bin_dir / "gz") if bin_dir != Path(".") else "gz"
    gzserver = str(bin_dir / "gzserver") if bin_dir != Path(".") else "gzserver"
    if sys.platform == "darwin":
        gz = "/usr/local/bin/gz" if bin_dir == Path(".") else gz
        gzserver = "/usr/local/bin/gzserver" if bin_dir == Path(".") else gzserver
    with (directory / "gazebo.log").open("w") as gzlog, (directory / "px4.log").open("w") as pxlog:
        server = subprocess.Popen([gzserver, "--verbose", "--pause", "--seed", str(seed),
                                   str(CLASSIC / "worlds/empty.world")], env=env, stdout=gzlog, stderr=gzlog)
        px4 = None
        flight = None
        try:
            for _ in range(30):
                if server.poll() is not None:
                    raise RuntimeError(f"Gazebo Classic exited during startup ({server.returncode})")
                try:
                    probe = subprocess.run([gz, "topic", "-l"], env=env, capture_output=True, timeout=5)
                except subprocess.TimeoutExpired:
                    continue
                if probe.returncode == 0 and b"/world_stats" in probe.stdout:
                    break
                time.sleep(0.5)
            else:
                raise RuntimeError("Gazebo Classic did not initialize its world")
            subprocess.run([gz, "model", f"--spawn-file={model}", "--model-name=ductedfan4",
                            "-x", "1.01", "-y", "0.98", "-z", "0.83"], env=env, check=True, timeout=20,
                           stdout=gzlog, stderr=gzlog)
            px4 = subprocess.Popen([str(build / "bin/px4"), "-d", "-i", str(instance), str(rootfs / "etc")],
                                   cwd=rootfs, env=env, stdout=pxlog, stderr=pxlog)
            for _ in range(600):
                if px4.poll() is not None:
                    raise RuntimeError(f"PX4 exited during startup ({px4.returncode})")
                startup = (directory / "px4.log").read_text()
                if "Waiting for simulator to accept connection" in startup or "Simulator connected on TCP port" in startup:
                    break
                time.sleep(0.1)
            else:
                raise RuntimeError("PX4 did not reach the simulator connection")
            subprocess.run([gz, "world", "-p", "0"], env=env, check=True, timeout=15,
                           stdout=gzlog, stderr=gzlog)
            for _ in range(450):
                if px4.poll() is not None:
                    raise RuntimeError(f"PX4 exited before logger startup ({px4.returncode})")
                if "topics from logger_topics.txt" in (directory / "px4.log").read_text():
                    break
                time.sleep(0.1)
            else:
                raise RuntimeError("PX4 logger did not start with the paper profile")
            print(f"{directory.name}: starting {protocol}", flush=True)
            flight = Experiment(14540 + instance)
            fly_protocol(flight, protocol, method, count, directory / "gazebo.log", current_wls_weights, h1_scale)
            logs = list(rootfs.glob("log/*/*.ulg"))
            if len(logs) != 1:
                raise RuntimeError(f"{directory.name}: expected one ULog, found {len(logs)}")
            print(f"{directory.name}: {logs[0]}", flush=True)
        finally:
            if flight is not None:
                flight.link.close()
            for process in (px4, server):
                if process is not None and process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="New directory for independent runs and their ULogs")
    parser.add_argument("--build", type=Path, default=REPO / "build/px4_sitl_default")
    parser.add_argument("--methods", nargs="+", choices=METHODS, default=list(METHODS))
    parser.add_argument("--protocol", nargs="+", default=["exp2"],
                        help="exp2, exp2-traces, exp2-offboard, exp1, exp1-5hz, exp1-corrected, tau=SECONDS or kc=VALUE")
    parser.add_argument("--count", type=int, default=100, choices=range(1, 101), metavar="1..100")
    parser.add_argument("--speed", type=int, default=6)
    parser.add_argument("--jobs", type=int, default=4, choices=range(1, 9))
    parser.add_argument("--first-instance", type=int, default=0)
    parser.add_argument("--seed", type=int, default=42)
    imu = parser.add_mutually_exclusive_group()
    imu.add_argument("--original-imu", dest="original_imu", action="store_true", default=True,
                     help="Use the paper's archived IMU noise (default)")
    imu.add_argument("--native-imu", dest="original_imu", action="store_false",
                     help="Use the current Classic model's default IMU noise for comparison")
    parser.add_argument("--current-wls-weights", action="store_true", help="Use current normalized PX4 WLS weights for comparison")
    parser.add_argument("--h1-scale", type=float,
                        help="Use the first-order H1 and scale the paper's cutoffs by this factor (e.g. 0.7)")
    args = parser.parse_args()
    if args.h1_scale is not None and (not math.isfinite(args.h1_scale) or args.h1_scale <= 0):
        parser.error("--h1-scale must be positive and finite")
    cases = []
    for protocol in args.protocol:
        methods = args.methods if protocol in TRACKING_PROTOCOLS else ("INV" if protocol == TRACE_PROTOCOL else "PCA",)
        cases.extend((protocol, method) for method in methods)
    if not 0 <= args.first_instance < args.first_instance + min(args.jobs, len(cases)) <= 10:
        parser.error("use PX4 instance numbers from 0 through 9")
    output = args.output.resolve()
    output.mkdir(parents=True)
    failures = []
    for offset in range(0, len(cases), args.jobs):
        with ThreadPoolExecutor() as pool:
            jobs = {}
            for index, (protocol, method) in enumerate(cases[offset:offset + args.jobs]):
                case = output / (method if protocol in TRACKING_PROTOCOLS else protocol)
                if protocol == "exp2-offboard":
                    case = output / protocol / method
                    case.parent.mkdir(exist_ok=True)
                name = case.relative_to(output).as_posix()
                jobs[name] = pool.submit(run_case, case, args.build.resolve(),
                                         args.first_instance + index, protocol, method, args.count,
                                         args.speed, args.seed, args.original_imu, args.current_wls_weights, args.h1_scale)
            for name, job in jobs.items():
                try:
                    job.result()
                except Exception as exc:
                    print(f"{name}: {exc}", file=sys.stderr, flush=True)
                    failures.append(name)
    if failures:
        raise SystemExit("Failed cases: " + ", ".join(failures))


if __name__ == "__main__":
    main()
