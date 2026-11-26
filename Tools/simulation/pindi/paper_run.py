#!/usr/bin/env python3
"""Run the PINDI paper profile in isolated headless DF4 Gazebo Classic instances."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

from experiment2 import Experiment, METHODS, experiment_parameters


REPO = Path(__file__).resolve().parents[3]
CLASSIC = REPO / "Tools/simulation/gazebo-classic/sitl_gazebo-classic"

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


def write_model(directory, instance):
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
        elif plugin.find("gyroscopeNoiseDensity") is not None:
            set_value(plugin, "gyroscopeNoiseDensity", 0.004)
            set_value(plugin, "gyroscopeRandomWalk", "3.8785e-04")
            set_value(plugin, "gyroscopeBiasCorrelationTime", 1000)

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


def paper_parameters(method, exp1=False, tau=0.03, kc=3):
    params = experiment_parameters(method)
    params.update({
        "USER_PINDI_TAU": tau, "USER_PINDI_FB": 0 if exp1 else 1,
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
    return params


def fly_protocol(flight, protocol, method, count):
    match = protocol.split("=")
    is_sweep = len(match) == 2
    tau = float(match[1]) if match[0] == "tau" else 0.03
    kc = float(match[1]) if match[0] == "kc" else 3
    params = paper_parameters(method, exp1=protocol == "exp1", tau=tau, kc=kc)
    if protocol == "exp2":
        params["USER_TEST_NUM"] = count
    flight.takeoff(params)
    try:
        if protocol == "exp2":
            flight.param("USER_ADD_DIST", 1)
            flight.wait(8)
            flight.param("USER_ADD_REF", 1)
            start_ms = flight.position.time_boot_ms
            flight.until(lambda: not flight.armed() or flight.position.time_boot_ms - start_ms > (14 * count) * 1000,
                         "all heading trials", timeout=max(60, count * 20))
            if not flight.armed():
                raise RuntimeError("SITL disarmed before finishing the repeated waves")
        elif is_sweep:
            flight.hold_until(134, timeout=180)
        else:
            for at, param, value in (
                (35.77, "USER_PINDI_FB", 1),
                (42.69, "IMU_DGYRO_CUTOFF", 20.0),
                (51.85, "IMU_DGYRO_CUTOFF", 10.0),
                (58.87, "IMU_DGYRO_CUTOFF", 8.0),
                (65.06, "CA_TORQ_CUTOFF", 20.0),
                (74.11, "CA_TORQ_CUTOFF", 8.0),
                (82.60, "CA_TORQ_CUTOFF", 1.0),
                (91.06, "USER_PINDI_FB", 2),
            ):
                flight.hold_until(at)
                flight.param(param, value)
            flight.hold_until(105)
    finally:
        if flight.armed():
            flight.land()


def run_case(directory, build, instance, protocol, method, count, speed, seed):
    directory.mkdir()
    model = write_model(directory, instance)
    rootfs = directory / "rootfs"
    logging = rootfs / "etc/logging"
    # PX4 maps its readonly init scripts under rootfs/etc. The separate logger
    # override goes below the writable SITL storage prefix.
    rootfs.mkdir()
    env = os.environ.copy()
    env.update({
        "PX4_SIM_MODEL": "gazebo-classic_ductedfan4",
        "PX4_PINDI_EXTERNAL_DIST": "0" if protocol == "exp2" else "1",
        "PX4_SIM_SPEED_FACTOR": str(speed),
        "GAZEBO_MASTER_URI": f"http://127.0.0.1:{11460 + instance}",
        "GAZEBO_IP": "127.0.0.1", "GAZEBO_MODEL_DATABASE_URI": "",
        "GAZEBO_MODEL_PATH": str(CLASSIC / "models"),
        "GAZEBO_PLUGIN_PATH": str(build / "build_gazebo-classic"),
        "PX4_PARAM_SDLOG_PROFILE": "0",
    })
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
        server = subprocess.Popen([gzserver, "--verbose", "--seed", str(seed),
                                   str(CLASSIC / "worlds/empty.world")], env=env, stdout=gzlog, stderr=gzlog)
        px4 = None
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
            print(f"{directory.name}: starting {protocol}", flush=True)
            fly_protocol(Experiment(14540 + instance), protocol, method, count)
            logs = list(rootfs.glob("log/*/*.ulg"))
            if len(logs) != 1:
                raise RuntimeError(f"{directory.name}: expected one ULog, found {len(logs)}")
            print(f"{directory.name}: {logs[0]}", flush=True)
        finally:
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
    parser.add_argument("--protocol", nargs="+", default=["exp2"], help="exp2, exp1, tau=SECONDS or kc=VALUE")
    parser.add_argument("--count", type=int, default=100, choices=range(1, 101), metavar="1..100")
    parser.add_argument("--speed", type=int, default=6)
    parser.add_argument("--jobs", type=int, default=4, choices=range(1, 9))
    parser.add_argument("--first-instance", type=int, default=0)
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()
    cases = [(protocol, method) for protocol in args.protocol
             for method in (args.methods if protocol == "exp2" else ("PCA",))]
    if not 0 <= args.first_instance < args.first_instance + min(args.jobs, len(cases)) <= 10:
        parser.error("use PX4 instance numbers from 0 through 9")
    output = args.output.resolve()
    output.mkdir(parents=True)
    for offset in range(0, len(cases), args.jobs):
        with ThreadPoolExecutor() as pool:
            jobs = [pool.submit(run_case, output / (method if protocol == "exp2" else protocol),
                                args.build.resolve(), args.first_instance + index, protocol, method,
                                args.count, args.speed, args.seed)
                    for index, (protocol, method) in enumerate(cases[offset:offset + args.jobs])]
            for job in jobs:
                job.result()


if __name__ == "__main__":
    main()
