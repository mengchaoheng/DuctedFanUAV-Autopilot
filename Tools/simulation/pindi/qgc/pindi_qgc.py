#!/usr/bin/env python3
"""Run DF4 SIH experiments."""

import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time


def build_px4(bundle, repo, build):
    env = os.environ.copy()
    env.update({
        "CMAKE_POLICY_VERSION_MINIMUM": "3.10",
        "GIT_CONFIG_COUNT": "1",
        "GIT_CONFIG_KEY_0": f"url.{(bundle / 'third_party/Micro-CDR').as_uri()}.insteadOf",
        "GIT_CONFIG_VALUE_0": "https://github.com/eProsima/Micro-CDR.git",
    })
    subprocess.run([
        "cmake", "-S", str(repo), "-B", str(build), "-G", "Ninja",
        "-DCONFIG=px4_sitl_sih", f"-DPython3_EXECUTABLE={sys.executable}",
        "-DCMAKE_DISABLE_FIND_PACKAGE_gz-transport=ON",
    ], env=env, check=True)
    subprocess.run(["cmake", "--build", str(build), "--target", "px4", "--parallel", "4"],
                   env=env, check=True)


def start_df4(repo, build, runs):
    sys.path.insert(0, str(repo / "Tools/simulation/pindi"))
    from paper_run import TOPICS, paper_parameters, sih_parameters, start_px4, stop_process

    runs.mkdir(parents=True, exist_ok=True)
    session = Path(tempfile.mkdtemp(prefix=f"{time.strftime('%Y%m%d-%H%M%S')}-", dir=runs))
    rootfs = session / "rootfs"
    shutil.copytree(build / "etc", rootfs / "etc", symlinks=True)
    logging = rootfs / "etc/logging"
    logging.mkdir(parents=True, exist_ok=True)
    (logging / "logger_topics.txt").write_text(TOPICS)

    params = paper_parameters("PCA") | sih_parameters("exp2", original_imu=True)
    params.update({
        "COM_RC_IN_MODE": 1,
        "MIS_TAKEOFF_ALT": 2.5,
        "USER_TEST_NUM": 15,
        "SDLOG_MODE": 1,
        "SDLOG_PROFILE": 0,
        "SDLOG_DIRS_MAX": 0,
        "CA_WLS_R_W": 21.5248463,
        "CA_WLS_P_W": 21.4501720,
        "CA_WLS_Y_W": 59.3483622,
        "CA_WLS_U_W": 0.34906585,
    })
    for kc in range(1, 7):
        values = paper_parameters("PCA", kc=kc)
        rows = [f"1\t1\t{name}\t{value:.8f}\t9\n"
                for name, value in values.items() if name.startswith("CA_SV_CS")]
        (session / f"kc={kc}.params").write_text("".join(rows))

    env = {key: value for key, value in os.environ.items() if not key.startswith("PX4_PARAM_")}
    env.update({f"PX4_PARAM_{key}": str(value) for key, value in params.items()})
    env.update(PX4_SIM_MODEL="sihsim_ductedfan4", PX4_SIMULATOR="sihsim",
               PX4_SIM_SEED="42", PX4_SIM_SPEED_FACTOR="1")
    print(f"本架次目录 {session}", flush=True)
    print("打开 QGC 并连接 UDP 14550。降落后按 Ctrl+C 关闭 SIH。", flush=True)
    with (session / "px4.log").open("wb") as log:
        process = start_px4(build, rootfs, 0, env, subprocess.PIPE)
        try:
            for line in process.stdout:
                log.write(line)
                log.flush()
                sys.stdout.buffer.write(line)
                sys.stdout.flush()
            return process.wait()
        except KeyboardInterrupt:
            return 0
        finally:
            stop_process(process)


def run_exp2_batch(repo, build, output):
    if output.exists():
        raise SystemExit(f"请先将已有的 {output} 改名存档，再重新运行本批次。")
    subprocess.run([
        sys.executable, str(repo / "Tools/simulation/pindi/paper_run.py"), str(output),
        "--build", str(build), "--simulator", "sih", "--protocol", "exp2",
        "--methods", "INV", "WLS", "DIR", "PCA", "--count", "15",
        "--jobs", "4", "--speed", "8", "--first-instance", "1",
    ], check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("build", "start", "batch-exp2"))
    parser.add_argument("bundle", type=Path)
    args = parser.parse_args()
    bundle = args.bundle.resolve()
    repo = bundle / "PX4-Autopilot"
    build = Path.cwd() / "build/px4_sitl_sih"
    runs = Path.cwd() / "runs"
    if args.action == "build":
        build_px4(bundle, repo, build)
    elif args.action == "start":
        return start_df4(repo, build, runs / "qgc")
    else:
        run_exp2_batch(repo, build, runs / "qgc-exp2")
    return 0


if __name__ == "__main__":
    sys.exit(main())
