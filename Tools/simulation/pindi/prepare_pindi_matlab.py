#!/usr/bin/env python3
"""Convert current DF4 ULogs to the input tables of the original PINDI scripts."""

import argparse
import csv
from pathlib import Path
import shutil
import sys

import numpy as np


PLOTS = ("test5_2_1_1.m", "test5_2_1_1_replay.m", "test5_2_1_2.m", "test5_2_1_3.m",
         "test5_2_2.m", "test5_2_2RMS.m")
HELPERS = ("PlotToFileColorPDF.m", "PlotToFileColorPNG.m", "interpolate_and_error.m",
           "quat_to_roll.m", "quat_to_pitch.m", "quat_to_yaw.m")
SWEEPS = (("tau", "test1_2_time_const_data", ("0.008", "0.01", "0.03", "0.05", "0.07", "0.08")),
          ("kc", "test1_2_k_data", ("1", "2", "3", "4", "5", "6")))
RMS_COUNTS = (15, 100)
T = np.arange(0, 8_000_001, 4_000, dtype=float)


def payload(time, values, columns, names):
    result = np.zeros((len(time), columns), dtype=float)
    result[:, 0] = time
    labels = ["timestamp", *(f"compat_padding_{i}" for i in range(2, columns + 1))]
    for index, (label, samples) in zip(names, values):
        labels[index] = label
        result[:, index] = samples
    return result, labels


def aligned(data, log, name, keys, columns, offset, window=None, shift=0):
    t, v = pf.series(log, name, keys)
    keep = np.all(np.isfinite(v), axis=1)
    if window:
        keep &= (t >= window[0]) & (t <= window[1])
    t, indices = np.unique(t[keep], return_index=True)
    v = v[keep][indices, :]
    data[name + "_0"] = payload(t + shift, zip(keys, v.T), columns, range(offset, offset + len(keys)))


def rate_and_attitude(log, window=None, shift=0, include_attitude=True):
    data = {}
    aligned(data, log, "vehicle_rates_setpoint", ("roll", "pitch", "yaw"), 4, 1, window, shift)
    aligned(data, log, "vehicle_angular_velocity", pf.fields("xyz", 3), 5, 2, window, shift)
    if include_attitude:
        aligned(data, log, "vehicle_attitude", pf.fields("q", 4), 6, 2, window, shift)
        aligned(data, log, "vehicle_attitude_setpoint", pf.fields("q_d", 4), 9, 5, window, shift)
    return data


def save_tables(output, stem, data):
    directory = output / "tables" / stem
    directory.mkdir(parents=True, exist_ok=True)
    for topic, (samples, columns) in data.items():
        np.savetxt(directory / f"{topic}.csv", samples, delimiter=",", fmt="%.12g", header=",".join(columns), comments="")


def raw_data_rms(output, run, count=None):
    for index, method in enumerate(pf.METHODS, 1):
        log = pf.flight_log(run / method)
        markers = np.array(pf.starts(log, False), dtype=float)
        if count is None:
            if len(markers) not in RMS_COUNTS:
                raise ValueError(f"{method}: expected 15 or 100 complete waves, found {len(markers)}")
            count = len(markers)
        if len(markers) != count:
            raise ValueError(f"{method}: expected {count} complete waves, found {len(markers)}")
        if np.any(np.diff(markers) <= 10e6) or log.last_timestamp <= markers[-1] + 10e6:
            raise ValueError(f"{method}: each wave needs a complete 10-second scoring window")
        data = rate_and_attitude(log, window=(markers[0] - 0.1e6, markers[-1] + 10.1e6))
        # Legacy test_flag 1 -> 2 in the archived scripts covers 10 s. The
        # current trigger carries a timestamp instead of those topic flags.
        starts_and_ends = np.ravel(np.column_stack((markers, markers + 10e6)))
        flags = np.tile([1, 2], count)
        data["vehicle_command_0"] = payload(starts_and_ends, (("test_flag", flags),), 16, (15,))
        data["parameter_update_0"] = payload([0, 0, markers[0] - 1, markers[-1] + 10e6 + 1], (), 1, ())
        save_tables(output, f"test2_alloc_data/{index:02}_{method}", data)


def stage_log(output, case, stem, corrected):
    log = pf.flight_log(case)
    start, stop = (30, 175) if corrected else (25, 100)
    # QGC runs enable the disturbance after takeoff. Archived automatic runs
    # already have the disturbance timer enabled when their boot log starts.
    origin = 0.0
    if log.initial_parameters.get("SYS_AUTOSTART") == 22018 and log.initial_parameters.get("SIH_DIST_EN") == 0:
        origin = pf.model_load_time(case, log) * 1e6
    window = start * 1e6 + origin, stop * 1e6 + origin
    grid = np.arange(*window, 4_000)
    plot_time = grid - origin
    data = rate_and_attitude(log, window=(window[0], window[1] + .1e6), shift=-origin)

    def sample(name, keys, instance=0):
        return pf.interpolate(*pf.series(log, name, keys, instance), grid)

    data["vehicle_angular_acceleration_0"] = payload(plot_time,
        zip(pf.fields("xyz", 3), sample("vehicle_angular_velocity", pf.fields("xyz_derivative", 3)).T), 5, range(2, 5))
    xyz = ("x", "y", "z")
    setpoint = sample("vehicle_local_position_setpoint", xyz)
    position = sample("vehicle_local_position", xyz)
    # Translations do not affect the trajectory shape. Use the hold point as
    # the coordinate origin so the original fixed axes remain meaningful.
    hold_origin = setpoint[-1, :2].copy()
    position[:, :2] -= hold_origin
    setpoint[:, :2] -= hold_origin
    data["vehicle_local_position_0"] = payload(plot_time, zip(xyz, position.T), 14, (5, 6, 7))
    data["vehicle_local_position_setpoint_0"] = payload(plot_time, zip(xyz, setpoint.T), 9, (1, 2, 3))
    scale = sample("allocation_value", pf.fields("torque_setpoint_scale", 3)) * pf.INERTIA
    trim = sample("vehicle_torque_setpoint", pf.fields("xyz_indi_feedback", 3), 1) / scale
    total = sample("vehicle_torque_setpoint", pf.fields("xyz", 3), 1) / scale
    columns = np.column_stack((total, trim, total - trim))
    controls = [*(f"control_{i}_" for i in range(3)), *(f"indi_fb_{i}_" for i in range(3)), *(f"error_fb_{i}_" for i in range(3))]
    data["actuator_controls_0_0"] = payload(plot_time, zip(controls, columns.T), 16, (2, 3, 4, 10, 11, 12, 13, 14, 15))
    vane = sample("control_allocator_diagnostics", pf.fields("pindi_vane_command", 4), 1)
    state = sample("actuator_servos", pf.fields("control", 4))
    a = np.deg2rad(20) * np.column_stack((vane, state))
    data["allocation_value_0"] = payload(plot_time, zip((*pf.fields("u", 4), *pf.fields("u_ultimate", 4)), a.T),
                                         19, range(11, 19))
    changes = [t - origin for t, key, val in log.changed_parameters if window[0] < t < window[1]
               and key in ("USER_PINDI_FB", "IMU_DGYRO_CUTOFF", "CA_TORQ_CUTOFF")]
    assert len(changes) == (11 if corrected else 8), (case, changes)
    data["parameter_update_0"] = payload([start * 1e6, *changes], (), 1, ())
    save_tables(output, stem, data)


def sweep_logs(output, run):
    for key, directory, cases in SWEEPS:
        for index, value in enumerate(cases, 1):
            case = run / f"{key}={value}"
            log = pf.flight_log(case)
            origin = pf.model_load_time(case, log) * 1e6
            data = rate_and_attitude(log, window=(149.9e6 + origin, 250.1e6 + origin), shift=-origin, include_attitude=False)
            save_tables(output, f"{directory}/{index:02}_{value}", data)


def position_tracking_rms(log, starts):
    xy = ("x", "y")
    actual = pf.series(log, "vehicle_local_position", xy)
    target = pf.series(log, "vehicle_local_position_setpoint", xy)
    rms = []
    for start in starts:
        grid = start + 1e6 + T[:-1]
        error = pf.interpolate(*actual, grid) - pf.interpolate(*target, grid)
        rms.append(np.sqrt(np.mean(np.sum(error**2, axis=1))))
    return np.asarray(rms)


def percentile_ranks(samples):
    order = np.argsort(samples, kind="stable")
    ranks = np.empty(len(samples))
    ranks[order] = (np.arange(len(samples)) + 0.5) / len(samples)
    return ranks


def tracking_tables(output, trials):
    flags = np.zeros(12, dtype=float)
    pieces = {}
    for index, (log, start, event) in enumerate(trials):
        actual = float(start) + 1e6
        shift = float(event) - start
        grid = actual + T
        window = actual - 0.2e6, actual + 8.2e6
        data = rate_and_attitude(log, window, shift)
        aligned(data, log, "vehicle_local_position", ("x", "y", "z"), 14, 5, window, shift)
        aligned(data, log, "vehicle_local_position_setpoint", ("x", "y", "z"), 9, 1, window, shift)
        s = pf.Flight(log, original=False).sample(grid)
        data["allocation_value_0"] = payload(grid + shift, zip((*pf.fields("error", 3), *pf.fields("u", 4)),
            np.column_stack((s[2], np.deg2rad(s[3]))).T), 15, (2, 3, 4, 11, 12, 13, 14))
        flags[3 * index + 2] = event
        for key, (values, headers) in data.items():
            pieces.setdefault(key, ([], headers))[0].append(values)
    data = {name: (np.vstack(parts), headers) for name, (parts, headers) in pieces.items()}
    data["parameter_update_0"] = payload(flags, (), 1, ())
    save_tables(output, "12_02_42", data)


def record_tracking_windows(output, rows):
    with (output / "representative_trials.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("method", "trial", "wave_start_us", "rate_rms_percentile", "xy_rms_percentile", "xy_rms_m", "source"))
        writer.writerows(rows)


def representative_log(output, run, rms):
    points = np.loadtxt(rms, delimiter=",", ndmin=2)
    trials, selected = [], []
    for index, method in enumerate(pf.METHODS):
        rows = points[points[:, 0] == index + 1]
        assert len(rows) == 100, method
        log = pf.flight_log(run / method)
        starts = pf.starts(log, False)
        assert len(starts) == len(rows), method
        rate_rms = np.linalg.norm(rows[:, 1:3], axis=1)
        xy_rms = position_tracking_rms(log, starts)
        rate_rank = percentile_ranks(rate_rms)
        xy_rank = percentile_ranks(xy_rms)
        # Use one representative per method across Figures 14–16. A typical
        # angular response can have an atypical position error at the trigger.
        representative = np.argmin((rate_rank - .5)**2 + (xy_rank - .5)**2)
        start = starts[representative]
        trials.append((log, start, (10 + 12 * index) * 1e6))
        selected.append((method, int(representative) + 1, start, round(100 * rate_rank[representative], 1),
                         round(100 * xy_rank[representative], 1), xy_rms[representative], "repeated"))
    tracking_tables(output, trials)
    record_tracking_windows(output, selected)


def single_flight_tracking_log(output, run):
    log = pf.flight_log(run)
    starts = pf.starts(log, False)
    if len(starts) != len(pf.METHODS):
        raise ValueError(f"Expected four complete waves, found {len(starts)}")
    status = log.get_dataset("control_allocator_status", 1).data
    for method, start in zip(pf.METHODS, starts):
        window = (status["timestamp"] >= start + 1e6) & (status["timestamp"] < start + 9e6)
        if not np.any(window) or not np.all(status["allocation_method"][window] == pf.METHODS[method]):
            raise ValueError(f"{method}: allocator did not match the single-flight sequence")
    tracking_tables(output, [(log, start, start) for start in starts])
    xy_rms = position_tracking_rms(log, starts)
    record_tracking_windows(output, [(method, i, start, "", "", xy, "single-flight")
                                     for i, (method, start, xy) in enumerate(zip(pf.METHODS, starts, xy_rms), 1)])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo", type=Path)
    parser.add_argument("--project", type=Path)
    parser.add_argument("--exp1", type=Path, required=True)
    parser.add_argument("--exp2", type=Path, required=True)
    parser.add_argument("--trace-run", type=Path, help="Single-flight exp2-traces run for Figures 14–16")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--tables-only", action="store_true", help="Skip copying the original MATLAB project")
    parser.add_argument("--part", choices=("exp1", "exp1-corrected", "rms", "tracking"), required=True)
    parser.add_argument("--count", type=int, choices=RMS_COUNTS,
                        help="Expected waves per method for Figure 17 (default: detect a 15- or 100-wave batch)")
    args = parser.parse_args()
    if args.repo is not None:
        sys.path.insert(0, str(args.repo / "Tools" / "simulation" / "pindi"))
    import paper_figures as pf

    if not args.tables_only:
        if args.project is None:
            parser.error("--project is required unless using --tables-only")
        project = args.output / "legacy_project"
        for child in ("data", "results"):
            (project / child).mkdir(parents=True, exist_ok=True)
        for name in (*PLOTS, *HELPERS):
            if not (project / name).exists():
                shutil.copy2(args.project / name, project / name)
    if args.part == "rms":
        raw_data_rms(args.output, args.exp2, args.count)
    elif args.part in ("exp1", "exp1-corrected"):
        if args.part == "exp1":
            stage_log(args.output, args.exp1 / "exp1-5hz", "01_43_51", corrected=False)
        stage_log(args.output, args.exp1 / "exp1-corrected", "07_12_00", corrected=True)
        sweep_logs(args.output, args.exp1)
    elif args.trace_run is not None:
        single_flight_tracking_log(args.output, args.trace_run)
    else:
        representative_log(args.output, args.exp2, args.output / "legacy_rms.csv")
