#!/usr/bin/env python3
"""Recompute PINDI trials on the paper's 8 s, 250 Hz grid and compare ULogs."""

import argparse
import csv
from pathlib import Path
import re

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from pyulog import ULog

from experiment2 import METHODS, START, DONE


AXES = ("Roll", "Pitch", "Yaw")
TIME = np.arange(2000) / 250
INERTIA = np.array([0.01149, 0.01153, 0.00487])
ORIGINAL_FILES = ("15_06_25", "15_18_17", "15_24_13", "15_29_27")
COLORS = ("#315d9d", "#52606d", "#8056a3", "#aa5317")
TOPICS = (
    "vehicle_command", "vehicle_rates_setpoint", "vehicle_angular_velocity",
    "vehicle_attitude", "vehicle_attitude_setpoint", "vehicle_local_position",
    "vehicle_local_position_setpoint", "allocation_value",
    "control_allocator_status", "control_allocator_diagnostics", "rate_ctrl_status",
    "vehicle_status", "allocation_feedback_filter_status",
)


def read_log(path, topics=TOPICS):
    return ULog(str(path), list(topics))


def series(log, name, keys, instance=0):
    data = log.get_dataset(name, instance).data
    return data["timestamp"].astype(float), np.column_stack([data[key] for key in keys])


def fields(name, count):
    return [f"{name}[{i}]" for i in range(count)]


def euler(quaternion):
    w, x, y, z = quaternion.T
    return np.column_stack((
        np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
        np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)),
        np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
    ))


def interpolate(time, values, grid):
    lo, hi = np.searchsorted(time, (grid[0] - 200_000, grid[-1] + 200_000))
    time, values = time[lo:hi], values[lo:hi]
    valid = np.all(np.isfinite(values), axis=1)
    if not np.any(valid) or grid[0] < time[valid][0] or grid[-1] > time[valid][-1]:
        raise ValueError("log does not cover the complete scoring window")
    return np.column_stack([np.interp(grid, time[valid], col[valid]) for col in values.T])


def starts(log, original):
    if original:
        data = log.get_dataset("vehicle_command").data
        return data["timestamp"][data["test_flag"] == 1]

    begin = [msg.timestamp for msg in log.logged_messages if START in msg.message]
    end = [msg.timestamp for msg in log.logged_messages if DONE in msg.message]
    if len(begin) != len(end) or any(abs(b - a - 8_000_000) > 40_000 for a, b in zip(begin, end)):
        raise ValueError(f"{log.file_path if hasattr(log, 'file_path') else 'ULog'}: unfinished heading waves")
    return begin


class Flight:
    def __init__(self, log, original):
        self.log = log
        self.original = original
        self.rate_sp = series(log, "vehicle_rates_setpoint", ("roll", "pitch", "yaw"))
        self.rate = series(log, "vehicle_angular_velocity", fields("xyz", 3))
        measured_at, measured_att = series(log, "vehicle_attitude", fields("q", 4))
        desired_at, desired_att = series(log, "vehicle_attitude_setpoint", fields("q_d", 4))
        self.att = (measured_at, np.unwrap(euler(measured_att), axis=0))
        self.att_sp = (desired_at, np.unwrap(euler(desired_att), axis=0))

    def errors(self, grid):
        rate = interpolate(*self.rate, grid) - interpolate(*self.rate_sp, grid)
        angle = interpolate(*self.att, grid) - interpolate(*self.att_sp, grid)
        angle = np.arctan2(np.sin(angle), np.cos(angle))
        return np.rad2deg(rate), np.rad2deg(angle)

    def sample(self, grid):
        position = series(self.log, "vehicle_local_position", ("x", "y", "z"))
        pos_sp = series(self.log, "vehicle_local_position_setpoint", ("x", "y", "z"))
        pos_error = interpolate(*position, grid) - interpolate(*pos_sp, grid)
        if self.original:
            residual = interpolate(*series(self.log, "allocation_value", fields("error", 3)), grid)
            vane = np.rad2deg(interpolate(*series(self.log, "allocation_value", fields("u", 4)), grid))
        else:
            residual_norm = interpolate(*series(self.log, "control_allocator_status", fields("unallocated_torque", 3), 1), grid)
            scale = interpolate(*series(self.log, "allocation_value", fields("torque_setpoint_scale", 3)), grid)
            residual = residual_norm / scale / INERTIA
            vane = 20 * interpolate(*series(self.log, "control_allocator_diagnostics", fields("pindi_vane_command", 4), 1), grid)
        return (*self.errors(grid), residual, vane, pos_error)


def score(log, flight, markers, method=None):
    if method is not None:
        status = log.get_dataset("control_allocator_status", 1).data
        diag = log.get_dataset("control_allocator_diagnostics", 1).data
        indi = log.get_dataset("rate_ctrl_status").data
    rows = []
    for start in markers:
        begin = float(start) + 1_000_000
        end = begin + 8_000_000
        rate, angle = flight.errors(begin + TIME * 1e6)
        row = np.sqrt(np.mean(np.hstack((rate, angle)) ** 2, axis=0))
        extra = ()
        if method is not None:
            def relevant(data):
                return (data["timestamp"] >= begin) & (data["timestamp"] < end)
            ca = relevant(status)
            if not np.any(ca) or not np.all(status["allocation_method"][ca] == METHODS[method]):
                raise ValueError(f"{method}: method mismatch in the 8 s analysis window")
            extra = (np.mean(diag["fallback"][relevant(diag)]), np.mean(indi["rate_indi_active"][relevant(indi)]))
        rows.append((*row, *extra))
    return np.array(rows)


def save(fig, path):
    fig.savefig(path, dpi=170, bbox_inches="tight")
    plt.close(fig)


def plot_trace(output, name, groups, data_index, labels, unit):
    fig, grid = plt.subplots(len(labels), 2, sharex=True, sharey="row", figsize=(10, 2.0 * len(labels) + 0.7),
                             layout="constrained")
    for col, (source, samples) in enumerate(groups.items()):
        grid[0, col].set_title(source)
        for row, label in enumerate(labels):
            for index, (method, sample) in enumerate(samples.items()):
                grid[row, col].plot(TIME, sample[data_index][:, row], color=COLORS[index], lw=.9, label=method)
            grid[row, col].grid(alpha=.24)
            if col == 0:
                grid[row, col].set_ylabel(f"{label}\n({unit})")
    grid[0, 1].legend(loc="upper right", ncol=2, fontsize=8)
    fig.supxlabel("Time within 8 s window (s)")
    save(fig, output / f"Figure_{name}.png")


def plot_xy(output, groups):
    fig, axes = plt.subplots(1, 2, figsize=(9, 4), sharex=True, sharey=True, layout="constrained")
    for ax, (source, samples) in zip(axes, groups.items()):
        ax.set(title=source, xlabel="North position error (m)", ylabel="East position error (m)",
               aspect="equal")
        for index, (method, sample) in enumerate(samples.items()):
            ax.plot(*sample[4][:, :2].T, color=COLORS[index], lw=1.1, label=method)
        ax.grid(alpha=.24)
        ax.legend(fontsize=8)
    save(fig, output / "Figure_16.png")


def plot_rms(output, old, new):
    fig, axes = plt.subplots(2, 3, figsize=(11, 6), layout="constrained")
    for i, ax in enumerate(axes.flat):
        for offset, data, color in ((-.18, old, "#8999ad"), (.18, new, "#197468")):
            result = ax.boxplot([item[:, i] for item in data.values()], positions=np.arange(4) + offset,
                                widths=.31, patch_artist=True, manage_ticks=False,
                                flierprops={"markersize": 2, "alpha": .5})
            for box in result["boxes"]:
                box.set_facecolor(color)
        ax.set_xticks(range(4), METHODS)
        ax.set_ylabel(f"{AXES[i % 3]} {'rate (deg/s)' if i < 3 else 'angle (deg)'}")
        ax.grid(axis="y", alpha=.23)
    fig.legend([plt.Line2D([], [], color=c, lw=6) for c in ("#8999ad", "#197468")],
               ["Original logs, rescored", "Current paper profile"], loc="outside upper center", ncol=2)
    save(fig, output / "Figure_17.png")


def exp2(run, archive, output, count, published):
    original, current = {}, {}
    traces = {"Original representative flight": {}, "Current median roll/pitch trial": {}}
    archive_log = read_log(archive / "12_02_42.ulg")
    old_trace = Flight(archive_log, True)
    historical_markers = starts(archive_log, True)
    for index, method in enumerate(METHODS):
        old_log = read_log(archive / f"{ORIGINAL_FILES[index]}.ulg")
        old_starts = starts(old_log, True)
        old_starts = old_starts[:100]
        if len(old_starts) != 100:
            raise ValueError(f"Original {method}: only {len(old_starts)} trial markers")
        original[method] = score(old_log, Flight(old_log, True), old_starts)
        new_path, = (run / method).glob("rootfs/log/*/*.ulg")
        new_log = read_log(new_path)
        new_starts = starts(new_log, False)
        if len(new_starts) != count:
            raise ValueError(f"{method}: expected {count} trials, found {len(new_starts)}")
        trajectory = Flight(new_log, False)
        values = score(new_log, trajectory, new_starts, method)
        current[method] = values
        roll_pitch = np.linalg.norm(values[:, :2], axis=1)
        representative = int(np.argmin(abs(roll_pitch - np.median(roll_pitch))))
        traces["Original representative flight"][method] = old_trace.sample(float(historical_markers[index]) + (1 + TIME) * 1e6)
        traces["Current median roll/pitch trial"][method] = trajectory.sample(float(new_starts[representative]) + (1 + TIME) * 1e6)
        print(method, "representative", representative + 1,
              "rate RMS median", np.median(values[:, :3], axis=0).round(3),
              "fallback", np.mean(values[:, 6]).round(4), "INDI", np.mean(values[:, 7]).round(4), flush=True)

    with (output / "rms_per_trial.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("source", "method", "trial", "p_deg_s", "q_deg_s", "r_deg_s",
                         "roll_deg", "pitch_deg", "yaw_deg", "fallback_fraction", "indi_fraction"))
        for name, collection in (("original_8s", original), ("current_8s", current)):
            for method, rows in collection.items():
                for index, row in enumerate(rows):
                    writer.writerow((name, method, index + 1, *row, *(("", "") if len(row) == 6 else ())))
        if published:
            published_data = np.loadtxt(published, delimiter=",")
            for identifier, method in enumerate(METHODS, start=1):
                for trial, row in enumerate(published_data[published_data[:, 0] == identifier, 1:], start=1):
                    writer.writerow(("published_rms_data", method, trial, *row, "", ""))

    plot_trace(output, "14a", traces, 0, AXES, "deg/s")
    plot_trace(output, "14b", traces, 1, AXES, "deg")
    plot_trace(output, "15a", traces, 2, AXES, "rad/s²")
    plot_trace(output, "15b", traces, 3, [f"Vane {i}" for i in range(1, 5)], "deg")
    plot_xy(output, traces)
    plot_rms(output, original, current)


def flight_log(directory):
    path, = directory.glob("rootfs/log/*/*.ulg")
    return read_log(path)


def model_load_time(directory):
    match = re.search(r"PINDI preset enabled.*\(world time ([\d.]+) s\)", (directory / "gazebo.log").read_text())
    if not match:
        raise ValueError(f"{directory}: Gazebo did not report the model-load time")
    return float(match[1])


def plot_exp1(run, archive, output):
    historical = Flight(read_log(archive / "01_43_51.ulg"), True)
    current = Flight(flight_log(run / "exp1"), False)
    stages = (
        ("Rate P", 32, 35.77),
        ("INDI, vane LPF bypassed", 35.77, 65.06),
        ("INDI, vane LPF on", 65.06, 91.06),
        ("INDI, zero vane feedback", 91.06, 100),
    )
    fig, axes = plt.subplots(3, 1, figsize=(10, 7), sharex=True, layout="constrained")
    with (output / "experiment1_stages.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("source", "stage", "start_s", "end_s", "p_rms_deg_s", "q_rms_deg_s", "r_rms_deg_s",
                         "roll_rms_deg", "pitch_rms_deg", "yaw_rms_deg", "max_xy_error_m"))
        for label, flight, color, origin in (("Original", historical, "#778aa2", 0),
                ("Current", current, "#11796f", model_load_time(run / "exp1"))):
            data = flight.log
            position = series(data, "vehicle_local_position", ("x", "y", "z"))
            position_sp = series(data, "vehicle_local_position_setpoint", ("x", "y", "z"))
            plot_time = np.arange(32, 100, 0.004)
            grid = (plot_time + origin) * 1e6
            rates, angles = flight.errors(grid)
            xy = interpolate(*position, grid) - interpolate(*position_sp, grid)
            radial = np.linalg.norm(xy[:, :2], axis=1)
            for axis, samples, unit in zip(axes, (rates[:, 0], angles[:, 0], radial), ("Roll rate error (deg/s)",
                                           "Roll error (deg)", "Horizontal error (m)")):
                axis.plot(plot_time, samples, label=label, color=color, linewidth=.7, alpha=.82)
                axis.set_ylabel(unit)
                axis.grid(alpha=.23)
            for stage, start, end in stages:
                mask = (plot_time >= start) & (plot_time < end)
                writer.writerow((label, stage, start, end, *np.sqrt(np.mean(rates[mask] ** 2, axis=0)),
                                 *np.sqrt(np.mean(angles[mask] ** 2, axis=0)), np.max(radial[mask])))

    for axis in axes:
        for _, start, _ in stages[1:]:
            axis.axvline(start, color="#8794a3", linestyle=":", linewidth=1)
    axes[0].legend(loc="upper right")
    axes[-1].set_xlabel("Simulation time (s)")
    save(fig, output / "Experiment_1_disturbance.png")

    cutoff_windows = ((59.5, 65), (66.5, 74), (75.5, 82.5), (84, 91))
    cutoff_flights = [("original", historical, 0, (0, 20, 8, 5)),
                      ("current_true_1hz", current, model_load_time(run / "exp1"), (0, 20, 8, 1))]
    if (run / "exp1-5hz").is_dir():
        legacy_cutoff = Flight(flight_log(run / "exp1-5hz"), False)
        cutoff_flights.append(("current_legacy_5hz", legacy_cutoff, model_load_time(run / "exp1-5hz"), (0, 20, 8, 5)))
    with (output / "experiment1_filter_cutoffs.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("source", "effective_cutoff_hz", "start_s", "end_s", "p_rms_deg_s", "q_rms_deg_s", "r_rms_deg_s"))
        for label, flight, origin, filters in cutoff_flights:
            for cutoff, (start, end) in zip(filters, cutoff_windows):
                rates, _ = flight.errors((np.arange(start, end, 0.004) + origin) * 1e6)
                writer.writerow((label, cutoff, start, end, *np.sqrt(np.mean(rates ** 2, axis=0))))

    for sweep, legacy_dir, name, parameter in (
        ("tau", "test1_2_time_const_data", "12", "USER_TIME_CONST"),
        ("kc", "test1_2_k_data", "13", "USER_OMEGA_2_F"),
    ):
        original, current = {}, {}
        for metadata in sorted((archive / legacy_dir).glob("*.mat")):
            flight = Flight(read_log(archive / f"{metadata.stem}.ulg"), True)
            value = flight.log.initial_parameters[parameter]
            for timestamp, key, changed in flight.log.changed_parameters:
                if key == parameter and timestamp < 150e6:
                    value = changed
            legacy_value = round(value, 4)
            # The MATLAB boxplot indexes the sorted files and keeps the first six groups.
            if len(original) < 6:
                rates, _ = flight.errors(150e6 + np.arange(25_000) * 4000)
                original[legacy_value] = np.linalg.norm(rates, axis=1)
        unstable, missing = [], []
        for directory in run.glob(f"{sweep}=*"):
            value = float(directory.name.split("=")[1])
            if not list(directory.glob("rootfs/log/*/*.ulg")):
                missing.append(value)
                continue
            log = flight_log(directory)
            flight = Flight(log, False)
            offset = model_load_time(directory) * 1e6
            grid = 150e6 + offset + np.arange(25_000) * 4000
            pos = series(log, "vehicle_local_position", ("x", "y", "z"))
            target = series(log, "vehicle_local_position_setpoint", ("x", "y", "z"))
            try:
                rates, _ = flight.errors(grid)
                error = interpolate(*pos, grid) - interpolate(*target, grid)
                status = log.get_dataset("vehicle_status").data
                in_window = (status["timestamp"] >= grid[0]) & (status["timestamp"] <= grid[-1])
                if not np.any(in_window) or np.any(status["arming_state"][in_window] != 2) or np.max(abs(error[:, 2])) > 1:
                    unstable.append(value)
                else:
                    current[value] = np.linalg.norm(rates, axis=1)
            except ValueError:
                unstable.append(value)

        values = sorted(original.keys() | current.keys() | set(unstable) | set(missing))
        with (output / f"experiment1_{sweep}.csv").open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("source", sweep, "count", "norm_q25_deg_s", "norm_median_deg_s", "norm_q75_deg_s"))
            for label, scores in (("original", original), ("current", current)):
                for value, samples in sorted(scores.items()):
                    writer.writerow((label, value, len(samples), *np.quantile(samples, [.25, .5, .75])))
            for value in unstable:
                writer.writerow(("current_unstable", value, 0, "", "", ""))
            for value in missing:
                writer.writerow(("current_missing_log", value, 0, "", "", ""))

        fig, ax = plt.subplots(figsize=(9, 4), layout="constrained")
        for step, scores, color in ((-.18, original, "#8999ad"), (.18, current, "#197468")):
            if scores:
                positions = np.array([values.index(value) for value in scores]) + step
                boxes = ax.boxplot(list(scores.values()), positions=positions, widths=.3,
                                   patch_artist=True, manage_ticks=False, showfliers=False)
                for box in boxes["boxes"]:
                    box.set_facecolor(color)
        for value in unstable:
            ax.text(values.index(value) + .18, .02, "lost hold", transform=ax.get_xaxis_transform(),
                    rotation=90, ha="center", color="#914d3a", fontsize=8)
        for value in missing:
            ax.text(values.index(value) + .18, .02, "no log", transform=ax.get_xaxis_transform(),
                    rotation=90, ha="center", color="#556070", fontsize=8)
        ax.set_xticks(range(len(values)), [f"{value:g}" for value in values])
        ax.set_xlabel("Actuator time constant (s)" if sweep == "tau" else "Estimated vane effectiveness")
        ax.set_ylabel("Angular-rate error norm (deg/s)")
        if sweep == "kc":
            ax.set_yscale("log")
        ax.grid(axis="y", alpha=.25)
        ax.legend([plt.Line2D([], [], color=c, lw=6) for c in ("#8999ad", "#197468")],
                  ["Original", "Current"], loc="best")
        save(fig, output / f"Figure_{name}.png")


def plot_corrected_cutoffs(directory, archive, output):
    log = read_log(archive / "07_12_00.ulg")
    values = (20, 8, 5, 1, 0.5, 0.3)
    fig, axes = plt.subplots(1, 3, figsize=(10, 3.5), layout="constrained")
    with (output / "experiment1_corrected_cutoffs.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("source", "cutoff_hz", "start_s", "end_s", "p_rms_deg_s", "q_rms_deg_s", "r_rms_deg_s"))
        for original, data, key, stop, topic, field, label in (
            (True, log, "USER_CS_CUTOFF", "USER_USE_U", "allocation_value",
             "filter_cutoff_hz", "Original corrected"),
            (False, flight_log(directory), "CA_TORQ_CUTOFF", "USER_PINDI_FB", "allocation_feedback_filter_status",
             "torque_filter_cutoff_hz", "Current"),
        ):
            changes = [(t, round(cutoff, 2)) for t, name, cutoff in data.changed_parameters if key == name]
            if tuple(cutoff for _, cutoff in changes[:len(values)]) != values:
                raise ValueError(f"{label}: unexpected corrected cutoff schedule {changes}")
            last = changes[len(values) - 1][0]
            end = next(t for t, name, _ in data.changed_parameters if name == stop and t > last)
            starts = [t for t, _ in changes[:len(values)]]
            flight = Flight(data, original)
            time, published = series(data, topic, (field,))
            scores = []
            for cutoff, begin, finish in zip(values, starts, starts[1:] + [end]):
                begin += 2_000_000
                finish -= 500_000
                in_window = (time >= begin) & (time < finish)
                if not np.any(in_window) or not np.allclose(published[in_window], cutoff):
                    raise ValueError(f"{label}: logged feedback cutoff did not stay at {cutoff:g} Hz")
                rates, _ = flight.errors(np.arange(begin, finish, 4_000))
                rms = np.sqrt(np.mean(rates ** 2, axis=0))
                scores.append(rms)
                writer.writerow((label, cutoff, begin / 1e6, finish / 1e6, *rms))
            for axis, rms in zip(axes, np.array(scores).T):
                axis.plot(range(len(values)), rms, "o-", label=label)
    for axis, name in zip(axes, AXES):
        axis.set(xticks=range(len(values)), xticklabels=[f"{value:g}" for value in values],
                 xlabel="Feedback cutoff (Hz)", ylabel=f"{name} RMS (deg/s)")
        axis.grid(alpha=.23)
    axes[0].legend(fontsize=8)
    save(fig, output / "Experiment_1_corrected_cutoffs.png")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--original", type=Path, required=True, help="PINDI data directory containing the paper ULogs")
    parser.add_argument("--published", type=Path, help="CSV exported from the paper's results/rms_data.mat")
    parser.add_argument("--count", type=int, default=100)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--exp1-run", type=Path, help="Run directory containing the Experiment 1 cases")
    parser.add_argument("--exp1-only", action="store_true", help="Generate only Experiment 1 figures")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    if not args.exp1_only:
        exp2(args.run, args.original, args.output, args.count, args.published)
    if args.exp1_run:
        plot_exp1(args.exp1_run, args.original, args.output)
        corrected = args.exp1_run / "exp1-corrected"
        if corrected.is_dir():
            plot_corrected_cutoffs(corrected, args.original, args.output)


if __name__ == "__main__":
    main()
