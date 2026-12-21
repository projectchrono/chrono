"""Check each VIPER trajectory against its isolated command and compare the two domain modes."""

import argparse
import csv
import filecmp
import math
from pathlib import Path
import subprocess
import sys

from benchmark_crm_batch import parse


WHEEL_FIELDS = ("sinkage_m", "fx_N", "fy_N", "fz_N", "tx_Nm", "ty_Nm", "tz_Nm")
HEADER = ["step", "world", "target_rad_s", "x_m", "y_m", "z_m"] + [
    f"{name}_{i}" for i in range(4) for name in WHEEL_FIELDS
]


def read_trace(path, count, steps, first=0):
    worlds = [[] for _ in range(count)]
    with path.open(newline="") as stream:
        rows = csv.reader(stream)
        if next(rows, None) != HEADER:
            raise ValueError(f"Unexpected trajectory columns in {path}")
        for index, row in enumerate(rows):
            step, world = divmod(index, count)
            if len(row) != len(HEADER) or int(row[0]) != step + 1 or int(row[1]) != world:
                raise ValueError(f"Unexpected trajectory row {index + 2} in {path}")
            if float(row[2]) != 1.0 + 0.05 * ((first + world) % 32):
                raise ValueError(f"Incorrect wheel command in {path}, world {world}")
            values = tuple(map(float, row[3:]))
            if not all(map(math.isfinite, values)):
                raise ValueError(f"Nonfinite state in {path}, world {world}, step {step + 1}")
            worlds[world].append(values)
    if any(len(rows) != steps for rows in worlds):
        raise ValueError(f"Incomplete trajectory in {path}")
    return worlds


def simulate(exe, directory, count, active, steps, width_mm, first=0, repeat=False):
    name = f"{'active' if active else 'full'}-{count}-{first}"
    path = directory / (name + ("-repeat" if repeat else "") + ".csv")
    command = [exe, "--worlds", str(count), "--first-profile", str(first), "--steps", str(steps),
               "--trace", path]
    if active:
        command.extend(["--active-width-mm", str(width_mm)])
    else:
        command.append("--full-domain")
    print(f"Running {path.stem}", file=sys.stderr, flush=True)
    with path.with_suffix(".log").open("w") as log:
        subprocess.run(command, cwd=exe.parent, stdout=log, stderr=subprocess.STDOUT, check=True)
    stats, states = parse(path.with_suffix(".log").read_text(), count)
    if int(stats["active_domains"]) != active or int(stats["steps"]) != steps or int(stats["warmup"]) != 0:
        raise ValueError(f"Incorrect simulation settings for {name}")
    trajectories = read_trace(path, count, steps, first)
    for w, samples in enumerate(trajectories):
        final = samples[-1]
        load = sum(final[6::7])
        if not all(math.isclose(a, b, rel_tol=1e-8, abs_tol=1e-10)
                   for a, b in zip((final[0], final[2], load), states[w][1:4])):
            raise ValueError(f"Trace disagrees with final state in {name}, world {w}")
    return path, trajectories


def differences(samples, reference):
    # Compare each wheel separately so cancellation cannot hide a load transfer error.
    if len(samples) != len(reference) or not samples:
        raise ValueError("Trajectory lengths differ or are empty")
    position = sinkage = force = torque = square = baseline = 0.0
    first_error = 0
    for step, (row, other) in enumerate(zip(samples, reference), 1):
        if row != other and not first_error:
            first_error = step
        position = max(position, math.dist(row[:3], other[:3]))
        for i in range(3, len(row), 7):
            sinkage = max(sinkage, abs(row[i] - other[i]))
            force = max(force, math.dist(row[i + 1:i + 4], other[i + 1:i + 4]))
            torque = max(torque, math.dist(row[i + 4:i + 7], other[i + 4:i + 7]))
            square += (row[i + 3] - other[i + 3]) ** 2
            baseline += other[i + 3] ** 2
    return [first_error, position, sinkage, force, torque, math.sqrt(square / (4 * len(samples))),
            math.sqrt(square / baseline) if baseline else ""]


def verify(exe, directory, counts, steps, width_mm):
    directory.mkdir(parents=True, exist_ok=False)
    failed = False
    with (directory / "comparisons.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["comparison", "worlds", "world", "active_width_mm", "first_difference_step", "max_chassis_m",
                         "max_wheel_sinkage_m", "max_wheel_force_N", "max_wheel_torque_Nm",
                         "wheel_Fz_rmse_N", "wheel_Fz_relative_l2"])
        for active in (False, True):
            refs = {}
            for profile in range(min(max(counts), 32)):
                _, standalone = simulate(exe, directory, 1, active, steps, width_mm, profile)
                refs[profile] = standalone[0]
            for count in counts:
                if count == 1:
                    path = directory / f"{'active' if active else 'full'}-1-0.csv"
                    batch = [refs[0]]
                else:
                    path, batch = simulate(exe, directory, count, active, steps, width_mm)
                repeated, _ = simulate(exe, directory, count, active, steps, width_mm, repeat=True)
                if not filecmp.cmp(path, repeated, shallow=False):
                    print(f"Repeat differs from {path.name}", file=sys.stderr)
                    failed = True
                if active:
                    full = read_trace(directory / f"full-{count}-0.csv", count, steps)
                for w, samples in enumerate(batch):
                    if count > 1:
                        delta = differences(samples, refs[w % 32])
                        writer.writerow(["isolated_active" if active else "isolated_full", count, w, width_mm if active else "", *delta])
                        failed |= bool(delta[0])
                    if active:
                        writer.writerow(["active_vs_full", count, w, width_mm, *differences(samples, full[w])])
                stream.flush()
    if failed:
        raise SystemExit(f"Repeatability or exact isolation mismatch. Inspect {directory / 'comparisons.csv'}")
    print(f"Exact isolation and repeat checks passed. Domain differences are reported in {directory / 'comparisons.csv'}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("executable", type=Path)
    parser.add_argument("directory", type=Path, help="New directory for trajectories, logs and comparisons")
    parser.add_argument("--worlds", nargs="+", type=int, default=[1, 2, 8, 32])
    parser.add_argument("--steps", type=int, default=1000)
    parser.add_argument("--active-width-mm", type=int, default=640)
    args = parser.parse_args()
    if min(args.worlds) < 1 or max(args.worlds) < 2 or args.steps < 1 or args.active_width_mm < 1:
        parser.error("Provide positive steps, a positive active width and at least one multi-world case")
    verify(args.executable.resolve(), args.directory.resolve(), sorted(set(args.worlds + [1])), args.steps, args.active_width_mm)
