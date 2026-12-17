"""Run the headless CRM demo in fresh processes. Write one CSV row per trial."""

import argparse
import csv
import math
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


def parse(output, count):
    rows = list(csv.reader(output.splitlines()))
    header = next(i for i, row in enumerate(rows) if row[:2] == ["batch", "worlds"])
    stats = dict(zip(rows[header][1:], rows[header + 1][1:]))
    start = next(i for i, row in enumerate(rows) if row[:2] == ["world", "target_rad_s"])
    states = {}
    for row in rows[start + 1:]:
        if row and row[0].isdigit():
            state = list(map(float, row[1:]))
            if len(state) != 5 or not all(map(math.isfinite, state)):
                raise ValueError(f"Invalid state {row}")
            states[int(row[0])] = state
    if int(stats["worlds"]) != count or set(states) != set(range(count)):
        raise ValueError("Incomplete batch output")
    if not all(math.isfinite(float(value)) for value in stats.values()) or float(stats["timed_s"]) <= 0:
        raise ValueError("Invalid timing results")
    return stats, states


def run(command, smi):
    # Keep monitor output separate from simulation output. Query only running compute
    # processes and filter by PID so other users of the device do not enter the sample.
    with tempfile.TemporaryFile(mode="w+") as samples:
        monitor = None
        if smi:
            monitor = subprocess.Popen([smi, "--query-compute-apps=pid,used_gpu_memory",
                                        "--format=csv,noheader,nounits", "--loop-ms=100"], stdout=samples)
        try:
            with subprocess.Popen(command, cwd=command[0].parent, stdout=subprocess.PIPE, text=True) as child:
                output, _ = child.communicate()
                if child.returncode:
                    raise RuntimeError(f"Demo failed with status {child.returncode}\n{output}")
        finally:
            if monitor:
                monitor.terminate()
                monitor.wait()
        samples.seek(0)
        mib = [int(row[1]) for row in csv.reader(samples, skipinitialspace=True)
               if len(row) == 2 and row[0].strip() == str(child.pid) and row[1].strip().isdigit()]
        if smi and not mib:
            print("No per-process GPU memory samples available for this trial", file=sys.stderr)
        return output, max(mib, default="")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("executable", type=Path)
    parser.add_argument("--worlds", type=int, nargs="+", default=[1, 2, 8, 32])
    parser.add_argument("--steps", type=int, default=200)
    parser.add_argument("--warmup", type=int, default=20)
    parser.add_argument("--repeat", type=int, default=3)
    parser.add_argument("--active-width-mm", type=int, default=640)
    parser.add_argument("--sample-vram", action="store_true", help="Sample process GPU memory every 100 ms with nvidia-smi")
    args = parser.parse_args()
    if min(args.worlds + [args.steps, args.repeat, args.active_width_mm]) <= 0 or args.warmup < 0:
        parser.error("Counts must be positive and warmup nonnegative")
    smi = shutil.which("nvidia-smi") if args.sample_vram else None
    if args.sample_vram and not smi:
        parser.error("nvidia-smi is required for --sample-vram")
    writer = None
    for trial in range(1, args.repeat + 1):
        for active in (True, False):
            reference = None
            for count in sorted(set(args.worlds + [1])):
                command = [args.executable.resolve(), "--worlds", str(count), "--steps", str(args.steps), "--warmup", str(args.warmup)]
                if active:
                    command.extend(["--active-width-mm", str(args.active_width_mm)])
                else:
                    command.append("--full-domain")
                output, gpu_peak = run(command, smi)
                stats, states = parse(output, count)
                if int(stats["active_domains"]) != active:
                    raise ValueError("Unexpected domain mode")
                if count == 1:
                    reference = states[0]
                state = states[0]
                stats.update(trial=trial, active_width_mm=args.active_width_mm if active else "",
                             sampled_process_MiB=gpu_peak, x0_m=state[1], z0_m=state[2], Fz0_N=state[3],
                             abs_dx0_m=abs(state[1] - reference[1]), abs_dz0_m=abs(state[2] - reference[2]),
                             abs_dFz0_N=abs(state[3] - reference[3]))
                if writer is None:
                    writer = csv.DictWriter(sys.stdout, fieldnames=list(stats))
                    writer.writeheader()
                writer.writerow(stats)
                sys.stdout.flush()


if __name__ == "__main__":
    main()
