"""Compare saved altitude policies against PID on the F450 training trajectory."""

import argparse
import csv
from collections import Counter
from itertools import count
import math
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

import torch

from training.altitude_env import AltitudeEnv
from training.altitude_policy import AltitudePolicy


def pid_trajectory(executable, mass):
    with TemporaryDirectory() as directory:
        result = subprocess.run(
            [str(executable), "--trajectory-test", "f450", "position-hold", "--mass-kg", str(mass)],
            cwd=directory, capture_output=True, text=True,
        )
        if result.returncode:
            raise RuntimeError(f"PID trajectory failed: {result.stderr.strip()}")
        (path,) = (Path(directory) / "outputs").glob("f450_position-hold_trajectory_*.csv")
        with path.open(newline="") as source:
            rows = list(csv.DictReader(source))
    times = [float(row["time_s"]) for row in rows]
    targets = [float(row["target_height_ft"]) for row in rows]
    heights = [float(row["height_ft"]) for row in rows]
    return times, targets, heights


@torch.inference_mode()
def policy_trajectory(env, checkpoint, mass, trajectory_seed):
    policy = AltitudePolicy()
    policy.load_state_dict(torch.load(checkpoint, map_location="cpu", weights_only=True))
    policy.eval()
    observation, info = env.reset(mass=mass, trajectory_seed=trajectory_seed)
    waypoints = info["targets"]
    targets = []
    hidden = None
    heights = []
    # Sample before stepping, at the same ticks as the PID recording (0 through 3599).
    done = False
    while not done:
        target = waypoints[info["target_index"]][2]
        targets.append(target)
        heights.append(target - observation[0])
        distribution, _, hidden = policy(torch.tensor([observation]), hidden)
        observation, _, done, info = env.step(distribution.mean.sigmoid().item())
    return targets, heights


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkpoints", type=Path, nargs="+")
    parser.add_argument("--mass-kg", type=float, default=1.5)
    parser.add_argument("--controller", choices=("full-throttle", "base-throttle"), default="full-throttle",
                        help="Controller used for the supplied checkpoints")
    parser.add_argument("--trajectory-seed", type=int, help="Plot policies on this random route")
    parser.add_argument("--output", type=Path,
                        help="Base filename for numbered PNGs")
    args = parser.parse_args()
    if args.output is None:
        args.output = Path("outputs/training") / args.controller / "trajectory_comparison.png"
    if not math.isfinite(args.mass_kg) or args.mass_kg <= 0:
        parser.error("--mass-kg must be positive and finite")
    for checkpoint in args.checkpoints:
        if not checkpoint.is_file():
            parser.error(f"checkpoint not found: {checkpoint}")
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        parser.exit(1, "Plotting requires matplotlib. Install it with python -m pip install matplotlib\n")

    torch.set_num_threads(1)
    executable = Path(__file__).resolve().parents[1] / "build" / "daedalia"
    curves = []
    targets = None
    if args.trajectory_seed is None:
        times, targets, pid_heights = pid_trajectory(executable, args.mass_kg)
        curves.append(("PID", pid_heights))
    stems = Counter(checkpoint.stem for checkpoint in args.checkpoints)
    with AltitudeEnv(executable=executable, controller=args.controller, stderr=subprocess.DEVNULL) as env:
        for checkpoint in args.checkpoints:
            route, heights = policy_trajectory(env, checkpoint, args.mass_kg, args.trajectory_seed)
            if targets is None:
                targets = route
                times = [tick / 60 for tick in range(len(route))]
            elif route != targets:
                raise RuntimeError("Target sequences differ between flights")
            label = checkpoint.stem
            if stems[label] > 1:
                label = f"{checkpoint.parent.name}/{label}"
            curves.append((label, heights))

    fig, altitude_ax = plt.subplots(figsize=(12, 5), layout="constrained")
    route_label = "" if args.trajectory_seed is None else f" · route seed {args.trajectory_seed}"
    fig.suptitle(f"F450 altitude tracking · {args.mass_kg:g} kg{route_label}")
    altitude_ax.step([*times, 60], [*targets, targets[-1]], where="post",
                     color="black", linestyle="--", label="Target altitude")
    for label, heights in curves:
        errors = [height - target for height, target in zip(heights, targets)]
        rmse = math.sqrt(sum(error**2 for error in errors) / len(errors))
        altitude_ax.plot(times, heights, linewidth=1.2, label=f"{label} ({rmse:.2f} ft RMSE)")
    altitude_ax.set(xlabel="Time (s)", ylabel="Altitude above launch (ft)", xlim=(0, 60))
    altitude_ax.legend()
    altitude_ax.grid(alpha=0.25)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    for number in count(1):
        path = args.output.with_stem(f"{args.output.stem}_{number}")
        csv_path = path.with_suffix(".csv")
        if csv_path.exists():
            continue
        try:
            output = path.open("xb")
        except FileExistsError:
            continue
        with output:
            fig.savefig(output, format="png", dpi=160)
        with csv_path.open("x", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["time_s", "target_height_ft", *(f"{label}_height_ft" for label, _ in curves)])
            writer.writerows(zip(times, targets, *(heights for _, heights in curves), strict=True))
        print(f"Saved {path} and {csv_path}")
        break


if __name__ == "__main__":
    main()
