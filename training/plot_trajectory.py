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
def policy_trajectory(env, checkpoint, mass, targets):
    policy = AltitudePolicy()
    policy.load_state_dict(torch.load(checkpoint, map_location="cpu", weights_only=True))
    policy.eval()
    observation, _ = env.reset(mass=mass)
    hidden = None
    heights = []
    # Sample before stepping, at the same ticks as the PID recording (0 through 3599).
    for target in targets:
        heights.append(target - observation[0])
        distribution, _, hidden = policy(torch.tensor([observation]), hidden)
        observation, _, done, _ = env.step(distribution.mean.sigmoid().item())
    if not done:
        raise RuntimeError("PID and policy trajectories have different lengths")
    return heights


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkpoints", type=Path, nargs="+")
    parser.add_argument("--mass-kg", type=float, default=1.5)
    parser.add_argument("--output", type=Path, default=Path("outputs/training/trajectory_comparison.png"),
                        help="Base filename for numbered PNGs")
    args = parser.parse_args()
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
    times, targets, pid_heights = pid_trajectory(executable, args.mass_kg)
    curves = [("PID", pid_heights)]
    stems = Counter(checkpoint.stem for checkpoint in args.checkpoints)
    with AltitudeEnv(executable=executable, stderr=subprocess.DEVNULL) as env:
        for checkpoint in args.checkpoints:
            heights = policy_trajectory(env, checkpoint, args.mass_kg, targets)
            label = checkpoint.stem
            if stems[label] > 1:
                label = f"{checkpoint.parent.name}/{label}"
            curves.append((label, heights))

    fig, altitude_ax = plt.subplots(figsize=(12, 5), layout="constrained")
    fig.suptitle(f"F450 altitude tracking · {args.mass_kg:g} kg")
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
        try:
            output = path.open("xb")
        except FileExistsError:
            continue
        with output:
            fig.savefig(output, format="png", dpi=160)
        print(f"Saved {path}")
        break


if __name__ == "__main__":
    main()
