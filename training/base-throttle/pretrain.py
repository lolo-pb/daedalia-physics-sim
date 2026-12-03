"""Initialize the actor to reproduce the position-hold PID's base throttle."""

import argparse
import math
from pathlib import Path

import torch

from training.altitude_policy import AltitudePolicy


PID_BASE_THROTTLE = 0.40675


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("outputs/training/base-throttle/pretrained.pt"))
    args = parser.parse_args()
    torch.manual_seed(42)
    policy = AltitudePolicy()
    with torch.no_grad():
        # A constant teacher can be matched exactly with the actor bias.
        policy.actor.weight.zero_()
        policy.actor.bias.fill_(math.log(PID_BASE_THROTTLE / (1 - PID_BASE_THROTTLE)))
        policy.log_std.fill_(-2.3)  # About 0.024 throttle standard deviation near hover.
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("xb") as checkpoint:
        torch.save(policy.state_dict(), checkpoint)
    print(f"Saved PID-initialized base-throttle policy to {args.output}")


if __name__ == "__main__":
    main()
