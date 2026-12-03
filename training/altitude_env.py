"""Dependency-free interface to the F450 altitude-training episode."""
import json
import math
from pathlib import Path
import random
import subprocess


TRAINING_MASS_RANGE = (1.2, 1.8)


class AltitudeEnv:
    """One frame: height error (ft), upward speed (ft/s), and previous requested throttle."""

    def __init__(self, mass_range=TRAINING_MASS_RANGE, fixed_mass=None, seed=None, executable=None, *,
                 controller="full-throttle", stderr=None):
        low, high = mass_range
        if not (math.isfinite(low) and math.isfinite(high) and 0 < low <= high):
            raise ValueError("mass_range must contain positive, ordered finite values")
        if fixed_mass is not None and (not math.isfinite(fixed_mass) or fixed_mass <= 0):
            raise ValueError("fixed_mass must be positive and finite")
        self.mass_range = (low, high)
        self.fixed_mass = fixed_mass
        self.random = random.Random(seed)
        executable = executable or Path(__file__).resolve().parents[1] / "build" / "daedalia"
        command = [str(executable), "--altitude-training"]
        if controller == "base-throttle":
            command.append(controller)
        elif controller != "full-throttle":
            raise ValueError(f"Unknown throttle controller: {controller}")
        self.process = subprocess.Popen(command, stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE, stderr=stderr, text=True, bufsize=1)
        self.done = True

    def _request(self, command, value, trajectory_seed=None):
        suffix = "" if trajectory_seed is None else f" {trajectory_seed}"
        self.process.stdin.write(f"{command} {value:.17g}{suffix}\n")
        self.process.stdin.flush()
        for line in self.process.stdout:
            if line.startswith("DAEDALIA "):
                return json.loads(line[len("DAEDALIA "):])
        raise RuntimeError(f"Simulator exited with status {self.process.wait()}")

    def reset(self, *, seed=None, mass=None, random_route=False, trajectory_seed=None):
        if seed is not None:
            self.random.seed(seed)
        selected = mass if mass is not None else self.fixed_mass
        if selected is None:
            selected = self.random.uniform(*self.mass_range)
        if not math.isfinite(selected) or selected <= 0:
            raise ValueError("mass must be positive and finite")
        if random_route:
            if trajectory_seed is not None:
                raise ValueError("Specify random_route or trajectory_seed")
            # Seeds 0, 1 and 2 are reserved for validation.
            trajectory_seed = self.random.randrange(3, 2**32)
        if trajectory_seed is not None and (type(trajectory_seed) is not int or not 0 <= trajectory_seed < 2**32):
            raise ValueError("trajectory_seed must be a 32-bit unsigned integer")
        command = "reset" if trajectory_seed is None else "reset_seeded"
        result = self._request(command, selected, trajectory_seed)
        self.done = False
        return result["observation"], {"mass_kg": result["mass_kg"], "tick": 0, "target_index": 0,
                                       "trajectory_seed": trajectory_seed, "targets": result["targets"]}

    def step(self, throttle_command):
        if self.done:
            raise RuntimeError("Reset before stepping or after the episode ends")
        if not math.isfinite(throttle_command) or not 0 <= throttle_command <= 1:
            raise ValueError("throttle command must be between 0 and 1")
        result = self._request("step", throttle_command)
        self.done = result["done"]
        return result["observation"], result["reward"], self.done, {
            "mass_kg": result["mass_kg"], "tick": result["tick"], "target_index": result["target_index"]}

    def close(self):
        if self.process.poll() is None:
            self.process.stdin.write("quit\n")
            self.process.stdin.flush()
        self.process.stdin.close()
        self.process.stdout.close()
        self.process.wait()

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()
