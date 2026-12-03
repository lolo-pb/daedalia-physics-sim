import csv
import math
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from training.altitude_env import AltitudeEnv


def flight(env, fixed_command=None, trajectory_seed=None):
    initial, info = env.reset(seed=123, mass=1.5, trajectory_seed=trajectory_seed)
    assert abs(info["mass_kg"] - 1.5) < 0.001
    assert len(initial) == 3 and initial[2] == 0
    results = []
    for tick in range(1, 3601):
        command = (tick % 11) / 20 if fixed_command is None else fixed_command
        observation, reward, done, info = env.step(command)
        assert len(observation) == 3
        assert math.isclose(observation[2], command, abs_tol=1e-7)
        assert math.isclose(reward, -observation[0] ** 2, rel_tol=1e-14)
        assert done == (tick == 3600)
        assert info["tick"] == tick
        assert info["target_index"] == sum(tick >= t for t in (600, 900, 1200, 1500, 1800, 2100, 2400))
        results.append((observation, reward, info))
    return initial, results


with AltitudeEnv(fixed_mass=1.5) as env:
    first = flight(env)
    second = flight(env)
    assert first == second
    flight(env, fixed_command=0.4)
    reset, _ = env.reset()
    assert reset == first[0]
    env.reset(seed=10)
    assert env.step(0)[0][2] == 0
with AltitudeEnv(seed=42) as env:
    _, first = env.reset(seed=42)
    _, second = env.reset(seed=42)
    assert first["mass_kg"] == second["mass_kg"]
    assert 1.2 <= first["mass_kg"] <= 1.8
    def route_sequence(insert_validation=False):
        sequence = []
        for i in range(8):
            _, info = env.reset(random_route=True, seed=123 if i == 0 else None)
            targets = info["targets"]
            assert len(targets) == 8 and targets[0] == targets[-1] == [0, 0, 10]
            for previous, (north, east, height) in zip(targets, targets[1:-1]):
                assert -15 <= north <= 15 and -15 <= east <= 15 and 6 <= height <= 20
                assert abs(height - previous[2]) >= 3
            assert info["trajectory_seed"] >= 3
            sequence.append(info)
            # A held-out flight must not consume the training RNG.
            if i == 3 and insert_validation:
                env.reset(mass=1.5, trajectory_seed=0)
        return sequence

    sequence = route_sequence()
    assert sequence == route_sequence(insert_validation=True)
    assert any(not 1.4 <= info["mass_kg"] <= 1.6 for info in sequence)
    intermediate = [target for info in sequence for target in info["targets"][1:-1]]
    assert any(abs(north) > 10 or abs(east) > 10 for north, east, _ in intermediate)
    assert any(not 8 <= height <= 16 for _, _, height in intermediate)
    assert len({str(item["targets"]) for item in sequence}) == len(sequence)
    seed = sequence[0]["trajectory_seed"]
    replay = flight(env, trajectory_seed=seed)
    assert replay == flight(env, trajectory_seed=seed)
    assert replay != flight(env, trajectory_seed=sequence[1]["trajectory_seed"])

# The PID teacher's base throttle must reproduce the original PID flight.
with TemporaryDirectory() as directory:
    executable = Path(__file__).resolve().parents[1] / "build" / "daedalia"
    subprocess.run([str(executable), "--trajectory-test", "f450", "position-hold", "--mass-kg", "1.5"],
                   cwd=directory, check=True, capture_output=True)
    baseline, = (Path(directory) / "outputs").glob("f450_position-hold_trajectory_*.csv")
    with baseline.open(newline="") as stream, AltitudeEnv(controller="base-throttle") as env:
        observation, _ = env.reset(mass=1.5)
        for tick, row in enumerate(csv.DictReader(stream)):
            assert tick == int(row["tick"])
            expected_error = float(row["target_height_ft"]) - float(row["height_ft"])
            assert math.isclose(observation[0], expected_error, abs_tol=1e-9)
            observation, _, done, _ = env.step(0.40675)
        assert tick == 3599 and done
        errors = []
        for command in (0.3, 0.6):
            env.reset(mass=1.5)
            for _ in range(120):
                observation, _, _, _ = env.step(command)
            errors.append(observation[0])
        assert errors[0] > errors[1]
print("Altitude training episode checks passed")
