import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from training.altitude_env import AltitudeEnv


def flight(env, fixed_command=None):
    initial, info = env.reset(seed=123, mass=1.5)
    assert abs(info["mass_kg"] - 1.5) < 0.001
    assert initial == initial[:3] * 12 and initial[2] == 0
    frames = [initial[:3]]
    results = []
    for tick in range(1, 3601):
        command = (tick % 11) / 20 if fixed_command is None else fixed_command
        observation, reward, done, info = env.step(command)
        assert len(observation) == 36
        assert math.isclose(observation[2], command, abs_tol=1e-7)
        assert math.isclose(reward, -observation[0] ** 2, rel_tol=1e-14)
        assert done == (tick == 3600)
        assert info["tick"] == tick
        assert info["target_index"] == sum(tick >= t for t in (600, 900, 1200, 1500, 1800, 2100, 2400))
        frames.append(observation[:3])
        for i in range(1, 12):
            assert observation[3*i:3*i+3] == frames[max(0, tick - 6*i)]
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
    assert 1.4 <= first["mass_kg"] <= 1.6
print("Altitude training episode checks passed")
