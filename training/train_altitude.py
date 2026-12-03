"""Train or evaluate the recurrent F450 altitude policy on CPU."""

import argparse
from collections import deque
from copy import deepcopy
from itertools import count
import math
from pathlib import Path
import random
from statistics import mean, median
import sys
from tempfile import TemporaryFile
from time import perf_counter
from typing import NamedTuple

import torch

from training.altitude_env import AltitudeEnv, TRAINING_MASS_RANGE
from training.altitude_policy import AltitudePolicy


FLIGHTS_PER_UPDATE = 4
PPO_PASSES = 4
LEARNING_RATE = 1e-4
CLIP = 0.2
DISCOUNT = 0.995
GAE_LAMBDA = 0.98
VALUE_WEIGHT = 0.5
EVAL_MASSES = (1.4, 1.5, 1.6)
VALIDATION_MASSES = (TRAINING_MASS_RANGE[0], 1.5, TRAINING_MASS_RANGE[1])


class Flight(NamedTuple):
    observations: torch.Tensor
    samples: torch.Tensor
    log_probs: torch.Tensor
    values: torch.Tensor
    rewards: torch.Tensor


@torch.no_grad()
def collect_flight(env, policy):
    observation, _ = env.reset(random_route=True)
    hidden = None
    observations, samples, log_probs, values, rewards = [], [], [], [], []
    done = False
    while not done:
        distribution, value, hidden = policy(torch.tensor([observation]), hidden)
        sample = distribution.sample()
        observations.append(observation)
        samples.append(sample.item())
        log_probs.append(distribution.log_prob(sample).item())
        values.append(value.item())
        observation, reward, done, _ = env.step(sample.sigmoid().item())
        rewards.append(reward)
    return Flight(*(torch.tensor(series) for series in (observations, samples, log_probs, values, rewards)))


def flight_advantages(flight):
    """Use zero bootstrap for the final transition of the fixed-length flight."""
    advantages = []
    next_value = 0.0
    advantage = 0.0
    for reward, value in zip(reversed(flight.rewards.tolist()), reversed(flight.values.tolist())):
        delta = reward / 100 + DISCOUNT * next_value - value
        advantage = delta + DISCOUNT * GAE_LAMBDA * advantage
        advantages.append(advantage)
        next_value = value
    return torch.tensor(advantages[::-1])


def update_policy(policy, optimizer, flights, rng):
    advantages = [flight_advantages(flight) for flight in flights]
    all_advantages = torch.cat(advantages)
    center = all_advantages.mean()
    scale = all_advantages.std(unbiased=False) + 1e-8
    order = list(range(len(flights)))
    policy_losses, value_losses = [], []
    for _ in range(PPO_PASSES):
        rng.shuffle(order)
        for index in order:
            flight = flights[index]
            advantage = (advantages[index] - center) / scale
            value_target = advantages[index] + flight.values
            distribution, values, _ = policy(flight.observations)
            # With the same sigmoid transform for both policies, its Jacobian cancels in the ratio.
            ratio = (distribution.log_prob(flight.samples) - flight.log_probs).exp()
            policy_loss = -torch.minimum(ratio * advantage, ratio.clamp(1 - CLIP, 1 + CLIP) * advantage).mean()
            value_loss = (values - value_target).square().mean()
            optimizer.zero_grad()
            (policy_loss + VALUE_WEIGHT * value_loss).backward()
            optimizer.step()
            policy_losses.append(policy_loss.item())
            value_losses.append(value_loss.item())
    return mean(policy_losses), mean(value_losses)


def save_policy(weights, path):
    temporary = path.with_suffix(".tmp")
    torch.save(weights, temporary)
    temporary.replace(path)


def validation_rmse(env, policy):
    return mean(evaluate_flight(env, policy, mass, report=False, trajectory_seed=seed)
                for seed, mass in enumerate(VALIDATION_MASSES))


def create_run_dir(output_dir):
    runs_dir = output_dir / "runs"
    runs_dir.mkdir(parents=True, exist_ok=True)
    for number in count(1):
        run_dir = runs_dir / f"run_{number}"
        try:
            run_dir.mkdir()
        except FileExistsError:
            continue
        return run_dir


def train(env, policy, updates, seed, output_dir):
    rng = random.Random(seed)
    optimizer = torch.optim.Adam(policy.parameters(), lr=LEARNING_RATE)
    run_dir = create_run_dir(output_dir)
    checkpoint = output_dir / "latest.pt"
    best_path = output_dir / "best.pt"
    latest_weights = deepcopy(policy.state_dict())
    last_completed = (0, latest_weights)
    run_best_weights = None
    try:
        print(f"Run checkpoints | {run_dir}", flush=True)
        best = validation_rmse(env, policy)
        run_best = best
        run_best_weights = latest_weights
        print(f"Starting policy | random-route validation RMSE {best:.3f} ft", flush=True)
        previous_best = math.inf
        if best_path.exists():
            previous = deepcopy(policy)
            previous.load_state_dict(torch.load(best_path, map_location="cpu", weights_only=True))
            previous_best = validation_rmse(env, previous)
        if best < previous_best:
            save_policy(latest_weights, best_path)
        else:
            best = previous_best
        print(f"CPU | seed {seed} | {updates} updates | {FLIGHTS_PER_UPDATE} flights/update "
              f"| {PPO_PASSES} PPO passes | lr {LEARNING_RATE:g} "
              f"| masses {TRAINING_MASS_RANGE[0]:g}–{TRAINING_MASS_RANGE[1]:g} kg "
              f"| checkpoint {checkpoint}", flush=True)
        total_steps = 0
        for update in range(1, updates + 1):
            start = perf_counter()
            flights = [collect_flight(env, policy) for _ in range(FLIGHTS_PER_UPDATE)]
            rollout_seconds = perf_counter() - start
            steps = sum(len(flight.rewards) for flight in flights)
            total_steps += steps
            returns = [flight.rewards.sum().item() for flight in flights]
            errors = [math.sqrt(-flight.rewards.mean().item()) for flight in flights]
            throttle = torch.cat([flight.samples for flight in flights]).sigmoid().mean().item()
            policy_loss, value_loss = update_policy(policy, optimizer, flights, rng)
            latest_weights = deepcopy(policy.state_dict())
            last_completed = (update, latest_weights)
            save_policy(latest_weights, checkpoint)
            score = validation_rmse(env, policy)
            if score < run_best:
                run_best = score
                run_best_weights = latest_weights
            if score < best:
                best = score
                save_policy(latest_weights, best_path)
            print(f"Update {update}/{updates} | {update * FLIGHTS_PER_UPDATE} flights, {total_steps:,} steps "
                  f"| mean return {mean(returns):,.0f} | altitude RMSE {mean(errors):.2f} ft mean, "
                  f"{max(errors):.2f} ft worst | throttle {throttle:.3f} "
                  f"| policy loss {policy_loss:.4f}, value loss {value_loss:.4f} "
                  f"| random-route validation RMSE {score:.3f} ft (best {best:.3f}) "
                  f"| {steps / rollout_seconds:,.0f} rollout steps/s", flush=True)
    finally:
        completed_updates, latest_weights = last_completed
        suffix = f"{completed_updates}_updates.pt"
        save_policy(latest_weights, run_dir / f"latest_{suffix}")
        if run_best_weights is not None:
            save_policy(run_best_weights, run_dir / f"best_{suffix}")
        print(f"Archived checkpoints | {run_dir} | {completed_updates} completed updates", flush=True)


@torch.inference_mode()
def evaluate_flight(env, policy, mass, report=True, trajectory_seed=None):
    observation, _ = env.reset(mass=mass, trajectory_seed=trajectory_seed)
    hidden = None
    squared_error = 0.0
    tick_times = []
    done = False
    while not done:
        start = perf_counter()
        distribution, _, hidden = policy(torch.tensor([observation]), hidden)
        observation, reward, done, _ = env.step(distribution.mean.sigmoid().item())
        tick_times.append((perf_counter() - start) * 1000)
        squared_error -= reward

    p95 = sorted(tick_times)[math.ceil(0.95 * len(tick_times)) - 1]
    rmse = math.sqrt(squared_error / len(tick_times))
    if report:
        print(f"{mass:.1f} kg | altitude RMSE {rmse:.2f} ft "
              f"| tick {median(tick_times):.3f} ms median, {p95:.3f} ms p95", flush=True)
    return rmse


def main(*, controller="full-throttle", default_output_dir="outputs/training/full-throttle"):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--updates", type=int, default=100)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--output-dir", type=Path, default=Path(default_output_dir))
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--evaluate", type=Path, metavar="CHECKPOINT")
    mode.add_argument("--init-from", type=Path, metavar="CHECKPOINT",
                      help="Start PPO with the policy weights from this checkpoint")
    args = parser.parse_args()
    if args.updates < 1:
        parser.error("--updates must be positive")
    torch.set_num_threads(1)
    torch.manual_seed(args.seed)
    policy = AltitudePolicy()
    checkpoint = args.init_from or args.evaluate
    if checkpoint:
        policy.load_state_dict(torch.load(checkpoint, map_location="cpu", weights_only=True))
    if args.init_from:
        print(f"Starting PPO from {args.init_from}", flush=True)
    if args.evaluate:
        policy.eval()
        print(f"Evaluating {args.evaluate} on CPU | real-time frame budget 16.67 ms", flush=True)
    with TemporaryFile(mode="w+t") as simulator_errors:
        try:
            with AltitudeEnv(seed=args.seed, controller=controller, stderr=simulator_errors) as env:
                if args.evaluate:
                    for mass in EVAL_MASSES:
                        evaluate_flight(env, policy, mass)
                else:
                    train(env, policy, args.updates, args.seed, args.output_dir)
        except (OSError, RuntimeError):
            simulator_errors.seek(0)
            sys.stderr.writelines(deque(simulator_errors, maxlen=30))
            raise


if __name__ == "__main__":
    main()
