import random
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import torch

from training.altitude_policy import AltitudePolicy
from training.train_altitude import collect_flight, train, update_policy


class ShortFlight:
    """Exercise the rollout and update path without launching the simulator."""

    def reset(self, *, random_route):
        assert random_route
        self.commands = []
        return [6.0, 0.0, 0.0], {}

    def step(self, command):
        self.commands.append(command)
        tick = len(self.commands)
        error = 6.0 - tick
        return [error, float(tick), command], -error**2, tick == 6, {}


class AltitudePolicyTest(unittest.TestCase):
    def setUp(self):
        torch.set_num_threads(1)
        torch.manual_seed(42)
        self.policy = AltitudePolicy()

    def test_recurrent_rollout_replays_in_order_and_resets(self):
        env = ShortFlight()
        flight = collect_flight(env, self.policy)
        torch.testing.assert_close(flight.observations[1:, 2], torch.tensor(env.commands[:-1]))
        distribution, values, _ = self.policy(flight.observations)
        torch.testing.assert_close(distribution.log_prob(flight.samples), flight.log_probs)
        torch.testing.assert_close(values, flight.values)

        observations = flight.observations[:2]
        _, _, state = self.policy(observations[:1])
        _, _, carried = self.policy(observations[1:], state)
        _, _, reset = self.policy(observations[1:])
        self.assertFalse(torch.allclose(carried, reset))
        restarted_flight = collect_flight(env, self.policy)
        self.assertEqual(restarted_flight.observations[0, 2].item(), 0)
        torch.testing.assert_close(restarted_flight.values[0], flight.values[0])

    def test_ppo_updates_and_checkpoint_round_trips(self):
        flights = [collect_flight(ShortFlight(), self.policy) for _ in range(4)]
        before = self.policy.gru.weight_ih_l0.detach().clone()
        optimizer = torch.optim.Adam(self.policy.parameters(), lr=3e-4)
        losses = update_policy(self.policy, optimizer, flights, random.Random(42))
        self.assertTrue(torch.isfinite(torch.tensor(losses)).all())
        self.assertFalse(torch.equal(before, self.policy.gru.weight_ih_l0))

        with tempfile.TemporaryDirectory() as directory:
            checkpoint = Path(directory) / "test.pt"
            torch.save(self.policy.state_dict(), checkpoint)
            loaded = AltitudePolicy()
            loaded.load_state_dict(torch.load(checkpoint, map_location="cpu", weights_only=True))
        expected = self.policy(flights[0].observations)[0].mean.sigmoid()
        actual = loaded(flights[0].observations)[0].mean.sigmoid()
        torch.testing.assert_close(actual, expected)

    def test_value_loss_only_updates_the_critic(self):
        _, values, _ = self.policy(torch.ones(3, 3))
        values.sum().backward()
        self.assertIsNotNone(self.policy.critic.bias.grad)
        self.assertTrue(all(p.grad is None for p in self.policy.gru.parameters()))
        self.assertTrue(all(p.grad is None for p in self.policy.dense.parameters()))

    def test_regression_preserves_starting_policy_as_best(self):
        starting = self.policy.actor.weight.detach().clone()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            with patch("training.train_altitude.validation_rmse", side_effect=[2.5, 3.0]):
                train(ShortFlight(), self.policy, 1, 42, path)
            best = torch.load(path / "best.pt", weights_only=True)
            latest = torch.load(path / "latest.pt", weights_only=True)
            run_dir = path / "runs" / "run_1"
            torch.testing.assert_close(torch.load(run_dir / "best_1_updates.pt", weights_only=True), best)
            torch.testing.assert_close(torch.load(run_dir / "latest_1_updates.pt", weights_only=True), latest)
        torch.testing.assert_close(best["actor.weight"], starting)
        torch.testing.assert_close(latest["actor.weight"], self.policy.actor.weight)
        self.assertFalse(torch.equal(latest["actor.weight"], starting))

    def test_interrupted_validation_preserves_numbered_run_checkpoints(self):
        starting = self.policy.actor.weight.detach().clone()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            old_run = path / "runs" / "run_1"
            old_run.mkdir(parents=True)
            with patch("training.train_altitude.validation_rmse", side_effect=[2.5, KeyboardInterrupt]):
                with self.assertRaises(KeyboardInterrupt):
                    train(ShortFlight(), self.policy, 2, 42, path)
            run_dir = old_run.with_name("run_2")
            best = torch.load(run_dir / "best_1_updates.pt", weights_only=True)
            latest = torch.load(run_dir / "latest_1_updates.pt", weights_only=True)
            self.assertEqual(list(old_run.iterdir()), [])
        torch.testing.assert_close(best["actor.weight"], starting)
        torch.testing.assert_close(latest["actor.weight"], self.policy.actor.weight)
        self.assertFalse(torch.equal(latest["actor.weight"], starting))
