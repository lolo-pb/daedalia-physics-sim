"""Recurrent throttle policy and value estimator for the F450 simulator."""

import torch
from torch import nn
from torch.distributions import Normal


class AltitudePolicy(nn.Module):
    def __init__(self):
        super().__init__()
        self.gru = nn.GRU(input_size=3, hidden_size=16)
        self.dense = nn.Linear(16, 16)
        self.actor = nn.Linear(16, 1)
        self.critic = nn.Linear(16, 1)
        self.log_std = nn.Parameter(torch.tensor(-1.0))
        self.register_buffer("input_scale", torch.tensor([10.0, 10.0, 1.0]))

    def forward(self, observations, hidden=None):
        """Process a sequence shaped [ticks, 3] from the given GRU state."""
        recurrent, hidden = self.gru(observations / self.input_scale, hidden)
        features = self.dense(recurrent).tanh()
        distribution = Normal(self.actor(features).squeeze(-1), self.log_std.exp())
        # Fit the value head without moving the throttle policy through the value loss.
        return distribution, self.critic(features.detach()).squeeze(-1), hidden
