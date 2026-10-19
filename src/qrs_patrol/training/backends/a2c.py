"""Synchronous Advantage Actor-Critic for the pinned rsl_rl v1 runner."""

import torch.nn as nn

from qrs_patrol.training.backends.ppo import PPO


class A2C(PPO):
    """Use an unclipped on-policy advantage objective with the PPO storage API."""

    def update(self):
        mean_value_loss = 0.0
        mean_policy_loss = 0.0
        if self.actor_critic.is_recurrent:
            generator = self.storage.reccurent_mini_batch_generator(
                self.num_mini_batches, self.num_learning_epochs
            )
        else:
            generator = self.storage.mini_batch_generator(
                self.num_mini_batches, self.num_learning_epochs
            )

        for (
            obs_batch,
            critic_obs_batch,
            actions_batch,
            _target_values_batch,
            advantages_batch,
            returns_batch,
            _old_actions_log_prob_batch,
            _old_mu_batch,
            _old_sigma_batch,
            hidden_states_batch,
            masks_batch,
        ) in generator:
            self.actor_critic.act(
                obs_batch,
                masks=masks_batch,
                hidden_states=hidden_states_batch[0],
            )
            action_log_prob = self.actor_critic.get_actions_log_prob(actions_batch)
            values = self.actor_critic.evaluate(
                critic_obs_batch,
                masks=masks_batch,
                hidden_states=hidden_states_batch[1],
            )
            entropy = self.actor_critic.entropy

            policy_loss = -(
                action_log_prob * advantages_batch.squeeze(-1).detach()
            ).mean()
            value_loss = (returns_batch - values).pow(2).mean()
            loss = (
                policy_loss
                + self.value_loss_coef * value_loss
                - self.entropy_coef * entropy.mean()
            )

            self.optimizer.zero_grad()
            loss.backward()
            nn.utils.clip_grad_norm_(
                self.actor_critic.parameters(), self.max_grad_norm
            )
            self.optimizer.step()

            mean_value_loss += value_loss.item()
            mean_policy_loss += policy_loss.item()

        update_count = self.num_learning_epochs * self.num_mini_batches
        mean_value_loss /= update_count
        mean_policy_loss /= update_count
        self.storage.clear()
        return mean_value_loss, mean_policy_loss
