"""Performance Impact (PI) task allocation, adapted to trajectory tasks.

Decentralized PI after Zhao, Meng & Chung, "A heuristic distributed task
allocation method for multivehicle multitask problems and its application to
UAVs" (IEEE T-Cybernetics, 2016). Unlike CBBA, which bids the *maximum
marginal utility*, PI greedily includes the task with the smallest increase in
the agent's route time (its "performance impact") and resolves conflicts in
favor of the agent with the lowest impact. This module mirrors the
``CBBA.agent`` API so it is a drop-in for ``Experiment.Runner``.
"""

import multiprocessing

import numpy as np

from trajallocpy.Agent import EPSILON, AllocationAgent, BundleResult, same_bid

__all__ = ["NO_BID", "BundleResult", "agent"]

# A task that no agent has feasibly included has the worst possible bid.
NO_BID = -np.inf


class agent(AllocationAgent):
    # winning_bids holds -performance_impact (higher == lower impact == better)
    initial_bid = NO_BID

    def _best_impact(self, j, prefix, base_cost):
        """Minimum feasible increase of the route time when inserting task j: (impact, position, reversed)."""
        best = (np.inf, 0, False)
        for n in range(len(self.path) + 1):
            for reverse in self.orientations(j):
                evaluation = self.evaluate_insertion(prefix, n, j, reverse)
                if evaluation.feasible and evaluation.cost - base_cost < best[0]:
                    best = (evaluation.cost - base_cost, n, reverse)
        return best

    def _beats_holder(self, j, my_bid):
        holder = self.winning_agents[j]
        if holder in (-1, self.id):
            return True
        if my_bid > self.winning_bids[j] + EPSILON:
            return True
        return same_bid(my_bid, self.winning_bids[j]) and self.id < holder

    def build_bundle(self, queue: "multiprocessing.Queue | None" = None):
        while True:
            prefix = self.prefix_states()
            base_cost = self.evaluate().cost
            best_task, best_impact, best_pos, best_rev = None, np.inf, 0, False
            for j in self.candidate_tasks():
                impact, pos, rev = self._best_impact(j, prefix, base_cost)
                if np.isfinite(impact) and impact < best_impact and self._beats_holder(j, -impact):
                    best_task, best_impact, best_pos, best_rev = j, impact, pos, rev
            if best_task is None:
                break

            self.reversed[best_task] = best_rev
            self.bundle.append(best_task)
            self.path.insert(best_pos, best_task)
            self.winning_bids[best_task] = -best_impact
            self.winning_agents[best_task] = self.id
        self.refresh_times()

        result = BundleResult(self)
        if queue is not None:
            queue.put(result)
        return result

    def update_task(self, messages):
        """Every task goes to the agent with the lowest impact (ties to the lower id).

        Returns the number of tasks this agent lost from its bundle.
        """
        self.update_timestamps(messages)
        conflicts = 0
        for j in range(self.task_num):
            best_y, best_z = self.winning_bids[j], self.winning_agents[j]
            for y_k, z_k, _ in messages.values():
                z_kj, y_kj = z_k[j], y_k[j]
                if z_kj == -1:
                    continue
                if best_z == -1 or y_kj > best_y + EPSILON or (same_bid(y_kj, best_y) and z_kj < best_z):
                    best_y, best_z = y_kj, z_kj
            if best_z != self.winning_agents[j] or not same_bid(best_y, self.winning_bids[j]):
                conflicts += self._update(j, best_y, best_z)
        if conflicts:
            self.refresh_times()
        return conflicts

    def _update(self, j, y_kj, z_kj):
        self.winning_bids[j] = y_kj
        self.winning_agents[j] = z_kj
        # PI keeps an order-independent list: losing one task removes only that task
        if j not in self.bundle or z_kj == self.id:
            return 0
        self.removal_list[j] += 1
        self.bundle = [t for t in self.bundle if t != j]
        self.path = [t for t in self.path if t != j]
        return 1
