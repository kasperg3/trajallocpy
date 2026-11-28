"""Consensus-Based Bundle Algorithm (CBBA) for trajectory tasks.

After Choi, Brunet & How, "Consensus-Based Decentralized Auctions for Robust
Task Allocation" (IEEE T-RO, 2009). Bids are the marginal gain in
time-discounted reward of inserting a task (in its best position and
direction) into the agent's path. Bids are warped to be non-increasing along
the bundle, which makes the score function diminishing-marginal-gain and
guarantees convergence.
"""

import multiprocessing

import numpy as np

from trajallocpy.Agent import EPSILON, AllocationAgent, BundleResult

__all__ = ["BundleResult", "agent"]


class agent(AllocationAgent):
    def getCij(self):
        """Best marginal gain of every task, with its position, direction and start time.

        Returns ``(best_pos, c, reverse, best_time)``; ``c[j]`` is ``-inf`` for tasks
        that are in the bundle or cannot be inserted feasibly.
        """
        prefix = self.prefix_states()
        base_reward = prefix[-1].reward
        best_pos = np.zeros(self.task_num, dtype=int)
        c = np.full(self.task_num, -np.inf)
        reverse = np.zeros(self.task_num, dtype=bool)
        best_time = np.zeros(self.task_num)

        for j in self.candidate_tasks():
            for n in range(len(self.path) + 1):
                for rev in self.orientations(j):
                    evaluation = self.evaluate_insertion(prefix, n, j, rev)
                    if not evaluation.feasible:  # deadline or capacity violated
                        continue
                    gain = evaluation.reward - base_reward
                    if gain > c[j]:
                        c[j] = gain
                        best_pos[j] = n
                        reverse[j] = rev
                        best_time[j] = evaluation.start
        return best_pos, c, reverse, best_time

    def build_bundle(self, queue: "multiprocessing.Queue | None" = None):
        # Bids must be non-increasing along the bundle (diminishing marginal gain),
        # so every bid is capped by the previous one.
        last_bid = self.winning_bids[self.bundle[-1]] if self.bundle else np.inf
        while True:
            best_pos, c, reverse, _ = self.getCij()
            bids = np.minimum(c, last_bid)
            outbids = bids - self.winning_bids > EPSILON
            ties = (np.abs(bids - self.winning_bids) <= EPSILON) & (self.id < self.winning_agents)
            h = (outbids | ties) & np.isfinite(c) & (bids > 0)
            if not h.any():
                break
            J = int(np.argmax(np.where(h, c, -np.inf)))

            self.reversed[J] = reverse[J]
            self.bundle.append(J)
            self.path.insert(int(best_pos[J]), J)
            self.winning_bids[J] = bids[J]
            self.winning_agents[J] = self.id
            self.on_bid(J)
            last_bid = bids[J]
        self.refresh_times()

        result = BundleResult(self)
        if queue is not None:
            queue.put(result)
        return result

    def on_bid(self, j):
        """Hook called when the agent bids on task ``j``."""

    # --- consensus

    def update_task(self, messages):
        """Merge the winning bids/agents/timestamps of the neighbors (CBBA decision rules).

        ``messages`` maps the neighbor id to ``(winning_bids, winning_agents, timestamps)``.
        Returns the number of tasks this agent lost from its bundle.
        """
        # The rules compare the neighbors' timestamps with this agent's timestamps from
        # before this exchange; they are merged afterwards
        s_i = dict(self.timestamps)
        i = self.id
        conflicts = 0
        for j in range(self.task_num):
            for k, (y_k, z_k, s_k) in messages.items():
                z_kj, y_kj = z_k[j], y_k[j]
                z_ij, y_ij = self.winning_agents[j], self.winning_bids[j]

                def newer(m, s_k=s_k):
                    return s_k.get(m, 0.0) > s_i.get(m, 0.0)

                higher = y_kj > y_ij + EPSILON
                tie = abs(y_kj - y_ij) <= EPSILON

                if z_kj == k:  # k thinks k wins
                    if z_ij == i:
                        if higher or (tie and k < i):
                            conflicts += self._update(j, y_kj, z_kj)
                    elif z_ij == k:
                        conflicts += self._update(j, y_kj, z_kj)
                    elif z_ij != -1:
                        m = z_ij
                        if newer(m) or higher or (tie and k < m):
                            conflicts += self._update(j, y_kj, z_kj)
                    else:
                        conflicts += self._update(j, y_kj, z_kj)
                elif z_kj == i:  # k thinks i wins
                    if z_ij == k:
                        conflicts += self._reset(j)
                    elif z_ij not in (i, -1) and newer(z_ij):
                        conflicts += self._reset(j)
                elif z_kj != -1:  # k thinks m wins
                    m = z_kj
                    if z_ij == i:
                        if newer(m) and (higher or (tie and m < i)):
                            conflicts += self._update(j, y_kj, z_kj)
                    elif z_ij == k:
                        conflicts += self._update(j, y_kj, z_kj) if newer(m) else self._reset(j)
                    elif z_ij == m:
                        if newer(m):
                            conflicts += self._update(j, y_kj, z_kj)
                    elif z_ij != -1:
                        n = z_ij
                        if (newer(m) and newer(n)) or (newer(m) and (higher or (tie and m < n))):
                            conflicts += self._update(j, y_kj, z_kj)
                        elif newer(n) and s_i.get(m, 0.0) > s_k.get(m, 0.0):
                            conflicts += self._reset(j)
                    elif newer(m):
                        conflicts += self._update(j, y_kj, z_kj)
                else:  # k thinks nobody wins
                    if z_ij == k:
                        conflicts += self._update(j, y_kj, z_kj)
                    elif z_ij not in (i, -1) and newer(z_ij):
                        conflicts += self._update(j, y_kj, z_kj)
        self.update_timestamps(messages)
        if conflicts:
            self.refresh_times()
        return conflicts

    def _release_from(self, task):
        """Release ``task`` and every task added to the bundle after it."""
        if task not in self.bundle:
            return 0
        index = self.bundle.index(task)
        released = self.bundle[index:]
        for idx in released[1:]:
            self.winning_bids[idx] = self.initial_bid
            self.winning_agents[idx] = -1
        self.removal_list[task] += 1
        released_set = set(released)
        self.path = [t for t in self.path if t not in released_set]
        self.bundle = self.bundle[:index]
        return 1

    def _update(self, j, y_kj, z_kj):
        self.winning_bids[j] = y_kj
        self.winning_agents[j] = z_kj
        return self._release_from(j)

    def _reset(self, j):
        self.winning_bids[j] = self.initial_bid
        self.winning_agents[j] = -1
        return self._release_from(j)
