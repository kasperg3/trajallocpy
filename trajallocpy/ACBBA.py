"""Asynchronous CBBA (ACBBA).

After Johnson, Ponda, Choi & How, "Asynchronous Decentralized Task Allocation
for Dynamic Environments" (Infotech@Aerospace, 2011). Bundle building is the
same as in CBBA; consensus uses per-task bid timestamps instead of per-agent
information timestamps, so messages can be processed one at a time and in any
order. :meth:`agent.update_task_async` processes a batch of
:class:`~trajallocpy.Agent.BidInformation` and returns the information that
should be rebroadcast; ``send_information`` is left to the transport layer
(e.g. ROS) of the user.
"""

import time

import numpy as np

from trajallocpy import CBBA
from trajallocpy.Agent import EPSILON, BidInformation, BundleResult

__all__ = ["BundleResult", "agent"]


class agent(CBBA.agent):
    result_fields = (*CBBA.agent.result_fields, "t")
    default_Lambda = 0.95

    def __init__(self, state, id, capacity=None, environment=None, tasks=None, **kwargs):
        super().__init__(state, id, environment=environment, capacity=capacity, tasks=tasks, **kwargs)
        self.t = np.zeros(self.task_num)  # time of the latest bid information of every task
        self.message_history = []

    def __repr__(self) -> str:
        return (
            f"Agent {self.id}\n path {self.path}\n bundle {self.bundle}\n y(winning bids) {self.winning_bids}\n"
            f" z(winning agents) {self.winning_agents}\n t(timestamps) {self.t}\n"
        )

    def add_tasks(self, tasks):
        n_before = self.task_num
        super().add_tasks(tasks)
        self.t = np.concatenate([self.t, np.zeros(self.task_num - n_before)])

    def on_bid(self, j):
        self.t[j] = time.monotonic()

    def send_message(self):
        return [
            BidInformation(y=float(self.winning_bids[j]), z=int(self.winning_agents[j]), t=float(self.t[j]), j=j, k=self.id)
            for j in range(self.task_num)
        ]

    def send_information(self, y, z, t, k):
        """Send bid information to agent ``k``; to be implemented by the transport layer."""
        raise NotImplementedError()

    # --- consensus

    def update_task(self, messages):
        """Process the bid information of all neighbors (``{neighbor_id: [BidInformation, ...]}``).

        Returns the number of tasks this agent lost from its bundle.
        """
        conflicts = 0
        for bids in messages.values():
            for bid in bids:
                bundle_size = len(self.bundle)
                self._action_rule(bid)
                conflicts += bundle_size != len(self.bundle)
        if conflicts:
            self.refresh_times()
        return conflicts

    def update_task_async(self, bids):
        """Process received bid information; returns the information to rebroadcast."""
        rebroadcasts = [info for info in (self._action_rule(bid) for bid in bids) if info is not None]
        self.refresh_times()
        return rebroadcasts

    def _action_rule(self, bid: BidInformation):
        """ACBBA decision rules; returns the information to rebroadcast (or None)."""
        i, j, k = self.id, bid.j, bid.k
        y_kj, z_kj, t_kj = bid.y, bid.z, bid.t
        y_ij, z_ij, t_ij = self.winning_bids[j], self.winning_agents[j], self.t[j]
        higher = y_kj > y_ij + EPSILON
        lower = y_kj < y_ij - EPSILON
        sender = BidInformation(y=y_kj, z=z_kj, t=t_kj, j=j, k=i)

        def own():
            return BidInformation(y=float(self.winning_bids[j]), z=int(self.winning_agents[j]), t=float(self.t[j]), j=j, k=i)

        def update():
            self._update_bid(j, y_kj, z_kj, t_kj)
            return sender

        def reset():
            # the reset is caused by (not newer than) the received information
            self._reset(j, max(t_ij, t_kj))
            return BidInformation(y=float(self.winning_bids[j]), z=-1, t=float(self.t[j]), j=j, k=i)

        def outbid_check(winner):  # i thinks it wins, k says ``winner`` does
            if higher or (not lower and winner < i):
                return update()
            return own()

        def compare(winner):  # i thinks a third agent wins, k says ``winner`` does
            # Claims are resolved by the bids (like CBBA's max-consensus); the timestamps only decide
            # about releases. Resetting on "lower but newer" claims (as in the original rule table)
            # livelocks when two agents each claim a task over multiple hops.
            if higher or (not lower and winner < z_ij):
                return update()
            return own()

        if z_kj == k:  # k thinks k wins
            if z_ij == i:
                return outbid_check(k)
            if z_ij in (k, -1):  # k is the authority on its own bid
                return update()
            return compare(k)
        if z_kj == i:  # k thinks i wins
            if z_ij == k:
                return reset()
            return own() if z_ij != i else None
        if z_kj != -1:  # k thinks a third agent m wins
            m = z_kj
            if z_ij == i:
                return outbid_check(m)
            if z_ij == k:  # k is the authority on its own bid: k no longer holds the task
                return update()
            if z_ij == m:
                return update() if t_kj > t_ij else None
            if z_ij == -1:  # a relayed claim must be newer than the release we know of
                return update() if t_kj > t_ij else None
            return compare(m)
        # k thinks nobody wins
        if z_ij == i:
            # k's information can be a release of k's own bid that is newer than our bid:
            # reassert our bid so the release does not erase it at the other agents
            self.t[j] = time.monotonic()
            return own()
        if z_ij == k:
            return update()
        if z_ij != -1 and t_kj > t_ij:
            return update()
        return None

    def _release_from(self, task):
        if task not in self.bundle:
            return 0
        now = time.monotonic()
        for idx in self.bundle[self.bundle.index(task) + 1 :]:
            self.t[idx] = now
        return super()._release_from(task)

    def _update_bid(self, j, y_kj, z_kj, t_kj):
        self.t[j] = t_kj
        return self._update(j, y_kj, z_kj)

    def _reset(self, j, t=None):
        self.t[j] = time.monotonic() if t is None else t
        return super()._reset(j)
