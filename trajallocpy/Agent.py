"""Agent configuration, the shared cost/route model and the common agent state.

Everything that computes the time, cost or reward of a route goes through
:func:`evaluate_route` (or the incremental equivalent in
:class:`AllocationAgent`), so the allocation algorithms, the capacity checks and
the evaluation of the solution always agree.

Time model
----------
* Travelling a distance ``d`` takes the rest-to-rest time of a trapezoidal
  velocity profile with the agent's ``max_velocity`` and ``max_acceleration``
  (:func:`distanceToCost`).
* Executing a task takes the time to traverse its trajectory plus its
  ``duration``.
* An agent that arrives before a task's ``start_time`` waits.
* A task with ``end_time > 0`` must be *started* no later than ``end_time``.
* The route ends back at the agent's start position; its total time (travel,
  execution and waiting) must not exceed the agent's ``capacity``.
* The reward of a task is discounted by the time at which it is started:
  ``reward * Lambda ** (start / capacity)``.
"""

import math
import time
from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from typing import NamedTuple

import numpy as np
import shapely

from trajallocpy.Task import TrajectoryTask

DEFAULT_MAX_VELOCITY = 3.0  # m/s
DEFAULT_MAX_ACCELERATION = 1.0  # m/s^2
EPSILON = 1e-9


@dataclass
class config:
    id: int
    position: Sequence[float]
    capacity: float  # time budget of the route in seconds
    max_velocity: float = DEFAULT_MAX_VELOCITY  # m/s
    max_acceleration: float = DEFAULT_MAX_ACCELERATION  # m/s^2


@dataclass
class BidInformation:
    y: float  # winning bid
    z: int  # winning agent
    t: float  # timestamp
    j: int  # task index
    k: int  # sender id


def same_bid(a, b) -> bool:
    """Bid equality with tolerance, also for infinite bids."""
    return a == b or abs(a - b) <= EPSILON


# --- Kinematics and distances ---------------------------------------------------------


def distanceToCost(dist, max_velocity=DEFAULT_MAX_VELOCITY, max_acceleration=DEFAULT_MAX_ACCELERATION):
    """Rest-to-rest travel time over ``dist`` (trapezoidal velocity profile)."""
    if dist <= 0:
        return 0.0
    if not math.isfinite(dist):
        return math.inf
    # Distance needed to accelerate to max_velocity and brake again
    d_a = (max_velocity**2) / max_acceleration
    if dist < d_a:  # triangular profile, max_velocity is never reached
        return 2.0 * math.sqrt(dist / max_acceleration)
    return dist / max_velocity + max_velocity / max_acceleration


def getDistance(start, end, environment=None):
    """Travel distance, around restricted areas when an environment is given."""
    if environment is None:
        return math.dist(start, end)
    return environment.distance(start, end)


def getTravelCost(start, end, environment=None, max_velocity=DEFAULT_MAX_VELOCITY, max_acceleration=DEFAULT_MAX_ACCELERATION):
    return distanceToCost(getDistance(start, end, environment), max_velocity, max_acceleration)


def getTimeDiscountedReward(cost, Lambda, task: TrajectoryTask, agent_capacity):
    """Reward of ``task`` when it is started at time ``cost``, in (0, reward]."""
    tau = cost / agent_capacity if agent_capacity > 0 else 1.0
    tau = min(max(tau, EPSILON), 1.0)
    return (Lambda**tau) * task.reward


class CostModel:
    """Travel and execution times of one agent, with memoized travel times."""

    def __init__(self, environment=None, max_velocity=DEFAULT_MAX_VELOCITY, max_acceleration=DEFAULT_MAX_ACCELERATION):
        if max_velocity <= 0 or max_acceleration <= 0:
            raise ValueError("max_velocity and max_acceleration must be positive")
        self.environment = environment
        self.max_velocity = max_velocity
        self.max_acceleration = max_acceleration
        self._travel_times: dict = {}

    def travel_time(self, start, end) -> float:
        key = (start, end)
        result = self._travel_times.get(key)
        if result is None:
            result = distanceToCost(getDistance(start, end, self.environment), self.max_velocity, self.max_acceleration)
            self._travel_times[key] = result
        return result

    def execution_time(self, task) -> float:
        return distanceToCost(task.length, self.max_velocity, self.max_acceleration) + task.duration


def endpoints(task, reverse: bool):
    """(entry, exit) of ``task`` when traversed forwards or reversed."""
    if reverse:
        return task.end, task.start
    return task.start, task.end


def oriented(task, reverse: bool):
    """``task`` itself, or a reversed copy of it."""
    return task.reversed() if reverse else task


def has_deadline(task) -> bool:
    # A task only has a hard time window when end_time is set (>0)
    return task.end_time > 0


@dataclass
class RouteState:
    """The state of a route after executing a prefix of its tasks."""

    time: float = 0.0  # current time (travel + execution + waiting)
    reward: float = 0.0  # accumulated time-discounted reward
    position: tuple = None  # current position (exit of the last task)
    deadline_violations: int = 0


def advance(state: RouteState, task, reverse: bool, cost_model: CostModel, Lambda: float, capacity: float):
    """Execute ``task`` after ``state``. Returns the new state and the start time of the task."""
    entry, exit_point = endpoints(task, reverse)
    start = state.time + cost_model.travel_time(state.position, entry)
    if task.start_time > 0 and start < task.start_time:
        start = task.start_time  # wait for the earliest start
    violations = state.deadline_violations
    if has_deadline(task) and start > task.end_time:
        violations += 1
    reward = state.reward + getTimeDiscountedReward(start, Lambda, task, capacity)
    finish = start + cost_model.execution_time(task)
    return RouteState(finish, reward, exit_point, violations), start


class Insertion(NamedTuple):
    feasible: bool  # no deadline violated and the route time within the capacity
    reward: float  # time-discounted reward of the new route
    cost: float  # total time of the new route (inf when infeasible)
    start: float | None  # start time of the inserted task


@dataclass
class RouteEvaluation:
    reward: float  # sum of the time-discounted rewards
    cost: float  # total time of the route including the return to the start position
    start_times: list  # start time of every task on the route
    deadline_violations: int
    feasible: bool  # no deadline violated and cost within capacity


def finish_route(state: RouteState, home, cost_model: CostModel, capacity: float, start_times):
    cost = state.time + cost_model.travel_time(state.position, home) if start_times else 0.0
    feasible = state.deadline_violations == 0 and cost <= capacity + EPSILON
    return RouteEvaluation(state.reward, cost, start_times, state.deadline_violations, feasible)


def evaluate_route(position, legs: Iterable, cost_model: CostModel, capacity: float, Lambda: float) -> RouteEvaluation:
    """Evaluate a route starting and ending at ``position``; ``legs`` are ``(task, reversed)`` pairs."""
    state = RouteState(position=position)
    start_times = []
    for task, reverse in legs:
        state, start = advance(state, task, reverse, cost_model, Lambda, capacity)
        start_times.append(start)
    return finish_route(state, position, cost_model, capacity, start_times)


def _evaluate_tasks(position, task_list, environment, capacity, Lambda, max_velocity, max_acceleration):
    cost_model = CostModel(environment, max_velocity, max_acceleration)
    return evaluate_route(position, ((task, False) for task in task_list), cost_model, capacity, Lambda)


# --- Evaluation helpers for routes of (already oriented) tasks -------------------------


def getTotalTravelCost(position, task_list, environment=None, max_velocity=DEFAULT_MAX_VELOCITY, max_acceleration=DEFAULT_MAX_ACCELERATION):
    """Total time of the route (travel, execution, waiting and the return to ``position``)."""
    return _evaluate_tasks(position, task_list, environment, math.inf, 1.0, max_velocity, max_acceleration).cost


def calculatePathReward(
    position, task_list, environment, agent_capacity, Lambda=0.95, max_velocity=DEFAULT_MAX_VELOCITY, max_acceleration=DEFAULT_MAX_ACCELERATION
):
    return _evaluate_tasks(position, task_list, environment, agent_capacity, Lambda, max_velocity, max_acceleration).reward


def countTimeWindowViolations(position, task_list, environment=None, max_velocity=DEFAULT_MAX_VELOCITY, max_acceleration=DEFAULT_MAX_ACCELERATION):
    """Number of tasks on the route that start after their deadline."""
    return _evaluate_tasks(position, task_list, environment, math.inf, 1.0, max_velocity, max_acceleration).deadline_violations


def getArrivalTimes(position, task_list, environment=None, max_velocity=DEFAULT_MAX_VELOCITY, max_acceleration=DEFAULT_MAX_ACCELERATION):
    """Start time of every task on the route."""
    return _evaluate_tasks(position, task_list, environment, math.inf, 1.0, max_velocity, max_acceleration).start_times


def getTotalPathLength(position, task_list, environment=None):
    """Distance travelled on the route, including the tasks and the return to ``position``."""
    if len(task_list) == 0:
        return 0.0
    total = getDistance(position, task_list[0].start, environment)
    for previous, task in zip(task_list, task_list[1:]):
        total += getDistance(previous.end, task.start, environment)
    total += sum(task.length for task in task_list)
    return total + getDistance(task_list[-1].end, position, environment)


def getTotalTaskLength(task_list):
    return sum(task.length for task in task_list)


def _travel_leg(start, end, environment):
    if environment is None:
        return [tuple(start), tuple(end)]
    return [tuple(p) for p in environment.path(start, end)]


def _extend(path, points):
    for point in points:
        if not path or path[-1] != point:
            path.append(point)


def getTravelPath(position, assigned_tasks, environment=None):
    """The full route as coordinates, plus its travel legs and task trajectories.

    ``travel_paths`` holds every leg between tasks, including the leg from the
    start position to the first task and the return leg to the start position.
    """
    full_path, travel_paths, task_paths = [], [], []
    if len(assigned_tasks) == 0:
        return full_path, travel_paths, task_paths
    position = tuple(position)
    previous = position
    for task in assigned_tasks:
        leg = _travel_leg(previous, task.start, environment)
        travel_paths.append(leg)
        _extend(full_path, leg)
        coords = task.coords
        task_paths.append(coords)
        _extend(full_path, coords)
        previous = task.end
    leg = _travel_leg(previous, position, environment)
    travel_paths.append(leg)
    _extend(full_path, leg)
    return full_path, travel_paths, task_paths


# --- Shared agent state ----------------------------------------------------------------


class BundleResult:
    """The state an agent computed in its bundle building phase (possibly in another process)."""

    def __init__(self, agent: "AllocationAgent"):
        self.id = agent.id
        self.state = {name: getattr(agent, name) for name in agent.result_fields}

    def __getattr__(self, name):
        try:
            return self.__dict__["state"][name]
        except KeyError:
            raise AttributeError(name) from None


def _as_coordinate(state) -> tuple:
    if state is None:
        raise ValueError("The initial state of an agent cannot be None")
    if isinstance(state, shapely.Point):
        return (float(state.x), float(state.y))
    coords = np.asarray(state, dtype=float).ravel()
    if coords.size < 2:
        raise ValueError(f"Invalid agent position: {state!r}")
    return (float(coords[0]), float(coords[1]))


def _task_array(tasks) -> np.ndarray:
    tasks = [] if tasks is None else list(tasks)
    array = np.empty(len(tasks), dtype=object)
    array[:] = tasks
    return array


class AllocationAgent:
    """State shared by the allocation algorithms.

    ``tasks`` are shared between agents and never modified: the direction in
    which this agent executes task ``j`` is ``reversed[j]``.
    """

    # fields an agent returns from its bundle building phase
    result_fields = ("bundle", "path", "reversed", "winning_agents", "winning_bids", "times")
    initial_bid = 0.0
    default_Lambda = 0.99

    def __init__(
        self,
        state,
        id,
        environment=None,
        number_of_agents=None,
        capacity=None,
        tasks=None,
        color=None,
        point_estimation=False,
        max_velocity=DEFAULT_MAX_VELOCITY,
        max_acceleration=DEFAULT_MAX_ACCELERATION,
        Lambda=None,
        agent_ids=None,
    ):
        if capacity is None:
            raise ValueError("The capacity of an agent cannot be None")
        self.id = id
        self.state = _as_coordinate(state)
        self.capacity = capacity
        self.environment = environment
        self.max_velocity = max_velocity
        self.max_acceleration = max_acceleration
        self.cost_model = CostModel(environment, max_velocity, max_acceleration)
        self.Lambda = self.default_Lambda if Lambda is None else Lambda
        self.use_single_point_estimation = point_estimation
        rng = np.random.default_rng(abs(hash(id)) % (2**32))
        self.color = tuple(rng.uniform(0, 1, 3)) if color is None else color

        self.tasks = _task_array(tasks)
        self.task_num = len(self.tasks)
        self.execution_times = [self.cost_model.execution_time(task) for task in self.tasks]
        self.reversed = np.zeros(self.task_num, dtype=bool)
        self.winning_agents = np.full(self.task_num, -1, dtype=np.int64)  # -1 = no winner
        self.winning_bids = np.full(self.task_num, self.initial_bid, dtype=np.float64)
        self.bundle: list[int] = []  # tasks in the order they were added
        self.path: list[int] = []  # tasks in the order they are executed
        self.times: list[float] = []  # start time of every task on the path

        if agent_ids is None:
            agent_ids = range(number_of_agents or 0)
        now = time.monotonic()
        self.timestamps = dict.fromkeys(agent_ids, now)
        self.timestamps[self.id] = now

        # tasks that were lost too often are not bid on again (guarantees termination)
        self.removal_list = np.zeros(self.task_num, dtype=np.int64)
        self.removal_threshold = 5

    # --- tasks and paths

    def add_tasks(self, tasks):
        tasks = _task_array(tasks)
        n = len(tasks)
        self.tasks = np.concatenate([self.tasks, tasks])
        self.task_num = len(self.tasks)
        self.execution_times += [self.cost_model.execution_time(task) for task in tasks]
        self.reversed = np.concatenate([self.reversed, np.zeros(n, dtype=bool)])
        self.winning_agents = np.concatenate([self.winning_agents, np.full(n, -1, dtype=np.int64)])
        self.winning_bids = np.concatenate([self.winning_bids, np.full(n, self.initial_bid, dtype=np.float64)])
        self.removal_list = np.concatenate([self.removal_list, np.zeros(n, dtype=np.int64)])

    def path_legs(self, path=None):
        return [(self.tasks[j], bool(self.reversed[j])) for j in (self.path if path is None else path)]

    def getPathTasks(self) -> list:
        """The tasks on the path, in execution order and direction."""
        return [oriented(task, reverse) for task, reverse in self.path_legs()]

    def evaluate(self, path=None) -> RouteEvaluation:
        return evaluate_route(self.state, self.path_legs(path), self.cost_model, self.capacity, self.Lambda)

    def refresh_times(self):
        self.times = self.evaluate().start_times

    def prefix_states(self) -> list[RouteState]:
        """``states[n]`` is the route state after the first ``n`` tasks of the path."""
        states = [RouteState(position=self.state)]
        for task, reverse in self.path_legs():
            states.append(advance(states[-1], task, reverse, self.cost_model, self.Lambda, self.capacity)[0])
        return states

    def evaluate_insertion(self, prefix: list[RouteState], n: int, j: int, reverse: bool) -> "Insertion":
        """Evaluate the path with task ``j`` inserted at position ``n`` (in direction ``reverse``).

        Same result as :func:`evaluate_route` on the new path, but only the part of the route
        after the insertion is evaluated. This is the inner loop of the allocation algorithms.
        """
        state = prefix[n]
        now, reward, position = state.time, state.reward, state.position
        if state.deadline_violations:  # the route before the insertion is already infeasible
            return Insertion(False, reward, math.inf, None)
        travel_time = self.cost_model.travel_time
        execution_times = self.execution_times
        tasks, reversed_ = self.tasks, self.reversed
        capacity, Lambda = self.capacity, self.Lambda
        limit = capacity + EPSILON
        start_j = None
        for k in (j, *self.path[n:]):
            task = tasks[k]
            if (reverse if k == j else reversed_[k]):
                entry, exit_point = task.end, task.start
            else:
                entry, exit_point = task.start, task.end
            start = now + travel_time(position, entry)
            start = max(start, task.start_time)  # wait for the earliest start
            if task.end_time > 0 and start > task.end_time:
                return Insertion(False, reward, math.inf, start_j)  # deadline violated
            if start_j is None:
                start_j = start
            tau = min(max(start / capacity, EPSILON), 1.0) if capacity > 0 else 1.0
            reward += (Lambda**tau) * task.reward
            now = start + execution_times[k]
            if now > limit:
                return Insertion(False, reward, math.inf, start_j)  # capacity exceeded
            position = exit_point
        cost = now + travel_time(position, self.state)
        return Insertion(cost <= limit, reward, cost, start_j)

    def orientations(self, j):
        task = self.tasks[j]
        if self.use_single_point_estimation or task.start == task.end:
            return (False,)
        return (False, True)

    def candidate_tasks(self):
        in_bundle = set(self.bundle)
        return [j for j in range(self.task_num) if j not in in_bundle and self.removal_list[j] <= self.removal_threshold]

    # --- communication

    def send_message(self):
        return self.winning_bids.tolist(), self.winning_agents.tolist(), dict(self.timestamps)

    def update_timestamps(self, messages: dict):
        """Update the time of the latest information about every agent (CBBA)."""
        now = time.monotonic()
        for agent_id in set(self.timestamps).union(*(m[2].keys() for m in messages.values())):
            if agent_id in messages or agent_id == self.id:
                self.timestamps[agent_id] = now
            else:
                received = [m[2][agent_id] for m in messages.values() if agent_id in m[2]]
                if received:
                    self.timestamps[agent_id] = max([self.timestamps.get(agent_id, 0.0), *received])

    def update_bundle_result(self, result: BundleResult):
        if result.id == self.id:
            for name, value in result.state.items():
                setattr(self, name, value)

    def snapshot(self):
        """The allocation state of the agent, used to detect convergence."""
        return (
            tuple(self.bundle),
            tuple(self.path),
            self.reversed.tobytes(),
            self.winning_agents.tobytes(),
            self.winning_bids.tobytes(),
            self.removal_list.tobytes(),
        )
