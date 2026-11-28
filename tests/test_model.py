"""The cost/route model: kinematics, rewards, time windows, capacity."""

import math

import numpy as np
import pytest
import shapely
from conftest import line

from trajallocpy import CBBA, Agent, Task


def test_reverse_is_involution_and_consistent():
    task = Task.TrajectoryTask(0, line((0, 0), (1, 2), (3, 4)))
    original = task.coords
    task.reverse()
    assert task.start == task.coords[0] == (3.0, 4.0)
    assert task.end == task.coords[-1] == (0.0, 0.0)
    assert task.coords == original[::-1]
    task.reverse()
    assert task.coords == original


def test_reversed_returns_copy():
    task = Task.TrajectoryTask(0, line((0, 0), (1, 0)), reward=5, end_time=3)
    flipped = task.reversed()
    assert (flipped.start, flipped.end) == (task.end, task.start)
    assert (flipped.reward, flipped.end_time, flipped.length) == (5, 3, task.length)
    assert task.start == (0.0, 0.0)


def test_travel_time_profile():
    v, a = 3.0, 1.0
    assert Agent.distanceToCost(0, v, a) == 0
    assert Agent.distanceToCost(4, v, a) == pytest.approx(2 * math.sqrt(4 / a))  # triangular profile
    assert Agent.distanceToCost(100, v, a) == pytest.approx(100 / v + v / a)  # trapezoidal profile
    d_a = v**2 / a  # both profiles meet at d_a
    assert Agent.distanceToCost(d_a - 1e-9, v, a) == pytest.approx(Agent.distanceToCost(d_a, v, a))
    assert Agent.distanceToCost(math.inf, v, a) == math.inf
    assert Agent.distanceToCost(50, 10, 1) < Agent.distanceToCost(50, 3, 1)


def test_task_duration_matches_cost_model():
    task = Task.TrajectoryTask(0, line((0, 0), (2, 0)), duration=7)
    assert task.getDuration(3, 1) == pytest.approx(2 * math.sqrt(2) + 7)
    assert Agent.CostModel(None, 3, 1).execution_time(task) == pytest.approx(task.getDuration(3, 1))


def test_time_discounted_reward_is_bounded_and_monotone():
    task = Task.TrajectoryTask(0, line((0, 0), (1, 0)), reward=100)
    r0 = Agent.getTimeDiscountedReward(0.0, 0.99, task, 1000)
    r_mid = Agent.getTimeDiscountedReward(500.0, 0.99, task, 1000)
    r_far = Agent.getTimeDiscountedReward(5000.0, 0.99, task, 1000)
    assert math.isfinite(r0)
    assert 0 < r_far <= r_mid <= r0 <= task.reward


def test_route_evaluation_waits_and_counts_everything():
    cost_model = Agent.CostModel(None, max_velocity=1, max_acceleration=1)
    task = Task.TrajectoryTask(0, line((10, 0), (20, 0)), start_time=100, duration=5)
    evaluation = Agent.evaluate_route((0.0, 0.0), [(task, False)], cost_model, capacity=1000, Lambda=0.99)
    travel_to, traverse, travel_back = cost_model.travel_time((0.0, 0.0), (10.0, 0.0)), Agent.distanceToCost(10, 1, 1), cost_model.travel_time((20.0, 0.0), (0.0, 0.0))
    assert travel_to < 100
    assert evaluation.start_times == [100]  # waited for the earliest start
    assert evaluation.cost == pytest.approx(100 + traverse + 5 + travel_back)
    assert evaluation.feasible


def test_route_evaluation_deadlines_and_capacity():
    cost_model = Agent.CostModel()
    task = Task.TrajectoryTask(0, line((50, 0), (60, 0)), end_time=1)
    assert Agent.evaluate_route((0.0, 0.0), [(task, False)], cost_model, 1000, 0.99).deadline_violations == 1
    task = Task.TrajectoryTask(0, line((50, 0), (60, 0)))
    evaluation = Agent.evaluate_route((0.0, 0.0), [(task, False)], cost_model, 10, 0.99)
    assert evaluation.deadline_violations == 0
    assert not evaluation.feasible  # the route takes longer than the capacity


def test_incremental_insertion_matches_full_evaluation():
    rng = np.random.default_rng(0)
    for _ in range(25):
        tasks = []
        for tid in range(6):
            a = rng.uniform(0, 100, 2)
            tasks.append(
                Task.TrajectoryTask(
                    tid,
                    line(a, a + rng.uniform(-15, 15, 2)),
                    reward=float(rng.uniform(1, 100)),
                    start_time=float(rng.uniform(0, 60)) if rng.random() < 0.3 else 0.0,
                    end_time=float(rng.uniform(60, 300)) if rng.random() < 0.3 else 0.0,
                    duration=float(rng.uniform(0, 5)),
                )
            )
        agent = CBBA.agent(state=tuple(rng.uniform(0, 100, 2)), id=0, capacity=float(rng.uniform(200, 800)), tasks=tasks, max_velocity=4)
        agent.path = [0, 1, 2]
        agent.reversed[:] = rng.random(6) < 0.5
        if not agent.evaluate().feasible:
            continue
        prefix = agent.prefix_states()
        for j in (3, 4, 5):
            for n in range(4):
                for rev in (False, True):
                    fast = agent.evaluate_insertion(prefix, n, j, rev)
                    path = agent.path[:]
                    path.insert(n, j)
                    saved, agent.reversed[j] = agent.reversed[j], rev
                    reference = agent.evaluate(path)
                    agent.reversed[j] = saved
                    assert fast.feasible == reference.feasible
                    if reference.feasible:
                        assert fast.reward == pytest.approx(reference.reward, rel=1e-12)
                        assert fast.cost == pytest.approx(reference.cost, rel=1e-12)
                        assert fast.start == pytest.approx(reference.start_times[n], rel=1e-12)


def test_travel_path_includes_return_leg_and_has_no_duplicate_points():
    tasks = [Task.TrajectoryTask(0, line((10, 0), (20, 0))), Task.TrajectoryTask(1, line((20, 0), (30, 0)))]
    full, legs, task_paths = Agent.getTravelPath((0.0, 0.0), tasks)
    assert full == [(0.0, 0.0), (10.0, 0.0), (20.0, 0.0), (30.0, 0.0), (0.0, 0.0)]
    assert legs[0] == [(0.0, 0.0), (10.0, 0.0)]
    assert legs[-1] == [(30.0, 0.0), (0.0, 0.0)]
    assert len(legs) == 3
    assert task_paths == [tasks[0].coords, tasks[1].coords]
    assert Agent.getTotalPathLength((0.0, 0.0), tasks) == pytest.approx(60)


def test_point_task():
    task = Task.PointTask(0, shapely.Point(5, 5), duration=2)
    assert task.start == task.end == (5.0, 5.0)
    assert task.reversed() is task
    assert Agent.CostModel().execution_time(task) == 2
