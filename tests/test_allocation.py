"""The allocation algorithms and the experiment runner."""

import json

import numpy as np
import pytest
import shapely
from conftest import BOUNDARY, assert_consistent, line, make_problem, solve

from trajallocpy import ACBBA, Agent, CoverageProblem, Experiment, Task

ALGORITHMS = ["CBBA", "PI", "ACBBA"]


@pytest.mark.parametrize("algorithm", ALGORITHMS)
@pytest.mark.parametrize("window_mode", ["none", "all", "mixed"])
def test_allocation_is_consistent(algorithm, window_mode):
    cp, agents = make_problem(window_mode)
    runner = solve(cp, agents, algorithm)
    assert_consistent(runner)
    assert runner.allocated_tasks == cp.getNumberOfTasks()  # feasible instance: everything gets allocated


@pytest.mark.parametrize("algorithm", ALGORITHMS)
def test_multi_hop_communication(algorithm):
    """Agents on a line only talk to their neighbors; information must still propagate."""
    cp, agents = make_problem(n_agents=5, seed=3)
    n = len(agents)
    graph = np.eye(n) + np.eye(n, k=1) + np.eye(n, k=-1)
    runner = solve(cp, agents, algorithm, communication_graph=graph)
    assert_consistent(runner)


@pytest.mark.parametrize("algorithm", ALGORITHMS)
def test_randomized_instances_are_consistent(algorithm):
    rng = np.random.default_rng(1)
    for _ in range(8):
        tasks = []
        for tid in range(int(rng.integers(3, 9))):
            a = rng.uniform(5, 95, 2)
            deadline = float(rng.uniform(20, 120)) if rng.random() < 0.4 else 0.0
            tasks.append(Task.TrajectoryTask(tid, line(a, np.clip(a + rng.uniform(-15, 15, 2), 0, 100)), reward=float(rng.uniform(10, 100)), end_time=deadline))
        cp = CoverageProblem.CoverageProblem(tasks, BOUNDARY, None)
        agents = [Agent.config(i, tuple(rng.uniform(0, 100, 2)), float(rng.uniform(60, 400)), max_velocity=float(rng.uniform(2, 10))) for i in range(int(rng.integers(2, 5)))]
        assert_consistent(solve(cp, agents, algorithm))


def test_cbba_bids_are_diminishing_within_bundle():
    cp, agents = make_problem("mixed")
    runner = solve(cp, agents, "CBBA")
    for robot in runner.robot_list.values():
        bids = [robot.winning_bids[t] for t in robot.bundle]
        assert all(later <= earlier + 1e-9 for earlier, later in zip(bids, bids[1:])), bids


@pytest.mark.parametrize("algorithm", ALGORITHMS)
def test_unreachable_windowed_task_is_left_unassigned(algorithm):
    reachable = Task.TrajectoryTask(0, line((48, 48), (52, 52)), reward=100)
    unreachable = Task.TrajectoryTask(1, line((95, 95), (99, 99)), reward=100, end_time=0.001)
    cp = CoverageProblem.CoverageProblem([reachable, unreachable], BOUNDARY, None)
    runner = solve(cp, [Agent.config(0, (1.0, 1.0), 2000, max_velocity=10)], algorithm)
    assert runner.robot_list[0].path == [0]
    assert runner.time_window_violations == 0


@pytest.mark.parametrize("algorithm", ALGORITHMS)
def test_agent_kinematics_are_used(algorithm):
    task = Task.TrajectoryTask(0, line((50, 0), (60, 0)))
    costs = []
    for velocity in (1, 50):
        cp = CoverageProblem.CoverageProblem([task], BOUNDARY, None)
        runner = solve(cp, [Agent.config(0, (0.0, 0.0), 10_000, max_velocity=velocity)], algorithm)
        costs.append(runner.robot_list[0].evaluate().cost)
    assert costs[1] < costs[0] / 2


@pytest.mark.parametrize("parallel", [False, True])
@pytest.mark.parametrize("algorithm", ALGORITHMS)
def test_task_direction_is_kept(algorithm, parallel):
    """The direction chosen for a task is used, also when bundles are built in worker processes.

    Agent 0 at x=95 should run task 0 right-to-left and then task 1 (near x=0) right-to-left.
    """
    tasks = [
        Task.TrajectoryTask(0, line((10, 0), (90, 0))),
        Task.TrajectoryTask(1, line((2, 0), (5, 0))),
        Task.TrajectoryTask(2, line((40, 99), (60, 99))),
    ]
    cp = CoverageProblem.CoverageProblem(tasks, BOUNDARY, None)
    agents = [Agent.config(0, (95.0, 0.0), 10_000), Agent.config(1, (50.0, 95.0), 10_000)]
    runner = solve(cp, agents, algorithm, parallel=parallel)
    for robot in runner.robot_list.values():
        # the exported route, the evaluation and the stored directions agree
        oriented = robot.getPathTasks()
        assert [t.start for t in oriented] == [runner.transport[robot.id][i][-1] for i in range(len(oriented))]
        expected = Agent.getTotalTravelCost(robot.state, oriented, None, robot.max_velocity, robot.max_acceleration)
        assert robot.evaluate().cost == pytest.approx(expected)
    if algorithm != "PI":  # PI minimizes the round trip time, for which a single task's direction is a tie
        route = runner.robot_list[0].getPathTasks()
        assert [(t.id, t.start, t.end) for t in route] == [(0, (90.0, 0.0), (10.0, 0.0)), (1, (5.0, 0.0), (2.0, 0.0))]
        assert runner.routes[0][:3] == [(95.0, 0.0), (90.0, 0.0), (10.0, 0.0)]


def test_parallel_matches_serial():
    cp, agents = make_problem("mixed", n_agents=4)
    serial = solve(cp, agents, "CBBA")
    parallel = solve(cp, agents, "CBBA", parallel=True)
    assert [r.path for r in serial.robot_list.values()] == [r.path for r in parallel.robot_list.values()]


@pytest.mark.parametrize("algorithm", ALGORITHMS)
def test_capacity_skips_unaffordable_task_but_takes_affordable_one(algorithm):
    far = Task.TrajectoryTask(0, line((0, 100), (100, 100)), reward=1000)
    near = Task.TrajectoryTask(1, line((1, 0), (2, 0)), reward=1)
    cp = CoverageProblem.CoverageProblem([far, near], BOUNDARY, None)
    runner = solve(cp, [Agent.config(0, (0.0, 0.0), 30)], algorithm)
    assert runner.robot_list[0].path == [1]
    assert runner.robot_list[0].evaluate().cost <= 30


@pytest.mark.parametrize("algorithm", ALGORITHMS)
def test_arbitrary_agent_ids(algorithm):
    cp, agents = make_problem()
    agents = [Agent.config(10 * a.id + 7, a.position, a.capacity, a.max_velocity) for a in agents]
    runner = solve(cp, agents, algorithm)
    assert sorted(runner.robot_list) == [7, 17, 27]
    assert_consistent(runner)


def test_invalid_runner_arguments():
    cp, agents = make_problem()
    with pytest.raises(ValueError, match="Unknown algorithm"):
        Experiment.Runner(cp, agents, algorithm="nope")
    with pytest.raises(ValueError, match="unique"):
        Experiment.Runner(cp, [agents[0], agents[0]])
    with pytest.raises(ValueError, match="shape"):
        Experiment.Runner(cp, agents, communication_graph=np.ones((2, 2)))


@pytest.mark.parametrize("algorithm", ALGORITHMS)
def test_add_tasks_and_resolve(algorithm):
    cp, agents = make_problem()
    runner = solve(cp, agents, algorithm)
    runner.add_tasks([Task.TrajectoryTask(5, line((60, 60), (65, 65)), reward=100)])
    assert runner.solve()
    runner.evaluateSolution(show=False)
    assert_consistent(runner)
    assert runner.allocated_tasks == 6


@pytest.mark.parametrize("algorithm", ALGORITHMS)
def test_point_tasks_can_be_allocated(algorithm):
    tasks = [Task.PointTask(0, shapely.Point(10, 10)), Task.PointTask(1, shapely.Point(90, 90), duration=3)]
    cp = CoverageProblem.CoverageProblem(tasks, BOUNDARY, None)
    runner = solve(cp, [Agent.config(0, (0.0, 0.0), 1000), Agent.config(1, (100.0, 100.0), 1000)], algorithm)
    assert_consistent(runner)
    assert runner.robot_list[0].path == [0]
    assert runner.robot_list[1].path == [1]


def test_export_writes_routes(tmp_path):
    cp, agents = make_problem()
    out = tmp_path / "out"
    runner = solve(cp, agents, "CBBA", export_directory=str(out))
    for name in ("routes", "transport", "tasks"):
        data = json.loads((out / f"{name}.json").read_text())
        assert sorted(data) == ["0", "1", "2"]
    assert len(runner.routes[0]) > 0
    for path in out.iterdir():
        path.unlink()
    out.rmdir()


def test_acbba_async_interface():
    tasks = [Task.TrajectoryTask(0, line((1, 1), (2, 2)), reward=10)]
    a = ACBBA.agent(shapely.Point(0, 0), 0, capacity=1000, tasks=tasks)
    b = ACBBA.agent(shapely.Point(3, 3), 1, capacity=1000, tasks=tasks)
    a.build_bundle()
    b.build_bundle()
    rebroadcast = b.update_task_async(a.send_message())
    assert len(rebroadcast) == 1
    a.update_task_async(b.send_message())
    assert a.winning_agents[0] == b.winning_agents[0]
    assert (a.path == [0]) != (b.path == [0])
