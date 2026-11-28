import numpy as np
import pytest
import shapely

from trajallocpy import Agent, CoverageProblem, Experiment, Task

BOUNDARY = shapely.geometry.Polygon([(0, 0), (100, 0), (100, 100), (0, 100)])
OBSTACLES = shapely.geometry.MultiPolygon([shapely.geometry.box(20, 20, 40, 40)])
SEGMENTS = [
    [(10, 10), (15, 15)],
    [(50, 30), (70, 35)],
    [(30, 70), (45, 85)],
    [(85, 15), (90, 25)],
    [(20, 55), (35, 60)],
]


def line(*points):
    return shapely.geometry.LineString(points)


def make_problem(window_mode="none", n_agents=3, capacity=2000, seed=42, obstacles=True):
    tasks = []
    for tid, seg in enumerate(SEGMENTS):
        windowed = window_mode == "all" or (window_mode == "mixed" and tid % 2 == 0)
        tasks.append(Task.TrajectoryTask(tid, line(*seg), reward=100, end_time=500.0 if windowed else 0.0))
    cp = CoverageProblem.CoverageProblem(tasks, BOUNDARY, OBSTACLES if obstacles else None)
    rng = np.random.default_rng(seed)
    agents = [Agent.config(aid, tuple(cp.generate_random_point_in_problem(rng).coords[0]), capacity, max_velocity=10) for aid in range(n_agents)]
    return cp, agents


def solve(cp, agents, algorithm="CBBA", **kwargs):
    solve_kwargs = {k: kwargs.pop(k) for k in ("parallel", "max_iterations") if k in kwargs}
    runner = Experiment.Runner(coverage_problem=cp, agents=agents, algorithm=algorithm, **kwargs)
    assert runner.solve(**solve_kwargs), "the allocation did not converge"
    runner.evaluateSolution(show=False)
    return runner


def assert_consistent(runner):
    """A converged allocation: every task held at most once, all agents agree on the winners, all constraints met."""
    held = [j for robot in runner.robot_list.values() for j in robot.path]
    assert len(held) == len(set(held)), f"a task is held by more than one agent: {held}"
    winners = np.array([robot.winning_agents for robot in runner.robot_list.values()])
    assert (winners == winners[0]).all(), f"the agents disagree on the winners:\n{winners}"
    for robot in runner.robot_list.values():
        for j in robot.path:
            assert winners[0][j] == robot.id
        evaluation = robot.evaluate()
        assert evaluation.feasible
        assert evaluation.cost <= robot.capacity + 1e-6
    assert runner.time_window_violations == 0


@pytest.fixture(autouse=True)
def no_files_in_cwd(tmp_path, monkeypatch):
    """The library must not write files unless asked to."""
    monkeypatch.chdir(tmp_path)
    yield
    assert list(tmp_path.iterdir()) == []
