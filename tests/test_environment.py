"""Obstacle-aware distances (extremitypathfinder) and the coverage problem."""

import math

import numpy as np
import pytest
import shapely
from conftest import BOUNDARY, OBSTACLES, assert_consistent, line, solve

from trajallocpy import Agent, CoverageProblem, Task
from trajallocpy.Environment import TravelEnvironment


def _wall_environment():
    wall = shapely.geometry.MultiPolygon([shapely.geometry.Polygon([(4, 2), (6, 2), (6, 10), (4, 10)])])
    return TravelEnvironment(shapely.geometry.Polygon([(0, 0), (10, 0), (10, 10), (0, 10)]), wall)


def test_routes_around_obstacles():
    env = _wall_environment()
    start, goal = (2.0, 5.0), (8.0, 5.0)
    assert env.distance(start, goal) == pytest.approx(math.dist(start, (4, 2)) + 2 + math.dist((6, 2), goal))
    path = env.path(start, goal)
    assert path[0] == start
    assert path[-1] == goal


def test_precompute_matches_single_queries():
    env = _wall_environment()
    points = [(1.0, 1.0), (2.0, 8.0), (8.0, 8.0), (9.0, 1.0)]
    env.precompute(points)
    single = _wall_environment()
    for a in points:
        for b in points:
            assert env.distance(a, b) == pytest.approx(single.distance(a, b))


def test_off_map_points_fall_back_to_euclidean():
    env = _wall_environment()
    inside_wall = (5.0, 5.0)
    with pytest.warns(UserWarning, match="outside the search area or inside a restricted area"):
        env.precompute([(1.0, 1.0), inside_wall])
    assert env.distance((1.0, 1.0), inside_wall) == pytest.approx(math.dist((1.0, 1.0), inside_wall))
    assert env.path((1.0, 1.0), inside_wall) == [(1.0, 1.0), inside_wall]


def test_routes_avoid_restricted_areas():
    tasks = [Task.TrajectoryTask(0, line((10, 30), (12, 30))), Task.TrajectoryTask(1, line((50, 30), (52, 30)))]
    cp = CoverageProblem.CoverageProblem(tasks, BOUNDARY, OBSTACLES)
    assert Agent.getDistance((12.0, 30.0), (50.0, 30.0), cp.environment) > 38.0
    runner = solve(cp, [Agent.config(0, (5.0, 30.0), 10_000)])
    assert_consistent(runner)
    assert runner.robot_list[0].path in ([0, 1], [1, 0])
    route = shapely.geometry.LineString(runner.routes[0])
    assert not route.crosses(OBSTACLES)
    assert route.intersection(OBSTACLES.buffer(-1e-6)).is_empty


def test_environment_is_shared_between_agents():
    cp = CoverageProblem.CoverageProblem([Task.TrajectoryTask(0, line((1, 1), (2, 2)))], BOUNDARY, OBSTACLES)
    runner = solve(cp, [Agent.config(0, (5.0, 5.0), 1000), Agent.config(1, (90.0, 90.0), 1000)])
    assert len({id(r.environment) for r in runner.robot_list.values()}) == 1


def test_random_points_are_free_and_reproducible():
    cp = CoverageProblem.CoverageProblem([], BOUNDARY, OBSTACLES)
    first = [cp.generate_random_point_in_problem(np.random.default_rng(5)) for _ in range(3)]
    assert len({(p.x, p.y) for p in first}) == 1
    rng = np.random.default_rng(1)
    for _ in range(200):
        p = cp.generate_random_point_in_problem(rng)
        assert BOUNDARY.contains(p)
        assert not OBSTACLES.contains(p)


def test_random_point_without_free_space_raises():
    cp = CoverageProblem.CoverageProblem([], BOUNDARY, shapely.geometry.MultiPolygon([BOUNDARY.buffer(1)]))
    with pytest.raises(ValueError, match="No free point"):
        cp.generate_random_point_in_problem(max_attempts=50)
    with pytest.raises(ValueError, match="search area is required"):
        CoverageProblem.CoverageProblem([], None, None).generate_random_point_in_problem()
