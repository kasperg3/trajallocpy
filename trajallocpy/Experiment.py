import json
import logging
import os
import timeit
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from trajallocpy import ACBBA, CBBA, PI, Agent, CoverageProblem

logger = logging.getLogger(__name__)

ALGORITHMS = {"CBBA": CBBA.agent, "PI": PI.agent, "ACBBA": ACBBA.agent}


def _build_bundle(robot):
    return robot.build_bundle()


class Runner:
    """Simulates the decentralized allocation: rounds of bundle building and consensus until nothing changes."""

    def __init__(
        self,
        coverage_problem: CoverageProblem.CoverageProblem,
        agents: list[Agent.config],
        enable_plotting=False,
        algorithm: str = "CBBA",
        communication_graph=None,
        Lambda=None,
        export_directory=None,
    ):
        """
        :param communication_graph: ``n x n`` adjacency matrix in the order of ``agents``
            (default: every agent communicates with every other agent)
        :param Lambda: discount factor of the rewards (default: the default of the algorithm)
        :param export_directory: when given, the routes are written there as JSON after solving
        """
        if algorithm not in ALGORITHMS:
            raise ValueError(f"Unknown algorithm {algorithm!r}, expected one of {sorted(ALGORITHMS)}")
        agent_ids = [agent.id for agent in agents]
        if len(set(agent_ids)) != len(agent_ids):
            raise ValueError(f"Agent ids must be unique: {agent_ids}")

        self.coverage_problem = coverage_problem
        self.algorithm = algorithm
        self.plot = enable_plotting
        self.export_directory = export_directory
        self.agent_ids = agent_ids
        self.robot_list = {}
        agent_cls = ALGORITHMS[algorithm]
        for agent in agents:
            self.robot_list[agent.id] = agent_cls(
                state=agent.position,
                id=agent.id,
                environment=coverage_problem.environment,
                capacity=agent.capacity,
                tasks=coverage_problem.getTasks(),
                max_velocity=agent.max_velocity,
                max_acceleration=agent.max_acceleration,
                Lambda=Lambda,
                agent_ids=agent_ids,
            )

        n = len(agents)
        if communication_graph is None:
            communication_graph = np.ones((n, n))
        self.communication_graph = np.asarray(communication_graph)
        if self.communication_graph.shape != (n, n):
            raise ValueError(f"communication_graph must have shape ({n}, {n})")

        self._precompute_distances(coverage_problem.getTasks())

        self.iterations = 0
        self.converged = False
        self.start_time = self.end_time = None
        self.routes = {}
        self.transport = {}
        self.tasks = {}

    def _precompute_distances(self, tasks):
        # Compute every distance the allocation needs (agent start -> task endpoint, endpoint -> endpoint)
        # in one batched query, before the agents may be copied to other processes
        environment = self.coverage_problem.environment
        if environment is not None:
            key_points = [robot.state for robot in self.robot_list.values()]
            for task in tasks:
                key_points.extend((task.start, task.end))
            environment.precompute(key_points)

    def neighbors(self, agent_id):
        row = self.communication_graph[self.agent_ids.index(agent_id)]
        return [other for other, connected in zip(self.agent_ids, row) if connected and other != agent_id]

    def add_tasks(self, tasks):
        """Add tasks to the problem; the next call of :meth:`solve` continues from the current allocation."""
        tasks = list(tasks)
        self.coverage_problem.add_tasks(tasks)
        for robot in self.robot_list.values():
            robot.add_tasks(tasks)
        self._precompute_distances(tasks)

    def _snapshot(self):
        return [robot.snapshot() for robot in self.robot_list.values()]

    def _build_bundles(self, executor):
        robots = list(self.robot_list.values())
        if executor is None:
            for robot in robots:
                robot.build_bundle()
        else:
            for result in executor.map(_build_bundle, robots):
                self.robot_list[result.id].update_bundle_result(result)

    def _exchange(self):
        messages = {robot_id: robot.send_message() for robot_id, robot in self.robot_list.items()}
        conflicts = 0
        for robot_id, robot in self.robot_list.items():
            conflicts += robot.update_task({neighbor: messages[neighbor] for neighbor in self.neighbors(robot_id)})
        return conflicts

    def _consensus(self):
        if self.algorithm != "ACBBA":
            return self._exchange()
        # ACBBA resolves conflicts by rebroadcasting: information keeps flowing (also over several hops)
        # until it no longer changes, before the agents bid again
        conflicts = 0
        for _ in range(2 * len(self.robot_list) + 2):
            before = self._snapshot()
            conflicts += self._exchange()
            if self._snapshot() == before:
                break
        return conflicts

    def solve(self, profiling_enabled=False, debug=False, max_iterations=1000, parallel=False):
        """Run rounds of bundle building and consensus until the allocation no longer changes.

        :param parallel: build the bundles of the agents in parallel processes. This only pays off
            for large problems: the agents are copied to the worker processes every round.
        :return: whether the allocation converged within ``max_iterations`` rounds
        """
        self.start_time = timeit.default_timer()
        self.converged = False
        executor = None
        if parallel and len(self.robot_list) > 1:
            executor = ProcessPoolExecutor(min(len(self.robot_list), os.cpu_count() or 1))
        try:
            t = 0
            while t < max_iterations:
                t += 1
                before = self._snapshot()
                self._build_bundles(executor)
                if len(self.robot_list) <= 1:
                    self.converged = True
                    break
                conflicts = self._consensus()
                logger.debug("Iteration %d: %d conflicts", t, conflicts)
                if debug:
                    for robot in self.robot_list.values():
                        logger.debug("Agent %s bundle %s path %s", robot.id, robot.bundle, robot.path)
                if self._snapshot() == before:
                    self.converged = True
                    break
        finally:
            if executor is not None:
                executor.shutdown()
        self.iterations = t
        self.end_time = timeit.default_timer()
        if self.converged:
            logger.info("Converged in %d iterations", t)
        else:
            logger.warning("Did not converge within %d iterations", max_iterations)

        for robot in self.robot_list.values():
            self.routes[robot.id], self.transport[robot.id], self.tasks[robot.id] = Agent.getTravelPath(
                robot.state, robot.getPathTasks(), robot.environment
            )
        if self.export_directory is not None:
            self.export(self.export_directory)
        if self.plot:
            self.plot_solution()
        return self.converged

    def export(self, directory="."):
        """Write the travel legs, task trajectories and full routes of every agent as JSON."""
        os.makedirs(directory, exist_ok=True)
        for name, data in (("transport", self.transport), ("tasks", self.tasks), ("routes", self.routes)):
            with open(os.path.join(directory, f"{name}.json"), "w") as json_file:
                json.dump({str(k): v for k, v in data.items()}, json_file, indent=4)

    def plot_solution(self, show=True):
        from trajallocpy import Utility

        plotter = Utility.Plotter(list(self.robot_list.values()))
        if self.coverage_problem.getSearchArea() is not None:
            plotter.plotPolygon(self.coverage_problem.getSearchArea(), "black")
        if self.coverage_problem.getRestrictedAreas() is not None:
            plotter.plotMultiPolygon(self.coverage_problem.getRestrictedAreas(), "red", fill=True)
        plotter.plotTasks(self.coverage_problem.getTasks())
        plotter.plotAgents(list(self.robot_list.values()))
        if show:
            plotter.show()
        return plotter

    def evaluateSolution(self, show=True):
        path_lengths, task_length, path_costs, route_list, rewards = {}, {}, {}, {}, {}
        violations = 0
        for r in self.robot_list.values():
            evaluation = r.evaluate()
            path_tasks = r.getPathTasks()
            path_lengths[r.id] = Agent.getTotalPathLength(r.state, path_tasks, r.environment)
            task_length[r.id] = Agent.getTotalTaskLength(path_tasks)
            path_costs[r.id] = evaluation.cost
            rewards[r.id] = evaluation.reward
            violations += evaluation.deadline_violations
            route_list[r.id] = self.routes.get(r.id) or Agent.getTravelPath(r.state, path_tasks, r.environment)[0]
        self.time_window_violations = violations
        self.allocated_tasks = sum(len(r.path) for r in self.robot_list.values())
        max_path_cost = max(path_costs.values(), default=0.0)
        compute_time = None if self.start_time is None else self.end_time - self.start_time
        if show:
            print("Results")
            print("Execution time: ", compute_time)
            print("Iterations: ", self.iterations)
            print("Path lengths: ", path_lengths)
            print("Task lengths: ", task_length)
            print("Path costs: ", path_costs)
            print("Rewards: ", rewards)
            print("Max path cost: ", max_path_cost)
            print("Sum of path lengths: ", sum(path_lengths.values()))
            print("Sum of task lengths: ", sum(task_length.values()))
            print("Sum of path costs: ", sum(path_costs.values()))
            print("Sum of rewards: ", sum(rewards.values()))
            print("Time window violations: ", self.time_window_violations)
            print("Allocated tasks: ", self.allocated_tasks, "/", self.coverage_problem.getNumberOfTasks())
        return (
            compute_time,
            self.iterations,
            path_lengths,
            task_length,
            path_costs,
            rewards,
            route_list,
            max_path_cost,
        )
