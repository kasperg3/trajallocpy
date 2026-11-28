from typing import List

import numpy as np
import shapely.geometry

from trajallocpy import Task
from trajallocpy.Environment import TravelEnvironment


class CoverageProblem:
    """Tasks inside a search area, with optional restricted areas the agents must avoid.

    Without a search area, agents travel in straight lines.
    """

    def __init__(
        self,
        tasks: list[Task.TrajectoryTask],
        search_area: shapely.Polygon | None,
        restricted_areas: shapely.geometry.MultiPolygon | None,
    ):
        self.__restricted_areas = restricted_areas
        self.__search_area = search_area
        self.environment = None if search_area is None else TravelEnvironment(search_area, restricted_areas)
        self.__tasks = list(tasks)

    def getRestrictedAreas(self):
        return self.__restricted_areas

    def getSearchArea(self):
        return self.__search_area

    def getTasks(self):
        return self.__tasks

    def getNumberOfTasks(self):
        return len(self.__tasks)

    def add_tasks(self, tasks):
        self.__tasks.extend(tasks)

    def contains(self, point) -> bool:
        """Whether an agent can be at ``point`` (inside the search area, outside the restricted areas)."""
        point = shapely.geometry.Point(point)
        if self.__search_area is not None and not self.__search_area.contains(point):
            return False
        return self.__restricted_areas is None or not self.__restricted_areas.contains(point)

    def generate_random_point_in_problem(self, rng: np.random.Generator | None = None, max_attempts=100_000) -> shapely.geometry.Point:
        """A uniformly random free point. Uses ``rng`` if given, else the global ``numpy.random`` state."""
        if self.__search_area is None:
            raise ValueError("A search area is required to generate random points")
        uniform = np.random.uniform if rng is None else rng.uniform
        minx, miny, maxx, maxy = self.__search_area.bounds
        for _ in range(max_attempts):
            point = shapely.geometry.Point(uniform(minx, maxx), uniform(miny, maxy))
            if self.contains(point):
                return point
        raise ValueError(f"No free point found in the search area after {max_attempts} attempts")
