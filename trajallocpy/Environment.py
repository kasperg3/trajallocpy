"""Obstacle-aware travel distances backed by extremitypathfinder (>=4,<5)."""

import math
import warnings
from collections.abc import Iterable

import numpy as np
import shapely.geometry
from extremitypathfinder import PolygonEnvironment

Coordinate = tuple[float, float]


def _key(point) -> Coordinate:
    return (float(point[0]), float(point[1]))


class TravelEnvironment:
    """Shortest collision-free distances inside a search area with restricted areas.

    The visibility graph is built once. Distances between the points the
    allocation queries all the time (task endpoints and agent start positions)
    are computed in a single batched ``distance_matrix`` call, which computes
    the visibility of every point once instead of twice per pair. Any other
    pair is answered with one ``find_shortest_path`` query and memoized.

    Queries never modify the underlying environment, so one instance can be
    shared by all agents (no per-agent copies needed).
    Unreachable pairs have distance ``inf``. Points outside the map (outside the
    search area or inside a restricted area) cannot be routed: a warning is
    issued and pairs involving them fall back to the straight-line distance.
    """

    def __init__(
        self,
        search_area: shapely.geometry.Polygon,
        restricted_areas: shapely.geometry.base.BaseGeometry | None = None,
        validate: bool = True,
    ):
        # from_shapely handles ring orientation, the repeated closing vertex and empty geometries.
        # The input is validated once here, so the queries can skip the per-point check.
        self.polygon_environment = PolygonEnvironment.from_shapely(search_area, restricted_areas, validate=validate)
        self._distances: dict[tuple[Coordinate, Coordinate], float] = {}
        self._off_map: set[Coordinate] = set()

    def precompute(self, points: Iterable) -> None:
        """Compute all pairwise distances between ``points`` in one batched query."""
        new_points = []
        for point in dict.fromkeys(_key(p) for p in points):
            if self.polygon_environment.within_map(np.asarray(point)):
                new_points.append(point)
            else:
                self._off_map.add(point)
        if self._off_map:
            warnings.warn(
                f"{len(self._off_map)} task endpoint(s)/agent position(s) lie outside the search area or inside a "
                "restricted area. Straight-line distances are used for them.",
                stacklevel=2,
            )
        if not new_points:
            return
        # The points were checked above: skip the check per point
        matrix = self.polygon_environment.distance_matrix(new_points, verify=False)
        for i, a in enumerate(new_points):
            for j, b in enumerate(new_points):
                self._distances[a, b] = float(matrix[i, j])

    def distance(self, start, end) -> float:
        key = (_key(start), _key(end))
        dist = self._distances.get(key)
        if dist is None:
            if key[0] in self._off_map or key[1] in self._off_map:
                dist = math.dist(key[0], key[1])
            else:
                _, length = self.polygon_environment.find_shortest_path(key[0], key[1], verify=False)
                dist = math.inf if length is None else float(length)
            self._distances[key] = dist
            self._distances[key[1], key[0]] = dist
        return dist

    def path(self, start, end) -> list[Coordinate]:
        """The shortest path as a list of coordinates (used for plotting/export only)."""
        start, end = _key(start), _key(end)
        if start in self._off_map or end in self._off_map:
            return [start, end]
        path, _ = self.polygon_environment.find_shortest_path(start, end, verify=False)
        return path
