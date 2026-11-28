"""Task definitions.

A task has an entry point (``start``) and an exit point (``end``) given as
``(x, y)`` tuples. Trajectory tasks can be executed in either direction;
allocation algorithms choose the direction per agent without mutating the
task (see :func:`trajallocpy.Agent.oriented`).
"""

from dataclasses import dataclass, field

import shapely

Coordinate = tuple[float, float]


@dataclass
class TrajectoryTask:
    id: int
    trajectory: shapely.LineString
    start: Coordinate = field(default=None)  # entry point, derived from the trajectory
    end: Coordinate = field(default=None)  # exit point, derived from the trajectory
    reward: float = 1  # task reward
    start_time: float = 0  # earliest start time (sec), 0 = no earliest start
    end_time: float = 0  # latest start time / deadline (sec), 0 = no deadline
    duration: float = 0  # extra time spent at the task on top of traversing it (sec)
    length: float = 0  # length of the trajectory, derived
    task_type: int = 1

    def __post_init__(self):
        self.start = tuple(self.trajectory.coords[0])[:2]
        self.end = tuple(self.trajectory.coords[-1])[:2]
        self.length = self.trajectory.length

    @property
    def coords(self) -> list[Coordinate]:
        return [tuple(c)[:2] for c in self.trajectory.coords]

    def reversed(self) -> "TrajectoryTask":
        """A copy of the task traversed in the opposite direction."""
        return TrajectoryTask(
            self.id,
            shapely.LineString(self.trajectory.coords[::-1]),
            reward=self.reward,
            start_time=self.start_time,
            end_time=self.end_time,
            duration=self.duration,
            task_type=self.task_type,
        )

    def reverse(self):
        """Reverse the task in place."""
        self.trajectory = shapely.LineString(self.trajectory.coords[::-1])
        self.start = tuple(self.trajectory.coords[0])[:2]
        self.end = tuple(self.trajectory.coords[-1])[:2]

    def getDuration(self, velocity, acceleration):
        """Time to execute the task with the given kinematic limits."""
        from trajallocpy.Agent import distanceToCost

        return distanceToCost(self.length, velocity, acceleration) + self.duration


@dataclass
class PointTask:
    """A task at a single location (no trajectory to traverse)."""

    id: int
    point: shapely.Point
    start: Coordinate = field(default=None)
    end: Coordinate = field(default=None)
    reward: float = 1
    start_time: float = 0
    end_time: float = 0
    duration: float = 0
    length: float = 0
    task_type: int = 1

    def __post_init__(self):
        self.start = self.end = (float(self.point.x), float(self.point.y))
        self.length = 0

    @property
    def coords(self) -> list[Coordinate]:
        return [self.start]

    @property
    def trajectory(self) -> shapely.Point:
        return self.point

    def reversed(self) -> "PointTask":
        return self

    def reverse(self):
        pass

    def getDuration(self, velocity, acceleration):
        return self.duration
