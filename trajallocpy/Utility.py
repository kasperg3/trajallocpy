import functools
import os
import time

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Polygon as PolygonPatch

from trajallocpy import Agent


def timing(name=None):
    """Decorator printing the execution time of a function."""

    def decorator(func):
        @functools.wraps(func)
        def wrapper(*args, **kwargs):
            start_time = time.perf_counter()
            result = func(*args, **kwargs)
            func_name = name if name is not None else func.__name__
            print(f"{func_name} execution time: {time.perf_counter() - start_time} seconds")
            return result

        return wrapper

    return decorator


class Plotter:
    def __init__(self, robot_list, communication_graph=None):
        self.fig, self.environmentAx = plt.subplots()
        if robot_list:
            robot_pos = np.array([r.state for r in robot_list])
            self.environmentAx.scatter(robot_pos[:, 0], robot_pos[:, 1], color="black", label="agents", zorder=3)
            self.environmentAx.legend()
        self.environmentAx.set_aspect("equal")
        self.assign_plots = {}

    def plotAgents(self, robot_list):
        for robot in robot_list:
            self.plotAgent(robot)

    def plotAgent(self, robot, total_number_of_robots=None):
        path, _, _ = Agent.getTravelPath(robot.state, robot.getPathTasks(), robot.environment)
        x_data = [p[0] for p in path]
        y_data = [p[1] for p in path]
        if robot.id in self.assign_plots:
            self.assign_plots[robot.id].set_data(x_data, y_data)
        else:
            (line,) = self.environmentAx.plot(x_data, y_data, linestyle="solid", color=robot.color, linewidth=1.5)
            self.assign_plots[robot.id] = line

    def setTitle(self, title):
        self.environmentAx.set_title(title)

    def show(self):
        plt.show()

    def pause(self, wait_time):
        plt.pause(wait_time)

    def save(self, filename):
        self.fig.savefig(filename)

    def plotMultiPolygon(self, areas, color, fill=False):
        for a in getattr(areas, "geoms", [areas]):
            self.plotPolygon(a, color, fill)

    def plotPolygon(self, poly, color, fill=False):
        patch = PolygonPatch(list(poly.exterior.coords), facecolor=color, edgecolor=color)
        patch.set_fill(fill)
        self.environmentAx.add_patch(patch)
        for interior in poly.interiors:
            hole = PolygonPatch(list(interior.coords), edgecolor=color)
            hole.set_fill(False)
            self.environmentAx.add_patch(hole)
        self.environmentAx.autoscale_view()

    def plotTasks(self, tasks):
        for t in tasks:
            xs, ys = zip(*t.coords)
            self.environmentAx.plot(xs, ys, "b--", linewidth=1)


def loadDataset(directory, route_data_name, holes_name, outer_poly_name):
    files = []
    for filename in os.listdir(directory):
        filepath = os.path.join(directory, filename)
        if os.path.isdir(filepath):
            files += loadDataset(filepath, route_data_name, holes_name, outer_poly_name)
        elif os.path.isfile(filepath) and filepath.endswith((route_data_name, outer_poly_name, holes_name)):
            files.append(filepath)
    return files


def getAllCoverageFiles(dataset, directory="CoverageTasks/"):
    path = os.path.join(directory, dataset)
    return [os.path.join(path, filename) for filename in os.listdir(path)]
