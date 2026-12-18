from enum import IntEnum
import json
import matplotlib.pyplot as plt
import math
import itertools
from matplotlib.colors import ListedColormap

class Occupancy(IntEnum):
    FREE = 0
    OBSTACLE = 1
    UNKNOWN = -1


class Enviornment:
    def __init__(self, env_file: str):
        # initialize enviornment

        with open(env_file, "r") as f:
            enviornment = json.load(f)
        self.cols = enviornment["width"]
        self.rows = enviornment["height"]
        self.obstacles = enviornment["obstacles"]
        self.bounds = [[0,0], [0,self.rows-1], [self.cols-1, self.rows-1], [self.cols-1, 0]]
        self.pose = enviornment["init_pose"]
        self.max_range = enviornment["max_range"]
        self.fig, self.ax = plt.subplots()
        self.ax.set_xlim(0, self.cols)
        self.ax.set_ylim(0, self.rows)
        self.ax.set_aspect("equal")
        for obstacle in self.obstacles:
            x, y = zip(*obstacle)
            self.ax.plot(x, y)
            self.ax.fill(x, y)
        self.robot = self.ax.plot(self.pose[0], self.pose[1], "ro")
        self.o = Occupancy_Grid(self.cols, self.rows)
        plt.show()

    def Lidar_Reading(self, angle: float):
        # simulate lidar reading
        distance = self.max_range
        self.obstacles.append(self.bounds)
        hit = False
        for obstacle in self.obstacles:
            # checks every obstacle edge to see if it is visible from the robot's pose.
            # returns shortest distance and if the lidar hit anything
            for i in range(len(obstacle)):
                A = obstacle[i]
                B = obstacle[(i+1) % len(obstacle)]
                direction = (math.cos(angle), math.sin(angle))
                segment = (B[0] - A[0], B[1] - A[1])
                offset = (A[0] - self.pose[0], A[1] - self.pose[1])
                denominator = cross(direction, segment)
                if abs(denominator) < 1e-10:
                    continue  
                d = cross(offset, segment) / denominator
                u = cross(offset, direction) / denominator      
                if d >= 0 and 0 <= u <= 1: 
                    if d < distance:
                        hit = True
                        distance = d
        del self.obstacles[-1]
        return (distance, hit)


class Occupancy_Grid:
    def __init__(self, cols: int, rows: int):
        # initialize occupancy grid
        self.fig, self.ax = plt.subplots()
        self.grid = [[Occupancy.UNKNOWN for _ in range(cols)] for _ in range(rows)]
        self.scan_hits = []

        colors = ListedColormap(["grey", "white", "black"])
        self.grid_image = self.ax.imshow(
            self.grid,
            cmap=colors,
            vmin=-1,
            vmax=1,
            origin="lower",
            interpolation="nearest",
            extent=[0, cols, 0, rows]
        )

    def ray_tiles(self, pose: list, angle: float, distance: float, tile_size: float):
        #Takes a pose, angle, and distance, and return every tile the ray passes through
        x = pose[0]
        y = pose[1]

        col = math.floor(x / tile_size)
        row = math.floor(y / tile_size)

        dx = math.cos(angle)
        dy = math.sin(angle)

        # Treat tiny floating-point values as zero.
        if abs(dx) < 1e-12:
            dx = 0.0
        if abs(dy) < 1e-12:
            dy = 0.0

        step_x = 1 if dx > 0 else -1 if dx < 0 else 0
        step_y = 1 if dy > 0 else -1 if dy < 0 else 0

        # Distance along the ray between successive grid crossings.
        delta_x = tile_size / abs(dx) if dx else math.inf
        delta_y = tile_size / abs(dy) if dy else math.inf

        # Distance along the ray to the first vertical grid line.
        if dx > 0:
            next_x = ((col + 1) * tile_size - x) / dx
        elif dx < 0:
            next_x = (col * tile_size - x) / dx
        else:
            next_x = math.inf

        # Distance along the ray to the first horizontal grid line.
        if dy > 0:
            next_y = ((row + 1) * tile_size - y) / dy
        elif dy < 0:
            next_y = (row * tile_size - y) / dy
        else:
            next_y = math.inf

        tiles = [(row, col)]

        while min(next_x, next_y) < distance:
            if math.isclose(next_x, next_y, rel_tol=1e-12, abs_tol=1e-12):
                col += step_x
                row += step_y
                next_x += delta_x
                next_y += delta_y
            elif next_x < next_y:
                col += step_x
                next_x += delta_x
            else:
                row += step_y
                next_y += delta_y

            if row > len(self.grid) - 1:
                row = len(self.grid) - 1
            elif row < 0:
                row = 0

            if col > len(self.grid[0]) - 1:
                col = len(self.grid[0]) - 1
            elif col < 0:
                col = 0

            tiles.append((row, col))

        return tiles

    def Update_Occupancy_Grid(self, pose: list, angle: float, reading: tuple, tile_size: float):
        #Takes a lidar reading and uses it to update its occupancy grid
        tiles = self.ray_tiles(pose, angle, reading[0], tile_size)
        for i in range(len(tiles)):
            if tiles[i] not in self.scan_hits:
                self.grid[tiles[i][0]][tiles[i][1]] = Occupancy.FREE

        if reading[1]:
            x = pose[0]
            y = pose[1]
            distance = reading[0]
            tile = [y + distance * math.sin(angle), x + distance * math.cos(angle)]
            tile[0] = math.floor(round(tile[0], 5)/tile_size)
            tile[1] = math.floor(round(tile[1], 5)/tile_size)
            if tile[1] > len(self.grid[0]) - 1:
                tile[1] = len(self.grid[0]) - 1
            elif tile[1] < 0:
                tile[1] = 0
            if tile[0] > len(self.grid) - 1:
                tile[0] = len(self.grid) - 1
            elif tile[0] < 0:
                tile[0] = 0
            self.grid[tile[0]][tile[1]] = Occupancy.OBSTACLE
            tile = (tile[0],tile[1]) #store as tuple so it can see if a tile is already in the list
            if tile not in self.scan_hits:
                self.scan_hits.append(tile) 



def cross(a, b):
    #cross product
    return a[0] * b[1] - a[1] * b[0]
        


def main():
    e = Enviornment("env.json")

if __name__ == '__main__':
    main()