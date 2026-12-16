from enum import Enum
import json
import matplotlib.pyplot as plt
import math

class Occupancy(Enum):
    FREE = 0
    OBSTACLE = 1
    UNKNOWN = -1


class Enviornment:
    def __init__(self, env_file: str):
        # initialie enviornment

        with open(env_file, "r") as f:
            enviornment = json.load(f)
        self.cols = enviornment["width"]
        self.rows = enviornment["height"]
        self.obstacles = enviornment["obstacles"]
        self.pose = enviornment["init_pose"]
        self.fig, self.ax = plt.subplots()
        self.ax.set_xlim(0, self.cols)
        self.ax.set_ylim(0, self.rows)
        self.ax.set_aspect("equal")
        for obstacle in self.obstacles:
            x, y = zip(*obstacle)
            self.ax.plot(x, y)
            self.ax.fill(x, y)
        self.ax.plot(self.pose[0], self.pose[1], "ro")
        plt.show()

    def Lidar_Reading(self, angle: float):
        # simulate lidar reading
        time = 100000
        for obstacle in self.obstacles:
            # checks every obstacle edge to see if it is visible from the robot's pose.
            # returns shortest distance
            for i in range(len(obstacle)):
                A = obstacle[i]
                B = obstacle[(i+1) % len(obstacle)]
                direction = (math.cos(angle), math.sin(angle))
                segment = (B[0] - A[0], B[1] - B[0])
                offset = (A[0] - self.pose[0], A[1] - self.pose[1])
                denominator = cross(direction, segment)
                if denominator < 1e-10:
                    continue
                t = cross(offset, segment) / denominator
                u = cross(offset, direction) / denominator
                if t >= 0 and 0 <= u <= 1:
                    if t < time:
                        t = time
        
def cross(a, b):
    #cross product
    return a[0] * b[1] - a[1] * b[0]
        


def main():
    Enviornment.SLAM("env.json")


if __name__ == '__main__':
    main()