from enum import Enum
import json
import matplotlib.pyplot as plt

class Occupancy(Enum):
    FREE = 0
    OBSTACLE = 1
    ROBOT = 2



def SLAM(env_file: str):
    #initialie enviornment
    with open(env_file, "r") as f:
        enviornment = json.load(f)
    cols = enviornment["width"]
    rows = enviornment["height"]
    obstacles = enviornment["obstacles"]
    position = enviornment["init_position"]
    fig, ax = plt.subplots()
    ax.set_aspect("equal", adjustable="datalim")
    for obstacle in obstacles:
        x, y = zip(*obstacle)
        ax.plot(x, y)
        ax.fill(x, y)
    ax.plot(position[0], position[1], "ro")
    plt.show()

    


def main():
    SLAM("env.json")


if __name__ == '__main__':
    main()