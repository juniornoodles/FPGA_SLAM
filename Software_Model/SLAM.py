from enum import IntEnum
import json
import matplotlib.pyplot as plt
import math
from matplotlib.colors import ListedColormap

class Enviornment:
    def __init__(self, env_file: str):
        # initialize enviornment

        with open(env_file, "r") as f:
            enviornment = json.load(f)
        self.cols = enviornment["width"]
        self.rows = enviornment["height"]
        self.obstacles = enviornment["obstacles"]
        self.bounds = [[0,0], [0,self.rows], [self.cols, self.rows], [self.cols, 0]]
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
        self.robot, = self.ax.plot(self.pose[0], self.pose[1], "ro", zorder=10)
        self.o = Occupancy_Grid(self.cols, self.rows, enviornment["tile_size"])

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
                direction = (math.cos(angle+self.pose[2]), math.sin(angle+self.pose[2]))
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
        return (distance, angle, hit)
    
    def update_pose(self, new_pose):
        self.pose = list(new_pose)
        self.robot.set_data([self.pose[0]], [self.pose[1]])
        self.fig.canvas.draw_idle()


class Occupancy_Grid:
    def __init__(self, cols: int, rows: int, tile_size: float):
        # initialize occupancy grid
        self.fig, self.ax = plt.subplots()
        self.grid = [[0 for _ in range((int)(cols/tile_size))] for _ in range((int)(rows/tile_size))]
        self.estimated_pose = [2,2,0]
        #self.estimated_pose = [cols/2,rows/2,0]
        self.scan_hits = []
        self.tiles_checked = []
        self.prev_odom = [0, 0, 0]
        self.tile_size = tile_size
        self.X_STEP = .05
        self.Y_STEP = .05
        self.THETA_STEP = math.radians(2)
        self.STEPS = 11
        self.HIT_INCREMENT = 0.8473
        self.FREE_INCREMENT = -0.4055
        self.HIT_LIMIT = 4
        self.FREE_LIMIT = -4
        self.OCCUPIED_THRESHOLD = 0.4054

        colors = ListedColormap(["grey", "white", "black"])
        self.grid_image = self.ax.imshow(
            self.probability_grid(),
            cmap="gray_r",
            vmin=0.0,
            vmax=1.0,
            origin="lower",
            interpolation="nearest",
            extent=[0, cols/tile_size, 0, rows/tile_size]
        )

        self.fig.colorbar(
            self.grid_image,
            ax=self.ax,
            label="Probability of occupancy"
        )

    def probability_grid(self):
        return [
            [1.0 / (1.0 + math.exp(-score)) for score in row]
            for row in self.grid
        ]
    
    def ray_tiles(self, pose: list[float], angle: float, distance: float):
        #Takes a pose, angle, and distance, and return every tile the ray passes through
        x = pose[0]
        y = pose[1]

        col = math.floor(x / self.tile_size)
        row = math.floor(y / self.tile_size)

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
        delta_x = self.tile_size / abs(dx) if dx else math.inf
        delta_y = self.tile_size / abs(dy) if dy else math.inf

        # Distance along the ray to the first vertical grid line.
        if dx > 0:
            next_x = ((col + 1) * self.tile_size - x) / dx
        elif dx < 0:
            next_x = (col * self.tile_size - x) / dx
        else:
            next_x = math.inf

        # Distance along the ray to the first horizontal grid line.
        if dy > 0:
            next_y = ((row + 1) * self.tile_size - y) / dy
        elif dy < 0:
            next_y = (row * self.tile_size - y) / dy
        else:
            next_y = math.inf

        tiles = [(row, col)]

        while distance - min(next_x, next_y) > 1e-12:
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


            tiles.append((row, col))

        return tiles

    def Update_Occupancy_Grid(self, pose: list, lidar_reading: tuple[float, float, bool]):
        #Takes a lidar reading and uses it to update its occupancy grid
        tiles = self.ray_tiles(pose, lidar_reading[1] + self.estimated_pose[2], lidar_reading[0])
        
        for i in range(len(tiles)):
            if tiles[i] not in self.scan_hits and tiles[i] not in self.tiles_checked:
                self.grid[tiles[i][0]%len(self.grid)][tiles[i][1]%len(self.grid[0])] += self.FREE_INCREMENT
                if self.grid[tiles[i][0]%len(self.grid)][tiles[i][1]%len(self.grid[0])] < self.FREE_LIMIT:
                    self.grid[tiles[i][0]%len(self.grid)][tiles[i][1]%len(self.grid[0])] = self.FREE_LIMIT
                self.tiles_checked.append(tiles[i])

        if lidar_reading[2]:
            x = pose[0]
            y = pose[1]
            distance = lidar_reading[0]
            angle = lidar_reading[1] + self.estimated_pose[2]
            tile = [y + distance * math.sin(angle), x + distance * math.cos(angle)]
            tile[0] = math.floor(round(tile[0], 5)/self.tile_size)
            tile[1] = math.floor(round(tile[1], 5)/self.tile_size)
            tile = (tile[0],tile[1]) #store as tuple so it can see if a tile is already in the list
            if tile not in self.scan_hits:
                self.scan_hits.append(tile) 
                self.grid[tile[0]%len(self.grid)][tile[1]%len(self.grid[0])] += self.HIT_INCREMENT
                if tile in self.tiles_checked:
                    self.grid[tile[0]%len(self.grid)][tile[1]%len(self.grid[0])] -= self.FREE_INCREMENT
                if self.grid[tile[0]%len(self.grid)][tile[1]%len(self.grid[0])] > self.HIT_LIMIT:
                    self.grid[tile[0]%len(self.grid)][tile[1]%len(self.grid[0])] = self.HIT_LIMIT
            
            

    def Scan_Match(self, lidar_readings: list[tuple[float,float,bool]], 
                   odom_reading: tuple[float, float, float], printt: bool):
        #function to perform scan matching. takes in lidar measurements and the odom measurement
        #returns the most likley position
        displacement = []
        for i in range(3): #calculate displacement from current and previous odom reading
            displacement.append(odom_reading[i] - self.prev_odom[i])
        self.prev_odom = [odom_reading[0],odom_reading[1],odom_reading[2]]
        lidar_hits = []
        max_score = float("-inf")
        for lidar_reading in lidar_readings:
            if lidar_reading[2]:
                lidar_hits.append(lidar_reading)
        start_pose = [self.estimated_pose[0] + displacement[0] - (self.X_STEP*(self.STEPS-1)/2),
                      self.estimated_pose[1] + displacement[1] - (self.Y_STEP*(self.STEPS-1)/2),
                      self.estimated_pose[2] + displacement[2] - (self.THETA_STEP*(self.STEPS-1)/2)
        ]
        best_pose = [self.estimated_pose[0] + displacement[0],
                      self.estimated_pose[1] + displacement[1],
                      self.estimated_pose[2] + displacement[2]
        ]
        current_pose = [start_pose[0], start_pose[1], start_pose[2]]
        for i in range(self.STEPS):
            for j in range(self.STEPS):
                for k in range(self.STEPS):
                    points = 0
                    for lidar_hit in lidar_hits:
                        distance = lidar_hit[0]
                        angle = current_pose[2] + lidar_hit[1]
                        x = current_pose[0] + distance * math.cos(angle)
                        y = current_pose[1] + distance * math.sin(angle)
                        x = math.floor(round(x, 5)/self.tile_size)
                        y = math.floor(round(y, 5)/self.tile_size)
                        if self.grid[y%len(self.grid)][x%len(self.grid[0])] > self.OCCUPIED_THRESHOLD:
                            points += 1
                    mid = (self.STEPS-1)/2
                    hit_scale = 1 + (int)(len(lidar_hits)/64)
                    distance = abs(i - mid) + abs(j - mid) + abs(k - mid)
                    points -= (distance * hit_scale)
                    if points >= max_score:
                        max_score = points
                        best_pose = [current_pose[0],current_pose[1],current_pose[2],5]
                    current_pose[0] = current_pose[0] + self.X_STEP
                    
                current_pose[1] = current_pose[1] + self.Y_STEP
                current_pose[0] = start_pose[0]
            current_pose[2] = current_pose[2] + self.THETA_STEP
            current_pose[1] = start_pose[1]
        self.estimated_pose = best_pose
        print(best_pose, max_score, len(lidar_hits))
        for lidar_reading in lidar_readings:
            self.Update_Occupancy_Grid(best_pose, lidar_reading)
            self.grid_image.set_data(self.probability_grid())
            #plt.pause(0.00000001)
        self.scan_hits.clear()




def cross(a, b):
    #cross product
    return a[0] * b[1] - a[1] * b[0]



def main():
    e = Enviornment("slam_test_suite/06_asymmetric_clutter/env.json")
    with open("slam_test_suite/06_asymmetric_clutter/movements_noisy.json", "r") as f:
        movements = json.load(f)    
    readings = []
    x_pose = e.pose[0]
    y_pose = e.pose[1]
    t_pose = e.pose[2]
    x_odom = y_odom= t_odom = 0
    plt.ion()

    
    
    for i in range(360):
        readings.append(e.Lidar_Reading((i/360)*2*math.pi))
    for reading in readings:
        e.o.Update_Occupancy_Grid(e.o.estimated_pose, reading)
        e.o.grid_image.set_data(e.o.probability_grid())
        #plt.pause(0.00000001)

    displacements = movements["displacements"]
    odom_readings = movements["odom_readings"]
    for i in range(len(displacements)):
        x_pose += displacements[i][0]
        y_pose += displacements[i][1]
        t_pose += displacements[i][2]
        x_odom += odom_readings[i][0]
        y_odom += odom_readings[i][1]
        t_odom += odom_readings[i][2]
        e.update_pose([x_pose,y_pose,t_pose])
        e.o.scan_hits.clear()
        readings.clear()
        e.o.tiles_checked.clear()
        for j in range(360):
            readings.append(e.Lidar_Reading((j/360)*2*math.pi))
        e.o.Scan_Match(readings, [x_odom,y_odom,t_odom],i==10)
        print(e.pose)
        

    
    plt.ioff()
    plt.show()
if __name__ == '__main__':
    main()  