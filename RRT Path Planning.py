import math
import random
import time
import serial
import matplotlib.pyplot as plt  # for plotting

# ===================== ROBOT & ROOM PARAMETERS =====================

# Room dimensions (meters)
ROOM_WIDTH = 3.05   # X dimension
ROOM_HEIGHT = 3.20  # Y dimension

# Robot (mecanum/swiss wheels) physical parameters
ROBOT_LENGTH = 0.20   # 20 cm (front-back)
ROBOT_WIDTH = 0.15    # 15 cm (left-right)
WHEEL_DIAMETER = 0.06 # 60 mm
WHEEL_RADIUS = WHEEL_DIAMETER / 2.0

# Approximate "radius" of the robot footprint (for clearance to walls)
ROBOT_RADIUS = math.hypot(ROBOT_LENGTH / 2.0, ROBOT_WIDTH / 2.0)

# Motion parameters (tunable)
LINEAR_SPEED = 0.24        # m/s – crosses ~3 m in ~15 s, safe indoors
ANGULAR_SPEED_DEG = 64.0   # deg/s – ~4 s per full turn, not too fast

# ===================== RRT IMPLEMENTATION =====================

class Node:
    def __init__(self, x, y, parent=None):
        self.x = x
        self.y = y
        self.parent = parent


class RRT:
    def __init__(
        self,
        start,
        goal,
        rand_area,
        obstacle_list=None,
        expand_dist=0.30,
        goal_sample_rate=15,
        max_iter=1000
    ):
        """
        start: (sx, sy)
        goal: (gx, gy)
        rand_area: [min_x, max_x, min_y, max_y]
        obstacle_list: list of (ox, oy, w, h) rectangles
        """
        self.start = Node(start[0], start[1])
        self.end = Node(goal[0], goal[1])
        self.min_x, self.max_x, self.min_y, self.max_y = rand_area
        self.expand_dist = expand_dist
        self.goal_sample_rate = goal_sample_rate
        self.max_iter = max_iter
        self.obstacle_list = obstacle_list if obstacle_list else []
        self.node_list = []

    def plan(self):
        self.node_list = [self.start]

        for i in range(self.max_iter):
            rnd_node = self.get_random_node()
            nearest_ind = self.get_nearest_node_index(self.node_list, rnd_node)
            nearest_node = self.node_list[nearest_ind]

            new_node = self.steer(nearest_node, rnd_node, self.expand_dist)

            if not self.collision_check(nearest_node, new_node):
                continue

            self.node_list.append(new_node)

            # Check if we reached goal region
            if self.calc_dist_to_goal(new_node.x, new_node.y) <= self.expand_dist:
                print(f"Goal reached in {i} iterations.")
                return self.generate_final_course(len(self.node_list) - 1)

        print("Failed to find a path with RRT.")
        return None

    def steer(self, from_node, to_node, extend_length=float("inf")):
        new_node = Node(from_node.x, from_node.y, from_node)

        dx = to_node.x - from_node.x
        dy = to_node.y - from_node.y
        distance = math.hypot(dx, dy)

        if distance == 0.0:
            return new_node

        if extend_length > distance:
            extend_length = distance

        theta = math.atan2(dy, dx)

        new_node.x += extend_length * math.cos(theta)
        new_node.y += extend_length * math.sin(theta)

        return new_node

    def get_random_node(self):
        # With some probability, sample the goal directly
        if random.randint(0, 100) > self.goal_sample_rate:
            rnd = Node(
                random.uniform(self.min_x, self.max_x),
                random.uniform(self.min_y, self.max_y)
            )
        else:
            rnd = Node(self.end.x, self.end.y)
        return rnd

    @staticmethod
    def get_nearest_node_index(node_list, rnd_node):
        dlist = [(node.x - rnd_node.x) ** 2 + (node.y - rnd_node.y) ** 2
                 for node in node_list]
        min_index = dlist.index(min(dlist))
        return min_index

    def collision_check(self, from_node, to_node):
        """
        Check segment from from_node -> to_node against rectangular obstacles.
        Simple sampling-based collision check.
        Here we inflate obstacles a bit to account for robot size.
        """
        inflation = ROBOT_RADIUS  # inflate obstacle by robot radius

        for (ox, oy, w, h) in self.obstacle_list:
            inflated_ox = ox - inflation
            inflated_oy = oy - inflation
            inflated_w = w + 2 * inflation
            inflated_h = h + 2 * inflation

            for t in [i / 10.0 for i in range(11)]:
                x = from_node.x + (to_node.x - from_node.x) * t
                y = from_node.y + (to_node.y - from_node.y) * t
                if (inflated_ox <= x <= inflated_ox + inflated_w) and \
                   (inflated_oy <= y <= inflated_oy + inflated_h):
                    return False
        return True

    def calc_dist_to_goal(self, x, y):
        dx = x - self.end.x
        dy = y - self.end.y
        return math.hypot(dx, dy)

    def generate_final_course(self, goal_ind):
        path = []
        node = self.node_list[goal_ind]
        while node is not None:
            path.append((node.x, node.y))
            node = node.parent
        return path[::-1]  # reverse


# ===================== PATH → ROBOT COMMANDS =====================

def path_to_motion_commands(path, linear_speed=LINEAR_SPEED, angular_speed_deg=ANGULAR_SPEED_DEG):
    """
    Converts a list of waypoints [(x,y), ...] into a list of high-level commands.
    """
    if not path or len(path) < 2:
        return []

    commands = []

    current_theta = 0.0
    angular_speed_rad = math.radians(angular_speed_deg)

    for i in range(1, len(path)):
        x_prev, y_prev = path[i - 1]
        x_curr, y_curr = path[i]

        dx = x_curr - x_prev
        dy = y_curr - y_prev

        segment_dist = math.hypot(dx, dy)
        if segment_dist < 1e-3:
            continue

        target_theta = math.atan2(dy, dx)
        dtheta = target_theta - current_theta

        # Normalize angle to [-pi, pi]
        dtheta = math.atan2(math.sin(dtheta), math.cos(dtheta))

        # Rotation command
        if abs(dtheta) > math.radians(5):  # ignore tiny rotations
            duration_s_rot = abs(dtheta) / angular_speed_rad
            duration_ms_rot = int(duration_s_rot * 1000)
            commands.append(("ROT", dtheta, duration_ms_rot))
            current_theta = target_theta

        # Forward command
        duration_s_fwd = segment_dist / linear_speed
        duration_ms_fwd = int(duration_s_fwd * 1000)
        commands.append(("FWD", segment_dist, duration_ms_fwd))

    return commands


# ===================== SERIAL COMMUNICATION (pyserial) =====================

class MecanumSerialController:
    """
    Sends high-level commands over Serial to Arduino.

    Protocol (text lines ending with '\n'):

      MF <duration_ms> <pwm>
      MB <duration_ms> <pwm>
      RL <duration_ms> <pwm>   (rotate left)
      RR <duration_ms> <pwm>   (rotate right)
      ST

    Arduino sketch will parse these.
    """

    def __init__(self, port="COM3", baudrate=115200, timeout=1.0):
        print(f"Opening serial port {port} at {baudrate} baud...")
        self.ser = serial.Serial(port, baudrate=baudrate, timeout=timeout)
        time.sleep(2.0)  # allow Arduino to reset

    def send_line(self, line: str):
        print(">>", line.strip())
        self.ser.write((line + "\n").encode("utf-8"))

    def read_all_available(self):
        """
        Non-blocking read of all available lines, returns as list of strings.
        """
        lines = []
        while self.ser.in_waiting:
            resp = self.ser.readline().decode(errors="ignore").strip()
            if resp:
                print("<<", resp)
                lines.append(resp)
        return lines

    def move_forward(self, duration_ms, pwm=110):
        self.send_line(f"MF {duration_ms} {pwm}")

    def move_backward(self, duration_ms, pwm=110):
        self.send_line(f"MB {duration_ms} {pwm}")

    def rotate_left(self, duration_ms, pwm=100):
        self.send_line(f"RL {duration_ms} {pwm}")

    def rotate_right(self, duration_ms, pwm=100):
        self.send_line(f"RR {duration_ms} {pwm}")

    def stop(self):
        self.send_line("ST")

    def close(self):
        print("Closing serial port.")
        self.ser.close()


# ===================== EXECUTION WITH REAL-TIME PLOT =====================

def execute_commands_on_robot(
    commands,
    controller,
    robot_marker,
    ax,
    start_pose,
    pwm_linear=110,
    pwm_rot=100
):
    """
    Execute commands and update robot position on the plot in "real time".
    """
    x, y, theta = start_pose
    angular_speed_rad = math.radians(ANGULAR_SPEED_DEG)
    linear_speed = LINEAR_SPEED

    for cmd_type, value, duration_ms in commands:
        move_time_s = duration_ms / 1000.0
        t_start = time.time()
        last_update = t_start

        if cmd_type == "ROT":
            angle_rad = value
            sign = 1.0 if angle_rad > 0 else -1.0

            # send the rotate command
            if angle_rad > 0:
                controller.rotate_left(duration_ms, pwm_rot)
            else:
                controller.rotate_right(duration_ms, pwm_rot)

            while time.time() - t_start < move_time_s:
                now = time.time()
                dt = now - last_update
                last_update = now

                # update orientation
                theta += sign * angular_speed_rad * dt
                theta = math.atan2(math.sin(theta), math.cos(theta))

                robot_marker.set_data([x], [y])
                ax.figure.canvas.draw()
                ax.figure.canvas.flush_events()

                lines = controller.read_all_available()
                if any("OBS" in line for line in lines):
                    print("Obstacle detected by robot. Stopping.")
                    controller.stop()
                    return

                time.sleep(0.02)

        elif cmd_type == "FWD":
            distance = value

            controller.move_forward(duration_ms, pwm_linear)

            while time.time() - t_start < move_time_s:
                now = time.time()
                dt = now - last_update
                last_update = now

                # integrate position
                dx = linear_speed * dt * math.cos(theta)
                dy = linear_speed * dt * math.sin(theta)
                x += dx
                y += dy

                robot_marker.set_data([x], [y])
                ax.figure.canvas.draw()
                ax.figure.canvas.flush_events()

                lines = controller.read_all_available()
                if any("OBS" in line for line in lines):
                    print("Obstacle detected by robot. Stopping.")
                    controller.stop()
                    return

                time.sleep(0.02)

        controller.read_all_available()
        time.sleep(0.2)

    controller.stop()


# ===================== MAIN EXAMPLE =====================

def main():
    # Configuration space for the robot's center, with clearance to walls
    rand_area = [
        ROBOT_RADIUS,
        ROOM_WIDTH - ROBOT_RADIUS,
        ROBOT_RADIUS,
        ROOM_HEIGHT - ROBOT_RADIUS
    ]

    # Start and goal (in meters, inside the room & respecting clearance)
    start = (ROBOT_RADIUS + 0.10, ROBOT_RADIUS + 0.10)
    goal = (ROOM_WIDTH - ROBOT_RADIUS - 1.00, ROOM_HEIGHT - ROBOT_RADIUS - 0.50)

    # Example obstacles: rectangles (ox, oy, w, h) in world coordinates
    # Adjust or remove depending on your actual room.
    obstacle_list = [
        (0.0, 0.8, 1.30, 2.20),
        (2.2, 0.5, 0.90, 2.00),
        (1.30, 1.50, 0.2, 0.2),
    ]

    rrt = RRT(
        start=start,
        goal=goal,
        rand_area=rand_area,
        obstacle_list=obstacle_list,
        expand_dist=0.30,
        goal_sample_rate=15,
        max_iter=1000
    )

    path = rrt.plan()
    if path is None:
        print("No path found. Exiting.")
        return

    print("Planned path waypoints:")
    for p in path:
        print(p)

    # ====== Plot the RRT tree and planned path ======
    plt.ion()  # interactive mode ON

    fig, ax = plt.subplots()

    # Room boundary
    ax.set_xlim(0, ROOM_WIDTH)
    ax.set_ylim(0, ROOM_HEIGHT)
    ax.set_aspect('equal', adjustable='box')

    # Obstacles
    for (ox, oy, w, h) in obstacle_list:
        rect = plt.Rectangle((ox, oy), w, h, fill=True, alpha=0.3)
        ax.add_patch(rect)

    # RRT tree (all edges)
    for node in rrt.node_list:
        if node.parent is not None:
            ax.plot(
                [node.x, node.parent.x],
                [node.y, node.parent.y],
                linestyle='-.',
                linewidth=0.5
            )

    # Final path
    px = [p[0] for p in path]
    py = [p[1] for p in path]
    ax.plot(px, py, linewidth=2, label='Planned path')

    # Start and goal
    ax.plot(start[0], start[1], 'go', label='Start')
    ax.plot(goal[0], goal[1], 'ro', label='Goal')

    # Robot marker (real-time position)
    robot_marker, = ax.plot(start[0], start[1], 'bo', markersize=10, label='Robot')

    ax.set_title('RRT Planned Path in 3.20m x 3.05m Room')
    ax.set_xlabel('X (m)')
    ax.set_ylabel('Y (m)')
    ax.grid(True)
    ax.legend()

    fig.show()
    fig.canvas.draw()
    fig.canvas.flush_events()

    # Convert path to motion commands using tuned speeds
    commands = path_to_motion_commands(
        path,
        linear_speed=LINEAR_SPEED,
        angular_speed_deg=ANGULAR_SPEED_DEG
    )

    print("\nMotion commands:")
    for c in commands:
        print(c)

    # Initial robot pose: position = start, heading along +x (theta = 0)
    start_pose = (start[0], start[1], 0.0)

    # Connect to Arduino (adjust COM port!)
    try:
        controller = MecanumSerialController(port="COM3", baudrate=115200)
    except serial.SerialException as e:
        print("ERROR opening serial port:", e)
        return

    try:
        execute_commands_on_robot(
            commands,
            controller,
            robot_marker,
            ax,
            start_pose,
            pwm_linear=110,
            pwm_rot=100
        )
    finally:
        controller.close()

    # Keep plot open at the end
    print("Done. Close the plot window to exit.")
    plt.ioff()
    plt.show()


if __name__ == "__main__":
    main()
