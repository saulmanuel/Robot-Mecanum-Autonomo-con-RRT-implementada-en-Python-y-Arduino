import math
import random
import time
import serial
import matplotlib.pyplot as plt  # for plotting

# ===================== ROBOT & ROOM PARAMETERS =====================

ROOM_WIDTH = 3.05   # X (m)
ROOM_HEIGHT = 3.20  # Y (m)

ROBOT_LENGTH = 0.20   # 20 cm
ROBOT_WIDTH = 0.15    # 15 cm
WHEEL_DIAMETER = 0.06 # 60 mm
WHEEL_RADIUS = WHEEL_DIAMETER / 2.0

ROBOT_RADIUS = math.hypot(ROBOT_LENGTH / 2.0, ROBOT_WIDTH / 2.0)

# These are the "ideal" speeds used to convert distances → times
LINEAR_SPEED = 0.24        # m/s
ANGULAR_SPEED_DEG = 64     # deg/s

# If the robot overshoots, set <1.0. If it falls short, set >1.0
LINEAR_TIME_SCALE = 0.9
ANGULAR_TIME_SCALE = 1.0


def get_rand_area():
    return [
        ROBOT_RADIUS,
        ROOM_WIDTH - ROBOT_RADIUS,
        ROBOT_RADIUS,
        ROOM_HEIGHT - ROBOT_RADIUS
    ]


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
        return dlist.index(min(dlist))

    def collision_check(self, from_node, to_node):
        return collision_free_segment(
            (from_node.x, from_node.y),
            (to_node.x, to_node.y),
            self.obstacle_list,
            inflation=ROBOT_RADIUS
        )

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
        return path[::-1]


# ===================== GEOMETRY / COLLISION HELPERS =====================

def collision_free_segment(p1, p2, obstacle_list, inflation=ROBOT_RADIUS):
    (x1, y1) = p1
    (x2, y2) = p2

    for (ox, oy, w, h) in obstacle_list:
        inflated_ox = ox - inflation
        inflated_oy = oy - inflation
        inflated_w = w + 2 * inflation
        inflated_h = h + 2 * inflation

        for t in [i / 20.0 for i in range(21)]:
            x = x1 + (x2 - x1) * t
            y = y1 + (y2 - y1) * t
            if (inflated_ox <= x <= inflated_ox + inflated_w) and \
               (inflated_oy <= y <= inflated_oy + inflated_h):
                return False
    return True


def simplify_path(path, obstacle_list):
    if path is None or len(path) <= 2:
        return path

    new_path = [path[0]]
    idx = 0

    while idx < len(path) - 1:
        next_idx = idx + 1
        for j in range(len(path) - 1, idx, -1):
            if collision_free_segment(path[idx], path[j], obstacle_list, inflation=ROBOT_RADIUS):
                next_idx = j
                break
        new_path.append(path[next_idx])
        idx = next_idx

    return new_path


# ===================== DYNAMIC OBSTACLE HANDLING (ULTRASONIC) =====================

def add_dynamic_obstacle(obstacle_list, x, y, theta, obs_distance_m, size=0.35):
    if obs_distance_m is None or obs_distance_m <= 0:
        obs_distance_m = 0.30

    center_dist = max(0.10, obs_distance_m - ROBOT_RADIUS * 0.5)
    cx = x + center_dist * math.cos(theta)
    cy = y + center_dist * math.sin(theta)

    ox = cx - size / 2.0
    oy = cy - size / 2.0
    obstacle_list.append((ox, oy, size, size))
    print(f"Added dynamic obstacle at approx ({cx:.2f}, {cy:.2f}) size {size:.2f}m.")


def replan_from_current_pose(x, y, theta, goal, obstacle_list):
    print("Replanning path from current pose...")

    rand_area = get_rand_area()

    rrt = RRT(
        start=(x, y),
        goal=goal,
        rand_area=rand_area,
        obstacle_list=obstacle_list,
        expand_dist=0.30,
        goal_sample_rate=15,
        max_iter=1000
    )

    new_path = rrt.plan()
    if new_path is None:
        print("RRT replanning failed (no path).")
        return []

    simple_new_path = simplify_path(new_path, obstacle_list)

    print("New replanned waypoints:")
    for p in simple_new_path:
        print(p)

    commands = path_to_motion_commands(
        simple_new_path,
        linear_speed=LINEAR_SPEED,
        angular_speed_deg=ANGULAR_SPEED_DEG
    )
    print("New motion commands after replanning:")
    for c in commands:
        print(c)

    return commands


# ===================== PATH → ROBOT COMMANDS =====================

def path_to_motion_commands(path, linear_speed=LINEAR_SPEED, angular_speed_deg=ANGULAR_SPEED_DEG):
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
        dtheta = math.atan2(math.sin(dtheta), math.cos(dtheta))

        # Rotation
        if abs(dtheta) > math.radians(3):
            duration_s_rot = abs(dtheta) / angular_speed_rad
            duration_ms_rot = int(duration_s_rot * 1000 * ANGULAR_TIME_SCALE)
            commands.append(("ROT", dtheta, max(duration_ms_rot, 50)))
            current_theta = target_theta

        # Forward
        duration_s_fwd = segment_dist / linear_speed
        duration_ms_fwd = int(duration_s_fwd * 1000 * LINEAR_TIME_SCALE)
        commands.append(("FWD", segment_dist, max(duration_ms_fwd, 50)))

    return commands


# ===================== SERIAL COMMUNICATION (pyserial) =====================

class MecanumSerialController:
    def __init__(self, port="COM3", baudrate=115200, timeout=1.0):
        print(f"Opening serial port {port} at {baudrate} baud...")
        self.ser = serial.Serial(port, baudrate=baudrate, timeout=timeout)
        time.sleep(2.0)  # allow Arduino reset
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()

    def send_line(self, line: str):
        print(">>", line.strip())
        self.ser.write((line + "\n").encode("utf-8"))

    def read_all_available(self):
        lines = []
        while self.ser.in_waiting:
            resp = self.ser.readline().decode(errors="ignore").strip()
            if resp:
                print("<<", resp)
                lines.append(resp)
        return lines

    def move_forward(self, duration_ms, pwm=100):
        self.send_line(f"MF {duration_ms} {pwm}")

    def move_backward(self, duration_ms, pwm=100):
        self.send_line(f"MB {duration_ms} {pwm}")

    def rotate_left(self, duration_ms, pwm=90):
        self.send_line(f"RL {duration_ms} {pwm}")

    def rotate_right(self, duration_ms, pwm=90):
        self.send_line(f"RR {duration_ms} {pwm}")

    def stop(self):
        self.send_line("ST")

    def close(self):
        print("Closing serial port.")
        self.ser.close()


# ===================== EXECUTION WITH REAL-TIME PLOT =====================

def _check_for_obstacle_and_replan(
    controller,
    lines,
    x,
    y,
    theta,
    robot_marker,
    ax,
    obstacle_list,
    goal,
    pwm_linear,
    pwm_rot
):
    obs_detected = False
    obs_distance_m = None

    for line in lines:
        if line.startswith("OBS"):
            obs_detected = True
            parts = line.split()
            if len(parts) >= 2:
                try:
                    dist_cm = float(parts[1])
                    obs_distance_m = dist_cm / 100.0
                except ValueError:
                    obs_distance_m = None
            break

    if not obs_detected:
        return False

    print("Obstacle detected by robot. Stopping and replanning...")
    controller.stop()

    add_dynamic_obstacle(obstacle_list, x, y, theta, obs_distance_m)

    new_commands = replan_from_current_pose(x, y, theta, goal, obstacle_list)
    if not new_commands:
        print("No valid new path found, stopping.")
        return True

    execute_commands_on_robot(
        new_commands,
        controller,
        robot_marker,
        ax,
        (x, y, theta),
        obstacle_list,
        goal,
        pwm_linear,
        pwm_rot
    )

    return True


def execute_commands_on_robot(
    commands,
    controller,
    robot_marker,
    ax,
    start_pose,
    obstacle_list,
    goal,
    pwm_linear=100,
    pwm_rot=90
):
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

            if angle_rad > 0:
                controller.rotate_left(duration_ms, pwm_rot)
            else:
                controller.rotate_right(duration_ms, pwm_rot)

            while time.time() - t_start < move_time_s:
                now = time.time()
                dt = now - last_update
                last_update = now

                theta += sign * angular_speed_rad * dt
                theta = math.atan2(math.sin(theta), math.cos(theta))

                robot_marker.set_data([x], [y])
                ax.figure.canvas.draw()
                ax.figure.canvas.flush_events()

                lines = controller.read_all_available()
                if _check_for_obstacle_and_replan(
                    controller,
                    lines,
                    x,
                    y,
                    theta,
                    robot_marker,
                    ax,
                    obstacle_list,
                    goal,
                    pwm_linear,
                    pwm_rot
                ):
                    return

                time.sleep(0.02)

        elif cmd_type == "FWD":
            distance = value  # kept for logging if needed

            controller.move_forward(duration_ms, pwm_linear)

            while time.time() - t_start < move_time_s:
                now = time.time()
                dt = now - last_update
                last_update = now

                dx = linear_speed * dt * math.cos(theta)
                dy = linear_speed * dt * math.sin(theta)
                x += dx
                y += dy

                robot_marker.set_data([x], [y])
                ax.figure.canvas.draw()
                ax.figure.canvas.flush_events()

                lines = controller.read_all_available()
                if _check_for_obstacle_and_replan(
                    controller,
                    lines,
                    x,
                    y,
                    theta,
                    robot_marker,
                    ax,
                    obstacle_list,
                    goal,
                    pwm_linear,
                    pwm_rot
                ):
                    return

                time.sleep(0.02)

        controller.read_all_available()
        time.sleep(0.2)

    controller.stop()


# ===================== MAIN EXAMPLE =====================

def main():
    rand_area = get_rand_area()

    # Start / goal inside the room (you can adapt these to match PPT points)
    start = (ROBOT_RADIUS + 0.10, ROBOT_RADIUS + 0.10)
    goal = (ROOM_WIDTH - ROBOT_RADIUS - 1.00, ROOM_HEIGHT - ROBOT_RADIUS - 0.60)

    # Static obstacles as rectangles (ox, oy, w, h)
    obstacle_list = [
        (0.0, 0.8, 1.30, 2.20),
        (2.2, 0.5, 0.90, 2.00),
        (1.30, 1.40, 0.25, 0.2),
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

    print("Raw planned path waypoints:")
    for p in path:
        print(p)

    simple_path = simplify_path(path, obstacle_list)

    print("\nSimplified path waypoints:")
    for p in simple_path:
        print(p)

    # ====== Plot environment, tree and path (UNCHANGED) ======
    plt.ion()
    fig, ax = plt.subplots()

    ax.set_xlim(0, ROOM_WIDTH)
    ax.set_ylim(0, ROOM_HEIGHT)
    ax.set_aspect('equal', adjustable='box')

    for (ox, oy, w, h) in obstacle_list:
        rect = plt.Rectangle((ox, oy), w, h, fill=True, alpha=0.3)
        ax.add_patch(rect)

    for node in rrt.node_list:
        if node.parent is not None:
            ax.plot(
                [node.x, node.parent.x],
                [node.y, node.parent.y],
                linestyle='-.',
                linewidth=0.5
            )

    px_raw = [p[0] for p in path]
    py_raw = [p[1] for p in path]
    ax.plot(px_raw, py_raw, linewidth=1, linestyle='--', label='Raw RRT path')

    px = [p[0] for p in simple_path]
    py = [p[1] for p in simple_path]
    ax.plot(px, py, linewidth=2, label='Simplified path')

    ax.plot(start[0], start[1], 'go', label='Start')
    ax.plot(goal[0], goal[1], 'ro', label='Goal')

    robot_marker, = ax.plot(start[0], start[1], 'bo', markersize=10, label='Robot')

    ax.set_title('RRT Planned Path in 3.20m x 3.05m Room')
    ax.set_xlabel('X (m)')
    ax.set_ylabel('Y (m)')
    ax.grid(True)
    ax.legend()

    fig.show()
    fig.canvas.draw()
    fig.canvas.flush_events()

    commands = path_to_motion_commands(
        simple_path,
        linear_speed=LINEAR_SPEED,
        angular_speed_deg=ANGULAR_SPEED_DEG
    )

    print("\nMotion commands:")
    for c in commands:
        print(c)

    start_pose = (start[0], start[1], 0.0)

    try:
        # ⚠️ CHANGE PORT HERE to match your Arduino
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
            obstacle_list,
            goal,
            pwm_linear=100,
            pwm_rot=90
        )
    finally:
        controller.close()

    print("Done. Close the plot window to exit.")
    plt.ioff()
    plt.show()


if __name__ == "__main__":
    main()
