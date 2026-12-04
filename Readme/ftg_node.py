
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from builtin_interfaces.msg import Time as MsgTime
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry, Path, OccupancyGrid
from geometry_msgs.msg import PoseStamped, Point
from ackermann_msgs.msg import AckermannDriveStamped
from visualization_msgs.msg import Marker


class FollowTheGapZandvoort(Node):
    def __init__(self):
        super().__init__('ftg_zandvoort_kristopher')

        # --- Parámetros configurables por consola (hasta 4 agentes) ---
        self.declare_parameter('is_opponent', False)
        self.declare_parameter('agent_name', 'ego')
        self.declare_parameter('v_max', 6.5)
        self.declare_parameter('v_min', 1.4)
        self.declare_parameter('center_bias', 0.35)
        self.declare_parameter('lane_bias', 0.0)
        self.declare_parameter('hud_scale', 1.35)
        self.declare_parameter('hud_x', 9999.0)
        self.declare_parameter('hud_y', 9999.0)

        self.is_opponent = self.get_parameter('is_opponent').get_parameter_value().bool_value
        self.agent_name = self.get_parameter('agent_name').get_parameter_value().string_value
        if self.agent_name != 'ego':
            self.is_opponent = True
        elif self.is_opponent:
            self.agent_name = 'opp'

        self.v_max = self.get_parameter('v_max').get_parameter_value().double_value
        self.v_min = self.get_parameter('v_min').get_parameter_value().double_value
        self.center_bias = self.get_parameter('center_bias').get_parameter_value().double_value
        self.lane_bias = self.get_parameter('lane_bias').get_parameter_value().double_value
        self.hud_scale = self.get_parameter('hud_scale').get_parameter_value().double_value
        self.manual_hud_x = self.get_parameter('hud_x').get_parameter_value().double_value
        self.manual_hud_y = self.get_parameter('hud_y').get_parameter_value().double_value

        # --- Parámetros de manejo (sin cambios) ---
        self.fov_deg = 78.0
        self.max_lidar_range = 12.0
        self.disparity_threshold = 0.22
        self.car_half_width = 0.23
        self.bubble_radius = 0.24
        self.corridor_half_width = 0.24

        self.kp_base = 0.90
        self.kd_steer = 0.16
        self.prev_target_angle = 0.0
        self.prev_steer_cmd = 0.0
        self.current_speed = 0.0

        # --- Estado del Contador de Vueltas, Cronómetro y Distancia ---
        self.start_pos = None
        self.prev_pos = None
        self.last_traj_pos = None
        self.lap_count = 0
        self.target_laps = 10
        self.lap_start_time = None
        self.lap_times = []
        self.lap_distances = []
        self.current_lap_dist = 0.0
        self.total_dist = 0.0
        self.best_lap = None
        self.left_start_zone = False
        self.zone_radius = 3.2
        self.leave_zone_dist = 8.0
        self.min_lap_time = 10.0

        # Control de tiempos y tramos cortos de trayectoria (O(1) siempre fluido)
        self.zero_stamp = MsgTime(sec=0, nanosec=0)
        self.last_print_time = 0.0
        self.last_path_pub_time = 0.0
        self.last_target_pub_time = 0.0
        self.chunk_base_id = 100
        self.chunk_idx = 0
        self.chunk_max_points = 20
        self.current_chunk = []

        # --- Identidad visual y posición fija del HUD por robot ---
        self.hud_meta = {
            'ego':  (0, 'EGO (Kristopher)', (1.00, 0.45, 0.00)),
            'opp':  (1, 'ROBOT 2 (Azul)',   (0.05, 0.25, 0.90)),
            'opp2': (2, 'ROBOT 3 (Verde)',  (0.00, 0.58, 0.15)),
            'opp3': (3, 'ROBOT 4 (Rojo)',   (0.85, 0.08, 0.10)),
        }
        self.hud_id, self.hud_label, self.fixed_color = self.hud_meta.get(
            self.agent_name, (0, self.agent_name.upper(), (0.05, 0.05, 0.05))
        )
        fallback_corners = {
            'ego':  (-12.0,  22.0),
            'opp':  ( 35.0,  22.0),
            'opp2': (-12.0, -35.0),
            'opp3': ( 35.0, -35.0),
        }
        self.hud_pos = fallback_corners.get(self.agent_name, (-12.0, 22.0))

        # --- Trayectoria fina por vuelta (solo para Ego) ---
        self.path_msg = Path()
        self.path_msg.header.frame_id = 'map'
        self.lap_colors = [
            (1.00, 0.45, 0.00),  # Vuelta 0: Naranja
            (0.05, 0.35, 1.00),  # Vuelta 1: Azul
            (0.00, 0.72, 0.22),  # Vuelta 2: Verde
            (0.65, 0.00, 0.88),  # Vuelta 3: Morado
            (0.92, 0.08, 0.10),  # Vuelta 4: Rojo
        ]

        if self.agent_name == 'ego':
            scan_topic = '/scan'
            odom_topic = '/ego_racecar/odom'
            drive_topic = '/drive'
            self.frame_id = 'ego_racecar/base_link'
        else:
            scan_topic = f'/{self.agent_name}_scan'
            odom_topic = f'/{self.agent_name}_racecar/odom'
            drive_topic = f'/{self.agent_name}_drive'
            self.frame_id = f'{self.agent_name}_racecar/base_link'

        # QoS depth=1 para procesar siempre el último dato sin acumular retraso
        latest_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.scan_sub = self.create_subscription(LaserScan, scan_topic, self.scan_callback, latest_qos)
        self.odom_sub = self.create_subscription(Odometry, odom_topic, self.odom_callback, latest_qos)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, drive_topic, 10)
        self.hud_pub = self.create_publisher(Marker, '/ftg_hud_marker', 10)

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)

        if not self.is_opponent:
            self.target_pub = self.create_publisher(Marker, '/ftg_target_marker', 10)
            self.traj_marker_pub = self.create_publisher(Marker, '/ftg_trajectory_marker', 5)
            self.path_pub = self.create_publisher(Path, '/ftg_path', 10)
            self.traj_marker = Marker()
            self.traj_marker.header.frame_id = 'map'
            self.traj_marker.ns = 'racing_line'
            self.traj_marker.id = 1
            self.traj_marker.type = Marker.LINE_STRIP
            self.traj_marker.action = Marker.ADD
            self.traj_marker.pose.orientation.w = 1.0
            self.traj_marker.scale.x = 0.09
            self.traj_marker.color.a = 0.95
            self.traj_dirty = False
            self.traj_timer = self.create_timer(0.08, self.traj_timer_callback)

        # Timer dedicado a 10 Hz para que los 4 HUD se actualicen con total fluidez
        self.hud_timer = self.create_timer(0.10, self.hud_timer_callback)

        self.get_logger().info(f'Nodo FTG iniciado: {self.hud_label} | v_max={self.v_max} m/s')

    def map_callback(self, msg: OccupancyGrid):
        if abs(self.manual_hud_x) < 9000.0 and abs(self.manual_hud_y) < 9000.0:
            self.hud_pos = (self.manual_hud_x, self.manual_hud_y)
            return

        grid = np.array(msg.data, dtype=np.int16).reshape((msg.info.height, msg.info.width))
        ys, xs = np.where(grid >= 50)
        if len(xs) == 0:
            return

        res = msg.info.resolution
        ox = msg.info.origin.position.x
        oy = msg.info.origin.position.y

        min_x = ox + float(np.min(xs)) * res
        max_x = ox + float(np.max(xs)) * res
        min_y = oy + float(np.min(ys)) * res
        max_y = oy + float(np.max(ys)) * res

        pad_x = 10.0
        pad_y = 4.5
        corners = {
            'ego':  (min_x + pad_x, max_y + pad_y),
            'opp':  (max_x - pad_x, max_y + pad_y),
            'opp2': (min_x + pad_x, min_y - pad_y),
            'opp3': (max_x - pad_x, min_y - pad_y),
        }
        self.hud_pos = corners.get(self.agent_name, (min_x + pad_x, max_y + pad_y))

    def get_current_lap_color(self):
        if self.is_opponent:
            return self.fixed_color
        return self.lap_colors[self.lap_count % len(self.lap_colors)]

    def hud_timer_callback(self):
        elapsed = (time.time() - self.lap_start_time) if self.lap_start_time is not None else 0.0
        self.publish_hud_marker(elapsed)

    def odom_callback(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        now = time.time()

        if self.start_pos is None:
            q = msg.pose.pose.orientation
            yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z),
            )
            self.start_pos = (x, y)
            self.start_dir = (math.cos(yaw), math.sin(yaw))
            self.prev_along = 0.0
            self.min_lap_dist = 210.0
            self.min_lap_time = 20.0
            self.prev_pos = (x, y)
            self.last_traj_pos = (x, y)
            self.lap_start_time = now
            if not self.is_opponent:
                self.reset_lap_trajectory(x, y)
            return

        step_dist = math.hypot(x - self.prev_pos[0], y - self.prev_pos[1])
        if 0.002 < step_dist < 2.0:
            self.current_lap_dist += step_dist
            self.total_dist += step_dist
            self.prev_pos = (x, y)

        dx = x - self.start_pos[0]
        dy = y - self.start_pos[1]
        ux, uy = self.start_dir
        along = dx * ux + dy * uy
        lateral = abs(-dx * uy + dy * ux)

        elapsed_current = now - self.lap_start_time
        crossed_finish_line = (
            self.prev_along < 0.0 <= along
            and along < 3.0
            and lateral <= 2.4
            and self.current_lap_dist >= self.min_lap_dist
            and elapsed_current >= self.min_lap_time
        )
        self.prev_along = along

        if crossed_finish_line:
            self.lap_count += 1
            self.lap_times.append(elapsed_current)
            self.lap_distances.append(self.current_lap_dist)
            if self.best_lap is None or elapsed_current < self.best_lap:
                self.best_lap = elapsed_current

            completed_dist = self.current_lap_dist
            self.current_lap_dist = 0.0
            self.lap_start_time = now

            if not self.is_opponent:
                self.reset_lap_trajectory(x, y)
                self.print_dashboard(elapsed_current, completed_dist, lap_completed=True)
            self.publish_hud_marker(0.0)
            return

        if not self.is_opponent:
            if math.hypot(x - self.last_traj_pos[0], y - self.last_traj_pos[1]) >= 0.38:
                self.last_traj_pos = (x, y)
                self.append_trajectory_chunk_point(x, y, msg)

            if (
                self.path_pub.get_subscription_count() > 0
                and len(self.path_msg.poses) > 0
                and (now - self.last_path_pub_time >= 1.0)
            ):
                self.last_path_pub_time = now
                self.path_msg.header.stamp = self.zero_stamp
                self.path_pub.publish(self.path_msg)

            if now - self.last_print_time >= 0.20:
                self.last_print_time = now
                self.print_dashboard(elapsed_current, self.current_lap_dist, lap_completed=False)

    def reset_lap_trajectory(self, x: float, y: float):
        self.path_msg.poses.clear()
        if self.path_pub.get_subscription_count() > 0:
            self.path_msg.header.stamp = self.zero_stamp
            self.path_pub.publish(self.path_msg)

        del_all = Marker()
        del_all.header.frame_id = 'map'
        del_all.header.stamp = self.zero_stamp
        del_all.action = Marker.DELETEALL
        self.traj_marker_pub.publish(del_all)

        self.traj_marker.points.clear()
        self.traj_marker.points.append(Point(x=float(x), y=float(y), z=0.01))
        self.traj_dirty = False
        self.last_traj_pos = (x, y)

    def append_trajectory_chunk_point(self, x: float, y: float, odom_msg: Odometry):
        if self.path_pub.get_subscription_count() > 0:
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.header.stamp = self.zero_stamp
            pose.pose = odom_msg.pose.pose
            self.path_msg.poses.append(pose)

        self.traj_marker.points.append(Point(x=float(x), y=float(y), z=0.01))
        self.traj_dirty = True

    def traj_timer_callback(self):
        if not self.traj_dirty or len(self.traj_marker.points) < 2:
            return
        self.traj_dirty = False
        r, g, b = self.get_current_lap_color()
        self.traj_marker.header.stamp = self.zero_stamp
        self.traj_marker.color.r = float(r)
        self.traj_marker.color.g = float(g)
        self.traj_marker.color.b = float(b)
        self.traj_marker_pub.publish(self.traj_marker)

    def publish_hud_marker(self, current_lap_time: float):
        best_str = f"{self.best_lap:.2f}s" if self.best_lap else "--.--s"
        last_str = f"{self.lap_times[-1]:.2f}s" if self.lap_times else "--.--s"

        r, g, b = self.get_current_lap_color()

        marker = Marker()
        marker.header.frame_id = 'map'
        marker.header.stamp = self.zero_stamp
        marker.ns = f'hud_{self.agent_name}'
        marker.id = self.hud_id
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD

        marker.pose.position.x = float(self.hud_pos[0])
        marker.pose.position.y = float(self.hud_pos[1])
        marker.pose.position.z = 1.0
        marker.scale.z = float(self.hud_scale)

        marker.color.r = float(r)
        marker.color.g = float(g)
        marker.color.b = float(b)
        marker.color.a = 1.0

        marker.text = (
            f"{self.hud_label}\n"
            f"Lap: {self.lap_count}/{self.target_laps} | Time: {current_lap_time:.1f}s\n"
            f"Dist: {self.current_lap_dist:.1f}m | Vel: {self.current_speed:.1f}m/s\n"
            f"Last: {last_str} | Best: {best_str}"
        )
        self.hud_pub.publish(marker)

    def publish_target_marker(self, target_dist: float, target_angle: float):
        if self.is_opponent:
            return
        now = time.time()
        if now - self.last_target_pub_time < 0.04:
            return
        self.last_target_pub_time = now

        marker = Marker()
        marker.header.frame_id = self.frame_id
        marker.header.stamp = self.zero_stamp
        marker.ns = 'target_gap'
        marker.id = 1
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        marker.pose.position.x = float(target_dist * math.cos(target_angle))
        marker.pose.position.y = float(target_dist * math.sin(target_angle))
        marker.pose.position.z = 0.12
        marker.scale.x = 0.28
        marker.scale.y = 0.28
        marker.scale.z = 0.28

        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.1, 0.90, 0.1, 0.95
        self.target_pub.publish(marker)

    def print_dashboard(self, current_lap_time: float, lap_dist: float, lap_completed: bool):
        best_str = f"{self.best_lap:.3f} s" if self.best_lap else "--.--- s"
        last_str = f"{self.lap_times[-1]:.3f} s" if self.lap_times else "--.--- s"

        if lap_completed:
            avg_dist = float(np.mean(self.lap_distances))
            print("\n" + "=" * 78)
            print(
                f" [META] VUELTA {self.lap_count} | "
                f"Tiempo: {current_lap_time:.3f} s | "
                f"Distancia Vuelta: {lap_dist:.2f} m | "
                f"Prom. Dist: {avg_dist:.2f} m"
            )
            print("=" * 78)

        print(
            f"\r[ZANDVOORT | K. Pacheco] "
            f"Vuelta: {self.lap_count}/{self.target_laps} | "
            f"Tiempo: {current_lap_time:6.2f}s | "
            f"Dist: {self.current_lap_dist:6.1f}m | "
            f"Ultima: {last_str} | "
            f"Mejor: {best_str} | Vel: {self.current_speed:4.1f}m/s",
            end="",
            flush=True,
        )

    def apply_disparity_extender(self, ranges: np.ndarray, angle_inc: float) -> np.ndarray:
        proc = np.array(ranges, dtype=np.float32)
        proc = np.nan_to_num(proc, nan=0.0, posinf=self.max_lidar_range, neginf=0.0)

        kernel = np.ones(3, dtype=np.float32) / 3.0
        proc = np.convolve(proc, kernel, mode='same')
        proc = np.clip(proc, 0.0, self.max_lidar_range)

        diffs = np.abs(np.diff(proc))
        disparities = np.where(diffs > self.disparity_threshold)[0]
        for idx in disparities:
            closer_dist = min(proc[idx], proc[idx + 1])
            if closer_dist <= 0.05:
                continue
            angle_span = math.atan2(self.car_half_width, closer_dist)
            num_samples = int(math.ceil(angle_span / angle_inc))
            if proc[idx] < proc[idx + 1]:
                end_i = min(len(proc), idx + 1 + num_samples)
                proc[idx + 1 : end_i] = np.minimum(proc[idx + 1 : end_i], closer_dist)
            else:
                start_i = max(0, idx - num_samples + 1)
                proc[start_i : idx + 1] = np.minimum(proc[start_i : idx + 1], closer_dist)

        return proc

    def apply_safety_bubble(self, proc_ranges: np.ndarray, angle_inc: float) -> np.ndarray:
        valid_idx = np.where(proc_ranges > 0.05)[0]
        if len(valid_idx) == 0:
            return proc_ranges

        min_idx = valid_idx[np.argmin(proc_ranges[valid_idx])]
        min_dist = proc_ranges[min_idx]

        if min_dist > 1.6:
            return proc_ranges

        angle_bubble = math.atan2(self.bubble_radius, max(min_dist, 0.1))
        bubble_samples = int(math.ceil(angle_bubble / angle_inc))

        start_i = max(0, min_idx - bubble_samples)
        end_i = min(len(proc_ranges), min_idx + bubble_samples + 1)
        proc_ranges[start_i:end_i] = 0.0
        return proc_ranges

    def find_max_gap(self, free_space_ranges: np.ndarray):
        max_r = float(np.max(free_space_ranges))
        threshold = max(1.05, 0.42 * max_r)
        mask = free_space_ranges > threshold

        padded = np.concatenate(([False], mask, [False]))
        starts = np.where(padded[1:] & ~padded[:-1])[0]
        ends = np.where(~padded[1:] & padded[:-1])[0]

        if len(starts) == 0:
            mask_nonzero = free_space_ranges > 0.15
            padded_nz = np.concatenate(([False], mask_nonzero, [False]))
            starts = np.where(padded_nz[1:] & ~padded_nz[:-1])[0]
            ends = np.where(~padded_nz[1:] & padded_nz[:-1])[0]
            if len(starts) == 0:
                return 0, len(free_space_ranges) - 1

        best_gap_idx = 0
        best_score = -1.0
        for g in range(len(starts)):
            s, e = starts[g], ends[g] - 1
            width = e - s + 1
            if width < 4:
                continue
            gap_depth = float(np.max(free_space_ranges[s : e + 1]))
            score = gap_depth * math.sqrt(width)
            if score > best_score:
                best_score = score
                best_gap_idx = g

        return starts[best_gap_idx], ends[best_gap_idx] - 1

    def find_best_point(self, start_i: int, end_i: int, ranges: np.ndarray, c_bias: float) -> int:
        gap_slice = ranges[start_i : end_i + 1]
        max_dist = np.max(gap_slice)

        deepest_candidates = np.where(gap_slice >= 0.93 * max_dist)[0] + start_i
        deepest_idx = int(np.mean(deepest_candidates))
        center_idx = (start_i + end_i) // 2

        d_weight = 1.0 - c_bias
        return int(d_weight * deepest_idx + c_bias * center_idx)

    def scan_callback(self, data: LaserScan):
        angles = data.angle_min + np.arange(len(data.ranges)) * data.angle_increment
        full_raw = np.nan_to_num(
            np.array(data.ranges, dtype=np.float32),
            nan=self.max_lidar_range,
            posinf=self.max_lidar_range,
            neginf=0.0,
        )

        fov_rad = math.radians(self.fov_deg)
        fov_mask = (angles >= -fov_rad) & (angles <= fov_rad)
        fov_indices = np.where(fov_mask)[0]

        fov_ranges = full_raw[fov_indices]
        fov_angles = angles[fov_indices]

        disp_ranges = self.apply_disparity_extender(fov_ranges, data.angle_increment)
        proc_ranges = self.apply_safety_bubble(disp_ranges.copy(), data.angle_increment)

        x_pts = fov_ranges * np.cos(fov_angles)
        y_pts = fov_ranges * np.sin(fov_angles)
        corridor_mask = (x_pts > 0.05) & (np.abs(y_pts) <= self.corridor_half_width)
        corridor_dist = float(np.min(fov_ranges[corridor_mask])) if np.any(corridor_mask) else self.max_lidar_range

        nose_mask = (x_pts > 0.05) & (np.abs(y_pts) <= 0.18)
        nose_dist = float(np.min(fov_ranges[nose_mask])) if np.any(nose_mask) else self.max_lidar_range

        min_fov_dist = float(np.min(fov_ranges[fov_ranges > 0.05])) if np.any(fov_ranges > 0.05) else self.max_lidar_range

        start_i, end_i = self.find_max_gap(proc_ranges)
        gap_max_dist = float(np.max(proc_ranges[start_i : end_i + 1]))

        approaching_in_straight = (
            (not self.is_opponent)
            and gap_max_dist > 7.5
            and corridor_dist < 5.0
            and gap_max_dist > (corridor_dist + 2.5)
        )

        if gap_max_dist < 4.5 or min_fov_dist < 1.35:
            c_bias = max(self.center_bias, 0.58)
        elif approaching_in_straight:
            c_bias = 0.55
        else:
            c_bias = self.center_bias

        best_i = self.find_best_point(start_i, end_i, proc_ranges, c_bias)
        target_angle = float(fov_angles[best_i])
        target_dist = float(proc_ranges[best_i])

        if self.lane_bias > 0.0 and target_dist > 7.0 and abs(target_angle) < 0.14:
            left_wall_mask = (fov_angles >= math.radians(40.0)) & (fov_angles <= math.radians(78.0)) & (fov_ranges > 0.05)
            if np.any(left_wall_mask):
                left_clearance = float(np.min(fov_ranges[left_wall_mask] * np.sin(fov_angles[left_wall_mask])))
                if left_clearance > 0.80:
                    target_angle += min(self.lane_bias, (left_clearance - 0.80) * 0.14)

        self.publish_target_marker(target_dist, target_angle)

        overtaking_straight = (
            approaching_in_straight
            and target_dist > 7.5
            and abs(target_angle) < 0.22
            and corridor_dist > 1.80
        )

        if target_dist < 4.5:
            kp_dynamic = self.kp_base * 1.22
        elif overtaking_straight:
            kp_dynamic = self.kp_base * 1.05
        else:
            kp_dynamic = self.kp_base * (0.76 if target_dist > 6.5 else 1.04)

        raw_steer = (
            kp_dynamic * target_angle
            + self.kd_steer * (target_angle - self.prev_target_angle)
        )
        raw_steer = float(np.clip(raw_steer, -0.4189, 0.4189))
        self.prev_target_angle = target_angle

        steer_delta = np.clip(raw_steer - self.prev_steer_cmd, -0.15, 0.15)
        steering_angle = float(self.prev_steer_cmd + steer_delta)

        left_door = full_raw[(angles >= math.radians(70.0)) & (angles <= math.radians(105.0))]
        right_door = full_raw[(angles <= math.radians(-70.0)) & (angles >= math.radians(-105.0))]

        if len(left_door) > 0 and np.min(left_door) < 0.26 and steering_angle > 0.0:
            steering_angle = 0.0
        if len(right_door) > 0 and np.min(right_door) < 0.26 and steering_angle < 0.0:
            steering_angle = 0.0

        self.prev_steer_cmd = steering_angle

        abs_steer = abs(steering_angle)
        brake_ref_dist = target_dist if overtaking_straight else min(target_dist, corridor_dist)
        v_brake = math.sqrt(max(0.0, 2.0 * 3.0 * max(0.0, brake_ref_dist - 0.85)))

        if overtaking_straight:
            steer_factor = math.exp(-1.5 * abs_steer)
        else:
            steer_factor = math.exp(-3.4 * abs_steer)

        speed = self.v_min + (self.v_max - self.v_min) * steer_factor
        speed = min(speed, max(self.v_min, v_brake))
        speed = float(np.clip(speed, self.v_min, self.v_max))

        if nose_dist < 0.36 and abs_steer < 0.18:
            speed = 0.0
        elif nose_dist < 0.72:
            speed = min(speed, 0.95)
        elif nose_dist < 1.15:
            speed = min(speed, 1.45)

        self.current_speed = speed

        drive_msg = AckermannDriveStamped()
        drive_msg.header.stamp = self.get_clock().now().to_msg()
        drive_msg.header.frame_id = self.frame_id
        drive_msg.drive.steering_angle = steering_angle
        drive_msg.drive.speed = self.current_speed
        self.drive_pub.publish(drive_msg)


def main(args=None):
    rclpy.init(args=args)
    node = FollowTheGapZandvoort()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\nDeteniendo vehículo...")
    finally:
        try:
            stop_msg = AckermannDriveStamped()
            stop_msg.drive.speed = 0.0
            stop_msg.drive.steering_angle = 0.0
            node.drive_pub.publish(stop_msg)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

