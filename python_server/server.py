import asyncio
import csv
import heapq
import json
import math
import os
import socket
import threading
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse, StreamingResponse
from scipy.optimize import linear_sum_assignment
import uvicorn

# ==============================================================================
# 1. SYSTEM & ARENA CONFIGURATION
# ==============================================================================
CAMERA_INDEX = 0                  # 0 = default webcam, 1 = external USB webcam
ARENA_WIDTH_MM = 2000.0           # Real-world width between corner markers (mm)
ARENA_HEIGHT_MM = 1500.0          # Real-world height between corner markers (mm)

CORNER_IDS = [0, 1, 2, 3]         # [Top-Left, Top-Right, Bottom-Right, Bottom-Left]
OBSTACLE_IDS = set(range(20, 30)) # IDs 20-29 = Obstacles
GOAL_IDS = set(range(30, 40))     # IDs 30-39 = Physical Goal Markers

BOT_IPS = {
    10: "192.168.1.101",
    11: "192.168.1.102",
    12: "192.168.1.103",
}
ESP_CMD_PORT = 8888
PYTHON_TEL_PORT = 8889

REF_VOLTAGE = 6.60                # Floor reference voltage for 2S Li-ion
MIN_SAFE_VOLTAGE = 6.30           # Low-battery alert threshold

LOOKAHEAD_MM = 180.0              # Lookahead distance on smooth path (mm)
GOAL_TOLERANCE_MM = 65.0          # Stop radius around target goal (mm)
OBSTACLE_RADIUS_MM = 180.0        # Safety clearance around obstacles (mm)
CONTROL_HZ = 25.0                 # 25 Hz UDP control loop

# ==============================================================================
# 2. DATA MODELS & SHARED STATE
# ==============================================================================
@dataclass
class BotState:
    bot_id: int
    ip: str
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0
    visible: bool = False
    last_seen: float = 0.0
    v_batt: float = 8.00
    last_telem: float = 0.0
    path: List[Tuple[float, float]] = field(default_factory=list)
    goal: Optional[Tuple[float, float]] = None
    last_plan_obstacles: List[Tuple[float, float]] = field(default_factory=list)

class SystemState:
    def __init__(self):
        self.bots: Dict[int, BotState] = {
            bid: BotState(bot_id=bid, ip=ip) for bid, ip in BOT_IPS.items()
        }
        self.obstacles: Dict[int, Tuple[float, float]] = {}
        self.physical_goals: Dict[int, Tuple[float, float]] = {}
        self.virtual_goal: Optional[Tuple[float, float]] = None
        self.homography: Optional[np.ndarray] = None
        self.latest_frame_jpg: Optional[bytes] = None

        self.running: bool = False
        self.algorithm: str = "ASTAR_PURE_PURSUIT"
        self.constant_speed_mode: bool = True
        self.base_pwm: int = 190
        self.replan_requested: bool = False

        # Manual Override & CSV Telemetry Logger
        self.manual_bot_id: int = 10
        self.manual_cmd: Tuple[int, int] = (0, 0)
        self.logging_active: bool = False
        self.log_file = None
        self.log_writer = None

state = SystemState()

# ==============================================================================
# 3. SMOOTH PATH PLANNER (A* + LINE-OF-SIGHT SHORTCUTTING + SPLINE)
# ==============================================================================
GRID_RES_MM = 50.0
COLS = int(ARENA_WIDTH_MM / GRID_RES_MM)
ROWS = int(ARENA_HEIGHT_MM / GRID_RES_MM)

def is_point_blocked(x: float, y: float, obstacles: List[Tuple[float, float]], margin: float) -> bool:
    if x < 80 or x > ARENA_WIDTH_MM - 80 or y < 80 or y > ARENA_HEIGHT_MM - 80:
        return True
    for ox, oy in obstacles:
        if math.hypot(x - ox, y - oy) < margin:
            return True
    return False

def line_of_sight_clear(p1: Tuple[float, float], p2: Tuple[float, float], obstacles: List[Tuple[float, float]]) -> bool:
    dist = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
    steps = max(2, int(dist / 25.0))
    for i in range(steps + 1):
        t = i / steps
        x = p1[0] + t * (p2[0] - p1[0])
        y = p1[1] + t * (p2[1] - p1[1])
        if is_point_blocked(x, y, obstacles, OBSTACLE_RADIUS_MM):
            return False
    return True

def smooth_path(raw_pts: List[Tuple[float, float]], obstacles: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
    if len(raw_pts) <= 2:
        return raw_pts
    pruned = [raw_pts[0]]
    idx = 0
    while idx < len(raw_pts) - 1:
        far = len(raw_pts) - 1
        while far > idx + 1:
            if line_of_sight_clear(raw_pts[idx], raw_pts[far], obstacles):
                break
            far -= 1
        pruned.append(raw_pts[far])
        idx = far

    dense: List[Tuple[float, float]] = []
    for i in range(len(pruned) - 1):
        p1, p2 = pruned[i], pruned[i + 1]
        seg_len = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
        n_sub = max(1, int(seg_len / 40.0))
        for s in range(n_sub):
            t = s / n_sub
            dense.append((p1[0] + t * (p2[0] - p1[0]), p1[1] + t * (p2[1] - p1[1])))
    dense.append(pruned[-1])
    return dense

def plan_astar(start: Tuple[float, float], goal: Tuple[float, float], obstacles: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
    sx, sy = int(np.clip(start[0] / GRID_RES_MM, 0, COLS - 1)), int(np.clip(start[1] / GRID_RES_MM, 0, ROWS - 1))
    gx, gy = int(np.clip(goal[0] / GRID_RES_MM, 0, COLS - 1)), int(np.clip(goal[1] / GRID_RES_MM, 0, ROWS - 1))

    open_set = [(0.0, (sx, sy))]
    came_from = {}
    g_score = {(sx, sy): 0.0}
    neighbors = [(-1, 0, 1), (1, 0, 1), (0, -1, 1), (0, 1, 1), (-1, -1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (1, 1, 1.414)]

    while open_set:
        _, current = heapq.heappop(open_set)
        if current == (gx, gy):
            path = []
            while current in came_from:
                path.append(((current[0] + 0.5) * GRID_RES_MM, (current[1] + 0.5) * GRID_RES_MM))
                current = came_from[current]
            path.append(start)
            path.reverse()
            path[-1] = goal
            return smooth_path(path, obstacles)

        for dx, dy, cost in neighbors:
            nx, ny = current[0] + dx, current[1] + dy
            if 0 <= nx < COLS and 0 <= ny < ROWS:
                wx, wy = (nx + 0.5) * GRID_RES_MM, (ny + 0.5) * GRID_RES_MM
                if (nx, ny) != (gx, gy) and is_point_blocked(wx, wy, obstacles, OBSTACLE_RADIUS_MM):
                    continue
                tentative = g_score[current] + cost
                if tentative < g_score.get((nx, ny), 1e9):
                    came_from[(nx, ny)] = current
                    g_score[(nx, ny)] = tentative
                    h = math.hypot(gx - nx, gy - ny)
                    heapq.heappush(open_set, (tentative + h, (nx, ny)))

    return [start, goal]

# ==============================================================================
# 4. CONTROLLERS: PURE PURSUIT, POTENTIAL FIELDS, BOIDS & SWEET-SPEED
# ==============================================================================
def compute_sweet_pwm(bot: BotState, raw_pwm: float) -> int:
    if raw_pwm == 0:
        return 0
    if not state.constant_speed_mode:
        return int(np.clip(round(raw_pwm), -255, 255))

    effective_v = max(bot.v_batt, REF_VOLTAGE)
    factor = REF_VOLTAGE / effective_v
    return int(np.clip(round(raw_pwm * factor), -255, 255))

def drive_toward_vector(bot: BotState, vx: float, vy: float, speed_ratio: float = 1.0) -> Tuple[int, int]:
    mag = math.hypot(vx, vy)
    if mag < 1e-3:
        return (0, 0)
    desired_theta = math.atan2(vy, vx)
    alpha = (desired_theta - bot.theta + math.pi) % (2 * math.pi) - math.pi
    cruise = state.base_pwm * np.clip(speed_ratio, 0.5, 1.0)

    if abs(alpha) > math.radians(75):
        turn_pwm = cruise * 0.72
        raw_l, raw_r = (-turn_pwm, turn_pwm) if alpha > 0 else (turn_pwm, -turn_pwm)
    else:
        steer = np.clip(alpha * 1.15, -0.85, 0.85)
        raw_l = cruise * (1.0 - steer)
        raw_r = cruise * (1.0 + steer)

    return compute_sweet_pwm(bot, raw_l), compute_sweet_pwm(bot, raw_r)

def pure_pursuit_step(bot: BotState) -> Tuple[int, int]:
    if not bot.visible or not bot.goal or len(bot.path) == 0:
        return (0, 0)

    dist_to_goal = math.hypot(bot.goal[0] - bot.x, bot.goal[1] - bot.y)
    if dist_to_goal < GOAL_TOLERANCE_MM:
        return (0, 0)

    target = bot.path[-1]
    for pt in bot.path:
        if math.hypot(pt[0] - bot.x, pt[1] - bot.y) >= LOOKAHEAD_MM:
            target = pt
            break

    speed_scale = min(1.0, max(0.55, dist_to_goal / 160.0))
    return drive_toward_vector(bot, target[0] - bot.x, target[1] - bot.y, speed_scale)

def potential_field_step(bot: BotState, goal: Tuple[float, float], obstacles: List[Tuple[float, float]], peers: List[BotState]) -> Tuple[int, int]:
    dist_goal = math.hypot(goal[0] - bot.x, goal[1] - bot.y)
    if dist_goal < GOAL_TOLERANCE_MM:
        return (0, 0)

    fx = (goal[0] - bot.x) / dist_goal
    fy = (goal[1] - bot.y) / dist_goal

    repel_radius = 320.0
    all_hazards = list(obstacles) + [(p.x, p.y) for p in peers if p.bot_id != bot.bot_id and p.visible]
    for hx, hy in all_hazards:
        dx, dy = bot.x - hx, bot.y - hy
        d = math.hypot(dx, dy)
        if 1.0 < d < repel_radius:
            strength = 1.6 * ((1.0 / d) - (1.0 / repel_radius)) * (repel_radius / d)
            fx += (dx / d) * strength * 120.0
            fy += (dy / d) * strength * 120.0

    margin = 160.0
    if bot.x < margin:
        fx += (margin - bot.x) / margin
    if bot.x > ARENA_WIDTH_MM - margin:
        fx -= (bot.x - (ARENA_WIDTH_MM - margin)) / margin
    if bot.y < margin:
        fy += (margin - bot.y) / margin
    if bot.y > ARENA_HEIGHT_MM - margin:
        fy -= (bot.y - (ARENA_HEIGHT_MM - margin)) / margin

    bot.path = [(bot.x, bot.y), (bot.x + fx * 150.0, bot.y + fy * 150.0)]
    speed_scale = min(1.0, max(0.55, dist_goal / 160.0))
    return drive_toward_vector(bot, fx, fy, speed_scale)

def boids_swarm_step(bot: BotState, goal: Optional[Tuple[float, float]], obstacles: List[Tuple[float, float]], peers: List[BotState]) -> Tuple[int, int]:
    visible_peers = [p for p in peers if p.bot_id != bot.bot_id and p.visible]
    sep_x, sep_y = 0.0, 0.0
    ali_x, ali_y = 0.0, 0.0
    coh_x, coh_y = 0.0, 0.0

    for p in visible_peers:
        dx, dy = bot.x - p.x, bot.y - p.y
        d = math.hypot(dx, dy)
        if 1.0 < d < 280.0:
            sep_x += (dx / d) * (280.0 - d) / 280.0
            sep_y += (dy / d) * (280.0 - d) / 280.0
        ali_x += math.cos(p.theta)
        ali_y += math.sin(p.theta)
        coh_x += p.x
        coh_y += p.y

    vx, vy = sep_x * 2.2, sep_y * 2.2
    if visible_peers:
        n = len(visible_peers)
        vx += (ali_x / n) * 0.8 + ((coh_x / n) - bot.x) * 0.0025
        vy += (ali_y / n) * 0.8 + ((coh_y / n) - bot.y) * 0.0025

    if goal is not None:
        dg = math.hypot(goal[0] - bot.x, goal[1] - bot.y)
        if dg > GOAL_TOLERANCE_MM:
            vx += ((goal[0] - bot.x) / dg) * 1.4
            vy += ((goal[1] - bot.y) / dg) * 1.4

    for ox, oy in obstacles:
        dx, dy = bot.x - ox, bot.y - oy
        d = math.hypot(dx, dy)
        if 1.0 < d < 280.0:
            vx += (dx / d) * 2.5
            vy += (dy / d) * 2.5

    bot.path = [(bot.x, bot.y), (bot.x + vx * 140.0, bot.y + vy * 140.0)]
    return drive_toward_vector(bot, vx, vy, 0.85)

# ==============================================================================
# 5. CSV LOGGER & OVERHEAD ARUCO VISION THREAD
# ==============================================================================
def toggle_csv_logging(enable: bool):
    if enable and not state.logging_active:
        os.makedirs("logs", exist_ok=True)
        fname = f"logs/run_{time.strftime('%Y%m%d_%H%M%S')}_{state.algorithm}_const{int(state.constant_speed_mode)}.csv"
        state.log_file = open(fname, "w", newline="", encoding="utf-8")
        state.log_writer = csv.writer(state.log_file)
        state.log_writer.writerow(["timestamp", "algo", "const_speed", "bot_id", "x_mm", "y_mm", "theta_rad", "v_batt", "pwm_l", "pwm_r"])
        state.logging_active = True
        print(f"[LOG] Recording started -> {fname}")
    elif not enable and state.logging_active:
        state.logging_active = False
        if state.log_file:
            state.log_file.close()
            state.log_file = None
        print("[LOG] Recording saved and closed.")

def vision_loop():
    cap = cv2.VideoCapture(CAMERA_INDEX)
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    detector = cv2.aruco.ArucoDetector(aruco_dict, cv2.aruco.DetectorParameters())

    dst_pts = np.array([
        [0.0, 0.0],
        [ARENA_WIDTH_MM, 0.0],
        [ARENA_WIDTH_MM, ARENA_HEIGHT_MM],
        [0.0, ARENA_HEIGHT_MM]
    ], dtype=np.float32)

    while True:
        ret, frame = cap.read()
        if not ret:
            time.sleep(0.02)
            continue

        corners, ids, _ = detector.detectMarkers(frame)
        now = time.time()

        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            id_map = {int(ids[i][0]): corners[i][0] for i in range(len(ids))}

            if all(cid in id_map for cid in CORNER_IDS):
                src_pts = np.array([id_map[cid].mean(axis=0) for cid in CORNER_IDS], dtype=np.float32)
                state.homography, _ = cv2.findHomography(src_pts, dst_pts)

            if state.homography is not None:
                new_obs = {}
                new_goals = {}

                for mid, pts in id_map.items():
                    if mid in CORNER_IDS:
                        continue
                    center_px = pts.mean(axis=0).reshape(1, 1, 2)
                    front_px = ((pts[0] + pts[1]) * 0.5).reshape(1, 1, 2)
                    c_mm = cv2.perspectiveTransform(center_px, state.homography)[0][0]
                    f_mm = cv2.perspectiveTransform(front_px, state.homography)[0][0]
                    wx, wy = float(c_mm[0]), float(c_mm[1])
                    theta = math.atan2(float(f_mm[1] - c_mm[1]), float(f_mm[0] - c_mm[0]))

                    if mid in state.bots:
                        b = state.bots[mid]
                        if not b.visible:
                            b.x, b.y, b.theta = wx, wy, theta
                        else:
                            b.x = 0.55 * b.x + 0.45 * wx
                            b.y = 0.55 * b.y + 0.45 * wy
                            da = (theta - b.theta + math.pi) % (2 * math.pi) - math.pi
                            b.theta = (b.theta + 0.40 * da + math.pi) % (2 * math.pi) - math.pi
                        b.visible = True
                        b.last_seen = now
                    elif mid in OBSTACLE_IDS:
                        new_obs[mid] = (wx, wy)
                    elif mid in GOAL_IDS:
                        new_goals[mid] = (wx, wy)

                state.obstacles = new_obs
                state.physical_goals = new_goals

        for b in state.bots.values():
            if now - b.last_seen > 0.4:
                b.visible = False

        _, jpg = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
        state.latest_frame_jpg = jpg.tobytes()
        time.sleep(0.015)

# ==============================================================================
# 6. UDP TELEMETRY & 25 HZ SMOOTH CONTROL LOOP
# ==============================================================================
def udp_telemetry_loop():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", PYTHON_TEL_PORT))
    while True:
        data, _ = sock.recvfrom(128)
        msg = data.decode("utf-8", errors="ignore").strip()
        parts = msg.split(",")
        if len(parts) == 3 and parts[0] == "TEL":
            try:
                bid = int(parts[1])
                vb = float(parts[2])
                if bid in state.bots:
                    state.bots[bid].v_batt = vb
                    state.bots[bid].last_telem = time.time()
            except ValueError:
                pass

def control_loop():
    cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    period = 1.0 / CONTROL_HZ

    while True:
        t0 = time.time()
        obs_list = list(state.obstacles.values())
        sorted_bots = [state.bots[bid] for bid in sorted(state.bots.keys())]
        phys_goal_list = [state.physical_goals[gid] for gid in sorted(state.physical_goals.keys())]

        hungarian_map: Dict[int, Tuple[float, float]] = {}
        if state.algorithm == "HUNGARIAN_ASSIGN" and len(phys_goal_list) > 0:
            vis_bots = [b for b in sorted_bots if b.visible]
            if vis_bots:
                cost_matrix = np.zeros((len(vis_bots), len(phys_goal_list)))
                for r, b in enumerate(vis_bots):
                    for c, g in enumerate(phys_goal_list):
                        cost_matrix[r, c] = math.hypot(b.x - g[0], b.y - g[1])
                row_ind, col_ind = linear_sum_assignment(cost_matrix)
                for r, c in zip(row_ind, col_ind):
                    hungarian_map[vis_bots[r].bot_id] = phys_goal_list[c]

        for idx, bot in enumerate(sorted_bots):
            if state.algorithm == "HUNGARIAN_ASSIGN" and bot.bot_id in hungarian_map:
                target_goal = hungarian_map[bot.bot_id]
            elif state.algorithm == "ORBIT_PATROL":
                center = state.virtual_goal or (phys_goal_list[0] if phys_goal_list else (ARENA_WIDTH_MM / 2, ARENA_HEIGHT_MM / 2))
                orbit_angle = (time.time() * 0.55) + (idx * 2.0 * math.pi / 3.0)
                radius = 300.0
                target_goal = (
                    float(np.clip(center[0] + radius * math.cos(orbit_angle), 120, ARENA_WIDTH_MM - 120)),
                    float(np.clip(center[1] + radius * math.sin(orbit_angle), 120, ARENA_HEIGHT_MM - 120)),
                )
            elif state.algorithm == "FORMATION_FOLLOW" and idx > 0 and sorted_bots[0].visible:
                leader = sorted_bots[0]
                offset_dist = 260.0 * idx
                target_goal = (
                    float(np.clip(leader.x - offset_dist * math.cos(leader.theta), 120, ARENA_WIDTH_MM - 120)),
                    float(np.clip(leader.y - offset_dist * math.sin(leader.theta), 120, ARENA_HEIGHT_MM - 120)),
                )
            elif state.virtual_goal is not None:
                angle_off = (idx - 1) * 0.7
                target_goal = (
                    float(np.clip(state.virtual_goal[0] + (140 * idx * math.cos(angle_off)), 100, ARENA_WIDTH_MM - 100)),
                    float(np.clip(state.virtual_goal[1] + (140 * idx * math.sin(angle_off)), 100, ARENA_HEIGHT_MM - 100)),
                )
            elif idx < len(phys_goal_list):
                target_goal = phys_goal_list[idx]
            else:
                target_goal = None

            bot.goal = target_goal

            if state.algorithm == "MANUAL_DRIVE":
                if state.running and bot.bot_id == state.manual_bot_id:
                    raw_l, raw_r = state.manual_cmd
                    pwm_l = compute_sweet_pwm(bot, raw_l)
                    pwm_r = compute_sweet_pwm(bot, raw_r)
                else:
                    pwm_l, pwm_r = 0, 0
            elif not (state.running and bot.visible and target_goal is not None):
                pwm_l, pwm_r = 0, 0
            elif state.algorithm == "POTENTIAL_FIELD":
                pwm_l, pwm_r = potential_field_step(bot, target_goal, obs_list, sorted_bots)
            elif state.algorithm == "BOIDS_SWARM":
                pwm_l, pwm_r = boids_swarm_step(bot, target_goal, obs_list, sorted_bots)
            elif state.algorithm == "ORBIT_PATROL":
                bot.path = [(bot.x, bot.y), target_goal]
                pwm_l, pwm_r = drive_toward_vector(bot, target_goal[0] - bot.x, target_goal[1] - bot.y, 0.85)
            else:
                goal_changed = (len(bot.path) == 0) or (math.hypot(bot.path[-1][0] - target_goal[0], bot.path[-1][1] - target_goal[1]) > 35.0)
                obs_shifted = (
                    len(obs_list) != len(bot.last_plan_obstacles) or
                    any(math.hypot(a[0] - b[0], a[1] - b[1]) > 45.0 for a, b in zip(obs_list, bot.last_plan_obstacles))
                )
                if goal_changed or obs_shifted or state.replan_requested:
                    other_bots = [(ob.x, ob.y) for ob in sorted_bots if ob.bot_id != bot.bot_id and ob.visible]
                    bot.path = plan_astar((bot.x, bot.y), target_goal, obs_list + other_bots)
                    bot.last_plan_obstacles = list(obs_list)
                pwm_l, pwm_r = pure_pursuit_step(bot)

            if state.logging_active and state.log_writer is not None:
                state.log_writer.writerow([
                    round(time.time(), 3), state.algorithm, int(state.constant_speed_mode),
                    bot.bot_id, round(bot.x, 1), round(bot.y, 1), round(bot.theta, 3),
                    round(bot.v_batt, 2), pwm_l, pwm_r
                ])

            packet = f"CMD,{pwm_l},{pwm_r}".encode("utf-8")
            cmd_sock.sendto(packet, (bot.ip, ESP_CMD_PORT))

        state.replan_requested = False
        elapsed = time.time() - t0
        if elapsed < period:
            time.sleep(period - elapsed)

# ==============================================================================
# 7. FASTAPI WEB SERVER & WEBSOCKET DASHBOARD ENDPOINTS
# ==============================================================================
app = FastAPI()

@app.get("/")
async def get_dashboard():
    with open("index.html", "r", encoding="utf-8") as f:
        return HTMLResponse(f.read())

def mjpeg_generator():
    while True:
        if state.latest_frame_jpg is not None:
            yield (b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + state.latest_frame_jpg + b"\r\n")
        time.sleep(0.04)

@app.get("/video_feed")
async def video_feed():
    return StreamingResponse(mjpeg_generator(), media_type="multipart/x-mixed-replace; boundary=frame")

@app.websocket("/ws")
async def websocket_endpoint(ws: WebSocket):
    await ws.accept()
    try:
        while True:
            try:
                raw = await asyncio.wait_for(ws.receive_text(), timeout=0.04)
                msg = json.loads(raw)
                action = msg.get("action")
                if action == "toggle_run":
                    state.running = bool(msg.get("value", False))
                elif action == "estop":
                    state.running = False
                    state.manual_cmd = (0, 0)
                elif action == "set_algo":
                    state.algorithm = msg.get("value", "ASTAR_PURE_PURSUIT")
                    state.replan_requested = True
                elif action == "toggle_const_speed":
                    state.constant_speed_mode = bool(msg.get("value", True))
                elif action == "set_speed":
                    state.base_pwm = int(np.clip(msg.get("value", 190), 110, 240))
                elif action == "set_goal":
                    state.virtual_goal = (float(msg["x"]), float(msg["y"]))
                    state.replan_requested = True
                elif action == "clear_goal":
                    state.virtual_goal = None
                    state.replan_requested = True
                elif action == "manual_drive":
                    state.manual_bot_id = int(msg.get("bot_id", 10))
                    state.manual_cmd = (int(msg.get("pwm_l", 0)), int(msg.get("pwm_r", 0)))
                elif action == "toggle_log":
                    toggle_csv_logging(bool(msg.get("value", False)))
            except asyncio.TimeoutError:
                pass

            now = time.time()
            payload = {
                "running": state.running,
                "logging": state.logging_active,
                "algorithm": state.algorithm,
                "constant_speed": state.constant_speed_mode,
                "base_pwm": state.base_pwm,
                "homography_ready": state.homography is not None,
                "arena": {"w": ARENA_WIDTH_MM, "h": ARENA_HEIGHT_MM},
                "virtual_goal": state.virtual_goal,
                "physical_goals": state.physical_goals,
                "obstacles": state.obstacles,
                "bots": {
                    str(b.bot_id): {
                        "x": round(b.x, 1),
                        "y": round(b.y, 1),
                        "theta": round(b.theta, 3),
                        "visible": b.visible,
                        "online": (now - b.last_telem) < 1.5,
                        "v_batt": round(b.v_batt, 2),
                        "low_batt": b.v_batt < MIN_SAFE_VOLTAGE,
                        "path": b.path,
                    }
                    for b in state.bots.values()
                },
            }
            await ws.send_text(json.dumps(payload))
    except WebSocketDisconnect:
        pass

if __name__ == "__main__":
    threading.Thread(target=vision_loop, daemon=True).start()
    threading.Thread(target=udp_telemetry_loop, daemon=True).start()
    threading.Thread(target=control_loop, daemon=True).start()
    uvicorn.run(app, host="0.0.0.0", port=8000)
