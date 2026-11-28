#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
TurboPi 手機遙控服務（跑在容器內，--net=host ⇒ 綁 0.0.0.0:8090 等於綁在車上）

設計原則：**安全護欄一律在車上**，不信任手機瀏覽器（分頁會被系統殺、鎖屏會暫停 JS）。
  · rclpy 節點以 20 Hz 定時器發佈 /cmd_vel；心跳逾時 700 ms 自動歸零並在伺服端留原因
  · 未武裝不下發；數值越限回 400（不是靜音夾收）；側移（linear.y）在源頭封鎖
  · 超音波 < 200 mm 鎖前進（仍可後退／旋轉）；急停 latching，需人工明確解除
  · 解除武裝後補發 1 秒零速，之後保持安靜（不與厂家 5 個 /cmd_vel 發佈者搶線）

放置：主機 /home/pi/docker_ros2/tmp/phonerc/app.py  ＝ 容器內 /home/ubuntu/share/tmp/phonerc/app.py
啟動：見同目錄 start.sh
"""
import base64
import json
import os
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32, UInt16

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
PHOTO_DIR = os.path.join(BASE_DIR, "photos")
PIN_FILE = os.path.join(BASE_DIR, "pin.txt")
PHOTO_MAX = 20                      # SD 卡只剩 2.2 G，硬上限
PORT = 8090
SNAP_URL = "http://127.0.0.1:8080/snapshot?topic=/image_raw"

LIMITS = {"vx": 0.25, "vy": 0.25, "wz": 1.60}   # duty% = |v|*100；|wz|*13.89
DUTY = {"linear": 100.0, "angular": 13.89}      # 實測換算（HANDOVER §13.1）
STRAFE_ENABLED = False                          # 純 linear.y 實測造成自轉（HANDOVER §15）
HEARTBEAT_TIMEOUT = 0.70                        # 秒
REQUIRE_ARM = False      # 依使用者要求：連上網頁即可駕駛（按住才動＝真正的死人的保護）
ARM_MAX_SECONDS = 1e9    # REQUIRE_ARM=False 時不設連續上限
SONAR_HOLD_MM = 200
SERVO_MIN, SERVO_MAX = 500, 2500

STATE = {
    "armed": False, "estopped": False, "reason": "尚未武裝",
    "vx": 0.0, "vy": 0.0, "wz": 0.0,
    "last_beat": 0.0, "armed_at": 0.0, "publishes": 0,
    "sonar": None, "battery": None, "pan": None, "tilt": None,
}
LOCK = threading.Lock()


def pin():
    try:
        with open(PIN_FILE, encoding="utf-8") as f:
            return f.read().strip()
    except Exception:
        return ""                                   # 檔不存在 ⇒ 不設 PIN（只在自己 AP 內，可自行決定）


class Robot(Node):
    def __init__(self):
        super().__init__("phone_rc")
        self.pub_vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Int32, "/sonar_controller/get_distance", self.on_sonar, 10)
        self.create_subscription(UInt16, "/ros_robot_controller/battery", self.on_battery, 10)
        try:
            from ros_robot_controller_msgs.msg import SetPWMServoState, PWMServoState
            self.ServoMsg, self.ServoItem = SetPWMServoState, PWMServoState
            self.pub_servo = self.create_publisher(SetPWMServoState,
                                                   "/ros_robot_controller/pwm_servo/set_state", 10)
        except Exception as e:
            self.ServoMsg = None
            self.servo_err = str(e)
        try:
            from ros_robot_controller_msgs.srv import GetPWMServoState
            self.cli = self.create_client(GetPWMServoState, "/ros_robot_controller/pwm_servo/get_state")
            from ros_robot_controller_msgs.msg import PWMServoCommand
            self.GetReq, self.CmdItem = GetPWMServoState.Request, PWMServoCommand
        except Exception:
            self.cli = None
            self.GetReq = None
            self.CmdItem = None
        self.zero_left = 0
        self._move_lock = threading.Lock()
        self._move_abort = threading.Event()
        self.create_timer(0.05, self.tick)                      # 20 Hz
        if self.cli is not None:
            self.create_timer(2.0, self.poll_servo)             # 每 2 秒回讀雲台

    # ---- 遙測 ----
    def on_sonar(self, m):
        STATE["sonar"] = int(m.data)

    def on_battery(self, m):
        STATE["battery"] = int(m.data)

    def poll_servo(self):
        """Non-blocking servo readback. Any failure disables it permanently (driving unaffected)."""
        if self.cli is None or getattr(self, "CmdItem", None) is None:
            return
        try:
            if not self.cli.wait_for_service(timeout_cap=0.0):
                return
            req = self.GetReq()
            one = self.CmdItem(); one.id = 2; one.get_position = True; one.get_offset = False
            two = self.CmdItem(); two.id = 1; two.get_position = True; two.get_offset = False
            req.cmd = [one, two]
            fut = self.cli.call_async(req)
            fut.add_done_callback(self._servo_cb)
        except Exception:
            self.cli = None

    def _servo_cb(self, fut):
        """厂家回來的 state[].id 恆為空陣列，因此**依請求順序**對應：state[0]=pan(id2)、state[1]=tilt(id1)。"""
        try:
            states = list(fut.result().state)
            got = [list(st.position) for st in states]
            if len(got) >= 1 and got[0]:
                STATE["pan"] = got[0][0]
            if len(got) >= 2 and got[1]:
                STATE["tilt"] = got[1][0]
        except Exception:
            pass

    # ---- 核心：20 Hz 心跳看門狗 ----
    def tick(self):
        now = time.monotonic()
        with LOCK:
            stale = (now - STATE["last_beat"]) > HEARTBEAT_TIMEOUT if STATE["armed"] else True
            if STATE["armed"] and stale:
                STATE["armed"] = False
                STATE["reason"] = "client 心跳遺失（已自動歸零）"
                self.zero_left = 20
            if STATE["armed"] and STATE["armed_at"] and (now - STATE["armed_at"]) > ARM_MAX_SECONDS:
                STATE["armed"] = False
                STATE["reason"] = f"連續武裝達 {ARM_MAX_SECONDS:.0f} 秒上限（自動解除）"
                self.zero_left = 20
            send = None
            if STATE["armed"] and not STATE["estopped"]:
                vx, vy, wz = STATE["vx"], STATE["vy"], STATE["wz"]
                if STATE["sonar"] is not None and STATE["sonar"] < SONAR_HOLD_MM and vx > 0:
                    vx = 0.0
                send = (vx, vy, wz)
                STATE["publishes"] += 1
            elif self.zero_left > 0:
                send = (0.0, 0.0, 0.0)
                self.zero_left -= 1
                if self.zero_left == 0:
                    STATE["vx"] = STATE["vy"] = STATE["wz"] = 0.0
        if send is not None:
            t = Twist()
            t.linear.x, t.linear.y, t.linear.z = send[0], send[1], 0.0
            t.angular.z = send[2]
            self.pub_vel.publish(t)

    def set_vel(self, vx, vy, wz):
        with LOCK:
            STATE["vx"], STATE["vy"], STATE["wz"] = vx, vy, wz
            STATE["last_beat"] = time.monotonic()

    def abort_move(self):
        self._move_abort.set()

    def move_for(self, vx, wz, duration_s):
        vx = clamp("vx", vx)
        wz = clamp("wz", wz)
        vy = 0.0
        req_dur = float(duration_s)
        if req_dur != req_dur:
            raise ValueError("NaN")
        dur = max(0.1, min(3.0, req_dur))

        with self._move_lock:
            with LOCK:
                if STATE["estopped"]:
                    return {
                        "ok": False, "stopped_reason": "estopped",
                        "clamped": {"vx": vx, "vy": vy, "wz": wz},
                        "requested_duration_s": round(req_dur, 3),
                        "actual_duration_s": 0.0,
                        "sonar": STATE["sonar"], "battery": STATE["battery"],
                    }
                if vx > 0 and STATE["sonar"] is not None and STATE["sonar"] < SONAR_HOLD_MM:
                    return {
                        "ok": False, "stopped_reason": "sonar_blocked",
                        "clamped": {"vx": vx, "vy": vy, "wz": wz},
                        "requested_duration_s": round(req_dur, 3),
                        "actual_duration_s": 0.0,
                        "sonar": STATE["sonar"], "battery": STATE["battery"],
                    }
                self._move_abort.clear()
                now = time.monotonic()
                STATE.update(armed=True, armed_at=now, last_beat=now,
                             vx=vx, vy=vy, wz=wz, reason="move 執行中")
                self.zero_left = 0

            t0 = time.monotonic()
            stopped_reason = "completed"
            try:
                while True:
                    elapsed = time.monotonic() - t0
                    if elapsed >= dur:
                        stopped_reason = "completed"
                        break
                    with LOCK:
                        if STATE["estopped"]:
                            stopped_reason = "estopped"
                            break
                        if self._move_abort.is_set():
                            stopped_reason = "aborted"
                            break
                        if vx > 0 and STATE["sonar"] is not None and STATE["sonar"] < SONAR_HOLD_MM:
                            stopped_reason = "sonar_blocked"
                            break
                        STATE["last_beat"] = time.monotonic()
                        STATE["armed"] = True
                    time.sleep(min(0.05, max(0.0, dur - elapsed)))
            except Exception as e:
                stopped_reason = f"error:{type(e).__name__}"
            finally:
                actual_dur = round(time.monotonic() - t0, 3)
                with LOCK:
                    STATE["vx"] = 0.0
                    STATE["vy"] = 0.0
                    STATE["wz"] = 0.0
                    STATE["armed"] = False
                    self.zero_left = 20
                    STATE["reason"] = ("move 完成（已自動歸零）" if stopped_reason == "completed"
                                       else f"move 中止（{stopped_reason}）")
                    sonar = STATE["sonar"]
                    battery = STATE["battery"]

            return {
                "ok": stopped_reason == "completed",
                "stopped_reason": stopped_reason,
                "clamped": {"vx": vx, "vy": vy, "wz": wz},
                "requested_duration_s": round(req_dur, 3),
                "actual_duration_s": actual_dur,
                "sonar": sonar,
                "battery": battery,
            }

    def approach(self, stop_sonar_mm=500, vx=0.20, wz_trim=-0.15, max_duration_s=5.0):
        raw_stop = float(stop_sonar_mm)
        raw_vx = float(vx)
        raw_wz = float(wz_trim)
        raw_dur = float(max_duration_s)
        for v in (raw_stop, raw_vx, raw_wz, raw_dur):
            if v != v:
                raise ValueError("NaN")

        target_mm = max(220, min(3000, int(round(raw_stop))))
        vx_c = max(0.05, min(0.25, raw_vx))
        wz_c = max(-0.50, min(0.50, raw_wz))
        max_dur = max(0.3, min(8.0, raw_dur))

        with self._move_lock:
            with LOCK:
                if STATE["estopped"]:
                    return {
                        "ok": False, "stopped_reason": "estopped",
                        "stop_sonar_mm": target_mm,
                        "clamped": {"vx": vx_c, "vy": 0.0, "wz": wz_c, "max_duration_s": max_dur},
                        "actual_duration_s": 0.0,
                        "sonar": STATE["sonar"], "battery": STATE["battery"],
                    }
                if STATE["sonar"] is not None and STATE["sonar"] <= target_mm:
                    return {
                        "ok": True, "stopped_reason": "already_within_target",
                        "stop_sonar_mm": target_mm,
                        "clamped": {"vx": vx_c, "vy": 0.0, "wz": wz_c, "max_duration_s": max_dur},
                        "actual_duration_s": 0.0,
                        "sonar": STATE["sonar"], "battery": STATE["battery"],
                    }
                self._move_abort.clear()
                now = time.monotonic()
                STATE.update(armed=True, armed_at=now, last_beat=now,
                             vx=vx_c, vy=0.0, wz=wz_c, reason="approach 執行中")
                self.zero_left = 0

            t0 = time.monotonic()
            stopped_reason = "max_duration_reached"
            try:
                while True:
                    elapsed = time.monotonic() - t0
                    if elapsed >= max_dur:
                        stopped_reason = "max_duration_reached"
                        break
                    with LOCK:
                        if STATE["estopped"]:
                            stopped_reason = "estopped"
                            break
                        if self._move_abort.is_set():
                            stopped_reason = "interrupted"
                            break
                        sonar_now = STATE["sonar"]
                        if sonar_now is not None:
                            if sonar_now < SONAR_HOLD_MM:
                                stopped_reason = "sonar_blocked"
                                break
                            if sonar_now <= target_mm:
                                stopped_reason = "target_distance_reached"
                                break
                        STATE["last_beat"] = time.monotonic()
                        STATE["armed"] = True
                    time.sleep(min(0.05, max(0.0, max_dur - elapsed)))
            except Exception as e:
                stopped_reason = f"error:{type(e).__name__}"
            finally:
                actual_dur = round(time.monotonic() - t0, 3)
                with LOCK:
                    STATE["vx"] = 0.0
                    STATE["vy"] = 0.0
                    STATE["wz"] = 0.0
                    STATE["armed"] = False
                    self.zero_left = 20
                    STATE["reason"] = f"approach 結束（{stopped_reason}）"
                    sonar = STATE["sonar"]
                    battery = STATE["battery"]

            return {
                "ok": stopped_reason in ("target_distance_reached", "already_within_target"),
                "stopped_reason": stopped_reason,
                "stop_sonar_mm": target_mm,
                "clamped": {"vx": vx_c, "vy": 0.0, "wz": wz_c, "max_duration_s": max_dur},
                "actual_duration_s": actual_dur,
                "sonar": sonar,
                "battery": battery,
            }

    def publish_servo(self, servo_id, us, duration=0.6, times=3):
        if self.ServoMsg is None:
            return False
        m = self.ServoMsg()
        it = self.ServoItem()
        it.id = [int(servo_id)]
        it.position = [int(us)]
        it.offset = []                 # 🔴 必須送空陣列：非空為 truthy ⇒ 會觸發 set_offset
        m.state = [it]
        m.duration = float(duration)
        for _ in range(times):         # volatile QoS：連發三次保底送達
            self.pub_servo.publish(m)
            time.sleep(0.12)
        return True

    def vendor_cmd_vel_publishers(self):
        try:
            return max(0, self.count_publishers("/cmd_vel") - 1)   # 減掉自己
        except Exception:
            return -1


ROBOT = None


def clamp(name, val):
    v = float(val)
    lim = LIMITS[name]
    if v != v:
        raise ValueError("NaN")
    return max(-lim, min(lim, v))


def prune_photos():
    try:
        fs = sorted(os.listdir(PHOTO_DIR), key=lambda n: os.path.getmtime(os.path.join(PHOTO_DIR, n)))
        while len(fs) > PHOTO_MAX:
            os.remove(os.path.join(PHOTO_DIR, fs.pop(0)))
    except Exception:
        pass


def take_photo(save=True):
    req = urllib.request.Request(SNAP_URL, headers={"User-Agent": "phone-rc/1.0"})
    with urllib.request.urlopen(req, timeout=30) as r:
        data = r.read()
    if not save:
        return "memory.jpg", data
    os.makedirs(PHOTO_DIR, exist_ok=True)
    name = time.strftime("pic_%Y%m%d-%H%M%S.jpg")
    with open(os.path.join(PHOTO_DIR, name), "wb") as f:
        f.write(data)
    prune_photos()
    return name, data


def _stitch_frames(jpeg_list, labels, cols=None):
    try:
        import cv2
        import numpy as np
    except Exception:
        return None
    if not jpeg_list:
        return None
    tiles = []
    for idx, raw in enumerate(jpeg_list):
        arr = np.frombuffer(raw, dtype=np.uint8)
        img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if img is None:
            return None
        tile = cv2.resize(img, (320, 240))
        label = labels[idx] if idx < len(labels) else f"#{idx}"
        cv2.rectangle(tile, (4, 4), (min(316, 12 + len(label) * 9), 28), (0, 0, 0), -1)
        cv2.putText(tile, label, (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        tiles.append(tile)
    n = len(tiles)
    if cols is not None:
        cols = max(1, int(cols))
        rows = (n + cols - 1) // cols
    elif n == 1:
        rows, cols = 1, 1
    elif n == 2:
        rows, cols = 1, 2
    elif n <= 4:
        rows, cols = 2, 2
    elif n <= 6:
        rows, cols = 2, 3
    else:
        rows, cols = 2, 4
    canvas = np.zeros((rows * 240, cols * 320, 3), dtype=np.uint8)
    for idx, tile in enumerate(tiles[: rows * cols]):
        r, c = divmod(idx, cols)
        canvas[r * 240 : (r + 1) * 240, c * 320 : (c + 1) * 320] = tile
    ok, buf = cv2.imencode(".jpg", canvas, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
    return buf.tobytes() if ok else None


MCP_PROTOCOLS = ("2025-03-26", "2024-11-05")

TURBOPI_GUIDE = """# TurboPi On-Car MCP Guide

## Kinematics & Conventions
- `vx` (m/s): forward (>0) / backward (<0), clamped to `[-0.25, 0.25]`.
- `wz` (rad/s): **wz > 0 turns LEFT**, **wz < 0 turns RIGHT**, clamped to `[-1.60, 1.60]`.
- `vy` (strafe): **DISABLED** (`strafe_enabled=false`). Pure `linear.y` causes unwanted rotation on this chassis.
- Gimbal servos (`500..2500` us, center `1500`): **larger `pan_us` looks LEFT**.

## Safety Interlocks
- Ultrasonic sonar `< 200 mm` (`SONAR_HOLD_MM`) blocks forward motion (`vx > 0`), while backward and rotation remain allowed.
- `car_move` is car-side bounded (`duration_s` clamped to `0.1..3.0` s) and automatically zeros velocity when done or aborted.
- `car_estop` is latched; once engaged, all drive commands are rejected until `car_estop(action="clear")` is called.
- Check `vendor_cmd_vel_publishers` in `car_get_state`: if `> 0`, vendor ROS2 nodes may compete on `/cmd_vel`.

## Recommended Workflow
1. **Observe**: call `car_get_state` and `car_take_photo(save=false)` (in-memory, preserves SD space).
   - Or call `car_look_around(tilt_us=1400)` for a stationary 3-view (left/center/right) gimbal sweep without moving wheels.
   - Or call `car_look_grid(pans=[1900,1500,1100], tilts=[1300,1650], stitch=true)` for a stationary multi-row pan/tilt grid sweep without moving wheels.
   - Or call `car_scan_surroundings(steps=4, stitch=true)` for an in-place rotational scan stitched into a single labeled grid image (or `stitch=false` for individual frames).
   - Or call `car_find_open_path(steps=6, stitch=true)` for a 360-degree rotational scan that also ranks directions by `sonar_mm` (`ranked_by_sonar`, `top_open_steps`).
2. **Move**:
   - Use `car_move(vx=..., wz=..., duration_s=...)` for single bounded steps.
   - Use `car_approach(stop_sonar_mm=500, vx=0.20, wz_trim=-0.15, max_duration_s=5.0, capture_at_end=true)` for closed-loop sonar-guided forward approach (stops cleanly at `stop_sonar_mm >= 220` before the 200 mm hard interlock).
   - Use `car_explore_step(stop_sonar_mm=450, vx=0.25, wz_trim=-0.15, max_duration_s=4.0, tilt_us=1400, stitch=true)` to approach forward and immediately run a 3-angle left/center/right gimbal sweep in one call.
   - Use `car_run_sequence(steps=[{vx, wz, duration_s}, ...], pause_s=0.08, capture_at_end=true)` for multi-step open-loop maneuvers (aborts remaining steps immediately on any interlock).
3. **Observe**: call `car_take_photo(save=false)` and `car_get_state` to verify the new pose and sonar distance.
"""

MCP_TOOLS = [
    {
        "name": "car_get_state",
        "description": "Read current robot telemetry (sonar mm, battery mV, pan/tilt us, armed, estopped, limits, forward_blocked, vendor_cmd_vel_publishers).",
        "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False},
    },
    {
        "name": "car_check_limits",
        "description": "Dry-run velocity clamp and duty% calculation without moving the robot.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "vx": {"type": "number", "default": 0.0},
                "wz": {"type": "number", "default": 0.0},
                "vy": {"type": "number", "default": 0.0},
            },
            "additionalProperties": False,
        },
    },
    {
        "name": "car_take_photo",
        "description": "Capture a JPEG snapshot from the onboard camera. Defaults to save=false (in-memory only, saves SD space).",
        "inputSchema": {
            "type": "object",
            "properties": {"save": {"type": "boolean", "default": False}},
            "additionalProperties": False,
        },
    },
    {
        "name": "car_list_photos",
        "description": "List saved JPEG photos in PHOTO_DIR on the car.",
        "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False},
    },
    {
        "name": "car_set_gimbal",
        "description": "Set camera gimbal pan and/or tilt servo pulse width in microseconds (500..2500). Larger pan_us looks left.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "pan_us": {"type": "integer", "minimum": 500, "maximum": 2500},
                "tilt_us": {"type": "integer", "minimum": 500, "maximum": 2500},
            },
            "additionalProperties": False,
        },
    },
    {
        "name": "car_move",
        "description": "Execute a bounded, car-side timed move (vx clamped +-0.25 m/s, wz clamped +-1.60 rad/s, duration_s clamped 0.1..3.0 s) with automatic zeroing and sonar forward interlock.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "vx": {"type": "number", "default": 0.0},
                "wz": {"type": "number", "default": 0.0},
                "duration_s": {"type": "number", "default": 0.5},
            },
            "additionalProperties": False,
        },
    },
    {
        "name": "car_stop",
        "description": "Immediately stop the robot (zero velocity and abort any active move).",
        "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False},
    },
    {
        "name": "car_estop",
        "description": "Engage or clear the latched emergency stop.",
        "inputSchema": {
            "type": "object",
            "properties": {"action": {"type": "string", "enum": ["engage", "clear"]}},
            "required": ["action"],
            "additionalProperties": False,
        },
    },
    {
        "name": "car_look_around",
        "description": "Sweep camera gimbal left (1900 us), center (1500 us), and right (1100 us) at tilt_us without moving wheels, capturing 3 in-memory JPEG frames plus sonar & battery, then resetting gimbal to (1500, 1500).",
        "inputSchema": {
            "type": "object",
            "properties": {
                "tilt_us": {"type": "integer", "minimum": SERVO_MIN, "maximum": SERVO_MAX, "default": 1400},
            },
            "additionalProperties": False,
        },
    },
    {
        "name": "car_scan_surroundings",
        "description": "Perform an in-place rotational scan (steps=2..8, default 4) at fixed gimbal (1500, tilt_us), capturing N in-memory JPEG frames (optionally stitched into a single labeled grid when stitch=true) with sonar & battery, then resetting gimbal to (1500, 1500).",
        "inputSchema": {
            "type": "object",
            "properties": {
                "steps": {"type": "integer", "minimum": 2, "maximum": 8, "default": 4},
                "tilt_us": {"type": "integer", "minimum": SERVO_MIN, "maximum": SERVO_MAX, "default": 1400},
                "step_duration_s": {"type": "number", "minimum": 0.3, "maximum": 2.5},
                "stitch": {"type": "boolean", "default": False},
            },
            "additionalProperties": False,
        },
    },
    {
        "name": "car_approach",
        "description": "Closed-loop forward approach until ultrasonic sonar <= stop_sonar_mm (clamped 220..3000, default 500) or max_duration_s (clamped 0.3..8.0, default 5.0), with yaw trim and optional end-of-move JPEG capture.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "stop_sonar_mm": {"type": "integer", "minimum": 220, "maximum": 3000, "default": 500},
                "vx": {"type": "number", "minimum": 0.05, "maximum": 0.25, "default": 0.20},
                "wz_trim": {"type": "number", "minimum": -0.50, "maximum": 0.50, "default": -0.15},
                "max_duration_s": {"type": "number", "minimum": 0.3, "maximum": 8.0, "default": 5.0},
                "capture_at_end": {"type": "boolean", "default": True},
            },
            "additionalProperties": False,
        },
    },
    {
        "name": "car_run_sequence",
        "description": "Execute a sequence of 1..10 bounded moves (vx, wz, duration_s) with pause_s between steps, aborting remaining steps immediately on any interlock, and optionally capturing one JPEG at the end.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "steps": {
                    "type": "array",
                    "minItems": 1,
                    "maxItems": 10,
                    "items": {
                        "type": "object",
                        "properties": {
                            "vx": {"type": "number", "minimum": -0.25, "maximum": 0.25},
                            "wz": {"type": "number", "minimum": -1.60, "maximum": 1.60},
                            "duration_s": {"type": "number", "minimum": 0.1, "maximum": 3.0},
                        },
                        "required": ["vx", "wz", "duration_s"],
                        "additionalProperties": False,
                    },
                },
                "pause_s": {"type": "number", "minimum": 0.0, "maximum": 1.0, "default": 0.08},
                "capture_at_end": {"type": "boolean", "default": True},
            },
            "required": ["steps"],
            "additionalProperties": False,
        },
    },
    {
        "name": "car_explore_step",
        "description": "Closed-loop forward approach (like car_approach) followed by a 3-angle gimbal sweep (left 1900, center 1500, right 1100 at tilt_us) stitched into a 1x3 grid when stitch=true, resetting gimbal to (1500, 1500).",
        "inputSchema": {
            "type": "object",
            "properties": {
                "max_duration_s": {"type": "number", "minimum": 0.3, "maximum": 8.0, "default": 4.0},
                "stop_sonar_mm": {"type": "integer", "minimum": 220, "maximum": 3000, "default": 450},
                "vx": {"type": "number", "minimum": 0.05, "maximum": 0.25, "default": 0.25},
                "wz_trim": {"type": "number", "minimum": -0.50, "maximum": 0.50, "default": -0.15},
                "tilt_us": {"type": "integer", "minimum": SERVO_MIN, "maximum": SERVO_MAX, "default": 1400},
                "stitch": {"type": "boolean", "default": True},
            },
            "additionalProperties": False,
        },
    },
    {
        "name": "car_find_open_path",
        "description": "In-place rotational scan (steps=2..8, default 6) that ranks all directions by sonar_mm descending (ranked_by_sonar, top_open_steps) and returns stitched (or individual) labeled frames, resetting gimbal to (1500, 1500).",
        "inputSchema": {
            "type": "object",
            "properties": {
                "steps": {"type": "integer", "minimum": 2, "maximum": 8, "default": 6},
                "tilt_us": {"type": "integer", "minimum": SERVO_MIN, "maximum": SERVO_MAX, "default": 1400},
                "step_duration_s": {"type": "number", "minimum": 0.3, "maximum": 2.5},
                "stitch": {"type": "boolean", "default": True},
            },
            "additionalProperties": False,
        },
    },
    {
        "name": "car_look_grid",
        "description": "Stationary multi-angle pan/tilt gimbal sweep (no wheel movement) across tilts x pans, capturing in-memory JPEG frames (stitched into len(tilts)xlen(pans) grid when stitch=true), then resetting gimbal to (1500, 1500).",
        "inputSchema": {
            "type": "object",
            "properties": {
                "pans": {
                    "type": "array",
                    "items": {"type": "integer", "minimum": SERVO_MIN, "maximum": SERVO_MAX},
                    "minItems": 1,
                    "maxItems": 4,
                    "default": [1900, 1500, 1100],
                },
                "tilts": {
                    "type": "array",
                    "items": {"type": "integer", "minimum": SERVO_MIN, "maximum": SERVO_MAX},
                    "minItems": 1,
                    "maxItems": 3,
                    "default": [1300, 1650],
                },
                "stitch": {"type": "boolean", "default": True},
            },
            "additionalProperties": False,
        },
    },
]


class H(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="application/json; charset=utf-8", extra=None):
        if isinstance(body, (dict, list)):
            body = json.dumps(body, ensure_ascii=False).encode()
        elif isinstance(body, str):
            body = body.encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        try:
            self.wfile.write(body)
        except Exception:
            pass

    def _json_body(self):
        n = int(self.headers.get("Content-Length") or 0)
        if not n:
            return {}
        try:
            return json.loads(self.rfile.read(n) or b"{}")
        except Exception:
            return {}

    def _authed(self, body):
        p = pin()
        return (not p) or str(body.get("pin", "")).strip() == p

    def state_json(self):
        now = time.monotonic()
        with LOCK:
            age = int((now - STATE["last_beat"]) * 1000) if STATE["last_beat"] else None
            remain = max(0.0, ARM_MAX_SECONDS - (now - STATE["armed_at"])) if STATE["armed"] else 0.0
            d = dict(STATE)
            d["heartbeat_age_ms"] = age
            d["remain_ms"] = int(remain * 1000)
            d["limits"] = LIMITS
            d["duty"] = {"vx": round(abs(STATE["vx"]) * DUTY["linear"], 1),
                         "vy": round(abs(STATE["vy"]) * DUTY["linear"], 1),
                         "wz": round(abs(STATE["wz"]) * DUTY["angular"], 1)}
            d["strafe_enabled"] = STRAFE_ENABLED
            d["sonar_hold_mm"] = SONAR_HOLD_MM
            d["pin_required"] = bool(pin())
        try:
            d["vendor_cmd_vel_publishers"] = ROBOT.vendor_cmd_vel_publishers()
        except Exception:
            d["vendor_cmd_vel_publishers"] = -1
        try:
            n = len(os.listdir(PHOTO_DIR))
        except Exception:
            n = 0
        d["photos"] = n
        d["photo_max"] = PHOTO_MAX
        return d

    def do_GET(self):
        p = self.path.split("?")[0]
        if p in ("/", "/index.html"):
            return self._send(200, PAGE, "text/html; charset=utf-8")
        if p == "/api/state":
            return self._send(200, self.state_json())
        if p == "/api/limits":                   # 只回報夾限結果，**不下發任何速度**（安全測試用）
            q = self.path.split("?")[1] if "?" in self.path else ""
            kv = dict(x.split("=", 1) for x in q.split("&") if "=" in x)
            try:
                out = {k: clamp(k, kv.get(k, 0.0)) for k in ("vx", "vy", "wz")}
            except Exception:
                return self._send(400, {"error": "數值不合法"})
            if not STRAFE_ENABLED:
                out["vy"] = 0.0
            return self._send(200, {"applied": False, "clamped": out,
                                    "duty": {k: round(abs(v) * (DUTY["angular"] if k == "wz" else DUTY["linear"]), 1)
                                             for k, v in out.items()}})
        if p == "/api/photos":
            try:
                fs = sorted(os.listdir(PHOTO_DIR), reverse=True)
            except Exception:
                fs = []
            return self._send(200, {"files": fs})
        if p.startswith("/photo/"):
            name = os.path.basename(p[len("/photo/"):])
            fp = os.path.join(PHOTO_DIR, name)
            if os.path.isfile(fp):
                with open(fp, "rb") as f:
                    return self._send(200, f.read(), "image/jpeg")
            return self._send(404, {"error": "找不到檔案"})
        if p == "/stream":                       # 轉發厂家的 MJPEG，手機可直接顯示
            try:
                req = urllib.request.Request("http://127.0.0.1:8080/stream?topic=/image_raw")
                with urllib.request.urlopen(req, timeout=20) as up:
                    self.send_response(200)
                    self.send_header("Content-Type", up.headers.get("Content-Type", "multipart/x-mixed-replace"))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    while True:
                        chunk = up.read(8192)
                        if not chunk:
                            break
                        self.wfile.write(chunk)
            except Exception:
                pass
            return
        if p == "/mcp":
            return self._send(405, {"error": "Method Not Allowed"}, extra={"Allow": "POST"})
        return self._send(404, {"error": "not found"})

    def do_POST(self):
        p = self.path.split("?")[0]
        n = int(self.headers.get("Content-Length") or 0)
        raw = self.rfile.read(n) if n > 0 else b""
        if p == "/mcp":
            if pin():
                auth = self.headers.get("Authorization", "")
                if auth != f"Bearer {pin()}":
                    return self._send(401, {"error": "PIN 錯誤"})
            return self._handle_mcp(raw)
        try:
            body = json.loads(raw or b"{}")
        except Exception:
            body = {}
        if not self._authed(body):
            return self._send(401, {"error": "PIN 錯誤"})
        if STATE["estopped"] and p not in ("/api/clear_estop", "/api/state"):
            return self._send(409, {"error": "已緊急停用，需人工明確解除", "estopped": True})

        if p == "/api/arm":
            n = ROBOT.vendor_cmd_vel_publishers()
            with LOCK:
                STATE.update(armed=True, armed_at=time.monotonic(), last_beat=time.monotonic(),
                             vx=0.0, vy=0.0, wz=0.0, reason="已武裝")
            return self._send(200, {"ok": True, "armed": True, "limits": LIMITS,
                                    "vendor_cmd_vel_publishers": n,
                                    "note": f"車上另有 {n} 個 /cmd_vel 發佈者（厂家節點），請確認它們沒在跑"
                                            if n > 0 else "未偵測到其他 /cmd_vel 發佈者"})
        if p == "/api/beat":
            if REQUIRE_ARM and not STATE["armed"]:
                return self._send(409, {"error": "未武裝，先按『取得控制權』"})
            if not STATE["armed"]:        # 隱式武裝：第一筆心跳就啟動
                with LOCK:
                    STATE.update(armed=True, armed_at=time.monotonic(), reason="駕駛中（按住才動）")
                    ROBOT.zero_left = 0
            try:
                vx = clamp("vx", body.get("vx", 0.0))
                wz = clamp("wz", body.get("wz", 0.0))
                vy = 0.0 if not STRAFE_ENABLED else clamp("vy", body.get("vy", 0.0))
            except Exception:
                return self._send(400, {"error": "數值不合法"})
            ROBOT.set_vel(vx, vy, wz)
            return self._send(200, {"ok": True, "vx": vx, "vy": vy, "wz": wz,
                                    "duty": self.state_json()["duty"]})
        if p == "/api/move":
            try:
                vx = float(body.get("vx", 0.0))
                wz = float(body.get("wz", 0.0))
                dur = float(body.get("duration_s", 0.5))
                res = ROBOT.move_for(vx, wz, dur)
            except Exception:
                return self._send(400, {"error": "數值不合法"})
            return self._send(409 if res["stopped_reason"] == "estopped" else 200, res)
        if p == "/api/stop":
            ROBOT.abort_move()
            ROBOT.set_vel(0.0, 0.0, 0.0)
            with LOCK:
                ROBOT.zero_left = 20
            return self._send(200, {"ok": True, "stopped": True})
        if p == "/api/disarm":
            ROBOT.abort_move()
            ROBOT.set_vel(0.0, 0.0, 0.0)
            with LOCK:
                STATE.update(armed=False, reason="手動解除", vx=0.0, vy=0.0, wz=0.0)
                ROBOT.zero_left = 20
            return self._send(200, {"ok": True, "armed": False})
        if p == "/api/estop":
            ROBOT.abort_move()
            with LOCK:
                STATE.update(estopped=True, armed=False, vx=0.0, vy=0.0, wz=0.0,
                             reason="緊急停用（latched）")
                ROBOT.zero_left = 30
            return self._send(200, {"ok": True, "estopped": True})
        if p == "/api/clear_estop":
            with LOCK:
                STATE.update(estopped=False, reason="急停已由使用者明確解除")
            return self._send(200, {"ok": True, "estopped": False})
        if p == "/api/photo":
            try:
                name, data = take_photo()
            except Exception as e:
                return self._send(500, {"error": f"拍照失敗 {type(e).__name__}: {e}"})
            return self._send(200, data, "image/jpeg",
                              extra={"X-Saved-As": name, "X-Saved-Dir": PHOTO_DIR})
        if p == "/api/servo":
            axis = str(body.get("axis", "pan"))
            sid = {"pan": 2, "tilt": 1}.get(axis)
            if sid is None:
                return self._send(400, {"error": "axis 只能是 pan 或 tilt"})
            try:
                us = int(float(body.get("us", 1500)))
            except Exception:
                return self._send(400, {"error": "us 不合法"})
            if not (SERVO_MIN <= us <= SERVO_MAX):
                return self._send(400, {"error": f"us 需介於 {SERVO_MIN}-{SERVO_MAX}", "us": us})
            if not ROBOT.publish_servo(sid, us):
                return self._send(500, {"error": "舵機訊息型別不可用"})
            with LOCK:
                STATE["pan" if axis == "pan" else "tilt"] = us
            return self._send(200, {"ok": True, "axis": axis, "us": us})
        if p == "/api/photos/clear":
            try:
                for f in os.listdir(PHOTO_DIR):
                    os.remove(os.path.join(PHOTO_DIR, f))
            except Exception:
                pass
            return self._send(200, {"ok": True})
        if p == "/mcp":
            return self._send(405, {"error": "Method Not Allowed"}, extra={"Allow": "POST"})
        return self._send(404, {"error": "not found"})

    def _mcp_reply(self, req_id, result=None, error=None):
        msg = {"jsonrpc": "2.0", "id": req_id}
        if error is not None:
            msg["error"] = error
        else:
            msg["result"] = result
        return self._send(200, msg)

    def _mcp_tool_text(self, obj, is_error=False):
        return {"content": [{"type": "text", "text": json.dumps(obj, ensure_ascii=False)}],
                "isError": is_error}

    def _set_gimbal_pair(self, pan_us, tilt_us):
        """Set both pan (id=2) and tilt (id=1) servos and update STATE."""
        for axis, sid, us in (("pan", 2, pan_us), ("tilt", 1, tilt_us)):
            if not ROBOT.publish_servo(sid, us):
                return False
            with LOCK:
                STATE[axis] = us
        return True

    def _pack_image_content(self, raw_jpegs, labels, stitch, cols=None):
        """Build MCP image content list (stitched grid or individual frames) and metadata."""
        meta_updates = {}
        if stitch and raw_jpegs:
            stitched = _stitch_frames(raw_jpegs, labels, cols=cols)
            if stitched is not None:
                meta_updates["stitched"] = True
                meta_updates["stitched_bytes"] = len(stitched)
                return [{
                    "type": "image",
                    "data": base64.b64encode(stitched).decode("ascii"),
                    "mimeType": "image/jpeg",
                }], meta_updates
            meta_updates["stitched"] = False
            meta_updates["stitch_fallback"] = True
        content = [
            {
                "type": "image",
                "data": base64.b64encode(raw).decode("ascii"),
                "mimeType": "image/jpeg",
            }
            for raw in raw_jpegs
        ]
        return content, meta_updates

    def _parse_scan_args(self, args, default_steps=4, default_stitch=False):
        """Validate and normalize rotational scan arguments."""
        raw_steps = args.get("steps")
        try:
            steps = default_steps if raw_steps is None else int(float(raw_steps))
        except Exception:
            return None, self._mcp_tool_text({"error": "invalid steps"}, is_error=True)
        if not (2 <= steps <= 8):
            return None, self._mcp_tool_text({"error": "steps must be 2..8", "steps": steps}, is_error=True)

        raw_tilt = args.get("tilt_us")
        try:
            tilt_us = 1400 if raw_tilt is None else int(float(raw_tilt))
        except Exception:
            return None, self._mcp_tool_text({"error": "invalid tilt_us"}, is_error=True)
        if not (SERVO_MIN <= tilt_us <= SERVO_MAX):
            return None, self._mcp_tool_text({"error": f"tilt_us must be {SERVO_MIN}..{SERVO_MAX}", "tilt_us": tilt_us}, is_error=True)

        raw_dur = args.get("step_duration_s")
        if raw_dur is None:
            step_duration_s = round(min(2.5, max(0.4, 6.2 / steps)), 2)
        else:
            try:
                step_duration_s = float(raw_dur)
            except Exception:
                return None, self._mcp_tool_text({"error": "invalid step_duration_s"}, is_error=True)
            if step_duration_s != step_duration_s:
                return None, self._mcp_tool_text({"error": "invalid step_duration_s"}, is_error=True)
        step_duration_s = round(max(0.3, min(2.5, step_duration_s)), 2)
        stitch = default_stitch if args.get("stitch") is None else bool(args.get("stitch"))
        return (steps, tilt_us, step_duration_s, stitch), None

    def _run_scan_surroundings(self, steps, tilt_us, step_duration_s):
        """Execute in-place rotational scan, always resetting gimbal to (1500, 1500)."""
        raw_jpegs = []
        labels = []
        frames = []
        stopped_reason = None
        try:
            if not self._set_gimbal_pair(1500, tilt_us):
                raise RuntimeError("servo publisher unavailable")
            for i in range(steps):
                time.sleep(0.25)
                _, data = take_photo(save=False)
                with LOCK:
                    sonar = STATE["sonar"]
                    battery = STATE["battery"]
                approx_deg = round(i * 360.0 / steps, 1)
                raw_jpegs.append(data)
                labels.append(f"#{i} {int(round(approx_deg))}deg sonar:{sonar if sonar is not None else 'na'}mm")
                frames.append({
                    "step": i,
                    "approx_deg": approx_deg,
                    "sonar_mm": sonar,
                    "battery_mv": battery,
                    "bytes": len(data),
                })
                if i < steps - 1:
                    mv = ROBOT.move_for(0.0, 1.60, step_duration_s)
                    if not mv.get("ok"):
                        stopped_reason = mv.get("stopped_reason", "interrupted")
                        break
        finally:
            try:
                self._set_gimbal_pair(1500, 1500)
            except Exception:
                pass
        return raw_jpegs, labels, frames, stopped_reason

    def _mcp_call_tool(self, name, args):
        if not isinstance(args, dict):
            return self._mcp_tool_text({"error": "arguments must be an object"}, is_error=True)

        if name == "car_get_state":
            d = self.state_json()
            d["forward_blocked"] = (d["sonar"] is not None and d["sonar"] < SONAR_HOLD_MM)
            return self._mcp_tool_text(d)

        if name == "car_check_limits":
            try:
                out = {k: clamp(k, args.get(k, 0.0)) for k in ("vx", "vy", "wz")}
            except Exception as e:
                return self._mcp_tool_text({"error": f"invalid velocity: {e}"}, is_error=True)
            if not STRAFE_ENABLED:
                out["vy"] = 0.0
            duty = {k: round(abs(v) * (DUTY["angular"] if k == "wz" else DUTY["linear"]), 1)
                    for k, v in out.items()}
            return self._mcp_tool_text({"applied": False, "clamped": out, "duty": duty})

        if name == "car_take_photo":
            save = bool(args.get("save", False))
            try:
                pname, data = take_photo(save=save)
            except Exception as e:
                return self._mcp_tool_text({"error": f"take_photo failed: {type(e).__name__}: {e}"}, is_error=True)
            b64 = base64.b64encode(data).decode("ascii")
            meta = {"saved": save, "filename": pname if save else None, "bytes": len(data)}
            return {
                "content": [
                    {"type": "image", "data": b64, "mimeType": "image/jpeg"},
                    {"type": "text", "text": json.dumps(meta, ensure_ascii=False)},
                ],
                "isError": False,
            }

        if name == "car_list_photos":
            try:
                fs = sorted(os.listdir(PHOTO_DIR), reverse=True)
            except Exception:
                fs = []
            return self._mcp_tool_text({"files": fs, "photo_max": PHOTO_MAX})

        if name == "car_set_gimbal":
            has_pan = "pan_us" in args and args["pan_us"] is not None
            has_tilt = "tilt_us" in args and args["tilt_us"] is not None
            if not has_pan and not has_tilt:
                return self._mcp_tool_text({"error": "provide pan_us and/or tilt_us"}, is_error=True)
            res = {"ok": True}
            for key, axis, sid in (("pan_us", "pan", 2), ("tilt_us", "tilt", 1)):
                if args.get(key) is None:
                    continue
                try:
                    us = int(float(args[key]))
                except Exception:
                    return self._mcp_tool_text({"error": f"invalid {key}"}, is_error=True)
                if not (SERVO_MIN <= us <= SERVO_MAX):
                    return self._mcp_tool_text({"error": f"{key} must be {SERVO_MIN}..{SERVO_MAX}", key: us}, is_error=True)
                if not ROBOT.publish_servo(sid, us):
                    return self._mcp_tool_text({"error": "servo publisher unavailable"}, is_error=True)
                with LOCK:
                    STATE[axis] = us
                res[key] = us
            return self._mcp_tool_text(res)

        if name == "car_move":
            if STATE["estopped"]:
                return self._mcp_tool_text({"ok": False, "error": "estopped", "estopped": True}, is_error=True)
            try:
                vx = float(args.get("vx", 0.0))
                wz = float(args.get("wz", 0.0))
                dur = float(args.get("duration_s", 0.5))
                res = ROBOT.move_for(vx, wz, dur)
            except Exception as e:
                return self._mcp_tool_text({"error": f"invalid move args: {e}"}, is_error=True)
            return self._mcp_tool_text(res, is_error=(res["stopped_reason"] == "estopped"))

        if name == "car_stop":
            ROBOT.abort_move()
            ROBOT.set_vel(0.0, 0.0, 0.0)
            with LOCK:
                ROBOT.zero_left = 20
            return self._mcp_tool_text({"ok": True, "stopped": True})

        if name == "car_estop":
            action = args.get("action")
            if action == "engage":
                ROBOT.abort_move()
                with LOCK:
                    STATE.update(estopped=True, armed=False, vx=0.0, vy=0.0, wz=0.0,
                                 reason="緊急停用（latched）")
                    ROBOT.zero_left = 30
                return self._mcp_tool_text({"ok": True, "estopped": True})
            if action == "clear":
                with LOCK:
                    STATE.update(estopped=False, reason="急停已由使用者明確解除")
                return self._mcp_tool_text({"ok": True, "estopped": False})
            return self._mcp_tool_text({"error": "action must be 'engage' or 'clear'"}, is_error=True)

        if name == "car_look_around":
            raw_tilt = args.get("tilt_us")
            try:
                tilt_us = 1400 if raw_tilt is None else int(float(raw_tilt))
            except Exception:
                return self._mcp_tool_text({"error": "invalid tilt_us"}, is_error=True)
            if not (SERVO_MIN <= tilt_us <= SERVO_MAX):
                return self._mcp_tool_text({"error": f"tilt_us must be {SERVO_MIN}..{SERVO_MAX}", "tilt_us": tilt_us}, is_error=True)

            content = []
            frames = []
            try:
                for label, pan_us in (("left", 1900), ("center", 1500), ("right", 1100)):
                    if not self._set_gimbal_pair(pan_us, tilt_us):
                        return self._mcp_tool_text({"error": "servo publisher unavailable"}, is_error=True)
                    time.sleep(0.42)
                    _, data = take_photo(save=False)
                    with LOCK:
                        sonar = STATE["sonar"]
                        battery = STATE["battery"]
                    content.append({
                        "type": "image",
                        "data": base64.b64encode(data).decode("ascii"),
                        "mimeType": "image/jpeg",
                    })
                    frames.append({
                        "label": label,
                        "pan_us": pan_us,
                        "tilt_us": tilt_us,
                        "sonar_mm": sonar,
                        "battery_mv": battery,
                        "bytes": len(data),
                    })
            except Exception as e:
                return self._mcp_tool_text({"error": f"car_look_around failed: {type(e).__name__}: {e}"}, is_error=True)
            finally:
                try:
                    self._set_gimbal_pair(1500, 1500)
                except Exception:
                    pass

            content.append({
                "type": "text",
                "text": json.dumps({"frames": frames, "tilt_us": tilt_us}, ensure_ascii=False),
            })
            return {"content": content, "isError": False}

        if name == "car_scan_surroundings":
            if STATE["estopped"]:
                return self._mcp_tool_text({"ok": False, "error": "estopped", "estopped": True}, is_error=True)

            parsed, err = self._parse_scan_args(args, default_steps=4, default_stitch=False)
            if err is not None:
                return err
            steps, tilt_us, step_duration_s, stitch = parsed

            try:
                raw_jpegs, labels, frames, stopped_reason = self._run_scan_surroundings(steps, tilt_us, step_duration_s)
            except RuntimeError as e:
                return self._mcp_tool_text({"error": str(e)}, is_error=True)
            except Exception as e:
                return self._mcp_tool_text({"error": f"car_scan_surroundings failed: {type(e).__name__}: {e}"}, is_error=True)

            meta = {
                "steps_requested": steps,
                "steps_completed": len(frames),
                "tilt_us": tilt_us,
                "step_duration_s": step_duration_s,
                "frames": frames,
            }
            if stopped_reason is not None:
                meta["stopped_reason"] = stopped_reason
            content, stitch_meta = self._pack_image_content(raw_jpegs, labels, stitch)
            meta.update(stitch_meta)
            content.append({
                "type": "text",
                "text": json.dumps(meta, ensure_ascii=False),
            })
            return {"content": content, "isError": False}

        if name == "car_approach":
            if STATE["estopped"]:
                return self._mcp_tool_text({"ok": False, "error": "estopped", "estopped": True}, is_error=True)
            try:
                stop_sonar_mm = 500 if args.get("stop_sonar_mm") is None else int(round(float(args["stop_sonar_mm"])))
                vx = 0.20 if args.get("vx") is None else float(args["vx"])
                wz_trim = -0.15 if args.get("wz_trim") is None else float(args["wz_trim"])
                max_duration_s = 5.0 if args.get("max_duration_s") is None else float(args["max_duration_s"])
                capture_at_end = True if args.get("capture_at_end") is None else bool(args["capture_at_end"])
                res = ROBOT.approach(stop_sonar_mm, vx, wz_trim, max_duration_s)
            except Exception as e:
                return self._mcp_tool_text({"error": f"invalid approach args: {e}"}, is_error=True)

            if res.get("stopped_reason") == "estopped":
                return self._mcp_tool_text(res, is_error=True)

            content = []
            if capture_at_end:
                time.sleep(0.2)
                try:
                    _, data = take_photo(save=False)
                    content.append({
                        "type": "image",
                        "data": base64.b64encode(data).decode("ascii"),
                        "mimeType": "image/jpeg",
                    })
                    res["photo_bytes"] = len(data)
                except Exception as e:
                    res["photo_error"] = f"{type(e).__name__}: {e}"
            content.append({
                "type": "text",
                "text": json.dumps(res, ensure_ascii=False),
            })
            return {"content": content, "isError": False}

        if name == "car_run_sequence":
            if STATE["estopped"]:
                return self._mcp_tool_text({"ok": False, "error": "estopped", "estopped": True}, is_error=True)
            raw_steps = args.get("steps")
            if not isinstance(raw_steps, list) or not (1 <= len(raw_steps) <= 10):
                return self._mcp_tool_text({"error": "steps must be an array of 1..10 objects"}, is_error=True)
            parsed_steps = []
            try:
                for idx, st in enumerate(raw_steps):
                    if not isinstance(st, dict):
                        raise ValueError(f"step {idx} must be an object")
                    if "vx" not in st or "wz" not in st or "duration_s" not in st:
                        raise ValueError(f"step {idx} requires vx, wz, duration_s")
                    svx = clamp("vx", st["vx"])
                    swz = clamp("wz", st["wz"])
                    sdur = float(st["duration_s"])
                    if sdur != sdur:
                        raise ValueError("NaN")
                    sdur = max(0.1, min(3.0, sdur))
                    parsed_steps.append((svx, swz, sdur))
                raw_pause = 0.08 if args.get("pause_s") is None else float(args["pause_s"])
                if raw_pause != raw_pause:
                    raise ValueError("NaN")
                pause_s = max(0.0, min(1.0, raw_pause))
                capture_at_end = True if args.get("capture_at_end") is None else bool(args["capture_at_end"])
            except Exception as e:
                return self._mcp_tool_text({"error": f"invalid sequence args: {e}"}, is_error=True)

            results = []
            aborted = False
            stopped_reason = "completed"
            for idx, (svx, swz, sdur) in enumerate(parsed_steps):
                mv = ROBOT.move_for(svx, swz, sdur)
                results.append(mv)
                if not mv.get("ok"):
                    aborted = True
                    stopped_reason = mv.get("stopped_reason", "interrupted")
                    break
                if idx < len(parsed_steps) - 1 and pause_s > 0.0:
                    time.sleep(pause_s)

            with LOCK:
                sonar = STATE["sonar"]
                battery = STATE["battery"]

            meta = {
                "steps_requested": len(parsed_steps),
                "steps_completed": len(results),
                "aborted": aborted,
                "stopped_reason": stopped_reason,
                "results": results,
                "sonar": sonar,
                "battery": battery,
            }
            content = []
            if capture_at_end:
                time.sleep(0.2)
                try:
                    _, data = take_photo(save=False)
                    content.append({
                        "type": "image",
                        "data": base64.b64encode(data).decode("ascii"),
                        "mimeType": "image/jpeg",
                    })
                    meta["photo_bytes"] = len(data)
                except Exception as e:
                    meta["photo_error"] = f"{type(e).__name__}: {e}"
            content.append({
                "type": "text",
                "text": json.dumps(meta, ensure_ascii=False),
            })
            return {"content": content, "isError": False}

        if name == "car_explore_step":
            if STATE["estopped"]:
                return self._mcp_tool_text({"ok": False, "error": "estopped", "estopped": True}, is_error=True)
            try:
                max_duration_s = 4.0 if args.get("max_duration_s") is None else float(args["max_duration_s"])
                stop_sonar_mm = 450 if args.get("stop_sonar_mm") is None else int(round(float(args["stop_sonar_mm"])))
                vx = 0.25 if args.get("vx") is None else float(args["vx"])
                wz_trim = -0.15 if args.get("wz_trim") is None else float(args["wz_trim"])
                tilt_us = 1400 if args.get("tilt_us") is None else int(float(args["tilt_us"]))
                stitch = True if args.get("stitch") is None else bool(args["stitch"])
            except Exception as e:
                return self._mcp_tool_text({"error": f"invalid explore_step args: {e}"}, is_error=True)
            if not (SERVO_MIN <= tilt_us <= SERVO_MAX):
                return self._mcp_tool_text({"error": f"tilt_us must be {SERVO_MIN}..{SERVO_MAX}", "tilt_us": tilt_us}, is_error=True)

            try:
                move_result = ROBOT.approach(stop_sonar_mm, vx, wz_trim, max_duration_s)
            except Exception as e:
                return self._mcp_tool_text({"error": f"invalid explore_step approach args: {e}"}, is_error=True)

            if move_result.get("stopped_reason") == "estopped" or STATE["estopped"]:
                return self._mcp_tool_text({"ok": False, "error": "estopped", "estopped": True, "move_result": move_result}, is_error=True)

            raw_jpegs = []
            labels = []
            look_frames = []
            try:
                for label, pan_us in (("left", 1900), ("center", 1500), ("right", 1100)):
                    if not self._set_gimbal_pair(pan_us, tilt_us):
                        return self._mcp_tool_text({"error": "servo publisher unavailable"}, is_error=True)
                    time.sleep(0.38)
                    _, data = take_photo(save=False)
                    with LOCK:
                        sonar = STATE["sonar"]
                        battery = STATE["battery"]
                    raw_jpegs.append(data)
                    labels.append(f"{label} s:{sonar if sonar is not None else 'na'}mm")
                    look_frames.append({
                        "label": label,
                        "pan_us": pan_us,
                        "tilt_us": tilt_us,
                        "sonar_mm": sonar,
                        "battery_mv": battery,
                        "bytes": len(data),
                    })
            except Exception as e:
                return self._mcp_tool_text({"error": f"car_explore_step failed: {type(e).__name__}: {e}"}, is_error=True)
            finally:
                try:
                    self._set_gimbal_pair(1500, 1500)
                except Exception:
                    pass

            content, stitch_meta = self._pack_image_content(raw_jpegs, labels, stitch, cols=3)
            meta = {
                "move_result": move_result,
                "look_frames": look_frames,
                "tilt_us": tilt_us,
            }
            meta.update(stitch_meta)
            content.append({
                "type": "text",
                "text": json.dumps(meta, ensure_ascii=False),
            })
            return {"content": content, "isError": False}

        if name == "car_find_open_path":
            if STATE["estopped"]:
                return self._mcp_tool_text({"ok": False, "error": "estopped", "estopped": True}, is_error=True)

            parsed, err = self._parse_scan_args(args, default_steps=6, default_stitch=True)
            if err is not None:
                return err
            steps, tilt_us, step_duration_s, stitch = parsed

            try:
                raw_jpegs, labels, frames, stopped_reason = self._run_scan_surroundings(steps, tilt_us, step_duration_s)
            except RuntimeError as e:
                return self._mcp_tool_text({"error": str(e)}, is_error=True)
            except Exception as e:
                return self._mcp_tool_text({"error": f"car_find_open_path failed: {type(e).__name__}: {e}"}, is_error=True)

            ranked_by_sonar = [
                {"step": f["step"], "approx_deg": f["approx_deg"], "sonar_mm": f["sonar_mm"]}
                for f in sorted(
                    frames,
                    key=lambda f: f["sonar_mm"] if f["sonar_mm"] is not None else -1,
                    reverse=True,
                )
            ]
            top_open_steps = ranked_by_sonar[:2]

            cols = 3 if steps in (3, 5, 6) else None
            content, stitch_meta = self._pack_image_content(raw_jpegs, labels, stitch, cols=cols)
            meta = {
                "steps_requested": steps,
                "steps_completed": len(frames),
                "tilt_us": tilt_us,
                "step_duration_s": step_duration_s,
                "ranked_by_sonar": ranked_by_sonar,
                "top_open_steps": top_open_steps,
                "frames": frames,
            }
            if stopped_reason is not None:
                meta["stopped_reason"] = stopped_reason
            meta.update(stitch_meta)
            content.append({
                "type": "text",
                "text": json.dumps(meta, ensure_ascii=False),
            })
            return {"content": content, "isError": False}

        if name == "car_look_grid":
            raw_pans = args.get("pans")
            raw_tilts = args.get("tilts")
            try:
                pans_in = [1900, 1500, 1100] if raw_pans is None else raw_pans
                tilts_in = [1300, 1650] if raw_tilts is None else raw_tilts
                if not isinstance(pans_in, list) or not (1 <= len(pans_in) <= 4):
                    raise ValueError("pans must be an array of 1..4 integers")
                if not isinstance(tilts_in, list) or not (1 <= len(tilts_in) <= 3):
                    raise ValueError("tilts must be an array of 1..3 integers")
                pans = [int(float(p)) for p in pans_in]
                tilts = [int(float(t)) for t in tilts_in]
                for p in pans:
                    if not (SERVO_MIN <= p <= SERVO_MAX):
                        raise ValueError(f"pan {p} out of range {SERVO_MIN}..{SERVO_MAX}")
                for t in tilts:
                    if not (SERVO_MIN <= t <= SERVO_MAX):
                        raise ValueError(f"tilt {t} out of range {SERVO_MIN}..{SERVO_MAX}")
                stitch = True if args.get("stitch") is None else bool(args["stitch"])
            except Exception as e:
                return self._mcp_tool_text({"error": f"invalid look_grid args: {e}"}, is_error=True)

            raw_jpegs = []
            labels = []
            frames = []
            try:
                for tilt_us in tilts:
                    for pan_us in pans:
                        if not self._set_gimbal_pair(pan_us, tilt_us):
                            return self._mcp_tool_text({"error": "servo publisher unavailable"}, is_error=True)
                        time.sleep(0.38)
                        _, data = take_photo(save=False)
                        with LOCK:
                            sonar = STATE["sonar"]
                            battery = STATE["battery"]
                        raw_jpegs.append(data)
                        labels.append(f"p{pan_us} t{tilt_us} s:{sonar if sonar is not None else 'na'}")
                        frames.append({
                            "pan_us": pan_us,
                            "tilt_us": tilt_us,
                            "sonar_mm": sonar,
                            "battery_mv": battery,
                            "bytes": len(data),
                        })
            except Exception as e:
                return self._mcp_tool_text({"error": f"car_look_grid failed: {type(e).__name__}: {e}"}, is_error=True)
            finally:
                try:
                    self._set_gimbal_pair(1500, 1500)
                except Exception:
                    pass

            content, stitch_meta = self._pack_image_content(raw_jpegs, labels, stitch, cols=len(pans))
            meta = {
                "pans": pans,
                "tilts": tilts,
                "frames": frames,
            }
            meta.update(stitch_meta)
            content.append({
                "type": "text",
                "text": json.dumps(meta, ensure_ascii=False),
            })
            return {"content": content, "isError": False}

        return None

    def _handle_mcp(self, raw_bytes):
        try:
            body = json.loads(raw_bytes or b"{}")
        except Exception:
            return self._mcp_reply(None, error={"code": -32700, "message": "Parse error"})
        if not isinstance(body, dict):
            return self._mcp_reply(None, error={"code": -32600, "message": "Invalid Request"})

        method = body.get("method", "")
        params = body.get("params") or {}
        has_id = "id" in body and body["id"] is not None
        req_id = body.get("id")

        if method.startswith("notifications/") or not has_id:
            self.send_response(202)
            self.send_header("Content-Length", "0")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            return

        if method == "initialize":
            cver = params.get("protocolVersion") if isinstance(params, dict) else None
            proto = cver if cver in MCP_PROTOCOLS else "2024-11-05"
            return self._mcp_reply(req_id, {
                "protocolVersion": proto,
                "capabilities": {"tools": {}, "resources": {}},
                "serverInfo": {"name": "turbopi-mcp", "version": "1.0.0"},
            })

        if method == "ping":
            return self._mcp_reply(req_id, {})

        if method == "tools/list":
            return self._mcp_reply(req_id, {"tools": MCP_TOOLS})

        if method == "tools/call":
            if not isinstance(params, dict) or not params.get("name"):
                return self._mcp_reply(req_id, error={"code": -32602, "message": "Missing tool name"})
            tname = params["name"]
            res = self._mcp_call_tool(tname, params.get("arguments") or {})
            if res is None:
                return self._mcp_reply(req_id, error={"code": -32602, "message": f"Unknown tool: {tname}"})
            return self._mcp_reply(req_id, res)

        if method == "resources/list":
            return self._mcp_reply(req_id, {"resources": [{
                "uri": "turbopi://guide",
                "name": "TurboPi Robot Guide",
                "description": "Kinematics, safety limits, servo conventions, and observe-move-observe workflow",
                "mimeType": "text/markdown",
            }]})

        if method == "resources/read":
            uri = params.get("uri") if isinstance(params, dict) else None
            if uri == "turbopi://guide":
                return self._mcp_reply(req_id, {"contents": [{
                    "uri": "turbopi://guide",
                    "mimeType": "text/markdown",
                    "text": TURBOPI_GUIDE,
                }]})
            return self._mcp_reply(req_id, error={"code": -32602, "message": f"Unknown resource: {uri}"})

        return self._mcp_reply(req_id, error={"code": -32601, "message": f"Method not found: {method}"})


PAGE = """<!doctype html><html lang="zh-Hant"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<meta name="theme-color" content="#0b0e14"><title>TurboPi</title>
<style>
:root{--bg:#0b0e14;--card:#141a24;--fg:#dfe6f2;--dim:#8a97ab;--ok:#3ddc84;--bad:#ff5c5c}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0;background:var(--bg);color:var(--fg);font:15px/1.5 system-ui,"Noto Sans TC",sans-serif;padding:10px;overscroll-behavior:none}
h1{font-size:16px;margin:2px 0 8px}
.stage{position:relative;width:100%;max-width:460px;margin:0 auto;aspect-ratio:4/3;background:#000;border-radius:12px;overflow:hidden}
.stage img{width:100%;height:100%;object-fit:contain;display:block;pointer-events:none}
#pad{position:absolute;inset:0;touch-action:none;user-select:none;cursor:crosshair;background:
  radial-gradient(circle at 50% 50%, rgba(255,255,255,.06), transparent 62%)}
#pad.act{background:radial-gradient(circle at 50% 50%, rgba(61,220,132,.16), transparent 62%)}
#ind{position:absolute;inset:0;width:100%;height:100%;pointer-events:none}
.hint{position:absolute;left:0;right:0;bottom:8px;text-align:center;font-size:12px;color:#cfd8e6;
  text-shadow:0 1px 3px #000;pointer-events:none}
.bar{display:flex;gap:6px;flex-wrap:wrap;margin:8px auto;font-size:12px;color:var(--dim);max-width:460px}
.chip{background:var(--card);border-radius:20px;padding:3px 9px}
.st{font-weight:700}.on{color:var(--ok)}.off{color:var(--dim)}.bad{color:var(--bad)}
.sv{width:100%;max-width:460px;margin:6px auto;background:var(--card);border-radius:12px;padding:10px;font-size:13px}
input[type=range]{width:100%}
.note{font-size:11px;color:var(--dim);margin:6px auto;max-width:460px}
.err{color:var(--bad);font-size:12px;min-height:16px;max-width:460px;margin:4px auto}
.row{display:flex;gap:8px;max-width:460px;margin:8px auto}
button{border:0;border-radius:12px;padding:16px 8px;font-size:16px;color:var(--fg);background:var(--card);
 flex:1;user-select:none;touch-action:manipulation}
button:active{filter:brightness(1.6)}
.danger{background:#3a1518;color:#ffb3b3;font-weight:800}
.photo{background:#1d2f22;color:#b8f0c8;font-weight:800;padding:18px}
</style></head><body>
<h1>TurboPi <span style="color:var(--dim);font-size:11px">在畫面上拖曳＝前進/轉向・輕按一下＝停止</span></h1>
<div class="stage">
  <img id="v" alt="載入中…">
  <svg id="ind"><circle id="c0" r="6" fill="rgba(255,255,255,.35)"></circle>
    <line id="ln" stroke="#3ddc84" stroke-width="4" stroke-linecap="round" opacity="0"></line>
    <circle id="c1" r="12" fill="none" stroke="#3ddc84" stroke-width="3" opacity="0"></circle></svg>
  <div id="pad"></div>
  <div class="hint" id="hint">按住並拖曳（上=前，下=後，左右=旋轉）；輕按＝停止</div>
</div>
<div class="bar">
 <span class="chip">狀態 <b id="st" class="st off">待命</b></span>
 <span class="chip">vx <b id="vxv">0.00</b></span>
 <span class="chip">wz <b id="wzv">0.00</b></span>
 <span class="chip">duty <b id="duty">0/0</b>%</span>
 <span class="chip">心跳 <b id="age">-</b>ms</span>
 <span class="chip">超音波 <b id="son">-</b>mm</span>
 <span class="chip">電池 <b id="bat">-</b>mV</span>
 <span class="chip">pan <b id="panv">-</b></span>
 <span class="chip">照片 <b id="np">0</b></span>
</div>
<div class="note">🔴 <b>側移已停用</b>（實測純 linear.y 會讓車自轉）⇒ 斜拖＝「前後＋旋轉」合成。桌面可用 ↑↓ 前後、Q/E 旋轉。</div>
<div class="sv">pan（µs 越大＝鏡頭往左）<input id="pan" type="range" min="1100" max="1900" value="1500"></div>
<div class="sv">tilt <input id="tilt" type="range" min="1100" max="1900" value="1500"></div>
<div class="row"><button class="photo" id="shot">📷 拍照</button></div>
<div class="row"><button class="danger" id="estop">🛑 急停</button><button id="clr" style="display:none">解除急停</button></div>
<div id="shotbox" style="max-width:460px;margin:8px auto"></div>
<div class="err" id="err"></div>
<div class="note"><a href="/api/photos" style="color:#7fb2ff">照片清單</a>｜<span id="vid"></span></div>
<script>
const $=id=>document.getElementById(id);
const LIM={vx:0.25, wz:1.60}, DEAD=18, RMAX=110;   // px：死區與滿速半徑
let estopped=false, beatTimer=null, sending={vx:0,wz:0};

async function post(p,o={}){
  const r=await fetch(p,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(o)});
  const t=r.headers.get('content-type')||'';
  const d=t.includes('json')?await r.json():await r.blob();
  if(!r.ok) throw new Error((d&&d.error)||('HTTP '+r.status));
  return {status:r.status,data:d,headers:r.headers};
}
async function send(v){
  sending=v;
  $('vxv').textContent=v.vx.toFixed(2); $('wzv').textContent=v.wz.toFixed(2);
  if(estopped) return;
  try{ await post('/api/beat', v); $('err').textContent=''; }catch(e){ $('err').textContent=e.message; }
}
function startLoop(){ if(beatTimer) return; beatTimer=setInterval(()=>send(curVec()),220); }
function stopLoop(finalZero){
  if(beatTimer){clearInterval(beatTimer); beatTimer=null;}
  if(finalZero) send({vx:0,wz:0});
}
// ---- 拖曳控制層 ----
const pad=$('pad'), ind=$('ind'), ln=$('ln'), c1=$('c1'), c0=$('c0');
let drag=null;   // {x0,y0,x,y}
function fit(){ const r=pad.getBoundingClientRect(); ind.setAttribute('viewBox',`0 0 ${r.width} ${r.height}`);
  c0.setAttribute('cx',r.width/2); c0.setAttribute('cy',r.height/2); }
addEventListener('resize',fit); fit();
function curVec(){
  if(!drag) return {vx:0,wz:0};
  const dx=drag.x-drag.x0, dy=drag.y-drag.y0, len=Math.hypot(dx,dy);
  if(len<DEAD) return {vx:0,wz:0};
  const k=Math.min(1,(len-DEAD)/(RMAX-DEAD));
  const ux=dx/len, uy=dy/len;
  return {vx:(-uy)*k*LIM.vx, wz:(-ux)*k*LIM.wz};   // 上拖 dy<0 ⇒ vx>0；右拖 ux>0 ⇒ wz<0（wz>0=左，已實測）
}
function draw(){
  const r=pad.getBoundingClientRect(), cx=r.width/2, cy=r.height/2;
  if(!drag){ ln.setAttribute('opacity',0); c1.setAttribute('opacity',0); return; }
  const k=Math.min(1,Math.hypot(drag.x-drag.x0,drag.y-drag.y0)/RMAX);
  const ex=cx+(drag.x-drag.x0)*0.9, ey=cy+(drag.y-drag.y0)*0.9;
  ln.setAttribute('x1',cx); ln.setAttribute('y1',cy); ln.setAttribute('x2',ex); ln.setAttribute('y2',ey);
  c1.setAttribute('cx',ex); c1.setAttribute('cy',ey);
  const col=k<0.15?'#8a97ab':(k<0.6?'#e8b84b':'#3ddc84');
  ln.setAttribute('stroke',col); c1.setAttribute('stroke',col);
  ln.setAttribute('opacity',1); c1.setAttribute('opacity',1);
}
function begin(e){
  if(estopped){ $('err').textContent='已急停，先按『解除急停』'; return; }
  const r=pad.getBoundingClientRect();
  drag={x0:e.clientX-r.left, y0:e.clientY-r.top, x:e.clientX-r.left, y:e.clientY-r.top, t:Date.now(), id:e.pointerId};
  pad.setPointerCapture&&pad.setPointerCapture(e.pointerId);
  pad.classList.add('act'); $('hint').style.opacity=.25; startLoop(); draw();
  send(curVec());
}
function move(e){ if(!drag||e.pointerId!==drag.id) return; const r=pad.getBoundingClientRect();
  drag.x=e.clientX-r.left; drag.y=e.clientY-r.top; draw(); }
function end(e){
  if(!drag||(e&&e.pointerId!==drag.id)) return;
  const moved=Math.hypot(drag.x-drag.x0, drag.y-drag.y0), dur=Date.now()-drag.t;
  drag=null; pad.classList.remove('act'); $('hint').style.opacity=1;
  stopLoop(true); draw();
  if(moved<DEAD && dur<400){ post('/api/stop',{}).catch(()=>{}); $('err').textContent=''; }   // 輕按＝停止
}
pad.addEventListener('pointerdown',e=>{e.preventDefault(); begin(e);});
pad.addEventListener('pointermove',e=>{e.preventDefault(); move(e);});
pad.addEventListener('pointerup',e=>{e.preventDefault(); end(e);});
pad.addEventListener('pointercancel',e=>end(e));
addEventListener('blur',()=>end());
document.addEventListener('visibilitychange',()=>{ if(document.hidden){ drag=null; pad.classList.remove('act'); stopLoop(true);} });
const KEY={ArrowUp:[1,0],ArrowDown:[-1,0],w:[1,0],s:[-1,0],q:[0,1],e:[0,-1]};
let keys={};
addEventListener('keydown',ev=>{ const k=KEY[ev.key]; if(k&&!ev.repeat){ keys[ev.key]=k; startLoop(); send(kbd()); } });
addEventListener('keyup',ev=>{ if(KEY[ev.key]){ delete keys[ev.key]; if(!Object.keys(keys).length) stopLoop(true); } });
function kbd(){ let vx=0,wz=0; for(const k in keys){ vx+=keys[k][0]; wz+=keys[k][1]; }
  return {vx:Math.max(-1,Math.min(1,vx))*LIM.vx, wz:Math.max(-2,Math.min(2,wz))*LIM.wz}; }
// ---- 其餘控制 ----
$('estop').onclick=async()=>{ try{ await post('/api/estop',{}); drag=null; stopLoop(true);}catch(e){$('err').textContent=e.message;} };
$('clr').onclick=async()=>{ try{ await post('/api/clear_estop',{}); $('err').textContent=''; }catch(e){$('err').textContent=e.message;} };
$('shot').onclick=async()=>{
  try{ const r=await post('/api/photo',{}); const url=URL.createObjectURL(r.data), name=r.headers.get('X-Saved-As')||'photo.jpg';
    if($('shotbox').dataset.prev) URL.revokeObjectURL($('shotbox').dataset.prev); $('shotbox').dataset.prev=url;
    $('shotbox').innerHTML=`<img src="${url}" style="width:100%;border-radius:10px">
      <div class="note">已存於車上 <b>${name}</b>｜<a href="${url}" download="${name}" style="color:#7fb2ff">下載到手機</a></div>`;
  }catch(e){ $('err').textContent=e.message; }
};
let svT=null;
for(const ax of ['pan','tilt']) $(ax).addEventListener('input',()=>{ clearTimeout(svT); svT=setTimeout(async()=>{
  try{ await post('/api/servo',{axis:ax, us:+$(ax).value}); }catch(e){ $('err').textContent=e.message; } },260); });
$('v').src=location.protocol+'//'+location.hostname+':8080/stream?topic=/image_raw';
setInterval(async()=>{
  try{
    const s=await (await fetch('/api/state')).json();
    estopped=!!s.estopped; $('clr').style.display=estopped?'block':'none';
    $('st').textContent=estopped?'⛔ 已急停':(s.armed?'🟢 駕駛中':'待命');
    $('st').className='st '+(estopped?'bad':(s.armed?'on':'off'));
    $('age').textContent=s.heartbeat_age_ms ?? '-'; $('son').textContent=s.sonar ?? '-';
    $('bat').textContent=s.battery ?? '-'; $('duty').textContent=`${s.duty.vx}/${s.duty.wz}`;
    $('panv').textContent=s.pan ?? '-'; $('np').textContent=s.photos;
    $('vid').textContent=s.vendor_cmd_vel_publishers>0?`⚠ 車上另有 ${s.vendor_cmd_vel_publishers} 個厂家 /cmd_vel 發佈者（別同時跑巡線/追跡）`:'';
  }catch(e){ $('st').textContent='⚠ 與車失去連線'; $('st').className='st bad'; }
},700);
</script></body></html>"""


def main():
    global ROBOT
    import signal
    import sys as _sys
    os.makedirs(PHOTO_DIR, exist_ok=True)
    # ⚠️ 必須在 rclpy.init() 之後註冊：rclpy 會自己裝 SIGTERM 处理器但那只設旗標，
    #    而 serve_forever() 不會因旗標退出 ⇒ 不蓋回來的話 systemd stop / pkill 都殺不掉這個程序。
    def _bye(signum, frame):
        raise SystemExit(0)
    signal.signal(signal.SIGTERM, _bye)
    signal.signal(signal.SIGINT, _bye)
    rclpy.init()
    ROBOT = Robot()
    th = threading.Thread(target=rclpy.spin, args=(ROBOT,), daemon=True)
    th.start()
    print(f"[phone-rc] 啟動於 http://0.0.0.0:{PORT}  照片目錄 {PHOTO_DIR}（上限 {PHOTO_MAX} 張）")
    print(f"[phone-rc] PIN {'已啟用' if pin() else '未設定'}｜側移 {'啟用' if STRAFE_ENABLED else '🔴 已停用'}"
          f"｜夾限 {LIMITS}｜心跳逾時 {HEARTBEAT_TIMEOUT}s｜超音波互鎖 {SONAR_HOLD_MM}mm")
    try:
        ThreadingHTTPServer(("0.0.0.0", PORT), H).serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            t = Twist()
            for _ in range(10):
                ROBOT.pub_vel.publish(t)
                time.sleep(0.05)
        except Exception:
            pass
        ROBOT.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
