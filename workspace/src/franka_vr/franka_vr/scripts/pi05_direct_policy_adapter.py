#!/usr/bin/env python3
"""pi0.5-DROID receding-horizon adapter for the dedicated direct executor.

Dry-run never creates a JointJog publisher. Execute requires the direct-flow
confirmation token; velocity safety and trajectory publication remain in the
100 Hz C++ executor.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import functools
import json
import math
import os
import sys
import threading
import time
from pathlib import Path
from typing import Any, Dict, Optional

import cv2
import msgpack
import numpy as np
import websockets.exceptions
import websockets.sync.client
from control_msgs.msg import JointJog
from cv_bridge import CvBridge
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from franka_msgs.action import Grasp, Move
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState

sys.path.insert(0, str(Path(__file__).resolve().parent))
from pi05_direct_velocity_safety import (  # noqa: E402
    ACTION_SHAPE, JOINT_NAMES, RecedingHorizonBuffer, decode_droid_action,
    validate_action_chunk,
)


def _pack(value: Any) -> Any:
    if isinstance(value, np.ndarray):
        return {b"__ndarray__": True, b"data": value.tobytes(), b"dtype": str(value.dtype), b"shape": value.shape}
    raise TypeError(type(value))


def _unpack(value: Dict[Any, Any]) -> Any:
    if value.get(b"__ndarray__"):
        return np.ndarray(buffer=value[b"data"], dtype=np.dtype(value[b"dtype"]), shape=value[b"shape"])
    return value


REPLAY_MODE = False


PACK = functools.partial(msgpack.packb, default=_pack, use_bin_type=True)
UNPACK = functools.partial(msgpack.unpackb, object_hook=_unpack, raw=False)


class PolicyClient:
    def __init__(self, host: str, port: int) -> None:
        self.url = f"ws://{host}:{port}"
        self.lock = threading.Lock()
        self.websocket = None
        self.metadata = self._connect()
        metadata_text = json.dumps(self.metadata, default=str).lower()
        for key in ("action_dim", "action_dimension"):
            if key in self.metadata and int(self.metadata[key]) != 8:
                raise RuntimeError(f"server metadata {key}={self.metadata[key]}, expected 8")
        if "action_shape" in self.metadata and tuple(self.metadata["action_shape"]) != ACTION_SHAPE:
            raise RuntimeError(f"server action_shape={self.metadata['action_shape']}, expected {ACTION_SHAPE}")
        if "port" in self.metadata and int(self.metadata["port"]) != port:
            raise RuntimeError(f"server metadata port={self.metadata['port']}, connected port={port}")
        if "pi0" not in metadata_text and "policy" in self.metadata:
            raise RuntimeError(f"unexpected policy metadata: {self.metadata}")

    def _connect(self) -> Dict[str, Any]:
        ws = websockets.sync.client.connect(
            self.url, compression=None, open_timeout=10, close_timeout=2, max_size=None, proxy=None
        )
        metadata = UNPACK(ws.recv(timeout=10))
        global REPLAY_MODE
        try:
            REPLAY_MODE = bool(metadata.get("replay") or metadata.get(b"replay"))
        except AttributeError:
            REPLAY_MODE = False
        if not isinstance(metadata, dict):
            ws.close(); raise RuntimeError("policy metadata is not a mapping")
        self.websocket = ws
        return metadata

    def infer(self, observation: Dict[str, Any]) -> np.ndarray:
        payload = PACK(observation)
        with self.lock:
            try:
                self.websocket.send(payload); response = self.websocket.recv(timeout=60)
            except websockets.exceptions.ConnectionClosed:
                self.metadata = self._connect()
                self.websocket.send(payload); response = self.websocket.recv(timeout=60)
        result = UNPACK(response)
        actions = result.get("actions", result.get(b"actions")) if isinstance(result, dict) else None
        if actions is None: raise ValueError("policy response has no actions field")
        return validate_action_chunk(actions)

    def close(self) -> None:
        if self.websocket is not None: self.websocket.close(); self.websocket = None


def closedness_from_width(width: float, open_width: float, closed_width: float) -> float:
    return float(np.clip((open_width - width) / (open_width - closed_width), 0, 1))


class DirectAdapter(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("pi05_direct_policy_adapter")
        self.args = args
        self.bridge = CvBridge()
        self.images: Dict[str, np.ndarray] = {}; self.image_times: Dict[str, float] = {}
        self.joints: Dict[str, float] = {}; self.joint_time = 0.0
        self.fingers: Dict[str, float] = {}; self.gripper_time = 0.0
        self.queue = RecedingHorizonBuffer(args.execute_horizon)
        self.pool = concurrent.futures.ThreadPoolExecutor(max_workers=1, thread_name_prefix="pi05-direct")
        self.future: Optional[concurrent.futures.Future] = None; self.inference_started = 0.0
        self.policy = PolicyClient(args.server_host, args.server_port)
        self.publisher = None
        self.move_client = None; self.grasp_client = None
        self.executed = 0; self.last_publish = 0.0; self.need_fresh_after = 0.0
        self.fault = False; self.finished = False; self.gripper_busy = False
        self.last_stop_at = 0.0
        self.latency_estimate = 0.0
        self.inference_obs_step = 0
        self.startup_ready = not args.execute
        self.gripper_verification = None
        self.observation_wait_started = None
        self.observation_warned_at = 0.0
        self.observation_blocker = "waiting for initial observations"
        self.last_gripper_closed: Optional[bool] = None; self.pending_gripper_closed: Optional[bool] = None
        self.gripper_command_open_width = args.gripper_open_width
        self.gripper_feedback_open_width = args.gripper_feedback_open_width
        self.gripper_candidate_closed: Optional[bool] = None
        self.gripper_candidate_count = 0
        # Tail mode: after N gripper closes, stop replanning early and play
        # whole prediction chunks so a single plan runs to completion.
        self.gripper_close_count = 0
        self.tail_mode = False
        self.log_file = open(args.jsonl_log, "a", buffering=1) if args.jsonl_log else None
        for key, topic in (("left", args.left_image_topic), ("wrist", args.wrist_image_topic)):
            self.create_subscription(Image, topic, functools.partial(self.image_cb, key), qos_profile_sensor_data)
        # Keep measured arm and gripper state separate from merged URDF/mimic
        # streams; merged values must not overwrite dedicated driver feedback.
        self.create_subscription(
            JointState, "/franka/joint_states", self.arm_joint_cb, qos_profile_sensor_data)
        self.create_subscription(
            JointState, "/fr3_gripper/franka_gripper/joint_states",
            self.gripper_joint_cb, qos_profile_sensor_data)
        self.create_subscription(DiagnosticArray, "/pi05/direct_executor/status", self.executor_status_cb, 10)
        if args.execute:
            self.publisher = self.create_publisher(JointJog, "/pi05/direct_joint_velocity_cmd", 10)
            if args.enable_gripper:
                self.move_client = ActionClient(self, Move, "/fr3_gripper/franka_gripper/move")
                self.grasp_client = ActionClient(self, Grasp, "/fr3_gripper/franka_gripper/grasp")
        self.create_timer(0.02, self.policy_tick)
        self.create_timer(1.0 / args.action_hz, self.action_tick)
        self.get_logger().warning(
            f"mode={'EXECUTE' if args.execute else 'DRY-RUN'} server={args.server_host}:{args.server_port} "
            f"shape={ACTION_SHAPE} prediction={args.prediction_horizon} execute={args.execute_horizon} "
            f"velocity_scale={args.velocity_scale:.3f} gripper={args.enable_gripper} metadata={self.policy.metadata}")
        if not args.execute: self.get_logger().warning("dry-run: JointJog publisher NOT created")

    def arm(self) -> None:
        if not self.args.execute: return
        deadline = time.monotonic() + 15
        while self.count_subscribers("/pi05/direct_joint_velocity_cmd") != 1 and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.1)
        if self.count_subscribers("/pi05/direct_joint_velocity_cmd") != 1:
            raise RuntimeError("expected exactly one direct executor command subscriber")
        if self.args.enable_gripper:
            if not self.move_client.wait_for_server(timeout_sec=20) or not self.grasp_client.wait_for_server(timeout_sec=20):
                raise RuntimeError("gripper action server unavailable")
            deadline = time.monotonic() + 10
            requested_at = time.monotonic()
            while (len(self.fingers) < 2 or self.gripper_time <= requested_at) and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=.1)
            if len(self.fingers) < 2 or self.gripper_time <= requested_at:
                raise RuntimeError("fresh complete gripper joint feedback unavailable")
            width = sum(self.fingers[name] for name in ("fr3_finger_joint1", "fr3_finger_joint2"))
            tolerance = self.args.gripper_open_tolerance
            raw_open = self.args.gripper_feedback_open_width
            standard_open = (
                self.args.gripper_open_width - tolerance
                <= width
                <= self.args.gripper_max_plausible_width + tolerance
            )
            if standard_open:
                self.gripper_feedback_upper_reference = self.args.gripper_max_plausible_width
            error = self.gripper_feedback_error()
            if error:
                raise RuntimeError(error + "; run ./homing.sh and restart")
            if raw_open > self.args.gripper_max_plausible_width and width >= raw_open - tolerance:
                coordinate = "raw"
                self.gripper_command_open_width = raw_open
                self.gripper_feedback_open_width = raw_open
            elif standard_open:
                coordinate = "standard"
                self.gripper_command_open_width = self.args.gripper_open_width
                self.gripper_feedback_open_width = self.args.gripper_open_width
            else:
                if REPLAY_MODE:
                    coordinate = "standard"
                    self.gripper_command_open_width = width
                    self.gripper_feedback_open_width = width
                    self.get_logger().warning(
                        f"replay: gripper not fully open at startup (width={width:.4f}m); "
                        "using the current width as the open reference.")
                else:
                    raise RuntimeError(
                        f"gripper is not fully open at startup: width={width:.4f}m; "
                        "run ./homing.sh and restart")
            self.gripper_feedback_upper_reference = (
                self.args.gripper_max_plausible_width if coordinate == "standard" else raw_open
            )
            self.last_gripper_closed = False
            self.get_logger().info(
                f"initialized gripper state from feedback: width={width:.4f}m "
                f"closed={self.last_gripper_closed} "
                f"coordinate={coordinate} command_open={self.gripper_command_open_width:.4f}m "
                f"feedback_open={self.gripper_feedback_open_width:.4f}m "
                f"feedback_closed={self.args.gripper_feedback_closed_width:.4f}m")
        if self.fault:
            raise RuntimeError("executor faulted during initialization")
        self.startup_ready = True

    def image_cb(self, key: str, message: Image) -> None:
        try:
            image = cv2.cvtColor(self.bridge.imgmsg_to_cv2(message, "bgr8"), cv2.COLOR_BGR2RGB)
            if image.shape[:2] != (480, 640): image = cv2.resize(image, (640, 480), interpolation=cv2.INTER_AREA)
            self.images[key] = np.ascontiguousarray(image, dtype=np.uint8); self.image_times[key] = time.monotonic()
        except Exception as error:
            self.get_logger().warning(f"cannot decode {key} image: {error}", throttle_duration_sec=2)

    def arm_joint_cb(self, message: JointState) -> None:
        values = dict(zip(message.name, message.position)); now = time.monotonic()
        if all(name in values for name in JOINT_NAMES):
            self.joints = {name: float(values[name]) for name in JOINT_NAMES}; self.joint_time = now

    def gripper_joint_cb(self, message: JointState) -> None:
        values = dict(zip(message.name, message.position)); now = time.monotonic()
        names = ("fr3_finger_joint1", "fr3_finger_joint2")
        if all(name in values for name in names):
            self.fingers = {name: float(values[name]) for name in names}
            self.gripper_time = now

    def gripper_feedback_error(self) -> Optional[str]:
        values = [self.fingers[name] for name in ("fr3_finger_joint1", "fr3_finger_joint2")]
        if not all(np.isfinite(value) for value in values):
            return "non-finite gripper feedback"
        width = sum(values)
        configured_open = getattr(
            self.args, "gripper_feedback_open_width",
            getattr(self.args, "gripper_open_width", .08))
        open_width = getattr(self, "gripper_feedback_open_width", configured_open)
        closed_width = getattr(
            self.args, "gripper_feedback_closed_width",
            getattr(self.args, "gripper_closed_width", 0.0))
        tolerance = getattr(self.args, "gripper_open_tolerance", .005)
        if width < closed_width - tolerance:
            return f"gripper feedback below calibrated range: {width:.4f}m"
        upper_reference = getattr(self, "gripper_feedback_upper_reference", open_width)
        if width > upper_reference + tolerance:
            return f"gripper feedback above calibrated range: {width:.4f}m"
        return None

    def executor_status_cb(self, message: DiagnosticArray) -> None:
        for status in message.status:
            if status.name == "pi05_direct_velocity_executor" and status.level == DiagnosticStatus.ERROR:
                self.latch(f"direct executor fault: {status.message}")
                return

    def observation(self) -> Optional[Dict[str, Any]]:
        now = time.monotonic()
        if self.args.ignore_images or REPLAY_MODE:
            # dataset replay has no cameras: keep zero images with fresh stamps
            if getattr(self, "_zero_images", None) is None:
                self._zero_images = {key: np.zeros((256, 256, 3), np.uint8) for key in ("left", "wrist")}
            self.images = self._zero_images
            self.image_times = {"left": now, "wrist": now}
        if REPLAY_MODE:
            # dataset replay: policy input is ignored, never block on sensors
            return {
                "observation/exterior_image_1_left": self.images["left"].copy(),
                "observation/wrist_image_left": self.images["wrist"].copy(),
                "observation/joint_position": np.zeros(7, np.float32),
                "observation/gripper_position": np.zeros(1, np.float32),
                "prompt": self.args.instruction,
            }
        if set(self.images) != {"left", "wrist"}:
            self.observation_blocker = "missing camera images: " + ", ".join(sorted({"left", "wrist"} - set(self.images)))
            return None
        if len(self.joints) != 7:
            self.observation_blocker = "missing seven-joint feedback on /franka/joint_states"
            return None
        stamps = [self.image_times["left"], self.image_times["wrist"], self.joint_time]
        if self.args.enable_gripper:
            if not self.fingers:
                self.observation_blocker = "missing dedicated gripper feedback"
                return None
            stamps.append(self.gripper_time)
        # RTC observes while a chunk is still running, so the freshness gate
        # only applies to the serial loop that waits between chunks.
        fresh_after = 0.0 if self.chunk_mode() == "rtc" else self.need_fresh_after
        if min(stamps) <= fresh_after or now - min(stamps) > self.args.max_observation_age:
            self.observation_blocker = (
                f"waiting for fresh feedback/images: joint_age={now-self.joint_time:.2f}s "
                f"gripper_age={now-self.gripper_time:.2f}s "
                f"left_age={now-self.image_times['left']:.2f}s wrist_age={now-self.image_times['wrist']:.2f}s")
            return None
        if abs(self.image_times["left"] - self.image_times["wrist"]) > self.args.max_camera_skew:
            self.observation_blocker = "camera streams exceed synchronization tolerance"
            return None
        if max(abs(self.joint_time - self.image_times[key]) for key in ("left", "wrist")) > self.args.max_state_image_skew:
            self.observation_blocker = "joint and camera timestamps exceed synchronization tolerance"
            return None
        if self.fingers:
            width = sum(self.fingers.get(name, 0.0) for name in ("fr3_finger_joint1", "fr3_finger_joint2"))
        else: width = .08
        return {"observation/exterior_image_1_left": self.images["left"].copy(),
                "observation/wrist_image_left": self.images["wrist"].copy(),
                "observation/joint_position": np.array([self.joints[name] for name in JOINT_NAMES], np.float32),
                "observation/gripper_position": np.array([closedness_from_width(
                    width, getattr(self, "gripper_feedback_open_width", self.args.gripper_feedback_open_width),
                    self.args.gripper_feedback_closed_width
                )], np.float32),
                "prompt": self.args.instruction}

    def chunk_mode(self) -> str:
        return "serial" if self.tail_mode else getattr(self.args, "chunk_mode", "serial")

    def accept_chunk(self, chunk: Any, latency: float) -> None:
        if self.chunk_mode() != "rtc":
            self.queue.replace(chunk)
            return
        rows = validate_action_chunk(chunk)
        # rows[0] belongs to the step the observation was taken at; drop the
        # steps that already ran while inference was in flight.
        skipped = min(max(0, self.executed - self.inference_obs_step), max(0, len(rows) - 1))
        rows = rows[skipped:]
        remaining = self.args.execute_horizon
        if self.args.max_actions > 0:
            remaining = min(remaining, max(1, self.args.max_actions - self.executed))
        rows = rows[:remaining]
        queued = len(self.queue)
        if queued:
            blended = self.queue.blend(rows, getattr(self.args, "rtc_blend_steps", 4))
            self.log("rtc_handover", skipped=skipped, blended=blended, latency=latency,
                     queued_before=queued, actions_after=len(self.queue))
            self.get_logger().info(
                f"RTC hand-over: skipped={skipped} blended={blended} latency={latency:.3f}s "
                f"queue={queued}->{len(self.queue)}")
        else:
            self.queue.replace_rows(rows)
            self.log("rtc_starved_fill", skipped=skipped, latency=latency, actions_after=len(self.queue))

    def policy_tick(self) -> None:
        if not self.startup_ready or self.finished or self.fault: return
        if self.gripper_verification is not None:
            self.verify_gripper_result()
        if self.fault or self.gripper_busy: return
        now = time.monotonic()
        if self.future is not None:
            if not self.future.done():
                if now - self.inference_started > self.args.max_policy_latency: self.latch("policy latency timeout")
                return
            future, self.future = self.future, None
            try: chunk = future.result()
            except Exception as error: self.latch(f"policy inference failed: {error}"); return
            latency = now - self.inference_started
            self.latency_estimate = latency if not self.latency_estimate else 0.5 * (self.latency_estimate + latency)
            if self.args.execute:
                # Replacement, never append. Limit the last chunk to the remaining action budget.
                self.accept_chunk(chunk, latency)
            else:
                decoded = np.vstack([decode_droid_action(row)[0] * self.args.velocity_scale
                                     for row in chunk[:self.args.execute_horizon]])
                self.log("dry_run", chunk=chunk.tolist(), decoded_qdot_rad_s=decoded.tolist(),
                         policy_latency=latency, robot_command_sent=False)
                self.get_logger().info(f"dry-run validated {chunk.shape}; decoded peak={np.max(np.abs(decoded)):.4f} rad/s")
                self.finished = True
            return
        if self.args.execute and self.executed >= self.args.max_actions: return
        if self.args.execute and self.chunk_mode() == "rtc":
            # Submit early enough that the answer lands before the queue drains,
            # then blend the overlap instead of stopping at the chunk boundary.
            lead = int(math.ceil(self.latency_estimate * self.args.action_hz)) + getattr(self.args, "rtc_blend_steps", 4)
            if len(self.queue) > max(1, lead): return
        elif self.args.execute and len(self.queue): return
        observation = self.observation()
        if observation is not None:
            self.observation_wait_started = None
            self.inference_obs_step = self.executed
            self.inference_started = now; self.future = self.pool.submit(self.policy.infer, observation)
        else:
            if self.observation_wait_started is None:
                self.observation_wait_started = now
            elapsed = now - self.observation_wait_started
            if elapsed >= 2 and now - self.observation_warned_at >= 2:
                self.get_logger().warning(f"Waiting for observations ({elapsed:.1f}s): {self.observation_blocker}")
                self.observation_warned_at = now
            if self.args.max_observation_wait > 0 and elapsed >= self.args.max_observation_wait:
                self.latch(f"observation wait timeout: {self.observation_blocker}")

    def action_tick(self) -> None:
        if not self.startup_ready or not self.args.execute or self.finished or self.fault: return
        if self.gripper_busy:
            # Gripper goals block the 15 Hz action stream for seconds. Keep an
            # explicit zero-velocity command flowing so the 1 kHz executor
            # watchdog never supervises a silent nonzero command.
            if time.monotonic() - self.last_stop_at >= 0.05: self.stop_command()
            return
        if self.args.enable_gripper:
            error = self.gripper_feedback_error()
            if error:
                self.latch(error + "; run ./homing.sh and restart")
                return
        if self.executed >= self.args.max_actions:
            self.stop_command(); self.log("complete", actions_executed=self.executed, stop_requested=True)
            self.finished = True
            self.get_logger().warning("maximum action count reached; stop requested")
            return
        if not len(self.queue):
            # This callback is itself the next 15 Hz boundary after the last
            # action. Send the explicit stop unconditionally: a timer callback
            # can arrive a fraction early, and waiting for another tick would
            # exceed the executor's 300 ms nonzero-command watchdog.
            if time.monotonic() - self.last_stop_at >= 0.05:
                self.stop_command()
                if self.last_publish:
                    self.log("chunk_stop", actions_executed=self.executed, stop_requested=True)
                self.last_publish = 0.0
            return
        action = self.queue.pop(); velocity, closedness = decode_droid_action(action)
        velocity *= self.args.velocity_scale
        command = JointJog(); command.header.stamp = self.get_clock().now().to_msg()
        command.joint_names = list(JOINT_NAMES); command.velocities = velocity.tolist(); command.duration = 1 / self.args.action_hz
        self.publisher.publish(command); self.executed += 1; self.last_publish = time.monotonic()
        if not len(self.queue):
            # The next chunk must be based on observations captured after this
            # final action has had its full policy interval to execute.
            self.need_fresh_after = max(
                self.need_fresh_after, self.last_publish + 1 / self.args.action_hz)
        self.log("action", action_index=self.executed, policy_action_droid=action.tolist(),
                 decoded_qdot_rad_s=velocity.tolist(), gripper_closedness=closedness)
        if self.args.enable_gripper: self.maybe_gripper(closedness)

    def maybe_gripper(self, closedness: float) -> None:
        close = closedness >= self.args.gripper_close_threshold if self.last_gripper_closed is not True else closedness > self.args.gripper_open_threshold
        if close == self.last_gripper_closed:
            self.gripper_candidate_closed = None
            self.gripper_candidate_count = 0
            return
        if close != self.gripper_candidate_closed:
            self.gripper_candidate_closed = close
            self.gripper_candidate_count = 1
        else:
            self.gripper_candidate_count += 1
        if self.gripper_candidate_count < self.args.gripper_transition_min_frames:
            return
        self.gripper_candidate_closed = None
        self.gripper_candidate_count = 0
        # 暂停手臂并等待夹爪动作完成，但保留模型已经输出的当前 16 步动作块。
        # 之前这里清空队列并立即重新推理，实测会让 close 后的新首步马上输出
        # open，形成约 0.5 秒一次的反复开合，夹爪无法持续夹持。
        self.stop_command(); self.gripper_busy = True
        self.pending_gripper_closed = close
        # DROID 的最后一维只作为带滞回的开/关状态使用，不把过渡值线性
        # 换算成物理宽度。现场的 0.649 曾被错误换算成 94.6 mm，导致
        # Franka 未在该宽度检测到物体并中止抓取。
        target_width = (
            self.args.gripper_closed_width if close
            else getattr(self, "gripper_command_open_width", self.args.gripper_open_width))
        if close:
            self.gripper_close_count += 1
            if (self.args.tail_after_closes > 0 and not self.tail_mode
                    and self.gripper_close_count >= self.args.tail_after_closes):
                self.tail_mode = True
                self.queue = RecedingHorizonBuffer(self.args.prediction_horizon)
                self.log("tail_mode", closes=self.gripper_close_count,
                         execute_horizon=self.args.prediction_horizon)
                self.get_logger().warning(
                    f"tail mode ON after {self.gripper_close_count} gripper closes: "
                    f"full {self.args.prediction_horizon}-step chunks, no early replanning")
            goal = Grasp.Goal(); goal.width = target_width; goal.speed = self.args.gripper_speed
            goal.force = self.args.gripper_force
            goal.epsilon.inner = self.args.gripper_epsilon_inner
            goal.epsilon.outer = self.args.gripper_epsilon_outer
            future = self.grasp_client.send_goal_async(goal)
            self.get_logger().warning(
                f"gripper CLOSE requested: width={goal.width:.4f}m "
                f"force={goal.force:.1f}N closedness={closedness:.4f}")
        else:
            goal = Move.Goal(); goal.width = target_width; goal.speed = self.args.gripper_speed
            future = self.move_client.send_goal_async(goal)
            self.get_logger().info(
                f"gripper OPEN requested: width={goal.width:.4f}m closedness={closedness:.4f}")
        future.add_done_callback(self.gripper_goal)

    def gripper_goal(self, future) -> None:
        try: handle = future.result()
        except Exception as error: self.latch(f"gripper request failed: {error}"); return
        if not handle.accepted: self.latch("gripper goal rejected"); return
        handle.get_result_async().add_done_callback(self.gripper_result)

    def gripper_result(self, future) -> None:
        try: result = future.result().result
        except Exception as error: self.latch(f"gripper action failed: {error}"); return
        error_text = str(result.error).strip()
        if not result.success and (self.pending_gripper_closed is not True or error_text):
            self.latch(f"gripper action reported failure: {error_text or 'unspecified hardware failure'}")
            return
        # Action completion can arrive before the next JointState callback.
        # Keep the arm stopped until new, settled driver feedback is received.
        self.gripper_verification = (time.monotonic(), result)

    def verify_gripper_result(self) -> None:
        completed_at, result = self.gripper_verification
        now = time.monotonic()
        if now - completed_at > self.args.gripper_verify_timeout:
            self.latch("gripper action finished but fresh feedback or enabled width confirmation timed out")
            return
        if self.gripper_time <= completed_at + 0.2 or now - self.gripper_time > 0.5:
            return
        error = self.gripper_feedback_error()
        if error:
            self.latch(error + "; run ./homing.sh and restart")
            return
        width = sum(self.fingers.get(name, 0.0) for name in ("fr3_finger_joint1", "fr3_finger_joint2"))
        unconfirmed_close = (
            not result.success and self.pending_gripper_closed is True
            and not str(result.error).strip() and not self.args.gripper_require_grasp_success)
        if not result.success and not unconfirmed_close:
            error_text = str(result.error).strip()
            # libfranka reports an ordinary empty grasp as success=false with
            # an empty error string.  This is a task-level miss, not a hardware
            # fault: stop the stale chunk and replan from fresh observations.
            if self.pending_gripper_closed is True and not error_text:
                self.last_gripper_closed = closedness_from_width(
                    width, self.args.gripper_feedback_open_width, self.args.gripper_feedback_closed_width
                ) >= self.args.gripper_close_threshold
                self.gripper_busy = False; self.pending_gripper_closed = None
                self.gripper_verification = None
                self.queue.clear_for_gripper()
                self.need_fresh_after = max(self.need_fresh_after, time.monotonic())
                self.log("gripper_miss", measured_width=width, recovery="fresh_replan")
                self.get_logger().warning(
                    f"gripper grasp missed object; measured width={width:.4f}m; "
                    "discarding stale actions and replanning")
                return
            self.latch(f"gripper action reported failure: {error_text or 'unspecified hardware failure'}")
            return
        if self.pending_gripper_closed is False and self.args.gripper_verify_open_width:
            minimum_open_width = (
                getattr(self, "gripper_feedback_open_width", self.args.gripper_feedback_open_width)
                - self.args.gripper_open_tolerance)
            if width < minimum_open_width:
                return
        self.last_gripper_closed = self.pending_gripper_closed; self.gripper_busy = False
        self.gripper_verification = None
        self.pending_gripper_closed = None
        if unconfirmed_close:
            self.log("gripper_close_completed", grasp_confirmed=False, measured_width=width,
                     remaining_actions=len(self.queue))
            self.get_logger().info(
                "gripper CLOSE command completed; grasp-success check disabled; "
                f"continuing {len(self.queue)} remaining actions in current chunk")
            return
        self.get_logger().warning(
            f"gripper {'CLOSE' if self.last_gripper_closed else 'OPEN'} command completed; "
            f"measured width={width:.4f}m; "
            f"open_width_check={'enabled' if self.args.gripper_verify_open_width else 'disabled'}; "
            f"continuing {len(self.queue)} remaining actions in current chunk")

    def stop_command(self) -> None:
        if self.publisher is None or not self.context.ok(): return
        try:
            command = JointJog(); command.header.stamp = self.get_clock().now().to_msg()
            command.joint_names = list(JOINT_NAMES); command.velocities = [0.0] * 7; command.duration = 1 / self.args.action_hz
            self.publisher.publish(command)
            self.last_stop_at = time.monotonic()
        except RCLError:
            # SIGINT can invalidate the context between the check and publish.
            # An error while ROS is still alive must remain visible.
            if self.context.ok(): raise

    def latch(self, reason: str) -> None:
        if self.fault: return
        self.fault = True; self.queue.clear_for_gripper(); self.stop_command()
        self.get_logger().error(f"FAULT LATCHED: {reason}; restart required")

    def log(self, event: str, **fields: Any) -> None:
        if self.log_file:
            self.log_file.write(json.dumps({"monotonic_s": time.monotonic(), "event": event, **fields}) + "\n")

    def destroy_node(self):
        try:
            if self.args.execute and self.context.ok():
                for _ in range(4):
                    if not self.context.ok(): break
                    self.stop_command(); time.sleep(.01)
        finally:
            self.pool.shutdown(wait=False, cancel_futures=True)
            try:
                self.policy.close()
            finally:
                if self.log_file: self.log_file.close()
                destroyed = super().destroy_node()
        return destroyed


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--server-host", default="10.24.116.66"); parser.add_argument("--server-port", type=int, default=8094)
    parser.add_argument("--instruction", default="put the red test tube into the red basket")
    parser.add_argument("--left-image-topic", default="/camera_left/image_rect")
    parser.add_argument("--ignore-images", action="store_true",
                        help="dataset replay: ignore camera topics, feed zero images")
    parser.add_argument("--wrist-image-topic", default="/camera/camera_front/color/image_raw")
    parser.add_argument("--action-hz", type=float, default=15.0)
    parser.add_argument("--prediction-horizon", type=int, default=16)
    parser.add_argument("--execute-horizon", type=int, default=4)
    parser.add_argument("--velocity-scale", type=float, default=1.0)
    parser.add_argument("--max-actions", type=int, default=60); parser.add_argument("--max-policy-latency", type=float, default=10.0)
    parser.add_argument("--max-observation-age", type=float, default=.5); parser.add_argument("--max-camera-skew", type=float, default=.15)
    parser.add_argument("--max-state-image-skew", type=float, default=.15); parser.add_argument("--enable-gripper", action="store_true")
    parser.add_argument("--max-observation-wait", type=float, default=0,
                        help="stop after this many seconds without usable observations (0 disables)")
    parser.add_argument("--gripper-open-width", type=float, default=.07)
    parser.add_argument("--gripper-closed-width", type=float, default=0.0)
    parser.add_argument("--gripper-feedback-open-width", type=float, default=None,
                        help="measured total finger width at full opening; defaults to command open width")
    parser.add_argument("--gripper-feedback-closed-width", type=float, default=None,
                        help="measured total finger width when closed; defaults to command closed width")
    parser.add_argument("--gripper-epsilon-inner", type=float, default=.01)
    parser.add_argument("--gripper-epsilon-outer", type=float, default=.01)
    parser.add_argument("--gripper-open-tolerance", type=float, default=.005)
    parser.add_argument("--gripper-verify-open-width", type=int, choices=(0, 1), default=1,
                        help="0: accept successful Move after fresh feedback without checking its width")
    parser.add_argument("--gripper-max-plausible-width", type=float, default=.085)
    parser.add_argument("--gripper-require-grasp-success", type=int, choices=(0, 1), default=1,
                        help="0: continue the current chunk after an unsuccessful Grasp with no hardware error")
    parser.add_argument("--gripper-verify-timeout", type=float, default=2.0)
    parser.add_argument("--gripper-open-threshold", type=float, default=.4); parser.add_argument("--gripper-close-threshold", type=float, default=.6)
    parser.add_argument("--gripper-transition-min-frames", type=int, default=4,
                        help="require this many consecutive policy frames before changing gripper state")
    parser.add_argument("--gripper-speed", type=float, default=.04); parser.add_argument("--gripper-force", type=float, default=10.)
    parser.add_argument("--tail-after-closes", type=int,
                        default=int(os.environ.get("PI05_DIRECT_TAIL_AFTER_CLOSES", "0")),
                        help="after this many gripper closes execute whole prediction chunks without early replanning; 0 disables")
    parser.add_argument("--chunk-mode", choices=("serial", "rtc"), default="serial",
                        help="serial stops between chunks; rtc observes early and blends the hand-over")
    parser.add_argument("--rtc-blend-steps", type=int, default=4,
                        help="actions cross-faded when an RTC chunk overlaps the running one")
    parser.add_argument("--jsonl-log", default=""); parser.add_argument("--execute", action="store_true")
    parser.add_argument("--confirm-real-robot", default="")
    args = parser.parse_args()
    # Sensor endpoints and motion targets can use different width scales.
    if args.gripper_feedback_open_width is None:
        args.gripper_feedback_open_width = args.gripper_open_width
    if args.gripper_feedback_closed_width is None:
        args.gripper_feedback_closed_width = args.gripper_closed_width
    if (not np.isfinite(args.gripper_feedback_open_width)
            or not np.isfinite(args.gripper_feedback_closed_width)
            or args.gripper_feedback_open_width <= args.gripper_feedback_closed_width):
        parser.error("gripper feedback widths must be finite with closed < open")
    if not 1 <= args.prediction_horizon <= ACTION_SHAPE[0]:
        parser.error(f"prediction-horizon must be in [1, {ACTION_SHAPE[0]}]")
    if not 1 <= args.execute_horizon <= args.prediction_horizon:
        parser.error("execute-horizon must be in [1, prediction-horizon]")
    if not np.isfinite(args.velocity_scale) or not 0 < args.velocity_scale <= 1:
        parser.error("velocity-scale must be finite and in (0, 1]")
    if args.tail_after_closes < 0:
        parser.error("tail-after-closes must be >= 0")
    if not 1 <= args.rtc_blend_steps <= args.execute_horizon:
        parser.error("rtc-blend-steps must be in [1, execute-horizon]")
    if not 1 <= args.max_actions <= 3000: parser.error("max-actions must be in [1, 3000]")
    if not np.isfinite(args.max_observation_wait) or args.max_observation_wait < 0:
        parser.error("max-observation-wait must be finite and >= 0")
    if not 0 < args.gripper_speed <= .05: parser.error("gripper-speed must be in (0, 0.05]")
    if not 1 <= args.gripper_force <= 30: parser.error("gripper-force must be in [1, 30] N")
    if not 0 <= args.gripper_closed_width < args.gripper_open_width <= .08:
        parser.error("gripper widths must satisfy 0 <= closed < open <= 0.08 m after homing")
    if not 0 <= args.gripper_epsilon_inner <= .2 or not 0 <= args.gripper_epsilon_outer <= .2:
        parser.error("gripper epsilon values must be in [0, 0.2] m")
    if not 0 <= args.gripper_open_tolerance < args.gripper_open_width - args.gripper_closed_width:
        parser.error("gripper open tolerance must keep accepted open width above closed width")
    if not args.gripper_open_width <= args.gripper_max_plausible_width <= .1:
        parser.error("gripper max plausible width must cover open width and be <= 0.1 m")
    if not 0.2 < args.gripper_verify_timeout <= 10:
        parser.error("gripper verify timeout must be in (0.2, 10] seconds")
    if not 1 <= args.gripper_transition_min_frames <= ACTION_SHAPE[0]:
        parser.error(f"gripper-transition-min-frames must be in [1, {ACTION_SHAPE[0]}]")
    if args.execute and args.confirm_real_robot != "DIRECT_JOINT_VELOCITY_PI05": parser.error("execute requires exact direct-flow confirmation token")
    return args


def main() -> None:
    args = parse_args(); rclpy.init(); node = None; interrupted = False
    try:
        node = DirectAdapter(args)
        node.arm()
        while rclpy.ok() and not node.finished and not node.fault: rclpy.spin_once(node, timeout_sec=.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        interrupted = True
    finally:
        try:
            if node is not None: node.destroy_node()
        finally:
            rclpy.try_shutdown()
    if node is not None and node.fault:
        raise SystemExit(1)
    if interrupted:
        raise SystemExit(130)


if __name__ == "__main__": main()
