"""Galaxis PICO 4 Ultra controller for the AgiBot G2 GDK."""

from __future__ import annotations

import argparse
import importlib
import json
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from galaxis_pico_g2_teleop.common.pico_client import PicoClient, PicoFrame
from galaxis_pico_g2_teleop.utils.geometry import (
    Pose,
    is_valid_xr_pose,
    normalize_quaternion,
    pose_from_xr,
    quaternion_conjugate,
    quaternion_multiply,
    rate_limit_pose,
    scale_rotation,
    transform_pose,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CONFIG = REPO_ROOT / "config" / "g2_teleop.json"


class TeleopSafetyError(RuntimeError):
    pass


@dataclass(frozen=True)
class TeleopConfig:
    position_matrix: np.ndarray
    orientation_matrix: np.ndarray
    orientation_axis_signs: np.ndarray
    position_scale: float
    orientation_scale: float
    max_rotation_rad: float
    max_linear_speed: float
    max_angular_speed: float
    position_deadband_m: float
    angular_deadband_rad: float
    grip_threshold: float
    tracking_timeout_s: float
    control_rate_hz: float
    command_lifetime_s: float
    status_check_interval_s: float
    left_frame: str
    right_frame: str
    accepted_modes: tuple[int, ...]
    dry_left_pose: Pose
    dry_right_pose: Pose
    gripper: "GripperConfig"


@dataclass(frozen=True)
class GripperConfig:
    left_group: str
    right_group: str
    target_type: str
    open_position: float
    closed_position: float
    position_epsilon: float
    arm_quiet_time_s: float
    arm_resume_delay_s: float


def _positive(value: Any, name: str) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be a number") from exc
    if not math.isfinite(number) or number <= 0.0:
        raise ValueError(f"{name} must be positive")
    return number


def _nonnegative(value: Any, name: str) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be a number") from exc
    if not math.isfinite(number) or number < 0.0:
        raise ValueError(f"{name} must be non-negative")
    return number


def _matrix(value: Any, name: str, require_proper: bool) -> np.ndarray:
    matrix = np.asarray(value, dtype=float)
    if matrix.shape != (3, 3) or not np.all(np.isfinite(matrix)):
        raise ValueError(f"{name} must be a finite 3x3 matrix")
    if not np.allclose(matrix @ matrix.T, np.eye(3), atol=1e-6):
        raise ValueError(f"{name} must be orthonormal")
    if require_proper and not math.isclose(float(np.linalg.det(matrix)), 1.0, abs_tol=1e-6):
        raise ValueError(f"{name} must have determinant +1")
    return matrix


def _pose(value: Any, name: str) -> Pose:
    if not isinstance(value, dict):
        raise ValueError(f"{name} must be an object")
    position = np.asarray(value.get("position"), dtype=float)
    orientation = np.asarray(value.get("rotation_xyzw"), dtype=float)
    if position.shape != (3,) or not np.all(np.isfinite(position)):
        raise ValueError(f"{name}.position must contain three finite values")
    return Pose(position, normalize_quaternion(orientation))


def load_config(path: Path) -> TeleopConfig:
    with path.open("r", encoding="utf-8") as file:
        raw = json.load(file)
    mapping = raw["mapping"]
    safety = raw["safety"]
    robot = raw["robot"]
    grip_threshold = float(safety.get("grip_threshold", 0.85))
    if not 0.0 < grip_threshold <= 1.0:
        raise ValueError("safety.grip_threshold must be in (0, 1]")
    control_rate = _positive(robot.get("control_rate_hz", 50.0), "robot.control_rate_hz")
    lifetime = _positive(robot.get("command_lifetime_s", 0.06), "robot.command_lifetime_s")
    if lifetime <= 1.0 / control_rate:
        raise ValueError("robot.command_lifetime_s must exceed one control period")
    signs = np.asarray(mapping.get("orientation_axis_signs", [1, 1, 1]), dtype=float)
    if signs.shape != (3,) or not set(signs.tolist()).issubset({-1.0, 1.0}):
        raise ValueError("mapping.orientation_axis_signs must contain three +/-1 values")
    accepted_modes = tuple(int(value) for value in robot.get("accepted_start_modes", [0, 5]))
    if not accepted_modes:
        raise ValueError("robot.accepted_start_modes cannot be empty")
    gripper_raw = raw.get("gripper", {})
    gripper = GripperConfig(
        left_group=str(gripper_raw.get("left_group", "left_tool")),
        right_group=str(gripper_raw.get("right_group", "right_tool")),
        target_type=str(gripper_raw.get("target_type", "omnipicker")),
        open_position=float(gripper_raw.get("open_position", 0.0)),
        closed_position=float(gripper_raw.get("closed_position", -0.785)),
        position_epsilon=_positive(gripper_raw.get("position_epsilon", 0.01), "gripper.position_epsilon"),
        arm_quiet_time_s=_positive(gripper_raw.get("arm_quiet_time_s", 0.10), "gripper.arm_quiet_time_s"),
        arm_resume_delay_s=_positive(gripper_raw.get("arm_resume_delay_s", 0.25), "gripper.arm_resume_delay_s"),
    )
    if not all(math.isfinite(value) for value in (gripper.open_position, gripper.closed_position)):
        raise ValueError("gripper open_position and closed_position must be finite")
    if not gripper.left_group or not gripper.right_group or not gripper.target_type:
        raise ValueError("gripper group names and target_type cannot be empty")
    if gripper.arm_quiet_time_s <= lifetime:
        raise ValueError("gripper.arm_quiet_time_s must exceed robot.command_lifetime_s")
    return TeleopConfig(
        position_matrix=_matrix(mapping["coordinate_matrix"], "mapping.coordinate_matrix", False),
        orientation_matrix=_matrix(mapping["orientation_coordinate_matrix"], "mapping.orientation_coordinate_matrix", True),
        orientation_axis_signs=signs,
        position_scale=_positive(mapping.get("position_scale", 1.0), "mapping.position_scale"),
        orientation_scale=_positive(mapping.get("orientation_scale", 1.0), "mapping.orientation_scale"),
        max_rotation_rad=math.radians(_positive(mapping.get("max_rotation_deg", 90.0), "mapping.max_rotation_deg")),
        max_linear_speed=_positive(mapping.get("max_linear_speed_m_s", 0.15), "mapping.max_linear_speed_m_s"),
        max_angular_speed=math.radians(_positive(mapping.get("max_angular_speed_deg_s", 90.0), "mapping.max_angular_speed_deg_s")),
        position_deadband_m=_nonnegative(mapping.get("position_deadband_m", 0.006), "mapping.position_deadband_m"),
        angular_deadband_rad=math.radians(_nonnegative(mapping.get("angular_deadband_deg", 2.0), "mapping.angular_deadband_deg")),
        grip_threshold=grip_threshold,
        tracking_timeout_s=_positive(safety.get("tracking_timeout_s", 0.2), "safety.tracking_timeout_s"),
        control_rate_hz=control_rate,
        command_lifetime_s=lifetime,
        status_check_interval_s=_positive(safety.get("status_check_interval_s", 1.0), "safety.status_check_interval_s"),
        left_frame=str(robot.get("left_frame", "arm_l_end_link")),
        right_frame=str(robot.get("right_frame", "arm_r_end_link")),
        accepted_modes=accepted_modes,
        dry_left_pose=_pose(robot["dry_run_left_pose"], "robot.dry_run_left_pose"),
        dry_right_pose=_pose(robot["dry_run_right_pose"], "robot.dry_run_right_pose"),
        gripper=gripper,
    )


@dataclass
class DualArmPose:
    left: Pose
    right: Pose


@dataclass
class _ArmReference:
    controller: Pose
    robot: Pose
    previous: Pose


class RelativeArmMapper:
    def __init__(self, config: TeleopConfig) -> None:
        self.config = config
        self.reference: _ArmReference | None = None

    @property
    def armed(self) -> bool:
        return self.reference is not None

    def disarm(self) -> None:
        self.reference = None

    def _transform(self, pose: Pose) -> Pose:
        return transform_pose(pose, self.config.position_matrix, self.config.orientation_matrix)

    def arm(self, controller_pose: Pose, robot_pose: Pose) -> None:
        self.reference = _ArmReference(self._transform(controller_pose), robot_pose.copy(), robot_pose.copy())

    def update(self, controller_pose: Pose, dt: float) -> Pose:
        if self.reference is None:
            raise RuntimeError("arm mapper is not armed")
        current = self._transform(controller_pose)
        ref = self.reference
        requested_position = ref.robot.position + (current.position - ref.controller.position) * self.config.position_scale
        delta = quaternion_multiply(current.orientation, quaternion_conjugate(ref.controller.orientation))
        delta = normalize_quaternion(np.r_[delta[:3] * self.config.orientation_axis_signs, delta[3]])
        delta = scale_rotation(delta, self.config.orientation_scale, self.config.max_rotation_rad)
        requested = Pose(requested_position, quaternion_multiply(delta, ref.robot.orientation))
        # Hand/controller tracking has millimetre-scale jitter.  Do not turn it
        # into a continuous stream of tiny opposing robot corrections.
        if np.linalg.norm(requested.position - ref.previous.position) < self.config.position_deadband_m:
            requested.position = ref.previous.position.copy()
        orientation_dot = abs(float(np.dot(requested.orientation, ref.previous.orientation)))
        orientation_delta = 2.0 * math.acos(float(np.clip(orientation_dot, -1.0, 1.0)))
        if orientation_delta < self.config.angular_deadband_rad:
            requested.orientation = ref.previous.orientation.copy()
        target = rate_limit_pose(ref.previous, requested, dt, self.config.max_linear_speed, self.config.max_angular_speed)
        ref.previous = target
        return target


class TriggerGripperMapper:
    """Map the official controller Trigger [0, 1] to one omnipicker joint."""

    def __init__(self, config: GripperConfig) -> None:
        self.config = config
        self._last_target: float | None = None

    def prime(self, trigger: float) -> None:
        """Record the current trigger without generating a command."""
        value = min(1.0, max(0.0, float(trigger)))
        self._last_target = self.config.open_position + value * (
            self.config.closed_position - self.config.open_position
        )

    def update(self, trigger: float) -> float | None:
        value = min(1.0, max(0.0, float(trigger)))
        target = self.config.open_position + value * (self.config.closed_position - self.config.open_position)
        if self._last_target is not None and abs(target - self._last_target) < self.config.position_epsilon:
            return None
        self._last_target = target
        return target


class GripperArmInterlock:
    """Serialize incompatible GDK arm-servo and gripper-position requests."""

    def __init__(self, config: GripperConfig) -> None:
        self.config = config
        self._pending: tuple[float | None, float | None] | None = None
        self._send_at = 0.0
        self._resume_at = 0.0

    def queue(self, left: float | None, right: float | None, now: float, arm_stream_active: bool) -> None:
        if left is None and right is None:
            return
        already_pending = self._pending is not None
        previous_left, previous_right = self._pending or (None, None)
        self._pending = (
            left if left is not None else previous_left,
            right if right is not None else previous_right,
        )
        earliest = now + self.config.arm_quiet_time_s if arm_stream_active else max(now, self._resume_at)
        self._send_at = max(self._send_at, earliest) if already_pending else earliest

    def arm_stream_blocked(self, now: float) -> bool:
        return self._pending is not None or now < self._resume_at

    def take_ready(self, now: float) -> tuple[float | None, float | None] | None:
        if self._pending is None or now < self._send_at:
            return None
        request = self._pending
        self._pending = None
        self._send_at = 0.0
        self._resume_at = now + self.config.arm_resume_delay_s
        return request


class DryRunG2Driver:
    def __init__(self, config: TeleopConfig) -> None:
        self.pose = DualArmPose(config.dry_left_pose.copy(), config.dry_right_pose.copy())
        self.command_count = 0
        self.gripper_commands: list[tuple[float | None, float | None]] = []

    def open(self) -> None:
        pass

    def current_end_poses(self) -> DualArmPose:
        return DualArmPose(self.pose.left.copy(), self.pose.right.copy())

    def send(self, left: Pose | None, right: Pose | None) -> None:
        if left is not None:
            self.pose.left = left.copy()
        if right is not None:
            self.pose.right = right.copy()
        self.command_count += 1

    def send_grippers(self, left: float | None, right: float | None) -> None:
        if left is not None or right is not None:
            self.gripper_commands.append((left, right))

    def close(self) -> None:
        pass


class G2GDKDriver:
    """Lazy GDK adapter; importing this module alone never initializes GDK."""

    def __init__(self, config: TeleopConfig, gdk_module: Any | None = None) -> None:
        self.config = config
        self.gdk = gdk_module
        self.robot: Any | None = None
        self._opened = False
        self._last_health_check = 0.0

    def open(self) -> None:
        self.gdk = self.gdk or importlib.import_module("agibot_gdk")
        result = self.gdk.gdk_init()
        if result != self.gdk.GDKRes.kSuccess:
            raise RuntimeError(f"GDK initialization failed: {result}")
        try:
            self.robot = self.gdk.Robot()
            time.sleep(1.0)
            self._check_health(force=True)
            self.current_end_poses()
        except Exception:
            self.gdk.gdk_release()
            self.robot = None
            raise
        self._opened = True

    @staticmethod
    def _from_gdk(value: Any) -> Pose:
        return Pose(
            np.array([value.position.x, value.position.y, value.position.z], dtype=float),
            normalize_quaternion(np.array([value.orientation.x, value.orientation.y, value.orientation.z, value.orientation.w], dtype=float)),
        )

    def _motion_status(self) -> Any:
        if self.robot is None:
            raise RuntimeError("GDK driver is not open")
        status = self.robot.get_motion_control_status()
        if int(status.error_code) != 0:
            raise TeleopSafetyError(f"G2 motion error {status.error_code}: {status.error_msg}")
        if int(status.mode) not in self.config.accepted_modes:
            raise TeleopSafetyError(f"G2 motion mode {status.mode} is not in {self.config.accepted_modes}")
        return status

    def _check_health(self, force: bool = False) -> None:
        now = time.monotonic()
        if not force and now - self._last_health_check < self.config.status_check_interval_s:
            return
        if self.robot is None:
            raise RuntimeError("GDK driver is not open")
        state = self.robot.get_whole_body_status()
        for name in ("left_arm_error", "right_arm_error"):
            if int(state.get(name, 0)) != 0:
                raise TeleopSafetyError(f"G2 {name}={state[name]}")
        for name in ("left_arm_estop", "right_arm_estop"):
            if bool(state.get(name, False)):
                raise TeleopSafetyError(f"G2 {name} is active")
        self._motion_status()
        self._last_health_check = now

    def current_end_poses(self) -> DualArmPose:
        # Re-check arm errors/estops every time a released Grip is armed again,
        # even if no commands were sent during the inactive interval.
        self._check_health(force=True)
        status = self._motion_status()
        poses = {str(name): self._from_gdk(status.frame_poses[index]) for index, name in enumerate(status.frame_names)}
        missing = [name for name in (self.config.left_frame, self.config.right_frame) if name not in poses]
        if missing:
            raise TeleopSafetyError(f"GDK status lacks {missing}; available={sorted(poses)}")
        return DualArmPose(poses[self.config.left_frame], poses[self.config.right_frame])

    @staticmethod
    def _copy_pose(destination: Any, source: Pose) -> None:
        destination.position.x, destination.position.y, destination.position.z = source.position.tolist()
        destination.orientation.x, destination.orientation.y, destination.orientation.z, destination.orientation.w = source.orientation.tolist()

    def send(self, left: Pose | None, right: Pose | None) -> None:
        if self.robot is None or self.gdk is None or (left is None and right is None):
            if left is None and right is None:
                return
            raise RuntimeError("GDK driver is not open")
        self._check_health()
        request = self.gdk.EndEffectorPose()
        request.life_time = self.config.command_lifetime_s
        if left is not None and right is not None:
            request.group = self.gdk.EndEffectorControlGroup.kBothArms
        elif left is not None:
            request.group = self.gdk.EndEffectorControlGroup.kLeftArm
        else:
            request.group = self.gdk.EndEffectorControlGroup.kRightArm
        if left is not None:
            self._copy_pose(request.left_end_effector_pose, left)
        if right is not None:
            self._copy_pose(request.right_end_effector_pose, right)
        self.robot.end_effector_pose_control(request)

    def _send_gripper(self, group: str, position: float) -> None:
        if self.robot is None or self.gdk is None:
            raise RuntimeError("GDK driver is not open")
        request = self.gdk.JointStates()
        request.group = group
        request.target_type = self.config.gripper.target_type
        joint = self.gdk.JointState()
        joint.position = position
        request.states = [joint]
        request.nums = len(request.states)
        self.robot.move_ee_pos(request)

    def send_grippers(self, left: float | None, right: float | None) -> None:
        if left is None and right is None:
            return
        self._check_health()
        if left is not None:
            self._send_gripper(self.config.gripper.left_group, left)
        if right is not None:
            self._send_gripper(self.config.gripper.right_group, right)

    def open_grippers(self) -> None:
        """Issue the one-time safe startup posture; never used in dry-run."""
        self.send_grippers(
            self.config.gripper.open_position,
            self.config.gripper.open_position,
        )

    def close(self) -> None:
        if self.gdk is not None and self._opened:
            self.gdk.gdk_release()
        self._opened = False
        self.robot = None


class G2TeleopController:
    def __init__(
        self,
        pico_client: PicoClient,
        driver: Any,
        config: TeleopConfig,
        telemetry_hz: float = 10.0,
        show_target: bool = False,
        enable_grippers: bool = False,
    ) -> None:
        self.pico = pico_client
        self.driver = driver
        self.config = config
        self.left_mapper = RelativeArmMapper(config)
        self.right_mapper = RelativeArmMapper(config)
        self.left_gripper = TriggerGripperMapper(config.gripper)
        self.right_gripper = TriggerGripperMapper(config.gripper)
        self.telemetry_period = 1.0 / telemetry_hz
        self.show_target = show_target
        self.enable_grippers = enable_grippers
        self._last_timestamp = 0
        self._last_timestamp_advance = 0.0
        self._last_print = 0.0
        self._grippers_primed = False
        self._gripper_interlock = GripperArmInterlock(config.gripper)

    def _fresh(self, frame: PicoFrame, now: float) -> bool:
        if frame.timestamp_ns > 0 and frame.timestamp_ns != self._last_timestamp:
            self._last_timestamp = frame.timestamp_ns
            self._last_timestamp_advance = now
        return self._last_timestamp_advance > 0.0 and now - self._last_timestamp_advance <= self.config.tracking_timeout_s

    def _print(
        self,
        frame: PicoFrame,
        fresh: bool,
        left_target: Pose | None,
        right_target: Pose | None,
        force: bool = False,
    ) -> None:
        now = time.monotonic()
        if not force and now - self._last_print < self.telemetry_period:
            return
        lp = ",".join(f"{value:+.3f}" for value in frame.left_controller_pose[:3])
        rp = ",".join(f"{value:+.3f}" for value in frame.right_controller_pose[:3])
        message = (
            f"XR fresh={fresh} ts={frame.timestamp_ns} "
            f"L(pos={lp} grip={frame.left_grip:.2f} trigger={frame.left_trigger:.2f} armed={self.left_mapper.armed}) "
            f"R(pos={rp} grip={frame.right_grip:.2f} trigger={frame.right_trigger:.2f} armed={self.right_mapper.armed})"
        )
        if self.show_target:
            def target_position(target: Pose | None) -> str:
                if target is None:
                    return "-"
                return ",".join(f"{value:+.3f}" for value in target.position)

            message += f" G2_TARGET(L={target_position(left_target)} R={target_position(right_target)})"
        print(message, flush=True)
        self._last_print = now

    def run(self, duration_s: float = 0.0) -> None:
        period = 1.0 / self.config.control_rate_hz
        start = previous = next_tick = time.monotonic()
        try:
            self.driver.open()
            print("READY: squeeze each controller Grip to control the corresponding G2 arm.")
            if self.enable_grippers:
                self.driver.open_grippers()
                print("GRIPPERS ENABLED: both omnipickers were commanded open once; release then press Trigger to close.")
            while duration_s <= 0.0 or time.monotonic() - start < duration_s:
                now = time.monotonic()
                if now < next_tick:
                    time.sleep(next_tick - now)
                    now = time.monotonic()
                dt = min(0.1, max(period * 0.25, now - previous))
                previous = now
                next_tick = max(next_tick + period, now)
                frame = self.pico.read_frame()
                fresh = self._fresh(frame, now)
                left_valid = is_valid_xr_pose(frame.left_controller_pose)
                right_valid = is_valid_xr_pose(frame.right_controller_pose)
                left_enabled = fresh and left_valid and frame.left_grip >= self.config.grip_threshold
                right_enabled = fresh and right_valid and frame.right_grip >= self.config.grip_threshold

                if self.enable_grippers and fresh and not self._grippers_primed:
                    # Startup has already opened both grippers.  Establish a
                    # baseline first so a trigger held at startup cannot close.
                    self.left_gripper.prime(frame.left_trigger)
                    self.right_gripper.prime(frame.right_trigger)
                    self._grippers_primed = True
                left_gripper_target = self.left_gripper.update(frame.left_trigger) if self.enable_grippers and fresh and self._grippers_primed else None
                right_gripper_target = self.right_gripper.update(frame.right_trigger) if self.enable_grippers and fresh and self._grippers_primed else None
                arm_stream_active = self.left_mapper.armed or self.right_mapper.armed
                self._gripper_interlock.queue(left_gripper_target, right_gripper_target, now, arm_stream_active)

                if self._gripper_interlock.arm_stream_blocked(now):
                    if self.left_mapper.armed or self.right_mapper.armed:
                        self.left_mapper.disarm()
                        self.right_mapper.disarm()
                        print("ARMS PAUSED: waiting to safely switch GDK control to the gripper.")
                    gripper_request = self._gripper_interlock.take_ready(now)
                    if gripper_request is not None:
                        self.driver.send_grippers(*gripper_request)
                        print("GRIPPER COMMAND SENT: arms will re-arm after the safety delay.")
                    self._print(frame, fresh, None, None)
                    continue

                newly_enabled = (left_enabled and not self.left_mapper.armed) or (right_enabled and not self.right_mapper.armed)
                current = self.driver.current_end_poses() if newly_enabled else None
                if left_enabled and not self.left_mapper.armed:
                    assert current is not None
                    self.left_mapper.arm(pose_from_xr(frame.left_controller_pose), current.left)
                    print("LEFT ARMED: reference pose captured.")
                elif not left_enabled and self.left_mapper.armed:
                    self.left_mapper.disarm()
                    print("LEFT DISARMED: Grip released, invalid pose, or stale XR data.")
                if right_enabled and not self.right_mapper.armed:
                    assert current is not None
                    self.right_mapper.arm(pose_from_xr(frame.right_controller_pose), current.right)
                    print("RIGHT ARMED: reference pose captured.")
                elif not right_enabled and self.right_mapper.armed:
                    self.right_mapper.disarm()
                    print("RIGHT DISARMED: Grip released, invalid pose, or stale XR data.")

                left_target = self.left_mapper.update(pose_from_xr(frame.left_controller_pose), dt) if self.left_mapper.armed else None
                right_target = self.right_mapper.update(pose_from_xr(frame.right_controller_pose), dt) if self.right_mapper.armed else None
                self.driver.send(left_target, right_target)
                self._print(frame, fresh, left_target, right_target)
        finally:
            self.left_mapper.disarm()
            self.right_mapper.disarm()
            self.driver.close()
            self.pico.close()
            print("STOPPED: command refresh ended; GDK command lifetime will expire.")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Galaxis PICO 4 Ultra teleoperation for AgiBot G2")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--duration", type=float, default=0.0, help="optional run time in seconds")
    parser.add_argument("--telemetry-hz", type=float, default=10.0)
    parser.add_argument(
        "--show-target",
        action="store_true",
        help="also print the mapped G2 end-effector targets",
    )
    parser.add_argument(
        "--mapping-report",
        action="store_true",
        help="print the PICO SDK-to-G2 axis mapping and exit without loading PICO or GDK",
    )
    parser.add_argument("--robot", action="store_true", help="enable real GDK output")
    parser.add_argument("--i-understand-real-robot-will-move", action="store_true")
    parser.add_argument(
        "--enable-grippers",
        action="store_true",
        help="enable omnipicker commands: Trigger opens/closes through a safe arm/gripper interlock",
    )
    return parser


def print_mapping_report(config: TeleopConfig) -> None:
    """Print source basis vectors so coordinate calibration is auditable."""
    print("Galaxis PICO SDK -> G2 mapping")
    for name, matrix in (
        ("position", config.position_matrix),
        ("orientation", config.orientation_matrix),
    ):
        print(f"{name}_matrix=")
        for row in matrix:
            print("  [" + ", ".join(f"{value:+.0f}" for value in row) + "]")
        for axis, source in zip("xyz", np.eye(3)):
            mapped = matrix @ source
            print(
                f"  SDK +{axis} -> G2 "
                f"({mapped[0]:+.0f}, {mapped[1]:+.0f}, {mapped[2]:+.0f})"
            )
    print(
        "orientation_axis_signs="
        + ",".join(f"{value:+.0f}" for value in config.orientation_axis_signs)
    )


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.duration < 0.0:
        raise SystemExit("--duration cannot be negative")
    if not 0.0 < args.telemetry_hz <= 20.0:
        raise SystemExit("--telemetry-hz must be in (0, 20]")
    if args.robot and not args.i_understand_real_robot_will_move:
        raise SystemExit("--robot requires --i-understand-real-robot-will-move")
    if args.robot and not sys.stdin.isatty():
        raise SystemExit("real robot mode requires an interactive terminal")
    if args.enable_grippers and not args.robot:
        raise SystemExit("--enable-grippers requires --robot; dry-run never sends GDK gripper commands")
    config = load_config(args.config)
    if args.mapping_report:
        print_mapping_report(config)
        return 0
    if args.robot and not math.isclose(config.control_rate_hz, 50.0):
        raise SystemExit("GDK real-robot mode requires control_rate_hz=50")
    driver: Any = G2GDKDriver(config) if args.robot else DryRunG2Driver(config)
    print("Mode: REAL G2" if args.robot else "Mode: DRY-RUN (GDK is not imported)")
    if args.robot:
        print("WARNING: GDK end-effector pose control has no collision detection.")
    try:
        G2TeleopController(
            PicoClient(), driver, config, args.telemetry_hz, args.show_target, args.enable_grippers
        ).run(args.duration)
    except KeyboardInterrupt:
        print("Interrupted.")
    except (RuntimeError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
