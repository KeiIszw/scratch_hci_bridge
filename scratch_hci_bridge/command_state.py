"""HTTP指令の名前・値を検査し、直接出力用の状態を保持する。"""
from __future__ import annotations

import math
import threading
from dataclasses import dataclass

# 経路・刃先移動・接地中プリミティブの引数と実行コマンド（waypoint_job.py）。
from scratch_hci_bridge.waypoint_job import WAYPOINT_COMMANDS


JOINT_NAMES = ("blade", "body", "swing", "boom", "arm", "bucket", "thumb")
ABSOLUTE_JOINT_COMMANDS = {f"{joint}_angle": joint for joint in JOINT_NAMES}
PID_JOINT_NAMES = ("swing", "boom", "arm", "bucket")
JOINT_SPEED_COMMANDS = {
    f"{joint}_speed": joint for joint in PID_JOINT_NAMES
}
# builtin_interfaces/Durationは整数秒を符号付き32ビットフィールドに格納する。
# 生成する時間は、正確に表現できるこの上限以下にする。
MAX_ROS_DURATION_SEC = float((1 << 31) - 1)
_MAX_PID_JOINT_TRAVEL_DEG = 360.0
MAX_RELATIVE_SWING_DEG = 180.0


@dataclass(frozen=True)
class RelativeJointCommand:
    joint: str
    direction: float


# OCS20250118の実機方向名をOperaSimの関節座標に対応させる。
# HTTP値は大きさを表し、名前で方向を決める。
RELATIVE_JOINT_COMMANDS = {
    # swing_jointは車体上部をROSの+Z軸周りに回転させる。
    # OperaSimでは正のヨーが実機の左方向、負のヨーが右方向に対応する。
    "swing_left": RelativeJointCommand("swing", 1.0),
    "swing_right": RelativeJointCommand("swing", -1.0),
    "boom_up": RelativeJointCommand("boom", -1.0),
    "boom_down": RelativeJointCommand("boom", 1.0),
    "arm_extend": RelativeJointCommand("arm", -1.0),
    "arm_retract": RelativeJointCommand("arm", 1.0),
    "bucket_dump": RelativeJointCommand("bucket", -1.0),
    "bucket_scoop": RelativeJointCommand("bucket", 1.0),
}

INITIAL_JOINT_DEG = {
    "blade": 0.0,
    "body": 0.0,
    "swing": 0.0,
    "boom": -83.0,
    "arm": 155.0,
    "bucket": 89.0,
    "thumb": 0.0,
}

JOINT_LIMITS_DEG = {
    "blade": (-30.0, 15.0),
    "swing": (-180.0, 180.0),
    "boom": (-83.0, 48.0),
    "arm": (32.0, 155.0),
    "bucket": (-31.0, 159.0),
    "thumb": (0.0, 140.0),
}

# 接地まで動かす向き。バケットの地面との距離はどの関節で近づけても同じ値を使えるので、
# 地面へ近づき得る5方向を対象にする（boom_upは姿勢によらずバケットを持ち上げるため除く）。
GUARD_MOTIONS = ("boom_down", "arm_extend", "arm_retract", "bucket_scoop", "bucket_dump")
# 接地で止める指令（値は使わない）と、地面との距離[m]が値以下になったら止める指令。
GUARD_CONTACT_COMMANDS = {f"{motion}_until_contact": motion for motion in GUARD_MOTIONS}
GUARD_CLEARANCE_COMMANDS = {f"{motion}_until_clearance": motion for motion in GUARD_MOTIONS}
# 1関節だけを実測位置で止める指令。旋回は障害物に当たる恐れがあり単独停止を想定しないため除く。
AXIS_STOP_COMMANDS = {f"{joint}_stop": joint for joint in ("boom", "arm", "bucket")}
# 距離指定の上限。地図のz範囲（-3〜4m）を超える距離は観測できない。
MAX_GUARD_CLEARANCE_M = 3.0

SUPPORTED_COMMANDS = (
        frozenset(ABSOLUTE_JOINT_COMMANDS)
    | frozenset(JOINT_SPEED_COMMANDS)
    | frozenset(RELATIVE_JOINT_COMMANDS)
    | frozenset(GUARD_CONTACT_COMMANDS)
    | frozenset(GUARD_CLEARANCE_COMMANDS)
    | frozenset(AXIS_STOP_COMMANDS)
    | WAYPOINT_COMMANDS
    | frozenset(("left_crawler_speed", "right_crawler_speed", "stop", "reset", "barrier", "tilt_rebase"))
)


@dataclass(frozen=True)
class CommandSnapshot:
    joints_deg: dict[str, float]
    joint_speed_limits_deg_s: dict[str, float | None]
    left_crawler_speed: float
    right_crawler_speed: float


@dataclass(frozen=True)
class PublishFrame:
    linear_velocity: float
    angular_velocity: float
    joints_deg: dict[str, float]


class CommandState:
    """Thread-safe command state shared by HTTP and ROS callback threads."""

    def __init__(
        self,
        drive_linear_scale: float = 1.0,
        drive_angular_scale: float = 1.0,
        default_joint_speeds_deg_s: dict[str, float] | None = None,
    ) -> None:
        if not all(
            math.isfinite(value)
            for value in (drive_linear_scale, drive_angular_scale)
        ):
            raise ValueError("drive scales must be finite")

        self._lock = threading.Lock()
        self._joints_deg = dict(INITIAL_JOINT_DEG)
        defaults = default_joint_speeds_deg_s or {}
        self._joint_speed_limits_deg_s = {}
        for joint in PID_JOINT_NAMES:
            speed = defaults.get(joint, 0.0)
            if not math.isfinite(speed) or speed < 0.0 or (
                speed > 0.0 and not is_safe_pid_speed_limit(speed)
            ):
                raise ValueError(f"{joint} default speed must be non-negative and fit ROS Duration")
            self._joint_speed_limits_deg_s[joint] = speed if speed > 0.0 else None
        self._left_crawler_speed = 0.0
        self._right_crawler_speed = 0.0
        self._drive_linear_scale = drive_linear_scale
        self._drive_angular_scale = drive_angular_scale

    def apply_command(self, command: str, value: float) -> bool:
        if not math.isfinite(value):
            return False
        if command == "barrier":
            return value in (0, 1)
        if command in ("stop", "reset", "tilt_rebase") or command in GUARD_CONTACT_COMMANDS or command in AXIS_STOP_COMMANDS:
            return True
        if command in WAYPOINT_COMMANDS:
            # 値の検査と順序の検査は WaypointBuffer が行う（ノードのコールバックで拒否できる）。
            return True
        if command in GUARD_CLEARANCE_COMMANDS:
            return 0.0 <= value <= MAX_GUARD_CLEARANCE_M
        with self._lock:
            joint = ABSOLUTE_JOINT_COMMANDS.get(command)
            if joint is not None:
                self._joints_deg[joint] = _clamp_joint(joint, value)
                return True
            if command in RELATIVE_JOINT_COMMANDS:
                # 相対PID目標はタイムラインの直前目標を基準に解決する。
                return is_safe_relative_swing_command(command, value)
            speed_joint = JOINT_SPEED_COMMANDS.get(command)
            if speed_joint is not None:
                if value < 0.0 or (
                    value > 0.0 and not is_safe_pid_speed_limit(value)
                ):
                    return False
                self._joint_speed_limits_deg_s[speed_joint] = (
                    value if value > 0.0 else None
                )
                return True
            if command == "left_crawler_speed":
                if not self._drive_is_finite(value, self._right_crawler_speed):
                    return False
                self._left_crawler_speed = value
                return True
            if command == "right_crawler_speed":
                if not self._drive_is_finite(self._left_crawler_speed, value):
                    return False
                self._right_crawler_speed = value
                return True
        return False

    def next_frame(self) -> PublishFrame:
        with self._lock:
            linear_velocity, angular_velocity = self._drive_velocities(
                self._left_crawler_speed,
                self._right_crawler_speed,
            )

            return PublishFrame(
                linear_velocity=linear_velocity,
                angular_velocity=angular_velocity,
                joints_deg=dict(self._joints_deg),
            )

    def stop_drive(self) -> None:
        with self._lock:
            self._left_crawler_speed = 0.0
            self._right_crawler_speed = 0.0

    def snapshot(self) -> CommandSnapshot:
        with self._lock:
            return CommandSnapshot(
                joints_deg=dict(self._joints_deg),
                joint_speed_limits_deg_s=dict(self._joint_speed_limits_deg_s),
                left_crawler_speed=self._left_crawler_speed,
                right_crawler_speed=self._right_crawler_speed,
            )

    def _drive_is_finite(self, left: float, right: float) -> bool:
        return all(math.isfinite(value) for value in self._drive_velocities(left, right))

    def _drive_velocities(self, left: float, right: float) -> tuple[float, float]:
        # 半分にしてから加減算し、中間計算のoverflowを避ける。
        linear = (right / 2.0 + left / 2.0) * self._drive_linear_scale
        angular = (right / 2.0 - left / 2.0) * self._drive_angular_scale
        return linear, angular


def _clamp_joint(joint: str, value: float) -> float:
    limit = JOINT_LIMITS_DEG.get(joint)
    if limit is None:
        return value
    return max(limit[0], min(limit[1], value))


def is_ros_duration_safe(duration_sec: float) -> bool:
    """Return whether seconds fit safely in builtin_interfaces/Duration."""
    return (
        math.isfinite(duration_sec)
        and 0.0 <= duration_sec <= MAX_ROS_DURATION_SEC
    )


def is_safe_pid_speed_limit(speed_limit_deg_s: float) -> bool:
    """Validate a positive speed against the worst-case PID joint travel."""
    if not math.isfinite(speed_limit_deg_s) or speed_limit_deg_s <= 0.0:
        return False
    duration_sec = _MAX_PID_JOINT_TRAVEL_DEG / speed_limit_deg_s
    return is_ros_duration_safe(duration_sec)


def is_safe_relative_swing_command(command: str, degrees: float) -> bool:
    """Reject relative swing travel that a continuous joint could reverse."""
    relative_command = RELATIVE_JOINT_COMMANDS.get(command)
    return (
        math.isfinite(degrees)
        and (
            relative_command is None
            or relative_command.joint != "swing"
            or abs(degrees) < MAX_RELATIVE_SWING_DEG
        )
    )
